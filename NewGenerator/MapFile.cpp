#include "MapFile.h"
#include "MapObjects.h"
#include "ScenarioFile.h"
#include "BridgeService.h"
#include <charconv>
#include "../MapGenerator/MapOverlayCodec.h"
#include "../MapGenerator/MapLzoCodec.h"
#include "ContourSolver.h"

#include <algorithm>
#include <chrono>
#include <sstream>
#define NOMINMAX
#include <windows.h>
#include <bcrypt.h>
#pragma comment(lib,"bcrypt.lib")
#include <utility>
#include <fstream>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

namespace NewGenerator
{
namespace
{
using Bytes=std::vector<std::uint8_t>;
constexpr std::string_view Base64Digits="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

void Word(Bytes& bytes,int n)
{
    bytes.push_back(static_cast<std::uint8_t>(n));
    bytes.push_back(static_cast<std::uint8_t>(n>>8));
}

void PackBlock(Bytes& result,int size,std::span<const std::uint8_t> block)
{
    Word(result,static_cast<int>(block.size()));
    Word(result,size);
    result.insert(result.end(),block.begin(),block.end());
}

// IsoMapPack5 carries framed LZO1X blocks. A literal run and the LZO end
// marker are sufficient here and keep this first CLI self-contained.
Bytes PackIso(std::span<const std::uint8_t> raw)
{
    Bytes output, block;
    while (!raw.empty()) {
        const int length=static_cast<int>(std::min<std::size_t>(8192,raw.size()));
        block.clear();
        if (length<=238) block.push_back(static_cast<std::uint8_t>(length+17));
        else {
            block.push_back(0);
            int extra=length-18;
            for (; extra>255; extra-=255) block.push_back(0);
            block.push_back(static_cast<std::uint8_t>(extra));
        }
        block.insert(block.end(),raw.begin(),raw.begin()+length);
        block.insert(block.end(),{0x11,0,0});
        PackBlock(output,length,block);
        raw=raw.subspan(length);
    }
    return output;
}

// Format 80 uses fill runs for empty space and short literals for frames.
Bytes PackPlane(const Bytes& raw)
{
    Bytes output,block;
    constexpr int size=8192;
    for (int first=0; first<512*512; first+=size) {
        block.clear();
        for (int i=first; i<first+size;) {
            int past=i+1;
            while (past<first+size && raw[past]==raw[i]) ++past;
            if (past-i>=4) {
                block.push_back(0xfe);
                Word(block,past-i);
                block.push_back(raw[i]);
            } else {
                block.push_back(static_cast<std::uint8_t>(0x80+past-i));
                block.insert(block.end(),raw.begin()+i,raw.begin()+past);
            }
            i=past;
        }
        block.push_back(0x80);
        PackBlock(output,size,block);
    }
    return output;
}

std::string Base64(const Bytes& bytes)
{
    std::string text;
    text.reserve((bytes.size()+2)/3*4);
    for (std::size_t i=0; i<bytes.size(); i+=3) {
        const bool second=i+1<bytes.size(), third=i+2<bytes.size();
        const unsigned a=bytes[i], b=second ? bytes[i+1] : 0, c=third ? bytes[i+2] : 0;
        text.push_back(Base64Digits[a>>2]);
        text.push_back(Base64Digits[((a&3)<<4)|(b>>4)]);
        text.push_back(second ? Base64Digits[((b&15)<<2)|(c>>6)] : '=');
        text.push_back(third ? Base64Digits[c&63] : '=');
    }
    return text;
}

Bytes DecodeBase64(const std::string& text)
{
    if (text.empty() || text.size()%4) throw std::runtime_error("invalid YRM map pack size");
    const auto digit = [](char value) {
        const auto found=Base64Digits.find(value);
        if (found==std::string_view::npos) throw std::runtime_error("invalid YRM map pack character");
        return static_cast<unsigned>(found);
    };
    Bytes bytes;
    bytes.reserve(text.size()/4*3);
    for (std::size_t i=0; i<text.size(); i+=4) {
        const bool second=text[i+2]!='=', third=text[i+3]!='=';
        if ((!second || !third) && i+4!=text.size()) throw std::runtime_error("invalid base64 padding in YRM");
        if (!second && third) throw std::runtime_error("invalid base64 padding in YRM");
        const unsigned a=digit(text[i]), b=digit(text[i+1]);
        const unsigned c=second ? digit(text[i+2]) : 0, d=third ? digit(text[i+3]) : 0;
        bytes.push_back(static_cast<std::uint8_t>((a<<2)|(b>>4)));
        if (second) bytes.push_back(static_cast<std::uint8_t>((b<<4)|(c>>2)));
        if (third) bytes.push_back(static_cast<std::uint8_t>((c<<6)|d));
    }
    return bytes;
}

unsigned ReadWord(std::span<const std::uint8_t> bytes,std::size_t offset)
{
    if (offset+2>bytes.size()) throw std::runtime_error("truncated YRM record");
    return bytes[offset]|(static_cast<unsigned>(bytes[offset+1])<<8);
}

Bytes UnpackWrittenIso(std::span<const std::uint8_t> packed)
{
    Bytes raw;
    while (!packed.empty()) {
        const auto compressed=ReadWord(packed,0), expected=ReadWord(packed,2);
        if (compressed<4 || compressed>packed.size()-4 || !expected || expected>8192)
            throw std::runtime_error("invalid YRM block");
        const auto block=packed.subspan(4,compressed);
        std::size_t prefix=1, length=0;
        if (block[0]>17) length=block[0]-17;
        else if (block[0]==0) {
            length=18;
            while (prefix<block.size() && block[prefix]==0) { length+=255; ++prefix; }
            if (prefix<block.size()) length+=block[prefix++];
        }
        if (length!=expected || prefix+length+3!=block.size()
            || block[prefix+length]!=0x11 || block[prefix+length+1] || block[prefix+length+2])
            throw std::runtime_error("invalid literal block in generated YRM");
        raw.insert(raw.end(),block.begin()+prefix,block.begin()+prefix+length);
        packed=packed.subspan(4+compressed);
    }
    return raw;
}

void Section(std::ostream& out,const char* name,const Bytes& packed)
{
    const std::string encoded=Base64(packed);
    out << '[' << name << "]\n";
    for (std::size_t offset=0; offset<encoded.size(); offset+=70)
        out << offset/70+1 << '=' << encoded.substr(offset,70) << '\n';
    out << '\n';
}

std::ofstream Open(const std::filesystem::path& path)
{
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out) throw std::runtime_error("cannot open output file "+path.filename().string());
    out.exceptions(std::ios::failbit|std::ios::badbit);
    return out;
}

std::string LocalSizeLine(const MapDomain& ground)
{
    const auto local=ground.LocalSize();
    return "LocalSize="+std::to_string(local.left)+","+std::to_string(local.top)+","+
        std::to_string(local.width)+","+std::to_string(local.height);
}
}

void SaveYrm(const std::filesystem::path& path,const MapDomain& ground,const std::vector<MapCell>& cells,
    const ExportSettings& settings,std::span<const RepairHut> huts,const MapObjects& objects,
    const CliffRules& rules,const PlayOptions& play)
{
    Bytes types(512*512,255),frames(512*512);
    Bytes raw;
    raw.reserve(static_cast<std::size_t>(ground.Width())*ground.Height()*22);
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point at{x,y};
        if (!ground.Contains(at)) continue;
        const auto& cell=cells[ground.Index(at)];
        if (cell.overlay!=255) {
            if (x>=512 || y>=512) throw std::runtime_error("overlay outside YRM plane");
            types[512*y+x]=cell.overlay;
            frames[512*y+x]=cell.overlayData;
        }
        Word(raw,x);
        Word(raw,y);
        Word(raw,cell.tile);
        Word(raw,0);
        raw.insert(raw.end(),{cell.subTile,cell.elevation,0});
    }
    std::ostringstream out;
    out<<"; Generated by the MapGenerator made by handama & yaoyaojiang\n"
        <<"; MapSeed="<<settings.seed<<" GlobalSeed="<<settings.seed;
    if (settings.userSeed) out<<" UserSeed="<<settings.seed;
    out<<"\n; Theater=temperate Land="<<settings.land<<" Time="<<settings.time
        <<" Width="<<ground.Width()<<" Height="<<ground.Height()<<" Type=multi\n"
        <<"; Players="<<objects.starts.size()<<" StartArea="<<play.area<<" Tech="<<play.technology
        <<" Water="<<settings.water<<" Cliffs="<<settings.cliffs<<" Connectivity="<<settings.connectivity
        <<" Slopes="<<settings.slopes<<" Roads="<<settings.roads<<" Highways="<<settings.highways
        <<" Vegetation="<<play.vegetation<<" EffectiveVegetation="<<play.vegetation<<".000000";
    if (play.orePreset>=0) out<<" OreLevel="<<play.orePreset;
    else out<<" Ore="<<settings.orePercent;
    out<<"\n\n";
    WriteHeader(out,ground,cells,objects);
    const auto local=ground.LocalSize();
    out<<"[Preview]\nSize=0,0,"<<local.width*2+1<<','<<local.height+6<<"\n\n";
    Section(out,"PreviewPack",MapLzoCodec::PackLzoBlocks(MapPreview(ground,cells,huts,objects,rules,settings.ini.parent_path())));

    out<<"[Basic]\nName=Random map "<<settings.seed<<"\nAuthor=MapGenerator made by handama & yaoyaojiang\n"
        <<"Percent=0\nGameMode=standard"<<(objects.naval ? ", navalwar" : "")<<"\nHomeCell=98\nAltHomeCell=99\n"
        <<"InitTime=10000\nOfficial=no\nEndOfGame=no\nFreeRadar=no\nMaxPlayer="<<objects.starts.size()
        <<"\nMinPlayer=2\nSkipScore=no\nTrainCrate=no\nTruckCrate=no\nOneTimeOnly=no\nCarryOverCap=0\n"
        <<"NewINIFormat=4\nNextScenario=\nAltNextScenario=\nSkipMapSelect=no\nCarryOverMoney=0.000000\n"
        <<"MultiplayerOnly=1\nIceGrowthEnabled=yes\nVeinGrowthEnabled=yes\nTiberiumGrowthEnabled=yes\n"
        <<"IgnoreGlobalAITriggers=no\nTiberiumDeathToVisceroid=no\n\n"
        <<"[Map]\nSize=0,0,"<<ground.Width()<<','<<ground.Height()<<"\nTheater=TEMPERATE\n"
        <<LocalSizeLine(ground)<<"\n\n[Lighting]\n";
    for (const auto key : {"Red","Blue","Green","Level","Ground","IonRed","Ambient","IonBlue","IonGreen",
            "IonLevel","IonGround","IonAmbient","DominatorRed","DominatorBlue","DominatorGreen","DominatorLevel",
            "DominatorGround","DominatorAmbient","NukeAmbientChangeRate","DominatorAmbientChangeRate"})
        out<<key<<'='<<objects.lighting.at(key)<<'\n';
    out<<'\n';
    Section(out,"IsoMapPack5",PackIso(raw));
    Section(out,"OverlayDataPack",PackPlane(frames));
    Section(out,"OverlayPack",PackPlane(types));
    WritePlayers(out,objects);
    if (!huts.empty() || !objects.structures.empty()) {
        out<<"[Structures]\n";
        for (std::size_t i=0; i<huts.size(); ++i) {
            const auto p=huts[i].at;
            out<<i<<"=Neutral,CABHUT,256,"<<p.x<<','<<p.y<<",0,None,0,0,1,0,0,None,None,None,1,0\n";
        }
        for (std::size_t i=0; i<objects.structures.size(); ++i) {
            const auto& item=objects.structures[i];
            out<<(i+huts.size())<<"=Neutral,"<<item.name<<",256,"<<item.at.x<<','<<item.at.y
                <<",0,None,0,0,1,0,0,None,None,None,1,0\n";
        }
        out<<'\n';
    }
    // The old writer hashes the exact LF bytes preceding [Digest].
    auto text=out.str();
    Bytes digest(20);
    if (!BCRYPT_SUCCESS(BCryptHash(BCRYPT_SHA1_ALG_HANDLE,nullptr,0,reinterpret_cast<PUCHAR>(text.data()),
            static_cast<ULONG>(text.size()),digest.data(),static_cast<ULONG>(digest.size()))))
        throw std::runtime_error("cannot compute YRM digest");
    std::ofstream file(path,std::ios::binary);
    file.exceptions(std::ios::failbit|std::ios::badbit);
    file<<text<<"[Digest]\n1="<<Base64(digest)<<'\n';
    file.close();
}

std::filesystem::path YrmCandidate(const std::filesystem::path& destination)
{
    const auto parent=std::filesystem::absolute(destination).parent_path();
    std::filesystem::create_directories(parent);
    const auto nonce=std::chrono::steady_clock::now().time_since_epoch().count();
    for (int attempt=0; attempt<32; ++attempt) {
        const auto folder=parent/(L".newgenerator-"+std::to_wstring(nonce)+L"-"+std::to_wstring(attempt));
        if (std::filesystem::create_directory(folder)) return folder/destination.filename();
    }
    throw std::runtime_error("cannot reserve a candidate YRM directory");
}

std::vector<MapCell> VerifyYrm(const std::filesystem::path& path,const MapDomain& ground,
    const std::vector<MapCell>& cells,std::vector<Point>& huts,const CliffRules& rules,MapObjects& objects)
{
    std::set<std::string> ids;
    huts.clear();
    objects={};
    ScenarioReader reader;
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot reopen candidate YRM");
    std::string section,line,iso,overlays,overlayData;
    const auto size="Size=0,0,"+std::to_string(ground.Width())+","+std::to_string(ground.Height());
    const auto local=LocalSizeLine(ground);
    bool sizeMatches=false, localMatches=false, theaterMatches=false;
    for (; std::getline(in,line);) {
        if (!line.empty() && line.front()=='[') { section=line; continue; }
        if (section=="[Map]") {
            sizeMatches |= line==size;
            localMatches |= line==local;
            theaterMatches |= line=="Theater=TEMPERATE";
        }
        if (line.empty()) continue;
        if (reader.Read(section,line)) continue;
        if (section=="[Structures]") {
            auto split=line.find('=');
            if (!split || split==std::string::npos || !ids.insert(line.substr(0,split)).second)
                throw std::runtime_error("invalid or duplicate structure key "+line);
            std::string_view data(line);
            data.remove_prefix(split+1);
            const auto field=[&]() {
                const auto comma=data.find(',');
                if (comma==data.npos) throw std::runtime_error("truncated structure "+line);
                const auto result=data.substr(0,comma);
                data.remove_prefix(comma+1);
                return result;
            };
            if (field()!="Neutral") throw std::runtime_error("invalid structure owner "+line);
            const auto type=field();
            if (type.empty() || field()!="256")
                throw std::runtime_error("invalid repair structure owner, type or health "+line);
            const auto coord=[&]() {
                const auto text=field();
                int value=0;
                const auto end=text.data()+text.size();
                const auto parsed=std::from_chars(text.data(),end,value);
                if (parsed.ec!=std::errc{} || parsed.ptr!=end)
                    throw std::runtime_error("invalid structure coordinate "+line);
                return value;
            };
            const Point p{coord(),coord()};
            if (!ground.Contains(p) || data!="0,None,0,0,1,0,0,None,None,None,1,0")
                throw std::runtime_error("invalid repair structure "+line);
            if (std::ranges::find(huts,p)!=huts.end()) throw std::runtime_error("duplicate repair hut "+line);
            if (type=="CABHUT") huts.push_back(p);
            else objects.structures.push_back({p,std::string(type)});
        }
        std::string* pack=nullptr;
        if (section=="[IsoMapPack5]") pack=&iso;
        else if (section=="[OverlayPack]") pack=&overlays;
        else if (section=="[OverlayDataPack]") pack=&overlayData;
        if (pack) {
            const auto split=line.find('=');
            if (split==std::string::npos) throw std::runtime_error("invalid YRM pack record");
            pack->append(line,split+1);
        }
    }
    if (!in.eof() || !sizeMatches || !localMatches || !theaterMatches) throw std::runtime_error("candidate YRM header mismatch");
    Bytes types,frames;
    if (!MapOverlayCodec::DecodeOverlayPlane(DecodeBase64(overlays),types) || types.size()!=512*512
        || !MapOverlayCodec::DecodeOverlayPlane(DecodeBase64(overlayData),frames) || frames.size()!=types.size())
        throw std::runtime_error("invalid YRM overlay planes");
    const auto raw=UnpackWrittenIso(DecodeBase64(iso));
    std::vector<MapCell> decoded(cells.size());
    std::size_t at=0;
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point point{x,y};
        if (!ground.Contains(point)) continue;
        const auto& cell=cells[ground.Index(point)];
        if (at+11>raw.size() || ReadWord(raw,at)!=static_cast<unsigned>(x)
            || ReadWord(raw,at+2)!=static_cast<unsigned>(y) || ReadWord(raw,at+4)!=static_cast<unsigned>(cell.tile)
            || ReadWord(raw,at+6)!=0 || raw[at+8]!=cell.subTile || raw[at+9]!=cell.elevation || raw[at+10])
            throw std::runtime_error("candidate YRM cell mismatch at ("+std::to_string(x)+","+std::to_string(y)+")");
        decoded[ground.Index(point)]={static_cast<int>(ReadWord(raw,at+4)),raw[at+8],raw[at+9]};
        auto& actual=decoded[ground.Index(point)];
        // IsoMapPack5 stores no slope byte. Decode the native subcell
        // independently so a sloped approach is not read as flat.
        actual.slope=static_cast<std::uint8_t>(rules.Surface(actual.tile,actual.subTile).slope);
        if (actual.slope!=cell.slope)
            throw std::runtime_error("candidate native slope mismatch at ("+std::to_string(x)+","+std::to_string(y)+")");
        if (x<512 && y<512) {
            actual.overlay=std::exchange(types[512*y+x],std::uint8_t{255});
            actual.overlayData=std::exchange(frames[512*y+x],std::uint8_t{0});
        }
        if (cell.overlay!=actual.overlay || cell.overlayData!=actual.overlayData)
            throw std::runtime_error("candidate overlay mismatch at ("+std::to_string(x)+","+std::to_string(y)+")");
        at+=11;
    }
    if (std::ranges::any_of(types,[](auto t) { return t!=255; }) || std::ranges::any_of(frames,[](auto f) { return f!=0; }))
        throw std::runtime_error("overlay outside playable map diamond");
    if (at!=raw.size()) throw std::runtime_error("unexpected extra cells in candidate YRM");
    reader.Finish(ground,decoded,objects);
    return decoded;
}

namespace
{
void WriteState(const std::filesystem::path& path,const MapDomain& ground,const auto& cellAt,bool layers=false)
{
    auto out=Open(path);
    out << ground.Width() << ' ' << ground.Height() << " 0\n";
    // Stage snapshots share the physical diamond and the same decimal
    // format. Buffer a whole scan line instead of formatting millions
    // of individual fields through the stream's locale.
    constexpr std::size_t field=std::numeric_limits<int>::digits10+3;
    std::vector<char> line(ground.Extent()*(layers ? 10 : 6)*field);
    for (int y=0;y<ground.Extent();++y) {
        auto cursor=line.data();
        const auto emit=[&](int value,char separator=' ') {
            cursor=std::to_chars(cursor,cursor+field-1,value).ptr;
            *cursor++=separator;
        };
        const auto [left,right]=ground.AxisRange(y);
        for (int x=left;x<=right;++x) {
            const auto cell=cellAt(Point{x,y});
            emit(x); emit(y); emit(cell.tile); emit(cell.subTile); emit(cell.elevation);
            emit(cell.slope,layers ? ' ' : '\n');
            if (layers) {
                emit(0); emit(0);
                emit(cell.overlay==255 ? -1 : int(cell.overlay));
                emit(cell.overlayData,'\n');
            }
        }
        if (cursor!=line.data()) out.write(line.data(),cursor-line.data());
    }
    out.close();
}
}

void SaveMapState(const std::filesystem::path& path,const MapDomain& ground,std::span<const MapCell> cells)
{
    const auto read=[&](Point at) { return cells.empty() ? MapCell{} : cells[ground.Index(at)]; };
    WriteState(path,ground,read);
    if (std::ranges::any_of(cells,[](const auto& cell) { return cell.overlay!=255; }))
        WriteState(path.parent_path()/(path.stem().wstring()+L"-layers.state"),ground,read,true);
}

void SaveLevelView(const std::filesystem::path& path,const HeightField& ground)
{
    WriteState(path,ground,[&](Point at) { return MapCell{0,0,static_cast<std::uint8_t>(ground.Level(at))}; });
}

void SaveContours(const std::filesystem::path& path,const std::vector<Contour>& contours)
{
    auto out=Open(path);
    for (std::size_t id=0; id<contours.size(); ++id) {
        const auto& contour=contours[id];
        out << "contour " << id << ' ' << contour.low << ' ' << contour.closed << ' ' << contour.Edges().size() << '\n';
        for (const auto& edge : contour.Edges())
            out << edge.high.x << ' ' << edge.high.y << ' ' << edge.outward << '\n';
    }
    out.close();
}

void SaveReliefPlan(const std::filesystem::path& path,const HeightField& domain,std::span<const RegionGuide> regions)
{
    auto out=Open(path);
    out << "region\tparent\theight-step\tarea\trims\tsource-count\tsource-region\n";
    for (std::size_t id=1; id<regions.size(); ++id) {
        const auto& region=regions[id];
        const int area=RegionArea(domain,RegionInterior(region.rims,domain.Extent()));
        out << id << '\t' << region.parent << '\t' << region.heightDifference << '\t' << area
            << '\t' << region.rims.size() << '\t' << region.sourceCount << '\t' << (region.source ? region.source : id) << '\n';
    }
}

void SaveBankSurvey(const std::filesystem::path& directory,const WaterPlan& plan,std::span<const BankApproach> choices)
{
    std::filesystem::create_directories(directory);
    SaveWaterPlan(directory,plan);
    auto out=Open(directory/"candidate-banks.tsv");
    out<<"source\treceiver\tx\ty\tx2\ty2\tspan\tslack\tfirst-short\tlast-short\n";
    for (const auto& s : choices)
        out<<s.from<<'\t'<<s.to<<'\t'<<s.a.x<<'\t'<<s.a.y<<'\t'<<s.b.x<<'\t'<<s.b.y<<'\t'
            <<s.length<<'\t'<<s.slack<<'\t'<<s.shortfall[0]<<'\t'<<s.shortfall[1]<<'\n';
}

void SaveWaterPlan(const std::filesystem::path& directory,const WaterPlan& plan)
{
    SaveContours(directory/"shore-guides.txt",plan.shores);
    if (!plan.islandSurvey.empty()) {
        auto sites=Open(directory/"island-sites.tsv");
        sites << "host\tx\ty\twidth\theight\tbudget\ttarget\tarea\traised\tresult\n";
        for (const auto& a : plan.islandSurvey)
            sites << a.host << '\t' << a.center.x << '\t' << a.center.y << '\t' << a.width << '\t'
                << a.height << '\t' << a.budget << '\t' << a.target << '\t' << a.area << '\t' << a.raised << '\t' << a.result << '\n';
    }
    if (!plan.islands.empty()) {
        auto islands=Open(directory/"lake-islands.tsv");
        auto lots=Open(directory/"island-lots.tsv");
        lots << "island\tx\ty\n";
        islands << "island\thost\tlevel\tbank\trelief\tarea\traised\tfirst-junction\tjunctions\toriginal\n";
        std::vector<Contour> rims;
        for (const auto& island : plan.islands) {
            rims.push_back(island.rim);
            for (auto p:island.lot) lots << rims.size() << '\t' << p.x << '\t' << p.y << '\n';
            islands << rims.size() << '\t' << island.host << '\t' << island.level << '\t' << island.bank << '\t'
                << island.relief << '\t' << island.area << '\t' << island.raised << '\t'
                << island.firstJunction << '\t' << island.junctions << '\t' << int(island.originalShore) << '\n';
        }
        SaveContours(directory/"island-rims.txt",rims);
    }
    if (!plan.primary.empty()) {
        auto sites=Open(directory/"primary-islands.tsv");
        sites<<"island\tx\ty\tplayers\ttarget\tarea\tchord\tsource-x\tsource-y\tmouth-x\tmouth-y\tteam\tlink\tgoal-x\tgoal-y\tpreferred-team\trelay-peer\tsound\troad-hub\n";
        std::vector<Contour> rims;
        for (const auto& a : plan.primary) {
            const auto& slot=plan.settlement.coasts.at(rims.size());
            const auto from=a.spring ? a.spring->course.front() : Point{};
            const auto to=a.spring ? a.spring->course.back() : Point{};
            sites<<rims.size()+1<<'\t'<<a.center.x<<'\t'<<a.center.y<<'\t'<<a.players<<'\t'<<a.target<<'\t'
                <<a.area<<'\t'<<a.chord<<'\t'<<from.x<<'\t'<<from.y<<'\t'<<to.x<<'\t'<<to.y<<'\t'<<slot.team<<'\t'
                <<slot.link<<'\t'<<slot.site.x<<'\t'<<slot.site.y<<'\t'<<slot.preferredTeam<<'\t'<<a.relayPeer<<'\t'<<a.sound<<'\t'<<a.roadHub<<'\n';
            rims.insert(rims.end(),a.rims.begin(),a.rims.end());
        }
        SaveContours(directory/"primary-rims.txt",rims);
        auto proposed=Open(directory/"island-approaches.tsv");
        proposed<<"source\treceiver\tx\ty\tx2\ty2\tspan\tslack\thighway-room\n";
        for (const auto& site : plan.approaches)
            proposed<<site.from<<'\t'<<site.to<<'\t'<<site.a.x<<'\t'<<site.a.y<<'\t'
                <<site.b.x<<'\t'<<site.b.y<<'\t'<<site.length<<'\t'<<site.slack<<'\t'<<site.highway<<'\n';
        if (!plan.bankTurns.empty()) {
            auto turns=Open(directory/"island-road-turns.tsv");
            turns<<"island\tx\ty\tbend-x\tbend-y\tx2\ty2\n";
            for (const auto& turn : plan.bankTurns)
                turns<<turn.island<<'\t'<<turn.first.x<<'\t'<<turn.first.y<<'\t'<<turn.bend.x<<'\t'
                    <<turn.bend.y<<'\t'<<turn.last.x<<'\t'<<turn.last.y<<'\n';
        }
    }
    const char* kinds[]{"river","lake","coast"};
    auto layout=Open(directory/"water-layout.tsv");
    layout << "layout\ttarget\n" << LayoutName(plan.layout) << '\t' << plan.target << '\n';
    auto regions=Open(directory/"water-regions.tsv");
    regions << "region\tkind\tcentreline\tcontains-lake\tlake-mouths\tlevel\tsystem\n";
    auto basins=Open(directory/"receiving-basins.tsv");
    basins<<"region\ty\tfirst\tpast\n";
    auto branches=Open(directory/"river-branches.tsv");
    branches << "region\tcentreline\n";
    auto joins=Open(directory/"river-joins.tsv");
    joins << "region\tcentreline\n";
    for (std::size_t i=0; i<plan.regions.size(); ++i) {
        const auto& region=plan.regions[i];
        if (!region.lakeMouths.empty() && !region.lakeBasins.empty()) {
            int extent=0;
            for (const auto& rim:region.lakeBasins) for (auto edge:rim.Edges())
                extent=std::max({extent,edge.high.x+2,edge.high.y+2});
            for (auto row:RegionInterior(region.lakeBasins,extent))
                basins<<i+1<<'\t'<<row.y<<'\t'<<row.first<<'\t'<<row.past<<'\n';
        }
        regions << i+1 << '\t' << kinds[static_cast<int>(region.kind)] << '\t';
        for (const auto at : region.course) regions << at.x << ',' << at.y << ' ';
        regions << '\t' << (region.containsLake || region.kind==WaterKind::Lake) << '\t';
        for (const auto at : region.lakeMouths) regions << at.x << ',' << at.y << ' ';
        regions << '\t' << region.level << '\t' << region.system << '\n';
        const auto savePaths=[i](std::ostream& out,const auto& paths) {
            for (const auto& path : paths) {
                out << i+1 << '\t';
                for (const auto at : path) out << at.x << ',' << at.y << ' ';
                out << '\n';
            }
        };
        savePaths(branches,region.tributaries);
        savePaths(joins,region.joinedRivers);
    }
    SaveShoreOwners(directory/"shore-owners.tsv",plan);
}

void SaveShoreOwners(const std::filesystem::path& path,const WaterPlan& plan)
{
    auto shores=Open(path);
    shores << "shore\twater-region\theight-step\n";
    for (std::size_t i=0; i<plan.shores.size(); ++i)
        shores << i << '\t' << plan.shores[i].waterRegion << '\t' << plan.shores[i].heightStep << '\n';
}

template<class Values,class ReadLevel>
void SaveWaterValues(const std::filesystem::path& path,const HeightField& ground,const Values& wet,ReadLevel readLevel,std::span<const MapCell> overlay={})
{
    auto out=Open(path);
    out << "x\ty\tregion\tlevel" << (overlay.empty() ? "" : "\tframe-level") << '\n';
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x)
        if (const int region=ground.Contains({x,y}) ? wet[ground.Index({x,y})] : 0; region) {
            out << x << '\t' << y << '\t' << region << '\t' << readLevel(Point{x,y});
            if (!overlay.empty()) out << '\t' << int(overlay[ground.Index({x,y})].elevation);
            out << '\n';
        }
}

void SaveWaterSurface(const std::filesystem::path& path,const HeightField& ground,const std::vector<int>& wet,
    std::span<const MapCell> cells)
{
    // A water-cliff frame can be four levels above the water polygon it covers.
    SaveWaterValues(path,ground,wet,[&](Point at) { return ground.Level(at); },cells);
}

void SaveWaterSurface(const std::filesystem::path& path,const HeightField& ground,const CurveRegionValues& wet)
{
    SaveWaterValues(path,ground,wet,[&](Point at) { return ground.Level(at); });
}

void SaveRamps(const std::filesystem::path& path,const std::vector<RampPlacement>& ramps)
{
    auto out=Open(path);
    out << "contour datum first last lanes high-x high-y low-x low-y\n";
    for (const auto& ramp : ramps) {
        const Point high=ramp.origin+ramp.shape->upperLanding, low=ramp.origin+ramp.shape->lowerLanding;
        out << ramp.contour << ' ' << ramp.datum << ' ' << ramp.first << ' ' << ramp.last << ' '
            << ramp.shape->lanes << ' ' << high.x << ' ' << high.y << ' ' << low.x << ' ' << low.y << '\n';
    }
    out.close();
}

void SaveRampCourses(const std::filesystem::path& path,const std::vector<RampPlacement>& ramps)
{
    auto out=Open(path);
    out << "turn stagger tread-wave walk-from-upper-to-lower\n";
    for (const auto& ramp : ramps) {
        out << ramp.shape->turn << ' ' << ramp.shape->stagger << ' ' << ramp.shape->wave;
        for (const auto at : RampWalk(ramp)) out << ' ' << at.x << ',' << at.y;
        out << '\n';
    }
    out.close();
}

void SaveWaterBridges(const std::filesystem::path& path,std::span<const WaterBridgePlacement> bridges)
{
    auto out=Open(path);
    out << "bridge\ttile\tx\ty\topen-water-width\troute-before\tbank\tcontour\tfirst\tlast\tentry-x\tentry-y\texit-x\texit-y\n";
    for (std::size_t i=0; i<bridges.size(); ++i) {
        const auto& bridge=bridges[i];
        for (std::size_t side=0; side<bridge.banks.size(); ++side) {
            const auto& bank=bridge.banks[side];
            const auto [entry,exit]=bank.ports;
            out << i << '\t' << bridge.shape->tile << '\t' << bridge.origin.x << '\t' << bridge.origin.y << '\t'
                << bridge.originalWidth << '\t' << bridge.routeBefore << '\t' << side << '\t' << bank.contour << '\t'
                << bank.cut.first << '\t' << bank.cut.last << '\t' << entry.cell.x << '\t' << entry.cell.y << '\t'
                << exit.cell.x << '\t' << exit.cell.y << '\n';
        }
    }
}

void SavePavingOwners(const std::filesystem::path& path,const HeightField& ground,const CliffRules& rules,
    const PavingPlan& paving,std::span<const BoundaryJunction> junctions,std::span<const FixedBoundaryPiece> through)
{
    auto out=Open(path);
    out << "x\ty\tcontour\tstructure\ttile\tsubTile\n";
    for (const auto& piece : paving.placements) for (const auto& frame : rules.Shape(piece.shape).frames) {
        const auto at=piece.origin+frame.offset;
        const auto& curve=paving.contours[piece.contour];
        const auto type=!curve.waterRegion ? "cliff" : curve.heightStep ? "water-cliff" : "shore";
        if (ground.Contains(at)) out << at.x << '\t' << at.y << '\t' << piece.contour << '\t' << type << '\t'
            << piece.tile << '\t' << int(frame.subTile) << '\n';
    }
    for (const auto& ramp : paving.ramps) for (const auto& frame : ramp.shape->frames) {
        const auto at=ramp.origin+frame.offset;
        if (!ground.Contains(at)) continue;
        out << at.x << '\t' << at.y << '\t' << ramp.contour << "\tramp\t" << frame.tile << '\t' << int(frame.subTile) << '\n';
    }
    for (const auto& piece : through) for (const auto& frame : piece.frames) {
        const auto at=piece.origin+frame.offset;
        if (!ground.Contains(at)) continue;
        out << at.x << '\t' << at.y << '\t' << piece.arc.connection.contour << "\thead\t"
            << frame.tile << '\t' << int(frame.subTile) << '\n';
    }
    for (const auto& bridge : paving.bridges) for (const auto& frame : bridge.shape->frames) {
        const auto at=bridge.origin+frame.offset;
        if (!ground.Contains(at)) continue;
        const auto id=bridge.banks[bridge.shape->Depth(frame.offset)>=2].contour;
        out << at.x << '\t' << at.y << '\t' << id << "\twater-bridge\t" << bridge.shape->tile << '\t'
            << int(frame.subTile) << '\n';
    }
    for (std::size_t i=0; i<junctions.size(); ++i) for (const auto& frame : junctions[i].shape->frames) {
        const auto at=junctions[i].origin+frame.offset;
        if (!ground.Contains(at)) continue;
        out << at.x << '\t' << at.y << '\t' << i << "\tjunction\t" << frame.tile << '\t' << int(frame.subTile) << '\n';
    }
    out.close();
}

void SaveBeachWidths(const std::filesystem::path& path,const std::vector<BeachStation>& beach)
{
    auto out=Open(path);
    out << "contour\tx\ty\touter-x\touter-y\twidth\n";
    for (const auto& station : beach) {
        out << station.contour << '\t' << station.inner.x << '\t' << station.inner.y << '\t';
        if (station.outer) out << station.outer->x << '\t' << station.outer->y;
        else out << '\t';
        out << '\t' << station.width << '\n';
    }
    out.close();
}
}
