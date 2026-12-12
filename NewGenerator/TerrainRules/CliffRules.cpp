#include "CliffRules.h"

#include <algorithm>
#include <charconv>
#include <fstream>
#include <iterator>
#include <map>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

namespace NewGenerator
{
int CliffSide(int outward)
{
    return outward==1 || outward==2 ? 1 : 2;
}

int CliffOutward(CliffPort port)
{
    return port.facing%2 ? (port.side==1 ? 2 : 0) : (port.side==1 ? 1 : 3);
}

int SideOfCliff(const CliffShape& shape,Point origin,Point cell)
{
    const auto start=InterfacePoint(At(shape.ports.front(),origin));
    const auto line=InterfacePoint(At(shape.ports.back(),origin))-start;
    const auto low=Direction[CliffOutward(shape.ports.front())];
    const auto offset=Point{2*cell.x,2*cell.y}-start;
    const auto cross=[](Point a,Point b) { return a.x*b.y-a.y*b.x; };
    const int side=cross(line,low)*cross(line,offset);
    return (side<0)-(side>0);
}

namespace
{
struct PortGroup {
    int first, last;
    std::array<CliffPort,2> ports;
    std::span<const std::pair<int,int>> trace{};
    NativeBeachApron beach{};
};

// Native editor ports measured in generator cell coordinates. Lifted from
// MicroCliffLinks in MapGenConnections.h. TMPs supply the effective frames.
constexpr PortGroup cliffPorts[]{
    {1,1,{{{{0,0},0,2},{{1,1},1,1}}}},
    {2,2,{{{{0,0},0,2},{{0,0},1,1}}}},
    {3,4,{{{{0,0},3,1},{{1,1},1,1}}}},
    {5,7,{{{{0,0},3,1},{{1,0},1,1}}}},
    {8,8,{{{{0,0},1,1},{{0,0},3,1}}}},
    {9,11,{{{{0,1},3,1},{{1,0},0,1}}}},
    {12,14,{{{{0,0},0,1},{{0,0},3,1}}}},
    {15,17,{{{{0,0},0,1},{{0,1},2,1}}}},
    {18,18,{{{{0,0},0,1},{{0,0},2,1}}}},
    {19,20,{{{{0,0},0,1},{{1,1},2,1}}}},
    {21,21,{{{{0,0},3,2},{{1,1},2,1}}}},
    {22,22,{{{{0,0},2,1},{{0,0},3,2}}}},
    {23,25,{{{{0,0},3,2},{{1,0},1,2}}}},
    {26,26,{{{{0,0},1,2},{{0,0},3,2}}}},
    {27,28,{{{{0,1},2,2},{{1,0},1,2}}}},
    {29,30,{{{{0,0},1,2},{{0,0},2,2}}}},
    {31,32,{{{{0,1},3,2},{{1,0},0,2}}}},
    {33,33,{{{{0,0},0,2},{{0,0},3,2}}}},
    {34,34,{{{{0,0},1,1},{{0,0},2,1}}}},
    {35,37,{{{{0,0},0,2},{{0,1},2,2}}}},
    {38,38,{{{{0,0},0,2},{{0,0},2,2}}}},
    {39,39,{{{{0,0},2,2},{{0,0},3,1}}}},
    {40,40,{{{{0,0},0,1},{{0,0},1,2}}}},
};

constexpr NativeCornerStyle CliffCornerStyle(int slot)
{
    switch (slot) {
    case 1: return {1,2};
    case 2: return {1,1};
    case 21: return {2,2};
    case 22: return {2,1};
    case 29: case 30: case 33: case 34: case 39: case 40: return {0,0,true};
    default: return {};
    }
}

// Ordinary ShorePieces from MicroShoreLinks. The mixed frame is on the
// wet side of the dry reference port, at the same datum.
constexpr PortGroup shorePorts[]{
    {1,3,{{{{0,0},3,1},{{1,0},1,1}}}},
    {4,4,{{{{0,0},3,1},{{0,0},1,1}}}},
    {5,5,{{{{0,0},3,1},{{1,1},1,1}}}},
    {6,6,{{{{0,1},3,1},{{1,0},1,1}}}},
    {7,8,{{{{0,0},3,1},{{0,0},0,1}}}},
    {9,11,{{{{0,0},0,1},{{0,1},2,1}}}},
    {12,12,{{{{0,0},0,1},{{0,0},2,1}}}},
    {13,13,{{{{1,0},0,1},{{0,1},2,1}}}},
    {14,14,{{{{0,0},0,1},{{1,1},2,1}}}},
    {15,16,{{{{0,1},2,1},{{0,1},3,2}}}},
    {17,19,{{{{0,1},3,2},{{1,1},1,2}}}},
    {20,20,{{{{0,1},3,2},{{0,1},1,2}}}},
    {21,21,{{{{0,2},3,2},{{1,1},1,2}}}},
    {22,22,{{{{0,1},3,2},{{1,2},1,2}}}},
    {23,24,{{{{1,1},1,2},{{1,1},2,2}}}},
    {25,27,{{{{1,0},0,2},{{1,1},2,2}}}},
    {28,28,{{{{1,0},0,2},{{1,0},2,2}}}},
    {29,29,{{{{1,0},0,2},{{2,1},2,2}}}},
    {30,30,{{{{2,0},0,2},{{1,1},2,2}}}},
    {31,32,{{{{1,0},0,2},{{1,0},1,1}}}},
    {33,34,{{{{0,1},2,1},{{1,0},1,1}}}},
    {35,36,{{{{0,0},0,1},{{1,1},1,2}}}},
    {37,38,{{{{0,1},3,2},{{1,0},0,2}}}},
    {39,40,{{{{0,0},3,1},{{1,1},2,2}}}},
};

using XY=std::pair<int,int>;
#include "../../MapGenerator/MapGenShoreLandmarkSamples.inl"

// Offsets from the TMP origin measured in the four reference placements.
constexpr Point shore41Minimum[]{{1,-1},{2,-1},{3,-1},{0,0},{-1,1},{-1,2},{-1,3}};
constexpr Point shore41Extension[]{{1,-2},{2,-2},{3,-2},{0,-1},{-1,0},{-2,1},{-2,2},{-2,3}};
constexpr Point shore42Minimum[]{{2,-1},{3,-1},{1,0},{4,0},{0,1},{1,1},{5,1},{6,1},{-1,2},{0,3},{0,4}};
constexpr Point shore42Extension[]{{1,-2},{2,-2},{3,-2},{0,-1},{1,-1},{4,-1},{-1,0},{0,0},
    {5,0},{6,0},{-2,1},{-1,1},{-2,2},{-1,3},{-1,4}};
constexpr PortGroup shoreLandmarkPorts[]{
    {41,41,{{{{0,3},2,1},{{4,1},0,1}}},temperateShore41,{shore41Minimum,shore41Extension}},
    {42,42,{{{{1,4},2,1},{{7,2},0,1}}},temperateShore42,{shore42Minimum,shore42Extension}},
};

std::string_view Trim(std::string_view text)
{
    constexpr std::string_view space=" \t\r\n";
    const auto start=text.find_first_not_of(space);
    if (start==text.npos) return {};
    return text.substr(start,text.find_last_not_of(space)-start+1);
}

std::string Lower(std::string_view text)
{
    std::string result(text);
    for (char& ch : result) if (ch>='A' && ch<='Z') ch=static_cast<char>(ch-'A'+'a');
    return result;
}

int Number(std::string_view text)
{
    int number=-1;
    const auto [end,error]=std::from_chars(text.data(),text.data()+text.size(),number);
    if (error!=std::errc{} || end!=text.data()+text.size() || number<0)
        throw std::runtime_error("invalid theater tile number");
    return number;
}

struct TileSet { int base=0, count=0; std::string prefix; };

struct TileFamilies {
    TileSet cliffs, flanks, treads, shores, water, beach, waterBridges, waterCliffs;
    std::array<TileSet,4> falls;
};

TileFamilies ReadTileFamilies(const std::filesystem::path& path,bool ramps,bool water)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open theater INI");
    std::map<int,TileSet> sets;
    std::string section, line;
    std::array<int,4> fallSets{-1,-1,-1,-1};
    int waterCliffs=-1;
    int cliffSet=-1, flankSet=-1, treadSet=-1;
    int shoreSet=-1, waterSet=-1, beachSet=-1, waterBridgeSet=-1;
    while (std::getline(input,line)) {
        const auto value=Trim(std::string_view(line).substr(0,line.find(';')));
        if (value.empty()) continue;
        if (value.front()=='[' && value.back()==']') {
            section=Lower(Trim(value.substr(1,value.size()-2)));
            continue;
        }
        const auto equal=value.find('=');
        if (equal==value.npos) continue;
        const auto key=Lower(Trim(value.substr(0,equal)));
        const auto data=Trim(value.substr(equal+1));
        if (section=="general") {
            constexpr std::string_view directions[]{"waterfalleast","waterfallwest","waterfallsouth","waterfallnorth"};
            for (int i=0; i<4; ++i) if (key==directions[i]) fallSets[i]=Number(data);
            if (key=="watercliffs") waterCliffs=Number(data);
            if (key=="cliffset") cliffSet=Number(data);
            if (key=="slopesetpieces") flankSet=Number(data);
            if (key=="rampbase") treadSet=Number(data);
            if (key=="shorepieces") shoreSet=Number(data);
            if (key=="waterset") waterSet=Number(data);
            if (key=="greentile") beachSet=Number(data);
            if (key=="waterbridge") waterBridgeSet=Number(data);
        }
        if (!section.starts_with("tileset")) continue;
        if (key=="tilesinset") sets[Number(std::string_view(section).substr(7))].count=Number(data);
        if (key=="filename") sets[Number(std::string_view(section).substr(7))].prefix=Lower(data);
    }
    int base=0;
    for (auto& [id,set] : sets) {
        set.base=base;
        base+=set.count;
    }
    const auto find = [&](int id,int minimum,const char* missing) {
        const auto found=sets.find(id);
        if (found==sets.end() || found->second.count<minimum || found->second.prefix.empty())
            throw std::runtime_error(missing);
        return found->second;
    };
    std::array<TileSet,4> falls{};
    for (int i=0; i<4; ++i) if (water && fallSets[i]>=0)
        falls[i]=find(fallSets[i],4,"missing waterfall templates");
    return {find(cliffSet,40,"theater must define 40 native CliffSet templates"),
        ramps ? find(flankSet,10,"theater must define ten native slope flank templates") : TileSet{},
        ramps ? find(treadSet,18,"theater must define the native ramp tread templates") : TileSet{},
        water ? find(shoreSet,42,"theater must define 42 native ShorePieces templates") : TileSet{},
        water ? find(waterSet,9,"theater must define the native water fill template") : TileSet{},
        water ? find(beachSet,1,"theater must define the native beach apron template") : TileSet{},
        water && waterBridgeSet>=0 ? find(waterBridgeSet,2,"theater must define both native WaterBridge templates") : TileSet{},
        water && waterCliffs>=0 ? find(waterCliffs,28,"missing water cliff templates") : TileSet{},falls};
}

std::string TemplateName(const TileSet& set,int slot)
{
    return set.prefix+(slot<10 ? "0" : "")+std::to_string(slot)+".tem";
}

std::vector<CliffFrame> ReadFrames(const std::filesystem::path& path,Point* imageSize=nullptr)
{
    std::ifstream input(path,std::ios::binary);
    const std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(input)),{});
    const auto readU32 = [&](std::size_t at) {
        if (at>bytes.size() || bytes.size()-at<4) throw std::runtime_error("truncated cliff TMP header");
        std::uint32_t result=0;
        for (int i=0; i<4; ++i) result|=static_cast<std::uint32_t>(bytes[at+i])<<(8*i);
        return result;
    };
    if (bytes.size()<16) throw std::runtime_error("missing or truncated cliff template "+path.filename().string());
    const std::uint32_t width=readU32(0), height=readU32(4);
    if (!width || !height || width>16 || height>16) throw std::runtime_error("invalid cliff TMP dimensions");
    if (imageSize) *imageSize={static_cast<int>(width),static_cast<int>(height)};
    std::vector<CliffFrame> result;
    for (std::uint32_t sub=0; sub<width*height; ++sub) {
        const std::size_t frame=readU32(16+4*sub);
        if (!frame) continue;
        if (frame>=bytes.size() || bytes.size()-frame<43) throw std::runtime_error("truncated cliff TMP frame");
        const auto elevation=bytes[frame+40], terrain=bytes[frame+41], slope=bytes[frame+42];
        if (elevation>4 || slope>20) throw std::runtime_error("unsupported terrain TMP elevation or slope");
        result.push_back({{static_cast<int>(sub%width),static_cast<int>(sub/width)},
            static_cast<std::uint8_t>(sub),elevation,slope,terrain});
    }
    if (result.empty()) throw std::runtime_error("cliff template has no effective frames");
    return result;
}

// Cap reference frames match the measured WaterfallCliffEnd and shore
// ports. The back-facing lip lies on the outer edge of its high frames.
void LoadWaterfalls(std::vector<JunctionShape>& shapes,const std::array<TileSet,4>& sets,
    const std::filesystem::path& tiles)
{
    for (int family=0; family<4; ++family) {
        const auto& set=sets[family];
        if (!set.count) continue;
        const bool horizontal=family>=2, front=family%2==0;
        const int depth=front ? 4 : 2, drop=horizontal ? (front ? 2 : 0) : (front ? 1 : 3);
        const auto at=[&](int u,int v) { return horizontal ? Point{u,v} : Point{v,u}; };
        std::array<std::vector<CliffFrame>,4> parts;
        for (int i=0; i<4; ++i) {
            Point size{};
            parts[i]=ReadFrames(tiles/TemplateName(set,i+1),&size);
            if (size!=at(i==1 ? 1 : 2,depth) || parts[i].size()!=static_cast<std::size_t>(size.x*size.y))
                throw std::runtime_error("incomplete waterfall template");
        }
        for (int width=4; width<=22; ++width) {
            JunctionShape shape{drop,width,depth,{},{}};
            const auto add=[&](int slot,int u) {
                for (const auto& frame : parts[slot]) {
                    const auto p=at(u,0)+frame.offset;
                    if (frame.slope || frame.elevation!=((horizontal ? p.y : p.x)<2 ? 4 : 0))
                        throw std::runtime_error("invalid waterfall frame height");
                    shape.frames.push_back({p,set.base+slot,frame.subTile,frame.elevation,frame.slope,false,frame.terrain});
                }
            };
            add(horizontal ? 0 : 3,0);
            int step=(width-4)%3==1 ? 1 : 2;
            for (int u=2; u<width-2; step=3-step) { add(step,u); u+=step; }
            add(horizontal ? 3 : 0,width-2);
            for (int u : {0,width-1}) {
                const int along=horizontal ? 1 : 2;
                shape.sockets.push_back({{at(u,front ? 1 : 0),u ? along : along^2,CliffSide(drop)},BoundaryFamily::Cliff,0});
                for (int v : {0,depth-1})
                    shape.sockets.push_back({{at(u,v),v ? (horizontal ? 2 : 1) : (horizontal ? 0 : 3),
                        CliffSide(u ? along^2 : along)},BoundaryFamily::Shore,(v==0)==front ? 4 : 0});
            }
            shapes.push_back(std::move(shape));
        }
    }
}

// W23/W28 are mirrored stepped connections. W26/W27 meet at a
// single vertex. Their three sockets use the template's dry reference cells.
void LoadTransitions(std::vector<JunctionShape>& catalog,const TileFamilies& sets,const std::filesystem::path& tiles)
{
    for (const bool back : {false,true}) for (const bool vertical : {false,true}) for (const bool leading : {false,true}) {
        const auto& set=back ? sets.cliffs : sets.waterCliffs;
        const int slot=back ? (vertical ? 35 : 25) : vertical ? (leading ? 28 : 27) : (leading ? 23 : 26);
        const auto xy=[&](int u,int v) { return vertical ? Point{v,u} : Point{u,v}; };
        const auto dir=[&](int d) { return vertical ? 3-d : d; };
        const auto port=[&](int u,int v,int facing,int outward) {
            return CliffPort{xy(u,v),dir(facing),CliffSide(dir(outward))};
        };
        // In 涉水悬崖第二步示例 the bank ends against the high frame
        // of a two-cell rear wall. The two cliff ports continue straight.
        const int dry=leading ? 0 : 1;
        JunctionShape shape=back ? JunctionShape{dir(0),2,1,{},{
            {port(dry,0,leading ? 3 : 1,0),BoundaryFamily::Cliff,0},
            {port(1-dry,0,leading ? 1 : 3,0),BoundaryFamily::WaterCliff,0},
            {port(dry,0,0,leading ? 1 : 3),BoundaryFamily::Shore,0}},
            xy(1,0),leading,std::array{0,1}} : JunctionShape{dir(2),2,leading ? 3 : 2,{},{
            {port(0,0,0,leading ? 3 : 1),BoundaryFamily::Cliff,0},
            {leading ? port(1,1,1,2) : port(0,0,3,2),BoundaryFamily::WaterCliff,0},
            {leading ? port(0,1,3,2) : port(1,0,1,2),BoundaryFamily::Shore,0}},
            xy(1,leading ? 2 : 1),leading,std::array{0,1}};
        for (const auto& frame : ReadFrames(tiles/TemplateName(set,slot))) {
            if (frame.slope || ((back || frame.elevation) && frame.elevation!=4))
                throw std::runtime_error("invalid transition frame");
            shape.frames.push_back({frame.offset,set.base+slot-1,frame.subTile,frame.elevation,frame.slope,false,frame.terrain});
        }
        for (const auto& socket : shape.sockets)
            if (std::ranges::find(shape.frames,socket.port.cell,&RampFrame::offset)==shape.frames.end())
                throw std::runtime_error("transition port outside its footprint");
        catalog.push_back(std::move(shape));
    }
}

struct RampFlank { Point at; int slot; };

RampShape StraightRamp(int outward,int lanes,const TileFamilies& sets,
    const std::array<std::vector<CliffFrame>,10>& frames)
{
    const int gap=3+lanes;
    std::vector<RampFlank> flanks;
    RampShape ramp{};
    switch (outward) {
    case 0:
        flanks={{{0,0},5},{{gap,0},6},{{gap+1,2},7}};
        ramp.ports={{{{0,2},3,2},{{gap+2,2},1,2}}};
        break;
    case 1:
        flanks={{{0,0},4},{{0,gap},3}};
        ramp.ports={{{{1,0},0,1},{{1,gap+2},2,1}}};
        break;
    case 2:
        flanks={{{0,0},1},{{gap,0},2}};
        ramp.ports={{{{gap+2,1},1,1},{{0,1},3,1}}};
        break;
    default:
        flanks={{{0,0},8},{{0,gap},9},{{2,gap+1},10}};
        ramp.ports={{{{2,gap+2},2,2},{{2,0},0,2}}};
        break;
    }
    for (const auto& flank : flanks) for (const auto& frame : frames[flank.slot-1])
        ramp.frames.push_back({flank.at+frame.offset,sets.flanks.base+flank.slot-1,
            frame.subTile,frame.elevation,frame.slope,true,frame.terrain});

    const bool alongY=outward%2==0, positive=outward==1 || outward==2;
    const int slope=1+(outward+1)%4;
    const auto local=[alongY](int along,int across) { return alongY ? Point{across,along} : Point{along,across}; };
    for (int across=3; across<gap; ++across) for (int along=0; along<4; ++along)
        ramp.frames.push_back({local(along,across),sets.treads.base+slope-1,0,
            static_cast<std::uint8_t>(positive ? 3-along : along),static_cast<std::uint8_t>(slope)});
    ramp.upperLanding=local(positive ? -1 : 4,2+lanes/2);
    ramp.lowerLanding=local(positive ? 4 : -1,2+lanes/2);
    ramp.lanes=lanes;
    return ramp;
}

void LoadWing(RampWing& wing,const std::array<std::vector<CliffFrame>,10>& frames,
    const TileFamilies& sets,Point port,int slot,int inner,Point innerOffset)
{
    const auto load=[&](int id,Point origin) {
        for (const auto& frame : frames[id-1]) {
            const auto offset=origin+frame.offset-port;
            if (id==inner && frame.elevation==2 && frame.slope>=1 && frame.slope<=4) wing.center=offset;
            wing.frames.push_back({offset,sets.flanks.base+id-1,frame.subTile,frame.elevation,frame.slope,true,frame.terrain});
        }
    };
    load(slot,{0,0});
    if (inner!=slot) load(inner,innerOffset);
}

void LoadShoreFrameFaces(std::span<CliffFrame> frames,Point size,const std::array<CliffPort,2>& ports)
{
    for (auto& frame : frames) {
        if (frame.terrain!=10) continue;
        for (int side=0; side<4; ++side) {
            const auto next=frame.offset+Direction[side];
            const bool onPerimeter=next.x<0 || next.y<0 || next.x>=size.x || next.y>=size.y;
            const bool facesPort=side==CliffOutward(ports[0]) || side==CliffOutward(ports[1]);
            const auto along=Direction[(side+1)%4];
            const bool wetNeighbor=std::ranges::any_of(frames,[&](const CliffFrame& part) {
                return WetShoreFrame(part) && (part.offset==frame.offset+along || part.offset==frame.offset-along);
            });
            if (!(onPerimeter && facesPort && wetNeighbor)) frame.dryNeighborFaces|=1u<<side;
        }
    }
}
}

CliffRules CliffRules::Load(const std::filesystem::path& theaterIni,const std::filesystem::path& tiles,
    bool ramps,bool water,bool junctions)
{
    const auto sets=ReadTileFamilies(theaterIni,ramps,water);
    CliffRules rules;
    const auto loadPieces=[&](const auto& groups,const TileSet& set,BoundaryFamily family,
        std::optional<NativeAnchorPreference> anchorPreference={}) {
        const bool shore=family==BoundaryFamily::Shore;
        const int catalog=static_cast<int>(family);
        const auto first=rules.shapes_.size();
        for (const auto& group : groups) for (int slot=group.first; slot<=group.last; ++slot) {
            const auto tile=set.base+slot-1;
            const auto name=TemplateName(set,slot);
            Point size{};
            auto frames=ReadFrames(tiles/name,anchorPreference ? &size : nullptr);
            if (anchorPreference) LoadShoreFrameFaces(frames,size,group.ports);
            if (std::ranges::any_of(frames,[&](const auto& frame) {
                if (frame.slope) return true;
                if (shore) return frame.elevation!=0 || (!WetShoreFrame(frame) && frame.terrain!=14);
                return frame.elevation!=0 && frame.elevation!=4;
            })) throw std::runtime_error("invalid native boundary TMP frame in "+name);
            for (const auto& port : group.ports) if (std::none_of(frames.begin(),frames.end(),[&](const auto& frame) {
                return frame.offset==port.cell;
            })) throw std::runtime_error("native boundary port has no effective frame in "+name);

            const auto same=std::find_if(rules.shapes_.begin()+first,rules.shapes_.end(),[&](const auto& shape) {
                return shape.ports==group.ports && shape.frames==frames;
            });
            if (same!=rules.shapes_.end()) {
                same->tileVariants.push_back(tile);
                continue;
            }
            const auto index=rules.shapes_.size();
            if (anchorPreference) rules.windowAnchors_[catalog].push_back(index);
            else for (int entry=0; entry<2; ++entry) {
                rules.entering_[catalog][PortIndex(group.ports[entry])].push_back({index,entry});
                rules.leaving_[catalog][PortIndex(group.ports[entry^1])].push_back({index,entry});
            }
            const auto& [entry,exit]=group.ports;
            const auto delta=exit.cell-entry.cell;
            const int sideways=entry.facing%2 ? delta.y : delta.x;
            const bool lateralOffset=shore && entry.facing==(exit.facing^2) && entry.side==exit.side && std::abs(sideways)==1;
            std::vector<Point> nativeTrace;
            for (const auto& [x,y] : group.trace) nativeTrace.push_back({x,y});
            if (!nativeTrace.empty()) {
                if (nativeTrace.back()==InterfacePoint(entry)) std::ranges::reverse(nativeTrace);
                if (nativeTrace.front()!=InterfacePoint(entry) || nativeTrace.back()!=InterfacePoint(exit))
                    throw std::runtime_error("native trace endpoints disagree with tile ports in "+name);
            }
            rules.shapes_.push_back({group.ports,std::move(frames),{tile},anchorPreference,lateralOffset,
                std::move(nativeTrace),shore ? NativeCornerStyle{} : CliffCornerStyle(slot),group.beach,family});
        }
    };
    loadPieces(cliffPorts,sets.cliffs,BoundaryFamily::Cliff);
    if (water) {
        if (junctions) LoadWaterfalls(rules.waterfalls_,sets.falls,tiles);
        if (junctions && sets.waterCliffs.count) {
            LoadTransitions(rules.transitions_,sets,tiles);
            // The rear wall has no water-specific artwork. Its neutral
            // ports continue both families through the same catalog search.
            const auto front=std::ranges::find(cliffPorts,23,&PortGroup::first);
            loadPieces(std::span(std::begin(cliffPorts),front),sets.waterCliffs,BoundaryFamily::WaterCliff);
            loadPieces(std::span(front,std::end(cliffPorts)),sets.cliffs,BoundaryFamily::WaterCliff);
        }
        loadPieces(shorePorts,sets.shores,BoundaryFamily::Shore);
        loadPieces(shoreLandmarkPorts,sets.shores,BoundaryFamily::Shore,NativeAnchorPreference{45,60});
        const auto fill=ReadFrames(tiles/TemplateName(sets.water,9));
        if (fill.size()!=1 || fill.front()!=CliffFrame{{0,0},0,0,0,9})
            throw std::runtime_error("invalid native water fill template");
        rules.waterTile_=sets.water.base+8;
        const auto beach=ReadFrames(tiles/TemplateName(sets.beach,1));
        if (beach.size()!=1 || beach.front()!=CliffFrame{{0,0},0,0,0,14})
            throw std::runtime_error("invalid native beach apron template");
        rules.beachTile_=sets.beach.base;
        if (sets.waterBridges.count) {
            const auto bank=[](CliffPort entry,CliffPort exit) { return std::array{entry,exit}; };
            std::array<WaterBridgeShape,2> bridges{{
                {sets.waterBridges.base,{0,1},{1,0},{bank({{1,0},1,1},{{0,0},3,1}),bank({{0,3},3,2},{{1,3},1,2})},{}},
                {sets.waterBridges.base+1,{1,0},{0,1},{bank({{0,0},0,1},{{0,1},2,1}),bank({{3,1},2,2},{{3,0},0,2})},{}}
            }};
            for (std::size_t i=0; i<bridges.size(); ++i) {
                auto& shape=bridges[i];
                shape.frames=ReadFrames(tiles/TemplateName(sets.waterBridges,static_cast<int>(i)+1));
                if (shape.frames.size()!=8 || std::ranges::any_of(shape.frames,[](const CliffFrame& frame) {
                    return frame.elevation || frame.slope || frame.terrain!=14;
                })) throw std::runtime_error("invalid native WaterBridge footprint");
                rules.waterBridges_.push_back(std::move(shape));
            }
        }
    }
    if (ramps) {
        std::array<std::vector<CliffFrame>,10> flanks;
        for (int slot=1; slot<=10; ++slot) flanks[slot-1]=ReadFrames(tiles/TemplateName(sets.flanks,slot));
        for (int slot=1; slot<=18; ++slot) {
            const auto tread=ReadFrames(tiles/TemplateName(sets.treads,slot));
            if (tread.size()!=1 || tread.front().offset!=Point{0,0} || tread.front().elevation!=0 || tread.front().slope!=slot)
                throw std::runtime_error("invalid native ramp tread TMP");
        }
        rules.treadBase_=sets.treads.base;
        struct WingDef { CliffPort port; int slot, inner; Point innerOffset; };
        constexpr WingDef catalogue[]{
            {{{0,1},3,1},1,1,{}}, {{{2,1},1,1},2,2,{}},
            {{{1,2},2,1},3,3,{}}, {{{1,0},0,1},4,4,{}},
            {{{0,2},3,2},5,5,{}}, {{{1,0},1,2},7,6,{-1,-2}},
            {{{2,0},0,2},8,8,{}}, {{{0,1},2,2},10,9,{-2,-1}}
        };
        for (const auto& entry : catalogue)
            LoadWing(rules.wings_[PortIndex(entry.port)],flanks,sets,entry.port.cell,entry.slot,entry.inner,entry.innerOffset);
        for (int outward=0; outward<4; ++outward)
            for (int lanes=0; lanes<=9; ++lanes) rules.ramps_[outward].push_back(StraightRamp(outward,lanes,sets,flanks));
    }
    return rules;
}
}
