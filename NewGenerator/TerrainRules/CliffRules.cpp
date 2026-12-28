#include "CliffRules.h"
#include "../../MapGenerator/MapGenBridgeTiles.h"
#include "../../MapGenerator/MapGenHighwayGeometry.h"
#include "../../MapGenerator/MapGenRoadConnections.h"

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
    std::optional<Point> center{};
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
    TileSet cliffs, flanks, treads, shores, water, beach, transitions, waterBridges, waterCliffs;
    std::array<TileSet,4> falls;
    TileSet highways,highwayEnds,trailBends,trailStraights,trailJoints,highwaySlopes,trailSlopes,bridgeHeads,woodHeads;
    std::array<TileSet,8> covers;
    TileSet miscPave,clear;
};

TileFamilies ReadTileFamilies(const std::filesystem::path& path,bool ramps,bool water,PathMaterials materials)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open theater INI");
    std::map<int,TileSet> sets;
    std::string section, line;
    std::array<int,4> fallSets{-1,-1,-1,-1};
    std::array<int,8> coverIds{-1,-1,-1,-1,-1,-1,-1,-1};
    int waterCliffs=-1, paved=-1, ends=-1, bends=-1, straights=-1, joints=-1;
    int highwaySlopes=-1,trailSlopes=-1,bridgeHeads=-1,woodHeads=-1;
    int cliffSet=-1, flankSet=-1, treadSet=-1, miscPave=-1;
    int shoreSet=-1, waterSet=-1, beachSet=-1, transitionSet=-1, waterBridgeSet=-1;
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
            constexpr std::string_view covers[]{"roughtile","cleartoroughlat","sandtile","cleartosandlat",
                "greentile","cleartogreenlat","pavetile","cleartopavelat"};
            for (int i=0;i<8;++i) if (key==covers[i]) coverIds[i]=Number(data);
            if (key=="miscpavetile") miscPave=Number(data);
            if (key=="pavedroadslopes") highwaySlopes=Number(data);
            if (key=="dirtroadslopes") trailSlopes=Number(data);
            if (key=="woodbridgeset") woodHeads=Number(data);
            if (key=="bridgeset") bridgeHeads=Number(data);
            if (key=="pavedroads") paved=Number(data);
            if (key=="pavedroadends") ends=Number(data);
            if (key=="dirtroadjunction") joints=Number(data);
            if (key=="dirtroadcurve") bends=Number(data);
            if (key=="dirtroadstraight") straights=Number(data);
            if (key=="watercliffs") waterCliffs=Number(data);
            if (key=="cliffset") cliffSet=Number(data);
            if (key=="slopesetpieces") flankSet=Number(data);
            if (key=="rampbase") treadSet=Number(data);
            if (key=="shorepieces") shoreSet=Number(data);
            if (key=="waterset") waterSet=Number(data);
            if (key=="cleartogreenlat") transitionSet=Number(data);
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
    std::array<TileSet,8> covers{};
    for (int i=0;i<8;++i) if (sets.contains(coverIds[i])) covers[i]=sets.at(coverIds[i]);
    return {find(cliffSet,40,"theater must define 40 native CliffSet templates"),
        ramps ? find(flankSet,10,"theater must define ten native slope flank templates") : TileSet{},
        ramps ? find(treadSet,18,"theater must define the native ramp tread templates") : TileSet{},
        water ? find(shoreSet,42,"theater must define 42 native ShorePieces templates") : TileSet{},
        water ? find(waterSet,9,"theater must define the native water fill template") : TileSet{},
        water ? find(beachSet,1,"theater must define the native beach apron template") : TileSet{},
        water && sets.contains(transitionSet) ? sets.at(transitionSet) : TileSet{},
        water && waterBridgeSet>=0 ? find(waterBridgeSet,2,"theater must define both native WaterBridge templates") : TileSet{},
        water && waterCliffs>=0 ? find(waterCliffs,28,"missing water cliff templates") : TileSet{},falls,
        materials.highway ? find(paved,1,"missing PavedRoads") : TileSet{},
        materials.highway ? find(ends,1,"missing PavedRoadEnds") : TileSet{},
        materials.trail ? find(bends,1,"missing DirtRoadCurve") : TileSet{},
        materials.trail ? find(straights,1,"missing DirtRoadStraight") : TileSet{},
        materials.trail ? find(joints,1,"missing DirtRoadJunction") : TileSet{},
        ramps && materials.highway ? find(highwaySlopes,4,"missing PavedRoadSlopes") : TileSet{},
        ramps && materials.trail ? find(trailSlopes,8,"missing DirtRoadSlopes") : TileSet{},
        materials.highway && bridgeHeads>=0 ? find(bridgeHeads,6,"missing BridgeSet") : TileSet{},
        materials.trail && woodHeads>=0 ? find(woodHeads,6,"missing WoodBridgeSet") : TileSet{},covers,
        sets.contains(miscPave) ? sets.at(miscPave) : TileSet{},sets.contains(0) ? sets.at(0) : TileSet{}};
}

std::string TemplateName(const TileSet& set,int slot)
{
    return set.prefix+(slot<10 ? "0" : "")+std::to_string(slot)+".tem";
}

std::vector<CliffFrame> ReadFrames(const std::filesystem::path& path,Point* imageSize,const auto& radar)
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
        if (bytes.size()-frame>=49) radar(int(sub),bytes.data()+frame+43);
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
    const auto& read)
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
            parts[i]=read(set,i+1,&size);
            if (size!=at(i==1 ? 1 : 2,depth) || parts[i].size()!=static_cast<std::size_t>(size.x*size.y))
                throw std::runtime_error("incomplete waterfall template");
        }
        for (int width=MinimumDropChannel+2; width<=MaximumDropChannel+2; ++width) {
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
            // For a rear drop the lower face is one row outside the art.
            for (int u=1; u<width-1; ++u) for (int v=front ? 0 : -1; v<depth; ++v)
                shape.channel.insert(at(u,v));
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
void LoadTransitions(std::vector<JunctionShape>& catalog,const TileFamilies& sets,const auto& read)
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
        for (const auto& frame : read(set,slot)) {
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

// Native slope art is one transverse row. The ordinary flank template
// determines every rise, tread position and wing. Only its surface changes.
RampShape WithPassage(RampShape ramp,int tile,std::span<const CliffFrame> row,PathMouth lower,PathMouth upper)
{
    const auto down=Direction[lower.seam.facing];
    if (upper.seam.facing!=(lower.seam.facing^2) || lower.seam.cell!=upper.seam.cell)
        throw std::runtime_error("invalid native grade sockets");
    const auto first=std::ranges::find_if(ramp.frames,[](const auto& f) { return !f.wing && !f.elevation; });
    if (first==ramp.frames.end()) throw std::runtime_error("missing native grade surface");
    const auto base=first->offset;
    lower.seam.cell=base+lower.seam.cell;
    ramp.lowerLanding=lower.seam.cell+down;
    PathFixture image{tile,{lower},{},{}};
    for (auto& frame : ramp.frames) if (!frame.wing) {
        const auto offset=frame.offset-base+Point{down.x*frame.elevation,down.y*frame.elevation};
        const auto part=std::ranges::find(row,offset,&CliffFrame::offset);
        if (part==row.end() || part->slope!=frame.slope || part->elevation || (part->terrain!=11 && part->terrain!=12))
            throw std::runtime_error("native grade does not fit its tread");
        frame.tile=tile;
        frame.subTile=part->subTile;
        frame.terrain=part->terrain;
        image.frames.push_back({frame.offset,frame.subTile,frame.elevation,frame.slope,frame.terrain});
        ramp.reserve.push_back(frame.offset);
        const auto height=frame.elevation+1;
        if (height>upper.elevation) {
            upper.elevation=height;
            upper.seam.cell=lower.seam.cell-Point{down.x*frame.elevation,down.y*frame.elevation};
        }
    }
    ramp.upperLanding=upper.seam.cell-down;
    image.ports.push_back(upper);
    image.center=lower.seam.cell-Point{down.x*(upper.elevation/2),down.y*(upper.elevation/2)};
    ramp.passage=std::make_shared<const PathFixture>(std::move(image));
    for (const auto& frame : ramp.frames) {
        if (frame.wing) { ramp.reserve.push_back(frame.offset); continue; }
        if (frame.elevation && frame.elevation+1!=upper.elevation) continue;
        const auto landing=frame.elevation ? frame.offset-down : frame.offset+down;
        ramp.treadClearance.emplace_back(landing,frame.elevation ? upper.elevation : 0);
        ramp.reserve.push_back(landing);
    }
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

// In (x+y,x-y) coordinates the physical diamond is a rectangle.
// For any two visible mouth cells it contains their whole bounding
// rectangle. Find a chain of real frames inside that rectangle and
// bound its largest step. This handles clipping without assuming that
// the centreline itself stays in the map. No socket choices are made.
static std::optional<int> VisibleContactStep(const CliffShape& shape)
{
    const auto inside=[](int x,int a,int b) { return std::min(a,b)<=x && x<=std::max(a,b); };
    std::array<std::vector<Point>,2> ends;
    for (int i=0;i<2;++i) {
        const auto& port=shape.ports[i];
        const auto step=GridStep(port.facing);
        if (shape.portWidth>1 && step.x && step.y) return {};
        VisitCrossSection(port.cell,step,shape.portWidth,[&](Point p){ends[i].push_back(p);});
        for (auto p : ends[i])
            if (std::ranges::find(shape.frames,p,&CliffFrame::offset)==shape.frames.end()) return {};
    }
    // Two consecutive visible axial sections have aligned or
    // neighbouring lanes. A one-cell diagonal has a single mate.
    int bound=1;
    for (auto a : ends[0]) for (auto b : ends[1]) {
        std::vector<Point> pending,seen{a};
        for (const auto& f : shape.frames) {
            const auto p=f.offset;
            if (p!=a && inside(p.x+p.y,a.x+a.y,b.x+b.y) &&
                inside(p.x-p.y,a.x-a.y,b.x-b.y)) pending.push_back(p);
        }
        // Grow the connected component of a. Only advance through
        // a larger gap when the current bound cannot reach b.
        for (std::size_t i=0;seen.back()!=b;) {
            if (i==seen.size()) {
                ++bound;
                i=0;
            }
            const auto p=seen[i++];
            std::erase_if(pending,[&](Point q) {
                if (std::max(std::abs(p.x-q.x),std::abs(p.y-q.y))>bound) return false;
                seen.push_back(q);
                return true;
            });
            if (std::ranges::find(seen,b)!=seen.end()) break;
        }
    }
    return bound;
}

const PathProfile& CliffRules::Highway()
{
    static constexpr PathProfile profile{BoundaryFamily::Highway,"highway",MapGenHighways::HighwayWidth,4,true,GuideFit::Follow,MapGenHighways::CellsPerBend};
    return profile;
}

const PathProfile& CliffRules::Trail()
{
    static constexpr PathProfile profile{BoundaryFamily::Trail,"trail",1,8,false,GuideFit::Natural};
    return profile;
}

const PathProfile* CliffRules::Material(BoundaryFamily family)
{
    for (const auto* profile : {&Highway(),&Trail()})
        if (profile->family==family) return profile;
    return nullptr;
}

// A compact native seat is a preference when natural ramps compete for
// the same gap. PlanTrails evaluates every selected opening independently.
const RampShape* CliffRules::CompactTrailSeat(const RampShape& slope,int outward) const
{
    if (slope.passage || slope.turn || slope.stagger) return nullptr;
    const auto& grade=PathRamp(BoundaryFamily::Trail,outward);
    if (&slope!=&Ramps(outward).at(grade.lanes)) return nullptr;
    return &grade;
}

const RampShape& CliffRules::PathRamp(BoundaryFamily family,int outward) const
{
    const auto found=std::ranges::find_if(passages_,[&](const auto& shape) {
        const auto& lower=shape.passage->ports.front();
        return lower.family==family && lower.seam.facing==outward;
    });
    if (found==passages_.end()) throw std::runtime_error("no native grade for the requested interface");
    return *found;
}

CliffRules::PierArt CliffRules::DamagedPier(bool alongX,int tile) const
{
    const auto pier=BridgePier(alongX);
    if (pier.empty() || !tile) return {};
    const int offset=MapGenBridgeTiles::PavedPierOffset(alongX)+tile-pier.front().tile;
    const int side=MapGenBridgeTiles::PavedPierIntactSide(offset,alongX);
    if (side) for (const auto& art : supportImages_)
        if (!art.empty() && art.front().tile==tile) return {art,side};
    if (MapGenBridgeTiles::BrokenPavedPier(offset,alongX))
        return {WreckPier(alongX,offset-MapGenBridgeTiles::BrokenPavedPierOffset(alongX)),0};
    return {};
}

const PathFixture* CliffRules::DecodeFixture(int tile) const
{
    if (!tile) return nullptr;
    const auto found=std::ranges::find(fixtures_,tile,&PathFixture::tile);
    if (found!=fixtures_.end()) return &*found;
    for (const auto& road : retainedRoads_) if (road.tile==tile) return &road;
    for (const auto& ramp : passages_) if (ramp.passage->tile==tile) return &*ramp.passage;
    return nullptr;
}

const TrailComponent* CliffRules::DecodeTrailComponent(int tile) const
{
    const auto found=std::ranges::find(trailComponents_,tile,&TrailComponent::tile);
    return found==trailComponents_.end() ? nullptr : &*found;
}

const CliffShape* CliffRules::DecodeShape(int tile) const
{
    if (!tile) return nullptr;
    for (const auto& shape : shapes_)
        if (std::ranges::find(shape.tileVariants,tile)!=shape.tileVariants.end()) return &shape;
    return nullptr;
}

// A street can carry a building even though its tile is already owned
// by the road. A tread, deck or incident cliff is a separate structure.
bool CliffRules::BuildableRoad(int tile,int sub) const
{
    if (!tile || !Surface(tile,sub).BuildableGround()) return false;
    if (const auto* shape=DecodeShape(tile)) return Material(shape->family)!=nullptr;
    const auto* node=DecodeFixture(tile);
    return node && !node->IsGrade() && !node->IsSpan();
}

const CliffShape* CliffRules::DecodeGradeRow(int tile) const
{
    const auto found=gradeRows_.find(tile);
    return found==gradeRows_.end() ? nullptr : &found->second;
}

int CliffRules::GradedTile(int flat,int slope) const
{
    const auto found=gradedTiles_.find({flat,slope});
    return found!=gradedTiles_.end() ? found->second : slope ? -1 : flat;
}

NativeSurface CliffRules::Surface(int tile,int sub) const
{
    if (!tile && !sub) return {0,0};
    const auto it=surfaces_.find({tile,sub});
    return it==surfaces_.end() ? NativeSurface{} : it->second;
}

CliffBackRules CliffBackRules::Load(const std::filesystem::path& path)
{
    CliffBackRules result;
    std::ifstream stream(path);
    if (!stream) return result;
    // RulesClass starts at zero. A later [General] without the key
    // inherits the last explicit byte in the same rules file.
    result.enabled=false;
    struct Attributes { bool own=true,wall=false,mineral=false; };
    std::map<std::string,Attributes> attributes;
    std::vector<std::string> names;
    std::set<std::string> registered;
    std::string section;
    for (std::string line;std::getline(stream,line);) {
        const auto text=Trim(std::string_view(line).substr(0,line.find(';')));
        if (text.empty()) continue;
        if (text.front()=='[' && text.back()==']') {
            section=Lower(Trim(text.substr(1,text.size()-2)));
            continue;
        }
        const auto split=text.find('=');
        if (split==text.npos) continue;
        const auto key=Lower(Trim(text.substr(0,split)));
        const auto value=Trim(text.substr(split+1));
        if (section=="general" && key=="cliffbackimpassability") {
            int mode=0;
            if (std::from_chars(value.data(),value.data()+value.size(),mode).ec==std::errc{})
                result.enabled=static_cast<std::uint8_t>(mode)==2;
        } else if (section=="overlaytypes" && !value.empty()) {
            // Indices are registration order, including gaps in the INI keys.
            const auto name=Lower(value);
            if (registered.insert(name).second) names.push_back(name);
        } else if (key=="nousetilelandtype" || key=="land" || key=="tiberium") {
            const auto word=Lower(value);
            const bool on=word=="yes" || word=="true" || word=="1";
            auto& entry=attributes[section];
            if (key=="nousetilelandtype") entry.own=on;
            if (key=="land") entry.wall=word=="wall" || word=="railroad";
            if (key=="tiberium") entry.mineral=on;
        }
    }
    for (std::size_t i=0;i<names.size() && i<255;++i) {
        const auto& a=attributes[names[i]];
        result.overlays[i]=(a.own || a.wall) ? Overlay::OwnLand : a.mineral ? Overlay::Mineral : Overlay::Tile;
    }
    return result;
}

CliffRules CliffRules::Load(const std::filesystem::path& theaterIni,const std::filesystem::path& tiles,
    bool ramps,bool water,bool junctions,PathMaterials materials)
{
    const auto sets=ReadTileFamilies(theaterIni,ramps,water,materials);
    CliffRules rules;
    rules.backs_=CliffBackRules::Load(theaterIni.parent_path()/"rulesmd.ini");
    const auto read=[&](const TileSet& set,int slot,Point* size=nullptr) {
        auto frames=ReadFrames(tiles/TemplateName(set,slot),size,[&](int sub,const auto* rgb) {
            std::copy_n(rgb,6,rules.radar_[{set.base+slot-1,sub}].begin());
        });
        for (const auto& f : frames)
            rules.surfaces_[{set.base+slot-1,f.subTile}]={f.terrain,f.slope};
        return frames;
    };
    if (sets.clear.count && std::filesystem::is_regular_file(tiles/TemplateName(sets.clear,1)))
        ReadFrames(tiles/TemplateName(sets.clear,1),nullptr,[&](int sub,const auto* rgb) {
            std::copy_n(rgb,6,rules.radar_[{0,sub}].begin());
        });
    const auto flatFloor=[&](const TileSet& group,int slot) {
        if (!std::filesystem::is_regular_file(tiles/TemplateName(group,slot))) return false;
        const auto frames=read(group,slot);
        if (frames.size()!=1) return false;
        const auto& frame=frames.front();
        return !frame.subTile && !frame.elevation && !frame.slope && NativeSurface{frame.terrain,0}.Wheel();
    };
    for (int i=0;i<4;++i) {
        const auto& plain=sets.covers[i*2];
        const auto& lat=sets.covers[i*2+1];
        if (plain.count<1 || lat.count<16) continue;
        bool enabled=flatFloor(plain,1);
        for (int mask=1;enabled && mask<16;++mask) enabled=flatFloor(lat,mask+1);
        if (!enabled) continue;
        auto& style=rules.styles_[i+1];
        style={plain.base,lat.base};
        // The editor can explicitly paint LAT slot 1. Automatic smoothing
        // uses the plain image for mask zero, so it was not read above.
        if (flatFloor(lat,1)) rules.flatTransitions_.insert(lat.base);
        style.buildable=true;
        for (int mask=0;mask<16;++mask) {
            const int tile=style.Tile(mask);
            rules.flatTransitions_.insert(tile);
            style.buildable&=rules.Surface(tile,0).BuildableGround();
        }
    }
    // Use a theater's real ground material. A transition to clear at any
    // edge of the patch would close the route again on export.
    for (const auto material : {Cover::Gravel,Cover::Beach,Cover::Pavement,Cover::Dark}) {
        const auto& style=rules.Style(material);
        if (!style.Active() || !style.buildable) continue;
        bool open=true;
        for (int mask=0;mask<16;++mask) {
            const auto tile=rules.Surface(style.Tile(mask),0);
            open&=tile.Wheel() && !CliffBackRules::Susceptible(tile.terrain);
        }
        if (open) { rules.backAccessTile_=style.plain; break; }
    }
    // MiscPaveTile's first image (Pave01 in temperate) has no LAT.
    // Only consult it when no ordinary material preserves the passage.
    const auto& reserve=sets.miscPave;
    if (!rules.backAccessTile_ && reserve.count>0 && !reserve.prefix.empty() && flatFloor(reserve,1)) {
        const auto tile=rules.Surface(reserve.base,0);
        if (tile.BuildableGround() && !CliffBackRules::Susceptible(tile.terrain)) {
            rules.backAccessTile_=reserve.base;
            rules.flatTransitions_.insert(reserve.base);
        }
    }
    const auto detail=[&](DetailImage::Kind kind,const TileSet& set,int slot) {
        if (slot>set.count || !std::filesystem::is_regular_file(tiles/TemplateName(set,slot))) return;
        DetailImage image{kind,slot,set.base+slot-1,{},{}};
        image.frames=read(set,slot,&image.size);
        // Decorative dry tracks may mix Clear and Road within one image.
        // Neither has a socket. A reef is solid for ships on every frame.
        for (const auto& f : image.frames) if (f.elevation || f.slope ||
            (kind==DetailImage::Reef ? f.terrain!=15 : !NativeSurface{f.terrain,0}.Wheel()))
            throw std::runtime_error("incompatible decorative TMP "+TemplateName(set,slot));
        rules.details_.push_back(std::move(image));
    };
    const auto loadPieces=[&](const auto& groups,const TileSet& set,BoundaryFamily family,
        std::optional<NativeAnchorPreference> anchorPreference={}) {
        const bool shore=family==BoundaryFamily::Shore;
        const auto* centered=Material(family);
        const int catalog=static_cast<int>(family);
        const auto first=rules.shapes_.size();
        for (const auto& group : groups) for (int slot=group.first; slot<=group.last; ++slot) {
            if (slot>set.count) throw std::runtime_error("missing declared native tile");
            const auto tile=set.base+slot-1;
            const auto name=TemplateName(set,slot);
            Point size{};
            auto frames=read(set,slot,anchorPreference ? &size : nullptr);
            if (anchorPreference) LoadShoreFrameFaces(frames,size,group.ports);
            if (std::ranges::any_of(frames,[&](const auto& frame) {
                if (frame.slope) return true;
                if (centered) return frame.elevation!=0;
                if (shore) return frame.elevation!=0 || (!WetShoreFrame(frame) && frame.terrain!=14);
                return frame.elevation!=0 && frame.elevation!=4;
            })) throw std::runtime_error("invalid native boundary TMP frame in "+name);
            for (const auto& port : group.ports) if (std::none_of(frames.begin(),frames.end(),[&](const auto& frame) {
                return frame.offset==port.cell;
            })) throw std::runtime_error("native boundary port has no effective frame in "+name);
            // An ordinary paved link must carry every lane on Road land.
            // PavedRoads also contains damaged art with sand or solid rock
            // across the carriageway. TMP terrain 11 and 12 map to Road
            // (MapGenRecalc.cpp, kLandTypeFromTerrainType).
            if (family==BoundaryFamily::Highway && !std::ranges::all_of(frames,[](const CliffFrame& frame) {
                return frame.terrain==11 || frame.terrain==12;
            })) {
                // A hand-placed damaged carriageway still terminates in
                // two real road sockets. Never offer it as new paving.
                if (group.ports[0].facing==(group.ports[1].facing^2))
                    rules.retainedRoads_.push_back({tile,{{group.ports[0],family},{group.ports[1],family}},frames});
                continue;
            }
            if (ramps && family==BoundaryFamily::Trail) {
                // A shelf inside a fixed grade can carry a one-row flat
                // cross-section or the complete footprint of a bend.
                const auto& [a,b]=group.ports;
                const auto u=GridStep(a.facing),v=GridStep(b.facing);
                const bool bend=a.facing!=(b.facing^2) && u.x*v.x+u.y*v.y<=0;
                if (a.cell==b.cell || bend)
                    rules.trailComponents_.push_back({tile,group.ports,frames,0});
            }
            const auto same=std::find_if(rules.shapes_.begin()+first,rules.shapes_.end(),[&](const auto& shape) {
                return shape.ports==group.ports && shape.frames==frames;
            });
            if (same!=rules.shapes_.end()) {
                same->tileVariants.push_back(tile);
                continue;
            }
            if (centered) for (const auto& port : group.ports) {
                const auto axis=GridStep(port.facing);
                const auto& other=group.ports[port==group.ports.front() ? 1 : 0];
                const auto out=GridStep(other.facing);
                const auto legs=GridLegLengths(port.cell,Point{}-axis,other.cell,out);
                if (legs && legs->first>=0 && legs->second>=0) {
                    auto [reach,inserted]=rules.turnReach_.try_emplace(std::tuple{family,axis,out},legs->first);
                    if (!inserted) reach->second=std::min(reach->second,legs->first);
                }
                auto [row,firstRow]=rules.crossSections_.try_emplace(std::pair{family,axis});
                if (firstRow) {
                    for (const auto& frame : frames) {
                        const auto d=frame.offset-port.cell;
                        if (d.x*axis.x+d.y*axis.y==0) row->second.push_back(d);
                    }
                } else std::erase_if(row->second,[&](Point d) {
                    return std::ranges::find(frames,port.cell+d,&CliffFrame::offset)==frames.end();
                });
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
            if (family==BoundaryFamily::Trail) {
                nativeTrace.push_back(InterfacePoint(entry));
                for (const auto& port : group.ports) {
                    const Point at{2*port.cell.x,2*port.cell.y};
                    if (nativeTrace.back()!=at) nativeTrace.push_back(at);
                }
                nativeTrace.push_back(InterfacePoint(exit));
            }
            if (group.center) {
                const auto center=*group.center;
                nativeTrace={InterfacePoint(entry),Point{2*center.x,2*center.y},InterfacePoint(exit)};
            }
            if (!nativeTrace.empty()) {
                if (nativeTrace.back()==InterfacePoint(entry)) std::ranges::reverse(nativeTrace);
                if (nativeTrace.front()!=InterfacePoint(entry) || nativeTrace.back()!=InterfacePoint(exit))
                    throw std::runtime_error("native trace endpoints disagree with tile ports in "+name);
            }
            const auto corner=shore || centered ? NativeCornerStyle{} : CliffCornerStyle(slot);
            rules.shapes_.push_back({group.ports,std::move(frames),{tile},anchorPreference,lateralOffset,
                std::move(nativeTrace),corner,group.beach,family,centered ? centered->lanes : 0});
        }
    };
    loadPieces(cliffPorts,sets.cliffs,BoundaryFamily::Cliff);
    if (water) {
        if (junctions) LoadWaterfalls(rules.waterfalls_,sets.falls,read);
        if (junctions && sets.waterCliffs.count) {
            LoadTransitions(rules.transitions_,sets,read);
            // W24 and W25 place the reference cell at the foot of
            // the corner. The cliff sockets coincide, while the bank
            // leaves from the next low cell on the water side.
            for (bool vertical : {false,true}) {
                const int slot=vertical ? 25 : 24;
                if (!std::filesystem::exists(tiles/TemplateName(sets.waterCliffs,slot))) continue;
                const auto dir=[&](int d){return vertical ? 3-d : d;};
                const Point side=vertical ? Point{1,0} : Point{0,1};
                JunctionShape joint{dir(2),1,3,{},{
                    {{{0,0},dir(0),1},BoundaryFamily::Cliff,0},
                    {{{0,0},dir(3),1},BoundaryFamily::WaterCliff,0},
                    {{side,dir(1),1},BoundaryFamily::Shore,0}},
                    {1,1},false,std::array{0,1}};
                for (const auto& frame : read(sets.waterCliffs,slot))
                    joint.frames.push_back({frame.offset,sets.waterCliffs.base+slot-1,frame.subTile,
                        frame.elevation,frame.slope,false,frame.terrain});
                if (joint.frames.size()==3 && std::ranges::all_of(joint.frames,[&](const auto& f){
                    return !f.elevation && !f.slope &&
                        (f.offset==Point{} || f.offset==side || f.offset==side+side);
                })) rules.lowTransitions_.push_back(std::move(joint));
            }
            // The rear wall has no water-specific artwork. Its neutral
            // ports continue both families through the same catalog search.
            const auto front=std::ranges::find(cliffPorts,23,&PortGroup::first);
            loadPieces(std::span(std::begin(cliffPorts),front),sets.waterCliffs,BoundaryFamily::WaterCliff);
            loadPieces(std::span(front,std::end(cliffPorts)),sets.cliffs,BoundaryFamily::WaterCliff);
        }
        loadPieces(shorePorts,sets.shores,BoundaryFamily::Shore);
        loadPieces(shoreLandmarkPorts,sets.shores,BoundaryFamily::Shore,NativeAnchorPreference{45,60});
        const auto fill=read(sets.water,9);
        if (fill.size()!=1 || fill.front()!=CliffFrame{{0,0},0,0,0,9})
            throw std::runtime_error("invalid native water fill template");
        rules.waterTile_=sets.water.base+8;
        for (int slot : {7,8,14}) detail(DetailImage::Reef,sets.water,slot);
        // Existing maps can use single-cell or multi-cell WaterSet variants.
        for (int slot=1; slot<=sets.water.count; ++slot) {
            const auto path=tiles/TemplateName(sets.water,slot);
            if (!std::filesystem::exists(path)) continue;
            Point size;
            auto frames=read(sets.water,slot,&size);
            for (const auto& f : frames)
                if (WetShoreFrame(f) && !f.elevation && !f.slope)
                    rules.waterFrames_.emplace(sets.water.base+slot-1,f.subTile);
            // Same WaterSet families as FA2's SmoothWater. A solid reef
            // or a partial TMP can never serve as navigable water.
            const int side=slot<=6 ? 2 : slot>=9 && slot<=13 ? 1 : 0;
            if (!side || size!=Point{side,side} || int(frames.size())!=side*side ||
                !std::ranges::all_of(frames,[](const auto& f){
                    return f.terrain==9 && !f.elevation && !f.slope;
                })) continue;
            rules.waterImages_[side-1].push_back({sets.water.base+slot-1,std::move(frames)});
        }
        const auto beach=read(sets.beach,1);
        if (beach.size()!=1 || beach.front()!=CliffFrame{{0,0},0,0,0,14})
            throw std::runtime_error("invalid native beach apron template");
        rules.beachTile_=sets.beach.base;
        // A finished map can carry LAT between the beach fill and clear land.
        // Only actual, level single-cell templates support a flat landing.
        for (int slot=1; slot<=sets.transitions.count; ++slot) {
            const auto path=tiles/TemplateName(sets.transitions,slot);
            if (!std::filesystem::exists(path)) continue;
            const auto frames=read(sets.transitions,slot);
            if (frames==beach) rules.flatTransitions_.insert(sets.transitions.base+slot-1);
        }
        if (sets.waterBridges.count) {
            const auto bank=[](CliffPort entry,CliffPort exit) { return std::array{entry,exit}; };
            std::array<WaterBridgeShape,2> bridges{{
                {sets.waterBridges.base,{0,1},{1,0},{bank({{1,0},1,1},{{0,0},3,1}),bank({{0,3},3,2},{{1,3},1,2})},{}},
                {sets.waterBridges.base+1,{1,0},{0,1},{bank({{0,0},0,1},{{0,1},2,1}),bank({{3,1},2,2},{{3,0},0,2})},{}}
            }};
            for (std::size_t i=0; i<bridges.size(); ++i) {
                auto& shape=bridges[i];
                shape.frames=read(sets.waterBridges,static_cast<int>(i)+1);
                if (shape.frames.size()!=8 || std::ranges::any_of(shape.frames,[](const CliffFrame& frame) {
                    return frame.elevation || frame.slope || frame.terrain!=14;
                })) throw std::runtime_error("invalid native WaterBridge footprint");
                rules.waterBridges_.push_back(std::move(shape));
            }
        }
    }
    // Heads are fixed native inserts. They never enter the ordinary shape catalogue.
    for (bool paved : {false,true}) {
        const auto& set=paved ? sets.bridgeHeads : sets.woodHeads;
        if (!set.count) continue;
        // Damaged one-sided supports and the wood set's extra pier
        // pictures may be restored from native fragments. They cannot
        // authorize a through lane on a new deck.
        for (int slot=7;slot<=std::min(set.count,16);++slot) {
            if (paved && (MapGenBridgeTiles::PavedPier(slot-1) ||
                MapGenBridgeTiles::BrokenPavedPier(slot-1,false) ||
                MapGenBridgeTiles::BrokenPavedPier(slot-1,true))) continue;
            if (!std::filesystem::exists(tiles/TemplateName(set,slot))) continue;
            auto& frames=rules.supportImages_.emplace_back();
            for (const auto& f : read(set,slot))
                frames.push_back({f.offset,set.base+slot-1,f.subTile,f.elevation,f.slope,false,f.terrain});
        }
        if (paved) for (bool alongX : {false,true}) {
            const int slot=MapGenBridgeTiles::PavedPierOffset(alongX)+1;
            if (slot>set.count) continue;
            for (const auto& frame : read(set,slot))
                rules.bridgePiers_[alongX].push_back({frame.offset,set.base+slot-1,frame.subTile,
                    frame.elevation,frame.slope,false,frame.terrain});
            for (int i=0;i<2;++i) {
                const int index=MapGenBridgeTiles::BrokenPavedPierOffset(alongX)+i;
                if (index>=set.count) continue;
                auto& broken=rules.wreckPiers_[alongX][i];
                for (const auto& f:read(set,index+1))
                    broken.push_back({f.offset,set.base+index,f.subTile,f.elevation,f.slope,false,f.terrain});
                if (!std::ranges::equal(broken,rules.bridgePiers_[alongX],{},&RampFrame::offset,&RampFrame::offset))
                    throw std::runtime_error("broken pier footprint differs from intact pier");
            }
        }
        for (const auto head : MapGenWoodBridges::Heads) {
            BridgeHeadShape shape{head,paved,{}};
            for (const auto& frame : read(set,head.slot))
                shape.frames.push_back({frame.offset,set.base+head.slot-1,frame.subTile,
                    frame.elevation,frame.slope,false,frame.terrain});
            if (shape.frames.empty()) throw std::runtime_error("empty bridge head template");
            for (const auto& frame : shape.frames) {
                if (MapGenBridgeTiles::WetHeadChannelFrame(head.slot,frame.offset.x,frame.offset.y,frame.elevation))
                    rules.waterFrames_.emplace(frame.tile,frame.subTile);
                if (shape.NeutralBank() && !frame.elevation)
                    rules.neutralFrames_.emplace(frame.tile,frame.subTile);
            }
            rules.bridgeHeads_.push_back(std::move(shape));
        }
    }
    const auto loadFixture=[&](const TileSet& set,int slot,std::vector<PathMouth> ports,
            std::optional<Point> center=std::nullopt) {
        if (slot<1 || slot>set.count) throw std::runtime_error("missing native path fixture");
        auto frames=read(set,slot);
        for (const auto& port : ports)
            if (std::ranges::find(frames,port.seam.cell,&CliffFrame::offset)==frames.end())
                throw std::runtime_error("missing path fixture mouth");
        if (std::ranges::any_of(frames,[](const CliffFrame& f) { return f.slope || f.elevation; }))
            throw std::runtime_error("invalid flat path fixture");
        rules.fixtures_.push_back({set.base+slot-1,std::move(ports),std::move(frames),center});
    };
    if (materials.highway) {
        std::vector<PortGroup> groups;
        for (const auto& native : MapGenHighways::Pieces) {
            const auto port=[](MapGenHighways::Port p) {
                return CliffPort{{p.x,p.y},FacingFromOctant(p.direction),CliffPort::Center};
            };
            if (native.family==MapGenHighways::Family::End && native.roadCount==1)
                loadFixture(sets.highwayEnds,native.slot+1,{{port(native.road[0]),BoundaryFamily::Highway}});
            if (native.family==MapGenHighways::Family::Road && native.roadCount+native.trailCount>=3
                && (!native.trailCount || materials.trail)) {
                std::vector<PathMouth> mouths;
                for (int i=0; i<native.roadCount; ++i) mouths.push_back({port(native.road[i]),BoundaryFamily::Highway});
                for (int i=0; i<native.trailCount; ++i) mouths.push_back({port(native.trail[i]),BoundaryFamily::Trail});
                loadFixture(sets.highways,native.slot+1,std::move(mouths),Point{native.centerX,native.centerY});
            }
            if (native.family!=MapGenHighways::Family::Road || native.roadCount!=2 || native.trailCount) continue;
            // Two independently surveyed streets may end at the same
            // corner. Expose that turn as a fixed pair of native mouths.
            if (MapGenHighways::IsBend(native))
                loadFixture(sets.highways,native.slot+1,{{port(native.road[0]),BoundaryFamily::Highway},
                    {port(native.road[1]),BoundaryFamily::Highway}},Point{native.centerX,native.centerY});
            auto& group=groups.emplace_back(PortGroup{native.slot+1,native.slot+1,
                {port(native.road[0]),port(native.road[1])}});
            if (group.ports[0].facing!=(group.ports[1].facing^2))
                group.center=Point{native.centerX,native.centerY};
        }
        loadPieces(groups,sets.highways,BoundaryFamily::Highway);
    }
    if (materials.trail) {
        for (int slot : {16,33,49,66}) detail(DetailImage::TrailMark,sets.trailStraights,slot);
        const auto catalog=MapGenRoads::Catalogue(sets.trailBends.base,sets.trailStraights.base,-1,sets.trailJoints.base);
        for (const auto* set : {&sets.trailBends,&sets.trailStraights,&sets.trailJoints}) {
            std::vector<PortGroup> groups;
            for (const auto& art : catalog) {
                if (art.tile<set->base || art.tile>=set->base+set->count) continue;
                const auto port=[](MapGenRoads::Port p) {
                    return CliffPort{{p.x,p.y},FacingFromOctant(p.dir),CliffPort::Center};
                };
                const int slot=art.tile-set->base+1;
                if (rules.Detail(art.tile)) throw std::runtime_error("decorative track has native path ports");
                if (art.ports.size()==1 || art.ports.size()>=3) {
                    std::vector<PathMouth> mouths;
                    for (auto p : art.ports) mouths.push_back({port(p),BoundaryFamily::Trail});
                    loadFixture(*set,slot,std::move(mouths));
                }
                if (art.ports.size()==2) groups.push_back({slot,slot,{port(art.ports[0]),port(art.ports[1])}});
            }
            loadPieces(groups,*set,BoundaryFamily::Trail);
        }
    }
    if (ramps) {
        std::array<std::vector<CliffFrame>,10> flanks;
        for (int slot=1; slot<=10; ++slot) flanks[slot-1]=read(sets.flanks,slot);
        for (int slot=1; slot<=18; ++slot) {
            const auto tread=read(sets.treads,slot);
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
            for (int lanes=0; lanes<=CachedStraightRampLanes; ++lanes) rules.ramps_[outward].push_back(StraightRamp(outward,lanes,sets,flanks));
    }
    if (ramps) {
        const auto passage=[&](const TileSet& set,int slot,BoundaryFamily family,CliffPort a,CliffPort b,int rise) {
            if (rise) std::swap(a,b);
            const auto row=read(set,slot+1);
            // Only exchange images with the exact same sockets and effective
            // subcell coordinates. Keep the ordinary trace and slot order.
            for (const auto& flat : rules.shapes_) {
                if (flat.family!=family || flat.frames.size()!=row.size() ||
                    !((flat.ports[0]==a && flat.ports[1]==b) || (flat.ports[1]==a && flat.ports[0]==b))) continue;
                const int slope=row.front().slope;
                if (!slope || !std::ranges::all_of(row,[&](const CliffFrame& f) {
                    const auto at=std::ranges::find(flat.frames,f.offset,&CliffFrame::offset);
                    return at!=flat.frames.end() && at->subTile==f.subTile && !at->elevation && !at->slope &&
                        !f.elevation && f.slope==slope && (f.terrain==11 || f.terrain==12);
                })) continue;
                auto piece=flat;
                piece.frames=row;
                piece.tileVariants={set.base+slot};
                rules.gradeRows_.try_emplace(set.base+slot,std::move(piece));
                for (int tile : flat.tileVariants)
                    rules.gradedTiles_.try_emplace(std::pair{tile,slope},set.base+slot);
            }
            if (family==BoundaryFamily::Trail)
                rules.trailComponents_.push_back({set.base+slot,{a,b},row,1});
            const auto& shape=rules.Ramps(a.facing).at(row.size());
            rules.passages_.push_back(WithPassage(shape,set.base+slot,row,{a,family},{b,family}));
        };
        if (materials.highway) for (const auto& art : MapGenHighways::Pieces) {
            if (art.family!=MapGenHighways::Family::Slope) continue;
            const auto seam=[](MapGenHighways::Port p) {
                return CliffPort{{p.x,p.y},FacingFromOctant(p.direction),CliffPort::Center};
            };
            passage(sets.highwaySlopes,art.slot,BoundaryFamily::Highway,seam(art.road[0]),seam(art.road[1]),art.road[0].rise);
        }
        if (materials.trail) for (const auto& art : MapGenRoads::Catalogue(-1,-1,sets.trailSlopes.base)) {
            const auto seam=[](MapGenRoads::Port p) {
                return CliffPort{{p.x,p.y},FacingFromOctant(p.dir),CliffPort::Center};
            };
            passage(sets.trailSlopes,art.tile-sets.trailSlopes.base,BoundaryFamily::Trail,
                seam(art.ports[0]),seam(art.ports[1]),art.ports[0].z);
        }
        // A longer straight may be replaced by a sequence of single
        // images iff the sequence has the same external ports and exact
        // footprint. Staggered straights and sparse corners stay rigid.
        for (const auto& flat : rules.shapes_) {
            if (!Material(flat.family)) continue;
            auto [a,b]=flat.ports;
            if (a.facing>=4 || a.facing!=(b.facing^2) || a.cell==b.cell) continue;
            if (b.facing==0 || b.facing==3) std::swap(a,b);
            const auto along=GridStep(b.facing);
            const int length=1+(b.cell.x-a.cell.x)*along.x+(b.cell.y-a.cell.y)*along.y;
            if (length<=1 || At(a,{along.x*(length-1),along.y*(length-1)}).cell!=b.cell) continue;
            const int rise=along.x ? 1 : 2;
            for (const auto& unit : rules.shapes_) {
                if (unit.family!=flat.family || unit.frames.size()*length!=flat.frames.size()) continue;
                const int row=unit.tileVariants.front();
                if (rules.GradedTile(row,rise)<0 || rules.GradedTile(row,rise+2)<0) continue;
                // A previously classified longer straight cannot be a unit.
                if (unit.ports[0].cell!=unit.ports[1].cell || unit.ports[0].cell!=a.cell) continue;
                bool fits=true;
                for (int k=0; k<length; ++k) for (const auto& frame : unit.frames) {
                    const auto p=frame.offset+Point{k*along.x,k*along.y};
                    const auto f=std::ranges::find(flat.frames,p,&CliffFrame::offset);
                    if (f==flat.frames.end() || f->slope || f->elevation) fits=false;
                }
                if (!fits) continue;
                for (int tile : flat.tileVariants)
                    for (int slope : {0,rise,rise+2}) rules.gradedTiles_[{tile,slope}]=rules.GradedTile(row,slope);
                break;
            }
        }
    }
    std::array<bool,Families> measured{};
    for (const auto& shape : rules.shapes_) if (shape.portWidth) {
        const auto family=static_cast<int>(shape.family);
        auto& bound=rules.contactStep_[family];
        if (!measured[family]) bound=1;
        measured[family]=true;
        const auto step=VisibleContactStep(shape);
        if (bound && step) *bound=std::max(*bound,*step);
        else bound.reset();
    }
    return rules;
}
}
