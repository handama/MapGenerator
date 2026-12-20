#include "WaterPlan.h"
#include "GroundBridge.h"
#include "TerrainRules/BoundaryWindows.h"
#include <fstream>
#include "RiverCourse.h"
#include "FixedSpaceProjection.h"
#include "../MapGenerator/MapGenControls.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <map>
#include <random>
#include <stdexcept>

namespace NewGenerator
{
std::string_view LayoutName(WaterLayout layout)
{
    static constexpr std::array names{"inland","broad-lake","inlet","coastal","four-corners",
        "archipelago","continent","team-continent"};
    return names.at(static_cast<std::size_t>(layout));
}

namespace
{
using Spans=std::vector<RegionSpan>;
constexpr double MinStartingShare=.10,MaxStartingShare=.40;

struct Chord {
    Point a,b;
    int length=0;
};

Chord RiverValley(const HeightField& map,const PrimaryIsland& island,std::uint32_t seed)
{
    const auto rows=RegionInterior(island.rims,map.Extent());
    Chord best;
    int bestRank=0;
    for (bool alongX : {false,true}) {
        const auto chords=alongX ? rows : TransposeSpans(rows);
        for (const auto& s : chords) {
            const int length=s.past-s.first;
            if (length<46) continue;
            // Vary the preferred axis but keep both banks well inside the
            // mainland at the source. The discharge is extended into the sea.
            const int distance=std::abs(s.y-(alongX ? island.center.y : island.center.x));
            const int rank=length*4-distance+(CoordinateHash(0,alongX,seed)%41);
            if (rank<=bestRank) continue;
            const auto xy=[&](int u) { return alongX ? Point{u,s.y} : Point{s.y,u}; };
            const bool reverse=CoordinateHash(1,alongX,seed)&1;
            const int sign=reverse ? -1 : 1;
            const auto from=xy(reverse ? s.past-1-length/3 : s.first+length/3);
            const auto to=xy((reverse ? s.first : s.past-1)+sign*4);
            if (!map.Contains(to) || Covers(rows,to)) continue;
            best={from,to,length};
            bestRank=rank;
        }
    }
    return best;
}

// A residential spring drains toward open sea. This keeps the inner
// bays available for the paired bridge approaches. On a single mainland
// use the outer half of one sector so all the sources remain distinct.
Chord OutwardValley(const HeightField& map,const PrimaryIsland& island,bool shared,std::uint32_t seed)
{
    const auto& action=map.symmetry;
    const auto at=island.center;
    auto direction=at-action.center;
    if (shared) {
        if (action.Reflection()) {
            const auto p=action.center+Point{10,20};
            direction=p-action.Map(p);
        } else direction=Point{int(seed%101)-50,50};
    }
    const auto length=std::hypot(direction.x,direction.y);
    if (!length) return {};
    const auto rows=RegionInterior(island.rims,map.Extent());
    const auto sample=[&](int t) {
        return at+Point{int(std::lround(t*direction.x/length)),int(std::lround(t*direction.y/length))};
    };
    int end=0;
    while (Covers(rows,sample(end))) ++end;
    const int first=shared ? end/2 : end/5;
    if (end-first<16 || !map.Contains(sample(end+4))) return {};
    return {sample(first),sample(end+4),2*end};
}

void DrawSpringGroup(const HeightField& map,WaterPlan& plan,WaterBody& sea,int water,
    int area,std::uint32_t seed)
{
    const auto& action=map.symmetry;
    const bool shared=plan.primary.size()==1;
    const auto stride=plan.primary.size()/action.order;
    const auto& home=plan.primary.front();
    if (home.area<std::max(1900,(home.players+2)*area*3)) return;
    const auto key=CoordinateHash(0,0,seed^0x4d41494eu);
    const auto valley=OutwardValley(map,home,shared,key);
    if (!valley.length) return;
    const int width=std::clamp(5+water/13,5,std::max(5,valley.length/8));
    auto source=PlanSpringRiver(map,width,key,valley.a,valley.b);
    if (source.rims.size()!=1 || source.course.size()<16) return;
    // Publish a complete set only. No river may split off a peninsula,
    // reach a neighbouring island or lose its outlet during union.
    std::vector<WaterBody> tributaries;
    auto joined=sea.rims;
    for (int k=0;k<action.order;++k) {
        auto river=source;
        river.system=sea.system;
        for (auto& p : river.course) p=action.Map(p,k);
        for (auto& w : river.bankWidths) w.at=action.Map(w.at,k);
        river.rims.front()=action.Image(source.rims.front(),k);
        const auto& island=plan.primary[stride*k];
        if (!Covers(island.rims,river.course.front()) || !Covers(sea.seaBasins,river.course.back()) ||
            !Covers(river.rims,river.course.front()) || river.rims.front().Edges().empty()) return;
        joined=CombineRegionRims(joined,river.rims,RimOperation::Join,false);
        if (joined.size()!=sea.rims.size()) return;
        tributaries.push_back(std::move(river));
    }
    sea.rims=std::move(joined);
    for (std::size_t k=0;k<tributaries.size();++k) {
        auto& river=tributaries[k];
        if (!k) sea.course=river.course;
        else sea.joinedRivers.push_back(river.course);
        sea.bankWidths.insert(sea.bankWidths.end(),river.bankWidths.begin(),river.bankWidths.end());
        auto& island=plan.primary[stride*k];
        if (!island.spring) {
            island.spring=std::move(river);
            island.chord=valley.length;
        }
    }
}

// Keep the pre-union reaches for terrace construction. Dividing the union
// itself would also cut the open sea and possibly another island's outlet.
void DrawRivers(const HeightField& map,WaterPlan& plan,WaterBody& sea,int water,
    int area,std::uint32_t seed)
{
    if (water<12) return;
    if (map.symmetry.Enabled()) {
        DrawSpringGroup(map,plan,sea,water,area,seed);
        return;
    }
    std::vector<std::size_t> order(plan.primary.size());
    std::iota(order.begin(),order.end(),0);
    std::ranges::stable_sort(order,[&](auto a,auto b) { return plan.primary[a].area>plan.primary[b].area; });
    int remaining=water>=65 ? 2 : 1;
    for (auto i : order) {
        if (!remaining) break;
        auto& island=plan.primary[i];
        if (island.area<std::max(1900,(island.players+2)*area*3)) continue;
        const auto key=CoordinateHash(int(i),0,seed^0x4d41494eu);
        const auto valley=RiverValley(map,island,key);
        if (!valley.length) continue;
        const int width=std::clamp(5+water/13,5,std::max(5,valley.length/8));
        auto river=PlanSpringRiver(map,width,key,valley.a,valley.b);
        if (river.rims.size()!=1 || river.course.size()<16 ||
            !Covers(island.rims,river.course.front()) || !Covers(sea.seaBasins,river.course.back())) continue;
        auto united=CombineRegionRims(sea.rims,river.rims,RimOperation::Join,false);
        if (united.size()!=sea.rims.size()) continue; // the channel must end on its own coast
        river.system=sea.system;
        sea.rims=std::move(united);
        if (sea.course.empty()) sea.course=river.course;
        else sea.joinedRivers.push_back(river.course);
        sea.bankWidths.insert(sea.bankWidths.end(),river.bankWidths.begin(),river.bankWidths.end());
        island.spring=std::move(river);
        island.chord=valley.length;
        --remaining;
    }
}
}

int StartingEnvelope(int area)
{
    const int radius=MapGenControls::StartingPlotGrowRadius(area);
    return int(std::ceil(std::numbers::pi*radius*radius));
}

namespace
{
int IslandAllowance(int area)
{
    const int radius=MapGenControls::StartingPlotGrowRadius(area);
    return int(std::ceil(std::numbers::pi*radius*radius/MaxStartingShare));
}
}

// When the allocation cannot buy the normal surrounding land, keep a
// compact piece of that island available during relief selection. The disk
// describes a possible plateau-free area, not a base, route or tile mask.
// Its final location can move freely after roads, bridges and ramps.
std::vector<RegionSpan> WaterPlan::GrowthRoom(const MapDomain& map) const
{
    Spans clearings;
    if (primary.empty()) return clearings;
    for (const auto& site : approaches) {
        const int dx=site.a.x==site.b.x ? BankApproach::HalfWidth : BankApproach::Apron;
        const int dy=site.a.y==site.b.y ? BankApproach::HalfWidth : BankApproach::Apron;
        for (int y=site.a.y-dy;y<=site.b.y+dy;++y)
            clearings.push_back({y,site.a.x-dx,site.b.x+dx+1});
    }
    const auto radius=MapGenControls::StartingPlotGrowRadius(startArea);
    const int allowance=IslandAllowance(startArea);
    for (const auto& land : primary) {
        if (!land.players) continue;
        const auto interior=RegionInterior(land.rims,map.Extent());
        const auto channel=land.spring ? RegionInterior(land.spring->rims,map.Extent()) : Spans{};
        std::set<Point> floor;
        for (auto r : interior) for (int x=r.first;x<r.past;++x) {
            const Point p{x,r.y};
            if (map.InsideLocalSize(p,0) && !Covers(channel,p)) floor.insert(p);
        }
        // Distance to the exterior and to earlier clearings, computed
        // from these contours only. Never store levels on the draft.
        for (int a=0;a<land.players && !floor.empty();++a) {
            std::vector<Point> wave;
            std::map<Point,int> depth;
            for (auto p : floor) if (std::ranges::any_of(Direction,[&](Point d){return !floor.contains(p+d);})) {
                depth[p]=1;
                wave.push_back(p);
            }
            Point center=wave.front();
            for (std::size_t n=0;n<wave.size();++n) {
                const auto p=wave[n];
                if (depth[p]>depth[center]) center=p;
                for (auto d : Direction) if (floor.contains(p+d) && depth.try_emplace(p+d,depth[p]+1).second)
                    wave.push_back(p+d);
            }
            // An irregular island's gross area includes beach, overhangs
            // and narrow capes. Count only the room behind a full native
            // bank before deciding that no relief preference is needed.
            if (!a && std::ranges::count_if(wave,[&](Point p){return depth[p]>ShoreClearance;})
                >=land.players*allowance) break;
            const int r=std::min(radius,int(std::sqrt(double(floor.size())/(land.players-a)/std::numbers::pi)));
            for (int y=-r;y<=r;++y) {
                const int width=int(std::sqrt(r*r-y*y));
                const RegionSpan row{center.y+y,center.x-width,center.x+width+1};
                for (int x=row.first;x<row.past;++x) if (floor.erase({x,row.y}))
                    clearings.push_back({row.y,x,x+1});
            }
        }
    }
    return UnionRegionSpans(std::move(clearings));
}

WaterPlan PlanIslandSea(const HeightField& map,WaterLayout layout,int water,int players,int area,
    int connectivity,std::uint32_t seed)
{
    WaterPlan plan;
    plan.layout=layout;
    plan.startArea=area;
    plan.settlement=PlanSettlements(map,layout,players,area,connectivity,seed);
    const auto local=map.LocalSize();
    const int visible=(2*local.width-1)*local.height;
    const int minLand=(35*visible+99)/100, maxLand=55*visible/100;
    if (maxLand<minLand) throw std::runtime_error("not enough visible area to allocate islands");
    const auto draw=CoordinateHash(map.Width(),map.Height(),seed^0x49534c44u);
    // Allocate room for the whole grow radius (including the apron), not
    // just the final flat tiles. Shores, roads and level cuts take space on
    // each island independently. Keep the old global land fraction bounds.
    const int reserve=IslandAllowance(area);
    const int target=std::clamp(minLand+int(draw%(maxLand-minLand+1)),
        std::min(maxLand,players*reserve),maxLand);
    plan.primary=AllocateIslandSpace(map,plan.settlement,target,reserve,seed);
    if (map.symmetry.Enabled()) {
        auto& coasts=plan.settlement.coasts;
        auto& slots=plan.settlement.slots;
        if (layout==WaterLayout::TeamContinent && !slots.empty()) {
            // Preserve the team's relative preferences when its district
            // turns toward a usable common bridge axis. Transform the
            // representative 6x6 cores directly, including half-cell ties.
            const auto members=std::size_t(coasts.front().population);
            const auto shift=plan.primary.front().center-coasts.front().site;
            for (std::size_t j=0;j<members;++j) {
                const auto preference=slots[j].target+shift;
                for (auto i=j;i<slots.size();i+=members)
                    slots[i].target=map.symmetry.Plot(preference,int(i/members));
            }
        }
        for (std::size_t i=0;i<coasts.size();++i) coasts[i].site=plan.primary[i].center;
        if (layout==WaterLayout::Archipelago && plan.primary.size()>1) {
            const auto stride=coasts.size()/map.symmetry.order;
            for (auto& slot : slots) {
                const auto id=std::size_t(slot.island-1);
                slot.target=map.symmetry.Plot(coasts[id%stride].site,int(id/stride));
            }
        }
        if (plan.primary.size()>coasts.size())
            coasts.push_back({plan.primary.back().center,0,0,coasts.front().link});
    }
    std::vector<Contour> land;
    for (const auto& island : plan.primary)
        land.insert(land.end(),island.rims.begin(),island.rims.end());
    WaterBody ocean{};
    ocean.kind=WaterKind::Coast;
    ocean.rims=CombineRegionRims(MapRims(map),land,RimOperation::Subtract,false);
    ocean.seaBasins=ocean.rims;
    ocean.system=1;
    DrawRivers(map,plan,ocean,water,area,seed);
    if (!PlanBody(map,plan,std::move(ocean)))
        throw std::runtime_error("island coast leaves a disconnected sea or insufficient native shore space");
    plan.target=plan.area;
    plan.CheckConnections(map,"island sea is disconnected");
    plan.SurveyApproaches(map);
    return plan;
}

std::pair<int,int> SizeForStarts(bool islands,int count,int area,int water,std::uint32_t seed)
{
    std::mt19937 rng(seed^0x73697a65u);
    const auto share=std::uniform_real_distribution<double>(MinStartingShare,MaxStartingShare)(rng);
    const auto aspect=std::uniform_real_distribution<double>(.85,1.25)(rng);
    const double target=double(count)*area/share;
    const double land=islands ? .45 : 1.-MapGenControls::WaterFraction(water);
    double error=std::numeric_limits<double>::infinity();
    std::pair<int,int> selected;
    for (int width=12;width<=499;++width) for (int shift : {0,-1,1}) {
        const int height=int(std::lround((width-6)/aspect))+11+shift;
        if (height<12 || width+height>=512) continue;
        // Respect the minimum space for separated 6x6 bases including
        // native shores. A small requested plot cannot shrink the core.
        if (islands && std::min(width-6,height-11)<int(std::ceil(std::sqrt(count)*15))) continue;
        const double distance=std::abs(land*(2*(width-6)-1)*(height-11)-target);
        if (distance<error) { error=distance; selected={width,height}; }
    }
    return selected;
}
}

namespace NewGenerator
{
namespace
{
using BreakRows=std::optional<std::pair<int,int>>;
}

bool WaterPlan::ChangesIsland(std::span<const Point> line,int first,int last) const
{
    if (!independentCoasts) return false;
    const auto land=[&](int i,int step) {
        for (;i>=0 && i<int(line.size());i+=step)
            for (std::size_t j=0;j<primary.size();++j)
                if (Covers(primary[j].rims,line[i])) return settlement.coasts[j].link;
        return 0;
    };
    const auto a=land(first-1,-1),b=land(last+1,1);
    return a && b && a!=b;
}

BreakRows BridgeSpan::SeaGap(const MapDomain& map,const PathSurface& surface) const
{
    const auto& span=*this;
    using namespace MapGenWoodBridges;
    if (!span.elevated || !span.paved || span.exitSide>=0) return {};
    const int beginRow=span.DeckFirst(),past=span.DeckPast(),size=past-beginRow;
    const int preferred=std::max(DecorativeGapMinimum,size/4);
    // Use prefix counts, so looking for a centred continuous channel never
    // requires placing a trial deck. A pier owns its row and the low foot.
    std::vector<int> blocked(past+1);
    for (int i=beginRow;i<past;++i) {
        bool dry=std::ranges::any_of(span.piers,[&](int p) { return p==i || p+1==i; });
        for (int k=-1;k<=1;++k) {
            const auto at=span.At(i,k);
            dry|=!map.Contains(at) || !surface(at).waterOwner || surface(at).level!=span.Floor();
        }
        blocked[i+1]=blocked[i]+int(dry);
    }
    BreakRows result;
    std::pair<int,int> rank;
    for (int i=beginRow+DecorativeStubMinimum-1;i<past;++i) {
        if (i-beginRow>=MaxOverlayCells) break;
        for (int j=i+DecorativeGapMinimum+1;j<=past-DecorativeStubMinimum && j-i<=DecorativeGapMaximum+1;++j) {
            if (past-j>MaxOverlayCells || blocked[j+1]!=blocked[i]) continue;
            const auto fit=std::pair{std::abs(j-i-1-preferred),std::abs(i+j+1-beginRow-past)};
            if (!result || fit<rank) { result=std::pair{i,j}; rank=fit; }
        }
    }
    return result;
}

// The island partition fixes *which* decks must never connect. Settle
// the two exposed ends against the actual closed shore, before gameplay.
// Moving a tear within its span changes neither the deck nor the graph.
void PathBridges::BindSeaGaps(const MapDomain& map,const PathSurface& actual,
    const std::filesystem::path& directory)
{
    std::ofstream log;
    for (auto& link : spans) if (auto& span=link.span;span.scenic) {
        const auto gap=span.SeaGap(map,actual);
        if (!gap) throw std::runtime_error("permanent deck has no open sea at ("+
            std::to_string(span.first.x)+","+std::to_string(span.first.y)+")");
        if (!directory.empty()) {
            if (!log.is_open()) {
                log.exceptions(std::ios::failbit|std::ios::badbit);
                log.open(directory/"sea-gaps.tsv");
                log<<"node\tproposed-first\tproposed-last\tfirst\tlast\n";
            }
            log<<link.node<<'\t'<<span.scenic->first<<'\t'<<span.scenic->second<<'\t'
                <<gap->first<<'\t'<<gap->second<<'\n';
        }
        span.scenic=gap;
    }
}

// Label each dry connected component by the source land it actually
// contains, before considering spans. A relay shelf has no allegiance:
// attach it first through short or unbreakable links. A gap is needed
// only when an edge would unite two independently playable islands.
void PathBridges::PlanIslandLinks(const HeightField& map,WaterPlan& water,const CurveRegionValues& wet,
    int connectivity,const std::filesystem::path& directory)
{
    if (water.primary.size()<2 || connectivity>=WaterPlan::FullConnectivity) return;
    auto dry=MapRims(map);
    for (const auto& body : water.regions)
        dry=CombineRegionRims(dry,body.rims,RimOperation::Subtract);
    auto parts=RegionComponents(RegionInterior(dry,map.Extent()));
    std::vector<std::vector<Contour>> rings;
    std::vector<CurveRegionSource> faces;
    std::vector<int> owner(1),parent(1);
    rings.reserve(parts.size());
    for (const auto& part : parts) {
        const int id=int(owner.size());
        parent.push_back(id);
        rings.push_back(OutlineRegionSpans(part,true));
        faces.push_back({id,rings.back()});
        int most=0,source=0;
        for (std::size_t i=0;i<water.primary.size();++i) {
            const auto shared=CombineRegionRims(rings.back(),water.primary[i].rims,RimOperation::Intersect);
            const int area=RegionArea(map,RegionInterior(shared,map.Extent()));
            if (area>most) { source=water.settlement.coasts[i].link; most=area; }
        }
        owner.push_back(source);
    }
    const CurveRegionValues component(map.Extent(),faces);
    const auto root=[&](int id) {
        while (parent[id]!=id) id=parent[id];
        return id;
    };
    struct Link { PathBridge* path; BreakRows gap; };
    const auto surface=[&](Point p) { return ReadBoundaryCell(map,wet,p); };
    std::vector<Link> links;
    for (auto& b : spans) if (b.span.exitSide<0)
        links.push_back({&b,b.span.SeaGap(map,surface)});
    std::ranges::stable_sort(links,{},[](const auto& link) {
        return std::pair{bool(link.gap),link.path->span.Length()};
    });
    std::ofstream log;
    if (!directory.empty()) {
        log.exceptions(std::ios::failbit|std::ios::badbit);
        log.open(directory/"island-links.tsv");
        log<<"node\tfrom\tto\tsource\treceiver\tresult\tfirst\tlast\n";
    }
    for (auto& link : links) {
        auto& span=link.path->span;
        const int a=root(component[map.Index(span.At(-1))]),b=root(component[map.Index(span.At(span.Length()+1))]);
        if (!a || !b) throw std::runtime_error("island bridge has no dry approach");
        if (log.is_open()) log<<link.path->node<<'\t'<<a<<'\t'<<b<<'\t'<<owner[a]<<'\t'<<owner[b]<<'\t';
        if (owner[a] && owner[b] && owner[a]!=owner[b]) {
            if (!link.gap) throw std::runtime_error("no open sea for separated approaches at ("+
                std::to_string(span.first.x)+","+std::to_string(span.first.y)+")");
            span.scenic=link.gap;
            if (log.is_open()) log<<"scenic\t"<<span.scenic->first<<'\t'<<span.scenic->second<<'\n';
        } else {
            parent[b]=a;
            if (!owner[a]) owner[a]=owner[b];
            if (log.is_open()) log<<"connected\t\t\n";
        }
    }
    for (auto& face : faces) {
        const auto r=root(face.value);
        face.value=owner[r] ? owner[r] : -r;
    }
    water.islandGroups=CurveRegionValues(map.Extent(),faces);
}
}
