#include "WaterPlan.h"
#include "ContourEdit.h"
#include "RiverCourse.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
constexpr int ShoreClearance=6;
constexpr int NativeShoreApproach=3;

Point MapRelative(const HeightField& map,double u,double v)
{
    const double across=u*(map.Width()-1);
    const double along=map.Width()+map.Height()+v*(map.Height()-1);
    return {static_cast<int>(std::lround((along+across)*.5)),static_cast<int>(std::lround((along-across)*.5))};
}

std::vector<Contour> ClipBanks(const HeightField& boundary,const WaterBody& region,std::size_t id)
{
    std::vector<Contour> banks;
    for (const auto& ring : region.rims) {
        auto clipped=ClipContourToMap(boundary,ring,id);
        banks.insert(banks.end(),std::make_move_iterator(clipped.begin()),std::make_move_iterator(clipped.end()));
    }
    return banks;
}

std::vector<Point> InsideMap(const HeightField& map,const std::vector<Contour>& rims)
{
    std::vector<Point> cells;
    for (const auto span : RegionInterior(rims,map.Extent())) for (int x=span.first; x<span.past; ++x)
        if (map.Contains({x,span.y})) cells.push_back({x,span.y});
    return cells;
}

unsigned MapEdges(const HeightField& map,Point at)
{
    const int u=at.x-at.y, v=at.x+at.y;
    return (u==1-map.Width() ? 1u : 0u) | (u==map.Width()-1 ? 2u : 0u)
        | (v==map.Width()+1 ? 4u : 0u) | (v==map.Width()+2*map.Height() ? 8u : 0u);
}

bool OpenThinCoastalStrips(const HeightField& map,std::vector<bool>& wet,std::vector<bool>& protectedSurface)
{
    // Work in the same projected coordinates as the playable rectangle.
    // A long narrow ribbon between a coast and the rim belongs to the sea.
    constexpr int maxReach=16;
    const int minU=1-map.Width(), maxU=map.Width()-1;
    const int minV=map.Width()+1, maxV=map.Width()+2*map.Height();
    struct Side { bool alongU; int rim, inward; };
    const std::array sides{Side{true,minV,1},Side{true,maxV,-1},Side{false,minU,1},Side{false,maxU,-1}};
    const auto before=wet;
    protectedSurface.resize(wet.size());
    bool opened=false;
    for (const auto side : sides) {
        const int first=side.alongU ? minU : minV, last=side.alongU ? maxU : maxV;
        // Leave short approaches to an inlet mouth intact. A strip has to run
        // along a substantial part of this side before the entire reach opens.
        const int minimumRun=std::max(16,(last-first+1)*3/10);
        const auto ray=[&](int station,int distance) {
            const int normal=side.rim+side.inward*distance;
            const int u=side.alongU ? station : normal, v=side.alongU ? normal : station;
            return (u+v)%2 ? Point{-1,-1} : Point{(v+u)/2,(v-u)/2};
        };
        std::vector<int> depths(last-first+1,maxReach+1);
        for (int station=first; station<=last; ++station) for (int distance=0; distance<=maxReach; ++distance) {
            const auto at=ray(station,distance);
            if (map.Contains(at) && before[map.Index(at)]) {
                depths[station-first]=distance;
                break;
            }
        }
        const auto behindStrip=[&](int station) {
            const int depth=depths[station-first];
            return depth>1 && depth<=maxReach;
        };
        for (int start=first; start<=last;) {
            if (!behindStrip(start)) { ++start; continue; }
            int stop=start+1;
            while (stop<=last && behindStrip(stop)) ++stop;
            if (stop-start>=minimumRun) for (int station=start; station<stop; ++station)
                for (int distance=0; distance<=maxReach; ++distance) {
                    const auto at=ray(station,distance);
                    if (!map.Contains(at)) continue;
                    const auto index=map.Index(at);
                    if (distance<depths[station-first] && !wet[index]) {
                        wet[index]=true;
                        opened=true;
                    }
                    if (wet[index]) protectedSurface[index]=true;
                }
            start=stop;
        }
    }
    return opened;
}

template<typename Enter>
std::size_t VisitWater(const HeightField& map,Point first,Enter enter)
{
    if (!map.Contains(first) || !enter(map.Index(first))) return 0;
    std::vector<Point> visit{first};
    for (std::size_t i=0; i<visit.size(); ++i) for (const auto step : Direction) {
        const Point next=visit[i]+step;
        if (map.Contains(next) && enter(map.Index(next))) visit.push_back(next);
    }
    return visit.size();
}

bool HasConnectedCourse(const HeightField& map,const WaterBody& river,const std::vector<Point>& cells)
{
    std::vector<bool> inside(static_cast<std::size_t>(map.Extent())*map.Extent());
    unsigned edges=0;
    for (const auto at : cells) {
        inside[map.Index(at)]=true;
        edges|=MapEdges(map,at);
    }
    const bool crosses=(edges&(edges-1))!=0;
    if (!edges || (river.lakeMouths.empty() ? !crosses : crosses)
        || !std::ranges::all_of(river.course,[&](Point at) { return inside[map.Index(at)]; }))
        return false;
    return VisitWater(map,river.course.front(),[&](std::size_t index) {
        if (!inside[index]) return false;
        inside[index]=false;
        return true;
    })==cells.size();
}

bool ShapeWaterGuides(const HeightField& boundary,const WaterPlan& plan,WaterBody& body)
{
    const auto owner=plan.regions.size()+1;
    const auto needsShape=[](const Contour& bank) { return !MeasureMacroReaches(bank).empty(); };

    const std::array sources{CurveRegionSource{static_cast<int>(owner),body.rims}};
    CurveRegionValues wet(boundary.Extent(),sources);
    auto view=boundary;
    auto protectedCells=plan.reserve;
    for (std::size_t i=0; i<plan.protectedSurface.size(); ++i)
        protectedCells[i]=protectedCells[i] || plan.protectedSurface[i];
    const auto protect=[&](const std::vector<Point>& route) {
        for (const auto at : route) if (boundary.Contains(at)) protectedCells[boundary.Index(at)]=true;
    };
    protect(body.course);
    for (const auto& route : body.tributaries) protect(route);
    for (const auto& route : body.joinedRivers) protect(route);
    for (auto& rim : body.rims) {
        auto banks=ClipContourToMap(boundary,rim,owner);
        if (std::ranges::none_of(banks,needsShape)) continue;
        for (auto& bank : banks) {
            const auto start=bank.Edges().front().high;
            ContourEditor(view,bank,protectedCells,&wet).ShapeMacroGuide(CoordinateHash(start.x,start.y,0x67756964u));
            if (needsShape(bank)) return false;
        }
        RejoinVisibleArcs(boundary,rim,banks);
    }
    return true;
}

void InsertWaterBody(const HeightField& boundary,WaterPlan& plan,WaterBody region,std::vector<Contour> shores,
    std::span<const RegionSpan> inside,int area)
{
    if (plan.structureReserve.empty()) plan.structureReserve.resize(plan.reserve.size());
    for (const auto span : inside) for (int x=span.first; x<span.past; ++x) {
        if (!boundary.Contains({x,span.y})) continue;
        const auto index=boundary.Index({x,span.y});
        plan.reserve[index]=plan.structureReserve[index]=true;
    }
    for (const auto& shore : shores) for (const auto& edge : shore.Edges())
        for (int dy=-ShoreClearance; dy<=ShoreClearance; ++dy) for (int dx=-ShoreClearance; dx<=ShoreClearance; ++dx) {
            const int distance=std::abs(dx)+std::abs(dy);
            if (distance>ShoreClearance) continue;
            const auto at=edge.high+Point{dx,dy};
            if (!boundary.Contains(at)) continue;
            const auto index=boundary.Index(at);
            plan.reserve[index]=true;
            if (distance<=NativeShoreApproach) plan.structureReserve[index]=true;
        }
    for (auto& shore : shores) plan.shores.push_back(std::move(shore));
    if (!region.system) region.system=plan.regions.size()+1;
    plan.regions.push_back(std::move(region));
    plan.area+=area;
}

}

int PlanBody(const HeightField& boundary,WaterPlan& plan,WaterBody region)
{
    if (region.rims.empty()) return 0;
    auto shores=ClipBanks(boundary,region,plan.regions.size()+1);
    auto inside=RegionInterior(region.rims,boundary.Extent());
    const auto survey=[&]() {
        if (region.kind==WaterKind::River) {
            if (shores.size()<(region.lakeMouths.empty() ? 2u : 1u)
                || std::ranges::any_of(shores,[](const Contour& c) { return !c.closed && c.Edges().size()<12; }))
                return 0;
        } else if (region.kind==WaterKind::Coast) {
            if (std::ranges::none_of(shores,[](const Contour& c) { return !c.closed; })) return 0;
        } else if (shores.empty() || std::ranges::any_of(shores,[](const Contour& c) { return !c.closed; })) return 0;

        int area=0;
        for (const auto span : inside) for (int x=span.first; x<span.past; ++x) {
            const Point at{x,span.y};
            if (!boundary.Contains(at)) continue;
            if (plan.reserve[boundary.Index(at)] || boundary.Level(at)!=0) return 0;
            ++area;
        }
        for (const auto& shore : shores) for (const auto& edge : shore.Edges())
            for (int dy=-ShoreClearance; dy<=ShoreClearance; ++dy) for (int dx=-ShoreClearance; dx<=ShoreClearance; ++dx) {
                const auto at=edge.high+Point{dx,dy};
                if (boundary.Contains(at) && (boundary.Level(at)!=0 || plan.reserve[boundary.Index(at)])) return 0;
            }
        return area;
    };
    int area=survey();
    if (!area) return 0;
    if (std::ranges::any_of(shores,[](const Contour& bank) { return !MeasureMacroReaches(bank).empty(); })) {
        if (!ShapeWaterGuides(boundary,plan,region)) return 0;
        shores=ClipBanks(boundary,region,plan.regions.size()+1);
        inside=RegionInterior(region.rims,boundary.Extent());
        area=survey();
        if (!area) return 0;
    }

    InsertWaterBody(boundary,plan,std::move(region),std::move(shores),inside,area);
    return area;
}

namespace
{
WaterPlan EmptyWaterPlan(const HeightField& map,int target,WaterLayout layout=WaterLayout::Inland)
{
    WaterPlan plan;
    plan.target=target;
    plan.layout=layout;
    plan.reserve.resize(static_cast<std::size_t>(map.Extent())*map.Extent());
    return plan;
}

void AddCourses(WaterBody& body,const WaterBody& river)
{
    if (body.course.empty()) body.course=river.course;
    else if (!river.course.empty()) body.joinedRivers.push_back(river.course);
    body.joinedRivers.insert(body.joinedRivers.end(),river.joinedRivers.begin(),river.joinedRivers.end());
    body.tributaries.insert(body.tributaries.end(),river.tributaries.begin(),river.tributaries.end());
    body.bankWidths.insert(body.bankWidths.end(),river.bankWidths.begin(),river.bankWidths.end());
    body.lakeMouths.insert(body.lakeMouths.end(),river.lakeMouths.begin(),river.lakeMouths.end());
    body.lakeBasins.insert(body.lakeBasins.end(),river.lakeBasins.begin(),river.lakeBasins.end());
    body.lakeBasins=UnionRegionSpans(std::move(body.lakeBasins));
}

bool EndRiverInLake(const HeightField& map,WaterBody& river,int span,std::uint32_t seed)
{
    const auto at=river.course.back();
    const int width=span+(seed%2 ? span/10 : -span/10), height=2*span-width;
    const int left=at.x-width/2, top=at.y-height/2;
    for (const int x : {left-2,left+width+1}) for (const int y : {top-2,top+height+1})
        if (!map.Contains({x,y})) return false;
    auto basin=RegionInterior(PlanLakeRims(at,width,height,seed),map.Extent());
    if (!std::ranges::any_of(basin,[&](RegionSpan row) {
        return row.y==at.y && row.first<at.x && row.past>at.x+1;
    })) return false;
    river.lakeBasins=basin;
    auto channel=RegionInterior(river.rims,map.Extent());
    basin.insert(basin.end(),channel.begin(),channel.end());
    river.rims=OutlineRegionSpans(UnionRegionSpans(std::move(basin)),false);
    if (river.rims.empty() || !std::ranges::all_of(river.rims,&Contour::closed)) return false;
    river.containsLake=true;
    river.lakeMouths.push_back(at);
    return true;
}

int PlaceLake(const HeightField& map,WaterPlan& plan,std::vector<Contour> rims,
    const std::vector<std::vector<RegionSpan>>& existing,int maximum)
{
    auto basin=RegionInterior(rims,map.Extent());
    std::vector<bool> joins(plan.regions.size());
    for (std::size_t id=0; id<plan.regions.size(); ++id)
        joins[id]=plan.regions[id].kind==WaterKind::River && RegionSpansMeet(basin,existing[id]);
    if (std::ranges::none_of(joins,[](bool joinsRiver) { return joinsRiver; }))
        return PlanBody(map,plan,{WaterKind::Lake,{},std::move(rims),{},{},{}});

    auto network=WaterBody{WaterKind::River,{},{},{},{},{},true};
    network.lakeBasins=basin;
    auto staged=EmptyWaterPlan(map,plan.target,plan.layout);
    staged.protectedSurface=plan.protectedSurface;
    for (std::size_t id=0; id<plan.regions.size(); ++id) {
        const auto& river=plan.regions[id];
        if (joins[id]) {
            basin.insert(basin.end(),existing[id].begin(),existing[id].end());
            AddCourses(network,river);
        } else {
            auto shores=ClipBanks(map,river,staged.regions.size()+1);
            const int area=static_cast<int>(InsideMap(map,river.rims).size());
            InsertWaterBody(map,staged,river,std::move(shores),existing[id],area);
        }
    }
    network.rims=OutlineRegionSpans(UnionRegionSpans(std::move(basin)),false);
    if (!std::ranges::all_of(network.rims,&Contour::closed)) return 0;
    if (!PlanBody(map,staged,std::move(network))) return 0;
    const int added=staged.area-plan.area;
    if (added<=0 || added>maximum) return 0;
    plan=std::move(staged);
    return added;
}

int PlanLake(const HeightField& map,WaterPlan& plan,const std::vector<Point>& sites,int target,int tolerance,std::uint32_t seed)
{
    // Size the noise sample from the remaining wet area. A smaller fit is
    // useful on a narrow bank or between established water bodies.
    int span=std::clamp(static_cast<int>(std::sqrt(target/.65)),12,std::min(map.Width(),map.Height()));
    std::vector<std::vector<RegionSpan>> existing;
    for (const auto& region : plan.regions) existing.push_back(RegionInterior(region.rims,map.Extent()));
    while (span>=12) {
        const int skew=seed%2 ? span/10 : -span/10;
        const int width=std::max(12,span+skew), height=std::max(12,span-skew);
        for (const auto at : sites) {
            const int left=at.x-width/2, top=at.y-height/2;
            if (!map.Contains({left-2,top-2}) || !map.Contains({left+width+1,top-2})
                || !map.Contains({left-2,top+height+1}) || !map.Contains({left+width+1,top+height+1})) continue;
            if (map.Level(at)!=0) continue;
            auto rings=PlanLakeRims(at,width,height,seed);
            if (InsideMap(map,rings).size()>static_cast<std::size_t>(target+tolerance)) continue;
            const int placed=PlaceLake(map,plan,std::move(rings),existing,target+tolerance);
            if (placed) return placed;
        }
        if (span==12) break;
        span=std::max(12,span*3/4);
    }
    return 0;
}

int ResizeBasin(int span,int target,int area,int limit)
{
    const int next=static_cast<int>(std::lround(span*std::sqrt(target/static_cast<double>(std::max(1,area)))));
    return std::clamp(next==span ? span+(target>area ? 1 : -1) : next,12,limit);
}

WaterPlan PlanBroadLake(const HeightField& map,int target,int openSide,std::uint32_t seed)
{
    const bool enclosed=openSide<0;
    const int sizeLimit=map.Extent();
    const double drift=(static_cast<int>((seed>>16)%11)-5)*.005;
    const auto touch=enclosed ? 0u : 1u<<openSide;
    int span=std::clamp(static_cast<int>(std::sqrt(target/(enclosed ? .72 : .56))),12,sizeLimit);
    const int tolerance=std::max(60,target/30);
    for (int attempt=0; attempt<5; ++attempt) {
        const double reach=.65+.035*attempt;
        const double u=openSide==0 ? -reach : openSide==1 ? reach : drift;
        const double v=openSide==2 ? -reach : openSide==3 ? reach : -drift;
        auto rims=PlanBroadLakeRims(map,MapRelative(map,u,v),span,target,openSide,seed);
        const auto cells=InsideMap(map,rims);
        unsigned edges=0;
        for (const auto at : cells) edges|=MapEdges(map,at);
        const int area=static_cast<int>(cells.size());
        if (edges==touch && std::abs(area-target)<=tolerance) {
            auto layout=enclosed ? WaterLayout::BroadLake : WaterLayout::Inlet;
            std::vector<bool> protectedSurface;
            if (!enclosed) {
                std::vector<bool> wet(static_cast<std::size_t>(map.Extent())*map.Extent());
                for (const auto at : cells) wet[map.Index(at)]=true;
                if (OpenThinCoastalStrips(map,wet,protectedSurface)) {
                    std::vector<Point> opened;
                    unsigned newEdges=edges;
                    for (int y=0; y<map.Extent(); ++y) for (int x=0; x<map.Extent(); ++x) if (wet[map.Index({x,y})]) {
                        opened.push_back({x,y});
                        newEdges|=MapEdges(map,{x,y});
                    }
                    rims=OutlineCellRegion(opened,false);
                    if (newEdges!=touch) layout=WaterLayout::Coastal;
                }
            }
            auto plan=EmptyWaterPlan(map,target,layout);
            plan.protectedSurface=std::move(protectedSurface);
            if (PlanBody(map,plan,{enclosed ? WaterKind::Lake : WaterKind::Coast,{},std::move(rims),{},{},{}})) return plan;
        }
        const int adjusted=ResizeBasin(span,target,area,sizeLimit);
        if (edges&~touch) span=std::max(12,std::min(adjusted,span-4));
        else if (edges!=touch) span=std::min(sizeLimit,std::max(adjusted,span+4));
        else span=adjusted;
    }
    return {};
}

void CloseNarrowGaps(const HeightField& map,std::vector<bool>& wet)
{
    // Leave enough dry room between coalescing lobes and channel banks for
    // both native shores. An intervening pocket that cannot host them joins the basin.
    const int extent=map.Extent();
    for (const bool vertical : {false,true}) for (int station=0; station<extent; ++station) {
        const auto at=[&](int across) { return vertical ? Point{station,across} : Point{across,station}; };
        int last=-1;
        for (int across=0; across<extent; ++across) if (wet[map.Index(at(across))]) {
            if (last>=0 && across-last<=6) for (int run=last+1; run<across; ++run)
                wet[map.Index(at(run))]=true;
            last=across;
        }
    }
    std::vector<bool> seen(wet.size());
    for (int y=0; y<extent; ++y) for (int x=0; x<extent; ++x) {
        const Point at{x,y};
        const auto index=map.Index(at);
        if (!map.Contains(at) || wet[index] || seen[index]) continue;
        std::vector<Point> pocket;
        VisitWater(map,at,[&](std::size_t next) {
            if (wet[next] || seen[next]) return false;
            seen[next]=true;
            pocket.push_back({static_cast<int>(next%extent),static_cast<int>(next/extent)});
            return true;
        });
        if (pocket.size()<=64 && std::ranges::none_of(pocket,[&](Point cell) { return MapEdges(map,cell); }))
            for (const auto cell : pocket) wet[map.Index(cell)]=true;
    }
}

std::optional<WaterBody> PlanTributary(const HeightField& map,const WaterBody& river,int width,int budget,
    std::uint32_t seed)
{
    const int minimumChord=std::max(45,std::min(map.Width(),map.Height())/3);
    if (budget<minimumChord*4 || river.course.size()<12 || width<6) return {};
    const int branchWidth=std::clamp(width/2,4,8);
    struct Reach { Point inlet, junction; double rank; std::uint32_t seed; };
    std::vector<Reach> reaches;
    for (std::size_t i=4; i+4<river.course.size(); i+=2) {
        const auto join=river.course[i];
        const auto trunk=river.course[i+1]-river.course[i-1];
        const double trunkLength=std::hypot(trunk.x,trunk.y);
        if (!trunkLength) continue;
        for (int side=0; side<4; ++side) for (const double station : {-.70,-.35,0.,.35,.70}) {
            const double edge=side%2 ? 1. : -1.;
            const auto inlet=side<2 ? MapRelative(map,edge,station) : MapRelative(map,station,edge);
            const auto delta=join-inlet;
            const double length=std::hypot(delta.x,delta.y);
            if (length<minimumChord || length*branchWidth>budget) continue;
            if (std::abs(trunk.x*delta.y-trunk.y*delta.x)<.4*trunkLength*length) continue;
            const double along=(trunk.x*delta.x+trunk.y*delta.y)/(trunkLength*length);
            if (along<-.25) continue;
            const auto rank=CoordinateHash(inlet.x,inlet.y,seed^static_cast<std::uint32_t>(i));
            reaches.push_back({inlet,join,19*std::abs(along-.55)+.1*std::abs(length-1.55*minimumChord)+.075*(rank%100),rank});
        }
    }
    std::ranges::stable_sort(reaches,{},&Reach::rank);
    const auto trunk=InsideMap(map,river.rims);
    const std::size_t volume=static_cast<std::size_t>(map.Extent())*map.Extent();
    for (const auto& reach : std::span(reaches).first(std::min<std::size_t>(12,reaches.size()))) {
        auto branch=PlanWindingTributary(map,branchWidth,reach.seed,reach.inlet,reach.junction,river.course);
        if (branch.course.size()<8) continue;
        const auto junction=branch.course.back();
        std::vector<bool> joined(volume);
        for (const auto at : trunk) joined[map.Index(at)]=true;
        bool newInlet=false, reachesTrunk=false;
        for (const auto at : InsideMap(map,branch.rims)) {
            auto&& owner=joined[map.Index(at)];
            const auto offset=at-junction;
            reachesTrunk|=owner && std::abs(offset.x)+std::abs(offset.y)<=2*branchWidth;
            newInlet|=!owner && MapEdges(map,at)!=0;
            owner=true;
        }
        if (!newInlet || !reachesTrunk) continue;
        CloseNarrowGaps(map,joined);
        if (!std::ranges::all_of(branch.course,[&](Point at) { return joined[map.Index(at)]; })) continue;
        const auto area=static_cast<std::size_t>(std::ranges::count(joined,true));
        if (area>trunk.size()+budget) continue;
        std::vector<Point> geometry;
        VisitWater(map,junction,[&](std::size_t i) {
            if (!joined[i]) return false;
            joined[i]=false;
            geometry.push_back({static_cast<int>(i%map.Extent()),static_cast<int>(i/map.Extent())});
            return true;
        });
        if (geometry.size()!=area) continue;
        auto network=river;
        network.rims=OutlineCellRegion(geometry,false);
        network.tributaries.push_back(std::move(branch.course));
        network.bankWidths.insert(network.bankWidths.end(),branch.bankWidths.begin(),branch.bankWidths.end());
        return network;
    }
    return {};
}

void TrimCoastalTips(const HeightField& map,std::vector<bool>& coast)
{
    // A thin lobe left by a loose noise sample cannot seat two facing shores.
    // Keep coastal cells backed by a five-cell-wide patch in the planned shape.
    std::vector<bool> backed(coast.size());
    constexpr int depth=2;
    for (int y=0; y<map.Extent(); ++y) for (int x=0; x<map.Extent(); ++x) {
        if (!coast[map.Index({x,y})]) continue;
        bool fits=true;
        for (int dy=-depth; dy<=depth && fits; ++dy) for (int dx=-depth; dx<=depth && fits; ++dx) {
            const Point at{x+dx,y+dy};
            fits=!map.Contains(at) || coast[map.Index(at)];
        }
        if (!fits) continue;
        for (int dy=-depth; dy<=depth; ++dy) for (int dx=-depth; dx<=depth; ++dx) {
            const Point at{x+dx,y+dy};
            if (map.Contains(at)) backed[map.Index(at)]=true;
        }
    }
    coast=std::move(backed);
}

WaterPlan PlanCoast(const HeightField& map,const WaterPlan& rivers,int riverArea,int target,std::uint32_t seed)
{
    using Anchor=std::pair<double,double>;
    // The four old sea-front layouts in map-relative coordinates.
    const std::vector<Anchor> layouts[]{
        {{1,-.4},{1,.45},{1,0}},
        {{-1,-.35},{1,.35},{-1,.45},{1,-.45}},
        {{-1,-1},{1,1},{-1,1},{1,-1}},
        {{1,0},{.05,-1},{.05,1},{1,-.6}},
    };
    const auto salt=seed^0x5ea100u;
    const int side=CoordinateHash(3,seed,salt)%4;
    const auto layout=CoordinateHash(3,seed,salt^0xa21u)%std::size(layouts);
    const auto& anchors=layouts[layout];
    const bool corners=layout==2;
    int span=std::max(12,static_cast<int>(std::sqrt((target-riverArea)/((corners ? .24 : .38)*anchors.size()))));
    const auto volume=static_cast<std::size_t>(map.Extent())*map.Extent();
    std::vector<bool> riverCells(volume);
    for (const auto& river : rivers.regions) for (const auto at : InsideMap(map,river.rims))
        riverCells[map.Index(at)]=true;

    // Leave room in the final water-volume tolerance for the native
    // shoreline's first-pass adjustments, which accumulate on a long coast.
    const int tolerance=std::max(60,target/40);
    for (int attempt=0; attempt<5; ++attempt) {
        std::vector<bool> coast(volume);
        std::size_t lobe=0;
        for (const auto [normal,along] : anchors) {
            const double across=normal*(side%2 ? -1. : 1.);
            const auto site=MapRelative(map,.96*(side<2 ? across : along),.96*(side<2 ? along : across));
            const auto shape=PlanLakeRims(site,span,span,CoordinateHash(static_cast<int>(lobe++),side,salt));
            for (const auto at : InsideMap(map,shape)) coast[map.Index(at)]=true;
        }
        TrimCoastalTips(map,coast);
        auto remaining=coast;
        for (std::size_t i=0; i<volume; ++i) remaining[i]=remaining[i] || riverCells[i];
        CloseNarrowGaps(map,remaining);
        std::vector<bool> protectedSurface;
        OpenThinCoastalStrips(map,remaining,protectedSurface);
        const int area=static_cast<int>(std::ranges::count(remaining,true));
        if (std::abs(area-target)<=tolerance) {
            auto candidate=EmptyWaterPlan(map,target,corners ? WaterLayout::FourCorners : WaterLayout::Coastal);
            candidate.protectedSurface=std::move(protectedSurface);
            bool accepted=true;
            for (int y=0; y<map.Extent() && accepted; ++y) for (int x=0; x<map.Extent() && accepted; ++x) {
                const Point at{x,y};
                if (!remaining[map.Index(at)]) continue;
                std::vector<Point> geometry;
                VisitWater(map,at,[&](std::size_t index) {
                    if (!remaining[index]) return false;
                    remaining[index]=false;
                    geometry.push_back({static_cast<int>(index%map.Extent()),static_cast<int>(index/map.Extent())});
                    return true;
                });
                const bool alongEdge=std::ranges::any_of(geometry,[&](Point cell) { return coast[map.Index(cell)]; });
                if (alongEdge && geometry.size()<=36) continue;
                WaterBody body{alongEdge ? WaterKind::Coast : WaterKind::Lake,{},OutlineCellRegion(geometry,false),{},{},{}};
                for (const auto& river : rivers.regions) if (!river.course.empty()
                    && std::ranges::find(geometry,river.course.front())!=geometry.end()) {
                    if (body.kind==WaterKind::Lake) body.kind=WaterKind::River;
                    AddCourses(body,river);
                }
                accepted=PlanBody(map,candidate,std::move(body))!=0;
            }
            if (accepted) return candidate;
        }
        span=ResizeBasin(span,target-riverArea,area-riverArea,map.Extent());
    }
    return {};
}

int CountDryRegions(const HeightField& map,const WaterPlan& plan,const WaterBody& channel)
{
    std::vector<bool> used(plan.reserve.size());
    for (const auto& river : plan.regions) for (const auto at : InsideMap(map,river.rims)) used[map.Index(at)]=true;
    for (const auto at : InsideMap(map,channel.rims)) used[map.Index(at)]=true;
    int count=0;
    for (int y=0; y<map.Extent(); ++y) for (int x=0; x<map.Extent(); ++x) {
        if (VisitWater(map,{x,y},[&](std::size_t i) {
            if (used[i]) return false;
            used[i]=true;
            return true;
        })) ++count;
    }
    return count;
}
}

static WaterPlan SelectWaterSystems(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed)
{
    if (!density) return {};
    const int span=std::min(boundary.Width(),boundary.Height());
    const int size=boundary.Height()*(2*boundary.Width()-1);
    // The legacy inland slider reserves up to fifteen percent at 60,
    // then increases towards half the playable area.
    const double fraction=density<=60 ? density/400. : .15+.35*(density-60)/40.;
    const int target=static_cast<int>(std::lround(size*fraction));
    const bool high=density>=70;
    const auto basinSeed=CoordinateHash(boundary.Width(),boundary.Height(),seed^0x4c414b45u);
    const auto basin=basinSeed%5;
    if (density>=75 && boundary.Width()>=52 && boundary.Height()>=58 && basin<2) {
        auto lake=PlanBroadLake(boundary,target,basin==0 ? -1 : static_cast<int>((basinSeed>>9)%4),basinSeed);
        if (!lake.regions.empty()) return lake;
    }

    auto plan=EmptyWaterPlan(boundary,target);
    const int tolerance=std::max(18,size/600);
    const int reach=std::max(40,(boundary.Width()+boundary.Height())*2/3);
    const double branchShare=std::clamp((reach-144)*.002,0.,.23);
    const int riverGoal=high ? target/2 : target-static_cast<int>(target*branchShare*.42);
    const int quota=high ? 1+CoordinateHash(seed,seed,0xd1a1deu)%3 : std::max(1,span/24);
    const int maxWidth=std::max(4,std::min({18,span/4,3+density/5}));
    int riverArea=0, landMasses=1;
    for (int course=0; course<quota && riverGoal-riverArea>=2*span && (!high || landMasses<=quota); ++course) {
        if (course==0 && target<4*span) break;
        const int remaining=riverGoal-riverArea;
        // Once a river exists, leave small balances to lakes rather than
        // squeezing in a four-cell channel that just cuts across a corner.
        if (!high && course>0 && remaining<4*span) break;
        const int width=std::clamp((remaining+reach/2)/reach,4,maxWidth);
        const int preferred=!high && density>=40 && width>7
            ? width-static_cast<int>(std::lround(width*branchShare)) : width;
        const auto firstSide=CoordinateHash(course,0,seed^0x76f301bu)%4;
        int placed=0;
        constexpr int surveys=18;
        for (int attempt=0; attempt<surveys && !placed; ++attempt) {
            const auto rank=CoordinateHash(course,attempt,seed^0x76f301bu);
            const int legacyWidth=std::max(4,density*7/100);
            const int highWidth=cliffDensity ? std::min(12,width) : 4+static_cast<int>(rank>>8)%(legacyWidth-3);
            const int fitWidth=high ? highWidth : std::max(4,preferred-(attempt/6)*std::max(1,preferred/4));
            // Survey all four sides before repeating one, so the next
            // ordinary channel can find a corridor away from earlier rivers.
            const int side=(firstSide+attempt)%4;
            const bool inlandMouth=!high && !course && density>=18 && (rank>>12)%5==0;
            const int terminalLength=inlandMouth ? std::max(40,reach*(35+static_cast<int>((rank>>20)%19))/100) : 0;
            auto river=PlanWindingRiver(boundary,fitWidth,density,cliffDensity!=0,rank,side,terminalLength);
            if (river.course.size()<8) continue;
            const int basinSpan=std::max(14,static_cast<int>(std::sqrt(remaining*.48)));
            if (inlandMouth && !EndRiverInLake(boundary,river,basinSpan,rank^0x4c414b45u)) continue;
            const auto cells=InsideMap(boundary,river.rims);
            if (!HasConnectedCourse(boundary,river,cells)) continue;
            const int area=static_cast<int>(cells.size());
            if (area>remaining+tolerance) continue;
            const int trunkLand=high ? CountDryRegions(boundary,plan,river) : landMasses;
            if (high && (trunkLand<=landMasses || trunkLand>quota+1)) continue;
            const int branchBudget=std::min(remaining-area,static_cast<int>(remaining*branchShare));
            if (!high || trunkLand<=quota) {
                if (auto network=PlanTributary(boundary,river,fitWidth,branchBudget,rank); network) {
                    const int networkLand=high ? CountDryRegions(boundary,plan,*network) : trunkLand;
                    if (!high || networkLand<=quota+1) {
                        placed=PlanBody(boundary,plan,std::move(*network));
                        if (placed) landMasses=networkLand;
                    }
                }
            }
            if (!placed) {
                placed=PlanBody(boundary,plan,std::move(river));
                if (placed) landMasses=trunkLand;
            }
        }
        if (!placed) break;
        riverArea+=placed;
    }
    if (high) {
        auto coast=PlanCoast(boundary,plan,riverArea,target,seed);
        if (!coast.regions.empty()) return coast;
    }

    std::vector<Point> sites;
    const int lattice=std::max(4,span/10), first=(boundary.Extent()/2)%lattice;
    for (int y=first; y<boundary.Extent(); y+=lattice)
        for (int x=first; x<boundary.Extent(); x+=lattice)
            if (boundary.Contains({x,y})) sites.push_back({x,y});
    std::mt19937 random(seed^0x4c414b45u);
    std::shuffle(sites.begin(),sites.end(),random);
    int remaining=target-riverArea;
    const int lakeLimit=high ? (density>=80 ? 2 : 1+(basinSeed%100<25)) : 12;
    for (int i=0; i<lakeLimit && remaining>=76; ++i) {
        const int nominal=high ? std::max(100,boundary.Width()*boundary.Height()*(80+7*density)/10000) : remaining;
        const int placed=PlanLake(boundary,plan,sites,std::min(remaining,nominal),tolerance,random());
        if (!placed) break;
        remaining-=placed;
    }
    if (!high && remaining>std::max(76,size/20)) {
        auto coast=PlanCoast(boundary,plan,target-remaining,target,seed);
        if (!coast.regions.empty()) return coast;
    }
    if (plan.regions.empty()) plan.reserve.clear();
    return plan;
}

WaterPlan PlanWaterGuides(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed)
{
    auto plan=SelectWaterSystems(boundary,density,cliffDensity,seed);
    // River/lake unions can remove or reorder drafts. Assign identity only
    // after those unions, before splitting a system into level reaches.
    for (std::size_t i=0; i<plan.regions.size(); ++i) plan.regions[i].system=i+1;
    return plan;
}

CurveRegionValues DescribeWaterOwners(const HeightField& ground,const WaterPlan& plan)
{
    if (plan.regions.empty()) return {};
    std::vector<CurveRegionSource> sources;
    sources.reserve(plan.regions.size());
    for (std::size_t i=0; i<plan.regions.size(); ++i)
        sources.push_back({static_cast<int>(i+1),plan.regions[i].rims});
    return CurveRegionValues(ground.Extent(),sources);
}

// On a shared wall the high bank belongs to the plateau. Native shore
// approaches apply only to flat banks. Wet interiors are queried separately.
void RebuildWaterGuides(const HeightField& boundary,WaterPlan& plan)
{
    auto bodies=std::move(plan.regions);
    plan.regions.clear();
    plan.shores.clear();
    plan.area=0;
    std::fill(plan.reserve.begin(),plan.reserve.end(),false);
    std::fill(plan.structureReserve.begin(),plan.structureReserve.end(),false);
    for (auto& region : bodies) {
        auto banks=ClipBanks(boundary,region,plan.regions.size()+1);
        for (auto& bank : banks) bank.low=region.level;
        const auto spans=RegionInterior(region.rims,boundary.Extent());
        int area=0;
        for (const auto& span : spans) for (int x=span.first; x<span.past; ++x) area+=boundary.Contains({x,span.y});
        InsertWaterBody(boundary,plan,std::move(region),std::move(banks),spans,area);
    }
    plan.shores=CutFixedSeams(std::move(plan.shores),plan.junctions);
    for (auto& shore : plan.shores) {
        const auto shared=std::ranges::count_if(shore.Edges(),[&](const RimEdge& e) { return plan.sharedEdges.contains(e); });
        if (shared && static_cast<std::size_t>(shared)!=shore.Edges().size())
            throw std::logic_error("boundary changes material away from a fixed socket");
        if (shared) shore.heightStep=4;
    }
    plan.protectedSurface.resize(plan.reserve.size());
    for (const auto& junction : plan.junctions) for (const auto& frame : junction.shape->frames) {
        const auto cell=junction.origin+frame.offset;
        for (int i=-3; i<=3; ++i) for (int j=-3; j<=3; ++j) {
            const auto at=cell+Point{i,j};
            if (!boundary.Contains(at)) continue;
            const auto k=boundary.Index(at);
            plan.reserve[k]=plan.structureReserve[k]=plan.protectedSurface[k]=true;
        }
    }
}

void CheckWaterRegions(const HeightField& ground,std::span<const int> levels,const std::vector<int>& wet)
{
    const auto regionCount=levels.size();
    if (wet.empty()) return;
    std::vector<std::size_t> areas(regionCount+1);
    std::vector<Point> starts(areas.size());
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point at{x,y};
        const int region=wet[ground.Index(at)];
        if (!region) continue;
        if (region<1 || region>static_cast<int>(regionCount) || ground.Level(at)!=levels[region-1])
            throw std::runtime_error("water bed no longer at its confirmed level");
        if (areas[region]++==0) starts[region]=at;
    }
    auto remaining=wet;
    for (std::size_t i=1; i<areas.size(); ++i) {
        const auto connected=VisitWater(ground,starts[i],[&](std::size_t index) {
            if (remaining[index]!=static_cast<int>(i)) return false;
            remaining[index]=0;
            return true;
        });
        if (!areas[i] || connected!=areas[i])
            throw std::runtime_error("disconnected water region "+std::to_string(i));
    }
}
}
