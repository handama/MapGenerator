#include "WaterPlan.h"
#include "ContourEdit.h"
#include "RiverCourse.h"
#include "RegionalPlan.h"
#include "GameplaySymmetry.h"
#include "FrameContacts.h"
#include "../MapGenerator/MapGenControls.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <iostream>
#include <optional>
#include <numbers>
#include <random>
#include <span>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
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

// A one-cell tangent splits an otherwise continuous bank into two
// apparent exits. Remove only a free exterior tip, using the same test
// as relief outlines. Keep actual mouths and the last open frontage.
bool TrimIncidentalContacts(const MapDomain& map,WaterBody& body,std::span<const Contour> shores,
    std::span<const RegionSpan> inside)
{
    const auto openings=std::ranges::count_if(shores,[](const Contour& bank){return !bank.closed;});
    if (!openings) return false;
    // The short diagonal can leave a single dry row instead of a wet
    // tangent. That row has no edge-neighbour through the corner. Give
    // it the same continuous bank, with one full dry cell to spare.
    const auto wet=[&](Point p){return map.Contains(p) && Covers(inside,p);};
    std::vector<RegionSpan> cut;
    int trimmed=0;
    for (int y=1;y<map.Extent();++y) {
        const auto [first,last]=map.AxisRange(y);
        if (last<=first) continue;
        for (int x:{first,last}) for (int k=0;k<4;++k) {
            const Point r{x,y},a=Direction[k],b=Direction[(k+1)%4];
            if (map.Contains(r-a) || map.Contains(r-b)) continue;
            const bool atEdge=wet(r);
            const auto p=atEdge ? r : r+a;
            if (!wet(p) || wet(p-b) || !IsolatedSquareCorner(map,p,a,b,wet)) continue;
            const auto live=[&](Point q){return map.InsideLocalSize(q,body.level);};
            if (live(p) || (atEdge && (live(p+a) || live(p+b)))) continue;
            std::vector<RegionSpan> part{{p.y,p.x,p.x+1}};
            if (atEdge) for (auto q:{p+a,p+b}) part.push_back({q.y,q.x,q.x+1});
            part=UnionRegionSpans(std::move(part));
            if (body.CarriesReach(part) || std::ranges::any_of(body.openMouths,[&](const auto& entry) {
                return Covers(part,entry.first) || Covers(part,entry.second.lip);
            })) continue;
            trimmed+=atEdge;
            if (trimmed>=openings) return false;
            cut.insert(cut.end(),part.begin(),part.end());
        }
    }
    if (cut.empty()) return false;
    auto trim=OutlineRegionSpans(UnionRegionSpans(std::move(cut)),false);
    body.rims=CombineRegionRims(body.rims,trim,RimOperation::Subtract,false);
    return true;
}

// Clipping an open water body can leave a separate dry cap beyond
// the playable frame. Only absorb a complete, unreserved component.
// A short arc on a larger bank is not evidence that the bank is expendable.
bool AbsorbExteriorCaps(const MapDomain& map,WaterBody& body,std::span<const Contour> banks,
    std::span<const RegionSpan> clearings,std::span<const RegionSpan> occupied)
{
    const auto exterior=[&](Point p){return !map.InsideLocalSize(p,body.level);};
    if (std::ranges::none_of(banks,[&](const auto& arc){
        return !arc.closed && std::ranges::all_of(arc.Edges(),[&](auto e){return exterior(e.high);});
    })) return false;

    std::vector<Contour> caps;
    auto dry=CombineRegionRims(MapRims(map),body.rims,RimOperation::Subtract);
    for (auto& rim:dry) {
        const int area=TwiceDirectedArea(rim.Edges());
        if (area<=0 || area>=2*MinimumConnectedRegionArea ||
            std::ranges::all_of(rim.Edges(),[&](auto e){return e.InMap(map);})) continue;
        const auto free=[&](RegionSpan row) {
            for (int x=row.first;x<row.past;++x) {
                const Point p{x,row.y};
                if (!exterior(p) || Covers(occupied,p) || Covers(body.rims,p)) return false;
                // Distinct river margins arrive concatenated in body
                // order. A binary search across those runs can miss one.
                if (std::ranges::any_of(clearings,[&](RegionSpan r) {
                    return r.y==p.y && r.first<=p.x && p.x<r.past;
                })) return false;
            }
            return true;
        };
        if (std::ranges::all_of(MapInterior(map,{rim}),free)) caps.push_back(std::move(rim));
    }
    if (caps.empty()) return false;
    body.rims=CombineRegionRims(body.rims,caps,RimOperation::Join,false);
    return true;
}

unsigned MapEdges(const MapDomain& map,Point at)
{
    const int u=at.x-at.y, v=at.x+at.y;
    return (u==1-map.Width() ? 1u : 0u) | (u==map.Width()-1 ? 2u : 0u)
        | (v==map.Width()+1 ? 4u : 0u) | (v==map.Width()+2*map.Height() ? 8u : 0u);
}

using Rings=std::vector<Contour>;

unsigned TouchedEdges(const MapDomain& map,std::span<const RegionSpan> spans)
{
    unsigned edges=0;
    for (auto row : spans)
        edges|=MapEdges(map,{row.first,row.y}) | MapEdges(map,{row.past-1,row.y});
    return edges;
}

bool OpenThinCoastalStrips(const MapDomain& map,Rings& rims,int openSide=-1)
{
    // Work in the projected coordinates of the map. Find the first
    // incident shore along each normal directly from the clipped rim.
    constexpr int maxReach=16;
    const int minU=1-map.Width(), maxU=map.Width()-1;
    const int minV=map.Width()+1, maxV=map.Width()+2*map.Height();
    struct Side { bool alongU; int rim, inward; };
    const std::array sides{Side{true,minV,1},Side{true,maxV,-1},Side{false,minU,1},Side{false,maxU,-1}};
    const auto clipped=CombineRegionRims(MapRims(map),rims,RimOperation::Intersect,false);
    Rings extra;
    for (const auto side : sides) {
        // An inlet has a declared opening. Its other three banks
        // deliberately leave room inside the playable surface.
        if (openSide>=0 && (side.alongU ? 2 : 0)+(side.inward<0)!=openSide) continue;
        const int first=side.alongU ? minU : minV, last=side.alongU ? maxU : maxV;
        const int minimumRun=std::max(16,(last-first+1)*3/10);
        std::vector<int> depths(last-first+1,maxReach+1);
        for (const auto& ring : clipped) for (auto e : ring.Edges()) {
            const auto p=e.Low();
            const int u=p.x-p.y,v=p.x+p.y;
            auto& depth=depths[(side.alongU ? u : v)-first];
            depth=std::min(depth,side.inward*((side.alongU ? v : u)-side.rim));
        }
        const auto behindStrip=[&](int station) {
            const int depth=depths[station-first];
            return depth>1 && depth<=maxReach;
        };
        for (int start=first; start<=last;) {
            if (!behindStrip(start)) { ++start; continue; }
            int stop=start+1;
            while (stop<=last && behindStrip(stop)) ++stop;
            if (stop-start>=minimumRun) {
                // Clip the outside component of this strip to the actual
                // bank. A return behind the bank is a different component.
                const int limit=side.rim+side.inward*maxReach;
                const int a=std::min(side.rim,limit),b=std::max(side.rim,limit);
                const int u0=side.alongU ? start : a,u1=side.alongU ? stop-1 : b;
                const int v0=side.alongU ? a : start,v1=side.alongU ? b : stop-1;
                std::vector<RegionSpan> band;
                for (int y=0; y<map.Extent(); ++y) {
                    const int begin=std::max(u0+y,v0-y),end=std::min(u1+y,v1-y);
                    if (begin<=end) band.push_back({y,begin,end+1});
                }
                const auto cut=CombineRegionRims(OutlineRegionSpans(band,true),clipped,RimOperation::Subtract);
                for (const auto& part : RegionComponents(MapInterior(map,cut))) {
                    if (!TouchedEdges(map,part)) continue;
                    auto arcs=OutlineRegionSpans(part,false);
                    extra.insert(extra.end(),std::make_move_iterator(arcs.begin()),std::make_move_iterator(arcs.end()));
                }
            }
            start=stop;
        }
    }
    if (extra.empty()) return false;
    rims=CombineRegionRims(clipped,extra,RimOperation::Join,false);
    return true;
}

template<typename Enter>
std::vector<Point> VisitWater(const MapDomain& map,Point first,Enter enter)
{
    if (!map.Contains(first) || !enter(map.Index(first))) return {};
    std::vector<Point> visit{first};
    for (std::size_t i=0; i<visit.size(); ++i) for (const auto step : Direction) {
        const Point next=visit[i]+step;
        if (map.Contains(next) && enter(map.Index(next))) visit.push_back(next);
    }
    return visit;
}

bool HasConnectedCourse(const MapDomain& map,const WaterBody& river,const std::vector<RegionSpan>& spans)
{
    const auto edges=TouchedEdges(map,spans);
    const bool crosses=(edges&(edges-1))!=0;
    return edges && (river.lakeMouths.empty() ? crosses : !crosses)
        && std::ranges::all_of(river.course,[&](Point at){ return Covers(spans,at); })
        && RegionComponents(spans).size()==1;
}

bool ShapeWaterGuides(const HeightField& boundary,const WaterPlan& plan,WaterBody& body,
    std::size_t owner,std::span<const Point> anchors={},std::span<const RegionSpan> clearings={})
{
    const auto needsShape=[](const Contour& bank) { return !MeasureMacroReaches(bank).empty(); };

    const std::array sources{CurveRegionSource{static_cast<int>(owner),body.rims}};
    CurveRegionValues wet(boundary.Extent(),sources);
    auto view=boundary;
    auto protectedCells=plan.GuideLocks(boundary);
    // Simultaneously displaced banks share the original gap. Reserve
    // its dividing line until both guides have been shaped.
    if (body.rims.size()>1) {
        std::vector<int> nearest(protectedCells.size(),-1);
        std::vector<Point> pending;
        for (int i=0;i<int(body.rims.size());++i) for (auto e : body.rims[i].Edges()) {
            if (!e.InMap(boundary)) continue;
            const auto p=e.high;
            auto& rim=nearest[boundary.Index(p)];
            if (rim<0) { rim=i; pending.push_back(p); }
            else if (rim!=i) protectedCells[boundary.Index(p)]=true;
        }
        for (std::size_t i=0;i<pending.size();++i) {
            const auto p=pending[i];
            const auto a=boundary.Index(p);
            for (auto d : Direction) {
                const auto q=p+d;
                if (!boundary.Contains(q)) continue;
                const auto b=boundary.Index(q);
                if (wet[b]!=int(owner)) continue;
                if (nearest[b]<0) { nearest[b]=nearest[a]; pending.push_back(q); }
                else if (nearest[b]!=nearest[a]) {
                    protectedCells[a]=true;
                    protectedCells[b]=true;
                }
            }
        }
    }
    for (auto p : anchors) protectedCells[boundary.Index(p)]=true;
    // Initial shaping may swing the banks between stations, but a draft
    // course must still run inside its own face. Only the actual endpoints
    // remain landmarks after this survey.
    const auto station=[&](Point p) {
        if (boundary.Contains(p) && wet[boundary.Index(p)]==int(owner))
            protectedCells[boundary.Index(p)]=true;
    };
    std::ranges::for_each(body.course,station);
    for (const auto& path : body.tributaries) std::ranges::for_each(path,station);
    for (const auto& path : body.joinedRivers) std::ranges::for_each(path,station);
    // Keep the same structural clearings during guide styling that
    // constrained the original shoreline. They expire with the draft.
    for (const auto row : clearings) for (int x=row.first;x<row.past;++x) {
        const Point p{x,row.y};
        if (boundary.Contains(p)) protectedCells[boundary.Index(p)]=true;
    }
    // Exact turns preserve every unit edge. Shape a residential shore
    // once and carry its edit to the other members of that family. Ring
    // order may change when the sea is combined with river outlets.
    const auto& action=boundary.symmetry;
    std::set<std::size_t> shaped;
    if (action.Enabled() && action.Exact() && plan.primary.size()>=std::size_t(action.order)) {
        std::map<RimEdge,std::size_t> reference;
        for (std::size_t i=0;i<body.rims.size();++i)
            for (auto e : body.rims[i].Edges()) reference.emplace(e,i);
        const auto ownerOf=[&](const PrimaryIsland& island) {
            for (const auto& rim : island.rims) for (auto e : rim.Edges())
                if (auto p=reference.find(e);p!=reference.end()) return p->second;
            return body.rims.size();
        };
        const auto members=std::size_t(std::ranges::count(plan.primary,0,&PrimaryIsland::relayPeer))/action.order;
        for (std::size_t i=0;i<members;++i) {
            const auto id=ownerOf(plan.primary[i]);
            if (id>=body.rims.size()) continue;
            auto banks=ClipContourToMap(boundary,body.rims[id],owner);
            if (banks.size()!=1 || !banks.front().closed) continue;
            auto& source=banks.front();
            std::map<std::size_t,int> turns{{id,0}};
            for (int k=1;k<action.order;++k) {
                const auto peer=ownerOf(plan.primary[i+k*members]);
                if (peer>=body.rims.size()) break;
                const auto image=action.Image(source,k);
                if (image.Edges().size()!=body.rims[peer].Edges().size() ||
                    !std::ranges::all_of(image.Edges(),[&](RimEdge e) {
                        const auto found=reference.find(e);
                        return found!=reference.end() && found->second==peer;
                    })) break;
                turns[peer]=k;
            }
            if (int(turns.size())!=action.order || !needsShape(source)) continue;
            const auto start=source.Edges().front().high;
            ContourEditor(view,source,protectedCells,&wet).ShapeMacroGuide(CoordinateHash(start.x,start.y,0x67756964u),{},true);
            if (needsShape(source)) return false;
            for (auto [peer,k] : turns) {
                const auto edit=action.Image(source,k);
                if (needsShape(edit) || !std::ranges::all_of(edit.Edges(),[&](RimEdge e){ return e.InMap(boundary); }))
                    return false;
                RejoinVisibleArcs(boundary,body.rims[peer],{&edit,1});
                shaped.insert(peer);
            }
        }
    }
    for (auto& rim : body.rims) {
        if (shaped.contains(std::size_t(&rim-body.rims.data()))) continue;
        auto banks=ClipContourToMap(boundary,rim,owner);
        if (std::ranges::none_of(banks,needsShape)) continue;
        for (auto& bank : banks) {
            const auto start=bank.Edges().front().high;
            ContourEditor(view,bank,protectedCells,&wet).ShapeMacroGuide(CoordinateHash(start.x,start.y,0x67756964u),{},
                action.Enabled() && bank.closed);
            if (needsShape(bank)) return false;
        }
        RejoinVisibleArcs(boundary,rim,banks);
    }
    return true;
}

void InsertWaterBody(WaterPlan& plan,WaterBody region,std::vector<Contour> shores,int area)
{
    // The initial survey, relief contacts and path clearances all
    // publish their current banks here. A split may retire a basin.
    if (region.lakeFollowsRims && !region.lakeBasins.empty()) region.lakeBasins=region.rims;
    if (region.seaFollowsRims && !region.seaBasins.empty()) region.seaBasins=region.rims;
    for (auto& shore : shores) plan.shores.push_back(std::move(shore));
    if (!region.system) region.system=plan.regions.size()+1;
    plan.regions.push_back(std::move(region));
    plan.area+=area;
}

}

// Shape edited landing rims with the same macro rules as the initial
// sea. This is still a directed guide. No native piece is selected here.
void ShapeLandings(const HeightField& map,WaterPlan& water,std::span<const Point> anchors)
{
    auto& sea=water.regions.front();
    if (!ShapeWaterGuides(map,water,sea,1,anchors)) {
        for (const auto& rim:sea.rims) for (const auto& bank:ClipContourToMap(map,rim,1))
            if (!MeasureMacroReaches(bank).empty()) {
                const auto p=bank.Edges().front().high;
                throw std::runtime_error("unresolved island landing shape on "+std::to_string(bank.Edges().size())+
                    " edges near ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
            }
        throw std::runtime_error("unresolved projected island landing");
    }
    if (!WaterBodyConnected(map,sea))
        throw std::runtime_error("island landing disconnected the sea");
    RebuildWaterGuides(map,water);
    if (water.shores.size()!=water.primary.size())
        throw std::runtime_error("island landing changed the coast graph from "+
            std::to_string(water.primary.size())+" to "+std::to_string(water.shores.size())+" banks");
}

// Geometry for the initial placement survey only. Later edits and
// paving follow the current curves and actual fixed attachments.
std::vector<RegionSpan> WaterPlan::SurveyExtent(const MapDomain& map,Apron apron) const
{
    std::vector<RegionSpan> rows;
    for (const auto& body : regions) {
        const auto part=MapInterior(map,body.rims);
        rows.insert(rows.end(),part.begin(),part.end());
    }
    for (const auto& bank : shores) for (const auto e : bank.Edges())
        for (int dy=-ShoreClearance; dy<=ShoreClearance; ++dy) {
            // For a cliff following the shore, the ledge must also fit
            // at diagonal turns. A taxicab offset gives only 1/sqrt(2)
            // of the requested section there. Crossing surveys and the
            // upper rim use the very same normal distance.
            const int y=e.high.y+dy;
            const int r=apron==Apron::Valley ? int(std::sqrt(ShoreClearance*ShoreClearance-dy*dy)) :
                ShoreClearance-std::abs(dy);
            const auto [left,right]=map.AxisRange(y);
            const int a=std::max(left,e.high.x-r),b=std::min(right,e.high.x+r);
            if (a<=b) rows.push_back({y,a,b+1});
        }
    return UnionRegionSpans(std::move(rows));
}

int PlayableBankRoom()
{
    return ShoreClearance+ProfileFor(BoundaryFamily::Shore).curve.maximumOffset;
}

int PlanBody(const HeightField& boundary,WaterPlan& plan,WaterBody region,
    std::span<const RegionSpan> clearings,std::string* issue)
{
    const auto conflict=[&](std::string_view what,Point p) {
        if (issue) *issue=std::string(what)+" at ("+std::to_string(p.x)+","+std::to_string(p.y)+")";
        return 0;
    };
    if (region.rims.empty()) return 0;
    auto shores=ClipBanks(boundary,region,plan.regions.size()+1);
    auto inside=RegionInterior(region.rims,boundary.Extent());
    // Record provenance before shaping. Ring order and cyclic origins
    // are immaterial. A river joined to a lake or sea leaves a proper
    // subset and must not inherit its water classification upstream.
    const auto whole=[&](const auto& basin) {
        return !basin.empty() && std::ranges::equal(RegionInterior(basin,boundary.Extent()),inside,
            [](RegionSpan a,RegionSpan b){return a.y==b.y && a.first==b.first && a.past==b.past;});
    };
    region.lakeFollowsRims=whole(region.lakeBasins);
    region.seaFollowsRims=whole(region.seaBasins);
    const auto occupied=plan.SurveyExtent(boundary);
    if (TrimIncidentalContacts(boundary,region,shores,inside)) {
        shores=ClipBanks(boundary,region,plan.regions.size()+1);
        inside=RegionInterior(region.rims,boundary.Extent());
    }
    if (AbsorbExteriorCaps(boundary,region,shores,clearings,occupied)) {
        shores=ClipBanks(boundary,region,plan.regions.size()+1);
        inside=RegionInterior(region.rims,boundary.Extent());
    }
    const auto survey=[&]() {
        if (region.kind==WaterKind::River) {
            if (shores.size()<(region.lakeMouths.empty() ? 2u : 1u)) return 0;
            for (const auto& c:shores) if (!c.closed && c.Edges().size()<12)
                return conflict("short river bank ("+std::to_string(c.Edges().size())+" edges)",c.Edges().front().high);
        } else if (region.kind==WaterKind::Coast) {
            const bool open=std::ranges::any_of(shores,[](const Contour& c) { return !c.closed; });
            if (plan.primary.empty() ? !open : (open || shores.size()!=plan.primary.size())) return 0;
        } else if (shores.empty() || std::ranges::any_of(shores,[](const Contour& c) { return !c.closed; })) return 0;

        int area=0;
        for (const auto span : inside) for (int x=span.first; x<span.past; ++x) {
            const Point at{x,span.y};
            if (!boundary.Contains(at)) continue;
            if (Covers(occupied,at) || boundary.Level(at)!=0) return conflict("water interior overlaps occupied ground",at);
            ++area;
        }
        for (const auto& shore : shores) for (const auto& edge : shore.Edges())
            for (int dy=-ShoreClearance; dy<=ShoreClearance; ++dy) for (int dx=-ShoreClearance; dx<=ShoreClearance; ++dx) {
                const auto at=edge.high+Point{dx,dy};
                if (boundary.Contains(at) && (boundary.Level(at)!=0 || Covers(occupied,at)))
                    return conflict("shore clearance from ("+std::to_string(edge.high.x)+","+
                        std::to_string(edge.high.y)+") overlaps occupied ground",at);
            }
        return area;
    };
    int area=survey();
    if (!area) return 0;
    if (std::ranges::any_of(shores,[](const Contour& bank) { return !MeasureMacroReaches(bank).empty(); })) {
        if (!ShapeWaterGuides(boundary,plan,region,plan.regions.size()+1,{},clearings))
            return conflict("unresolved shoreline shape",shores.front().Edges().front().high);
        shores=ClipBanks(boundary,region,plan.regions.size()+1);
        inside=RegionInterior(region.rims,boundary.Extent());
        area=survey();
        if (!area) return 0;
    }

    for (auto& bank : shores) bank.low=region.level;
    InsertWaterBody(plan,std::move(region),std::move(shores),area);
    return area;
}

namespace
{
WaterPlan EmptyWaterPlan(const HeightField&,int target,WaterLayout layout=WaterLayout::Inland)
{
    WaterPlan plan;
    plan.target=target;
    plan.layout=layout;
    return plan;
}

void AddCourses(WaterBody& body,const WaterBody& river)
{
    if (body.course.empty()) body.course=river.course;
    else if (!river.course.empty()) body.joinedRivers.push_back(river.course);
    body.openMouths.insert(river.openMouths.begin(),river.openMouths.end());
    body.joinedRivers.insert(body.joinedRivers.end(),river.joinedRivers.begin(),river.joinedRivers.end());
    body.tributaries.insert(body.tributaries.end(),river.tributaries.begin(),river.tributaries.end());
    body.bankWidths.insert(body.bankWidths.end(),river.bankWidths.begin(),river.bankWidths.end());
    body.lakeMouths.insert(body.lakeMouths.end(),river.lakeMouths.begin(),river.lakeMouths.end());
    if (!river.lakeBasins.empty())
        body.lakeBasins=CombineRegionRims(body.lakeBasins,river.lakeBasins,RimOperation::Join,false);
}

bool EndRiverInLake(const HeightField& map,WaterBody& river,int span,std::uint32_t seed)
{
    const auto at=river.course.back();
    const int width=span+(seed%2 ? span/10 : -span/10), height=2*span-width;
    const int left=at.x-width/2, top=at.y-height/2;
    for (const int x : {left-2,left+width+1}) for (const int y : {top-2,top+height+1})
        if (!map.Contains({x,y})) return false;
    const auto lake=PlanLakeRims(at,width,height,seed);
    auto basin=RegionInterior(lake,map.Extent());
    if (!std::ranges::any_of(basin,[&](RegionSpan row) {
        return row.y==at.y && row.first<at.x && row.past>at.x+1;
    })) return false;
    river.lakeBasins=lake;
    river.rims=CombineRegionRims(lake,river.rims,RimOperation::Join,false);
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
    network.lakeBasins=rims;
    network.rims=std::move(rims);
    auto staged=EmptyWaterPlan(map,plan.target,plan.layout);
    staged.anchors=plan.anchors;
    for (std::size_t id=0; id<plan.regions.size(); ++id) {
        const auto& river=plan.regions[id];
        if (joins[id]) {
            network.rims=CombineRegionRims(network.rims,river.rims,RimOperation::Join,false);
            AddCourses(network,river);
        } else {
            auto shores=ClipBanks(map,river,staged.regions.size()+1);
            const int area=RegionArea(map,existing[id]);
            InsertWaterBody(staged,river,std::move(shores),area);
        }
    }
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
            if (RegionArea(map,RegionInterior(rings,map.Extent()))>target+tolerance) continue;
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

// A basin can leave a long, apparently dry strip entirely outside
// LocalSize. Measure the playable bank envelope before allocating area:
// clipping the completed basin would spend quota outside this envelope.
auto PlayableBasin(const MapDomain& map,int opening)
{
    const auto local=map.LocalSize();
    const int u0=2*local.left-map.Width()+1,u1=u0+2*local.width-2;
    const int v0=map.Width()+2*local.top+1,v1=v0+2*local.height+1;
    const int room=PlayableBankRoom();
    return [=](Point p) {
        const int u=p.x-p.y,v=p.x+p.y;
        return (opening==0 || u>=u0+room) && (opening==1 || u<=u1-room)
            && (opening==2 || v>=v0+room) && (opening==3 || v<=v1-room);
    };
}

WaterPlan PlanBroadLake(const HeightField& map,int target,int openSide,std::uint32_t seed)
{
    const bool enclosed=openSide<0;
    const int sizeLimit=map.Extent();
    const double drift=(static_cast<int>((seed>>16)%11)-5)*.005;
    const auto touch=enclosed ? 0u : 1u<<openSide;
    const auto allowed=PlayableBasin(map,openSide);
    int span=std::clamp(static_cast<int>(std::sqrt(target/(enclosed ? .72 : .56))),12,sizeLimit);
    const int tolerance=WaterPlan::DraftTolerance(target);
    for (int attempt=0; attempt<5; ++attempt) {
        const double reach=.65+.035*attempt;
        const double u=openSide==0 ? -reach : openSide==1 ? reach : drift;
        const double v=openSide==2 ? -reach : openSide==3 ? reach : -drift;
        auto rims=PlanBroadLakeRims(map,MapRelative(map,u,v),span,target,openSide,seed,allowed);
        const auto rows=MapInterior(map,rims);
        const unsigned edges=TouchedEdges(map,rows);
        int area=RegionArea(map,rows);
        if (edges==touch && std::abs(area-target)<=tolerance) {
            auto layout=enclosed ? WaterLayout::BroadLake : WaterLayout::Inlet;
            if (!enclosed && OpenThinCoastalStrips(map,rims,openSide) && TouchedEdges(map,MapInterior(map,rims))!=touch)
                layout=WaterLayout::Coastal;
            auto plan=EmptyWaterPlan(map,target,layout);
            // Shaping a long bank can move more area than the native
            // shoulders. Size the basin from its adopted directed rims.
            const int shaped=PlanBody(map,plan,{enclosed ? WaterKind::Lake : WaterKind::Coast,{},std::move(rims),{},{},{}});
            if (shaped && std::abs(shaped-target)<=tolerance) return plan;
            if (shaped) area=shaped;
        }
        const int adjusted=ResizeBasin(span,target,area,sizeLimit);
        if (edges&~touch) span=std::max(12,std::min(adjusted,span-4));
        else if (edges!=touch) span=std::min(sizeLimit,std::max(adjusted,span+4));
        else span=adjusted;
    }
    return {};
}

}

constexpr int MinimumDryGap=6;

void CloseNarrowGaps(const MapDomain& map,std::vector<Contour>& rims)
{
    // The same interval operation on both axes. Transposition
    // exchanges the two axes and reverses the winding.
    const auto transpose=[](const Rings& source) {
        Rings result;
        for (const auto& ring : source) {
            std::vector<RimEdge> edges;
            for (auto it=ring.Edges().rbegin(); it!=ring.Edges().rend(); ++it)
                edges.push_back({{it->high.y,it->high.x},it->outward^3});
            result.emplace_back(0,true,std::move(edges));
        }
        return result;
    };
    for (int axis=0; axis<2; ++axis) {
        std::vector<RegionSpan> joined;
        for (auto r : RegionInterior(rims,map.Extent())) {
            if (!joined.empty() && r.y==joined.back().y && r.first-joined.back().past<MinimumDryGap)
                joined.back().past=r.past;
            else joined.push_back(r);
        }
        rims=transpose(OutlineRegionSpans(joined,false));
    }
    const auto outside=CombineRegionRims(MapRims(map),rims,RimOperation::Subtract);
    for (const auto& pocket : RegionComponents(MapInterior(map,outside))) {
        if (RegionArea(map,pocket)>64 || TouchedEdges(map,pocket)) continue;
        rims=CombineRegionRims(rims,OutlineRegionSpans(pocket,false),RimOperation::Join,false);
    }
}


std::vector<RegionSpan> ConnectMouthEdges(const MapDomain& map,std::vector<Contour>& joined)
{
    auto rows=MapInterior(map,joined);
    // Clipping a continuous mouth against a diagonal map edge may
    // leave two consecutive lip cells touching only at a vertex. Use
    // the interior elbow of that same lip, as required by MouthOpening.
    // Never extend an inlet or join two disjoint edge intervals.
    std::vector<RegionSpan> elbows;
    for (auto row:rows) for (int x:{row.first,row.past-1}) {
        const Point p{x,row.y};
        const auto sides=MapEdges(map,p);
        if (!sides) continue;
        for (int dx:{-1,1}) {
            const Point next{x+dx,p.y+1};
            if (!(MapEdges(map,next)&sides) || !Covers(rows,next)) continue;
            const Point q=map.Contains({next.x,p.y}) ? Point{next.x,p.y} : Point{x,next.y};
            if (map.Contains(q) && !Covers(rows,q)) elbows.push_back({q.y,q.x,q.x+1});
        }
    }
    if (!elbows.empty()) {
        joined=CombineRegionRims(joined,OutlineRegionSpans(UnionRegionSpans(std::move(elbows)),false),
            RimOperation::Join,false);
        rows=MapInterior(map,joined);
    }
    return rows;
}

// Two separate through channels share one dry shoulder. The survey of
// the first bank uses a diamond and the incoming bank a square. Their
// sum has axial radius 2r and diagonal (taxicab) radius 3r. Split that
// envelope at the midpoints of opposing contacts, independent of which
// channel is registered first. Integer rounding leaves a dry face on
// either side. A confluence, river station or outlet must survive.
static void ShareRiverShoulders(const MapDomain& map,std::vector<WaterBody>& systems)
{
    if (systems.size()<2) return;
    constexpr int r=ShoreClearance;
    std::vector<std::vector<Point>> banks;
    for (const auto& body:systems) {
        auto& bank=banks.emplace_back();
        for (const auto& rim:body.rims) for (auto edge:rim.Edges())
            if (edge.InMap(map)) bank.push_back(edge.high);
        std::ranges::sort(bank);
        bank.erase(std::unique(bank.begin(),bank.end()),bank.end());
    }
    std::vector<RegionSpan> strip;
    for (std::size_t i=0;i<banks.size();++i) for (std::size_t j=0;j<i;++j) {
        const auto& left=banks[i];
        const auto& right=banks[j];
        // A cap can see a whole flank of the other channel. Splitting
        // every oblique chord would shave off both caps. Keep opposing
        // contacts within one grid step of both nearest fronts, measured
        // in thirds of the square-plus-diamond clearance.
        std::vector<int> from(left.size(),6*r+1),to(right.size(),6*r+1);
        struct Contact {std::size_t a,b; int distance;};
        std::vector<Contact> conflicts;
        for (std::size_t a=0;a<left.size();++a) {
            const auto p=left[a];
            for (auto it=std::ranges::lower_bound(right,p.x-2*r,{},&Point::x);
                it!=right.end() && it->x<=p.x+2*r;++it) {
                const int dx=std::abs(it->x-p.x),dy=std::abs(it->y-p.y);
                const int distance=std::max({3*dx,3*dy,2*(dx+dy)});
                if (distance>6*r) continue;
                const auto b=std::size_t(it-right.begin());
                from[a]=std::min(from[a],distance);
                to[b]=std::min(to[b],distance);
                conflicts.push_back({a,b,distance});
            }
        }
        std::set<Point> centers;
        for (auto [a,b,d]:conflicts) if (d<=std::min(from[a],to[b])+3)
            centers.insert(left[a]+right[b]);
        // At a bend the mutual-nearest contacts can jump from one
        // flank to the other. Fill only the missing chords bracketed
        // by two nearby contacts, without extending either cap.
        const auto anchors=centers;
        for (auto [a,b,d]:conflicts) {
            const auto mid=left[a]+right[b];
            if (anchors.contains(mid)) continue;
            for (auto it=anchors.lower_bound({mid.x-r,mid.y-r});
                it!=anchors.end() && it->x<=mid.x+r;++it) {
                const auto v=mid-*it;
                if (std::abs(v.y)>r) continue;
                const auto other=mid+v;
                if (anchors.contains(other)) { centers.insert(mid); break; }
            }
        }
        for (const auto mid:centers) {
            for (int y=std::max(0,(mid.y-2*r-1)/2);y<=std::min(map.Extent()-1,(mid.y+2*r+2)/2);++y) {
                const int span=std::min(2*r+2,3*r+2-std::abs(2*y-mid.y));
                const auto [first,last]=map.AxisRange(y);
                const int lo=std::max(first,(mid.x-span+1)/2),hi=std::min(last,(mid.x+span)/2);
                if (lo<=hi) strip.push_back({y,lo,hi+1});
            }
        }
    }
    if (strip.empty()) return;
    auto cut=OutlineRegionSpans(UnionRegionSpans(std::move(strip)),true);
    std::vector<std::vector<Contour>> result;
    for (const auto& body:systems) {
        auto& rims=result.emplace_back(CombineRegionRims(body.rims,cut,RimOperation::Subtract,false));
        const auto part=MapInterior(map,rims);
        const auto kept=[&](const auto& path) {
            return std::ranges::all_of(path,[&](Point p){return !map.Contains(p) || Covers(part,p);});
        };
        if (!kept(body.course) || !std::ranges::all_of(body.tributaries,kept)
            || !std::ranges::all_of(body.joinedRivers,kept)
            || !ConnectedInLocalSize(map,rims,body.level)) return;
    }
    for (std::size_t i=0;i<systems.size();++i) {
        auto& body=systems[i];
        auto& rims=result[i];
        // The interior stations are still a draft. Re-centre a station
        // whose section was narrowed by this split, leaving both lips
        // and all joins in place. Measure both sides on the new ribbon.
        const auto inside=MapInterior(map,rims);
        const auto was=MapInterior(map,body.rims);
        const auto adjust=[&](auto& course) {
            const auto source=course;
            for (std::size_t j=1;j+1<course.size();++j) {
                auto& p=course[j];
                if (body.openMouths.contains(p)) continue;
                const auto t=source[j+1]-source[j-1];
                const auto length=std::hypot(t.x,t.y);
                if (!length) continue;
                const auto step=[&](int n) {
                    return p+Point{int(std::lround(-n*t.y/length)),int(std::lround(n*t.x/length))};
                };
                const auto side=[&](int sign) {
                    int n=0;
                    while (Covers(inside,step(sign*(n+1)))) ++n;
                    return sign*n;
                };
                const int a=side(-1),b=side(1);
                if (Covers(was,step(a-1)) || Covers(was,step(b+1))) p=step((a+b)/2);
            }
        };
        adjust(body.course);
        for (auto& path:body.joinedRivers) adjust(path);
        body.rims=std::move(rims);
    }
}

std::vector<WaterBody> MergeRiverPaths(const MapDomain& map,std::vector<WaterBody> paths)
{
    // Connectivity is determined on the in-frame ribbons, not their
    // extensions outside the board. One new path can join several bodies.
    std::vector<WaterBody> systems;
    for (auto& path:paths) {
        const auto spans=MapInterior(map,path.rims);
        for (auto it=systems.begin();it!=systems.end();) {
            if (!RegionSpansMeet(spans,MapInterior(map,it->rims))) { ++it; continue; }
            path.rims=CombineRegionRims(path.rims,it->rims,RimOperation::Join,false);
            AddCourses(path,*it);
            it=systems.erase(it);
        }
        systems.push_back(std::move(path));
    }
    for (auto& body:systems) if (!body.joinedRivers.empty()) {
        CloseNarrowGaps(map,body.rims);
        ConnectMouthEdges(map,body.rims);
    }
    ShareRiverShoulders(map,systems);
    return systems;
}

// Both reaches already have their surveyed widths and shared mouth.
// Only the outward additions made to vary diagonal runs may give way.
// A tip can be peeled if its remaining neighbours still meet along
// the inside row and the edit cannot reopen a short dry cleft.
static int FitRiverMargins(const MapDomain& map,const RiverMargins& margins,
    std::span<const RegionSpan> trunk,std::span<const RegionSpan> arm,
    std::vector<RegionSpan>& rows,const std::set<Point>& stations,int excess)
{
    struct Tip { std::size_t row; int side,depth; Point at; };
    std::vector<Tip> options;
    const auto adjustable=[&](Point p) {
        return (Covers(margins.trunk,p) && !Covers(arm,p)) ||
               (Covers(margins.arm,p) && !Covers(trunk,p));
    };
    for (std::size_t i=0;i<rows.size();++i) for (int side:{-1,1}) {
        const auto& r=rows[i];
        const int x=side<0 ? r.first : r.past-1;
        const auto begin=options.size();
        for (int t=0;t<r.past-r.first-1;++t) {
            const Point p{x-side*t,r.y};
            if (!adjustable(p) || !map.InsideLocalSize(p,0) || stations.contains(p)) break;
            options.push_back({i,side,0,p});
        }
        for (auto j=begin;j<options.size();++j) options[j].depth=int(options.size()-j);
    }
    // Reduce the most pronounced protrusions before touching small ones.
    std::ranges::stable_sort(options,std::greater{},&Tip::depth);
    int removed=0;
    for (const auto& tip:options) {
        if (removed>=excess) break;
        auto& row=rows[tip.row];
        const auto p=tip.at;
        if ((tip.side<0 ? row.first : row.past-1)!=p.x || row.past-row.first<=1) continue;
        const auto clear=[&](int dy) {
            if (Covers(rows,p+Point{0,dy})) return Covers(rows,p+Point{-tip.side,dy});
            for (int j=2;j<MinimumDryGap;++j)
                if (Covers(rows,p+Point{0,j*dy})) return false;
            return true;
        };
        if ((Covers(rows,p+Point{0,-1}) && Covers(rows,p+Point{0,1})) || !clear(-1) || !clear(1)) continue;
        if (tip.side<0) ++row.first;
        else --row.past;
        ++removed;
    }
    return removed;
}

std::optional<WaterBody> JoinTributary(const HeightField& map,const WaterBody& river,
    WaterBody branch,int branchWidth,int areaLimit,TributarySource source,std::string* issue,
    const RiverMargins* margins)
{
    const auto reject=[&](std::string what)->std::optional<WaterBody> {
        if (issue) *issue=std::move(what);
        return {};
    };
    const auto trunk=MapInterior(map,river.rims);
    if (branch.course.size()<8) return reject("short tributary");
    const auto junction=branch.course.back();
    const auto arm=MapInterior(map,branch.rims);
    const auto nearby=[&](RegionSpan r) {
        const int y=std::abs(r.y-junction.y);
        const int x=std::max({r.first-junction.x,junction.x-r.past+1,0});
        return x+y<=2*branchWidth;
    };
    const auto shared=CombineRegionRims(branch.rims,river.rims,RimOperation::Intersect);
    if (!std::ranges::any_of(MapInterior(map,shared),nearby)) return reject("missing confluence");
    const auto beyond=CombineRegionRims(branch.rims,river.rims,RimOperation::Subtract);
    const auto outside=MapInterior(map,beyond);
    if (source==TributarySource::MapEdge ? !TouchedEdges(map,outside) :
        TouchedEdges(map,outside) || !Covers(outside,branch.course.front())) return reject("lost inlet");
    auto joined=CombineRegionRims(OutlineRegionSpans(trunk,false),OutlineRegionSpans(arm,false),RimOperation::Join,false);
    CloseNarrowGaps(map,joined);
    // The transverse union can strand a tiny dry tip between two
    // consecutive exits of the same mouth on a diagonal map edge.
    // Remove just that positive, in-domain return. An inlet, island
    // or original course is never removed by this operation.
    for (const auto& ring : Rings(joined)) for (const auto& arc : ClipContourToMap(map,ring,1)) {
        if (arc.closed) continue;
        const auto tip=SmallLoopRim(map,arc);
        if (!tip || TwiceDirectedArea(tip->Edges())<=0) continue;
        const auto part=RegionInterior({*tip},map.Extent());
        if (std::ranges::all_of(part,[&](RegionSpan r) {
            return map.Contains({r.first,r.y}) && map.Contains({r.past-1,r.y});
        })) joined=CombineRegionRims(joined,std::span(&*tip,1),RimOperation::Join,false);
    }
    auto rows=ConnectMouthEdges(map,joined);
    if (!std::ranges::all_of(branch.course,[&](Point at){ return Covers(rows,at); })) return reject("exposed course");
    int size=RegionArea(map,rows);
    if (size>areaLimit && margins) {
        const int excess=size-areaLimit;
        std::set<Point> stations(river.course.begin(),river.course.end());
        stations.insert(branch.course.begin(),branch.course.end());
        if (FitRiverMargins(map,*margins,trunk,arm,rows,stations,excess)==excess) {
            joined=OutlineRegionSpans(rows,false);
            size=RegionArea(map,rows);
        }
    }
    if (size>areaLimit) return reject("area "+std::to_string(size)+" exceeds "+std::to_string(areaLimit));
    if (RegionComponents(rows).size()!=1) return reject("separated reaches");
    auto network=river;
    network.rims=std::move(joined);
    network.openMouths.insert(branch.openMouths.begin(),branch.openMouths.end());
    network.tributaries.push_back(std::move(branch.course));
    network.bankWidths.insert(network.bankWidths.end(),branch.bankWidths.begin(),branch.bankWidths.end());
    return network;
}

namespace
{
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
    const auto trunk=MapInterior(map,river.rims);
    const int trunkArea=RegionArea(map,trunk);
    for (const auto& reach : std::span(reaches).first(std::min<std::size_t>(12,reaches.size()))) {
        auto branch=PlanWindingTributary(map,branchWidth,reach.seed,reach.inlet,reach.junction,river.course);
        if (auto joined=JoinTributary(map,river,std::move(branch),branchWidth,trunkArea+budget)) return joined;
    }
    return {};
}

Rings TrimCoastalTips(const MapDomain& map,const Rings& coast)
{
    // Open the outline relative to the domain. The outer perimeter
    // never erodes a lobe which continues beyond the edge of the map.
    constexpr int depth=2;
    auto outside=CombineRegionRims(MapRims(map),coast,RimOperation::Subtract);
    auto interior=CombineRegionRims(coast,ExpandRegionRims(map,outside,depth),RimOperation::Subtract);
    return ExpandRegionRims(map,interior,depth);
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
    Rings channels;
    for (const auto& river : rivers.regions)
        channels.insert(channels.end(),river.rims.begin(),river.rims.end());
    const auto boundary=MapRims(map);

    // Leave room in the final water-volume tolerance for the native
    // shoreline's first-pass adjustments, which accumulate on a long coast.
    const int tolerance=WaterPlan::DraftTolerance(target);
    for (int attempt=0; attempt<5; ++attempt) {
        Rings lobes;
        std::size_t lobe=0;
        for (const auto [normal,along] : anchors) {
            const double across=normal*(side%2 ? -1. : 1.);
            const auto site=MapRelative(map,.96*(side<2 ? across : along),.96*(side<2 ? along : across));
            const auto shape=PlanLakeRims(site,span,span,CoordinateHash(static_cast<int>(lobe++),side,salt));
            lobes.insert(lobes.end(),shape.begin(),shape.end());
        }
        auto coast=TrimCoastalTips(map,CombineRegionRims(boundary,lobes,RimOperation::Intersect));
        auto systems=CombineRegionRims(coast,CombineRegionRims(boundary,channels,RimOperation::Intersect),
            RimOperation::Join,false);
        CloseNarrowGaps(map,systems);
        OpenThinCoastalStrips(map,systems);
        auto rows=MapInterior(map,systems);
        const int area=RegionArea(map,rows);
        if (std::abs(area-target)<=tolerance) {
            // The corner belongs to the combined coast, including its
            // river mouths. Give a dry tip a rounded continuation of the
            // nearest bank after smoothing the four free lobes. Include
            // it in the final area, not in the free lobes' scale estimate.
            if (corners && !systems.empty()) for (auto [u,v] : anchors) {
                const auto tip=MapRelative(map,u,v);
                if (Covers(rows,tip)) continue;
                double gap=std::numeric_limits<double>::max();
                for (const auto& ring : systems) for (const auto e : ring.Edges()) {
                    const auto d=e.Low()-tip;
                    gap=std::min(gap,std::hypot(d.x,d.y));
                }
                const int radius=int(std::ceil(gap))+ShoreClearance;
                std::vector<RegionSpan> cap;
                for (int dy=-radius;dy<=radius;++dy) {
                    const int width=int(std::sqrt(radius*radius-dy*dy));
                    cap.push_back({tip.y+dy,tip.x-width,tip.x+width+1});
                }
                const auto join=CombineRegionRims(boundary,OutlineRegionSpans(cap,false),RimOperation::Intersect);
                coast=CombineRegionRims(coast,join,RimOperation::Join);
                systems=CombineRegionRims(systems,join,RimOperation::Join,false);
                rows=MapInterior(map,systems);
            }
            auto candidate=EmptyWaterPlan(map,target,corners ? WaterLayout::FourCorners : WaterLayout::Coastal);
            bool accepted=true;
            for (const auto& part : RegionComponents(rows)) {
                auto rings=OutlineRegionSpans(part,false);
                auto basin=CombineRegionRims(rings,coast,RimOperation::Intersect);
                const bool alongEdge=!basin.empty();
                if (alongEdge && RegionArea(map,part)<=36) continue;
                WaterBody body{alongEdge ? WaterKind::Coast : WaterKind::Lake,{},std::move(rings),{},{},{}};
                body.seaBasins=std::move(basin);
                for (const auto& river : rivers.regions) if (!river.course.empty()
                    && Covers(part,river.course.front())) {
                    if (body.kind==WaterKind::Lake) body.kind=WaterKind::River;
                    AddCourses(body,river);
                }
                if (!PlanBody(map,candidate,std::move(body))) { accepted=false; break; }
            }
            if (accepted && std::abs(candidate.area-target)<=tolerance) return candidate;
        }
        span=ResizeBasin(span,target-riverArea,area-riverArea,map.Extent());
    }
    return {};
}

int CountDryRegions(const HeightField& map,const WaterPlan& plan,const WaterBody& channel)
{
    auto channels=channel.rims;
    for (const auto& river : plan.regions)
        channels.insert(channels.end(),river.rims.begin(),river.rims.end());
    const auto outside=CombineRegionRims(MapRims(map),channels,RimOperation::Subtract);
    return int(RegionComponents(MapInterior(map,outside)).size());
}
}

// Select complete families of lake guides. The sampling budget is per
// family. A candidate consumes space only if all corresponding banks fit.
// Area fraction of the free lake sampler's control box. This estimates
// a survey size only. The actual area is measured on the directed rings.
static constexpr double LakeBoxFraction=.65;
static constexpr int LakeBoxMinimum=12;

// Move one directed basin to the border. Its cut is an area quantile
// along the edge normal. This gives the water budget in one projection,
// including a bay fixed by reflection, without probing native bank pieces.
static std::vector<Rings> InletFamily(const HeightField& map,int area,std::uint32_t seed)
{
    const auto& action=map.symmetry;
    // Only use sides that are carried onto sides of the same rectangle.
    if (!action.Exact() || (action.order==4 && map.Width()!=map.Height())) return {};
    constexpr Point normals[]={{-1,1},{1,-1},{-1,-1},{1,1}};
    const int side=int(seed%std::size(normals));
    const auto normal=normals[side];
    const bool fixed=action.Map(action.center+normal)-action.Map(action.center)==normal;
    const int copies=fixed ? 1 : action.order;
    const int share=area/copies;
    // Start with room for both halves of the lobe. The ordinary closed
    // lake sampler uses the same estimate for the size of its control box.
    const int span=int(std::sqrt(2.*share/LakeBoxFraction));
    if (span<LakeBoxMinimum || span+2*ShoreClearance>std::min(map.Width(),map.Height())) return {};
    auto source=fixed ? PlanCentralRims(map,2*share,0,seed,true)
                      : PlanLakeRims(action.center,span,span,seed);
    std::vector<int> projections;
    for (const auto run : RegionInterior(source,map.Extent()))
        for (int x=run.first;x<run.past;++x) projections.push_back(x*normal.x+run.y*normal.y);
    if (share<=0 || projections.size()<=std::size_t(share)) return {};
    auto cut=projections.begin()+share-1;
    std::nth_element(projections.begin(),cut,projections.end());
    const int edge=side<2 ? map.Width()-1 : side==2 ? -map.Width()-1 : map.Width()+2*map.Height();
    const int steps=(edge-*cut+1)/2;
    if (steps<=0) return {};
    const Point shift{normal.x*steps,normal.y*steps};
    for (auto& ring : source) {
        auto edges=ring.Edges();
        for (auto& e : edges) e.high=e.high+shift;
        ring=Contour(ring.low,ring.closed,std::move(edges),ring.waterRegion,ring.heightStep);
    }

    const auto bounds=MapRims(map);
    std::vector<Rings> bodies;
    for (int k=0;k<copies;++k) {
        // Project the unclipped source. Clipping first would transfer the
        // one-cell north/south extent difference to the opposite shore.
        auto image=action.Images(source,k);
        auto rims=CombineRegionRims(bounds,image,RimOperation::Intersect,false);
        const auto hits=TouchedEdges(map,MapInterior(map,rims));
        if (!hits || (hits&(hits-1)) || rims.size()!=1) return {};
        const auto arms=ClipContourToMap(map,rims.front());
        if (arms.size()!=1 || arms.front().closed) return {};
        bodies.push_back(std::move(rims));
    }
    return bodies;
}

// A home and the next home delimit a front. A shared lake can use
// these fronts as its medial axes, leaving one dry route around the
// tips. The arms control which territories face the same water, not
// the detailed location of each bend of the shore.
static std::vector<Point> BasinFronts(const MapDomain& map,std::span<const StartPlan::Slot> homes,
    int area,int margin)
{
    const auto& action=map.symmetry;
    const int n=action.order;
    if (homes.size()<std::size_t(n) || homes.size()%n) return {};
    const int players=int(homes.size())/n;
    const double mid=action.sum*.5;
    const auto team=[&](int k) {
        double x=0,y=0;
        for (const auto& h : homes.subspan(k*players,players)) {
            x+=h.target.x-mid;
            y+=h.target.y-mid;
        }
        return std::pair{x/players,y/players};
    };
    const auto [x,y]=team(0);
    const auto [u,v]=team(1);
    // For two sides the perpendicular bisector extends in both
    // directions, even if the action fixes it pointwise.
    const double a=n==2 ? y-v : x+u,b=n==2 ? u-x : y+v;
    const double norm=std::hypot(a,b);
    if (norm<1) return {};
    const double half=std::max(ShoreClearance,ProfileFor(BoundaryFamily::Shore).curve.cornerRoom);
    // Allocate pi*w*w for the caps and 2*n*w*length for the arms.
    // Use the actual water quota to bound the reach at minimum width.
    double length=std::min(std::hypot(x,y),(area-std::numbers::pi*half*half)/(2*n*half));
    std::vector<std::pair<double,double>> rays;
    for (int k=0;k<n;++k) {
        auto [dx,dy]=action.Project(mid+a/norm,mid+b/norm,k);
        dx-=mid;
        dy-=mid;
        if (n==2 && k) { dx=-a/norm; dy=-b/norm; }
        rays.emplace_back(dx,dy);
        const auto room=[&](int size,double direction) {
            if (std::abs(direction)>0)
                length=std::min(length,(size-margin-1-half*std::numbers::sqrt2)/std::abs(direction));
        };
        room(map.Width(),dx-dy);
        room(map.Height(),dx+dy);
    }
    // Distinct arms need room for two banks and their intervening land.
    if (length*std::sin(std::numbers::pi/n)<=half) return {};
    std::vector<Point> tips;
    for (auto [dx,dy] : rays) tips.push_back({int(std::lround(dx*length)),int(std::lround(dy*length))});
    return tips;
}

// Give a large shared basin its dry banks in the same noise draw.
// For each household find the outermost complete set of usable shelves,
// up to the point where the nominal basin already leaves enough room.
// The outlets of the dry shelves face the playable perimeter. They
// influence the basin shape, not the final waypoints or native tiles.
static LandformPreference BasinBanks(const MapDomain& map,std::span<const StartPlan::Slot> homes,
    int area,int target)
{
    if (!area || homes.empty()) return {};
    const auto& action=map.symmetry;
    const PlayerOrbits formation(map,int(homes.size()));
    const int radius=MapGenControls::StartingPlotGrowRadius(area);
    const double desired=std::sqrt(target/std::numbers::pi)+radius+ShoreClearance;
    if (desired+radius<std::min(map.LocalSize().width,map.LocalSize().height)/std::numbers::sqrt2) return {};
    const double mid=action.sum*.5;
    const int margin=int(std::ceil(radius*std::numbers::sqrt2));
    const auto distance=[](Point d){ return d.x*d.x+d.y*d.y; };
    std::vector<Point> banks;
    using Group=std::array<Point,MapGenControls::MaximumPlayers>;
    const int reach=int(std::ceil(desired*desired)),separation=4*radius*radius;
    for (int m=0;m<formation.members;++m) {
        std::pair<int,int> best{-1,0};
        Group choice{};
        for (int y=1;y<map.Extent();++y) {
            const auto [lo,hi]=map.AxisRange(y);
            for (int x=lo;x<=hi;++x) {
                const int d=int((x-mid)*(x-mid)+(y-mid)*(y-mid));
                if (d<best.first) continue;
                int cost=0;
                Group group{};
                int k=0;
                for (;k<formation.order;++k) {
                    const auto p=group[k]=action.Plot({x,y},k);
                    if (!map.FitsInteriorShelf(p,0,0,margin)) break;
                    const auto close=[&](Point q){return distance(p-q)<separation;};
                    if (std::ranges::any_of(banks,close) || std::ranges::any_of(std::span(group).first(k),close)) break;
                    cost+=distance(p-homes[formation.Slot(m,k)].target);
                }
                if (k<formation.order) continue;
                const auto rank=std::pair{std::min(reach,d),-cost};
                if (rank>best) { best=rank; choice=group; }
            }
        }
        if (best.first<0) continue;
        banks.insert(banks.end(),choice.begin(),choice.begin()+formation.order);
    }
    if (banks.empty()) return {};
    return [banks=std::move(banks),radius,mid](Point p) {
        double nearest=std::numeric_limits<double>::infinity();
        for (auto q : banks) {
            const auto v=p-q;
            const double x=q.x-mid,y=q.y-mid;
            const double t=std::max(0.,(v.x*x+v.y*y)/std::max(1.,x*x+y*y));
            nearest=std::min(nearest,(v.x-t*x)*(v.x-t*x)+(v.y-t*y)*(v.y-t*y));
        }
        return std::sqrt(nearest)-radius;
    };
}

static WaterPlan SymmetricBasins(const HeightField& map,int target,std::uint32_t seed,
    std::span<const StartPlan::Slot> homes,int startArea)
{
    const auto& symmetry=map.symmetry;
    const int n=symmetry.order;
    auto plan=EmptyWaterPlan(map,target);
    const auto central=[&](int area,bool fronts) {
        // A self-mapped inland lake has to leave a playable outer bank
        // even after its corners move. Measure the inset in the projected
        // x+y / x-y coordinates used by the diamond and LocalSize.
        const auto local=map.LocalSize();
        const auto inset=std::max({local.left,local.top,map.Width()-local.left-local.width,
            map.Height()-local.top-local.height});
        const int margin=2*(inset+ShoreClearance+ProfileFor(BoundaryFamily::Shore).curve.cornerRoom);
        const auto arms=fronts ? BasinFronts(map,homes,area,margin) : std::vector<Point>{};
        auto basin=PlanCentralRims(map,area,margin,seed,true,arms,BasinBanks(map,homes,startArea,area));
        if (basin.empty()) return;
        const auto id=plan.regions.size();
        if (PlanBody(map,plan,{WaterKind::Lake,{},std::move(basin),{},{},{}}))
            plan.basinGroups.push_back({id});
    };
    // If a complete family and its shore aprons cannot fit on a ring,
    // a self-corresponding body uses the same water budget at the centre.
    constexpr int lakeMinimum=76;
    const double sector=std::sin(std::numbers::pi/n);
    const double reach=std::min(map.Width(),map.Height())/std::numbers::sqrt2;
    const double radius=std::max(0.,reach*sector/(1+sector)-ShoreClearance);
    const auto capacity=int(std::numbers::pi*radius*radius*n);
    const bool shared=seed%3==0;
    const bool common=shared || target>capacity || target<n*lakeMinimum ||
        bool(BasinBanks(map,homes,startArea,target));
    if (common) central(target,shared);
    // A second family shares the middle with a ring of satellite lakes.
    else if (seed%3==2 && (seed/3)%2==0 && target>=2*n*lakeMinimum) central(target/2,false);

    const int pitch=std::max(4,std::min(map.Width(),map.Height())/10);
    const int first=symmetry.center.x%pitch;
    std::vector<Point> sites;
    for (int y=first;y<map.Extent();y+=pitch) for (int x=first;x<map.Extent();x+=pitch)
        if (map.Contains({x,y})) sites.push_back({x,y});
    std::mt19937 random(seed);
    std::shuffle(sites.begin(),sites.end(),random);
    // Prefer sites that can spend the intended share. Otherwise the first
    // tiny end of a sector could claim the buffer of a whole lake.
    const auto capacityAt=[&](Point site) {
        double room=reach;
        for (int k=0;k<n;++k) {
            const auto p=symmetry.Map(site,k);
            const double side=std::min(map.Width()-std::abs(p.x-p.y),
                map.Height()-std::abs(p.x+p.y-symmetry.sum))/std::numbers::sqrt2;
            room=std::min(room,side-ShoreClearance);
            if (k) room=std::min(room,.5*std::hypot(site.x-p.x,site.y-p.y)-ShoreClearance);
        }
        return room;
    };
    const auto share=std::sqrt(std::max(0,target-plan.area)/(LakeBoxFraction*n))*.5;
    std::ranges::stable_sort(sites,std::greater{},[&](Point p){return std::min(share,capacityAt(p));});
    for (const auto site : sites) {
        const int budget=(target-plan.area)/n;
        if (budget<lakeMinimum) break;
        // The first basin slot can open onto the map edge. The other
        // arrangements are a shared central lake and separated lakes.
        if (!common && seed%3==1 && site==sites.front()) {
            auto bays=InletFamily(map,target-plan.area,seed/3);
            if (!bays.empty()) {
                auto draft=plan;
                draft.layout=bays.size()==1 ? WaterLayout::Inlet : WaterLayout::Coastal;
                const bool complete=std::ranges::all_of(bays,[&](Rings& rims) {
                    return PlanBody(map,draft,{WaterKind::Coast,{},std::move(rims),{},{},{}})!=0;
                });
                if (complete) plan=std::move(draft);
                continue;
            }
        }
        // Size from all map edges, adjacent basins and the bisectors of
        // the orbit. No axis may consume the next member's bank clearance.
        double room=capacityAt(site);
        for (int k=0;k<n && room>=6;++k) {
            const auto p=symmetry.Map(site,k);
            for (const auto& body : plan.regions) {
                if (Covers(body.rims,p)) { room=0; break; }
                for (const auto& rim : body.rims) for (const auto e : rim.Edges())
                    room=std::min(room,std::hypot(p.x-e.high.x,p.y-e.high.y)-2*ShoreClearance);
            }
        }
        const int span=std::min(int(std::sqrt(budget/LakeBoxFraction)),int(2*room));
        if (span<LakeBoxMinimum) continue;
        const auto salt=CoordinateHash(site.x,site.y,seed);
        const int skew=(salt&1) ? span/10 : -span/10;
        auto lake=PlanLakeRims(site,std::max(LakeBoxMinimum,span+skew),std::max(LakeBoxMinimum,span-skew),salt);
        if (lake.empty()) continue;
        WaterPlan draft=plan;
        std::vector<std::size_t> group;
        for (int k=0;k<n;++k) {
            const auto id=draft.regions.size();
            auto image=k ? symmetry.Images(draft.regions[group.front()].rims,k) : std::move(lake);
            if (!PlanBody(map,draft,{WaterKind::Lake,{},std::move(image),{},{},{}})) break;
            group.push_back(id);
        }
        if (int(group.size())!=n) continue;
        draft.basinGroups.push_back(std::move(group));
        plan=std::move(draft);
    }
    return plan;
}

static int InlandTarget(const HeightField& boundary,int density)
{
    const int size=boundary.Height()*(2*boundary.Width()-1);
    // Inland water ranges from fifteen percent at 60 to half at 100.
    const double fraction=density<=60 ? density/400. : .15+.35*(density-60)/40.;
    return static_cast<int>(std::lround(size*fraction));
}

static WaterPlan SelectWaterSystems(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed,
    std::span<const StartPlan::Slot> homes,int startArea)
{
    if (!density) return {};
    const int span=std::min(boundary.Width(),boundary.Height());
    const int size=boundary.Height()*(2*boundary.Width()-1);
    const int target=InlandTarget(boundary,density);
    const bool high=density>=70;
    const auto basinSeed=CoordinateHash(boundary.Width(),boundary.Height(),seed^0x4c414b45u);
    if (boundary.symmetry.Enabled()) return SymmetricBasins(boundary,target,basinSeed,homes,startArea);
    const auto basin=basinSeed%5;
    const auto ticket=WaterTicket(seed);
    if (density>=75 && boundary.Width()>=52 && boundary.Height()>=58 && ticket==InlandWater::Coast) {
        auto lake=PlanBroadLake(boundary,target,basin==0 ? -1 : static_cast<int>((basinSeed>>9)%4),basinSeed);
        if (!lake.regions.empty()) return lake;
    }

    auto plan=EmptyWaterPlan(boundary,target);
    const int tolerance=std::max(18,size/600);
    const int reach=std::max(40,(boundary.Width()+boundary.Height())*2/3);
    const bool branches=ticket==InlandWater::Fork || ticket==InlandWater::Fan;
    const double branchShare=branches ? std::clamp((reach-144)*.002,.16,.23) : 0.;
    const int riverGoal=high ? target/2 : target-static_cast<int>(target*branchShare*.42);
    const int capacity=high ? 1+CoordinateHash(seed,seed,0xd1a1deu)%3 : std::max(1,span/24);
    const int quota=ticket==InlandWater::Lake || ticket==InlandWater::Coast ? 0 :
        ticket==InlandWater::Parallel || ticket==InlandWater::Fan ? capacity : 1;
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
            const bool inlandMouth=!high && !course && density>=18 && ticket==InlandWater::Inland;
            const int terminalLength=inlandMouth ? std::max(40,reach*(35+static_cast<int>((rank>>20)%19))/100) : 0;
            auto river=PlanWindingRiver(boundary,fitWidth,density,cliffDensity!=0,rank,side,terminalLength);
            if (river.course.size()<8) continue;
            const int basinSpan=std::max(14,static_cast<int>(std::sqrt(remaining*.48)));
            if (inlandMouth && !EndRiverInLake(boundary,river,basinSpan,rank^0x4c414b45u)) continue;
            const auto rows=MapInterior(boundary,river.rims);
            if (!HasConnectedCourse(boundary,river,rows)) continue;
            const int area=RegionArea(boundary,rows);
            if (area>remaining+tolerance) continue;
            const int trunkLand=high ? CountDryRegions(boundary,plan,river) : landMasses;
            if (high && (trunkLand<=landMasses || trunkLand>quota+1)) continue;
            const int branchBudget=std::min(remaining-area,static_cast<int>(remaining*branchShare));
            if (branches && (!high || trunkLand<=quota)) {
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
    if ((high && ticket!=InlandWater::Lake) || ticket==InlandWater::Coast) {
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
    return plan;
}

WaterPlan PlanWaterGuides(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed,
    std::span<const StartPlan::Slot> homes,int startArea)
{
    auto plan=SelectWaterSystems(boundary,density,cliffDensity,seed,homes,startArea);
    // River/lake unions can remove or reorder drafts. Assign identity only
    // after those unions, before splitting a system into level reaches.
    for (std::size_t i=0; i<plan.regions.size(); ++i) plan.regions[i].system=i+1;
    return plan;
}

WaterPlan PlanWaterGuides(const HeightField& boundary,int density,int cliffDensity,std::uint32_t seed,
    StartPlan& settlement,int area,RegionalPlan& drawing,int highways)
{
    WaterPlan plan;
    plan.target=InlandTarget(boundary,density);
    if ((boundary.symmetry.Enabled() || settlement.slots.size()>=2) &&
        ComposeInland(boundary,settlement,area,cliffDensity,seed,plan,drawing,highways,density)) return plan;
    if (boundary.symmetry.Enabled())
        throw std::runtime_error("symmetric area plan rejected: "+std::string(drawing.selection.requested));
    auto systems=PlanWaterGuides(boundary,density,cliffDensity,seed,settlement.slots,area);
    // A small or crowded frame can use the ordinary water survey.
    // Keep its real shorelines and draw only the remaining relief.
    // Never publish the rejected composition as the selected layout.
    auto& art=drawing.composition;
    art.Draw(boundary,seed,cliffDensity,0,drawing.wave,int(settlement.slots.size()),0,false,false,1.,0.);
    art.drainage=systems.target ? settlement.drainage : InlandWater::None;
    const bool rivers=std::ranges::any_of(systems.regions,[](const auto& r){return !r.course.empty();});
    art.wet=rivers ? FreeComposition::Reaches : systems.area ? FreeComposition::Lakes : FreeComposition::Dry;
    drawing.selection.requested=FreeComposition::waters[art.wet];
    drawing.arrangement="local-survey";
    return systems;
}

CurveRegionValues DescribeWaterOwners(const MapDomain& ground,const WaterPlan& plan)
{
    if (plan.regions.empty()) return {};
    std::vector<CurveRegionSource> sources;
    sources.reserve(plan.regions.size());
    for (std::size_t i=0; i<plan.regions.size(); ++i)
        sources.push_back({static_cast<int>(i+1),plan.regions[i].rims});
    return CurveRegionValues(ground.Extent(),sources);
}

// Test the actual rings before accepting a changed shore or a new hole.
// Interior survey points can move. Each mouth and junction stays in the
// same connected water body, including where it enters the sea.
// Connectivity belongs to the playable part of a water body. Traversal
// can follow the full contour, but a detached exterior tail is optional.
namespace
{
struct WaterReach {
    bool present=false;
    Point start{};
    std::size_t local=0;

    void Include(const MapDomain& domain,int level,Point at) {
        present=true;
        if (!domain.InsideLocalSize(at,level)) return;
        if (local==0) start=at;
        ++local;
    }

    template<class Enter>
    bool Connected(const MapDomain& domain,int level,Enter enter) const {
        if (!local) return present;
        const auto reached=VisitWater(domain,start,enter);
        return std::size_t(std::ranges::count_if(reached,[&](Point at) {
            return domain.InsideLocalSize(at,level);
        }))==local;
    }
};
}

bool WaterBodyConnected(const HeightField& map,const WaterBody& body)
{
    const auto spans=RegionInterior(body.rims,map.Extent());
    const auto retained=[&](Point p) { return !map.Contains(p) || Covers(spans,p); };
    // If the survey sample is now dry, an island may surround it.
    // The receiving basin must still meet the connected channel.
    const auto receives=[&](Point sample) {
        if (retained(sample)) return true;
        if (!body.EndsInBasin(sample)) return false;
        for (const auto& lobe : RegionComponents(MapInterior(map,body.lakeBasins))) if (Covers(lobe,sample)) {
            const auto part=OutlineRegionSpans(lobe,true);
            return !CombineRegionRims(part,body.rims,RimOperation::Intersect).empty();
        }
        return false;
    };
    const auto endpoints=[&](const auto& path) {
        if (path.empty()) return true;
        for (auto p : {path.front(),path.back()})
            if (body.HoldsEndpoint(map,p) && !retained(p)) return false;
        return true;
    };
    if (!endpoints(body.course) || !std::ranges::all_of(body.tributaries,endpoints)
        || !std::ranges::all_of(body.joinedRivers,endpoints) || !std::ranges::all_of(body.lakeMouths,receives))
        return false;
    return ConnectedInLocalSize(map,body.rims,body.level);
}

void WaterPlan::CheckConnections(const HeightField& map,const char* context) const
{
    for (std::size_t i=0; i<regions.size(); ++i) if (!WaterBodyConnected(map,regions[i])) {
        if (requireContinuity) throw std::runtime_error(context);
        std::cout<<"ADVISORY "<<context<<" region="<<i+1<<'\n';
    }
}

// Inspect the current transition proposals, including their declared attachment space.
std::optional<Point> TransitionConflict(const WaterPlan& water,const FixedSpace& space,
    std::set<std::size_t>* affected)
{
    std::optional<Point> first;
    const auto mark=[&](Point p,std::size_t id) {
        if (!first) first=p;
        if (affected) affected->insert(id);
        return !affected;
    };
    // A proposed fixture already knows its footprint. Its index in
    // the committed curves can be absent, stale or shared by a peer.
    for (std::size_t id=0; id<water.junctions.size(); ++id) {
        const auto& joint=water.junctions[id];
        const auto seat=joint.Space();
        if (auto conflict=space.Conflict(seat)) {
            if (mark(conflict.cell,id)) return first;
            continue;
        }
        for (auto [p,z] : space.faces.Cells()) if (seat.Blocks(p) && mark(p,id)) return first;
    }
    return first;
}

// The same cut may pass through an outlet lip or through an interior
// bank. Only the outlet currently being retracted may lose its sample.
bool WaterBody::CarriesReach(std::span<const RegionSpan> part,std::optional<Point> released) const
{
    const auto retained=[&](Point p) {return (!released || p!=*released) && Covers(part,p);};
    const auto follows=[&](const auto& path) {return std::ranges::any_of(path,retained);};
    return follows(course) || std::ranges::any_of(tributaries,follows)
        || std::ranges::any_of(joinedRivers,follows) || follows(lakeMouths);
}

namespace
{
// Follow one wet interval along the diamond. Two consecutive edge
// cells meet diagonally, so their one interior neighbour must be wet too.
std::vector<Point> MouthOpening(const MapDomain& map,const CurveRegionValues& wet,int owner,Point lip)
{
    const auto water=[&](Point p) { return map.Contains(p) && wet[map.Index(p)]==owner; };
    if (!water(lip)) return {};
    // A unit diagonal step can leave the map from one cell inside the rim.
    unsigned side=MapEdges(map,lip);
    Point origin=lip;
    if (!side) for (auto d : Direction) {
        const auto p=lip+d;
        if (!water(p) || !MapEdges(map,p)) continue;
        if (side && side!=MapEdges(map,p)) return {};
        origin=p;
        side=MapEdges(map,p);
    }
    if (!side || (side&(side-1))) return {};
    std::vector<Point> opening{origin};
    for (int sign : {-1,1}) {
        const Point step{sign,(side&3) ? sign : -sign};
        for (Point p=origin+step; water(p) && (MapEdges(map,p)&side); p=p+step) {
            if (!water(p-Point{step.x,0}) && !water(p-Point{0,step.y})) break;
            opening.push_back(p);
        }
    }
    return opening;
}

// An outlet can retreat only on the part cut off from the survey
// course. All proposals use the same components of the current rims.
static std::vector<RegionSpan> DetachedReturns(const MapDomain& map,const WaterBody& body,
    const RimSet& remaining,const std::vector<bool>& locks,std::span<const Point> opening,
    std::span<const RegionSpan> removed,std::optional<Point> end)
{
    const auto basins=CombineRegionRims(body.lakeBasins,body.seaBasins,RimOperation::Join);
    bool carried=false;
    std::vector<RegionSpan> loose;
    for (const auto& part : RegionComponents(MapInterior(map,remaining))) {
        const auto inside=[&](Point p) { return Covers(part,p); };
        if (!opening.empty() && std::ranges::none_of(opening,inside)) continue;
        if (body.CarriesReach(part,end)) {
            carried=true;
            continue;
        }
        if (!removed.empty() && !RegionSpansMeet(part,removed)) continue;
        if (!basins.empty() && !CombineRegionRims(OutlineRegionSpans(part,true),basins,RimOperation::Intersect).empty())
            continue;
        if (!locks.empty() && std::ranges::any_of(part,[&](RegionSpan row) {
            for (int x=row.first; x<row.past; ++x) if (locks[map.Index({x,row.y})]) return true;
            return false;
        })) continue;
        loose.insert(loose.end(),part.begin(),part.end());
    }
    if (!carried) return {};
    return UnionRegionSpans(std::move(loose));
}
}

std::vector<RegionSpan> ChannelReturns(const MapDomain& map,const WaterBody& body,const std::vector<RegionSpan>& removed,
    const std::vector<bool>& locks)
{
    if (removed.empty() || body.course.empty()) return {};
    return DetachedReturns(map,body,body.rims,locks,{},removed,{});
}

std::set<Point> CoveredWaterOutlets(const MapDomain& map,const WaterPlan& water,
    const CurveRegionValues& wet,const std::set<Point>& footprint)
{
    const auto covered=[&](Point p) {
        return footprint.contains(p) || std::ranges::any_of(Direction,[&](Point d){return footprint.contains(p+d);});
    };
    std::set<Point> result;
    for (std::size_t i=0; i<water.regions.size(); ++i)
        for (const auto& [end,outlet] : water.regions[i].openMouths) {
            if (outlet.state!=WaterBody::Outlet::Free || !covered(outlet.lip)) continue;
            const auto opening=MouthOpening(map,wet,int(i+1),outlet.lip);
            if (!opening.empty() && std::ranges::all_of(opening,covered)) result.insert(end);
        }
    return result;
}

std::optional<ArcAnchor> BankSide(std::span<const Contour> rims,std::size_t basin,int side)
{
    if (!basin) return {};
    for (std::size_t i=0; i<rims.size(); ++i) {
        if (rims[i].waterRegion!=basin || (side==BoundaryProfile::RightLayer && rims[i].heightStep)) continue;
        return ArcAnchor{i,side,ArcAnchor::Region};
    }
    return {};
}

void ProjectWaterJoins(const MapDomain& ground,WaterPlan& water,const CurveRegionValues& wet,
    const std::set<Point>& occupied,const std::vector<bool>& locks,CurveFootprints* returns,
    std::span<const CurveFootprint> footprint,std::span<const Contour> incident)
{
    if (incident.empty()) incident=water.shores;
    std::set<int> outlets;
    if (returns) for (auto p : occupied) if (ground.Contains(p) && MapEdges(ground,p)) outlets.insert(wet[ground.Index(p)]);
    for (std::size_t i=0; i<water.regions.size(); ++i) {
        auto& body=water.regions[i];
        const auto projectEnd=[&](Point& at) {
            const auto mouth=body.openMouths.find(at);
            if (mouth==body.openMouths.end() || mouth->second.state!=WaterBody::Outlet::Free
                || (!locks.empty() && locks[ground.Index(at)])
                || std::ranges::find(body.lakeMouths,at)!=body.lakeMouths.end()) return;
            const int owner=int(i+1);
            if (!occupied.contains(at) && !outlets.contains(owner)) return;
            const auto opening=MouthOpening(ground,wet,owner,mouth->second.lip);
            if (opening.empty()) return;
            auto excluded=occupied;
            if (!footprint.empty() && std::ranges::all_of(opening,[&](Point p){return occupied.contains(p);})) {
                // The outer row may keep a wet face. The footprint and
                // its immediate dry face must still remain clear.
                excluded.clear();
                for (const auto& area : footprint) for (auto point : area.body)
                    VisitClearanceVicinity(ground,point,[&](Point p){excluded.insert(p);},1);
            }
            std::vector<Point> tips;
            if (returns && outlets.contains(owner)) {
                const std::vector<Point> envelope(excluded.begin(),excluded.end());
                const auto remaining=CombineRegionRims(body.rims,OutlineCellRegion(envelope,true),RimOperation::Subtract,false);
                for (auto row : DetachedReturns(ground,body,remaining,locks,opening,{},at))
                    for (int x=row.first; x<row.past; ++x) tips.push_back({x,row.y});
                excluded.insert(tips.begin(),tips.end());
                if (std::ranges::all_of(opening,[&](Point p){ return excluded.contains(p); })) return;
            }
            const auto bank=BankSide(incident,i+1,BoundaryProfile::RightLayer);
            if (!tips.empty() && !bank) return;
            if (excluded.contains(at)) {
                std::optional<Point> target;
                const auto distance=[&](Point p) {
                    const auto d=p-mouth->second.lip;
                    return std::abs(d.x)+std::abs(d.y);
                };
                for (auto p : opening) if (!excluded.contains(p) && (locks.empty() || !locks[ground.Index(p)])
                    && (!target || distance(p)<distance(*target))) target=p;
                if (!target) return;
                auto moved=body.openMouths.extract(mouth);
                at=moved.key()=*target;
                moved.mapped().state=WaterBody::Outlet::Placed;
                body.openMouths.insert(std::move(moved));
            }
            if (!tips.empty()) returns->push_back({std::move(tips),bank});
        };
        const auto projectEnds=[&](auto& path) {
            if (path.size()<2) return;
            projectEnd(path.front());
            projectEnd(path.back());
        };
        projectEnds(body.course);
        for (auto& path : body.joinedRivers) projectEnds(path);
        for (auto& branch : body.tributaries) {
            if (!branch.empty()) projectEnd(branch.front());
            if (branch.size()<2 || !occupied.contains(branch.back())) continue;
            const auto at=branch.back();
            if (std::ranges::find(body.lakeMouths,at)!=body.lakeMouths.end()) continue;
            const auto project=[&](const std::vector<Point>& parent) {
                const auto join=std::ranges::find(parent,at);
                if (join==parent.end() || join==parent.begin() || join+1==parent.end()) return false;
                // The two ends of this one occupied interval are the
                // only adjacent attachments. Never jump a dry reach.
                std::optional<Point> target;
                const auto distance=[&](Point p) { return std::abs(p.x-at.x)+std::abs(p.y-at.y); };
                for (int step : {-1,1}) {
                    for (auto it=join+step; it!=parent.begin() && it+1!=parent.end(); it+=step) {
                        if (!ground.Contains(*it) || wet[ground.Index(*it)]!=int(i+1)) break;
                        if (occupied.contains(*it)) continue;
                        if (!target || distance(*it)<distance(*target)) target=*it;
                        break;
                    }
                }
                if (target) branch.back()=*target;
                return true;
            };
            if (!project(body.course)) for (const auto& parent : body.joinedRivers) if (project(parent)) break;
        }
    }
}

std::vector<bool> WaterPlan::FixtureLocks(const MapDomain& ground) const
{
    std::vector<bool> locks(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    for (auto p : anchors) if (ground.Contains(p)) locks[ground.Index(p)]=true;
    for (auto [p,owner] : junctionOwner) locks[ground.Index(p)]=true;
    return locks;
}

std::vector<bool> WaterPlan::GuideLocks(const MapDomain& ground) const
{
    std::vector<bool> locks(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    for (auto p : anchors) if (ground.Contains(p)) locks[ground.Index(p)]=true;
    // The surrounding reservation excludes other bodies. Moving a
    // guide inside it must retain the actual frame, the two sides of
    // every seam and the first directed edge leaving each socket.
    const auto hold=[&](Point p){ if (ground.Contains(p)) locks[ground.Index(p)]=true; };
    const auto preserve=[&](RimEdge e){hold(e.high);hold(e.Low());};
    for (const auto& j : junctions) {
        const auto space=j.Space();
        for (auto p : space.body) hold(p);
        for (const auto& seam : j.seams) preserve(seam.edge);
        for (const auto& socket : j.shape->sockets)
            preserve(ApproachEdge(At(socket.port,j.origin),1));
    }
    return locks;
}

// A lake may accept a reach anywhere in its basin and a bound
// off-map outlet can slide. Only the remaining endpoints are landmarks.
static void VisitWaterEndpoints(const MapDomain& domain,const WaterPlan& water,const auto& visit)
{
    for (const auto& region : water.regions) {
        const auto endpoint=[&](Point p) {
            if (domain.Contains(p) && region.HoldsEndpoint(domain,p)) visit(region,p);
        };
        const auto ends=[&](const std::vector<Point>& path) {
            if (path.empty()) return;
            endpoint(path.front());
            if (path.back()!=path.front()) endpoint(path.back());
        };
        for (auto mouth : region.lakeMouths) endpoint(mouth);
        ends(region.course);
        for (const auto& branch : region.tributaries) ends(branch);
        for (const auto& course : region.joinedRivers) ends(course);
    }
}

void ProtectWaterEndpoints(const MapDomain& ground,const WaterPlan& water,std::vector<bool>& shoreLocks)
{
    VisitWaterEndpoints(ground,water,[&](const WaterBody&,Point p){shoreLocks[ground.Index(p)]=true;});
}

std::set<Point> WaterPlan::RetainedEndpoints(const MapDomain& domain) const
{
    std::set<Point> result;
    VisitWaterEndpoints(domain,*this,[&](const WaterBody& region,Point p) {
        // A projected through seam can still be awaiting attachment.
        // Do not preserve a temporary absence from its receiving face.
        if (Covers(region.rims,p)) result.insert(p);
    });
    return result;
}

// A shortcut from a moved junction to the rim can cross a settled
// home without touching its plot boundary. Retain the incident face
// of the home centre along with the actual channel endpoints.
std::set<Point> WaterPlan::BoundaryLandmarks(const MapDomain& domain) const
{
    auto points=RetainedEndpoints(domain);
    for (const auto& slot:settlement.slots)
        if (domain.Contains(slot.target)) points.insert(slot.target);
    return points;
}

bool FinalizeBankGuides(HeightField& ground,WaterPlan& plan,CurveRegionValues& wet,
    const std::vector<bool>& locks)
{
    // Survey the exposed arcs after fixed cuts, even if the road
    // layout moved no bank. Splitting a ring changes the fitted ends.
    std::vector<Contour> banks;
    bool changed=false;
    for (std::size_t i=0;i<plan.shores.size();++i) {
        if (MeasureMacroReaches(plan.shores[i]).empty()) continue;
        if (banks.empty()) {
            banks=plan.shores;
            if (wet.empty()) wet=DescribeWaterOwners(ground,plan);
        }
        auto& bank=banks[i];
        const auto start=bank.Edges().front().high;
        changed|=ContourEditor(ground,bank,locks,&wet).ShapeMacroGuide(CoordinateHash(start.x,start.y,0x67756964u))!=0;
    }
    if (changed) RejoinBankEdits(ground,plan,banks);
    return changed;
}

// A through cut can change the number of visible arcs. Transfer each
// edit by its original arc, including both owners of a shared edge.
// Hidden parts stay in place except for the actual swept perimeter.
static std::set<RimEdge> InternalWaterEdges(const WaterPlan& water)
{
    // Between the two water levels a hydraulic divide closes both
    // owners. It is not an exposed shore or an ordinary cliff.
    std::set<RimEdge> internal;
    for (auto [upper,lower] : water.drops) for (auto e : water.DropLine(upper,lower)) {
        internal.insert(e);
        internal.insert({e.Low(),e.outward^2});
    }
    for (const auto& joint : water.junctions) for (const auto& seam : joint.seams)
        if (seam.leftWater && seam.rightWater) {
            internal.insert(seam.edge);
            internal.insert({seam.edge.Low(),seam.edge.outward^2});
        }
    return internal;
}

// A terrace can acquire a wall just by touching an existing bank.
// Derive it from both closed owners before splitting their visible arcs.
std::set<RimEdge> WaterPlan::SharedBanks(const MapDomain& map,std::span<const RegionGuide> relief,
    std::span<const std::size_t> absorbed) const
{
    std::set<RimEdge> edges,walls;
    for (std::size_t i=1; i<relief.size(); ++i) if (absorbed.empty() || !absorbed[i])
        for (const auto& rim : relief[i].rims) for (auto e : rim.Edges())
            if (e.InMap(map)) edges.insert(e);
    for (auto e : InternalWaterEdges(*this)) edges.erase(e);
    for (const auto& body : regions) for (const auto& rim : body.rims)
        for (auto e : rim.Edges()) if (edges.contains(e)) walls.insert(e);
    return walls;
}

// Both unbound displacement and final attachment use the same
// exposed side of each declared apron. The adjacent water face
// is one edge past the native landing.
std::set<Point> WaterPlan::ExposedApron(const MapDomain& domain,const FixedSpace& space)
{
    std::set<Point> exposed;
    if (space.apron.empty()) return exposed;
    // Do not dilate across a bound wall. Only sockets declaring a dry
    // contact can extend the footprint beyond the actual apron.
    for (auto p : space.apron) if (domain.Contains(p)) exposed.insert(p);
    for (auto [p,z] : space.room.dryFeet.Cells())
        if (domain.Contains(p) && !domain.fixtures.All().SurfaceUse(p,z)) exposed.insert(p);
    return exposed;
}

std::map<FixtureId,std::set<Point>> WaterPlan::ExposedAprons(const MapDomain& domain)
{
    std::map<FixtureId,std::set<Point>> result;
    for (const auto& [id,space] : domain.fixtures.Items()) if (!space.apron.empty())
        result.emplace(id,ExposedApron(domain,space));
    return result;
}

void RejoinRegionEdits(const HeightField& ground,std::vector<RegionGuide>& regions,WaterPlan& water,
    std::span<const Contour> original,std::span<const Contour> edited,const FootprintAvoidance& edit)
{
    std::vector<std::size_t> absorbed(regions.size());
    RejoinRegionEdits(ground,regions,water,original,edited,edit,absorbed);
    if (std::ranges::any_of(absorbed,[](auto id){return id!=0;})) {
        const auto index=CompactRegions(regions,absorbed);
        for (auto& island : water.islands) island.relief=index.at(island.relief);
    }
}

void RejoinRegionEdits(const HeightField& ground,std::vector<RegionGuide>& regions,WaterPlan& water,
    std::span<const Contour> original,std::span<const Contour> edited,const FootprintAvoidance& edit,
    std::vector<std::size_t>& absorbed)
{
    using Rings=std::vector<Contour>;
    std::map<RimEdge,std::size_t> owners;
    for (std::size_t i=1; i<regions.size(); ++i)
        for (const auto& rim : regions[i].rims) for (auto e : rim.Edges()) {
            // Only an edge visible on both sides can own an editable arc.
            // Nested rings may share the same off-map closing segment.
            if (!e.InMap(ground)) continue;
            auto [it,inserted]=owners.emplace(e,i);
            if (!inserted) throw std::logic_error("duplicate directed relief edge at ("+
                std::to_string(e.high.x)+","+std::to_string(e.high.y)+") regions "+
                std::to_string(it->second)+" and "+std::to_string(i));
        }
    const auto owner=[&](const Contour& curve) {
        return RegionRoot(absorbed,owners.at(curve.Edges().front()));
    };
    // The edge exchange has already computed the union. Preserve the
    // untouched rings and use the same ancestry as a plateau union.
    if (!regions.empty()) for (auto [a,b] : edit.joined) {
        if (!original[a].heightStep) continue;
        const auto [keep,other]=std::minmax({owner(original[a]),owner(original[b])});
        if (keep==other) continue;
        if (RegionRoot(absorbed,regions[keep].parent)!=RegionRoot(absorbed,regions[other].parent)
            || regions[keep].heightDifference!=regions[other].heightDifference)
            throw std::logic_error("incompatible levels in curve union");
        auto& rings=regions[keep].rims;
        for (auto& rim : regions[other].rims) rings.push_back(std::move(rim));
        AbsorbRegionSource(regions,absorbed,keep,other);
    }
    // A shared edge may move into the previous position of another
    // edited arc. Remove the entire old set before adding any new edge.
    struct Change {
        std::set<RimEdge> removed,added,perimeter;
        void apply(std::set<RimEdge>& edges) const {
            for (auto e : removed) edges.erase(e);
            // Transfer the old hidden closure before adding the new rim.
            // The terminal seam can occupy the very edge being retired.
            for (auto e : perimeter) if (!edges.erase({e.Low(),e.outward^2})) edges.insert(e);
            edges.insert(added.begin(),added.end());
        }
    };
    std::map<Rings*,Change> changes;
    Change shared;
    bool banks=false;
    std::size_t next=0;
    for (std::size_t i=0; i<original.size()+edit.splitFrom.size(); ++i) {
        const auto& source=original[i<original.size() ? i : edit.splitFrom.at(i-original.size())];
        const auto* arc=std::ranges::binary_search(edit.retired,i) ? nullptr : &edited[next++];
        const auto seams=edit.seams.find(i);
        const bool replace=!arc || i>=original.size() || arc->Edges()!=source.Edges();
        if (!replace && seams==edit.seams.end() && !edit.perimeter.contains(i)) continue;
        const auto transfer=[&](Change& change) {
            if (replace && i<original.size()) change.removed.insert(source.Edges().begin(),source.Edges().end());
            if (replace && arc) change.added.insert(arc->Edges().begin(),arc->Edges().end());
            if (seams!=edit.seams.end()) {
                const auto& [before,after]=seams->second;
                change.removed.insert(before.begin(),before.end());
                change.added.insert(after.begin(),after.end());
            }
            if (auto delta=edit.perimeter.find(i); &change!=&shared && delta!=edit.perimeter.end())
                change.perimeter.insert(delta->second.begin(),delta->second.end());
        };
        if (source.heightStep && !regions.empty()) transfer(changes[&regions[owner(source)].rims]);
        if (source.waterRegion) {
            transfer(changes[&water.regions.at(source.waterRegion-1).rims]);
            banks=true;
            if (source.heightStep) transfer(shared);
        }
    }
    for (auto& [rings,change] : changes) {
        std::set<RimEdge> edges;
        for (const auto& rim : *rings) edges.insert(rim.Edges().begin(),rim.Edges().end());
        change.apply(edges);
        auto result=OrderRegionRims({edges.begin(),edges.end()});
        for (const auto& rim : result) if (!rim.closed) {
            const auto a=rim.Edges().front().Start(),b=rim.Edges().back().End();
            throw std::logic_error("curve edit left an open region from ("+std::to_string(a.x)+","+
                std::to_string(a.y)+") to ("+std::to_string(b.x)+","+std::to_string(b.y)+")");
        }
        *rings=std::move(result);
    }
    if (water.openContacts && !regions.empty()) {
        // A moved arm can end on an unchanged rim. Recompute common
        // ownership from the two sets of closed, directed curves.
        // A new overlap need not have had a shared source arc.
        auto walls=water.SharedBanks(ground,regions,absorbed);
        if (water.sharedEdges!=walls) {
            water.sharedEdges=std::move(walls);
            banks=true;
        }
    } else shared.apply(water.sharedEdges);
    if (!banks) return;
    RebuildWaterGuides(ground,water);
    if (!regions.empty() || water.openContacts) return;
    // Once the junctions are fixed, the directed visible runs own their
    // terminals. Reclosing a body can split a run at a perimeter vertex
    // or reorder disjoint rims. Match the complete directed face set.
    using Face=std::tuple<std::size_t,int,int,RimEdge>;
    std::set<Face> faces;
    for (const auto& bank : water.shores) for (auto e : bank.Edges())
        if (!faces.emplace(bank.waterRegion,bank.low,bank.heightStep,e).second)
            throw std::logic_error("ambiguous directed bank face");
    Rings visible;
    for (const auto& bank : edited) if (bank.waterRegion) {
        for (auto e : bank.Edges())
            if (!faces.erase({bank.waterRegion,bank.low,bank.heightStep,e}))
                throw std::logic_error("lost directed bank face after rejoin");
        visible.push_back(bank);
    }
    if (!faces.empty()) throw std::logic_error("unclaimed directed bank face after rejoin");
    water.shores=std::move(visible);
}

// Restore each edited visible run to its own original ring. Off-map
// closures, fixed seams and other water owners are never reconstructed
// from a sampled wet/dry grid. Local negotiations do not restyle the rim.
void RejoinBankEdits(const HeightField& ground,WaterPlan& plan,std::span<Contour> banks)
{
    if (banks.size()!=plan.shores.size()) throw std::logic_error("lost original water arcs");
    // Rejoin by the original directed edges. A closed bank may have
    // several visible arcs even when no fixed seam has been removed.
    std::vector<RegionGuide> detached;
    RejoinRegionEdits(ground,detached,plan,plan.shores,banks,{});
}

// On a shared wall the high bank belongs to the plateau. Native shore
// approaches apply only to flat banks. Wet interiors are queried separately.
std::vector<RimEdge> WaterPlan::DropLine(std::size_t upper,std::size_t lower) const
{
    std::set<RimEdge> reversed;
    for (const auto& c : regions.at(upper).rims) for (auto e : c.Edges())
        reversed.insert({e.Low(),e.outward^2});
    std::vector<RimEdge> line;
    for (const auto& c : regions.at(lower).rims) for (auto e : c.Edges())
        if (reversed.contains(e)) line.push_back(e);
    return line;
}

// A split fall is a pair of wet openings with the same two owners.
// Follow the actual inner caps across the closed, filled dry component.
// The two outer banks must remain outside it even on an inland island.
void WaterPlan::CheckDropIslands(const MapDomain& map,std::span<const int> wet) const
{
    if (dropIslands.empty()) return;
    if (wet.size()!=std::size_t(map.Extent())*map.Extent()) throw std::logic_error("missing waterfall surface");
    struct Lip { Point left,right; int outward; };
    std::map<std::pair<int,int>,std::vector<Lip>> mouths;
    for (const auto& joint : junctions) {
        const auto through=[](const auto& edge){return edge.leftWater && edge.rightWater;};
        const auto first=std::ranges::find_if(joint.seams,through);
        if (first==joint.seams.end()) continue;
        const auto last=std::ranges::find_if(joint.seams.rbegin(),joint.seams.rend(),through);
        const Point axis=first->edge.outward%2 ? Point{0,1} : Point{1,0};
        mouths[{first->leftWater,first->rightWater}].push_back({first->edge.high-axis,last->edge.high+axis,first->edge.outward});
    }
    std::vector<bool> visited(wet.size());
    std::size_t count=0;
    for (auto& [pair,parts] : mouths) {
        if (parts.size()==1) continue;
        // The two seats may move independently along the flow. Order their
        // caps across the river, so a recessed lip cannot swap banks.
        const auto direction=parts.front().outward;
        if (std::ranges::any_of(parts,[&](const Lip& p){return p.outward!=direction;}))
            throw std::runtime_error("inconsistent flow across a split waterfall");
        std::ranges::sort(parts,{},[&](const Lip& p){return direction%2 ? p.left.y : p.left.x;});
        for (std::size_t i=1;i<parts.size();++i) {
            const Point start=parts[i-1].right,finish=parts[i].left;
            const auto reject=[&] {
                throw std::runtime_error("lost dry waterfall divide at ("+
                    std::to_string(start.x)+","+std::to_string(start.y)+")");
            };
            std::vector<Point> pending;
            const auto add=[&](Point p) {
                if (!map.Contains(p)) reject();
                const auto k=map.Index(p);
                if (wet[k]) {
                    if (wet[k]!=pair.first && wet[k]!=pair.second) reject();
                } else if (!visited[k]) {
                    if (p==parts[i-1].left || p==parts[i].right) reject();
                    visited[k]=true;
                    pending.push_back(p);
                }
            };
            add(start);
            for (std::size_t j=0;j<pending.size();++j)
                for (auto d : Direction) add(pending[j]+d);
            if (pending.empty() || std::ranges::find(pending,finish)==pending.end()) reject();
            ++count;
        }
    }
    if (count!=dropIslands.size()) throw std::runtime_error("waterfall opening count changed before fill");
}

std::vector<FixedSeam> WaterPlan::BoundarySeams() const
{
    std::vector<FixedSeam> seams;
    for (auto [upper,lower] : drops) for (auto edge : DropLine(upper,lower))
        seams.push_back({edge,regions.at(lower).level,regions.at(upper).level,int(lower+1),int(upper+1)});
    for (const auto& joint : junctions)
        seams.insert(seams.end(),joint.seams.begin(),joint.seams.end());
    return seams;
}

std::vector<Contour> WaterPlan::GuideArcs(std::vector<Contour> guides) const
{
    auto internal=InternalWaterEdges(*this);
    return CutFixedSeams(std::move(guides),junctions,&sharedEdges,std::move(internal));
}

void RebuildWaterGuides(const HeightField& boundary,WaterPlan& plan)
{
    auto bodies=std::move(plan.regions);
    plan.regions.clear();
    plan.shores.clear();
    plan.area=0;
    for (auto& region : bodies) {
        auto banks=ClipBanks(boundary,region,plan.regions.size()+1);
        for (auto& bank : banks) bank.low=region.level;
        const auto spans=RegionInterior(region.rims,boundary.Extent());
        const int area=RegionArea(boundary,spans);
        InsertWaterBody(plan,std::move(region),std::move(banks),area);
    }
    plan.shores=plan.GuideArcs(std::move(plan.shores));
    for (auto& shore : plan.shores) {
        const auto shared=std::ranges::count_if(shore.Edges(),[&](const RimEdge& e) { return plan.sharedEdges.contains(e); });
        if (shared && static_cast<std::size_t>(shared)!=shore.Edges().size())
            throw std::logic_error("boundary changes material away from a fixed socket");
        if (shared) shore.heightStep=4;
    }
    plan.junctionOwner.clear();
    for (std::size_t id=0; id<plan.junctions.size(); ++id) {
        const auto& junction=plan.junctions[id];
        const auto space=junction.Space();
        for (const auto* footprint : {&space.body,&space.clearance})
            for (auto p : *footprint) if (boundary.Contains(p)) plan.junctionOwner.emplace(p,id);
    }
}

void CheckWaterRegions(const HeightField& ground,std::span<const int> levels,const std::vector<int>& wet)
{
    const auto regionCount=levels.size();
    if (wet.empty()) return;
    std::vector<WaterReach> reaches(regionCount+1);
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point at{x,y};
        const int region=wet[ground.Index(at)];
        if (!region) continue;
        if (region<1 || region>static_cast<int>(regionCount) || ground.Level(at)!=levels[region-1])
            throw std::runtime_error("water bed no longer at its confirmed level");
        reaches[region].Include(ground,levels[region-1],at);
    }
    auto remaining=wet;
    for (std::size_t i=1; i<reaches.size(); ++i) {
        const auto connected=reaches[i].Connected(ground,levels[i-1],[&](std::size_t index) {
            if (remaining[index]!=static_cast<int>(i)) return false;
            remaining[index]=0;
            return true;
        });
        if (!connected)
            throw std::runtime_error("disconnected water region "+std::to_string(i));
    }
}
}
