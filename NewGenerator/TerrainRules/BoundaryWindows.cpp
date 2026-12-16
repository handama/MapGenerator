#include "BoundaryWindows.h"
#include "../ContourEdit.h"
#include "WalkConnectivity.h"
#include "BoundaryRules.h"
#include "RampGeometry.h"
#include "ShoreBeach.h"

#include <algorithm>
#include <cstdlib>
#include <map>
#include <limits>
#include <queue>
#include <set>

namespace NewGenerator
{
PavedNativeRun::PavedNativeRun(const CliffRules& rules,std::span<const BoundaryPlacement> pieces,
    std::vector<RimEdge> source,std::vector<RimEdge> edges,FreeTerminals ends)
    : source_(std::move(source)),edges_(std::move(edges)),ends_(ends)
{
    if (pieces.empty()) throw std::logic_error("a paved run needs a physical interface");
    joints_.reserve(pieces.size()+1);
    std::vector<std::size_t> ordinary{0};
    std::map<Point,std::size_t> owner;
    for (const auto& piece : pieces) {
        const auto& shape=rules.Shape(piece.shape);
        for (const auto& frame : shape.frames) owner.emplace(piece.origin+frame.offset,joints_.size());
        const auto entry=At(shape.ports[piece.entry],piece.origin);
        joints_.push_back({entry,0,0,shape.corner.cap});
        ordinary.push_back(ordinary.back()+!shape.corner.cap);
    }
    const auto& last=pieces.back();
    joints_.push_back({Across(At(rules.Shape(last.shape).ports[last.entry^1],last.origin)),source_.size(),edges_.size()});
    // Locate interior joints between two known neighbors. Resolving a
    // returning arm from just one end could jump across its entire bend.
    const auto project=[&](const auto& self,std::size_t a,std::size_t b) -> void {
        if (b<=a+1) return;
        const auto mid=(a+b)/2;
        auto& cut=joints_[mid];
        const auto locate=[&](std::span<const RimEdge> rim,std::size_t from,std::size_t to) {
            if (to-from>=ordinary[b]-ordinary[a]) {
                from+=ordinary[mid]-ordinary[a];
                to-=ordinary[b]-ordinary[mid];
            }
            return ProjectNativeJoint(rim,cut.port,from,to);
        };
        cut.source=locate(source_,joints_[a].source,joints_[b].source);
        cut.edge=locate(edges_,joints_[a].edge,joints_[b].edge);
        self(self,a,mid);
        self(self,mid,b);
    };
    project(project,0,pieces.size());

    // The visible rim may cut inside the physical socket, particularly
    // around a pair of corners. An edge supported exclusively on one side
    // of a joint must move with that side when a window is withdrawn.
    std::vector<std::size_t> low(joints_.size()),high(joints_.size(),edges_.size());
    for (std::size_t i=0; i<edges_.size(); ++i) {
        auto first=pieces.size();
        std::size_t past=0;
        for (const auto at : {edges_[i].high,edges_[i].Low()}) {
            const auto it=owner.find(at);
            if (it==owner.end()) continue;
            first=std::min(first,it->second);
            past=std::max(past,it->second+1);
        }
        if (!past) continue;
        low[past]=std::max(low[past],i+1);
        high[first]=std::min(high[first],i);
    }
    for (auto i=pieces.size(); i>0; --i) high[i-1]=std::min(high[i-1],high[i]);
    for (std::size_t i=1; i<pieces.size(); ++i) {
        low[i]=std::max(low[i-1],low[i]);
        auto& cut=joints_[i].edge;
        if (low[i]<=high[i]) cut=std::clamp(cut,low[i],high[i]);
        cut=std::max(joints_[i-1].edge,cut);
    }
}

NativeArcSlice PavedNativeRun::Slice(std::size_t first,std::size_t past) const
{
    if (first>=past || past>Size()) throw std::out_of_range("invalid native withdrawal");
    const auto& a=joints_[first];
    const auto& b=joints_.at(past);
    const auto source=std::span(source_).subspan(a.source,b.source-a.source);
    const auto edges=std::span(edges_).subspan(a.edge,b.edge-a.edge);
    std::vector<RimEdge> guide;
    if (!edges.empty()) guide=AttachNativeGuide(source,
        Free(first) && !source.empty() ? source.front().Start() : edges.front().Start(),
        Free(past) && !source.empty() ? source.back().End() : edges.back().End());
    return {Free(first) ? *ends_.entry : a.port,Free(past) ? *ends_.exit : b.port,source,edges,std::move(guide)};
}

void PavedNativeRun::Replace(const CliffRules& rules,std::size_t first,std::size_t past,
    std::span<const BoundaryPlacement> pieces,std::span<const RimEdge> edges)
{
    if (first>=past || past>Size()) throw std::out_of_range("invalid native replacement");
    const auto a=joints_[first],b=joints_[past];
    PavedNativeRun part(rules,pieces,{source_.begin()+a.source,source_.begin()+b.source},{edges.begin(),edges.end()});
    if ((!Free(first) && part.joints_.front().port!=a.port) || (!Free(past) && part.joints_.back().port!=b.port))
        throw std::logic_error("a replacement changed a retained native port");
    auto at=edges_.erase(edges_.begin()+a.edge,edges_.begin()+b.edge);
    edges_.insert(at,part.edges_.begin(),part.edges_.end());
    for (auto i=past; i<joints_.size(); ++i) joints_[i].edge=joints_[i].edge-b.edge+a.edge+part.edges_.size();
    for (auto& cut : part.joints_) { cut.source+=a.source; cut.edge+=a.edge; }
    joints_[past].port=part.joints_.back().port;
    const auto joint=joints_.erase(joints_.begin()+first,joints_.begin()+past);
    joints_.insert(joint,part.joints_.begin(),part.joints_.end()-1);
}

RetainedArc RetainArc(std::span<const RimEdge> contour,std::size_t first,std::size_t length)
{
    RetainedArc retained;
    retained.edges.reserve(contour.size()-length);
    for (std::size_t i=length; i<contour.size(); ++i) {
        const auto& edge=contour[(first+i)%contour.size()];
        retained.Hold(edge);
        retained.edges.push_back(edge);
    }
    return retained;
}

bool FixedFrameSupportsEdge(const TerrainDraft& fixed,const MapDomain& domain,Point at,int facing,int neighbor)
{
    const auto index=domain.Index(at);
    if (!fixed.boundaryFrames[index]) return false;
    const auto other=at+Direction[facing];
    if (domain.Contains(other) && fixed.boundaryFrames[domain.Index(other)]) return true;
    if (!fixed.walkableFrames[index]) return true;
    const auto& frame=fixed.cells[index];
    if (!frame.slope && std::abs(frame.elevation-neighbor)>=4) return true;
    return RampEdge(frame.elevation,frame.slope,facing)==std::pair{neighbor,neighbor};
}

static bool NativeBoundarySupports(const BoundaryProfile& profile,std::size_t contour,const RimEdge& edge,
    const BoundaryFrameLookup& frameAt,bool fixedHigh,bool fixedLow)
{
    constexpr int left=BoundaryProfile::LeftLayer, right=BoundaryProfile::RightLayer;
    const auto low=frameAt(edge.Low()),high=frameAt(edge.high);
    // Adjacent native lips may touch. A unit edge already occupied
    // by the other lip cannot carry a second, coincident boundary.
    for (const auto& claim : {low,high}) if (claim.settled && claim.contour!=contour) {
        const auto& rim=claim.settled->Edges();
        if (std::ranges::find(rim,edge)!=rim.end() ||
            std::ranges::find(rim,RimEdge{edge.Low(),edge.outward^2})!=rim.end()) return false;
    }
    const auto hasFace=[&](BoundaryFrameClaim claim,int side) {
        return claim.frame && claim.contour==contour && (!profile.needsBothFaces || claim.side==side);
    };
    // Where the other face is uncovered, the native image itself
    // determines which side of the directed rim may meet that cell.
    const auto meets=[&](BoundaryFrameClaim claim,Point at,int direction,int expected) {
        if (!claim.shape || claim.contour!=contour) return true;
        const auto side=profile.ContactSide(*claim.shape,*claim.frame,at-claim.frame->offset,
            at+Direction[direction],direction);
        return !side || *side==expected;
    };
    if (!fixedLow && !low.frame && !meets(high,edge.high,edge.outward,left)) return false;
    if (!fixedHigh && !high.frame && !meets(low,edge.Low(),edge.outward^2,right)) return false;
    const bool coversRight=fixedHigh || hasFace(high,right)
        || (!high.frame && low.frame && low.contour==contour && low.frame->CoversDrySide(edge.outward^2));
    return profile.CoversEdge(coversRight,fixedLow || hasFace(low,left));
}

// Shared directed guide traversal. A free edit can offer whole sets
// of terminals. An actual native chain supplies its permissible edges.
static std::vector<RimEdge> TraceGuide(const std::set<Point>& entries,const std::set<Point>& exits,
    const BoundaryEdgeSupport& accepts,const std::set<RimEdge>& preferred,
    const auto& follows,const auto& crossing,const std::map<Point,std::vector<RimEdge>>* departures,
    const Point* source=nullptr,const Point* target=nullptr,bool ring=false)
{
    using State=std::pair<Point,bool>;
    // A materialized arc can only follow actual native frames. A free
    // guide instead discovers outgoing edges as the frontier reaches
    // them. Each accepted edge costs at least one step.
    const bool freeGuide=!departures;
    const auto lowerBound=[&](Point v) {
        return freeGuide && target ? std::abs(v.x-target->x)+std::abs(v.y-target->y) : 0;
    };
    // For an editable guide minimize newly introduced edges, then
    // length. A shortcut across a long bend must not erase an intact
    // arm just because one end needs to turn into a displaced socket.
    using Cost=std::size_t;
    const Cost deviation=freeGuide ? preferred.size()+1 : 4;
    using Node=std::tuple<Cost,Cost,State>;
    std::priority_queue<Node,std::vector<Node>,std::greater<>> pending;
    std::map<State,Cost> distance;
    std::map<State,RimEdge> arrival;
    for (const auto entry : entries) {
        const State seed{entry,false};
        const Cost cost=source && entry!=*source ? 1 : 0;
        distance.emplace(seed,cost);
        pending.emplace(cost+lowerBound(entry),cost,seed);
    }
    while (!pending.empty()) {
        const auto [estimate,length,state]=pending.top();
        pending.pop();
        if (distance.at(state)!=length) continue;
        if (exits.contains(state.first) && state.second==ring && arrival.contains(state)) {
            std::vector<RimEdge> arc;
            std::set<Point> vertices;
            for (auto cursor=state; arrival.contains(cursor);) {
                arc.push_back(arrival.at(cursor));
                if (!vertices.insert(cursor.first).second) return {};
                cursor={arc.back().Start(),cursor.second!=crossing(arc.back())};
            }
            std::ranges::reverse(arc);
            return arc;
        }
        const auto advance=[&](const RimEdge& edge) {
            if (auto prior=arrival.find(state); prior!=arrival.end() && !follows(prior->second,edge)) return;
            const Cost cost=length+(preferred.contains(edge) ? 1 : deviation);
            const State to{edge.End(),state.second!=crossing(edge)};
            const auto previous=distance.find(to);
            if (previous!=distance.end() && previous->second<=cost) return;
            distance[to]=cost;
            arrival[to]=edge;
            pending.emplace(cost+lowerBound(to.first),cost,to);
        };
        if (freeGuide) {
            for (int facing=0; facing<4; ++facing) {
                const RimEdge edge{state.first-RimEdge{{},facing}.Start(),facing};
                if (accepts(edge)) advance(edge);
            }
        } else if (const auto next=departures->find(state.first); next!=departures->end()) {
            for (const auto edge : next->second) advance(edge);
        }
    }
    return {};
}

std::vector<RimEdge> JoinGuideEnds(const std::set<Point>& entries,const std::set<Point>& exits,
    const BoundaryEdgeSupport& accepts)
{
    return TraceGuide(entries,exits,accepts,{},[](RimEdge,RimEdge){return true;},
        [](RimEdge){return false;},nullptr);
}

static std::vector<RimEdge> TraceArc(const MapDomain& domain,std::span<const RimEdge> original,
    std::span<const RimEdge> guide,std::span<const Point> footprint,const BoundaryEdgeSupport& supports,
    const std::set<Point>& retained,const BoundaryFrames* art)
{
    if (guide.empty()) return {};
    const auto start=guide.front().Start(), finish=guide.back().End();
    const auto perimeter=[&](Point vertex) {
        for (const auto delta : {Point{0,0},Point{-1,0},Point{0,-1},Point{-1,-1}})
            if (!domain.Contains(vertex+delta)) return true;
        return false;
    };
    // A clipped end can meet the map at either exposed vertex of
    // the actual socket cell. Never move a retained or interior end.
    const auto terminals=[&](Point source,bool first) {
        std::set<Point> contacts{source};
        if (!art || start==finish || footprint.empty() || !perimeter(source) || retained.contains(source)) return contacts;
        const auto port=art->terminals[first ? 0 : 1];
        if (!domain.Contains(port.cell) || domain.Contains(Across(port).cell)) return contacts;
        const RimEdge face{port.cell,CliffOutward(port)};
        const auto corner=first ? face.Start() : face.End();
        if (perimeter(corner) && !retained.contains(corner) && supports(face)) return std::set<Point>{corner};
        for (const auto d : {Point{},Point{1,0},Point{0,1},Point{1,1}}) {
            const auto v=port.cell+d;
            if (perimeter(v) && !retained.contains(v)) contacts.insert(v);
        }
        return contacts;
    };
    const auto entries=terminals(start,true),exits=terminals(finish,false);
    std::set<Point> originalContacts;
    for (const auto edge : original) if (perimeter(edge.Start())) originalContacts.insert(edge.Start());
    const auto allowed=[&](Point vertex) {
        return entries.contains(vertex) || exits.contains(vertex) || (!retained.contains(vertex)
            && (!perimeter(vertex) || originalContacts.contains(vertex)));
    };
    const auto accepts=[&](const RimEdge& edge) {
        return allowed(edge.Start()) && allowed(edge.End()) && supports(edge);
    };
    // Diagonally touching frames are not a joint. Following them
    // across the corner would skip the entire intervening native run.
    const auto follows=[&](RimEdge a,RimEdge b) {
        if (!art || a.outward==b.outward) return true;
        const auto& cells=art->cells;
        for (auto side : {0,1}) {
            const auto p=side ? a.high : a.Low(),q=side ? b.high : b.Low();
            if (p.x==q.x || p.y==q.y || cells.contains({p.x,q.y}) || cells.contains({q.x,p.y})) continue;
            const auto u=cells.find(p),v=cells.find(q);
            if (u==cells.end() || v==cells.end()) continue;
            const auto& first=u->second;
            const auto& next=v->second;
            if (!first.frame || !next.frame || !first.shape || !next.shape) continue;
            const auto x=p-first.frame->offset,y=q-next.frame->offset;
            if (x==y && first.shape==next.shape) return true;
            for (auto input : first.shape->ports) for (auto output : next.shape->ports)
                if (Across(At(input,x))==At(output,y)) return true;
            return false;
        }
        return true;
    };
    const auto interior=start==finish ? SweptArcSides({},original) : std::map<Point,int>{};
    if (start==finish && interior.empty()) return {};
    const auto aligned=[&](std::span<const RimEdge> arc) {
        if (start!=finish) return true;
        // No ordinary cell of the old outline is a fixed anchor. Keep
        // its orientation and some interior in common after projection.
        const auto enclosed=SweptArcSides({},arc);
        return std::ranges::any_of(enclosed,[&](const auto& face) {
            const auto old=interior.find(face.first);
            return old!=interior.end() && old->second==face.second;
        });
    };
    if (entries.contains(start) && exits.contains(finish) && std::ranges::all_of(guide,accepts)
        && std::ranges::adjacent_find(guide,[&](auto a,auto b){return !follows(a,b);})==guide.end() && aligned(guide))
        return {guide.begin(),guide.end()};
    const std::set<RimEdge> preferred(guide.begin(),guide.end());
    std::map<Point,std::vector<RimEdge>> departures;
    std::set<RimEdge> seen;
    for (const auto at : footprint) for (int facing=0; facing<4; ++facing) {
        const auto near=at+Direction[facing];
        for (const auto edge : {RimEdge{at,facing},RimEdge{near,facing^2}}) {
            if (seen.insert(edge).second && accepts(edge)) departures[edge.Start()].push_back(edge);
        }
    }
    const auto witness=interior.empty() ? Point{} : interior.begin()->first;
    const auto crossing=[&](const RimEdge& edge) {
        const auto a=edge.Start(),b=edge.End();
        if (interior.empty()) return false;
        // The materialized chain specifies its own sides. Only an
        // unbounded free guide still needs parity to find a loop.
        if (art || !footprint.empty()) return b==finish;
        return a.x==b.x && a.x<=witness.x && std::min(a.y,b.y)==witness.y;
    };
    const bool freeGuide=!art && footprint.empty();
    auto arc=TraceGuide(entries,exits,accepts,preferred,follows,crossing,
        freeGuide ? nullptr : &departures,&start,&finish,start==finish);
    if (!arc.empty() && !aligned(arc)) return {};
    return arc;
}

std::vector<RimEdge> TraceNativeArc(const MapDomain& domain,std::span<const RimEdge> original,
    std::span<const RimEdge> guide,std::span<const Point> footprint,const BoundaryEdgeSupport& supports,
    const std::set<Point>& retained)
{
    return TraceArc(domain,original,guide,footprint,supports,retained,nullptr);
}

BoundaryFrames NativeArcFrames(const MapDomain& domain,const CliffRules& rules,const BoundaryProfile& profile,
    const NativeBoundaryChain& chain)
{
    BoundaryFrames incoming;
    if (!chain.Pieces().empty()) {
        const auto& start=chain.Pieces().front();
        const auto& end=chain.Pieces().back();
        incoming.terminals={At(rules.Shape(start.shape).ports[start.entry],start.origin),
            At(rules.Shape(end.shape).ports[end.entry^1],end.origin)};
    }
    for (const auto& piece : chain.Pieces()) {
        const auto& shape=rules.Shape(piece.shape);
        const bool uniformApron=profile.needsFlatApron && shape.beach.minimum.empty();
        for (const auto& frame : shape.frames) {
            const auto at=piece.origin+frame.offset;
            if (!domain.Contains(at)) continue;
            if (incoming.cells.emplace(at,BoundaryFrameClaim{&frame,piece.contour,
                profile.FrameSide(frame),uniformApron,shape.family,&shape}).second) incoming.pathOrder.push_back(at);
        }
    }
    return incoming;
}

std::optional<ProjectedArc> ProjectNativeArc(const MapDomain& domain,const TerrainDraft& fixed,
    std::span<const Contour> contours,std::size_t id,std::span<const RimEdge> original,std::span<const RimEdge> guide,
    const BoundaryFrames& incoming,const BoundaryFrameLookup& remaining,const RetainedArc& retained)
{
    const auto& contour=contours[id];
    const auto& profile=ProfileFor(contour);
    const int right=profile.SurfaceForSide(contour,BoundaryProfile::RightLayer).level;
    const int left=profile.SurfaceForSide(contour,BoundaryProfile::LeftLayer).level;
    for (const auto at : incoming.pathOrder) if (remaining(at).frame) return {};
    const auto frameAt=[&](Point at) {
        if (const auto proposed=incoming.cells.find(at); proposed!=incoming.cells.end()) return proposed->second;
        return remaining(at);
    };
    // A bare surface adjoining a sloped fixed wing has to meet both
    // corner heights. A native face covering the cell owns its own seam.
    const auto meetsSlope=[&](Point at,int level) {
        if (fixed.keyFrames[domain.Index(at)] || frameAt(at).frame) return true;
        for (int side=0; side<4; ++side) {
            const auto next=at+Direction[side];
            if (!domain.Contains(next)) continue;
            const auto i=domain.Index(next);
            if (!fixed.keyFrames[i] || !fixed.walkableFrames[i]) continue;
            const auto& cell=fixed.cells[i];
            if (cell.slope && RampEdge(cell.elevation,cell.slope,side^2)!=std::pair{level,level}) return false;
        }
        return true;
    };
    // A fixed attachment specifies a directed edge, not just
    // its corner. Never turn onto the fixed frame itself.
    const auto attaches=[&](int end) {
        if (guide.empty()) return false;
        const auto port=Across(incoming.terminals[end]);
        return domain.Contains(port.cell) && fixed.keyFrames[domain.Index(port.cell)]
            && ApproachEdge(port,1)==(end ? guide.back() : guide.front());
    };
    const bool fixedEntry=attaches(0),fixedExit=attaches(1);
    const auto supports=[&](const RimEdge& edge) {
        if (fixedEntry && edge.Start()==guide.front().Start() && edge!=guide.front()) return false;
        if (fixedExit && edge.End()==guide.back().End() && edge!=guide.back()) return false;
        return domain.Contains(edge.high) && domain.Contains(edge.Low())
            && meetsSlope(edge.high,right) && meetsSlope(edge.Low(),left)
            && NativeBoundarySupports(profile,id,edge,frameAt,
                FixedFrameSupportsEdge(fixed,domain,edge.high,edge.outward,left),
                FixedFrameSupportsEdge(fixed,domain,edge.Low(),edge.outward^2,right));
    };
    // A projected joint need not touch the incoming piece itself. The
    // mate on the retained side can supply faces up to the actual vertex.
    auto contacts=incoming.pathOrder;
    std::set<Point> included;
    const auto includeMate=[&](Point at) {
        if (!domain.Contains(at)) return;
        const auto claim=remaining(at);
        if (!claim.frame || !claim.shape || claim.contour!=id) return;
        const auto origin=at-claim.frame->offset;
        if (!included.insert(origin+claim.shape->frames.front().offset).second) return;
        for (const auto& frame : claim.shape->frames) {
            const auto cell=origin+frame.offset;
            if (domain.Contains(cell)) contacts.push_back(cell);
        }
    };
    if (!guide.empty()) {
        for (auto v : {guide.front().Start(),guide.back().End()})
            for (auto d : {Point{},Point{-1,0},Point{0,-1},Point{-1,-1}}) includeMate(v+d);
        for (const auto& port : incoming.terminals) includeMate(Across(port).cell);
    }
    auto edges=TraceArc(domain,original,guide,contacts,supports,retained.vertices,&incoming);
    if (edges.empty()) return {};
    auto sweep=SweptArcSides(domain,original,edges);
    if (!sweep) return {};
    // An arc cannot jump over a reserved landing even when neither
    // its old nor its new frames overlap that footprint.
    for (const auto& [at,side] : *sweep) if (domain.Contains(at)) {
        const auto index=domain.Index(at);
        if (fixed.HoldsSurface(index)) return {};
    }
    if (!CurveCrossings{fixed.crossings,contours}.Retained(contour,*sweep,edges,retained.edges)) return {};
    return ProjectedArc{std::move(edges),std::move(*sweep)};
}

std::optional<int> NearestArcSide(std::span<const RimEdge> arc,Point at)
{
    constexpr int left=BoundaryProfile::LeftLayer, right=BoundaryProfile::RightLayer;
    int distance=std::numeric_limits<int>::max();
    unsigned sides=0;
    for (const auto& edge : arc) for (const int side : {left,right}) {
        const auto near=(side==right ? edge.high : edge.Low())-at;
        const int length=std::abs(near.x)+std::abs(near.y);
        if (length<distance) { distance=length; sides=0; }
        if (length==distance) sides|=1u<<side;
    }
    if (sides==(1u<<left)) return left;
    if (sides==(1u<<right)) return right;
    return {};
}

namespace
{
std::vector<int> FillBoundaryValues(const MapDomain& domain,std::span<const Contour> contours,
    std::span<const BoundaryFill> fills,std::span<const NativeRegionBoundary> nativeRegions,
    int BoundaryFillCell::* value,int defaultValue=0)
{
    const auto size=static_cast<std::size_t>(domain.Extent())*domain.Extent();
    std::vector<unsigned char> barriers(size);
    std::vector<int> required(size,-1), values(size,-1);
    std::vector<int> nativeRegion(size,-1);
    for (std::size_t id=0; id<nativeRegions.size(); ++id)
        for (const auto at : nativeRegions[id].cells) nativeRegion[domain.Index(at)]=static_cast<int>(id);
    const auto constrain=[&](Point at,int side,int label) {
        const auto index=domain.Index(at);
        if (required[index]>=0 && required[index]!=label)
            throw std::runtime_error("inconsistent sides of final boundary at ("+std::to_string(at.x)+","+std::to_string(at.y)+")");
        required[index]=label;
        barriers[index]|=1u<<side;
    };
    for (std::size_t id=0; id<contours.size(); ++id) {
        const int left=fills[id][BoundaryProfile::LeftLayer].*value;
        const int right=fills[id][BoundaryProfile::RightLayer].*value;
        if (left==right) continue;
        for (const auto& edge : contours[id].Edges()) {
            const auto high=domain.Index(edge.high), low=domain.Index(edge.Low());
            if (nativeRegion[high]>=0 && nativeRegion[high]==nativeRegion[low]) continue;
            if (nativeRegion[high]<0) constrain(edge.high,edge.outward,right);
            if (nativeRegion[low]<0) constrain(edge.Low(),edge.outward^2,left);
        }
    }
    // An enclosing native face replaces the provisional rim where it
    // meets the unpaved region. The frame itself is not a fill seed.
    for (const auto& region : nativeRegions) {
        const int label=fills[region.contour][region.side].*value;
        for (const auto& rim : region.rims) for (const auto& edge : rim.Edges()) {
            const bool right=region.side==BoundaryProfile::RightLayer;
            const Point inside=right ? edge.high : edge.Low();
            const Point outside=right ? edge.Low() : edge.high;
            const int direction=right ? edge.outward : edge.outward^2;
            constrain(inside,direction,label);
            barriers[domain.Index(outside)]|=1u<<(direction^2);
        }
    }
    std::vector<bool> visited(size);
    std::vector<Point> component;
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        const Point start{x,y};
        const auto index=domain.Index(start);
        if (!domain.Contains(start) || visited[index]) continue;
        component.assign(1,start);
        visited[index]=true;
        int label=-1;
        for (std::size_t i=0; i<component.size(); ++i) {
            const auto at=component[i];
            const auto cell=domain.Index(at);
            if (required[cell]>=0) {
                if (label>=0 && label!=required[cell])
                    throw std::runtime_error("final boundaries do not separate their sides at ("+std::to_string(at.x)+","+std::to_string(at.y)+")");
                label=required[cell];
            }
            for (int side=0; side<4; ++side) {
                if (barriers[cell]&(1u<<side)) continue;
                const auto next=at+Direction[side];
                if (!domain.Contains(next)) continue;
                const auto nextIndex=domain.Index(next);
                if (visited[nextIndex]) continue;
                visited[nextIndex]=true;
                component.push_back(next);
            }
        }
        for (const auto at : component) values[domain.Index(at)]=label<0 ? defaultValue : label;
    }
    return values;
}
}

std::vector<NativeRegionBoundary> TraceNativeRegionBoundaries(const MapDomain& domain,const CliffRules& rules,
    std::span<const Contour> contours,std::span<const BoundaryPlacement> pieces,const TerrainDraft& fixed)
{
    struct Face { const BoundaryPlacement* piece=nullptr; const CliffFrame* frame=nullptr; };
    std::vector<Face> faces(fixed.keyFrames.size());
    std::vector<bool> occupied=fixed.boundaryFrames;
    for (const auto& piece : pieces) for (const auto& frame : rules.Shape(piece.shape).frames) {
        const auto at=piece.origin+frame.offset;
        if (!domain.Contains(at)) continue;
        const auto index=domain.Index(at);
        occupied[index]=true;
        faces[index]={&piece,&frame};
    }
    std::vector<NativeRegionBoundary> regions;
    std::vector<bool> visited=occupied;
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        const Point start{x,y};
        const auto index=domain.Index(start);
        if (!domain.Contains(start) || visited[index]) continue;
        NativeRegionBoundary region{contours.size(),-1,{}, {start}};
        std::vector<RimEdge> boundary;
        visited[index]=true;
        bool bounded=true;
        for (std::size_t i=0; i<region.cells.size(); ++i) {
            const auto at=region.cells[i];
            if (fixed.clearLandings[domain.Index(at)]) bounded=false;
            for (int direction=0; direction<4; ++direction) {
                const auto near=at+Direction[direction];
                if (!domain.Contains(near)) { bounded=false; continue; }
                const auto peer=domain.Index(near);
                if (!occupied[peer]) {
                    if (!visited[peer]) { visited[peer]=true; region.cells.push_back(near); }
                    continue;
                }
                if (!bounded) continue;
                const auto& face=faces[peer];
                if (!face.piece) { bounded=false; continue; }
                const auto id=face.piece->contour;
                const auto& profile=ProfileFor(contours[id]);
                const auto side=profile.ContactSide(rules.Shape(face.piece->shape),*face.frame,face.piece->origin,at,direction^2);
                if (!side || (region.side>=0 && (region.contour!=id || region.side!=*side))) {
                    bounded=false;
                    continue;
                }
                region.contour=id;
                region.side=*side;
                boundary.push_back(*side==BoundaryProfile::RightLayer ? RimEdge{at,direction} : RimEdge{near,direction^2});
            }
        }
        if (!bounded || boundary.empty()) continue;
        region.rims=OrderRegionRims(std::move(boundary));
        if (!region.rims.empty() && std::ranges::all_of(region.rims,&Contour::closed)) regions.push_back(std::move(region));
    }
    return regions;
}

FilledBoundarySurface::FilledBoundarySurface(const MapDomain& domain,std::vector<int> levels)
    : ground(domain.Width(),domain.Height())
{
    ground.fixtures=domain.fixtures;
    ground.UseFilledLevels(std::move(levels));
}

FilledBoundarySurface FilledBoundarySurface::FillBoundarySurface(const MapDomain& domain,int baseLevel,std::span<const Contour> contours,
    std::span<const BoundaryFill> fills,std::span<const NativeRegionBoundary> nativeRegions,bool hasWater)
{
    FilledBoundarySurface surface(domain,FillBoundaryValues(domain,contours,fills,nativeRegions,
        &BoundaryFillCell::level,baseLevel));
    if (hasWater) {
        surface.wet=FillBoundaryValues(domain,contours,fills,nativeRegions,&BoundaryFillCell::waterOwner);
        std::ranges::replace(surface.wet,-1,0);
    }
    if (std::ranges::any_of(fills,[](const BoundaryFill& fill) { return fill[0].tile || fill[1].tile; }))
        surface.tiles=FillBoundaryValues(domain,contours,fills,nativeRegions,&BoundaryFillCell::tile);
    return surface;
}



namespace
{
int Distance(Point a,Point b)
{
    return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y));
}

struct AnchorChoice {
    CliffPort entry;
    Point origin;
    std::size_t shape;
    int entryEnd;
    std::uint32_t rank;
};

class NativeBoundaryWindows {
public:
    NativeBoundaryWindows(const MapDomain& ground,const CliffRules& rules,const TerrainDraft& fixed,std::vector<Contour>& contours,
        std::span<const CurveConnection> connections,std::span<const Point> requiredApron,
        const BoundaryWindowSearch& search,WalkConnectivity* walking)
        : ground_(ground),rules_(rules),fixed_(fixed),contours_(contours),connections_(connections),
          requiredApron_(requiredApron),search_(search),
          frames_(static_cast<std::size_t>(ground.Extent())*ground.Extent()),apron_(frames_.size()),
          apronArea_(frames_.size()),apronAllowed_(frames_.size()),walking_(walking) {}

    void Mark(const BoundaryPlacement& piece,bool occupied)
    {
        const auto& shape=rules_.Shape(piece.shape);
        const auto& contour=contours_[piece.contour];
        const auto& profile=ProfileFor(contour);
        for (const auto& frame : shape.frames) {
            const auto at=piece.origin+frame.offset;
            if (ground_.Contains(at)) frames_[ground_.Index(at)]=occupied
                ? BoundaryFrameClaim{&frame,piece.contour,profile.FrameSide(frame),
                    profile.needsFlatApron && shape.beach.minimum.empty(),shape.family,&shape,&contour}
                : BoundaryFrameClaim{};
        }
        for (const auto offset : shape.beach.minimum) {
            const auto at=piece.origin+offset;
            if (ground_.Contains(at)) apron_[ground_.Index(at)]=occupied;
        }
        if (occupied && !shape.beach.minimum.empty()) {
            for (const auto offset : NativeBeachArea(shape)) {
                const auto at=piece.origin+offset;
                if (ground_.Contains(at)) apronArea_[ground_.Index(at)]=true;
            }
            for (const auto offsets : {shape.beach.minimum,shape.beach.extension}) for (const auto offset : offsets) {
                const auto at=piece.origin+offset;
                if (ground_.Contains(at)) apronAllowed_[ground_.Index(at)]=true;
            }
        }
    }

    bool Fit(std::vector<BoundaryPlacement>& course,std::uint32_t seed,bool findMissing)
    {
        const auto& anchors=rules_.WindowAnchors(ProfileFor(contours_[course.front().contour]).family);
        std::vector<AnchorChoice> choices;
        for (const auto& piece : course) {
            const auto start=Port(piece,piece.entry);
            if (!ground_.Contains(start.cell) || !ground_.Contains(Across(start).cell)) continue;
            for (const auto shape : anchors) for (int end=0; end<2; ++end) {
                const auto& native=rules_.Shape(shape);
                const auto port=native.ports[end];
                if (port.facing!=start.facing || port.side!=start.side) continue;
                const auto origin=start.cell-port.cell;
                const auto rank=CoordinateHash(origin.x,origin.y,seed^static_cast<std::uint32_t>(0x51a2u+shape));
                if ((rank%100>=native.anchorPreference->samplePercent)==findMissing) choices.push_back({start,origin,shape,end,rank});
            }
        }
        std::ranges::stable_sort(choices,{},&AnchorChoice::rank);
        bool changed=false;
        for (const auto& choice : choices) {
            const auto& shape=rules_.Shape(choice.shape);
            auto& placed=accepted_[choice.shape];
            if ((findMissing && !placed.empty()) ||
                std::ranges::any_of(placed,[&](Point at) { return Distance(at,choice.origin)<shape.anchorPreference->spacing; })) continue;
            const auto first=std::ranges::find_if(course,[&](const auto& piece) { return Port(piece,piece.entry)==choice.entry; });
            if (first==course.end()) continue;
            const BoundaryPlacement anchor{choice.origin,choice.shape,first->contour,first->datum,
                shape.tileVariants.front(),choice.entryEnd};
            if (TryWindow(course,static_cast<std::size_t>(first-course.begin()),anchor)) {
                placed.push_back(choice.origin);
                changed=true;
            }
        }
        return changed;
    }

private:
    CliffPort Port(const BoundaryPlacement& piece,int end) const { return At(rules_.Shape(piece.shape).ports[end],piece.origin); }

    bool TryWindow(std::vector<BoundaryPlacement>& course,std::size_t first,const BoundaryPlacement& anchor)
    {
        const auto& shape=rules_.Shape(anchor.shape);
        if (!requiredApron_.empty()) {
            const auto area=NativeBeachArea(shape);
            for (const auto at : requiredApron_) {
                const auto offset=at-anchor.origin;
                if (std::ranges::find(area,offset)!=area.end() && !NativeBeachAllows(shape,offset)) return false;
            }
        }
        std::vector<std::pair<int,std::size_t>> targets;
        const auto source=Port(anchor,anchor.entry^1).cell;
        for (std::size_t i=first; i<std::min(course.size(),first+16); ++i) {
            const auto& old=course[i];
            if (rules_.Shape(old.shape).anchorPreference || Distance(old.origin,anchor.origin)>15) break;
            const auto exit=Port(old,old.entry^1);
            if (ground_.Contains(exit.cell) && ground_.Contains(Across(exit).cell)) targets.emplace_back(Distance(source,exit.cell),i+1);
        }
        std::ranges::stable_sort(targets,{},&std::pair<int,std::size_t>::first);
        for (const auto& [distance,past] : targets) {
            std::set<Point> removed;
            for (const auto& old : std::span(course).subspan(first,past-first))
                for (const auto& frame : rules_.Shape(old.shape).frames) removed.insert(old.origin+frame.offset);
            const auto remaining=[&](Point at) {
                return removed.contains(at) ? BoundaryFrameClaim{} : frames_[ground_.Index(at)];
            };
            if (std::ranges::any_of(rules_.Shape(anchor.shape).frames,[&](const CliffFrame& frame) {
                const auto at=anchor.origin+frame.offset;
                return !ground_.Contains(at) || remaining(at).frame;
            })) continue;
            const auto apply=[&](const NativeBoundaryChain& chain) { return TrySpan(course,first,past,chain); };
            if (search_(std::span(course).subspan(first,past-first),anchor,apply,remaining)) return true;
        }
        return false;
    }

    bool TrySpan(std::vector<BoundaryPlacement>& course,std::size_t first,std::size_t past,
        const NativeBoundaryChain& chain)
    {
        const auto path=chain.Pieces();
        const auto id=path.front().contour;
        auto& contour=contours_[id];
        auto replacement=course;
        const auto insert=replacement.erase(replacement.begin()+first,replacement.begin()+past);
        replacement.insert(insert,path.begin(),path.end());
        if (!NativeBoundaryRunFits(rules_,contour,replacement)) return false;
        const auto& profile=ProfileFor(contour);
        const auto oldEntry=Port(course[first],course[first].entry);
        const auto oldExit=Port(course[past-1],course[past-1].entry^1);
        const auto start=std::ranges::find(contour.Edges(),RimEdge{oldEntry.cell,CliffOutward(oldEntry)});
        const auto end=std::ranges::find(contour.Edges(),RimEdge{oldExit.cell,CliffOutward(oldExit)});
        if (start==contour.Edges().end() || end==contour.Edges().end() || (!contour.closed && end<start)) return false;
        const auto count=contour.Edges().size();
        const auto begin=static_cast<std::size_t>(start-contour.Edges().begin());
        const auto length=(static_cast<std::size_t>(end-contour.Edges().begin())+count-begin)%count+1;
        if (length==count) return false;
        std::vector<RimEdge> guide;
        for (std::size_t i=0; i<length; ++i) guide.push_back(contour.Edges()[(begin+i)%count]);

        const auto incoming=NativeArcFrames(ground_,rules_,profile,chain);
        std::set<Point> removed;
        for (std::size_t i=first; i<past; ++i) for (const auto& frame : rules_.Shape(course[i].shape).frames) {
            const auto at=course[i].origin+frame.offset;
            if (!ground_.Contains(at)) return false;
            removed.insert(at);
        }
        const auto remaining=[&](Point at) {
            return removed.contains(at) ? BoundaryFrameClaim{} : frames_[ground_.Index(at)];
        };
        const auto frameAt=[&](Point at) {
            if (const auto part=incoming.cells.find(at); part!=incoming.cells.end()) return part->second;
            return remaining(at);
        };
        const auto retained=RetainArc(contour.Edges(),begin,length);
        auto projected=ProjectNativeArc(ground_,fixed_,contours_,id,guide,guide,incoming,remaining,retained);
        if (!projected) return false;
        auto& [arc,sweep]=*projected;
        const auto onLeft=[&](Point at) {
            if (const auto changed=sweep.find(at); changed!=sweep.end())
                return changed->second==BoundaryProfile::LeftLayer;
            return std::ranges::any_of(arc,[&](const RimEdge& edge) { return edge.Low()==at; });
        };
        // The explicit sand range of an inserted piece and the minimum
        // apron of the neighboring native faces must both fit this window.
        const auto& anchor=path.front();
        const auto& anchorShape=rules_.Shape(anchor.shape);
        std::set<Point> newApronArea;
        for (const auto offset : NativeBeachArea(anchorShape)) newApronArea.insert(anchor.origin+offset);
        auto checkApron=newApronArea;
        const auto includeNeighbors=[&](Point at) {
            for (const auto step : Direction) checkApron.insert(at+step);
            checkApron.insert(at);
        };
        for (const auto at : removed) includeNeighbors(at);
        for (const auto at : incoming.pathOrder) includeNeighbors(at);
        for (const auto at : checkApron) {
            if (!ground_.Contains(at)) continue;
            const auto index=ground_.Index(at);
            if ((!newApronArea.contains(at) && !apronArea_[index]) || apronAllowed_[index]
                || NativeBeachAllows(anchorShape,at-anchor.origin) || frameAt(at).frame || onLeft(at)) continue;
            for (const auto step : Direction) {
                const auto near=at+step;
                if (!ground_.Contains(near)) continue;
                const auto face=frameAt(near);
                if (face.uniformApron && face.side==BoundaryProfile::RightLayer) return false;
            }
        }
        for (const auto& [at,side] : sweep)
            if (!ground_.Contains(at) || (side==BoundaryProfile::LeftLayer && apron_[ground_.Index(at)])) return false;
        for (const auto& piece : path) for (const auto offset : rules_.Shape(piece.shape).beach.minimum) {
            const auto at=piece.origin+offset;
            if (!ground_.Contains(at) || onLeft(at)) return false;
            const auto claim=frameAt(at);
            if (claim.frame && (claim.contour!=id || claim.side==BoundaryProfile::LeftLayer)) return false;
        }
        auto edges=std::move(arc);
        for (std::size_t i=length; i<count; ++i) edges.push_back(contour.Edges()[(begin+i)%count]);
        auto rims=TryOrderRegionRims(std::move(edges));
        if (!rims || rims->size()!=1 || rims->front().closed!=contour.closed) return false;
        auto& rim=rims->front().Edges();
        if (!contour.closed && (rim.front().Start()!=contour.Edges().front().Start() || rim.back().End()!=contour.Edges().back().End()))
            return false;

        if (!NativeBoundaryMacroFits(rules_,replacement)) return false;
        if (walking_) {
            WalkConnectivity::Changes changed,previous;
            for (const auto& [at,side] : sweep) if (!frameAt(at).frame)
                walking_->AddGroundChange(changed,at,profile.SurfaceForSide(contour,side));
            for (const auto at : removed) if (!incoming.cells.contains(at) && !sweep.contains(at))
                walking_->AddGroundChange(changed,at,profile.SurfaceForSide(contour,frames_[ground_.Index(at)].side));
            for (const auto& [at,claim] : incoming.cells)
                changed[at]=WalkConnectivity::FrameLevel(*claim.frame,contour.low);
            if (walking_->Accept(changed,previous)) return false;
        }
        for (std::size_t i=first; i<past; ++i) Mark(course[i],false);
        for (const auto& piece : path) Mark(piece,true);
        auto& replacementRim=rims->front();
        replacementRim.low=contour.low;
        replacementRim.waterRegion=contour.waterRegion;
        replacementRim.heightStep=contour.heightStep;
        contour=std::move(replacementRim);
        course=std::move(replacement);
        return true;
    }

    const MapDomain& ground_;
    const CliffRules& rules_;
    const TerrainDraft& fixed_;
    std::vector<Contour>& contours_;
    std::span<const CurveConnection> connections_;
    std::span<const Point> requiredApron_;
    const BoundaryWindowSearch& search_;
    std::vector<BoundaryFrameClaim> frames_;
    std::vector<bool> apron_;
    std::vector<bool> apronArea_, apronAllowed_;
    WalkConnectivity* walking_;
    std::map<std::size_t,std::vector<Point>> accepted_;
};
}

bool FitBoundaryWindows(const MapDomain& ground,const CliffRules& rules,
    const TerrainDraft& fixed,std::vector<Contour>& contours,std::vector<BoundaryPlacement>& placements,
    std::span<const CurveConnection> connections,std::span<const Point> requiredApron,std::uint32_t seed,
    const BoundaryWindowSearch& search,WalkConnectivity* walking)
{
    if (std::ranges::none_of(contours,[&](const Contour& contour) { return !rules.WindowAnchors(ProfileFor(contour).family).empty(); }))
        return false;
    NativeBoundaryWindows fitter(ground,rules,fixed,contours,connections,requiredApron,search,walking && walking->Active() ? walking : nullptr);
    for (const auto& piece : placements) fitter.Mark(piece,true);
    const auto fitCourses=[&](bool findMissing) {
        bool changed=false;
        for (std::size_t first=0; first<placements.size();) {
            const auto id=placements[first].contour;
            std::size_t past=first+1;
            while (past<placements.size() && placements[past].contour==id) ++past;
            if (rules.WindowAnchors(ProfileFor(contours[id]).family).empty()) {
                first=past;
                continue;
            }
            std::vector<BoundaryPlacement> course(placements.begin()+first,placements.begin()+past);
            if (!fitter.Fit(course,seed,findMissing)) {
                first=past;
                continue;
            }
            const auto insert=placements.erase(placements.begin()+first,placements.begin()+past);
            placements.insert(insert,course.begin(),course.end());
            first+=course.size();
            changed=true;
        }
        return changed;
    };
    bool changed=fitCourses(false);
    return fitCourses(true) || changed;
}
}
