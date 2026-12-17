#include "../MapGenerator/MapGenConnectionAudit.h"
#include "GroundBridge.h"
#include "TerrainRules/BoundaryWindows.h"
#include "MapFile.h"
#include "RampPlan.h"
#include "JunctionPlan.h"

#include <algorithm>
#include <set>
#include <fstream>
#include <stdexcept>

namespace NewGenerator
{
// Join the lane edges of incident cross sections at a change of direction.
void PathCurve::VisitFootprint(const CliffRules& rules,const std::function<void(Point)>& visit,
    std::span<const Point> interval) const
{
    const auto line=interval.empty() ? Guide() : interval;
    const bool loop=interval.empty() && Closed();
    const auto claim=[&](Point p) {
        if (std::ranges::find(Excluded(),p)==Excluded().end()) visit(p);
    };
    const auto cross=[&](Point p,Point step) {
        for (const auto offset : rules.CrossSection(Profile().family,step)) claim(p+offset);
    };
    if (interval.size()==1) {
        const auto guide=Guide();
        const auto at=std::ranges::find(guide,line.front());
        if (at==guide.end()) throw std::logic_error("missing station on road guide");
        cross(*at,at!=guide.begin() ? *at-at[-1] : at+1!=guide.end() ? at[1]-*at : GridStep(Entry().facing));
        return;
    }
    if (interval.empty() && !loop) {
        for (const auto& end : Ends()) {
            cross(end.socket.cell,GridStep(end.socket.facing));
            if (end.fixed) VisitVertexContacts(end.socket.cell,end.Mouth().cell,claim);
        }
    }
    for (std::size_t i=loop ? 0 : 1; i<line.size(); ++i) {
        const auto a=i ? line[i-1] : line.back(),b=line[i];
        cross(a,b-a);
        cross(b,b-a);
        VisitVertexContacts(a,b,claim);
        if (i+1==line.size() && !loop) continue;
        const auto incoming=b-a,outgoing=line[(i+1)%line.size()]-b;
        // A right-angle join spans both transverse offsets at the
        // corner. Neither incident row alone covers its outside lane.
        if (incoming.x*outgoing.x+incoming.y*outgoing.y==0)
            for (auto u : rules.CrossSection(Profile().family,incoming))
                for (auto v : rules.CrossSection(Profile().family,outgoing)) claim(b+u+v);
    }
}

// Outside LocalSize a free end can use another lateral position in
// the same native strip. Its mandatory width and its side margin are
// distinct. A fixed or full-width section grants no such freedom.
std::set<Point> PathGraph::OpenShoulders(const MapDomain& ground,const CliffRules& rules) const
{
    std::set<Point> margins;
    const auto& landings=ground.fixtures.All().landings;
    for (const auto& path : Sections()) for (int end : {0,1}) {
        if (!path.Movable(end)) continue;
        const auto guide=path.Guide();
        const auto step=GridStep(path.Ends()[end].socket.facing);
        const auto offsets=rules.CrossSection(path.Profile().family,step);
        if (offsets.size()<=std::size_t(path.Profile().lanes)) continue;
        const auto at=[&](std::size_t j){return guide[end ? guide.size()-1-j : j];};
        std::size_t free=0;
        while (free<guide.size() && !ground.InsideLocalSize(at(free),path.Level())
            && !landings.contains(at(free))) ++free;
        // Only an actual free segment can turn. A single exposed
        // station still belongs to the cross-section of the fixed end.
        if (free<2) continue;
        for (std::size_t j=0; j<free; ++j) {
            const auto station=at(j);
            for (const auto offset : offsets) {
                const auto p=station+offset;
                if (ground.Contains(p) && !landings.contains(p) && !ground.InsideLocalSize(p,path.Level())) margins.insert(p);
            }
        }
    }
    return margins;
}

namespace
{
// New mouths borrow deque elements. On rejection keep the original
// elements at their original addresses, including any prior access links.
struct SpanBatch {
    PathBridges& owner;
    std::size_t first=owner.spans.size();
    std::vector<FixedBoundaryPiece> saved=owner.heads;
    std::size_t retained=owner.piers.size();
    bool accepted=false;
    ~SpanBatch() {
        if (accepted) return;
        while (owner.spans.size()>first) owner.spans.pop_back();
        owner.heads=std::move(saved);
        owner.piers.resize(retained);
    }
};

// Record each physical section once, irrespective of route direction or use count.
// Each level stretch has a single attachment, supplied by the curve
// or by a real landing. A map with no incident boundary needs no edit.
std::optional<ArcAnchor> LandingSide(std::span<const Contour> rims,int datum)
{
    for (std::size_t i=0; i<rims.size(); ++i) {
        const auto& rim=rims[i];
        for (int side : {BoundaryProfile::RightLayer,BoundaryProfile::LeftLayer}) {
            const auto incident=ProfileFor(rim).SurfaceForSide(rim,side);
            if (!incident.waterOwner && incident.level==datum) return ArcAnchor{i,side,ArcAnchor::Region};
        }
    }
    return {};
}

CurveFootprints PathFootprint(const MapDomain& domain,const PathGraph& paths,const PathBridges& spans,
    const CliffRules& rules,std::span<const Contour> rims,std::set<Point>& occupied)
{
    CurveFootprints objects;
    const auto add=[&](CurveFootprint& area,Point p) {
        if (domain.Contains(p)) {
            occupied.insert(p);
            area.body.push_back(p);
        }
    };
    for (const auto& path : paths.Sections()) {
        auto& area=objects.emplace_back(CurveFootprint{{},LandingSide(rims,path.Level())});
        path.VisitFootprint(rules,[&](Point p){ add(area,p); });
    }
    for (const auto& stamp : paths.FixedNodes()) {
        if (stamp.shape->IsGrade()) continue;
        auto& area=objects.emplace_back(CurveFootprint{{},LandingSide(rims,stamp.level)});
        for (const auto& frame : stamp.shape->frames) add(area,stamp.origin+frame.offset);
    }
    for (const auto& bridge : spans.spans) for (int row : {0,bridge.span.Length()}) {
        if (!bridge.Direct(row)) continue;
        const auto landing=bridge.span.Landing(row);
        auto& area=objects.emplace_back(CurveFootprint{{},LandingSide(rims,landing.z)});
        for (int lane=-1; lane<=1; ++lane) {
            const auto [x,y]=landing.ApronCell(lane);
            add(area,{x,y});
        }
    }
    return objects;
}

}

void PathGraph::VisitPathEdges(std::span<const PathCurve> sections,const MapDomain& ground,const PathSurface& surface,
    const std::function<void(const PathCurve&,std::size_t,Point,Point)>& visit) const
{
    for (const auto& section : sections) {
        // A joint consumes ordinary pavement, not the ground contacts
        // between its anchor and each socket. Attribute them to that arm.
        const auto [head,tail]=section.inset_;
        const auto size=section.Guide().size();
        const auto line=head || tail ? OriginalOf(section).Guide().subspan(section.first_-head,head+size+tail)
                                     : section.Guide();
        for (std::size_t i=section.Closed() ? 0 : 1; i<line.size(); ++i) {
            const auto a=i ? line[i-1] : line.back(),b=line[i];
            if (!ground.Contains(a) || !ground.Contains(b)) continue;
            const auto cross=[&](Point from,Point to) {
                visit(section,std::clamp(i,head,head+size)-head,from,to);
            };
            if (a.x==b.x || a.y==b.y) cross(a,b);
            else if (surface(a)!=surface(b))
                VisitVertexContacts(a,b,[&](Point p) { cross(a,p); cross(p,b); });
        }
    }
}

std::vector<PathIntersection> PathGraph::Intersections(std::span<const PathCurve> sections,const MapDomain& ground,
    const PathSurface& surface,std::span<const Contour> rims) const
{
    using Index=std::pair<std::size_t,std::size_t>;
    std::map<std::pair<Point,Point>,Index> faces;
    for (std::size_t id=0; id<rims.size(); ++id) {
        const auto& edges=rims[id].Edges();
        for (std::size_t i=0; i<edges.size(); ++i) {
            const auto& edge=edges[i];
            faces.emplace(std::minmax(edge.high,edge.Low()),Index{id,i});
        }
    }
    std::vector<PathIntersection> crossings;
    VisitPathEdges(sections,ground,surface,[&](const PathCurve& section,std::size_t station,Point from,Point to) {
        const auto entry=faces.find(std::minmax(from,to));
        if (entry==faces.end()) return;
        const auto [id,edge]=entry->second;
        const auto left=surface(from),right=surface(to);
        crossings.push_back({section.Id(),station,id,edge,from,to,left.level,right.level,
            left.waterOwner,right.waterOwner,bridgeHeads_.contains(rims[id].Edges()[edge])});
    });
    return crossings;
}

// A change of water ownership below the travel level does not end a valley.
// Stop at the next change of support height, never at a different route.
std::span<const PathIntersection> BankInterval(std::span<const PathIntersection> hits)
{
    const auto& a=hits.front();
    const bool descends=a.fromLevel>a.toLevel;
    if (a.fromOwner || (!descends && (!a.toOwner || a.fromLevel!=a.toLevel))) return {};
    for (std::size_t i=1; i<hits.size() && hits[i].section==a.section; ++i) {
        const auto& b=hits[i];
        if (b.fromLevel!=a.toLevel) return {};
        if (descends && b.toLevel==a.toLevel) continue;
        if (b.toOwner || b.toLevel!=a.fromLevel || (!descends && b.fromOwner!=a.toOwner)) return {};
        return hits.first(i+1);
    }
    return {};
}

bool PlannedDeck(const PathCurve& path,std::span<const PathIntersection> reach)
{
    if (reach.size()<2 || reach.front().fromLevel<=reach.front().toLevel) return false;
    const int first=int(reach.front().station),last=int(reach.back().station)-1;
    const auto& plan=path.Intervals();
    if (!plan.AllowsDeck(first,last)) return false;
    for (int i=first; i<=last; i=plan.Range(i).last+1)
        if (plan.At(i)==PathRun{PathRun::HighBridge,reach.front().fromLevel}) return true;
    return false;
}

bool NeedsElevatedSpan(const PathCurve& path,std::span<const PathIntersection> interval)
{
    if (interval.empty()) return false;
    const auto& a=interval.front();
    const auto& b=interval.back();
    return a.fromLevel>a.toLevel && path.Intervals().AllowsDeck(int(a.station),int(b.station)-1) &&
        (a.toOwner || b.fromOwner || path.LevelOnly() || a.fixedBank || b.fixedBank
            || path.CarriesDeck(path.Guide().subspan(a.station,b.station-a.station)));
}

// Two abutments that cannot even contain the first overlay are a
// single gap for the common plateau union, not two independent seats.
bool ShortBankGap(const PathCurve& path,std::span<const PathIntersection> interval)
{
    if (interval.empty() || !path.AllowsSupport()) return false;
    const auto& a=interval.front();
    const auto& b=interval.back();
    return a.fromLevel>a.toLevel && a.station && b.station<path.Guide().size()
        && b.station-a.station+1<BridgeSpan::MinimumHighLength;
}

bool PreferBridge(std::span<const PathIntersection> interval,std::uint32_t seed)
{
    const auto first=std::min(interval.front().from,interval.back().to);
    return CoordinateHash(first.x,first.y,seed)>>31;
}

namespace
{
// The same ordered faces identify the crossing before and after a cut.
// Endpoints and stations are rebound to the surviving physical section.
bool Grade(const PathIntersection& hit,std::span<const PathIntersection> interval,const Contour& rim)
{
    return !hit.fromOwner && !hit.toOwner && !rim.waterRegion && (interval.empty() || !interval.back().fromOwner);
}

// One open deck may cross a flat shoreline before reaching its only
// abutment. Stop at the first change of level, in either travel direction.
std::span<const PathIntersection> ExitReach(std::span<const PathIntersection> hits,const PathCurve& part)
{
    const auto& hit=hits.front();
    const auto stop=std::ranges::find_if(hits.subspan(1),[&](const auto& h) {
        return h.section!=hit.section || h.fromLevel!=h.toLevel;
    });
    if (hit.fromLevel==hit.toLevel && (part.PrefersHighExit(0) || (hit.fromOwner && !hit.toOwner && part.EndLevel(0)>hit.fromLevel))
        && stop!=hits.end() && stop->section==hit.section && stop->toLevel>stop->fromLevel)
        return hits.first(stop-hits.begin()+1);
    return hits.first(hit.fromLevel>hit.toLevel ? stop-hits.begin() : 1);
}

// Between two physical passages, only the ordinary guide is available
// for the next set of ramps. Bound the projection by the actual sockets.
struct GradeGroup {
    const PathCurve& part;
    std::size_t begin,count,first,past;
};

// Project the physical decks back onto the current guide after any
// junction cuts. A perpendicular road at the same XY still uses ground.
struct GroundEnd { int level; bool flexible; bool movableBank=false; };
struct GroundReach {
    std::size_t begin,end;
    std::span<const PathIntersection> hits;
    GroundEnd entry,exit;
};

std::vector<GroundReach> GroundReaches(const PathCurve& path,std::span<const PathIntersection> hits,
    const PathBridges& elevated,const std::set<std::size_t>& flexible,std::span<const PathBridge> crossings={})
{
    const auto line=path.Guide();
    const auto ends=path.Section().nodes;
    struct Deck { std::size_t first,last; int level; bool movableBank; };
    std::vector<Deck> decks;
    const auto include=[&](const BridgeSpan& span) {
        const auto station=[&](Point p) { return std::size_t(std::ranges::find(line,p)-line.begin()); };
        const auto [a,b]=std::minmax({station(span.first),station(span.last)});
        if (b<line.size() && b-a==std::size_t(span.Length())) decks.push_back({a,b,span.level,!span.elevated});
    };
    for (const auto& bridge : elevated.spans) include(bridge.span);
    for (const auto& bridge : crossings) include(bridge.span);
    std::ranges::sort(decks,{},&Deck::first);
    std::vector<GroundReach> result;
    std::size_t begin=0;
    GroundEnd entry{path.Level(),flexible.contains(ends[0])};
    const auto collect=[&](std::size_t end,GroundEnd exit) {
        const auto after=std::ranges::upper_bound(hits,end,{},&PathIntersection::station);
        if (end>begin) result.push_back({begin,end,{hits.begin(),after},entry,exit});
        hits=hits.subspan(after-hits.begin());
    };
    for (const auto& deck : decks) {
        collect(deck.first,{deck.level,false,deck.movableBank});
        hits=hits.subspan(std::ranges::upper_bound(hits,deck.last,{},&PathIntersection::station)-hits.begin());
        begin=deck.last+1;
        entry={deck.level,false,deck.movableBank};
    }
    collect(line.size(),{path.EndLevel(1),flexible.contains(ends[1])});
    return result;
}

// A single required grade may still move between its two landings.
// Only cells claimed at every admissible station participate in the
// transverse bank edit. No ramp placement is committed by this survey.
static void CommonGradeClaims(const PathCurve& path,const GroundReach& reach,
    std::span<const Contour> rims,const CliffRules& rules,const FixedSpace& earlier,std::set<Point>& claims)
{
    const auto [begin,end,run,a,b]=reach;
    if (run.size()!=1 || run.front().fromOwner || run.front().toOwner ||
        run.front().fromLevel==run.front().toLevel || a.level==b.level) return;
    const auto& hit=run.front();
    const auto& rim=rims[hit.contour];
    const auto& shape=rules.PathRamp(path.Profile().family,rim.Edges()[hit.edge].outward);
    const auto length=std::size_t(shape.LandingDistance());
    auto placement=ProjectCrossing(rim,hit.contour,hit.edge,shape);
    const auto line=path.Guide();
    // A ground bridge end is still a movable bank. The nearest
    // complete grade, including both landings, can extend past
    // that provisional end. An elevated span remains fixed.
    auto first=begin,past=end;
    if (past-first<=length) {
        if (a.level>b.level && b.movableBank && first+length<line.size()) past=first+length+1;
        else if (b.level>a.level && a.movableBank && past>length) first=past-length-1;
    }
    std::optional<std::set<Point>> common;
    for (auto start=first; start+length<past; ++start) {
        const auto upper=line[a.level>b.level ? start : start+length];
        const auto lower=line[a.level>b.level ? start+length : start];
        placement.origin=upper-shape.upperLanding;
        if (placement.origin+shape.lowerLanding!=lower) continue;
        auto space=placement.Space();
        if (!earlier.Fits(space) || !earlier.AllowsApproaches(space)) continue;
        // The low water lane cannot replace either dry landing.
        for (const auto& [p,z] : space.landings.Cells()) space.Occupy(p);
        if (!common) common=space.Claims();
        else std::erase_if(*common,[&](Point p){return !space.Blocks(p);});
        if (common->empty()) return;
    }
    if (common) claims.insert(common->begin(),common->end());
}

// Intersect the permitted translations of all declared attachment
// cells on a straight reach. These are geometry bounds, not positions.
static bool FitsGradeLength(std::span<const Point> line,std::span<const PathIntersection> run,
    const PathProfile& profile,std::span<const Contour> rims,const CliffRules& rules,const MapDomain& domain)
{
    const int n=int(line.size());
    if (run.empty()) {
        // An adjacent structure can still raise a flexible joint.
        if (n<=1) return true;
        const auto dir=std::ranges::find(Direction,line[1]-line[0]);
        return dir==Direction.end() || n>rules.PathRamp(profile.family,int(dir-Direction.begin())).LandingDistance();
    }
    if (std::ranges::any_of(run,[&](const auto& h) {
        return rims[h.contour].waterRegion || h.fromOwner || h.toOwner || h.fromLevel==h.toLevel;
    })) return true;
    const auto step=run.front().to-run.front().from;
    const bool axial=std::ranges::adjacent_find(line,[&](Point a,Point b) {
        return b-a!=step;
    })==line.end();
    int first=0;
    for (const auto& h : run) {
        const auto& rim=rims[h.contour];
        const auto& shape=rules.PathRamp(profile.family,rim.Edges()[h.edge].outward);
        int last=n-1-shape.LandingDistance();
        if (first>last) return false;
        if (axial) {
            auto ramp=ProjectCrossing(rim,h.contour,h.edge,shape);
            ramp.origin=line.front()-(h.toLevel>h.fromLevel ? shape.lowerLanding : shape.upperLanding);
            const auto space=ramp.Space();
            const auto clip=[&](Point p) {
                const auto [lo,hi]=domain.AxisRange(step.x ? p.y : p.x);
                const int dir=step.x+step.y;
                const int offset=step.x*p.x+step.y*p.y;
                first=std::max(first,(dir>0 ? lo : -hi)-offset);
                last=std::min(last,(dir>0 ? hi : -lo)-offset);
            };
            for (auto p : space.sockets) clip(p);
            for (auto p : space.socketPeers) clip(p);
            for (auto p : shape.reserve) clip(ramp.origin+p);
            if (first>last) return false;
        }
        first+=shape.LandingDistance();
    }
    return true;
}

// Resolve the movable low ends on the actual junction planes.
// A short link to a fixed deck can lift a junction and create a
// grade on a different arm that did not exist in the first survey.
static CurveFootprints GradeBankFaces(const HeightField& domain,const CurveRegionValues& wet,
    std::span<const PathCurve> paths,std::span<const PathIntersection> hits,std::span<const Contour> rims,
    const CliffRules& rules,const FixedSpace& earlier,const PathBridges& elevated)
{
    const auto surface=[&](Point p){return ReadBoundaryCell(domain,wet,p);};
    CurveFootprints seams;
    std::set<Point> returns;
    std::vector<PathBridge> lowSurveys;
    for (const auto& path : paths) {
        const auto count=std::ranges::find_if(hits,[&](const auto& h){ return h.section!=path.Id(); })-hits.begin();
        const auto section=hits.first(count);
        hits=hits.subspan(count);
        const auto line=path.Guide();
        const auto prior=lowSurveys.size();
        for (auto seq=section; !seq.empty();) {
            const auto pair=BankInterval(seq);
            seq=seq.subspan(std::max<std::size_t>(1,pair.size()));
            if (pair.empty() || pair.front().fromLevel!=pair.front().toLevel) continue;
            // Reuse the three-lane physical extent, including skewed banks.
            if (auto link=PathBridges::Propose(domain,surface,pair,path,rules,false))
                lowSurveys.push_back(std::move(*link));
        }
        const auto crossings=std::span(lowSurveys).subspan(prior);
        if (!path.LevelOnly() && !path.Closed()) {
            const auto claims=[&](const GroundReach& r){CommonGradeClaims(path,r,rims,rules,earlier,returns);};
            std::ranges::for_each(GroundReaches(path,section,elevated,{},crossings),claims);
        }
    }
    // Attach a displaced low reach to its incoming bank. Both rims
    // may meet the same frame; the common editor then carries the
    // opposite rim instead of severing the intervening water.
    if (!returns.empty()) for (const auto& bridge : lowSurveys) {
        const auto& a=bridge.banks.front();
        const auto& b=bridge.banks.back();
        const auto low=bridge.span.Space(rules,domain,surface);
        // A displaced bank can take today's dry end row with it.
        // Carry each claimed row of this overlay with the cut.
        for (auto p : low.body) if (returns.contains(p)) {
            const auto d=[&](Point x){return std::abs(x.x-p.x)+std::abs(x.y-p.y);};
            const auto& contact=d(a.to)<=d(b.from) ? a : b;
            ContactArea(seams,{contact.contour,BoundaryProfile::RightLayer,ArcAnchor::Arm,
                rims[contact.contour].Edges().at(contact.edge)}).push_back(p);
        }
    }
    return seams;
}

// A pair of occupied terminals can leave less than the physical run
// of the intervening grades. Only a return to the same plane permits
// a flat passage. Give the common editor the actual requested cells.
CurveFootprints FlatPassages(const HeightField& domain,std::span<const PathCurve> paths,
    std::span<const PathIntersection> hits,std::span<const Contour> rims,const CliffRules& rules,
    const std::set<std::size_t>& flexible,const PathBridges& elevated,
    CurveFootprints& seams,const std::function<void(Point)>& retain)
{
    CurveFootprints cells;
    for (const auto& path : paths) {
        const auto count=std::ranges::find_if(hits,[&](const auto& h){ return h.section!=path.Id(); })-hits.begin();
        const auto section=hits.first(count);
        hits=hits.subspan(count);
        // A classified reach already has its own exact grade changes
        // and bank rows. A short low deck is not a removable land tip.
        if (path.Intervals().Size()) continue;
        const auto line=path.Guide();
        const auto reaches=GroundReaches(path,section,elevated,flexible);
        for (const auto& reach : reaches) {
            const auto [begin,end,run,a,b]=reach;
            if (!elevated.spans.empty()) path.VisitFootprint(rules,retain,
                begin==0 && end==line.size() ? std::span<const Point>{} : line.subspan(begin,end-begin));
            if (path.LevelOnly() || path.Closed()) continue;
            const bool free=a.flexible && b.flexible;
            if (run.empty() && !free) continue;
            const bool tooShort=!FitsGradeLength(line.subspan(begin,end-begin),run,path.Profile(),rims,rules,domain);
            const bool anchored=(a.flexible && end<line.size()) || (b.flexible && begin!=0);
            if (tooShort && (free || anchored)) {
                // A flexible socket may take the level of a fixed landing.
                // Preserve that landing and move the connected run with it.
                auto& runSpace=cells.emplace_back().body;
                path.VisitFootprint(rules,[&](Point p) { runSpace.push_back(p); },line.subspan(begin,end-begin));
                continue;
            }
            if (!free && (run.size()<2 || run.front().fromLevel!=a.level || run.back().toLevel!=b.level)) continue;
            // A return can be embedded between genuine changes of level.
            // Preserve the other grades and their original anchors.
            for (auto entry=run.begin(); entry!=run.end(); ++entry) {
                // A short return to the same dry surface can also cross
                // the tip of a shore. Keep all fixed approach edges intact.
                if (entry->fromOwner) continue;
                const auto exit=std::find_if(entry+1,run.end(),[&](const auto& h) {
                    return h.contour==entry->contour && h.toLevel==entry->fromLevel && !h.toOwner;
                });
                if (exit==run.end()) continue;
                const auto first=(entry->station<=begin || (tooShort && entry==run.begin())) ? begin : entry->station-1;
                const auto past=tooShort && exit+1==run.end() ? end : std::min(end,exit->station+1);
                if (past<=first+1) continue;
                if (!tooShort) {
                    // Measure the actual fragment cut off by the straight
                    // reach. A narrow ridge can still have two large arms.
                    if (exit!=entry+1 || entry->station<=begin || exit->station>=end) continue;
                    const auto step=entry->to-entry->from;
                    const int n=int(exit->station-entry->station);
                    if (exit->to-entry->to!=Point{step.x*n,step.y*n}) continue;
                    const auto tip=SmallCurveReturn(rims[entry->contour],entry->edge,exit->edge);
                    if (tip.empty()) continue;
                    auto& patch=ContactArea(seams,CrossingArm(rims,entry->contour,entry->edge,entry->from));
                    patch.insert(patch.end(),tip.begin(),tip.end());
                    // This edit withdraws a complete return. Its chord,
                    // unlike a rigid landing, does not own another apron.
                    entry=exit;
                    continue;
                }
                auto& runSpace=ContactArea(cells,CrossingArm(rims,entry->contour,entry->edge,entry->from));
                path.VisitFootprint(rules,[&](Point p){ runSpace.push_back(p); },line.subspan(first,past-first));
                entry=exit;
            }
        }
    }
    return cells;
}

static std::vector<CurveProjection> PassageWindows(std::span<const Contour> contours,
    std::span<PathPassage> requests,const CliffRules& rules,std::vector<CurveConnection>& contacts)
{
    for (auto& item : requests) {
        if (auto* ramp=std::get_if<PlannedRamp>(&item.piece)) contacts.push_back(RampConnection(*ramp));
        else if (const auto& bridge=std::get<PathBridge>(item.piece); bridge.span.elevated)
            item.heads=bridge.ProjectHeads(rules,contours);
    }
    for (const auto& item : requests)
        for (const auto& head : item.heads) contacts.push_back(head.arc.connection);
    return SeparateCurvePorts(contours,contacts);
}

void ProjectGrades(std::span<PathPassage> requests,std::span<const GradeGroup> groups,
    std::span<const Contour> contours,const CliffRules& rules,const MapDomain& domain,const std::vector<bool>& locked,
    FixedSpace fixed,const PathSurface& surface)
{
    // Project against the actual fixed frames of the other passages.
    // A flat landing may be shared only at the required elevation.
    for (auto& item : requests) if (const auto* bridge=std::get_if<PathBridge>(&item.piece)) {
        fixed.Add(bridge->span.Space(rules,domain,surface));
    }
    for (auto group : groups) for (auto& item : requests.subspan(group.begin,group.count)) {
        const auto& hit=item.hit;
        const auto& rim=contours[hit.contour];
        const auto& shape=rules.PathRamp(group.part.Profile().family,rim.Edges()[hit.edge].outward);
        auto& ramp=std::get<PlannedRamp>(item.piece);
        static_cast<RampPlacement&>(ramp)=ProjectCrossing(rim,hit.contour,hit.edge,shape);
        if (group.part.Intervals().Size()) {
            const auto seat=RoadGrade(group.part,int(hit.station),rules);
            if (seat.origin!=ramp.origin || seat.shape!=ramp.shape || seat.datum!=ramp.datum)
                throw std::runtime_error("grade displaced from road at ("+std::to_string(hit.to.x)+","+std::to_string(hit.to.y)+")");
        }
    }
    // An exact vertex on a returning arm can lie beyond another fixed
    // contact. Its original interval bounds projection just like its body
    // bounds placement. Only the new seats consume projected shifts.
    std::vector<CurveConnection> contacts;
    const auto projection=PassageWindows(contours,requests,rules,contacts);
    // When the landings consume a complete reach, its frames are
    // already fixed by the two end sockets. Other reaches must see
    // those frames and their port clearances before choosing a cut.
    struct Seat { const GradeGroup* group; std::size_t index; bool fixed; };
    std::vector<Seat> seats;
    std::size_t offset=0;
    for (const auto& group : groups) {
        std::size_t used=1;
        for (auto& item : requests.subspan(group.begin,group.count))
            used+=std::get<PlannedRamp>(item.piece).shape->LandingDistance();
        seats.push_back({&group,offset,group.part.Intervals().Size() || group.first+used==group.past});
        offset+=group.count;
    }
    std::ranges::stable_partition(seats,&Seat::fixed);
    for (const auto& seat : seats) {
        auto next=seat.index;
        const auto& [part,begin,count,first,past]=*seat.group;
        const auto grades=requests.subspan(begin,count);
        const auto line=part.Guide();
        // Once the road has a profile it owns the physical grade. The
        // contour projection can trim its source arc, never move the seat.
        const bool seated=part.Intervals().Size()!=0;
        std::vector<CurveCut> occupied;
        for (const auto& item : grades) {
            const auto& hit=item.hit;
            const auto& shape=*std::get<PlannedRamp>(item.piece).shape;
            const int length=shape.LandingDistance();
            const auto station=std::min(hit.station,line.size()-1);
            const auto shift=projection[next++].offset;
            const auto delta=hit.to+(seated ? Point{} : shift)-line[station],step=hit.to-hit.from;
            const int start=int(station)-int(first)-(length+1)/2+delta.x*step.x+delta.y*step.y;
            occupied.push_back({start,start+length});
        }
        if (past<first || past>line.size()) throw std::runtime_error("invalid grade interval on section "+
            std::to_string(part.Id())+" first="+std::to_string(first)+" past="+std::to_string(past)
            +" size="+std::to_string(line.size()));
        int required=1;
        for (const auto& cut : occupied) required+=cut.last-cut.first;
        if (required>int(past-first)) {
            const auto p=grades.front().hit.from;
            throw std::runtime_error("fixed intervals exceed the guide between the two terminals at ("+
                std::to_string(p.x)+","+std::to_string(p.y)+") section "+std::to_string(part.Id())
                +" need="+std::to_string(required)+" available="+std::to_string(past-first));
        }
        const auto translation=[&](const PathIntersection& hit,CurveCut interval) {
            return line[first+(interval.first+interval.last+1)/2]-hit.to;
        };
        std::set<std::pair<std::size_t,int>> touching;
        const auto conflict=[&](std::size_t i,CurveCut at) -> SpaceConflict {
            const auto& placement=std::get<PlannedRamp>(grades[i].piece);
            RampPlacement projected=placement;
            projected.origin=placement.origin+translation(grades[i].hit,at);
            // LocalSize limits playable walks. Physical attachments use
            // the full map domain, including the non-playable border.
            const auto origin=projected.origin;
            // Both physical landings must be on this interval. Its
            // midpoint alone cannot tell whether the guide has turned.
            const auto upper=origin+placement.shape->upperLanding;
            const auto lower=origin+placement.shape->lowerLanding;
            const bool rising=grades[i].hit.toLevel>grades[i].hit.fromLevel;
            if (line[first+at.first]!=(rising ? lower : upper)
                || line[first+at.last]!=(rising ? upper : lower)) return {origin,"landing off the straight reach"};
            // A shifted grade also moves the flat run on the high
            // side. It cannot carry that run through an earlier deck.
            const auto& crossing=grades[i].hit;
            const auto pivot=std::clamp(crossing.station,first,past);
            const auto start=rising ? first+at.last : pivot;
            const auto finish=rising ? pivot : first+at.first;
            for (auto j=start; j<finish; ++j) {
                SpaceConflict blocked;
                VisitCrossSection(line[j],crossing.to-crossing.from,part.Profile().lanes,[&](Point p) {
                    if (fixed.HitsOverhead(p,std::max(crossing.fromLevel,crossing.toLevel))) blocked={p,"deck above shifted landing"};
                });
                if (blocked) return blocked;
            }
            // A through cut needs the adjacent socket on both retained
            // arms. Ordinary road sections may still leave the diamond.
            const auto space=projected.Space();
            const auto mates=projection[seat.index+i].Mates(RampConnection(projected),contacts);
            if (auto why=fixed.PlacementConflict(domain,space,&mates)) return why;
            if (fixed.MeetsOtherApproach(domain,space,&mates)) touching.emplace(i,at.first);
            for (auto offset : placement.shape->reserve) {
                const auto p=origin+offset;
                if (!domain.Contains(p)) continue;
                if (!locked.empty() && locked[domain.Index(p)]) return {p,"locked ramp reserve"};
            }
            return {};
        };
        struct Options { SpaceConflict nearest; int distance=INT_MAX; bool found=false; };
        std::vector<Options> options(count);
        const auto available=[&](std::size_t i,CurveCut at) {
            const auto why=conflict(i,at);
            auto& result=options[i];
            if (!why) result.found=true;
            else if (const int d=std::abs(at.first-occupied[i].first); d<result.distance) {
                result.nearest=why;
                result.distance=d;
            }
            return !why;
        };
        const auto touches=[&](std::size_t i,CurveCut at){return CurveSeatCost{0,touching.contains({i,at.first})};};
        if (seated) {
            for (std::size_t i=0; i<count; ++i) {
                const auto cut=occupied[i];
                if (cut.first<0 || cut.last>=int(past-first) || (i && occupied[i-1].last>cut.first))
                    throw std::runtime_error("fixed grade outside its road interval");
                if (auto why=conflict(i,cut)) throw std::runtime_error("fixed grade meets "+why.Describe());
            }
        } else if (!TrySeparateCurveIntervals(occupied,int(past-first),available,{},{},{},touches)) {
            const auto it=std::ranges::find_if(options,[](const Options& o){return !o.found && o.nearest;});
            const auto p=grades[it==options.end() ? 0 : it-options.begin()].hit.from;
            const auto reason=it==options.end() ? "no ordered placement for ramp intervals" :
                "no available ramp position, nearest candidate meets "+it->nearest.Describe();
            throw std::runtime_error("grade crossing at ("+std::to_string(p.x)+","+std::to_string(p.y)
                +") section "+std::to_string(part.Id())+" stations="+std::to_string(past-first)
                +" grades="+std::to_string(count)+" "+reason);
        }
        for (std::size_t i=0; i<count; ++i) {
            const auto& hit=grades[i].hit;
            const auto shift=translation(hit,occupied[i]);
            auto& ramp=std::get<PlannedRamp>(grades[i].piece);
            ramp=PlaceCrossing(contours[hit.contour],ramp,shift,projection[seat.index+i].window);
            contacts[seat.index+i]=RampConnection(ramp);
            fixed.Add(ramp.Space());
        }
    }
}

// Before junction cuts there can be several references to one crossing.
// Match the same pair of directed faces in either order. The wider user
// supplies the physical crossing, as in ShareSection.
}

std::vector<BridgeTravel> PathGraph::RequiredTravel(const MapDomain& domain,std::span<const PathPassage> requests,
    std::vector<RampPlacement>& ramps) const
{
    std::vector<BridgeTravel> network;
    std::map<std::pair<Point,Point>,std::size_t> indices;
    std::map<std::pair<Point,Point>,const PathPassage*> grades;
    for (const auto& item : requests) {
        if (std::holds_alternative<PlannedRamp>(item.piece)) {
            const auto& hit=item.hit;
            auto& owner=grades[std::minmax(hit.from,hit.to)];
            if (!owner || Part(hit.section).Profile().lanes>Part(owner->hit.section).Profile().lanes)
                owner=&item;
            continue;
        }
        const auto& link=std::get<PathBridge>(item.piece);
        const auto& a=link.banks.front();
        const auto [where,inserted]=indices.emplace(link.span.exitSide>=0
            ? std::pair{link.span.first,link.span.last}
            : std::pair<Point,Point>(std::minmax(a.from,link.banks.back().to)),network.size());
        if (inserted) network.emplace_back(&link);
        auto& trip=network[where->second];
        const auto& part=Part(a.section);
        if (part.Profile().lanes>Part(trip.crossing->banks[0].section).Profile().lanes) trip.crossing=&link;
        for (std::size_t id=0; id<routes_.size(); ++id) {
            const auto& route=routes_[id];
            const auto use=std::ranges::find(route,a.section,&PathUse::section);
            if (use==route.end()) continue;
            const auto offset=use->reverse ? part.Guide().size()-a.station : a.station;
            trip.routes.push_back({id,originals_[id].TravelGoals(domain),use->first+offset,
                use->reverse!=(a.from==link.span.last)});
        }
    }
    for (const auto& [faces,item] : grades) ramps.push_back(std::get<PlannedRamp>(item->piece));
    return network;
}

// Only a declared level separates crossing planes before the network
// is known. An optional future bridge has no authority over a junction.
void PathGraph::ReadPlanes(const PathCurve& line,const HeightField& domain,const CurveRegionValues& wet,
    std::span<const Contour> rims,const std::set<Point>& axis)
{
    grades_.erase(grades_.lower_bound({line.source_,0}),grades_.lower_bound({line.source_+1,0}));
    if (line.Intervals().Size()) {
        for (auto [at,run] : line.Intervals().Starts()) grades_[{line.source_,at}]=run.level;
        return;
    }
    if (line.LevelOnly()) return;
    const auto surface=[&](Point p){ return ReadBoundaryCell(domain,wet,p); };
    const auto crossings=Intersections({&line,1},domain,surface,rims);
    for (const auto& hit : crossings) if (hit.fromLevel!=hit.toLevel) {
        // Only the carrier runs along the deck. A different path can
        // touch a bank and leave it before the other end of this span.
        const auto edge=rims[hit.contour].Edges()[hit.edge];
        grades_[{line.source_,hit.station}]=axis.contains(hit.from) && axis.contains(hit.to) && bridgeHeads_.contains(edge)
            ? std::max(hit.toLevel,hit.fromLevel) : hit.toLevel;
    }
}

static void RetainFaces(CurveFootprints& seams,const MapDomain& map,std::span<const Contour> rims,
    const RimEdge& edge)
{
    const auto root=FindArm(rims,edge,BoundaryProfile::RightLayer);
    if (!root) return; // An internal fixed seam is already covered by its own frame.
    if (map.Contains(edge.high)) ContactArea(seams,*root).push_back(edge.high);
    auto opposite=*root;
    opposite.side=BoundaryProfile::LeftLayer;
    if (map.Contains(edge.Low())) ContactArea(seams,opposite).push_back(edge.Low());
}

static void PublishCurveEdits(HeightField& ground,std::vector<RegionGuide>& regions,std::vector<Contour>& relief,
    WaterPlan& water,std::span<const Contour> original,std::vector<Contour>& rims,const FootprintAvoidance& edit)
{
    if (edit.moved.empty()) return;
    RejoinRegionEdits(ground,regions,water,original,rims,edit);
    water.CheckConnections(ground,"curve clearance disconnects a water body");
    if (water.openContacts) relief=ReliefArcs(DescribeRegionLevels(regions,ground),water);
    else {
        std::erase_if(rims,[](const auto& rim){return rim.waterRegion;});
        relief=std::move(rims);
    }
    BindJunctions(ground,water.junctions,relief,water.shores);
}

// The unbound contacts occupy intervals on the intact guide. Their
// endpoints are shared landing rows, just as in the final grade projection.
static CurveCut ContactInterval(const PathIntersection& hit,const PathProfile& profile,const CliffRules& rules,bool deck)
{
    const int i=int(hit.station);
    if (deck && hit.fromLevel==hit.toLevel) return {i-1,i};
    if (!deck && !hit.fromOwner && !hit.toOwner) {
        const auto step=hit.toLevel>hit.fromLevel ? hit.from-hit.to : hit.to-hit.from;
        const auto outward=int(std::ranges::find(Direction,step)-Direction.begin());
        const int length=rules.PathRamp(profile.family,outward).LandingDistance();
        return {i-(length+1)/2,i+length/2};
    }
    // A low bridge includes the dry bank row and connects one row
    // farther inland. The high head also occupies the first low row.
    const int depth=hit.fromLevel==hit.toLevel ? 1 : BridgeSpan::HeadDepth;
    return (hit.fromOwner || hit.fromLevel<hit.toLevel) ? CurveCut{i-depth,i+1} : CurveCut{i-2,i+depth-1};
}

// Project the known fixed footprints before a later support can turn
// an ordinary change of level into a bridge bank. Nothing is stamped.
static FixedSpace ContactSpaceAt(const PathCurve& path,const PathIntersection& hit,
    const Contour& rim,const CliffRules& rules,Point shift,bool deck)
{
    if (deck && hit.fromLevel==hit.toLevel) return {};
    const auto edge=rim.Edges().at(hit.edge);
    const RimEdge wall{edge.high+shift,edge.outward};
    FixedSpace space;
    if (hit.fromLevel==hit.toLevel) {
        // Reserve the full overlay cross section at this contact.
        const auto d=Direction[wall.outward];
        VisitCrossSection(wall.high,d,3,[&](Point p) {
            space.Occupy(p);
            space.Occupy(p+d);
        });
    } else if (deck || hit.fromOwner || hit.toOwner || path.LevelOnly()) {
        if (const auto head=BridgeSpan::HeadAt(rules,wall,rim.low,
            path.Profile().family==BoundaryFamily::Highway,hit.fromOwner || hit.toOwner))
            BridgeSpan::ReserveHead(space,wall,*head);
    } else {
        const auto& shape=rules.PathRamp(path.Profile().family,edge.outward);
        auto ramp=ProjectCrossing(rim,hit.contour,hit.edge,shape);
        ramp.origin=ramp.origin+shift;
        space=ramp.Space();
    }
    return space;
}

struct ContactSurvey {
    FixedSpace prior,pavement,required;
    std::set<std::size_t> deck;
    std::set<Point> fixed;
    std::vector<RimEdge> anchors;
};

static std::optional<CurveFootprints> SeparateContacts(const MapDomain& domain,const PathCurve& path,std::span<const PathIntersection> hits,
    int first,int last,const CliffRules& rules,std::span<const Contour> rims,ContactSurvey& survey,std::ofstream& order)
{
    const auto& prior=survey.prior;
    const auto line=path.Guide();
    std::vector<CurveCut> cuts;
    int used=0;
    for (const auto& hit : hits) {
        const auto cut=ContactInterval(hit,path.Profile(),rules,survey.deck.contains(hit.station));
        used+=cut.last-cut.first;
        cuts.push_back({cut.first-first,cut.last-first});
    }
    if (used>last-first) return {};
    const auto original=cuts;
    const auto station=[&](std::size_t i,CurveCut at) {
        return int(hits[i].station)+at.first-original[i].first;
    };
    const auto position=[&](std::size_t i,CurveCut at) {
        const auto& hit=hits[i];
        const auto target=station(i,at);
        return ContactSpaceAt(path,hit,rims[hit.contour],rules,line[target]-hit.to,survey.deck.contains(hit.station));
    };
    const auto available=[&](std::size_t i,CurveCut at) {
        const auto& hit=hits[i];
        const int j=station(i,at),delta=j-int(hit.station);
        const auto step=hit.to-hit.from;
        if (j<=0 || j>=int(line.size()) || line[j]!=hit.to+Point{step.x*delta,step.y*delta}) return false;
        // The section itself may not change sides through a retained
        // structure, even when the final landing would be clear.
        if (!survey.fixed.empty()) for (int k=std::min(j,int(hit.station)); k<std::max(j,int(hit.station)); ++k) {
            bool blocked=false;
            VisitCrossSection(line[k],step,path.Profile().lanes,[&](Point p){blocked|=survey.fixed.contains(p);});
            if (blocked) return false;
        }
        const auto space=position(i,at);
        // A mouth is shareable with a landing on the same plane, but is
        // still real pavement when a water structure is projected first.
        return space.HasSocketRoom(domain) && prior.Fits(space) && prior.AllowsApproaches(space)
            && std::ranges::none_of(space.body,[&](Point p){ return survey.pavement.Blocks(p); });
    };
    std::vector<std::size_t> priority;
    std::vector<int> distances;
    for (const auto& hit : hits) distances.push_back(std::min(prior.Distance(hit.from),prior.Distance(hit.to)));
    for (std::size_t i=0; i<hits.size(); ++i) priority.push_back(i);
    std::ranges::stable_sort(priority,{},[&](auto i){return distances[i];});
    // Two interfaces incident on the same straight reach can move
    // together. Their actual landings determine the interval limits.
    std::vector<CurveGap> gaps;
    for (std::size_t i=1; i<hits.size(); ++i) {
        const auto& a=hits[i-1];
        const auto& b=hits[i];
        auto& gap=gaps.emplace_back();
        const auto step=b.to-b.from;
        const int n=int(b.station-a.station);
        gap.carry=a.toOwner && a.toOwner==b.fromOwner && step==a.to-a.from
            && b.to-a.to==Point{n*step.x,n*step.y};
    }
    if (!TrySeparateCurveIntervals(cuts,last-first+1,available,priority,gaps)) return {};
    CurveFootprints faces;
    std::map<int,std::set<Point>> swept;
    for (auto i : priority) {
        const auto& h=hits[i];
        const int at=int(h.station),target=station(i,cuts[i]);
        const auto space=position(i,cuts[i]);
        survey.prior.Add(space);
        if (order.is_open()) {
            const auto gap=i ? gaps[i-1] : CurveGap{};
            order<<path.Id()<<'\t'<<at<<'\t'<<target<<'\t'<<distances[i]<<'\t'
                <<h.to.x<<'\t'<<h.to.y<<'\t'<<line[target].x<<'\t'<<line[target].y<<'\t'<<survey.deck.contains(h.station)
                <<'\t'<<gap.requested<<'\t'<<(i ? cuts[i].first-cuts[i-1].last : 0)<<'\t'<<gap.carry<<'\n';
        }
        // Only a retained position anchors the present wall. A moved
        // crossing already has its new physical footprint in the survey.
        if (target==at) {
            if (h.fromLevel!=h.toLevel) {
                if (h.fromOwner || h.toOwner || survey.deck.contains(h.station)) survey.anchors.push_back(rims[h.contour].Edges()[h.edge]);
                survey.required.Add(space);
            }
            continue;
        }
        survey.required.Add(space);
        const auto step=h.to-h.from;
        const auto tangent=Point{-step.y,step.x};
        int low=0,high=0;
        for (const auto& [p,z] : space.faces.Cells()) {
            const auto delta=p-line[target];
            const int lane=delta.x*tangent.x+delta.y*tangent.y;
            low=std::min(low,lane);
            high=std::max(high,lane);
        }
        // Each lane starts on its own original rim, not on a rectangle
        // about the centre station. This includes the turns of the
        // original cut so no isolated sliver is left behind a wide wall.
        const auto& rim=rims[h.contour];
        const auto& edges=rim.Edges();
        const auto edge=edges[h.edge];
        const auto u=Direction[(edge.outward+1)%4];
        const auto delta=line[target]-h.to;
        for (int j=std::min(at,target-1); j<=std::max(at-1,target); ++j) {
            // An overlay has no cliff sockets. Its actual end row can
            // be wider than the approaching path, even on a single lane.
            if (space.faces.empty() && !space.body.empty()) {
                for (auto p : space.body) {
                    const auto d=p-edge.high-delta;
                    const int lane=d.x*tangent.x+d.y*tangent.y;
                    swept[j].insert(line[j]+Point{lane*tangent.x,lane*tangent.y});
                }
            } else VisitCrossSection(line[j],step,path.Profile().lanes,[&](Point p){swept[j].insert(p);});
        }
        if (space.faces.empty()) continue;
        const int sign=u==tangent ? 1 : -1;
        const auto sweep=[&](RimEdge e) {
            if (e.outward!=edge.outward) return;
            const auto origin=(h.toLevel>h.fromLevel ? e.high : e.Low())-h.to;
            const int lane=origin.x*tangent.x+origin.y*tangent.y;
            const int source=at+origin.x*step.x+origin.y*step.y;
            // The outer arm can turn before reaching the original
            // station. Its editable part ends at the retained piece.
            const int side=source>=target ? 1 : -1;
            const int lo=std::max(first,std::min(source,target-1));
            const int hi=std::min(last,std::max(source-1,target));
            for (int j=side>0 ? lo : hi; j>=lo && j<=hi; j+=side) {
                const auto p=line[j]+Point{lane*tangent.x,lane*tangent.y};
                if (survey.fixed.contains(p)) break;
                swept[j].insert(p);
            }
        };
        if (!rim.closed && (!h.edge || h.edge+1==edges.size())) {
            // A contact at a clipped tip has only one original arm.
            // Translate its exposed end up to the new map intersection.
            // A fixed terminal inside the map must not be extended.
            const auto out=h.edge ? u : Point{}-u;
            const auto visible=[&](RimEdge e) { return domain.Contains(e.high) && domain.Contains(e.Low()); };
            if (visible({edge.high+out,edge.outward})) continue;
            for (auto e=edge; visible({e.high+delta,e.outward}); e.high=e.high+out) sweep(e);
            for (int k=int(h.edge)+(h.edge ? -1 : 1); k>=0 && k<int(edges.size()); k+=h.edge ? -1 : 1) {
                const auto offset=edges[k].high-edge.high;
                const int lane=offset.x*tangent.x+offset.y*tangent.y;
                if (lane<low || lane>high || edges[k].outward!=edge.outward) break;
                sweep(edges[k]);
            }
            continue;
        }
        std::vector<RimEdge> wall;
        for (int k=sign>0 ? low : -high; k<=(sign>0 ? high : -low); ++k)
            wall.push_back({edge.high+delta+Point{k*u.x,k*u.y},edge.outward});
        const auto [start,finish]=ProjectInsertionEnds(rim,int(h.edge),wall);
        const auto cut=AnchorCurveInsertion(std::span(edges),start,finish,rim.closed);
        for (int k=cut->first; k<=cut->last; ++k) {
            const auto e=edges[k%edges.size()];
            const auto offset=e.high-edge.high;
            const int lane=offset.x*tangent.x+offset.y*tangent.y;
            if (lane>=low && lane<=high) sweep(e);
        }
    }
    // Adjacent seats bind the two ends of an uninterrupted ground
    // reach. An editable bank may move to either side of the reach,
    // but may not introduce two new grade changes in its middle.
    for (std::size_t i=1; i<hits.size(); ++i) {
        const auto& a=hits[i-1];
        const auto& b=hits[i];
        if (a.toOwner || b.fromOwner || a.toLevel!=b.fromLevel) continue;
        const auto lo=first+cuts[i-1].last,hi=first+cuts[i].first;
        const auto& seats=survey.required.landings;
        const auto landing=[&](Point p) { return seats.Meets(p,a.toLevel); };
        if (lo>=hi || !landing(line[lo]) || !landing(line[hi])) continue;
        std::vector<Point> strip;
        path.VisitFootprint(rules,[&](Point p) {
            if (domain.Contains(p) && !survey.required.Blocks(p)) strip.push_back(p);
        },line.subspan(lo,hi-lo+1));
        survey.required.landings.Add(a.toLevel,std::move(strip));
    }
    // A moving seam can pass the old station of its neighbour. Only
    // the final ordered faces own the strip, once per station.
    std::size_t next=0;
    for (const auto& [j,row] : swept) {
        while (next<hits.size() && station(next,cuts[next])<=j) ++next;
        const auto& h=hits[next ? next-1 : 0];
        auto arc=CrossingArm(rims,h.contour,h.edge,next ? h.to : h.from,ArcAnchor::Region);
        if (next && j<int(h.station)) arc.kind=ArcAnchor::Through;
        else if (next<hits.size() && j>=int(hits[next].station)) {
            const auto& incoming=hits[next];
            arc=CrossingArm(rims,incoming.contour,incoming.edge,incoming.from,ArcAnchor::Through);
        }
        auto& patch=ContactArea(faces,arc);
        patch.insert(patch.end(),row.begin(),row.end());
    }
    return faces;
}

// Survey the actual crossing frames on intact routes. A bend or support
// has not been chosen here. Only the public editor can move a boundary.
// Outside the last socket the native contact (including its
// first flat layer) has to fit on every lane. An incomplete last
// row cannot be recovered farther out along a straight exit.
static void IncludeShortExit(const MapDomain& ground,const CurveRegionValues& wet,const PathCurve& path,Point at,std::set<Point>& footprint)
{
    for (int end : {0,1}) {
        const auto& tip=path.Ends()[end];
        if (tip.fixed || path.PrefersHighExit(end) || !ground.Contains(tip.terminal)) continue;
        const auto step=GridStep(tip.socket.facing);
        if (ground.Contains(tip.terminal+step)) continue;
        auto socket=at;
        while (footprint.contains(socket+step)) socket=socket+step;
        const auto delta=tip.terminal-socket;
        if (delta.x*step.y!=delta.y*step.x || delta.x*step.x+delta.y*step.y<=0) continue;
        const int width=ProfileFor(BoundaryFamily::Shore).ContactWidth();
        bool crossing=false;
        int available=width;
        for (int k=1; k<=width; ++k)
            VisitCrossSection(socket+Point{step.x*k,step.y*k},step,3,[&](Point p) {
                if (!ground.Contains(p)) available=std::min(available,k-1);
                else if (!wet.empty() && wet[ground.Index(p)]) crossing=true;
            });
        if (available>=(crossing ? width : 2)) continue;
        const auto guide=path.Guide();
        auto i=std::ranges::find(guide,socket);
        auto j=std::ranges::find(guide,tip.terminal);
        if (i==guide.end() || j==guide.end() || std::abs(j-i)!=std::abs(delta.x)+std::abs(delta.y)) continue;
        for (auto p=socket+step; ground.Contains(p); p=p+step)
            VisitCrossSection(p,step,path.Profile().lanes,[&](Point q){
                if (ground.Contains(q)) footprint.insert(q);
            });
    }
}

void PathGraph::ClearCrossings(TerrainPlan& landscape,const RampPlan& plan,const CliffRules& rules,
    const std::filesystem::path& directory)
{
    auto& [ground,regions,relief,water,wet,relayBanks,sourceBanks]=landscape;
    const auto paths=Sections();
    const auto surface=[&](Point p){return ReadBoundaryCell(ground,wet,p);};
    // Snapshot the actual directed arcs on both sides of the edit, before
    // islands or bridge proposals can change the contours again.
    const auto snapshot=[&](const std::string& phase) {
        auto rims=landscape.Boundaries();
        SaveContours(directory/(phase+".txt"),rims);
        std::ofstream kinds(directory/(phase+"-curves.tsv"));
        kinds<<"contour\towner\trise\n";
        for (std::size_t i=0; i<rims.size(); ++i)
            kinds<<i<<'\t'<<rims[i].waterRegion<<'\t'<<rims[i].heightStep<<'\n';
    };
    // A wet center may still be part of an existing dry bank. Use
    // the same physical approach when moving tentative vertices as
    // when submitting the footprint itself.
    const auto contactPlane=[&](const ContactSpace& m) {
        Point nearest=m.at;
        bool touches=surface(nearest).waterOwner!=0;
        int distance=touches ? std::numeric_limits<int>::max() : 0;
        for (auto p : m.footprint) VisitClearanceVicinity(ground,p,[&](Point q) {
            const auto cell=surface(q);
            if (cell.waterOwner || cell.level!=m.level) touches=true;
            if (!cell.waterOwner && distance) {
                const auto d=q-m.at;
                const int gap=std::abs(d.x)+std::abs(d.y);
                if (gap<distance) { nearest=q; distance=gap; }
            }
        });
        return std::pair{surface(nearest),touches};
    };
    std::set<Point> contacts,pendingOutlets;
    struct Crossing { std::size_t first,second; ContactSpace space; };
    std::vector<Crossing> meetings;
    FixedSpace approaches;
    FixturePlanes mouths,crossings;
    const auto available=[&](Point p) {
        if (!ground.Contains(p)) return false;
        const auto it=water.junctionOwner.find(p);
        return it==water.junctionOwner.end() || MovableContact(water.junctions[it->second],rules);
    };
    const auto originalRims=landscape.Boundaries();
    const auto initial=Intersections(paths,ground,surface,originalRims);
    std::ofstream trace;
    if (!directory.empty()) {
        Save(ground,directory,"crossings-");
        snapshot("before-crossings");
        trace.open(directory/"crossing-clearance.tsv");
        trace<<"first\tsecond\tx\ty\tcells\tresult\tmoved\tblocked\n";
        SavePathIntersections(directory,initial,"before-crossings.tsv");
    }
    for (std::size_t i=0; i<paths.size(); ++i) for (const auto& other : paths.first(i)) {
        const auto& path=paths[i];
        auto m=ContactOf(path,other,rules.PathFixtures());
        if (!m || !ground.Contains(m->at)) continue;
        if (m->upper) {
            const auto& lower=*m->upper==path.Id() ? other : path;
            const auto guide=lower.Guide();
            const auto at=std::ranges::find(guide,m->at)-guide.begin();
            const int wing=MapGenWoodBridges::RoadHalfWidth;
            const auto covered=CoveredWaterOutlets(ground,water,wet,m->footprint);
            pendingOutlets.insert(covered.begin(),covered.end());
            m->footprint.clear();
            lower.VisitFootprint(rules,[&](Point p){m->footprint.insert(p);},
                guide.subspan(at-wing,2*wing+1));
            // A grade separation has no flat node. Its ground lanes
            // move with their own banks and the overhead clearance.
            contacts.insert(m->footprint.begin(),m->footprint.end());
            crossings.Add(m->level,{m->footprint.begin(),m->footprint.end()});
            continue;
        } else {
            IncludeShortExit(ground,wet,path,m->at,m->footprint);
            IncludeShortExit(ground,wet,other,m->at,m->footprint);
        }
        contacts.insert(m->footprint.begin(),m->footprint.end());
        // A land intersection already has a plane. Uncommitted
        // transition vertices give way to its actual footprint before
        // their reservations become immovable in the ordinary editor.
        const auto plane=contactPlane(*m).first;
        crossings.Add(m->level,{m->footprint.begin(),m->footprint.end()});
        if (!plane.waterOwner && plane.level==m->level) {
            std::vector<Point> footprint;
            std::ranges::copy_if(m->footprint,std::back_inserter(footprint),available);
            mouths.Add(m->level,std::move(footprint));
        }
        meetings.push_back({path.Id(),other.Id(),*m});
    }
    // A provisional vertex removes its seams from both ordinary
    // guides. Expose a crossed seam before surveying the open arcs,
    // otherwise the next high bank can appear to be missing.
    std::set<std::pair<Point,Point>> seams;
    for (const auto& j : water.junctions) if (MovableContact(j,rules))
        for (const auto& f : j.seams) seams.insert(std::minmax(f.edge.high,f.edge.Low()));
    if (!seams.empty()) VisitPathEdges(paths,ground,surface,[&](const PathCurve& path,std::size_t,Point a,Point b) {
        if (!seams.contains(std::minmax(a,b))) return;
        for (auto c : {a,b}) VisitCrossSection(c,b-a,path.Profile().lanes,[&](Point p) {
            if (available(p)) approaches.clearance.insert(p);
        });
    });
    DeclareRoadApproaches(approaches,ground,water,mouths);
    if (TransitionConflict(water,approaches)) {
        relief=ProjectBankContacts(ground,water,regions,rules,approaches,{},sourceBanks);
        wet=DescribeWaterOwners(ground,water);
        if (!directory.empty()) {
            const auto out=directory/"crossing-contacts";
            std::filesystem::create_directories(out);
            SaveJunctions(out,ground,water.junctions);
        }
    }
    auto locks=water.FixtureLocks(ground);
    locks.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    ground.ProtectFootprints(FixtureId::Ramp,locks);
    std::map<int,IslandSpace> basins;
    for (const auto& [first,second,m] : meetings) {
        const auto report=[&](const char* result,const FootprintAvoidance& edit={}) {
            if (trace.is_open()) trace<<first<<'\t'<<second<<'\t'<<m.at.x<<'\t'<<m.at.y<<'\t'
                <<m.footprint.size()<<'\t'<<result<<'\t'<<edit.moved.size()<<'\t'<<edit.blocked.size()<<'\n';
        };
        // The footprint itself and its normal connection faces determine
        // whether there is any existing dry side to which it can attach.
        const auto [base,touches]=contactPlane(m);
        if (!m.upper && surface(m.at).level<m.level) { report("support"); continue; }
        if (!touches && base.level==m.level) { report("clear"); continue; }
        const auto original=landscape.Boundaries();
        CurveFootprints cells{{{},LandingSide(original,m.level)}};
        auto& footprint=cells.front();
        if (base.waterOwner) {
            // Leave a detached island to the common island survey.
            // A channel instead needs a continuous return to its bank.
            const auto owner=base.waterOwner;
            auto [room,fresh]=basins.try_emplace(owner);
            if (fresh) room->second=IslandRoom(ground,water,owner-1,IslandRange::ConnectedWater,water.sharedEdges);
            if (!m.upper && room->second.Contains(m.at)) { report("water"); continue; }
            const std::vector<Point> body(m.footprint.begin(),m.footprint.end());
            const auto link=DryBankReturn(ground,water,MapInterior(ground,OutlineCellRegion(body,true)),owner);
            if (link.empty()) { report("water"); continue; }
            for (auto row : link) for (int x=row.first; x<row.past; ++x) footprint.body.push_back({x,row.y});
        }
        footprint.body.insert(footprint.body.end(),m.footprint.begin(),m.footprint.end());
        // Keep the physical exposure intact. Never copy out the wet
        // portion as a second footprint or as proposed bank material.
        std::set<Point> exposure;
        for (auto at : footprint.body)
            VisitClearanceVicinity(ground,at,[&](Point q) {exposure.insert(q);});
        const bool reachesBank=std::ranges::any_of(exposure,[&](Point p){return surface(p).waterOwner!=0;});
        std::optional<WaterPlan> draft;
        CurveFootprints endpoints;
        if (reachesBank) {
            // A continuous channel cannot be cut from both banks. Bind
            // the footprint to the local approach and let the public
            // editor displace any facing rim, including a returning arm.
            std::optional<RimEdge> origin;
            std::size_t source=0;
            const auto distance=[&](RimEdge e) {
                const auto delta=e.high-m.at;
                return std::abs(delta.x)+std::abs(delta.y);
            };
            for (std::size_t i=0; i<water.shores.size(); ++i) {
                const auto& shore=water.shores[i];
                if (shore.low+shore.heightStep!=m.level) continue;
                for (auto edge : shore.Edges()) if (exposure.contains(edge.Low()) &&
                    (!origin || std::pair{distance(edge),edge}<std::pair{distance(*origin),*origin})) {
                    source=relief.size()+i;
                    origin=edge;
                }
            }
            // A junction has no single direction of advance. Bind
            // the bank, leaving local returns to the arm itself.
            // At a free outlet the exposed arm supplies the attachment.
            // The nearest edge can be the opposite bank.
            const bool exposed=origin && plan.ramps.empty() && std::ranges::any_of(exposure,[&](Point p){
                return surface(p).waterOwner==surface(origin->Low()).waterOwner &&
                    std::ranges::any_of(Direction,[&](Point d){return !ground.Contains(p+d);});
            });
            // A junction is a flat footprint. Its bank owns the
            // adjoining cut, but a different side of this same
            // footprint can touch an unrelated cliff directly.
            if (origin && !exposed) footprint.anchor=ArcAnchor{source,BoundaryProfile::RightLayer};
            for (const auto& body : water.regions) if (
                std::ranges::any_of(body.openMouths,[](const auto& end){return end.second.state==WaterBody::Outlet::Free;}) ||
                std::ranges::any_of(body.tributaries,[&](const auto& branch) {
                    return !branch.empty() && exposure.contains(branch.back());
                })) {
                draft.emplace().regions=water.regions;
                ProjectWaterJoins(ground,*draft,wet,exposure,locks,&endpoints,cells,original);
                break;
            }
        }
        auto retained=locks;
        ProtectWaterEndpoints(ground,draft ? *draft : water,retained);
        auto rims=original;
        const auto edit=plan.ramps.empty() ? AvoidObstacles(ground,rims,cells,retained,&wet,endpoints,MapEnds(rims))
            : AvoidObstacles(ground,std::span(rims),cells,retained,&wet,endpoints);
        if (draft && !edit.moved.empty()) water.regions=std::move(draft->regions);
        PublishCurveEdits(ground,regions,relief,water,original,rims,edit);
        if (!edit.moved.empty() && reachesBank) basins.clear();
        report(!edit.blocked.empty() ? "blocked" : edit.moved.empty() ? "unchanged" : "edited",edit);
    }
    // A common crossing face is now settled. The next operation can
    // already move a water vertex, before the first span is proposed.
    // Only an undecided lower approach still owns a free mouth.
    // Bind that endpoint with its actual bank, before paving.
    for (auto& body : water.regions) body.BindOutlets(pendingOutlets);
    const auto hits=Intersections(paths,ground,surface,landscape.Boundaries());
    if (!directory.empty()) {
        if (!water.regions.empty()) {
            const auto out=directory/"crossing-contacts";
            std::filesystem::create_directories(out);
            SaveWaterPlan(out,water);
        }
        SaveLevelView(directory/"after-crossings.state",ground);
        if (!wet.empty()) SaveWaterSurface(directory/"after-crossings-water.tsv",ground,wet);
        SaveContours(directory/"after-crossings.txt",landscape.Boundaries());
        SavePathIntersections(directory,hits,"after-crossings.tsv");
    }
    std::ofstream shifts;
    if (!directory.empty()) {
        shifts.open(directory/"crossing-intervals.tsv");
        shifts<<"section\tfirst\tlast\tcontacts\tmoved\tblocked\n";
    }
    std::ofstream order;
    if (!directory.empty()) {
        order.open(directory/"contact-order.tsv");
        order<<"section\tstation\ttarget\tdistance\tx\ty\tnew-x\tnew-y\tdeck\trequested-gap\tfree-stations\tfacing\n";
    }
    ContactSurvey survey;
    for (const auto& r : plan.ramps) survey.prior.Add(r.Space());
    for (const auto& j : water.junctions) if (!MovableContact(j,rules)) survey.prior.Add(j.Space());
    survey.fixed=survey.prior.body;
    survey.fixed.insert(survey.prior.clearance.begin(),survey.prior.clearance.end());
    survey.prior.landings.Include(crossings);
    FixturePlanes pavement;
    for (const auto& crossing : meetings) {
        const auto& m=crossing.space;
        // A submerged crossing has no land joint yet. Island seating
        // and a possible lower road have their own physical footprints.
        const auto base=contactPlane(m).first;
        if (base.waterOwner) continue;
        if (!std::ranges::all_of(m.footprint,[&](Point p) {
            if (!ground.Contains(p)) return false;
            const auto cell=surface(p);
            return !cell.waterOwner && cell.level==m.level;
        })) {
            std::vector<Point> footprint;
            for (auto p : m.footprint) if (ground.Contains(p)) footprint.push_back(p);
            pavement.Add(m.level,std::move(footprint));
        }
        for (auto p : m.footprint) survey.pavement.Occupy(p);
    }
    DeclareRoadApproaches(survey.pavement,ground,water,pavement);
    // All placements belong to a single survey. A provisional
    // three-way vertex must see the final targets and their swept
    // faces before its reservation is locked.
    struct Shift {
        std::size_t section;
        int first,last;
        std::vector<PathIntersection> hits;
        CurveFootprints faces,cells;
    };
    std::vector<Shift> schedule;
    const auto surveyed=landscape.Boundaries();
    // A return on the very same arm can close on its own high side.
    // The enclosing terrace can absorb the interval. Independent
    // facing arms still need room to move apart along the route.
    auto pending=std::span<const PathIntersection>(hits);
    for (const auto& path : paths) {
        std::vector<PathIntersection> seats;
        survey.deck.clear();
        while (!pending.empty() && pending.front().section==path.Id()) {
            const auto gap=BankInterval(pending);
            if (ShortBankGap(path,gap) && gap.front().contour==gap.back().contour) {
                pending=pending.subspan(gap.size());
                continue;
            }
            // Both ends use abutments. Interior shores keep their ordered
            // faces under the deck but do not consume another bridge.
            if (NeedsElevatedSpan(path,gap))
                for (const auto& h : gap) survey.deck.insert(h.station);
            if (gap.empty()) {
                // An elevated exit has one abutment. It contributes its
                // real wet or dry face to the same interval projection.
                const auto reach=ExitReach(pending,path);
                if (reach.front().fromLevel!=reach.back().toLevel &&
                    PathBridges::ProposeExit(ground,surface,reach,path,rules,nullptr))
                    for (const auto& h : reach) survey.deck.insert(h.station);
            }
            seats.push_back(pending.front());
            pending=pending.subspan(1);
        }
        std::span<const PathIntersection> remaining=seats;
        const auto line=path.Guide();
        while (!remaining.empty()) {
            const auto station=int(remaining.front().station);
            int first=station-1,last=station;
            while (first>0 && !contacts.contains(line[first]) && ground.Contains(line[first-1])) --first;
            while (last+1<int(line.size()) && !contacts.contains(line[last]) && ground.Contains(line[last+1])) ++last;
            std::size_t n=1;
            while (n<remaining.size() && int(remaining[n].station)<=last) ++n;
            const auto group=remaining.first(n);
            auto faces=SeparateContacts(ground,path,group,first,last,rules,surveyed,survey,order);
            remaining=remaining.subspan(n);
            if (!faces) {
                // There is no ordered placement on this interval.
                // An automatic end can stay on the level of its one
                // adjacent joint. Claim the complete continuous object,
                // including the fixed stop, before planning any bridge.
                if (path.LevelOnly() || !districts_.contains(path.Id())) continue;
                const bool left=!first && contacts.contains(line[last]);
                const bool right=last+1==int(line.size()) && contacts.contains(line[first]);
                if (left==right) continue;
                const auto anchor=surface(line[left ? last : first]);
                if (anchor.waterOwner) continue;
                const auto& tip=path.Ends()[right];
                if (!tip.IsStop()) continue; // An open exit can continue on a deck.
                std::set<Point> strip;
                const auto include=[&](Point p) { if (ground.Contains(p)) strip.insert(p); };
                path.VisitFootprint(rules,include,line.subspan(first,last-first+1));
                for (auto f : tip.fixed->frames) include(tip.Origin()+f.offset);
                const auto& edge=left ? group.back() : group.front();
                CurveFootprints cells{{{strip.begin(),strip.end()},
                    CrossingArm(surveyed,edge.contour,edge.edge,left ? edge.to : edge.from,ArcAnchor::Through)}};
                survey.required.clearance.insert(strip.begin(),strip.end());
                schedule.push_back({path.Id(),first,last,{group.begin(),group.end()},{},std::move(cells)});
                continue;
            }
            if (faces->empty()) continue;
            for (const auto& arc : *faces)
                survey.required.clearance.insert(arc.body.begin(),arc.body.end());
            schedule.push_back({path.Id(),first,last,{group.begin(),group.end()},std::move(*faces),{}});
        }
    }
    // The two native faces on a displaced intermediate layer can
    // reach beyond the moving wall itself. A provisional contact
    // must clear these too before it becomes a hard lock.
    if (!water.junctionOwner.empty() || !water.sharedEdges.empty()) for (const auto& shift : schedule)
        for (const auto& arc : DisplacedArcs(ground,surveyed,shift.cells,&wet,shift.faces))
            survey.required.clearance.insert(arc.body.begin(),arc.body.end());
    // Land junctions already seated in this survey keep their
    // actual pavement throughout the subsequent contact projection.
    survey.required.Add(survey.pavement);
    if (TransitionConflict(water,survey.required)) {
        relief=ProjectBankContacts(ground,water,regions,rules,survey.required,survey.anchors,sourceBanks);
        wet=DescribeWaterOwners(ground,water);
        locks=water.FixtureLocks(ground);
        locks.resize(ground.Extent()*ground.Extent());
        ground.ProtectFootprints(FixtureId::Ramp,locks);
        if (!directory.empty()) {
            const auto out=directory/"interval-contacts";
            std::filesystem::create_directories(out);
            SaveJunctions(out,ground,water.junctions);
        }
    }
    ProtectWaterEndpoints(ground,water,locks);
    for (auto p : contacts) if (ground.Contains(p)) locks[ground.Index(p)]=true;
    for (auto& shift : schedule) {
        const auto original=landscape.Boundaries();
        auto rims=original;
        // A projected vertex may reorder the open arms. Relate the
        // survey to the current arm by the original crossing edge.
        // Resolve against the exact original edge. A preceding cut may
        // have split a single surveyed owner into several current arcs.
        for (auto* group : {&shift.faces,&shift.cells}) for (auto& f : *group) if (f.anchor && f.anchor->root) {
            const auto before=*f.anchor;
            if (auto current=FindArm(rims,*before.root,before.side)) f.anchor->curve=current->curve;
            else {
                // The old contact disappeared. The incident interval,
                // if any, must be read from the edited curve.
                f.anchor.reset();
            }
        }
        const auto edit=plan.ramps.empty() ? AvoidObstacles(ground,rims,shift.cells,locks,&wet,shift.faces,MapEnds(rims))
            : AvoidObstacles(ground,std::span(rims),shift.cells,locks,&wet,shift.faces,MapEnds(rims));
        PublishCurveEdits(ground,regions,relief,water,original,rims,edit);
        if (shifts.is_open()) shifts<<shift.section<<'\t'<<shift.first<<'\t'<<shift.last<<'\t'
            <<shift.hits.size()<<'\t'<<edit.moved.size()<<'\t'<<edit.blocked.size()<<'\n';
    }
    // Automatic terminals keep their XY and direction. A perimeter
    // edit can move a whole cliff past them and remove the first hit.
    for (auto& path : sections_) if (districts_.contains(path.Id())) path.ReadTerminalLevels(ground);
    if (!directory.empty()) {
        snapshot("spaced-crossings");
        SaveLevelView(directory/"spaced-crossings.state",ground);
        if (!wet.empty()) SaveWaterSurface(directory/"spaced-crossings-water.tsv",ground,wet);
        SavePathIntersections(directory,Intersections(paths,ground,surface,landscape.Boundaries()),"spaced-crossings.tsv");
    }
}

// A fixed island approach or a channel between distinct banks needs
// the physical length of a span. Hold the fixed or more constrained
// face and move the free rim by exactly the missing rows.
static bool ClearBankIntervals(HeightField& ground,CurveRegionValues& wet,std::vector<RegionGuide>& regions,
    std::vector<Contour>& relief,WaterPlan& water,const FixedSpace& references,const std::filesystem::path& directory,
    std::vector<Contour>& rims,std::span<const PathIntersection> hits,std::span<const PathCurve> sections,
    const std::set<RimEdge>& held,const CliffRules* rules)
{
    const auto surface=[&](Point p){return ReadBoundaryCell(ground,wet,p);};
    CurveFootprints seams;
    struct Gap {
        RimEdge held,free;
        int level,missing,priority;
        std::size_t section;
    };
    std::vector<Gap> gaps;
    for (auto it=hits.begin(); it!=hits.end(); ++it) {
        const auto span=BankInterval({it,hits.end()});
        if (span.empty() || it->fromLevel<=it->toLevel) continue;
        const auto& end=span.back();
        const int length=int(end.station-it->station+1);
        auto a=rims[it->contour].Edges()[it->edge],b=rims[end.contour].Edges()[end.edge];
        if (held.contains(b)) std::swap(a,b);
        if (held.contains(b) || a.outward!=(b.outward^2)) continue;
        int required=BridgeSpan::MinimumHighLength;
        const auto path=std::ranges::find(sections,it->section,&PathCurve::Id);
        if (path==sections.end()) continue;
        if (rules && span.size()>2 && (held.contains(a) || NeedsElevatedSpan(*path,span))) {
            int width=0;
            for (const auto& crossing : span.subspan(1,span.size()-2))
                width+=ProfileFor(rims[crossing.contour]).ContactWidth();
            required=BridgeSpan::RequiredSpan(*rules,a,b,it->toLevel,
                path->Profile().family==BoundaryFamily::Highway,surface,width);
        }
        if (length>=required) continue;
        if (!held.contains(a)) {
            if ((!rules && it->contour==end.contour) || !path->AllowsSupport()) continue;
            if (!rules && (!it->toOwner || it->toOwner!=end.fromOwner)) continue;
            if (references.Distance(b.high)<references.Distance(a.high)) std::swap(a,b);
        }
        const int priority=held.contains(a) ? -1 : references.Distance(a.high);
        gaps.push_back({a,b,it->fromLevel,required-length,priority,it->section});
    }
    std::ranges::stable_sort(gaps,{},&Gap::priority);
    std::set<Point> displaced;
    std::ofstream log;
    for (const auto& [a,b,level,missing,priority,section] : gaps) {
        // An earlier fixed span can consume an entire intervening tip.
        // Such a tip cannot supply a second, provisional abutment.
        if (priority>=0) {
            if (displaced.contains(a.high) || displaced.contains(b.high)) continue;
            RetainFaces(seams,ground,rims,a);
        }
        const auto step=Direction[a.outward];
        const auto base=FindArm(rims,b,BoundaryProfile::LeftLayer);
        const auto seat=FindArm(rims,b,BoundaryProfile::RightLayer);
        if (!base || !seat) throw std::logic_error("gap lost its source curve");
        auto p=b.high;
        for (int i=0; i<missing; ++i,p=p+step)
            VisitCrossSection(p,step,3,[&](Point q) {
                ContactArea(seams,*base).push_back(q);
                displaced.insert(q);
            });
        // These are the low and high faces of the same wall, not
        // interior pavement. Both must remain adjacent to the new edge.
        ContactArea(seams,*seat).push_back(p);
        if (!directory.empty()) {
            if (!log.is_open()) {
                log.open(directory/"bank-displacements.tsv",rules ? std::ios::app : std::ios::out);
                if (!log.tellp()) log<<"section\tfixed-x\tfixed-y\tfrom-x\tfrom-y\tto-x\tto-y\n";
            }
            log<<section<<'\t'<<a.high.x<<'\t'<<a.high.y<<'\t'<<b.high.x<<'\t'<<b.high.y
                <<'\t'<<p.x<<'\t'<<p.y<<'\n';
        }
    }
    if (seams.empty()) return false;
    for (auto face : held) RetainFaces(seams,ground,rims,face);
    const auto original=rims;
    auto locks=water.FixtureLocks(ground);
    locks.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    ProtectWaterEndpoints(ground,water,locks);
    const auto edit=AvoidObstacles(ground,rims,std::span<const CurveFootprint>{},locks,&wet,seams);
    if (!edit.blocked.empty()) {
        const auto p=edit.blocked.front();
        throw std::runtime_error("curve clearance blocked at ("+std::to_string(p.x)+","+std::to_string(p.y)+") by opposite bank");
    }
    PublishCurveEdits(ground,regions,relief,water,original,rims,edit);
    return true;
}

void PathGraph::ClearBankApproaches(HeightField& ground,CurveRegionValues& wet,std::vector<RegionGuide>& regions,
    std::vector<Contour>& relief,WaterPlan& water,const FixedSpace& references,const std::filesystem::path& directory) const
{
    auto rims=relief;
    rims.insert(rims.end(),water.shores.begin(),water.shores.end());
    const auto surface=[&](Point p){return ReadBoundaryCell(ground,wet,p);};
    const auto hits=Intersections(sections_,ground,surface,rims);
    ClearBankIntervals(ground,wet,regions,relief,water,references,directory,rims,hits,sections_,bridgeHeads_,nullptr);
}

// The fixed mouths own their XY positions. Only unconstrained
// contacts may take the common side of a connected clearance object.
// Stops and branches own their flat frames and actual approaches.
// A grade or span registers its own native footprint instead.
void PathGraph::VisitNodeCells(std::span<const PathStamp> stamps,
    const std::function<void(std::size_t,Point,int,bool)>& add) const
{
    const auto flat=[](const PathFixture& shape){return !shape.IsSpan() && !shape.IsGrade();};
    for (const auto& stamp : stamps) if (flat(*stamp.shape))
        for (const auto& frame : stamp.shape->frames)
            add(stamp.node,stamp.origin+frame.offset,stamp.level+frame.elevation,true);
    for (const auto& part : Sections()) for (int i=0; i<2; ++i) {
        const auto& end=part.Ends()[i];
        if (!end.fixed || !flat(*end.fixed)) continue;
        VisitCrossSection(end.socket.cell,GridStep(end.socket.facing),part.Profile().lanes,
            [&](Point p){ add(part.nodes_[i],p,part.EndLevel(i),false); });
    }
}

static void RegisterPathNodes(MapDomain& map,std::span<const PathStamp> stamps,
    std::map<std::size_t,FixedSpace> nodes)
{
    for (const auto& stamp : stamps) if (auto it=nodes.find(stamp.node); it!=nodes.end()) {
        auto& space=it->second;
        space.ReserveMouths(*stamp.shape,stamp.origin);
        space.faces.AddSections(stamp.origin,stamp.shape->frames,[&](const auto& f){ return stamp.level+f.elevation; });
    }
    auto updated=map.fixtures;
    updated.Erase(FixtureId::PathNode);
    for (auto& [id,node] : nodes) updated.Set({FixtureId::PathNode,id},std::move(node));
    map.fixtures=std::move(updated);
}

void PathGraph::DeclareNodes(MapDomain& map) const
{
    std::map<std::size_t,FixedSpace> nodes;
    const auto stamps=FixedNodes();
    std::map<std::size_t,std::vector<Point>> mouths;
    VisitNodeCells(stamps,[&](std::size_t id,Point p,int,bool body) {
        if (!map.Contains(p)) return;
        auto& node=nodes[id];
        if (body) node.Occupy(p);
        else if (!node.body.contains(p)) mouths[id].push_back(p);
    });
    for (const auto& stamp : stamps) if (auto it=mouths.find(stamp.node); it!=mouths.end())
        nodes.at(stamp.node).landings.Add(stamp.level,std::move(it->second));
    RegisterPathNodes(map,stamps,std::move(nodes));
}

// The wall's open side meets the first exposed section of the
// adjoining deck. A separate lower structure keeps its own contact.
static void ClearWallApproaches(TerrainPlan& terrain)
{
    auto& [map,regions,relief,water,wet,relayBanks,source]=terrain;
    if (water.regions.empty()) return;
    const auto& all=map.fixtures.All();
    RimSet approaches;
    for (const auto& [key,space] : map.fixtures.Items()) for (const auto& wall : space.walls) {
        if (wall.through.empty() || wall.Wet()) continue;
        std::vector<Point> frame(wall.outline.begin(),wall.outline.end());
        for (const auto& edge : wall.through) {
            const auto p=edge.Low()+Direction[edge.outward];
            if (space.overhead.Meets(p,wall.datum+ProfileFor(wall.family).heightStep) && !all.body.contains(p))
                frame.push_back(p);
        }
        AppendRims(approaches,SplitEnvelope(map,OutlineCellRegion(frame,true),wall.source).left);
    }
    if (approaches.empty()) return;
    std::vector<std::pair<std::size_t,RimSet>> changed;
    for (std::size_t k=0; k<water.regions.size(); ++k) {
        const auto& initial=water.regions[k].rims;
        const auto cut=CombineRegionRims(initial,approaches,RimOperation::Intersect);
        if (cut.empty()) continue;
        for (auto span : MapInterior(map,cut)) for (int x=span.first; x<span.past; ++x) {
            const auto p=Point{x,span.y};
            if (water.anchors.contains(p) || water.junctionOwner.contains(p))
                throw std::runtime_error("curve clearance blocked at ("+std::to_string(p.x)+","+
                    std::to_string(p.y)+") by a protected interface");
        }
        changed.emplace_back(k,CombineRegionRims(initial,approaches,RimOperation::Subtract,false));
    }
    if (changed.empty()) return;
    for (auto& [id,rims] : changed) water.regions[id].rims=std::move(rims);
    RejoinRegionEdits(map,regions,water,{},{},{});
    RebuildWaterGuides(map,water);
    wet=DescribeWaterOwners(map,water);
}

void PathGraph::ClearJunctions(TerrainPlan& landscape,const RampPlan& plan,const PathBridges& elevated,
    const CliffRules& rules,const std::filesystem::path& directory)
{
    auto& [ground,regions,relief,water,wet,relayBanks,sourceBanks]=landscape;
    std::set<std::size_t> flexible;
    const auto stamps=FixedNodes();
    ClearWallApproaches(landscape);
    // The cut graph now owns these sites, including grade-separated
    // crossings that never became a path node.
    ground.fixtures.Erase(FixtureId::Crossing);
    ground.fixtures.Erase(FixtureId::PathNode);
    const auto& existing=ground.fixtures.All();
    for (const auto& stamp : stamps) if (stamp.shape->ports.size()>=3) flexible.insert(stamp.node);
    for (const auto& part : Sections()) if (!districts_.contains(part.source_) || part.LevelOnly() || part.Intervals().Size())
        for (auto node : part.nodes_) flexible.erase(node);
    auto rims=landscape.Boundaries();
    const auto surface=[&](Point p){ return ReadBoundaryCell(ground,wet,p); };
    // A generated dry end takes its level from its ground contact.
    // Its XY, any explicit demand and a committed exit deck stay fixed.
    std::map<std::size_t,Point> terminals;
    for (const auto& path : originals_) if (districts_.contains(path.source_) && !path.LevelOnly() && !path.Intervals().Size()) {
        for (int i : {0,1}) {
            const auto& tip=path.Ends()[i];
            if ((tip.fixed && !tip.IsStop()) || path.PrefersHighExit(i)) continue;
            const auto p=tip.GroundContact();
            if (surface(p).waterOwner) continue;
            terminals.emplace(path.nodes_[i],p);
            flexible.insert(path.nodes_[i]);
        }
    }
    const auto hits=Intersections(sections_,ground,surface,rims);
    CurveFootprints seams;
    auto locks=water.FixtureLocks(ground);
    locks.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    // An overhead deck fixes the floor, not the position of the bank
    // below it. Retain the medium where a real lower road crosses.
    std::set<Point> floors;
    for (const auto& [p,z] : existing.overhead.Cells()) if (ground.Contains(p) && ground.Level(p)<z) {
        floors.insert(p);
        if (existing.MountAt(p))
            locks[ground.Index(p)]=true;
    }
    const auto retain=[&](Point p) {
        if (floors.contains(p)) locks[ground.Index(p)]=true;
    };
    auto cells=FlatPassages(ground,sections_,hits,rims,rules,flexible,elevated,seams,retain);
    std::set<Point> coupled;
    for (const auto& area : cells) if (!area.anchor) coupled.insert(area.body.begin(),area.body.end());
    for (const auto& [node,p] : terminals) if (!coupled.contains(p)) flexible.erase(node);
    const auto flat=cells.size();
    for (const auto& [p,z] : existing.landings.Cells())
        if (ground.Contains(p) && ground.Level(p)==z) locks[ground.Index(p)]=true;
    std::map<std::size_t,std::size_t> nodes;
    std::map<std::size_t,FixedSpace> placed;
    const auto add=[&](std::size_t node,Point p,int z,bool body) {
        if (!ground.Contains(p)) return;
        if (body) placed[node].Occupy(p);
        const auto [record,fresh]=nodes.try_emplace(node,cells.size());
        if (fresh) cells.emplace_back();
        auto& object=cells[record->second];
        object.body.push_back(p);
        if (!object.anchor && (!flexible.contains(node) || existing.faces.contains(p) || existing.landings.contains(p)))
            object.anchor=LandingSide(rims,z);
    };
    for (const auto& [node,p] : terminals) if (flexible.contains(node)) add(node,p,ground.Level(p),false);
    VisitNodeCells(stamps,add);
    // A seated wall moves its own flat row at insertion. When its
    // original arm still has to move, declare the entire row now:
    // the unbound editor can still split a rim or retire a pocket.
    std::map<Point,std::size_t> owners;
    std::set<Point> needsRoom;
    for (std::size_t i=0; i<rims.size(); ++i) for (auto edge : rims[i].Edges()) {
        if (!bridgeHeads_.contains(edge)) continue;
        const auto wall=BridgeSpan::HeadWall(edge);
        const bool seated=std::ranges::all_of(wall,[&](RimEdge e) {
            return std::ranges::find(rims[i].Edges(),e)!=rims[i].Edges().end();
        });
        BridgeSpan::VisitHeadLanding(edge,[&](Point p) {
            owners.emplace(p,i);
            if (!seated) needsRoom.insert(p);
        });
    }
    for (std::size_t i=0; i<rims.size(); ++i) for (auto edge : rims[i].Edges())
        for (auto p : {edge.high,edge.Low()})
            if (auto it=owners.find(p); it!=owners.end() && it->second!=i) needsRoom.insert(p);
    for (const auto& [p,z] : existing.landings.Cells()) if (ground.Contains(p)) {
        const auto owner=owners.find(p);
        if (owner!=owners.end() && !needsRoom.contains(p) && surface(p)==BoundarySurfaceCell{z,0}) continue;
        const auto arm=owner!=owners.end()
            ? std::optional(ArcAnchor{owner->second,BoundaryProfile::RightLayer}) : LandingSide(rims,z);
        if (arm) ContactArea(cells,*arm).push_back(p);
    }
    if (cells.empty() && seams.empty()) return;
    ProtectWaterEndpoints(ground,water,locks);
    ground.ProtectFootprints(FixtureId::Ramp,locks);
    if (!directory.empty()) {
        SaveContours(directory/"before-junctions.txt",rims);
        SaveLevelView(directory/"before-junctions.state",ground);
        SavePathIntersections(directory,hits,"before-junctions-intersections.tsv");
        if (flat) SavePathIntersections(directory,hits,"before-flat-intersections.tsv");
    }
    const auto original=rims;
    for (auto head : bridgeHeads_) {
        const auto high=FindArm(rims,head,BoundaryProfile::RightLayer);
        if (!high) throw std::logic_error("declared bridge head has no source arm");
        auto low=*high;
        low.side=BoundaryProfile::LeftLayer;
        for (auto face : BridgeSpan::HeadWall(head)) {
            ContactArea(seams,*high).push_back(face.high);
            ContactArea(seams,low).push_back(face.Low());
        }
    }
    CurveFootprints displacements;
    for (const auto& area : cells) {
        if (!area.anchor) { displacements.push_back(area); continue; }
        const auto& rim=rims[area.anchor->curve];
        const auto incident=ProfileFor(rim).SurfaceForSide(rim,area.anchor->side);
        // A seated contact protects the actual face. Only the part
        // projecting beyond its original rim needs the full clearance.
        CurveFootprint seated{{},area.anchor},moving{{},area.anchor};
        for (auto p : area.body)
            (surface(p)==incident ? seated : moving).body.push_back(p);
        if (!seated.body.empty()) seams.push_back(std::move(seated));
        if (!moving.body.empty()) displacements.push_back(std::move(moving));
    }
    FootprintAvoidance edit;
    if (!displacements.empty() || !seams.empty())
        edit=plan.ramps.empty() ? AvoidObstacles(ground,rims,displacements,locks,&wet,seams,MapEnds(rims))
            : AvoidObstacles(ground,std::span(rims),displacements,locks,&wet,seams,MapEnds(rims));
    if (!directory.empty()) {
        SaveContours(directory/"after-junctions.txt",rims);
        SaveLevelView(directory/"after-junctions.state",ground);
        if (!wet.empty()) SaveWaterSurface(directory/"after-junctions-water.tsv",ground,wet);
        std::ofstream log(directory/"junction-displacements.tsv");
        log<<"contour\tx\ty\tdepth\n";
        for (auto m : edit.moved) log<<m.contour<<'\t'<<m.at.x<<'\t'<<m.at.y<<'\t'<<m.depth<<'\n';
        if (flat) {
            SaveContours(directory/"flat-passages.txt",rims);
            std::ofstream changes(directory/"flat-passage-rims.tsv");
            changes<<"event\tcontour\tsource\n";
            for (std::size_t i=0; i<edit.splitFrom.size(); ++i)
                changes<<"split\t"<<relief.size()+i<<'\t'<<edit.splitFrom[i]<<'\n';
            for (const auto& [a,b] : edit.joined) changes<<"join\t"<<a<<'\t'<<b<<'\n';
            for (const auto id : edit.retired) changes<<"retire\t"<<id<<"\t\n";
            SaveLevelView(directory/"flat-passages.state",ground);
            std::ofstream out(directory/"flat-passages.tsv");
            out<<"x\ty\tlevel\n";
            for (const auto& area : std::span(cells).first(flat)) for (auto p : area.body)
                out<<p.x<<'\t'<<p.y<<'\t'<<ground.Level(p)<<'\n';
        }
    }
    if (!edit.blocked.empty()) {
        const auto p=edit.blocked.front();
        throw std::runtime_error("curve clearance blocked at ("+std::to_string(p.x)+","+std::to_string(p.y)+") by junction or flat passage");
    }
    for (const auto& [p,z] : existing.overhead.Cells()) if (floors.contains(p) && ground.Level(p)>=z)
        throw std::runtime_error("floor moved under fixed deck at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
    std::ofstream reservations;
    if (!directory.empty() && !nodes.empty()) {
        reservations.open(directory/"junction-reservations.tsv");
        reservations<<"node\trole\tx\ty\tlevel\trequested\n";
    }
    std::map<std::size_t,int> levels;
    std::map<std::size_t,std::vector<Point>> mouths;
    for (const auto& [node,id] : nodes) for (auto p : cells[id].body) {
        const int z=ground.Level(p);
        const auto [it,first]=levels.emplace(node,z);
        if (it->second!=z || surface(p).waterOwner || existing.overhead.Meets(p,z) || !existing.Matches(p,z))
            throw std::runtime_error("junction lacks a common dry plane at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
        auto& space=placed[node];
        const bool body=space.body.contains(p);
        if (!body) mouths[node].push_back(p);
        if (reservations.is_open()) {
            const auto& anchor=cells[id].anchor;
            const auto requested=anchor ? ProfileFor(original[anchor->curve]).SurfaceForSide(
                original[anchor->curve],anchor->side).level : -1;
            reservations<<node<<'\t'<<(body ? "body" : "landing")<<'\t'
                <<p.x<<'\t'<<p.y<<'\t'<<z<<'\t'<<requested<<'\n';
        }
    }
    for (auto& [node,strip] : mouths) placed.at(node).landings.Add(levels.at(node),std::move(strip));
    // Confirmation compares the section with the original directed
    // route. Both references share the level chosen for the same node.
    const auto update=[&](PathCurve& part) {
        if (flexible.contains(part.nodes_[0])) part.level_=levels.at(part.nodes_[0]);
        if (flexible.contains(part.nodes_[1])) part.finishLevel_=levels.at(part.nodes_[1]);
    };
    for (auto& part : sections_) update(part);
    for (auto& path : originals_) update(path);
    RegisterPathNodes(ground,stamps,std::move(placed));
    PublishCurveEdits(ground,regions,relief,water,original,rims,edit);
    if (wet.empty()) return;
    auto bankRims=landscape.Boundaries();
    const auto next=Intersections(sections_,ground,surface,bankRims);
    auto returns=GradeBankFaces(ground,wet,sections_,next,bankRims,rules,ground.fixtures.All(),elevated);
    if (returns.empty()) return;
    for (auto edge : bridgeHeads_) for (auto wall : BridgeSpan::HeadWall(edge))
        RetainFaces(returns,ground,bankRims,wall);
    auto held=water.FixtureLocks(ground);
    held.resize(ground.Extent()*ground.Extent());
    ground.ProtectFootprints(FixtureId::Ramp,held);
    for (auto [p,z] : ground.fixtures.All().landings.Cells()) if (ground.Contains(p) && ground.Level(p)==z) held[ground.Index(p)]=true;
    ProtectWaterEndpoints(ground,water,held);
    const auto prior=bankRims;
    const auto clearance=AvoidObstacles(ground,bankRims,{},held,&wet,returns,MapEnds(bankRims));
    if (!clearance.blocked.empty()) {
        const auto p=clearance.blocked.front();
        throw std::runtime_error("grade landing obstructs bank at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
    }
    PublishCurveEdits(ground,regions,relief,water,prior,bankRims,clearance);
}

namespace
{
struct FixedSpaceLog {
    std::ofstream reservations;
    explicit FixedSpaceLog(const std::filesystem::path& directory,const char* file) {
        if (directory.empty()) return;
        reservations.open(directory/file);
        reservations<<"section\tkind\trole\tx\ty\tlevel\n";
    }
    void Write(const FixedSpace& space,const char* kind,std::optional<std::size_t> id={}) {
        if (!reservations.is_open()) return;
        const auto report=[&](Point p,const char* role,int level) {
            if (id) reservations<<*id;
            reservations<<'\t'<<kind<<'\t'<<role<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<level<<'\n';
        };
        for (auto p : space.body) report(p,"body",-1);
        for (auto p : space.clearance) report(p,"clearance",-1);
        for (auto [p,z] : space.landings.Cells()) report(p,"landing",z);
        for (auto [p,z] : space.overhead.Cells()) report(p,"deck",z);
        for (auto [p,z] : space.faces.Cells()) report(p,"face",z);
        for (auto p : space.sockets) report(p,"socket",-1);
    }
};
}

// The intact graph already owns the bridge intervals and the actual
// changes of grade. A neighbouring shore cannot turn a path into a
// bridge a second time or change a lane's plane.
static FixtureLayout::Curves GroundStrips(std::span<const PathCurve> paths,const MapDomain& domain,
    const PathBridges& elevated,std::span<const PathPassage> pending,const CliffRules& rules,
    const auto& stationLevel)
{
    std::vector<PathBridge> crossings;
    for (const auto& item : pending) if (const auto* bridge=std::get_if<PathBridge>(&item.piece))
        if (!bridge->span.elevated) crossings.push_back(*bridge);
    const auto& fixed=domain.fixtures.All();
    FixtureLayout::Curves lines;
    for (const auto& path : paths) {
        const auto line=path.Guide();
        auto strips=std::make_shared<FixturePlanes>();
        for (const auto& reach : GroundReaches(path,{},elevated,{},crossings)) {
            for (auto first=reach.begin; first<reach.end;) {
                const auto level=stationLevel(path,first);
                auto past=first+1;
                while (past<reach.end && stationLevel(path,past)==level) ++past;
                std::vector<Point> area;
                path.VisitFootprint(rules,[&](Point p) {
                    if (domain.Contains(p) && !fixed.InUse(p)) area.push_back(p);
                },first==0 && past==line.size() ? std::span<const Point>{} : line.subspan(first,past-first));
                strips->Add(level,std::move(area));
                first=past;
            }
        }
        auto& record=lines[{CurveId::Path,path.Id()}];
        record.stations=int(line.size());
        record.closed=path.Closed();
        record.strip=std::move(strips);
    }
    return lines;
}

PathBridges PathGraph::PlanElevated(TerrainPlan& landscape,BridgeIslands& islands,const CliffRules& rules,const std::filesystem::path& directory,std::uint32_t)
{
    auto& [ground,regions,relief,water,wet,relayBanks,sourceBanks]=landscape;
    PathBridges result;
    auto rims=landscape.Boundaries();
    const auto surface=[&](Point p) { return ReadBoundaryCell(ground,wet,p); };
    for (auto& part : sections_) if (part.Intervals().Size()) {
        part.level_=part.Intervals().At(0).level;
        part.finishLevel_=part.Intervals().At(part.Intervals().Size()-1).level;
    }
    auto unbound=bridgeHeads_;
    unbound.insert(relayBanks.begin(),relayBanks.end());
    auto crossings=Intersections(sections_,ground,surface,rims);
    if (!directory.empty()) SavePathIntersections(directory,crossings,"before-elevated-intersections.tsv");
    FixedSpaceLog log(directory,"elevated-space.tsv");
    const auto face=[&](const PathIntersection& h) { return rims[h.contour].Edges().at(h.edge); };
    std::map<std::pair<std::size_t,std::size_t>,const PathIntersection*> contact;
    for (const auto& h : crossings) contact.emplace(std::pair{h.section,h.station},&h);
    std::vector<PathBridge> spans;
    for (const auto& path : sections_) if (path.AllowsSupport()) {
        const auto& profile=path.Intervals();
        const auto g=path.Guide();
        for (auto [first,run] : profile.Starts()) if (run.form==PathRun::HighBridge) {
            const auto span=BridgeSpan::FromPath(path,first,ground);
            PathBridge bridge{span,span.Passage(),{},0};
            const auto end=profile.Range(first).last;
            for (int sign : {1,-1}) {
                const int at=sign==1 ? first : end;
                if (at-sign<0 || at-sign>=int(g.size()) || !ground.Contains(g[at-sign]) || !ground.Contains(g[at])) continue;
                const auto it=contact.find({path.Id(),at+(sign>0)});
                if (it==contact.end() || face(*it->second).high!=g[at] || face(*it->second).Low()!=g[at+sign])
                    throw std::runtime_error("missing planned head at ("+std::to_string(g[at].x)+","+std::to_string(g[at].y)+")");
                bridge.banks.push_back(*it->second);
            }
            if (bridge.banks.size()!=std::size_t(span.exitSide<0 ? 2 : 1))
                throw std::runtime_error("incomplete planned head pair");
            spans.push_back(std::move(bridge));
        }
    }
    // Keep planning against the island and support declarations
    // until every physical span is known. Replace them in one write.
    auto seated=ground.fixtures;
    seated.Erase(FixtureId::IslandHead);
    seated.Erase(FixtureId::ReturnGrade);
    for (auto& bridge : spans) {
        auto& part=Part(bridge.banks.front().section);
        const auto& span=bridge.span;
        const auto overlap=std::ranges::find_if(result.spans,[&](const auto& old){return span.Overlap(old.span).has_value();});
        if (overlap!=result.spans.end()) {
            const auto p=*span.Overlap(overlap->span);
            throw std::runtime_error("overlapping elevated spans at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
        }
        bridge.fixture=FixtureId{FixtureId::Bridge,result.spans.size()};
        auto space=span.Declaration(rules,ground,surface);
        for (const auto& h : bridge.banks) {
            const auto bank=face(h);
            if (unbound.erase(bank) && bank.high!=span.first && bank.high!=span.last)
                throw std::runtime_error("fixed elevated abutment moved at ("+
                    std::to_string(bank.high.x)+","+std::to_string(bank.high.y)+")");
            for (auto& [at,island] : islands)
                if (ground.fixtures.Items().at(island.Heads()).body.contains(bank.high))
                    island.spans.insert(*bridge.fixture);
            bridgeHeads_.insert(bank);
        }
        seated.Set(*bridge.fixture,space);
        log.Write(space,"elevated",part.Id());
        if (span.exitSide>=0) {
            const auto edge=span.exitSide ? span.last : span.first;
            if (part.Ends()[0].terminal==edge) part.level_=span.level;
            else part.finishLevel_=span.level;
        }
        result.spans.push_back(std::move(bridge));
    }
    if (!unbound.empty()) throw std::runtime_error("lost required relay bank at ("+
        std::to_string(unbound.begin()->high.x)+","+std::to_string(unbound.begin()->high.y)+")");
    ground.fixtures=std::move(seated);
    water.DeclareContacts(ground,rules);
    if (!directory.empty()) result.Save(directory/"elevated-before-links.tsv");
    return result;
}

std::vector<PathPassage> PathGraph::ProposePassages(std::span<const PathIntersection> hits,
    const MapDomain& domain,const PathSurface& surface,std::span<const Contour> rims,
    const CliffRules& rules,const std::vector<bool>& locked,const PathBridges& elevated) const
{
    // Match by directed contact geometry, not by mutable section numbers.
    // A shared reach can be traversed in the opposite direction.
    using Edge=std::pair<Point,Point>;
    const auto key=[](const PathIntersection& h) -> Edge { return std::minmax(h.from,h.to); };
    std::map<Edge,const PathBridge*> pending;
    for (const auto& bridge : elevated.spans) for (const auto& h : bridge.banks)
        if (!pending.emplace(key(h),&bridge).second) throw std::runtime_error("duplicate fixed bridge bank");
    std::vector<GradeGroup> groups;
    std::vector<PathPassage> result;
    while (!hits.empty()) {
        const auto& part=Part(hits.front().section);
        const auto line=part.Guide();
        std::size_t bound=result.size(),first=0;
        const auto project=[&](std::size_t past) {
            if (bound!=result.size()) groups.push_back({part,bound,result.size()-bound,first,past});
        };
        while (!hits.empty() && hits.front().section==part.Id()) {
            const auto& hit=hits.front();
            auto interval=BankInterval(hits);
            const bool grade=!part.LevelOnly() && Grade(hit,interval,rims[hit.contour]);
            // Seen from an open end, both contacts of a narrow shore
            // can come before the fixed abutment. Match the physical
            // deck before treating that pair as a low crossing.
            const bool entersOnDeck=first==0 && bound==result.size() && part.PrefersHighExit(0)
                && part.EndLevel(0)>hit.fromLevel;
            const auto reach=interval.empty() || entersOnDeck ? ExitReach(hits,part) : interval;
            const auto saved=pending.find(key(hit.fromLevel==hit.toLevel ? reach.back() : hit));
            PathPassage item{hit,PlannedRamp{}};
            std::optional<PathBridge> link;
            if (saved!=pending.end()) {
                link=*saved->second;
                const auto& span=link->span;
                const bool open=span.exitSide>=0;
                interval=reach;
                const auto& last=interval.back();
                if (open) link->banks={hit.fromLevel==hit.toLevel ? last : hit};
                else {
                    const auto other=pending.find(key(last));
                    if (other==pending.end() || other->second!=saved->second || saved==other
                        || last.station-hit.station+1!=std::size_t(span.Length()))
                        throw std::runtime_error("junction changed a fixed elevated span at ("+std::to_string(hit.from.x)+","+std::to_string(hit.from.y)+") section "+std::to_string(part.Id()));
                    link->banks={hit,last};
                }
                for (auto& h : link->banks) pending.erase(key(h));
            } else if (hit.fromLevel==hit.toLevel) {
                if (interval.empty()) {
                    link=PathBridges::ProposeExit(domain,surface,hits.first(1),part,rules,&item.conflict);
                    if (link) interval=hits.first(1);
                } else link=PathBridges::Propose(domain,surface,interval,part,rules,false,&item.conflict);
            }
            if (link) {
                item.piece=std::move(*link);
            } else if (grade) {
                result.push_back(std::move(item));
                hits=hits.subspan(1);
                continue;
            } else {
                if (interval.empty()) throw std::runtime_error("route has no opposite bank at ("+
                    std::to_string(hit.from.x)+","+std::to_string(hit.from.y)+") section "+std::to_string(part.Id())+
                    " station "+std::to_string(hit.station)+(item.conflict.empty() ? "" : " "+item.conflict));
                const auto p=std::min(hit.from,interval.back().to);
                throw std::runtime_error("obstructed bridge footprint at ("+std::to_string(p.x)+","
                    +std::to_string(p.y)+") "+item.conflict);
            }
            auto& bridge=std::get<PathBridge>(item.piece);
            const auto& image=bridge.passage;
            const auto origin=bridge.span.first;
            const auto station=[&](const PathMouth& mouth) {
                return std::size_t(std::ranges::find(line,origin+mouth.seam.cell)-line.begin());
            };
            const auto [a,b]=std::minmax({station(image.ports.front()),station(image.ports.back())});
            project(a);
            first=b+1;
            // Lanes can straddle a bend in the shore. The centre may
            // leave and re-enter the same water while an outer lane
            // never reaches land. Consume every pair already covered
            // by the one physical deck, preserving the original faces.
            if (!bridge.span.elevated && bridge.span.exitSide<0) {
                const auto& deck=bridge.span;
                const auto axis=deck.At(1)-deck.first;
                const auto onDeck=[&](Point p) {
                    const auto delta=p-deck.first;
                    const auto row=delta.x*axis.x+delta.y*axis.y;
                    return row>=0 && row<=deck.Length() && std::abs(delta.x*axis.y-delta.y*axis.x)<=1;
                };
                while (interval.size()+1<hits.size()) {
                    const auto next=hits.subspan(interval.size(),2);
                    if (next.front().section!=hit.section || next.back().section!=hit.section
                        || next.front().toOwner!=hit.toOwner || BankInterval(next).empty()
                        || next.front().fromLevel!=deck.level || next.front().toLevel!=deck.level
                        || !onDeck(next.front().from) || !onDeck(next.back().to)) break;
                    interval=hits.first(interval.size()+2);
                }
            }
            if (!interval.empty() && bridge.span.exitSide<0) bridge.banks={hit,interval.back()};
            hits=hits.subspan(interval.size());
            result.push_back(std::move(item));
            bound=result.size();
        }
        project(line.size());
    }
    if (!pending.empty()) {
        const auto p=pending.begin()->first.first;
        throw std::runtime_error("lost fixed elevated span after junction at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
    }
    ProjectGrades(result,groups,rims,rules,domain,locked,domain.fixtures.All(),surface);
    // A low deck may cover the bank faces while the adjoining flat
    // pavement may not. Fit each end in the space left by real fixtures.
    std::vector<FixedSpace> occupants;
    for (const auto& item : result) {
        if (auto* ramp=std::get_if<PlannedRamp>(&item.piece)) occupants.push_back(ramp->Space());
        else occupants.push_back(std::get<PathBridge>(item.piece).span.Space(rules,domain,surface));
    }
    for (std::size_t i=0; i<result.size(); ++i) {
        auto* link=std::get_if<PathBridge>(&result[i].piece);
        if (!link || link->span.elevated) continue;
        link->FitApproaches(Part(result[i].hit.section),rules,domain,surface,rims,locked,[&](const FixedSpace& added) {
            const auto clear=[&](const FixedSpace& fixed) {
                if (!fixed.Fits(added) || !fixed.AllowsApproaches(added)) return false;
                if (std::ranges::any_of(fixed.overhead.Cells(),[&](auto cell){return added.body.contains(cell.first);})) return false;
                const auto visible=[&](Point p,int z) {
                    return !MapGenConnections::TerrainViewBlocked({p.x,p.y},z,[&](auto xy) {
                        return fixed.Top({xy.first,xy.second});
                    });
                };
                for (auto p : added.body) if (!visible(p,link->span.level)) return false;
                for (auto [p,z] : added.landings.Cells()) if (!visible(p,z)) return false;
                return true;
            };
            if (!clear(domain.fixtures.All())) return false;
            for (std::size_t j=0; j<occupants.size(); ++j)
                if (i!=j && !clear(occupants[j])) return false;
            return true;
        });
        occupants[i]=link->span.Space(rules,domain,surface);
    }
    return result;
}

std::vector<PathPassage> PathGraph::PlanAccess(TerrainPlan& landscape,const RampPlan& plan,PathBridges& spans,
    const PathBridges& elevated,const CliffRules& rules,const std::filesystem::path& directory)
{
    auto& [ground,regions,relief,water,wet,relayBanks,sourceBanks]=landscape;
    if (access_.empty() && relief.empty() && water.shores.empty()
        && std::ranges::none_of(sections_,[](const PathCurve& p){return p.PrefersHighExit(0) || p.PrefersHighExit(1);})) return {};
    auto rims=landscape.Boundaries();
    const auto surface=[&](Point p) { return ReadBoundaryCell(ground,wet,p); };
    const auto required=Intersections(sections_,ground,surface,rims);
    if (!directory.empty()) SavePathIntersections(directory,required,"required-intersections.tsv");
    FixedSpaceLog log(directory,"fixed-before-links.tsv");
    water.DeclareContacts(ground,rules);
    plan.DeclareRamps(ground);
    for (const auto& joint : water.junctions) log.Write(joint.Space(),"junction");
    for (const auto& ramp : plan.ramps) log.Write(ramp.Space(),"ramp");
    std::size_t nextRamp=plan.ramps.size(),nextBridge=elevated.spans.size();
    grades_.clear();
    // Only physical mounts and explicit anchors can exclude a fixture.
    // River survey points remain part of the movable water guide.
    auto requests=ProposePassages(required,ground,surface,rims,rules,water.FixtureLocks(ground),elevated);
    for (auto& item : requests) {
        auto& part=Part(item.hit.section);
        if (auto* bridge=std::get_if<PathBridge>(&item.piece)) {
            const auto& span=bridge->span;
            const auto space=span.Declaration(rules,ground,surface);
            if (auto p=TransitionConflict(water,space))
                throw std::runtime_error("bridge conflicts with existing transition at ("+
                    std::to_string(p->x)+","+std::to_string(p->y)+") section "+std::to_string(part.Id()));
            if (!bridge->fixture) {
                bridge->fixture=FixtureId{FixtureId::Bridge,nextBridge++};
                ground.fixtures.Set(*bridge->fixture,space);
            }
            log.Write(space,span.elevated ? "elevated" : "ground",part.Id());
        } else {
            const auto& ramp=std::get<PlannedRamp>(item.piece);
            auto space=ramp.Space();
            log.Write(space,"ramp",part.Id());
            ground.fixtures.Set({FixtureId::Ramp,nextRamp++},std::move(space));
            const auto guide=part.Guide();
            const auto center=ramp.origin+ramp.shape->passage->Anchor();
            const auto at=std::ranges::find(guide,center);
            if (at==guide.end()) throw std::runtime_error("missing projected grade anchor");
            grades_[{part.source_,part.first_+(at-guide.begin())}]=item.hit.toLevel;
        }
    }
    std::vector<RampPlacement> ramps(plan.ramps.begin(),plan.ramps.end());
    auto network=RequiredTravel(ground,requests,ramps);
    if (!directory.empty() && !ramps.empty()) SaveRamps(directory/"required-ramps.txt",ramps);
    if (!access_.empty()) {
        const LocalWalkGraph terrain(ground,wet,ramps);
        SurveyAccess(ground,terrain,surface,rims,std::move(network),spans,rules,directory);
        for (const auto& bridge : spans.spans)
            log.Write(ground.fixtures.Items().at(*bridge.fixture),"service");
    }
    return requests;
}

void PathGraph::FinishContacts(TerrainPlan& landscape,RampPlan& plan,PathBridges& spans,
    const PathBridges& elevated,std::span<PathPassage> pending,const CliffRules& rules,
    const std::filesystem::path& directory)
{
    auto& [ground,regions,relief,water,wet,relayBanks,sourceBanks]=landscape;
    if (!water.openContacts) return;
    auto required=ground.fixtures.All();
    auto before=landscape.Boundaries();
    // A declared apron remains part of the same physical fixture
    // whichever incident guide happens to cross it now.
    for (auto p : ground.fixtures.All().apron) required.clearance.insert(p);
    // The geometry and the socket owners must change together. A
    // projected passage keeps its order on its incident guide until
    // the actual seam replaces the original crossing.
    std::vector<RimEdge> retained;
    {
        const auto& guides=before;
        auto lines=GroundStrips(Sections(),ground,elevated,pending,rules,
            [&](const PathCurve& path,std::size_t station) {return StationLevel(path,station);});
        for (std::size_t i=0; i<guides.size(); ++i)
            lines[{CurveId::Boundary,i}]={int(guides[i].Edges().size()),guides[i].closed};
        const auto insert=[&](FixtureId owner,std::size_t port,CurveConnection c,
            std::size_t station,std::span<const RimEdge> seam) {
            const auto& edges=guides[c.contour].Edges();
            const auto source=edges.at(station);
            auto& links=lines.at({CurveId::Boundary,c.contour}).links;
            retained.push_back(source);
            c.cut={int(station),int(station)};
            links.push_back({owner,port,c,false,CurveBinding::Projection{source,{seam.begin(),seam.end()}}});
        };
        const auto bridgeCuts=[&](const PathBridge& bridge,std::span<const FixedBoundaryPiece> heads) {
            for (std::size_t i=0; i<bridge.banks.size(); ++i) {
                const auto& h=bridge.banks[i];
                if (bridge.span.elevated) {
                    const auto& cut=heads[i].arc;
                    insert(bridge.fixture.value(),2*i,cut.connection,h.edge,cut.replacement);
                } else retained.push_back(guides[h.contour].Edges().at(h.edge));
            }
        };
        std::size_t owner=0;
        for (const auto& ramp : plan.ramps) {
            auto c=RampConnection(ramp);
            const auto& e=guides[c.contour].Edges();
            std::vector<RimEdge> wall;
            for (int i=c.cut.first; i<=c.cut.last; ++i) wall.push_back(e[i%e.size()]);
            insert({FixtureId::Ramp,owner++},0,c,c.cut.first,wall);
        }
        for (const auto& item : pending) {
            if (const auto* ramp=std::get_if<PlannedRamp>(&item.piece))
                insert({FixtureId::Ramp,owner++},0,RampConnection(*ramp),item.hit.edge,ramp->replacement);
            else bridgeCuts(std::get<PathBridge>(item.piece),item.heads);
        }
        for (const auto& bridge : spans.spans) bridgeCuts(bridge,std::span(spans.heads).subspan(bridge.firstHead.value_or(0)));
        ground.fixtures.Connect(std::move(lines));
    }
    DeclareRoadApproaches(required,ground,water,ground.fixtures.Strips());
    if (!directory.empty()) {
        SaveContours(directory/"before-bank-contacts.txt",before);
        FixedSpaceLog(directory,"road-contact-space.tsv").Write(required,"road");
    }
    const auto input=water.shores;
    relief=BindBankContacts(ground,water,regions,rules,required,retained,input);
    wet=DescribeWaterOwners(ground,water);
    auto after=landscape.Boundaries();
    std::map<RimEdge,std::pair<std::size_t,std::size_t>> stations;
    for (std::size_t i=0; i<after.size(); ++i) {
        const auto& edges=after[i].Edges();
        for (std::size_t k=0; k<edges.size(); ++k) stations.emplace(edges[k],std::pair{i,k});
    }
    const auto passage=[&](FixtureId owner,std::size_t socket)->const CurveBinding& {
        const auto& tip=ground.fixtures.Items().at(owner).ports.at({CurveId::Boundary,socket});
        return ground.Curves().at(tip.curve).links.at(tip.binding);
    };
    // The registry already knows whether the wall was inserted. Only
    // pending insertions still need their original interval translated.
    const auto refresh=[&](PathIntersection& hit,CurveConnection& link,const CurveBinding& item) {
        const auto& arc=item.arc;
        const int count=int(after[arc.contour].Edges().size());
        if (!item.projection) {
            link=arc;
            hit.contour=arc.contour;
            hit.edge=((arc.cut.first+arc.cut.last+1)/2)%count;
            return;
        }
        const auto offset=arc.cut.first-int(hit.edge);
        link.contour=hit.contour=arc.contour;
        hit.edge=arc.cut.first;
        link.cut.first+=offset;
        link.cut.last+=offset;
        if (link.cut.first<0) {
            link.cut.first+=count;
            link.cut.last+=count;
        }
    };
    const auto update=[&](PathBridge& bridge,std::span<FixedBoundaryPiece> heads) {
        for (std::size_t i=0; i<bridge.banks.size(); ++i) {
            auto& h=bridge.banks[i];
            if (bridge.span.elevated) refresh(h,heads[i].arc.connection,passage(bridge.fixture.value(),2*i));
            else std::tie(h.contour,h.edge)=stations.at(before[h.contour].Edges().at(h.edge));
        }
    };
    std::size_t nextRamp=0;
    for (auto& ramp : plan.ramps) {
        const auto& bound=passage({FixtureId::Ramp,nextRamp++},0);
        if (bound.projection) throw std::logic_error("lost a confirmed ramp wall");
        ramp.contour=bound.arc.contour;
        ramp.first=bound.arc.cut.first;
        ramp.last=bound.arc.cut.last;
    }
    for (auto& item : pending) {
        if (auto* ramp=std::get_if<PlannedRamp>(&item.piece)) {
            auto c=RampConnection(*ramp);
            refresh(item.hit,c,passage({FixtureId::Ramp,nextRamp++},0));
            ramp->contour=c.contour;
            ramp->first=c.cut.first;
            ramp->last=c.cut.last;
        } else {
            auto& bridge=std::get<PathBridge>(item.piece);
            update(bridge,item.heads);
            item.hit=bridge.banks.front();
        }
    }
    for (auto& bridge : spans.spans) update(bridge,std::span(spans.heads).subspan(bridge.firstHead.value_or(0)));
    if (!directory.empty()) ground.fixtures.SaveLinks(directory,"contacts");
    if (!directory.empty()) {
        if (!water.junctions.empty()) {
            const auto out=directory/"supported";
            std::filesystem::create_directories(out);
            SaveJunctions(out,ground,water.junctions);
            SaveContours(out/"original-shores.txt",input);
            auto view=ground;
            SaveContours(out/"original-relief.txt",DescribeRegionLevels(regions,view));
            SaveJunctions(directory,ground,water.junctions);
        }
        SaveWaterPlan(directory,water);
        SaveContours(directory/"after-bank-relief.txt",relief);
    }
}

// A cut renumbers the surviving arms. Resolve the actual native seam,
// including for a shifted grade whose original face lies in another arm.
// The physical interval, original rim and chosen shape cannot change.
std::vector<PathPassage> PathGraph::RebindPassages(std::span<const PathPassage> pending) const
{
    std::vector<PathPassage> result;
    for (const auto& saved : pending) {
        const auto* ramp=std::get_if<PlannedRamp>(&saved.piece);
        const auto* link=std::get_if<PathBridge>(&saved.piece);
        const auto seam=ramp ? ramp->origin+ramp->shape->passage->ports.front().seam.cell
            : link->span.first+link->passage.ports.front().seam.cell;
        const auto source=Part(saved.hit.section).source_;
        const auto& route=routes_.at(source);
        const auto use=std::ranges::find_if(route,[&](const PathUse& use) {
            const auto line=Part(use.section).Guide();
            return std::ranges::find(line,seam)!=line.end();
        });
        if (use==route.end()) throw std::runtime_error("lost fixed passage before link at ("+
            std::to_string(seam.x)+","+std::to_string(seam.y)+") section "+std::to_string(saved.hit.section));
        const auto& part=Part(use->section);
        if (part.source_!=source) continue; // one physical owner of a shared interval
        const auto line=part.Guide();
        const auto rebind=[&](PathIntersection& h) {
            h.section=part.Id();
            const auto at=std::ranges::find(line,h.to);
            h.station=at==line.end() ? std::ranges::find(line,seam)-line.begin() : at-line.begin();
        };
        auto& item=result.emplace_back(saved);
        rebind(item.hit);
        if (auto* bridge=std::get_if<PathBridge>(&item.piece))
            for (auto& bank : bridge->banks) rebind(bank);
    }
    std::stable_sort(result.begin(),result.end(),[](const auto& a,const auto& b){return a.hit.section<b.hit.section;});
    return result;
}

void PathGraph::PlanSupplement(MapDomain& domain,const LocalWalkGraph& terrain,std::span<const MapCell> cells,std::span<const int> wet,
    const std::vector<bool>& reserved,
    std::span<const Contour> rims,PathBridges& spans,const CliffRules& rules,const std::filesystem::path& directory)
{
    const auto surface=[&](Point p) {
        const auto i=domain.Index(p);
        return BoundarySurfaceCell{cells[i].elevation,wet[i]};
    };
    SurveyAccess(domain,terrain,surface,rims,spans.TravelNetwork(domain,*this),spans,rules,directory,cells,reserved);
}

void PathGraph::SurveyAccess(MapDomain& ground,const LocalWalkGraph& terrain,const PathSurface& surface,std::span<const Contour> rims,
    std::vector<BridgeTravel> network,PathBridges& spans,const CliffRules& rules,
    const std::filesystem::path& directory,std::span<const MapCell> cells,std::vector<bool> occupied)
{
    const bool late=!cells.empty();
    std::size_t nextBridge=0;
    for (const auto& [id,space] : ground.fixtures.Items())
        if (id.kind==FixtureId::Bridge) nextBridge=std::max(nextBridge,id.source+1);
    const auto hits=Intersections(access_,ground,surface,rims);
    std::ofstream survey,neighbors;
    if (!directory.empty()) {
        SavePathIntersections(directory,hits,"access-intersections.tsv");
        std::ofstream guides(directory/"access-guide.tsv");
        guides.exceptions(std::ios::failbit|std::ios::badbit);
        guides<<"request\tx\ty\n";
        for (const auto& goal : access_) for (auto p : goal.Guide())
            guides<<goal.Id()<<'\t'<<p.x<<'\t'<<p.y<<'\n';
        survey.open(directory/"access-survey.tsv");
        survey.exceptions(std::ios::failbit|std::ios::badbit);
        survey<<"request\tenter\twithout\twith\tresult\n";
        neighbors.exceptions(std::ios::failbit|std::ios::badbit);
        neighbors.open(directory/"access-neighbors.tsv");
        neighbors<<"request\tenter\tprior\tfrom-x\tfrom-y\tto-x\tto-y\twithout\twith\tresult\n";
    }
    auto baseline=terrain;
    for (const auto& trip : network) trip.crossing->span.Attach(baseline);
    const auto first=spans.spans.size();
    for (const auto& goal : access_) {
        if (late && std::ranges::find(unpaired_,goal.Id())==unpaired_.end()) continue;
        bool paired=false;
        const auto report=[&](std::size_t entry,int before,int after,const char* reason) {
            if (survey.is_open()) survey<<goal.Id()<<'\t'<<entry<<'\t'<<before<<'\t'<<after<<'\t'<<reason<<'\n';
        };
        const auto range=std::ranges::equal_range(hits,goal.Id(),{},&PathIntersection::section);
        if (range.empty()) report(0,-1,-1,"no-crossing");
        for (auto it=range.begin(); it!=range.end(); ++it) {
            const auto& enter=*it;
            const auto interval=BankInterval({it,range.end()});
            if (interval.empty() || (enter.from.x!=interval.back().to.x && enter.from.y!=interval.back().to.y)) {
                report(enter.station,-1,-1,"unpaired");
                continue;
            }
            it+=interval.size()-1;
            paired=true;
            if (late && enter.fromLevel!=enter.toLevel) {
                report(enter.station,-1,-1,"requires-heads");
                continue;
            }
            auto bridge=PathBridges::Propose(ground,surface,interval,goal,rules,true,nullptr,cells);
            if (!bridge) {
                report(enter.station,-1,-1,"blocked");
                continue;
            }
            // An independent crossing may use the settled banks. It
            // cannot consume a junction or move an end to create a bank.
            if (bridge->span.elevated && std::ranges::any_of(bridge->banks,[&](const auto& hit) {
                return !HasThroughArms(rims[hit.contour],hit.edge);
            })) {
                report(enter.station,-1,-1,"no-through-arms");
                continue;
            }
            if (late && !bridge->FitsSurface(ground,rules,cells)) {
                report(enter.station,-1,-1,"occupied-surface");
                continue;
            }
            const auto& span=bridge->span;
            if (std::ranges::any_of(network,[&](const auto& prior) {
                return span.Overlap(prior.crossing->span).has_value();
            })) {
                report(enter.station,-1,-1,"blocked");
                continue;
            }
            auto graph=baseline;
            const auto [before,after]=span.Measure(graph);
            const bool useful=BridgeBenefit(before,after,false,span.elevated);
            if (!useful) {
                report(enter.station,before.length,after.length,
                    before.status==LocalWalkGraph::Status::Blocked ? "blocked" : "insufficient");
                continue;
            }
            // Keep the new candidate while checking older crossings and
            // the complete elevated groups used by their original routes.
            // A supplemental crossing only exists on the settled banks.
            // Compare all users on this stage's shared planning terrain.
            auto added=terrain;
            span.Attach(added);
            bool compatible=true;
            for (std::size_t i=0; i<network.size(); ++i) {
                const auto key=std::to_string(goal.Id())+"\t"+std::to_string(enter.station)+"\t";
                const auto issue=network[i].Check(added,network,TravelStage::Planning,
                    neighbors.is_open() ? &neighbors : nullptr,key);
                if (!issue.empty()) compatible=false;
            }
            report(enter.station,before.length,after.length,compatible ? "accepted" : "neighbor");
            if (!compatible) continue;
            bridge->fixture=FixtureId{FixtureId::Bridge,nextBridge++};
            ground.fixtures.Set(*bridge->fixture,span.Declaration(rules,ground,surface));
            auto& link=spans.spans.emplace_back(std::move(*bridge));
            network.emplace_back(&link);
            baseline=std::move(graph);
            if (link.span.elevated) spans.InsertHeads(link,rules,link.ProjectHeads(rules,rims));
        }
        if (!late && !paired) unpaired_.push_back(goal.Id());
    }
    // Resolve service endpoints against the full set of selected crossings.
    if (late) {
        for (std::size_t i=0; i<cells.size(); ++i)
            if (cells[i].tile || cells[i].slope || cells[i].overlay!=255) occupied[i]=true;
        for (auto i=first; i<spans.spans.size(); ++i) {
            const auto& span=spans.spans[i].span;
            for (int row=0; row<=span.Length(); ++row) for (int lane=-1; lane<=1; ++lane)
                occupied[ground.Index(span.At(row,lane))]=true;
        }
    }
    for (auto i=first; i<spans.spans.size(); ++i) {
        auto& link=spans.spans[i];
        BindAccess(link.banks.front().section,link,baseline,rules,late ? &occupied : nullptr);
    }
}

static bool NeedsRejoin(const FootprintAvoidance& edit)
{
    return !edit.splitFrom.empty() || !edit.retired.empty()
        || std::ranges::any_of(edit.perimeter,[](const auto& entry){return !entry.second.empty();});
}

static std::size_t RejoinInsertionEdits(const HeightField& ground,std::span<const Contour> relief,
    WaterPlan& water,std::vector<Contour>& rims,const FootprintAvoidance& changes,
    std::vector<PlannedRamp>& ramps,std::span<FixedBoundaryPiece> heads)
{
    // The visible relief is now authoritative. Water owners still
    // include off-map closures. Rejoin those before publishing the
    // new order and keep the seats attached to their own fragments.
    std::vector<Contour> previous(relief.begin(),relief.end());
    previous.insert(previous.end(),water.shores.begin(),water.shores.end());
    std::vector<RegionGuide> detached;
    RejoinRegionEdits(ground,detached,water,previous,rims,changes);
    water.CheckConnections(ground,"fixed insertion disconnects a water body");
    const auto reliefCount=std::size_t(std::ranges::count_if(rims,[](const Contour& c){return !c.waterRegion;}));
    std::map<RimEdge,std::size_t> banks;
    for (std::size_t i=0; i<water.shores.size(); ++i)
        for (auto edge : water.shores[i].Edges()) banks.emplace(edge,reliefCount+i);
    if (reliefCount+water.shores.size()!=rims.size())
        throw std::logic_error("unclaimed arc after fixed insertion");
    std::vector<Contour> ordered(rims.size(),Contour{0,false,{}});
    std::vector<std::size_t> ids;
    std::size_t nextRelief=0;
    for (auto& rim : rims) {
        const auto id=rim.waterRegion ? banks.at(rim.Edges().front()) : nextRelief++;
        ids.push_back(id);
        if (!ordered.at(id).Edges().empty()) throw std::logic_error("ambiguous owner of split arc");
        ordered[id]=std::move(rim);
    }
    for (auto& ramp : ramps) ramp.contour=ids.at(ramp.contour);
    for (auto& head : heads) {
        auto& c=head.arc.connection;
        c.contour=ids.at(c.contour);
    }
    rims.assign(ordered.begin(),ordered.begin()+reliefCount);
    rims.insert(rims.end(),water.shores.begin(),water.shores.end());
    BindRampPorts(ordered,rims,ramps,heads);
    return reliefCount;
}

void SaveConnectionPorts(const std::filesystem::path& file,const RampPlan& plan,const PathBridges& spans)
{
    std::ofstream out(file);
    out<<"kind\tindex\tcontour\tfirst\tlast\tend\tx\ty\tsocket-x\tsocket-y\n";
    const auto record=[&](const char* kind,std::size_t index,const CurveConnection& c) {
        for (int i : {0,1}) {
            const auto p=c.ports[i].cell,q=Across(c.ports[i]).cell;
            out<<kind<<'\t'<<index<<'\t'<<c.contour<<'\t'<<c.cut.first<<'\t'<<c.cut.last<<'\t'
                <<i<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<q.x<<'\t'<<q.y<<'\n';
        }
    };
    for (std::size_t i=0; i<plan.ramps.size(); ++i) record("ramp",i,RampConnection(plan.ramps[i]));
    for (std::size_t i=0; i<spans.heads.size(); ++i) record("head",i,spans.heads[i].arc.connection);
}

std::set<Point> PreparePathClearance(PathGraph& paths,TerrainPlan& landscape,
    RampPlan& ramps,PathBridges& spans,
    std::span<PathPassage> pending,const PathBridges&,const CliffRules& rules,
    const std::filesystem::path& directory,bool requireBenefit)
{
    // Only publish a complete edit. The ramp shapes stay with their
    // original owner. Their placements and reservations are editable.
    SpanBatch batch{spans};
    auto water=landscape.water;
    auto path=paths;
    auto ground=landscape.levels;
    auto wet=landscape.wet;
    RampPlan plan;
    plan.ramps=ramps.ramps;
    auto rims=landscape.Boundaries();
    if (!directory.empty()) {
        if (!plan.ramps.empty()) SaveRamps(directory/"clearance-ramps.txt",{plan.ramps.begin(),plan.ramps.end()});
        SaveContours(directory/"before-clearance.txt",rims);
        SaveLevelView(directory/"before-clearance.state",ground);
    }
    const auto surface=[&](Point p) { return ReadBoundaryCell(ground,wet,p); };
    auto locks=water.GuideLocks(ground);
    CurveFootprints seams;
    ProtectWaterEndpoints(ground,water,locks);
    auto crossings=path.Intersections(path.Sections(),ground,surface,rims);
    auto reliefCount=rims.size()-water.shores.size();
    std::span<const Contour> originalBanks=landscape.water.shores;
    auto freeMapEnds=MapEnds(rims);
    if (!directory.empty()) SavePathIntersections(directory,crossings);
    std::ofstream rejected;
    std::vector<PathIntersection> dryHits;
    auto passages=path.RebindPassages(pending);
    std::optional<std::size_t> source;
    std::size_t next=0;
    for (auto& item : passages) {
        const auto& hit=item.hit;
        if (source!=hit.section) {
            source=hit.section;
            next=hit.section;
        }
        if (!directory.empty() && !item.conflict.empty()) {
            if (!rejected.is_open()) {
                rejected.exceptions(std::ios::badbit|std::ios::failbit);
                rejected.open(directory/"bridge-conflicts.tsv");
                rejected<<"section\tstation\tconflict\n";
            }
            rejected<<hit.section<<'\t'<<hit.station<<'\t'<<item.conflict<<'\n';
        }
        if (auto* ramp=std::get_if<PlannedRamp>(&item.piece)) {
            const auto [node,tail]=path.InsertPassage(next,*ramp->shape->passage,ramp->origin,ramp->datum);
            ramp->pathNode=node;
            plan.ramps.push_back(std::move(*ramp));
            dryHits.push_back(hit);
            next=tail;
        } else {
            auto& bridge=spans.spans.emplace_back(std::move(std::get<PathBridge>(item.piece)));
            std::tie(bridge.node,next)=path.InsertPassage(next,bridge.passage,bridge.span.first,bridge.span.level);
            // A terminal has exactly one surviving section. Earlier
            // through cuts on the same approach may have renumbered it.
            if (bridge.passage.exitsMap) bridge.banks.front().section=next;
            if (bridge.span.elevated) spans.InsertHeads(bridge,rules,std::move(item.heads));
        }
    }
    if (!directory.empty() && !dryHits.empty()) SavePassageBindings(directory,dryHits,plan);
    const bool attached=!dryHits.empty() || !spans.heads.empty();
    if (attached) {
        if (!directory.empty() && !spans.heads.empty()) spans.SaveHeads(directory/"planned-heads.tsv");
        if (!directory.empty()) {
            if (!plan.ramps.empty()) SaveRamps(directory/"projected-ramps.txt",{plan.ramps.begin(),plan.ramps.end()});
            if (!spans.spans.empty()) spans.Save(directory/"projected-bridges.tsv");
        }
        BindRampPorts(rims,rims,plan.ramps,spans.heads);
        if (!directory.empty()) SaveConnectionPorts(directory/"projected-ports.tsv",plan,spans);
        FootprintAvoidance changes;
        AttachPlannedRamps(ground,rims,plan,locks,spans.heads,&wet,freeMapEnds,&changes);
        if (NeedsRejoin(changes)) {
            reliefCount=RejoinInsertionEdits(ground,landscape.relief,water,rims,changes,plan.ramps,spans.heads);
            freeMapEnds=MapEnds(rims);
            originalBanks=water.shores;
        } else if (!water.shores.empty()) {
            // A moved edge changes ownership even when the list of
            // arcs is unchanged. Only styling needs the old snapshot.
            RejoinBankEdits(ground,water,std::span(rims).subspan(reliefCount));
        }
        if (!directory.empty()) {
            SaveConnectionPorts(directory/"rejoined-ports.tsv",plan,spans);
            SaveContours(directory/"rejoined-contours.txt",rims);
            SaveLevelView(directory/"rejoined.state",ground);
            if (!wet.empty()) SaveWaterSurface(directory/"rejoined-water.tsv",ground,wet);
        }
    }
    if (!spans.spans.empty()) {
        const std::vector<RampPlacement> grades(plan.ramps.begin(),plan.ramps.end());
        LocalWalkGraph planning(ground,wet,grades);
        spans.CheckTravel(path,planning,requireBenefit ? TravelStage::Planning : TravelStage::PlanningAdvisory,
            directory.empty() ? directory : directory/"planned-ground-travel.tsv");
    }
    if (!directory.empty() && (!crossings.empty() || !spans.spans.empty())) {
        if (!spans.spans.empty()) spans.Save(directory/"planned-ground-bridges.tsv");
        path.Save(ground,directory,"attached-");
    }
    for (const auto& part : path.Sections()) for (auto p : part.Guide())
        if (ground.Contains(p) && (ground.Level(p)!=part.Level() || (!wet.empty() && wet[ground.Index(p)])))
            throw std::runtime_error("unsupported route at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");

    std::set<Point> flat;
    auto cells=PathFootprint(ground,path,spans,rules,rims,flat);
    plan.DeclareRamps(ground);
    ground.ProtectFootprints(FixtureId::Ramp,locks);
    spans.Protect(ground,locks);
    // A bound frame cannot be occupied even when it shares the same
    // elevation. Approach cells only lock their existing surface.
    std::map<Point,std::string> frames;
    const auto registerFrames=[&](const auto& pieces,const char* kind) {
        for (std::size_t id=0; id<pieces.size(); ++id) {
            const auto& piece=pieces[id];
            for (const auto& frame : piece.shape->frames)
                frames.emplace(piece.origin+frame.offset,kind+std::to_string(id));
        }
    };
    for (const auto& piece : spans.piers) for (const auto& frame : piece.frames)
        frames.emplace(piece.origin+frame.offset,"bridge-pier");
    for (const auto& head : spans.heads) for (auto p : head.arc.reservation) frames.emplace(p,"bridge-head");
    registerFrames(plan.ramps,"ramp-");
    registerFrames(water.junctions,"junction-");
    FootprintAvoidance edit;
    for (auto p : flat) if (frames.contains(p)) {
        edit.blocked.push_back(p);
        edit.lockedDepth.emplace(p,0);
    }
    // The fixed cuts already own both faces. Supply them as exact seams,
    // so clearance from an adjacent road cannot spread through a bound wall.
    const auto retainEdge=[&](const RimEdge& edge) { RetainFaces(seams,ground,rims,edge); };
    const auto retain=[&](const CurveConnection& c) {
        const auto& edges=rims[c.contour].Edges();
        for (int i=c.cut.first; i<=c.cut.last; ++i) retainEdge(edges[i%edges.size()]);
    };
    // An existing fixed junction owns both sides of each locked approach.
    // Rebind by the actual ports, since a new region may reorder the arcs.
    auto joints=water.junctions;
    BindJunctions(ground,joints,std::span(rims).first(reliefCount),std::span(rims).subspan(reliefCount));
    for (const auto& joint : joints) {
        for (const auto& seam : joint.seams) retainEdge(seam.edge);
        for (const auto& c : joint.bindings) {
            const auto& edges=rims[c.contour].Edges();
            const bool start=c.end==CurveConnection::End::Start;
            for (int i=0; i<c.approach && i<int(edges.size()); ++i) {
                const auto& edge=edges[start ? i : edges.size()-1-i];
                if (ground.Contains(edge.high) && ground.Contains(edge.Low()) &&
                    locks[ground.Index(edge.high)] && locks[ground.Index(edge.Low())]) retainEdge(edge);
            }
        }
    }
    // The footprint of a high deck fixes the clearance below it, not
    // the bank position. Bind the crossing to the current span
    // once both heads, adjacent junctions and grades are connected.
    for (auto& bridge : spans.spans) if (bridge.span.elevated) {
        const auto& deck=bridge.span;
        for (int i=0; i<=deck.Length(); ++i) {
            const auto p=deck.At(i);
            const int owner=ground.Contains(p) ? surface(p).waterOwner : 0;
            if (owner && std::ranges::find(bridge.waters,owner)==bridge.waters.end()) bridge.waters.push_back(owner);
        }
    }
    spans.Declare(ground,rules,surface);
    // Use the occupied frame and its actual socket approaches.
    if (!wet.empty()) {
        // A real flat seat declares its own level. Removing water
        // around a frame must not also freeze the old bank elevation.
        for (const auto& [id,apron] : WaterPlan::ExposedAprons(ground)) {
            const auto begin=seams.size();
            BindSeatClearance(ground,water,wet,apron,reliefCount,flat,seams);
            for (auto& face : std::span(seams).subspan(begin)) face.fixture=id;
        }
    }
    for (const auto& ramp : plan.ramps) retain(RampConnection(ramp));
    for (const auto& piece : spans.heads) retain(piece.arc.connection);
    spans.DeclareClearance(ground,surface,locks,rims,flat,seams);
    ExposeBoundaryContacts(ground,rims,locks,cells,seams);
    const auto priorCuts=rims;
    // At final clearance the visible relief arcs are the new owners.
    // The remaining arcs still have to rejoin their off-map closure.
    if (edit.blocked.empty()) edit=AvoidObstacles(ground,rims,cells,locks,&wet,seams,freeMapEnds);
    const auto owner=[&](Point at) -> std::string {
        if (auto frame=frames.find(at); frame!=frames.end()) return frame->second;
        for (const auto& [id,space] : ground.fixtures.Items())
            if (id.kind==FixtureId::Ramp && space.apron.contains(at)) return "ramp-"+std::to_string(id.source);
        if (auto joint=water.junctionOwner.find(at); joint!=water.junctionOwner.end()) return "junction-"+std::to_string(joint->second);
        if (!wet.empty() && locks[ground.Index(at)]) return "water-"+std::to_string(wet[ground.Index(at)]);
        return "surface";
    };
    if (!directory.empty()) {
        SaveContours(directory/"after-clearance.txt",rims);
        SaveLevelView(directory/"after-clearance.state",ground);
        if (!wet.empty()) SaveWaterSurface(directory/"after-clearance-water.tsv",ground,wet);
        std::map<Point,std::string> owners;
        for (auto p : edit.blocked) owners.emplace(p,owner(p));
        SavePathClearance(directory,flat,edit,owners,seams,ground,wet,priorCuts);
    }
    if (!edit.blocked.empty()) {
        const auto p=edit.blocked.front();
        const auto lock=edit.lockedDepth.find(p);
        throw std::runtime_error("curve clearance blocked at ("+std::to_string(p.x)+","+std::to_string(p.y)+") by "
            +owner(p)+(lock==edit.lockedDepth.end() ? "" : " depth "+std::to_string(lock->second)));
    }
    if (attached || !edit.moved.empty()) {
        if (NeedsRejoin(edit)) {
            RebindRampCuts(priorCuts,rims,edit,plan.ramps,spans.heads);
            reliefCount=RejoinInsertionEdits(ground,std::span(priorCuts).first(reliefCount),water,rims,edit,plan.ramps,spans.heads);
            originalBanks=water.shores;
        } else if (attached && !edit.moved.empty()) BindRampPorts(priorCuts,rims,plan.ramps,spans.heads);
        if (!water.shores.empty() || !water.junctions.empty()) {
            for (auto p : flat) locks[ground.Index(p)]=true;
            AcceptBankEdits(ground,water,std::span(rims).subspan(reliefCount),locks,wet,originalBanks);
            BindJunctions(ground,water.junctions,std::span(rims).first(reliefCount),water.shores);
        }
        landscape.relief.assign(std::make_move_iterator(rims.begin()),std::make_move_iterator(rims.begin()+reliefCount));
    }
    landscape.water=std::move(water);
    paths=std::move(path);
    landscape.levels=std::move(ground);
    landscape.wet=std::move(wet);
    ramps.ramps=std::move(plan.ramps);
    batch.accepted=true;
    return flat;
}
}
