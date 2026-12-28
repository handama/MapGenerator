#include "RampPlan.h"
#include "../MapGenerator/MapGenConnectionAudit.h"
#include "StartPlan.h"
#include "PassageOrder.h"
#include "PassageBenefit.h"
#include "GroundBridge.h"
#include "TerrainRules/AccessGroups.h"
#include "TerrainRules/BoundaryRules.h"
#include "ContourEdit.h"
#include "TerrainRules/RampGeometry.h"
#include "TerrainRules/InteriorConnectivity.h"
#include "TerrainRules/WalkConnectivity.h"

#include <algorithm>
#include <utility>
#include <array>
#include <chrono>
#include <cstdlib>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>
#include <ranges>
#include <set>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

namespace NewGenerator
{
namespace
{
constexpr int PreferredRampWidth=10, MaximumConnectingRampWidth=12;
constexpr int PortRoom=2;
constexpr int ShortestRampArc=6;

// A family needs one common width. Scale the ordinary straight-seat
// preference from a compact connection to the requested slope range.
// This is a ranking target, never a minimum for mandatory access.
int FamilyLaneTarget(const HeightField& map,int connectivity,int slopes)
{
    if (!map.symmetry.Enabled()) return 0;
    return (Connectivity::Extras(connectivity)*(4+5*slopes/100)+24)/49;
}

bool LongRamp(const RampPlacement& ramp)
{
    return RampWidth(ramp)>10;
}

Point Offset(Point direction,int cells)
{
    return {direction.x*cells,direction.y*cells};
}

struct LandRegions {
    int trunk=-1;
    std::vector<int> area,level;
    std::vector<int> labels;
    int At(const MapDomain& map,Point p) const {
        return map.Contains(p) ? labels[map.Index(p)] : -1;
    }
};

template<typename LevelAt>
LandRegions LabelLand(const HeightField& ground,LevelAt levelAt)
{
    LandRegions result;
    result.labels.assign(static_cast<std::size_t>(ground.Extent())*ground.Extent(),-1);
    // Read each playable contact once. Only the preceding row is needed
    // to join horizontal runs; no height field is materialized. Resolve
    // labels in scan order to retain the flood's ids and largest-area ties.
    const int width=ground.Extent();
    std::vector<int> above(width,HeightField::Outside),parent,levels;
    const auto root=[&](int id) {
        while (parent[id]!=id) {
            parent[id]=parent[parent[id]];
            id=parent[id];
        }
        return id;
    };
    for (int y=0;y<width;++y) {
        const auto [first,last]=ground.AxisRange(y);
        int left=HeightField::Outside;
        for (int x=first;x<=last;++x) {
            const int level=levelAt(Point{x,y});
            const int up=std::exchange(above[x],level);
            const int prior=std::exchange(left,level);
            if (level==HeightField::Outside) continue;
            const auto i=ground.Index({x,y});
            int id=prior==level ? result.labels[i-1] : -1;
            if (up==level && y && result.labels[i-width]>=0) {
                const int north=result.labels[i-width];
                if (id<0) id=north;
                else if (id!=north) parent[root(north)]=root(id);
            }
            if (id<0) {
                id=static_cast<int>(parent.size());
                levels.push_back(level); parent.push_back(id);
            }
            result.labels[i]=id;
        }
    }
    std::vector<int> dense(parent.size(),-1);
    for (auto& id:result.labels) if (id>=0) {
        auto& label=dense[root(id)];
        if (label<0) {
            label=static_cast<int>(result.area.size());
            result.level.push_back(levels[id]); result.area.push_back(0);
        }
        id=label;
        ++result.area[id];
    }
    if (!result.area.empty())
        result.trunk=static_cast<int>(std::ranges::max_element(result.area)-result.area.begin());
    return result;
}

struct LandInterior {
    std::vector<Point> landmarks;
    std::vector<int> depth;
    std::vector<bool> onMainFloor;
};

FixedSpace RampFrames(const RampPlacement& ramp);

LandInterior SurveyLandInterior(const HeightField& ground,const LandRegions& land,std::span<const PlannedRamp> fixed,
    bool surveyFloor=true)
{
    LandInterior result{std::vector<Point>(land.area.size()),std::vector<int>(land.labels.size()),
        std::vector<bool>(land.labels.size())};
    auto& depth=result.depth;
    std::vector<Point> queue;
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point at{x,y};
        const auto index=ground.Index(at);
        const int label=land.labels[index];
        if (label<0) continue;
        if (std::ranges::any_of(Direction,[&](Point step) {
            const auto next=at+step;
            return !ground.Contains(next) || land.labels[ground.Index(next)]!=label;
        })) {
            depth[index]=1;
            queue.push_back(at);
        }
    }
    for (std::size_t i=0; i<queue.size(); ++i) {
        const auto at=queue[i];
        const auto index=ground.Index(at);
        const int label=land.labels[index];
        result.landmarks[label]=at;
        for (const auto step : Direction) {
            const auto next=at+step;
            if (!ground.Contains(next)) continue;
            const auto neighbor=ground.Index(next);
            if (land.labels[neighbor]!=label || depth[neighbor]) continue;
            depth[neighbor]=depth[index]+1;
            queue.push_back(next);
        }
    }
    // The last BFS point on a tie may lie in a one-cell tail of a
    // wide basin. Break equal depths by how much of the approach can
    // stand on this same floor, independently of any route to it.
    std::vector<int> support(land.area.size(),-1);
    for (const auto p : queue) {
        const auto i=ground.Index(p);
        const auto id=land.labels[i];
        if (depth[i]!=depth[ground.Index(result.landmarks[id])] || depth[i]>CliffPortApproach) continue;
        int score=0;
        for (int y=-CliffPortApproach;y<=CliffPortApproach;++y)
            for (int x=-CliffPortApproach;x<=CliffPortApproach;++x) {
                const auto q=p+Point{x,y};
                if (ground.Contains(q) && land.labels[ground.Index(q)]==id) score+=depth[ground.Index(q)];
            }
        if (score>=support[id]) { support[id]=score; result.landmarks[id]=p; }
    }
    // The deepest dry sample may belong to a ramp already chosen on
    // this layout. Use the deepest remaining flat sample of that same
    // region. A completely occupied region still fails the walk check.
    if (!fixed.empty()) {
        // A dry cell in the upper approach may become part of the
        // mandatory return. Prefer an equally deep flat outside that
        // room before making a point the endpoint of a walk obligation.
        std::vector<unsigned char> occupied(land.labels.size());
        for (const auto& ramp : fixed) {
            const auto space=RampFrames(ramp);
            for (auto [p,z] : space.room.upper.Cells())
                if (ground.Contains(p) && ground.Level(p)==z && !occupied[ground.Index(p)])
                    occupied[ground.Index(p)]=1;
            for (const auto& frame : ramp.shape->frames) {
                const Point p=ramp.origin+frame.offset;
                if (ground.Contains(p)) occupied[ground.Index(p)]=2;
            }
        }
        for (auto it=queue.rbegin(); it!=queue.rend(); ++it) {
            const auto i=ground.Index(*it);
            auto& target=result.landmarks[land.labels[i]];
            const auto at=ground.Index(target);
            if (occupied[at]>occupied[i] && (occupied[at]==2 || depth[i]>=depth[at])) target=*it;
        }
    }
    if (!surveyFloor) return result;
    queue.clear();
    for (std::size_t id=0; id<land.area.size(); ++id) if (land.area[id]>=MinimumConnectedRegionArea) {
        const auto at=result.landmarks[id];
        if (depth[ground.Index(at)]<CliffPortApproach) continue;
        result.onMainFloor[ground.Index(at)]=true;
        queue.push_back(at);
    }
    // A strip just wide enough in the region draft can disappear after
    // paving its two cliff faces. Prefer landings in the same broad floor.
    for (std::size_t i=0; i<queue.size(); ++i) for (const auto step : Direction) {
        const auto next=queue[i]+step;
        if (!ground.Contains(next)) continue;
        const auto index=ground.Index(next);
        if (depth[index]<CliffPortApproach || result.onMainFloor[index]) continue;
        if (land.labels[ground.Index(queue[i])]!=land.labels[index]) continue;
        result.onMainFloor[index]=true;
        queue.push_back(next);
    }
    // A native landing can sit at the edge of a broad floor. Allow its
    // short approach, while excluding the far end of a thin neck.
    std::size_t first=0;
    for (int distance=0; distance<PortRoom; ++distance) {
        const auto end=queue.size();
        for (; first<end; ++first) for (const auto step : Direction) {
            const auto at=queue[first], next=at+step;
            if (!ground.Contains(next)) continue;
            const auto index=ground.Index(next);
            if (result.onMainFloor[index] || land.labels[ground.Index(at)]!=land.labels[index]) continue;
            result.onMainFloor[index]=true;
            queue.push_back(next);
        }
    }
    return result;
}

std::map<std::pair<int,int>,std::size_t> MainCliffPairs(const HeightField& ground,const LandRegions& land,
    const std::vector<Contour>& contours,int minimumArea=MinimumConnectedRegionArea)
{
    std::map<std::pair<int,int>,std::size_t> pairs;
    for (std::size_t id=0; id<contours.size(); ++id) for (const auto& edge : contours[id].Edges()) {
        const int upper=land.labels[ground.Index(edge.high)], lower=land.labels[ground.Index(edge.Low())];
        if (upper<0 || lower<0 || std::min(land.area[upper],land.area[lower])<minimumArea) continue;
        pairs.try_emplace(std::pair{upper,lower},id);
    }
    return pairs;
}

std::uint32_t Rank(Point at,std::uint32_t seed)
{
    auto bits=seed ^ (static_cast<std::uint32_t>(at.x)*0x9e3779b9u) ^ (static_cast<std::uint32_t>(at.y)*0x85ebca6bu);
    bits=(bits^(bits>>16))*0x7feb352du;
    return bits^(bits>>15);
}

int Span(const RampShape& ramp)
{
    const auto delta=ramp.ports[1].cell-ramp.ports[0].cell;
    return std::abs(delta.x)+std::abs(delta.y)+1;
}

// An approach reserves a short straight wall beyond each end and enough
// clear plateau and floor for both landings. Only the ramp owns its frames.
template<typename Accept>
bool VisitApproach(const RampPlacement& ramp,Accept accept)
{
    if (!ramp.shape->reserve.empty())
        return std::ranges::all_of(ramp.shape->reserve,[&](Point at) { return accept(at+ramp.origin); });
    const auto across=Direction[(ramp.outward+1)%4];
    const auto down=Direction[ramp.outward];
    const auto start=ramp.origin+ramp.shape->ports[0].cell;
    const int span=Span(*ramp.shape);
    for (int station=-PortRoom; station<span+PortRoom; ++station) {
        const auto rim=start+Offset(across,station);
        for (int depth=-3; depth<=4; ++depth) {
            if (!accept(rim+Offset(down,depth))) return false;
        }
    }
    return true;
}

template<typename Accept>
bool VisitApproach(const MapDomain& map,const RampPlacement& ramp,Accept accept)
{
    return VisitApproach(ramp,[&](Point at){return !map.Contains(at) || accept(at);});
}

template<typename Accept>
bool VisitRampFootprint(const MapDomain& map,const RampPlacement& ramp,Accept visit)
{
    const auto accept=[&](Point at){return !map.Contains(at) || visit(at);};
    return std::ranges::all_of(ramp.shape->frames,[&](const RampFrame& frame) {
        return accept(ramp.origin+frame.offset);
    }) && accept(ramp.origin+ramp.shape->upperLanding) && accept(ramp.origin+ramp.shape->lowerLanding);
}

// Two dry landings do not imply dry wings. Check the physical stamp
// against the current water owners while the seat is still optional.
bool DryRampFootprint(const HeightField& ground,const CurveRegionValues& wet,const RampPlacement& ramp)
{
    return wet.empty() || VisitRampFootprint(ground,ramp,[&](Point at) { return !wet[ground.Index(at)]; });
}

// Approach levels constrain the guide, but do not stamp native cells.
// Compatible sockets can share a turn on the same rim.
struct Envelope {
    Point lo{INT_MAX,INT_MAX},hi{INT_MIN,INT_MIN};
    void Add(Point p) {
        lo.x=std::min(lo.x,p.x); lo.y=std::min(lo.y,p.y);
        hi.x=std::max(hi.x,p.x); hi.y=std::max(hi.y,p.y);
    }
    bool Meets(Envelope b) const {
        return lo.x<=b.hi.x && hi.x>=b.lo.x && lo.y<=b.hi.y && hi.y>=b.lo.y;
    }
};

FixedSpace RampFrames(const RampPlacement& ramp)
{
    FixedSpace space;
    if (!ramp.shape->Circuit()) {
        const auto arc=RampConnection(ramp);
        for (int i=0;i<2;++i) if (arc.Uses(i) && !ramp.shape->joined[i])
            space.ReservePort(arc.ports[i],ramp.datum+4,arc.datum,arc.seatWidths);
    }
    for (const auto& f : ramp.shape->frames) space.OccupyFrame(ramp.origin,f);
    space.tops.AddFrames(ramp.origin,ramp.datum,ramp.shape->frames);
    // A mandatory lip beside a lower ramp cannot yield during paving.
    // Give the placement survey the same clear treads as the final lock.
    for (auto p : RampWalk(ramp)) {
        const auto local=p-ramp.origin;
        const auto& frames=ramp.shape->frames;
        const auto f=std::ranges::find(frames,local,&RampFrame::offset);
        if (f!=frames.end() && !CliffBackRules::Susceptible(f->terrain)) continue;
        const int rise=f!=frames.end() ? f->elevation : local==ramp.shape->upperLanding ? 4 : 0;
        space.treads.emplace_back(p,ramp.datum+rise);
    }
    return space;
}

// Use the same test for sets of forced openings during survey and
// for the live assignment. Disjoint frames can still consume the other
// grade's last approach. Cache shape bounds before comparing real cells.
class RampApproaches {
    std::map<std::pair<const RampShape*,int>,Envelope> envelopes;
    std::vector<std::pair<Envelope,FixedSpace>> placed;

    Envelope Bounds(const RampPlacement& ramp) {
        auto [it,fresh]=envelopes.try_emplace({ramp.shape,ramp.outward});
        if (fresh) {
            const auto space=RampFrames(ramp);
            for (auto p : space.body) it->second.Add(p-ramp.origin);
            for (auto [p,z] : space.treads) for (auto d : BackProbes) it->second.Add(p+d-ramp.origin);
            for (auto [p,z] : space.approaches.Cells()) it->second.Add(p-ramp.origin);
        }
        return {it->second.lo+ramp.origin,it->second.hi+ramp.origin};
    }
public:
    bool Fits(const RampPlacement& ramp) {
        if (placed.empty()) return true;
        const auto box=Bounds(ramp);
        std::optional<FixedSpace> space;
        for (const auto& [near,other] : placed) if (box.Meets(near)) {
            if (!space) space=RampFrames(ramp);
            if (!other.AllowsApproaches(*space)) return false;
        }
        return true;
    }
    void Add(const RampPlacement& ramp) { placed.emplace_back(Bounds(ramp),RampFrames(ramp)); }
    void Pop() { placed.pop_back(); }
};

// The near cell of a change of level is itself incident to the rim.
// Test the square around the lead and its four outward faces. Corner
// contacts alone do not introduce an extra incident edge.
template<class Open>
int TrailShoulder(Point at,int z,Open open)
{
    for (int r=1;r<=3;++r) {
        for (const auto step : Direction) for (int i=1-r;i<r;++i)
            if (!open(at+Offset(step,r)+Point{-step.y*i,step.x*i},z)) return r-1;
        if (r<3) for (int i=4;i<8;++i) if (!open(at+Offset(GridStep(i),r),z)) return r;
    }
    return 3;
}

// Compare two exposed rows and the narrowest side of the crossing.
// The first three steps are straight. Measure both possible turns at
// the far end, without choosing or reserving a route outside the ramp.
constexpr int TrailLead=CliffPortApproach+2;
constexpr int TrailRowWidth=2;
struct TrailExits {
    int cost=2*(TrailLead+1);
    std::array<Point,4> cells{};
    bool aligned=false;
    int lowFacing=0;

    bool HasCrossing() const { return aligned && cost<=2*(TrailLead-CliffPortApproach); }

    // A shelf can curl round a fixed row and occupy its exit from the
    // side. Clip only the new shelf, preserving the surveyed two-cell
    // mouths and room for the first two transitions beyond the approach.
    bool MeetsApproach(Point p,int level) const {
        if (!HasCrossing()) return false;
        const auto axis=Direction[level ? lowFacing^2 : lowFacing];
        const int first=level ? TrailRowWidth : 0;
        for (int i=0;i<TrailRowWidth;++i) {
            const auto d=p-cells[first+i];
            const int along=d.x*axis.x+d.y*axis.y;
            const int side=std::abs(d.x*axis.y-d.y*axis.x);
            if (along>0 && along<=CliffPortApproach && !side) return true;
            if (side<=TrailRowWidth && along>CliffPortApproach-TrailRowWidth &&
                along<=TrailLead+TrailRowWidth) return true;
        }
        return false;
    }
};

template<class Open,class Shoulder>
TrailExits SurveyTrailExits(const CliffRules& rules,const RampPlacement& ramp,Open open,Shoulder shoulder,
    bool forGrading=false)
{
    const auto& shape=*ramp.shape;
    if (!shape.turn && shape.lanes<TrailRowWidth) return {};
    std::map<Point,const RampFrame*> frames;
    for (const auto& f : shape.frames) frames.emplace(f.offset,&f);
    const auto tread=[&](Point p) {
        const auto it=frames.find(p);
        return it!=frames.end() && !it->second->wing;
    };
    const auto forward=[&](Point p,Point u,Point v,int z) {
        if (u.x*v.x+u.y*v.y<=0) return 0;
        const auto q=p+v;
        const auto gap=[&](Point a) {
            const auto at=ramp.origin+a;
            return !frames.contains(a) && open(at,z) ? shoulder(at,z) : 0;
        };
        int room=gap(q);
        VisitVertexContacts(p,q,[&](Point a) { room=std::min(room,gap(a)); });
        if (room==2) for (auto off : rules.CrossSection(BoundaryFamily::Trail,v))
            room=std::min(room,gap(q+off));
        return room;
    };
    const auto lead=[&](Point at,Point u,int z) {
        int best=0;
        for (int i=0;i<CliffRules::Trail().directions;++i) {
            const auto v=GridStep(i);
            const auto first=forward(at,u,v,z);
            if (first<2 || first<=best) continue;
            for (int j=0;j<CliffRules::Trail().directions;++j) {
                const auto last=forward(at+v,v,GridStep(j),z);
                if (last>=2) best=std::max(best,std::min(first,last));
                if (best==3) return 2;
            }
        }
        return best ? 1 : 0;
    };
    struct Row { Point at,across; int facing,depth; };
    std::array<std::vector<Row>,2> rows;
    for (const auto& f : shape.frames) {
        if (f.wing) continue;
        for (int dir=0;dir<4;++dir) {
            const auto edge=RampEdge(f.elevation,f.slope,dir);
            const int z=edge.first;
            if (edge.second!=z || (z!=0 && z!=4)) continue;
            const auto step=Direction[dir],across=dir%2 ? Point{0,1} : Point{1,0};
            const auto next=f.offset+across;
            const auto it=frames.find(next);
            if (it==frames.end() || it->second->wing || RampEdge(it->second->elevation,it->second->slope,dir)!=edge
                || frames.contains(f.offset+step) || frames.contains(next+step)
                || !tread(f.offset-step) || !tread(next-step)) continue;
            int depth=0;
            for (;depth<CliffPortApproach;++depth) {
                const auto a=f.offset+Offset(step,depth+1);
                if (frames.contains(a) || frames.contains(a+across) ||
                    !open(ramp.origin+a,z) || !open(ramp.origin+a+across,z)) break;
            }
            if (depth==CliffPortApproach) {
                const auto section=rules.CrossSection(BoundaryFamily::Trail,step);
                const auto center=std::ranges::find(section,Point{}-across)!=section.end() ? next : f.offset;
                depth+=lead(center+Offset(step,depth),step,z);
            }
            rows[z/4].push_back({f.offset,across,dir,depth});
        }
    }
    TrailExits result;
    int bestOverlap=-1;
    for (const auto& lo : rows[0]) for (const auto& hi : rows[1]) {
        const auto d=lo.at-hi.at;
        const auto step=Direction[lo.facing];
        const int length=std::abs(d.x)+std::abs(d.y);
        bool aligned=lo.facing==(hi.facing^2) && d==Offset(step,length);
        for (int i=1;aligned && i<length;++i) {
            const auto at=lo.at-Offset(step,i);
            aligned=tread(at) && tread(at+lo.across);
        }
        const int cost=2*(TrailLead-std::min(lo.depth,hi.depth))+!aligned;
        if (cost>result.cost) continue;
        // Equally open pairs can leave very different amounts of usable
        // tread. Prefer sharing the walking landings, then a wing edge.
        // On a four-lane opening this leaves one free vertex column.
        int overlap=0;
        if (forGrading && aligned) {
            const auto shares=[](const Row& row,Point landing) {
                const auto p=row.at+Direction[row.facing];
                return p==landing || p+row.across==landing;
            };
            overlap=2*(shares(lo,shape.lowerLanding)+shares(hi,shape.upperLanding))
                +(!tread(lo.at-lo.across) || !tread(lo.at+lo.across+lo.across));
        }
        if (cost<result.cost || overlap>bestOverlap) {
            result={cost,{lo.at,lo.at+lo.across,hi.at,hi.at+hi.across},aligned,lo.facing};
            bestOverlap=overlap;
            if (!cost && (!forGrading || overlap==5)) return result;
        }
    }
    return result;
}

struct Candidate {
    PlannedRamp ramp;
    int upperRegion, lowerRegion;
    int score;
    bool sharesMainFloor=true,closeToLowerCliff=false,changesNeighbour=false,crowdsCut=false;
    PassageCost access;
    int trailCost=0;
    std::size_t opening=0;
    bool FavorsCorner() const { return ramp.shape->turn && !LongRamp(ramp) && score<0; }
};

int RampSteps(const RampShape& shape)
{
    return shape.walk.empty() ? shape.LandingDistance() : int(shape.walk.size())-1;
}

// The solver chooses an incidence on each copy, not a particular skin.
// Candidates have already passed the ordinary native survey. Index their
// two actual landings and match from the original seat for every turn.
struct SeatFamily {
    std::vector<const Candidate*> members;
    int error=0,combined=0,unmatched=0;
    PassageCost access;
    // A full entrance can slide by its own footprint and remain on
    // the same approach. Keep the precise error as a tie breaker.
    int Miss() const {
        const auto& r=members.front()->ramp;
        return std::max(0,error-(r.last-r.first+1));
    }
    bool changes=false;
    int secondary=0,crowdsCut=0;
    // A bent tread has no parallel lane count. Its two wings still
    // enclose a usable width on each of the corresponding rims.
    int cornerWidth=0;
    std::pair<int,int> trailCost{};
    bool FavorsCorner() const { return cornerWidth && combined<0; }
    int Shortfall(int target) const {
        return std::max(0,target-std::max(cornerWidth,members.front()->ramp.shape->lanes));
    }
};

// A shared circuit can serve several different valleys. Project each
// approach once onto its actual directed rim. The intervals halfway
// between consecutive stations follow the shoreline around bends.
// Two landings in one interval cannot substitute for an empty valley.
struct ApproachIntervals {
    int length=0;
    std::vector<int> stations;
    std::vector<Point> targets;

    ApproachIntervals(const MapSymmetry& action,int index,const Contour& rim,
        std::optional<Point> originalAxis={})
    {
        if (index<0 || !rim.closed) return;
        const auto& front=action.fronts[index];
        const int period=action.AccessOrder(index);
        if (front.next!=index || period<=1) return;
        // A shared rotating shelf may use the default period. Its
        // entrances still have to occupy distinct intervals. A witness
        // at the rotation centre cannot distinguish the approaches.
        if (!front.accessOrder && (action.Reflection() || front.entrances!=period)) return;
        // A free shelf supplies an interior sample, not a direction.
        // Even one cell off centre its rotations can all project onto
        // one short arm. Use a real rim station for this unnamed axis.
        // Keep that station in world space while the circuit is edited.
        const auto witness=originalAxis.value_or(front.goal==action.center ||
            (!front.accessOrder && front.goal==front.inside) ? rim.Edges().front().high : front.goal);
        length=int(rim.Edges().size());
        for (int i=0;i<period;++i) {
            const auto at=action.Map(witness,i*action.order/period);
            const auto distance=[&](const RimEdge& e) {
                const auto d=e.high-at;
                return d.x*d.x+d.y*d.y;
            };
            const auto it=std::ranges::min_element(rim.Edges(),{},distance);
            stations.push_back(int(it-rim.Edges().begin()));
            targets.push_back(at);
        }
        // A face can have a narrow separated neck. Coincident projections
        // there do not establish a partition of the boundary.
        if (std::set<int>(stations.begin(),stations.end()).size()!=stations.size()) {
            targets.clear();
            stations.clear();
        }
    }

    int Sector(int first,int last) const
    {
        if (stations.empty()) return 0;
        const int mid=(first+(last-first)/2)%length;
        const auto distance=[&](int station) {
            const int d=std::abs(mid-station);
            return std::min(d,length-d);
        };
        return int(std::ranges::min_element(stations,{},distance)-stations.begin());
    }
};

bool DisjointCuts(const RampPlacement& a,const RampPlacement& b,const Contour& contour)
{
    const auto* first=&a;
    const auto* next=&b;
    if (first->first>next->first) std::swap(first,next);
    return first->last<next->first
        && (!contour.closed || next->last<first->first+static_cast<int>(contour.Edges().size()));
}

std::vector<SeatFamily> RampFamilies(const HeightField& map,std::span<const Contour> rims,
    std::span<const Candidate* const> seats,
    const CliffRules* highway=nullptr,bool allowFit=false)
{
    std::vector<SeatFamily> result;
    const auto& action=map.symmetry;
    if (!action.Enabled()) return result;
    const auto top=[](const Candidate* s) { return s->ramp.origin+s->ramp.shape->upperLanding; };
    const auto foot=[](const Candidate* s) { return s->ramp.origin+s->ramp.shape->lowerLanding; };
    const auto distance=[](Point a,Point b) { return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y)); };
    const auto peers=action.RimPeers(rims);
    const auto fronts=action.Fronts(rims);
    std::vector<ApproachIntervals> intervals;
    for (std::size_t i=0;i<rims.size();++i) intervals.emplace_back(action,fronts[i],rims[i]);
    std::optional<PassageOrder> anchored;
    if (!action.approaches.empty()) anchored.emplace(action,rims,std::span<const PlannedRamp>{});
    using Role=std::tuple<std::size_t,int,int,int,int,int>;
    std::map<Role,std::vector<const Candidate*>> groups;
    for (auto s : seats) {
        const auto& r=s->ramp;
        const int sector=intervals[r.contour].Sector(r.first,r.last);
        // Reflection reverses both the directed rim and its orientation,
        // so a convex corner stays convex. A straight zero-lane seat is
        // not the counterpart of a bend just because both encode zero.
        groups[{r.contour,r.datum,r.shape->lanes,RampSteps(*r.shape),sector,r.shape->turn}].push_back(s);
        // Optional groups can name an incidence whose available width
        // still needs a common cut. This index never grants a placement.
        if (allowFit && !r.shape->turn) groups[{r.contour,r.datum,-1,-1,sector,0}].push_back(s);
    }
    // A sorted spatial index speeds up the exact nearest-seat query.
    // It cannot hide a remote candidate that is the only valid entrance.
    const auto across=[&](const Candidate* s){return top(s).x;};
    for (auto& [key,list] : groups) std::ranges::stable_sort(list,{},across);
    // Lazily cache each member's physical space so a family never pairs two
    // seats that cannot both be placed by the assignment's overlap rules.
    std::map<const Candidate*,std::pair<Envelope,FixedSpace>> familySpaces;
    const auto spaceOf=[&](const Candidate* c)->const std::pair<Envelope,FixedSpace>& {
        auto [it,fresh]=familySpaces.try_emplace(c);
        if (fresh) {
            auto space=RampFrames(c->ramp);
            Envelope box;
            for (auto p : space.body) box.Add(p);
            for (auto [p,z] : space.approaches.Cells()) box.Add(p);
            it->second={box,std::move(space)};
        }
        return it->second;
    };
    const auto stampCells=[&](const Candidate* c,std::set<Point>& cells) {
        VisitRampFootprint(map,c->ramp,[&](Point at) { cells.insert(at); return true; });
    };
    std::set<std::vector<const Candidate*>> seen;
    for (const auto* s : seats) {
        const auto& source=s->ramp;
        const auto front=fronts[source.contour];
        if (highway && front>=0 && action.fronts[front].terminalOf>=0) continue;
        SeatFamily group;
        group.members.push_back(s);
        std::vector<Envelope> memberBoxes{spaceOf(s).first};
        std::set<Point> memberCells;
        stampCells(s,memberCells);
        // A native highway can have a different centre lane. Measure
        // the real highway mouths against the plain pedestrian peers.
        const auto& shape=highway ? highway->PathRamp(BoundaryFamily::Highway,source.outward) : *source.shape;
        const auto steps=RampSteps(shape);
        auto owner=source.contour;
        const int period=action.AccessOrder(fronts.at(owner));
        if (period<1 || action.order%period) throw std::logic_error("invalid entrance order");
        const int firstSector=intervals[owner].Sector(source.first,source.last);
        for (int k=1;k<period;++k) {
            owner=peers.at(owner);
            if (owner>=rims.size() || action.AccessOrder(fronts.at(owner))!=period) break;
            const int sector=intervals[owner].targets.empty() ? 0 : (firstSector+k)%period;
            auto list=groups.find({owner,source.datum,source.shape->lanes,steps,sector,shape.turn});
            if (list==groups.end() && allowFit && !shape.turn)
                list=groups.find({owner,source.datum,-1,-1,sector,0});
            if (list==groups.end()) break;
            const int turn=k*action.order/period;
            // Project both actual landings. A group may face out
            // or in. Never steer separate members toward the centre.
            const auto a=action.Map(source.origin+shape.upperLanding,turn);
            const auto b=action.Map(source.origin+shape.lowerLanding,turn);
            const Candidate* best=nullptr;
            int error=INT_MAX;
            bool aligned=false;
            const auto assess=[&](const Candidate* t) {
                if (std::ranges::find(group.members,t)!=group.members.end()) return;
                // Overlapping cuts, footprints or blocked port approaches make
                // the family unplaceable even when each seat is valid alone.
                for (const auto* member : group.members)
                    if (member->ramp.contour==t->ramp.contour &&
                        !DisjointCuts(member->ramp,t->ramp,rims[t->ramp.contour])) return;
                if (!VisitRampFootprint(map,t->ramp,[&](Point at) { return !memberCells.contains(at); })) return;
                const auto& [box,space]=spaceOf(t);
                if (!t->ramp.pathNode) for (std::size_t m=0;m<group.members.size();++m)
                    if (box.Meets(memberBoxes[m]) && !spaceOf(group.members[m]).second.AllowsApproaches(space)) return;
                // Compare distances only inside the corresponding gap
                // between fixed approaches. Otherwise a nearer seat on
                // the wrong side of a bridge masks the legal family.
                if (anchored && !anchored->Matches({source.contour,source.first,0},
                    {t->ramp.contour,t->ramp.first,0},turn)) return;
                const bool same=t->ramp.shape->lanes==source.shape->lanes && RampSteps(*t->ramp.shape)==steps &&
                    action.SameApproach(shape.lowerLanding-shape.upperLanding,foot(t)-top(t),turn);
                if (!same && (aligned || !allowFit || shape.turn)) return;
                const int gap=std::max(distance(a,top(t)),distance(b,foot(t)));
                if ((same && !aligned) || gap<error || (gap==error &&
                    std::tie(t->trailCost,t->score)<std::tie(best->trailCost,best->score))) {
                    error=gap;
                    best=t;
                    aligned=same;
                }
            };
            const auto& choices=list->second;
            const auto mid=std::ranges::lower_bound(choices,a.x,{},across);
            for (auto it=mid;it!=choices.end() && (!aligned || across(*it)-a.x<=error);++it) assess(*it);
            for (auto it=mid;it!=choices.begin() && (!aligned || a.x-across(*(it-1))<=error);) assess(*--it);
            if (!best) break;
            group.members.push_back(best);
            memberBoxes.push_back(spaceOf(best).first);
            stampCells(best,memberCells);
            group.unmatched+=!aligned;
            group.error=std::max(group.error,error);
        }
        if (int(group.members.size())!=period || peers.at(owner)!=source.contour) continue;
        auto key=group.members;
        std::ranges::sort(key);
        if (!highway && !seen.insert(std::move(key)).second) continue;
        if (shape.turn) group.cornerWidth=PreferredRampWidth;
        for (const auto* member : group.members) {
            if (group.cornerWidth)
                group.cornerWidth=LongRamp(member->ramp) ? 0 : std::min(group.cornerWidth,RampWidth(member->ramp));
            group.trailCost.first=std::max(group.trailCost.first,member->trailCost);
            group.trailCost.second+=member->trailCost;
            group.crowdsCut+=member->crowdsCut;
            group.changes|=member->changesNeighbour;
            group.secondary+=!member->sharesMainFloor;
            group.combined+=member->score;
            group.access.Include(member->access);
        }
        result.push_back(std::move(group));
    }
    std::ranges::stable_sort(result,{},[](const SeatFamily& g) {
        // A local depth estimate must not demote a proven short walk
        // into the destination itself. Still avoid an obstructed exit.
        return std::tuple{g.crowdsCut,g.unmatched,g.secondary,g.Miss(),g.access.rank,!g.FavorsCorner(),g.trailCost,g.error,g.changes,g.combined};
    });
    return result;
}

bool WideConnector(const RampPlacement& ramp)
{
    return ramp.shape->lanes>PreferredRampWidth;
}

// The survey and the assignment must agree on what the confirmed ramps
// already own. The survey has only pinned seats. Assignment adds and
// withdraws unpinned seats in stack order, none of which share cells.
// A surveyed deck is still movable. Keep at least one of its dry
// landing cells on the same principal floor while assigning ramps.
// The floor and footprint may change. No path to it is reserved.
struct BankWalk {
    const FixturePlanes::Part* landing;
    Point interior;
    bool Kept(const HeightField& ground,const LandRegions& land,const LandInterior& floors,WalkRegions& walks) const
    {
        const int id=land.At(ground,interior);
        if (id<0 || ground.Level(interior)!=landing->datum) return false;
        return std::ranges::any_of(landing->footprint,[&](Point p) {
            return land.At(ground,p)==id && walks.Connected(p,floors.landmarks[id]);
        });
    }
};

// These limits apply to the assigned ramps on the whole map. The
// number of lanes and the length of the displaced arc are independent.
struct RampWidths {
    int wide=0,veryWide=0;
    void Add(const RampPlacement& ramp,int sign=1) {
        if (ramp.shape->course==RampShape::Course::Standard) wide+=sign*WideConnector(ramp);
        veryWide+=sign*AutomaticVeryWide(ramp);
    }
    bool Fits() const {return wide<=1 && veryWide<=MaximumVeryWideRamps;}
    bool Admits(const SeatFamily& family) const {
        auto used=*this;
        for (const auto* seat:family.members) used.Add(seat->ramp);
        return used.Fits();
    }
    auto operator<=>(const RampWidths&) const = default;
};

struct RampClaims : RampWidths {
    std::span<const BankWalk> banks;
    std::vector<bool> occupied,frames;
    std::vector<std::vector<PlannedRamp>> byContour;

    RampClaims(std::size_t cells,std::size_t curves,std::span<const BankWalk> mouths={})
        : banks(mouths),occupied(cells),frames(cells),byContour(curves) {}

    bool KeepsFloorLinks(const MapDomain& map,const LandRegions& fitted,std::span<const PlannedRamp> proposed) const
    {
        std::set<Point> covered;
        for (const auto& ramp:proposed) for (const auto& f:ramp.shape->frames)
            covered.insert(ramp.origin+f.offset);
        return RetainsFloorLinks(map,fitted.labels,frames,covered,MinimumConnectedRegionArea);
    }

    bool KeepsBanks(const HeightField& ground,const LandRegions& land,const LandInterior& floors,WalkRegions& walks) const
    {
        return std::ranges::all_of(banks,[&](const auto& bank){return bank.Kept(ground,land,floors,walks);});
    }

    bool Disjoint(const PlannedRamp& ramp,const Contour& contour) const
    {
        return std::ranges::all_of(byContour[ramp.contour],[&](const auto& other) {
            return DisjointCuts(ramp,other,contour);
        });
    }

    bool Fits(const HeightField& ground,const Contour& contour,const PlannedRamp& ramp) const
    {
        auto used=static_cast<const RampWidths&>(*this);
        used.Add(ramp);
        if (!used.Fits()) return false;
        if (!Disjoint(ramp,contour)) return false;
        if (!ramp.pathNode)
            return VisitRampFootprint(ground,ramp,[&](Point at) { return !occupied[ground.Index(at)]; });
        // Only confirmed path cuts may meet on a common flat landing.
        // A frame may never overlap another frame or a landing.
        for (const auto& frame : ramp.shape->frames) {
            const auto at=ramp.origin+frame.offset;
            if (ground.Contains(at) && occupied[ground.Index(at)]) return false;
        }
        for (auto offset : {ramp.shape->upperLanding,ramp.shape->lowerLanding}) {
            const auto at=ramp.origin+offset;
            if (!ground.Contains(at) || !occupied[ground.Index(at)]) continue;
            if (frames[ground.Index(at)] ||
                ground.Level(at)!=ramp.datum+(offset==ramp.shape->upperLanding ? 4 : 0)) return false;
        }
        return true;
    }

    void Mark(const HeightField& ground,const PlannedRamp& ramp,bool placed,WalkRegions* joint=nullptr)
    {
        VisitRampFootprint(ground,ramp,[&](Point at) { occupied[ground.Index(at)]=placed; return true; });
        for (const auto& frame : ramp.shape->frames) {
            const auto p=ramp.origin+frame.offset;
            if (!ground.Contains(p)) continue;
            frames[ground.Index(p)]=placed;
            if (joint) joint->Invalidate(p);
        }
        if (placed) byContour[ramp.contour].push_back(ramp);
        else byContour[ramp.contour].pop_back();
        Add(ramp,placed ? 1 : -1);
    }
};

struct Face { int first,last,outward; };

std::vector<Face> Faces(const Contour& contour)
{
    std::vector<Face> faces;
    const int count=static_cast<int>(contour.Edges().size());
    for (int i=0; i<count; ++i) {
        const auto outward=contour.Edges()[i].outward;
        if (faces.empty() || faces.back().outward!=outward) faces.push_back({i,i,outward});
        else faces.back().last=i;
    }
    if (contour.closed && faces.size()>1 && faces.front().outward==faces.back().outward) {
        faces.back().last=faces.front().last+count;
        faces.erase(faces.begin());
    }
    return faces;
}


std::vector<Point> RampGuide(const Contour& contour,int first,int last,Point start,Point stop)
{
    const int count=static_cast<int>(contour.Edges().size());
    const auto edge=[&](int i) -> const RimEdge& { return contour.Edges()[i%count]; };
    // A rounded right angle can have several single-cell steps. Use the
    // intersection of its two real wing axes if the intervening arc only
    // advances along those axes. StampOnRim still checks every original edge.
    const auto a=Direction[(edge(first).outward+1)%4],b=Direction[(edge(last).outward+1)%4];
    if (const auto legs=GridLegLengths(start,a,stop,b);legs && legs->first>=3 && legs->second>=3) {
        const auto span=edge(last).End()-edge(first).Start();
        if (std::abs(span.x)+std::abs(span.y)==last-first+1)
            return {start,start+Offset(a,legs->first),stop};
    }
    std::vector<Point> guide{start};
    for (int i=first+1; i<=last; ++i) {
        const auto& before=edge(i-1);
        const auto& after=edge(i);
        if (before.outward==after.outward) continue;
        const auto elbow=before.outward%2 ? Point{before.high.x,after.high.y} : Point{after.high.x,before.high.y};
        const auto delta=elbow-guide.back();
        if (std::abs(delta.x)+std::abs(delta.y)<3) return {};
        guide.push_back(elbow);
    }
    const auto delta=stop-guide.back();
    if (std::abs(delta.x)+std::abs(delta.y)<3) return {};
    guide.push_back(stop);
    return guide;
}

std::optional<Point> RampReference(const HeightField& ground)
{
    return ground.symmetry.Enabled() ? std::optional{ground.symmetry.center} : std::nullopt;
}

bool StampOnRim(const CliffRules& rules,const HeightField& ground,const Contour& contour,int first,int last,
    RampShape& shape,std::optional<Point>* conflict=nullptr)
{
    if (!FitRampSurface(ground,rules.CliffBacks(),contour.low,shape,{},{},RampReference(ground),conflict)) return false;
    std::set<Point> art,reserved(shape.reserve.begin(),shape.reserve.end());
    for (const auto& frame : shape.frames) art.insert(frame.offset);
    const int count=static_cast<int>(contour.Edges().size());
    for (int i=first; i<=last; ++i) {
        const auto& edge=contour.Edges()[i%count];
        if (!art.contains(edge.high) && !art.contains(edge.Low())) return false;
        reserved.insert(edge.high);
        reserved.insert(edge.Low());
    }
    shape.reserve.assign(reserved.begin(),reserved.end());
    return true;
}

void AddGraded(const CliffRules& rules,std::optional<RampShape> shape,std::vector<Candidate>& candidates,std::deque<RampShape>& storage,
    const HeightField& ground,const Contour& contour,const LandRegions& land,std::size_t id,int first,int last,int score)
{
    if (!shape || shape->lanes>MaximumConnectingRampWidth || !StampOnRim(rules,ground,contour,first,last,*shape)) return;
    const int count=static_cast<int>(contour.Edges().size());
    storage.push_back(std::move(*shape));
    const auto& built=storage.back();
    candidates.push_back({{{&built,{0,0},contour.low,CliffOutward(built.ports[0]),id,first%count,first%count+last-first}},
        land.labels[ground.Index(built.upperLanding)],land.labels[ground.Index(built.lowerLanding)],score});
}

void SurveyTurns(std::vector<Candidate>& candidates,std::deque<RampShape>& storage,const HeightField& ground,
    const std::vector<Contour>& contours,const CliffRules& rules,const LandRegions& land,int slopes,std::uint32_t seed,
    const std::vector<bool>& needsTurn,int familyWidth,int crossingWidth)
{
    const auto parallel=[&](CliffPort inlet,CliffPort outlet) {
        return ParallelRamp(rules,inlet,outlet,0.,{},RampGrade{0,0.,crossingWidth});
    };
    for (std::size_t id=0; id<contours.size(); ++id) {
        if (!slopes && !needsTurn[id]) continue;
        const auto& contour=contours[id];
        const int count=static_cast<int>(contour.Edges().size());
        const auto& edges=contour.Edges();
        const auto faces=Faces(contour);
        const int sides=static_cast<int>(faces.size());
        if (sides<2) continue;
        const auto face=[&](int i) {
            auto result=faces[i%sides];
            if (i>=sides) { result.first+=count; result.last+=count; }
            return result;
        };
        for (int a=0; a<sides; ++a) {
            const auto entry=face(a);
            // On a stepped wall the straight pieces can be too short
            // individually, while each supports one wing and its socket.
            // Use their actual ports. StampOnRim checks the whole intervening
            // arc and the native tread, including both landing levels.
            if (familyWidth && slopes) for (int first=entry.first+PortRoom;first<entry.last;++first) {
                const auto inlet=PortAtEdge(edges[first%count],true);
                for (int b=a+1;b<(contour.closed ? a+sides : sides);++b) {
                    const auto exit=face(b);
                    const int limit=first+ShortestRampArc+PreferredRampWidth-1;
                    if (exit.first>=limit) break;
                    if (exit.outward!=entry.outward) continue;
                    for (int last=exit.first+1;last<=std::min(limit,exit.last-PortRoom);++last) {
                        if (last-first>=count-10) break;
                        const auto outlet=PortAtEdge(edges[last%count],false);
                        const auto delta=outlet.cell-inlet.cell,tangent=Direction[outlet.facing];
                        const int lanes=delta.x*tangent.x+delta.y*tangent.y+1-ShortestRampArc;
                        if (lanes<2 || lanes>PreferredRampWidth) continue;
                        const int score=32*std::abs(lanes-familyWidth)+int((Rank(inlet.cell,seed)>>8)%32);
                        AddGraded(rules,parallel(inlet,outlet),candidates,storage,ground,contour,land,
                            id,first,last,score);
                    }
                }
            }
            constexpr int wing=ShortestRampArc/2;
            if (entry.last-entry.first<wing) continue;
            const auto rank=Rank(edges[(entry.first+1)%count].high,seed);
            int turn=0;
            for (int b=a+1; b<(contour.closed ? a+sides : sides); ++b) {
                const auto prior=face(b-1), exit=face(b);
                turn+=(exit.outward-prior.outward+4)%4==1 ? 1 : -1;
                if (exit.first-entry.last>MaximumRampRun || exit.first-entry.last>count-10 || std::abs(turn)>4) break;
                if (exit.last-exit.first<wing) continue;
                int first=entry.first+1,last=std::min(exit.last-1,exit.first+10);
                // Set out the wings from the bend. Anchoring one of them
                // at the far end of its entire face needlessly turned a
                // short corner into a very long wall replacement.
                const auto u=Direction[(entry.outward+1)%4],v=Direction[(exit.outward+1)%4];
                const auto legs=GridLegLengths(edges[entry.last%count].End(),u,edges[exit.first%count].Start(),v);
                if (std::abs(turn)==1 && legs && legs->first>=0 && legs->second>=0 &&
                    legs->first+legs->second==exit.first-entry.last-1) {
                    constexpr int reach=wing+PreferredRampWidth/2;
                    first=std::max(first,entry.last+1-reach+legs->first);
                    last=std::min(last,exit.first-1+reach-legs->second);
                    if (entry.last-first+1<wing || last-exit.first+1<wing) continue;
                } else if (entry.last-entry.first<5 || exit.last-exit.first<5 || exit.first-first>MaximumRampRun) continue;
                if (last-first>=count-10) continue;
                const auto inlet=PortAtEdge(edges[first%count],true);
                const auto outlet=PortAtEdge(edges[last%count],false);
                const int score=30-slopes-std::abs(turn)*5+static_cast<int>((rank>>8)%32);
                if (!turn) {
                    const auto cross=outlet.cell-inlet.cell;
                    const auto down=Direction[entry.outward];
                    if (cross.x*down.x+cross.y*down.y)
                        AddGraded(rules,parallel(inlet,outlet),candidates,storage,ground,contour,land,
                            id,first,last,score);
                    continue;
                }
                const auto guide=RampGuide(contour,first,last,inlet.cell+rules.Wing(inlet).center,
                    outlet.cell+rules.Wing(outlet).center);
                if (guide.empty()) continue;
                AddGraded(rules,GuidedRamp(rules,inlet,outlet,guide,turn),candidates,storage,ground,contour,land,
                    id,first,last,score);
            }
            // A full turn can return to its original face if a separate
            // stretch of wall still fits between the two native shoulders.
            if (contour.closed && slopes>=60 && count<=130 && entry.last-entry.first>=22 && rank%3==0) {
                const int start=entry.last-6, end=entry.first+6+count;
                const auto startPort=PortAtEdge(edges[start%count],true), endPort=PortAtEdge(edges[end%count],false);
                const auto course=RampGuide(contour,start,end,startPort.cell+rules.Wing(startPort).center,
                    endPort.cell+rules.Wing(endPort).center);
                if (course.empty()) continue;
                const int closing=(entry.outward-face(a+sides-1).outward+4)%4;
                int fullTurn=0;
                for (int i=a+1; i<a+sides; ++i)
                    fullTurn+=(face(i).outward-face(i-1).outward+4)%4==1 ? 1 : -1;
                fullTurn+=closing==1 ? 1 : -1;
                if (std::abs(fullTurn)==4)
                    AddGraded(rules,GuidedRamp(rules,startPort,endPort,course,fullTurn),candidates,storage,
                        ground,contour,land,id,start,end,16-slopes+static_cast<int>((rank>>8)%32));
            }
        }
    }
}

// A lower lip that straddles the next cliff pushes its ordinary
// return into the ramp. Check the full width, not just the walk cell.
bool StraddlesDrop(const HeightField& ground,const RampPlacement& r)
{
    if (!r.datum || r.shape->passage) return false;
    const auto landing=r.origin+r.shape->lowerLanding;
    const auto across=Direction[(r.outward+1)%4];
    const auto delta=r.origin+r.shape->ports[0].cell-landing;
    const int offset=delta.x*across.x+delta.y*across.y;
    for (int i=0; i<Span(*r.shape); ++i) {
        const int z=ground.Level(landing+Offset(across,offset+i));
        if (z!=HeightField::Outside && z<r.datum) return true;
    }
    return false;
}

// A playable edge clips the turning space just as a cut in the
// floor does. The projected playable domain at a fixed level is
// convex, so its four corners suffice. This is only a preference.
bool ClippedApproach(const MapDomain& map,const RampPlacement& ramp)
{
    const auto clipped=[&](Point landing,int level) {
        for (int dy : {-CliffPortApproach,CliffPortApproach})
            for (int dx : {-CliffPortApproach,CliffPortApproach})
                if (!map.InsideLocalSize(ramp.origin+landing+Point{dx,dy},level)) return true;
        return false;
    };
    return clipped(ramp.shape->lowerLanding,ramp.datum)
        || clipped(ramp.shape->upperLanding,ramp.datum+4);
}

// A nearby fixed socket still needs room for its return. The flat
// landing cannot double as a cliff frame, even on a moved ramp.
// The survey can project many intervals onto the same landing. Spread
// the Chebyshev distance penalty from the fixed cells once per survey.
class LandingClearance {
    std::set<Point> turns_;
    Envelope bounds_;
    int stride_=0;
    std::vector<unsigned char> cost_;

    int Index(Point p) const { return (p.y-bounds_.lo.y)*stride_+p.x-bounds_.lo.x; }
    int At(Point p) const {
        return bounds_.Meets({p,p}) ? cost_[Index(p)] : 0;
    }
public:
    explicit LandingClearance(const FixedSpace& held)
        : turns_(held.room.ApronEnvelope(CliffPortApproach)) {
        if (held.body.empty()) return;
        const auto upper=held.room.upper.Cells();
        for (auto p:held.body) bounds_.Add(p);
        for (auto [p,z]:upper) bounds_.Add(p);
        constexpr Point margin{CliffPortApproach,CliffPortApproach};
        bounds_.lo=bounds_.lo-margin;
        bounds_.hi=bounds_.hi+margin;
        stride_=bounds_.hi.x-bounds_.lo.x+1;
        cost_.resize(stride_*(bounds_.hi.y-bounds_.lo.y+1));
        const auto add=[&](Point p) {
            for (int y=-CliffPortApproach;y<=CliffPortApproach;++y)
                for (int x=-CliffPortApproach;x<=CliffPortApproach;++x) {
                    auto& at=cost_[Index(p+Point{x,y})];
                    at=static_cast<unsigned char>(std::max<int>(at,CliffPortApproach+1-std::max(std::abs(x),std::abs(y))));
                }
        };
        for (auto p:held.body) add(p);
        for (auto [p,z]:upper) add(p);
    }
    int Penalty(const RampPlacement& r) const {
        const int mouths=std::max(At(r.origin+r.shape->lowerLanding),At(r.origin+r.shape->upperLanding));
        // The full wing can squeeze a turning arm even when both
        // landings are clear. This only ranks otherwise legal seats.
        const bool pinches=!turns_.empty() && std::ranges::any_of(r.shape->frames,[&](const auto& f){
            return turns_.contains(r.origin+f.offset);
        });
        return 64*(mouths+int(pinches));
    }
};

struct RampSurvey {
    std::deque<RampShape> shapes;
    std::vector<Candidate> candidates;
    std::vector<bool> cuts;

    const std::vector<bool>& Cuts(const HeightField& ground,const LandRegions& land)
    {
        if (cuts.empty()) cuts=MainFloorCuts(ground,land.labels,land.area,MinimumConnectedRegionArea);
        return cuts;
    }
};

// A landing may reach the main floor even when the next socket takes
// the only cell between two playable lobes of that floor. That seat is
// not proof of a natural crossing. Keep it in the assignment domain,
// but let the existing opening survey fit a less intrusive approach.
bool SplitsFloorAtPort(const MapDomain& map,const std::vector<bool>& cuts,const RampPlacement& ramp)
{
    for (auto port : RampConnection(ramp).ports) {
        const auto contact=Across(port).cell;
        if (map.Contains(contact) && cuts[map.Index(contact)]) return true;
    }
    return false;
}

bool FitsSurvey(const HeightField& ground,std::span<const Contour> contours,const FixedSpace& held,const Candidate& seat)
{
    if (StraddlesDrop(ground,seat.ramp)) return false;
    const auto space=RampFrames(seat.ramp);
    return held.AllowsApproaches(space) && PreservesEnclosedFaces(contours,seat.ramp.contour,space)
        && LeavesOrdinaryArcs(contours[seat.ramp.contour],{seat.ramp.first,seat.ramp.last},space);
}

template<class Visitor>
void VisitStraightSeats(std::span<const Contour> contours,Visitor visit)
{
    for (std::size_t id=0; id<contours.size(); ++id) {
        const auto& contour=contours[id];
        const auto& edges=contour.Edges();
        const int count=static_cast<int>(edges.size());
        for (int begin=0; begin<count;) {
            const auto outward=edges[begin].outward;
            int end=begin+1;
            while (end<count && outward==edges[end].outward) ++end;
            for (int first=begin+PortRoom; first<end-PortRoom; ++first) {
                visit(contour,id,edges,outward,first,end-PortRoom);
            }
            begin=end;
        }
    }
}

bool InLandingDistrict(const MapSymmetry& action,int id,const RampPlacement& ramp)
{
    if (id<0 || !action.fronts[id].approachRadius) return true;
    const auto& face=action.fronts[id];
    const auto d=ramp.origin+(face.hill ? ramp.shape->upperLanding : ramp.shape->lowerLanding)-face.goal;
    return std::hypot(d.x,d.y)<=face.approachRadius;
}

std::vector<Candidate> Survey(const HeightField& ground,const std::vector<Contour>& contours,
    const CliffRules& rules,const LandRegions& land,int connectivity,int slopes,std::uint32_t seed,
    const std::vector<bool>& shoreLocks,std::deque<RampShape>& storage,const FixedSpace& held,
    const CurveRegionValues& wet,bool preferTrail)
{
    std::vector<Candidate> candidates;
    VisitStraightSeats(contours,[&](const Contour& contour,std::size_t id,const auto& edges,int outward,int first,int limit) {
        const auto rank=Rank(edges[first].high,seed);
        const int desiredLanes=2+static_cast<int>(rank%static_cast<unsigned>(1+7*slopes/100));
        for (const auto& ramp : rules.Ramps(outward)) {
            const int last=first+Span(ramp)-1;
            if (last>=limit) continue;
            const auto origin=edges[first].high-ramp.ports[0].cell;
            const PlannedRamp placed{{&ramp,origin,contour.low,outward,id,first,last}};
            const auto upper=origin+ramp.upperLanding, lower=origin+ramp.lowerLanding;
            if (!ground.Contains(upper) || !ground.Contains(lower)
                || ground.Level(upper)!=placed.datum+4 || ground.Level(lower)!=placed.datum) continue;
            candidates.push_back({placed,land.labels[ground.Index(upper)],land.labels[ground.Index(lower)],
                32*std::abs(desiredLanes-ramp.lanes)+static_cast<int>((rank>>8)%32)});
        }
        const int room=limit-first-6;
        if (slopes>0 && room>=3 && rank%4==0) {
            const int lanes=3+static_cast<int>((rank>>14)%static_cast<unsigned>(room-2));
            if (lanes>PreferredRampWidth) return;
            const int last=first+lanes+5;
            const auto inlet=PortAtEdge(edges[first],true), outlet=PortAtEdge(edges[last],false);
            AddGraded(rules,ParallelRamp(rules,inlet,outlet),candidates,storage,ground,contour,land,
                id,first,last,12-slopes/2+static_cast<int>((rank>>8)%32));
        }
    });
    const auto fronts=ground.symmetry.Fronts(contours);
    const auto flooded=[&](const Candidate& seat) {
        return !InLandingDistrict(ground.symmetry,fronts[seat.ramp.contour],seat.ramp)
            || !DryRampFootprint(ground,wet,seat.ramp);
    };
    std::erase_if(candidates,flooded);
    std::vector<bool> needsTurn(contours.size());
    if (!slopes && Connectivity::Main(connectivity)) {
        std::set<std::pair<int,int>> straightAccess;
        for (const auto& candidate : candidates) {
            if (candidate.upperRegion<0 || candidate.lowerRegion<0 || !RampWalkInsideLocalSize(ground,candidate.ramp)) continue;
            if (!VisitApproach(ground,candidate.ramp,[&](Point at) { return shoreLocks.empty() || !shoreLocks[ground.Index(at)]; })) continue;
            if (!straightAccess.contains({candidate.upperRegion,candidate.lowerRegion}) && FitsSurvey(ground,contours,held,candidate))
                straightAccess.emplace(candidate.upperRegion,candidate.lowerRegion);
        }
        for (const auto& [pair,id] : MainCliffPairs(ground,land,contours))
            if (!straightAccess.contains(pair)) needsTurn[id]=true;
    }
    const auto straight=candidates.size();
    SurveyTurns(candidates,storage,ground,contours,rules,land,slopes,seed,needsTurn,
        FamilyLaneTarget(ground,connectivity,slopes),preferTrail ? TrailRowWidth : 0);
    candidates.erase(std::remove_if(candidates.begin()+straight,candidates.end(),flooded),candidates.end());
    return candidates;
}

// The connectivity pass only needs one viable seat per disconnected
// pair. Rank every alternative once, on the layout that will be used.
void RankSeats(const HeightField& ground,const std::vector<Contour>& contours,
    const FixedSpace& held,const LandingClearance& landingRoom,std::vector<Candidate>& candidates)
{
    std::erase_if(candidates,[&](const Candidate& seat){ return !FitsSurvey(ground,contours,held,seat); });
    // Index directed incidence, not distance to another height. Covering
    // BOTH cells of an unrelated edge would force that arc to move. Such
    // a seat remains available if the region has no independent access.
    struct Incidence { std::size_t owner; Point other; int next; };
    std::vector<Incidence> edges;
    std::vector<int> head(ground.Extent()*ground.Extent(),-1);
    for (std::size_t id=0;id<contours.size();++id) for (const auto& e : contours[id].Edges()) {
        if (!e.InMap(ground)) continue;
        auto& at=head[ground.Index(e.high)];
        edges.push_back({id,e.Low(),at});
        at=int(edges.size())-1;
    }
    for (auto& candidate : candidates) {
        const auto& ramp=candidate.ramp;
        const auto& frames=ramp.shape->frames;
        candidate.changesNeighbour=std::ranges::any_of(frames,[&](const RampFrame& frame) {
            const auto at=ramp.origin+frame.offset;
            if (!ground.Contains(at)) return false;
            for (int i=head[ground.Index(at)];i>=0;i=edges[i].next) {
                if (edges[i].owner!=ramp.contour &&
                    std::ranges::find(frames,edges[i].other-ramp.origin,&RampFrame::offset)!=frames.end()) return true;
            }
            return false;
        });
        // A flat landing on the low cell of another wall leaves
        // no row for that wall's return. Prefer an independent landing
        // before spending a secondary entrance on a busy frontage.
        const auto borders=[&](Point p) {
            for (auto d:Direction) if (ground.Contains(p+d))
                for (int i=head[ground.Index(p+d)];i>=0;i=edges[i].next)
                    if (edges[i].owner!=ramp.contour && edges[i].other==p) return true;
            return false;
        };
        candidate.changesNeighbour|=borders(ramp.origin+ramp.shape->upperLanding) ||
            borders(ramp.origin+ramp.shape->lowerLanding);
        const auto& course=contours[ramp.contour];
        const int count=static_cast<int>(course.Edges().size());
        const auto approachPenalty=[&](int end,int station,int direction) {
            const int facing=course.Edges()[station%count].outward;
            int clear=0;
            for (int offset=1; offset<=CliffPortApproach+1; ++offset) {
                const int next=station+offset*direction;
                if (!course.closed && (next<0 || next>=count)) break;
                if (course.Edges()[(next+count)%count].outward!=facing) break;
                ++clear;
            }
            const auto port=At(ramp.shape->ports[end],ramp.origin);
            const auto along=Direction[port.facing],normal=Direction[facing];
            for (int offset=1; offset<=CliffPortApproach+1; ++offset)
                for (int across=-CliffPortApproach-1; across<=CliffPortApproach+1; ++across) {
                    const auto at=port.cell+Offset(along,offset)+Offset(normal,across);
                    const int level=ground.Level(at);
                    if (level!=HeightField::Outside && (level<ramp.datum || level>ramp.datum+4))
                        return 24*(CliffPortApproach+1-clear)+8*(CliffPortApproach+2-offset);
                }
            return 0;
        };
        candidate.score+=approachPenalty(0,ramp.first,-1)+approachPenalty(1,ramp.last,1);
        candidate.score+=landingRoom.Penalty(ramp);
        // The lower landing of an upper-tier ramp must leave
        // the next cliff enough space for its ordinary return.
        if (ramp.datum>0) {
            const auto landing=ramp.origin+ramp.shape->lowerLanding;
            constexpr int margin=CliffPortApproach+2;
            int room=margin+1;
            for (int dy=-margin;dy<=margin;++dy) for (int dx=-margin;dx<=margin;++dx) {
                const int z=ground.Level(landing+Point{dx,dy});
                if (z!=HeightField::Outside && z<ramp.datum) room=std::min(room,std::max(std::abs(dx),std::abs(dy)));
            }
            candidate.closeToLowerCliff=room<=margin;
            candidate.score+=48*(margin+1-room);
        }
    }
    std::stable_sort(candidates.begin(),candidates.end(),[](const Candidate& a,const Candidate& b) {
        return std::tuple{a.ramp.shape->lanes>PreferredRampWidth,a.changesNeighbour,a.score}
            <std::tuple{b.ramp.shape->lanes>PreferredRampWidth,b.changesNeighbour,b.score};
    });
}
}

std::vector<HighwayGrade> HighwayGrades(const HeightField& map,std::span<const Contour> rims,
    const CurveRegionValues& wet,const CliffRules& rules)
{
    const auto& held=map.fixtures.Established();
    std::vector<Candidate> candidates;
    VisitStraightSeats(rims,[&](const Contour& rim,std::size_t id,const auto& edges,int out,int first,int limit) {
        if (rim.waterRegion) return;
        const auto& grade=rules.PathRamp(BoundaryFamily::Highway,out);
        const auto& plain=rules.Ramps(out).at(grade.lanes);
        const int last=first+Span(plain)-1;
        if (last>=limit) return;
        const auto origin=edges[first].high-plain.ports[0].cell;
        const PlannedRamp slope{{&plain,origin,rim.low,out,id,first,last}};
        // Both uses need the unmodified shelf, including the two wall
        // approaches. They must not require a later change of incidence.
        if (!VisitApproach(slope,[&](Point p) {
            if (!map.Contains(p) || held.Blocks(p) || (!wet.empty() && wet[map.Index(p)])) return false;
            const auto v=p-edges[first].high,d=Direction[out];
            return map.Level(p)==rim.low+(v.x*d.x+v.y*d.y<=0 ? 4 : 0);
        }) || !RampWalkInsideLocalSize(map,slope)) return;
        Candidate option{slope};
        if (FitsSurvey(map,rims,held,option)) candidates.push_back(option);
    });
    std::vector<const Candidate*> seats;
    for (auto& c : candidates) seats.push_back(&c);
    std::vector<HighwayGrade> result;
    for (const auto& family : RampFamilies(map,rims,seats,&rules)) {
        if (family.Miss()) continue;
        HighwayGrade group;
        for (auto* member : family.members) {
            auto ramp=member->ramp;
            if (group.ramps.empty()) {
                ramp.shape=&rules.PathRamp(BoundaryFamily::Highway,ramp.outward);
                if (!RampWalkInsideLocalSize(map,ramp)) break;
            }
            const auto space=ramp.Space();
            if (group.space.PlacementConflict(map,space) || held.PlacementConflict(map,space)) break;
            group.space.Add(space);
            group.ramps.push_back(ramp);
        }
        if (group.ramps.size()==family.members.size()) result.push_back(std::move(group));
    }
    return result;
}

int RampWidth(const RampPlacement& ramp)
{
    // A winding ramp can have zero extra lanes but replace a long stretch
    // of wall. Measure its arc as well as its transverse width.
    return std::max(ramp.shape->lanes,ramp.last-ramp.first+1-ShortestRampArc);
}

namespace
{
LandRegions PlayableLand(const HeightField& ground,const CurveRegionValues& wet)
{
    return LabelLand(ground,[&](Point at) {
        const int level=ground.Level(at);
        if (!ground.InsideLocalSize(at,level) || (!wet.empty() && wet[ground.Index(at)])) return HeightField::Outside;
        return level;
    });
}

static std::vector<BankWalk> SurveyBankWalks(const HeightField& ground,const CurveRegionValues& wet,
    std::span<const PlannedRamp> fixed,const FixturePlanes& banks)
{
    std::vector<BankWalk> result;
    if (banks.Parts().empty()) return result;
    const auto land=PlayableLand(ground,wet);
    const auto floors=SurveyLandInterior(ground,land,fixed,false);
    std::vector<bool> occupied(land.labels.size());
    for (const auto& ramp:fixed) for (const auto& frame:ramp.shape->frames) {
        const auto p=ramp.origin+frame.offset;
        if (ground.Contains(p)) occupied[ground.Index(p)]=true;
    }
    WalkRegions walks(ground);
    walks.Refresh(ground,land.labels,occupied);
    for (const auto& row:banks.Parts()) for (const auto p:row.footprint) {
        const int id=land.At(ground,p);
        if (id<0 || land.area[id]<MinimumConnectedRegionArea || ground.Level(p)!=row.datum) continue;
        if (walks.Connected(p,floors.landmarks[id])) {
            result.push_back({&row,floors.landmarks[id]});
            break;
        }
    }
    return result;
}

class LandingWalks {
public:
    LandingWalks(const HeightField& ground,const LandRegions& land,const LandInterior& interior)
        : ground_(ground),land_(land),interior_(interior),frames_(land.labels.size()),visited_(land.labels.size()),
          parent_(land.labels.size()),walkParent_(land.labels.size())
    {
        for (std::size_t id=0; id<land_.area.size(); ++id) {
            if (land_.area[id]<MinimumConnectedRegionArea) continue;
            const auto root=interior_.landmarks[id];
            parent_[ground_.Index(root)]=root;
            queue_.assign(1,root);
            for (std::size_t i=0; i<queue_.size(); ++i) for (const auto direction : Direction) {
                const auto next=queue_[i]+direction;
                if (!ground_.Contains(next)) continue;
                const auto index=ground_.Index(next);
                if (land_.labels[index]!=static_cast<int>(id) || parent_[index]) continue;
                parent_[index]=queue_[i];
                queue_.push_back(next);
            }
        }
    }

    bool KeepsWalks(const RampPlacement& ramp,int upper,int lower)
    {
        ++footprintTest_;
        for (const auto& frame : ramp.shape->frames) {
            const auto at=ramp.origin+frame.offset;
            if (!ground_.Contains(at)) continue;
            frames_[ground_.Index(at)]=footprintTest_;
        }
        return Reaches(ramp.origin+ramp.shape->upperLanding,upper)
            && Reaches(ramp.origin+ramp.shape->lowerLanding,lower);
    }

private:
    bool Reaches(Point start,int region)
    {
        if (region<0) return false;
        if (land_.area[region]<MinimumConnectedRegionArea) return true;
        const auto target=interior_.landmarks[region];
        const auto free=[&](Point at) {
            if (!ground_.Contains(at)) return false;
            const auto index=ground_.Index(at);
            return land_.labels[index]==region && frames_[index]!=footprintTest_;
        };
        if (!free(start) || !free(target)) return false;
        for (auto at=start; free(at) && parent_[ground_.Index(at)]; at=*parent_[ground_.Index(at)])
            if (at==target) return true;
        ++walkTest_;
        queue_.assign(1,start);
        visited_[ground_.Index(start)]=walkTest_;
        for (std::size_t i=0; i<queue_.size(); ++i) for (const auto direction : Direction) {
            const auto near=queue_[i]+direction;
            if (!free(near)) continue;
            if (near==target) {
                // Keep the alternate route as a witness for later footprints.
                // All its parents are updated back to the same region root.
                auto next=target;
                auto at=queue_[i];
                for (;;) {
                    parent_[ground_.Index(at)]=next;
                    if (at==start) break;
                    next=at;
                    at=walkParent_[ground_.Index(at)];
                }
                return true;
            }
            auto& mark=visited_[ground_.Index(near)];
            if (mark==walkTest_) continue;
            mark=walkTest_;
            walkParent_[ground_.Index(near)]=queue_[i];
            queue_.push_back(near);
        }
        return false;
    }

    const HeightField& ground_;
    const LandRegions& land_;
    const LandInterior& interior_;
    std::vector<unsigned> frames_,visited_;
    std::vector<std::optional<Point>> parent_;
    std::vector<Point> walkParent_,queue_;
    unsigned footprintTest_=0,walkTest_=0;
};

// On a descending ring the two landings can both reach their floor
// while the inserted wall cuts its last way around the centre. Test
// each intermediate floor with the whole proposed family in place.
static bool KeepsTerraceCircuits(const HeightField& ground,const CurveRegionValues& wet,
    std::span<const PlannedRamp> ramps)
{
    const int depth=ground.symmetry.descentLevels;
    if (depth<2) return true;
    const std::vector<RampPlacement> active(ramps.begin(),ramps.end());
    const LocalWalkGraph graph(ground,wet,active);
    std::vector<int> path;
    for (int z=4;z<4*depth;z+=4)
        if (!graph.TerraceCircuit(z,path)) return false;
    return true;
}

static bool KeepsLandingWalks(const HeightField& ground,const LandRegions& land,const LandInterior& interior,
    WalkRegions& joint,const RampClaims& claims,std::span<const PlannedRamp> ramps,
    const std::function<bool(Point,Point)>& alongRoad={})
{
    joint.Refresh(ground,land.labels,claims.frames);
    if (!claims.KeepsBanks(ground,land,interior,joint)) return false;
    const auto reaches=[&](Point at,int id,bool fixedRoad) {
        if (id<0) return false;
        const auto goal=interior.landmarks[id];
        return land.area[id]<MinimumConnectedRegionArea || joint.Connected(at,goal) ||
            (fixedRoad && alongRoad && alongRoad(at,goal));
    };
    return std::ranges::all_of(ramps,[&](const PlannedRamp& ramp) {
        const auto high=ramp.origin+ramp.shape->upperLanding,low=ramp.origin+ramp.shape->lowerLanding;
        const int upper=land.At(ground,high),lower=land.At(ground,low);
        if (ramp.pathNode && (upper<0 || lower<0)) return true; // not a local access edge
        return reaches(high,upper,ramp.pathNode.has_value()) && reaches(low,lower,ramp.pathNode.has_value());
    });
}

using AccessSeat=std::pair<std::pair<int,int>,std::size_t>;

// Resolve each authored destination against the current dry faces. A parcel
// spanning a cliff needs access to one usable shelf, not to every fringe.
// Carry the request down through intermediate terraces as well.
std::set<int> DestinationFloors(const HeightField& ground,const LandRegions& land,
    const std::vector<Contour>& contours,std::span<const std::span<const Point>> parcels)
{
    std::set<int> result;
    if (parcels.empty()) return result;
    std::map<int,int> below;
    for (const auto& [pair,id]:MainCliffPairs(ground,land,contours,1)) {
        const auto [hi,lo]=pair;
        if (!below.contains(hi) || land.area[lo]>land.area[below.at(hi)]) below[hi]=lo;
    }
    for (auto parcel:parcels) {
        std::map<int,int> votes;
        for (auto p:parcel) if (const int id=land.At(ground,p);id>=0) ++votes[id];
        if (votes.empty()) continue;
        int id=std::ranges::max_element(votes,{},[](auto entry){return entry.second;})->first;
        while (below.contains(id) && result.insert(id).second) id=below.at(id);
    }
    return result;
}

struct EntranceRequests {
    std::span<const std::span<const Point>> parcels;
    int fittedDescents=0;
    std::optional<AccessSeat> first;
    // An existing family identifies the two floors of each member and
    // their cyclic order, independently of subsequent rim reindexing.
    std::vector<std::size_t> additional;
};

RampPlan PlanRampsOnLayout(const HeightField& ground,const std::vector<Contour>& contours,
    const CliffRules& rules,int connectivity,int slopes,std::uint32_t seed,const std::vector<bool>& waterReserve,
    const CurveRegionValues& wet,std::span<const PlannedRamp> pinned,const FixedSpace& held,bool preferTrail,
    std::optional<RampSurvey>& survey,EntranceRequests& requests,const PathBridges* bridges,
    std::span<const BankWalk> banks)
{
    RampPlan plan;
    plan.preserveLongRampAllocation=true;
    plan.preferTrail=preferTrail;
    const auto keepPinned=[&] { plan.ramps.assign(pinned.begin(),pinned.end()); };
    if (!connectivity || contours.empty()) { keepPinned(); return plan; }
    const auto land=PlayableLand(ground,wet);
    if (land.trunk<0) { keepPinned(); return plan; }
    if (!survey) {
        survey.emplace();
        survey->candidates=Survey(ground,contours,rules,land,connectivity,slopes,seed,waterReserve,survey->shapes,held,wet,preferTrail);
    }
    // Transfer the backing shapes without invalidating candidate pointers.
    plan.gradedShapes.swap(survey->shapes);
    auto& candidates=survey->candidates;
    const LandingClearance landingRoom(held);
    RankSeats(ground,contours,held,landingRoom,candidates);
    const auto fronts=ground.symmetry.Fronts(contours);
    std::map<std::pair<int,int>,int> clippedSeats;
    std::erase_if(candidates,[&](const Candidate& candidate) {
        if (candidate.upperRegion<0 || candidate.lowerRegion<0) return true;
        if (RampWalkInsideLocalSize(ground,candidate.ramp)) return false;
        ++clippedSeats[{candidate.upperRegion,candidate.lowerRegion}];
        return true;
    });
    if (preferTrail) {
        // Adjacent seats inspect many of the same level cells. Share
        // their distances only while this layout and its fixtures stand.
        std::vector<int> gaps(land.labels.size(),-1);
        for (auto& c : candidates) {
            const auto open=[&](Point p,int z) {
                return land.At(ground,p)==(z ? c.upperRegion : c.lowerRegion) &&
                    (waterReserve.empty() || !waterReserve[ground.Index(p)]) && !held.Blocks(p);
            };
            c.trailCost=SurveyTrailExits(rules,c.ramp,open,[&](Point p,int z) {
                auto& gap=gaps[ground.Index(p)];
                if (gap<0) gap=TrailShoulder(p,z,open);
                return gap;
            }).cost;
        }
    }
    std::vector<bool> canHostLong(contours.size());
    for (const auto& candidate : candidates) if (LongRamp(candidate.ramp)) canHostLong[candidate.ramp.contour]=true;
    int fullLongAllowance=0;
    for (std::size_t id=0; id<contours.size(); ++id) if (canHostLong[id])
        fullLongAllowance+=static_cast<int>((contours[id].Edges().size()+49)/50);
    const int longProgress=std::max(0,connectivity-50);
    const int longAllowance=2*fullLongAllowance*longProgress*longProgress/(5*2500);
    const int requiredAllowance=longAllowance;
    RampClaims claims(land.labels.size(),contours.size(),banks);
    std::optional<WalkRegions> joint;
    RampApproaches selectedFrames;
    int longUsed=0, longLimit=requiredAllowance;
    const auto fits=[&](const PlannedRamp& ramp,bool required=false) {
        if (!required && LongRamp(ramp) && longUsed>=longLimit) return false;
        if (!claims.Fits(ground,contours[ramp.contour],ramp)) return false;
        // A bound passage already owns and has checked its approach. Its
        // own road claims must still exclude every other candidate.
        if (ramp.pathNode) return true;
        if (!selectedFrames.Fits(ramp)) return false;
        return VisitApproach(ground,ramp,[&](Point at) {
            return waterReserve.empty() || !waterReserve[ground.Index(at)];
        });
    };
    const auto take=[&](const PlannedRamp& ramp,bool required=false) {
        if (!fits(ramp,required)) return false;
        claims.Mark(ground,ramp,true,joint ? &*joint : nullptr);
        if (plan.ramps.size()>=pinned.size()) selectedFrames.Add(ramp);
        plan.ramps.push_back(ramp);
        longUsed+=LongRamp(ramp);
        return true;
    };
    const auto release=[&]() {
        const auto& ramp=plan.ramps.back();
        claims.Mark(ground,ramp,false,joint ? &*joint : nullptr);
        longUsed-=LongRamp(ramp);
        selectedFrames.Pop();
        plan.ramps.pop_back();
    };

    const auto rankApproaches=[&](const LandInterior& interior) {
        // Compare candidates against the uncut playable floors. The
        // declared socket may turn immediately, so a threatened passage
        // changes only priority. Exact acceptance uses the eventual chain.
        const auto& cuts=survey->Cuts(ground,land);
        const auto crowdsCut=[&](const RampPlacement& ramp) {
            const auto near=[&](Point at){ return ground.Contains(at) && cuts[ground.Index(at)]; };
            for (auto port : RampConnection(ramp).ports) {
                auto edge=ApproachEdge(port,1);
                if (near(edge.high) || near(edge.Low())) return true;
            }
            return std::ranges::any_of(ramp.shape->frames,[&](const auto& f) { return near(ramp.origin+f.offset); });
        };
        const auto sharesMainFloor=[&](Point at) {
            const auto index=ground.Index(at);
            const int region=land.labels[index];
            return region<0 || land.area[region]<MinimumConnectedRegionArea
                || interior.depth[ground.Index(interior.landmarks[region])]<CliffPortApproach || interior.onMainFloor[index];
        };
        for (auto& candidate : candidates) {
            const auto& ramp=candidate.ramp;
            candidate.crowdsCut=ClippedApproach(ground,ramp) || landingRoom.Penalty(ramp) || crowdsCut(ramp);
            candidate.sharesMainFloor=sharesMainFloor(ramp.origin+ramp.shape->upperLanding)
                && sharesMainFloor(ramp.origin+ramp.shape->lowerLanding);
        }
    };

    if (Connectivity::Main(connectivity)) {
        const auto required=MainCliffPairs(ground,land,contours);
        const auto interior=SurveyLandInterior(ground,land,pinned);
        LandingWalks walks(ground,land,interior);
        // Survey candidates use a single-footprint witness. A joint
        // assignment has one changing topology for every landing, including
        // pinned ramps and alternatives restored by release().
        joint.emplace(ground);
        // A highway at the edge of LocalSize may leave its lower
        // landing on a short shelf. Its confirmed grade and deck can
        // provide the only route back to the broad floor. Test that
        // route with every proposed new footprint excluded.
        std::optional<LocalWalkGraph> road;
        const auto alongRoad=[&](Point at,Point goal) {
            if (!road) {
                const std::vector<RampPlacement> active(pinned.begin(),pinned.end());
                road.emplace(ground,wet,active);
                if (bridges) for (const auto& bridge : bridges->spans) bridge.span.Attach(*road);
            }
            std::vector<int> blocked;
            for (const auto& r : std::span(plan.ramps).subspan(pinned.size()))
                for (const auto& f : r.shape->frames)
                    if (const auto p=r.origin+f.offset;ground.Contains(p)) blocked.push_back(road->Index(p));
            return road->Distance(std::array{at},std::array{goal},-1,blocked)>=0;
        };
        const auto keepsJointWalks=[&]() {
            return KeepsLandingWalks(ground,land,interior,*joint,claims,plan.ramps,alongRoad)
                && KeepsTerraceCircuits(ground,wet,plan.ramps);
        };
        rankApproaches(interior);
        // A crossing is valued by the journeys it serves, not only by
        // the length of its local approach. Include already bound grades.
        const auto rate=[&](std::span<const PlannedRamp> open,bool secondary) {
            if (ground.trips.empty()) return;
            const std::vector<RampPlacement> active(open.begin(),open.end());
            LocalWalkGraph walk(ground,wet,active);
            const PassageBenefit travel(walk,ground.trips,secondary);
            for (auto& seat : candidates) {
                const auto& r=seat.ramp;
                seat.access=travel.Via(r.origin+r.shape->upperLanding,
                    r.origin+r.shape->lowerLanding,RampSteps(*r.shape));
            }
        };
        rate(pinned,false);
        const int shelfPenalty=std::max(0,80-connectivity)*4;
        std::stable_sort(candidates.begin(),candidates.end(),[=](const Candidate& a,const Candidate& b) {
            return std::tuple{a.ramp.shape->lanes>PreferredRampWidth,a.crowdsCut,a.changesNeighbour,a.score+(a.sharesMainFloor ? 0 : shelfPenalty)}
                <std::tuple{b.ramp.shape->lanes>PreferredRampWidth,b.crowdsCut,b.changesNeighbour,b.score+(b.sharesMainFloor ? 0 : shelfPenalty)};
        });
        AccessGroups access(land.area.size());
        for (const auto& ramp : pinned) {
            const int upper=land.At(ground,ramp.origin+ramp.shape->upperLanding);
            const int lower=land.At(ground,ramp.origin+ramp.shape->lowerLanding);
            // The physical reservation survives beyond LocalSize. Only
            // a walk inside it can fulfil a local access requirement.
            if (!take(ramp,true)) throw std::runtime_error("planned access seat lost its confirmed footprint");
            if (upper>=0 && lower>=0 && RampWalkInsideLocalSize(ground,ramp)) access.Join(upper,lower);
        }
        std::map<std::pair<int,int>,std::vector<const Candidate*>> options;
        for (const auto& [pair,id] : required) options.try_emplace(pair);
        std::vector<const Candidate*> seats;
        const auto landingsOf=[](const Candidate& candidate) {
            const auto& ramp=candidate.ramp;
            return std::tuple{ramp.contour,ramp.origin+ramp.shape->upperLanding,ramp.origin+ramp.shape->lowerLanding};
        };
        struct Landing {int width; std::size_t index;};
        std::map<std::tuple<std::size_t,Point,Point>,Landing> openings;
        for (auto& candidate : candidates) {
            if (const auto found=options.find({candidate.upperRegion,candidate.lowerRegion}); found!=options.end())
                found->second.push_back(&candidate);
            if (fits(candidate.ramp,true) && walks.KeepsWalks(candidate.ramp,candidate.upperRegion,candidate.lowerRegion)) {
                seats.push_back(&candidate);
                const int width=RampWidth(candidate.ramp);
                auto& landing=openings.try_emplace(landingsOf(candidate),Landing{width,openings.size()}).first->second;
                candidate.opening=landing.index;
                landing.width=std::min(landing.width,width);
            }
        }
        auto families=RampFamilies(ground,contours,seats);
        std::erase_if(families,[&](const SeatFamily& family){return !claims.Admits(family);});
        const int familyWidth=FamilyLaneTarget(ground,connectivity,slopes);
        std::map<const Candidate*,std::vector<const SeatFamily*>> links;
        for (const auto& group : families) for (auto member : group.members)
            links[member].push_back(&group);
        const bool symmetric=ground.symmetry.Enabled();
        if (symmetric) std::erase_if(seats,[&](const auto* seat){return !links.contains(seat);});
        const auto reserve=[&](const SeatFamily& group,bool necessary) {
            if (!claims.Admits(group)) return false;
            const auto base=plan.ramps.size();
            for (const auto* p : group.members) if (!take(p->ramp,necessary)) break;
            if (plan.ramps.size()==base+group.members.size() &&
                PassageOrder::Ramps(ground.symmetry,contours,fronts,plan.ramps) && keepsJointWalks()) return true;
            while (plan.ramps.size()>base) release();
            return false;
        };
        // A long return needs both ends of the same continuous shelf.
        // Prefer one representative of the longest legal turn, leaving
        // the rest of the long-ramp allowance for other courses.
        int longestReturn=180;
        for (const auto* seat : seats)
            longestReturn=std::max(longestReturn,std::abs(seat->ramp.shape->turn));
        // Keep the best compatible set in the existing assignment budget.
        // A pair with no ramp route must not suppress unrelated ramps.
        auto reachable=access;
        for (const auto* seat : seats) reachable.Join(seat->upperRegion,seat->lowerRegion);
        const auto pinnedCount=plan.ramps.size();
        std::vector<PlannedRamp> best;
        auto bestGroups=access;
        auto bestCount=required.size()+1;
        int remaining=16+4*static_cast<int>(required.size());
        using Seats=std::vector<const Candidate*>;
        const auto assign=[&](const auto& self,AccessGroups selected,const Seats& offered) -> bool {
            const auto missing=[&](const auto& link) {
                const auto [a,b]=link.first;
                return reachable.Connected(a,b) && !selected.Connected(a,b);
            };
            const auto count=static_cast<std::size_t>(std::ranges::count_if(required,missing));
            if (count<bestCount) {
                bestCount=count;
                bestGroups=selected;
                best.assign(plan.ramps.begin()+pinnedCount,plan.ramps.end());
            }
            if (!count) {
                access=std::move(selected);
                return true;
            }
            if (--remaining<0) return false;
            // Static space and per-seat walks are necessary, but the current
            // set of footprints can still invalidate an entire cut. Filter
            // such a cut in this node, before branching on a supported one.
            // Descendants can only remove walkable contacts or add claims.
            Seats available;
            for (const auto* seat : offered)
                if (!selected.Connected(seat->upperRegion,seat->lowerRegion) && fits(seat->ramp,true))
                    available.push_back(seat);
            std::set<const SeatFamily*> considered;
            while (!available.empty()) {
                auto possible=selected;
                std::vector<SingleConnectorBound::Link> wide;
                std::vector<std::size_t> degree(land.area.size());
                std::vector<bool> counted(openings.size());
                for (const auto* seat : available) {
                    const auto a=seat->upperRegion,b=seat->lowerRegion;
                    if (WideConnector(seat->ramp)) wide.emplace_back(a,b);
                    else possible.Join(a,b);
                    // A wider profile between the same two landings is
                    // an alternative grade, not an alternative opening.
                    if (!counted[seat->opening]) {
                        counted[seat->opening]=true;
                        ++degree[selected.Root(a)];
                        ++degree[selected.Root(b)];
                    }
                }
                SingleConnectorBound bound(std::move(possible),wide);
                for (const auto& link : required) if (missing(link))
                    bound.Require(link.first.first,link.first.second);
                const auto unavoidable=bound.MinimumMissing();
                if (unavoidable>=bestCount) return false;
                int cut=-1;
                for (const auto& link : required) {
                    if (!missing(link)) continue;
                    const auto [a,b]=link.first;
                    if (!bound.Possible(a,b)) continue;
                    for (const auto side : {selected.Root(a),selected.Root(b)})
                        if (degree[side] && (cut<0 || degree[side]<degree[cut])) cut=side;
                }
                if (cut<0) return false;
                const auto crosses=[&](const Candidate* seat) {
                    return selected.Root(seat->upperRegion)==cut || selected.Root(seat->lowerRegion)==cut;
                };
                Seats fewest;
                std::ranges::copy_if(available,std::back_inserter(fewest),crosses);
                std::ranges::stable_sort(fewest,[&](const Candidate* a,const Candidate* b) {
                    const auto priority=[&](const Candidate* candidate) {
                        const auto& ramp=candidate->ramp;
                        const auto direct=options.contains({candidate->upperRegion,candidate->lowerRegion});
                        const bool widerThanNeeded=RampWidth(ramp)>openings.at(landingsOf(*candidate)).width;
                        // A turn around more than half a rim competes with every
                        // short ramp on that rim. Allocate it while choosing the
                        // initial access, within the existing long-ramp allowance.
                        const bool winding=slopes>=60 && longUsed<longLimit && longestReturn>180
                            && std::abs(ramp.shape->turn)==longestReturn
                            && std::ranges::none_of(plan.ramps,[](const auto& chosen) { return std::abs(chosen.shape->turn)>180; });
                        return std::tuple{!direct,candidate->crowdsCut,candidate->changesNeighbour,candidate->closeToLowerCliff,candidate->access.rank,!winding,LongRamp(ramp),!candidate->sharesMainFloor,!candidate->FavorsCorner(),candidate->trailCost,widerThanNeeded,ramp.shape->lanes>PreferredRampWidth,
                            candidate->score,ramp.last-ramp.first};
                    };
                    return priority(a)<priority(b);
                });
                bool supported=false;
                if (symmetric) {
                    std::ranges::stable_sort(fewest,{},[&](const Candidate* seat) {
                        const auto* family=links.at(seat).front();
                        return std::tuple{family->crowdsCut,family->Miss(),family->Shortfall(familyWidth),
                            family->access.rank,family->secondary,!family->FavorsCorner(),family->trailCost,family->error};
                    });
                    for (auto seat : fewest) {
                        for (auto group : links.at(seat)) {
                            if (!considered.insert(group).second || !reserve(*group,true)) continue;
                            supported=true;
                            auto next=selected;
                            for (auto p : group->members) next.Join(p->upperRegion,p->lowerRegion);
                            if (self(self,std::move(next),available)) return true;
                            for (std::size_t i=0;i<group->members.size();++i) release();
                            if (remaining<0 || bestCount<=unavoidable) break;
                        }
                        if (remaining<0 || bestCount<=unavoidable) break;
                    }
                } else for (const auto* seat : fewest) {
                    if (!take(seat->ramp,true)) continue;
                    if (keepsJointWalks()) {
                        supported=true;
                        auto next=selected;
                        next.Join(seat->upperRegion,seat->lowerRegion);
                        if (self(self,std::move(next),available)) return true;
                    }
                    release();
                    if (remaining<0 || bestCount<=unavoidable) break;
                }
                if (supported) return false;
                // No child was entered. Every candidate across this cut
                // failed jointly. Preserve unrelated choices and recompute
                // the lower bound with the unsupported links removed.
                std::erase_if(available,crosses);
            }
            return false;
        };
        if (!assign(assign,access,seats)) {
            // The search has unwound to the pinned seats. Register its
            // best selection without surveying or planning any new sites.
            for (const auto& ramp : best)
                if (!take(ramp,true)) throw std::logic_error("inconsistent ramp selection");
            access=std::move(bestGroups);
        }
        for (const auto& [pair,id] : required) {
            const auto [upper,lower]=pair;
            if (!access.Connected(upper,lower)) {
                const auto at=contours[id].Edges().front().high;
                const auto& directSeats=options.at(pair);
                int drySeats=0, freeSeats=0, disjointSeats=0, floorSeats=0, widthSeats=0, usableSeats=0;
                for (const auto* candidate : directSeats) {
                    if (!VisitApproach(ground,candidate->ramp,[&](Point cell) {
                        return waterReserve.empty() || !waterReserve[ground.Index(cell)];
                    })) continue;
                    ++drySeats;
                    if (!VisitRampFootprint(ground,candidate->ramp,[&](Point cell) { return !claims.occupied[ground.Index(cell)]; })) continue;
                    ++freeSeats;
                    if (!claims.Disjoint(candidate->ramp,contours[candidate->ramp.contour])) continue;
                    ++disjointSeats;
                    if (candidate->sharesMainFloor) ++floorSeats;
                    if (WideConnector(candidate->ramp) && claims.wide) continue;
                    ++widthSeats;
                    if (std::ranges::find(seats,candidate)!=seats.end()) ++usableSeats;
                }
                plan.seatDiagnostics.push_back("main cliff "+std::to_string(id)+" has no assigned ramp route near ("
                    +std::to_string(at.x)+","+std::to_string(at.y)+"), "+std::to_string(directSeats.size())+" candidate seats"
                    +" for dry regions "+std::to_string(upper)+" and "+std::to_string(lower)
                    +" (outside LocalSize "+std::to_string(clippedSeats[pair])+", clear of water "+std::to_string(drySeats)
                    +", also unoccupied "+std::to_string(freeSeats)+", disjoint cuts "+std::to_string(disjointSeats)
                    +", main floor "+std::to_string(floorSeats)+", width "+std::to_string(widthSeats)
                    +", usable "+std::to_string(usableSeats)+")");
            }
            plan.accessTargets.push_back({interior.landmarks[upper],interior.landmarks[lower],id});
        }

        auto requiredCount=plan.ramps.size();
        longLimit=std::max(longAllowance,longUsed);
        // Compute marginal savings again after indispensable entrances
        // have been assigned. A second way around does not get credit for
        // the first connection once it exists.
        if (connectivity>51) rate(plan.ramps,true);
        if (symmetric) {
            // A declared number of entrances pays for a role on a
            // district. Its remaining perimeter can still serve ordinary
            // approaches. An enclosed terminal only has one entrance.
            std::vector<std::size_t> roles(contours.size()),capacity(contours.size());
            for (std::size_t id=0;id<contours.size();++id) {
                const auto* face=fronts[id]<0 ? nullptr : &ground.symmetry.fronts[fronts[id]];
                roles[id]=face ? face->entrances : 0;
                capacity[id]=face && face->terminalOf>=0 ? 1 :
                    std::max(roles[id],(contours[id].Edges().size()+49)/50);
            }
            const auto roomFor=[&](const SeatFamily& group,const auto& quota) {
                // Shared circuits can consume a whole period at once.
                for (const auto* member:group.members) {
                    const auto id=member->ramp.contour;
                    const auto used=claims.byContour[id].size();
                    if (!used || used>=quota[id] || member->ramp.shape->lanes>PreferredRampWidth) return false;
                    const auto copies=std::ranges::count_if(group.members,[&](const Candidate* s) {
                        return s->ramp.contour==id;
                    });
                    if (used+copies>quota[id]) return false;
                }
                return true;
            };
            // A second opening on a home shelf is an assigned role.
            // Inspect each family once. Density may thin discretionary
            // openings, but must not thin successful assigned groups.
            if (connectivity>51) {
                if (!ground.trips.empty()) {
                    for (auto& group : families) {
                        group.access={};
                        for (auto p : group.members) group.access.Include(p->access);
                    }
                }
                std::ranges::stable_sort(families,{},[&](const SeatFamily& g) {
                    return std::tuple{g.crowdsCut,g.Miss(),g.access.rank,!g.FavorsCorner(),g.Shortfall(familyWidth),g.trailCost,g.secondary,g.error};
                });
                std::vector<const SeatFamily*> spare;
                for (const auto& group : families) {
                    if (roomFor(group,roles)) reserve(group,false);
                    else if (roomFor(group,capacity)) spare.push_back(&group);
                }
                requiredCount=plan.ramps.size();
                for (auto family : spare)
                    if (roomFor(*family,capacity)) reserve(*family,false);
            }
            // Price density against available rim length. Applying a
            // second reduction to the few groups that fit all copies can
            // discard every additional entrance even at full density.
            std::size_t slots=0;
            for (std::size_t id=0;id<contours.size();++id)
                if (!claims.byContour[id].empty()) slots+=capacity[id];
            const auto limit=2*slots/3;
            const auto room=limit>requiredCount ? limit-requiredCount : 0;
            const auto count=(room*Connectivity::Extras(connectivity)+48)/49;
            // Density can discard only complete families. Inner and
            // outer rims need not have the same number of approaches.
            auto keep=requiredCount;
            while (keep<plan.ramps.size() && keep<requiredCount+count) {
                const auto next=keep+ground.symmetry.AccessOrder(fronts[plan.ramps[keep].contour]);
                if (next>requiredCount+count && next-keep>2*(requiredCount+count-keep)) break;
                keep=next;
            }
            plan.ramps.resize(keep);
            // A full period can lack a common straight seat even when
            // every opposing rim has ample unclaimed wall. Allocate one
            // independent second approach per such district, against the
            // same density and per-rim budgets as the natural groups.
            std::vector<std::size_t> used(contours.size());
            for (const auto& r:plan.ramps) ++used[r.contour];
            for (std::size_t i=0;familyWidth>=2 && i<requiredCount && keep<requiredCount+count;) {
                const auto first=i;
                const auto period=std::size_t(ground.symmetry.AccessOrder(fronts[plan.ramps[i].contour]));
                i+=period;
                if (period>2*(requiredCount+count-keep)) continue;
                std::map<std::size_t,std::size_t> copies;
                for (const auto& r:std::span(plan.ramps).subspan(first,period)) ++copies[r.contour];
                if (std::ranges::any_of(copies,[&](const auto& entry) {
                    const auto [id,n]=entry;
                    return used[id]!=n || used[id]+n>capacity[id];
                })) continue;
                requests.additional.push_back(first);
                for (auto [id,n]:copies) used[id]+=n;
                keep+=period;
            }
            return plan;
        }
        // With only one wide seat left, include the amount of ordinary
        // rim the optional ramp consumes, in units of a normal ramp span.
        if (claims.veryWide+1==MaximumVeryWideRamps) {
            const auto cost=[](const Candidate& c) {
                const int extra=(RampWidth(c.ramp)-1)/VeryWideRampWidth;
                return std::tuple{c.ramp.shape->lanes>PreferredRampWidth,c.crowdsCut,c.changesNeighbour,c.score+extra};
            };
            std::ranges::stable_sort(candidates,{},cost);
        }
        if (connectivity>51) {
            // A named shelf has the same incidence budget even if it
            // has no symmetric counterpart. Unassigned outcrops keep
            // their customary perimeter-based density.
            std::vector<const Candidate*> spare;
            if (preferTrail || !ground.trips.empty()) std::ranges::stable_sort(candidates,{},[](const Candidate& c) {
                return std::tuple{c.ramp.shape->lanes>PreferredRampWidth,c.crowdsCut,c.changesNeighbour,c.access.rank,!c.FavorsCorner(),c.trailCost};
            });
            for (const auto& candidate : candidates) {
                if (candidate.ramp.shape->lanes>PreferredRampWidth) break;
                const auto id=candidate.ramp.contour;
                const auto assigned=fronts[id]<0 ? 0 : ground.symmetry.fronts[fronts[id]].entrances;
                if (!assigned) spare.push_back(&candidate);
                else if (!claims.byContour[id].empty() && claims.byContour[id].size()<std::size_t(assigned)
                    && take(candidate.ramp) && !keepsJointWalks()) release();
            }
            requiredCount=plan.ramps.size();
            for (auto candidate : spare) {
                const auto id=candidate->ramp.contour;
                const auto quota=(contours[id].Edges().size()+49)/50;
                if (!claims.byContour[id].empty() && claims.byContour[id].size()<quota
                    && take(candidate->ramp) && !keepsJointWalks()) release();
            }
        }
        const auto extraCount=plan.ramps.size()-requiredCount;
        const auto densityLimit=2*(requiredCount+extraCount)/3;
        const auto optionalLimit=densityLimit>requiredCount ? densityLimit-requiredCount : 0;
        plan.ramps.resize(requiredCount+(optionalLimit*Connectivity::Extras(connectivity)+48)/49);
        return plan;
    }

    if (preferTrail) std::ranges::stable_sort(candidates,{},[](const Candidate& c) {
        return std::tuple{c.ramp.shape->lanes>PreferredRampWidth,c.changesNeighbour,!c.FavorsCorner(),c.trailCost,c.score};
    });
    for (const auto& ramp : pinned) if (!take(ramp,true))
        throw std::runtime_error("fixed ramp footprint no longer available");
    // Grow one tree per component of the feasible landing graph. Water
    // between islands has no ramp seat, so no edge can reach an island
    // from another tree. Contract fixed crossings before pricing new ones.
    const int count=int(land.area.size());
    AccessGroups connected(count);
    for (const auto& ramp : pinned) {
        const int hi=land.At(ground,ramp.origin+ramp.shape->upperLanding);
        const int lo=land.At(ground,ramp.origin+ramp.shape->lowerLanding);
        if (hi>=0 && lo>=0) connected.Join(hi,lo);
    }
    auto potential=connected;
    int links=0;
    for (const auto& seat : candidates) {
        const int a=seat.upperRegion,b=seat.lowerRegion;
        if (a<0 || b<0 || potential.Connected(a,b) || !fits(seat.ramp)) continue;
        potential.Join(a,b);
        ++links;
    }
    std::vector<int> area(count),root(count,-1);
    for (int i=0;i<count;++i) area[connected.Root(i)]+=land.area[i];
    for (int i=0;i<count;++i) {
        auto& trunk=root[potential.Root(i)];
        if (trunk<0 || area[i]>area[trunk]) trunk=i;
    }
    // Cuts fitted for occupied floors have already contracted their links.
    // Charge them to the same allowance before considering optional seats.
    const int target=std::max(0,(connectivity*(links+requests.fittedDescents)+99)/100-requests.fittedDescents);
    // When the slider buys only a few incidences, value a shelf that
    // can carry a journey between inhabited floors ahead of a dead end.
    // The second leg is a possibility, never an occupied path or a
    // waiver of the landing checks when that leg is actually selected.
    std::vector<std::pair<int,int>> journeys;
    for (auto [from,to,shortcut]:ground.trips) {
        const int a=land.At(ground,from),b=land.At(ground,to);
        if (!shortcut && a>=0 && b>=0 && !connected.Connected(a,b)) journeys.emplace_back(a,b);
    }
    std::vector<std::set<int>> neighbours(count);
    const auto observeLink=[&](const Candidate& seat) {
        const int a=seat.upperRegion,b=seat.lowerRegion;
        if (!journeys.empty() && a>=0 && b>=0) {
            neighbours[a].insert(b);
            neighbours[b].insert(a);
        }
    };
    const auto service=[&](const Candidate& seat) {
        int value=0;
        for (auto [a,b]:journeys) {
            if (connected.Connected(a,b)) continue;
            const auto leg=[&](int x,int y) {
                if (!connected.Connected(a,x)) return 0;
                if (connected.Connected(y,b)) return 2;
                // Either end may already include several shelves joined
                // by ramps or bridges. Count a second leg to any of them.
                return int(std::ranges::any_of(neighbours[y],[&](int next) {
                    return connected.Connected(next,b);
                }));
            };
            int x=seat.upperRegion,y=seat.lowerRegion;
            const int forward=std::max(leg(x,y),leg(y,x));
            std::swap(a,b);
            value+=std::max({forward,leg(x,y),leg(y,x)});
        }
        return value;
    };
    // A raised starting floor needs a real descent. A pinned crossing
    // can already supply it, including through a group of linked floors.
    std::vector<int> homes(count);
    for (auto p:ground.residences) {
        const int id=land.At(ground,p),level=ground.Level(p);
        if (id<0 || level<=ground.BaseLevel()) continue;
        if (std::ranges::none_of(pinned,[&](const auto& r) {
            const int lo=land.At(ground,r.origin+r.shape->lowerLanding);
            return lo>=0 && r.datum<level && connected.Connected(id,lo);
        })) ++homes[id];
    }
    const auto destinations=DestinationFloors(ground,land,contours,requests.parcels);
    for (int id:destinations)
        if (std::ranges::none_of(pinned,[&](const auto& ramp) {
            return land.At(ground,ramp.origin+ramp.shape->upperLanding)==id && RampWalkInsideLocalSize(ground,ramp);
        })) ++homes[id];
    if (requests.fittedDescents && !target && std::ranges::none_of(homes,[](int n){return n>0;})) return plan;
    if (ground.symmetry.Enabled()) {
        std::vector<const Candidate*> eligible;
        const auto interior=SurveyLandInterior(ground,land,pinned);
        rankApproaches(interior);
        LandingWalks walks(ground,land,interior);
        for (const auto& s : candidates)
            if (fits(s.ramp) && walks.KeepsWalks(s.ramp,s.upperRegion,s.lowerRegion)) eligible.push_back(&s);
        auto families=RampFamilies(ground,contours,eligible,nullptr,true);
        for (const auto& group:families) for (auto seat:group.members) observeLink(*seat);
        // Report the full incidence survey, including a shelf for which
        // only one side has a legal straight landing. This is captured
        // before any optional seat can reduce the available space.
        plan.seatDiagnostics.push_back("independent links "+std::to_string(links)+" target "+std::to_string(target));
        struct Offer { int seats=0,eligible=0,groups=0; };
        std::map<std::tuple<std::size_t,int,int>,Offer> bySide;
        const auto offer=[&](const Candidate& c) -> Offer& {
            return bySide[{c.ramp.contour,c.upperRegion,c.lowerRegion}];
        };
        for (const auto& c:candidates) ++offer(c).seats;
        for (auto c:eligible) ++offer(*c).eligible;
        for (const auto& f:families) for (auto c:f.members) ++offer(*c).groups;
        for (const auto& [sides,n]:bySide) {
            const auto [rim,hi,lo]=sides;
            if (hi<0 || lo<0) continue;
            plan.seatDiagnostics.push_back("rim "+std::to_string(rim)+" floors "+std::to_string(hi)+"/"+std::to_string(lo)+
                " areas "+std::to_string(land.area[hi])+"/"+std::to_string(land.area[lo])+
                " seats "+std::to_string(n.seats)+" eligible "+std::to_string(n.eligible)+" grouped "+std::to_string(n.groups));
        }
        // At low connectivity a single family may consume the whole
        // allowance. Give inhabited high ground a way down before using
        // that allowance on an uninhabited summit or an outer skirt.
        // As for an ordinary map, grow out of inhabited or principal
        // floors. A link between the two highest storeys of a mountain
        // buys no access while its foot is still isolated. Rank complete
        // groups by the *new* floor area, charging shared summits once.
        std::vector<int> residents(count);
        for (auto p:ground.residences)
            if (int id=land.At(ground,p);id>=0) ++residents[connected.Root(id)];
        std::vector<std::pair<int,Point>> reached;
        reached.reserve(ground.symmetry.order);
        const auto gain=[&](const SeatFamily& group) {
            reached.clear();
            int inhabited=0,through=0,span=0,attached=0,added=0;
            for (const auto* seat:group.members) {
                int a=connected.Root(seat->upperRegion),b=connected.Root(seat->lowerRegion);
                if (a==b) continue;
                const int trunk=root[potential.Root(a)];
                if (residents[b]>residents[a] || (!residents[a] && connected.Connected(b,trunk)))
                    std::swap(a,b);
                if (!residents[a] && !connected.Connected(a,trunk)) continue;
                through+=service(*seat);
                const auto mouth=seat->ramp.origin+(connected.Root(seat->upperRegion)==b ?
                    seat->ramp.shape->upperLanding : seat->ramp.shape->lowerLanding);
                const auto prior=std::ranges::find(reached,b,&std::pair<int,Point>::first);
                if (prior!=reached.end()) {
                    // Distinct approaches to one shared shelf can carry
                    // a crossing even if the plain below is connected.
                    if (residents[a] && !ground.trips.empty()) {
                        const auto d=mouth-prior->second;
                        span=std::max(span,std::abs(d.x)+std::abs(d.y));
                    }
                    continue;
                }
                reached.emplace_back(b,mouth);
                inhabited+=homes[seat->upperRegion];
                // Use the same largest newly accessible floor as the
                // ordinary plan. Four separate foothills should not
                // outrank one larger shelf merely by being four copies.
                // Value a first approach and a further step on a
                // mountain with the same tier weights as the relief
                // plan. A tall stack must not consume all approaches
                // while other substantial formations remain unused.
                if (residents[a]) {
                    const bool upper=seat->ramp.datum>ground.BaseLevel();
                    const auto credit=upper ? ReliefCoverage{0,0,area[b]} : ReliefCoverage{0,area[b]};
                    attached=std::max(attached,credit.Score());
                }
                added+=area[b];
            }
            // Break ties by total new space, counting shared floors once.
            return std::tuple{inhabited,through,span,attached,added};
        };
        // Price a missing incidence before placing any seat. On an
        // oblique rotation an entire hill family can be present, yet one
        // bank has no pre-existing straight run. In that case ask for a
        // single complete cut group using the main-access editor. Do not
        // spend the allowance on an isolated upper tier instead.
        std::tuple<int,int,int,int,int> bestNatural{};
        for (const auto& f:families) bestNatural=std::max(bestNatural,gain(f));
        const bool noOpening=bestNatural==decltype(bestNatural){};
        const bool onlyLeaves=!ground.trips.empty() && target>0 && !std::get<0>(bestNatural) &&
            !std::get<1>(bestNatural) && !std::get<2>(bestNatural);
        // A regular summit may have ample matching straight runs while
        // each occupied outer shelf offers a different ramp width. Price
        // one common descent before allocating the family to a leaf.
        const bool needsDescent=target>0 && !std::get<0>(bestNatural) &&
            std::ranges::any_of(homes,[](int n){return n!=0;});
        if (noOpening || onlyLeaves || needsDescent) {
            std::tuple<int,int,int> priority{};
            for (const auto& [pair,id]:MainCliffPairs(ground,land,contours,MinimumMainPlateauArea)) {
                auto [a,b]=pair;
                a=connected.Root(a);
                b=connected.Root(b);
                if (a==b) continue;
                if (residents[b]>residents[a] || connected.Connected(b,land.trunk)) std::swap(a,b);
                if (!residents[a] && !connected.Connected(a,land.trunk)) continue;
                const int descent=needsDescent ? homes[pair.first] : 0;
                if (!noOpening && !descent) {
                    if (!onlyLeaves) continue;
                    // One shared, inhabited approach circuit competes
                    // with the *entire* set of one-ended outcrops. Make
                    // the choice before any slope is placed.
                    const int f=fronts[id];
                    if (residents[a]<2 || f<0 || !ground.symmetry.fronts[f].hill ||
                        ground.symmetry.fronts[f].next!=f || ground.symmetry.fronts[f].entrances<2 ||
                        ReliefCoverage{0,area[b]}.Score()<=std::get<3>(bestNatural)) continue;
                }
                const auto value=std::tuple{descent,residents[b],area[b]};
                if (value>priority) { priority=value; requests.first=AccessSeat{pair,id}; }
            }
            if (noOpening || requests.first) return plan;
        }
        // Sharing a symmetry action does not imply sharing a crest.
        // Count distinct mouths, not the many ways a peer can match one.
        // Each occupied floor needs one descent even if a previous orbit
        // has already consumed the whole optional allowance.
        std::vector<std::set<std::pair<Point,Point>>> mouths(count);
        for (const auto& family:families) for (const auto* seat:family.members)
            if (homes[seat->upperRegion]) {
                const auto& r=seat->ramp;
                mouths[seat->upperRegion].emplace(r.origin+r.shape->upperLanding,r.origin+r.shape->lowerLanding);
            }
        std::vector<bool> used(families.size());
        for (int taken=0;taken<target || std::ranges::any_of(homes,[](int n){return n>0;});) {
            std::size_t best=families.size();
            std::pair<int,decltype(bestNatural)> score{};
            for (std::size_t i=0;i<families.size();++i) if (!used[i]) {
                int scarcity=0;
                for (const auto* seat:families[i].members) {
                    const int hi=seat->upperRegion;
                    if (homes[hi] && !connected.Connected(hi,seat->lowerRegion))
                        scarcity=std::max(scarcity,INT_MAX-int(mouths[hi].size()));
                }
                if (!scarcity && taken>=target) continue;
                const auto priority=std::pair{scarcity,gain(families[i])};
                if (priority>score) { score=priority; best=i; }
            }
            if (best==families.size()) break;
            used[best]=true;
            const auto& group=families[best];
            const auto before=plan.ramps.size();
            for (const auto* member : group.members) if (!take(member->ramp)) break;
            if (plan.ramps.size()!=before+group.members.size() || !PassageOrder::Ramps(ground.symmetry,contours,fronts,plan.ramps)) {
                while (plan.ramps.size()>before) release();
                continue;
            }
            // 'links' above is the rank of the feasible landing graph.
            // Charge the same quantity here. Equivalent entrances to a
            // shared floor are one new connection, not one per player.
            for (const auto* member : group.members) {
                homes[member->upperRegion]=0;
                const int a=connected.Root(member->upperRegion),b=connected.Root(member->lowerRegion);
                if (a==b) continue;
                connected.Join(a,b);
                ++taken;
                area[connected.Root(a)]=area[a]+area[b];
                residents[connected.Root(a)]=residents[a]+residents[b];
            }
        }
        return plan;
    }
    if (!journeys.empty()) for (const auto& seat:candidates)
        if (fits(seat.ramp)) observeLink(seat);
    // Low connectivity limits optional entrances only. Apply the same
    // broad-floor and landing checks to explicitly needed descents.
    std::optional<LandInterior> interior;
    std::optional<LandingWalks> walks;
    if (!destinations.empty()) {
        interior=SurveyLandInterior(ground,land,pinned);
        rankApproaches(*interior);
        walks.emplace(ground,land,*interior);
        std::stable_sort(candidates.begin(),candidates.end(),[](const Candidate& a,const Candidate& b) {
            return std::tuple{!a.sharesMainFloor,a.crowdsCut,a.changesNeighbour,a.ramp.shape->turn!=0}
                <std::tuple{!b.sharesMainFloor,b.crowdsCut,b.changesNeighbour,b.ramp.shape->turn!=0};
        });
    }
    // A single asymmetric descent can serve several homes on the same
    // floor. Give the floor with the fewest distinct remaining mouths
    // first choice, before a large vacant shelf can claim its space.
    // Count these essential connections toward the density target.
    int chosen=0;
    while (std::ranges::any_of(homes,[](int n){return n>0;})) {
        struct Offers {
            std::set<std::pair<Point,Point>> mouths;
            const Candidate* seat=nullptr;
            std::pair<int,int> gain{};
        };
        std::map<int,Offers> available;
        for (const auto& seat:candidates) {
            const int hi=seat.upperRegion,lo=seat.lowerRegion;
            if (hi<0 || lo<0 || !homes[hi] || connected.Connected(hi,lo) || !fits(seat.ramp)) continue;
            if (destinations.contains(hi) && !walks->KeepsWalks(seat.ramp,hi,lo)) continue;
            auto& offer=available[hi];
            const auto& r=seat.ramp;
            offer.mouths.emplace(r.origin+r.shape->upperLanding,r.origin+r.shape->lowerLanding);
            const auto gain=std::pair{service(seat),area[connected.Root(lo)]};
            if (!offer.seat || offer.gain<gain) {offer.seat=&seat; offer.gain=gain;}
        }
        if (available.empty()) break;
        const auto& [floor,offer]=*std::ranges::min_element(available,{},[&](const auto& item) {
            return std::tuple{item.second.mouths.size(),-homes[item.first],item.first};
        });
        const auto& seat=*offer.seat;
        if (!take(seat.ramp)) throw std::logic_error("selected descent no longer available");
        if (destinations.contains(floor))
            plan.accessTargets.push_back({interior->landmarks[floor],interior->landmarks[seat.lowerRegion],seat.ramp.contour});
        const auto hi=connected.Root(floor),lo=connected.Root(seat.lowerRegion);
        connected.Join(hi,lo);
        area[connected.Root(lo)]=area[hi]+area[lo];
        homes[floor]=0;
        ++chosen;
    }
    for (;chosen<target;++chosen) {
        const Candidate* best=nullptr;
        std::pair<int,int> gain{};
        for (const auto& seat : candidates) {
            const int a=seat.upperRegion,b=seat.lowerRegion;
            if (a<0 || b<0 || connected.Connected(a,b)) continue;
            const int t=root[potential.Root(a)];
            if (potential.Root(a)!=potential.Root(b) || (!connected.Connected(a,t) && !connected.Connected(b,t))) continue;
            const int more=area[connected.Root(connected.Connected(a,t) ? b : a)];
            // Preserve the normal seat ranking for equivalent connections.
            const auto priority=std::pair{service(seat),more};
            if (priority>gain && fits(seat.ramp)) { gain=priority; best=&seat; }
        }
        if (!best) break;
        if (!take(best->ramp)) throw std::logic_error("selected ramp seat is no longer available");
        connected.Join(best->upperRegion,best->lowerRegion);
    }
    return plan;
}

}

// A straight wall owns both incident rows. Its other native frames
// have to move with the wall so the returning rim cannot run between
// two wing cells. The apron and landing clearance stay outside the body.
static void SupportStraightRamp(const RampPlacement& ramp,CurveInsertion& insert)
{
    const auto& edge=insert.replacement.front();
    const auto outward=Direction[edge.outward];
    for (const auto& frame : ramp.shape->frames) {
        const auto p=ramp.origin+frame.offset,delta=p-edge.high;
        const int depth=delta.x*outward.x+delta.y*outward.y;
        if (depth<0) insert.sides[BoundaryProfile::RightLayer].support.push_back(p);
        if (depth>1) insert.sides[BoundaryProfile::LeftLayer].support.push_back(p);
    }
}

static CurveInsertion InsertRamp(const PlannedRamp& ramp)
{
    CurveInsertion insert{RampConnection(ramp),ramp.replacement,{}};
    const auto space=ramp.Space();
    const auto held=space.Claims();
    insert.reservation.assign(held.begin(),held.end());
    for (auto [p,z] : space.landings.Cells()) insert.sides[z>ramp.datum].landings.push_back(p);
    if (ramp.shape->passage && !ramp.replacement.empty()) SupportStraightRamp(ramp,insert);
    if (!ramp.shape->passage) {
        insert.sides[BoundaryProfile::RightLayer].landings.push_back(ramp.origin+ramp.shape->upperLanding);
        insert.sides[BoundaryProfile::LeftLayer].landings.push_back(ramp.origin+ramp.shape->lowerLanding);
    }
    return insert;
}

struct AccessCut {
    PlannedRamp ramp;
    Point wall;
    int score;
    bool clipped=false;
    int orbitDrift=0;
    int reversals=0;
};

// At a sloping LocalSize limit the visible upper and lower cells
// may be on consecutive directed edges. This identifies a possible
// source interval only. The edited landings still have to reach both
// regions with the complete family present.
static std::pair<int,int> AccessContact(const HeightField& ground,const LandRegions& land,
    const Contour& contour,int station)
{
    const auto& edges=contour.Edges();
    const auto& e=edges[station];
    const int a=land.At(ground,e.high),b=land.At(ground,e.Low());
    if ((a<0)==(b<0) || !ground.symmetry.Enabled()) return {a,b};
    const auto clipped=[&](Point p) { return ground.Contains(p) && !ground.InsideLocalSize(p,ground.Level(p)); };
    if (!clipped(a<0 ? e.high : e.Low())) return {a,b};
    const int n=int(edges.size());
    int contact=-1;
    for (int j:{station-1,station+1}) {
        if (!contour.closed && (j<0 || j>=n)) continue;
        const auto& next=edges[(j+n)%n];
        const auto at=a<0 ? next.high : next.Low();
        const int peer=land.At(ground,at);
        if (peer<0 || !clipped(a<0 ? next.Low() : next.high)) continue;
        if (contact>=0 && contact!=peer) return {a,b};
        contact=peer;
    }
    return a<0 ? std::pair{contact,b} : std::pair{a,contact};
}

static std::vector<AccessCut> SurveyAccessCuts(const HeightField& ground,const std::vector<Contour>& contours,
    const CliffRules& rules,const LandRegions& land,const CurveRegionValues& wet,const std::vector<bool>& reserve,
    std::pair<int,int> sides,std::size_t id,const FixedSpace& held,const RampClaims& claims,
    const std::vector<PlannedRamp>& fixed,const PlannedRamp* anchor,int turn,const std::vector<int>& fronts,
    int& playable,int& clear,bool closingMember,int familyWidth,bool additional,
    std::optional<Point> originalAxis={},bool preferTrail=false,const RampRequest* request=nullptr)
{
    const auto requestedWidth=request ? request->lanes : std::nullopt;
    constexpr int reach=4;
    const auto& contour=contours[id];
    const int count=static_cast<int>(contour.Edges().size());
    // Several stations and offsets project onto the same physical
    // ramp. Its locked frames and approaches are independent of the cut.
    std::vector<AccessCut> seats;
    enum class Support { Outside, Blocked, Clear };
    struct Survey {
        Support support=Support::Outside;
        int penalty=0;
        bool clipped=false,priced=false; int reversed=0;
    };
    using Site=std::pair<const RampShape*,Point>;
    const auto hash=[](const Site& site) {
        const auto [shape,at]=site;
        return unsigned(at.x)*73856093u ^ unsigned(at.y)*19349663u ^
            unsigned(shape->lanes*4+shape->ports[0].facing)*83492791u;
    };
    std::unordered_map<Site,Survey,decltype(hash)> sites;
    const auto check=[&](const PlannedRamp& ramp) {
        // The cut transports the wall. A landing presently on the low
        // side can leave LocalSize when the new top is four levels up.
        // Project every tread and both landings at their native levels.
        if (!RampWalkLength(ground,ramp)) return Support::Outside;
        if (!VisitRampFootprint(ground,ramp,[&](Point at) {
            const auto i=ground.Index(at);
            return (wet.empty() || !wet[i]) && !claims.occupied[i];
        })) return Support::Blocked;
        if (!reserve.empty() && !VisitApproach(ground,ramp,[&](Point at) {
            return !reserve[ground.Index(at)];
        })) return Support::Blocked;
        return Support::Clear;
    };
    Point high{},low{};
    const int home=fronts.at(id);
    const ApproachIntervals intervals(ground.symmetry,home,contour,originalAxis);
    const int sector=turn*ground.symmetry.AccessOrder(home)/ground.symmetry.order;
    const bool targeted=originalAxis && !ground.symmetry.Enabled();
    const bool guided=targeted || !intervals.targets.empty();
    if (anchor) {
        high=ground.symmetry.Map(anchor->origin+anchor->shape->upperLanding,turn);
        low=ground.symmetry.Map(anchor->origin+anchor->shape->lowerLanding,turn);
    } else if (targeted) high=low=*originalAxis;
    else if (guided) high=low=intervals.targets.at(sector);
    const auto drift=[&](const PlannedRamp& r) {
        if (!anchor && !guided) return 0;
        const auto a=r.origin+r.shape->upperLanding,b=r.origin+r.shape->lowerLanding;
        // Both landing regions and the directed rim are known. Rank
        // the two real ends; a bend can change the native facing.
        return std::max({std::abs(high.x-a.x),std::abs(high.y-a.y),std::abs(low.x-b.x),std::abs(low.y-b.y)});
    };
    std::map<Point,int> shoulders;
    const LandingClearance landingRoom(held);
    const auto open=[&](Point p,int z) {
        if (land.At(ground,p)!=(z ? sides.first : sides.second)) return false;
        const auto i=ground.Index(p);
        return (reserve.empty() || !reserve[i]) && !claims.occupied[i] && !held.Blocks(p);
    };
    // These measurements depend only on the translated shape. The
    // binding to the original arc is still scored separately below.
    const auto price=[&](Survey& site,const PlannedRamp& r) {
        site.priced=true;
        if (preferTrail) {
            site.penalty+=reach*SurveyTrailExits(rules,r,open,[&](Point p,int z) {
                auto [gap,added]=shoulders.try_emplace(p);
                if (added) gap->second=TrailShoulder(p,z,open);
                return gap->second;
            }).cost;
        }
        site.clipped=ClippedApproach(ground,r);
        if (StraddlesDrop(ground,r)) site.penalty+=8*reach;
        if (anchor || guided) site.penalty+=drift(r)*4*reach;
        if (request && !request->arc.empty()) {
            // A drag runs across the ramp, not down the slope. Compare
            // the actual two outer wing ports in either drawing order.
            const auto a=request->arc.front().Cell(),b=request->arc.back().Cell();
            const auto distance=[&](int port,Point target) {
                const auto d=r.origin+r.shape->ports[port].cell-target;
                return std::max(std::abs(d.x),std::abs(d.y));
            };
            const int mismatch=std::min(std::max(distance(0,a),distance(1,b)),
                std::max(distance(0,b),distance(1,a)));
            site.penalty+=mismatch*4*reach;
        }
        site.penalty+=landingRoom.Penalty(r);
        const auto upper=land.At(ground,r.origin+r.shape->upperLanding);
        const auto lower=land.At(ground,r.origin+r.shape->lowerLanding);
        // A landing moved onto a narrow projection needs a return
        // around both wing sockets. Measure the receiving floor over
        // the whole approach, including the two flanks of the exit.
        const auto room=[&](Point at,Point away,int floor) {
            const auto sign=[](int v){return (v>0)-(v<0);};
            const Point step{sign(away.x),sign(away.y)},side{-step.y,step.x};
            int shortfall=0;
            for (int i=1;i<=CliffPortApproach;++i) {
                at=at+step;
                for (auto p:{at,at+side,at-side}) shortfall+=land.At(ground,p)!=floor;
            }
            return shortfall;
        };
        const auto a=r.origin+r.shape->upperLanding,b=r.origin+r.shape->lowerLanding;
        const int loss=room(a,a-b,sides.first)+room(b,b-a,sides.second);
        site.penalty+=reach*loss;
        if (upper!=sides.first) site.penalty+=2*reach;
        if (lower!=sides.second) site.penalty+=2*reach;
        // A shift of one landing can be a simple translation. Swapping
        // both sides forces a return around the grade on each arm. Keep
        // these seats available, but prefer a family without the returns.
        site.reversed=2*(sides.first!=sides.second && upper==sides.second && lower==sides.first)
            + (loss>=3*CliffPortApproach);
    };
    // Insertion may move or rotate the interval, but cannot pass an
    // existing fixed port. Exclude whole intervals of the wrong order
    // before enumerating orientations, profiles or translations.
    auto ordered=closingMember ? fixed : std::vector<PlannedRamp>{};
    if (closingMember) ordered.emplace_back().contour=id;
    for (int first=1; first<count; ++first) {
        if (intervals.Sector(first,first)!=sector && !intervals.targets.empty()) continue;
        if (closingMember) {
            ordered.back().first=first;
            if (!PassageOrder::Ramps(ground.symmetry,contours,fronts,ordered)) continue;
        }
        const auto& edge=contour.Edges()[first];
        if (AccessContact(ground,land,contour,first)!=sides) continue;
        // The native grade can enter from a different axis than the
        // original rim. Bind both ends to the same oriented source interval.
        for (int outward=0; outward<4; ++outward) {
            if (outward==(edge.outward^2)) continue;
            const auto& shapes=rules.Ramps(outward);
            const auto facingStart=seats.size();
            for (const auto& shape : shapes) {
                if (requestedWidth ? shape.lanes!=*requestedWidth : shape.lanes>std::max(PortRoom,familyWidth)) continue;
                if (additional && shape.lanes<2) continue;
                if (anchor && (anchor->shape->lanes!=shape.lanes || RampSteps(*anchor->shape)!=RampSteps(shape) ||
                    !ground.symmetry.SameApproach(anchor->shape->lowerLanding-anchor->shape->upperLanding,
                        shape.lowerLanding-shape.upperLanding,turn))) continue;
                const auto tangent=Direction[(outward+1)%4];
                const int length=Span(shape);
                const bool extended=additional || shape.lanes>PortRoom;
                // A width chosen at a point fixes the middle of a wall,
                // not the position of its first wing. On an oblique rim
                // the ports leave the old arc in opposite directions.
                // Bind a span about the click and let ConnectCut project
                // each real port onto its own retained arm.
                const bool centered=extended && requestedWidth.has_value();
                const int last=first+length-1;
                if (centered && last>(contour.closed ? first+count-2 : count-2)) continue;
                const int half=centered ? (length-1)/2 : 0;
                const auto& station=contour.Edges()[(first+half)%count];
                const bool aligned=outward==station.outward;
                if (extended && !aligned) continue;
                const int normal=extended ? PortRoom : reach;
                const int slide=extended ? 0 : PortRoom;
                // Normal and tangent offsets are injective for one
                // profile. Only an earlier profile of equal width at
                // this same station and facing can duplicate the cut.
                const auto prior=std::span(shapes).first(&shape-shapes.data());
                const bool repeated=std::ranges::find(prior,shape.lanes,&RampShape::lanes)!=prior.end();
                const auto earlierEnd=seats.size();
                for (int offset=-normal; offset<=normal; ++offset) for (int along=-slide; along<=slide; ++along) {
                    const auto start=station.high+Offset(Direction[outward],offset)+Offset(tangent,along-(aligned ? half : length/2));
                    const auto end=start+Offset(tangent,length-1);
                    if (targeted && std::max(std::abs(start.x+end.x-2*high.x),
                        std::abs(start.y+end.y-2*high.y))>2*CliffPortApproach) continue;
                    PlannedRamp ramp{{&shape,start-shape.ports[0].cell,
                        contour.low,outward,id,first,first},{}};
                    if (!InLandingDistrict(ground.symmetry,home,ramp)) continue;
                    if (requestedWidth) {
                        const auto a=ramp.origin+shape.upperLanding,b=ramp.origin+shape.lowerLanding;
                        if (std::max(std::abs(a.x+b.x-2*high.x),std::abs(a.y+b.y-2*high.y))>2*CliffPortApproach) continue;
                    }
                    if (anchor && drift(ramp)>RampSteps(*anchor->shape)+CliffPortApproach) continue;
                    if (additional && (land.At(ground,ramp.origin+shape.upperLanding)!=sides.first ||
                        land.At(ground,ramp.origin+shape.lowerLanding)!=sides.second)) continue;
                    auto [entry,fresh]=sites.try_emplace({&shape,ramp.origin});
                    auto& site=entry->second;
                    if (fresh) site.support=check(ramp);
                    if (site.support==Support::Outside) continue;
                    ++playable;
                    if (site.support!=Support::Clear) continue;
                    ++clear;
                    // Bind the actual end sockets. The source can turn or
                    // be shorter than the wall. Its two ends must be distinct.
                    const int limit=centered ? last : std::min(first+length+reach,contour.closed ? first+count-2 : count-2);
                    const int allowance=centered ? half+PortRoom : extended ? PortRoom : reach;
                    int best=allowance+1;
                    for (int i=centered ? last : first+1; i<=limit; ++i) {
                        const auto& closing=contour.Edges()[i%count];
                        const auto delta=closing.high-end;
                        const int distance=std::abs(delta.x)+std::abs(delta.y)+(closing.outward!=outward);
                        if (distance<best) { best=distance; ramp.last=i; }
                    }
                    if (extended && ramp.last-first+1<length) continue;
                    if (additional) {
                        // Measure both gaps on a circuit, including the
                        // one across the seam. Do not crowd an existing
                        // entrance just to consume the density allowance.
                        auto margin=ramp;
                        margin.first-=10;
                        margin.last+=10;
                        if (std::ranges::any_of(fixed,[&](const PlannedRamp& earlier) {
                            return earlier.contour==id && !DisjointCuts(margin,earlier,contour);
                        })) continue;
                    }
                    if (ramp.last<=first) continue;
                    if (repeated && std::ranges::any_of(std::span(seats).subspan(facingStart,earlierEnd-facingStart),
                        [&](const AccessCut& cut) {
                            return cut.ramp.shape->lanes==shape.lanes && cut.ramp.origin==ramp.origin &&
                                cut.ramp.last==ramp.last;
                        })) continue;
                    if (!site.priced) price(site,ramp);
                    const int widthCost=familyWidth ? 2*reach*std::abs(shape.lanes-familyWidth) : 2*shape.lanes;
                    const int cost=4*best+2*std::abs(offset)+std::abs(along)+4*!aligned+widthCost;
                    seats.push_back({ramp,start,cost+site.penalty,site.clipped,0,site.reversed});
                }
            }
        }
    }
    return seats;
}

// Compare the physical domains before committing the first member. A
// locally cheap cut can have no corresponding facing on the far bank.
// Index by the upper landing; always verify both ends and the grade.
// Bound all cells read by FixedSpace::ApproachConflict for a pair of
// ramps on one rim. A port can see a landing beyond its own footprint
// until intervening edges can carry the height difference.
struct RampContact {
    Envelope box;
    int low=INT_MAX,high=INT_MIN;
    bool walls=false;

    RampContact(const RampPlacement& ramp,bool full) {
        const auto space=full ? ramp.Space() : RampFrames(ramp);
        walls=!space.walls.empty();
        for (auto [p,z] : space.treads) for (auto d : BackProbes) box.Add(p+d-ramp.origin);
        for (const auto* cells : {&space.body,&space.clearance})
            for (auto p : *cells) box.Add(p-ramp.origin);
        for (const auto* planes : {&space.approaches,&space.room.upper,&space.room.dryFeet,
            &space.landings,&space.faces}) for (auto [p,z] : planes->Cells()) {
            box.Add(p-ramp.origin);
            low=std::min(low,z);
            high=std::max(high,z);
        }
        for (const auto& [port,area] : space.portSpace) if (port.side) {
            const auto edge=ApproachEdge(port,1);
            box.Add(edge.high-ramp.origin);
            box.Add(edge.Low()-ramp.origin);
        }
    }

    bool Near(Point origin,const RampContact& peer,Point other) const {
        if (walls || peer.walls || low>high || peer.low>peer.high) return true;
        const int rise=ProfileFor(BoundaryFamily::Cliff).heightStep;
        const int span=std::max(high-peer.low,peer.high-low);
        const int gap=std::max({0,box.lo.x+origin.x-peer.box.hi.x-other.x,
            box.lo.y+origin.y-peer.box.hi.y-other.y,peer.box.lo.x+other.x-box.hi.x-origin.x,
            peer.box.lo.y+other.y-box.hi.y-origin.y});
        return !gap || FixturePlanes::InteriorEdges({0,0},{gap,0})*rise<span;
    }
};

// The surveyed cuts share a small set of translated native footprints.
// First test their bounding boxes against the cells actually read by
// ApproachConflict. A hit still goes through the full fixed-space test.
class RampObstacles {
    int stride_,low_=INT_MAX,high_=INT_MIN;
    std::vector<int> sums_;
    std::map<std::tuple<const RampShape*,int,int>,RampContact> shapes_;

public:
    RampObstacles(const MapDomain& ground,const FixedSpace& held,std::span<const Contour> contours)
        : stride_(ground.Extent()+1),sums_(stride_*stride_) {
        const auto mark=[&](Point p) {
            if (p.x>=0 && p.y>=0 && p.x<stride_-1 && p.y<stride_-1)
                sums_[(p.y+1)*stride_+p.x+1]=1;
        };
        for (const auto* part:{&held.body,&held.clearance}) for (auto p:*part) mark(p);
        for (auto [p,z]:held.treads) for (auto d:BackProbes) mark(p+d);
        for (auto [p,limit]:held.landingViews) mark(p);
        for (const auto* planes:{&held.approaches,&held.room.upper,&held.room.dryFeet,&held.landings,&held.faces})
            for (auto [p,z]:planes->Cells()) {
                mark(p);
                low_=std::min(low_,z);
                high_=std::max(high_,z);
            }
        for (const auto& part:held.exposed) for (Point p:part.footprint)
            MapGenConnections::ForEachTerrainViewHeightLimit({p.x,p.y},part.datum,INT_MAX,
                [&](MapGenConnections::XY xy,int) { mark({xy.first,xy.second}); });
        for (const auto& [port,area]:held.portSpace) if (port.side) {
            const auto e=ApproachEdge(port,1);
            mark(e.high);
            mark(e.Low());
        }
        for (const auto& wall:held.walls) if (wall.Wet()) for (auto e:wall.through) {
            auto at=e.Low();
            for (int n=0;n<ProfileFor(BoundaryFamily::Shore).ContactWidth();++n)
                mark(at=at+Direction[e.outward]);
        }
        // A fully covered enclosed face necessarily touches its first
        // edge, including when the ring winds in the opposite direction.
        for (const auto& c:contours) if (c.closed && !c.Edges().empty()) {
            mark(c.Edges().front().high);
            mark(c.Edges().front().Low());
        }
        for (int y=1;y<stride_;++y) {
            int row=0;
            for (int x=1;x<stride_;++x) {
                auto& total=sums_[y*stride_+x];
                row+=total;
                total=row+sums_[(y-1)*stride_+x];
            }
        }
    }
    bool Near(const RampPlacement& r) {
        const auto& shape=shapes_.try_emplace({r.shape,r.outward,r.datum},r,true).first->second;
        if (shape.walls || shape.low>shape.high) return true;
        // FixturePlanes::InteriorEdges leaves both endpoint cells out.
        const int span=low_>high_ ? 0 : std::max(high_-shape.low,shape.high-low_);
        const int gap=span>0 ? 2+(span-1)/ProfileFor(BoundaryFamily::Cliff).heightStep : 0;
        const Point margin{gap,gap};
        const auto a=r.origin+shape.box.lo-margin,b=r.origin+shape.box.hi+margin+Point{1,1};
        if (a.x<0 || a.y<0 || b.x>=stride_ || b.y>=stride_) return true;
        const auto at=[&](int x,int y){return sums_[y*stride_+x];};
        return at(b.x,b.y)-at(a.x,b.y)!=at(b.x,a.y)-at(a.x,a.y);
    }
};

static void RankSharedCuts(const MapSymmetry& action,int turn,std::vector<AccessCut>& options,
    const std::vector<AccessCut>& peers,const Contour* shared,const auto& supported,Point offset={})
{
    const auto top=[](const PlannedRamp& r){return r.origin+r.shape->upperLanding;};
    const auto foot=[](const PlannedRamp& r){return r.origin+r.shape->lowerLanding;};
    const auto gap=[](Point a,Point b){return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y));};
    // Group by the actual displacement, not just a compass heading.
    // All seats in a group have the same angular test and the same
    // translation between their two landing windows.
    struct Seat { Point high; const AccessCut* cut; };
    using Lines=std::map<Point,std::vector<Seat>>;
    std::map<std::pair<int,int>,Lines> costs;
    for (const auto& p : peers) {
        const auto& r=p.ramp;
        costs[{r.shape->lanes,RampSteps(*r.shape)}][foot(r)-top(r)].push_back({top(r),&p});
    }
    for (auto& [shape,lines]:costs) for (auto& [direction,line]:lines) {
        std::ranges::stable_sort(line,{},[](const Seat& s) { return std::pair{s.high,s.cut->score}; });
        line.erase(std::ranges::unique(line,{},&Seat::high).begin(),line.end());
    }
    // Price the peer domain once per physical lead, but keep the
    // disjointness test specific to each projected interval.
    std::map<std::pair<const RampShape*,Point>,std::vector<AccessCut*>> leads;
    for (auto& s:options) leads[{s.ramp.shape,s.ramp.origin}].push_back(&s);
    std::map<std::tuple<const RampShape*,int,int,bool>,RampContact> contacts;
    const auto contact=[&](const RampPlacement& r,bool full)->const RampContact& {
        return contacts.try_emplace({r.shape,r.outward,r.datum,full},r,full).first->second;
    };
    // Only the relative displacement matters for the two arms of the
    // same rim. Source intervals remain separate for DisjointCuts.
    std::map<std::tuple<const RampShape*,const RampShape*,Point>,bool> compatible;
    struct Match { std::pair<int,int> price; const AccessCut* peer; std::optional<bool> fits; int error; };
    std::vector<Match> matches;
    const RampShape* previous=nullptr;
    std::vector<const Lines::value_type*> directions;
    for (auto& [key,group]:leads) {
        const auto& r=group.front()->ramp;
        matches.clear();
        std::optional<FixedSpace> lead;
        const auto hi=action.Map(top(r),turn)+offset,lo=action.Map(foot(r),turn)+offset;
        const int steps=RampSteps(*r.shape),room=steps+CliffPortApproach;
        if (previous!=r.shape) {
            previous=r.shape;
            directions.clear();
            if (const auto at=costs.find({r.shape->lanes,steps});at!=costs.end())
                for (const auto& row:at->second)
                    if (action.SameApproach(foot(r)-top(r),row.first,turn)) directions.push_back(&row);
        }
        for (const auto* row:directions) {
            const auto& [step,line]=*row;
            const auto near=lo-step;
            const int x0=std::max(hi.x,near.x)-room,x1=std::min(hi.x,near.x)+room;
            const int y0=std::max(hi.y,near.y)-room,y1=std::min(hi.y,near.y)+room;
            if (x1<x0 || y1<y0) continue;
            for (auto it=std::ranges::lower_bound(line,Point{x0,y0},{},&Seat::high);
                it!=line.end() && it->high.x<=x1;++it) {
                const auto [a,other]=*it;
                if (a.y<y0 || a.y>y1) continue;
                const int error=std::max(gap(hi,a),gap(lo,a+step));
                matches.push_back({{other->reversals,other->score+error*room},other,{},error});
            }
        }
        std::ranges::make_heap(matches,std::greater<>{},&Match::price);
        auto next=matches.end();
        for (auto s:group) {
            int cost=INT_MAX;
            for (auto it=matches.end();it!=matches.begin();) {
                if (it==next) {
                    std::pop_heap(matches.begin(),next,[](const Match& a,const Match& b){return a.price>b.price;});
                    --next;
                }
                auto& m=*--it;
                const auto& other=m.peer->ramp;
                if (shared && !DisjointCuts(s->ramp,other,*shared)) continue;
                if (!m.fits) {
                    m.fits=supported(other);
                    if (*m.fits && shared && contact(r,false).Near(r.origin,contact(other,true),other.origin)) {
                        auto [result,fresh]=compatible.try_emplace({r.shape,other.shape,other.origin-r.origin});
                        if (fresh) {
                            if (!lead) lead=RampFrames(r);
                            result->second=!lead->ApproachConflict(other.Space());
                        }
                        m.fits=result->second;
                    }
                }
                if (*m.fits) {
                    cost=m.price.second;
                    s->reversals+=m.price.first;
                    s->orbitDrift+=m.error;
                    break;
                }
            }
            if (cost==INT_MAX) s->score=INT_MAX;
            else s->score+=cost;
        }
    }
    std::erase_if(options,[](const AccessCut& s){return s.score==INT_MAX;});
}

// A measured lead can be consumed by the actual placement as long as no
// guide or claim changed. Alternative bindings of the same two landings
// count only once, but remain in the domain for the joint curve edit.
struct AccessDomain {
    int playable=0,clear=0;
    std::vector<AccessCut> seats;
    std::size_t openings=0;
    std::vector<Contour> originalGuides;
};

// Locate both limits on one directed rim. The middle reference selects
// between complementary arcs. Reversing the brush keeps the same cut.
static CurveCut DrawnInterval(const Contour& contour,const RampRequest& request)
{
    const auto& edges=contour.Edges();
    const int n=int(edges.size());
    const auto station=[&](Point point) {
        const auto distance=[&](RimEdge e) {
            const auto d=e.high+e.Low()-point-point;
            return d.x*d.x+d.y*d.y;
        };
        return int(std::ranges::min_element(edges,{},distance)-edges.begin());
    };
    if (request.Circuit() || (request.arc.empty() && contour.closed && *request.lanes>=n-ShortestRampArc)) {
        if (!contour.closed) throw std::runtime_error("drawn circuit requires a closed dry cliff");
        const auto faces=Faces(contour);
        const auto& face=*std::ranges::max_element(faces,{},[](Face f){return f.last-f.first;});
        const int seam=((face.first+face.last+1)/2)%n;
        return {seam,seam+n-1};
    }
    const int middle=station(request.target);
    if (request.arc.empty()) {
        const int width=*request.lanes+ShortestRampArc;
        const int start=contour.closed ? (middle+n-width/2)%n : std::clamp(middle-width/2,0,std::max(n-width,0));
        return {start,start+width-1};
    }
    auto a=station(request.arc.front().Cell()),b=station(request.arc.back().Cell());
    if (a>b) std::swap(a,b);
    if (contour.closed && (middle<a || middle>b)) return {b,a+n};
    return {a,b};
}

// Survey as one continuous footprint. Each existing road remains an
// owner, with its original two mouths and one interval of the new course.
struct DrawnCourse {
    PlannedRamp band;
    std::vector<int> stations; // source station of each native frame
    std::map<int,std::size_t> owners; // first station -> original planned ramp
};

static void JoinDrawnPassages(const HeightField& ground,const Contour& contour,
    const DrawnCourse& course,std::span<PlannedRamp> fixed,const std::vector<bool>& reserved,
    std::deque<RampShape>& storage)
{
    const auto& [band,stations,starts]=course;
    const int n=int(contour.Edges().size()),size=band.last-band.first+1;
    const bool closed=band.shape->Circuit();
    const auto edge=[&](int i) { return contour.Edges()[(band.first+i)%n]; };
    std::map<Point,RampFrame> road;
    std::map<int,RampShape*> owners;
    for (auto it=starts.begin();it!=starts.end();++it) {
        const auto [first,index]=*it;
        auto& seat=fixed[index];
        const auto next=std::next(it);
        const int last=(next==starts.end() ? size+starts.begin()->first : next->first)-1;
        auto& shape=storage.emplace_back(*seat.shape);
        owners[first]=&shape;
        for (auto f:shape.frames) if (!f.wing) {
            f.offset=f.offset+seat.origin;
            road.emplace(f.offset,f);
        }
        shape.frames.clear();
        shape.reserve.clear();
        shape.course=band.shape->course;
        shape.joined={closed || first>0,closed || last<size-1};
        shape.ports={PortAtEdge(edge(first),true),PortAtEdge(edge(last),false)};
        for (auto& port:shape.ports) port.cell=port.cell-seat.origin;
        seat.first=(band.first+first)%n;
        seat.last=seat.first+(last-first);
        seat.shape=&shape;
    }
    const auto owner=[&](int station) {
        auto it=starts.upper_bound(station);
        if (it==starts.begin()) it=starts.end();
        return std::prev(it)->first;
    };
    std::map<Point,int> partition;
    for (std::size_t i=0;i<stations.size();++i) {
        auto frame=band.shape->frames[i];
        const auto p=frame.offset;
        if (auto it=road.find(p);it!=road.end()) {
            const auto& original=it->second;
            if (original.slope!=frame.slope || original.elevation!=frame.elevation)
                throw std::runtime_error("drawn slope disagrees with road grade"+SpaceConflict{p,"tread"}.Describe());
            frame=original;
            road.erase(it);
        } else if (!reserved.empty() && reserved[ground.Index(p)]) {
            throw std::runtime_error("drawn slope crosses a flat road or bank"+SpaceConflict{p,"tread"}.Describe());
        }
        const int key=owner(stations[i]);
        partition.emplace(p,key);
        frame.offset=p-fixed[starts.at(key)].origin;
        owners.at(key)->frames.push_back(frame);
    }
    if (!road.empty()) throw std::runtime_error("drawn slope misses a road tread"+SpaceConflict{road.begin()->first,"tread"}.Describe());

    // Distribute the actual outer skirt to the incident bodies. Internal
    // seams are direct mates and must not introduce a second rock apron.
    const auto adjacent=[&](Point p) {
        if (auto it=partition.find(p);it!=partition.end()) return it->second;
        for (int k=1;k<=CliffPortApproach;++k) for (auto step:Direction)
            if (auto it=partition.find(p+Offset(step,k));it!=partition.end()) return it->second;
        return owner(0);
    };
    for (auto p:band.shape->reserve) {
        const int key=adjacent(p);
        owners.at(key)->reserve.push_back(p-fixed[starts.at(key)].origin);
    }
    for (auto [p,z]:band.shape->treadClearance) {
        const int key=adjacent(p);
        auto& clear=owners.at(key)->treadClearance;
        const auto landing=std::pair{p-fixed[starts.at(key)].origin,z};
        if (std::ranges::find(clear,landing)==clear.end()) clear.push_back(landing);
    }
}

// Two consecutive road grades can pull the next tier up against the
// drawn rim. Keep the road sockets immobile and give the tread its shelf
// on the ordinary side of this cut, before selecting the final stations.
static void ClearTreadShelves(HeightField& ground,std::vector<Contour>& rims,std::size_t id,
    const RampRequest& request,const std::vector<bool>& reserved,
    const CurveRegionValues& wet,std::vector<PlannedRamp>& fixed,std::vector<Contour>& before)
{
    auto& rim=rims[id];
    const auto [first,last]=DrawnInterval(rim,request);
    const int n=int(rim.Edges().size());
    // Measure from the opposite incident cell, across the centre edge.
    constexpr int setback=1+RimTreadDepth+RampTierClearance;
    const auto visitSquare=[&](Point at,int radius,auto visit) {
        for (int dx=-radius;dx<=radius;++dx) for (int dy=-radius;dy<=radius;++dy) {
            const auto p=at+Point{dx,dy};
            if (ground.Contains(p)) visit(p);
        }
    };
    std::array<std::set<Point>,2> intrusions,landings;
    for (int i=first;i<=last;++i) {
        const auto edge=rim.Edges()[i%n];
        for (int side:{0,1}) visitSquare(side ? edge.Low() : edge.high,setback,[&](Point p) {
            const auto z=ground.Level(p);
            if (side ? z>rim.low+4 : z<rim.low) intrusions[side].insert(p);
            // On the inside of a bend the tread can sweep across a flat
            // approach even though the road grade fits its own straight.
            // Reserve the native tread depth on both sides of flat rows.
            const auto delta=p-(side ? edge.Low() : edge.high);
            if (!reserved.empty() && reserved[ground.Index(p)] && z==rim.low+(side ? 4 : 0) &&
                std::max(std::abs(delta.x),std::abs(delta.y))<=RimTreadDepth)
                landings[side].insert(p);
        });
    }
    const auto clear=[&](int side){return intrusions[side].empty() && landings[side].empty();};
    if (clear(0) && clear(1)) return;

    // Region labels and the obligations checked in FitRequiredSeat must
    // refer to the same original guides, including the unedited return.
    before=rims;
    auto locked=reserved;
    locked.resize(std::size_t(ground.Extent())*ground.Extent());
    const auto protect=[&](Point p) {
        if (ground.Contains(p)) locked[ground.Index(p)]=true;
        return true;
    };
    for (const auto& r:fixed) VisitRampFootprint(ground,r,protect);
    for (int i=last+1;i<first+n;++i) {
        const auto e=rim.Edges()[i%n];
        protect(e.high);
        protect(e.Low());
    }
    if (!wet.empty()) for (std::size_t i=0;i<locked.size();++i) if (wet[i]) locked[i]=true;
    for (int side:{0,1}) {
        if (clear(side)) continue;
        std::set<Point> patch;
        const auto include=[&](Point p) {
            if (ground.Level(p)==rim.low+(side ? 0 : 4)) patch.insert(p);
        };
        for (auto q:intrusions[side]) visitSquare(q,setback,include);
        for (auto q:landings[side]) visitSquare(q,RimTreadDepth,include);
        // The neighbouring grade also needs room beyond both of its
        // sockets. Its approach is already one cell inside the shelf.
        for (const auto& r:fixed) if (r.datum==rim.low+(side ? 4 : -4)) {
            const auto space=RampFrames(r);
            for (const auto [q,z]:space.approaches.Cells()) {
                if (std::ranges::any_of(intrusions[side],[&](Point p) {
                    const auto v=q-p;
                    return std::max(std::abs(v.x),std::abs(v.y))<=setback;
                })) visitSquare(q,setback-1,include);
            }
        }
        if (patch.empty()) continue;
        const std::vector<Point> footprint(patch.begin(),patch.end());
        ContourEditor(ground,rim,locked).MakeRoom({footprint,side},setback);
    }
    BindRampPorts(before,rims,fixed);
}

// A drawn band uses the original intervening turns. Only its two native
// shoulders have to be axial. Project each from the first internal tread
// and let the common insertion editor join the ordinary arms to the ports.
static DrawnCourse SurveyDrawnCourse(const HeightField& ground,const Contour& contour,
    std::size_t id,const CliffRules& rules,const RampRequest& request,const RampClaims& claims,
    const CurveRegionValues& wet,const std::vector<bool>& reserved,std::deque<RampShape>& storage,
    std::span<PlannedRamp> fixed)
{
    auto [first,last]=DrawnInterval(contour,request);
    const int n=int(contour.Edges().size());
    const auto edge=[&](int i) { return contour.Edges()[i%n]; };
    // A brush endpoint on a grade terminates at the existing outer wing.
    // Preserve its socket and all its lanes instead of trying to put a
    // second shoulder in the carriageway.
    // A short overrun cannot hold another wing and its straight lead.
    // Snap it back only when the drawn interval spans the actual grade.
    constexpr int reach=ShortestRampArc/2+RimTreadDepth;
    bool keepFirst=false,keepLast=false;
    if (last-first+1<n) {
        for (const auto& seat:claims.byContour[id]) if (seat.pathNode && seat.shape->passage) {
            const int span=seat.last-seat.first;
            const int start=(first-seat.first+n)%n,finish=(last-seat.first+n)%n;
            if (start<=span) { first-=start; keepFirst=true; }
            else if (n-start<=reach && last-first>=n-start+span) {
                first+=n-start; keepFirst=true;
            }
            if (finish<=span || (finish<=span+reach && last-first>=finish)) {
                last+=span-finish; keepLast=true;
            }
        }
        if (first<0) { first+=n; last+=n; }
        if (contour.closed && last-first+1>=n) last=first+n-1;
    }
    const int count=last-first+1;
    const bool circuit=contour.closed && count==n;
    const auto problem=[&](const char* reason) {
        const auto p=request.target;
        return std::runtime_error(std::string(reason)+" at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
    };
    if (count<=ShortestRampArc || count>n || (!contour.closed && last>=n))
        throw problem("insufficient drawn cliff length");
    std::vector<RimEdge> arc;
    if (circuit) {
        for (int i=first;i<=last;++i) arc.push_back(edge(i));
    } else {
        // A wing takes three cells plus the two rows that establish
        // its vertex profile before the first change of direction.
        const auto shoulder=[&](int from,int sign) {
            const auto target=edge(from).high;
            int score=INT_MAX,chosen=-1;
            for (int shift=1;shift<count/2;++shift) {
                const int i=from+sign*shift;
                const auto e=edge(i);
                const auto tangent=Direction[(e.outward+1)%4];
                const auto port=e.high-Offset(tangent,sign*reach);
                const auto delta=port-target;
                if (std::max(std::abs(delta.x),std::abs(delta.y))>CliffPortApproach+1) continue;
                const auto socket=PortAtEdge({port,e.outward},sign>0);
                const auto clear=[&](Point p) {
                    return ground.Contains(p) && (reserved.empty() || !reserved[ground.Index(p)]);
                };
                if (!std::ranges::all_of(rules.Wing(socket).frames,[&](const RampFrame& f) {
                    const auto p=port+f.offset;
                    if (!clear(p) || claims.occupied[ground.Index(p)]) return false;
                    for (auto step:Direction) if (!clear(p+step) || !clear(p+step+step)) return false;
                    return true;
                })) continue;
                if (!VisitRampExit(socket,clear)) continue;
                const int cost=4*(delta.x*delta.x+delta.y*delta.y)+std::abs(shift-reach);
                if (cost<score) { chosen=i;score=cost; }
            }
            if (chosen<0) throw problem("no free shoulder for drawn ramp");
            return chosen;
        };
        const int a=keepFirst ? first+reach : shoulder(first,1);
        const int b=keepLast ? last-reach : shoulder(last,-1);
        const auto extend=[&](RimEdge e,int k) {
            e.high=e.high+Offset(Direction[(e.outward+1)%4],k);
            arc.push_back(e);
        };
        for (int k=-reach;k<0;++k) extend(edge(a),k);
        for (int i=a;i<=b;++i) arc.push_back(edge(i));
        for (int k=1;k<=reach;++k) extend(edge(b),k);
    }
    const auto inlet=PortAtEdge(arc.front(),true),outlet=PortAtEdge(arc.back(),false);
    std::vector<int> stations;
    auto shape=RimRamp(rules,arc,{inlet,outlet},circuit,stations);
    if (!shape) throw problem("incompatible drawn slope profile");
    const Contour course{contour.low,circuit,arc};
    std::optional<Point> conflict;
    if (!StampOnRim(rules,ground,course,0,int(arc.size())-1,*shape,&conflict)) {
        if (conflict) {
            const auto level=ground.Level(*conflict);
            const bool tier=level!=HeightField::Outside && level!=contour.low && level!=contour.low+4;
            throw std::runtime_error(SpaceConflict{*conflict,tier ? "drawn slope meets adjacent tier" :
                "drawn slope landing mismatch"}.Describe());
        }
        throw problem("no landing space for drawn ramp");
    }
    auto& owned=storage.emplace_back(std::move(*shape));
    PlannedRamp ramp{{&owned,{},contour.low,arc.front().outward,id,first,last}};
    if (!RampWalkInsideLocalSize(ground,ramp) || !DryRampFootprint(ground,wet,ramp))
        throw problem("drawn ramp needs two dry playable landings");
    DrawnCourse courseResult{ramp,std::move(stations)};
    for (std::size_t k=0;k<fixed.size();++k) {
        const auto& prior=fixed[k];
        if (prior.contour!=id || DisjointCuts(ramp,prior,contour)) continue;
        if (!prior.pathNode || !prior.shape->passage || prior.shape->course!=RampShape::Course::Standard)
            throw problem("drawn ramp overlaps another entrance");
        // Partition one edge inside the old outer wing. This seam is on
        // a straight run and cannot divide any of the grade's road cells.
        const auto it=std::ranges::find(arc,edge(prior.first+1));
        if (it==arc.end() || std::ranges::find(arc,edge(prior.last-1))==arc.end())
            throw problem("drawn ramp overlaps the end of a road crossing");
        courseResult.owners.emplace(int(it-arc.begin()),k);
    }
    if (!circuit) {
        auto& owners=courseResult.owners;
        if (!owners.empty() && owners.begin()->first!=0) {
            const auto firstOwner=owners.begin()->second;
            owners.erase(owners.begin());
            owners.emplace(0,firstOwner);
        }
        courseResult.band.replacement=std::move(arc);
    }
    if (courseResult.owners.empty()) {
        if (!claims.Fits(ground,contour,ramp)) throw problem("drawn ramp overlaps another entrance");
        if (!reserved.empty()) VisitApproach(ground,ramp,[&](Point p) {
            if (reserved[ground.Index(p)]) throw std::runtime_error(
                SpaceConflict{p,"drawn ramp overlaps a reserved crossing or bank"}.Describe());
            return true;
        });
    }
    return courseResult;
}

static bool FitRequiredSeat(HeightField& ground,std::vector<Contour>& contours,const CliffRules& rules,const LandRegions& land,
    const CurveRegionValues& wet,const std::vector<bool>& reserve,std::pair<int,int> sides,std::size_t id,
    const FixedSpace& held,const RampClaims& claims,std::vector<PlannedRamp>& fixed,
    std::vector<Point>& clearance,std::string& diagnosis,const PlannedRamp* anchor=nullptr,int turn=0,
    std::span<const AccessSeat> family={},int familyWidth=0,bool additional=false,
    std::optional<Point> originalAxis={},bool preferTrail=false,AccessDomain* measured=nullptr,
    const RampRequest* request=nullptr)
{
    auto locked=reserve;
    locked.resize(land.labels.size());
    for (const auto& ramp : fixed)
        VisitApproach(ground,ramp,[&](Point at) { locked[ground.Index(at)]=true; return true; });
    const auto& guides=measured && !measured->originalGuides.empty() ? measured->originalGuides : contours;
    const auto required=MainCliffPairs(ground,land,guides);
    const auto landmarks=SurveyLandInterior(ground,land,fixed,false).landmarks;
    for (const auto& [pair,owner] : required) {
        locked[ground.Index(landmarks[pair.first])]=true;
        locked[ground.Index(landmarks[pair.second])]=true;
    }

    int playable=0,clear=0,compatible=0,joined=0,regionLinks=0,matchingLandings=0,landings=0;
    std::string nearestConflict;
    const auto fronts=ground.symmetry.Fronts(contours);
    const int period=ground.symmetry.AccessOrder(fronts.at(id));
    const bool closes=ground.symmetry.Enabled() && turn*period/ground.symmetry.order+1==period;
    // A companion on an adjacent tier can have two free landings yet
    // run a wing or a socket into an existing entrance. Use the same
    // physical support test before pricing the lead wall. Multiple
    // projected intervals can describe the same physical footprint.
    std::map<std::tuple<std::size_t,const RampShape*,Point>,SpaceConflict> approachFits;
    const auto supported=[&](const PlannedRamp& ramp) {
        auto [cached,fresh]=approachFits.try_emplace({ramp.contour,ramp.shape,ramp.origin});
        if (fresh) {
            const auto space=ramp.Space();
            cached->second=held.ApproachConflict(space);
            if (!cached->second && !PreservesEnclosedFaces(contours,ramp.contour,space))
                cached->second={ramp.origin,"enclosed face covered by ramp"};
        }
        return !cached->second;
    };
    if (measured) { playable=measured->playable; clear=measured->clear; }
    auto seats=measured ? std::move(measured->seats) :
        SurveyAccessCuts(ground,contours,rules,land,wet,reserve,sides,id,held,claims,fixed,
            anchor,turn,fronts,playable,clear,closes,familyWidth,additional,originalAxis,preferTrail,request);
    for (int k=1;k<int(family.size()) && !seats.empty();++k) {
        const auto& [other,peer]=family[k];
        // An entrance on a shared circuit still needs a compatible
        // width and facing at every other approach. Compare its physical
        // landing domain before choosing a width. The interval order is
        // checked separately on the rebound rim, just as for other peers.
        // Unnamed shared rims have the same two approach obligations.
        const int rotation=k*ground.symmetry.order/period;
        int surveyed=0,free=0;
        // Surveying a domain does not append a member. Check cyclic
        // order when the preceding cuts actually exist in fixed.
        const auto options=SurveyAccessCuts(ground,contours,rules,land,wet,reserve,other,peer,held,
            claims,fixed,nullptr,rotation,fronts,surveyed,free,false,familyWidth,additional,
            peer==id ? originalAxis : std::nullopt,preferTrail);
        RankSharedCuts(ground.symmetry,rotation,seats,options,peer==id ? &contours[id] : nullptr,supported);
    }
    std::ranges::stable_sort(seats,{},[](const AccessCut& s) { return std::tuple{s.clipped,s.reversals,s.score}; });
    std::vector<CurveInsertion> prior;
    for (const auto& earlier : fixed) {
        auto& kept=prior.emplace_back(InsertRamp(earlier));
        kept.retainLandings=kept.replacement.empty();
    }
    for (const auto& seat : seats) {
        auto ramp=seat.ramp;
        if (!supported(ramp)) {
            if (nearestConflict.empty())
                nearestConflict="; "+approachFits.at({ramp.contour,ramp.shape,ramp.origin}).Describe();
            continue;
        }
        ++compatible;
        auto surface=ground;
        auto edited=contours;
        auto inserts=prior;
        auto& placed=inserts.emplace_back(InsertRamp(ramp));
        if (ramp.shape->course==RampShape::Course::Standard) {
            const auto tangent=Direction[(ramp.outward+1)%4];
            for (int i=0; i<Span(*ramp.shape); ++i)
                placed.replacement.push_back({seat.wall+Offset(tangent,i),ramp.outward});
            SupportStraightRamp(ramp,placed);
        }
        std::string conflict;
        if (!ConnectCurveInsertions(surface,edited,inserts,CliffPortApproach,locked,nullptr,nullptr,&conflict)) {
            if (nearestConflict.empty()) nearestConflict=conflict.empty() ? "; invalid cut or socket" : std::move(conflict);
            continue;
        }
        // The fitted wall can consume a different interval from the
        // proposal. Only that interval may pass between its own frames.
        const auto& arc=placed.connection;
        const auto& fittedRim=edited[arc.contour];
        if (!LeavesOrdinaryArcs(fittedRim,arc.cut,RampFrames(ramp))) {
            if (nearestConflict.empty()) nearestConflict="; ordinary return trapped inside ramp";
            continue;
        }
        // This insertion owns no neighbouring region. A newly coincident
        // edge would silently replace the other bank's two incident sides.
        if (!wet.empty()) {
            const auto& profile=ProfileFor(fittedRim);
            const auto right=profile.SurfaceForSide(fittedRim,BoundaryProfile::RightLayer).waterOwner;
            const auto left=profile.SurfaceForSide(fittedRim,BoundaryProfile::LeftLayer).waterOwner;
            const auto mismatch=std::ranges::find_if(fittedRim.Edges(),[&](const RimEdge& e) {
                return e.InMap(surface) && (wet[surface.Index(e.high)]!=right || wet[surface.Index(e.Low())]!=left);
            });
            if (mismatch!=fittedRim.Edges().end()) {
                if (nearestConflict.empty()) nearestConflict="; changed water contact at ("+
                    std::to_string(mismatch->high.x)+","+std::to_string(mismatch->high.y)+")";
                continue;
            }
        }
        ++joined;
        const auto fitted=PlayableLand(surface,wet);
        // Keep the original access obligations. Shrinking either face
        // below the survey threshold must not make a missing link vanish
        // from the next survey or exempt its landing from a walk check.
        const auto retained=MainCliffPairs(surface,fitted,edited);
        if (std::ranges::any_of(required,[&](const auto& pair) {
            const auto [upper,lower]=pair.first;
            return !retained.contains({fitted.labels[surface.Index(landmarks[upper])],fitted.labels[surface.Index(landmarks[lower])]});
        })) continue;
        ++regionLinks;
        const auto fittedInterior=SurveyLandInterior(surface,fitted,fixed);
        LandingWalks walks(surface,fitted,fittedInterior);
        const int upper=fitted.At(surface,ramp.origin+ramp.shape->upperLanding);
        const int lower=fitted.At(surface,ramp.origin+ramp.shape->lowerLanding);
        const auto successor=[&](int prior) {
            std::vector<int> overlap(fitted.area.size());
            for (std::size_t cell=0; cell<land.labels.size(); ++cell)
                if (land.labels[cell]==prior && fitted.labels[cell]>=0) ++overlap[fitted.labels[cell]];
            const auto largest=std::ranges::max_element(overlap);
            return largest==overlap.end() || !*largest ? -1 : static_cast<int>(largest-overlap.begin());
        };
        if (upper!=successor(sides.first) || lower!=successor(sides.second)) continue;
        ++matchingLandings;
        if (!walks.KeepsWalks(ramp,upper,lower) ||
            !claims.KeepsFloorLinks(surface,fitted,std::span(&ramp,1))) continue;
        ++landings;
        auto adjusted=fixed;
        try {
            BindRampPorts(contours,edited,adjusted);
            // Rebinding an older through-cut can rotate the closed
            // circuit. Locate the newly inserted seam on that same
            // final circuit, never copy its pre-rotation indices.
            ramp.contour=arc.contour;
            const auto cut=LocateFixedCurveCut(edited[ramp.contour],arc.ports);
            if (cut.last-cut.first!=arc.cut.last-arc.cut.first) continue;
            ramp.first=cut.first;
            ramp.last=cut.last;
        } catch (const std::runtime_error&) { continue; }
        ramp.replacement.clear();
        adjusted.push_back(ramp);
        // A fitted family is binding when its final member is chosen.
        // It must preserve cyclic incidence just like a natural family.
        if (closes && !PassageOrder::Ramps(ground.symmetry,edited,fronts,adjusted)) continue;
        if (!KeepsTerraceCircuits(surface,wet,adjusted)) continue;
        if (!claims.banks.empty()) {
            RampClaims combined(fitted.labels.size(),edited.size(),claims.banks);
            for (const auto& r:adjusted) combined.Mark(surface,r,true);
            WalkRegions joint(surface);
            joint.Refresh(surface,fitted.labels,combined.frames);
            if (!combined.KeepsBanks(surface,fitted,fittedInterior,joint)) continue;
        }
        clearance.insert(clearance.end(),placed.reservation.begin(),placed.reservation.end());
        fixed=std::move(adjusted);
        ground=std::move(surface);
        contours=std::move(edited);
        return true;
    }
    diagnosis="; usable LocalSize footprints "+std::to_string(playable)+", free "+std::to_string(clear)
        +", paired "+std::to_string(seats.size())+", compatible "+std::to_string(compatible)
        +", joined curves "+std::to_string(joined)
        +", retained regions "+std::to_string(regionLinks)
        +", matching landing regions "+std::to_string(matchingLandings)
        +", landing paths "+std::to_string(landings)+nearestConflict;
    return false;
}

// For a required connection which lacks a natural family of seats, fit
// the entire set of native walls on the planning draft. A member is located
// by the two directed faces of a contour, not by its array index or angle.
static std::vector<AccessSeat> RelatedAccess(const HeightField& map,const LandRegions& land,
    std::span<const Contour> contours,const std::map<std::pair<int,int>,std::size_t>& required,
    AccessSeat first)
{
    const auto& action=map.symmetry;
    std::vector<AccessSeat> group{first};
    if (!action.Enabled()) return group;
    const auto peers=action.RimPeers(contours);
    // One contour can meet several visible pairs of land components.
    // Select the peer rim first, then distinguish contacts along it.
    const auto anchor=[&](const AccessSeat& s) {
        double x=0,y=0;
        int count=0;
        const auto& rim=contours[s.second];
        for (int i=0;i<int(rim.Edges().size());++i) {
            if (s.first!=AccessContact(map,land,rim,i)) continue;
            const auto& e=rim.Edges()[i];
            x+=e.high.x;
            y+=e.high.y;
            ++count;
        }
        return std::pair{x/std::max(1,count),y/std::max(1,count)};
    };
    const auto [x,y]=anchor(first);
    auto owner=first.second;
    const int period=action.AccessOrder(action.Fronts(contours).at(owner));
    for (int k=1;k<period;++k) {
        owner=peers.at(owner);
        if (owner>=contours.size()) break;
        const auto [a,b]=action.Project(x,y,k*action.order/period);
        std::optional<AccessSeat> best;
        double distance=std::numeric_limits<double>::max();
        // A clipped end can still be the other half of a required
        // opening. Area sets obligations, not the identity of a contact.
        // Use it to break ties between equally close contacts only.
        std::set<std::pair<int,int>> seen;
        const auto& rim=contours[owner];
        for (int i=0;i<int(rim.Edges().size());++i) {
            const auto sides=AccessContact(map,land,rim,i);
            if (sides.first<0 || sides.second<0 || !seen.insert(sides).second) continue;
            const AccessSeat candidate{sides,owner};
            const auto [u,v]=anchor(candidate);
            const double error=std::hypot(a-u,b-v);
            if (error<distance || (error==distance && required.contains(sides) &&
                best && !required.contains(best->first))) {
                distance=error;
                best=candidate;
            }
        }
        if (!best) break;
        group.push_back(*best);
    }
    return group;
}

static bool FitAccessFamily(HeightField& ground,std::vector<Contour>& contours,const CliffRules& rules,
    const LandRegions& land,const CurveRegionValues& wet,const std::vector<bool>& waterReserve,
    const std::vector<AccessSeat>& group,const LandInterior& interior,FixedSpace& held,const RampClaims& claims,
    std::vector<PlannedRamp>& fixed,std::vector<Point>& clearance,std::string& diagnosis,
    int familyWidth=0,bool additional=false,bool preferTrail=false,AccessDomain* measured=nullptr)
{
    const auto& action=ground.symmetry;
    const auto firstRim=group.front().second;
    const auto fronts=action.Fronts(contours);
    const int front=fronts.at(firstRim);
    const int period=action.AccessOrder(front);
    if (int(group.size())!=period || action.order%period) {
        diagnosis="; no matching local regions on every turn";
        return false;
    }
    if (!action.Enabled()) {
        const auto& [sides,id]=group.front();
        if (!FitRequiredSeat(ground,contours,rules,land,wet,waterReserve,sides,id,held,claims,fixed,clearance,diagnosis,
            nullptr,0,{},familyWidth,additional,{},preferTrail,measured))
            return false;
        held.Add(RampFrames(fixed.back()));
        return true;
    }
    auto surface=ground;
    auto rims=contours;
    auto placed=fixed;
    auto space=held;
    std::vector<Point> used;
    const ApproachIntervals original(action,front,contours[firstRim]);

    // Choose the whole entrance family before committing any member. A
    // sequential placement changes the shared rim and adds its own approach
    // reservations to `locked`, which can strand the mirror partner of an
    // individually valid first cut. Survey each member's domain once, pair
    // physically disjoint peers near the projected landings, and insert one
    // complete set into a single local curve update.
    auto locked=waterReserve;
    locked.resize(land.labels.size());
    for (const auto& ramp : fixed)
        VisitApproach(ground,ramp,[&](Point at) { locked[ground.Index(at)]=true; return true; });
    const auto required=MainCliffPairs(ground,land,contours);
    const auto& landmarks=interior.landmarks;
    for (const auto& [pair,owner] : required) {
        locked[ground.Index(landmarks[pair.first])]=true;
        locked[ground.Index(landmarks[pair.second])]=true;
    }
    std::vector<CurveInsertion> prior;
    for (const auto& earlier : fixed) {
        auto& kept=prior.emplace_back(InsertRamp(earlier));
        kept.retainLandings=kept.replacement.empty();
    }
    const auto priorCount=prior.size();
    RampObstacles obstacles(ground,held,contours);
    std::map<std::tuple<std::size_t,const RampShape*,Point>,SpaceConflict> approachFits;
    const auto supported=[&](const PlannedRamp& ramp) {
        auto [cached,fresh]=approachFits.try_emplace({ramp.contour,ramp.shape,ramp.origin});
        if (fresh && obstacles.Near(ramp)) {
            const auto s=ramp.Space();
            cached->second=held.ApproachConflict(s);
            if (!cached->second && !PreservesEnclosedFaces(contours,ramp.contour,s))
                cached->second={ramp.origin,"enclosed face covered by ramp"};
        }
        return !cached->second;
    };
    int playable=0,clear=0;
    std::vector<std::vector<AccessCut>> options(period);
    for (int k=0;k<period;++k) {
        const auto& [sides,id]=group[k];
        const int rotation=k*action.order/period;
        if (!k && measured) {
            options[k]=std::move(measured->seats);
            playable=measured->playable;
            clear=measured->clear;
            continue;
        }
        options[k]=SurveyAccessCuts(ground,contours,rules,land,wet,waterReserve,sides,id,held,claims,fixed,
            nullptr,rotation,fronts,playable,clear,false,familyWidth,additional,
            id==firstRim && !original.targets.empty() ? std::optional<Point>(original.targets.front()) : std::nullopt,
            preferTrail);
    }
    // A clipped rim may correspond to a different part of the peer
    // shelf. Align the two contact domains before comparing landing
    // offsets. Keep the same neighbourhood for both ends of a grade.
    std::vector<Point> offsets(period);
    for (int k=1;k<period;++k) {
        if (group[k].second==firstRim || options[k].empty() || options.front().empty()) continue;
        const int turn=k*action.order/period;
        Envelope from,to;
        for (auto& c:options.front()) from.Add(action.Map(c.wall,turn));
        for (auto& c:options[k]) to.Add(c.wall);
        if (from.Meets(to)) continue;
        const Point centre{(from.lo.x+from.hi.x)/2,(from.lo.y+from.hi.y)/2};
        const auto nearest=std::ranges::min_element(options[k],{},[&](const auto& c){
            const auto d=c.wall-centre;
            return d.x*d.x+d.y*d.y;
        });
        offsets[k]=nearest->wall-centre;
    }
    // Compare the whole family's landing costs before choosing a lead.
    // A cheap lead can force every other entrance to the end of a shelf.
    for (int k=1;k<period && !options[0].empty();++k)
        RankSharedCuts(action,k*action.order/period,options[0],options[k],
            group[k].second==firstRim ? &contours[firstRim] : nullptr,supported,offsets[k]);
    // The projected station is only an aim. Prefer a family that
    // preserves its actual landing offsets over one that independently
    // pulls every member to the opposite edge of its allowed interval.
    std::ranges::stable_sort(options[0],{},[](const AccessCut& s) {
        return std::tuple{s.clipped,s.reversals,s.orbitDrift,s.score};
    });
    std::map<const AccessCut*,FixedSpace> optionSpaces;
    const auto spaceOf=[&](const AccessCut* c)->const FixedSpace& {
        auto [it,fresh]=optionSpaces.try_emplace(c);
        if (fresh) it->second=c->ramp.Space();
        return it->second;
    };
    const auto top=[](const PlannedRamp& r) { return r.origin+r.shape->upperLanding; };
    const auto foot=[](const PlannedRamp& r) { return r.origin+r.shape->lowerLanding; };
    const auto gap=[](Point a,Point b) { return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y)); };
    const auto floorDiv=[](int value,int divisor) {
        return value>=0 ? value/divisor : -((-value+divisor-1)/divisor);
    };
    const auto normalizeDirection=[](Point d) {
        const int g=std::gcd(std::abs(d.x),std::abs(d.y));
        return g ? Point{d.x/g,d.y/g} : Point{1,0};
    };
    // Support, disjointness and the approach direction depend only on the
    // fixed seats and the member shape. Group eligible members by those
    // keys and bucket their top landing so each lead cut only scans the
    // `room` neighbourhood instead of every surveyed candidate.
    struct PairingIndex {
        std::map<std::pair<int,int>,std::map<Point,std::map<std::pair<int,int>,std::vector<int>>>> groups;
    };
    std::vector<PairingIndex> pairing(period);
    for (int k=1;k<period;++k) {
        for (std::size_t i=0;i<options[k].size();++i) {
            const auto& cand=options[k][i];
            if (!supported(cand.ramp)) continue;
            if (!claims.Disjoint(cand.ramp,contours[cand.ramp.contour])) continue;
            const int lanes=cand.ramp.shape->lanes;
            const int steps=RampSteps(*cand.ramp.shape);
            const int bucket=std::max(1,steps+CliffPortApproach);
            const Point a=top(cand.ramp),b=foot(cand.ramp);
            pairing[k].groups[{lanes,steps}][normalizeDirection(b-a)]
                [{floorDiv(a.x,bucket),floorDiv(a.y,bucket)}].push_back(static_cast<int>(i));
        }
    }

    std::vector<int> cellStamp(land.labels.size(),0);
    int cellToken=0;
    bool groupPlaced=false;
    int paired=0,joined=0;
    std::string nearestConflict;
    std::map<const AccessCut*,CurveInsertion> insertCache;
    const auto skeletonOf=[&](const AccessCut* cut)->const CurveInsertion& {
        const auto [it,fresh]=insertCache.try_emplace(cut);
        if (fresh) {
            const auto& ramp=cut->ramp;
            auto& ins=it->second;
            ins=InsertRamp(ramp);
            const auto tangent=Direction[(ramp.outward+1)%4];
            for (int i=0; i<Span(*ramp.shape); ++i)
                ins.replacement.push_back({cut->wall+Offset(tangent,i),ramp.outward});
            SupportStraightRamp(ramp,ins);
        }
        return it->second;
    };
    static const int orderPruneMode=[] {
        char* env=nullptr; std::size_t len=0;
        if (_dupenv_s(&env,&len,"NG_ORDER_PRUNE")!=0 || !env) return 1;
        const int mode=env[0]=='0' ? 0 : (env[0]=='2' ? 2 : 1);
        free(env);
        return mode;
    }(); // 0=off, 1=enabled, 2=shadow (compute but never skip)
    long orderPrePruned=0;
    struct OrderShadow {
        long predictedImpossible=0, predictedCoupled=0, predictedNonCoupled=0;
        long actualConnectFailed=0, actualOrderFailed=0, actualOrderPassed=0, actualAccepted=0;
        long falseOrderPrediction=0, falseCandidateRejection=0;
        long impossibleConnectFail=0, impossibleOrderFail=0, impossibleOrderPass=0, impossibleAccepted=0;
        // Outcome of candidates whose prediction was Impossible but coupled:
        // an order pass after real reconnection is a candidate the old
        // early prune would have rejected wrongly.
        long coupledConnectFail=0, coupledOrderFail=0, coupledOrderPass=0;
        long coupledContourMoved=0, coupledLog=0;
        long coupledOrderFailImpossible=0, coupledOrderFailUndetermined=0;
        // Every coupled candidate ends in exactly one of these terminal states.
        long coupledOrdinaryArcFail=0, coupledWaterFail=0, coupledBindFail=0;
        long coupledCutLocateFail=0, coupledCutLengthFail=0;
        long coupledRetainedFail=0, coupledMemberFail=0, coupledLandingWalkFail=0, coupledAccepted=0;
        long CoupledTerminalSum() const {
            return coupledConnectFail+coupledOrdinaryArcFail+coupledWaterFail+coupledBindFail
                +coupledCutLocateFail+coupledCutLengthFail+coupledOrderFail
                +coupledRetainedFail+coupledMemberFail+coupledLandingWalkFail+coupledAccepted;
        }
    } orderShadow;
    static const bool orderPreLog=[] { char* e=nullptr; std::size_t n=0; return _dupenv_s(&e,&n,"NG_ORDER_DIAG")==0 && e && e[0]=='1'; }();
    struct OrderPreReport { long& n; OrderShadow& sh; bool log; ~OrderPreReport() {
        if (!log) return;
        fprintf(stderr,"ORDERPRE pruned=%ld predImp=%ld predCoupled=%ld predNonCoupled=%ld connectFail=%ld orderFail=%ld orderPass=%ld accepted=%ld falseOrder=%ld falseReject=%ld impConnectFail=%ld impOrderFail=%ld impOrderPass=%ld impAccepted=%ld coupledConnectFail=%ld coupledOrderFail=%ld coupledOrderPass=%ld coupledContourMoved=%ld coupledFailImpossible=%ld coupledFailUndetermined=%ld coupledOrdinaryArcFail=%ld coupledWaterFail=%ld coupledBindFail=%ld coupledCutLocateFail=%ld coupledCutLengthFail=%ld coupledRetainedFail=%ld coupledMemberFail=%ld coupledLandingWalkFail=%ld coupledAccepted=%ld coupledConserved=%d\n",
            n,sh.predictedImpossible,sh.predictedCoupled,sh.predictedNonCoupled,
            sh.actualConnectFailed,sh.actualOrderFailed,sh.actualOrderPassed,sh.actualAccepted,
            sh.falseOrderPrediction,sh.falseCandidateRejection,
            sh.impossibleConnectFail,sh.impossibleOrderFail,sh.impossibleOrderPass,sh.impossibleAccepted,
            sh.coupledConnectFail,sh.coupledOrderFail,sh.coupledOrderPass,sh.coupledContourMoved,
            sh.coupledOrderFailImpossible,sh.coupledOrderFailUndetermined,
            sh.coupledOrdinaryArcFail,sh.coupledWaterFail,sh.coupledBindFail,
            sh.coupledCutLocateFail,sh.coupledCutLengthFail,sh.coupledRetainedFail,
            sh.coupledMemberFail,sh.coupledLandingWalkFail,sh.coupledAccepted,
            sh.CoupledTerminalSum()==sh.predictedCoupled ? 1 : 0);
    } } orderPreReport{orderPrePruned,orderShadow,orderPreLog};
    // On a shared closed rim a disjoint source cut belongs to the gap
    // between two retained contacts. Its rotational image must use the image
    // gap. Pair by that gap before choosing the cheapest seat: a cheaper
    // seat across a fixed port would hide every valid mate in this bucket.
    // No assumption about rebinding a coupled edit on other rims.
    std::optional<PassageOrder> intervals;
    if (orderPruneMode==1 && period>1 && !action.Reflection() && contours[firstRim].closed &&
        (!fixed.empty() || !action.approaches.empty()) &&
        std::ranges::all_of(group,[&](const auto& member) { return member.second==firstRim; }) &&
        std::ranges::all_of(action.approaches,[&](const auto& a) {
            return a.contour!=firstRim || (a.next<action.approaches.size() && action.approaches[a.next].contour==firstRim);
        }) &&
        PassageOrder::Ramps(action,contours,fronts,fixed))
        intervals.emplace(action,contours,fixed);
    for (const auto& firstCut : options[0]) {
        if (!supported(firstCut.ramp)) continue;
        if (!claims.Disjoint(firstCut.ramp,contours[firstCut.ramp.contour])) continue;
        const auto& r0=firstCut.ramp;
        const Point top0=top(r0),foot0=foot(r0);
        const int steps=RampSteps(*r0.shape),room=steps+CliffPortApproach;
        std::vector<const AccessCut*> chosen(period,nullptr);
        chosen[0]=&firstCut;
        bool complete=true;
        ++cellToken;
        VisitRampFootprint(ground,firstCut.ramp,[&](Point at) { cellStamp[ground.Index(at)]=cellToken; return true; });
        FixedSpace memberSpace;
        memberSpace.Add(RampFrames(firstCut.ramp));
        for (int k=1;k<period;++k) {
            const int rotation=k*action.order/period;
            const auto hi=action.Map(top0,rotation)+offsets[k],lo=action.Map(foot0,rotation)+offsets[k];
            const AccessCut* best=nullptr;
            std::vector<int> matches;
            if (const auto shapeIt=pairing[k].groups.find({r0.shape->lanes,steps});
                shapeIt!=pairing[k].groups.end()) {
                const int bucket=std::max(1,room);
                const int bx=floorDiv(hi.x,bucket),by=floorDiv(hi.y,bucket);
                for (const auto& [direction,buckets] : shapeIt->second) {
                    if (!action.SameApproach(foot0-top0,direction,rotation)) continue;
                    for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy) {
                        const auto cellIt=buckets.find({bx+dx,by+dy});
                        if (cellIt==buckets.end()) continue;
                        matches.insert(matches.end(),cellIt->second.begin(),cellIt->second.end());
                    }
                }
            }
            // Price candidates cheaply first, then test the expensive
            // disjointness and approach constraints in ascending order.
            // The first passing candidate is the same minimum the full scan
            // would pick, including ties on score and options order.
            std::vector<std::tuple<int,int,int,int,int>> ranked;
            ranked.reserve(matches.size());
            for (const int index : matches) {
                const auto& cand=options[k][index];
                const auto a=top(cand.ramp),b=foot(cand.ramp);
                const int error=std::max(gap(hi,a),gap(lo,b));
                if (error>room || !action.SameApproach(foot0-top0,b-a,rotation)) continue;
                ranked.emplace_back(cand.reversals,cand.score+error*room,error,cand.score,index);
            }
            // The option index is the final tie breaker, independent of
            // bucket traversal. Only extract as many minima as we inspect.
            std::ranges::make_heap(ranked,std::greater<>{});
            while (!ranked.empty()) {
                std::ranges::pop_heap(ranked,std::greater<>{});
                const auto index=std::get<4>(ranked.back());
                ranked.pop_back();
                const auto& cand=options[k][index];
                bool clash=false;
                for (int j=0;j<k;++j)
                    if (chosen[j]->ramp.contour==cand.ramp.contour &&
                        !DisjointCuts(chosen[j]->ramp,cand.ramp,contours[cand.ramp.contour])) { clash=true; break; }
                if (clash) continue;
                if (intervals && !intervals->MatchesInterval({r0.contour,r0.first,0},
                    {cand.ramp.contour,cand.ramp.first,0},k)) continue;
                if (!VisitRampFootprint(ground,cand.ramp,[&](Point at) { return cellStamp[ground.Index(at)]!=cellToken; })) continue;
                if (memberSpace.ApproachConflict(spaceOf(&cand))) continue;
                best=&cand;
                break;
            }
            if (!best) { complete=false; break; }
            chosen[k]=best;
            VisitRampFootprint(ground,best->ramp,[&](Point at) { cellStamp[ground.Index(at)]=cellToken; return true; });
            memberSpace.Add(RampFrames(best->ramp));
        }
        if (!complete) continue;
        ++paired;

        auto inserts=prior;
        inserts.reserve(priorCount+period);
        for (int k=0;k<period;++k) inserts.push_back(skeletonOf(chosen[k]));
        int orderPrediction=0; // 0 undetermined, 1 impossible non-coupled, 2 impossible coupled/invalid
        if (orderPruneMode) {
            auto predicted=fixed;
            for (int k=0;k<period;++k) predicted.push_back(chosen[k]->ramp);
            const auto prediction=PassageOrder::PredictRamps(action,contours,fronts,predicted);
            if (prediction.feasibility==OrderFeasibility::Impossible) {
                ++orderShadow.predictedImpossible;
                // Coupled insertions may re-home a cut to another contour or move
                // its interfaces jointly; only non-coupled ConnectCut edits keep
                // every cut's cyclic port order provably unchanged.
                bool invalid=false;
                int coupledReason=0;
                const bool coupled=InsertionCoupled(ground,contours,inserts,&wet,invalid,&coupledReason);
                if (!invalid && !coupled) {
                    orderPrediction=1;
                    ++orderShadow.predictedNonCoupled;
                    ++orderPrePruned;
                    if (orderPruneMode==1) {
                        if (nearestConflict.empty()) nearestConflict="; family approach order";
                        continue;
                    }
                } else {
                    orderPrediction=2;
                    ++orderShadow.predictedCoupled;
                    if (orderPreLog && orderShadow.predictedCoupled<=8)
                        fprintf(stderr,"ORDERCOUPLE invalid=%d reason=%d inserts=%zu period=%d\n",
                            (int)invalid,coupledReason,inserts.size(),period);
                }
            }
        }
        auto ts=ground;
        auto te=contours;
        std::string conflict;
        const bool connectedOk=ConnectCurveInsertions(ts,te,inserts,CliffPortApproach,locked,nullptr,nullptr,&conflict);
        if (!connectedOk) {
            ++orderShadow.actualConnectFailed;
            if (orderPrediction) ++orderShadow.impossibleConnectFail;
            if (orderPrediction==2) {
                ++orderShadow.coupledConnectFail;
                if (orderPreLog && ++orderShadow.coupledLog<=24)
                    fprintf(stderr,"ORDERCOUPLE2 result=connect-fail prior=%zu period=%zu conflict=%s\n",
                        prior.size(),static_cast<std::size_t>(period),conflict.c_str());
            }
            if (nearestConflict.empty())
                nearestConflict=conflict.empty() ? "; invalid family cut or socket" : "; "+std::move(conflict);
            continue;
        }
        bool ok=true;
        for (int k=0;k<period && ok;++k) {
            const auto arc=inserts[priorCount+k].connection;
            if (!LeavesOrdinaryArcs(te[arc.contour],arc.cut,RampFrames(chosen[k]->ramp))) {
                if (nearestConflict.empty()) nearestConflict="; ordinary return trapped inside family ramp";
                ok=false;
            }
        }
        if (!ok) {
            if (orderPrediction==2) ++orderShadow.coupledOrdinaryArcFail;
            continue;
        }
        if (!wet.empty()) {
            for (int k=0;k<period && ok;++k) {
                const auto arc=inserts[priorCount+k].connection;
                const auto& fittedRim=te[arc.contour];
                const auto& profile=ProfileFor(fittedRim);
                const auto right=profile.SurfaceForSide(fittedRim,BoundaryProfile::RightLayer).waterOwner;
                const auto left=profile.SurfaceForSide(fittedRim,BoundaryProfile::LeftLayer).waterOwner;
                const auto mismatch=std::ranges::find_if(fittedRim.Edges(),[&](const RimEdge& e) {
                    return e.InMap(ts) && (wet[ts.Index(e.high)]!=right || wet[ts.Index(e.Low())]!=left);
                });
                if (mismatch!=fittedRim.Edges().end()) {
                    if (nearestConflict.empty())
                        nearestConflict="; changed water contact at ("+std::to_string(mismatch->high.x)+","+
                            std::to_string(mismatch->high.y)+")";
                    ok=false;
                }
            }
        }
        if (!ok) {
            if (orderPrediction==2) ++orderShadow.coupledWaterFail;
            continue;
        }
        auto adjusted=fixed;
        bool bound=true;
        try { BindRampPorts(contours,te,adjusted); }
        catch (const std::runtime_error&) {
            bound=false;
            if (orderPrediction==2) ++orderShadow.coupledBindFail;
        }
        if (!bound) continue;
        for (int k=0;k<period && bound;++k) {
            auto ramp=chosen[k]->ramp;
            const auto arc=inserts[priorCount+k].connection;
            ramp.contour=arc.contour;
            int status=0; // 0 ok, 1 cut locate failed, 2 cut length changed
            CurveCut cut{};
            try { cut=LocateFixedCurveCut(te[ramp.contour],arc.ports); }
            catch (const std::runtime_error&) { status=1; }
            if (!status && cut.last-cut.first!=arc.cut.last-arc.cut.first) status=2;
            if (status) {
                bound=false;
                if (orderPrediction==2) {
                    if (status==1) ++orderShadow.coupledCutLocateFail;
                    else ++orderShadow.coupledCutLengthFail;
                }
                break;
            }
            ramp.first=cut.first;
            ramp.last=cut.last;
            adjusted.push_back(ramp);
        }
        if (!bound) continue;
        const auto teFronts=action.Fronts(te);
        const bool orderOk=PassageOrder::Ramps(action,te,teFronts,adjusted);
        if (orderPrediction==2) {
            int moved=0;
            for (int k=0;k<period;++k)
                if (inserts[priorCount+k].connection.contour!=chosen[k]->ramp.contour) ++moved;
            if (moved) ++orderShadow.coupledContourMoved;
            if (orderOk) ++orderShadow.coupledOrderPass; else ++orderShadow.coupledOrderFail;
            const auto actual=PassageOrder::PredictRamps(action,te,teFronts,adjusted);
            if (actual.feasibility==OrderFeasibility::Impossible) ++orderShadow.coupledOrderFailImpossible;
            else ++orderShadow.coupledOrderFailUndetermined;
            if (orderPreLog && ++orderShadow.coupledLog<=24)
                fprintf(stderr,"ORDERCOUPLE2 result=%s prior=%zu period=%zu moved=%d conflict=%d\n",
                    orderOk ? "order-pass" : "order-fail",prior.size(),static_cast<std::size_t>(period),moved,
                    static_cast<int>(actual.reason));
        }
        if (orderOk) {
            ++orderShadow.actualOrderPassed;
            if (orderPrediction) {
                ++orderShadow.impossibleOrderPass;
                ++orderShadow.falseOrderPrediction;
            }
        } else {
            ++orderShadow.actualOrderFailed;
            if (orderPrediction) ++orderShadow.impossibleOrderFail;
        }
        if (!orderOk) {
            if (nearestConflict.empty()) nearestConflict="; family approach order";
            continue;
        }
        ++joined;
        const auto fitted=PlayableLand(ts,wet);
        // Keep both banks of every broad floor in the same component.
        // A cut through a thin neck can strand a second inhabited lobe
        // even when the old representative still has its planned ramp.
        std::vector<int> peer(land.area.size(),-1);
        for (std::size_t cell=0;cell<land.labels.size();++cell) {
            const int u=land.labels[cell],v=fitted.labels[cell];
            if (u<0 || v<0 || land.level[u]!=fitted.level[v] || fitted.area[v]<MinimumConnectedRegionArea) continue;
            if (peer[u]>=0 && peer[u]!=v) {ok=false;break;}
            peer[u]=v;
        }
        if (!ok) continue;
        const auto retained=MainCliffPairs(ts,fitted,te);
        for (const auto& entry : required) {
            const auto [upper,lower]=entry.first;
            if (!retained.contains({fitted.labels[ts.Index(landmarks[upper])],fitted.labels[ts.Index(landmarks[lower])]})) {
                ok=false; break;
            }
        }
        if (!ok) {
            if (orderPrediction==2) ++orderShadow.coupledRetainedFail;
            continue;
        }
        const auto successor=[&](int prior) {
            if (prior<0 || prior>=int(land.area.size())) return -1;
            std::vector<int> overlap(fitted.area.size());
            for (std::size_t cell=0;cell<land.labels.size();++cell)
                if (land.labels[cell]==prior && fitted.labels[cell]>=0) ++overlap[fitted.labels[cell]];
            const auto largest=std::ranges::max_element(overlap);
            return largest==overlap.end() || !*largest ? -1 : static_cast<int>(largest-overlap.begin());
        };
        std::vector<int> memberUpper(period,-1),memberLower(period,-1);
        for (int k=0;k<period && ok;++k) {
            memberUpper[k]=fitted.At(ts,top(chosen[k]->ramp));
            memberLower[k]=fitted.At(ts,foot(chosen[k]->ramp));
            if (memberUpper[k]!=successor(group[k].first.first) || memberLower[k]!=successor(group[k].first.second))
                ok=false;
        }
        if (!ok) {
            if (orderPrediction==2) ++orderShadow.coupledMemberFail;
            continue;
        }
        if (!claims.KeepsFloorLinks(ts,fitted,std::span(adjusted).subspan(fixed.size()))) continue;
        // Test every landing with all new frames present simultaneously.
        // No single ramp can rely on a path through its partner's footprint.
        RampClaims combined(land.labels.size(),te.size(),claims.banks);
        for (const auto& r:adjusted) combined.Mark(ts,r,true);
        WalkRegions joint(ts);
        const bool keptWalks=KeepsLandingWalks(ts,fitted,SurveyLandInterior(ts,fitted,adjusted,false),joint,combined,adjusted);
        if (!keptWalks || !KeepsTerraceCircuits(ts,wet,adjusted)) {
            if (orderPrediction==2) ++orderShadow.coupledLandingWalkFail;
            if (nearestConflict.empty()) nearestConflict="; incompatible landing walks";
            continue;
        }
        std::vector<Point> tused;
        for (int k=0;k<period;++k) {
            const auto& reservation=inserts[priorCount+k].reservation;
            tused.insert(tused.end(),reservation.begin(),reservation.end());
        }
        for (std::size_t i=fixed.size();i<adjusted.size();++i) {
            space.Add(RampFrames(adjusted[i]));
        }
        surface=std::move(ts);
        rims=std::move(te);
        placed=std::move(adjusted);
        used=std::move(tused);
        groupPlaced=true;
        ++orderShadow.actualAccepted;
        if (orderPrediction==2) ++orderShadow.coupledAccepted;
        if (orderPrediction) {
            ++orderShadow.impossibleAccepted;
            if (orderPrediction==1) ++orderShadow.falseCandidateRejection;
        }
        break;
    }
    if (!groupPlaced) {
        diagnosis="; family fit failed, paired "+std::to_string(paired)+", joined "+std::to_string(joined)+nearestConflict;
        return false;
    }
    held=std::move(space);
    ground=std::move(surface);
    contours=std::move(rims);
    fixed=std::move(placed);
    clearance.insert(clearance.end(),used.begin(),used.end());
    return true;
}

// Low connectivity prices only a subset of the possible links. An
// offered interval of the right incidence but wrong direction describes
// a place to fit a cut, never permission to build the opposite ramp.
// Settle the selected groups once, before declaring any new fixture.
static void PlaceChosenAccess(HeightField& ground,std::vector<Contour>& contours,const CliffRules& rules,
    const CurveRegionValues& wet,const std::vector<bool>& reserve,FixedSpace& held,std::size_t pinned,
    RampPlan& plan,std::vector<Point>& clearance)
{
    const auto& action=ground.symmetry;
    const auto fronts=action.Fronts(contours);
    const auto top=[](const PlannedRamp& r) {return r.origin+r.shape->upperLanding;};
    const auto foot=[](const PlannedRamp& r) {return r.origin+r.shape->lowerLanding;};
    auto offers=std::move(plan.ramps);
    plan.ramps.assign(offers.begin(),offers.begin()+pinned);
    RampClaims claims(std::size_t(ground.Extent())*ground.Extent(),contours.size());
    for (const auto& r : plan.ramps) claims.Mark(ground,r,true);
    for (std::size_t first=pinned;first<offers.size();) {
        const auto& source=offers[first];
        const int n=action.AccessOrder(fronts[source.contour]);
        auto group=std::span(offers).subspan(first,n);
        first+=n;
        const auto aligned=[&](int k) {
            return action.SameApproach(foot(source)-top(source),foot(group[k])-top(group[k]),k*action.order/n);
        };
        const bool uniform=std::ranges::all_of(group,[&](const PlannedRamp& seat) {
            return seat.shape->lanes==source.shape->lanes && RampSteps(*seat.shape)==RampSteps(*source.shape);
        });
        bool natural=uniform;
        for (int k=1;k<n;++k) natural&=aligned(k);
        if (natural) {
            for (const auto& seat : group) {
                held.Add(RampFrames(seat));
                claims.Mark(ground,seat,true);
                plan.ramps.push_back(seat);
            }
            continue;
        }
        auto surface=ground;
        auto rims=contours;
        auto placed=plan.ramps;
        auto space=held;
        auto occupied=claims;
        std::vector<Point> used;
        std::string diagnosis;
        if (!uniform) {
            // No width was common to all members. Intersect the native
            // cut domains once before committing even the first mouth.
            const auto land=PlayableLand(surface,wet);
            std::vector<AccessSeat> sides;
            for (const auto& seat:group) {
                const int a=land.At(surface,top(seat)),b=land.At(surface,foot(seat));
                if (a<0 || b<0) break;
                sides.push_back({{a,b},seat.contour});
            }
            if (int(sides.size())==n && FitAccessFamily(surface,rims,rules,land,wet,reserve,sides,
                SurveyLandInterior(surface,land,placed),space,occupied,placed,used,diagnosis))
                for (auto i=plan.ramps.size();i<placed.size();++i) occupied.Mark(surface,placed[i],true);
        } else for (int k=0;k<n;++k) {
            const auto& seat=group[k];
            if (aligned(k)) {
                if (used.empty()) placed.push_back(seat);
                else {
                    std::vector<PlannedRamp> next{seat};
                    BindRampPorts(contours,rims,next);
                    placed.push_back(next.front());
                }
            } else {
                const auto current=PlayableLand(surface,wet);
                const int a=current.At(surface,top(seat)),b=current.At(surface,foot(seat));
                if (a<0 || b<0 || !FitRequiredSeat(surface,rims,rules,current,wet,reserve,{a,b},seat.contour,space,
                    occupied,placed,used,diagnosis,&source,k*action.order/n)) break;
            }
            space.Add(RampFrames(placed.back()));
            occupied.Mark(surface,placed.back(),true);
        }
        if (placed.size()!=plan.ramps.size()+n || !PassageOrder::Ramps(action,rims,fronts,placed)) {
            plan.seatDiagnostics.push_back("no aligned descent at "+std::to_string(source.contour)+diagnosis);
            continue;
        }
        if (first<offers.size()) {
            std::vector<PlannedRamp> later(offers.begin()+first,offers.end());
            BindRampPorts(contours,rims,later);
            std::ranges::copy(later,offers.begin()+first);
        }
        contours=std::move(rims);
        ground=std::move(surface);
        plan.ramps=std::move(placed);
        clearance.insert(clearance.end(),used.begin(),used.end());
        held=std::move(space);
        claims=std::move(occupied);
    }
}

// One usable footprint on a graph bridge makes that footprint mandatory
// for the current natural layout. Two such footprints can be disjoint yet
// cut one another off from the same floor. Check the whole set before
// deciding which connections need a fitted opening. No seat is pinned here.
using Link=SingleConnectorBound::Link;
using NaturalSeats=std::map<Link,std::vector<const Candidate*>>;

struct LimitedAccess {
    RampWidths cost;
    std::vector<Link> links;
    auto operator<=>(const LimitedAccess&) const = default;
};

// Contract ordinary access first. Every remaining option consumes at
// least one of the shared allowances, so at most three can coexist.
// Keep a whole symmetry family atomic, including multiple ramps on
// the same pair of floors. Distinct footprints with identical costs
// and incidences are equivalent for this bound only.
static std::set<Link> MissingAccess(AccessGroups ordinary,const RampWidths& claimed,
    const std::map<Link,std::size_t>& required,std::span<const LimitedAccess> limited)
{
    std::vector<Link> needs;
    for (const auto& [pair,id]:required)
        if (!ordinary.Connected(pair.first,pair.second)) needs.push_back(pair);
    if (needs.empty()) return {};
    std::set<LimitedAccess> options;
    for (const auto& item:limited) {
        LimitedAccess option{item.cost};
        for (auto [a,b]:item.links) {
            const int u=ordinary.Root(a),v=ordinary.Root(b);
            if (u!=v) option.links.emplace_back(std::min(u,v),std::max(u,v));
        }
        if (option.links.empty()) continue;
        std::ranges::sort(option.links);
        option.links.erase(std::unique(option.links.begin(),option.links.end()),option.links.end());
        options.insert(std::move(option));
    }
    // A demand missed by any maximum-coverage combination can take
    // a fitted opening. The existing cut survey compares those openings
    // before moving one wall and recomputing its real floor incidences.
    std::size_t best=needs.size();
    std::set<Link> pending;
    const auto visit=[&](const auto& self,AccessGroups& access,RampWidths used,auto first)->void {
        const auto missing=[&](Link p){return !access.Connected(p.first,p.second);};
        const auto n=std::size_t(std::ranges::count_if(needs,missing));
        if (n<best) {best=n;pending.clear();}
        if (!best) return;
        if (n==best) for (auto p:needs) if (missing(p)) pending.insert(p);
        for (auto i=first;i!=options.end() && best;++i) {
            RampWidths next{used.wide+i->cost.wide,used.veryWide+i->cost.veryWide};
            if (!next.Fits() || std::ranges::none_of(i->links,missing)) continue;
            auto joined=access;
            for (auto [a,b]:i->links) joined.Join(a,b);
            self(self,joined,next,std::next(i));
        }
    };
    visit(visit,ordinary,claimed,options.begin());
    return pending;
}

static void CheckForcedLandings(const HeightField& ground,const std::vector<Contour>& contours,
    const LandRegions& land,const LandInterior& interior,const std::vector<PlannedRamp>& fixed,
    const RampClaims& claims,AccessGroups& possible,const std::map<Link,std::size_t>& required,
    const NaturalSeats& seats,std::span<const Link> wide)
{
    std::vector<const std::vector<const Candidate*>*> forced;
    for (const auto& [pair,only] : seats) {
        const auto [a,b]=pair;
        if (possible.Connected(a,b)) continue;
        if (required.contains(pair)) {
            auto bypass=possible;
            for (const auto& [other,seat] : seats) if (pair!=other) bypass.Join(other.first,other.second);
            for (const auto& [u,v] : wide) bypass.Join(u,v);
            if (!bypass.Connected(a,b)) {
                forced.push_back(&only);
                continue;
            }
        }
        possible.Join(a,b);
    }
    if (forced.empty()) return;
    // If the cut needs another position, prefer relocating the more
    // intrusive footprint. Its existing seat stays in the assignment domain.
    std::ranges::stable_sort(forced,{},[](const auto* choices){return choices->size();});
    auto occupied=claims;
    auto together=fixed;
    RampApproaches approaches;
    WalkRegions joint(ground);
    for (auto choices : forced) for (const auto* seat : *choices) {
        const auto& ramp=seat->ramp;
        if (!occupied.Fits(ground,contours[ramp.contour],ramp) || !approaches.Fits(ramp)) continue;
        occupied.Mark(ground,ramp,true,&joint);
        together.push_back(ramp);
        if (KeepsLandingWalks(ground,land,interior,joint,occupied,together)) {
            approaches.Add(ramp);
            possible.Join(seat->upperRegion,seat->lowerRegion);
            break;
        } else {
            occupied.Mark(ground,ramp,false,&joint);
            together.pop_back();
        }
    }
}

// A reflected open arm can be its own peer. In that case keeping
// one seat anywhere on the bank can still lose the entire family.
// Test the same landings, cuts and approach room as the access survey.
// These alternatives assign neither a fixture nor a path.
static std::vector<GradeOpening> GradeOpenings(const MapSymmetry& action,const Contour& rim,
    std::span<const RampPlacement> seats,bool shared)
{
    std::vector<GradeOpening> openings;
    if (shared) {
        const auto top=[](const RampPlacement& r){return r.origin+r.shape->upperLanding;};
        const auto foot=[](const RampPlacement& r){return r.origin+r.shape->lowerLanding;};
        const auto gap=[](Point a,Point b){return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y));};
        std::vector<FixedSpace> rooms;
        for (const auto& r:seats) rooms.push_back(r.Space());
        for (std::size_t i=0;i<seats.size();++i) {
            const auto& a=seats[i];
            const auto hi=action.Map(top(a)),lo=action.Map(foot(a));
            const int steps=RampSteps(*a.shape),reach=steps+CliffPortApproach;
            for (std::size_t j=i+1;j<seats.size();++j) {
                const auto& b=seats[j];
                if (!DisjointCuts(a,b,rim) || a.shape->lanes!=b.shape->lanes || steps!=RampSteps(*b.shape) ||
                    std::max(gap(hi,top(b)),gap(lo,foot(b)))>reach ||
                    !action.SameApproach(foot(a)-top(a),foot(b)-top(b)) ||
                    !rooms[i].Fits(rooms[j]) || !rooms[i].AllowsApproaches(rooms[j])) continue;
                auto& pair=openings.emplace_back(GradeOpening{a,b,rooms[i]});
                pair.room.Add(rooms[j]);
            }
        }
    }
    // A moving endpoint can expose a peer not yet on the original
    // arm. Keep its remaining leads if no full family exists yet.
    if (openings.empty()) for (const auto& r:seats) openings.push_back({r,{},r.Space()});
    return openings;
}

std::map<std::size_t,std::vector<GradeOpening>> SurveyGradeFrontage(const HeightField& map,
    const std::vector<Contour>& contours,const CliffRules& rules,const CurveRegionValues& wet,
    const std::vector<bool>& reserve,const FixedSpace& held,const std::set<std::size_t>& exposed)
{
    std::map<std::size_t,std::vector<GradeOpening>> result;
    const auto peers=map.symmetry.Reflection() ? map.symmetry.RimPeers(contours) : std::vector<std::size_t>{};
    const auto land=PlayableLand(map,wet);
    RampClaims claims(land.labels.size(),contours.size());
    const auto fronts=map.symmetry.Fronts(contours);
    // A movable contact can enlarge a floor past the required-area
    // threshold. Survey its remaining openings before choosing the
    // displacement. Actual obligations still use the fitted geometry.
    for (const auto& [pair,id] : MainCliffPairs(map,land,contours,1)) {
        if (!exposed.contains(id)) continue;
        int playable=0,free=0;
        auto options=SurveyAccessCuts(map,contours,rules,land,wet,reserve,pair,id,held,claims,{},
            nullptr,0,fronts,playable,free,false,0,false);
        std::ranges::stable_sort(options,{},[](const AccessCut& cut){return std::tuple{cut.clipped,cut.reversals,cut.score};});
        std::set<std::pair<Point,Point>> seen;
        std::vector<RampPlacement> domain;
        for (const auto& cut : options) {
            const auto& r=cut.ramp;
            const auto top=r.origin+r.shape->upperLanding,foot=r.origin+r.shape->lowerLanding;
            if (land.At(map,top)!=pair.first || land.At(map,foot)!=pair.second) continue;
            if (seen.contains({top,foot}) || held.ApproachConflict(r.Space())) continue;
            seen.insert({top,foot});
            domain.push_back(r);
        }
        const bool shared=!peers.empty() && peers[id]==id && !contours[id].closed && map.symmetry.AccessOrder(fronts[id])==2;
        auto& all=result[id];
        for (auto& opening:GradeOpenings(map.symmetry,contours[id],domain,shared)) all.push_back(std::move(opening));
    }
    return result;
}

static void DeclareRampSpaces(MapDomain& map,std::span<const PlannedRamp> ramps)
{
    auto updated=map.fixtures;
    updated.Erase(FixtureId::Ramp);
    for (std::size_t i=0;i<ramps.size();++i) updated.Set({FixtureId::Ramp,i},ramps[i].Space());
    map.fixtures=std::move(updated);
}

RampPlan PlanRamps(HeightField& ground,std::vector<Contour>& contours,
    const CliffRules& rules,int connectivity,int slopes,std::uint32_t seed,const std::vector<bool>& waterReserve,
    const CurveRegionValues& wet,std::vector<PlannedRamp> fixed,bool preferTrail,const PathBridges* bridges,
    const FixedSpace& bankSeats,std::span<const RampRequest> requested,
    std::span<const std::span<const Point>> accessParcels)
{
    const auto occupiedSpace=[&] {
        auto space=ground.fixtures.GroundSpace();
        space.Add(bankSeats);
        for (auto [p,z] : bankSeats.overhead.Cells()) space.clearance.insert(p);
        return space;
    };
    auto held=occupiedSpace();
    std::vector<Point> clearance;
    std::vector<MainCliffAccess> unavailable;
    std::vector<std::string> diagnostics;
    std::optional<RampSurvey> survey;
    std::deque<RampShape> drawn;
    // Resolve drawn openings on the real dry faces, after road crossings
    // and before distributing the remaining access. A click on a crossing
    // already served by a road uses that same grade.
    for (const auto& request : requested) {
        const auto target=request.target;
        const auto width=request.lanes;
        const bool follows=request.Circuit() || (width && *width>CachedStraightRampLanes);
        const auto where=" at ("+std::to_string(target.x)+","+std::to_string(target.y)+")";
        const auto onSeat=[&](const PlannedRamp& r) {
            const auto a=r.origin+r.shape->ports[0].cell,b=r.origin+r.shape->ports[1].cell;
            return std::max(std::abs(a.x+b.x-2*target.x),std::abs(a.y+b.y-2*target.y))<=2*CliffPortApproach;
        };
        if (const auto it=std::ranges::find_if(fixed,onSeat); !follows && it!=fixed.end()) {
            if (width && *width!=it->shape->lanes)
                throw std::runtime_error("drawn ramp width conflicts with existing crossing"+where+
                    " requested="+std::to_string(*width)+" actual="+std::to_string(it->shape->lanes));
            continue;
        }
        const auto land=PlayableLand(ground,wet);
        std::optional<AccessSeat> seat;
        int nearest=4*CliffPortApproach*CliffPortApproach+1;
        for (std::size_t id=0;id<contours.size();++id) for (auto edge:contours[id].Edges()) {
            const auto a=edge.high,b=edge.Low();
            const int dx=a.x+b.x-2*target.x,dy=a.y+b.y-2*target.y;
            const int distance=dx*dx+dy*dy;
            if (distance>=nearest) continue;
            const int upper=land.At(ground,a),lower=land.At(ground,b);
            if (upper<0 || lower<0 || upper==lower) continue;
            seat=AccessSeat{{upper,lower},id};
            nearest=distance;
        }
        if (!seat) throw std::runtime_error("no dry cliff for drawn ramp"+where);
        AccessDomain measured;
        if (follows) ClearTreadShelves(ground,contours,seat->second,request,waterReserve,wet,fixed,measured.originalGuides);
        RampClaims claims(land.labels.size(),contours.size());
        for (const auto& ramp:fixed) claims.Mark(ground,ramp,true);
        std::optional<DrawnCourse> course;
        std::vector<PlannedRamp> previous;
        std::set<std::size_t> crossings;
        if (follows) {
            course=SurveyDrawnCourse(ground,contours[seat->second],seat->second,rules,request,
                claims,wet,waterReserve,drawn,fixed);
            for (const auto& [station,owner]:course->owners) crossings.insert(owner);
            if (!crossings.empty()) {
                // Fit the entire band once against everything except the
                // shoulders it replaces. The road guides and locks stay put.
                previous.swap(fixed);
                for (std::size_t i=0;i<previous.size();++i)
                    if (!crossings.contains(i)) fixed.push_back(previous[i]);
                DeclareRampSpaces(ground,fixed);
                held=occupiedSpace();
                claims=RampClaims(land.labels.size(),contours.size());
                for (const auto& ramp:fixed) claims.Mark(ground,ramp,true);
                if (!claims.Fits(ground,contours[seat->second],course->band))
                    throw std::runtime_error("drawn ramp overlaps another entrance"+where);
            }
            measured.playable=measured.clear=1;
            measured.seats.push_back({course->band,course->band.shape->ports[0].cell,0});
        }
        std::string detail;
        if (!FitRequiredSeat(ground,contours,rules,land,wet,waterReserve,seat->first,seat->second,
            held,claims,fixed,clearance,detail,nullptr,0,{},0,false,target,preferTrail,course ? &measured : nullptr,&request))
            throw std::runtime_error("no landing space for drawn ramp"+where+
                (width ? " width="+std::to_string(*width) : "")+detail);
        if (crossings.empty()) held.Add(RampFrames(fixed.back()));
        else {
            course->band=std::move(fixed.back());
            fixed.pop_back();
            auto retained=fixed.begin();
            for (std::size_t i=0;i<previous.size();++i)
                if (!crossings.contains(i)) previous[i]=std::move(*retained++);
            fixed.swap(previous);
            JoinDrawnPassages(ground,contours[course->band.contour],*course,fixed,waterReserve,drawn);
            DeclareRampSpaces(ground,fixed);
            held=occupiedSpace();
        }
    }
    const bool allBanks=Connectivity::Main(connectivity);
    const auto banks=SurveyBankWalks(ground,wet,fixed,bankSeats.landings);
    const auto alreadyFixed=fixed.size();
    const bool occupied=connectivity && std::ranges::any_of(ground.residences,[&](Point p) {
        return ground.Level(p)>ground.BaseLevel();
    });
    if (allBanks || occupied || (connectivity && !accessParcels.empty())) for (;;) {
        const auto land=PlayableLand(ground,wet);
        // Moving one row across a socket approach changes the area of
        // its floor. Include that fringe in the same cut survey, after
        // the required pairs. The fitted map still uses the full area
        // threshold for retention and final connectivity.
        auto required=MainCliffPairs(ground,land,contours,MinimumConnectedRegionArea-CliffPortApproach);
        if (!allBanks) {
            // Survey a missing home descent in the same cut domain as
            // other essential entrances. One exit per inhabited floor
            // suffices, even when that floor touches several low pockets.
            auto need=DestinationFloors(ground,land,contours,accessParcels);
            for (auto p:ground.residences) if (ground.Level(p)>ground.BaseLevel())
                need.insert(land.At(ground,p));
            for (const auto& ramp:fixed) if (RampWalkInsideLocalSize(ground,ramp))
                need.erase(land.At(ground,ramp.origin+ramp.shape->upperLanding));
            std::map<int,int> base;
            for (const auto& [pair,id]:required) {
                const auto [hi,lo]=pair;
                if (!need.contains(hi)) continue;
                if (!base.contains(hi) || land.area[base.at(hi)]<land.area[lo]) base[hi]=lo;
            }
            std::erase_if(required,[&](const auto& item){
                const auto [hi,lo]=item.first;
                return !base.contains(hi) || base.at(hi)!=lo;
            });
        }
        if (required.empty()) break;
        survey.emplace();
        auto& candidates=survey->candidates;
        {
            candidates=Survey(ground,contours,rules,land,connectivity,slopes,seed,waterReserve,survey->shapes,held,wet,preferTrail);
        }
        const auto interior=SurveyLandInterior(ground,land,fixed);
        LandingWalks walks(ground,land,interior);
        RampClaims claims(land.labels.size(),contours.size(),banks);
        AccessGroups possible(land.area.size());
        std::vector<Link> limitedLinks;
        std::vector<LimitedAccess> limited;
        for (const auto& ramp : fixed) {
            claims.Mark(ground,ramp,true);
            const int upper=land.At(ground,ramp.origin+ramp.shape->upperLanding);
            const int lower=land.At(ground,ramp.origin+ramp.shape->lowerLanding);
            if (upper>=0 && lower>=0 && RampWalkInsideLocalSize(ground,ramp)) possible.Join(upper,lower);
        }
        NaturalSeats natural;
        const auto observe=[&](const Candidate& seat) {
            const Link pair{seat.upperRegion,seat.lowerRegion};
            natural[pair].push_back(&seat);
        };
        const auto observeGroup=[&](std::span<const Candidate* const> members) {
            RampWidths cost;
            for (auto member:members) cost.Add(member->ramp);
            if (!cost.wide && !cost.veryWide) {
                for (auto member:members) observe(*member);
                return;
            }
            auto& option=limited.emplace_back(LimitedAccess{cost});
            for (auto member:members) {
                const Link pair{member->upperRegion,member->lowerRegion};
                limitedLinks.push_back(pair);
                option.links.push_back(pair);
            }
        };
        std::vector<const Candidate*> familySeats;
        for (const auto& candidate : candidates) {
            if (candidate.upperRegion<0 || candidate.lowerRegion<0
                || possible.Connected(candidate.upperRegion,candidate.lowerRegion)
                || !RampWalkInsideLocalSize(ground,candidate.ramp)
                || SplitsFloorAtPort(ground,survey->Cuts(ground,land),candidate.ramp)) continue;

            if (!claims.Fits(ground,contours[candidate.ramp.contour],candidate.ramp)) continue;
            if (VisitApproach(ground,candidate.ramp,[&](Point at) { return waterReserve.empty() || !waterReserve[ground.Index(at)]; })
                && FitsSurvey(ground,contours,held,candidate)
                && walks.KeepsWalks(candidate.ramp,candidate.upperRegion,candidate.lowerRegion)) {
                if (ground.symmetry.Enabled()) familySeats.push_back(&candidate);
                else observeGroup(std::array{&candidate});
            }
        }
        if (ground.symmetry.Enabled()) {
            // Require two exposed rows on every member before a natural
            // opening can satisfy a joint walking and trail request.
            // Evaluate the footprint alone. The surrounding land is
            // scored separately for each placement in the cut survey.
            std::map<const RampShape*,bool> crossing;
            const auto carries=[&](const Candidate* member) {
                const auto& r=member->ramp;
                auto [it,fresh]=crossing.try_emplace(r.shape);
                if (fresh) it->second=SurveyTrailExits(rules,r,[](Point,int){return true;},
                    [](Point,int){return 0;}).cost<TrailExits{}.cost;
                return it->second;
            };
            const auto fronts=ground.symmetry.Fronts(contours);
            auto jointClaims=claims;
            WalkRegions joint(ground);
            for (const auto& family : RampFamilies(ground,contours,familySeats)) {
                if (!claims.Admits(family)) continue;
                if (preferTrail && !std::ranges::all_of(family.members,carries)) continue;
                // Confirm the first witness for each edge with all orbit
                // members present. Independent approach tests can miss a
                // shelf pinched from both ends by the same family.
                if (std::ranges::any_of(family.members,[&](const auto* c) {
                        return !natural.contains({c->upperRegion,c->lowerRegion});
                    })) {
                    auto together=fixed;
                    for (auto member:family.members) {
                        together.push_back(member->ramp);
                        jointClaims.Mark(ground,member->ramp,true,&joint);
                    }
                    const bool supported=PassageOrder::Ramps(ground.symmetry,contours,fronts,together) &&
                        KeepsLandingWalks(ground,land,interior,joint,jointClaims,together) &&
                        KeepsTerraceCircuits(ground,wet,together);
                    for (auto member:family.members | std::views::reverse)
                        jointClaims.Mark(ground,member->ramp,false,&joint);
                    if (!supported) continue;
                }
                observeGroup(family.members);
            }
        }
        CheckForcedLandings(ground,contours,land,interior,fixed,claims,possible,required,natural,limitedLinks);
        const auto missing=MissingAccess(std::move(possible),claims,required,limited);
        // Survey each unsupported pair once on this layout. A failed
        // footprint leaves the layout intact, so continue with other pairs.
        std::vector<std::pair<std::pair<int,int>,std::size_t>> pending;
        for (const auto& [pair,id] : required) {
            if (!missing.contains(pair)) continue;
            if (std::ranges::any_of(unavailable,[&](const auto& target) {
                return land.labels[ground.Index(target.upper)]==pair.first
                    && land.labels[ground.Index(target.lower)]==pair.second;
            })) continue;
            pending.emplace_back(pair,id);
        }
        std::ranges::stable_sort(pending,{},[&](const auto& entry) {
            const auto [a,b]=entry.first;
            return std::pair{std::min(land.area[a],land.area[b]),contours[entry.second].Edges().size()};
        });
        // Only compete for the same landing regions. Each symmetry
        // orbit remains a single decision. Recompute the ordering when
        // a placement changes the actual rim and the landing labels.
        const int familyWidth=FamilyLaneTarget(ground,connectivity,slopes);
        std::map<AccessSeat,AccessDomain> domains;
        if (pending.size()>1) {
            std::set<Link> grouped;
            std::map<int,std::vector<std::size_t>> byFloor;
            std::vector<AccessSeat> leads;
            for (const auto& request : pending) {
                if (grouped.contains(request.first)) continue;
                std::set<int> floors;
                for (const auto& [sides,owner] : RelatedAccess(ground,land,contours,required,request)) {
                    grouped.insert(sides);
                    floors.insert(sides.first);
                    floors.insert(sides.second);
                }
                for (auto floor : floors) byFloor[floor].push_back(leads.size());
                leads.push_back(request);
            }
            std::set<std::size_t> competing;
            for (const auto& [floor,ids] : byFloor) if (ids.size()>1)
                competing.insert(ids.begin(),ids.end());
            if (!competing.empty()) {
                RampObstacles obstacles(ground,held,contours);
                const auto fronts=ground.symmetry.Fronts(contours);
                for (auto index : competing) {
                    const auto& [sides,id]=leads[index];
                    auto& domain=domains[leads[index]];
                    ApproachIntervals intervals(ground.symmetry,fronts.at(id),contours[id]);
                    std::optional<Point> axis;
                    if (ground.symmetry.Enabled() && !intervals.targets.empty()) axis=intervals.targets.front();
                    domain.seats=SurveyAccessCuts(ground,contours,rules,land,wet,waterReserve,sides,id,held,claims,
                        fixed,nullptr,0,fronts,domain.playable,domain.clear,false,familyWidth,false,axis,preferTrail);
                    std::set<std::pair<Point,Point>> openings;
                    std::set<std::pair<const RampShape*,Point>> examined;
                    for (const auto& seat : domain.seats) {
                        const auto& r=seat.ramp;
                        const auto ends=std::pair{r.origin+r.shape->upperLanding,r.origin+r.shape->lowerLanding};
                        if (openings.contains(ends) || !examined.emplace(r.shape,r.origin).second) continue;
                        if (obstacles.Near(r)) {
                            const auto frame=r.Space();
                            if (held.ApproachConflict(frame) || !PreservesEnclosedFaces(contours,id,frame)) continue;
                        }
                        openings.insert(ends);
                    }
                    domain.openings=openings.size();
                }
                std::vector<AccessSeat> sorted;
                for (auto i : competing) sorted.push_back(leads[i]);
                std::ranges::stable_sort(sorted,{},[&](const auto& lead){return domains.at(lead).openings;});
                auto next=sorted.begin();
                for (auto i : competing) leads[i]=*next++;
            }
            std::ranges::stable_partition(leads,[&](const auto& lead) {
                const auto [a,b]=lead.first;
                return std::min(land.area[a],land.area[b])>=MinimumConnectedRegionArea;
            });
            pending=std::move(leads);
        }
        bool adjusted=false;
        std::set<std::pair<int,int>> surveyed;
        for (const auto& [pair,id] : pending) {
            if (surveyed.contains(pair)) continue;
            std::string diagnosis;
            const auto group=RelatedAccess(ground,land,contours,required,{pair,id});
            auto it=domains.find({pair,id});
            if (FitAccessFamily(ground,contours,rules,land,wet,waterReserve,group,interior,held,claims,fixed,clearance,
                diagnosis,familyWidth,false,preferTrail,it==domains.end() ? nullptr : &it->second)) {
                survey.reset(); // the contour, labels and fixed seats changed
                adjusted=true;
                break;
            }
            for (const auto& [sides,owner] : group) {
                surveyed.insert(sides);
                unavailable.push_back({interior.landmarks[sides.first],interior.landmarks[sides.second],owner});
            }
            diagnostics.push_back("no ramp footprint on contour "+std::to_string(id)+diagnosis);
        }
        if (!adjusted) break;
    }
    EntranceRequests requests;
    requests.parcels=accessParcels;
    if (!allBanks) requests.fittedDescents=int(fixed.size()-alreadyFixed);
    RampPlan plan;
    {
        plan=PlanRampsOnLayout(ground,contours,rules,connectivity,slopes,seed,waterReserve,wet,fixed,held,preferTrail,survey,requests,bridges,banks);
    }
    if (const auto& proposedCut=requests.first) {
        const auto land=PlayableLand(ground,wet);
        const auto required=MainCliffPairs(ground,land,contours);
        const auto group=RelatedAccess(ground,land,contours,required,*proposedCut);
        const auto interior=SurveyLandInterior(ground,land,fixed);
        RampClaims claims(land.labels.size(),contours.size(),banks);
        for (const auto& ramp:fixed) claims.Mark(ground,ramp,true);
        std::string detail;
        if (!FitAccessFamily(ground,contours,rules,land,wet,waterReserve,group,interior,held,claims,plan.ramps,clearance,detail))
            diagnostics.push_back("no room for optional approach on contour "+std::to_string(proposedCut->second)+detail);
    } else if (!Connectivity::Main(connectivity) && ground.symmetry.Enabled() && plan.ramps.size()>fixed.size())
        PlaceChosenAccess(ground,contours,rules,wet,waterReserve,held,fixed.size(),plan,clearance);
    if (!requests.additional.empty()) {
        for (auto i=fixed.size();i<plan.ramps.size();++i) held.Add(RampFrames(plan.ramps[i]));
        for (auto first:requests.additional) {
            const auto land=PlayableLand(ground,wet);
            const auto id=plan.ramps[first].contour;
            const auto period=ground.symmetry.AccessOrder(ground.symmetry.Fronts(contours)[id]);
            std::vector<AccessSeat> group;
            for (const auto& r:std::span(plan.ramps).subspan(first,period)) {
                const auto a=land.At(ground,r.origin+r.shape->upperLanding);
                const auto b=land.At(ground,r.origin+r.shape->lowerLanding);
                if (a<0 || b<0 || std::min(land.area[a],land.area[b])<MinimumConnectedRegionArea) break;
                group.push_back({{a,b},r.contour});
            }
            if (int(group.size())!=period) continue;
            RampClaims claims(land.labels.size(),contours.size(),banks);
            for (const auto& ramp:plan.ramps) claims.Mark(ground,ramp,true);
            const auto interior=SurveyLandInterior(ground,land,plan.ramps);
            std::string detail;
            if (!FitAccessFamily(ground,contours,rules,land,wet,waterReserve,group,interior,held,claims,
                plan.ramps,clearance,detail,FamilyLaneTarget(ground,connectivity,slopes),true,preferTrail))
                diagnostics.push_back("no room for second approach on contour "+std::to_string(id)+detail);
        }
    }
    plan.drawnShapes.swap(drawn);
    plan.seatDiagnostics.insert(plan.seatDiagnostics.end(),diagnostics.begin(),diagnostics.end());
    plan.clearance=std::move(clearance);
    return plan;
}

static void StraightCut(PlannedRamp& ramp)
{
    auto at=ramp.origin+ramp.shape->ports[0].cell;
    const auto tangent=Direction[(ramp.outward+1)%4];
    for (int i=0; i<Span(*ramp.shape); ++i,at=at+tangent) ramp.replacement.push_back({at,ramp.outward});
}

void RampPlan::RebindStraightSeats(std::span<const Contour> relief)
{
    // PlanSupports can relabel or re-root the circuits. Resolve each
    // surveyed companion against its original directed wall, never
    // against the old numeric contour id.
    for (auto& r : ramps) {
        const RimEdge root{r.origin+r.shape->ports[0].cell,r.outward};
        const auto arm=FindArm(relief,root,BoundaryProfile::RightLayer);
        if (!arm || relief[arm->curve].low!=r.datum)
            throw std::runtime_error("lost the original grade companion at ("+std::to_string(root.high.x)+","+
                std::to_string(root.high.y)+")");
        const auto& edges=relief[arm->curve].Edges();
        const int first=int(std::ranges::find(edges,root)-edges.begin());
        r.contour=arm->curve;
        r.last+=first-r.first;
        r.first=first;
        if ((!relief[arm->curve].closed && r.last>=int(edges.size())) ||
            PortAtEdge(edges[r.last%edges.size()],false)!=RampConnection(r).ports[1])
            throw std::runtime_error("changed grade companion exit");
    }
}

void RampPlan::DeclareRamps(MapDomain& map) const
{
    DeclareRampSpaces(map,ramps);
}

FixedSpace RampPlacement::Space() const
{
    auto space=RampFrames(*this);
    VisitApproach(*this,[&](Point p) { space.apron.insert(p); return true; });
    // A continuous tread has explicit landing planes, just like a road.
    // Its flat apron can share the next grade's approach at equal height.
    // Use the same contract before and after partitioning the band.
    if (shape->passage || shape->course!=RampShape::Course::Standard) {
        if (shape->passage) space.ReserveMouths(*shape->passage,origin);
        std::map<int,std::vector<Point>> landings;
        for (const auto& [offset,z] : shape->treadClearance) landings[z].push_back(origin+offset);
        for (auto& [z,row] : landings) space.landings.Add(datum+z,std::move(row));
    } else for (auto p : space.apron) if (!space.body.contains(p)) space.clearance.insert(p);
    return space;
}

RampPlacement ProjectCrossing(const Contour& contour,std::size_t id,std::size_t edge,const RampShape& shape)
{
    const auto& rim=contour.Edges();
    const auto& face=rim.at(edge);
    const auto tangent=Direction[(face.outward+1)%4];
    const auto entry=shape.ports[0].cell;
    const auto delta=shape.upperLanding-entry;
    const int before=delta.x*tangent.x+delta.y*tangent.y;
    const auto origin=face.high-entry-Offset(tangent,before);
    return {&shape,origin,contour.low,face.outward,id,int(edge),int(edge)};
}

PlannedRamp PlaceCrossing(const Contour& contour,RampPlacement placement,Point offset,CurveCut window)
{
    const auto& rim=contour.Edges();
    placement.origin=placement.origin+offset;
    PlannedRamp ramp{placement,{}};
    StraightCut(ramp);
    const auto [start,finish]=ProjectInsertionEnds(contour,placement.first,ramp.replacement,window);
    const auto cut=AnchorCurveInsertion(std::span(rim),start,finish,contour.closed);
    if (!cut) throw std::runtime_error("ramp has no directed original interval");
    ramp.first=cut->first;
    ramp.last=cut->last;
    return ramp;
}

RampPlan ReadStraightRamps(const std::filesystem::path& path,const HeightField& ground,
    const std::vector<Contour>& guides,const CliffRules& rules)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open straight ramp file");
    RampPlan plan;
    const auto invalid="expected contour first last outward inlet-x inlet-y lanes [parallel] within the guide and native ramp catalogue";
    int contour=0, first=0, last=0, outward=0, lanes=0;
    Point inlet{};
    while (input>>std::ws && input.peek()!=std::char_traits<char>::eof()) {
        if (!(input>>contour>>first>>last>>outward>>inlet.x>>inlet.y>>lanes)
            || contour<0 || static_cast<std::size_t>(contour)>=guides.size() || outward<0 || outward>=4
            || !ground.Contains(inlet)) throw std::runtime_error(invalid);
        input>>std::ws;
        const bool parallelRequested=input.peek()=='p';
        if (parallelRequested) {
            std::string mode;
            if (!(input>>mode) || mode!="parallel") throw std::runtime_error(invalid);
        }
        const auto& guide=guides[contour];
        const int count=static_cast<int>(guide.Edges().size());
        if (first<0 || first>=count || last<first || last-first>=count
            || (!guide.closed && (first==0 || last>=count-1))) throw std::runtime_error(invalid);
        const auto& shapes=rules.Ramps(outward);
        const auto fixed=std::ranges::find(shapes,lanes,&RampShape::lanes);
        const bool useParallel=parallelRequested || fixed==shapes.end();
        const RampShape* shape=nullptr;
        if (!useParallel) shape=&*fixed;
        else {
            // Parallel ramps take their stagger from the two requested guide ports.
            if (lanes<(parallelRequested ? 0 : 10) || lanes>MaximumConnectingRampWidth) throw std::runtime_error(invalid);
            const auto entry=PortAtEdge(guide.Edges()[first],true);
            const auto exit=PortAtEdge(guide.Edges()[last%count],false);
            auto parallel=ParallelRamp(rules,entry,exit);
            if (CliffOutward(entry)!=outward || !parallel || parallel->lanes!=lanes || !StampOnRim(rules,ground,guide,first,last,*parallel))
                throw std::runtime_error("cannot fit the requested parallel ramp on contour "+std::to_string(contour)
                    +" at arc "+std::to_string(first)+".."+std::to_string(last));
            plan.gradedShapes.push_back(std::move(*parallel));
            shape=&plan.gradedShapes.back();
        }
        PlannedRamp ramp{{shape,inlet-shape->ports[0].cell,guide.low,outward,
            static_cast<std::size_t>(contour),first,last},{}};
        if (!useParallel) {
            StraightCut(ramp);
        } else {
            for (int i=first; i<=last; ++i) {
                auto edge=guide.Edges()[i%count];
                edge.high=edge.high+ramp.origin;
                ramp.replacement.push_back(edge);
            }
        }
        plan.ramps.push_back(std::move(ramp));
    }
    if (!input.eof()) throw std::runtime_error("invalid straight ramp file");
    return plan;
}

void ReadRampMoves(const std::filesystem::path& path,int extent,const std::vector<Contour>& guides,
    std::vector<PlannedRamp>& ramps)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open ramp move file");
    Point inlet{}, shift{};
    std::map<Point,PlannedRamp*> targets;
    for (auto& ramp : ramps) targets.emplace(At(ramp.shape->ports[0],ramp.origin).cell,&ramp);
    std::set<Point> requested;
    while (input>>std::ws && input.peek()!=std::char_traits<char>::eof()) {
        if (!(input>>inlet.x>>inlet.y>>shift.x>>shift.y) || shift.x<=-extent || shift.x>=extent
            || shift.y<=-extent || shift.y>=extent)
            throw std::runtime_error("expected inlet-x inlet-y dx dy within the map extent");
        const auto match=targets.find(inlet);
        if (match==targets.end() || !requested.insert(inlet).second)
            throw std::runtime_error("ramp move does not identify an unused original inlet");
        if (shift==Point{}) continue;
        auto& ramp=*match->second;
        ramp.origin=ramp.origin+shift;
        if (ramp.replacement.empty()) {
            const auto& edges=guides[ramp.contour].Edges();
            for (int i=ramp.first; i<=ramp.last; ++i) ramp.replacement.push_back(edges[i%edges.size()]);
        }
        for (auto& edge : ramp.replacement) edge.high=edge.high+shift;
    }
    if (!input.eof()) throw std::runtime_error("invalid ramp move file");
}

CurveConnection RampConnection(const RampPlacement& ramp)
{
    const int approach=std::clamp(RampWidth(ramp)/7,CliffPortApproach,MaximumBoundaryDirectionLength);
    return {ramp.contour,ramp.datum,{ramp.first,ramp.last},
        {At(ramp.shape->ports[0],ramp.origin),At(ramp.shape->ports[1],ramp.origin)},0,approach,
        CurveConnection::End::Through,RampWingWidths};
}

void ConfirmRampBindings(const HeightField& ground,const std::vector<Contour>& guides,const std::vector<PlannedRamp>& ramps,
    const std::vector<bool>& waterReserve)
{
    std::vector<std::vector<const PlannedRamp*>> cuts(guides.size());
    for (const auto& ramp : ramps) {
        const auto& guide=guides.at(ramp.contour);
        ConfirmCurveConnection(ground,guide,RampConnection(ramp));
        for (const auto& [offset,level] : ramp.shape->treadClearance)
            if (ground.Contains(ramp.origin+offset) && ground.Level(ramp.origin+offset)!=ramp.datum+level)
                throw std::runtime_error("ramp lost its exposed tread clearance before confirmation");
        if (!waterReserve.empty()) VisitApproach(ground,ramp,[&](Point at) {
            if (waterReserve[ground.Index(at)])
                throw std::runtime_error("fixed ramp approach overlaps a planned water region or shoreline apron at ("
                    +std::to_string(at.x)+","+std::to_string(at.y)+") on contour "+std::to_string(ramp.contour));
            return true;
        });
        auto& previous=cuts[ramp.contour];
        if (std::ranges::any_of(previous,[&](const auto* other) { return !DisjointCuts(ramp,*other,guide); }))
            throw std::runtime_error("original ramp cuts overlap");
        previous.push_back(&ramp);
    }
}

void BindRampPorts(std::span<const Contour> guides,std::span<Contour> contours,std::vector<PlannedRamp>& ramps,
    std::span<FixedBoundaryPiece> pieces,std::span<const Contour> sourceBanks,std::span<Contour> banks)
{
    // Contour ids cover relief followed by banks. Keep those ids on the
    // owning pieces and address each source collection in its own span.
    std::vector<CurveConnection> connections,shoreCuts;
    for (const auto& ramp : ramps) connections.push_back(RampConnection(ramp));
    for (const auto& piece : pieces) {
        auto c=piece.arc.connection;
        if (c.contour<guides.size()) connections.push_back(c);
        else {
            c.contour-=guides.size();
            if (c.contour>=sourceBanks.size()) throw std::runtime_error("missing original curve of fixed piece");
            shoreCuts.push_back(c);
        }
    }
    BindCurveConnections(guides,contours,connections);
    BindCurveConnections(sourceBanks,banks,shoreCuts);
    std::size_t dry=ramps.size(),bank=0;
    for (auto& piece : pieces) {
        auto& c=piece.arc.connection;
        c.cut=c.contour<guides.size() ? connections[dry++].cut : shoreCuts[bank++].cut;
    }
    for (std::size_t i=0; i<ramps.size(); ++i) {
        ramps[i].first=connections[i].cut.first;
        ramps[i].last=connections[i].cut.last;
    }
}

namespace
{
void PublishRampCuts(std::span<const CurveInsertion> inserts,std::span<PlannedRamp> ramps,
    std::span<FixedBoundaryPiece> pieces)
{
    // Keep the fixed seam for re-indexing when later edits change
    // the length of another interval on the same curve.
    for (std::size_t i=0; i<pieces.size(); ++i)
        pieces[i].arc.connection=inserts[ramps.size()+i].connection;
    for (std::size_t i=0; i<ramps.size(); ++i) {
        ramps[i].contour=inserts[i].connection.contour;
        ramps[i].first=inserts[i].connection.cut.first;
        ramps[i].last=inserts[i].connection.cut.last;
        ramps[i].replacement.clear();
    }
}

void AttachRampCuts(HeightField& ground,std::vector<Contour>& contours,std::vector<PlannedRamp>& ramps,
    const std::vector<bool>& waterReserve,
    std::span<FixedBoundaryPiece> pieces={},CurveRegionValues* wet=nullptr,const std::set<std::size_t>& freeMapEnds={},
    FootprintAvoidance* edits=nullptr)
{
    std::vector<CurveInsertion> inserts;
    inserts.reserve(ramps.size());
    for (const auto& ramp : ramps) inserts.push_back(InsertRamp(ramp));
    for (const auto& piece : pieces) inserts.push_back(piece.arc);
    std::string conflict;
    if (!ConnectCurveInsertions(ground,contours,inserts,CliffPortApproach,waterReserve,wet,nullptr,&conflict,freeMapEnds,edits))
        throw std::runtime_error("cannot connect the original contour to the fixed ports in its edit window"+conflict);
    PublishRampCuts(inserts,ramps,pieces);
}
}

void RebindRampCuts(std::span<const Contour> guides,std::span<const Contour> rims,const FootprintAvoidance& edit,
    std::span<PlannedRamp> ramps,std::span<FixedBoundaryPiece> pieces)
{
    std::vector<CurveInsertion> inserts;
    const auto keep=[&](const CurveConnection& c) {
        const auto& edges=guides[c.contour].Edges();
        auto& arc=inserts.emplace_back(CurveInsertion{c});
        for (int j=c.cut.first; j<=c.cut.last; ++j)
            arc.replacement.push_back(edges[j%edges.size()]);
    };
    for (const auto& ramp : ramps) keep(RampConnection(ramp));
    for (const auto& head : pieces) keep(head.arc.connection);
    std::string conflict;
    if (!BindEditedInsertions(guides.size(),rims,inserts,edit,&conflict))
        throw std::runtime_error("lost fixed passage after clearance"+conflict);
    PublishRampCuts(inserts,ramps,pieces);
}

void AttachPlannedRamps(HeightField& ground,std::vector<Contour>& contours,RampPlan& plan,
    const std::vector<bool>& waterReserve,
    std::span<FixedBoundaryPiece> pieces,CurveRegionValues* wet,const std::set<std::size_t>& freeMapEnds,
    FootprintAvoidance* edits)
{
    AttachRampCuts(ground,contours,plan.ramps,waterReserve,pieces,wet,freeMapEnds,edits);
}

namespace
{
// A floor representative picked before native boundary paving can lie in the
// rock shadow that every legal tile closing a fixed ramp socket must cast.
// Move only the representative to another sample of the same dry floor;
// ramps, sockets and guides are never changed for a planning landmark.
void RefineShadowedAccessTargets(const HeightField& ground,const CurveRegionValues& wet,
    const CliffRules& rules,RampPlan& plan)
{
    if (!rules.CliffBacks().enabled || plan.accessTargets.empty() || plan.ramps.empty()) return;
    const int extent=ground.Extent();
    std::vector<bool> body(extent*extent,false);
    for (const auto& cell : ground.fixtures.All().body)
        if (ground.Contains(cell)) body[ground.Index(cell)]=true;
    for (const auto& ramp : plan.ramps)
        for (const auto& f : ramp.shape->frames) {
            const Point at=ramp.origin+f.offset;
            if (ground.Contains(at)) body[ground.Index(at)]=true;
        }

    struct RockOffset { Point offset; int rockRise; };
    std::vector<std::vector<RockOffset>> shapeRocks(rules.ShapeCount());
    for (std::size_t id=0; id<rules.ShapeCount(); ++id) {
        const auto& shape=rules.Shape(id);
        if (shape.family!=BoundaryFamily::Cliff || shape.anchorPreference) continue;
        for (const auto& f : shape.frames) {
            const auto contact=WalkConnectivity::FrameContact(f,0);
            if (contact.height>=CliffOcclusionRise)
                shapeRocks[id].push_back({f.offset,contact.height});
        }
    }
    std::set<Point> uniqueCells;
    for (const auto& ramp : plan.ramps) for (const auto& port : ramp.shape->ports) {
        const Point at=At(port,ramp.origin).cell;
        uniqueCells.insert(at);
        uniqueCells.insert(Across(port).cell+ramp.origin);
    }
    std::set<Point> shadowedPoints;
    for (const Point cell : uniqueCells) {
        for (int facing=0; facing<4; ++facing) for (int side=1; side<=3; ++side) {
            const CliffPort goal{cell,facing,side};
            std::vector<std::vector<std::pair<Point,int>>> options;
            for (std::size_t id=0; id<rules.ShapeCount(); ++id) {
                if (shapeRocks[id].empty()) continue;
                const auto& shape=rules.Shape(id);
                for (int entry=0; entry<2; ++entry) {
                    const auto localExit=shape.ports[entry^1];
                    // In visitSteps, the chain cursor after a piece is
                    // next = Across(At(localExit, origin)). A chain that is
                    // about to close at fixed port `goal` must reach cursor
                    // `goal`, so Across(At(localExit, origin)) == goal.
                    if (localExit.facing!=(goal.facing^2) || localExit.side!=goal.side) continue;
                    const Point origin=Across(goal).cell-localExit.cell;
                    bool fits=true;
                    for (const auto& f : shape.frames) {
                        const Point at=origin+f.offset;
                        if (!ground.Contains(at)) continue;
                        if (body[ground.Index(at)]) { fits=false; break; }
                    }
                    if (!fits) continue;
                    std::vector<std::pair<Point,int>> rocks;
                    for (const auto& [offset,rise] : shapeRocks[id]) {
                        const Point at=origin+offset;
                        if (!ground.Contains(at)) continue;
                        rocks.emplace_back(at,rise);
                    }
                    options.push_back(std::move(rocks));
                }
            }
            if (options.empty()) continue;
            std::set<Point> candidateTargets;
            for (const auto& rocks : options) for (const auto& [at,rise] : rocks) {
                (void)rise;
                for (auto d : BackProbes) candidateTargets.insert(at-d);
            }
            for (const Point target : candidateTargets) {
                if (!ground.Contains(target)) continue;
                const int targetLevel=ground.Level(target);
                if (!ground.InsideLocalSize(target,targetLevel)) continue;
                int holders=0;
                for (const auto& rocks : options) {
                    bool covers=false;
                    for (const auto& [at,rise] : rocks)
                        if (CastsCliffShadow(targetLevel,rise) &&
                            std::ranges::find(BackProbes,at-target)!=BackProbes.end()) { covers=true; break; }
                    if (covers) ++holders;
                }
                if (holders==static_cast<int>(options.size())) shadowedPoints.insert(target);
            }
        }
    }
    if (shadowedPoints.empty()) return;

    const auto land=PlayableLand(ground,wet);
    std::vector<std::vector<Point>> regionCells(land.labels.size());
    for (int y=0; y<extent; ++y) {
        const auto [lo,hi]=ground.AxisRange(y);
        for (int x=lo; x<=hi; ++x) {
            const Point at{x,y};
            const int label=land.labels[ground.Index(at)];
            if (label>=0) regionCells[label].push_back(at);
        }
    }
    const auto floorDepth=[&](Point p) {
        int depth=0;
        for (int r=1; r<=4; ++r) {
            bool full=true;
            for (int dy=-r; dy<=r && full; ++dy) for (int dx=-r; dx<=r; ++dx) {
                const Point q=p+Point{dx,dy};
                if (!ground.Contains(q) || land.labels[ground.Index(q)]!=land.labels[ground.Index(p)]
                    || land.labels[ground.Index(q)]<0 || body[ground.Index(q)]) {
                    full=false; break;
                }
            }
            if (!full) break;
            depth=r;
        }
        return depth;
    };
    auto pickAlternative=[&](Point target) {
        const int label=land.At(ground,target);
        const int level=ground.Level(target);
        std::vector<Point> pool;
        if (label>=0 && land.area[label]>=MinimumConnectedRegionArea) pool=regionCells[label];
        else {
            for (int dy=-6; dy<=6; ++dy) for (int dx=-6; dx<=6; ++dx) {
                const Point q=target+Point{dx,dy};
                if (!ground.Contains(q) || ground.Level(q)!=level || !ground.InsideLocalSize(q,level)) continue;
                if (!wet.empty() && wet[ground.Index(q)]) continue;
                pool.push_back(q);
            }
        }
        Point best{};
        int bestScore=std::numeric_limits<int>::min();
        for (const Point p : pool) {
            if (shadowedPoints.contains(p) || body[ground.Index(p)]) continue;
            if (ground.Level(p)!=level || !ground.InsideLocalSize(p,level)) continue;
            bool nearPort=false;
            for (const auto& ramp : plan.ramps) for (const auto& port : ramp.shape->ports) {
                const Point socket=At(port,ramp.origin).cell;
                if (std::abs(p.x-socket.x)+std::abs(p.y-socket.y)<=3) nearPort=true;
            }
            if (nearPort) continue;
            const int score=10*std::min(4,floorDepth(p))-(std::abs(p.x-target.x)+std::abs(p.y-target.y));
            if (score>bestScore) { bestScore=score; best=p; }
        }
        return bestScore==std::numeric_limits<int>::min() ? std::optional<Point>{} : std::optional<Point>{best};
    };

    for (auto& link : plan.accessTargets) {
        for (Point* end : {&link.upper,&link.lower}) {
            if (!shadowedPoints.contains(*end)) continue;
            if (const auto replacement=pickAlternative(*end)) *end=*replacement;
        }
    }
}
}

// Widening is optional. Do not spend the last opening between two
// floors beside another ramp's first exposed seam. Test both faces of
// that seam as occupied for the same before/after comparison. This is
// only a projection for grading, not a prescribed first cliff piece.
static bool KeepsGradePassages(const HeightField& surface,const CurveRegionValues& wet,
    const std::vector<bool>& bodies,std::span<const RimEdge> sockets,
    const RampPlacement& current,const RampPlacement& fitted)
{
    if (sockets.empty()) return true;
    std::set<Point> added;
    for (const auto& f:fitted.shape->frames) added.insert(fitted.origin+f.offset);
    for (const auto& f:current.shape->frames) added.erase(current.origin+f.offset);
    if (added.empty()) return true;
    std::optional<LandRegions> floors;
    for (const auto edge:sockets) {
        const auto close=[&](Point p) {
            const auto d=p-edge.high;
            return std::max(std::abs(d.x),std::abs(d.y))<=CliffPortApproach;
        };
        if (std::ranges::none_of(added,close)) continue;
        if (!floors) floors=PlayableLand(surface,wet);
        auto claimed=bodies;
        for (const auto& f:current.shape->frames) {
            const auto p=current.origin+f.offset;
            if (surface.Contains(p)) claimed[surface.Index(p)]=true;
        }
        for (auto p:{edge.high,edge.Low()}) if (surface.Contains(p)) claimed[surface.Index(p)]=true;
        if (!RetainsFloorLinks(surface,floors->labels,claimed,added,MinimumConnectedRegionArea)) return false;
    }
    return true;
}

void FinalizeRampPlan(HeightField& ground,std::vector<Contour>& contours,const CliffRules& rules,
    RampPlan& plan,const std::vector<bool>& waterReserve,int wave,std::uint32_t seed,const CurveRegionValues& wet)
{
    if (plan.ramps.empty()) return;
    if (std::ranges::any_of(plan.ramps,[](const PlannedRamp& ramp) { return !ramp.replacement.empty(); })) {
        // A translated cut supplies its new ports and reservation through
        // InsertRamp. Its old stamp must not block the swept region.
        for (std::size_t i=0; i<plan.ramps.size(); ++i) if (!plan.ramps[i].replacement.empty()) {
            if (!DryRampFootprint(ground,wet,plan.ramps[i]))
                throw std::runtime_error("moved ramp overlaps a planned water region");
            ground.fixtures.Erase({FixtureId::Ramp,i});
        }
        AttachRampCuts(ground,contours,plan.ramps,waterReserve);
    }
    if (!wave) { RefineShadowedAccessTargets(ground,wet,rules,plan); return; }
    constexpr double maximumTreadOffset=6.;
    const double targetOffset=maximumTreadOffset*wave/100.;

    // A wider tread may occupy a main-floor endpoint or close the only
    // way to it even while its own two landings remain connected. Track
    // the same playable pairs through changes of the real footprint.
    std::optional<WalkRegions> walks;
    std::vector<RampPlacement> active;
    std::vector<MainCliffAccess> connected;
    if (!plan.accessTargets.empty()) {
        active.assign(plan.ramps.begin(),plan.ramps.end());
        walks.emplace(ground);
        walks->Refresh(LocalWalkGraph(ground,wet,active));
        for (const auto& link : plan.accessTargets)
            if (walks->Connected(link.upper,link.lower)) connected.push_back(link);
    }

    std::vector<unsigned> reservations(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    for (const auto& ramp : plan.ramps) VisitApproach(ground,ramp,[&](Point at) {
        ++reservations[ground.Index(at)];
        return true;
    });
    std::vector<bool> rampBodies;
    const auto body=[&](const RampPlacement& seat,bool occupied) {
        for (const auto& f : seat.shape->frames) {
            const auto p=seat.origin+f.offset;
            if (ground.Contains(p)) rampBodies[ground.Index(p)]=occupied;
        }
    };
    rampBodies.resize(reservations.size());
    for (const auto& seat : plan.ramps) body(seat,true);
    auto veryWideRamps=std::ranges::count_if(plan.ramps,AutomaticVeryWide);
    for (std::size_t id=0; id<plan.ramps.size(); ++id) {
        auto& ramp=plan.ramps[id];
        const auto& original=*ramp.shape;
        const int plannedWidth=RampWidth(ramp);
        const int widthLimit=plan.preserveLongRampAllocation && plannedWidth<=PreferredRampWidth ? PreferredRampWidth
            : (plan.preserveLongRampAllocation || veryWideRamps>=MaximumVeryWideRamps) && plannedWidth<=VeryWideRampWidth
                ? VeryWideRampWidth : std::numeric_limits<int>::max();
        if (original.passage || original.course!=RampShape::Course::Standard || (!original.turn && original.lanes<2)) continue;
        const auto& [inlet,outlet]=original.ports;
        const auto& boundary=contours[ramp.contour];
        std::vector<Point> path;
        if (original.turn) {
            path=RampGuide(boundary,ramp.first,ramp.last,ramp.origin+inlet.cell+rules.Wing(inlet).center,
                ramp.origin+outlet.cell+rules.Wing(outlet).center);
            if (path.empty()) continue;
            for (auto& point : path) point=point-ramp.origin;
        }
        const auto landings=std::array{original.lowerLanding,original.upperLanding};
        if (!std::ranges::all_of(landings,[&](Point at) { return ground.Contains(at+ramp.origin); })) continue;
        const auto exits=[&](const HeightField& map,const RampPlacement& seat,bool forGrading=false) {
            const auto open=[&](Point p,int z) {
                if (!map.Contains(p) || !map.InsideLocalSize(p,seat.datum+z) || map.Level(p)!=seat.datum+z) return false;
                const auto i=map.Index(p);
                return !rampBodies[i] && (wet.empty() || !wet[i]) && (waterReserve.empty() || !waterReserve[i])
                    && !map.fixtures.All().body.contains(p);
            };
            std::map<Point,int> gaps;
            return SurveyTrailExits(rules,seat,open,[&](Point p,int z) {
                auto [it,fresh]=gaps.try_emplace(p);
                if (fresh) it->second=TrailShoulder(p,z,open);
                return it->second;
            },forGrading);
        };
        TrailExits before;
        // Two fixed landing cells can pin every movable vertex of a
        // narrow tread. A landing may slide along the grade inside its
        // existing approach until the final footprint is confirmed.
        const bool mobile=!original.turn && original.lanes<=2*TrailRowWidth;
        std::vector<Point> anchors;
        if (!mobile) anchors.assign(landings.begin(),landings.end());
        std::vector<RimEdge> sockets;
        for (const auto& other:plan.ramps) if (&other!=&ramp)
            for (auto port:RampConnection(other).ports) sockets.push_back(ApproachEdge(port,1));
        body(ramp,false);
        if (plan.preferTrail) {
            before=exits(ground,ramp,true);
            // Carry a usable transverse pair into the existing grade
            // calculation. These are vertices on the tread itself, never
            // an occupied strip beyond the two ends.
            if (!mobile && before.HasCrossing())
                anchors.insert(anchors.end(),before.cells.begin(),before.cells.end());
        }
        std::set<Point> prior;
        VisitApproach(ground,ramp,[&](Point at) { prior.insert(at-ramp.origin); return true; });
        const auto room=[&](Point local) {
            const auto at=local+ramp.origin;
            if (!ground.Contains(at)) return false;
            const auto index=ground.Index(at);
            const bool owned=prior.contains(local);
            // The widening includes the apron which becomes hard
            // clearance at confirmation. Keep new clearance off both
            // incident cells of a bank, even when the tread itself is
            // still dry. The original opening keeps its surveyed space.
            if (!owned && !wet.empty() && (wet[index] || std::ranges::any_of(Direction,[&](Point step) {
                const auto q=at+step;
                return ground.Contains(q) && wet[ground.Index(q)];
            }))) return false;
            return (waterReserve.empty() || !waterReserve[index]) && reservations[index]<=(owned ? 1u : 0u);
        };
        // New treads need the same one-cell clearance and neighboring
        // tier setback as FitRampSurface. Clip an individual shelf here
        // before the complete proposed footprint is checked below.
        const auto freeTread=[&](Point at,int level) {
            if ((!mobile && before.MeetsApproach(at,level)) || !room(at) ||
                ground.Level(ramp.origin+at)!=ramp.datum+level) return false;
            for (const auto step : Direction) for (const auto p : {at+step,at+step+step}) {
                if (!room(p)) return false;
                const auto z=ground.Level(ramp.origin+p);
                if (z!=ramp.datum && z!=ramp.datum+4) return false;
            }
            return true;
        };
        const bool localWalk=RampWalkInsideLocalSize(ground,ramp);
        const int preferred=Rank(ramp.origin+inlet.cell,seed)&1u ? 1 : -1;
        const auto isWing=[](const RampFrame& frame) { return frame.wing; };
        auto wings=original.frames | std::views::filter(isWing);
        const auto entry=boundary.Edges()[ramp.first], exit=boundary.Edges()[ramp.last%boundary.Edges().size()];
        std::vector<CurveCut> cuts;
        std::vector<std::size_t> owners;
        std::size_t selected=0;
        for (std::size_t other=0; other<plan.ramps.size(); ++other) if (plan.ramps[other].contour==ramp.contour) {
            if (other==id) selected=cuts.size();
            cuts.push_back({plan.ramps[other].first,plan.ramps[other].last});
            owners.push_back(other);
        }
        std::vector<bool> protectedCells(reservations.begin(),reservations.end());
        for (std::size_t cell=0; cell<waterReserve.size(); ++cell) protectedCells[cell]=protectedCells[cell] || waterReserve[cell];
        for (const auto at : prior) if (ground.Contains(at+ramp.origin)) protectedCells[ground.Index(at+ramp.origin)]=!room(at);
        for (const auto at : landings) protectedCells[ground.Index(at+ramp.origin)]=true;

        struct RampRimEdit {
            HeightField surface;
            Contour contour;
            std::vector<CurveCut> cuts;
        };
        // The accepted tread joins the same fixed ports. Its native axis can
        // replace the original ramp interval so the two flat sides follow it.
        const auto fixedEnds=mobile ? std::nullopt : std::optional{landings};
        const auto fitRim=[&](RampShape& shape) -> std::optional<RampRimEdit> {
            std::set<Point> footprint;
            for (const auto& frame : shape.frames) footprint.insert(ramp.origin+frame.offset);
            for (const auto corner : {Point{0,0},Point{1,0},Point{0,1},Point{1,1}}) {
                auto vertices=shape.treadLine;
                for (auto& vertex : vertices) vertex=vertex+ramp.origin+corner;
                auto replacement=RimBetweenPorts(entry,exit,vertices);
                if (!std::ranges::all_of(replacement,[&](const RimEdge& edge) {
                    return footprint.contains(edge.high) || footprint.contains(edge.Low());
                })) continue;
                RampRimEdit edited{ground,boundary,cuts};
                ContourEditor editor(edited.surface,edited.contour,protectedCells);
                if (editor.ConnectCut(edited.cuts,selected,replacement,CliffPortApproach)
                    && FitRampSurface(edited.surface,rules.CliffBacks(),ramp.datum,shape,ramp.origin,fixedEnds,RampReference(ground))) return edited;
            }
            return {};
        };
        bool canBend=true;
        const auto accept=[&](double amplitude,RampGrade grade) {
            const bool spaced=grade.MaximumGap()>0;
            auto shape=!amplitude ? TerraceRamp(rules,original,anchors,grade,freeTread)
                : original.turn ? GuidedRamp(rules,inlet,outlet,path,original.turn/90,amplitude,landings,grade)
                : ParallelRamp(rules,inlet,outlet,amplitude,anchors,grade);
            // Short arms admit grade changes but no lateral excursion.
            // Both signs and all smaller amplitudes yield the same axis.
            if (shape && original.turn && amplitude && !shape->wave) {
                canBend=false;
                return false;
            }
            if (!shape || (!shape->wave && !spaced)
                || !std::ranges::is_permutation(wings,shape->frames | std::views::filter(isWing))
                || std::ranges::any_of(shape->frames,[&](const RampFrame& frame) {
                    return !room(frame.offset);
                }))
                return false;
            // A short grade can fan out into native corner and double
            // slopes without leaving a whole flat tile at that height.
            // Keep the preference for terraces, but allow that real
            // interior change on the original axis before giving it up.
            if (spaced && std::ranges::none_of(shape->frames,[](const RampFrame& frame) {
                return !frame.wing && !frame.slope && frame.elevation>0 && frame.elevation<4;
            }) && (amplitude || std::ranges::is_permutation(original.frames,shape->frames))) return false;
            std::optional<RampRimEdit> edited;
            if (shape->wave || !FitRampSurface(ground,rules.CliffBacks(),ramp.datum,*shape,ramp.origin,fixedEnds,RampReference(ground))) {
                edited=fitRim(*shape);
                if (!edited) return false;
            }
            const auto cutWidth=edited ? edited->cuts[selected].last-edited->cuts[selected].first+1-ShortestRampArc : plannedWidth;
            const int width=std::max(shape->lanes,cutWidth);
            if (width>widthLimit) return false;
            const auto sameEnd=[&](Point at,Point old) {
                const Point d=at-old;
                const auto axis=Direction[ramp.outward];
                return std::abs(d.x*axis.x+d.y*axis.y)<=CliffPortApproach &&
                    std::abs(d.x*axis.y-d.y*axis.x)<=1;
            };
            if (shape->lanes!=original.lanes || !sameEnd(shape->upperLanding,original.upperLanding) ||
                !sameEnd(shape->lowerLanding,original.lowerLanding)) return false;
            // Two nearby ramps may already share the edge of their
            // clearance. Rechecking that unchanged apron as new space
            // would reject a shelf on the opposite side of the tread.
            // Preserve all incident frames and both tiers of setback.
            const auto clearance=[&](Point p) {
                if (room(p)) return true;
                const auto at=ramp.origin+p;
                if (!prior.contains(p) || !ground.Contains(at) ||
                    (!waterReserve.empty() && waterReserve[ground.Index(at)])) return false;
                const auto same=[&](Point q) {
                    const auto a=std::ranges::find(original.frames,q,&RampFrame::offset);
                    const auto b=std::ranges::find(shape->frames,q,&RampFrame::offset);
                    if (a==original.frames.end()) return b==shape->frames.end();
                    return b!=shape->frames.end() && *a==*b;
                };
                return same(p) && std::ranges::all_of(Direction,[&](Point step) {
                    return same(p+step) && same(p+step+step);
                });
            };
            if (!std::ranges::all_of(shape->reserve,clearance)) return false;
            PlannedRamp fitted=ramp;
            fitted.shape=&*shape;
            if (!DryRampFootprint(ground,wet,fitted)) return false;
            const auto space=RampFrames(fitted);
            if (!PreservesEnclosedFaces(contours,ramp.contour,space)
                || !LeavesOrdinaryArcs(edited ? edited->contour : boundary,
                    edited ? edited->cuts[selected] : CurveCut{ramp.first,ramp.last},space)) return false;
            const auto& proposed=edited ? edited->surface : ground;
            if (localWalk && !RampWalkInsideLocalSize(proposed,fitted)) return false;
            if (!KeepsGradePassages(proposed,wet,rampBodies,sockets,ramp,fitted)) return false;
            if (plan.preferTrail && before.cost<TrailExits{}.cost && exits(proposed,fitted).cost>before.cost)
                return false;
            if (!connected.empty()) {
                const auto invalidate=[&]() {
                    for (const auto* seat : {&ramp,&fitted}) {
                        for (const auto& frame : seat->shape->frames) walks->Invalidate(seat->origin+frame.offset);
                        walks->Invalidate(seat->origin+seat->shape->upperLanding);
                        walks->Invalidate(seat->origin+seat->shape->lowerLanding);
                    }
                    if (edited) for (const auto& [at,side] : SweptArcSides(boundary.Edges(),edited->contour.Edges()))
                        walks->Invalidate(at);
                };
                invalidate();
                active[id]=fitted;
                {
                    walks->Refresh(LocalWalkGraph(proposed,wet,active));
                }
                if (std::ranges::any_of(connected,[&](const auto& link) {
                    return !walks->Connected(link.upper,link.lower);
                })) {
                    active[id]=ramp;
                    invalidate();
                    return false;
                }
            }
            if (edited) {
                // The exposed tread profile specifies the required flat neighbors.
                // Record only the actual clearance changes made by this edit.
                for (const auto& [offset,level] : shape->treadClearance) {
                    const auto at=ramp.origin+offset;
                    if (ground.Level(at)!=ramp.datum+level)
                        plan.clearance.push_back(at);
                }
                ground=std::move(edited->surface);
                contours[ramp.contour]=std::move(edited->contour);
                for (std::size_t i=0; i<owners.size(); ++i) {
                    plan.ramps[owners[i]].first=edited->cuts[i].first;
                    plan.ramps[owners[i]].last=edited->cuts[i].last;
                }
            }
            for (const auto at : shape->reserve) if (!prior.contains(at) && ground.Contains(ramp.origin+at)) {
                const auto index=ground.Index(ramp.origin+at);
                ++reservations[index];
            }
            prior.insert(shape->reserve.begin(),shape->reserve.end());
            shape->reserve.assign(prior.begin(),prior.end());
            plan.gradedShapes.push_back(std::move(*shape));
            ramp.shape=&plan.gradedShapes.back();
            if (!connected.empty()) active[id]=ramp;
            veryWideRamps+=(width>VeryWideRampWidth)-(plannedWidth>VeryWideRampWidth);
            return true;
        };
        const auto gradeSeed=Rank(ramp.origin+inlet.cell,seed^0xe845a61u);
        const double strength=wave/100.;
        for (const double spacingStrength : {strength,strength/2.,0.}) {
            const RampGrade grade{gradeSeed,spacingStrength,plan.preferTrail ? TrailRowWidth : 0};
            if (!grade.MaximumGap() && spacingStrength>0.) continue;
            bool placed=false;
            for (double amplitude=targetOffset; amplitude>=.5 && canBend && !placed; amplitude-=.5)
                placed=accept(preferred*amplitude,grade) || (canBend && accept(-preferred*amplitude,grade));
            if (placed || (grade.MaximumGap() && accept(0.,grade))) break;
        }
        body(ramp,true);
    }
    {
        RefineShadowedAccessTargets(ground,wet,rules,plan);
    }
}

// Surveying translated locations needs no temporary route. Keep the
// projected landing check and the published walk in the same order.
template<class Visit>
static bool VisitRampWalk(const RampPlacement& ramp,Visit visit)
{
    if (ramp.shape->walk.empty()) {
        auto at=ramp.origin+ramp.shape->upperLanding;
        const auto step=Direction[ramp.outward];
        for (int i=0;i<=5;++i,at=at+step) if (!visit(at)) return false;
    } else for (auto offset : ramp.shape->walk) if (!visit(ramp.origin+offset)) return false;
    return true;
}

std::vector<Point> RampWalk(const RampPlacement& ramp)
{
    std::vector<Point> route;
    route.reserve(ramp.shape->walk.empty() ? 6 : ramp.shape->walk.size());
    VisitRampWalk(ramp,[&](Point at) { route.push_back(at); return true; });
    return route;
}

namespace
{
template<class LandingLevel>
std::optional<int> ProjectRampWalk(const MapDomain& domain,const RampPlacement& ramp,LandingLevel landingLevel)
{
    int steps=-1;
    const bool inside=VisitRampWalk(ramp,[&](Point at) {
        ++steps;
        const auto frame=std::ranges::find(ramp.shape->frames,at-ramp.origin,&RampFrame::offset);
        return frame==ramp.shape->frames.end()
            ? domain.InsideLocalSize(at,landingLevel(at))
            : domain.InsideLocalSize(at,ramp.datum+frame->elevation,frame->slope);
    });
    if (!inside) return {};
    return steps;
}
}

bool RampWalkInsideLocalSize(const HeightField& ground,const RampPlacement& ramp)
{
    return ProjectRampWalk(ground,ramp,[&](Point at) { return ground.Level(at); }).has_value();
}

std::optional<int> RampWalkLength(const MapDomain& domain,const RampPlacement& ramp)
{
    // All intermediate points of the native route are ramp frames. Its
    // landings are checked against the graph levels when taking this edge.
    return ProjectRampWalk(domain,ramp,[&](Point at) {
        if (at==ramp.origin+ramp.shape->upperLanding) return ramp.datum+4;
        if (at==ramp.origin+ramp.shape->lowerLanding) return ramp.datum;
        return MapDomain::Outside;
    });
}
}
