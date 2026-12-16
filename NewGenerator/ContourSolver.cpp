#include "ContourSolver.h"
#include "../MapGenerator/MapGenHillSurface.h"
#include "PathCurve.h"
#include "MapFile.h"
#include "ContourEdit.h"
#include "ContourHistory.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/RampGeometry.h"
#include "TerrainRules/ShoreBeach.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/WalkConnectivity.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <ranges>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace NewGenerator
{
namespace
{
static_assert(!std::is_constructible_v<NativeBoundaryChain,std::span<const BoundaryPlacement>>,
    "Only TerrainCurve may issue a native chain for a surface window");
static_assert(std::is_aggregate_v<BoundaryProfile> && std::is_trivially_copyable_v<BoundaryProfile>,
    "A boundary profile contains curve inputs only");

struct NativeContact {
    std::size_t piece;
    Point cell;
    std::size_t contour;
    bool operator==(const NativeContact&) const = default;
};

using NativeCollisions=std::vector<NativeContact>;

void IncludeContacts(NativeCollisions& contacts,std::span<const NativeContact> observed)
{
    for (const auto& hit : observed)
        if (std::ranges::find(contacts,hit)==contacts.end()) contacts.push_back(hit);
}

class ContourSolveFailure : public std::runtime_error {
public:
    ContourSolveFailure(std::size_t id,const std::string& reason,std::optional<Point> at={},
        std::optional<Point> exit={},std::optional<Point> uncovered={})
        : std::runtime_error(reason), contour(id), location(at), exit(exit), uncovered(uncovered) {}

    std::size_t contour;
    std::optional<Point> location, exit, uncovered;
    std::optional<Point> interior;
    bool hasLocalExchange=false;
    std::optional<std::size_t> macroPiece;
    std::vector<BoundaryPlacement> settled;
    NativeCollisions contacts;
    std::size_t primary=0,contactEnd=0,observedEnd=0;
    void Include(const ContourSolveFailure& span) {
        if (contacts.empty()) {
            primary=span.primary;
            contactEnd=span.contactEnd;
        }
        const auto before=contacts.size();
        IncludeContacts(contacts,span.contacts);
        if (before!=contacts.size()) observedEnd=span.contactEnd;
    }
};

struct Gate {
    int station;
    CliffPort exit;
    bool fixedSpanAfter=false;
    bool straightMate=false;
    const CurveConnection* insertion=nullptr;
    bool free=false;
};

constexpr int MinimumStraightMateLength=2; // One grid cell in native half-cell units.

CliffPort ExitAt(const RimEdge& edge)
{
    return PortAtEdge(edge,false);
}

std::vector<Gate> FindGates(const MapDomain& ground, const Contour& contour,
    std::span<CurveConnection* const> connections,const std::function<bool(CliffPort)>& seatsMeet)
{
    const auto& rim=contour.Edges();
    const int count=static_cast<int>(rim.size());
    std::vector<Gate> gates;
    std::vector<bool> covered(count);
    constexpr int jointSpacing=8;
    const bool windingInsertion=std::ranges::any_of(connections,[](const CurveConnection* connection) {
        return connection->approach>CliffPortApproach;
    });
    std::optional<CliffPort> initial,terminal;
    for (const auto* connection : connections) {
        ConfirmCurveConnection(ground,contour,*connection);
        const auto [entry,exit]=connection->ports;
        const auto [first,last]=connection->cut;
        const bool straight=connection->straightApproach>0;
        if (connection->Through()) {
            gates.push_back({first-1,Across(entry),true,straight,connection});
            gates.push_back({last,exit,false,straight});
        } else if (connection->Uses(1)) initial=exit;
        else terminal=Across(entry);
        // Provisional joints leave enough space to reach both native seats.
        for (int i=first-1-connection->approach; i<=last+connection->approach; ++i) {
            if (contour.closed) covered[(i%count+count)%count]=true;
            else if (i>=0 && i<count) covered[i]=true;
        }
    }
    if (!contour.closed) {
        auto start=ExitAt(rim.front());
        const Point step=Direction[start.facing];
        if (initial) start=*initial;
        else while (ground.Contains(start.cell)) start.cell=start.cell-step;
        gates.push_back({-1,start,false,initial.has_value(),nullptr,!initial});
    }
    int last=-8;
    for (int i=0; i<count && (contour.closed || i+2<count); ++i) {
        if (covered[i]) continue;
        if (!contour.closed && (i<jointSpacing || count-1-i<jointSpacing)) continue;
        const auto& edge=rim[i];
        const auto& before=rim[(i+count-1)%count];
        const auto& after=rim[(i+1)%count];
        if (edge.outward!=before.outward || edge.outward!=after.outward) continue;
        if (i-last<jointSpacing) continue;
        if (std::ranges::any_of(gates,[&](const Gate& gate) {
            const int gap=std::abs(i-gate.station);
            return (contour.closed ? std::min(gap,count-gap) : gap)<CliffPortApproach;
        })) continue;
        const auto port=ExitAt(edge);
        // Winding fixed spans can bring separate approaches side by side.
        // Measure clearance around their seats in map space as well as by station.
        if (windingInsertion && std::ranges::any_of(connections,[&](const CurveConnection* connection) {
            return std::ranges::any_of(connection->ports,[&](CliffPort fixed) {
                const auto delta=fixed.cell-port.cell;
                return std::max(std::abs(delta.x),std::abs(delta.y))<=CliffPortApproach;
            });
        })) continue;
        if (!seatsMeet(port)) continue;
        gates.push_back({i,port});
        last=i;
    }
    // On a tightly bent run there may be no three-edge straight. Find
    // provisional ports where neither adjoining station immediately turns back.
    if (contour.closed && connections.empty() && gates.size()<2 && count>=2*jointSpacing) {
        for (int i=0; i<count; ++i) {
            const auto& edge=rim[i];
            const auto& neighbor=rim[(i+1)%count];
            if (edge.outward==(neighbor.outward^2)) continue;
            if (std::ranges::any_of(gates,[&](const Gate& gate) {
                const int gap=std::abs(i-gate.station);
                return std::min(gap,count-gap)<jointSpacing;
            })) continue;
            const auto port=ExitAt(edge);
            if (seatsMeet(port)) gates.push_back({i,port});
        }
    }
    if (!contour.closed) {
        auto finish=ExitAt(rim.back());
        const Point step=Direction[finish.facing];
        if (terminal) finish=*terminal;
        else while (ground.Contains(finish.cell+step)) finish.cell=finish.cell+step;
        gates.push_back({count-1,finish,false,terminal.has_value(),nullptr,!terminal});
    }
    std::ranges::sort(gates,{},&Gate::station);
    return gates;
}

struct HeadingRun {
    Point direction{};
    int length=0;
};

HeadingRun StepHeading(Point from,Point to)
{
    const Point delta=to-from;
    const int factor=std::gcd(delta.x,delta.y);
    return factor ? HeadingRun{{delta.x/factor,delta.y/factor},std::max(std::abs(delta.x),std::abs(delta.y))}
        : HeadingRun{};
}

HeadingRun StepHeading(CliffPort entry,CliffPort next)
{
    return StepHeading(InterfacePoint(entry),InterfacePoint(next));
}

HeadingRun ContinueRun(HeadingRun before,HeadingRun next)
{
    if (!next.length) return before;
    if (before.direction==next.direction) next.length+=before.length;
    return next;
}

// A straight fixed connector is part of one continuous run, even if its
// two ends are paved as separate curves. Split the remaining straight
// distance symmetrically so either curve may be selected first.
HeadingRun TerminalRun(const TerrainDraft& fixed,std::size_t contour,CliffPort port)
{
    for (const auto& joint : fixed.junctions) {
        if (!joint.shape->traceSockets) continue;
        const auto pair=*joint.shape->traceSockets;
        for (int i=0; i<2; ++i) {
            const auto& here=joint.bindings[pair[i]];
            if (here.contour!=contour || here.ports[here.Uses(1)]!=port) continue;
            const auto& other=joint.bindings[pair[i^1]];
            const auto peer=other.ports[other.Uses(1)];
            auto run=StepHeading(peer,port);
            if (peer.facing!=(port.facing^2) || run.direction!=Direction[port.facing]) return {};
            const int allowance=(2*MaximumBoundaryDirectionLength-run.length)/2;
            run.length=2*MaximumBoundaryDirectionLength+1-allowance;
            return run;
        }
    }
    return {};
}

// A station covers one center cell or the two faces of a directed edge.
// Only a two-face station has a normal and participates in region checks.
struct GuideStation {
    Point at;
    std::optional<int> normal;
    Point Peer() const { return at+Direction[*normal]; }
};

std::vector<GuideStation> BoundaryStations(std::span<const RimEdge> guide)
{
    std::vector<GuideStation> stations;
    stations.reserve(guide.size());
    for (const auto& edge : guide) stations.push_back({edge.high,edge.outward});
    return stations;
}

// The editable strip and contact attribution use exactly the same
// stations, including the other two cells of a diagonal turn.
template<typename Visit>
void VisitGuideContacts(std::span<const GuideStation> edges,bool ring,Visit visit)
{
    for (std::size_t i=0; i<edges.size(); ++i) {
        const auto& edge=edges[i];
        visit(edge.at);
        if (edge.normal) visit(edge.Peer());
        if (!i && !ring) continue;
        const auto& prior=i ? edges[i-1] : edges.back();
        VisitVertexContacts(prior.at,edge.at,visit);
        if (edge.normal && prior.normal) VisitVertexContacts(prior.Peer(),edge.Peer(),visit);
    }
}

int PreferredStraightLength(std::span<const GuideStation> guide,GuideFit fit)
{
    int limit=MaximumBoundaryDirectionLength;
    if (fit==GuideFit::Follow) {
        HeadingRun run;
        for (std::size_t i=1; i<guide.size(); ++i) {
            run=ContinueRun(run,StepHeading(guide[i-1].at,guide[i].at));
            limit=std::max(limit,1+run.length);
        }
    }
    return limit;
}

struct RunState {
    HeadingRun heading;
    int offsets=0;

    bool Fits(int moreOffsets=0) const {
        return offsets+moreOffsets<=MaximumShoreOffsetRun;
    }
};

struct CourseStart {
    RunState run;
    bool singleHeading=true, allOffsets=true;

    void Append(const CourseStart& next)
    {
        if (singleHeading && next.run.heading.length) {
            singleHeading=!run.heading.length || run.heading.direction==next.run.heading.direction;
            if (singleHeading) run.heading=ContinueRun(run.heading,next.run.heading);
            singleHeading=singleHeading && next.singleHeading;
        }
        if (allOffsets) {
            run.offsets+=next.run.offsets;
            allOffsets=next.allOffsets;
        }
    }
};

struct NativeRun {
    CourseStart start;
    HeadingRun tail;
    bool offset=false;

    NativeRun(const CliffShape& shape,int entry) : offset(shape.lateralOffset) {
        Point previous=InterfacePoint(shape.ports[entry]);
        FollowNativeTrace(shape,entry,{},[&](Point at) {
            const auto leg=StepHeading(previous,at);
            previous=at;
            if (!leg.length) return;
            start.Append({{leg,0},true,true});
            tail=ContinueRun(tail,leg);
        });
        start.run.offsets=offset;
        start.allOffsets=offset;
    }

    bool Append(RunState& run) const {
        const RunState joined{ContinueRun(run.heading,start.run.heading),offset ? run.offsets+1 : 0};
        if (!joined.Fits()) return false;
        run={start.singleHeading ? joined.heading : tail,joined.offsets};
        return true;
    }
};

bool AppendNativePiece(RunState& run,const CliffShape& shape,const BoundaryPlacement& piece)
{
    return NativeRun(shape,piece.entry).Append(run);
}

enum class ReturnImpact : unsigned char { Clear, Apron, Footprint };

struct Step {
    Point origin;
    std::size_t shape;
    CliffPort next;
    RunState run;
    double cost;
    std::size_t order=0;
    int deviation=0;
    bool oddReturn=false;
    int excess=0;
    ReturnImpact impact=ReturnImpact::Clear;
};

// The same reverse traversal that admits a candidate publishes which
// physical continuations still connect the two exposed ends. No placement
// is selected for the peer until the requester has committed its chain.
class NativeContinuations {
    struct Contact { Point at; FaceUse use; };
    struct Link {
        std::size_t next;
        Point origin;
        const CliffShape* shape;
        NativeRun run;
        bool crosses;
        std::vector<Contact> contacts;
    };
    struct State {
        std::size_t at;
        RunState run;
        bool odd;
        std::size_t parent;
        const Link* via;
    };
    struct Node {
        std::vector<Link> exits;
        std::vector<std::size_t> arrivals;
        unsigned seen=0;
    };
    std::map<CliffPort,std::size_t> ports_;
    std::vector<Node> nodes_;
    std::vector<std::size_t> starts_;
    std::vector<bool> exits_;
    unsigned visit_=0;
    std::vector<State> pending_;
    RunState incoming_,closing_;
    int limit_=0;
    bool odd_=false;
    // The intersection of successful traversals bounds the set of
    // unavoidable cells. Discard it together with this immutable graph.
    std::set<Point> possible_,confirmed_;
    std::vector<Contact> witness_;
    void Remember(std::size_t i,const Link& last) {
        const bool first=witness_.empty();
        witness_.clear();
        std::set<Point> cells;
        for (auto link=&last; link;) {
            for (const auto& contact : link->contacts) cells.insert(contact.at);
            witness_.insert(witness_.end(),link->contacts.begin(),link->contacts.end());
            link=pending_[i].via;
            i=pending_[i].parent;
        }
        if (first) possible_=std::move(cells);
        else std::erase_if(possible_,[&](Point at) { return !cells.contains(at); });
    }
    std::size_t Index(CliffPort port) {
        auto [it,added]=ports_.emplace(port,nodes_.size());
        if (added) nodes_.emplace_back();
        return it->second;
    }
public:
    void Admit(CliffPort entry,CliffPort exit,const CliffShape& shape,Point origin,const NativeRun& run,bool crosses,
        const BoundaryProfile* profile) {
        const auto from=Index(entry),to=Index(exit);
        auto& departures=nodes_[from].exits;
        if (std::ranges::none_of(departures,[&](const Link& peer) {
            return peer.next==to && peer.origin==origin && peer.shape==&shape;
        })) {
            auto& link=departures.emplace_back(Link{to,origin,&shape,run,crosses,{}});
            for (const auto& frame : shape.frames)
                link.contacts.push_back({origin+frame.offset,FrameUse(profile,frame,shape.beach.minimum.empty())});
        }
    }
    void Bind(std::span<const CliffPort> entries,std::span<const CliffPort> exits,
        RunState incoming,RunState closing,int limit,bool odd) {
        incoming_=incoming;
        closing_=closing;
        limit_=limit;
        odd_=odd;
        for (auto port : entries) starts_.push_back(Index(port));
        for (auto port : exits) Index(port);
        exits_.resize(nodes_.size());
        for (auto port : exits) exits_[Index(port)]=true;
    }
    template<typename Blocked>
    bool Continues(CliffPort start,RunState incoming,int remaining,bool odd,const Blocked& blocked) {
        const auto at=ports_.find(start);
        if (at==ports_.end()) return false;
        return Reachable([&](const Contact& c) { return blocked(c.at); },
            Start{std::span(&at->second,1),incoming,remaining,odd});
    }
    // Only points on an existing continuation can be mandatory. Each
    // new mandatory point removes alternatives for the other participant.
    // A shared cut proves a conflict. Actual reconnection still verifies
    // both traces even when propagation leaves alternatives open.
    bool ForcedOverlap(NativeContinuations& other) {
        using Claims=std::map<Point,FaceUse>;
        const auto forced=[](NativeContinuations& graph,const Claims& obstacles,Claims& must) {
            const auto occupied=[&](Point p) {
                const auto it=obstacles.find(p);
                return it==obstacles.end() ? UnusedFace : it->second;
            };
            const auto blocked=[&](const Contact& c) { return Conflict(c,occupied); };
            if (!graph.Reachable(blocked)) return false;
            const auto contacts=graph.witness_;
            for (const auto& c : contacts) {
                if (auto it=must.find(c.at); it!=must.end() && (it->second!=SharedFace || c.use==SharedFace)) continue;
                // A cell may be unavoidable while its exposed side is not.
                // Propagate a side only if no other continuation can change it.
                if (c.use!=SharedFace && !graph.Reachable([&](const Contact& q) {
                    return (q.at==c.at && q.use==c.use) || blocked(q);
                })) must[c.at]=c.use;
                else if (!must.contains(c.at) && !graph.Reachable([&](const Contact& q) {
                    return q.at==c.at || blocked(q);
                })) must[c.at]=SharedFace;
            }
            return true;
        };
        Claims a,b;
        for (;;) {
            const auto previous=b;
            if (!forced(*this,b,a) || !forced(other,a,b)) return true;
            if (b==previous) return false;
        }
    }
    bool Required(Point cell) {
        if (!witness_.empty() && !possible_.contains(cell)) return false;
        if (confirmed_.contains(cell)) return true;
        if (Connected([&](Point at) { return cell==at; })) return false;
        confirmed_.insert(cell);
        return true;
    }
    template<typename Blocked>
    bool Connected(const Blocked& blocked) {
        return Reachable([&](const Contact& contact) { return blocked(contact.at); });
    }
    template<typename Claim>
    static bool Conflict(const Contact& c,const Claim& claim) {
        if (claim(c.at)!=UnusedFace) return true;
        if (c.use!=SharedFace) for (auto offset : Direction)
            if (AdjacentConflict(c.use,claim(c.at+offset))) return true;
        return false;
    }
    template<typename Claim>
    bool Compatible(const Claim& claim) {
        return Reachable([&](const Contact& c) { return Conflict(c,claim); });
    }
private:
    struct Start {
        std::span<const std::size_t> ports;
        RunState incoming;
        int remaining;
        bool odd;
    };
    template<typename Blocked>
    bool Reachable(const Blocked& blocked,std::optional<Start> suffix={}) {
        if (nodes_.empty()) return false;
        if (!suffix && !witness_.empty() && std::ranges::none_of(witness_,blocked)) return true;
        pending_.clear();
        ++visit_;
        const auto reach=[&](State s) {
            auto& node=nodes_[s.at];
            if (node.seen!=visit_) {
                node.seen=visit_;
                node.arrivals.clear();
            }
            for (auto index : node.arrivals) {
                const auto& prior=pending_[index];
                if (prior.odd==s.odd && prior.run.offsets<=s.run.offsets) return;
            }
            node.arrivals.push_back(pending_.size());
            pending_.push_back(s);
        };
        const auto from=suffix.value_or(Start{starts_,incoming_,limit_,odd_});
        for (auto start : from.ports) reach({start,from.incoming,from.odd,0,nullptr});
        std::size_t i=0;
        for (int depth=0; depth<from.remaining && i<pending_.size(); ++depth) {
            const auto end=pending_.size();
            for (; i<end; ++i) {
                const auto current=pending_[i];
                for (const auto& link : nodes_[current.at].exits) {
                    auto run=current.run;
                    if (!link.run.Append(run)) continue;
                    if (std::ranges::any_of(link.contacts,blocked)) continue;
                    const bool odd=current.odd!=link.crosses;
                    if (exits_[link.next]) {
                        if (!odd && run.Fits(closing_.offsets)) {
                            if (!suffix) Remember(i,link);
                            return true;
                        }
                    } else reach({link.next,run,odd,i,&link});
                }
            }
        }
        return false;
    }
};

// Freedom belongs to the original terminal. A newly exposed joint
// always binds to its retained neighbour, even on the map boundary.
struct OpenTerminals {
    bool entry=false,exit=false;
    int width=1,directions=4;
};

struct EditableArc {
    std::span<const BoundaryPlacement> oldPieces;
    const BoundaryPlacement* anchor;
    const BoundaryWindowCommit& commit;
    BoundaryFrameLookup remainingFrames{};
    bool straightEntry=false, straightExit=false;
    bool fixedExit=false;
    std::span<const Point> excluded{};
    OpenTerminals open{};
    std::span<const CliffPort> limits{};
    NativeContinuations* continuations=nullptr;
    std::optional<Point>* rejectedAt=nullptr;
    std::span<const RimEdge> original{};
};

struct PavedArcWindow {
    std::size_t contour;
    CliffPort entry, exit;
    RunState incoming, closing;
    ContourHistory history;
    std::span<const RimEdge> edges;
    std::vector<RimEdge> guide;
    bool straightEntry,straightExit,fixedExit;
    std::size_t first,past;
    bool wholeRing=false,keepsSeamOpen=false;
    OpenTerminals open{};
};

struct PavedRun {
    std::size_t contour;
    RunState incoming,closing;
    ContourHistory history;
    bool straightEntry,straightExit;
    PavedNativeRun native;
};

struct ObstructingSegment {
    PavedRun* run;
    std::size_t runStart,first,past;
    std::size_t selectedFirst,selectedPast;
    int direct=0,hits=0,primary=0;
    bool Active() const { return selectedFirst!=selectedPast; }
    // A cap and its supporting ordinary piece form one removable unit.
    // The same interval defines a contact and the subsequent expansion.
    std::size_t Before() const {
        auto i=first;
        if (i) do --i; while (i && run->native.Joint(i).cap);
        return i;
    }
    std::size_t After() const {
        const auto& native=run->native;
        auto i=past;
        if (i<native.Size()) do ++i; while (i<native.Size() && native.Joint(i).cap);
        return i;
    }
    bool Adjacent(std::size_t piece) const {
        return piece>=runStart+Before() && piece<runStart+After()
            && (piece<runStart+first || piece>=runStart+past);
    }
    std::size_t Ordinary() const {
        std::size_t count=0;
        for (auto i=first; i<past; ++i) count+=!run->native.Joint(i).cap;
        return count;
    }


    PavedArcWindow Window(const CliffRules& rules,std::span<const BoundaryPlacement> pieces,
        std::size_t begin,std::size_t end) const
    {
        const auto& native=run->native;
        auto incoming=run->incoming;
        auto history=run->history;
        const auto start=runStart+begin;
        for (const auto& piece : pieces.subspan(runStart,begin)) {
            const auto& shape=rules.Shape(piece.shape);
            AppendNativePiece(incoming,shape,piece);
            history.Append(InterfacePoint(Across(At(shape.ports[piece.entry^1],piece.origin)))
                -InterfacePoint(At(shape.ports[piece.entry],piece.origin)));
        }
        CourseStart after;
        for (const auto& piece : pieces.subspan(runStart+end,native.Size()-end)) {
            if (!after.singleHeading && !after.allOffsets) break;
            after.Append(NativeRun(rules.Shape(piece.shape),piece.entry).start);
        }
        after.Append({run->closing});
        auto slice=native.Slice(begin,end);
        return {run->contour,slice.entry,slice.exit,incoming,after.run,history,slice.edges,std::move(slice.guide),
            begin==0 && run->straightEntry,end==native.Size() && run->straightExit,true,
            start,runStart+end,false,false,{native.Free(begin),native.Free(end)}};
    }
};

struct ReconnectedArc {
    ProjectedArc arc;
    std::vector<BoundaryPlacement> pieces;
};

struct FixedPortSeats {
    CliffPort port;
    std::size_t contour;
    Point low, high;
    std::vector<std::vector<Point>> footprints,extensions,pairs;
    int sharedReach;

    FixedPortSeats(CliffPort mate,std::size_t owner,std::vector<std::vector<Point>> options,int reach)
        : port(mate),contour(owner),low(mate.cell),high(mate.cell),footprints(std::move(options)),sharedReach(reach) {
        Include(footprints);
    }

    void Include(const std::vector<std::vector<Point>>& options) {
        for (const auto& footprint : options) for (const auto at : footprint) {
            low={std::min(low.x,at.x),std::min(low.y,at.y)};
            high={std::max(high.x,at.x),std::max(high.y,at.y)};
        }
    }
};

struct PendingWithdrawal {
    std::vector<FixedPortSeats> seats;
    std::optional<NativeContinuations> paths;
    ObstructingSegment hit;
    std::size_t requester,depth,limit;
    std::vector<RimEdge> before,after,exposed;
    PavedArcWindow window{};
    std::size_t releasedFirst=0,releasedPast=0;
    RetainedArc retained;
    std::optional<ReconnectedArc> repair;

    PendingWithdrawal(ObstructingSegment segment,std::size_t active,std::size_t level)
        : hit(segment),requester(active),depth(level),limit(2*hit.Ordinary()) {}

    bool Locate(const CliffRules& rules,std::span<const BoundaryPlacement> pieces,const Contour& current) {
        // Expanding a window replaces an already restored guide, not the
        // native frames which were taken out on its first withdrawal.
        const auto& native=hit.run->native;
        exposed.clear();
        const auto startEdge=native.Joint(hit.first).edge,endEdge=native.Joint(hit.past).edge;
        if (releasedFirst!=releasedPast) {
            const auto edges=native.Edges();
            const auto oldStart=native.Joint(releasedFirst-hit.runStart).edge;
            const auto oldEnd=native.Joint(releasedPast-hit.runStart).edge;
            exposed.assign(edges.begin()+startEdge,edges.begin()+oldStart);
            exposed.insert(exposed.end(),window.guide.begin(),window.guide.end());
            exposed.insert(exposed.end(),edges.begin()+oldEnd,edges.begin()+endEdge);
        }
        window=hit.Window(rules,pieces,hit.first,hit.past);
        if (window.guide.empty() || window.edges.empty()) return false;
        if (hit.Active()) return true;
        return Bind(current.Edges(),exposed.empty() ? window.edges : std::span<const RimEdge>(exposed),current.closed);
    }

    // Locate in the current rim. Other disjoint intervals may have
    // already been released or reconnected since this one was opened.
    bool Bind(std::span<const RimEdge> current,std::span<const RimEdge> interval,bool closed) {
        if (interval.empty() || interval.size()>current.size()) return false;
        const auto start=std::ranges::find(current,interval.front());
        if (start==current.end()) return false;
        const auto first=static_cast<std::size_t>(start-current.begin());
        if (!closed && first+interval.size()>current.size()) return false;
        for (std::size_t i=0; i<interval.size(); ++i)
            if (current[(first+i)%current.size()]!=interval[i]) return false;
        const auto past=first+interval.size();
        if (past>current.size()) {
            before.clear();
            after.assign(current.begin()+(past-current.size()),start);
        } else {
            before.assign(current.begin(),start);
            after.assign(current.begin()+past,current.end());
        }
        retained=RetainArc(current,first,interval.size());
        return true;
    }

    std::vector<RimEdge> Join(std::span<const RimEdge> arc) const {
        auto joined=before;
        joined.insert(joined.end(),arc.begin(),arc.end());
        joined.insert(joined.end(),after.begin(),after.end());
        return joined;
    }
};

struct LocalWindowExchange {
    std::size_t active, neighbor;
    Point entry, exit;
    std::size_t withdrawn,restored;
    std::string outcome;
    std::size_t depth=0,ordinary=0,limit=0,source=0,projected=0;
    bool committed=false;
    std::size_t pending=0;
};

std::string Coordinate(Point at);

// Leaving a shared approach at the guide is only feasible if each other
// port can still receive its first two native mates. Compare against the
// original sets simultaneously, before promoting any longer footprint.
void ResolveSharedApproaches(std::span<FixedPortSeats> seats)
{
    for (auto& seat : seats) if (!seat.extensions.empty()) {
        seat.Include(seat.extensions);
        for (const auto& peer : seats) {
            if (&peer==&seat || peer.low.x>seat.high.x || peer.high.x<seat.low.x
                || peer.low.y>seat.high.y || peer.high.y<seat.low.y) continue;
            std::erase_if(seat.extensions,[&](const auto& extension) {
                return std::ranges::none_of(peer.footprints,[&](const auto& mate) {
                    return std::ranges::none_of(mate,[&](Point at) {
                        return std::ranges::find(extension,at)!=extension.end();
                    });
                });
            });
        }
    }
    // Keep the two-piece alternatives for short local withdrawals.
    for (auto& seat : seats) if (!seat.extensions.empty()) {
        seat.pairs=std::move(seat.footprints);
        seat.footprints=std::move(seat.extensions);
    }
}

struct NativeSeat {
    CliffPort next;
    std::vector<Point> cells;
    const CliffShape* shape;
    int nearEnd;
};

// Only a single axial grid step can be combined with its adjoining copy.
// Corner pairs separated by a cap use the other merge rule.
bool CanMergeAdjacent(const CliffShape& shape)
{
    const auto delta=InterfacePoint(shape.ports[1])-InterfacePoint(shape.ports[0]);
    return (!delta.x || !delta.y) && std::abs(delta.x)+std::abs(delta.y)==2;
}

bool StraightNativeMate(const CliffShape& shape)
{
    const auto& [a,b]=shape.ports;
    return !shape.lateralOffset && a.side==b.side && a.facing==(b.facing^2) && !shape.anchorPreference;
}

constexpr auto NoBoundaryPiece=static_cast<std::size_t>(-1);

// All open intervals keep their own current joints and return paths.
// The requester sees their union. No tentative placement is retained.
struct PendingReturns {
    std::vector<PendingWithdrawal*> arcs;
    bool Any() const {
        return std::ranges::any_of(arcs,[](auto* arc) { return arc->paths.has_value(); });
    }
    bool Required(Point cell) const {
        return std::ranges::any_of(arcs,[&](auto* arc) { return arc->paths && arc->paths->Required(cell); });
    }
    template<typename Claim>
    ReturnImpact Impact(const Claim& claim) const {
        auto impact=ReturnImpact::Clear;
        for (auto* arc : arcs) {
            if (!arc->paths || arc->paths->Compatible(claim)) continue;
            if (!arc->paths->Connected([&](Point at) { return claim(at)!=UnusedFace; })) return ReturnImpact::Footprint;
            impact=ReturnImpact::Apron;
        }
        return impact;
    }
    bool Holds(const FixedPortSeats& seat) const {
        return std::ranges::any_of(arcs,[&](const auto* arc) {
            return std::ranges::any_of(arc->seats,[&](const auto& other) {
                return seat.port==other.port && seat.contour==other.contour;
            });
        });
    }
};

struct CurvePavingWork {
    const MapDomain domain;
    const CliffRules& catalog;
    const TerrainDraft& fixed;
    std::vector<std::size_t>& owners;
    std::vector<BoundaryPlacement>& pieces;
    std::vector<std::pair<std::size_t,Point>>& joinedWindows;
    std::vector<std::pair<std::size_t,Point>>& projectedArcs;
    std::vector<std::pair<std::size_t,Point>>& cornerMerges;
    std::array<int,3> cornerBalance{};
    std::span<const CurveConnection> connections{};
    std::span<const FixedPortSeats> fixedPortSeats{};
    WalkConnectivity* walking=nullptr;
    std::span<Contour> contours{};
    std::span<const CurveWave> styles{};
    std::vector<PavedRun> pavedRuns;
    std::span<const std::size_t> ahead{};
    std::vector<LocalWindowExchange>* exchanges=nullptr;
    PendingReturns pending;
    std::span<const MapCell> committed{};
    std::ostream* trace=nullptr;
    std::string_view stage{};
    std::size_t section=0;

    CurveId::Family family=CurveId::Boundary;
    const FixtureObstacles& fixtures=domain.fixtures.Obstacles();

    ArcAccess Access(std::size_t id,CliffPort first,CliffPort last) const {
        return fixtures.Between({family,id},first,last);
    }

    // A cut exposes exactly the ports of the pieces left in place.
    // Reuse the live footprint index, including during a rollback.
    bool Joined(CurveId line,CliffPort mate,const BoundaryFrameLookup& remaining={}) const {
        if (line.family!=family || !domain.Contains(mate.cell)) return false;
        const auto matches=[&](const CliffShape& shape,Point origin) {
            return std::ranges::any_of(shape.ports,[&](CliffPort port) {
                return At(port,origin)==mate;
            });
        };
        if (remaining) {
            const auto claim=remaining(mate.cell);
            return claim.frame && claim.shape && claim.contour==line.index &&
                matches(*claim.shape,mate.cell-claim.frame->offset);
        }
        if (owners.empty()) return false;
        const auto held=owners[domain.Index(mate.cell)];
        if (held==NoBoundaryPiece) return false;
        const auto& piece=pieces[held];
        return piece.contour==line.index && matches(catalog.Shape(piece.shape),piece.origin);
    }

    bool Blocked(Point at,const ArcAccess& active,const BoundaryFrameLookup& remaining={}) const {
        return fixtures.Blocks(at,active,[&](CurveId line,CliffPort mate) {
            return Joined(line,mate,remaining);
        });
    }

    // A transverse contact can slide along its full segment. Preserve
    // at least one contiguous placement for each approaching rim.
    template<class Visit>
    void VisitOpenContacts(std::size_t active,Point low,Point past,Visit visit) const {
        if (ahead.empty()) return;
        for (const auto& line : fixed.crossings) {
            if (line.owner!=contours[active].waterRegion || line.last.x<low.x || line.last.y<low.y
                || line.first.x>=past.x || line.first.y>=past.y) continue;
            for (auto id : ahead) {
                const auto& other=contours[id];
                if (id==active || other.waterRegion!=line.owner) continue;
                const auto hit=std::ranges::find_if(other.Edges(),[&](const RimEdge& e) {
                    const auto d=Direction[e.outward],axis=line.last-line.first;
                    return (d.x*axis.y==axis.x*d.y) && line.Touches(e);
                });
                if (hit==other.Edges().end()) continue;
                // The actual connection may have slid along the
                // segment. The two native faces must have the correct
                // owner and orientation before we release the slot.
                const auto& profile=ProfileFor(other);
                const auto face=[&](Point p,int side) {
                    const auto cell=FrameAt(p);
                    return cell.frame && cell.contour==id && cell.side==side;
                };
                const auto d=Direction[hit->outward];
                const auto settled=[&](Point p) {
                    const auto high=line.side==BoundaryProfile::LeftLayer ? p-d : p;
                    return profile.CoversEdge(face(high,BoundaryProfile::RightLayer),
                        face(high+d,BoundaryProfile::LeftLayer));
                };
                const auto first=d.x+d.y>0 ? line.first : line.last;
                auto station=first;
                while (line.Includes(station) && !settled(station)) station=station+d;
                if (line.Includes(station)) continue;
                const int count=profile.ContactWidth();
                std::vector<std::vector<Point>> options;
                for (auto p=first; line.Includes(p); p=p+d) {
                    std::vector<Point> cells;
                    for (auto at=p; line.Includes(at) && int(cells.size())<count; at=at+d) {
                        if (!domain.Contains(at) || fixed.Occupied(domain.Index(at),other.low)) break;
                        cells.push_back(at);
                    }
                    if (int(cells.size())==count) options.push_back(std::move(cells));
                }
                visit(hit->high,options);
            }
        }
    }

    void IndexFootprint(const BoundaryPlacement& piece,std::size_t owner) {
        for (const auto& frame : catalog.Shape(piece.shape).frames) {
            const auto at=piece.origin+frame.offset;
            if (domain.Contains(at)) owners[domain.Index(at)]=owner;
        }
    }

    void CountCorner(const BoundaryPlacement& piece,int delta) {
        const auto corner=catalog.Shape(piece.shape).corner;
        if (corner.pair) cornerBalance[corner.pair]+=corner.width==1 ? delta : -delta;
    }
    // Undo the geometry that still belongs to this interval. A previous
    // value may predate a repair on another curve sharing the same cells.
    bool Uncover(WalkConnectivity::Changes& bare,std::size_t contour,std::span<const RimEdge> before,
        std::span<const RimEdge> guide,std::size_t first,std::size_t past,
        std::size_t skipFirst=0,std::size_t skipPast=0) const {
        const auto& otherCourse=contours[contour];
        const auto& profile=ProfileFor(otherCourse);
        const auto sweep=SweptArcSides(domain,before,guide);
        if (!sweep) return false;
        for (const auto& [at,side] : *sweep) {
            if (!domain.Contains(at)) continue;
            const auto owner=owners[domain.Index(at)];
            if (owner==NoBoundaryPiece || (owner>=first && owner<past))
                walking->AddGroundChange(bare,at,profile.SurfaceForSide(otherCourse,side));
        }
        for (std::size_t i=first; i<past; ++i) {
            if (i>=skipFirst && i<skipPast) continue;
            for (const auto& frame : catalog.Shape(pieces[i].shape).frames) {
                const auto at=pieces[i].origin+frame.offset;
                if (!domain.Contains(at)) continue;
                const int side=NearestArcSide(guide,at).value_or(profile.FrameSide(frame));
                walking->AddGroundChange(bare,at,profile.SurfaceForSide(otherCourse,side));
            }
        }
        return true;
    }

    BoundaryFrameClaim FrameAt(Point at) const {
        if (!domain.Contains(at) || owners.empty()) return {};
        const auto index=owners[domain.Index(at)];
        if (index==NoBoundaryPiece) return {};
        const auto& settled=pieces[index];
        const auto& shape=catalog.Shape(settled.shape);
        const auto frame=std::ranges::find(shape.frames,at-settled.origin,&CliffFrame::offset);
        if (frame==shape.frames.end()) return {};
        const auto& curve=contours[settled.contour];
        const auto& profile=ProfileFor(curve);
        return {&*frame,settled.contour,profile.FrameSide(*frame),
            profile.needsFlatApron && shape.beach.minimum.empty(),shape.family,&shape,&curve};
    }

};

// Only an actual rejected frame can initiate a request. Follow that
// contact along the piece chain, including portions of the guide hidden
// behind the first collision in the reverse traversal.
std::optional<ObstructingSegment> LocateObstruction(const CurvePavingWork& work,const BoundaryProfile& profile,
    std::span<const ObstructingSegment> runs,const NativeCollisions& collisions,
    std::span<const RimEdge> guide,const std::set<std::size_t>& locked,std::size_t primary=0,
    const std::deque<PendingWithdrawal>* open=nullptr)
{
    std::set<Point> corridor;
    VisitGuideContacts(BoundaryStations(guide),false,[&](Point p) { corridor.insert(p); });
    // Contacts include the physical face of an apron. Its underlying
    // cells can touch the next settled face without overlapping it.
    std::set<Point> adjacent;
    if (profile.needsFlatApron)
        for (auto e : guide) adjacent.insert(e.high-Direction[e.outward]);
    std::set<Point> editable;
    // A primary request and a dependent one can both see separated
    // contacts on the same turn. Preserve only the intervening local run.
    for (const auto at : corridor)
        VisitClearanceVicinity(work.domain,at,[&](Point cell) { editable.insert(cell); },CliffPortApproach);
    std::optional<ObstructingSegment> best;
    for (auto hit : runs) {
        const auto& native=hit.run->native;
        if (locked.contains(hit.run->contour)) continue;
        const auto base=hit.runStart,size=native.Size();
        if (std::ranges::none_of(collisions,[&](const auto& item) {
            return base<=item.piece && item.piece<base+size;
        })) continue;
        std::vector<int> contacts(size),direct(size);
        for (const auto& contact : collisions) if (contact.piece>=base && contact.piece<base+size) {
            ++contacts[contact.piece-base];
            direct[contact.piece-base]+=corridor.contains(contact.cell);
        }
        std::vector<bool> onGuide(size);
        for (std::size_t i=0; i<size; ++i) {
            const auto& piece=work.pieces[base+i];
            const auto& shape=work.catalog.Shape(piece.shape);
            onGuide[i]=std::ranges::any_of(shape.frames,[&](const CliffFrame& frame) {
                const auto p=piece.origin+frame.offset;
                if (corridor.contains(p)) return true;
                if (!adjacent.contains(p)) return false;
                const auto& other=ProfileFor(work.contours[piece.contour]);
                return AdjacentConflict(ApronFace,FrameUse(&other,frame,shape.beach.minimum.empty()));
            });
        }
        // Two observed contacts on the same return can straddle pieces
        // hidden from reverse traversal. Join only across the same edit
        // window, never past a remote turn, and never beyond a contact.
        std::vector<bool> between(size);
        if (!editable.empty()) {
            auto previous=size;
            for (std::size_t i=0; i<size; ++i) {
                // A settled frame on the requested guide is a second
                // observed contact, even behind the reverse frontier.
                // It cannot start a withdrawal without a rejected frame.
                if (contacts[i] || onGuide[i]) {
                    if (previous!=size) std::fill(between.begin()+previous,between.begin()+i,true);
                    previous=i;
                } else if (previous!=size && !native.Joint(i).cap) {
                    const auto& piece=work.pieces[base+i];
                    if (std::ranges::none_of(work.catalog.Shape(piece.shape).frames,[&](const auto& frame) {
                        return editable.contains(piece.origin+frame.offset);
                    })) previous=size;
                }
            }
        }
        const auto touches=[&](std::size_t i) {
            return contacts[i] || between[i] || onGuide[i];
        };
        for (std::size_t i=0; i<size;) {
            if (!touches(i)) { ++i; continue; }
            hit.first=i;
            hit.direct=hit.hits=0;
            do {
                hit.direct+=direct[i];
                hit.hits+=contacts[i++];
            } while (i<size && touches(i));
            if (!hit.hits) continue;
            hit.past=i;
            while (hit.first && native.Joint(hit.first).cap) --hit.first;
            while (hit.past<size && native.Joint(hit.past).cap) ++hit.past;
            if (open && std::ranges::any_of(*open,[&](const auto& other) {
                return hit.run==other.hit.run && hit.first<=other.hit.past && hit.past>=other.hit.first;
            })) continue;
            const auto entry=native.Joint(hit.first).port,exit=native.Joint(hit.past).port;
            const auto inside=[&](CliffPort port) {
                return work.domain.Contains(port.cell) && work.domain.Contains(Across(port).cell);
            };
            if (entry==exit || !hit.Ordinary() || (!native.Free(hit.first) && !inside(entry))
                || (!native.Free(hit.past) && !inside(exit))) continue;
            hit.primary=0;
            for (std::size_t j=0; j<primary; ++j)
                hit.primary+=collisions[j].piece>=base+hit.first && collisions[j].piece<base+hit.past;
            if (!best || std::tuple{hit.primary!=0,hit.direct,hit.hits}>std::tuple{best->primary!=0,best->direct,best->hits}) best=hit;
        }
    }
    return best;
}

// Original piece numbers remain stable until the last dependent run is
// reconnected. Only the occupancy and the editable rims change meanwhile.
class NativeExchange {
public:
    explicit NativeExchange(CurvePavingWork& work) : work_(work),priorBalance_(work.cornerBalance),firstLog_(work.exchanges ? work.exchanges->size() : 0) {}

    // Sibling windows share a level. Only a blocked return can take
    // the dependency chain one level deeper.
    static constexpr std::size_t MaximumDepth=5;
    PendingWithdrawal* Begin(ObstructingSegment segment,std::size_t requester,const PendingWithdrawal* parent) {
        if (parent && parent->depth>=MaximumDepth) return nullptr;
        const auto owner=parent ? parent->hit.run->contour : requester;
        locked.insert(segment.run->contour);
        return &requests.emplace_back(segment,owner,parent ? parent->depth+1 : 1);
    }

    std::deque<PendingWithdrawal> requests;
    std::map<std::size_t,std::vector<RimEdge>> previous;
    std::set<std::size_t> locked;
    WalkConnectivity::Changes undo;

    // A retained mate is a boundary between sibling withdrawals.
    // Grow and contact attribution count the same ordinary pieces.
    bool Extend(ObstructingSegment& hit,const PendingWithdrawal& current,std::size_t remaining,
        bool start,bool finish) const {
        if (!remaining) return false;
        auto left=start ? hit.Before() : hit.first;
        auto right=finish ? hit.After() : hit.past;
        for (const auto& part : requests) {
            if (&part==&current || hit.run!=part.hit.run) continue;
            if (part.hit.past<hit.first && left<=part.hit.past) left=hit.first;
            if (part.hit.first>hit.past && right>=part.hit.first) right=hit.past;
        }
        if (remaining==1 && left<hit.first) right=hit.past;
        const auto& native=hit.run->native;
        if ((left==hit.first && right==hit.past) || native.Joint(left).port==native.Joint(right).port) return false;
        hit.first=left;
        hit.past=right;
        return true;
    }

    bool Expand(ObstructingSegment& hit,const PendingWithdrawal& current,bool start=true,bool finish=true) const {
        return Extend(hit,current,current.limit-hit.Ordinary(),start,finish);
    }

    // Only the immediately adjoining ordinary piece (including its
    // caps) belongs to this cut. An untouched piece between collisions
    // remains a mate for the two independently exposed runs.
    bool Reaches(const PendingWithdrawal& part,bool left,const NativeCollisions& frontier) const {
        auto range=part.hit;
        if (!Expand(range,part,left,!left)) return false;
        const auto first=range.runStart+(left ? range.first : part.hit.past);
        const auto past=range.runStart+(left ? part.hit.first : range.past);
        return std::ranges::any_of(frontier,[&](const auto& c) {
            return first<=c.piece && c.piece<past;
        });
    }

    void ProtectOthers(const PendingWithdrawal* current=nullptr) {
        work_.pending.arcs.clear();
        for (auto& arc : requests) if (!arc.repair && &arc!=current) work_.pending.arcs.push_back(&arc);
    }
    ~NativeExchange() { work_.pending.arcs.clear(); }

    std::vector<BoundaryPlacement> Course(const PavedArcWindow& window,std::size_t past,
        std::span<const BoundaryPlacement> proposed,std::size_t& before) const {
        std::vector<BoundaryPlacement> course;
        for (std::size_t i=0; i<past;) {
            if (work_.pieces[i].contour!=window.contour) { ++i; continue; }
            const auto edit=std::ranges::find_if(requests,[&](const auto& part) { return part.window.first==i; });
            if (edit==requests.end()) {
                course.push_back(work_.pieces[i++]);
                continue;
            }
            if (i==window.first) {
                before=course.size();
                course.insert(course.end(),proposed.begin(),proposed.end());
            } else if (edit->repair) {
                const auto& pieces=edit->repair->pieces;
                course.insert(course.end(),pieces.begin(),pieces.end());
            }
            i=edit->window.past;
        }
        return course;
    }

    void Record(const PendingWithdrawal& request,std::string outcome) {
        if (!work_.exchanges) return;
        const auto& window=request.window;
        const auto& hit=request.hit;
        const auto& native=hit.run->native;
        work_.exchanges->push_back({request.requester,hit.run->contour,window.entry.cell,window.exit.cell,
            window.past-window.first,request.repair ? request.repair->pieces.size() : 0,std::move(outcome),
            request.depth,hit.Ordinary(),request.limit,
            native.Joint(hit.past).source-native.Joint(hit.first).source,window.edges.size(),false,
            static_cast<std::size_t>(std::ranges::count_if(requests,[](const auto& p) { return !p.repair; }))});
    }

    bool Release(PendingWithdrawal& request) {
        auto& w=work_;
        const auto& window=request.window;
        if (!ExposeGround(w,request)) return false;
        for (auto i=window.first; i<window.past; ++i) {
            if (i>=request.releasedFirst && i<request.releasedPast) continue;
            w.CountCorner(w.pieces[i],-1);
            w.IndexFootprint(w.pieces[i],NoBoundaryPiece);
        }
        request.releasedFirst=window.first;
        request.releasedPast=window.past;
        return true;
    }

    void Restore() {
        auto& w=work_;
        if (w.walking) w.walking->Undo(undo);
        w.cornerBalance=priorBalance_;
        for (const auto& part : requests) for (auto p=part.releasedFirst; p<part.releasedPast; ++p)
            w.IndexFootprint(w.pieces[p],p);
    }

    void Committed() {
        if (work_.exchanges) for (auto i=firstLog_; i<work_.exchanges->size(); ++i)
            (*work_.exchanges)[i].committed=true;
    }

private:
    CurvePavingWork& work_;
    std::array<int,3> priorBalance_;
    std::size_t firstLog_;

    bool ExposeGround(CurvePavingWork& work,const PendingWithdrawal& request) {
        if (!work.walking) return true;
        const auto& window=request.window;
        const auto before=request.exposed.empty() ? window.edges : std::span<const RimEdge>(request.exposed);
        WalkConnectivity::Changes bare,changes;
        if (!work.Uncover(bare,window.contour,before,window.guide,window.first,window.past,
                request.releasedFirst,request.releasedPast) || work.walking->Accept(bare,changes)) return false;
        undo.merge(changes);
        return true;
    }
};

}

class TerrainCurve final {
public:
    TerrainCurve(std::size_t id,Contour& course,const BoundaryProfile& profile,const CurveWave& wave,int waterTile,
        std::span<CurveConnection* const> ports={})
        : id_(id),datum_(course.low),family_(profile.family),allowsRepeatedArt_(profile.allowsRepeatedArt),
          wave_(wave),course_(&course),profile_(&profile),ports_(ports),fill_(profile.MakeFill(course,waterTile)) {}

    TerrainCurve(std::size_t id,int datum,BoundaryFamily family,bool allowsRepeatedArt,const CurveWave& wave)
        : id_(id),datum_(datum),family_(family),allowsRepeatedArt_(allowsRepeatedArt),wave_(wave) {}

    CurveWaveReport PrepareCourse(HeightField& surface,const std::vector<bool>& locked,
        CurveRegionValues* wet,std::uint32_t seed,WalkConnectivity* walking,CurveCrossings crossings);
    void Pave(CurvePavingWork& work,std::uint32_t seed,const Contour& reference) const;
    bool TryWindow(const CurvePavingWork& work,const EditableArc& edit,std::uint32_t seed) const;
    void CollectFixedPortSeats(const CurvePavingWork& work,std::span<const CurveConnection> connections,
        std::vector<FixedPortSeats>& seats) const;
    const BoundaryFill& Fill() const { return fill_.value(); }

private:
    friend class TerrainGeneration;
    struct Selection {
        std::vector<Step> path;
        CliffPort entry{};
        RunState tail;
        CourseStart head;
        std::string failure;
        std::optional<Point> uncovered;
        NativeCollisions blockers;
    };

    Selection SelectTiles(const CurvePavingWork& work,CliffPort start,CliffPort goal,std::span<const GuideStation> guide,RunState incoming,
        RunState closing,const ContourHistory& history,std::span<const Point> opening,
        bool wholeRing,bool keepsSeamOpen,int apron,const EditableArc& edit,const CurveWave& wave,std::uint32_t seed,
        GuideFit fit=GuideFit::Natural) const;
    std::optional<BoundaryPlacement> MergeNativePieces(const CliffRules& rules,
        const BoundaryPlacement& a,const BoundaryPlacement& b,const BoundaryPlacement* cap=nullptr) const;
    void SelectBoundaryArt(const CliffRules& rules,std::vector<BoundaryPlacement>& pieces,std::size_t first,std::uint32_t seed,
        const std::function<bool(const BoundaryPlacement&)>& releaseCap={}) const;
    std::optional<ProjectedArc> ProjectArc(const CurvePavingWork& work,std::span<const RimEdge> original,
        std::span<const RimEdge> guide,const NativeBoundaryChain& chain,const RetainedArc& retained) const;
    std::vector<RimEdge> AvailableGuide(const CurvePavingWork& work,const PavedArcWindow& window,
        std::span<const RimEdge> course,const RetainedArc& retained,auto& peer) const;
    std::optional<WalkRejection> CheckPassages(CurvePavingWork& work,const ProjectedArc& arc,
        std::span<const BoundaryPlacement> pieces,WalkConnectivity::Changes& previous) const;
    void RefreshSeats(const CurvePavingWork& work,PendingWithdrawal& part) const;
    std::optional<ReconnectedArc> ReconnectWindow(CurvePavingWork& work,const PavedArcWindow& window,
        const RetainedArc& retained,bool active,std::uint32_t seed,
        std::string& failure,NativeCollisions& blockers,NativeExchange& exchange,std::size_t primaryEnd) const;
    bool FitsNativeFootprint(const CurvePavingWork& work,const CliffFrame& frame,Point at,bool plain,const ArcAccess& access,
        const BoundaryFrameLookup& remaining={},NativeCollisions* contacts=nullptr) const;
    std::vector<NativeSeat> NativeSeatFootprints(const CurvePavingWork& work,CliffPort port,bool entering,
        bool straight=false,const ArcAccess& access={}) const;

    std::size_t id_;
    int datum_;
    BoundaryFamily family_;
    bool allowsRepeatedArt_;
    const CurveWave& wave_;
    Contour* course_=nullptr;
    const BoundaryProfile* profile_=nullptr;
    std::span<CurveConnection* const> ports_{};
    std::optional<BoundaryFill> fill_;
};

bool TerrainCurve::FitsNativeFootprint(const CurvePavingWork& work,const CliffFrame& frame,Point at,bool plain,const ArcAccess& access,
    const BoundaryFrameLookup& remaining,NativeCollisions* contacts) const
{
    const auto& ground=work.domain;
    const auto index=ground.Index(at);
    const int rise=std::max<int>(frame.elevation,profile_ ? profile_->heightStep : 0);
    if (work.fixed.Occupied(index,datum_+rise)) return false;
    const auto& limits=work.fixed.viewCeiling;
    if (!limits.empty()) {
        const auto cap=limits[index];
        const int z=datum_+frame.elevation;
        if ((cap.visible && z>=cap.visible) ||
            (cap.cliffBack && z>=cap.cliffBack && MapGenHills::IsCliffBack(frame.terrain))) return false;
    }
    if (work.Blocked(at,access,remaining)) return false;
    if (!work.committed.empty()) {
        const auto& surface=work.committed[index];
        if (surface.tile || surface.slope || surface.elevation!=datum_+frame.elevation) return false;
    }
    if (profile_ && profile_->needsFlatApron && !HasFlatApron(ground,work.catalog,work.fixed,at,datum_+frame.elevation,frame)) return false;
    // A native frame owns its exposed apron. Either member of the
    // contact may have been laid first and either one may be withdrawn.
    const auto use=FrameUse(profile_,frame,plain);
    if (use!=SharedFace)
        for (const auto direction : Direction) {
            const auto near=at+direction;
            if (!ground.Contains(near)) continue;
            const auto other=remaining ? remaining(near) : work.FrameAt(near);
            if (!other.frame || other.family==family_) continue;
            const auto adjacent=other.uniformApron && other.side==BoundaryProfile::RightLayer ? ApronFace : SolidFace;
            if (!AdjacentConflict(use,adjacent)) continue;
            if (remaining || !contacts) return false;
            contacts->push_back({work.owners[ground.Index(near)],near,other.contour});
        }
    return true;
}

std::vector<NativeSeat> TerrainCurve::NativeSeatFootprints(const CurvePavingWork& work,CliffPort port,bool entering,
    bool straight,const ArcAccess& access) const
{
    std::vector<NativeSeat> seats;
    const auto& catalog=work.catalog;
    const auto& ground=work.domain;
    const auto& turns=entering ? catalog.Entering(port,family_) : catalog.Leaving(port,family_);
    for (const auto& turn : turns) {
        const auto& shape=catalog.Shape(turn.shape);
        if (straight && !StraightNativeMate(shape)) continue;
        const int nearEnd=entering ? turn.entry : turn.entry^1;
        const auto origin=port.cell-shape.ports[nearEnd].cell;
        if (!shape.VisiblePorts(ground,origin)) continue;
        std::vector<Point> cells;
        std::size_t clipped=0;
        for (const auto& frame : shape.frames) {
            const auto at=origin+frame.offset;
            if (!ground.Contains(at)) {
                if (!shape.portWidth) break;
                ++clipped;
                continue;
            }
            const auto index=ground.Index(at);
            if (work.owners[index]!=NoBoundaryPiece) break;
            if (!FitsNativeFootprint(work,frame,at,shape.beach.minimum.empty(),access)) break;
            cells.push_back(at);
        }
        if (cells.empty() || cells.size()+clipped!=shape.frames.size()) continue;
        const auto next=Across(At(shape.ports[nearEnd^1],origin));
        seats.push_back({next,std::move(cells),&shape,nearEnd});
    }
    return seats;
}

// Traverse the confirmed arm in the direction away from one fixed socket.
// Stop at the next insertion, including one that straddles station zero.
template<typename Visit>
void VisitPortArm(const Contour& curve,std::span<const CurveConnection> links,
    const CurveConnection& link,int end,Visit visit)
{
    const auto& edges=curve.Edges();
    const int count=static_cast<int>(edges.size());
    const int origin=end ? link.cut.last : link.cut.first;
    for (int n=1; n<count; ++n) {
        const int station=origin+(end ? n : -n);
        if (!curve.closed && (station<0 || station>=count)) break;
        const int index=(station%count+count)%count;
        if (std::ranges::any_of(links,[&](const CurveConnection& other) {
            return other.contour==link.contour && other.Uses(end^1)
                && index==(end ? other.cut.first : other.cut.last)%count;
        })) break;
        if (!visit(edges[index],n)) break;
    }
}

void TerrainCurve::CollectFixedPortSeats(const CurvePavingWork& work,std::span<const CurveConnection> connections,
    std::vector<FixedPortSeats>& seats) const
{
    for (const auto& link : connections) if (link.contour==id_) for (int end=0; end<2; ++end) {
        if (!link.Uses(end)) continue;
        const auto port=Across(link.ports[end]);
        const auto access=work.Access(id_,port,port);
        const bool straight=link.straightApproach>0;
        const auto distance=[&](Point at) { return std::abs(at.x-port.cell.x)+std::abs(at.y-port.cell.y); };
        const int sharedReach=std::max(link.approach,link.straightApproach)+2;
        const bool sharedApproach=std::ranges::any_of(connections,[&](const CurveConnection& other) {
            for (int side : {0,1}) if (other.Uses(side) && (&other!=&link || end!=side))
                if (distance(Across(other.ports[side]).cell)<=sharedReach) return true;
            return false;
        });
        // A free cell at the right distance may lead back behind the
        // fixture. Locate where this arm actually leaves the shared area.
        std::vector<RimEdge> outlet;
        if (sharedApproach && course_)
            VisitPortArm(*course_,connections,link,end,[&](const RimEdge& edge,int) {
                const int d=std::min(distance(edge.high),distance(edge.Low()));
                if (d>=sharedReach) outlet.push_back(edge);
                return d<=sharedReach;
            });
        std::vector<std::vector<Point>> footprints, extended, terminalSeats;
        RunState through;
        if (straight && link.Through()) {
            through.heading=StepHeading(link.ports[end^1],link.ports[end]);
            through.heading.length+=MinimumStraightMateLength;
        } else if (!link.Through()) through.heading=TerminalRun(work.fixed,id_,link.ports[end]);
        std::vector<Point> cells;
        const auto continueSeat=[&](const auto& self,CliffPort entry,RunState run,int depth) -> void {
            if (!work.domain.Contains(entry.cell)) {
                extended.push_back(cells);
                return;
            }
            // The last piece inside the approach still requires a free
            // exit cell. A continuation ending against another footprint
            // (including its own return bend) is not an available mate.
            if (std::ranges::find(cells,entry.cell)!=cells.end()) return;
            if (distance(entry.cell)>=sharedReach) {
                const auto index=work.domain.Index(entry.cell);
                if (work.fixed.keyFrames[index] || work.fixed.clearLandings[index] || work.Blocked(entry.cell,access)) return;
                const auto touches=[&](Point p) {
                    return p==entry.cell || std::ranges::find(cells,p)!=cells.end();
                };
                if (!outlet.empty() && std::ranges::none_of(outlet,[&](const RimEdge& edge) {
                    // A native extension can already meet the outlet across
                    // a shared cell edge. The guide does not own the next frame.
                    return touches(edge.high) || touches(edge.Low()) ||
                        std::ranges::any_of(Direction,[&](Point d) { return touches(edge.high+d) || touches(edge.Low()+d); });
                })) return;
                extended.emplace_back(cells).push_back(entry.cell);
                return;
            }
            if (depth>sharedReach) return;
            for (const auto& part : NativeSeatFootprints(work,entry,end==1,false,access)) {
                if (std::ranges::any_of(part.cells,[&](Point at) { return std::ranges::find(cells,at)!=cells.end(); }))
                    continue;
                auto next=run;
                if (!NativeRun(*part.shape,part.nearEnd).Append(next)) continue;
                const auto size=cells.size();
                cells.insert(cells.end(),part.cells.begin(),part.cells.end());
                self(self,part.next,next,depth+1);
                cells.resize(size);
            }
        };
        for (const auto& first : NativeSeatFootprints(work,port,end==1,straight,access)) {
            auto head=through;
            if (!NativeRun(*first.shape,first.nearEnd).Append(head)) continue;
            const auto next=first.next.cell;
            if (!work.domain.Contains(next) || work.fixed.keyFrames[work.domain.Index(next)]) {
                footprints.push_back(first.cells);
                continue;
            }
            for (const auto& second : NativeSeatFootprints(work,first.next,end==1,false,access)) {
                if (std::ranges::any_of(second.cells,[&](Point at) { return std::ranges::find(first.cells,at)!=first.cells.end(); })) continue;
                auto tail=head;
                if (!NativeRun(*second.shape,second.nearEnd).Append(tail)) continue;
                auto& combined=footprints.emplace_back(first.cells);
                combined.insert(combined.end(),second.cells.begin(),second.cells.end());
                if (sharedApproach) {
                    cells=combined;
                    continueSeat(continueSeat,second.next,tail,2);
                }
            }
            auto& terminal=terminalSeats.emplace_back(first.cells);
            terminal.push_back(next);
        }
        // Closely spaced ports need room to leave the shared approach, even
        // after two pieces have fit. Preserve alternatives until that exit.
        if (footprints.empty()) footprints=std::move(terminalSeats);
        if (footprints.empty()) continue;
        seats.emplace_back(port,id_,std::move(footprints),sharedApproach ? sharedReach : 0);
        seats.back().extensions=std::move(extended);
    }
}

TerrainCurve::Selection TerrainCurve::SelectTiles(const CurvePavingWork& work,CliffPort start,CliffPort goal,
    std::span<const GuideStation> guide,RunState incoming,
    RunState closing,const ContourHistory& history,std::span<const Point> opening,
    bool wholeRing,bool keepsSeamOpen,int apron,const EditableArc& edit,const CurveWave& wave,std::uint32_t seed,GuideFit fit) const
{
    const int preferredLength=PreferredStraightLength(guide,fit);
    const auto trace=[&](std::string_view event,CliffPort port,Point origin,std::size_t shape,std::string_view reason,
        std::optional<Point> blocked={},std::size_t first=0,std::size_t past=0) {
        if (!work.trace) return;
        auto& out=*work.trace;
        out<<work.stage<<'\t'<<id_<<'\t'<<work.section<<'\t'<<event<<'\t'<<port.cell.x<<'\t'<<port.cell.y<<'\t'<<port.facing
            <<'\t'<<origin.x<<'\t'<<origin.y<<'\t'<<shape<<'\t'<<reason<<'\t';
        if (blocked) out<<blocked->x<<'\t'<<blocked->y;
        else out<<'\t';
        out<<'\t'<<first<<'\t'<<past<<'\n';
    };
    trace("entry",start,goal.cell,0,"SelectTiles");
    trace("exit",goal,start.cell,0,"SelectTiles");
    const auto& ground=work.domain;
    const auto& catalog=work.catalog;
    const auto& owners=work.owners;
    const auto access=work.Access(id_,start,Across(goal));
    const auto& clearLandings=work.fixed.clearLandings;
    const auto* anchor=edit.anchor;
    const bool openEntry=edit.open.entry;
    const bool openExit=edit.open.exit;
    const bool border=!anchor && (!ground.Contains(Across(start).cell) || !ground.Contains(goal.cell));
    const int limit=anchor ? 4 : static_cast<int>(guide.size())+7;
    int budget=anchor ? 640 : 5000;
    unsigned rejectedSurfaces=0;
    std::size_t covered=0;
    const auto edges=guide;
    struct Return { int steps, borderShift; bool odd=false; };
    const auto portHash=[](CliffPort port) {
        return CoordinateHash(port.cell.x,port.cell.y,static_cast<std::uint32_t>(port.facing+4*port.side));
    };
    std::unordered_map<CliffPort,std::vector<Return>,decltype(portHash)> returns;
    Selection selection;
    auto& path=selection.path;
    auto& tail=selection.tail;
    std::vector<std::array<std::optional<NativeRun>,2>> nativeRuns(catalog.shapes_.size());
    const auto runFor=[&](std::size_t shape,int entry) -> const NativeRun& {
        auto& run=nativeRuns[shape][entry];
        if (!run) run.emplace(catalog.Shape(shape),entry);
        return *run;
    };
    const auto limitsWindow=[&](CliffPort port) {
        return std::ranges::find(edit.limits,port)!=edit.limits.end();
    };
    const auto boundaryPorts=[&](CliffPort port,bool flexible,bool entering) {
        std::vector<CliffPort> ports{port};
        const auto socket=entering ? port : Across(port);
        if (!flexible) return ports;
        // A free terminal follows its continuous contact with the map
        // edge inside the existing editable arc. Fixed joints and the
        // opposite return of a curve do not own this contact.
        const auto contact=[&](Point source) {
            bool touches=false;
            VisitClearanceVicinity(ground,source,[&](Point at) {
                for (int facing=0; facing<edit.open.directions; ++facing) {
                    auto in=socket.side==CliffPort::Center ? CliffPort{at,facing,socket.side}
                        : PortAtEdge({at,(facing+(entering ? 1 : 3))%4},entering);
                    if (ground.Contains(Across(in).cell)) continue;
                    while (VisibleCrossSection(ground,Across(in),edit.open.width)) in.cell=Across(in).cell;
                    touches=true;
                    const auto shifted=entering ? in : Across(in);
                    if (std::ranges::find(ports,shifted)==ports.end()) ports.push_back(shifted);
                }
            },apron);
            return touches;
        };
        contact(socket.cell);
        for (std::size_t i=0; i<edges.size(); ++i) {
            const auto& station=edges[entering ? i : edges.size()-1-i];
            const bool a=contact(station.at);
            const bool b=station.normal && contact(station.Peer());
            if (!a && !b) break;
        }
        std::ranges::stable_sort(ports,{},[&](CliffPort p) {
            return std::abs(p.cell.x-port.cell.x)+std::abs(p.cell.y-port.cell.y);
        });
        return ports;
    };
    const auto entries=boundaryPorts(start,openEntry,true);
    const auto exits=boundaryPorts(goal,openExit,false);
    const auto atExit=[&](CliffPort port) { return std::ranges::find(exits,port)!=exits.end(); };
    // A window limit authorizes the cell on the editable side only.
    // Neither its far side nor the approach to a nearby port can enlarge it.
    std::vector<Point> sources{start.cell,limitsWindow(Across(goal)) ? Across(goal).cell : goal.cell};
    sources.reserve(2+2*edges.size());
    VisitGuideContacts(edges,wholeRing,[&](Point at) { sources.push_back(at); });
    for (const auto& piece : edit.oldPieces)
        for (const auto& frame : catalog.Shape(piece.shape).frames) sources.push_back(piece.origin+frame.offset);
    if (anchor) {
        const auto& shape=catalog.Shape(anchor->shape);
        for (const auto& frame : shape.frames) sources.push_back(anchor->origin+frame.offset);
        for (const auto offset : shape.beach.minimum) sources.push_back(anchor->origin+offset);
    }
    const auto [left,right]=std::ranges::minmax(sources,{},&Point::x);
    const auto [top,bottom]=std::ranges::minmax(sources,{},&Point::y);
    const auto distanceFromPort=[](Point at,CliffPort port) {
        return std::abs(at.x-port.cell.x)+std::abs(at.y-port.cell.y);
    };
    std::vector<CliffPort> sharedPorts;
    if (!anchor && apron>1) for (const auto& seat : work.fixedPortSeats) {
        if (seat.contour!=id_ || (seat.port!=start && seat.port!=Across(goal))) continue;
        if (seat.sharedReach && !limitsWindow(seat.port)) sharedPorts.push_back(seat.port);
    }
    // A fixed mate uses part of the normal edit strip before it can turn.
    // The rest of its local approach still needs room for the native foot
    // on both sides, including when a locked region cell must be bypassed.
    constexpr int approachRelief=2;
    const int extent=apron+(sharedPorts.empty() ? 0 : approachRelief);
    const Point low{left.x-extent,top.y-extent};
    const int width=right.x-left.x+2*extent+1, height=bottom.y-top.y+2*extent+1;
    const auto slot=[&](Point at) { return (at.y-low.y)*width+at.x-low.x; };
    std::vector<int> band(static_cast<std::size_t>(width)*height,-1);
    std::vector<FaceUse> occupied(band.size());
    for (const auto source : sources) {
        const int reach=std::ranges::any_of(sharedPorts,[&](CliffPort port) {
            return distanceFromPort(source,port)<=2*CliffPortApproach+approachRelief;
        }) ? extent : apron;
        for (int dy=-reach; dy<=reach; ++dy) for (int dx=-reach; dx<=reach; ++dx) {
            const int distance=std::abs(dx)+std::abs(dy);
            if (distance>reach) continue;
            auto& cell=band[slot(source+Point{dx,dy})];
            if (cell<0 || distance<cell) cell=distance;
        }
    }
    // On a ring the same socket has two classes of return. A shortcut
    // on the near side cannot dominate a return around the interior.
    // Use a witness only when the guide winds around it and the editable
    // band cannot cross it. No surface or predicted side is consulted.
    std::optional<Point> witness;
    if (wholeRing && start==goal && !guide.empty()) {
        const auto center=guide.front().at+guide[guide.size()/2].at;
        int winding=0;
        auto previous=guide.back().at;
        for (const auto& station : guide) {
            winding+=WindingStep(previous+previous,station.at+station.at,center);
            previous=station.at;
        }
        if (std::abs(winding)==1 && band[slot({center.x/2,center.y/2})]<0) witness=center;
    }
    bool targetParity=witness.has_value();
    if (!witness && !edit.original.empty() && !openEntry && !openExit) {
        // The two ways around a reserved contact are distinct even if
        // they reach the same socket with the same incoming direction.
        const auto from=InterfacePoint(start),to=InterfacePoint(goal);
        for (int y=0; y<height && !witness; ++y) for (int x=0; x<width; ++x) {
            const Point at=low+Point{x,y};
            if (!ground.Contains(at) || !work.fixed.HoldsSurface(ground.Index(at))) continue;
            const Point center=at+at;
            int winding=0;
            auto previous=from;
            const auto visit=[&](Point vertex) {
                winding+=WindingStep(previous,vertex,center);
                previous=vertex;
            };
            for (const auto& edge : edit.original) visit(edge.Start()+edge.Start()-Point{1,1});
            const auto end=edit.original.back().End();
            visit(end+end-Point{1,1});
            visit(to);
            if ((winding+WindingStep(to,from,center))%2==0) continue;
            witness=center;
            targetParity=winding%2!=0;
            break;
        }
    }
    const auto crosses=[&](const CliffShape& shape,int entry,Point origin) {
        if (!witness) return false;
        int winding=0;
        auto previous=InterfacePoint(At(shape.ports[entry],origin));
        FollowNativeTrace(shape,entry,origin,[&](Point at) {
            winding+=WindingStep(previous,at,*witness);
            previous=at;
        });
        return winding%2!=0;
    };
    struct PendingPort {
        Point at;
        std::vector<std::vector<int>> footprints;
    };
    enum class SeatSpace : unsigned char { Free, Alternative, Required };
    std::vector<PendingPort> pendingPorts;
    std::vector<SeatSpace> seatSpace(band.size());
    const auto protectOptions=[&](Point socket,const std::vector<std::vector<Point>>& footprints,bool fixed) {
        // Only track options that the current path could consume.
        std::vector<std::vector<int>> options;
        bool unaffected=false;
        for (const auto& footprint : footprints) {
            if (std::ranges::any_of(footprint,[&](Point at) { return owners[ground.Index(at)]!=NoBoundaryPiece; })) continue;
            std::vector<int> cells;
            for (const auto at : footprint)
                if (at.x>=low.x && at.x<low.x+width && at.y>=low.y && at.y<low.y+height && band[slot(at)]>=0)
                    cells.push_back(slot(at));
            if (cells.empty()) { unaffected=true; continue; }
            for (const auto cell : cells)
                if (fixed && seatSpace[cell]==SeatSpace::Free) seatSpace[cell]=SeatSpace::Alternative;
            options.push_back(std::move(cells));
        }
        if (unaffected || options.empty()) return;
        // Both searches can discard a footprint that alone seals the port.
        // The forward path also checks combinations of occupied cells.
        for (const auto cell : options.front())
            if (std::ranges::all_of(options,[&](const auto& option) {
                return std::ranges::find(option,cell)!=option.end();
            })) seatSpace[cell]=SeatSpace::Required;
        pendingPorts.push_back({socket,std::move(options)});
    };
    const auto protectSeat=[&](const FixedPortSeats& seat) {
        if (seat.high.x<low.x || seat.low.x>=low.x+width || seat.high.y<low.y || seat.low.y>=low.y+height) return;
        if (seat.contour==id_ && (seat.port==start || seat.port==Across(goal))) return;
        if (work.Joined({work.family,seat.contour},seat.port,edit.remainingFrames)) return;
        protectOptions(seat.port.cell,seat.footprints,true);
    };
    if (course_) work.VisitOpenContacts(id_,low,low+Point{width,height},[&](Point at,const auto& options) {
        protectOptions(at,options,false);
    });
    for (const auto& seat : work.fixedPortSeats) if (!work.pending.Holds(seat)) protectSeat(seat);
    for (const auto* arc : work.pending.arcs) {
        for (const auto& seat : arc->seats) protectSeat(seat);
        for (const auto& edge : arc->window.guide) for (const auto at : {edge.high,edge.Low()}) {
            if (at.x<low.x || at.y<low.y || at.x>=low.x+width || at.y>=low.y+height) continue;
            auto& seat=seatSpace[slot(at)];
            if (seat==SeatSpace::Free) seat=SeatSpace::Alternative;
        }
    }
    const bool returning=work.pending.Any();
    if (returning) for (int i=0; i<width*height; ++i) {
        if (band[i]<0 || seatSpace[i]==SeatSpace::Required) continue;
        const Point at{low.x+i%width,low.y+i/width};
        if (work.pending.Required(at)) seatSpace[i]=SeatSpace::Required;
    }
    std::optional<Point> blockedPort;
    const auto leavesFixedPortsOpen=[&](std::span<const int> added) {
        for (const auto& pending : pendingPorts) {
            if (std::ranges::any_of(pending.footprints,[&](const auto& footprint) {
                return std::ranges::none_of(footprint,[&](int index) {
                    return occupied[index]!=0 || std::ranges::find(added,index)!=added.end();
                });
            })) continue;
            if (!blockedPort) blockedPort=pending.at;
            return false;
        }
        return true;
    };
    std::set<Point> mandatoryExitFootprint;
    if (!anchor && !edit.fixedExit && !openExit && !wholeRing && opening.empty()) {
        bool firstChoice=true;
        for (const auto& entry : catalog.Entering(goal,family_)) {
            const auto& shape=catalog.Shape(entry.shape);
            const auto origin=goal.cell-shape.ports[entry.entry].cell;
            std::set<Point> footprint;
            for (const auto& frame : shape.frames) footprint.insert(origin+frame.offset);
            if (firstChoice) mandatoryExitFootprint=std::move(footprint);
            else std::erase_if(mandatoryExitFootprint,[&](Point at) { return !footprint.contains(at); });
            firstChoice=false;
        }
    }
    std::optional<Point> firstExclusion;
    const auto measurePlacement=[&](const CliffShape& shape,Point origin,std::string_view* reason=nullptr,
        std::optional<Point>* conflict=nullptr) -> int {
        const auto reject=[&](std::string_view why) { if (reason) *reason=why; return -1; };
        if (!shape.VisiblePorts(ground,origin)) return reject("native socket outside the map");
        int cost=0, visible=0;
        NativeCollisions blockers;
        for (const auto& frame : shape.frames) {
            const Point at=origin+frame.offset;
            if (conflict) *conflict=at;
            if (at.x<low.x || at.y<low.y || at.x>=low.x+width || at.y>=low.y+height) return reject("outside the edit window");
            const auto cell=slot(at);
            const int distance=band[cell];
            if (distance<0) return reject("outside the editable arc");
            if (!ground.Contains(at)) {
                if (border || shape.portWidth) continue;
                return reject("incomplete native footprint at map edge");
            }
            const auto index=ground.Index(at);
            if (std::ranges::find(edit.excluded,at)!=edit.excluded.end()) {
                if (!firstExclusion) firstExclusion=at;
                return reject("excluded cell");
            }
            if (seatSpace[cell]==SeatSpace::Required) {
                if (!blockedPort) blockedPort=at;
                return reject("required native mate footprint");
            }
            if (edit.remainingFrames && edit.remainingFrames(at).frame) return reject("retained window footprint");
            if (!FitsNativeFootprint(work,frame,at,shape.beach.minimum.empty(),access,edit.remainingFrames,&blockers)) return reject("fixed terrain footprint or clearance");
            if (!owners.empty() && owners[index]!=NoBoundaryPiece) blockers.push_back({owners[index],at,work.pieces[owners[index]].contour});
            // The next arc must be able to start at its exact port, with
            // the visible foot of a front wall still available.
            if (mandatoryExitFootprint.contains(at)) return reject("next joint footprint");
            if (keepsSeamOpen && at==Across(start).cell) return reject("closing joint footprint");
            ++visible;
            // Preserve choices beside nearby fixed ports when two paths
            // leave the same number of mandatory connections open.
            cost+=distance+(seatSpace[cell]==SeatSpace::Alternative ? 12 : 0);
        }
        if (!blockers.empty()) {
            IncludeContacts(selection.blockers,blockers);
            if (conflict) *conflict=blockers.front().cell;
            return reject("settled native frame");
        }
        if (conflict) conflict->reset();
        return visible ? cost : reject("no visible native frame");
    };
    // Reverse reachability and forward selection revisit the same footprint
    // under different incoming headings. Its fixed cost only changes next window.
    std::unordered_map<std::uint64_t,int> placementCosts;
    const auto placementCost=[&](std::size_t shape,Point origin) {
        const auto key=(static_cast<std::uint64_t>(shape)<<32)
            | (static_cast<std::uint32_t>(static_cast<std::uint16_t>(origin.x))<<16)
            | static_cast<std::uint16_t>(origin.y);
        const auto [it,inserted]=placementCosts.try_emplace(key,0);
        if (inserted) {
            std::string_view reason;
            std::optional<Point> conflict;
            it->second=measurePlacement(catalog.Shape(shape),origin,&reason,work.trace ? &conflict : nullptr);
            if (work.trace) trace(it->second<0 ? "reject" : "candidate",At(catalog.Shape(shape).ports[0],origin),
                origin,shape,reason,conflict);
        }
        return it->second;
    };
    if (anchor) {
        const auto& shape=catalog.Shape(anchor->shape);
        if (placementCost(anchor->shape,anchor->origin)<0) {
            selection.failure="fixed candidate footprint is blocked";
            return selection;
        }
        for (const auto offset : shape.beach.minimum) {
            const auto at=anchor->origin+offset;
            if (!ground.Contains(at) || work.fixed.keyFrames[ground.Index(at)] || clearLandings[ground.Index(at)]) {
                selection.failure="fixed candidate apron is blocked";
                return selection;
            }
        }
        for (const auto& frame : shape.frames) occupied[slot(anchor->origin+frame.offset)]=FrameUse(profile_,frame,shape.beach.minimum.empty());
    }
    std::vector<std::vector<int>> arrivalFootprints;
    for (const auto exit : exits) for (const auto& turn : catalog.Leaving(Across(exit),family_)) {
        const auto& shape=catalog.Shape(turn.shape);
        if (edit.straightExit && !StraightNativeMate(shape)) continue;
        const auto origin=Across(exit).cell-shape.ports[turn.entry^1].cell;
        if (placementCost(turn.shape,origin)<0) continue;
        auto& footprint=arrivalFootprints.emplace_back();
        for (const auto& frame : shape.frames) footprint.push_back(slot(origin+frame.offset));
    }
    const auto stepsLeft=[&](CliffPort port,bool odd) -> int {
        const auto found=returns.find(port);
        if (found==returns.end()) return -1;
        for (const auto& next : found->second)
            if (next.odd==odd) return next.steps;
        return -1;
    };
    const auto exitCost=[&](CliffPort port,int remaining) {
        int cost=8*remaining;
        for (const auto& next : returns.at(port)) {
            if (next.steps>=remaining) continue;
            cost=std::min(cost,2*next.steps+12*next.borderShift);
        }
        return cost;
    };
    NativeContinuations suffix;
    auto* graph=edit.continuations;
    // A return around an obstacle can re-enter its own prefix in the
    // reverse graph. Check the remaining contacts against that prefix.
    if (!graph && !anchor) graph=&suffix;
    const auto buildDistances=[&]() {
        std::deque<std::pair<CliffPort,Return>> frontier;
        for (const auto exit : exits) {
            const auto delta=exit.cell-goal.cell;
            const Return end{0,std::abs(delta.x)+std::abs(delta.y)};
            frontier.emplace_back(exit,end);
            returns[exit].push_back(end);
        }
        while (!frontier.empty()) {
            const auto [cursor,continuation]=frontier.front();
            frontier.pop_front();
            if (continuation.steps>=limit) continue;
            const auto exit=Across(cursor);
            for (const auto& turn : catalog.Leaving(exit,family_)) {
                const auto& shape=catalog.Shape(turn.shape);
                if (edit.straightExit && !continuation.steps && !StraightNativeMate(shape)) continue;
                const Point origin=exit.cell-shape.ports[turn.entry^1].cell;
                const auto entry=At(shape.ports[turn.entry],origin);
                if (edit.straightEntry && entry==start && !StraightNativeMate(shape)) continue;
                if (placementCost(turn.shape,origin)<0) continue;
                const auto& piece=runFor(turn.shape,turn.entry);
                const bool odd=continuation.odd!=crosses(shape,turn.entry,origin);
                if (graph) graph->Admit(entry,cursor,shape,origin,piece,odd!=continuation.odd,profile_);
                auto& known=returns[entry];
                // Breadth first. A longer run changes appearance, never reachability.
                if (std::any_of(known.begin(),known.end(),[&](const Return& path) {
                    return path.odd==odd && path.borderShift<=continuation.borderShift;
                })) continue;
                known.push_back({continuation.steps+1,continuation.borderShift,odd});
                frontier.emplace_back(entry,known.back());
            }
        }
    };
    const auto isCovered=[&](const GuideStation& edge) {
        if (!edge.normal) return occupied[slot(edge.at)]!=0;
        const auto coveredByThis=[&](Point at,int facing,int opposite) {
            if (occupied[slot(at)]) return true;
            if (!ground.Contains(at)) return false;
            const auto index=ground.Index(at);
            return FixedFrameSupportsEdge(work.fixed,ground,at,facing,Fill()[opposite].level)
                || (owners[index]!=NoBoundaryPiece && work.pieces[owners[index]].contour==id_);
        };
        return profile_->CoversEdge(coveredByThis(edge.at,*edge.normal,BoundaryProfile::LeftLayer),
            coveredByThis(edge.Peer(),*edge.normal^2,BoundaryProfile::RightLayer));
    };
    const auto firstUncovered=[&](std::size_t from) {
        while (from<edges.size() && isCovered(edges[from])) ++from;
        return from;
    };
    const auto courseHead=[&]() {
        CourseStart head;
        CliffPort entry=selection.entry;
        for (const auto& step : path) {
            const auto& shape=catalog.Shape(step.shape);
            const int side=At(shape.ports[0],step.origin)==entry ? 0 : 1;
            head.Append(runFor(step.shape,side).start);
            if (!head.singleHeading && !head.allOffsets) break;
            entry=step.next;
        }
        return head;
    };
    const auto closingRepeat=[&](ContourHistory& style) {
        int repeat=0;
        if (wholeRing) {
            auto previous=selection.entry;
            for (const auto& step : std::span(path).first(std::min<std::size_t>(12,path.size()))) {
                repeat+=style.Append(InterfacePoint(step.next)-InterfacePoint(previous));
                previous=step.next;
            }
        } else for (const auto delta : opening) repeat+=style.Append(delta);
        return repeat;
    };
    std::map<Point,double> turningCosts;
    const auto turnCost=[&](Point at) {
        if (wave.samples.empty() || !wave.strength) return std::lerp(8.,-8.,wave.At(at)/100.);
        const auto [position,added]=turningCosts.try_emplace(at);
        if (added) position->second=std::lerp(8.,-8.,wave.At(at)/100.);
        return position->second;
    };
    const auto precedingArt=[&]() -> std::optional<std::size_t> {
        auto expected=start;
        for (const auto& piece : work.pieces | std::views::reverse) {
            const auto& shape=catalog.Shape(piece.shape);
            if (piece.contour!=id_ || Across(At(shape.ports[piece.entry^1],piece.origin))!=expected) break;
            if (!shape.corner.cap) return piece.shape;
            expected=At(shape.ports[piece.entry],piece.origin);
        }
        return {};
    }();
    struct NativeStep {
        Point origin;
        std::size_t shape;
        CliffPort next;
        const NativeRun* run;
        Point displacement;
        int cost;
        std::vector<int> cells;
        int deviation=0;
        bool crossesRay=false;
    };
    std::unordered_map<CliffPort,std::vector<NativeStep>,decltype(portHash)> outgoing;
    const auto stepsAt=[&](CliffPort entry) -> const std::vector<NativeStep>& {
        auto [position,added]=outgoing.try_emplace(entry);
        auto& choices=position->second;
        if (added) for (const auto& turn : catalog.Entering(entry,family_)) {
            const auto& shape=catalog.Shape(turn.shape);
            const auto origin=entry.cell-shape.ports[turn.entry].cell;
            const int cost=placementCost(turn.shape,origin);
            if (cost<0) continue;
            const auto next=Across(At(shape.ports[turn.entry^1],origin));
            if (!returns.contains(next)) continue;
            const auto displacement=InterfacePoint(next)-InterfacePoint(entry);
            auto& step=choices.emplace_back(NativeStep{origin,turn.shape,next,&runFor(turn.shape,turn.entry),displacement,cost,{}});
            step.crossesRay=crosses(shape,turn.entry,origin);
            step.cells.reserve(shape.frames.size());
            for (const auto& frame : shape.frames) step.cells.push_back(slot(origin+frame.offset));
            // Footprint coverage does not imply that the native trace
            // follows the guide. Use the same distance field at the actual
            // sockets and internal vertices. Off-guide choices stay legal.
            if (fit==GuideFit::Follow) {
                step.deviation=std::max(band[slot(entry.cell)],band[slot(Across(next).cell)]);
                for (const auto p : shape.boundaryTrace) if (p.x%2==0 && p.y%2==0)
                    step.deviation=std::max(step.deviation,band[slot(origin+Point{p.x/2,p.y/2})]);
            }
        }
        return choices;
    };
    // Reverse distances omit the current prefix. Check the actual
    // footprints and incoming run at both the current and next socket.
    struct Advance { RunState run; bool odd; int toGoal; };
    const auto continuation=[&](CliffPort entry,const NativeStep& step,RunState run,int remaining)
        -> std::optional<Advance> {
        const auto& shape=catalog.Shape(step.shape);
        if (((edit.straightEntry && entry==selection.entry) || (edit.straightExit && atExit(step.next)))
            && !StraightNativeMate(shape)) return {};
        // A pair with one shared image and no possible merge can never
        // pass AssignNativeArt. Do not explore its entire suffix first.
        if (!allowsRepeatedArt_ && shape.tileVariants.size()==1 && !path.empty()
            && path.back().shape==step.shape && shape.corner.width!=1 && !CanMergeAdjacent(shape)) {
            trace("reject",entry,step.origin,step.shape,"no distinct adjoining variant");
            return {};
        }
        RunState after=run;
        if (!step.run->Append(after)) return {};
        const bool odd=(path.empty() ? targetParity : path.back().oddReturn)!=step.crossesRay;
        if (atExit(step.next) && odd) return {};
        const int toGoal=stepsLeft(step.next,odd);
        if (toGoal<0 || toGoal>=remaining) return {};
        if (!atExit(step.next) && (step.next==selection.entry
            || std::ranges::find(path,step.next,&Step::next)!=path.end())) return {};
        if (std::ranges::any_of(step.cells,[&](int cell) { return occupied[cell]!=0; })) return {};
        // A route can approach the requested port and still trap its
        // final piece against an earlier frame on the same path.
        if (!atExit(step.next) && std::ranges::none_of(arrivalFootprints,[&](const auto& footprint) {
            return std::ranges::none_of(footprint,[&](int at) {
                return occupied[at]!=0 || std::ranges::find(step.cells,at)!=step.cells.end();
            });
        })) return {};
        if (!leavesFixedPortsOpen(step.cells)) {
            trace("reject",entry,step.origin,step.shape,"fixed port blocked");
            return {};
        }
        return Advance{after,odd,toGoal};
    };
    // Prefer a complete chain leaving the peer connected over a
    // locally attractive move that would cut its last continuation.
    // The first such chain stays available if the peer must widen.
    // Both choices share the same traversal and the original budget.
    std::vector<Step> deferred;
    CliffPort deferredEntry{};
    std::optional<std::size_t> reconsider;
    const auto accept=[&](CliffPort entry,RunState run) {
        std::vector<BoundaryPlacement> pieces;
        if (anchor) pieces.push_back(*anchor);
        auto port=selection.entry;
        for (const auto& step : path) {
            const auto& shape=catalog.Shape(step.shape);
            const int end=At(shape.ports[0],step.origin)==port ? 0 : 1;
            pieces.push_back({step.origin,step.shape,id_,datum_,0,end});
            port=step.next;
        }
        if (anchor) {
            try {
                SelectBoundaryArt(catalog,pieces,0,seed);
            } catch (const ContourSolveFailure&) {
                return false;
            }
        }
        if (edit.rejectedAt) edit.rejectedAt->reset();
        if (!edit.commit(NativeBoundaryChain(pieces))) {
            // Resume at the decision closest to the rejected part of the
            // trace instead of varying the far end of an invalid prefix.
            if (edit.rejectedAt && *edit.rejectedAt && !path.empty()) {
                const auto distance=[&](const Step& step) {
                    int closest=std::numeric_limits<int>::max();
                    for (const auto& frame : catalog.Shape(step.shape).frames) {
                        const auto delta=step.origin+frame.offset-**edit.rejectedAt;
                        closest=std::min(closest,std::abs(delta.x)+std::abs(delta.y));
                    }
                    return closest;
                };
                reconsider=std::ranges::min_element(path,{},distance)-path.begin();
            }
            trace("reject",entry,entry.cell,0,"native chain rejected");
            ++rejectedSurfaces;
            return false;
        }
        if (work.trace) {
            port=selection.entry;
            for (const auto& step : path) {
                trace("accept",port,step.origin,step.shape,"committed chain");
                port=step.next;
            }
        }
        tail=run;
        return true;
    };
    std::vector<std::vector<Step>> stepChoices(limit+2);
    const auto search=[&](const auto& self,CliffPort entry,int remaining,RunState run,const ContourHistory& styleHistory,std::size_t leading) -> bool {
        leading=firstUncovered(leading);
        covered=std::max(covered,leading);
        if (atExit(entry) && (!wholeRing || !path.empty())) {
            const auto after=wholeRing ? courseHead().run : closing;
            if (!run.Fits(after.offsets)) return false;
            if (!path.empty() && path.back().impact!=ReturnImpact::Clear) {
                if (deferred.empty() || path.back().impact<deferred.back().impact) {
                    deferred=path;
                    deferredEntry=selection.entry;
                }
                return false;
            }
            return accept(entry,run);
        }
        if (--budget<0 || remaining<=0) return false;
        if (leading<edges.size()) {
            const auto distance=[&](Point at) { return std::abs(at.x-entry.cell.x)+std::abs(at.y-entry.cell.y); };
            const auto near=[&](const GuideStation& edge) {
                return distance(edge.at)<=apron+2 || (edge.normal && distance(edge.Peer())<=apron+2);
            };
            const auto stations=edges.subspan(leading,std::min<std::size_t>(edges.size()-leading,2*apron+3));
            const auto next=std::ranges::find_if(stations,near);
            if (next!=stations.end()) leading+=next-stations.begin();
        }
        auto& choices=stepChoices[path.size()];
        choices.clear();
        const auto previous=std::ranges::find_if(path | std::views::reverse,[&](const Step& step) {
            return !catalog.Shape(step.shape).corner.cap;
        });
        const auto lastArt=previous==path.rend() ? precedingArt : std::optional{previous->shape};
        for (const auto& step : stepsAt(entry)) {
            const auto& shape=catalog.Shape(step.shape);
            const auto advance=continuation(entry,step,run,remaining);
            if (!advance) continue;
            const auto [after,odd,toGoal]=*advance;
            const auto part=step.run->start.run.heading;
            int newlyCovered=0;
            for (std::size_t index=leading; index<std::min(leading+6,edges.size()); ++index) {
                const auto& edge=edges[index];
                const int at=slot(edge.at), peer=edge.normal ? slot(edge.Peer()) : -1;
                if (std::ranges::any_of(step.cells,[&](int cell) { return cell==at || cell==peer; })) ++newlyCovered;
            }
            const bool turns=run.heading.length && part.length && run.heading.direction!=part.direction;
            const double turningCost=turns ? turnCost(entry.cell) : 0.;
            const bool repeatedArt=!shape.corner.cap && shape.tileVariants.size()==1 && lastArt==step.shape
                && (shape.corner.pair || allowsRepeatedArt_);
            const auto corner=shape.corner;
            const int balance=corner.pair ? (corner.width==2 ? -1 : 1)
                * std::clamp(4+2*work.cornerBalance[corner.pair],-16,42) : 0;
            auto style=styleHistory;
            int repeat=style.Append(step.displacement);
            if (atExit(step.next)) repeat+=closingRepeat(style);
            if (repeat) trace("history",entry,step.origin,step.shape,"repeated motif");
            const int returnCost=openExit ? exitCost(step.next,remaining) : 2*toGoal;
            // Include the shortest unavoidable continuation at a socket.
            // Rank excess length without ever excluding a longer join.
            const auto joined=[&](HeadingRun next) { return ContinueRun(after.heading,next).length; };
            int forward=after.heading.length;
            if (atExit(step.next)) forward=joined((wholeRing ? courseHead().run : closing).heading);
            else if (const auto& next=stepsAt(step.next); !next.empty()) {
                forward=std::numeric_limits<int>::max();
                for (const auto& out : next)
                    forward=std::min(forward,joined(out.run->start.run.heading));
            }
            const int length=std::max(ContinueRun(run.heading,part).length,forward);
            const int excess=std::max(0,length-(2*preferredLength+1));
            choices.push_back({step.origin,step.shape,step.next,after,step.cost+returnCost-9*newlyCovered+turningCost+12*repeatedArt+8*repeat+balance,
                choices.size(),step.deviation,odd,excess});
            // An ordinary, withdrawn arc may still widen its window.
            // Preserve its current return first. Fixed ports stay mandatory.
            if (returning) choices.back().impact=work.pending.Impact([&](Point at) {
                if (at.x<low.x || at.x>=low.x+width || at.y<low.y || at.y>=low.y+height) return UnusedFace;
                const auto cell=slot(at);
                const auto frame=std::ranges::find(step.cells,cell);
                return frame==step.cells.end() ? occupied[cell] :
                    FrameUse(profile_,shape.frames[frame-step.cells.begin()],shape.beach.minimum.empty());
            });
        }
        std::sort(choices.begin(),choices.end(),[](const Step& a,const Step& b) {
            return std::tie(a.impact,a.deviation,a.excess,a.cost,a.order)<std::tie(b.impact,b.deviation,b.excess,b.cost,b.order);
        });
        for (const auto& choice : choices) {
            // The peer's return was measured in its full socket approach.
            // A narrower pass cannot justify cutting that continuation.
            if (choice.impact!=ReturnImpact::Clear && apron<CliffPortApproach) continue;
            if (!deferred.empty() && choice.impact>=deferred.back().impact) continue;
            const auto& shape=catalog.Shape(choice.shape);
            const auto& frames=shape.frames;
            for (const auto& frame : frames)
                occupied[slot(choice.origin+frame.offset)]=FrameUse(profile_,frame,shape.beach.minimum.empty());
            const auto inUse=[&](Point at) { return occupied[slot(at)]!=UnusedFace; };
            path.push_back(choice);
            const bool open=atExit(choice.next) || std::ranges::any_of(stepsAt(choice.next),[&](const auto& step) {
                return continuation(choice.next,step,choice.run,remaining-1).has_value();
            });
            if (open && (!graph || atExit(choice.next)
                || graph->Continues(choice.next,choice.run,remaining-1,choice.oddReturn,inUse))) {
                auto style=styleHistory;
                style.Append(InterfacePoint(choice.next)-InterfacePoint(entry));
                if (self(self,choice.next,remaining-1,choice.run,style,leading)) return true;
                trace("withdraw",entry,choice.origin,choice.shape,"no legal continuation",{},path.size()-1,path.size());
            } else trace("reject",entry,choice.origin,choice.shape,"no available next socket");
            path.pop_back();
            for (const auto& frame : frames) occupied[slot(choice.origin+frame.offset)]=UnusedFace;
            if (reconsider) {
                if (path.size()>*reconsider) return false;
                reconsider.reset();
            }
        }
        return false;
    };
    buildDistances();
    if (graph) graph->Bind(entries,exits,incoming,closing,limit,targetParity);
    if (edit.continuations) return selection;
    bool reachable=false;
    for (const auto entry : entries) {
        if (stepsLeft(entry,targetParity)<0) continue;
        reachable=true;
        selection.entry=entry;
        if (search(search,entry,limit+static_cast<int>(anchor!=nullptr),incoming,history,0)) {
            selection.head=courseHead();
            return selection;
        }
        if (budget<0) break;
    }
    if (!deferred.empty()) {
        path=std::move(deferred);
        selection.entry=deferredEntry;
        if (accept(path.back().next,path.back().run)) {
            selection.head=courseHead();
            return selection;
        }
        path.clear();
    }
    if (!reachable) {
        const auto inletSeats=std::ranges::count_if(catalog.Entering(start,family_),[&](const CliffTurn& turn) {
            return placementCost(turn.shape,start.cell-catalog.Shape(turn.shape).ports[turn.entry].cell)>=0;
        });
        const auto exit=Across(goal);
        const auto outletSeats=std::ranges::count_if(catalog.Leaving(exit,family_),[&](const CliffTurn& turn) {
            return placementCost(turn.shape,exit.cell-catalog.Shape(turn.shape).ports[turn.entry^1].cell)>=0;
        });
        selection.failure="entry cannot reach the exit, "+std::to_string(inletSeats)+" inlet seats and "
            +std::to_string(outletSeats)+" outlet seats";
        const auto reasonsAt=[&](CliffPort port,bool entering) {
            std::map<std::string_view,int> reasons;
            const auto& turns=entering ? catalog.Entering(port,family_) : catalog.Leaving(port,family_);
            for (const auto& turn : turns) {
                const auto& shape=catalog.Shape(turn.shape);
                std::string_view why;
                if (measurePlacement(shape,port.cell-shape.ports[entering ? turn.entry : turn.entry^1].cell,&why)<0) ++reasons[why];
            }
            for (const auto& [why,count] : reasons)
                selection.failure+=", "+std::to_string(count)+" "+std::string(why);
        };
        if (!inletSeats) reasonsAt(start,true);
        if (!outletSeats) reasonsAt(exit,false);
    }
    else if (budget<0) selection.failure="local search exhausted after "+std::to_string(rejectedSurfaces)+" rejected native chains";
    else if (rejectedSurfaces) selection.failure="native chains do not form a legal surface in this window";
    else if (covered==edges.size()) selection.failure="reachable paths violate the native run limits";
    else selection.failure="cannot cover curve station at "+Coordinate(edges[covered].at);
    if (firstExclusion) selection.failure+=", excluded cell at "+Coordinate(*firstExclusion);
    if (blockedPort) selection.failure+=", candidate sealed the fixed approach at "+Coordinate(*blockedPort);
    if (reachable && covered<edges.size()) selection.uncovered=edges[covered].at;
    return selection;
}

namespace
{
std::string Coordinate(Point at)
{
    return "("+std::to_string(at.x)+","+std::to_string(at.y)+")";
}

std::uint32_t Variation(Point at,std::uint32_t seed)
{
    std::uint32_t value=seed ^ (static_cast<std::uint32_t>(at.x)*0x9e3779b9u)
        ^ (static_cast<std::uint32_t>(at.y)*0x85ebca6bu);
    value=(value^(value>>16))*0x7feb352du;
    return value^(value>>15);
}

int ConnectedEnd(const CliffRules& rules,const BoundaryPlacement& a,const BoundaryPlacement& b)
{
    if (a.contour!=b.contour || a.datum!=b.datum) return -1;
    const auto& first=rules.Shape(a.shape).ports;
    const auto& next=rules.Shape(b.shape).ports;
    for (int i=0; i<2; ++i) {
        const auto mate=Across(At(first[i],a.origin));
        if (mate==At(next[0],b.origin) || mate==At(next[1],b.origin)) return i;
    }
    return -1;
}

template<class Add>
void ForNativeTrace(const CliffRules& rules,const BoundaryPlacement& piece,Add add)
{
    FollowNativeTrace(rules.Shape(piece.shape),piece.entry,piece.origin,add);
}

// A chain may touch every guide edge yet fold around the opposite side
// of a tight loop. A closed chain must preserve the directed interior.
bool PreservesRing(const CliffRules& rules,const Contour& contour,std::span<const BoundaryPlacement> pieces)
{
    if (!contour.closed || pieces.empty() || ConnectedEnd(rules,pieces.back(),pieces.front())<0) return true;
    int actual=0;
    const auto& first=pieces.front();
    auto cursor=InterfacePoint(At(rules.Shape(first.shape).ports[first.entry],first.origin));
    for (const auto& piece : pieces) {
        if (cursor!=InterfacePoint(At(rules.Shape(piece.shape).ports[piece.entry],piece.origin))) return true;
        ForNativeTrace(rules,piece,[&](Point p) {
            actual+=DirectedAreaTerm(cursor,p);
            cursor=p;
        });
    }
    const auto source=TwiceDirectedArea(contour.Edges());
    return actual && source && (actual>0)==(source>0);
}

std::optional<std::size_t> AssignNativeArt(const CliffRules& rules,std::span<BoundaryPlacement> pieces,
    std::uint32_t seed,bool repeatsAllowed,int preceding=-1,int following=-1)
{
    if (pieces.empty()) return {};
    const bool closes=pieces.size()>1 && ConnectedEnd(rules,pieces.back(),pieces.front())>=0;
    std::vector<bool> joins(pieces.size());
    joins.front()=preceding>=0;
    for (std::size_t i=1; i<pieces.size(); ++i) joins[i]=ConnectedEnd(rules,pieces[i-1],pieces[i])>=0;

    // Only a singleton suffix palette limits the preceding piece.
    // Check the closing tile's effect before writing any tile choices.
    std::vector<int> forbidden(pieces.size(),-1);
    const auto prepare=[&](int opening) -> std::optional<std::size_t> {
        int forced=closes ? opening : following;
        const std::size_t first=closes ? 1 : 0;
        for (auto i=pieces.size(); i>first;) {
            --i;
            forbidden[i]=forced;
            const auto& variants=rules.Shape(pieces[i].shape).tileVariants;
            const auto permitted=[&](int tile) { return tile!=forced; };
            const auto choices=std::ranges::count_if(variants,permitted);
            if (!choices) return i;
            forced=joins[i] && choices==1 ? *std::ranges::find_if(variants,permitted) : -1;
        }
        const int firstTile=closes ? opening : preceding;
        return forced>=0 && forced==firstTile ? std::optional<std::size_t>{0} : std::nullopt;
    };
    int opening=-1;
    if (!repeatsAllowed && closes) {
        const auto& variants=rules.Shape(pieces.front().shape).tileVariants;
        const auto start=Variation(pieces.front().origin,seed)%variants.size();
        std::optional<std::size_t> failed;
        for (std::size_t n=0; n<variants.size(); ++n) {
            const int candidate=variants[(start+n)%variants.size()];
            failed=prepare(candidate);
            if (!failed) { opening=candidate; break; }
        }
        if (failed) return failed;
    } else if (!repeatsAllowed) {
        if (const auto failed=prepare(-1)) return failed;
    }

    int previous=preceding, earlier=-1;
    for (std::size_t i=0; i<pieces.size(); ++i) {
        auto& piece=pieces[i];
        if (!joins[i]) previous=earlier=-1;
        const auto& variants=rules.Shape(piece.shape).tileVariants;
        const auto start=Variation(piece.origin,seed)%variants.size();
        const int next=i+1==pieces.size() && repeatsAllowed
            ? (closes ? pieces.front().tile : following) : forbidden[i];
        piece.tile=!i && opening>=0 ? opening : 0;
        if (!piece.tile) for (std::size_t n=0; n<variants.size(); ++n) {
            const int tile=variants[(start+n)%variants.size()];
            if (tile==previous || tile==next) continue;
            piece.tile=tile;
            if (tile!=earlier) break;
        }
        if (!piece.tile && repeatsAllowed) piece.tile=variants[start];
        if (!piece.tile) return i;
        earlier=previous;
        previous=piece.tile;
    }
    return {};
}

struct NativeMacroReach {
    std::size_t contour;
    int datum;
    Point start, end, center;
    MapGenMacroTerrain::Reach measure;
    std::vector<MapGenMacroTerrain::Point> ports;
};

// A fixed footprint can split the editable curves without breaking the
// visible silhouette. Follow its native sockets and any already paved arcs.
// Index by owner and half-cell so stacked contours cannot join by accident.
struct NativeTraceContext {
    std::span<const BoundaryJunction> junctions;
    std::span<const BoundaryPlacement> settled;

    void Extend(const CliffRules& rules,std::size_t owner,std::vector<MapGenMacroTerrain::Point>& path) const
    {
        if (junctions.empty() || path.front()==path.back()) return;
        const auto sample=[](Point p) { return MapGenMacroTerrain::Point{.5*p.x,.5*p.y}; };
        const auto follow=[&](std::size_t id,auto& line) {
            for (std::size_t n=0; n<junctions.size(); ++n) {
                const CurveConnection* peer=nullptr;
                for (const auto& junction : junctions) {
                    if (!junction.shape->traceSockets) continue;
                    const auto pair=*junction.shape->traceSockets;
                    for (int i=0; i<2; ++i) {
                        const auto& from=junction.bindings[pair[i]];
                        if (id==from.contour && line.back()==sample(InterfacePoint(from.ports[from.Uses(1)])))
                            peer=&junction.bindings[pair[1-i]];
                    }
                }
                if (!peer) return;
                const bool forward=peer->Uses(1);
                const auto start=Across(peer->ports[forward]);
                line.push_back(sample(InterfacePoint(start)));
                if (line.front()==line.back()) return;
                id=peer->contour;
                const auto atPort=[&](const BoundaryPlacement& piece) {
                    if (piece.contour!=id) return false;
                    const auto& ports=rules.Shape(piece.shape).ports;
                    return At(ports[forward ? piece.entry : piece.entry^1],piece.origin)==start;
                };
                auto it=std::ranges::find_if(settled,atPort);
                if (it==settled.end()) return;
                for (;;) {
                    FollowNativeTrace(rules.Shape(it->shape),forward ? it->entry : it->entry^1,it->origin,
                        [&](Point p) { line.push_back(sample(p)); });
                    if (forward) {
                        if (it+1==settled.end() || ConnectedEnd(rules,*it,*(it+1))<0) break;
                        ++it;
                    } else {
                        if (it==settled.begin() || ConnectedEnd(rules,*(it-1),*it)<0) break;
                        --it;
                    }
                }
            }
        };
        const auto first=path.front();
        follow(owner,path);
        if (first==path.back()) return;
        std::ranges::reverse(path);
        follow(owner,path);
        std::ranges::reverse(path);
    }
};

std::vector<NativeMacroReach> FindNativeMacroReach(const CliffRules& rules,
    std::span<const BoundaryPlacement> placements,std::size_t verifiedPieces=0,bool stopAtFirst=false,bool append=false,
    NativeTraceContext context={})
{
    const auto sample=[](Point halfCell) {
        return MapGenMacroTerrain::Point{.5*halfCell.x,.5*halfCell.y};
    };
    const auto cell=[](MapGenMacroTerrain::Point point) {
        return Point{static_cast<int>(std::lround(point.first)),static_cast<int>(std::lround(point.second))};
    };
    std::vector<NativeMacroReach> foundReaches;
    for (std::size_t first=0; first<placements.size();) {
        auto end=first+1;
        while (end<placements.size() && ConnectedEnd(rules,placements[end-1],placements[end])>=0) ++end;
        const auto chain=placements.subspan(first,end-first);
        std::vector<MapGenMacroTerrain::Point> path;
        const auto& start=chain.front();
        path.push_back(sample(InterfacePoint(At(rules.Shape(start.shape).ports[start.entry],start.origin))));
        std::size_t verifiedThrough=0;
        for (const auto& piece : chain) {
            ForNativeTrace(rules,piece,[&](Point at) { path.push_back(sample(at)); });
            if (first+static_cast<std::size_t>(&piece-chain.data())+1==verifiedPieces)
                verifiedThrough=path.size()-1;
        }
        const auto originalSize=path.size();
        context.Extend(rules,start.contour,path);
        const bool closed=path.front()==path.back();
        if (closed || !append || path.size()!=originalSize) {
            verifiedThrough=0;
            MapGenMacroTerrain::OrderNativePath(path,closed);
        }
        for (const auto& reach : MapGenMacroTerrain::Scan(path,closed,verifiedThrough,stopAtFirst)) {
            const auto last=reach.last<path.size() ? reach.last : reach.last%(path.size()-1);
            const auto middle=(reach.first+(reach.last-reach.first)/2)%(path.size()-1);
            NativeMacroReach found{start.contour,start.datum,cell(path[reach.first]),cell(path[last]),cell(path[middle]),reach,{}};
            if (stopAtFirst) return {std::move(found)};
            for (auto i=reach.first; i<=reach.last; ++i)
                found.ports.push_back(path[i<path.size() ? i : i%(path.size()-1)]);
            foundReaches.push_back(std::move(found));
        }
        first=end;
    }
    return foundReaches;
}
}

std::optional<BoundaryPlacement> TerrainCurve::MergeNativePieces(const CliffRules& rules,
    const BoundaryPlacement& a,const BoundaryPlacement& b,const BoundaryPlacement* cap) const
{
    if (a.shape!=b.shape) return {};
    const auto& single=rules.Shape(a.shape);
    if (cap) {
        if (single.corner.width!=1 || !rules.Shape(cap->shape).corner.cap || ConnectedEnd(rules,*cap,b)<0) return {};
    } else if (!CanMergeAdjacent(single)) return {};

    const int joined=ConnectedEnd(rules,a,cap ? *cap : b);
    if (joined<0) return {};
    const auto entry=At(single.ports[joined^1],a.origin);
    const int exitEnd=cap ? (ConnectedEnd(rules,b,*cap)^1) : joined;
    const auto exit=At(single.ports[exitEnd],b.origin);
    for (const auto& turn : rules.Entering(entry,family_)) {
        const auto& shape=rules.Shape(turn.shape);
        if (cap && (shape.corner.pair!=single.corner.pair || shape.corner.width!=2)) continue;
        const Point origin=entry.cell-shape.ports[turn.entry].cell;
        if (At(shape.ports[turn.entry^1],origin)!=exit || shape.frames.size()!=2*single.frames.size()) continue;
        const auto fits=[&](Point singleOrigin) {
            return std::ranges::all_of(single.frames,[&](const CliffFrame& frame) {
                return std::ranges::any_of(shape.frames,[&](const CliffFrame& other) {
                    return origin+other.offset==singleOrigin+frame.offset && other.elevation==frame.elevation
                        && other.slope==frame.slope && other.terrain==frame.terrain;
                });
            });
        };
        if (fits(a.origin) && fits(b.origin)) return BoundaryPlacement{origin,turn.shape,a.contour,a.datum,0,turn.entry};
    }
    return {};
}

void TerrainCurve::SelectBoundaryArt(const CliffRules& rules,std::vector<BoundaryPlacement>& pieces,
    std::size_t first,std::uint32_t seed,const std::function<bool(const BoundaryPlacement&)>& releaseCap) const
{
    const auto admitsMerge=[&](std::size_t at,std::size_t count,const BoundaryPlacement& merged) {
        // The wide art can have a different trace even with identical ports
        // and frames. Validate its actual trace before releasing any cap.
        std::vector<BoundaryPlacement> candidate;
        const std::size_t size=pieces.size()-first;
        const auto offset=at-first;
        candidate.reserve(size-count+1);
        candidate.push_back(merged);
        for (std::size_t i=count; i<size; ++i) candidate.push_back(pieces[first+(offset+i)%size]);
        if (offset+count<=size)
            std::rotate(candidate.begin(),candidate.begin()+(size-offset-count+1)%candidate.size(),candidate.end());
        return NativeBoundaryMacroFits(rules,candidate);
    };
    for (std::size_t i=first; i<pieces.size(); ++i) {
        if (i+2<pieces.size() && releaseCap) {
            if (const auto merged=MergeNativePieces(rules,pieces[i],pieces[i+2],&pieces[i+1]);
                merged && admitsMerge(i,3,*merged) && releaseCap(pieces[i+1])) {
                pieces[i]=*merged;
                pieces.erase(pieces.begin()+i+1,pieces.begin()+i+3);
                continue;
            }
        }
        if (i+1<pieces.size()) {
            if (const auto merged=MergeNativePieces(rules,pieces[i],pieces[i+1]); merged && admitsMerge(i,2,*merged)) {
                pieces[i]=*merged;
                pieces.erase(pieces.begin()+i+1);
            }
        }
    }
    if (pieces.size()-first>=3 && releaseCap) {
        const auto merged=MergeNativePieces(rules,pieces[pieces.size()-2],pieces[first],&pieces.back());
        if (merged && admitsMerge(pieces.size()-2,3,*merged) && releaseCap(pieces.back())) {
            pieces[first]=*merged;
            pieces.resize(pieces.size()-2);
        } else if (const auto across=MergeNativePieces(rules,pieces.back(),pieces[first+1],&pieces[first]);
            across && admitsMerge(pieces.size()-1,3,*across) && releaseCap(pieces[first])) {
            pieces[first]=*across;
            pieces.erase(pieces.begin()+first+1);
            pieces.pop_back();
        }
    }
    if (pieces.size()-first>1) {
        if (const auto merged=MergeNativePieces(rules,pieces.back(),pieces[first]);
            merged && admitsMerge(pieces.size()-1,2,*merged)) {
            pieces[first]=*merged;
            pieces.pop_back();
        }
    }

    const auto course=std::span(pieces).subspan(first);
    if (const auto failed=AssignNativeArt(rules,course,seed,allowsRepeatedArt_)) {
        const auto& piece=course[*failed];
        throw ContourSolveFailure(piece.contour,"no distinct native tile for the connected chain at "
            +Coordinate(piece.origin),piece.origin);
    }
}

namespace
{
void CheckSolution(const HeightField& ground,const CliffRules& rules,const std::vector<Contour>& contours,
    const std::vector<BoundaryPlacement>& result,std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges,std::span<const int> wet,std::span<const BoundaryJunction> junctions,
    std::span<const FixedBoundaryPiece> through)
{
    struct PortOwner { std::size_t contour; int tile; };
    std::map<std::tuple<BoundaryFamily,int,CliffPort>,PortOwner> ports;
    std::map<Point,std::uint8_t> dryNeighborFaces;
    std::vector<std::size_t> owners(static_cast<std::size_t>(ground.Extent())*ground.Extent(),contours.size());
    const auto claim=[&](Point at,std::size_t contour) {
        if (!ground.Contains(at)) return;
        auto& owner=owners[ground.Index(at)];
        if (owner!=contours.size()) throw std::runtime_error("overlapping boundary frames at "+Coordinate(at));
        owner=contour;
    };
    const auto addPort=[&](CliffPort actual,int datum,std::size_t contour,int tile) {
        const auto family=ProfileFor(contours[contour]).family;
        if (!ports.emplace(std::tuple{family,datum,actual},PortOwner{contour,tile}).second)
            throw std::runtime_error("repeated boundary port at "+Coordinate(actual.cell));
    };
    const auto add = [&]<typename Shape>(const Shape& shape,Point origin,int datum,std::size_t contour,int tile) {
        for (const auto& frame : shape.frames) claim(origin+frame.offset,contour);
        for (const auto port : shape.ports) addPort(At(port,origin),datum,contour,tile);
    };
    for (const auto& piece : result) {
        const auto& shape=rules.Shape(piece.shape);
        add(shape,piece.origin,piece.datum,piece.contour,piece.tile);
        const auto& contour=contours[piece.contour];
        const auto& profile=ProfileFor(contour);
        for (const auto& frame : shape.frames) {
            const auto at=piece.origin+frame.offset;
            if (!ground.Contains(at)) continue;
            const int layer=profile.SurfaceLayer(contour,ReadBoundaryCell(ground,wet,at));
            if (layer<0 || (profile.needsBothFaces && layer!=profile.FrameSide(frame)))
                throw ContourSolveFailure(piece.contour,"native footprint disagrees with its projected region at "+Coordinate(at),at);
            if (frame.dryNeighborFaces) dryNeighborFaces.emplace(at,frame.dryNeighborFaces);
        }
    }
    for (const auto& ramp : ramps) add(*ramp.shape,ramp.origin,ramp.datum,ramp.contour,0);
    for (const auto& bridge : bridges) {
        for (const auto& frame : bridge.shape->frames) {
            const int depth=bridge.shape->Depth(frame.offset);
            const auto at=bridge.origin+frame.offset;
            const auto id=bridge.banks[depth>=2].contour;
            const int owner=(depth==1 || depth==2) ? static_cast<int>(contours[id].waterRegion) : 0;
            if (wet[ground.Index(at)]!=owner) throw ContourSolveFailure(id,"fixed footprint lost its curve side at "+Coordinate(at),at);
            claim(at,id);
        }
        for (const auto& bank : bridge.banks) for (const auto port : bank.ports)
            addPort(port,bridge.datum,bank.contour,bridge.shape->tile);
    }
    for (const auto& junction : junctions) {
        for (const auto& frame : junction.shape->frames)
            claim(junction.origin+frame.offset,contours.size()+1);
        for (const auto& binding : junction.bindings)
            addPort(binding.ports[binding.Uses(1)],binding.datum,binding.contour,0);
    }
    for (const auto& piece : through) {
        const auto& c=piece.arc.connection;
        for (const auto& frame : piece.frames) {
            const auto at=piece.origin+frame.offset;
            claim(at,c.contour);
            if (frame.elevation || !ground.Contains(at)) continue;
            const auto& rim=contours[c.contour];
            const auto below=ReadBoundaryCell(ground,wet,at);
            if (below.level!=c.datum || below.waterOwner!=static_cast<int>(rim.waterRegion)
                || !rules.MatchesLowFace(frame.tile,frame.subTile,below.waterOwner!=0))
                throw ContourSolveFailure(c.contour,"fixed frame lost its low side at "+Coordinate(at),at);
        }
        for (const auto port : c.ports) addPort(port,c.datum,c.contour,piece.frames.front().tile);
    }
    // All actual pieces are known here. A bare neighbour at an exposed
    // upper face must belong to that upper surface, even on open chains.
    for (const auto& piece : result) {
        const auto& contour=contours[piece.contour];
        const auto& profile=ProfileFor(contour);
        if (!profile.heightStep) continue;
        const auto& shape=rules.Shape(piece.shape);
        for (const auto& frame : shape.frames) {
            const auto at=piece.origin+frame.offset;
            if (!ground.Contains(at) || profile.FrameSide(frame)!=BoundaryProfile::RightLayer) continue;
            for (int direction=0; direction<4; ++direction) {
                const auto near=at+Direction[direction];
                if (!ground.Contains(near) || owners[ground.Index(near)]!=contours.size()) continue;
                if (profile.ContactSide(shape,frame,piece.origin,near,direction)!=BoundaryProfile::RightLayer) continue;
                const auto expected=profile.SurfaceForSide(contour,BoundaryProfile::RightLayer);
                if (ReadBoundaryCell(ground,wet,near).level!=expected.level)
                    throw ContourSolveFailure(piece.contour,"exposed upper face at "+Coordinate(at)
                        +" requires level "+std::to_string(expected.level)+" at "+Coordinate(near)
                        +", found "+std::to_string(ground.Level(near)),near);
            }
        }
    }
    for (const auto& [key,owner] : ports) {
        const auto& [family,datum,port]=key;
        const auto mate=Across(port);
        if (!ground.Contains(port.cell) || !ground.Contains(mate.cell)) continue;
        const auto found=ports.find({family,datum,mate});
        if (found==ports.end())
            throw std::runtime_error("open boundary port at "+Coordinate(port.cell));
        if (found->second.contour!=owner.contour)
            throw std::runtime_error("boundary port crossed into another contour at "+Coordinate(port.cell));
        if (!ProfileFor(contours[owner.contour]).allowsRepeatedArt && owner.tile && owner.tile==found->second.tile)
            throw ContourSolveFailure(owner.contour,"repeated cliff art at "+Coordinate(port.cell));
    }
    for (std::size_t id=0; id<contours.size(); ++id) {
        const auto& contour=contours[id];
        const auto& boundary=ProfileFor(contour);
        for (const auto& edge : contour.Edges()) {
            if (contour.waterRegion && (wet.empty() || wet[ground.Index(edge.high)]
                || wet[ground.Index(edge.Low())]!=static_cast<int>(contour.waterRegion)))
                throw ContourSolveFailure(id,"native boundary lost its region sides at "+Coordinate(edge.high),edge.high);
            const bool high=owners[ground.Index(edge.high)]==id, low=owners[ground.Index(edge.Low())]==id;
            if (boundary.CoversEdge(high,low)) continue;
            const auto face=dryNeighborFaces.find(edge.Low());
            if (low && owners[ground.Index(edge.high)]==contours.size() && face!=dryNeighborFaces.end()
                && (face->second&(1u<<(edge.outward^2)))) continue;
            throw ContourSolveFailure(id,"uncovered edge of contour "+std::to_string(id)+" at "+Coordinate(edge.high),edge.high);
        }
    }
}

std::vector<bool> RampLandings(const MapDomain& ground,const std::vector<PlannedRamp>& ramps)
{
    std::vector<bool> cells(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    for (const auto& ramp : ramps) {
        if (ramp.shape->passage) {
            for (const auto& [offset,level] : ramp.shape->treadClearance)
                cells[ground.Index(ramp.origin+offset)]=true;
            continue;
        }
        for (const auto at : {ramp.origin+ramp.shape->upperLanding,ramp.origin+ramp.shape->lowerLanding}) {
            if (!ground.Contains(at)) throw std::runtime_error("ramp landing outside the map at "+Coordinate(at));
            cells[ground.Index(at)]=true;
        }
    }
    return cells;
}
}

bool NativeBoundaryRunFits(const CliffRules& rules,const Contour& contour,std::span<const BoundaryPlacement> pieces)
{
    if (!PreservesRing(rules,contour,pieces)) return false;
    RunState run;
    const auto limit=pieces.size()+(contour.closed ? std::min<std::size_t>(pieces.size(),MaximumShoreOffsetRun) : 0);
    for (std::size_t i=0; i<limit; ++i) {
        const auto& piece=pieces[i%pieces.size()];
        if (i) {
            const auto& previous=pieces[(i-1)%pieces.size()];
            const auto entry=Across(At(rules.Shape(previous.shape).ports[previous.entry^1],previous.origin));
            const auto next=At(rules.Shape(piece.shape).ports[piece.entry],piece.origin);
            if (entry!=next) run={};
        }
        if (!AppendNativePiece(run,rules.Shape(piece.shape),piece)) return false;
    }
    return true;
}

bool NativeBoundaryMacroFits(const CliffRules& rules,std::span<const BoundaryPlacement> pieces)
{
    return FindNativeMacroReach(rules,pieces,0,true).empty();
}

TerrainDraft TerrainGeneration::StageKeyTerrain(const MapDomain& ground,const std::vector<PlannedRamp>& ramps,
    std::span<const WaterBridgePlacement> bridges,std::span<const BoundaryJunction> junctions,const PathGraph* paths,
    std::span<const FixedBoundaryPiece> through,std::size_t firstSection,std::span<const FixedTerrainPiece> standalone)
{
    if (std::ranges::count_if(ramps,[](const PlannedRamp& ramp) { return RampWidth(ramp)>VeryWideRampWidth; })
        >MaximumVeryWideRamps) throw std::runtime_error("more than two ramps wider than 15 cells");
    const auto size=static_cast<std::size_t>(ground.Extent())*ground.Extent();
    TerrainDraft draft{std::vector<MapCell>(size),std::vector<bool>(size),RampLandings(ground,ramps),
        std::vector<bool>(size),std::vector<bool>(size),std::vector<bool>(size)};
    for (const auto& bridge : bridges) for (const auto& bank : bridge.landings) for (const auto at : bank)
        draft.clearLandings[ground.Index(at)]=true;
    enum class Binding { Surface, Boundary };
    const auto reserve=[&](Point at,MapCell cell,Binding binding,bool walkable,bool acceptsApron) {
        if (!ground.Contains(at)) throw std::runtime_error("fixed frame outside the map at "+Coordinate(at));
        const auto index=ground.Index(at);
        if (draft.keyFrames[index] || draft.clearLandings[index])
            throw std::runtime_error("overlapping fixed terrain at "+Coordinate(at));
        draft.cells[index]=cell;
        draft.keyFrames[index]=true;
        draft.walkableFrames[index]=walkable;
        draft.supportsShoreApron[index]=acceptsApron;
        draft.boundaryFrames[index]=binding==Binding::Boundary;
    };
    if (paths) for (const auto& stamp : paths->FixedNodes(firstSection)) {
        // The boundary attachment and the path passage share one stamp.
        if (stamp.shape->IsGrade()) continue;
        for (const auto& frame : stamp.shape->frames) {
            const auto at=stamp.origin+frame.offset;
            if (ground.Contains(at)) reserve(at,{stamp.shape->tile,frame.subTile,
                static_cast<std::uint8_t>(stamp.level+frame.elevation),frame.slope},Binding::Surface,true,false);
        }
    }
    for (const auto& piece : standalone) for (const auto& frame : piece.frames)
        reserve(piece.origin+frame.offset,{frame.tile,frame.subTile,
            static_cast<std::uint8_t>(piece.datum+frame.elevation),frame.slope},Binding::Surface,false,false);
    draft.through=through;
    for (const auto& piece : through) for (const auto& frame : piece.frames)
        reserve(piece.origin+frame.offset,{frame.tile,frame.subTile,
            static_cast<std::uint8_t>(piece.arc.connection.datum+frame.elevation),frame.slope},Binding::Boundary,false,false);
    draft.junctions=junctions;
    for (const auto& junction : junctions) {
        if (junction.bindings.size()!=junction.shape->sockets.size()) throw std::logic_error("incomplete fixed junction");
        for (const auto& frame : junction.shape->frames)
            reserve(junction.origin+frame.offset,{frame.tile,frame.subTile,
                static_cast<std::uint8_t>(junction.datum+frame.elevation),frame.slope},Binding::Boundary,false,true);
    }
    for (const auto& ramp : ramps) for (const auto& frame : ramp.shape->frames)
        reserve(ramp.origin+frame.offset,{frame.tile,frame.subTile,
            static_cast<std::uint8_t>(ramp.datum+frame.elevation),frame.slope},Binding::Boundary,frame.terrain!=15,false);
    for (const auto& bridge : bridges) for (const auto& frame : bridge.shape->frames)
        reserve(bridge.origin+frame.offset,{bridge.shape->tile,frame.subTile,static_cast<std::uint8_t>(bridge.datum),0},Binding::Boundary,true,true);
    return draft;
}

namespace
{
TerrainDraft PaintFilledRegions(const FilledBoundarySurface& filled,const TerrainDraft& reserved)
{
    const auto& ground=filled.ground;
    const auto& tiles=filled.tiles;
    TerrainDraft result{std::vector<MapCell>(reserved.cells.size()),reserved.keyFrames,reserved.clearLandings,
        reserved.walkableFrames,reserved.supportsShoreApron,reserved.boundaryFrames,reserved.junctions};
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point at{x,y};
        if (!ground.Contains(at)) continue;
        const auto index=ground.Index(at);
        if (!reserved.SupportsFixedFrame(ground,at,{ground.Level(at),filled.wet.empty() ? 0 : filled.wet[index]},filled.wet))
            throw std::runtime_error("surface cannot support fixed frame at "+Coordinate(at));
        result.cells[index]={tiles.empty() ? 0 : tiles[index],0,static_cast<std::uint8_t>(ground.Level(at)),0};
    }
    return result;
}

}

void TerrainGeneration::PlaceFixedTerrain(const TerrainDraft& reserved,std::span<MapCell> cells)
{
    for (std::size_t i=0; i<reserved.keyFrames.size(); ++i)
        if (reserved.keyFrames[i]) cells[i]=reserved.cells[i];
}

std::optional<ProjectedArc> TerrainCurve::ProjectArc(const CurvePavingWork& work,std::span<const RimEdge> original,
    std::span<const RimEdge> guide,const NativeBoundaryChain& chain,const RetainedArc& retained) const
{
    const auto& ground=work.domain;
    const auto remaining=[&](Point at) { return work.FrameAt(at); };
    const auto incoming=NativeArcFrames(ground,work.catalog,*profile_,chain);
    return ProjectNativeArc(ground,work.fixed,work.contours,id_,original,guide,incoming,remaining,retained);
}

bool TerrainCurve::TryWindow(const CurvePavingWork& work,const EditableArc& edit,std::uint32_t seed) const
{
    const auto& anchor=*edit.anchor;
    const auto& anchorShape=work.catalog.Shape(anchor.shape);
    const auto entry=At(anchorShape.ports[anchor.entry],anchor.origin);
    const auto start=Across(At(anchorShape.ports[anchor.entry^1],anchor.origin));
    const auto& last=edit.oldPieces.back();
    const auto goal=Across(At(work.catalog.Shape(last.shape).ports[last.entry^1],last.origin));
    RunState incoming;
    if (!AppendNativePiece(incoming,anchorShape,anchor)) return false;
    ContourHistory history;
    history.Append(InterfacePoint(start)-InterfacePoint(entry));
    return SelectTiles(work,start,goal,{},incoming,{},history,{},false,false,2,edit,wave_,seed).failure.empty();
}

std::vector<RimEdge> TerrainCurve::AvailableGuide(const CurvePavingWork& work,const PavedArcWindow& window,
    std::span<const RimEdge> course,const RetainedArc& retained,auto& peer) const
{
    const auto& ground=work.domain;
    const auto access=work.Access(id_,window.entry,Across(window.exit));
    // Follow connected free faces. An obstacle can extend farther
    // than the original guide, even when the detour is very short.
    const auto free=[&](Point at) {
        if (!ground.Contains(at)) return false;
        const auto index=ground.Index(at);
        return work.owners[index]==NoBoundaryPiece && !work.fixed.Occupied(index,datum_)
            && !work.Blocked(at,access) && !peer.Required(at);
    };
    const auto supported=[&](const RimEdge& edge) {
        return profile_->CoversEdge(free(edge.high),free(edge.Low()));
    };
    auto route=TraceNativeArc(ground,window.guide,course,{},supported,retained.vertices);
    return route.empty() ? std::vector<RimEdge>(course.begin(),course.end()) : route;
}

// In either direction, evaluate only the swept cells and the actual
// incoming frames. A retained frame already owns its passage level.
std::optional<WalkRejection> TerrainCurve::CheckPassages(CurvePavingWork& work,const ProjectedArc& arc,
    std::span<const BoundaryPlacement> pieces,WalkConnectivity::Changes& previous) const
{
    if (!work.walking) return {};
    WalkConnectivity::Changes changed;
    for (const auto& [at,side] : arc.sweep)
        if (work.domain.Contains(at) && work.owners[work.domain.Index(at)]==NoBoundaryPiece)
            work.walking->AddGroundChange(changed,at,profile_->SurfaceForSide(*course_,side));
    for (const auto& piece : pieces) for (const auto& frame : work.catalog.Shape(piece.shape).frames) {
        const auto at=piece.origin+frame.offset;
        if (work.domain.Contains(at)) changed[at]=WalkConnectivity::FrameLevel(frame,piece.datum);
    }
    return work.walking->Accept(changed,previous);
}

void TerrainCurve::RefreshSeats(const CurvePavingWork& work,PendingWithdrawal& part) const
{
    const auto& window=part.window;
    const auto access=work.Access(id_,window.entry,Across(window.exit));
    const auto hold=[&](CliffPort port,bool entering,bool straight) {
        std::vector<std::vector<Point>> options;
        // The original fixed end keeps its full approach, even while
        // its own span is withheld. Only a new joint needs a new mate.
        for (const auto& seat : work.fixedPortSeats) if (seat.contour==window.contour && seat.port==port) {
            // An extension can run into the retained end of this very
            // chain. Its mate already exists. The exposed socket still
            // needs a full pair, and the return has to join that mate.
            const auto tail=entering ? part.hit.past : part.hit.Before();
            const auto kept=part.hit.runStart+tail;
            const bool bounded=entering ? tail<part.hit.run->native.Size() : part.hit.first!=0;
            bool seated=false;
            for (const auto& option : seat.footprints) {
                bool clear=true;
                for (auto p : option) {
                    const auto owner=work.owners[work.domain.Index(p)];
                    if (owner==NoBoundaryPiece) continue;
                    clear=false;
                    if (bounded && owner==kept) seated=true;
                }
                if (clear) options.push_back(option);
            }
            if (seated && options.empty()) for (const auto& pair : seat.pairs)
                if (std::ranges::none_of(pair,[&](Point p) {return work.owners[work.domain.Index(p)]!=NoBoundaryPiece;}))
                    options.push_back(pair);
            return FixedPortSeats(port,window.contour,std::move(options),seat.sharedReach);
        }
        for (auto& mate : NativeSeatFootprints(work,port,entering,straight,access))
            options.push_back(std::move(mate.cells));
        return FixedPortSeats(port,window.contour,std::move(options),0);
    };
    part.seats.clear();
    const auto& native=part.hit.run->native;
    if (!native.Free(part.hit.first)) part.seats.push_back(hold(window.entry,true,window.straightEntry));
    if (!native.Free(part.hit.past)) part.seats.push_back(hold(Across(window.exit),false,window.straightExit));
}

std::optional<ReconnectedArc> TerrainCurve::ReconnectWindow(CurvePavingWork& work,const PavedArcWindow& window,
    const RetainedArc& retained,bool active,std::uint32_t seed,
        std::string& failure,NativeCollisions& blockers,NativeExchange& exchange,std::size_t primaryEnd) const
{
    std::optional<ReconnectedArc> repaired;
    const auto guide=AvailableGuide(work,window,window.guide,retained,work.pending);
    std::string_view rejected;
    std::optional<Point> rejectedAt;
    const auto fitsReach=[&](std::span<const BoundaryPlacement> pieces) {
        const auto excess=FindNativeMacroReach(work.catalog,pieces,0,true);
        if (excess.empty()) return true;
        rejectedAt=excess.front().center;
        return false;
    };
    const BoundaryWindowCommit commit=[&](const NativeBoundaryChain& chain) {
        const auto reject=[&](std::string_view reason) { rejected=reason; return false; };
        auto projection=ProjectArc(work,window.guide,guide,chain,retained);
        if (!projection) return reject("no continuous projected arc");

        std::vector<BoundaryPlacement> pieces(chain.Pieces().begin(),chain.Pieces().end());
        try { SelectBoundaryArt(work.catalog,pieces,0,seed); }
        catch (const ContourSolveFailure&) {
            return reject(fitsReach(pieces) ? "no distinct native art" : "the projected trace has a macro reach");
        }
        std::size_t before=0;
        const auto editedCourse=exchange.Course(window,primaryEnd,pieces,before);
        if (!NativeBoundaryRunFits(work.catalog,*course_,editedCourse) || !fitsReach(editedCourse))
            return reject("the adjoining native run violates the course limits");
        if (!active && !allowsRepeatedArt_ && !pieces.empty() && pieces.size()<editedCourse.size()) {
            const auto size=editedCourse.size();
            const auto& previous=editedCourse[(before+size-1)%size];
            const auto& next=editedCourse[(before+pieces.size())%size];
            const int preceding=ConnectedEnd(work.catalog,previous,pieces.front())>=0 ? previous.tile : -1;
            const int following=ConnectedEnd(work.catalog,pieces.back(),next)>=0 ? next.tile : -1;
            if (AssignNativeArt(work.catalog,pieces,seed,false,preceding,following))
                return reject("no distinct art at the retained joins");
        }
        WalkConnectivity::Changes previous;
        if (const auto blocked=CheckPassages(work,*projection,pieces,previous)) return reject(blocked->reason);
        exchange.undo.merge(previous);
        repaired=ReconnectedArc{std::move(*projection),std::move(pieces)};
        return true;
    };
    EditableArc edit{{},nullptr,commit,{},window.straightEntry,window.straightExit,window.fixedExit,{},window.open};
    edit.original=window.guide;
    edit.rejectedAt=&rejectedAt;
    auto selection=SelectTiles(work,window.entry,window.exit,BoundaryStations(guide),window.incoming,window.closing,window.history,
        {},false,false,CliffPortApproach,edit,wave_,seed);
    if (!repaired) {
        blockers=std::move(selection.blockers);
        failure=std::move(selection.failure);
        if (!rejected.empty()) failure+=" ("+std::string(rejected)+")";
    }
    return repaired;
}

void TerrainCurve::Pave(CurvePavingWork& work,std::uint32_t seed,const Contour& reference) const
{
    const auto& ground=work.domain;
    const auto& rules=work.catalog;
    auto& result=work.pieces;
    auto& owners=work.owners;
    auto firstPiece=result.size();
    const auto firstJoined=work.joinedWindows.size();
    const auto firstProjected=work.projectedArcs.size();
    const auto firstMerge=work.cornerMerges.size();
    auto inheritedCorners=work.cornerBalance;
    const auto& contour=*course_;
    if (contour.Edges().empty()) return;
    const auto seatsMeet=[&](CliffPort port) {
        if (std::ranges::any_of(work.fixedPortSeats,[&](const FixedPortSeats& seat) {
            if (!seat.sharedReach || work.Joined({work.family,seat.contour},seat.port)) return false;
            const auto delta=seat.port.cell-port.cell;
            // Any provisional joint inside a shared approach can fix the
            // turn before a neighboring contour clears its native seat.
            return std::abs(delta.x)+std::abs(delta.y)<=seat.sharedReach+2;
        })) return false;
        const auto leaving=NativeSeatFootprints(work,port,false),entering=NativeSeatFootprints(work,Across(port),true);
        return std::ranges::any_of(leaving,[&](const auto& before) {
            return std::ranges::any_of(entering,[&](const auto& after) {
                const auto free=[&](const auto& cells,const auto& other) {
                    return std::ranges::none_of(cells,[&](Point p) {return std::ranges::find(other,p)!=other.end();});
                };
                if (!free(before.cells,after.cells)) return false;
                const auto leaves=[&](const auto& seat,bool forward) {
                    return std::ranges::any_of(NativeSeatFootprints(work,seat.next,forward),[&](const auto& next) {
                        return free(before.cells,next.cells) && free(after.cells,next.cells);
                    });
                };
                return leaves(after,true) && leaves(before,false);
            });
        });
    };
    auto gates=FindGates(ground,contour,ports_,seatsMeet);
    if (gates.empty()) gates.push_back({0,ExitAt(contour.Edges().front())});
    if (contour.closed && gates.size()>1) {
        const auto fixedGate=std::ranges::find_if(gates,&Gate::fixedSpanAfter);
        if (fixedGate!=gates.end()) {
            std::rotate(gates.begin(),fixedGate+1,gates.end());
        } else {
            // Put the provisional seam away from close returns of the same
            // curve. Fixed ports already provide an unambiguous seam above.
            const auto spacing=[&](const Gate& gate) {
                const int count=static_cast<int>(contour.Edges().size());
                int nearest=9;
                for (int i=0; i<count; ++i) {
                    const int steps=std::abs(i-gate.station);
                    if (std::min(steps,count-steps)<=7) continue;
                    const auto delta=contour.Edges()[i].high-gate.exit.cell;
                    nearest=std::min(nearest,std::abs(delta.x)+std::abs(delta.y));
                }
                return nearest;
            };
            // Start at the arc most exposed to fixed footprints. If the
            // free side of a narrow return goes first, it can consume the
            // only turn that fits between the returning arc and a landing.
            const auto& rim=contour.Edges();
            const int count=static_cast<int>(rim.size());
            std::size_t first=0;
            int most=0;
            for (std::size_t i=0; i<gates.size(); ++i) {
                const int end=i+1<gates.size() ? gates[i+1].station : gates.front().station+count;
                int contacts=0;
                for (int j=gates[i].station+1; j<=end; ++j) {
                    const auto& edge=rim[j%count];
                    for (auto at : {edge.high,edge.Low()}) for (auto step : Direction) {
                        const auto near=at+step;
                        if (ground.Contains(near) && work.fixed.Occupied(ground.Index(near),datum_)) ++contacts;
                    }
                }
                if (contacts>most) { most=contacts; first=i; }
            }
            if (most) {
                // Keep the entry of the constrained span movable. A seam
                // there could force the only legal turn into a fixed frame.
                const auto before=(first+gates.size()-1)%gates.size();
                std::rotate(gates.begin(),gates.begin()+before,gates.end());
            }
            else {
                const auto widest=std::ranges::max_element(gates,{},spacing);
                if (spacing(*widest)>=spacing(gates.front())+2) std::rotate(gates.begin(),widest,gates.end());
            }
        }
    }
    const auto arcs=contour.closed ? gates.size() : gates.size()-1;
    RunState tail;
    RunState terminal;
    if (!contour.closed) {
        tail.heading=TerminalRun(work.fixed,id_,gates.front().exit);
        terminal.heading=TerminalRun(work.fixed,id_,Across(gates.back().exit));
        terminal.heading.direction=Point{}-terminal.heading.direction;
    }
    if (contour.closed && gates.back().insertion && gates.back().straightMate) {
        const auto [entry,exit]=gates.back().insertion->ports;
        tail.heading=StepHeading(entry,exit);
        tail.heading.length+=MinimumStraightMateLength;
    }
    CourseStart head;
    ContourHistory history;
    std::vector<Point> opening;
    bool rememberOpening=contour.closed;
    struct PreviousArc {
        std::size_t start=0, next=0, firstPiece=0;
        RunState tail;
        CourseStart head;
        ContourHistory history;
        std::size_t openingSize=0;
        std::vector<RimEdge> guide;
        ProjectedArc projected;
        WalkConnectivity::Changes previousWalk;
        CliffPort entry,exit;
        RunState closing;
    };
    std::vector<PreviousArc> selected;
    std::size_t firstAccessArc=0;
    std::size_t committedArcs=0;
    bool hasExchange=false;
    const auto mark = [&](const BoundaryPlacement& piece,bool used) {
        work.CountCorner(piece,used ? 1 : -1);
        work.IndexFootprint(piece,used ? result.size()-1 : NoBoundaryPiece);
    };
    const auto rewind=[&](std::size_t keep,std::size_t keepPieces) {
        if (work.walking && keep<committedArcs) {
            WalkConnectivity::Changes restored,prior;
            auto past=result.size();
            for (auto i=selected.size(); i>keep; --i) {
                const auto& arc=selected[i-1];
                if (!work.Uncover(restored,id_,arc.projected.edges,arc.guide,arc.firstPiece,past))
                    throw ContourSolveFailure(id_,"cannot restore the guide at a displaced joint");
                past=arc.firstPiece;
            }
            if (const auto blocked=work.walking->Accept(restored,prior))
                throw ContourSolveFailure(id_,std::string(blocked->reason),blocked->first,blocked->last);
        } else if (work.walking) {
            for (std::size_t j=selected.size(); j>keep; --j) work.walking->Undo(selected[j-1].previousWalk);
        }
        committedArcs=std::min(keep,committedArcs);
        for (std::size_t p=keepPieces; p<result.size(); ++p) mark(result[p],false);
        result.resize(keepPieces);
        selected.resize(keep);
    };
    // Gate stations stay in the source numbering for rollback. Each
    // accepted arc replaces its source immediately for all geometry
    // queries, including the final assembly. A withdrawn window owns
    // neither its old guide nor its former native vertices.
    struct ActiveRun {
        std::size_t past=0;
        ProjectedArc projected;
        std::optional<CliffPort> entry;
    };
    std::map<std::size_t,ActiveRun> activeRuns;
    // A future guide supplies its intended contacts until selected.
    // Only an actual native rim or a fixed cut owns its vertices.
    RetainedArc fixedRim;
    for (const auto* link : ports_) if (link->Through())
        for (int i=link->cut.first; i<=link->cut.last; ++i)
            fixedRim.Hold(contour.Edges()[i%contour.Edges().size()]);
    if (!contour.closed) {
        if (!gates.front().free) fixedRim.vertices.insert(contour.Edges().front().Start());
        if (!gates.back().free) fixedRim.vertices.insert(contour.Edges().back().End());
    }
    const auto currentRim=[&](int start,std::size_t skip=0) {
        const int count=static_cast<int>(contour.Edges().size());
        std::vector<const std::vector<RimEdge>*> projectedAt(count);
        std::vector<bool> covered(count);
        for (std::size_t k=0; k<selected.size(); ++k) {
            const auto& arc=selected[k];
            const int first=gates[arc.start].station;
            const auto active=activeRuns.find(k);
            if (active!=activeRuns.end()) k=active->second.past-1;
            const int last=gates[selected[k].next%gates.size()].station;
            const int end=last+((contour.closed && last<=first) ? count : 0);
            projectedAt[(first+1)%count]=active==activeRuns.end() ? &arc.projected.edges : &active->second.projected.edges;
            for (int i=first+1; i<=end; ++i) covered[i%count]=true;
        }
        if (covered[start] && !projectedAt[start]) start=(gates.front().station+1)%count;
        auto current=fixedRim;
        current.edges.reserve(count);
        for (int i=start; i<start+count; ++i) {
            const int j=i%count;
            if (const auto* edges=projectedAt[j]) {
                for (const auto& e : *edges) {
                    current.edges.push_back(e);
                    current.Hold(e);
                }
            } else if (!covered[j] && std::size_t(i-start)>=skip) current.edges.push_back(contour.Edges()[j]);
        }
        return current;
    };
    // A temporary solver gate is not a rollback boundary. Group joined
    // arcs up to the next fixed span and count the actual surviving art.
    const auto collectRuns=[&](const auto& visit) {
        std::size_t begin=firstPiece;
        for (std::size_t i=0; i<selected.size();) {
            const auto& first=selected[i];
            std::vector<RimEdge> guide,edges;
            std::size_t j=i;
            do {
                const auto& arc=selected[j++];
                guide.insert(guide.end(),arc.guide.begin(),arc.guide.end());
                edges.insert(edges.end(),arc.projected.edges.begin(),arc.projected.edges.end());
            } while (j<selected.size() && selected[j-1].next==selected[j].start);
            const auto& last=selected[j-1];
            auto past=result.size();
            if (j<selected.size()) {
                const auto& next=selected[j];
                const auto to=std::find_if(result.begin()+begin,result.end(),[&](const BoundaryPlacement& piece) {
                    return At(rules.Shape(piece.shape).ports[piece.entry],piece.origin)==next.entry;
                });
                past=static_cast<std::size_t>(to-result.begin());
            }
            const auto& endGate=gates[last.next%gates.size()];
            auto pieces=std::span(result).subspan(begin,past-begin);
            FreeTerminals ends;
            if (gates[first.start].free) ends.entry=Across(gates[first.start].exit);
            if (endGate.free) ends.exit=Across(endGate.exit);
            visit(PavedRun{id_,first.tail,last.closing,first.history,gates[first.start].straightMate,
                endGate.straightMate,PavedNativeRun(rules,pieces,std::move(guide),std::move(edges),ends)},begin,i,j);
            begin=past;
            i=j;
        }
    };
    const auto arcGuide=[&](std::size_t start,std::size_t next) {
        const int count=static_cast<int>(contour.Edges().size());
        const auto first=gates[start].station, last=gates[next%gates.size()].station;
        const int end=last+(last<=first && contour.closed ? count : 0);
        std::vector<RimEdge> guide;
        for (int i=first+1; i<=end; ++i) guide.push_back(contour.Edges()[i%count]);
        return guide;
    };
    // A reverse traversal and its subsequent placement use the same
    // sockets, terminal headings, history and provisional seam.
    const auto describe=[&](std::size_t start,std::size_t next,std::vector<RimEdge> guide) {
        const auto& first=gates[start];
        const auto& last=gates[next%gates.size()];
        const bool closing=contour.closed && next==arcs;
        auto after=closing ? head.run : (!contour.closed && next==arcs) ? terminal : RunState{};
        if (last.insertion && last.straightMate) {
            const auto [entry,exit]=last.insertion->ports;
            auto through=StepHeading(entry,exit);
            // The opening arc has already been paved when this fixed span
            // straddles the seam. Count its full adjoining straight length.
            if (contour.closed && next+1==arcs) {
                if (through.direction==head.run.heading.direction) through=ContinueRun(through,head.run.heading);
            } else through.length+=MinimumStraightMateLength;
            after={through,0};
        }
        return PavedArcWindow{id_,Across(first.exit),Across(last.exit),tail,after,history,{},std::move(guide),
            first.straightMate,last.straightMate,last.fixedSpanAfter || next==arcs,0,0,
            closing && !start,contour.closed && !start && ports_.empty() && !closing,{first.free,last.free}};
    };
    const auto attempt = [&](std::size_t start,std::size_t next) -> std::optional<ContourSolveFailure> {
        const auto first=gates[start], last=gates[next%gates.size()];
        const bool closing=contour.closed && next==arcs;
        const bool sealsChain=last.fixedSpanAfter || next==arcs;
        const int count=static_cast<int>(contour.Edges().size());
        const int end=last.station+((contour.closed && last.station<=first.station) ? count : 0);
        auto window=describe(start,next,arcGuide(start,next));
        auto& guide=window.guide;
        auto retained=currentRim((first.station+1)%count,guide.size());
        // The outgoing arm and this provisional joint are one decision.
        // If they do not fit together, moveJoint absorbs that arm into
        // the same window. A more distant guide has no fixed vertices.
        if (!sealsChain) for (auto e : arcGuide(next,next+1)) retained.Hold(e);
        std::span<const RimEdge> projectedGuide=guide;
        std::optional<ProjectedArc> projected;
        std::optional<NativeMacroReach> blockedMacro;
        std::optional<Point> rejectedAt;
        std::optional<WalkRejection> blockedWalk;
        WalkConnectivity::Changes previousWalk;
        std::set<std::vector<Point>> rejectedTraces;
        unsigned rejectedProjections=0;
        const std::size_t chainFirst=selected.empty() || selected.size()==firstAccessArc
            ? result.size() : selected[firstAccessArc].firstPiece;
        std::vector<BoundaryPlacement> advancing(result.begin()+chainFirst,result.end());
        const auto verifiedPieces=advancing.size();
        const auto fitsTrace=[&](std::span<const BoundaryPlacement> pieces,std::vector<Point>& trace) {
            advancing.resize(verifiedPieces);
            advancing.insert(advancing.end(),pieces.begin(),pieces.end());
            if (closing && ports_.empty()) {
                unsigned sides=0;
                for (const auto& piece : advancing)
                    for (const auto& frame : rules.Shape(piece.shape).frames) sides|=1u<<profile_->FrameSide(frame);
                if (sides!=3 || !PreservesRing(rules,contour,advancing)) return false;
            }
            // An open chain's canonical direction can be opposite to its
            // direction of growth. Check the complete chain before accepting
            // the last window at a fixed port, at the map edge or at the seam.
            auto excesses=FindNativeMacroReach(rules,advancing,sealsChain ? 0 : verifiedPieces,true,!sealsChain,
                {work.fixed.junctions,std::span<const BoundaryPlacement>(result).first(chainFirst)});
            if (excesses.empty()) return true;
            blockedMacro=std::move(excesses.front());
            rejectedAt=blockedMacro->center;
            rejectedTraces.insert(std::move(trace));
            return false;
        };
        const BoundaryWindowCommit commit=[&](const NativeBoundaryChain& chain) {
            std::vector<Point> trace;
            const auto pieces=chain.Pieces();
            if (!pieces.empty()) {
                const auto& entry=pieces.front();
                trace.push_back(InterfacePoint(At(rules.Shape(entry.shape).ports[entry.entry],entry.origin)));
                for (const auto& piece : pieces) ForNativeTrace(rules,piece,[&](Point at) { trace.push_back(at); });
            }
            if (rejectedTraces.contains(trace)) return false;
            // When no route depends on this window, validate the native
            // course before building its projected rim and surface sweep.
            if (!work.walking && !fitsTrace(pieces,trace)) return false;
            projected=ProjectArc(work,guide,projectedGuide,chain,retained);
            if (!projected) {
                ++rejectedProjections;
                return false;
            }
            if (!work.walking) return true;
            if (!fitsTrace(pieces,trace)) {
                projected.reset();
                return false;
            }
            if (const auto missing=CheckPassages(work,*projected,pieces,previousWalk)) {
                blockedWalk=missing;
                projected.reset();
                return false;
            }
            return true;
        };
        EditableArc edit{{},nullptr,commit,{},window.straightEntry,window.straightExit,window.fixedExit,{},window.open};
        edit.original=window.guide;
        edit.rejectedAt=&rejectedAt;
        const auto select=[&](std::span<const RimEdge> route,int apron) {
            return SelectTiles(work,window.entry,window.exit,BoundaryStations(route),
                window.incoming,window.closing,window.history,closing ? std::span<const Point>(opening) : std::span<const Point>{},
                window.wholeRing,window.keepsSeamOpen,apron,edit,wave_,seed);
        };
        constexpr int nativeApron=2;
        const bool nearFixedTerrain=std::ranges::any_of(guide,[&](const RimEdge& edge) {
            const auto fixedAt=[&](Point at) {
                return ground.Contains(at) && work.fixed.Occupied(ground.Index(at),datum_);
            };
            return fixedAt(edge.high) || fixedAt(edge.Low()) || std::ranges::any_of(Direction,[&](Point direction) {
                return fixedAt(edge.high+direction) || fixedAt(edge.Low()+direction);
            });
        });
        auto selection=select(guide,1);
        bool obstructed=false;
        if (!selection.failure.empty()) {
            // Keep the same two aprons. If an earlier piece now covers the
            // provisional guide, route the second over its available faces.
            const auto occupied=[&](Point at) {
                if (!ground.Contains(at)) return false;
                const auto piece=owners[ground.Index(at)];
                return piece!=NoBoundaryPiece && result[piece].contour!=id_;
            };
            obstructed=std::ranges::any_of(guide,[&](const RimEdge& e) {
                return occupied(e.high) || occupied(e.Low());
            });
            std::vector<RimEdge> available;
            if (obstructed) {
                available=AvailableGuide(work,window,guide,retained,work.pending);
                projectedGuide=available;
            }
            auto prior=std::move(selection.blockers);
            selection=select(projectedGuide,nativeApron);
            if (!selection.failure.empty()) IncludeContacts(selection.blockers,prior);
            projectedGuide=guide;
        }
        if (!selection.failure.empty()) {
            // Alternate guides change the search geometry. Walking impacts
            // are derived from the accepted path between the same ports.
            const auto solveEdited=[&](std::span<const RimEdge> route) {
                projectedGuide=route;
                auto local=select(route,nearFixedTerrain ? CliffPortApproach : nativeApron);
                projectedGuide=guide;
                if (local.failure.empty()) {
                    selection=std::move(local);
                    return true;
                }
                IncludeContacts(selection.blockers,local.blockers);
                return false;
            };
            const auto tryCourse=[&](const std::vector<RimEdge>& route) {
                return !route.empty() && solveEdited(route);
            };
            const auto rejoin=[&](const std::vector<RimEdge>& course) {
                return (!work.pending.Any() && !obstructed) || course.empty() ? course : AvailableGuide(work,window,course,retained,work.pending);
            };
            auto original=RejoinNativeGuide(guide,reference);
            if (work.pending.Any() && original.empty()) original=guide;
            tryCourse(rejoin(original));
            for (const bool horizontalFirst : {true,false}) {
                if (selection.failure.empty()) break;
                const auto route=BalanceNativeGuide(guide,horizontalFirst);
                if (tryCourse(rejoin(route))) break;
            }
            const auto along=guide.back().End()-guide.front().Start();
            const Point normal=std::abs(along.x)>=std::abs(along.y) ? Point{0,1} : Point{1,0};
            for (const int depth : {1,-1,2,-2,3,-3}) {
                if (selection.failure.empty()) break;
                if (tryCourse(rejoin(OffsetNativeGuide(guide,{normal.x*depth,normal.y*depth})))) break;
            }
        }
        if (!selection.failure.empty()) {
            std::string projectionSummary;
            if (rejectedProjections) projectionSummary=std::to_string(rejectedProjections)
                +" native chains did not trace a continuous arc; ";
            ContourSolveFailure failure(id_,"contour "+std::to_string(id_)+" datum "+std::to_string(contour.low)
                +" has no native connection from "+Coordinate(first.exit.cell)+" to "+Coordinate(last.exit.cell)
                +" ("+(blockedMacro ? "native routes leave a macro reach at "+Coordinate(blockedMacro->center)+"; " : "")
                +(blockedWalk ? std::string(blockedWalk->reason)+" "+Coordinate(blockedWalk->first)
                    +" to "+Coordinate(blockedWalk->last)+"; " : "")
                +projectionSummary+selection.failure+", "+std::to_string(guide.size())+" guide edges)",
                first.exit.cell,last.exit.cell,selection.uncovered);
            if (end-first.station>2)
                failure.interior=contour.Edges()[(first.station+(end-first.station)/2)%count].high;
            failure.contacts=std::move(selection.blockers);
            failure.primary=failure.contacts.size();
            failure.contactEnd=next;
            if (blockedMacro) {
                const auto distance=[&](const BoundaryPlacement& piece) {
                    const auto delta=piece.origin-blockedMacro->center;
                    return std::abs(delta.x)+std::abs(delta.y);
                };
                const auto settled=std::span(result).subspan(firstPiece);
                const auto closest=std::ranges::min_element(settled,{},distance);
                if (closest!=settled.end() && distance(*closest)<=2)
                    failure.macroPiece=firstPiece+static_cast<std::size_t>(closest-settled.begin());
            }
            return failure;
        }
        selected.push_back({start,next,result.size(),tail,head,history,opening.size(),
            std::move(guide),std::move(*projected),std::move(previousWalk),selection.entry,selection.path.empty() ? selection.entry : selection.path.back().next,window.closing});
        if (head.singleHeading || head.allOffsets) head.Append(selection.head);
        tail=selection.tail;
        auto entry=selection.entry;
        for (const auto& step : selection.path) {
            const auto delta=InterfacePoint(step.next)-InterfacePoint(entry);
            history.Append(delta);
            if (rememberOpening && opening.size()<12) opening.push_back(delta);
            const int entryEnd=At(rules.Shape(step.shape).ports[0],step.origin)==entry ? 0 : 1;
            entry=step.next;
            result.push_back({step.origin,step.shape,id_,contour.low,0,entryEnd});
            mark(result.back(),true);
        }
        return {};
    };
    constexpr std::size_t nearbyJoints=2;
    const auto exchangeWindow=[&](std::size_t start,std::size_t next,const ContourSolveFailure& obstruction,
        const auto& moveJoint) -> std::optional<std::size_t> {
        if (obstruction.contacts.empty()) return {};
        std::vector<ObstructingSegment> runs;
        std::size_t offset=0;
        for (auto& run : work.pavedRuns) {
            runs.push_back({&run,offset,0,0,0,0});
            offset+=run.native.Size();
        }
        std::vector<PavedRun> current;
        current.reserve(selected.size());
        collectRuns([&](PavedRun run,std::size_t begin,std::size_t a,std::size_t b) {
            runs.push_back({&current.emplace_back(std::move(run)),begin,0,0,a,b});
        });
        // An unseatable provisional joint can hide the obstacle. Release
        // against the first interval that actually encountered it.
        const auto failedEnd=next;
        next=std::max(next,obstruction.contactEnd);
        auto source=arcGuide(start,next);
        const auto& initial=obstruction.contacts;
        // A later provisional gate can reveal a second contact with
        // the same run. Solve up to that contact in this exchange,
        // even when the adjoining piece lies just off the guide.
        const auto seen=std::max(next,obstruction.observedEnd);
        auto neighbor=LocateObstruction(work,*profile_,runs,initial,arcGuide(start,seen),{},obstruction.primary);
        if (!neighbor) {
            if (work.exchanges) work.exchanges->push_back({id_,id_,gates[start].exit.cell,gates[next%gates.size()].exit.cell,
                0,0,"no movable segment at this contact"});
            return {};
        }
        // If a failed provisional joint divides the same physical
        // obstruction, keep its last part in the same transaction.
        while (next<arcs && next<failedEnd+nearbyJoints && !gates[next].fixedSpanAfter) {
            const auto adjacent=arcGuide(next,next+1);
            const auto touches=[&](Point p) {
                return ground.Contains(p) && neighbor->Adjacent(owners[ground.Index(p)]);
            };
            if (next>=seen && !std::ranges::any_of(adjacent,[&](const RimEdge& edge) {
                return touches(edge.high) || touches(edge.Low());
            })) break;
            auto extra=source;
            extra.insert(extra.end(),adjacent.begin(),adjacent.end());
            const auto both=LocateObstruction(work,*profile_,runs,initial,extra,{},obstruction.primary);
            if (!both || both->run!=neighbor->run || both->first>neighbor->first || both->past<neighbor->past) break;
            source=std::move(extra);
            neighbor=both;
            ++next;
        }
        const auto checkpoint=selected.size(),piecesBefore=result.size();
        const auto savedTail=tail;
        const auto savedHead=head;
        const auto savedHistory=history;
        const auto savedOpening=opening.size();
        NativeExchange chain(work);
        chain.locked.insert(id_);
        const auto cancel=[&](PendingWithdrawal& part,std::string reason) -> std::optional<std::size_t> {
            chain.Record(part,std::move(reason));
            activeRuns.clear();
            for (auto& [owner,rim] : chain.previous) work.contours[owner].edges_=std::move(rim);
            rewind(checkpoint,piecesBefore);
            tail=savedTail;
            head=savedHead;
            history=savedHistory;
            opening.resize(savedOpening);
            chain.Restore();
            return {};
        };
        // Disjoint openings in one run share the original joint indices.
        // Rebuild only its exposed rim. Never put back a sibling's old art.
        const auto refreshActive=[&](const ObstructingSegment& hit) {
            auto& active=activeRuns[hit.selectedFirst];
            active.past=hit.selectedPast;
            const auto& native=hit.run->native;
            const auto edges=native.Edges();
            std::map<std::size_t,const PendingWithdrawal*> cuts;
            for (const auto& part : chain.requests)
                if (part.hit.run==hit.run) cuts.emplace(native.Joint(part.hit.first).edge,&part);
            auto& rim=active.projected.edges;
            rim.clear();
            auto cursor=edges.begin();
            for (const auto& [begin,part] : cuts) {
                rim.insert(rim.end(),cursor,edges.begin()+begin);
                if (part->repair) {
                    const auto& repair=*part->repair;
                    rim.insert(rim.end(),repair.arc.edges.begin(),repair.arc.edges.end());
                    if (native.Free(part->hit.first)) {
                        const auto& first=repair.pieces.front();
                        active.entry=At(rules.Shape(first.shape).ports[first.entry],first.origin);
                    }
                }
                cursor=edges.begin()+native.Joint(part->hit.past).edge;
            }
            rim.insert(rim.end(),cursor,edges.end());
        };
        const auto release=[&](PendingWithdrawal& part) {
            auto& other=work.contours[part.hit.run->contour];
            if (!part.Locate(rules,result,other) || !chain.Release(part)) return false;
            if (part.hit.Active()) {
                refreshActive(part.hit);
                part.retained=currentRim(0);
            } else other.edges_=part.Join(part.window.guide);
            return true;
        };
        const auto continuations=[&](const TerrainCurve& curve,const PavedArcWindow& arc,NativeContinuations& graph) {
            const BoundaryWindowCommit noCommit;
            EditableArc only{{},nullptr,noCommit,{},arc.straightEntry,arc.straightExit,arc.fixedExit,{},arc.open};
            only.original=arc.guide;
            only.continuations=&graph;
            return curve.SelectTiles(work,arc.entry,arc.exit,BoundaryStations(arc.guide),arc.incoming,
                arc.closing,arc.history,{},arc.wholeRing,arc.keepsSeamOpen,CliffPortApproach,only,curve.wave_,seed);
        };
        // A later withdrawal or placement changes which cells are
        // indispensable for every remaining participant. Only committed
        // footprints inform the new sets, never another old reservation.
        const auto refresh=[&](const TerrainCurve& requester,const PavedArcWindow& desired) {
            if (work.pending.arcs.empty()) return true;
            auto pending=std::exchange(work.pending.arcs,{});
            NativeContinuations approaching;
            continuations(requester,desired,approaching);
            const bool connected=approaching.Connected([](Point) { return false; });
            for (auto* prior : pending) {
                const auto owner=prior->window.contour;
                auto& other=work.contours[owner];
                const TerrainCurve displaced(owner,other,ProfileFor(other),work.styles[owner],rules.WaterTile());
                if (prior->hit.Active()) prior->retained=currentRim(0);
                else if (!prior->Bind(other.Edges(),prior->window.guide,other.closed)) {
                    work.pending.arcs=std::move(pending);
                    return false;
                }
                displaced.RefreshSeats(work,*prior);
                auto& graph=prior->paths.emplace();
                auto arc=prior->window;
                if (connected) arc.guide=displaced.AvailableGuide(work,arc,arc.guide,prior->retained,approaching);
                continuations(displaced,arc,graph);
                if (!graph.Connected([](Point) { return false; })) prior->paths.reset();
            }
            work.pending.arcs=std::move(pending);
            return true;
        };
        const auto open=[&](PendingWithdrawal& part,const TerrainCurve& requester,const PavedArcWindow& desired,
            NativeCollisions& frontier,bool& fromReturn) {
            const auto& required=desired.guide;
            const auto owner=part.hit.run->contour;
            auto& other=work.contours[owner];
            if (!part.hit.Active()) chain.previous.try_emplace(owner,other.Edges());
            auto& holds=part.seats;
            if (!release(part)) return false;
            chain.Record(part,"withdrawing");
            const auto& window=part.window;
            const TerrainCurve displaced(owner,other,ProfileFor(other),work.styles[owner],rules.WaterTile());
            const auto demanded=[&](Point at) {
                return std::ranges::any_of(required,[&](const auto& edge) { return edge.high==at || edge.Low()==at; });
            };
            const auto meets=[&](const FixedPortSeats& seat) {
                return std::ranges::all_of(seat.footprints,[&](const auto& cells) {
                    return std::ranges::any_of(cells,demanded);
                });
            };
            for (;;) {
                if (!refresh(requester,desired)) return false;
                displaced.RefreshSeats(work,part);
                const auto& native=part.hit.run->native;
                const bool keepEntry=!native.Free(part.hit.first),keepExit=!native.Free(part.hit.past);
                auto next=part.hit;
                if (!chain.Expand(next,part,keepEntry && meets(holds.front()),keepExit && meets(holds.back()))) {
                    if (std::ranges::any_of(holds,[](const auto& seat) { return seat.footprints.empty(); })) return false;
                    NativeContinuations approaching;
                    auto access=continuations(requester,desired,approaching);
                    const bool connected=approaching.Connected([](Point) { return false; });
                    if (!connected) frontier=std::move(access.blockers);
                    else frontier.clear();
                    const auto crosses=[&](const RimEdge& edge) {
                        return approaching.Required(edge.high) || approaching.Required(edge.Low());
                    };
                    // Move the exposed guide off cells common to every
                    // continuation of the requester. Keep the source intact
                    // for the actual repair and for the surface delta.
                    auto& peer=part.paths.emplace();
                    Selection returns;
                    if (connected && std::ranges::any_of(window.guide,crosses)) {
                        auto shifted=window;
                        shifted.guide=displaced.AvailableGuide(work,window,window.guide,part.retained,approaching);
                        returns=continuations(displaced,shifted,peer);
                    } else returns=continuations(displaced,window,peer);
                    if (!peer.Connected([](Point) { return false; })) {
                        part.paths.reset();
                        break;
                    }
                    const auto sealed=[&](const FixedPortSeats& seat) {
                        return std::ranges::any_of(seat.footprints,[&](const auto& cells) {
                            return std::ranges::any_of(cells,[&](Point at) { return (demanded(at) || (connected && approaching.Required(at))) && peer.Required(at); });
                        });
                    };
                    if (!chain.Expand(next,part,keepEntry && sealed(holds.front()),keepExit && sealed(holds.back()))) {
                        // An apparently free socket can commit the last other
                        // turn of the requesting curve. Use only the existing
                        // reverse continuations. No piece has been selected.
                        const bool sealedPair=connected && approaching.ForcedOverlap(peer);
                        // The bottleneck may lie inside the withdrawn arc.
                        // Its terminal direction can force a turn several
                        // pieces away even when neither retained piece overlaps.
                        if (!chain.Expand(next,part,sealedPair || (!connected && chain.Reaches(part,true,frontier)),
                                sealedPair || (!connected && chain.Reaches(part,false,frontier)))) {
                            // If all returns preclude the request, follow the
                            // actual contacts of the constrained return itself.
                            if (sealedPair) {
                                fromReturn=true;
                                frontier=std::move(returns.blockers);
                            }
                            break;
                        }
                    }
                }
                chain.Record(part,"retained mate obstructs requester");
                part.hit=next;
                if (!release(part)) return false;
            }
            work.pending.arcs.push_back(&part);
            return true;
        };

        // A reverse traversal sees only as far as the first blocked
        // return. Expose each distinct owner on that frontier before
        // selecting any pieces for the requesting arc.
        const auto request=[&](ObstructingSegment hit,const TerrainCurve& requester,
            const PavedArcWindow& desired,PendingWithdrawal* parent) {
            auto ancestors=chain.locked;
            if (!parent && hit.Active()) ancestors.erase(requester.id_);
            auto* cause=parent;
            for (;;) {
                auto* part=chain.Begin(hit,requester.id_,cause);
                if (!part) {
                    cancel(*cause,"withdrawal depth limit reached");
                    return false;
                }
                NativeCollisions frontier;
                bool fromReturn=false;
                if (!open(*part,requester,desired,frontier,fromReturn)) {
                    cancel(*part,"no usable ports on withdrawn run");
                    return false;
                }
                if (frontier.empty()) return true;
                // Extra contacts on the original request are siblings. If
                // the exposed return is itself blocked it is the parent.
                cause=fromReturn ? part : parent;
                if (fromReturn) ancestors.insert(hit.run->contour);
                const auto next=LocateObstruction(work,*requester.profile_,runs,frontier,desired.guide,ancestors,0,&chain.requests);
                if (!next) return true;
                hit=*next;
            }
        };

        const auto requested=describe(start,next,std::move(source));
        if (!request(*neighbor,*this,requested,nullptr)) return {};
        const auto failure=attempt(start,next);
        const auto joined=failure ? moveJoint(start,next,failedEnd+nearbyJoints) : std::optional{next};
        if (!joined) return cancel(chain.requests.front(),failure->what());
        const auto primaryEnd=result.size();
        const auto& previousWalk=selected.back().previousWalk;
        chain.undo.insert(previousWalk.begin(),previousWalk.end());

        // Iterative dependency chain. If C cannot reconnect around D, open
        // the obstructing part of B, seat C, then reconnect B against both.
        for (std::size_t index=0; index<chain.requests.size(); ++index) {
            auto& part=chain.requests[index];
            chain.ProtectOthers(&part);
            const auto owner=part.hit.run->contour;
            auto& other=work.contours[owner];
            const TerrainCurve displaced(owner,other,ProfileFor(other),work.styles[owner],rules.WaterTile());
            for (;;) {
                if (part.hit.Active()) part.retained=currentRim(0);
                else if (!part.Bind(other.Edges(),part.window.guide,other.closed))
                    return cancel(part,"a withdrawn interval is no longer present");
                if (!refresh(displaced,part.window)) return cancel(part,"a pending interval moved");
                NativeCollisions blockers;
                std::string why;
                part.repair=displaced.ReconnectWindow(work,part.window,part.retained,part.hit.Active(),
                    seed,why,blockers,chain,primaryEnd);
                if (part.repair) break;
                auto wider=part.hit;
                if (chain.Expand(wider,part)) {
                    chain.Record(part,"opening adjacent joints, "+why);
                    part.hit=wider;
                    if (!release(part)) return cancel(part,"cannot expose the adjacent segment");
                    continue;
                }
                const auto blocker=LocateObstruction(work,*displaced.profile_,runs,blockers,part.window.guide,chain.locked);
                if (!blocker) return cancel(part,"no further movable obstruction, "+why);
                chain.Record(part,"requesting the blocking run, "+why);
                if (!request(*blocker,displaced,part.window,&part)) return {};
            }
            if (part.hit.Active()) refreshActive(part.hit);
            else other.edges_=part.Join(part.repair->arc.edges);
            for (const auto& piece : part.repair->pieces) {
                result.push_back(piece);
                mark(result.back(),true);
            }
            chain.Record(part,"reconnected");
        }

        for (auto& [first,active] : activeRuns) {
            std::vector<RimEdge> guide;
            for (auto i=first; i<active.past; ++i)
                guide.insert(guide.end(),selected[i].guide.begin(),selected[i].guide.end());
            auto sweep=SweptArcSides(ground,guide,active.projected.edges);
            if (!sweep) return cancel(chain.requests.front(),"cannot trace a displaced joint");
            active.projected.sweep=std::move(*sweep);
        }
        for (auto& [first,active] : activeRuns | std::views::reverse) {
            auto& front=selected[first];
            const auto& back=selected[active.past-1];
            front.next=back.next;
            front.exit=back.exit;
            front.closing=back.closing;
            for (auto i=first+1; i<active.past; ++i)
                front.guide.insert(front.guide.end(),selected[i].guide.begin(),selected[i].guide.end());
            front.projected=std::move(active.projected);
            if (active.entry) front.entry=*active.entry;
            if (firstAccessArc>=active.past) firstAccessArc-=active.past-first-1;
            selected.erase(selected.begin()+first+1,selected.begin()+active.past);
        }
        activeRuns.clear();

        // Only now move piece numbers. Splice from right to left so every
        // request still uses the original index space until its own commit.
        result.resize(primaryEnd);
        std::vector<PendingWithdrawal*> ordered;
        for (auto& part : chain.requests) ordered.push_back(&part);
        std::ranges::sort(ordered,std::greater<>{},[](const auto* p) { return p->window.first; });
        for (auto* part : ordered) {
            const auto& window=part->window;
            const auto first=window.first,past=window.past;
            const auto& hit=part->hit;
            auto& repaired=*part->repair;
            if (!hit.Active()) {
                hit.run->native.Replace(rules,hit.first,hit.past,repaired.pieces,repaired.arc.edges);
                const auto balance=work.cornerBalance;
                for (auto i=first; i<past; ++i) work.CountCorner(result[i],-1);
                for (const auto& piece : repaired.pieces) work.CountCorner(piece,1);
                for (std::size_t i=0; i<inheritedCorners.size(); ++i)
                    inheritedCorners[i]+=work.cornerBalance[i]-balance[i];
                work.cornerBalance=balance;
            }
            const auto shift=[&](std::size_t& index) {
                if (index>=past) index=index-past+first+repaired.pieces.size();
            };
            shift(firstPiece);
            for (auto& arc : selected) shift(arc.firstPiece);
            auto position=result.erase(result.begin()+first,result.begin()+past);
            result.insert(position,repaired.pieces.begin(),repaired.pieces.end());
        }
        for (std::size_t i=ordered.back()->window.first; i<result.size(); ++i) work.IndexFootprint(result[i],i);
        chain.Committed();
        committedArcs=selected.size();
        hasExchange=true;
        return joined;
    };
    const auto paveArcs=[&] {
        const auto moveJoint=[&](std::size_t start,std::size_t failedEnd,std::size_t last,
            ContourSolveFailure* obstruction=nullptr) -> std::optional<std::size_t> {
            for (auto next=failedEnd+1; next<=arcs && next<=last; ++next) {
                if (gates[next-1].fixedSpanAfter) break;
                const auto failure=attempt(start,next);
                if (!failure) return next;
                // Each failed gate observed the same settled footprints.
                // A provisional split must not hide the rest of an obstruction.
                if (obstruction) obstruction->Include(*failure);
            }
            return {};
        };
        for (std::size_t i=0; i<arcs; ++i) {
            if (gates[i].fixedSpanAfter) {
                if (const auto* insertion=gates[i].insertion; insertion->straightApproach) {
                    const auto [entry,exit]=insertion->ports;
                    tail={ContinueRun(tail.heading,StepHeading(entry,exit)),0};
                } else tail={};
                head.singleHeading=head.allOffsets=false;
                history={};
                rememberOpening=false;
                firstAccessArc=selected.size();
                continue;
            }
            auto failure=attempt(i,i+1);
            if (!failure) continue;
            // The turn or its leading run can need space on both sides of
            // the same gate. Solve the two neighboring arcs in one draft.
            if (const auto next=moveJoint(i,i+1,i+1+nearbyJoints,&*failure)) {
                work.joinedWindows.emplace_back(id_,gates[i].exit.cell);
                i=*next-1;
                continue;
            }
            const auto boundary=firstAccessArc;
            if (selected.size()<=boundary || selected.back().next!=i) {
                if (const auto next=exchangeWindow(i,i+1,*failure,moveJoint)) {
                    i=*next-1;
                    continue;
                }
                throw *failure;
            }
            auto unwind=selected.size()-1;
            auto earliest=std::max(boundary,selected.size()-std::min(selected.size(),nearbyJoints));
            if (failure->macroPiece && *failure->macroPiece>=selected[boundary].firstPiece) {
                while (earliest>boundary && *failure->macroPiece<selected[earliest].firstPiece) --earliest;
                unwind=earliest;
            }
            for (const auto& contact : std::span(failure->contacts).first(failure->primary)) {
                const auto blocker=contact.piece;
                if (blocker<selected[earliest].firstPiece) continue;
                while (unwind>earliest && blocker<selected[unwind].firstPiece) --unwind;
            }
            const auto checkpoint=selected[unwind];
            rewind(unwind,checkpoint.firstPiece);
            tail=checkpoint.tail;
            head=checkpoint.head;
            history=checkpoint.history;
            opening.resize(checkpoint.openingSize);
            auto joinFailure=attempt(checkpoint.start,i+1);
            if (joinFailure) {
                if (const auto next=moveJoint(checkpoint.start,i+1,i+1+nearbyJoints,&*joinFailure)) i=*next-1;
                else if (const auto exchanged=exchangeWindow(checkpoint.start,i+1,*joinFailure,moveJoint)) {
                    i=*exchanged-1;
                    continue;
                } else throw *joinFailure;
            }
            work.joinedWindows.emplace_back(id_,gates[checkpoint.start].exit.cell);
        }
    };
    const auto abandon=[&] {
        rewind(0,firstPiece);
        work.joinedWindows.resize(firstJoined);
        work.projectedArcs.resize(firstProjected);
        work.cornerMerges.resize(firstMerge);
        work.cornerBalance=inheritedCorners;
    };
    try { paveArcs(); }
    catch (ContourSolveFailure& error) {
        if (!hasExchange) abandon();
        else error.hasLocalExchange=true;
        throw;
    }
    for (const auto& arc : selected) if (!arc.projected.sweep.empty())
        work.projectedArcs.emplace_back(id_,arc.projected.edges.front().high);
    auto actual=currentRim(0).edges;
    const std::set<RimEdge> rim(actual.begin(),actual.end());
    const auto ownsFace=[&](Point at) {
        const auto index=ground.Index(at);
        return work.fixed.boundaryFrames[index] || (owners[index]!=NoBoundaryPiece && owners[index]>=firstPiece);
    };
    // The two-cell corner can replace the cap only where ordinary ground
    // supplies its elevation and every actual edge keeps a native face.
    WalkConnectivity::Changes capWalkBefore;
    const auto releaseCap=[&](const BoundaryPlacement& cap) {
        const auto& frames=rules.Shape(cap.shape).frames;
        if (frames.size()!=1) return false;
        const auto& frame=frames.front();
        const auto at=cap.origin+frame.offset;
        if (!ground.Contains(at)) return false;
        const auto side=NearestArcSide(actual,at);
        if (!side || Fill()[*side].level!=cap.datum+frame.elevation) return false;
        for (int direction=0; direction<4; ++direction) {
            const auto peer=at+Direction[direction];
            if (rim.contains({at,direction}) && (!ground.Contains(peer) || !profile_->CoversEdge(false,ownsFace(peer)))) return false;
            if (rim.contains({peer,direction^2}) && (!ground.Contains(peer) || !profile_->CoversEdge(ownsFace(peer),false))) return false;
        }
        if (work.walking) {
            WalkConnectivity::Changes proposed,previous;
            work.walking->AddGroundChange(proposed,at,profile_->SurfaceForSide(*course_,*side));
            if (work.walking->Accept(proposed,previous)) return false;
            capWalkBefore.merge(previous);
        }
        owners[ground.Index(at)]=NoBoundaryPiece;
        work.cornerMerges.emplace_back(id_,at);
        return true;
    };
    try { SelectBoundaryArt(rules,result,firstPiece,seed,releaseCap); }
    catch (ContourSolveFailure& error) {
        if (!hasExchange) {
            if (work.walking) work.walking->Undo(capWalkBefore);
            abandon();
        } else error.hasLocalExchange=true;
        throw;
    }
    course_->edges_=std::move(actual);
    collectRuns([&](PavedRun run,std::size_t,std::size_t,std::size_t) {
        work.pavedRuns.push_back(std::move(run));
    });
    for (auto* connection : ports_) if (connection->Through()) connection->cut=LocateFixedCurveCut(*course_,connection->ports);
    work.projectedArcs.emplace_back(id_,course_->edges_.front().high);
    work.cornerBalance=inheritedCorners;
    for (std::size_t i=firstPiece; i<result.size(); ++i) {
        work.CountCorner(result[i],1);
        work.IndexFootprint(result[i],i);
    }

}

static std::vector<BoundaryPlacement> SolveNativeBoundaries(const MapDomain& ground,std::vector<Contour>& contours,
    const CliffRules& rules,std::span<CurveConnection> connections,const TerrainDraft& draft,
    std::span<const CurveWave> styles,std::span<BoundaryFill> fills,
    std::uint32_t seed,
    const std::vector<bool>& surfaceLocks,std::vector<std::pair<std::size_t,Point>>& joinedWindows,
    std::vector<std::pair<std::size_t,Point>>& projectedArcs,std::vector<std::pair<std::size_t,Point>>& cornerMerges,
    std::span<const Contour> relief,std::span<const Contour> shores,WalkConnectivity& walking,
    std::vector<LocalWindowExchange>& exchanges,std::ostream* timings,int attempt)
{
    std::vector<BoundaryPlacement> result;
    std::vector<std::size_t> owners(draft.keyFrames.size(),NoBoundaryPiece);
    std::vector<std::vector<CurveConnection*>> keys(contours.size());
    for (auto& connection : connections) keys[connection.contour].push_back(&connection);
    std::vector<std::size_t> order(contours.size());
    std::iota(order.begin(),order.end(),std::size_t{0});
    std::stable_sort(order.begin(),order.end(),[&](std::size_t a,std::size_t b) { return contours[a].low>contours[b].low; });
    for (auto first=order.begin(); first!=order.end();) {
        const auto& course=contours[*first];
        const auto past=std::find_if(first,order.end(),[&](std::size_t id) {
            return contours[id].low!=course.low || ProfileFor(contours[id]).family!=ProfileFor(course).family;
        });
        // Fixed ports constrain where their curves can turn. Give those
        // curves room to leave the ports before free curves claim the area.
        const auto rank=[&](std::size_t id) {
            if (!keys[id].empty()) return 0;
            return IsDiscardableClosedLoop(contours[id]) ? 2 : 1;
        };
        std::ranges::stable_sort(first,past,{},rank);
        first=past;
    }
    // An uninterrupted silhouette can cross a fixed footprint. Settle
    // its shorter span first, so the longer arc can shape the entire
    // approach against real ports before its first window is sealed.
    std::vector<std::size_t> group(order.size());
    for (std::size_t i=0; i<order.size(); ++i) group[order[i]]=i;
    for (const auto& junction : draft.junctions) {
        if (!junction.shape->traceSockets) continue;
        const auto sockets=*junction.shape->traceSockets;
        const auto a=junction.bindings[sockets[0]].contour,b=junction.bindings[sockets[1]].contour;
        if (contours[a].low!=contours[b].low || group[a]==group[b]) continue;
        const auto first=std::min(group[a],group[b]),last=std::max(group[a],group[b]);
        std::ranges::replace(group,last,first);
    }
    // Keep the group at its earliest position. A later unconnected bank
    // needs the completed footprint to reserve its strip of flat beach.
    std::ranges::stable_sort(order,{},[&](std::size_t id) {
        return std::pair{group[id],contours[id].Edges().size()};
    });
    CurvePavingWork work{ground,rules,draft,owners,result,joinedWindows,projectedArcs,cornerMerges,{},connections};
    std::vector<FixedPortSeats> fixedPortSeats;
    for (const auto id : order) if (!keys[id].empty()) {
        const TerrainCurve curve(id,contours[id],ProfileFor(contours[id]),styles[id],rules.WaterTile(),keys[id]);
        curve.CollectFixedPortSeats(work,connections,fixedPortSeats);
    }
    ResolveSharedApproaches(fixedPortSeats);
    work.fixedPortSeats=fixedPortSeats;
    work.contours=contours;
    work.styles=styles;
    work.exchanges=&exchanges;
    if (walking.Active()) work.walking=&walking;
    work.ahead=order;
    for (; !work.ahead.empty(); work.ahead=work.ahead.subspan(1)) {
        const auto id=work.ahead.front();
        const auto started=std::chrono::steady_clock::now();
        const auto record=[&](std::string_view status) {
            if (timings) *timings << attempt << '\t' << id << '\t' << status << '\t'
                << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count() << std::endl;
        };
        const TerrainCurve curve(id,contours[id],ProfileFor(contours[id]),styles[id],rules.WaterTile(),keys[id]);
        const auto& reference=id<relief.size() ? relief[id] : shores[id-relief.size()];
        try {
            curve.Pave(work,seed,reference);
            record("done");
        }
        catch (ContourSolveFailure& error) {
            if (error.hasLocalExchange || !keys[id].empty()
                || !DiscardSmallLoop(ground,contours[id],surfaceLocks,work.walking,{draft.crossings,contours})) {
                record("blocked");
                error.settled=std::move(result);
                throw;
            }
            record("discarded-small-loop");
        }
        fills[id]=curve.Fill();
    }
    for (auto& connection : connections) if (connection.Through())
        connection.cut=LocateFixedCurveCut(contours[connection.contour],connection.ports);
    return result;
}

static void PlaceSolvedBoundaries(const MapDomain& ground,const CliffRules& rules,
    std::span<const BoundaryPlacement> placements,const TerrainDraft& draft,std::span<MapCell> cells)
{
    for (const auto& placement : placements) for (const auto& frame : rules.Shape(placement.shape).frames) {
        const Point at=placement.origin+frame.offset;
        if (!ground.Contains(at)) continue;
        const auto index=ground.Index(at);
        if (draft.Occupied(index,placement.datum+frame.elevation))
            throw std::runtime_error("boundary overlaps fixed terrain at "+Coordinate(at));
        auto& cell=cells[index];
        cell.tile=placement.tile;
        cell.subTile=frame.subTile;
        cell.elevation=static_cast<std::uint8_t>(placement.datum+frame.elevation);
        cell.slope=frame.slope;
    }
}

static void SaveBlockedMacroReach(const std::filesystem::path& stages,const NativeMacroReach& blocked,
    const MapDomain& domain,const CliffRules& rules,
    const TerrainDraft& fixed,const std::vector<BoundaryPlacement>& placements)
{
    std::ofstream trace(stages/"blocked-macro-reach.tsv");
    trace.exceptions(std::ios::failbit|std::ios::badbit);
    trace.precision(15);
    trace << "contour\tdatum\tlength\tfit\tx\ty\tpoint\tresidual\ttolerance\n";
    const auto write=[&](MapGenMacroTerrain::Point at,std::string_view point) {
        trace << blocked.contour << '\t' << blocked.datum << '\t' << blocked.measure.length << '\t'
            << (blocked.measure.circular ? "arc" : "line") << '\t' << at.first << '\t' << at.second << '\t' << point
            << '\t' << blocked.measure.residual << '\t' << blocked.measure.tolerance << '\n';
    };
    write(blocked.measure.measuredStart,"measure-start");
    for (const auto port : blocked.ports) write(port,"port");
    write(blocked.measure.measuredEnd,"measure-end");

    auto preview=fixed;
    PlaceSolvedBoundaries(domain,rules,placements,preview,preview.cells);
    SaveMapState(stages/"blocked-macro-reach.state",domain,preview.cells);
}

void TerrainGeneration::RecordNativeMates(MapDomain& domain,CurveId::Family family,const CliffRules& rules,
    std::span<const BoundaryPlacement> placements)
{
    std::vector<SocketJoin> contacts;
    const auto& layout=domain.fixtures.Obstacles();
    for (const auto& piece : placements) {
        const CurveId line{family,piece.contour};
        for (auto port : rules.Shape(piece.shape).ports) {
            const auto mate=At(port,piece.origin);
            if (auto socket=layout.Socket(line,mate)) contacts.push_back({line,*socket});
        }
    }
    domain.fixtures.CommitJoins(contacts);
}

std::vector<PathSection> TerrainGeneration::PavePaths(MapDomain& domain,const CliffRules& rules,const TerrainDraft& fixed,
    const PathGraph& paths,std::vector<MapCell>& cells,std::uint32_t seed,const std::filesystem::path& stages,
    std::size_t firstSection,std::string_view stage)
{
    const auto sections=paths.Sections().subspan(firstSection);
    std::vector<PathSection> paved;
    paved.reserve(sections.size());
    const CurveWave wave{0};
    std::vector<BoundaryPlacement> placed;
    std::vector<std::size_t> owners(cells.size(),NoBoundaryPiece);
    std::vector<std::pair<std::size_t,Point>> joined,projected,merged;
    CurvePavingWork work{domain,rules,fixed,owners,placed,joined,projected,merged};
    work.family=CurveId::Path;
    work.committed=cells;
    std::vector<CurveConnection> bindings;
    std::vector<TerrainCurve> curves;
    for (const auto& path : sections) {
        const auto& profile=path.Profile();
        curves.emplace_back(path.Id(),path.Level(),profile.family,profile.allowsRepeatedArt,wave);
        const auto& line=domain.Curves().at({CurveId::Path,path.Id()});
        for (const auto& link : line.links) bindings.push_back(link.arc);
    }
    std::vector<FixedPortSeats> seats;
    for (const auto& curve : curves) curve.CollectFixedPortSeats(work,bindings,seats);
    ResolveSharedApproaches(seats);
    work.fixedPortSeats=seats;
    work.stage=stage;
    std::ofstream log;
    if (!stages.empty()) {
        log.exceptions(std::ios::badbit|std::ios::failbit);
        log.open(stages/"native-selection.tsv");
        log<<"stage\tcurve\tsection\tevent\tx\ty\tfacing\torigin-x\torigin-y\tshape\treason"
              "\tblocked-x\tblocked-y\tfirst-piece\tpast-piece\n";
        work.trace=&log;
    }
    auto nextCurve=curves.begin();
    for (const auto& path : sections) {
        work.section=path.Id();
        const auto& curve=*nextCurve++;
        std::vector<GuideStation> stations;
        for (const auto point : path.Guide()) stations.push_back({point,{}});
        const auto first=placed.size();
        const BoundaryWindowCommit accept=[&](const NativeBoundaryChain& chain) {
            auto pieces=chain.Pieces();
            if (pieces.empty()) return false;
            if (path.Closed()) {
                const auto guide=path.Guide();
                const auto center=guide.front()+guide[guide.size()/2];
                int winding=0;
                auto previous=InterfacePoint(path.Entry());
                for (const auto& piece : pieces) ForNativeTrace(rules,piece,[&](Point at) {
                    winding+=WindingStep(previous,at,center);
                    previous=at;
                });
                if (std::abs(winding)!=1) return false;
            }
            std::vector<BoundaryPlacement> styled(pieces.begin(),pieces.end());
            if (AssignNativeArt(rules,styled,seed,curve.allowsRepeatedArt_)) return false;
            placed.insert(placed.end(),styled.begin(),styled.end());
            return true;
        };
        EditableArc edit{{},nullptr,accept};
        edit.excluded=path.Excluded();
        // This is a complete section. No provisional gate follows its last socket.
        edit.fixedExit=true;
        const std::array limits{path.Entry(),path.Exit()};
        edit.limits=limits;
        edit.open={path.Movable(0),path.Movable(1),path.Profile().lanes,path.Profile().directions};
        const auto selected=curve.SelectTiles(work,path.Entry(),Across(path.Exit()),stations,{},{},{},{},
            path.Closed(),false,path.Range(),edit,wave,seed,path.Profile().fit);
        if (!selected.failure.empty()) {
            auto message="native curve at "+Coordinate(path.Entry().cell)+": "+selected.failure;
            if (!selected.blockers.empty()) {
                const auto& hit=selected.blockers.front();
                message+=", section "+std::to_string(path.Id())+" blocked by section "
                    +std::to_string(hit.contour)+" at "+Coordinate(hit.cell);
            }
            throw std::runtime_error(message);
        }
        const std::array physical{selected.entry,Across(selected.path.back().next)};
        auto& section=paved.emplace_back(path.Section());
        for (int i=0; i<2; ++i) if (physical[i]!=section.ends[i].socket) {
            if (!path.Movable(i)) throw std::logic_error("displaced fixed path socket");
            section.ends[i]=PathEnd::AtBoundary(domain,physical[i],section.profile.lanes);
        }
        for (auto i=first; i<placed.size(); ++i) work.IndexFootprint(placed[i],i);
    }
    PlaceSolvedBoundaries(domain,rules,placed,fixed,cells);
    RecordNativeMates(domain,CurveId::Path,rules,placed);
    if (!stages.empty()) domain.fixtures.SaveLinks(stages,"roads");
    if (!stages.empty()) {
        std::ofstream bound(stages/"path-terminal-bindings.tsv");
        bound.exceptions(std::ios::badbit|std::ios::failbit);
        bound<<"section\tend\tmovable\tlanes\tplan-x\tplan-y\tplan-facing\tx\ty\tfacing\tcenter-x\tcenter-y\n";
        for (std::size_t k=0; k<paved.size(); ++k) for (int i=0; i<2; ++i) {
            const auto& path=sections[k];
            const auto plan=path.Ends()[i].socket;
            const auto& end=paved[k].ends[i];
            bound<<path.Id()<<'\t'<<i<<'\t'<<path.Movable(i)<<'\t'<<path.Profile().lanes
                <<'\t'<<plan.cell.x<<'\t'<<plan.cell.y<<'\t'<<plan.facing
                <<'\t'<<end.socket.cell.x<<'\t'<<end.socket.cell.y<<'\t'<<end.socket.facing
                <<'\t'<<end.terminal.x<<'\t'<<end.terminal.y<<'\n';
        }
        std::ofstream out(stages/"native-path.tsv"), line(stages/"path-centerline.tsv"), frames(stages/"path-owners.tsv");
        for (auto* file : {&out,&line,&frames}) file->exceptions(std::ios::badbit|std::ios::failbit);
        out<<"section\tpiece\tshape\torigin-x\torigin-y\tentry\ttile\n";
        line<<"section\tpiece\tx2\ty2\n";
        frames<<"section\tpiece\tx\ty\ttile\tsubtile\tterrain\n";
        for (std::size_t i=0; i<placed.size(); ++i) {
            const auto& piece=placed[i];
            const auto& shape=rules.Shape(piece.shape);
            out<<piece.contour<<'\t'<<i<<'\t'<<piece.shape<<'\t'<<piece.origin.x<<'\t'<<piece.origin.y<<'\t'
               <<piece.entry<<'\t'<<piece.tile<<'\n';
            const auto record=[&](Point at) { line<<piece.contour<<'\t'<<i<<'\t'<<at.x<<'\t'<<at.y<<'\n'; };
            if (!i || piece.contour!=placed[i-1].contour) record(InterfacePoint(At(shape.ports[piece.entry],piece.origin)));
            ForNativeTrace(rules,piece,record);
            for (const auto& frame : shape.frames) {
                const auto at=piece.origin+frame.offset;
                if (domain.Contains(at)) frames<<piece.contour<<'\t'<<i<<'\t'<<at.x<<'\t'<<at.y
                    <<'\t'<<piece.tile<<'\t'<<int(frame.subTile)<<'\t'<<int(frame.terrain)<<'\n';
            }
        }
    }
    return paved;
}

void TerrainGeneration::CheckRampLandings(const MapDomain& ground,const std::vector<MapCell>& cells,
    const std::vector<RampPlacement>& ramps,const CliffRules& rules)
{
    const auto isFlatLanding=[&](const MapCell& cell,int level,const PathFixture* passage) {
        if (cell.slope || cell.elevation!=level) return false;
        if ((cell.tile==0 || cell.tile==rules.BeachTile()) && !cell.subTile) return true;
        const auto* shape=rules.DecodeShape(cell.tile);
        return passage && shape && shape->family==passage->ports[0].family;
    };
    for (const auto& ramp : ramps) {
        const Point upper=ramp.origin+ramp.shape->upperLanding;
        const Point lower=ramp.origin+ramp.shape->lowerLanding;
        const auto& top=cells[ground.Index(upper)];
        const auto& foot=cells[ground.Index(lower)];
        const auto* passage=ramp.shape->passage ? &*ramp.shape->passage : nullptr;
        for (const auto& [offset,level] : ramp.shape->treadClearance)
            if (passage && !isFlatLanding(cells[ground.Index(ramp.origin+offset)],ramp.datum+level,passage))
                throw std::runtime_error("incomplete flat landing row at "+Coordinate(ramp.origin+offset));
        if (!isFlatLanding(top,ramp.datum+4,passage) || !isFlatLanding(foot,ramp.datum,passage))
            throw std::runtime_error("ramp landing at "+Coordinate(upper)+" tile "+std::to_string(top.tile)
                +" height "+std::to_string(top.elevation)+" or at "+Coordinate(lower)
                +" tile "+std::to_string(foot.tile)+" height "+std::to_string(foot.elevation));
        const auto checkEdge=[&](Point a,Point b) {
            const auto next=std::ranges::find(Direction,b-a);
            const int dir=static_cast<int>(next-Direction.begin());
            const auto& first=cells[ground.Index(a)];
            const auto& second=cells[ground.Index(b)];
            if (next==Direction.end() || RampEdge(first.elevation,first.slope,dir)
                != RampEdge(second.elevation,second.slope,dir^2))
                throw std::runtime_error("ramp has no continuous native grade at "+Coordinate(a));
        };
        if (passage) {
            const auto down=Direction[ramp.outward];
            for (const auto& frame : passage->frames) {
                const auto at=ramp.origin+frame.offset;
                const auto& actual=cells[ground.Index(at)];
                if (actual.tile!=passage->tile || actual.subTile!=frame.subTile || actual.slope!=frame.slope
                    || actual.elevation!=ramp.datum+frame.elevation)
                    throw std::runtime_error("incomplete native tread at "+Coordinate(at));
                checkEdge(at,at+down);
                if (frame.elevation+1==passage->ports.back().elevation) checkEdge(at-down,at);
            }
        } else {
            const auto route=RampWalk(ramp);
            for (std::size_t i=1; i<route.size(); ++i) checkEdge(route[i-1],route[i]);
        }
    }
}

namespace
{
struct BoundaryPavingDraft {
    HeightField surface;
    std::vector<Contour> contours;
    std::vector<RampPlacement> ramps;
    std::vector<WaterBridgePlacement> bridges;
    CurveRegionValues wet;
    std::vector<CurveWaveReport> wave;
};
}

CurveWaveReport TerrainCurve::PrepareCourse(HeightField& surface,const std::vector<bool>& locked,
    CurveRegionValues* wet,std::uint32_t seed,WalkConnectivity* walking,CurveCrossings crossings)
{
    const auto guide=course_->edges_;
    ContourEditor editor(surface,*course_,locked,wet,walking,crossings);
    const auto sections=editor.ShapeRuns(wave_,seed);
    std::vector<int> offsets;
    std::map<Point,bool> permitted;
    const auto withinWave=[&](const RimEdge& edge) {
        const auto at=edge.Start();
        auto [known,added]=permitted.try_emplace(at,false);
        if (!added) return known->second;
        if (offsets.empty()) {
            offsets.reserve(guide.size());
            for (const auto& original : guide) offsets.push_back(profile_->curve.StyleOffset(wave_.At(original.high)));
        }
        for (std::size_t i=0; i<guide.size(); ++i) {
            const auto delta=guide[i].Start()-at;
            if (std::abs(delta.x)+std::abs(delta.y)>offsets[i]) continue;
            known->second=true;
            break;
        }
        return known->second;
    };
    editor.ShapeMacroGuide(seed,withinWave);
    return {wave_.strength,sections.bent,sections.complex};
}

namespace
{
constexpr double RiverWaveMultiplier(int width)
{
    return std::lerp(.1,.5,(std::clamp(width,1,10)-1)/9.);
}

static_assert(RiverWaveMultiplier(1)==.1 && RiverWaveMultiplier(10)==.5 && RiverWaveMultiplier(11)==.5);

std::vector<CurveWave> MakePavingWaves(std::size_t dryCount,const WaterPlan& water,int strength)
{
    constexpr double shoreGain=1.30;
    constexpr double basinMultiplier=2./3.;
    std::size_t shoreLength=0;
    for (const auto& shore : water.shores) shoreLength+=shore.Edges().size();
    // Allow the native projection some headroom if the confirmed region is
    // already near the upper end of the water budget. Start with the same
    // locked guides and distribute the correction across their actual banks.
    const int excess=std::max(0,water.area-water.target-water.target/40);
    const double recede=shoreLength ? std::min(1./3.,static_cast<double>(excess)/shoreLength)*strength/100. : 0.;
    std::vector<CurveWave> waves(dryCount,CurveWave{strength,1.,0,{}});
    for (const auto& shore : water.shores) {
        if (shore.heightStep) { waves.push_back({strength,1.,0,{}}); continue; }
        const auto& region=water.regions[shore.waterRegion-1];
        const bool river=region.kind==WaterKind::River && !region.containsLake;
        CurveWave wave{strength,shoreGain*(river ? RiverWaveMultiplier(10) : basinMultiplier),river ? 0 : 4,{},.12,
            static_cast<int>(std::lround(recede*shore.Edges().size()))};
        wave.samples.reserve(region.bankWidths.size());
        for (const auto& sample : region.bankWidths)
            wave.samples.push_back({sample.at,shoreGain*RiverWaveMultiplier(sample.width)});
        waves.push_back(std::move(wave));
    }
    return waves;
}

void ProtectCurveCut(const MapDomain& domain,const Contour& contour,CurveCut cut,std::vector<bool>& locked)
{
    const auto& rim=contour.Edges();
    for (int i=cut.first; i<=cut.last; ++i) {
        const auto& edge=rim[i%rim.size()];
        for (const auto at : {edge.high,edge.Low()}) if (domain.Contains(at)) locked[domain.Index(at)]=true;
    }
}

BoundaryPavingDraft DraftPavingBoundaries(const HeightField& ground,const std::vector<Contour>& guides,const RampPlan& plan,
    const WaterPlan& water,std::span<const WaterBridgePlacement> bridges,CurveRegionValues wet,
    const CliffRules& rules,const TerrainDraft& fixed,const std::vector<bool>& shoreLocks,
    std::span<const CurveWave> styles,std::uint32_t seed,WalkConnectivity* walking)
{
    auto surface=ground;
    // These courses are candidates inside first paving. The confirmed
    // guides remain the reference for port ownership and replay.
    auto actual=guides;
    std::vector<bool> locked(fixed.keyFrames.size());
    ground.ProtectFootprints(FixtureId::Ramp,locked);
    for (std::size_t i=0; i<locked.size(); ++i)
        if (fixed.HoldsSurface(i)) locked[i]=true;
    for (const auto& ramp : plan.ramps)
        ProtectCurveCut(ground,guides[ramp.contour],RampConnection(ramp).cut,locked);
    for (const auto& piece : fixed.through) {
        const auto& c=piece.arc.connection;
        if (c.contour<guides.size()) ProtectCurveCut(ground,guides[c.contour],c.cut,locked);
    }
    std::vector<CurveWaveReport> appliedWave;
    // Keep neighboring native approaches available while proposing wave
    // geometry. The reservation follows every adopted working curve.
    constexpr int nativeApproach=2;
    std::vector<int> approaches(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    const auto reserveApproach=[&](const Contour& contour,int delta) {
        for (const auto& edge : contour.Edges()) for (const auto face : {edge.high,edge.Low()}) {
            for (int dy=-nativeApproach; dy<=nativeApproach; ++dy) for (int dx=-nativeApproach; dx<=nativeApproach; ++dx) {
                if (std::abs(dx)+std::abs(dy)>nativeApproach) continue;
                const auto at=face+Point{dx,dy};
                if (surface.Contains(at)) approaches[surface.Index(at)]+=delta;
            }
        }
    };
    for (const auto& contour : actual) reserveApproach(contour,1);
    for (const auto& shore : water.shores) reserveApproach(shore,1);
    const auto draftCurve=[&](Contour& contour,const std::vector<bool>& protection,std::size_t id) {
        reserveApproach(contour,-1);
        auto lockedForWave=protection;
        lockedForWave.resize(approaches.size());
        for (std::size_t cell=0; cell<approaches.size(); ++cell) if (approaches[cell]) lockedForWave[cell]=true;
        TerrainCurve curve(id,contour,ProfileFor(contour),styles[id],rules.WaterTile());
        appliedWave.push_back(curve.PrepareCourse(surface,lockedForWave,&wet,
            Variation(contour.Edges().front().high,seed),walking,{fixed.crossings,actual}));
        reserveApproach(contour,1);
    };
    for (std::size_t id=0; id<actual.size(); ++id) draftCurve(actual[id],locked,id);
    auto planned=plan.ramps;
    std::vector<FixedBoundaryPiece> through(fixed.through.begin(),fixed.through.end());
    auto shoreStyleLocks=shoreLocks;
    for (const auto& piece : through) {
        const auto& c=piece.arc.connection;
        if (c.contour>=guides.size()) ProtectCurveCut(ground,water.shores[c.contour-guides.size()],c.cut,shoreStyleLocks);
    }
    for (const auto& bridge : bridges) for (const auto& bank : bridge.banks)
        ProtectCurveCut(ground,water.shores[bank.contour],bank.cut,shoreStyleLocks);
    if (!water.shores.empty()) {
        // Keep the adjacent native footprint available when a later curve
        // reshapes the same working surface.
        for (const auto& contour : actual) if (std::ranges::any_of(water.shores,[&](const Contour& shore) { return shore.low==contour.low; }))
            for (const auto& edge : contour.Edges()) {
                const auto normal=Direction[edge.outward];
                for (int step=-2; step<=CliffPortApproach; ++step) {
                    const auto at=edge.high+Point{normal.x*step,normal.y*step};
                    if (surface.Contains(at)) shoreStyleLocks[surface.Index(at)]=true;
                }
            }
    }
    actual.insert(actual.end(),water.shores.begin(),water.shores.end());
    for (auto id=guides.size(); id<actual.size(); ++id) draftCurve(actual[id],shoreStyleLocks,id);
    BindRampPorts(guides,std::span(actual).first(guides.size()),planned,through,
        water.shores,std::span(actual).subspan(guides.size()));
    std::vector<WaterBridgePlacement> fixedBridges(bridges.begin(),bridges.end());
    std::vector<CurveConnection> bridgeCuts;
    bridgeCuts.reserve(2*bridges.size());
    for (const auto& bridge : bridges) bridgeCuts.insert(bridgeCuts.end(),bridge.banks.begin(),bridge.banks.end());
    BindCurveConnections(water.shores,std::span(actual).subspan(guides.size()),bridgeCuts);
    for (std::size_t i=0; i<bridgeCuts.size(); ++i) {
        auto& cut=bridgeCuts[i];
        cut.contour+=guides.size();
        fixedBridges[i/2].banks[i%2]=cut;
    }
    auto clearanceLocks=shoreLocks;
    surface.ProtectFootprints(FixtureId::Ramp,clearanceLocks);
    const auto protectCut=[&](const CurveConnection& connection) {
        ProtectCurveCut(surface,actual[connection.contour],connection.cut,clearanceLocks);
    };
    for (const auto& ramp : planned) protectCut(RampConnection(ramp));
    for (const auto& piece : through) protectCut(piece.arc.connection);
    for (const auto& bridge : fixedBridges) for (const auto& bank : bridge.banks) protectCut(bank);
    SpaceFacingCurves(surface,actual,clearanceLocks,wet,walking,{fixed.crossings,actual});
    for (auto& ramp : planned) {
        const auto connection=RampConnection(ramp);
        const auto cut=LocateFixedCurveCut(actual[ramp.contour],connection.ports);
        ramp.first=cut.first;
        ramp.last=cut.last;
    }
    for (auto& bridge : fixedBridges) for (auto& bank : bridge.banks)
        bank.cut=LocateFixedCurveCut(actual[bank.contour],bank.ports);
    return {std::move(surface),std::move(actual),{planned.begin(),planned.end()},std::move(fixedBridges),
        std::move(wet),std::move(appliedWave)};
}
}

namespace
{
std::vector<bool> ShoreLocks(const MapDomain& ground,const TerrainDraft& fixed,const WaterPlan& water,
    const CurveRegionValues& wet)
{
    auto shoreLocks=fixed.keyFrames;
    for (auto p : water.anchors) if (ground.Contains(p)) shoreLocks[ground.Index(p)]=true;
    for (std::size_t i=0; i<shoreLocks.size(); ++i) shoreLocks[i]=shoreLocks[i] || fixed.clearLandings[i];
    if (!wet.empty()) ProtectWaterEndpoints(ground,water,shoreLocks);
    return shoreLocks;
}

// Cuts move with a draft course. Only their source stations can change.
// Resolve the result by owner and socket, independent of enumeration order.
struct PavingCuts {
    std::vector<CurveConnection> active;
    const FixtureLayout& layout;
    std::vector<std::size_t> offsets;

    PavingCuts(const MapDomain& map,std::span<const Contour> actual) : layout(map.fixtures) {
        for (std::size_t id=0; id<actual.size(); ++id) {
            const auto& line=map.Curves().at({CurveId::Boundary,id});
            offsets.push_back(active.size());
            for (const auto& link : line.links) {
                auto& arc=active.emplace_back(link.arc);
                if (arc.Through()) arc.cut=LocateFixedCurveCut(actual[id],arc.ports);
            }
        }
    }
    const CurveConnection& At(FixtureId id,std::size_t port=0) const {
        const auto& tip=layout.Items().at(id).ports.at({CurveId::Boundary,port});
        return active.at(offsets.at(tip.curve.index)+tip.binding);
    }
};
}

TerrainGeneration::NativePaving TerrainGeneration::SolveContours(const HeightField& ground,const std::vector<Contour>& guides,const CliffRules& rules,
    const RampPlan& plan,std::span<const WaterBridgePlacement> bridges,const TerrainDraft& staged,
    const WaterPlan& water,const CurveRegionValues& wet,int wave,std::uint32_t seed,
    const std::filesystem::path& stages)
{
    const MapDomain domain=ground;
    const auto styles=MakePavingWaves(guides.size(),water,wave);
    std::string failure;
    std::ofstream retryLog,timings,curveTimings;
    if (!stages.empty()) {
        retryLog.exceptions(std::ios::failbit|std::ios::badbit);
        retryLog.open(stages/"paving-retries.tsv");
        retryLog << "attempt\tcontour\tlocation\taction\treason\n" << std::flush;
        timings.exceptions(std::ios::failbit|std::ios::badbit);
        timings.open(stages/"paving-timings.tsv");
        timings << "attempt\tphase\tmilliseconds\n";
        curveTimings.exceptions(std::ios::failbit|std::ios::badbit);
        curveTimings.open(stages/"native-curve-timings.tsv");
        curveTimings << "attempt\tcontour\tstatus\tmilliseconds\n";
    }
    const auto recordRetry=[&](int attempt,std::string_view action,std::string_view reason,
        std::optional<std::size_t> contour={},std::optional<Point> at={}) {
        if (!retryLog.is_open()) return;
        retryLog << attempt << '\t' << (contour ? std::to_string(*contour) : "") << '\t'
            << (at ? Coordinate(*at) : "") << '\t' << action << '\t' << reason << '\n' << std::flush;
    };
    const auto& fixed=staged;
    const auto shoreLocks=ShoreLocks(domain,fixed,water,wet);
    std::optional<BoundaryPavingDraft> candidate;
    std::vector<LocalWindowExchange> exchanges;
    const auto saveExchanges=[&] {
        if (stages.empty() || exchanges.empty()) return;
        std::ofstream evidence(stages/"paving-local-exchanges.tsv");
        evidence << "active\tneighbor\tentry\texit\twithdrawn\trestored\toutcome\tdepth\tordinary\tlimit\tsource-edges\tprojected-edges\tcommitted\tpending\n";
        for (const auto& edit : exchanges)
            evidence << edit.active << '\t' << edit.neighbor << '\t' << Coordinate(edit.entry) << '\t'
                << Coordinate(edit.exit) << '\t' << edit.withdrawn << '\t' << edit.restored << '\t' << edit.outcome
                << '\t' << edit.depth << '\t' << edit.ordinary << '\t' << edit.limit << '\t' << edit.source
                << '\t' << edit.projected << '\t' << edit.committed << '\t' << edit.pending << '\n';
    };
    constexpr int attempt=0;
    auto phaseStarted=std::chrono::steady_clock::now();
    auto phase="shape-curves";
    const auto nextPhase=[&](const char* name) {
        if (!timings.is_open()) return;
        const auto now=std::chrono::steady_clock::now();
        timings << attempt << '\t' << phase << '\t'
            << std::chrono::duration<double,std::milli>(now-phaseStarted).count() << std::endl;
        phase=name;
        phaseStarted=now;
    };
    try {
        const std::vector<RampPlacement> walkingRamps(plan.ramps.begin(),plan.ramps.end());
        WalkConnectivity walking(ground,wet,fixed,walkingRamps,bridges);
        candidate.emplace(DraftPavingBoundaries(ground,guides,plan,water,bridges,wet,rules,fixed,shoreLocks,styles,
            seed,walking.Active() ? &walking : nullptr));
        nextPhase("select-native-tiles");
        auto& [draftSurface,actual,ramps,workingBridges,workingWet,appliedWave]=*candidate;
        if (!stages.empty()) {
            SaveContours(stages/"paving-draft-contours.txt",actual);
            if (!ramps.empty()) SaveRamps(stages/"paving-draft-ramps.txt",ramps);
        }
        std::vector<std::pair<std::size_t,Point>> joinedWindows;
        std::vector<std::pair<std::size_t,Point>> projectedArcs;
        std::vector<std::pair<std::size_t,Point>> cornerMerges;
        auto surfaceLocks=shoreLocks;
        domain.ProtectFootprints(FixtureId::Ramp,surfaceLocks);
        std::vector<BoundaryFill> fills(actual.size());
        PavingCuts cuts(domain,actual);
        auto& connections=cuts.active;
        auto placements=SolveNativeBoundaries(domain,actual,rules,connections,fixed,styles,fills,seed,
            surfaceLocks,joinedWindows,projectedArcs,cornerMerges,guides,water.shores,walking,exchanges,
            curveTimings.is_open() ? &curveTimings : nullptr,attempt);
        saveExchanges();
        for (std::size_t i=0; i<ramps.size(); ++i) {
            const auto cut=cuts.At({FixtureId::Ramp,i}).cut;
            ramps[i].first=cut.first;
            ramps[i].last=cut.last;
        }
        for (std::size_t i=0; i<workingBridges.size(); ++i) for (std::size_t bank : {0u,1u})
            workingBridges[i].banks[bank]=cuts.At({FixtureId::WaterBridge,i},2*bank);
        nextPhase("fit-native-windows");
        for (const auto& [id,at] : joinedWindows)
            recordRetry(attempt,"joined-native-windows","joint native selection found a non-overlapping course",id,at);
        std::vector<std::pair<std::size_t,Point>> projectedWindows;
        std::vector<std::size_t> windowOwners;
            CurvePavingWork windows{domain,rules,fixed,windowOwners,placements,joinedWindows,
            projectedArcs,cornerMerges};
        const auto searchWindow=[&](std::span<const BoundaryPlacement> oldPieces,const BoundaryPlacement& anchor,
            const BoundaryWindowCommit& commit,const BoundaryFrameLookup& remaining) {
            for (const auto& connection : connections) {
                if (!connection.straightApproach || connection.contour!=anchor.contour) continue;
                for (const auto port : connection.ports)
                    if (std::ranges::any_of(oldPieces,[&](const BoundaryPlacement& piece) {
                        const auto& ports=rules.Shape(piece.shape).ports;
                        return std::ranges::any_of(ports,[&](CliffPort candidate) {
                            return At(candidate,piece.origin)==Across(port);
                        });
                    })) return false;
            }
            auto& course=actual[anchor.contour];
            const TerrainCurve curve(anchor.contour,course,ProfileFor(course),styles[anchor.contour],rules.WaterTile());
            if (!curve.TryWindow(windows,{oldPieces,&anchor,commit,remaining},seed)) return false;
            projectedWindows.emplace_back(anchor.contour,anchor.origin);
            return true;
        };
        std::vector<Point> requiredApron;
        for (const auto& bridge : workingBridges) for (const auto& bank : bridge.landings)
            requiredApron.insert(requiredApron.end(),bank.begin(),bank.end());
        FitBoundaryWindows(domain,rules,fixed,actual,placements,connections,requiredApron,seed,searchWindow,&walking);
        for (auto& bridge : workingBridges) for (auto& bank : bridge.banks)
            bank.cut=LocateFixedCurveCut(actual[bank.contour],bank.ports);
        nextPhase("scan-macro-reaches");
        const auto excesses=FindNativeMacroReach(rules,placements,0,false,false,{fixed.junctions,placements});
        if (!excesses.empty()) {
            const auto& excess=excesses.front();
            const auto& reach=excess.measure;
            failure="contour "+std::to_string(excess.contour)+" has a near-"
                +(reach.circular ? "arc" : "straight")+" reach of "+std::to_string(reach.length)
                +" cells from "+Coordinate(excess.start)+" to "+Coordinate(excess.end);
            recordRetry(attempt,"macro-reach-blocked",failure,excess.contour,excess.center);
            if (!stages.empty()) SaveBlockedMacroReach(stages,excess,domain,rules,fixed,placements);
            throw std::runtime_error(failure);
        }
        if (std::ranges::count_if(ramps,[](const RampPlacement& ramp) { return RampWidth(ramp)>VeryWideRampWidth; })
            >MaximumVeryWideRamps) throw std::runtime_error("paved ramp widths exceed the map quota");
        for (const auto& [id,at] : projectedWindows)
            recordRetry(attempt,"project-native-window","native chain accepted with its derived surface",id,at);
        for (const auto& [id,at] : projectedArcs)
            recordRetry(attempt,"project-native-arc","curve accepted with its derived region sides",id,at);
        for (const auto& [id,at] : cornerMerges)
            recordRetry(attempt,"merge-native-corner","two single-cell corners share a compatible double-cell template",id,at);
        for (std::size_t id=0; id<actual.size(); ++id) {
            const auto& source=id<guides.size() ? guides[id] : water.shores[id-guides.size()];
            const auto& style=styles[id];
            double minimum=1., maximum=0.;
            for (const auto& edge : source.Edges()) {
                const double multiplier=style.MultiplierAt(edge.high);
                minimum=std::min(minimum,multiplier);
                maximum=std::max(maximum,multiplier);
            }
            appliedWave[id].minimumMultiplier=source.Edges().empty() ? style.multiplier : minimum;
            appliedWave[id].maximumMultiplier=source.Edges().empty() ? style.multiplier : maximum;
        }
        if (!stages.empty()) {
            auto snapshot=fixed;
            PlaceSolvedBoundaries(domain,rules,placements,snapshot,snapshot.cells);
            SaveMapState(stages/"native-paving.state",domain,snapshot.cells);
            SaveContours(stages/"native-paving-contours.txt",actual);
        }
        nextPhase("done");
        if (!stages.empty() && !bridges.empty()) {
            std::ofstream evidence(stages/"bridge-walk-checks.tsv");
            walking.Report(evidence);
        }
        return {std::move(actual),std::move(placements),std::move(fills),std::move(ramps),std::move(workingBridges),
            std::move(appliedWave)};
    } catch (const ContourSolveFailure& error) {
        saveExchanges();
        nextPhase("failed");
        failure=error.what();
        recordRetry(attempt,"native-join-failed",failure,error.contour,error.location);
        if (!stages.empty() && !error.settled.empty()) {
            auto snapshot=fixed;
            PlaceSolvedBoundaries(domain,rules,error.settled,snapshot,snapshot.cells);
            SaveMapState(stages/"failed-native.state",domain,snapshot.cells);
        }
        if (!stages.empty() && !error.contacts.empty()) {
            std::ofstream blockers(stages/"paving-blockers.tsv");
            blockers << "contour\tx\ty\n";
            std::set<std::pair<std::size_t,Point>> unique;
            for (const auto& contact : error.contacts) unique.emplace(contact.contour,contact.cell);
            for (const auto& [id,at] : unique) blockers << id << '\t' << at.x << '\t' << at.y << '\n';
        }
    } catch (const std::runtime_error& error) {
        failure=error.what();
        recordRetry(attempt,"draft-failed",failure);
    }
    if (candidate && !stages.empty()) {
        SaveLevelView(stages/"failed-paving.state",candidate->surface);
        SaveContours(stages/"failed-paving-contours.txt",candidate->contours);
        if (!candidate->wet.empty()) SaveWaterSurface(stages/"failed-paving-water.tsv",candidate->surface,candidate->wet);
    }
    throw std::runtime_error(failure);
}

PavingPlan TerrainGeneration::CloseAndFillTerrain(const MapDomain& domain,int baseLevel,std::span<const int> waterLevels,
    const CliffRules& rules,const TerrainDraft& fixed,
    NativePaving paved,std::uint32_t seed,const std::filesystem::path& stages)
{
    auto& [actual,placements,fills,ramps,workingBridges,appliedWave]=paved;
    const auto nativeRegions=TraceNativeRegionBoundaries(domain,rules,actual,placements,fixed);
    const auto ordinary=actual.size();
    for (const auto& junction : fixed.junctions) for (const auto& seam : junction.seams) {
        const auto cell=[&](int level,int owner) {
            return BoundaryFillCell{level,owner,owner ? rules.WaterTile() : 0};
        };
        actual.emplace_back(seam.leftLevel,false,std::vector{seam.edge});
        fills.push_back({cell(seam.leftLevel,seam.leftWater),cell(seam.rightLevel,seam.rightWater)});
    }
    auto filled=FilledBoundarySurface::FillBoundarySurface(domain,baseLevel,actual,fills,nativeRegions,!waterLevels.empty());
    actual.erase(actual.begin()+ordinary,actual.end());
    const auto& surface=filled.ground;
    auto& solvedWet=filled.wet;
    if (!stages.empty()) {
        SaveLevelView(stages/"region-fill.state",surface);
        if (!solvedWet.empty()) SaveWaterSurface(stages/"region-fill-water.tsv",surface,solvedWet,{});
        std::ofstream boundaries(stages/"native-fill-boundaries.tsv");
        boundaries.exceptions(std::ios::failbit|std::ios::badbit);
        boundaries << "region\tcontour\tside\tring\tx\ty\toutward\n";
        for (std::size_t id=0; id<nativeRegions.size(); ++id) {
            const auto& region=nativeRegions[id];
            for (std::size_t ring=0; ring<region.rims.size(); ++ring)
                for (const auto& edge : region.rims[ring].Edges())
                    boundaries << id << '\t' << region.contour << '\t' << region.side << '\t' << ring << '\t'
                        << edge.high.x << '\t' << edge.high.y << '\t' << edge.outward << '\n';
        }
    }
    try { CheckWaterRegions(surface,waterLevels,solvedWet); }
    catch (const std::runtime_error&) {
        if (!stages.empty()) SaveWaterSurface(stages/"blocked-water-fill.tsv",surface,solvedWet,{});
        throw;
    }
    CheckSolution(surface,rules,actual,placements,ramps,workingBridges,solvedWet,fixed.junctions,fixed.through);
    auto completed=PaintFilledRegions(filled,fixed);
    PlaceFixedTerrain(fixed,completed.cells);
    PlaceSolvedBoundaries(surface,rules,placements,completed,completed.cells);
    auto beach=PaintShoreBeach(surface,rules,actual,placements,workingBridges,completed,seed);
    if (beach.blockedContour) {
        if (!stages.empty()) {
            SaveMapState(stages/"blocked-beach.state",surface,completed.cells);
            SaveBeachWidths(stages/"blocked-beach.tsv",beach.stations);
        }
        throw ContourSolveFailure(*beach.blockedContour,"shore contour "+std::to_string(*beach.blockedContour)
            +" has no room for a legal 1–2-cell beach sequence at "+Coordinate(*beach.blockedAt),beach.blockedAt);
    }
    CheckRampLandings(surface,completed.cells,ramps,rules);
    if (!stages.empty() && !solvedWet.empty())
        SaveWaterSurface(stages/"paved-water.tsv",surface,solvedWet,completed.cells);
    return {std::move(completed.cells),std::move(actual),std::move(ramps),std::move(workingBridges),
        std::move(placements),std::move(solvedWet),std::move(beach.stations),std::move(appliedWave)};
}
}
