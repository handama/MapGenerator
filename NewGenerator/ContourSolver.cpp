#include "ContourSolver.h"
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
    std::vector<std::size_t> occupyingPieces;
    std::vector<std::pair<std::size_t,Point>> blockedCells;
};

struct Gate {
    int station;
    CliffPort exit;
    bool fixedSpanAfter=false;
    bool straightMate=false;
    const CurveConnection* insertion=nullptr;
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
        gates.push_back({-1,start,false,initial.has_value()});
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
        gates.push_back({count-1,finish,false,terminal.has_value()});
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

struct RunState {
    HeadingRun heading;
    int offsets=0;

    bool Fits() const
    {
        return heading.length/2<=MaximumBoundaryDirectionLength && offsets<=MaximumShoreOffsetRun;
    }
};

template<class Add>
void FollowNativeTrace(const CliffShape& shape,int entry,Point origin,Add add)
{
    for (std::size_t i=1; i+1<shape.boundaryTrace.size(); ++i) {
        const auto& sample=shape.boundaryTrace[entry ? shape.boundaryTrace.size()-1-i : i];
        add(Point{2*origin.x,2*origin.y}+sample);
    }
    add(InterfacePoint(At(shape.ports[entry^1],origin)));
}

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
    bool fits=true;
    bool offset=false;

    NativeRun(const CliffShape& shape,int entry) : offset(shape.lateralOffset) {
        Point previous=InterfacePoint(shape.ports[entry]);
        FollowNativeTrace(shape,entry,{},[&](Point at) {
            const auto leg=StepHeading(previous,at);
            previous=at;
            if (!leg.length) return;
            start.Append({{leg,0},true,true});
            tail=ContinueRun(tail,leg);
            fits=fits && RunState{tail,0}.Fits();
        });
        start.run.offsets=offset;
        start.allOffsets=offset;
    }

    bool Append(RunState& run) const {
        const RunState joined{ContinueRun(run.heading,start.run.heading),offset ? run.offsets+1 : 0};
        if (!fits || !joined.Fits()) return false;
        run={start.singleHeading ? joined.heading : tail,joined.offsets};
        return true;
    }
};

bool AppendNativePiece(RunState& run,const CliffShape& shape,const BoundaryPlacement& piece)
{
    return NativeRun(shape,piece.entry).Append(run);
}

struct Step {
    Point origin;
    std::size_t shape;
    CliffPort next;
    RunState run;
    double cost;
    std::size_t order=0;
};

struct EditableArc {
    std::span<const BoundaryPlacement> oldPieces;
    const BoundaryPlacement* anchor;
    const BoundaryWindowCommit& commit;
    BoundaryFrameLookup remainingFrames{};
    bool straightEntry=false, straightExit=false;
    bool fixedExit=false;
};

struct PavedArcWindow {
    std::size_t contour;
    CliffPort entry, exit;
    RunState incoming, closing;
    ContourHistory history;
    std::vector<RimEdge> edges;
    bool straightEntry, straightExit, fixedExit;
};

struct ReconnectedArc {
    ProjectedArc arc;
    std::vector<BoundaryPlacement> pieces;
};

struct LocalWindowExchange {
    std::size_t active, neighbor;
    Point entry, exit;
    std::size_t withdrawn, restored;
    std::string outcome;
};

std::string Coordinate(Point at);

struct FixedPortSeats {
    CliffPort port;
    std::size_t contour;
    Point low, high;
    std::vector<std::vector<Point>> footprints;
    int sharedReach;

    FixedPortSeats(CliffPort mate,std::size_t owner,std::vector<std::vector<Point>> options,int reach)
        : port(mate),contour(owner),low(mate.cell),high(mate.cell),footprints(std::move(options)),sharedReach(reach) {
        for (const auto& footprint : footprints) for (const auto at : footprint) {
            low={std::min(low.x,at.x),std::min(low.y,at.y)};
            high={std::max(high.x,at.x),std::max(high.y,at.y)};
        }
    }
};

struct NativeSeat {
    CliffPort next;
    std::vector<Point> cells;
    const CliffShape* shape;
    int nearEnd;
};

bool StraightNativeMate(const CliffShape& shape)
{
    const auto& [a,b]=shape.ports;
    return !shape.lateralOffset && a.side==b.side && a.facing==(b.facing^2) && !shape.anchorPreference;
}

constexpr auto NoBoundaryPiece=static_cast<std::size_t>(-1);

struct CurveApproach {
    std::size_t contour=NoBoundaryPiece;
    int distance=std::numeric_limits<int>::max();
};

struct CurvePavingWork {
    const MapDomain domain;
    const CliffRules& catalog;
    const TerrainDraft& fixed;
    const std::vector<bool>& bankEdges;
    std::vector<bool>& cliffApron;
    std::vector<std::size_t>& owners;
    std::vector<BoundaryPlacement>& pieces;
    std::vector<std::pair<std::size_t,Point>>& joinedWindows;
    std::vector<std::pair<std::size_t,Point>>& projectedArcs;
    std::vector<std::pair<std::size_t,Point>>& cornerMerges;
    std::array<int,3> cornerBalance{};
    std::span<const CurveApproach> approaches{};
    std::span<const FixedPortSeats> fixedPortSeats{};
    WalkConnectivity* walking=nullptr;
    std::span<Contour> contours{};
    std::span<const CurveWave> styles{};
    std::vector<PavedArcWindow> settledWindows;
    std::vector<LocalWindowExchange>* exchanges=nullptr;
    std::span<const FixedPortSeats> withheldSeats{};

    const CurveApproach* OtherApproach(std::size_t index,std::size_t contour) const {
        if (approaches.empty()) return nullptr;
        const auto& approach=approaches[index];
        return approach.contour==NoBoundaryPiece || approach.contour==contour ? nullptr : &approach;
    }

    bool ReservedForOther(std::size_t index,std::size_t contour) const {
        // Only the adjoining native port cell is fixed. Farther along the
        // guide, the other port keeps its actual footprint alternatives.
        const auto* approach=OtherApproach(index,contour);
        return approach && !approach->distance;
    }

    void CountCorner(const BoundaryPlacement& piece,int delta) {
        const auto corner=catalog.Shape(piece.shape).corner;
        if (corner.pair) cornerBalance[corner.pair]+=corner.width==1 ? delta : -delta;
    }
};

void MarkExposedApron(CurvePavingWork& work,std::span<const BoundaryPlacement> pieces)
{
    if (work.cliffApron.empty()) return;
    for (const auto& piece : pieces) {
        if (!ProfileFor(work.contours[piece.contour]).keepsExposedFootClear) continue;
        const auto& shape=work.catalog.Shape(piece.shape);
        const auto apron=FrontApron(shape);
        for (const auto& frame : shape.frames) for (int side=0; side<4; ++side) {
            if (frame.elevation && !(apron&(1u<<side))) continue;
            const auto at=piece.origin+frame.offset+Direction[side];
            if (work.domain.Contains(at)) work.cliffApron[work.domain.Index(at)]=true;
        }
    }
}

}

class TerrainCurve final {
public:
    TerrainCurve(std::size_t id,Contour& course,const BoundaryProfile& profile,const CurveWave& wave,int waterTile,
        std::span<CurveConnection* const> ports={})
        : id_(id),course_(course),profile_(profile),wave_(wave),ports_(ports),fill_(profile.MakeFill(course,waterTile)) {}

    CurveWaveReport PrepareCourse(HeightField& surface,const std::vector<bool>& locked,
        CurveRegionValues* wet,std::uint32_t seed,WalkConnectivity* walking);
    void Pave(CurvePavingWork& work,std::uint32_t seed,const Contour& reference) const;
    bool TryWindow(const CurvePavingWork& work,const EditableArc& edit,std::uint32_t seed) const;
    void CollectFixedPortSeats(const CurvePavingWork& work,std::span<const CurveConnection> connections,
        std::vector<FixedPortSeats>& seats) const;
    const BoundaryFill& Fill() const { return fill_; }

private:
    struct Selection {
        std::vector<Step> path;
        CliffPort entry{};
        RunState tail;
        CourseStart head;
        std::string failure;
        std::optional<Point> uncovered;
        std::vector<std::pair<std::size_t,Point>> blockers;
    };

    Selection SelectTiles(const CurvePavingWork& work,CliffPort start,CliffPort goal,std::span<const RimEdge> guide,RunState incoming,
        RunState closing,const ContourHistory& history,std::span<const Point> opening,
        bool wholeRing,bool keepsSeamOpen,int apron,const EditableArc& edit,const CurveWave& wave,std::uint32_t seed) const;
    std::optional<BoundaryPlacement> MergeNativePieces(const CliffRules& rules,
        const BoundaryPlacement& a,const BoundaryPlacement& b,const BoundaryPlacement* cap=nullptr) const;
    void SelectBoundaryArt(const CliffRules& rules,std::vector<BoundaryPlacement>& pieces,std::size_t first,std::uint32_t seed,
        const std::function<bool(const BoundaryPlacement&)>& releaseCap={}) const;
    std::optional<ProjectedArc> ProjectArc(const CurvePavingWork& work,std::span<const RimEdge> original,
        std::span<const RimEdge> guide,const NativeBoundaryChain& chain,const std::set<Point>& retained) const;
    std::optional<ReconnectedArc> ReconnectWindow(CurvePavingWork& work,const PavedArcWindow& window,
        std::size_t first,std::size_t past,bool activeCourse,std::uint32_t seed,std::string& failure) const;
    bool FitsNativeFootprint(const CurvePavingWork& work,const CliffFrame& frame,Point at,unsigned frontApron,
        const BoundaryFrameLookup& remaining={}) const;
    std::vector<NativeSeat> NativeSeatFootprints(const CurvePavingWork& work,CliffPort port,bool entering,
        bool straight=false) const;

    std::size_t id_;
    Contour& course_;
    const BoundaryProfile& profile_;
    const CurveWave& wave_;
    std::span<CurveConnection* const> ports_;
    BoundaryFill fill_;
};

bool TerrainCurve::FitsNativeFootprint(const CurvePavingWork& work,const CliffFrame& frame,Point at,unsigned frontApron,
    const BoundaryFrameLookup& remaining) const
{
    const auto& ground=work.domain;
    const auto index=ground.Index(at);
    if (work.fixed.keyFrames[index] || work.fixed.clearLandings[index]) return false;
    if (work.ReservedForOther(index,id_)) return false;
    if (profile_.needsFlatApron && !HasFlatApron(ground,work.catalog,work.fixed,at,course_.low+frame.elevation)) return false;
    const int required=profile_.FrameSide(frame);
    if (profile_.needsFlatApron && required==BoundaryProfile::RightLayer) for (const auto direction : Direction) {
        const auto land=at+direction;
        if (!ground.Contains(land)) continue;
        if (remaining) {
            const auto neighbor=remaining(land);
            if (neighbor.frame && neighbor.family!=profile_.family) return false;
        } else if (!work.owners.empty()) {
            const auto neighbor=work.owners[ground.Index(land)];
            if (neighbor!=NoBoundaryPiece && work.catalog.Shape(work.pieces[neighbor].shape).family!=profile_.family) return false;
        }
    }
    const auto& clearance=profile_.keepsExposedFootClear ? work.bankEdges : work.cliffApron;
    if (!clearance.empty()) {
        if (profile_.keepsExposedFootClear) for (int side=0; side<4; ++side) {
            if (frame.elevation && !(frontApron&(1u<<side))) continue;
            const auto near=at+Direction[side];
            if (ground.Contains(near) && clearance[ground.Index(near)]) return false;
        } else if (required==BoundaryProfile::RightLayer && clearance[index]) return false;
    }
    return true;
}

std::vector<NativeSeat> TerrainCurve::NativeSeatFootprints(const CurvePavingWork& work,CliffPort port,bool entering,
    bool straight) const
{
    std::vector<NativeSeat> seats;
    const auto& catalog=work.catalog;
    const auto& ground=work.domain;
    const auto& turns=entering ? catalog.Entering(port,profile_.family) : catalog.Leaving(port,profile_.family);
    for (const auto& turn : turns) {
        const auto& shape=catalog.Shape(turn.shape);
        if (straight && !StraightNativeMate(shape)) continue;
        const int nearEnd=entering ? turn.entry : turn.entry^1;
        const auto origin=port.cell-shape.ports[nearEnd].cell;
        std::vector<Point> cells;
        const auto apron=profile_.keepsExposedFootClear ? FrontApron(shape) : 0;
        for (const auto& frame : shape.frames) {
            const auto at=origin+frame.offset;
            if (!ground.Contains(at)) break;
            const auto index=ground.Index(at);
            if (work.owners[index]!=NoBoundaryPiece) break;
            if (!FitsNativeFootprint(work,frame,at,apron)) break;
            cells.push_back(at);
        }
        if (cells.size()!=shape.frames.size()) continue;
        const auto next=Across(At(shape.ports[nearEnd^1],origin));
        seats.push_back({next,std::move(cells),&shape,nearEnd});
    }
    return seats;
}

void TerrainCurve::CollectFixedPortSeats(const CurvePavingWork& work,std::span<const CurveConnection> connections,
    std::vector<FixedPortSeats>& seats) const
{
    for (const auto* connection : ports_) for (int end=0; end<2; ++end) {
        if (!connection->Uses(end)) continue;
        const auto port=Across(connection->ports[end]);
        const bool straight=connection->straightApproach>0;
        const auto distance=[&](Point at) { return std::abs(at.x-port.cell.x)+std::abs(at.y-port.cell.y); };
        const int sharedReach=std::max(connection->approach,connection->straightApproach)+2;
        const bool sharedApproach=std::ranges::any_of(connections,[&](const CurveConnection& other) {
            return other.contour!=id_ && std::ranges::any_of(other.ports,[&](CliffPort peer) {
                return distance(Across(peer).cell)<=sharedReach;
            });
        });
        std::vector<std::vector<Point>> footprints, extended, terminalSeats;
        RunState through;
        if (straight && connection->Through()) {
            through.heading=StepHeading(connection->ports[end^1],connection->ports[end]);
            through.heading.length+=MinimumStraightMateLength;
        } else if (!connection->Through()) through.heading=TerminalRun(work.fixed,id_,connection->ports[end]);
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
                if (work.fixed.keyFrames[work.domain.Index(entry.cell)]) return;
                extended.emplace_back(cells).push_back(entry.cell);
                return;
            }
            if (depth>sharedReach) return;
            for (const auto& part : NativeSeatFootprints(work,entry,end==1)) {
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
        for (const auto& first : NativeSeatFootprints(work,port,end==1,straight)) {
            auto head=through;
            if (!NativeRun(*first.shape,first.nearEnd).Append(head)) continue;
            const auto next=first.next.cell;
            if (!work.domain.Contains(next) || work.fixed.keyFrames[work.domain.Index(next)]) {
                footprints.push_back(first.cells);
                continue;
            }
            for (const auto& second : NativeSeatFootprints(work,first.next,end==1)) {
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
        if (!extended.empty()) footprints=std::move(extended);
        seats.emplace_back(port,id_,std::move(footprints),sharedApproach ? sharedReach : 0);
    }
}

TerrainCurve::Selection TerrainCurve::SelectTiles(const CurvePavingWork& work,CliffPort start,CliffPort goal,
    std::span<const RimEdge> guide,RunState incoming,
    RunState closing,const ContourHistory& history,std::span<const Point> opening,
    bool wholeRing,bool keepsSeamOpen,int apron,const EditableArc& edit,const CurveWave& wave,std::uint32_t seed) const
{
    const auto& ground=work.domain;
    const auto& catalog=work.catalog;
    const auto& owners=work.owners;
    const auto& clearLandings=work.fixed.clearLandings;
    const auto& bankClearance=profile_.keepsExposedFootClear ? work.bankEdges : work.cliffApron;
    const auto* anchor=edit.anchor;
    const bool openEntry=!anchor && !ground.Contains(Across(start).cell);
    const bool openExit=!anchor && !ground.Contains(goal.cell);
    const bool border=openEntry || openExit;
    const int limit=anchor ? 4 : static_cast<int>(guide.size())+7;
    int budget=anchor ? 640 : 5000;
    unsigned rejectedSurfaces=0;
    std::size_t covered=0;
    const auto edges=guide;
    struct Return { HeadingRun head; int steps, borderShift; };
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
    const auto boundaryPorts=[&](CliffPort port,bool flexible,bool entering) {
        std::vector<CliffPort> ports{port};
        if (!flexible) return ports;
        for (int reach=1; reach<=apron; ++reach) for (int dx=-reach; dx<=reach; ++dx) {
            const int dy=reach-std::abs(dx);
            for (const int y : {dy,-dy}) {
                CliffPort shifted{port.cell+Point{dx,y},port.facing,port.side};
                const auto in=entering ? shifted : Across(shifted);
                if (ground.Contains(in.cell) && !ground.Contains(Across(in).cell)
                    && std::ranges::find(ports,shifted)==ports.end()) ports.push_back(shifted);
            }
        }
        return ports;
    };
    const auto entries=boundaryPorts(start,openEntry,true);
    const auto exits=boundaryPorts(goal,openExit,false);
    const auto atExit=[&](CliffPort port) { return std::ranges::find(exits,port)!=exits.end(); };
    std::vector<Point> sources{start.cell,goal.cell};
    sources.reserve(2+2*edges.size());
    for (const auto& edge : edges) {
        sources.push_back(edge.high);
        sources.push_back(edge.Low());
    }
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
        if (seat.sharedReach) sharedPorts.push_back(seat.port);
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
    std::vector<unsigned char> occupied(band.size());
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
    struct PendingPort {
        CliffPort port;
        std::vector<std::vector<int>> footprints;
    };
    enum class SeatSpace : unsigned char { Free, Alternative, Required };
    std::vector<PendingPort> pendingPorts;
    std::vector<SeatSpace> seatSpace(band.size());
    const auto protectSeat=[&](const FixedPortSeats& seat) {
        if (seat.high.x<low.x || seat.low.x>=low.x+width || seat.high.y<low.y || seat.low.y>=low.y+height) return;
        if (seat.contour==id_ && (seat.port==start || seat.port==Across(goal))) return;
        const auto settled=owners[ground.Index(seat.port.cell)];
        if (settled!=NoBoundaryPiece) {
            const auto& piece=work.pieces[settled];
            if (piece.contour==seat.contour && std::ranges::any_of(catalog.Shape(piece.shape).ports,[&](CliffPort port) {
                return At(port,piece.origin)==seat.port;
            })) return;
        }
        // Only track options that the current path could consume.
        std::vector<std::vector<int>> options;
        bool unaffected=false;
        for (const auto& footprint : seat.footprints) {
            if (std::ranges::any_of(footprint,[&](Point at) { return owners[ground.Index(at)]!=NoBoundaryPiece; })) continue;
            std::vector<int> cells;
            for (const auto at : footprint)
                if (at.x>=low.x && at.x<low.x+width && at.y>=low.y && at.y<low.y+height && band[slot(at)]>=0)
                    cells.push_back(slot(at));
            if (cells.empty()) { unaffected=true; continue; }
            for (const auto cell : cells)
                if (seatSpace[cell]==SeatSpace::Free) seatSpace[cell]=SeatSpace::Alternative;
            options.push_back(std::move(cells));
        }
        if (unaffected || options.empty()) return;
        // Both searches can discard a footprint that alone seals the port.
        // The forward path also checks combinations of occupied cells.
        for (const auto cell : options.front())
            if (std::ranges::all_of(options,[&](const auto& option) {
                return std::ranges::find(option,cell)!=option.end();
            })) seatSpace[cell]=SeatSpace::Required;
        pendingPorts.push_back({seat.port,std::move(options)});
    };
    for (const auto& seat : work.fixedPortSeats)
        if (std::ranges::none_of(work.withheldSeats,[&](const FixedPortSeats& other) {
            return seat.port==other.port && seat.contour==other.contour;
        })) protectSeat(seat);
    for (const auto& seat : work.withheldSeats) protectSeat(seat);
    std::optional<Point> blockedPort;
    const auto leavesFixedPortsOpen=[&] {
        for (const auto& pending : pendingPorts) {
            if (std::ranges::any_of(pending.footprints,[&](const auto& footprint) {
                return std::ranges::none_of(footprint,[&](int index) { return occupied[index]!=0; });
            })) continue;
            blockedPort=pending.port.cell;
            return false;
        }
        return true;
    };
    std::set<Point> mandatoryExitFootprint;
    if (!anchor && !edit.fixedExit && !openExit && !wholeRing && opening.empty()) {
        bool firstChoice=true;
        for (const auto& entry : catalog.Entering(goal,profile_.family)) {
            const auto& shape=catalog.Shape(entry.shape);
            const auto origin=goal.cell-shape.ports[entry.entry].cell;
            std::set<Point> footprint;
            for (const auto& frame : shape.frames) footprint.insert(origin+frame.offset);
            if (firstChoice) mandatoryExitFootprint=std::move(footprint);
            else std::erase_if(mandatoryExitFootprint,[&](Point at) { return !footprint.contains(at); });
            firstChoice=false;
        }
    }
    const auto measurePlacement=[&](const CliffShape& shape,Point origin,std::string_view* reason=nullptr) -> int {
        const auto reject=[&](std::string_view why) { if (reason) *reason=why; return -1; };
        const unsigned frontApron=profile_.keepsExposedFootClear && !bankClearance.empty()
            ? FrontApron(shape) : 0;
        int cost=0, visible=0;
        std::vector<std::pair<std::size_t,Point>> blockers;
        for (const auto& frame : shape.frames) {
            const Point at=origin+frame.offset;
            if (at.x<low.x || at.y<low.y || at.x>=low.x+width || at.y>=low.y+height) return reject("outside the edit window");
            const auto cell=slot(at);
            const int distance=band[cell];
            if (distance<0) return reject("outside the editable arc");
            if (!ground.Contains(at)) {
                if (border) continue;
                return reject("out of map");
            }
            const auto index=ground.Index(at);
            if (seatSpace[cell]==SeatSpace::Required) return reject("required native mate footprint");
            if (edit.remainingFrames && edit.remainingFrames(at).frame) return reject("retained window footprint");
            if (!FitsNativeFootprint(work,frame,at,frontApron,edit.remainingFrames)) return reject("fixed terrain footprint or clearance");
            if (!owners.empty() && owners[index]!=NoBoundaryPiece) blockers.emplace_back(owners[index],at);
            // The next arc must be able to start at its exact port, with
            // the visible foot of a front wall still available.
            if (mandatoryExitFootprint.contains(at)) return reject("next joint footprint");
            if (keepsSeamOpen && at==Across(start).cell) return reject("closing joint footprint");
            ++visible;
            // Preserve choices beside nearby fixed ports when two paths
            // leave the same number of mandatory connections open.
            cost+=distance+(seatSpace[cell]==SeatSpace::Alternative ? 12 : 0);
            if (work.OtherApproach(index,id_)) cost+=6;
        }
        if (!blockers.empty()) {
            for (const auto& blocker : blockers)
                if (std::ranges::find(selection.blockers,blocker)==selection.blockers.end()) selection.blockers.push_back(blocker);
            return reject("settled native frame");
        }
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
        if (inserted) it->second=measurePlacement(catalog.Shape(shape),origin);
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
        for (const auto& frame : shape.frames) occupied[slot(anchor->origin+frame.offset)]=true;
    }
    std::vector<std::vector<int>> arrivalFootprints;
    for (const auto exit : exits) for (const auto& turn : catalog.Leaving(Across(exit),profile_.family)) {
        const auto& shape=catalog.Shape(turn.shape);
        if (edit.straightExit && !StraightNativeMate(shape)) continue;
        const auto origin=Across(exit).cell-shape.ports[turn.entry^1].cell;
        if (placementCost(turn.shape,origin)<0) continue;
        auto& footprint=arrivalFootprints.emplace_back();
        for (const auto& frame : shape.frames) footprint.push_back(slot(origin+frame.offset));
    }
    const auto stepsLeft=[&](CliffPort port,HeadingRun incoming) -> int {
        const auto found=returns.find(port);
        if (found==returns.end()) return -1;
        for (const auto& next : found->second)
            if (ContinueRun(incoming,next.head).length/2<=MaximumBoundaryDirectionLength) return next.steps;
        return -1;
    };
    const auto exitCost=[&](CliffPort port,HeadingRun incoming,int remaining) {
        int cost=8*remaining;
        for (const auto& next : returns.at(port)) {
            if (next.steps>=remaining || ContinueRun(incoming,next.head).length/2>MaximumBoundaryDirectionLength) continue;
            cost=std::min(cost,2*next.steps+12*next.borderShift);
        }
        return cost;
    };
    const auto buildDistances=[&]() {
        std::deque<std::pair<CliffPort,Return>> frontier;
        for (const auto exit : exits) {
            const auto delta=exit.cell-goal.cell;
            const Return end{closing.heading,0,std::abs(delta.x)+std::abs(delta.y)};
            frontier.emplace_back(exit,end);
            returns[exit].push_back(end);
        }
        while (!frontier.empty()) {
            const auto [cursor,continuation]=frontier.front();
            frontier.pop_front();
            if (continuation.steps>=limit) continue;
            const auto exit=Across(cursor);
            for (const auto& turn : catalog.Leaving(exit,profile_.family)) {
                const auto& shape=catalog.Shape(turn.shape);
                if (edit.straightExit && !continuation.steps && !StraightNativeMate(shape)) continue;
                const Point origin=exit.cell-shape.ports[turn.entry^1].cell;
                const auto entry=At(shape.ports[turn.entry],origin);
                if (edit.straightEntry && entry==start && !StraightNativeMate(shape)) continue;
                if (placementCost(turn.shape,origin)<0) continue;
                const auto& piece=runFor(turn.shape,turn.entry);
                const bool joins=piece.tail.direction==continuation.head.direction;
                const auto joined=ContinueRun(piece.tail,continuation.head);
                if (!piece.fits || !RunState{joined,0}.Fits()) continue;
                const auto head=joins && piece.start.singleHeading ? joined : piece.start.run.heading;
                auto& known=returns[entry];
                // Earlier visits have a shorter distance. A shorter run
                // of the same heading leaves at least as much room.
                if (std::any_of(known.begin(),known.end(),[&](const Return& path) {
                    return path.head.direction==head.direction && path.head.length<=head.length
                        && path.borderShift<=continuation.borderShift;
                })) continue;
                known.push_back({head,continuation.steps+1,continuation.borderShift});
                frontier.emplace_back(entry,known.back());
            }
        }
    };
    const auto isCovered=[&](const RimEdge& edge) {
        const auto coveredByThis=[&](Point at,int facing,int opposite) {
            if (occupied[slot(at)]) return true;
            if (!ground.Contains(at)) return false;
            const auto index=ground.Index(at);
            return FixedFrameSupportsEdge(work.fixed,ground,at,facing,fill_[opposite].level)
                || (owners[index]!=NoBoundaryPiece && work.pieces[owners[index]].contour==id_);
        };
        return profile_.CoversEdge(coveredByThis(edge.high,edge.outward,BoundaryProfile::LeftLayer),
            coveredByThis(edge.Low(),edge.outward^2,BoundaryProfile::RightLayer));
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
    };
    std::unordered_map<CliffPort,std::vector<NativeStep>,decltype(portHash)> outgoing;
    const auto stepsAt=[&](CliffPort entry) -> const std::vector<NativeStep>& {
        auto [position,added]=outgoing.try_emplace(entry);
        auto& choices=position->second;
        if (added) for (const auto& turn : catalog.Entering(entry,profile_.family)) {
            const auto& shape=catalog.Shape(turn.shape);
            const auto origin=entry.cell-shape.ports[turn.entry].cell;
            const int cost=placementCost(turn.shape,origin);
            if (cost<0) continue;
            const auto next=Across(At(shape.ports[turn.entry^1],origin));
            if (!returns.contains(next)) continue;
            const auto displacement=InterfacePoint(next)-InterfacePoint(entry);
            auto& step=choices.emplace_back(NativeStep{origin,turn.shape,next,&runFor(turn.shape,turn.entry),displacement,cost,{}});
            step.cells.reserve(shape.frames.size());
            for (const auto& frame : shape.frames) step.cells.push_back(slot(origin+frame.offset));
        }
        return choices;
    };
    std::vector<std::vector<Step>> stepChoices(limit+2);
    const auto search=[&](const auto& self,CliffPort entry,int remaining,RunState run,const ContourHistory& styleHistory,std::size_t leading) -> bool {
        leading=firstUncovered(leading);
        covered=std::max(covered,leading);
        if (atExit(entry) && (!wholeRing || !path.empty())) {
            const auto after=wholeRing ? courseHead().run : closing;
            if (!RunState{ContinueRun(run.heading,after.heading),run.offsets+after.offsets}.Fits()) return false;
            {
                std::vector<BoundaryPlacement> pieces;
                if (anchor) pieces.push_back(*anchor);
                auto port=selection.entry;
                for (const auto& step : path) {
                    const auto& shape=catalog.Shape(step.shape);
                    const int end=At(shape.ports[0],step.origin)==port ? 0 : 1;
                    pieces.push_back({step.origin,step.shape,id_,course_.low,0,end});
                    port=step.next;
                }
                if (anchor) {
                    try {
                        SelectBoundaryArt(catalog,pieces,0,seed);
                    } catch (const ContourSolveFailure&) {
                        return false;
                    }
                }
                if (!edit.commit(NativeBoundaryChain(pieces))) {
                    ++rejectedSurfaces;
                    return false;
                }
            }
            tail=run;
            return true;
        }
        if (--budget<0 || remaining<=0) return false;
        if (leading<edges.size()) {
            const auto distance=[&](Point at) { return std::abs(at.x-entry.cell.x)+std::abs(at.y-entry.cell.y); };
            const auto near=[&](const RimEdge& edge) {
                return std::min(distance(edge.high),distance(edge.Low()))<=apron+2;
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
            if (((edit.straightEntry && entry==selection.entry) || (edit.straightExit && atExit(step.next)))
                && !StraightNativeMate(shape)) continue;
            const auto part=step.run->start.run.heading;
            RunState after=run;
            if (!step.run->Append(after)) continue;
            const int toGoal=stepsLeft(step.next,after.heading);
            if (toGoal<0 || toGoal>=remaining) continue;
            if (!atExit(step.next) && (step.next==selection.entry
                || std::ranges::find(path,step.next,&Step::next)!=path.end())) continue;
            if (std::ranges::any_of(step.cells,[&](int cell) { return occupied[cell]!=0; })) continue;
            // A route can approach the requested port and still trap its
            // final piece against an earlier frame on the same path.
            if (!atExit(step.next) && std::ranges::none_of(arrivalFootprints,[&](const auto& footprint) {
                return std::ranges::none_of(footprint,[&](int at) {
                    return occupied[at]!=0 || std::ranges::find(step.cells,at)!=step.cells.end();
                });
            })) continue;
            int newlyCovered=0;
            for (std::size_t index=leading; index<std::min(leading+6,edges.size()); ++index) {
                const auto& edge=edges[index];
                const int high=slot(edge.high), low=slot(edge.Low());
                if (std::ranges::any_of(step.cells,[&](int cell) { return cell==high || cell==low; })) ++newlyCovered;
            }
            const bool turns=run.heading.length && part.length && run.heading.direction!=part.direction;
            const double turningCost=turns ? turnCost(entry.cell) : 0.;
            const bool repeatedArt=!shape.corner.cap && shape.tileVariants.size()==1 && lastArt==step.shape
                && (shape.corner.pair || profile_.allowsRepeatedArt);
            const auto corner=shape.corner;
            const int balance=corner.pair ? (corner.width==2 ? -1 : 1)
                * std::clamp(4+2*work.cornerBalance[corner.pair],-16,42) : 0;
            auto style=styleHistory;
            int repeat=style.Append(step.displacement);
            if (atExit(step.next)) repeat+=closingRepeat(style);
            const int returnCost=openExit ? exitCost(step.next,after.heading,remaining) : 2*toGoal;
            choices.push_back({step.origin,step.shape,step.next,after,step.cost+returnCost-9*newlyCovered+turningCost+12*repeatedArt+8*repeat+balance,
                choices.size()});
        }
        std::sort(choices.begin(),choices.end(),[](const Step& a,const Step& b) {
            return a.cost<b.cost || (a.cost==b.cost && a.order<b.order);
        });
        for (const auto& choice : choices) {
            const auto& frames=catalog.Shape(choice.shape).frames;
            for (const auto& frame : frames) occupied[slot(choice.origin+frame.offset)]=true;
            if (leavesFixedPortsOpen()) {
                path.push_back(choice);
                auto style=styleHistory;
                style.Append(InterfacePoint(choice.next)-InterfacePoint(entry));
                if (self(self,choice.next,remaining-1,choice.run,style,leading)) return true;
                path.pop_back();
            }
            for (const auto& frame : frames) occupied[slot(choice.origin+frame.offset)]=false;
        }
        return false;
    };
    buildDistances();
    bool reachable=false;
    for (const auto entry : entries) {
        if (stepsLeft(entry,incoming.heading)<0) continue;
        reachable=true;
        selection.entry=entry;
        if (search(search,entry,limit+static_cast<int>(anchor!=nullptr),incoming,history,0)) {
            selection.head=courseHead();
            return selection;
        }
        if (budget<0) break;
    }
    if (!reachable) {
        const auto inletSeats=std::ranges::count_if(catalog.Entering(start,profile_.family),[&](const CliffTurn& turn) {
            return placementCost(turn.shape,start.cell-catalog.Shape(turn.shape).ports[turn.entry].cell)>=0;
        });
        const auto exit=Across(goal);
        const auto outletSeats=std::ranges::count_if(catalog.Leaving(exit,profile_.family),[&](const CliffTurn& turn) {
            return placementCost(turn.shape,exit.cell-catalog.Shape(turn.shape).ports[turn.entry^1].cell)>=0;
        });
        selection.failure="entry cannot reach the exit, "+std::to_string(inletSeats)+" inlet seats and "
            +std::to_string(outletSeats)+" outlet seats";
        const auto reasonsAt=[&](CliffPort port,bool entering) {
            std::map<std::string_view,int> reasons;
            const auto& turns=entering ? catalog.Entering(port,profile_.family) : catalog.Leaving(port,profile_.family);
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
    else selection.failure="cannot cover boundary edge at "+Coordinate(edges[covered].high);
    if (blockedPort) selection.failure+=", candidate sealed the fixed approach at "+Coordinate(*blockedPort);
    if (reachable && covered<edges.size()) selection.uncovered=edges[covered].high;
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
    const auto delta=InterfacePoint(single.ports[1])-InterfacePoint(single.ports[0]);
    if (cap) {
        if (single.corner.width!=1 || !rules.Shape(cap->shape).corner.cap || ConnectedEnd(rules,*cap,b)<0) return {};
    } else if ((delta.x && delta.y) || std::abs(delta.x)+std::abs(delta.y)!=2) return {};

    const int joined=ConnectedEnd(rules,a,cap ? *cap : b);
    if (joined<0) return {};
    const auto entry=At(single.ports[joined^1],a.origin);
    const int exitEnd=cap ? (ConnectedEnd(rules,b,*cap)^1) : joined;
    const auto exit=At(single.ports[exitEnd],b.origin);
    for (const auto& turn : rules.Entering(entry,profile_.family)) {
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
    if (const auto failed=AssignNativeArt(rules,course,seed,profile_.allowsRepeatedArt)) {
        const auto& piece=course[*failed];
        throw ContourSolveFailure(piece.contour,"no distinct native tile for the connected chain at "
            +Coordinate(piece.origin),piece.origin);
    }
}

namespace
{
void CheckSolution(const HeightField& ground,const CliffRules& rules,const std::vector<Contour>& contours,
    const std::vector<BoundaryPlacement>& result,std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges,std::span<const int> wet,std::span<const BoundaryJunction> junctions)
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
    RunState run;
    const auto limit=pieces.size()+(contour.closed ? std::min<std::size_t>(pieces.size(),MaximumBoundaryDirectionLength) : 0);
    for (std::size_t i=0; i<limit; ++i) {
        const auto& piece=pieces[i%pieces.size()];
        if (i && ConnectedEnd(rules,pieces[(i-1)%pieces.size()],piece)<0) run={};
        if (!AppendNativePiece(run,rules.Shape(piece.shape),piece)) return false;
    }
    return true;
}

bool NativeBoundaryMacroFits(const CliffRules& rules,std::span<const BoundaryPlacement> pieces)
{
    return FindNativeMacroReach(rules,pieces,0,true).empty();
}

TerrainDraft TerrainGeneration::StageKeyTerrain(const MapDomain& ground,const std::vector<PlannedRamp>& ramps,
    std::span<const WaterBridgePlacement> bridges,std::span<const BoundaryJunction> junctions)
{
    if (std::ranges::count_if(ramps,[](const PlannedRamp& ramp) { return RampWidth(ramp)>VeryWideRampWidth; })
        >MaximumVeryWideRamps) throw std::runtime_error("more than two ramps wider than 15 cells");
    const auto size=static_cast<std::size_t>(ground.Extent())*ground.Extent();
    TerrainDraft draft{std::vector<MapCell>(size),std::vector<bool>(size),RampLandings(ground,ramps),
        std::vector<bool>(size),std::vector<bool>(size)};
    for (const auto& bridge : bridges) for (const auto& bank : bridge.landings) for (const auto at : bank)
        draft.clearLandings[ground.Index(at)]=true;
    const auto reserve=[&](Point at,MapCell cell,bool walkable,bool acceptsApron) {
        if (!ground.Contains(at)) throw std::runtime_error("fixed frame outside the map at "+Coordinate(at));
        const auto index=ground.Index(at);
        if (draft.keyFrames[index] || draft.clearLandings[index])
            throw std::runtime_error("overlapping fixed terrain at "+Coordinate(at));
        draft.cells[index]=cell;
        draft.keyFrames[index]=true;
        draft.walkableFrames[index]=walkable;
        draft.supportsShoreApron[index]=acceptsApron;
    };
    draft.junctions=junctions;
    for (const auto& junction : junctions) {
        if (junction.bindings.size()!=junction.shape->sockets.size()) throw std::logic_error("incomplete fixed junction");
        for (const auto& frame : junction.shape->frames)
            reserve(junction.origin+frame.offset,{frame.tile,frame.subTile,
                static_cast<std::uint8_t>(junction.datum+frame.elevation),frame.slope},false,true);
    }
    for (const auto& ramp : ramps) for (const auto& frame : ramp.shape->frames)
        reserve(ramp.origin+frame.offset,{frame.tile,frame.subTile,
            static_cast<std::uint8_t>(ramp.datum+frame.elevation),frame.slope},frame.terrain!=15,false);
    for (const auto& bridge : bridges) for (const auto& frame : bridge.shape->frames)
        reserve(bridge.origin+frame.offset,{bridge.shape->tile,frame.subTile,static_cast<std::uint8_t>(bridge.datum),0},true,true);
    return draft;
}

namespace
{
TerrainDraft PaintFilledRegions(const FilledBoundarySurface& filled,const TerrainDraft& reserved)
{
    const auto& ground=filled.ground;
    const auto& tiles=filled.tiles;
    TerrainDraft result{std::vector<MapCell>(reserved.cells.size()),reserved.keyFrames,reserved.clearLandings,
        reserved.walkableFrames,reserved.supportsShoreApron,reserved.junctions};
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point at{x,y};
        if (!ground.Contains(at)) continue;
        const auto index=ground.Index(at);
        result.cells[index]={tiles.empty() ? 0 : tiles[index],0,static_cast<std::uint8_t>(ground.Level(at)),0};
    }
    return result;
}

void PlaceFixedTerrain(const TerrainDraft& reserved,TerrainDraft& completed)
{
    for (std::size_t i=0; i<reserved.keyFrames.size(); ++i)
        if (reserved.keyFrames[i]) completed.cells[i]=reserved.cells[i];
}
}

std::optional<ProjectedArc> TerrainCurve::ProjectArc(const CurvePavingWork& work,std::span<const RimEdge> original,
    std::span<const RimEdge> guide,const NativeBoundaryChain& chain,const std::set<Point>& retained) const
{
    const auto& ground=work.domain;
    const auto remaining=[&](Point at) -> BoundaryFrameClaim {
        if (!ground.Contains(at) || work.owners.empty()) return {};
        const auto index=work.owners[ground.Index(at)];
        if (index==NoBoundaryPiece) return {};
        const auto& settled=work.pieces[index];
        const auto& shape=work.catalog.Shape(settled.shape);
        const auto frame=std::ranges::find(shape.frames,at-settled.origin,&CliffFrame::offset);
        return frame==shape.frames.end() ? BoundaryFrameClaim{} :
            BoundaryFrameClaim{&*frame,settled.contour,profile_.FrameSide(*frame),false,shape.family,&shape};
    };
    const auto incoming=NativeArcFrames(ground,work.catalog,profile_,chain);
    return ProjectNativeArc(ground,work.fixed,course_,id_,original,guide,incoming,remaining,retained);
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

std::optional<ReconnectedArc> TerrainCurve::ReconnectWindow(CurvePavingWork& work,const PavedArcWindow& window,
    std::size_t first,std::size_t past,bool activeCourse,std::uint32_t seed,std::string& failure) const
{
    std::optional<ReconnectedArc> repaired;
    const auto occupied=[&](Point at) {
        if (!work.domain.Contains(at)) return true;
        const auto cell=work.domain.Index(at);
        return work.owners[cell]!=NoBoundaryPiece || work.ReservedForOther(cell,id_);
    };
    const auto overlap=[&](std::span<const RimEdge> edges) {
        return std::ranges::count_if(edges,[&](const RimEdge& edge) { return occupied(edge.high) || occupied(edge.Low()); });
    };
    // Choose a nearby guide with less interference from the arc that has
    // just been paved. All alternatives keep the retained native ends.
    std::vector<RimEdge> rerouted;
    auto best=overlap(window.edges);
    const auto consider=[&](std::vector<RimEdge> route) {
        if (route.empty()) return;
        const auto conflicts=overlap(route);
        if (conflicts>=best) return;
        best=conflicts;
        rerouted=std::move(route);
    };
    if (best) {
        for (const bool horizontal : {true,false}) consider(BalanceNativeGuide(window.edges,horizontal));
        for (const auto step : Direction) consider(OffsetNativeGuide(window.edges,step));
    }
    const auto guide=rerouted.empty() ? std::span<const RimEdge>(window.edges) : std::span<const RimEdge>(rerouted);
    std::set<Point> retained;
    const auto start=std::ranges::find(course_.edges_,window.edges.front().Start(),&RimEdge::Start);
    const auto end=std::ranges::find(course_.edges_,window.edges.back().End(),&RimEdge::End);
    if (start!=course_.edges_.end() && end!=course_.edges_.end()) {
        const auto count=course_.edges_.size();
        const auto begin=static_cast<std::size_t>(start-course_.edges_.begin());
        const auto length=(static_cast<std::size_t>(end-course_.edges_.begin())+count-begin)%count+1;
        retained=RetainedArcVertices(course_.edges_,begin,length);
    }

    std::string_view rejected;
    const BoundaryWindowCommit commit=[&](const NativeBoundaryChain& chain) {
        const auto reject=[&](std::string_view reason) { rejected=reason; return false; };
        auto projection=ProjectArc(work,window.edges,guide,chain,retained);
        if (!projection) return reject("no continuous projected arc");

        std::vector<BoundaryPlacement> pieces(chain.Pieces().begin(),chain.Pieces().end());
        try { SelectBoundaryArt(work.catalog,pieces,0,seed); }
        catch (const ContourSolveFailure&) { return reject("no distinct native art"); }
        auto editedCourse=pieces;
        for (std::size_t i=0; i<work.pieces.size(); ++i) if (i<first || i>=past) {
            const auto& piece=work.pieces[i];
            if (piece.contour==id_) editedCourse.push_back(piece);
        }
        const auto before=std::ranges::count(std::span(work.pieces).first(first),id_,&BoundaryPlacement::contour);
        std::rotate(editedCourse.begin(),editedCourse.begin()+pieces.size(),editedCourse.begin()+pieces.size()+before);
        if (!NativeBoundaryRunFits(work.catalog,course_,editedCourse) || !NativeBoundaryMacroFits(work.catalog,editedCourse))
            return reject("the adjoining native run violates the course limits");
        if (!activeCourse && !profile_.allowsRepeatedArt && !pieces.empty() && pieces.size()<editedCourse.size()) {
            const auto size=editedCourse.size();
            const auto& previous=editedCourse[(before+size-1)%size];
            const auto& next=editedCourse[(before+pieces.size())%size];
            const int preceding=ConnectedEnd(work.catalog,previous,pieces.front())>=0 ? previous.tile : -1;
            const int following=ConnectedEnd(work.catalog,pieces.back(),next)>=0 ? next.tile : -1;
            if (AssignNativeArt(work.catalog,pieces,seed,false,preceding,following))
                return reject("no distinct art at the retained joins");
        }
        if (work.walking) {
            WalkConnectivity::Changes changed,previous;
            for (const auto& [at,side] : projection->sweep)
                if (work.domain.Contains(at) && work.owners[work.domain.Index(at)]==NoBoundaryPiece)
                    work.walking->AddGroundChange(changed,at,profile_.SurfaceForSide(course_,side));
            for (const auto& piece : pieces) for (const auto& frame : work.catalog.Shape(piece.shape).frames) {
                const auto at=piece.origin+frame.offset;
                if (work.domain.Contains(at)) changed[at]=WalkConnectivity::FrameLevel(frame,piece.datum);
            }
            if (const auto blocked=work.walking->Accept(changed,previous))
                return reject(blocked->reason);
        }
        repaired=ReconnectedArc{std::move(*projection),std::move(pieces)};
        return true;
    };
    const EditableArc edit{{},nullptr,commit,{},window.straightEntry,window.straightExit,window.fixedExit};
    auto selection=SelectTiles(work,window.entry,window.exit,guide,window.incoming,window.closing,window.history,
        {},false,false,CliffPortApproach,edit,wave_,seed);
    if (!repaired) {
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
    auto& cliffApron=work.cliffApron;
    auto firstPiece=result.size();
    const auto firstJoined=work.joinedWindows.size();
    const auto firstProjected=work.projectedArcs.size();
    const auto firstMerge=work.cornerMerges.size();
    auto inheritedCorners=work.cornerBalance;
    const auto& contour=course_;
    if (contour.Edges().empty()) return;
    const auto seatsMeet=[&](CliffPort port) {
        if (std::ranges::any_of(work.fixedPortSeats,[&](const FixedPortSeats& seat) {
            if (!seat.sharedReach) return false;
            const auto delta=seat.port.cell-port.cell;
            // Any provisional joint inside a shared approach can fix the
            // turn before a neighboring contour clears its native seat.
            return std::abs(delta.x)+std::abs(delta.y)<=seat.sharedReach+2;
        })) return false;
        const auto leaving=NativeSeatFootprints(work,port,false),entering=NativeSeatFootprints(work,Across(port),true);
        return std::ranges::any_of(leaving,[&](const auto& before) {
            return std::ranges::any_of(entering,[&](const auto& after) {
                return std::ranges::none_of(before.cells,[&](Point at) { return std::ranges::find(after.cells,at)!=after.cells.end(); });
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
            const auto widest=std::ranges::max_element(gates,{},spacing);
            if (spacing(*widest)>=spacing(gates.front())+2) std::rotate(gates.begin(),widest,gates.end());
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
        ProjectedArc projected;
        WalkConnectivity::Changes previousWalk;
        CliffPort entry,exit;
        RunState closing;
    };
    std::vector<PreviousArc> selected;
    std::size_t firstAccessArc=0;
    std::size_t committedArcs=0;
    const auto mark = [&](const BoundaryPlacement& piece,bool used) {
        work.CountCorner(piece,used ? 1 : -1);
        for (const auto& frame : rules.Shape(piece.shape).frames) {
            const Point at=piece.origin+frame.offset;
            if (ground.Contains(at)) owners[ground.Index(at)]=used ? result.size()-1 : NoBoundaryPiece;
        }
    };
    const auto rewind=[&](std::size_t keep,std::size_t keepPieces) {
        if (work.walking) for (std::size_t j=selected.size(); j>keep; --j)
            work.walking->Undo(selected[j-1].previousWalk);
        for (std::size_t p=keepPieces; p<result.size(); ++p) mark(result[p],false);
        result.resize(keepPieces);
        selected.resize(keep);
    };
    const auto describe=[&](const PreviousArc& arc) {
        const auto first=gates[arc.start],last=gates[arc.next%gates.size()];
        return PavedArcWindow{id_,arc.entry,arc.exit,arc.tail,arc.closing,arc.history,arc.projected.edges,
            first.straightMate,last.straightMate,last.fixedSpanAfter};
    };
    const auto attempt = [&](std::size_t start,std::size_t next) -> std::optional<ContourSolveFailure> {
        const auto first=gates[start], last=gates[next%gates.size()];
        const bool closing=contour.closed && next==arcs;
        const bool sealsChain=last.fixedSpanAfter || next==arcs;
        const int count=static_cast<int>(contour.Edges().size());
        const int end=last.station+((contour.closed && last.station<=first.station) ? count : 0);
        std::vector<RimEdge> guide;
        for (int i=first.station+1; i<=end; ++i) guide.push_back(contour.Edges()[i%count]);
        auto retained=RetainedArcVertices(contour.Edges(),(first.station+1)%count,guide.size());
        for (const auto& arc : selected) for (const auto& edge : arc.projected.edges) {
            retained.insert(edge.Start());
            retained.insert(edge.End());
        }
        std::span<const RimEdge> projectedGuide=guide;
        std::optional<ProjectedArc> projected;
        std::optional<NativeMacroReach> blockedMacro;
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
                    for (const auto& frame : rules.Shape(piece.shape).frames) sides|=1u<<profile_.FrameSide(frame);
                if (sides!=3) return false;
            }
            // An open chain's canonical direction can be opposite to its
            // direction of growth. Check the complete chain before accepting
            // the last window at a fixed port, at the map edge or at the seam.
            auto excesses=FindNativeMacroReach(rules,advancing,sealsChain ? 0 : verifiedPieces,true,!sealsChain,
                {work.fixed.junctions,std::span<const BoundaryPlacement>(result).first(chainFirst)});
            if (excesses.empty()) return true;
            blockedMacro=std::move(excesses.front());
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
            WalkConnectivity::Changes changed;
            for (const auto& [at,side] : projected->sweep)
                if (ground.Contains(at) && owners[ground.Index(at)]==NoBoundaryPiece)
                    work.walking->AddGroundChange(changed,at,profile_.SurfaceForSide(course_,side));
            for (const auto& piece : pieces) for (const auto& frame : rules.Shape(piece.shape).frames) {
                const auto at=piece.origin+frame.offset;
                if (ground.Contains(at)) changed[at]=WalkConnectivity::FrameLevel(frame,piece.datum);
            }
            if (!fitsTrace(pieces,trace)) {
                projected.reset();
                return false;
            }
            if (const auto missing=work.walking->Accept(changed,previousWalk)) {
                blockedWalk=missing;
                projected.reset();
                return false;
            }
            return true;
        };
        const EditableArc edit{{},nullptr,commit,{},first.straightMate,last.straightMate,last.fixedSpanAfter};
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
        const auto select=[&](std::span<const RimEdge> route,int apron) {
            return SelectTiles(work,Across(first.exit),Across(last.exit),route,tail,after,history,
                closing ? std::span<const Point>(opening) : std::span<const Point>{},
                contour.closed && start==0 && next==arcs,
                contour.closed && start==0 && ports_.empty() && !closing,apron,edit,wave_,seed);
        };
        constexpr int nativeApron=2;
        const bool nearFixedTerrain=std::ranges::any_of(guide,[&](const RimEdge& edge) {
            const auto fixedAt=[&](Point at) { return ground.Contains(at) && work.fixed.keyFrames[ground.Index(at)]; };
            return fixedAt(edge.high) || fixedAt(edge.Low()) || std::ranges::any_of(Direction,[&](Point direction) {
                return fixedAt(edge.high+direction) || fixedAt(edge.Low()+direction);
            });
        });
        auto selection=select(guide,1);
        if (!selection.failure.empty()) selection=select(guide,nativeApron);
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
                for (const auto& blocker : local.blockers)
                    if (std::ranges::find(selection.blockers,blocker)==selection.blockers.end()) selection.blockers.push_back(blocker);
                return false;
            };
            const auto tryCourse=[&](const std::vector<RimEdge>& route) {
                return !route.empty() && solveEdited(route);
            };
            tryCourse(RejoinNativeGuide(guide,reference));
            for (const bool horizontalFirst : {true,false}) {
                if (selection.failure.empty()) break;
                const auto route=BalanceNativeGuide(guide,horizontalFirst);
                if (tryCourse(route)) break;
            }
            const auto along=guide.back().End()-guide.front().Start();
            const Point normal=std::abs(along.x)>=std::abs(along.y) ? Point{0,1} : Point{1,0};
            for (const int depth : {1,-1,2,-2,3,-3}) {
                if (selection.failure.empty()) break;
                if (tryCourse(OffsetNativeGuide(guide,{normal.x*depth,normal.y*depth}))) break;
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
            for (const auto& [piece,at] : selection.blockers) {
                const auto owner=result[piece].contour;
                failure.occupyingPieces.push_back(piece);
                failure.blockedCells.emplace_back(owner,at);
            }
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
            std::move(*projected),std::move(previousWalk),selection.entry,Across(last.exit),after});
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
    const auto exchangeWindow=[&](std::size_t start,std::size_t next,const ContourSolveFailure& obstruction,
        const auto& moveJoint) -> std::optional<std::size_t> {
        struct Neighbor {
            PavedArcWindow window;
            std::size_t first,past,hits;
            std::optional<std::size_t> selectedIndex,settledIndex;
        };
        const auto seat=[&](const BoundaryPlacement& piece,bool entering) {
            return At(rules.Shape(piece.shape).ports[entering ? piece.entry : piece.entry^1],piece.origin);
        };
        std::optional<Neighbor> neighbor;
        const auto consider=[&](const PavedArcWindow& window,std::optional<std::size_t> active,std::optional<std::size_t> settled) {
            if (!ground.Contains(window.entry.cell) || !ground.Contains(window.exit.cell)
                || !ground.Contains(Across(window.entry).cell) || !ground.Contains(Across(window.exit).cell)) return;
            // Original joints bound the edit in both directions. A closed
            // arc or a whole course is never a candidate for withdrawal.
            if (window.edges.front().Start()==window.edges.back().End()
                || window.edges.size()>=work.contours[window.contour].Edges().size()
                || window.edges.size()>3*MaximumBoundaryDirectionLength) return;
            const auto first=std::ranges::find_if(result,[&](const BoundaryPlacement& piece) {
                return piece.contour==window.contour && seat(piece,true)==window.entry;
            });
            if (first==result.end()) return;
            const auto last=std::find_if(first,result.end(),[&](const BoundaryPlacement& piece) {
                return piece.contour!=window.contour || Across(seat(piece,false))==window.exit;
            });
            if (last==result.end() || last->contour!=window.contour) return;
            const auto begin=static_cast<std::size_t>(first-result.begin()),past=static_cast<std::size_t>(last-result.begin()+1);
            const auto hits=static_cast<std::size_t>(std::ranges::count_if(obstruction.occupyingPieces,[&](std::size_t id) {
                return begin<=id && id<past;
            }));
            if (!hits || (neighbor && (neighbor->hits>hits || (neighbor->hits==hits && neighbor->past-neighbor->first<=past-begin))))
                return;
            neighbor=Neighbor{window,begin,past,hits,active,settled};
        };
        for (std::size_t i=0; i<selected.size(); ++i) consider(describe(selected[i]),i,{});
        for (std::size_t i=0; i<work.settledWindows.size(); ++i) consider(work.settledWindows[i],{},i);
        if (!neighbor) {
            if (work.exchanges && !obstruction.occupyingPieces.empty())
                work.exchanges->push_back({id_,id_,gates[start].exit.cell,gates[next%gates.size()].exit.cell,0,0,
                    "no nearby complete window with two retained ports"});
            return {};
        }

        auto& [window,first,past,hits,active,settled]=*neighbor;
        const auto record=[&](std::string outcome,std::size_t restored=0) {
            if (work.exchanges)
                work.exchanges->push_back({id_,window.contour,window.entry.cell,window.exit.cell,past-first,restored,std::move(outcome)});
        };
        auto& otherCourse=work.contours[window.contour];
        std::size_t firstEdge=0;
        if (!active) {
            const auto found=std::ranges::search(otherCourse.edges_,window.edges);
            if (found.empty()) {
                record("neighbor edge range no longer matches its current curve");
                return {};
            }
            firstEdge=static_cast<std::size_t>(found.begin()-otherCourse.edges_.begin());
        }
        const auto checkpoint=selected.size(),piecesBefore=result.size();
        const auto savedTail=tail;
        const auto savedHead=head;
        const auto savedHistory=history;
        const auto savedOpening=opening.size();
        WalkConnectivity::Changes bare,withdrawnWalk;
        if (work.walking) for (std::size_t i=first; i<past; ++i) for (const auto& frame : rules.Shape(result[i].shape).frames) {
            const auto at=result[i].origin+frame.offset;
            if (!ground.Contains(at)) continue;
            const auto& profile=ProfileFor(otherCourse);
            const int side=NearestArcSide(window.edges,at).value_or(profile.FrameSide(frame));
            work.walking->AddGroundChange(bare,at,profile.SurfaceForSide(otherCourse,side));
        }
        if (work.walking && work.walking->Accept(bare,withdrawnWalk)) {
            record("withdrawing the window breaks walkability");
            return {};
        }
        const bool withdrawApron=!active && !otherCourse.low && ProfileFor(otherCourse).keepsExposedFootClear;
        const bool addApron=!contour.low && profile_.keepsExposedFootClear;
        std::optional<std::vector<bool>> apronBefore;
        if (!cliffApron.empty() && (withdrawApron || addApron)) apronBefore=cliffApron;
        for (std::size_t i=first; i<past; ++i) mark(result[i],false);
        if (apronBefore && withdrawApron) {
            std::fill(cliffApron.begin(),cliffApron.end(),false);
            MarkExposedApron(work,std::span(result).first(first));
            MarkExposedApron(work,std::span(result).subspan(past,firstPiece-past));
        }
        const auto restore=[&] {
            rewind(checkpoint,piecesBefore);
            tail=savedTail;
            head=savedHead;
            history=savedHistory;
            opening.resize(savedOpening);
            if (apronBefore) cliffApron=std::move(*apronBefore);
            if (work.walking) work.walking->Undo(withdrawnWalk);
            for (std::size_t i=first; i<past; ++i) {
                work.CountCorner(result[i],1);
                for (const auto& frame : rules.Shape(result[i].shape).frames) {
                    const auto at=result[i].origin+frame.offset;
                    if (ground.Contains(at)) owners[ground.Index(at)]=i;
                }
            }
        };

        // Each retained window end needs a native mate against the actual
        // occupancy, including ordinary joins that were not fixed earlier.
        const TerrainCurve displaced(window.contour,otherCourse,ProfileFor(otherCourse),
            work.styles[window.contour],rules.WaterTile());
        const auto hold=[&](CliffPort port,bool entering,bool straight) {
            std::vector<std::vector<Point>> options;
            for (auto& mate : displaced.NativeSeatFootprints(work,port,entering,straight))
                options.push_back(std::move(mate.cells));
            return FixedPortSeats(port,window.contour,std::move(options),0);
        };
        const std::array withheld{hold(window.entry,true,window.straightEntry),
            hold(Across(window.exit),false,window.straightExit)};
        if (std::ranges::any_of(withheld,[](const FixedPortSeats& seat) { return seat.footprints.empty(); })) {
            record("withheld window has no available mate at a retained port");
            restore();
            return {};
        }
        work.withheldSeats=withheld;
        const auto failure=attempt(start,next);
        const auto joined=failure ? moveJoint(start,next) : std::optional{next};
        work.withheldSeats={};
        if (!joined) {
            record(failure->what());
            restore();
            return {};
        }
        if (addApron) MarkExposedApron(work,std::span(result).subspan(piecesBefore));
        std::string failedRepair;
        auto repaired=displaced.ReconnectWindow(work,window,first,past,active.has_value(),seed,failedRepair);
        if (!repaired) {
            record("withheld window cannot reconnect to its retained ports, "+failedRepair);
            restore();
            return {};
        }

        const auto restored=repaired->pieces.size(),withdrawn=past-first;
        if (!active) {
            const auto previousBalance=work.cornerBalance;
            for (std::size_t i=first; i<past; ++i) work.CountCorner(result[i],-1);
            for (const auto& piece : repaired->pieces) work.CountCorner(piece,1);
            for (std::size_t i=0; i<inheritedCorners.size(); ++i)
                inheritedCorners[i]+=work.cornerBalance[i]-previousBalance[i];
            work.cornerBalance=previousBalance;
        }
        const auto shift=[&](std::size_t index) { return index<past ? index : index-withdrawn+restored; };
        firstPiece=shift(firstPiece);
        for (auto& arc : selected) arc.firstPiece=shift(arc.firstPiece);
        auto position=result.erase(result.begin()+first,result.begin()+past);
        result.insert(position,repaired->pieces.begin(),repaired->pieces.end());
        if (withdrawApron) MarkExposedApron(work,std::span(result).subspan(first,restored));
        for (std::size_t i=first; i<first+restored; ++i) work.CountCorner(result[i],1);
        for (std::size_t i=first; i<result.size(); ++i)
            for (const auto& frame : rules.Shape(result[i].shape).frames) {
                const auto at=result[i].origin+frame.offset;
                if (ground.Contains(at)) owners[ground.Index(at)]=i;
            }
        if (active) selected[*active].projected=std::move(repaired->arc);
        else {
            auto begin=otherCourse.edges_.begin()+firstEdge;
            const auto insert=otherCourse.edges_.erase(begin,begin+window.edges.size());
            otherCourse.edges_.insert(insert,repaired->arc.edges.begin(),repaired->arc.edges.end());
            work.settledWindows[*settled].edges=std::move(repaired->arc.edges);
        }
        committedArcs=selected.size();
        record("reconnected",restored);
        return joined;
    };
    const auto paveArcs=[&] {
        constexpr std::size_t nearbyJoints=2;
        const auto moveJoint=[&](std::size_t start,std::size_t failedEnd) -> std::optional<std::size_t> {
            for (auto next=failedEnd+1; next<=arcs && next<=failedEnd+nearbyJoints; ++next) {
                if (gates[next-1].fixedSpanAfter) break;
                if (!attempt(start,next)) return next;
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
            const auto failure=attempt(i,i+1);
            if (!failure) continue;
            // The turn or its leading run can need space on both sides of
            // the same gate. Solve the two neighboring arcs in one draft.
            if (const auto next=moveJoint(i,i+1)) {
                work.joinedWindows.emplace_back(id_,gates[i].exit.cell);
                i=*next-1;
                continue;
            }
            const auto boundary=std::max(firstAccessArc,committedArcs);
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
            for (const auto blocker : failure->occupyingPieces) {
                if (blocker<selected[earliest].firstPiece) continue;
                while (unwind>earliest && blocker<selected[unwind].firstPiece) --unwind;
            }
            const auto checkpoint=selected[unwind];
            rewind(unwind,checkpoint.firstPiece);
            tail=checkpoint.tail;
            head=checkpoint.head;
            history=checkpoint.history;
            opening.resize(checkpoint.openingSize);
            const auto joinFailure=attempt(checkpoint.start,i+1);
            if (joinFailure) {
                if (const auto next=moveJoint(checkpoint.start,i+1)) i=*next-1;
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
        if (!committedArcs) abandon();
        else error.hasLocalExchange=true;
        throw;
    }
    const int count=static_cast<int>(contour.Edges().size());
    std::vector<const std::vector<RimEdge>*> projectedAt(count);
    std::vector<bool> covered(count);
    const auto station=[&](int i) { return (i+count)%count; };
    for (const auto& arc : selected) {
        const auto first=gates[arc.start], last=gates[arc.next%gates.size()];
        const int end=last.station+((contour.closed && last.station<=first.station) ? count : 0);
        projectedAt[station(first.station+1)]=&arc.projected.edges;
        for (int i=first.station+1; i<=end; ++i) covered[station(i)]=true;
        if (!arc.projected.sweep.empty()) work.projectedArcs.emplace_back(id_,arc.projected.edges.front().high);
    }
    int start=0;
    if (covered.front() && !projectedAt.front()) start=station(gates.front().station+1);
    std::vector<RimEdge> actual;
    for (int i=start; i<start+count; ++i) {
        const int j=station(i);
        if (const auto* edges=projectedAt[j]) actual.insert(actual.end(),edges->begin(),edges->end());
        else if (!covered[j]) actual.push_back(contour.Edges()[j]);
    }
    const std::set<RimEdge> rim(actual.begin(),actual.end());
    const auto ownsFace=[&](Point at) {
        const auto index=ground.Index(at);
        return work.fixed.keyFrames[index] || (owners[index]!=NoBoundaryPiece && owners[index]>=firstPiece);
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
        if (!side || fill_[*side].level!=cap.datum+frame.elevation) return false;
        for (int direction=0; direction<4; ++direction) {
            const auto peer=at+Direction[direction];
            if (rim.contains({at,direction}) && (!ground.Contains(peer) || !profile_.CoversEdge(false,ownsFace(peer)))) return false;
            if (rim.contains({peer,direction^2}) && (!ground.Contains(peer) || !profile_.CoversEdge(ownsFace(peer),false))) return false;
        }
        if (work.walking) {
            WalkConnectivity::Changes proposed,previous;
            work.walking->AddGroundChange(proposed,at,profile_.SurfaceForSide(course_,*side));
            if (work.walking->Accept(proposed,previous)) return false;
            capWalkBefore.merge(previous);
        }
        owners[ground.Index(at)]=NoBoundaryPiece;
        work.cornerMerges.emplace_back(id_,at);
        return true;
    };
    try { SelectBoundaryArt(rules,result,firstPiece,seed,releaseCap); }
    catch (ContourSolveFailure& error) {
        if (!committedArcs) {
            if (work.walking) work.walking->Undo(capWalkBefore);
            abandon();
        } else error.hasLocalExchange=true;
        throw;
    }
    course_.edges_=std::move(actual);
    for (const auto& arc : selected) work.settledWindows.push_back(describe(arc));
    for (auto* connection : ports_) if (connection->Through()) connection->cut=LocateFixedCurveCut(course_,connection->ports);
    work.projectedArcs.emplace_back(id_,course_.edges_.front().high);
    work.cornerBalance=inheritedCorners;
    for (std::size_t i=firstPiece; i<result.size(); ++i) {
        work.CountCorner(result[i],1);
        for (const auto& frame : rules.Shape(result[i].shape).frames) {
            const auto at=result[i].origin+frame.offset;
            if (ground.Contains(at)) owners[ground.Index(at)]=i;
        }
    }
    if (committedArcs && !cliffApron.empty()) {
        std::fill(cliffApron.begin(),cliffApron.end(),false);
        MarkExposedApron(work,result);
    } else MarkExposedApron(work,std::span(result).subspan(firstPiece));
}

static std::vector<CurveApproach> DescribeCurveApproaches(const MapDomain& ground,std::span<const Contour> contours,
    std::span<const CurveConnection> connections,const TerrainDraft& fixed)
{
    if (connections.empty()) return {};
    std::vector<CurveApproach> approaches(fixed.keyFrames.size());
    const auto claim=[&](Point at,std::size_t contour,int distance) {
        if (!ground.Contains(at)) return;
        const auto index=ground.Index(at);
        if (fixed.keyFrames[index]) return;
        auto& approach=approaches[index];
        if (distance<approach.distance) approach={contour,distance};
        else if (distance==approach.distance && approach.contour!=contour) approach.contour=NoBoundaryPiece;
    };
    for (const auto& connection : connections) {
        const auto& contour=contours[connection.contour];
        const int count=static_cast<int>(contour.Edges().size());
        const int reach=std::max(connection.approach,connection.straightApproach);
        for (int end=0; end<2; ++end) {
            if (!connection.Uses(end)) continue;
            const auto port=connection.ports[end];
            claim(Across(port).cell,connection.contour,0);
            for (int distance=1; distance<=reach; ++distance) {
                const int station=end ? connection.cut.last+distance : connection.cut.first-distance;
                if (!contour.closed && (station<0 || station>=count)) break;
                const auto& edge=contour.Edges()[(station%count+count)%count];
                for (const auto at : {edge.high,edge.Low()}) claim(at,connection.contour,distance);
            }
        }
    }
    return approaches;
}

static std::vector<BoundaryPlacement> SolveNativeBoundaries(const MapDomain& ground,std::vector<Contour>& contours,
    const CliffRules& rules,std::span<CurveConnection> connections,const TerrainDraft& draft,
    std::span<const CurveWave> styles,std::span<BoundaryFill> fills,
    std::uint32_t seed,std::vector<bool>& cliffApron,
    const std::vector<bool>& surfaceLocks,std::vector<std::pair<std::size_t,Point>>& joinedWindows,
    std::vector<std::pair<std::size_t,Point>>& projectedArcs,std::vector<std::pair<std::size_t,Point>>& cornerMerges,
    std::span<const Contour> relief,std::span<const Contour> shores,WalkConnectivity& walking,
    std::vector<LocalWindowExchange>& exchanges,std::ostream* timings,int attempt)
{
    std::vector<BoundaryPlacement> result;
    std::vector<std::size_t> owners(draft.keyFrames.size(),NoBoundaryPiece);
    std::vector<std::vector<CurveConnection*>> keys(contours.size());
    std::vector<bool> bankEdges;
    if (std::ranges::any_of(contours,[](const Contour& contour) { return contour.waterRegion!=0; })) {
        bankEdges.resize(owners.size());
        cliffApron.resize(owners.size());
        for (const auto& contour : contours) if (ProfileFor(contour).needsFlatApron)
            for (const auto& edge : contour.Edges()) bankEdges[ground.Index(edge.high)]=true;
    }
    for (auto& connection : connections) keys[connection.contour].push_back(&connection);
    const auto approaches=DescribeCurveApproaches(ground,contours,connections,draft);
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
    CurvePavingWork work{ground,rules,draft,bankEdges,cliffApron,owners,result,joinedWindows,projectedArcs,cornerMerges,{},approaches};
    std::vector<FixedPortSeats> fixedPortSeats;
    for (const auto id : order) if (!keys[id].empty()) {
        const TerrainCurve curve(id,contours[id],ProfileFor(contours[id]),styles[id],rules.WaterTile(),keys[id]);
        curve.CollectFixedPortSeats(work,connections,fixedPortSeats);
    }
    work.fixedPortSeats=fixedPortSeats;
    work.contours=contours;
    work.styles=styles;
    work.exchanges=&exchanges;
    if (walking.Active()) work.walking=&walking;
    for (const auto id : order) {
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
                || !DiscardSmallLoop(ground,contours[id],surfaceLocks,work.walking)) {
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
    const std::vector<BoundaryPlacement>& placements,TerrainDraft& draft)
{
    for (const auto& placement : placements) for (const auto& frame : rules.Shape(placement.shape).frames) {
        const Point at=placement.origin+frame.offset;
        if (!ground.Contains(at)) continue;
        const auto index=ground.Index(at);
        if (draft.keyFrames[index] || draft.clearLandings[index])
            throw std::runtime_error("boundary overlaps fixed terrain at "+Coordinate(at));
        draft.cells[index]={placement.tile,frame.subTile,static_cast<std::uint8_t>(placement.datum+frame.elevation)};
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
    PlaceSolvedBoundaries(domain,rules,placements,preview);
    SaveMapState(stages/"blocked-macro-reach.state",domain,preview.cells);
}

void TerrainGeneration::CheckRampLandings(const MapDomain& ground,const std::vector<MapCell>& cells,
    const std::vector<RampPlacement>& ramps,int beachTile)
{
    const auto isFlatLanding=[&](const MapCell& cell,int level) {
        return (cell.tile==0 || cell.tile==beachTile) && !cell.subTile && !cell.slope && cell.elevation==level;
    };
    for (const auto& ramp : ramps) {
        const Point upper=ramp.origin+ramp.shape->upperLanding;
        const Point lower=ramp.origin+ramp.shape->lowerLanding;
        const auto& top=cells[ground.Index(upper)];
        const auto& foot=cells[ground.Index(lower)];
        if (!isFlatLanding(top,ramp.datum+4) || !isFlatLanding(foot,ramp.datum))
            throw std::runtime_error("ramp landing at "+Coordinate(upper)+" tile "+std::to_string(top.tile)
                +" height "+std::to_string(top.elevation)+" or at "+Coordinate(lower)
                +" tile "+std::to_string(foot.tile)+" height "+std::to_string(foot.elevation));
        const auto route=RampWalk(ramp);
        for (std::size_t i=1; i<route.size(); ++i) {
            const auto a=route[i-1], b=route[i];
            const auto next=std::ranges::find(Direction,b-a);
            const int dir=static_cast<int>(next-Direction.begin());
            const auto& first=cells[ground.Index(a)];
            const auto& second=cells[ground.Index(b)];
            if (next==Direction.end() || RampEdge(first.elevation,first.slope,dir)
                != RampEdge(second.elevation,second.slope,dir^2))
                throw std::runtime_error("ramp has no continuous native grade at "+Coordinate(a));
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
    CurveRegionValues* wet,std::uint32_t seed,WalkConnectivity* walking)
{
    const auto guide=course_.edges_;
    ContourEditor editor(surface,course_,locked,wet,walking);
    const auto sections=editor.ShapeRuns(wave_,seed);
    std::vector<int> offsets;
    std::map<Point,bool> permitted;
    const auto withinWave=[&](const RimEdge& edge) {
        const auto at=edge.Start();
        auto [known,added]=permitted.try_emplace(at,false);
        if (!added) return known->second;
        if (offsets.empty()) {
            offsets.reserve(guide.size());
            for (const auto& original : guide) offsets.push_back(profile_.curve.StyleOffset(wave_.At(original.high)));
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
    const CliffRules& rules,const std::vector<bool>& shoreLocks,
    std::span<const CurveWave> styles,std::uint32_t seed,WalkConnectivity* walking)
{
    auto surface=ground;
    // These courses are candidates inside first paving. The confirmed
    // guides remain the reference for port ownership and replay.
    auto actual=guides;
    auto locked=plan.keepElevation;
    locked.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    if (!water.reserve.empty()) {
        locked.resize(water.reserve.size());
        for (std::size_t i=0; i<water.reserve.size(); ++i) locked[i]=locked[i] || water.reserve[i];
    }
    for (const auto& ramp : plan.ramps)
        ProtectCurveCut(ground,guides[ramp.contour],RampConnection(ramp).cut,locked);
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
            Variation(contour.Edges().front().high,seed),walking));
        reserveApproach(contour,1);
    };
    for (std::size_t id=0; id<actual.size(); ++id) draftCurve(actual[id],locked,id);
    auto planned=plan.ramps;
    BindRampPorts(guides,actual,planned);
    auto shoreStyleLocks=shoreLocks;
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
    for (auto shore : water.shores) {
        draftCurve(shore,shoreStyleLocks,actual.size());
        actual.push_back(std::move(shore));
    }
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
    for (std::size_t i=0; i<plan.keepElevation.size(); ++i)
        clearanceLocks[i]=clearanceLocks[i] || plan.keepElevation[i];
    const auto protectCut=[&](const CurveConnection& connection) {
        ProtectCurveCut(surface,actual[connection.contour],connection.cut,clearanceLocks);
    };
    for (const auto& ramp : planned) protectCut(RampConnection(ramp));
    for (const auto& bridge : fixedBridges) for (const auto& bank : bridge.banks) protectCut(bank);
    SpaceFacingCurves(surface,actual,clearanceLocks,wet,walking);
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
    for (std::size_t i=0; i<water.protectedSurface.size(); ++i)
        shoreLocks[i]=shoreLocks[i] || water.protectedSurface[i];
    if (!wet.empty()) {
        for (std::size_t i=0; i<shoreLocks.size(); ++i) shoreLocks[i]=shoreLocks[i] || fixed.clearLandings[i];
        const auto protectEndpoints=[&](const std::vector<Point>& path) {
            if (path.empty()) return;
            for (const auto at : {path.front(),path.back()})
                if (ground.Contains(at)) shoreLocks[ground.Index(at)]=true;
        };
        for (const auto& region : water.regions) {
            // Retain mouths and junctions. The sampled centerline only
            // describes the guide within each reach.
            protectEndpoints(region.course);
            for (const auto& branch : region.tributaries) protectEndpoints(branch);
            for (const auto& course : region.joinedRivers) protectEndpoints(course);
        }
    }
    return shoreLocks;
}

std::vector<CurveConnection> FixedConnections(std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges)
{
    std::vector<CurveConnection> connections;
    connections.reserve(ramps.size()+2*bridges.size());
    for (const auto& ramp : ramps) connections.push_back(RampConnection(ramp));
    for (const auto& bridge : bridges) connections.insert(connections.end(),bridge.banks.begin(),bridge.banks.end());
    return connections;
}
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
        evidence << "active\tneighbor\tentry\texit\twithdrawn\trestored\toutcome\n";
        for (const auto& edit : exchanges)
            evidence << edit.active << '\t' << edit.neighbor << '\t' << Coordinate(edit.entry) << '\t'
                << Coordinate(edit.exit) << '\t' << edit.withdrawn << '\t' << edit.restored << '\t' << edit.outcome << '\n';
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
        candidate.emplace(DraftPavingBoundaries(ground,guides,plan,water,bridges,wet,rules,shoreLocks,styles,
            seed,walking.Active() ? &walking : nullptr));
        nextPhase("select-native-tiles");
        auto& [draftSurface,actual,ramps,workingBridges,workingWet,appliedWave]=*candidate;
        if (!stages.empty()) {
            SaveContours(stages/"paving-draft-contours.txt",actual);
            if (!ramps.empty()) SaveRamps(stages/"paving-draft-ramps.txt",ramps);
        }
        std::vector<bool> cliffApron;
        std::vector<std::pair<std::size_t,Point>> joinedWindows;
        std::vector<std::pair<std::size_t,Point>> projectedArcs;
        std::vector<std::pair<std::size_t,Point>> cornerMerges;
        auto surfaceLocks=shoreLocks;
        for (std::size_t i=0; i<plan.keepElevation.size(); ++i) surfaceLocks[i]=surfaceLocks[i] || plan.keepElevation[i];
        std::vector<BoundaryFill> fills(actual.size());
        auto connections=FixedConnections(ramps,workingBridges);
        for (const auto& junction : fixed.junctions)
            connections.insert(connections.end(),junction.bindings.begin(),junction.bindings.end());
        auto placements=SolveNativeBoundaries(domain,actual,rules,connections,fixed,styles,fills,seed,cliffApron,
            surfaceLocks,joinedWindows,projectedArcs,cornerMerges,guides,water.shores,walking,exchanges,
            curveTimings.is_open() ? &curveTimings : nullptr,attempt);
        saveExchanges();
        for (std::size_t i=0; i<ramps.size(); ++i) {
            ramps[i].first=connections[i].cut.first;
            ramps[i].last=connections[i].cut.last;
        }
        for (std::size_t i=0; i<2*workingBridges.size(); ++i) workingBridges[i/2].banks[i%2]=connections[ramps.size()+i];
        nextPhase("fit-native-windows");
        for (const auto& [id,at] : joinedWindows)
            recordRetry(attempt,"joined-native-windows","joint native selection found a non-overlapping course",id,at);
        std::vector<std::pair<std::size_t,Point>> projectedWindows;
        std::vector<std::size_t> windowOwners;
        const std::vector<bool> bankEdges;
        CurvePavingWork windows{domain,rules,fixed,bankEdges,cliffApron,windowOwners,placements,joinedWindows,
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
        FitBoundaryWindows(domain,rules,fixed,actual,placements,requiredApron,seed,searchWindow,&walking);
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
            PlaceSolvedBoundaries(domain,rules,placements,snapshot);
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
            PlaceSolvedBoundaries(domain,rules,error.settled,snapshot);
            SaveMapState(stages/"failed-native.state",domain,snapshot.cells);
        }
        if (!stages.empty() && !error.blockedCells.empty()) {
            std::ofstream blockers(stages/"paving-blockers.tsv");
            blockers << "contour\tx\ty\n";
            const std::set unique(error.blockedCells.begin(),error.blockedCells.end());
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
    CheckSolution(surface,rules,actual,placements,ramps,workingBridges,solvedWet,fixed.junctions);
    auto completed=PaintFilledRegions(filled,fixed);
    PlaceFixedTerrain(fixed,completed);
    PlaceSolvedBoundaries(surface,rules,placements,completed);
    auto beach=PaintShoreBeach(surface,rules,actual,placements,workingBridges,completed,seed);
    if (beach.blockedContour) {
        if (!stages.empty()) {
            SaveMapState(stages/"blocked-beach.state",surface,completed.cells);
            SaveBeachWidths(stages/"blocked-beach.tsv",beach.stations);
        }
        throw ContourSolveFailure(*beach.blockedContour,"shore contour "+std::to_string(*beach.blockedContour)
            +" has no room for a legal 1–2-cell beach sequence at "+Coordinate(*beach.blockedAt),beach.blockedAt);
    }
    CheckRampLandings(surface,completed.cells,ramps,rules.BeachTile());
    if (!stages.empty() && !solvedWet.empty())
        SaveWaterSurface(stages/"paved-water.tsv",surface,solvedWet,completed.cells);
    return {std::move(completed.cells),std::move(actual),std::move(ramps),std::move(workingBridges),
        std::move(placements),std::move(solvedWet),std::move(beach.stations),std::move(appliedWave)};
}
}
