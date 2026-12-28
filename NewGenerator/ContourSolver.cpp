#include "ContourSolver.h"
#include "Selection.h"
#include "ApproachSupports.h"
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
#include "TerrainRules/InteriorConnectivity.h"
#include "TerrainRules/BendRate.h"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <deque>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory_resource>
#include <numeric>
#include <optional>
#include <ranges>
#include <queue>
#include <unordered_set>
#include <set>
#include <sstream>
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
std::string EscapePavingField(std::string_view text);
}

namespace
{
void AddUniquePoint(std::vector<Point>& list,Point at)
{
    if (std::ranges::find(list,at)==list.end()) list.push_back(at);
}

}

bool PassageWitness::operator==(const PassageWitness& other) const
{
    if (contour!=other.contour || phase!=other.phase || window!=other.window
        || first!=other.first || last!=other.last || cut!=other.cut
        || obstructions.size()!=other.obstructions.size()) return false;
    for (std::size_t i=0;i<obstructions.size();++i)
        if (obstructions[i].cell!=other.obstructions[i].cell
            || obstructions[i].candidateContacts!=other.obstructions[i].candidateContacts
            || obstructions[i].pavedOwners!=other.obstructions[i].pavedOwners
            || obstructions[i].fixedContact!=other.obstructions[i].fixedContact) return false;
    return true;
}

static bool HasPavedObstruction(const PassageWitness& witness)
{
    return std::ranges::any_of(witness.obstructions,[](const auto& item){return !item.pavedOwners.empty();});
}

void IncludePassageWitness(std::vector<PassageWitness>& target,const PassageWitness& witness)
{
    if (std::ranges::find(target,witness)!=target.end()) return;
    // A broad joined window can fill the sample with candidate-only
    // cuts before the incident window contributes its movable owner.
    // Keep the same capacity, preferring evidence that can cause an edit.
    if (target.size()<64) target.push_back(witness);
    else if (HasPavedObstruction(witness)) {
        const auto free=std::find_if_not(target.rbegin(),target.rend(),HasPavedObstruction);
        if (free!=target.rend()) *free=witness;
    }
}

// Only the two lost walk faces that meet at a corner can make a
// diagonal collision part of a cut. Do not infer a collision or a
// movable owner from distance alone.
bool PassageWitness::BordersCut(Point cell) const
{
    const auto lost=[&](Point face) {
        return std::ranges::any_of(obstructions,[&](const auto& item) {
            return item.cell==face && !item.fixedContact;
        });
    };
    for (auto p:cut) {
        const int x=std::abs(p.x-cell.x),y=std::abs(p.y-cell.y);
        if (x+y==1) return true;
        if (x==1 && y==1 && lost({cell.x,p.y}) && lost({p.x,cell.y})) return true;
    }
    return false;
}

std::vector<PassageObstruction> ResolvePassageObstructions(
    const MapDomain& domain,const CliffRules& rules,
    std::span<const BoundaryPlacement> candidatePieces,
    std::span<const BoundaryPlacement> pavedPieces,
    const std::vector<bool>& fixedKeyFrames,
    const WalkPassageEvidence& evidence,std::span<const std::size_t> liveOwners)
{
    std::map<Point,bool> candidateFrames;
    for (const auto& piece : candidatePieces)
        for (const auto& f : rules.Shape(piece.shape).frames)
            candidateFrames.emplace(piece.origin+f.offset,LocalWalkGraph::FrameLevel(f,piece.datum)==MapDomain::Outside);

    std::map<Point,PassageObstruction> byCell;
    const auto inspectCell=[&](Point cell) {
        auto [it,inserted]=byCell.try_emplace(cell);
        if (!inserted) return;
        auto& obs=it->second;
        obs.cell=cell;
        const auto addProbe=[&](Point probe) {
            if (!domain.Contains(probe)) return;
            const bool sample=probe!=cell;
            if (const auto f=candidateFrames.find(probe);f!=candidateFrames.end() && (sample || f->second))
                obs.candidateContacts.push_back(probe);
            const auto index=domain.Index(probe);
            if (!fixedKeyFrames.empty() && fixedKeyFrames[index]) {
                obs.fixedContact=true;
                return;
            }
            const auto inspect=[&](const BoundaryPlacement& piece) {
                const auto& frames=rules.Shape(piece.shape).frames;
                const auto frame=std::ranges::find(frames,probe-piece.origin,&CliffFrame::offset);
                if (frame==frames.end() || (!sample && LocalWalkGraph::FrameLevel(*frame,piece.datum)!=MapDomain::Outside)) return;
                const PassageObstruction::PavedOwner owner{piece.contour,piece.origin,probe,
                    sample ? piece.datum+frame->elevation : MapDomain::Outside};
                if (std::ranges::find(obs.pavedOwners,owner)==obs.pavedOwners.end()) obs.pavedOwners.push_back(owner);
            };
            // A withdrawn section can still be in the placement vector.
            // The live footprint index owns the contact until the next splice.
            if (liveOwners.empty()) {
                for (const auto& piece : pavedPieces) inspect(piece);
            } else if (liveOwners[index]<pavedPieces.size()) {
                inspect(pavedPieces[liveOwners[index]]);
            }
        };
        addProbe(cell);
        if (const auto high=evidence.coveredBy.find(cell);high!=evidence.coveredBy.end()) addProbe(high->second);
    };
    for (const auto& c : evidence.cuts) inspectCell(c.at);
    for (const auto p : evidence.shadowGaps) inspectCell(p);
    for (const auto& e : evidence.lostEdges) {
        inspectCell(e.a);
        inspectCell(e.b);
    }
    std::vector<PassageObstruction> result;
    for (auto& [cell,obs] : byCell) {
        std::ranges::sort(obs.candidateContacts);
        std::ranges::sort(obs.pavedOwners,{},[](const auto& a){return std::tie(a.contour,a.origin.x,a.origin.y,a.frameCell.x,a.frameCell.y);});
        result.push_back(std::move(obs));
    }
    std::ranges::sort(result,{},[](const auto& a){return std::tie(a.cell.x,a.cell.y);});
    return result;
}

std::vector<PassagePieceContact> CurrentPassageContacts(
    const MapDomain& domain,const CliffRules& rules,
    std::span<const BoundaryPlacement> currentPieces,
    const std::vector<PassageWitness>& witnesses,
    std::size_t* matchedWitnesses)
{
    std::map<std::pair<std::size_t,Point>,std::size_t> indexByIdentity;
    for (std::size_t i=0;i<currentPieces.size();++i)
        indexByIdentity.emplace(std::make_pair(currentPieces[i].contour,currentPieces[i].origin),i);
    std::vector<PassagePieceContact> contacts;
    std::size_t matched=0;
    for (const auto& w : witnesses) {
        bool any=false;
        for (const auto& obs : w.obstructions) {
            for (const auto& owner : obs.pavedOwners) {
                const auto it=indexByIdentity.find({owner.contour,owner.origin});
                if (it==indexByIdentity.end()) continue;
                const std::size_t index=it->second;
                const auto& piece=currentPieces[index];
                const auto& frames=rules.Shape(piece.shape).frames;
                const auto frame=std::ranges::find(frames,owner.frameCell-piece.origin,&CliffFrame::offset);
                if (frame==frames.end() || !owner.Matches(*frame,piece.datum)) continue;
                if (std::ranges::find(contacts,PassagePieceContact{index,owner.frameCell,owner.contour})==contacts.end())
                    contacts.push_back({index,owner.frameCell,owner.contour});
                any=true;
            }
        }
        if (any) ++matched;
    }
    if (matchedWitnesses) *matchedWitnesses=matched;
    (void)domain;
    return contacts;
}

std::vector<PassagePieceContact> SelectPassageExchangeContacts(
    const MapDomain& domain,const CliffRules& rules,
    std::span<const BoundaryPlacement> currentPieces,
    const std::vector<bool>& fixedKeyFrames,
    std::span<const PassageExchangeRun> runs,
    const std::vector<PassageWitness>& witnesses,
    std::span<const Point> legacyPassageCut)
{
    (void)legacyPassageCut;
    std::vector<PassagePieceContact> result;
    for (const auto& item : CurrentPassageContacts(domain,rules,currentPieces,witnesses)) {
        bool inRun=false;
        for (const auto& run : runs)
            if (item.piece>=run.first && item.piece<run.first+run.count) { inRun=true; break; }
        if (!inRun) continue;
        const Point origin=currentPieces[item.piece].origin;
        if (domain.Contains(origin) && !fixedKeyFrames.empty() && fixedKeyFrames[domain.Index(origin)]) continue;
        if (std::ranges::find(result,item)==result.end()) result.push_back(item);
    }
    return result;
}

void AppendReconnectPassageContacts(
    const MapDomain& domain,const CliffRules& rules,
    std::span<const BoundaryPlacement> currentPieces,
    const std::vector<bool>& fixedKeyFrames,
    const std::vector<PassageWitness>& reconnectWitnesses,
    std::vector<PassagePieceContact>& blockers)
{
    for (const auto& item : CurrentPassageContacts(domain,rules,currentPieces,reconnectWitnesses)) {
        const Point origin=currentPieces[item.piece].origin;
        if (domain.Contains(origin) && !fixedKeyFrames.empty() && fixedKeyFrames[domain.Index(origin)]) continue;
        if (std::ranges::find(blockers,item)==blockers.end()) blockers.push_back(item);
    }
}

namespace
{
void IncludeContacts(NativeCollisions& contacts,std::span<const NativeContact> observed)
{
    for (const auto& hit : observed)
        if (std::ranges::find(contacts,hit)==contacts.end()) contacts.push_back(hit);
}

class ContourSolveFailure : public std::runtime_error {
public:
    ContourSolveFailure(std::size_t id,const std::string& reason,std::optional<Point> at={},
        std::optional<Point> exit={})
        : std::runtime_error(reason), contour(id), location(at), exit(exit) {}

    std::size_t contour;
    std::optional<Point> location, exit;
    std::optional<Point> interior;
    bool hasLocalExchange=false;
    bool cutAtEntry=false;
    std::vector<BoundaryPlacement> settled;
    NativeCollisions contacts;
    // Grid cells returned by LostContacts when a candidate chain cuts a
    // required walk passage, independent of static native collisions.
    std::vector<Point> passageCut;
    std::vector<PassageWitness> passageWitnesses;
    std::size_t primary=0,contactEnd=0,observedEnd=0;
    void Include(const ContourSolveFailure& span) {
        if (contacts.empty()) {
            primary=span.primary;
            contactEnd=span.contactEnd;
        }
        const auto before=contacts.size();
        IncludeContacts(contacts,span.contacts);
        if (before!=contacts.size()) observedEnd=span.contactEnd;
        for (const auto at : span.passageCut)
            if (std::ranges::find(passageCut,at)==passageCut.end()) passageCut.push_back(at);
        for (const auto& witness : span.passageWitnesses)
            IncludePassageWitness(passageWitnesses,witness);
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
    std::span<CurveConnection* const> connections,const std::function<bool(CliffPort)>& matesFit,
    const TerrainDraft& draft)
{
    // A native chain may pass under a higher plane. A provisional
    // joint there fixes its turn before the two approaches are solved
    // together. Keep both halves movable, including on curved returns.
    // Actual fixture ports and open ends bypass this filter.
    const auto seatsMeet=[&](CliffPort port) {
        if (!draft.overhead.empty()) for (auto p:{port.cell,Across(port).cell})
            if (ground.Contains(p) && draft.overhead[ground.Index(p)]) return false;
        return matesFit(port);
    };
    const auto& crossings=draft.crossings;
    const auto& rim=contour.Edges();
    const int count=static_cast<int>(rim.size());
    std::vector<Gate> gates;
    std::vector<bool> covered(count);
    // A fixed body on the short crossbar of a return can force
    // both tangents to slide. A provisional joint on either approach
    // would pin the sweep to that body. Keep the crossbar and the two
    // incident approaches together. Real sockets are never removed.
    const auto station=[&](int i) {
        return contour.closed ? (i%count+count)%count : std::clamp(i,0,count-1);
    };
    constexpr int reach=2*CliffPortApproach;
    const auto blocked=[&](Point p) {
        if (!ground.Contains(p)) return false;
        const auto k=ground.Index(p);
        return draft.keyFrames[k] && !draft.boundaryFrames[k];
    };
    // A free ring can move its start. Preserve its short, independent
    // windows instead of forcing a long return between two loose joints.
    const bool pinned=!contour.closed || !connections.empty();
    for (int i=0;pinned && i<count;++i) {
        if (!blocked(rim[i].high) && !blocked(rim[i].Low())) continue;
        const auto turn=[&](int step) {
            for (int n=1;n<=reach;++n)
                if (rim[station(i+step*n)].outward!=rim[i].outward) return n;
            return 0;
        };
        const int before=turn(-1),after=turn(1);
        if (!before || !after || before+after-1>reach) continue;
        if (rim[station(i-before)].outward!=(rim[station(i+after)].outward^2)) continue;
        for (int j=i-before-reach+1;j<i+after+reach-1;++j) covered[station(j)]=true;
    }
    constexpr int jointSpacing=8;
    const bool windingInsertion=std::ranges::any_of(connections,[](const CurveConnection* connection) {
        return connection->approach>CliffPortApproach;
    });
    const CurveConnection *initial=nullptr,*terminal=nullptr;
    // Two through-cuts can meet without an ordinary edge between them.
    // Their shared station is one fixed gate, even across the index seam.
    std::map<int,CliffPort> entries;
    for (const auto* link:connections) if (link->Through())
        entries.emplace(link->cut.first,link->ports[0]);
    for (const auto* connection : connections) {
        ConfirmCurveConnection(ground,contour,*connection);
        const auto [entry,exit]=connection->ports;
        const auto [first,last]=connection->cut;
        const bool straight=connection->straightApproach>0;
        if (connection->Through()) {
            gates.push_back({first-1,Across(entry),true,straight,connection});
            const auto next=entries.find(contour.closed ? (last+1)%count : last+1);
            if (next==entries.end()) gates.push_back({last,exit,false,straight});
            else if (Across(exit)!=next->second) throw std::logic_error("incompatible adjacent fixed ports");
        } else if (connection->Uses(1)) initial=connection;
        else terminal=connection;
        // Provisional joints leave enough space to reach both native seats.
        for (int i=first-1-connection->approach; i<=last+connection->approach; ++i) {
            if (contour.closed) covered[(i%count+count)%count]=true;
            else if (i>=0 && i<count) covered[i]=true;
        }
    }
    // A terminal seam already supplies the real end of the arc.
    // Do not ask for an empty ordinary chain beyond that socket.
    if (!contour.closed && std::ranges::none_of(gates,[](const Gate& g){return g.station==-1;})) {
        auto start=ExitAt(rim.front());
        const Point step=Direction[start.facing];
        if (initial) start=initial->ports[1];
        else while (ground.Contains(start.cell)) start.cell=start.cell-step;
        gates.push_back({-1,start,false,initial && initial->straightApproach>0,nullptr,!initial});
    }
    int last=-8;
    for (int i=0; i<count && (contour.closed || i+2<count); ++i) {
        if (covered[i]) continue;
        if (!contour.closed && (i<jointSpacing || count-1-i<jointSpacing)) continue;
        const auto& edge=rim[i];
        const auto& before=rim[(i+count-1)%count];
        const auto& after=rim[(i+1)%count];
        // A three-edge straight has a single interior station.
        // On a longer run, keep the two samples at the outgoing bend
        // together so the split does not freeze the start of a return.
        const bool straight=edge.outward==before.outward && edge.outward==after.outward &&
            (before.outward!=rim[(i+count-2)%count].outward || after.outward==rim[(i+2)%count].outward);
        if (straight && count>2*CliffPortApproach) {
            // A three-edge straight may itself be a step in a hairpin.
            // Keep that step inside one window if either adjoining arm
            // returns to the seam before leaving the socket approach.
            const auto tangent=edge.End()-edge.Start();
            const auto forward=[&](Point delta) { return tangent.x*delta.x+tangent.y*delta.y>0; };
            const auto from=rim[(i+count+1-CliffPortApproach)%count].Start();
            const auto to=rim[(i+CliffPortApproach)%count].End();
            if (!forward(edge.End()-from) || !forward(to-edge.End())) continue;
            // A one-cell return can share the low approach while a second
            // return consumes the two rows of the upper shelf. In that
            // case neither side has room to swing a provisional mate.
            // A fold with an open back still admits a useful joint.
            bool folded=false;
            for (int step=2;step<=2*CliffPortApproach;++step) for (int sign:{-1,1}) {
                const int j=i+sign*step;
                if (!contour.closed && (j<0 || j>=count)) continue;
                const auto& other=rim[(j+count)%count];
                if (other.outward!=(edge.outward^2) || other.Low()!=edge.Low()) continue;
                if (!contour.closed && j+1>=count) continue;
                const auto& along=rim[(j+count+1)%count];
                if (other.outward==along.outward && before.Low()==along.Low()) folded=true;
            }
            if (folded && std::ranges::any_of(rim,[&](const RimEdge& opposite) {
                return opposite.outward==(edge.outward^2) &&
                    opposite.high==edge.high-Direction[edge.outward];
            })) continue;
        }
        // A transverse contact can lie on a short return with no
        // three-edge straight. Use the same provisional seam there
        // when both adjoining mates fit. It can be withdrawn as usual.
        if (!straight && std::ranges::none_of(crossings,[&](const CurveCrossing& crossing) {
            const auto axis=crossing.last-crossing.first;
            const auto normal=edge.Low()-edge.high;
            return crossing.owner==contour.waterRegion && (axis.x*normal.x+axis.y*normal.y)!=0 &&
                crossing.Touches(edge);
        })) continue;
        if (i-last<jointSpacing) continue;
        if (std::ranges::any_of(gates,[&](const Gate& gate) {
            const int gap=std::abs(i-gate.station);
            // Provisional joints on either side of a ring's indexing seam
            // need the same ordinary span as two consecutive joints. A real
            // fixture already defines its allowed approach in covered[].
            const int minimum=connections.empty() && contour.closed ? jointSpacing : CliffPortApproach;
            return (contour.closed ? std::min(gap,count-gap) : gap)<minimum;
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
        auto seat=port;
        if (!seatsMeet(port)) {
            // A straight may pass through an open plot. Transfer its
            // provisional split to the first clear parallel section,
            // keeping both native mates and the original station.
            const auto reserved=[&](Point p){return ground.Contains(p) && draft.OpenGround(ground.Index(p));};
            if (!straight || (!reserved(edge.high) && !reserved(edge.Low()))) continue;
            const auto normal=Direction[edge.outward];
            const auto distance=[&](Point p,Point dir) {
                int d=0;
                while (d<=2*CliffPortApproach && reserved(p)) {p=p+dir;++d;}
                return d;
            };
            const auto step=distance(edge.Low(),normal)>distance(edge.high,Point{}-normal) ? Point{}-normal : normal;
            bool found=false;
            for (int d=1;d<=2*CliffPortApproach;++d) {
                seat.cell=seat.cell+step;
                if (!ground.Contains(seat.cell)) break;
                if (!reserved(seat.cell) && !reserved(Across(seat).cell) && seatsMeet(seat)) {found=true;break;}
            }
            if (!found) continue;
        }
        gates.push_back({i,seat});
        last=i;
    }
    // On a tightly bent run there may be no three-edge straight. Find
    // provisional ports where neither adjoining station immediately turns back.
    if (contour.closed && connections.empty() && gates.size()<2 && count>=2*jointSpacing) {
        for (int i=0; i<count; ++i) {
            const auto& edge=rim[i];
            const auto& neighbor=rim[(i+1)%count];
            if (covered[i] || edge.outward==(neighbor.outward^2)) continue;
            if (std::ranges::any_of(gates,[&](const Gate& gate) {
                const int gap=std::abs(i-gate.station);
                return std::min(gap,count-gap)<jointSpacing;
            })) continue;
            const auto port=ExitAt(edge);
            if (seatsMeet(port)) gates.push_back({i,port});
        }
    }
    if (!contour.closed && std::ranges::none_of(gates,[&](const Gate& g){return g.station==count-1;})) {
        auto finish=ExitAt(rim.back());
        const Point step=Direction[finish.facing];
        if (terminal) finish=Across(terminal->ports[0]);
        else while (ground.Contains(finish.cell+step)) finish.cell=finish.cell+step;
        gates.push_back({count-1,finish,false,terminal && terminal->straightApproach>0,nullptr,!terminal});
    }
    std::ranges::sort(gates,{},&Gate::station);
    // An oblique or winding guide can turn all the way around a face
    // without a single three-edge straight. The shortest chain between
    // the two remaining sockets would then cut off that face. Subdivide
    // by the greatest deviation from the finite chord, choosing an actual
    // two-sided seam outside the approaches. These are ordinary movable
    // joints, with the same local exchange rules as those above.
    // A new bend can itself separate two approaches. It needs both
    // sockets' clear lengths, but no intervening straight run.
    constexpr int bendSpace=2*CliffPortApproach;
    if (!gates.empty() && count>=2*bendSpace) {
        // A leading gate has station -1. On an open course the last
        // edge is the other terminal, not the edge before this gate.
        // Wrapping here invents a bend near the first real socket.
        const auto vertex=[&](int i) {
            if (i<0 && !contour.closed) return rim.front().Start();
            return rim[(i+count)%count].End();
        };
        const auto refine=[&](auto&& self,int first,int last) -> void {
            if (last-first<2*bendSpace) return;
            const auto a=vertex(first),chord=vertex(last)-a;
            const auto dot=[](Point p,Point q){return p.x*q.x+p.y*q.y;};
            const auto length2=dot(chord,chord);
            int split=-1;
            double far=CliffPortApproach*CliffPortApproach;
            for (int i=first+bendSpace;i<=last-bendSpace;++i) {
                const int index=i%count;
                if (covered[index]) continue;
                const auto v=vertex(i)-a;
                const double t=length2 ? std::clamp(double(dot(v,chord))/length2,0.,1.) : 0.;
                const auto x=v.x-t*chord.x,y=v.y-t*chord.y;
                if (x*x+y*y<=far) continue;
                const auto tangent=rim[index].End()-rim[index].Start();
                if (dot(tangent,vertex(i)-vertex(i-CliffPortApproach))<=0 ||
                    dot(tangent,vertex(i+CliffPortApproach)-vertex(i))<=0) continue;
                const auto port=ExitAt(rim[index]);
                if (!seatsMeet(port)) continue;
                split=i;
                far=x*x+y*y;
            }
            if (split<0) return;
            gates.push_back({split%count,ExitAt(rim[split%count])});
            self(self,first,split);
            self(self,split,last);
        };
        const int roots=int(gates.size());
        for (int i=0;i<roots;++i) {
            if (gates[i].fixedSpanAfter || (!contour.closed && i+1==roots)) continue;
            const int end=i+1==roots ? gates.front().station+count : gates[i+1].station;
            refine(refine,gates[i].station,end);
        }
        if (int(gates.size())!=roots) std::ranges::sort(gates,{},&Gate::station);
    }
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
        if (!joint.shape->traceSockets || joint.bindings.empty()) continue;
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

// The distance preference and collision attribution use the same guide
// stations, including both sides of a diagonal turn.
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

    void Append(RunState& run) const {
        run={start.singleHeading ? ContinueRun(run.heading,start.run.heading) : tail,offset ? run.offsets+1 : 0};
    }
};

struct Step {
    Point origin;
    std::size_t shape;
    CliffPort next;
    RunState run;
};

// Freedom belongs to the original terminal. A newly exposed joint
// always binds to its retained neighbour, even on the map boundary.
struct OpenTerminals {
    bool entry=false,exit=false;
    int width=1,directions=4;
};

struct ReturnApproach;

struct EditableArc {
    std::span<const BoundaryPlacement> oldPieces;
    const BoundaryPlacement* anchor;
    const BoundaryWindowCommit& commit;
    BoundaryFrameLookup remainingFrames{};
    bool straightEntry=false, straightExit=false;
    std::span<const Point> excluded{};
    OpenTerminals open{};
    std::optional<std::size_t> finalOpening{};
    const ReturnApproach* returnTo=nullptr;
    BendRate rate{};
    struct Enclosure {
        Point center; // doubled map coordinates
        int winding;
        // A confirmed face is measured on the final directed boundary.
        // The centreline of a wide piece can pass on either side of it.
        bool preference=false;
    };
    std::optional<Enclosure> enclosure{};
    // Extra independent lobes of the reference arc. Their crossing parities
    // order paths; only the exact projected sweep decides acceptance.
    std::vector<Enclosure> lobes{};
    std::vector<Point>* passageCut=nullptr;
    std::vector<Point>* outlineCut=nullptr;
    const RetainedArc* retained=nullptr;
    std::span<const RimEdge> projectionGuide{};
    // Last rejection witness produced by this commit, for diagnostics.
    const PassageWitness* const* failureWitness=nullptr;
};

struct PavedArcWindow {
    std::size_t contour;
    CliffPort entry, exit;
    RunState incoming, closing;
    ContourHistory history;
    std::span<const RimEdge> edges;
    std::vector<RimEdge> guide;
    bool straightEntry,straightExit;
    std::size_t first,past;
    bool wholeRing=false;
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
            NativeRun(shape,piece.entry).Append(incoming);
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
            begin==0 && run->straightEntry,end==native.Size() && run->straightExit,
            start,runStart+end,false,{native.Free(begin),native.Free(end)}};
    }
};

struct ReconnectedArc {
    ProjectedArc arc;
    std::vector<BoundaryPlacement> pieces;
    std::string dryContacts;
};

struct FixedPortSeats {
    CliffPort port;
    std::size_t contour;
    using Footprints=std::vector<std::vector<Point>>;
    Footprints footprints;
    int sharedReach=0;
    std::optional<Point> flatSide;
};

// A cut in a free ring has two incident directions. Keep its incoming
// physical alternatives separate from the permanent fixture preferences.
// The closing window consumes this seat and never guards itself.
struct ReturnApproach {
    FixedPortSeats seat;
    ApproachSupports index;

    ReturnApproach(const MapDomain& domain,FixedPortSeats incoming)
        : seat(std::move(incoming)),index(std::span<const FixedPortSeats>(&seat,1)) {
        index.IndexCells(std::span<const FixedPortSeats>(&seat,1),[&](Point p){return domain.Index(p);});
    }
};

struct PendingWithdrawal {
    std::vector<FixedPortSeats> seats;
    ObstructingSegment hit;
    std::size_t requester,depth,limit;
    std::vector<RimEdge> before,after,exposed;
    PavedArcWindow window{};
    std::size_t releasedFirst=0,releasedPast=0;
    RetainedArc retained;
    std::optional<ReconnectedArc> repair;

    PendingWithdrawal(ObstructingSegment segment,std::size_t active,std::size_t level)
        : hit(segment),requester(active),depth(level),limit(std::max<std::size_t>(15,3*hit.Ordinary())) {}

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
    std::string dryContacts;
};

std::string Coordinate(Point at);
std::string PavingEnv(const char* name);

struct NativeSeat {
    CliffPort next;
    std::vector<Point> cells;
    std::size_t shape;
    Point origin;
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

// A free ring can move its start. A single mate can turn out of a
// pocket that the closing approach cannot enter. Leave the whole bend
// movable when either lead already meets a settled chain.
bool FreeClosingApproaches(const MapDomain& ground,std::span<const std::size_t> owners,CliffPort port)
{
    for (auto end : {port,Across(port)}) {
        auto p=end.cell;
        for (int j=1;j<CliffPortApproach;++j) {
            p=p-GridStep(end.facing);
            if (ground.Contains(p) && owners[ground.Index(p)]!=NoBoundaryPiece) return false;
        }
    }
    return true;
}

BendRate ThroughRate(const PathCurve&,const PathIncidence&,const std::map<std::size_t,int>&,const MapDomain&);
// Valid for one immutable paving window. A cut records only positions
// whose loss was actually tested in a failed port search.
using PathCuts=std::map<std::size_t,std::vector<std::vector<Point>>>;
struct PathSupport {
    const PathGraph* paths=nullptr;
    struct Connection {
        const PathCurve* path;
        int turnLimit;
        std::vector<Point> footprint;
    };
    std::vector<Connection> open;
    std::unordered_map<std::size_t,std::vector<std::size_t>> users;
    bool ready=false;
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
    // The physical map bounds and catalogue are constant for this pass.
    mutable std::map<std::tuple<BoundaryFamily,int,bool,bool>,std::vector<CliffPort>> perimeterPorts;
    ApproachSupports approaches;
    // A bridge mouth requires a walkable frame at the actual socket
    // elevation. A different piece cannot repair a non-walkable native
    // frame once it owns this cell. Keep uncovered ground and walkable
    // shore frames eligible; test complete routes after joining the arc.
    // Index only declared endpoints. Their required planes are independent
    // of the editable contour, the owner array and any filled surface.
    std::unordered_map<std::size_t,int> landingRequirements=[&] {
        std::unordered_map<std::size_t,int> requirements;
        requirements.reserve(fixed.walkLandings.size());
        for (const auto& end : fixed.walkLandings)
            if (domain.Contains(end.at)) requirements.insert_or_assign(domain.Index(end.at),end.level);
        return requirements;
    }();
    // The path can use a single lane of a fixed landing. Its other
    // lanes must keep the same walkable plane when a boundary meets
    // the socket. The road itself is free to occupy that surface.
    void RequireLandingPlanes() {
        const auto& planes=domain.fixtures.All().landings;
        landingRequirements.reserve(planes.size()+landingRequirements.size());
        for (auto [at,level]:planes.Cells())
            if (domain.Contains(at)) landingRequirements.emplace(domain.Index(at),level);
    }
    // A negative index only. RequiresFrame and Blocks still resolve
    // every declared contact against the current port and live owners.
    // ReserveNativeContacts can add declarations, so build this only
    // once the fixture registrations for this pass are complete.
    std::vector<bool> declaredContacts;
    int RetainedRepeats(const CliffShape& shape,Point origin,int datum,int tile) const {
        if (fixed.retainedArt.empty()) return 0;
        int repeats=0;
        for (const auto port : shape.ports) {
            const auto mate=Across(At(port,origin));
            const auto it=fixed.retainedArt.find({shape.family,mate,datum});
            if (it!=fixed.retainedArt.end() && it->second==tile) ++repeats;
        }
        return repeats;
    }
    void SetApproaches(std::span<const FixedPortSeats> seats) {
        declaredContacts.assign(std::size_t(domain.Extent())*domain.Extent(),false);
        fixtures.VisitBlocked([&](Point p) {
            if (domain.Contains(p)) declaredContacts[domain.Index(p)]=true;
        });
        for (const auto& end : landingRequirements) declaredContacts[end.first]=true;
        fixedPortSeats=seats;
        approaches=ApproachSupports(seats,&FixedPortSeats::contour);
        approaches.IndexCells(seats,[&](Point p){return domain.Index(p);});
    }
    WalkConnectivity* walking=nullptr;
    PathSupport pathSupport;
    std::span<Contour> contours{};
    std::span<const CurveWave> styles{};
    std::vector<PavedRun> pavedRuns;
    std::vector<LocalWindowExchange>* exchanges=nullptr;
    std::vector<PendingWithdrawal*> pending;
    // Not a footprint. A yet unlaid curve contributes only a preference
    // for leaving its incident edges open until it gets its own turn.
    std::vector<unsigned> upcoming,apronCompetition;
    std::optional<std::size_t> constrainedArm{};
    void Announce(std::span<const GuideStation> guide,bool closed,bool add,bool competes=false) {
        if (upcoming.empty()) upcoming.resize(owners.size());
        if (competes && apronCompetition.empty()) apronCompetition.resize(owners.size());
        VisitGuideContacts(guide,closed,[&](Point p) {
            if (!domain.Contains(p)) return;
            auto& count=upcoming[domain.Index(p)];
            if (add) ++count;
            else --count;
            if (competes) {
                auto& other=apronCompetition[domain.Index(p)];
                if (add) ++other;
                else --other;
            }
        });
    }
    std::span<const MapCell> committed{};
    std::ostream* trace=nullptr;
    std::ostream* passageLog=nullptr;
    std::ostream* passageWitnessLog=nullptr;
    std::ostream* passageOwnerLog=nullptr;
    std::ostream* originDiagLog=nullptr;
    std::size_t passageWitnessSerial=1;
    // Learned severed-walk frame contacts per contour, shared across the
    // windows and reconnect searches of the same curve pass. Each entry is
    // only a preference input for the existing frontier budget.
    mutable std::map<std::size_t,std::vector<std::vector<Point>>> knownPassageCuts;
    // Keep the actual blocked subcell as well as the owner's identity.
    // Aligned with knownPassageCuts; an empty list marks a candidate-only
    // cut, which stays valid across withdrawals.
    mutable std::map<std::size_t,std::vector<std::vector<PassageObstruction::PavedOwner>>> knownPassageDependencies;
    mutable std::map<std::size_t,std::vector<std::vector<Point>>> knownOutlineCuts;
    std::string_view stage{};
    std::size_t section=0;
    // Frozen paving-window capture and replay. The serial counts every
    // production window solve in this curve pass so a snapshot addresses one
    // exact call; the directory is empty unless the run records stages.
    std::filesystem::path frozenDir;
    std::size_t windowSerial=0;
    std::filesystem::path stagesDir;
    std::size_t transactionSerial=0;
    std::size_t sampleWindow=0;
    int sampleCount=0;
    mutable std::map<std::pair<std::size_t,std::uint64_t>,std::pair<std::size_t,std::size_t>> cutOrigins;

    bool OwnsObstruction(const PassageObstruction::PavedOwner& owner) const {
        if (!domain.Contains(owner.frameCell) || owners.empty()) return false;
        const auto index=owners[domain.Index(owner.frameCell)];
        if (index>=pieces.size()) return false;
        const auto& piece=pieces[index];
        if (piece.contour!=owner.contour || piece.origin!=owner.origin) return false;
        const auto& frames=catalog.Shape(piece.shape).frames;
        const auto frame=std::ranges::find(frames,owner.frameCell-piece.origin,&CliffFrame::offset);
        return frame!=frames.end() && owner.Matches(*frame,piece.datum);
    }

    void Trace(std::size_t id,std::string_view event,CliffPort port,Point origin,std::size_t shape,
        std::string_view reason,std::optional<Point> blocked,std::size_t first,std::size_t past) const {
        if (!trace) return;
        // Large road domains can record hundreds of thousands of rows.
        // Keep every rejection, with one stream write per complete row.
        std::string row;
        row.reserve(stage.size()+event.size()+reason.size()+128);
        const auto number=[&](auto value) {
            char digits[32];
            const auto end=std::to_chars(digits,digits+sizeof(digits),value).ptr;
            row.append(digits,end);
            row+='\t';
        };
        row.append(stage); row+='\t';
        number(id); number(section);
        row.append(event); row+='\t';
        number(port.cell.x); number(port.cell.y); number(port.facing);
        number(origin.x); number(origin.y); number(shape);
        row.append(reason); row+='\t';
        if (blocked) { number(blocked->x); number(blocked->y); }
        else row+="\t\t";
        number(first); number(past);
        row.back()='\n';
        trace->write(row.data(),static_cast<std::streamsize>(row.size()));
    }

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
                walking->AddArcChange(bare,at,profile.SurfaceForSide(otherCourse,side),contour,side);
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
            &shape,&curve};
    }

};

// Use the same geometric neighbourhood both when seeing two contacts
// together and when the first withdrawal exposes the second contact.
struct WithdrawalCorridor {
    std::set<Point> cells,editable;
    WithdrawalCorridor(const MapDomain& domain,std::span<const RimEdge> guide) {
        VisitGuideContacts(BoundaryStations(guide),false,[&](Point p){cells.insert(p);});
        for (auto p : cells) VisitClearanceVicinity(domain,p,[&](Point at){editable.insert(at);},CliffPortApproach);
    }
    bool Reaches(const CurvePavingWork& work,const ObstructingSegment& hit,std::size_t i) const {
        if (hit.run->native.Joint(i).cap) return true;
        const auto& piece=work.pieces[hit.runStart+i];
        return std::ranges::any_of(work.catalog.Shape(piece.shape).frames,[&](const auto& frame) {
            return editable.contains(piece.origin+frame.offset);
        });
    }
};

// Only an actual rejected frame can initiate a request. Follow that
// contact along the piece chain, including portions of the guide hidden
// behind the first collision in the reverse traversal.
std::optional<ObstructingSegment> LocateObstruction(const CurvePavingWork& work,
    std::span<const ObstructingSegment> runs,const NativeCollisions& collisions,
    const WithdrawalCorridor& area,const std::set<std::size_t>& locked,std::size_t primary=0,
    const std::deque<PendingWithdrawal>* open=nullptr)
{
    const auto& corridor=area.cells;
    const auto& editable=area.editable;
    // A flood of a closed component sees its whole perimeter.
    // Attribute the request to the encounters along the actual arc
    // before considering the remote side of the same obstacle.
    const bool local=std::ranges::any_of(collisions,[&](const auto& item) {
        return !locked.contains(item.contour) && editable.contains(item.cell);
    });
    // Count real collisions and actual guide contacts together. A
    // single guide cell need not outweigh the whole obstruction.
    const auto impact=[](const ObstructingSegment& hit) {
        // With two movable ends the entire blocking interval can
        // relocate, without creating any additional retained joint.
        const auto& arc=hit.run->native;
        const bool mobile=arc.Free(hit.first) && arc.Free(hit.past);
        return std::tuple{hit.primary!=0, mobile, hit.hits+hit.direct, hit.direct};
    };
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
            if (local && !editable.contains(contact.cell)) continue;
            ++contacts[contact.piece-base];
            direct[contact.piece-base]+=corridor.contains(contact.cell);
        }
        std::vector<bool> onGuide(size);
        for (std::size_t i=0; i<size; ++i) {
            const auto& piece=work.pieces[base+i];
            const auto& shape=work.catalog.Shape(piece.shape);
            onGuide[i]=std::ranges::any_of(shape.frames,[&](const CliffFrame& frame) {
                const auto p=piece.origin+frame.offset;
                return corridor.contains(p);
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
                } else if (previous!=size && !area.Reaches(work,hit,i)) previous=size;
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
            if (!best || impact(hit)>impact(*best)) best=hit;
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

    // A reverse search can reveal one end of a blocking run at a
    // time. Do not turn the intervening ordinary frames into fixed
    // sockets. Absorb them only inside this request's original reach
    // and limit, without moving across a separate pending window.
    PendingWithdrawal* Include(const ObstructingSegment& hit,std::size_t first,const WithdrawalCorridor& area) {
        for (auto i=first;i<requests.size();++i) {
            auto& current=requests[i];
            if (current.hit.run!=hit.run) continue;
            auto joined=current.hit;
            const auto begin=std::min(hit.past,joined.past),end=std::max(hit.first,joined.first);
            joined.first=std::min(joined.first,hit.first);
            joined.past=std::max(joined.past,hit.past);
            const auto& native=joined.run->native;
            if (joined.Ordinary()>current.limit ||
                native.Joint(joined.first).port==native.Joint(joined.past).port) continue;
            if (std::ranges::any_of(requests,[&](const auto& part) {
                return &part!=&current && part.hit.run==joined.run &&
                    joined.first<=part.hit.past && joined.past>=part.hit.first;
            })) continue;
            auto gap=begin;
            while (gap<end && area.Reaches(work_,joined,gap)) ++gap;
            if (gap!=end) continue;
            current.hit=joined;
            return &current;
        }
        return nullptr;
    }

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

    bool Expand(ObstructingSegment& hit,const PendingWithdrawal& current,bool preferExit=false) const {
        // One expansion exposes two more ordinary pieces at each end.
        // A cap travels with its mate. Siblings and fixed ends still stop
        // that side independently, even in the middle of the second pair.
        const auto count=hit.Ordinary();
        for (int pair=0; pair<2; ++pair) {
            const auto available=current.limit-hit.Ordinary();
            if (available==1 && preferExit && Extend(hit,current,available,false,true)) break;
            if (!Extend(hit,current,available,true,true)) break;
        }
        return hit.Ordinary()!=count;
    }

    // Only the immediately adjoining ordinary piece (including its
    // caps) belongs to this cut. An untouched piece between collisions
    // remains a mate for the two independently exposed runs.
    bool Reaches(const PendingWithdrawal& part,bool left,const NativeCollisions& frontier) const {
        auto range=part.hit;
        if (!Extend(range,part,part.limit-range.Ordinary(),left,!left)) return false;
        const auto first=range.runStart+(left ? range.first : part.hit.past);
        const auto past=range.runStart+(left ? part.hit.first : range.past);
        return std::ranges::any_of(frontier,[&](const auto& c) {
            return first<=c.piece && c.piece<past;
        });
    }

    void ProtectOthers(const PendingWithdrawal* current=nullptr) {
        work_.pending.clear();
        for (auto& arc : requests) if (!arc.repair && &arc!=current) work_.pending.push_back(&arc);
    }
    ~NativeExchange() { work_.pending.clear(); }

    void Record(const PendingWithdrawal& request,std::string outcome,std::size_t joinedPieces=0) {
        if (!work_.exchanges) return;
        const auto& window=request.window;
        const auto& hit=request.hit;
        const auto& native=hit.run->native;
        work_.exchanges->push_back({request.requester,hit.run->contour,window.entry.cell,window.exit.cell,
            window.past-window.first,request.repair ? request.repair->pieces.size() : joinedPieces,std::move(outcome),
            request.depth,hit.Ordinary(),request.limit,
            native.Joint(hit.past).source-native.Joint(hit.first).source,window.edges.size(),false,
            static_cast<std::size_t>(std::ranges::count_if(requests,[&](const auto& p) {
                return !p.repair && (!joinedPieces || &p!=&request);
            })),
            request.repair ? request.repair->dryContacts : std::string{}});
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
        w.pathSupport.ready=false;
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
    void Pave(CurvePavingWork& work,std::uint32_t seed) const;
    bool TryWindow(const CurvePavingWork& work,BoundaryWindow window,const EditableArc& edit,std::uint32_t seed) const;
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
        NativeCollisions blockers;
        bool cutAtEntry=false;
    };

    // One production paving window: the complete input of a SelectTiles call
    // and the actual outcome of its commit checks. Freeze and replay both use
    // these structures so a recorded window is executed by the same code.
    struct PavingWindowRequest {
        enum class Mode { Main, Reconnect };
        PavedArcWindow window{};
        RetainedArc retained;
        std::optional<FixedPortSeats> closureSeat;
        std::vector<Point> opening;
        bool closing=false;
        Point firstExitCell{}, lastExitCell{};
        std::optional<Point> interior;
        std::string witnessPhase="main";
        std::string windowLabel;
        // Reconnect windows project against the original guide while the
        // selection follows the available one, then select art for the chain.
        Mode mode=Mode::Main;
        std::vector<RimEdge> originalGuide;
        std::optional<std::size_t> finalOpening;
        NativeExchange* exchange=nullptr;
    };
    struct PavingWindowOutcome {
        Selection selection;
        std::optional<ProjectedArc> projected;
        WalkConnectivity::Changes previousWalk;
        std::string attachment;
        std::vector<Point> cut, outlineCut, passageCutPoints;
        std::vector<PassageWitness> windowWitnesses;
        std::optional<ReconnectedArc> reconnected;
        std::string rejected;
    };
    PavingWindowOutcome SolvePavingWindow(CurvePavingWork& work,PavingWindowRequest& request,std::uint32_t seed) const;
    static std::string EncodePavingRequest(const PavingWindowRequest& request,std::size_t serial,std::size_t contour,
        int datum,int family,std::uint32_t seed,const std::string& digest);
    static bool DecodePavingRequest(const std::string& text,PavingWindowRequest& request,std::size_t& serial,
        std::size_t& contour,int& datum,int& family,std::uint32_t& seed,std::string& digest,std::uint32_t& version);
    static std::string EncodePavingOutcome(const PavingWindowOutcome& outcome);
    static std::string PavingStateDigest(const CurvePavingWork& work);
    Selection SelectTiles(const CurvePavingWork& work,CliffPort start,CliffPort goal,std::span<const GuideStation> guide,RunState incoming,
        RunState closing,const ContourHistory& history,std::span<const Point> opening,
        bool wholeRing,const EditableArc& edit,const CurveWave& wave,std::uint32_t seed,
        GuideFit fit=GuideFit::Natural) const;
    std::optional<BoundaryPlacement> MergeNativePieces(const CliffRules& rules,
        const BoundaryPlacement& a,const BoundaryPlacement& b,const BoundaryPlacement* cap=nullptr) const;
    void SelectBoundaryArt(const CurvePavingWork& work,std::vector<BoundaryPlacement>& pieces,std::size_t first,std::uint32_t seed,
        const std::function<bool(const BoundaryPlacement&)>& releaseCap={}) const;
    std::optional<ProjectedArc> ProjectArc(const CurvePavingWork& work,std::span<const RimEdge> original,
        std::span<const RimEdge> guide,const NativeBoundaryChain& chain,const RetainedArc& retained,
        std::string* rejection=nullptr) const;
    std::vector<RimEdge> AvailableGuide(const CurvePavingWork& work,const PavedArcWindow& window,
        std::span<const RimEdge> course,const RetainedArc& retained) const;
    std::optional<WalkRejection> CheckPassages(CurvePavingWork& work,const ProjectedArc& arc,
        std::span<const BoundaryPlacement> pieces,WalkConnectivity::Changes& previous,std::vector<Point>& cut,
        WalkPassageEvidence* evidence=nullptr) const;
    void RefreshSeats(const CurvePavingWork& work,PendingWithdrawal& part) const;
    std::optional<ReconnectedArc> ReconnectWindow(CurvePavingWork& work,const PendingWithdrawal& part,
        const RetainedArc& retained,std::uint32_t seed,
        std::string& failure,NativeCollisions& blockers,NativeExchange& exchange,
        std::vector<PassageWitness>* passageWitnesses=nullptr) const;
    bool FitsNativeFootprint(const CurvePavingWork& work,const CliffShape& shape,const CliffFrame& frame,Point at,
        const ArcAccess& access,const BoundaryFrameLookup& remaining={},bool* reserved=nullptr) const;
    std::vector<NativeSeat> NativeSeatFootprints(const CurvePavingWork& work,CliffPort port,bool entering,
        const ArcAccess& access={},bool paired=false,bool exterior=false) const;
    bool PreservesPaths(CurvePavingWork& work,std::span<const BoundaryPlacement> pieces,PathCuts& cuts) const;
    bool NativePortReachable(const CurvePavingWork& work,CliffPort start,CliffPort goal,
        const std::function<bool(Point)>& blocked,std::vector<Point>& certificate,
        bool straightEntry=false,bool straightExit=false,int localMargin=0,int turnLimit=-1,OpenTerminals open={}) const;
    FixedPortSeats ApproachAt(const CurvePavingWork& work,CliffPort port,bool entering,bool paired,
        std::optional<CliffPort> opposite={}) const;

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

// Static, physical occupancy only. Missing ordinary pieces, possible
// aprons and estimated levels or materials do not occupy cells. An actual
// deck can share its projection with a frame strictly below the deck.
bool TerrainCurve::FitsNativeFootprint(const CurvePavingWork& work,const CliffShape& shape,const CliffFrame& frame,Point at,
    const ArcAccess& access,const BoundaryFrameLookup& remaining,bool* reserved) const
{
    const auto i=work.domain.Index(at);
    if (work.fixed.clearLandings[i] && !CliffRules::Material(shape.family)) return false;
    const bool declared=work.declaredContacts.empty() || work.declaredContacts[i];
    if (declared && !work.landingRequirements.empty()) {
        const auto end=work.landingRequirements.find(i);
        if (end!=work.landingRequirements.end()) {
            // A pending road is tested while the landing planes are still
            // active. Its own flat traffic surface can carry the landing.
            // The boundary-only predicate would reject that very first row.
            const bool road=CliffRules::Material(shape.family) && !frame.slope;
            const int level=road && NativeSurface{frame.terrain,0}.Wheel()
                ? datum_+frame.elevation : LocalWalkGraph::FrameLevel(frame,datum_);
            if (level!=end->second) return false;
        }
    }
    if (work.fixed.OverlapsNative(i,datum_,shape,frame) || (remaining && remaining(at).frame)) return false;
    // The fixture also requires a flat passage below its occupied
    // plane. The upper lip of a lower step is not a flat passage.
    if (!work.fixed.overhead.empty() && work.fixed.overhead[i] &&
        (frame.slope || (profile_ && profile_->heightStep))) return false;
    // Once a surface is committed its remaining clearance is physical.
    // Borrowed guide preferences have been released by the owner.
    if (!work.committed.empty() && (work.committed[i].tile || work.committed[i].slope
        || work.fixed.clearLandings[i])) return false;
    if (declared && work.fixtures.RequiresFrame(at,access)) return false;
    if (reserved) *reserved=work.fixed.clearLandings[i] || (declared && work.Blocked(at,access,remaining));
    return true;
}

std::vector<NativeSeat> TerrainCurve::NativeSeatFootprints(const CurvePavingWork& work,CliffPort port,bool entering,
    const ArcAccess& access,bool paired,bool exterior) const
{
    std::vector<NativeSeat> seats;
    const auto& catalog=work.catalog;
    const auto& ground=work.domain;
    const auto& turns=entering ? catalog.Entering(port,family_) : catalog.Leaving(port,family_);
    for (const auto& turn : turns) {
        const auto& shape=catalog.Shape(turn.shape);
        if (paired && !StraightNativeMate(shape)) continue;
        const int nearEnd=entering ? turn.entry : turn.entry^1;
        const auto origin=port.cell-shape.ports[nearEnd].cell;
        if (!shape.VisiblePorts(ground,origin) && !(exterior && shape.EdgeContact(ground.Bounds(),origin,origin))) continue;
        std::vector<Point> cells;
        std::size_t clipped=0;
        for (const auto& frame : shape.frames) {
            const auto at=origin+frame.offset;
            // Use the same visible footprint as SelectTiles. A clipped
            // frame contributes neither occupancy nor a collision.
            if (!ground.Contains(at)) {
                ++clipped;
                continue;
            }
            const auto index=ground.Index(at);
            if (work.owners[index]!=NoBoundaryPiece) break;
            if (!FitsNativeFootprint(work,shape,frame,at,access)) break;
            cells.push_back(at);
        }
        if (cells.empty() || cells.size()+clipped!=shape.frames.size()) continue;
        const auto next=Across(At(shape.ports[nearEnd^1],origin));
        seats.push_back({next,std::move(cells),turn.shape,origin});
    }
    return seats;
}

// Necessary condition for an outstanding connection. Each directed step
// uses a real visible footprint, but different steps may overlap and no
// run or style constraints are imposed. A positive result is only a
// replaceable witness. It never reserves a route or commits any tile.
bool TerrainCurve::NativePortReachable(const CurvePavingWork& work,CliffPort start,CliffPort goal,
    const std::function<bool(Point)>& blocked,std::vector<Point>& certificate,
    bool straightEntry,bool straightExit,int localMargin,int turnLimit,OpenTerminals open) const
{
    const bool loose=open.entry!=open.exit;
    if (start==goal && !loose) { certificate.clear(); return true; }
    const auto access=work.fixtures.Between({profile_ ? CurveId::Boundary : CurveId::Path,id_},start,Across(goal));
    struct Node { CliffPort port; int parent; std::vector<Point> cells; int turns=0; };
    struct PortHash {
        std::size_t operator()(CliffPort port) const {
            return CoordinateHash(port.cell.x,port.cell.y,static_cast<std::uint32_t>(port.facing+8*port.side));
        }
    };
    using Item=std::pair<int,int>;
    struct Front {
        std::vector<Node> nodes;
        std::unordered_map<CliffPort,int,PortHash> seen;
        std::priority_queue<Item,std::vector<Item>,std::greater<>> open;
        int escaped=-1;
        explicit Front(CliffPort port) {
            nodes.push_back({port,-1,{}});
            seen.emplace(port,0);
            open.emplace(0,0);
        }
        void Trace(int at,std::vector<Point>& points) const {
            for (;at>0;at=nodes[at].parent)
                points.insert(points.end(),nodes[at].cells.begin(),nodes[at].cells.end());
        }
    } from(start),to(goal);
    const auto outside=[&](Point p) {
        return p.x<std::min(start.cell.x,goal.cell.x)-localMargin ||
            p.y<std::min(start.cell.y,goal.cell.y)-localMargin ||
            p.x>std::max(start.cell.x,goal.cell.x)+localMargin ||
            p.y>std::max(start.cell.y,goal.cell.y)+localMargin;
    };
    while ((from.escaped>=0 || !from.open.empty()) && (to.escaped>=0 || !to.open.empty())) {
        // With one movable mouth, search from the bound side to the
        // perimeter. The surveyed exit orders the queue but may move.
        const bool forward=loose ? open.exit : to.escaped>=0 || (from.escaped<0 && from.open.size()<=to.open.size());
        auto& a=forward ? from : to;
        const auto& b=forward ? to : from;
        const int head=a.open.top().second;
        a.open.pop();
        const auto cursor=a.nodes[head].port;
        if (turnLimit>=0 && a.seen.at(cursor)!=head) continue;
        const bool paired=!head && (forward ? straightEntry : straightExit);
        for (auto& step:NativeSeatFootprints(work,forward ? cursor : Across(cursor),forward,access,paired,loose)) {
            const auto next=forward ? step.next : Across(step.next);
            // A cheaper arrival at the same directed port can still
            // complete a paid turn on the other side of the join.
            const int turns=a.nodes[head].turns+(next.facing!=cursor.facing);
            if (turnLimit>=0 && turns+(!loose && next.facing!=b.nodes[0].port.facing)>turnLimit) continue;
            if (loose) {
                const auto& shape=work.catalog.Shape(step.shape);
                if (shape.EdgeContact(work.domain.Bounds(),step.origin,step.origin) ||
                    shape.DirectExit(work.domain.Bounds(),step.origin,Across(step.next))) {
                    if (blocked && std::ranges::any_of(step.cells,blocked)) continue;
                    certificate=std::move(step.cells);
                    a.Trace(head,certificate);
                    return true;
                }
            }
            if (const auto prior=a.seen.find(next); prior!=a.seen.end() &&
                (turnLimit<0 || a.nodes[prior->second].turns<=turns)) continue;
            if (next==b.nodes[0].port && (forward ? straightExit : straightEntry) &&
                !StraightNativeMate(work.catalog.Shape(step.shape))) continue;
            if (blocked && std::ranges::any_of(step.cells,blocked)) continue;
            if (const auto match=b.seen.find(next);!loose && match!=b.seen.end() &&
                (turnLimit<0 || turns+b.nodes[match->second].turns<=turnLimit)) {
                certificate=std::move(step.cells);
                a.Trace(head,certificate);
                b.Trace(match->second,certificate);
                return true;
            }
            const auto delta=next.cell-b.nodes[0].port.cell;
            const int index=int(a.nodes.size());
            a.seen.insert_or_assign(next,index);
            a.nodes.push_back({next,head,std::move(step.cells),turns});
            // Collapse the exterior of a local exchange to one open
            // component. A route that leaves the box can never be ruled
            // out by the local test, even if it returns on another side.
            if (localMargin && outside(next.cell)) {
                a.escaped=index;
                if (b.escaped>=0) {
                    certificate.clear();
                    a.Trace(index,certificate);
                    b.Trace(b.escaped,certificate);
                    return true;
                }
                break;
            }
            a.open.emplace(std::abs(delta.x)+std::abs(delta.y),index);
        }
    }
    return false;
}

// Keep a replaceable native-port witness for each pending section. A
// borrowed guide is not occupied terrain. Only a candidate disturbing
// an actual witness has to show that the two ports can still be joined.
bool TerrainCurve::PreservesPaths(CurvePavingWork& work,std::span<const BoundaryPlacement> pieces,PathCuts& cuts) const
{
    auto& support=work.pathSupport;
    if (!support.paths || support.paths->Sections().empty()) return true;
    const auto& domain=work.domain;
    const CurveWave steady{0};
    std::map<Point,BoundaryFrameClaim> added;
    const BoundaryFrameLookup lookup=[&](Point p) {
        const auto it=added.find(p);
        return it==added.end() ? work.FrameAt(p) : it->second;
    };
    const auto find=[&](const PathCurve& path,int turnLimit,std::vector<Point>& proof,bool learn=false) {
        const auto& profile=path.Profile();
        const TerrainCurve curve(path.Id(),path.Level(),profile.family,profile.allowsRepeatedArt,steady);
        // A witness belongs to this section. Before filling the banks, a
        // search over the entire map can escape around the far shore and
        // certify a route that cannot be paved in this section's vicinity.
        const auto taken=[&](Point p) {
            return added.contains(p) || BlocksPathContact(domain,work.fixed,p,path.Level(),lookup);
        };
        // The allowed graph cannot have gained a route if every removed
        // edge of a failed search is still blocked. Check the actual
        // apron predicate again, since a new face can hide an old beach.
        auto& prior=cuts[path.Id()];
        if (learn) for (const auto& cut : prior)
            if (std::ranges::all_of(cut,taken)) return false;
        // Bound the support query along the guide. A global bounding
        // box lets diagonal roads certify both ends via a remote loop.
        // Both axes use the same margin, including their vertex contacts.
        const int room=std::max(CliffPortApproach,path.Range())+profile.lanes;
        std::vector<std::pair<int,int>> rows(domain.Extent(),{domain.Extent(),-1}),cols=rows;
        const auto include=[&](auto& ranges,int row,int at) {
            for (int i=std::max(0,row-room);i<=std::min(domain.Extent()-1,row+room);++i) {
                auto& [lo,hi]=ranges[i];
                lo=std::min(lo,at-room); hi=std::max(hi,at+room);
            }
        };
        for (auto q:path.Guide()) {
            include(rows,q.y,q.x);
            include(cols,q.x,q.y);
        }
        std::vector<Point> lost;
        const auto blocked=[&](Point p) {
            if (p.x<rows[p.y].first || p.x>rows[p.y].second ||
                p.y<cols[p.x].first || p.y>cols[p.x].second ||
                std::ranges::find(path.Excluded(),p)!=path.Excluded().end()) return true;
            if (!taken(p)) return false;
            if (learn) lost.push_back(p);
            return true;
        };
        if (curve.NativePortReachable(work,path.Entry(),Across(path.Exit()),blocked,proof,false,false,0,turnLimit,
            {path.Movable(0),path.Movable(1),profile.lanes,profile.directions}))
            return true;
        if (learn && !lost.empty()) {
            std::ranges::sort(lost);
            lost.erase(std::unique(lost.begin(),lost.end()),lost.end());
            prior.push_back(std::move(lost));
        }
        return false;
    };
    const auto replace=[&](std::size_t i,std::vector<Point> proof) {
        auto& current=support.open[i].footprint;
        for (auto at:current) std::erase(support.users[domain.Index(at)],i);
        std::ranges::sort(proof);
        proof.erase(std::unique(proof.begin(),proof.end()),proof.end());
        current=std::move(proof);
        for (auto at:current) support.users[domain.Index(at)].push_back(i);
    };
    if (!support.ready) {
        support.open.clear();
        support.users.clear();
        std::vector<PathSection> lines;
        for (const auto& path:support.paths->Sections()) if (path.Profile().cellsPerBend) lines.push_back(path.Section());
        const PathIncidence incidence(lines);
        for (const auto& path:support.paths->Sections()) {
            if (path.Closed() || (path.Movable(0) && path.Movable(1)) || path.Entry()==Across(path.Exit())) continue;
            const auto rate=ThroughRate(path,incidence,{},domain);
            const int turns=path.Entry().facing!=(path.Exit().facing^2);
            const int cells=int(path.Guide().size())+rate.ends[0]+rate.ends[1];
            // Preserve a replaceable join within the approved through
            // length, including runs that can afford more than one bend.
            // A connected detour that already owes more turns cannot
            // certify that an approaching bank leaves room for the road.
            const int limit=rate.minimum && rate.Fits(cells,turns) ? cells/rate.minimum : -1;
            std::vector<Point> proof;
            if (!find(path,limit,proof)) continue;
            support.open.push_back({&path,limit,{}});
            replace(support.open.size()-1,std::move(proof));
        }
        support.ready=true;
    }
    std::set<std::size_t> affected;
    for (const auto& piece:pieces) {
        const auto& c=work.contours[piece.contour];
        const auto& profile=ProfileFor(c);
        const int reach=profile.needsFlatApron ? 1 : 0;
        for (const auto& f:work.catalog.Shape(piece.shape).frames) {
            const auto at=piece.origin+f.offset;
            for (int y=-reach;y<=reach;++y) for (int x=-reach;x<=reach;++x) {
                const auto p=at+Point{x,y};
                if (!domain.Contains(p)) continue;
                const auto it=support.users.find(domain.Index(p));
                if (it!=support.users.end()) affected.insert(it->second.begin(),it->second.end());
            }
        }
    }
    if (affected.empty()) return true;
    for (const auto& piece:pieces) {
        const auto& shape=work.catalog.Shape(piece.shape);
        for (const auto& f:shape.frames)
            added[piece.origin+f.offset]={&f,piece.contour,-1,&shape,&work.contours[piece.contour]};
    }
    std::map<std::size_t,std::vector<Point>> replacements;
    for (auto id:affected) {
        const auto& current=support.open[id];
        if (!find(*current.path,current.turnLimit,replacements[id],true)) return false;
    }
    for (auto& [id,proof]:replacements) replace(id,std::move(proof));
    return true;
}

// Unified paving only. A socket can require more than its nominal lane
// width once the adjacent fixtures are in place. Declare only the frames
// shared by every admissible physical mate. No choice of art or route.
void TerrainGeneration::ReserveNativeContacts(MapDomain& domain,const CliffRules& rules,const TerrainDraft& fixed,
    const PathGraph& paths)
{
    // Work holds a reference to the layout's obstacle index. Publishing even
    // one new claim invalidates it. Survey all mouths against the same layout
    // so reversing section order cannot change the set of available mates.
    std::vector<std::pair<SocketKey,Point>> contacts;
    std::vector<std::size_t> owners(fixed.cells.size(),NoBoundaryPiece);
    std::vector<BoundaryPlacement> none;
    std::vector<std::pair<std::size_t,Point>> unused;
    CurvePavingWork work{domain,rules,fixed,owners,none,unused,unused,unused};
    work.family=CurveId::Path;
    const CurveWave wave{0};
    for (const auto& path : paths.Sections()) {
        const auto& profile=path.Profile();
        const TerrainCurve curve(path.Id(),path.Level(),profile.family,profile.allowsRepeatedArt,wave);
        const auto access=work.Access(path.Id(),path.Entry(),path.Exit());
        for (int i : {0,1}) if (const auto& socket=access.ends[i]) {
            const auto port=path.Ends()[i].socket;
            const auto peer=path.Ends()[i^1].socket;
            auto options=curve.NativeSeatFootprints(work,port,!i,access);
            std::erase_if(options,[&](const NativeSeat& mate) {
                if (!access.ends[i^1] || mate.next==Across(peer)) return false;
                return std::ranges::find(mate.cells,peer.cell)!=mate.cells.end();
            });
            // Every continuing piece also needs a physical mate at
            // its exposed socket. A one-piece connection ends at the
            // opposite fixture and needs no extra cell.
            if (access.ends[i^1]) for (auto& option : options)
                if (option.next!=Across(peer) && domain.Contains(option.next.cell))
                    option.cells.push_back(option.next.cell);
            if (options.empty()) continue;
            for (auto p : options.front().cells)
                if (std::ranges::all_of(options,[&](const NativeSeat& a) {
                    return std::ranges::find(a.cells,p)!=a.cells.end();
                })) contacts.emplace_back(*socket,p);
        }
    }
    for (const auto& [socket,p]:contacts) domain.fixtures.RequireContact(socket,p);
}

FixedPortSeats TerrainCurve::ApproachAt(const CurvePavingWork& work,CliffPort port,bool entering,
    bool paired,std::optional<CliffPort> opposite) const
{
    // A short return may reach the other joint in one piece. Only a
    // continuing path needs the visible footprint of the next piece.
    const auto access=work.Access(id_,port,port);
    std::vector<std::vector<Point>> options;
    const auto finished=[&](CliffPort next) {
        if (!work.domain.Contains(next.cell) || next==opposite) return true;
        const int end=entering ? 0 : 1;
        return std::ranges::any_of(work.connections,[&](const auto& c) {
            return c.contour==id_ && c.Uses(end) && c.ports[end]==next;
        });
    };
    for (const auto& first : NativeSeatFootprints(work,port,entering,access,paired)) {
        if (finished(first.next)) {
            options.push_back(first.cells);
            continue;
        }
        for (const auto& second : NativeSeatFootprints(work,first.next,entering,access)) {
            if (std::ranges::any_of(second.cells,[&](Point p){
                return std::ranges::find(first.cells,p)!=first.cells.end();
            })) continue;
            auto& cells=options.emplace_back(first.cells);
            cells.insert(cells.end(),second.cells.begin(),second.cells.end());
            // A viable two-piece prefix must still be able to leave its
            // last socket. A return into its own frames is a dead end.
            if (!finished(second.next)) {
                if (std::ranges::find(cells,second.next.cell)!=cells.end()) options.pop_back();
                else cells.push_back(second.next.cell);
            }
        }
    }
    return {port,id_,std::move(options)};
}

void TerrainCurve::CollectFixedPortSeats(const CurvePavingWork& work,std::span<const CurveConnection> connections,
    std::vector<FixedPortSeats>& seats) const
{
    for (const auto& link : connections) if (link.contour==id_) for (int end : {0,1}) {
        if (!link.Uses(end)) continue;
        const auto port=Across(link.ports[end]);
        auto approach=ApproachAt(work,port,end==1,link.straightApproach!=0);
        if (approach.footprints.empty()) continue;
        auto& seat=seats.emplace_back(std::move(approach));
        seat.sharedReach=link.approach;
        // Keep the flat side of an exposed socket accessible. This is
        // a preference on the socket, not an unplaced piece's footprint.
        if (profile_ && profile_->needsFlatApron)
            seat.flatSide=port.cell-Direction[CliffOutward(port)];
    }
}

TerrainCurve::Selection TerrainCurve::SelectTiles(const CurvePavingWork& work,CliffPort start,CliffPort goal,
    std::span<const GuideStation> guide,RunState incoming,
    RunState closing,const ContourHistory& history,std::span<const Point> opening,
    bool wholeRing,const EditableArc& edit,const CurveWave& wave,std::uint32_t seed,GuideFit fit) const
{
    // A translated run can follow the same headings as the guide. Compare
    // changes of direction over the entire span, not just pointwise error.
    const auto span=static_cast<int>(guide.size());
    const int preferredLength=fit==GuideFit::Follow ? std::max(MaximumBoundaryDirectionLength,span)
        : MaximumBoundaryDirectionLength;
    const auto trace=[&](std::string_view event,CliffPort port,Point origin,std::size_t shape,std::string_view reason,
        std::optional<Point> blocked={},std::size_t first=0,std::size_t past=0) {
        work.Trace(id_,event,port,origin,shape,reason,blocked,first,past);
    };
    trace("entry",start,goal.cell,0,"SelectTiles");
    trace("exit",goal,start.cell,0,"SelectTiles");
    const auto& ground=work.domain;
    const auto& catalog=work.catalog;
    const auto& owners=work.owners;
    const auto access=work.Access(id_,start,Across(goal));
    const auto* anchor=edit.anchor;
    Selection selection;
    auto& path=selection.path;
    const auto area=static_cast<std::size_t>(ground.Extent())*ground.Extent();
    const auto distance=[](Point a,Point b) { return std::abs(a.x-b.x)+std::abs(a.y-b.y); };
    const auto portHash=[](CliffPort port) {
        return CoordinateHash(port.cell.x,port.cell.y,static_cast<std::uint32_t>(port.facing+8*port.side));
    };

    // A movable terminal has alternatives on the physical perimeter.
    // Their displacement affects ranking, never the set of interior cells.
    const auto boundaryPorts=[&](CliffPort port,bool entering) -> std::span<const CliffPort> {
        const auto socket=entering ? port : Across(port);
        const auto key=std::tuple{family_,edit.open.directions,socket.side==CliffPort::Center,entering};
        auto [it,fresh]=work.perimeterPorts.try_emplace(key);
        auto& ports=it->second;
        if (!fresh) return ports;
        // Register the possible sockets relative to a frame on the rim.
        // Verify the actual end piece when taking the terminal edge.
        std::set<CliffPort> offsets;
        for (int face=0; face<edit.open.directions; ++face) {
            const auto mouth=socket.side==CliffPort::Center ? CliffPort{{},face,socket.side}
                : PortAtEdge({{},(face+(entering ? 1 : 3))%4},entering);
            for (const auto& mate : entering ? catalog.Entering(mouth,family_) : catalog.Leaving(mouth,family_)) {
                const auto& shape=catalog.Shape(mate.shape);
                const auto end=shape.ports[entering ? mate.entry : mate.entry^1];
                for (const auto& frame : shape.frames) offsets.insert(At(end,Point{}-frame.offset));
            }
        }
        for (int y=0; y<ground.Extent(); ++y) {
            const auto [first,last]=ground.AxisRange(y);
            if (first>last) continue;
            for (const auto x : {first,last}) for (const auto offset : offsets) {
                const auto in=At(offset,{x,y});
                ports.push_back(entering ? in : Across(in));
                // A socket carried by its own frame can step across a
                // diamond corner from the adjacent inner row. A remote
                // frame cannot confer that right on another socket.
                if (offset.cell==Point{} && offset.side==CliffPort::Center) {
                    const auto inner=At(in,{x==first ? 1 : -1,0});
                    if (ExitsMap(ground.Bounds(),inner)) ports.push_back(entering ? inner : Across(inner));
                }
            }
        }
        std::ranges::sort(ports);
        ports.erase(std::unique(ports.begin(),ports.end()),ports.end());
        return ports;
    };
    // The rim sockets are common to all movable ends of this kind.
    // Within an equal displacement keep the canonical port order.
    const auto ranked=[&](CliffPort home,std::span<const CliffPort> available) {
        std::vector<CliffPort> ports{home};
        if (available.empty()) return ports;
        std::vector<std::size_t> counts;
        for (auto p : available) if (p!=home) {
            const std::size_t d=distance(p.cell,home.cell);
            if (d>=counts.size()) counts.resize(d+1);
            ++counts[d];
        }
        std::size_t size=1;
        for (auto& count : counts) {
            const auto width=count;
            count=size;
            size+=width;
        }
        ports.resize(size);
        for (auto p : available) if (p!=home) ports[counts[distance(p.cell,home.cell)]++]=p;
        return ports;
    };
    using Ports=std::span<const CliffPort>;
    const auto targets=edit.open.exit ? boundaryPorts(goal,false) : Ports{};
    const auto entries=ranked(start,edit.open.entry ? boundaryPorts(start,true) : Ports{});
    const auto exits=ranked(goal,targets);
    const auto endOf=[&](CliffPort p) { return p==goal || std::ranges::binary_search(targets,p); };

    // A lazy distance transform over the entire map. The guide contributes
    // a finite preference at each physical contact, including either end of a
    // withdrawn arc. It is not a mask and supplies no height or side labels.
    std::vector<int> distances(area,-1);
    std::deque<Point> wavefront;
    const auto include=[&](Point p,int value=0) {
        if (!ground.Contains(p)) return;
        auto& d=distances[ground.Index(p)];
        if (d>=0) return;
        d=value;
        wavefront.push_back(p);
    };
    include(start.cell);
    include(Across(goal).cell);
    VisitGuideContacts(guide,wholeRing,[&](Point p) { include(p); });
    for (const auto& piece : edit.oldPieces)
        for (const auto& frame : catalog.Shape(piece.shape).frames) include(piece.origin+frame.offset);
    const auto deviation=[&](Point p) {
        if (!ground.Contains(p)) return 0;
        const auto& d=distances[ground.Index(p)];
        while (d<0 && !wavefront.empty()) {
            const auto current=wavefront.front();
            wavefront.pop_front();
            const auto next=distances[ground.Index(current)]+1;
            for (auto delta : Direction) include(current+delta,next);
        }
        return std::max(0,d);
    };
    // Overlapping guide rows compete even if neither curve has met
    // an obstacle yet. When a real wall removes one direction, also
    // include the next occupied row and any required dry setback.
    const int nearbyRows=work.constrainedArm==id_ ? 1+FlatApronReach : 0;
    const bool tight=std::ranges::any_of(guide,[&](const GuideStation& edge) {
        if (!edge.normal) return false;
        const auto n=Direction[*edge.normal];
        for (int offset=0;offset<=nearbyRows;++offset) {
            const Point shift{n.x*offset,n.y*offset};
            for (auto p:{edge.at-shift,edge.Peer()+shift}) {
                if (!ground.Contains(p)) continue;
                const auto i=ground.Index(p);
                if (!work.upcoming.empty() && work.upcoming[i]) return true;
                if (!owners.empty() && owners[i]<work.pieces.size() && work.pieces[owners[i]].contour!=id_) return true;
            }
        }
        return false;
    });
    // Prefer leaving real unjoined ports and the corresponding first
    // mates open. Once a port has been joined its actual frames take over.
    std::vector<unsigned char> claims(area);
    std::vector<bool> required(area);
    const auto open=[&](const FixedPortSeats& seat) {
        if (seat.contour==id_ && (seat.port==start || seat.port==Across(goal))) return false;
        return !work.Joined({work.family,seat.contour},seat.port,edit.remainingFrames);
    };
    const auto free=[&](const auto& option) {
        return owners.empty() || std::ranges::none_of(option,[&](Point q) {
            return owners[ground.Index(q)]!=NoBoundaryPiece;
        });
    };
    // The overlap tables belong to the immutable fixture declarations.
    // The live domain belongs only to this particular withdrawal/window.
    std::vector<Point> common;
    const auto enable=[&](const FixedPortSeats& seat,const ApproachSupports& index,
        std::size_t i,ApproachSupports::Domain& rows) {
        bool first=true;
        common.clear();
        for (std::size_t a=0;a<seat.footprints.size();++a) {
            const auto& cells=seat.footprints[a];
            if (!free(cells)) continue;
            index.Enable(rows,i,a);
            if (first) common=cells;
            else std::erase_if(common,[&](Point p){return std::ranges::find(cells,p)==cells.end();});
            first=false;
        }
        // Only the intersection of physical alternatives is a static
        // obstacle in both directions. Preserve the remaining disjunction
        // on the active prefix, before computing the joint preference.
        for (auto p : common) required[ground.Index(p)]=true;
        return !first;
    };
    auto live=work.approaches.Empty();
    for (std::size_t i=0;i<work.fixedPortSeats.size();++i) {
        const auto& seat=work.fixedPortSeats[i];
        if (open(seat)) enable(seat,work.approaches,i,live);
    }
    std::vector<ApproachSupports::Occupancy> guards;
    guards.emplace_back(work.approaches,live);
    if (const auto* closure=edit.returnTo) {
        auto rows=closure->index.Empty();
        if (!enable(closure->seat,closure->index,0,rows)) {
            selection.failure="no free return to the opening joint";
            return selection;
        }
        guards.emplace_back(closure->index,rows);
    }
    const auto matesLeft=[&] {
        return std::ranges::all_of(guards,&ApproachSupports::Occupancy::Feasible);
    };
    work.approaches.Filter(live);
    std::vector<const std::vector<Point>*> options;
    std::vector<const FixedPortSeats*> aprons;
    const auto reserve=[&](const FixedPortSeats& seat,std::optional<std::size_t> id) {
        options.clear();
        for (std::size_t a=0;a<seat.footprints.size();++a) {
            const auto& option=seat.footprints[a];
            if (id ? !work.approaches.Has(live,*id,a) : !free(option)) continue;
            options.push_back(&option);
            for (auto q : option) if (!claims[ground.Index(q)]) claims[ground.Index(q)]=1;
        }
        if (options.empty()) return;
        if (seat.flatSide && ground.Contains(*seat.flatSide) && !(profile_ && profile_->needsFlatApron)) {
            claims[ground.Index(*seat.flatSide)]=2;
            if (profile_ && seat.contour<work.contours.size()) aprons.push_back(&seat);
        }
        for (auto q : *options.front()) if (std::ranges::all_of(options,[&](const auto* option) {
            return std::ranges::find(*option,q)!=option->end();
        })) {
            const auto i=ground.Index(q);
            claims[i]=2;
            // A withdrawal may extend its cut. Its pending mouth alone
            // is fixed until that window gets its own restoration.
            if (!id && q==seat.port.cell) required[i]=true;
        }
    };
    for (std::size_t i=0;i<work.fixedPortSeats.size();++i) reserve(work.fixedPortSeats[i],i);
    for (const auto* arc : work.pending)
        for (const auto& seat : arc->seats) if (open(seat)) reserve(seat,{});

    // A followed guide already specifies where and in which direction to turn.
    // Compare native turns to those stations in either traversal direction.
    struct GuideTurn { Point at,in,out; };
    std::vector<GuideTurn> guideTurns;
    if (fit==GuideFit::Follow) {
        const auto position=[](const GuideStation& g) { return g.at+g.at+(g.normal ? Direction[*g.normal] : Point{}); };
        for (std::size_t i=1;i+1<guide.size();++i) {
            const auto at=position(guide[i]);
            const auto in=StepHeading(position(guide[i-1]),at),out=StepHeading(at,position(guide[i+1]));
            if (in.length && out.length && in.direction!=out.direction)
                guideTurns.push_back({at,in.direction,out.direction});
        }
    }
    struct Placement {
        bool fits=false,attached=false,edge=false,reduced=false;
        int distance=0,turns=0,room=0,length=0,contacts=0,repeats=0;
        int winding=0;  // oriented trace from the first native port
        std::optional<Point> obstruction;
    };
    std::optional<Point> firstExclusion,firstFixed,firstRequired;
    static const bool selectDiag=PavingEnv("NG_SELECT_DIAG").starts_with('1');
    struct {
        std::uint64_t adjustments=0, stalePops=0, pendingPops=0;
    } pricing;
    // Entries in these tables live until this selection ends. Return
    // labels hold pointers into costs, so keep stable node addresses
    // even across rehashes. The cleared or erased sets stay separate.
    std::pmr::monotonic_buffer_resource memory(8192);
    std::pmr::unordered_map<std::uint64_t,Placement> costs(&memory);
    costs.reserve(512);
    // The retained anchor is part of every completion. Both frontiers
    // must see it, independent of the current forward prefix.
    enum { Vacant, Current, Retained };
    std::vector<unsigned char> occupied(area);
    // An exchange exposes cuts on neighbouring curves. Once a prefix
    // separates a pair of exposed ports, adding more frames cannot
    // restore it. Test only prefixes touching the current witness.
    struct OpenArc {
        const PavedArcWindow* arc;
        std::vector<Point> route;
    };
    std::vector<OpenArc> openArcs;
    std::vector<std::vector<Point>> separatedArcs;
    const auto connects=[&](OpenArc& guard,const std::function<bool(Point)>& blocked) {
        const auto& segment=*guard.arc;
        const auto id=segment.contour;
        auto& rim=work.contours[id];
        TerrainCurve curve(id,rim,ProfileFor(rim),work.styles[id],catalog.WaterTile());
        return curve.NativePortReachable(work,segment.entry,segment.exit,blocked,guard.route,
            segment.straightEntry,segment.straightExit,2*CliffPortApproach);
    };
    if (edit.commit) for (const auto* part:work.pending) {
        const auto& w=part->window;
        if (w.contour==id_ || w.open.entry || w.open.exit) continue;
        OpenArc guard{&w,{}};
        if (connects(guard,{})) openArcs.push_back(std::move(guard));
    }
    const auto preservesArcs=[&]() {
        if (openArcs.empty()) return true;
        const auto blocked=[&](Point p){return occupied[ground.Index(p)]!=Vacant;};
        for (const auto& cut:separatedArcs) if (std::ranges::all_of(cut,blocked)) return false;
        for (auto& arc:openArcs) if (std::ranges::any_of(arc.route,blocked)) {
            std::set<Point> touched;
            if (!connects(arc,[&](Point p) {
                if (!blocked(p)) return false;
                touched.insert(p);
                return true;
            })) {
                // One occupied cell per rejected edge suffices to repeat
                // this negative proof, but only within this owner state.
                separatedArcs.emplace_back(touched.begin(),touched.end());
                return false;
            }
        }
        return true;
    };
    const BoundaryFrameLookup frameAt=edit.remainingFrames ? edit.remainingFrames
        : BoundaryFrameLookup{[&](Point p) { return work.FrameAt(p); }};
    // The footprint guard does not see the adjoining dry row. When
    // a candidate reaches that row, check the actual first mates with
    // the same contact rule they will see when this arm is settled.
    // The test may keep any legal mate. No shoulder is reserved.
    const auto leavesApron=[&](const FixedPortSeats& seat,const CliffShape& shape,Point origin) {
        const auto& curve=work.contours[seat.contour];
        const auto& bank=ProfileFor(curve);
        const auto withCurrent=[&](Point p) {
            const auto part=std::ranges::find(shape.frames,p-origin,&CliffFrame::offset);
            return part==shape.frames.end() ? frameAt(p)
                : BoundaryFrameClaim{&*part,id_,-1,&shape,&work.contours[id_]};
        };
        for (bool entering : {true,false}) {
            const auto& turns=entering ? catalog.Entering(seat.port,bank.family) : catalog.Leaving(seat.port,bank.family);
            for (const auto& turn : turns) {
                const auto& mate=catalog.Shape(turn.shape);
                const auto at=seat.port.cell-mate.ports[entering ? turn.entry : turn.entry^1].cell;
                if (!mate.VisiblePorts(ground,at)) continue;
                if (std::ranges::any_of(mate.frames,[&](const auto& f) {
                    const auto p=at+f.offset;
                    return ground.Contains(p) && withCurrent(p).frame;
                })) continue;
                if (!AttachNativeFrame(ground,catalog,work.fixed,bank,mate,at,curve.low,withCurrent).conflict)
                    return true;
            }
        }
        return false;
    };
    // Attachment is a property of this placement and the retained
    // frames of this window. Evaluate it lazily on a selected prefix,
    // or on the reach graph when opening an obstructed interval. A
    // footprint-only path can otherwise hide a second blocking owner.
    const auto attach=[&](Placement& site,const CliffShape& shape,Point origin) {
        if (!profile_ || site.attached) return false;
        site.attached=true;
        // Price the affected cells of a live port-to-port witness. Two
        // pieces can both touch a shoulder, but only one may force the
        // road to borrow the turning space of the opposite bank. This
        // is an ordering cost only. PreservesPaths can move the witness.
        const auto& support=work.pathSupport;
        std::set<Point> competed;
        const auto contact=AttachNativeFrame(ground,catalog,work.fixed,*profile_,shape,origin,datum_,frameAt,
            support.ready && !support.users.empty() ? &competed : nullptr);
        // Only the final opening can use a bare dry contact against
        // the requester that forced the withdrawal.
        site.reduced=edit.finalOpening && !contact.dryContacts.empty() &&
            std::ranges::all_of(contact.dryContacts,[&](const auto& pair) {
                auto other=frameAt(pair.first);
                if (!other.frame) other=frameAt(pair.second);
                return other.frame && other.contour==*edit.finalOpening;
            });
        if (contact.conflict && !site.reduced) {
            site.fits=false;
            if (!owners.empty() && owners[ground.Index(*contact.conflict)]!=NoBoundaryPiece)
                site.obstruction=contact.conflict;
            return true;
        }
        if (contact.competes) {
            ++site.contacts;
            for (auto at:competed) {
                const auto it=support.users.find(ground.Index(at));
                if (it!=support.users.end() && !it->second.empty()) ++site.contacts;
            }
        }
        return site.reduced || contact.competes;
    };
    const auto measure=[&](std::size_t id,Point origin) -> Placement& {
        const auto key=(static_cast<std::uint64_t>(id)<<32)
            | (static_cast<std::uint32_t>(static_cast<std::uint16_t>(origin.x))<<16)
            | static_cast<std::uint16_t>(origin.y);
        auto [it,fresh]=costs.try_emplace(key);
        auto& value=it->second;
        if (!fresh) return value;
        const auto& shape=catalog.Shape(id);
        const auto reject=[&](std::string_view why,Point at) -> Placement& {
            trace("reject",At(shape.ports[0],origin),origin,id,why,at);
            return value;
        };
        if (edit.open.entry || edit.open.exit)
            value.edge=shape.EdgeContact(ground.Bounds(),origin,origin).has_value();
        if (!value.edge && !shape.VisiblePorts(ground,origin)) return reject("no visible native socket",origin);
        int visible=0;
        for (const auto& frame : shape.frames) {
            const auto p=origin+frame.offset;
            if (!ground.Contains(p)) continue;
            ++visible;
            const auto i=ground.Index(p);
            if (occupied[i]==Retained) return reject("retained native frame",p);
            if (required[i]) {
                if (!firstRequired) firstRequired=p;
                return reject("unjoined socket",p);
            }
            if (std::ranges::find(edit.excluded,p)!=edit.excluded.end()) {
                if (!firstExclusion) firstExclusion=p;
                return reject("excluded cell",p);
            }
            if (!owners.empty() && owners[i]!=NoBoundaryPiece) {
                value.obstruction=p;
                return reject("settled native frame",p);
            }
            bool reserved=false;
            if (!FitsNativeFootprint(work,shape,frame,p,access,edit.remainingFrames,&reserved)) {
                if (!firstFixed && !work.committed.empty() && (work.fixed.keyFrames[i] || work.fixed.clearLandings[i]))
                    firstFixed=p;
                return reject("occupied native frame",p);
            }
            if (claims[i]==2) for (const auto* seat:aprons)
                if (seat->flatSide==p && !leavesApron(*seat,shape,origin))
                    return reject("unjoined socket apron",p);
            const int displacement=deviation(p);
            if (anchor && displacement>CliffPortApproach) return reject("outside exchange window",p);
            value.distance+=displacement;
            value.room+=claims[i]+reserved;
            // A sideways step up against the next guide consumes its
            // turning room even if no subcell overlaps yet. Count this
            // once, independently of pressure on the real socket.
            if (tight && displacement>1) value.room+=displacement-1;
            if (tight && displacement && !work.upcoming.empty()) {
                for (auto d:Direction) if (ground.Contains(p+d) && work.upcoming[ground.Index(p+d)]) {
                    ++value.room;
                    break;
                }
            }
            if (!work.upcoming.empty() && work.upcoming[i] && (!claims[i] || tight)) ++value.room;
            if (tight && !work.apronCompetition.empty() && profile_ && profile_->NeedsFreeApron(shape,frame))
                for (auto d:Direction) {
                    const auto near=p+d;
                    if (ground.Contains(near) && work.apronCompetition[ground.Index(near)]) ++value.room;
                }
            // A flexible guide may yield once alternatives are exhausted.
            // First compare complete chains that keep it in place.
            if (claims[i]==2 || work.fixed.clearLandings[i])
                ++value.contacts;
        }
        if (!visible) return reject("no visible native frame",origin);
        // A single-image shape cannot change its palette later. Charge
        // the same local preference in the forward and reverse searches,
        // without excluding the sole feasible mate of a tight opening.
        if (shape.tileVariants.size()==1)
            value.repeats=work.RetainedRepeats(shape,origin,datum_,shape.tileVariants.front());
        // Charge displacement on the native trace. A long turn does
        // not become cheaper than several short straights just because
        // it is represented by a single image.
        auto previous=InterfacePoint(shape.ports[0]);
        HeadingRun last;
        bool throughTarget=false;
        FollowNativeTrace(shape,0,{},[&](Point p) {
            if (edit.enclosure) {
                const auto center=edit.enclosure->center-origin-origin;
                throughTarget|=OnClosedSegment(previous,p,center);
                const int crossing=WindingStep(previous,p,center);
                if (!edit.enclosure->preference) value.winding+=crossing;
                else {
                    value.winding^=int(crossing!=0);
                    int bit=2;
                    for (auto mark:edit.lobes) {
                        if (WindingStep(previous,p,mark.center-origin-origin)) value.winding^=bit;
                        bit*=2;
                    }
                }
            }
            const auto corner=previous;
            const auto leg=StepHeading(previous,p);
            previous=p;
            if (!leg.length) return;
            value.length+=leg.length;
            if (fit==GuideFit::Follow && last.length && last.direction!=leg.direction) {
                // An unmatched turn remains possible. Its local cost is bounded
                // so a single bend does not cost the length of the entire guide.
                int penalty=13;
                for (const auto& turn : guideTurns) {
                    if (!((last.direction==turn.in && leg.direction==turn.out) ||
                        (last.direction==Point{}-turn.out && leg.direction==Point{}-turn.in))) continue;
                    penalty=std::min(penalty,1+distance(corner+Point{2*origin.x,2*origin.y},turn.at));
                }
                value.turns+=penalty;
            }
            last=leg;
        });
        if (throughTarget && !edit.enclosure->preference) return reject("trace crosses enclosed target",origin);
        value.fits=true;
        // When a neighbouring arm has taken a row, a footprint-only
        // reverse path can repeatedly choose a missing dry contact.
        // Use the same cached physical check in both directions here.
        if (!edit.commit || tight) attach(value,shape,origin);
        return value;
    };
    // Only actual endpoint options and the advancing search can request
    // a withdrawal. Expanding a distance field past a remote occupied
    // frame is not a collision with the selected curve.
    const auto recordHit=[&](const Placement& value,NativeCollisions& hits) {
        if (!value.obstruction) return;
        const auto i=owners[ground.Index(*value.obstruction)];
        const NativeContact hit{i,*value.obstruction,work.pieces[i].contour};
        IncludeContacts(hits,std::span(&hit,1));
    };
    const auto overlaps=[&](const CliffShape& shape,Point origin) {
        return std::ranges::any_of(shape.frames,[&](const CliffFrame& frame) {
            const auto p=origin+frame.offset;
            return ground.Contains(p) && occupied[ground.Index(p)];
        });
    };
    const auto occupy=[&](const CliffShape& shape,Point origin,unsigned char fill) {
        for (auto& guard : guards) {
            if (fill) guard.Push();
            else guard.Pop();
        }
        for (const auto& frame : shape.frames) {
            const auto p=origin+frame.offset;
            if (!ground.Contains(p)) continue;
            const auto i=ground.Index(p);
            occupied[i]=fill;
            if (fill) for (auto& guard : guards) guard.Take(i);
        }
    };
    if (anchor) {
        if (!measure(anchor->shape,anchor->origin).fits) {
            selection.failure="fixed candidate footprint is blocked";
            return selection;
        }
        occupy(catalog.Shape(anchor->shape),anchor->origin,Retained);
        if (!matesLeft()) {
            selection.failure="fixed candidate closes an unjoined socket";
            return selection;
        }
    }

    // One reverse frontier for all terminals. Pop only as much of the graph
    // as the forward chain needs. An unsettled socket is unknown, not blocked.
    using Cost=std::int64_t;
    // Lift the physical graph through the cut from an interior witness.
    // Reaching the same seam on the other sheet closes a separating loop.
    // Claims, collisions and selected frames stay on the physical map.
    struct Vertex {
        CliffPort port;
        int sheet=0;
        auto operator<=>(const Vertex&) const = default;
    };
    const auto vertexHash=[&](Vertex v) { return portHash(v.port)^unsigned(v.sheet); };
    using Item=std::pair<Cost,Vertex>;
    struct Return {
        Cost cost=std::numeric_limits<Cost>::max();
        bool settled=false;
        const Placement* via=nullptr;
    };
    std::priority_queue<Item,std::vector<Item>,std::greater<>> queue;
    std::pmr::unordered_map<Vertex,Return,decltype(vertexHash)> returns(256,vertexHash,&memory);
    const auto offer=[&](Vertex port,Cost cost,const Placement* via=nullptr) {
        auto& state=returns[port];
        if (cost>=state.cost) return;
        state.cost=cost;
        state.via=via;
        queue.emplace(cost,port);
    };
    int targetSheet=edit.enclosure && edit.enclosure->winding%2!=0;
    int sheets=edit.enclosure ? 2 : 1;
    for (auto mark:edit.lobes) {
        if (mark.winding%2) targetSheet|=sheets;
        sheets*=2;
    }
    const bool preferWinding=edit.enclosure && edit.enclosure->preference;
    const auto sheetOf=[&](int winding) { return preferWinding ? winding : int(winding%2!=0); };
    const auto terminalCost=[&](Vertex v) -> Cost {
        // A station in a shared strip can pay for a frame and its
        // four incident contacts. Use the same units for a face
        // preference, or a trip through the wrong side of a fixture
        // can become cheaper than preserving the original side.
        const Cost width=tight ? 1+static_cast<Cost>(Direction.size()) : 1;
        return 12*distance(goal.cell,v.port.cell)+(v.sheet==targetSheet ? 0 : 12*width*Cost(guide.size()));
    };
    for (auto exit : exits) {
        offer({exit,targetSheet},terminalCost({exit,targetSheet}));
        if (preferWinding) for (int s=0;s<sheets;++s)
            if (s!=targetSheet) offer({exit,s},terminalCost({exit,s}));
    }
    // Count missing optional contacts in both directions. Reaching
    // the same seam by a longer prefix cannot restore an attachment
    // that is already missing on every suffix.
    // Encode (missing contact, travel cost) lexicographically. Each
    // step occupies at least one distinct frame in the map.
    const Cost unit=std::numeric_limits<Cost>::max()/(Cost(area)+1);
    constexpr Cost contactWeight=12;
    const auto rank=[&](Placement p)->Cost {
        return p.reduced*unit+std::max(1,p.length)+p.distance+contactWeight*(p.room+p.contacts+p.repeats)+p.turns;
    };
    // The reverse distance must also be physically possible at both
    // ends. An intermediate step cannot take a cell used by *every*
    // fitting mate of this very same connection. Nothing is reserved
    // around it and a free terminal need not use any individual cell.
    using Mate=std::pair<Point,std::size_t>;
    // A paired socket has a second parallel seam. A corner that
    // matches just its reference cell leaves the other face open.
    const auto matchesEnd=[&](const CliffShape& shape,bool first) {
        return !(first ? edit.straightEntry : edit.straightExit) || StraightNativeMate(shape);
    };
    const auto mates=[&](CliffPort socket,bool first) {
        std::vector<Mate> result;
        const auto& turns=first ? catalog.Entering(socket,family_) : catalog.Leaving(socket,family_);
        for (const auto& turn : turns) {
            const auto& shape=catalog.Shape(turn.shape);
            if (!matchesEnd(shape,first)) continue;
            const auto origin=socket.cell-shape.ports[first ? turn.entry : turn.entry^1].cell;
            const auto& place=measure(turn.shape,origin);
            recordHit(place,selection.blockers);
            if (place.fits && !overlaps(shape,origin)) result.emplace_back(origin,turn.shape);
        }
        return result;
    };
    const auto departures=entries.size()==1 ? mates(start,true) : std::vector<Mate>{};
    const auto arrivals=exits.size()==1 ? mates(Across(goal),false) : std::vector<Mate>{};
    const auto shared=[&](const std::vector<Mate>& options) {
        std::vector<Point> cells;
        if (options.empty()) return cells;
        for (const auto& frame : catalog.Shape(options.front().second).frames) {
            const auto cell=options.front().first+frame.offset;
            if (ground.Contains(cell) && std::ranges::all_of(options,[&](const Mate& mate) {
                const auto& other=catalog.Shape(mate.second).frames;
                return std::ranges::find(other,cell-mate.first,&CliffFrame::offset)!=other.end();
            })) cells.push_back(cell);
        }
        return cells;
    };
    const auto firstCells=shared(departures),lastCells=shared(arrivals);
    const auto mandatoryBlocks=[&](const std::vector<Mate>& options,std::vector<Point> sharedCells) {
        std::erase_if(sharedCells,[&](Point p) {
            return std::ranges::any_of(options,[&](const Mate& m) {
                const auto& frames=catalog.Shape(m.second).frames;
                const auto f=std::ranges::find(frames,p-m.first,&CliffFrame::offset);
                return f==frames.end() || LocalWalkGraph::FrameLevel(*f,datum_)!=MapDomain::Outside;
            });
        });
        return sharedCells;
    };
    const auto compatible=[&](const CliffShape& shape,Point origin,CliffPort from,CliffPort to) {
        const auto touches=[&](const auto& cells) {
            return std::ranges::any_of(cells,[&](Point p) {
                return std::ranges::find(shape.frames,p-origin,&CliffFrame::offset)!=shape.frames.end();
            });
        };
        return (from==start ? matchesEnd(shape,true) : !touches(firstCells))
            && (to==goal ? matchesEnd(shape,false) : !touches(lastCells));
    };
    const auto visitSteps=[&](CliffPort cursor,bool reverse,NativeCollisions* hits,const auto& visit) {
        const auto port=reverse ? Across(cursor) : cursor;
        const auto& turns=reverse ? catalog.Leaving(port,family_) : catalog.Entering(port,family_);
        for (const auto& turn : turns) {
            const auto& shape=catalog.Shape(turn.shape);
            const auto end=reverse ? turn.entry^1 : turn.entry;
            const auto origin=port.cell-shape.ports[end].cell;
            const auto& place=measure(turn.shape,origin);
            if (!place.fits) {
                if (hits) recordHit(place,*hits);
                continue;
            }
            const auto entry=At(shape.ports[turn.entry],origin);
            const auto next=Across(At(shape.ports[turn.entry^1],origin));
            if (compatible(shape,origin,entry,next))
                visit(turn,origin,place,reverse ? entry : next);
        }
    };
    const auto adjacent=[&](Vertex v,bool reverse,NativeCollisions* hits,const auto& visit) {
        visitSteps(v.port,reverse,hits,[&](const auto&,Point,const Placement& site,CliffPort next) {
            visit(site,Vertex{next,v.sheet^sheetOf(site.winding)});
        });
    };
    // Grow the two sides together until their lifted graphs touch.
    // If one side closes, only its actual fringe can be responsible.
    // This also avoids inspecting every exit on a distant perimeter
    // when a fixed terminal sits inside an already paved loop.
    std::deque<Vertex> reach;
    std::unordered_set<Vertex,decltype(vertexHash)> seen(0,vertexHash);
    for (const auto p : entries) {
        reach.push_back({p});
        seen.insert(Vertex{p});
    }
    NativeCollisions entered,returned;
    bool connected=returns.contains({start}),separated=false;
    std::unordered_set<Vertex,decltype(vertexHash)> enclosed(0,vertexHash);
    std::unordered_map<Vertex,int,decltype(vertexHash)> pendingSteps(0,vertexHash);
    bool probing=false;
    const int allowance=anchor ? 640 : 5000;
    // The return graph is a lower bound for ordering actual chains.
    // With stable prices keep the exact suffixes even for long guides.
    // Once contacts invalidate a route, limit repeated settlement to
    // the forward allowance. A settled distance, or the cheapest
    // queued cost for an unsettled vertex, stays a lower bound: attaching
    // a frame can only remove an edge or increase its price. Stop both
    // settlement and invalidation together. Connectivity-only queries
    // still require proof. Every committed step is checked on its prefix.
    std::size_t settledReturns=0,invalidatedReturns=0;
    bool estimatesFrozen=false;
    const auto advance=[&](Vertex requested,Cost limit) {
        if (const auto it=returns.find(requested); it!=returns.end() && it->second.settled) return true;
        // The two fronts may meet on one branch while a different
        // prefix runs into an isolated pocket. Keep the forward side
        // of this same expansion at the requested socket until it has
        // a finite suffix. An exhausted pocket rules out only its own
        // exits. Subsequent physical attachments can only close edges.
        auto& settledCount=pendingSteps[requested];
        while (!queue.empty() && queue.top().first<=limit) {
            const auto [cost,cursor]=queue.top();
            queue.pop();
            auto& record=returns.at(cursor);
            if (record.settled || record.cost!=cost) continue;
            record.settled=true;
            ++settledReturns;
            const auto reached=[&](Vertex port) {
                const auto it=returns.find(port);
                return it!=returns.end() && it->second.cost!=std::numeric_limits<Cost>::max();
            };
            if (connected && !probing && ++settledCount==256 && !reached(requested)) {
                probing=true;
                reach.clear();
                seen.clear();
                reach.push_back(requested);
                seen.insert(requested);
            }
            if (!connected || probing) {
                if (reach.empty()) {
                    separated=true;
                    IncludeContacts(selection.blockers,entered);
                    return false;
                }
                const auto first=reach.front();
                reach.pop_front();
                const auto meet=[&]() { connected=true; probing=false; };
                if (reached(first)) meet();
                else adjacent(first,false,probing ? nullptr : &entered,[&](const Placement&,Vertex next) {
                    if (reached(next)) meet();
                    if (seen.insert(next).second) reach.push_back(next);
                });
                if (probing && reach.empty()) {
                    enclosed.insert(seen.begin(),seen.end());
                    probing=false;
                }
            }
            adjacent(cursor,true,connected ? nullptr : &returned,[&](const Placement& place,Vertex previous) {
                if ((!connected || probing) && seen.contains(previous)) { connected=true; probing=false; }
                offer(previous,cost+rank(place),&place);
            });
            if (!probing && enclosed.contains(requested)) return false;
            if (edit.commit && connected && !probing && !queue.empty() && invalidatedReturns &&
                settledReturns>=static_cast<std::size_t>(allowance)) {
                estimatesFrozen=true;
                return cursor==requested;
            }
            if (cursor==requested) return true;
        }
        if (queue.empty() && !connected) {
            separated=true;
            IncludeContacts(selection.blockers,returned);
        }
        return false;
    };
    // Remaining lazy attachments are learned on the active prefix.
    // Distances grow monotonically. Invalidate just
    // the labels whose shortest suffix depended on that placement, then
    // continue the same search from the unchanged fringe.
    const auto changed=[&](const Step& step,const Placement& placement) {
        std::vector<Vertex> stale;
        const auto invalidate=[&](Vertex port,const Placement& edge) {
            const auto it=returns.find(port);
            if (it==returns.end() || it->second.via!=&edge) return;
            it->second={};
            pendingSteps.erase(port);
            ++invalidatedReturns;
            stale.push_back(port);
        };
        for (auto socket : catalog.Shape(step.shape).ports) {
            const auto port=At(socket,step.origin);
            for (int s=0;s<sheets;++s) invalidate({port,s},placement);
        }
        for (std::size_t i=0; i<stale.size(); ++i)
            adjacent(stale[i],true,nullptr,[&](const Placement& edge,Vertex previous) {
                invalidate(previous,edge);
            });
        for (auto port : stale) {
            if ((port.sheet==targetSheet || preferWinding) && endOf(port.port)) offer(port,terminalCost(port));
            adjacent(port,false,nullptr,[&](const Placement& edge,Vertex next) {
                const auto it=returns.find(next);
                if (it!=returns.end() && it->second.settled) offer(port,it->second.cost+rank(edge),&edge);
            });
        }
    };
    struct NativeStep {
        Point origin;
        std::size_t shape;
        CliffPort next;
        NativeRun run;
        Point displacement;
        const Placement* placement;
    };
    std::unordered_map<CliffPort,std::vector<NativeStep>,decltype(portHash)> outgoing;
    const auto stepsAt=[&](CliffPort entry) -> const std::vector<NativeStep>& {
        auto [it,added]=outgoing.try_emplace(entry);
        if (added) visitSteps(entry,false,&selection.blockers,[&](const auto& turn,Point origin,const Placement& place,CliffPort next) {
            it->second.push_back({origin,turn.shape,next,NativeRun(catalog.Shape(turn.shape),turn.entry),
                InterfacePoint(next)-InterfacePoint(entry),&place});
        });
        return it->second;
    };
    const auto hasNext=[&](CliffPort p) {
        return endOf(p) || std::ranges::any_of(stepsAt(p),[&](const auto& part) {
            return part.placement->fits && !overlaps(catalog.Shape(part.shape),part.origin);
        });
    };
    // Straightness and repeated artwork order the alternatives. Limits
    // on consecutive lateral shifts also apply across the closing seam.
    const auto courseHead=[&]() {
        CourseStart head;
        CliffPort entry=selection.entry;
        for (const auto& step : path) {
            const auto& shape=catalog.Shape(step.shape);
            const int side=At(shape.ports[0],step.origin)==entry ? 0 : 1;
            head.Append(NativeRun(shape,side).start);
            if (!head.singleHeading && !head.allOffsets) break;
            entry=step.next;
        }
        return head;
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
    // Compare all open prefixes, not just continuations of the last
    // step. At the same socket different chains can leave different
    // frames free, so their prefixes cannot be collapsed to one label.
    struct Prefix {
        const Prefix* parent;
        Step step;
        std::size_t depth;
        Cost distance;
        double style;
        int faults=0;
        int contacts=0;
        bool terminal=false;
        int cells=0,bends=0;
        bool fromEntry=true;
        std::pair<int,int> bendDemand{};
        std::vector<int> match;
        int drift=0,unmatched=0;
        int winding=0;
        int travel=0;
        int lostBend=0;
        bool closesPassage=false;
        Cost pressure=0;
        Cost recovery=0;
        std::vector<std::uint64_t> mask;
        int backDistance=0,entryOffset=0;
        int remainingDistance=-1;
        int offset=0;
        std::array<int,2> detour{};
        std::size_t validatedAt=0;
    };
    // A completed arc can separate two banks without colliding with a
    // single tile. Prefer a different footprint at that cut. Keep every
    // prefix: another turn may provide a bypass outside the old cut.
    // Heuristic ranking evidence: shared walk cuts plus compact outline
    // rejection summaries. Never used for entryCutsOnly / cutAtEntry.
    std::vector<std::vector<Point>> passageCuts;
    auto nearGuide=[&](const std::vector<Point>& cut) {
        if (cut.empty() || cut.size()>12 || guide.empty()) return false;
        const int nearCount=std::ranges::count_if(cut,[&](Point at) {
            int best=999;
            for (const auto& g:guide) best=std::min(best,std::abs(at.x-g.at.x)+std::abs(at.y-g.at.y));
            return best<=12;
        });
        return nearCount*2>=static_cast<int>(cut.size());
    };
    if (edit.commit) {
        if (auto it=work.knownPassageCuts.find(id_);it!=work.knownPassageCuts.end())
            for (const auto& cut:it->second)
                if (nearGuide(cut) && passageCuts.size()<16) passageCuts.push_back(cut);
        if (auto it=work.knownOutlineCuts.find(id_);it!=work.knownOutlineCuts.end())
            for (const auto& cut:it->second)
                if (nearGuide(cut) && passageCuts.size()<16) passageCuts.push_back(cut);
    }
    // Only walk cuts discovered inside this window drive cutAtEntry.
    std::vector<std::vector<Point>> walkCuts;
    bool entryCutsOnly=true;
    // Each learned cut names physical contacts in this window. A
    // contact common to many cuts is a poor place to spend the next
    // frame, even before another complete cut has been assembled.
    // This term affects queue order alone, never reachability or budget.
    std::map<Point,Cost> demand;
    // Index every contact cell mentioned by a learned cut so each prefix
    // keeps a compact bitmask of the non-walk frames it already covers.
    // Closures then compare masks instead of re-walking parent chains.
    std::vector<Point> maskCells;
    std::map<Point,std::size_t> maskIndex;
    std::size_t maskWords=0;
    std::vector<std::vector<std::uint64_t>> walkCutMasks;
    const auto indexMaskCells=[&] {
        bool added=false;
        const auto ensure=[&](Point at) {
            if (maskIndex.contains(at)) return;
            maskIndex.emplace(at,maskCells.size());
            maskCells.push_back(at);
            added=true;
        };
        for (const auto& cut : passageCuts) for (Point at : cut) ensure(at);
        for (const auto& cut : walkCuts) for (Point at : cut) ensure(at);
        const std::size_t words=(maskCells.size()+63)/64;
        if (words!=maskWords) { maskWords=words; added=true; }
        return added;
    };
    const auto cutMaskOf=[&](const std::vector<Point>& cut) {
        std::vector<std::uint64_t> mask(maskWords,0);
        for (Point at : cut) {
            const auto it=maskIndex.find(at);
            if (it!=maskIndex.end()) mask[it->second/64]|=1ULL<<(it->second%64);
        }
        return mask;
    };
    const auto closesMask=[&](const std::vector<std::uint64_t>& have,const std::vector<std::uint64_t>& want) {
        for (std::size_t i=0;i<want.size();++i) {
            const std::uint64_t word=i<have.size() ? have[i] : 0ULL;
            if ((word&want[i])!=want[i]) return false;
        }
        return true;
    };
    const auto updatePressure=[&](Prefix& p) {
        p.pressure=p.parent ? p.parent->pressure : 0;
        if (p.parent) for (const auto& frame : catalog.Shape(p.step.shape).frames)
            if (LocalWalkGraph::FrameLevel(frame,datum_)==MapDomain::Outside)
                if (auto it=demand.find(p.step.origin+frame.offset);it!=demand.end()) p.pressure+=it->second;
    };
    const auto closes=[&](const Prefix& prefix,const std::vector<Point>& cut,int* lastContact=nullptr) {
        return std::ranges::all_of(cut,[&](Point at) {
            for (auto p=&prefix;p->parent;p=p->parent) {
                const auto& step=p->step;
                for (const auto& frame : catalog.Shape(step.shape).frames)
                    if (step.origin+frame.offset==at) {
                        // Twice the station of the tile's midpoint on the
                        // actual chain. A fold may put both ends side by side.
                        if (lastContact) *lastContact=std::max(*lastContact,p->parent->travel+p->travel);
                        return LocalWalkGraph::FrameLevel(frame,datum_)==MapDomain::Outside;
                    }
            }
            return false;
        });
    };
    std::deque<Prefix> labels;
    struct Priority {
        Cost total;
        int faults;
        Cost suffix;
        double score;
        std::size_t index;
        // Drift is fixed by the prefix once tracking starts. Keep it
        // beside the heap key so comparisons need not chase two labels.
        int drift=0;
        auto operator<=>(const Priority&) const = default;
    };
    std::vector<Priority> choices;
    // Different occupied prefixes can reach the same socket. Keep them
    // all, but let a fresh contact compete with repeated approaches to
    // the same dead end. This ordering term never enters path length.
    std::pmr::unordered_map<Vertex,int,decltype(vertexHash)> expanded(0,vertexHash,&memory);
    // Get a connected fallback before promoting style. Once a complete
    // chain is in the frontier, compare the number of avoidable breaks
    // on the entire prefix, including the closing seam. All branches
    // share the original budget and retain their actual occupied cells.
    // On a return the two ends can be closer to each other than to the
    // intervening bend. Even a valid first closure can then omit an entire
    // arm. Compare contacts in traversal order from the opening, using the
    // same discrete Frechet rows as for a rejected fixture shortcut.
    const bool returnsOnItself=!guide.empty() && guide.front().normal && guide.back().normal &&
        (*guide.front().normal^2)==*guide.back().normal;
    bool track=!guide.empty() && (wholeRing || returnsOnItself);
    const auto align=[&](Prefix& p) {
        if (guide.empty() || !p.match.empty()) return;
        const auto v=InterfacePoint(p.step.next);
        p.match.reserve(guide.size());
        int last=std::numeric_limits<int>::max();
        for (std::size_t i=0; i<guide.size(); ++i) {
            const auto& g=guide[i];
            const auto contact=g.at+(g.normal ? g.Peer() : g.at);
            const auto before=p.parent ? p.parent->match[i] : (i ? last : 0);
            const auto prior=i && p.parent ? p.parent->match[i-1] : before;
            last=std::max(distance(v,contact),std::min({before,prior,last}));
            p.match.push_back(last);
        }
        const auto closest=std::ranges::min_element(p.match);
        p.drift=p.terminal ? p.match.back() : *closest;
        p.unmatched=p.terminal ? 0 : int(p.match.end()-closest)-1;
    };
    // Evaluate the amount of bending on this free arc, without tying
    // individual turns to points of the guide. Both legs of a corner
    // advance in grid coordinates, including diagonal native contacts.
    const double bendWeight=profile_ && wave.strength && span && !edit.open.entry && !edit.open.exit
        ? wave.At(guide[span/2].at)/100. : 0.;
    bool preferStyle=false,enforceRate=false,preferRemaining=false;
    bool favorExit=false;
    // The connector travels in half-cell units. Only price its present
    // offset: a detour that returns to the guide has paid for its length.
    // These distances affect only passage recovery. A free rim can have
    // thousands of sockets on each side, most of which never expand.
    // Defer this scan until a cut actually uses it, once per label.
    const auto computeDistances=[&](Prefix& p) {
        if (p.remainingDistance>=0) return;
        const auto v=InterfacePoint(p.step.next);
        int back=guide.empty() ? 0 : std::numeric_limits<int>::max();
        for (const auto& g : guide) {
            const auto delta=v-(g.at+(g.normal ? g.Peer() : g.at));
            const auto d=distance(delta,{});
            if (d>=back) continue;
            back=d;
            const auto normal=g.normal ? Direction[*g.normal] : Point{};
            p.offset=delta.x*normal.x+delta.y*normal.y;
        }
        if (edit.open.entry)
            p.entryOffset=p.parent ? p.parent->entryOffset : distance(v,InterfacePoint(start));
        p.remainingDistance=distance(v,InterfacePoint(goal));
        p.backDistance=back;
    };
    const auto measureRecovery=[&](Prefix& p) {
        computeDistances(p);
        const int left=p.terminal ? 0 : p.remainingDistance;
        // A learned cut redirects the chain. Keep the actual distance
        // from each free socket to its own end of the guide. Otherwise
        // all rim starts cost zero and closing beside the start wins.
        const int slide=p.entryOffset+(p.terminal && edit.open.exit ? p.remainingDistance : 0);
        p.recovery=Cost(p.travel)+left+2*(p.backDistance+slide);
        if (passageCuts.size()>1 && !guide.empty() && !wholeRing && !edit.open.entry && !edit.open.exit) {
            // A pointwise return to the guide repeatedly enters the same
            // barrier. Give both sides room for a continuous bypass, tapering
            // back to the fixed sockets. Distances are in half cells.
            const int clearance=std::min({p.travel,left,2*CliffPortApproach});
            for (int side=0;side<2;++side) {
                const int gap=std::abs(p.offset+(side ? clearance : -clearance));
                p.detour[side]=(p.parent ? p.parent->detour[side] : 0)+gap;
            }
            p.recovery=Cost(p.travel)+2*left+std::min(p.detour[0],p.detour[1]);
        }
    };
    const auto stepMaskOf=[&](const Step& step,std::vector<std::uint64_t>& into) {
        into.assign(maskWords,0);
        for (const auto& frame : catalog.Shape(step.shape).frames) {
            if (LocalWalkGraph::FrameLevel(frame,datum_)!=MapDomain::Outside) continue;
            const auto it=maskIndex.find(step.origin+frame.offset);
            if (it!=maskIndex.end()) into[it->second/64]|=1ULL<<(it->second%64);
        }
    };
    const auto rebuildMasks=[&] {
        std::vector<std::uint64_t> stepMask;
        for (auto& p : labels) {
            if (!p.parent) { p.mask.assign(maskWords,0); continue; }
            stepMaskOf(p.step,stepMask);
            p.mask=p.parent->mask;
            if (p.mask.size()<maskWords) p.mask.resize(maskWords,0);
            for (std::size_t i=0;i<maskWords;++i) p.mask[i]|=stepMask[i];
        }
    };
    std::set<std::tuple<Vertex,Cost,int,int>> alternatives;
    const auto worse=[&](const Priority& a,const Priority& b) {
        if (edit.finalOpening && a.total/unit!=b.total/unit)
            return a.total/unit>b.total/unit;
        // An outline mismatch at a protected turn says nothing about
        // walkability. A chord-based passage key can otherwise rank all
        // shortcuts ahead of the very first route around the witness.
        if (!passageCuts.empty() && ((!track && edit.lobes.empty()) || !preferWinding || !walkCuts.empty())) {
            // Once passage cuts are known, follow the guide except where it
            // forces a crossing. Price physical detour travel, diminishing contact
            // pressure and current (not historical) guide deviation so a bypass
            // can return to the curve instead of cutting the passage.
            const auto cost=[&](const Priority& key) -> Cost {
                const auto& p=labels[key.index];
                const Cost spread=key.total-p.distance-key.suffix;
                return p.recovery+spread+Cost(std::sqrt(double(p.pressure)*contactWeight))+(p.closesPassage ? contactWeight : 0);
            };
            if (cost(a)!=cost(b)) return cost(a)>cost(b);
        }
        if (enforceRate && track) {
            // Price the length available on the rest of the *ordered*
            // guide. Approaching the outlet on the wrong arm may look
            // short and still leave no room to pay for required turns.
            // This orders prefixes only. FitsVisible charges the actual
            // native length and both through continuations at the seam.
            const auto required=[&](const Priority& key) {
                const auto& p=labels[key.index];
                const auto turns=p.bendDemand.first;
                const int credit=p.cells+(p.terminal ? 0 : edit.rate.ends[1]+p.unmatched);
                const int lack=std::max(0,edit.rate.minimum*turns-credit);
                const Cost lead=key.total+contactWeight*(p.drift*2+p.unmatched)/2+2*edit.rate.minimum*turns;
                return std::pair{lack,lead};
            };
            if (required(a)!=required(b)) return required(a)>required(b);
        }
        if ((passageCuts.empty() && (favorExit || (!openArcs.empty() && edit.enclosure))) ||
            (!edit.lobes.empty() && walkCuts.empty())) {
            const auto cost=[](const Priority& key) { return key.total+key.suffix; };
            if (cost(a)!=cost(b)) return cost(a)>cost(b);
        }
        if (enforceRate) {
            const auto required=[&](const Priority& key) { return labels[key.index].bendDemand; };
            if (required(a)!=required(b)) return required(a)>required(b);
        }
        if (track) {
            const auto cost=[&](const auto& key) {
                return key.total+12*key.drift;
            };
            if (cost(a)!=cost(b)) return cost(a)>cost(b);
        } else if (preferStyle) {
            const auto quality=[&](const Priority& key) {
                const auto& p=labels[key.index];
                // In a shared strip a soft style fault must not push a
                // whole course through the next arm's approach.
                const Cost style=tight ? key.total+p.faults : p.faults;
                return std::tuple{p.contacts,style,preferRemaining ? key.suffix : Cost{}};
            };
            if (quality(a)!=quality(b)) return quality(a)>quality(b);
        }
        if (!track && bendWeight) {
            const auto cost=[&](const Priority& key) {
                return key.total+labels[key.index].lostBend;
            };
            if (cost(a)!=cost(b)) return cost(a)>cost(b);
        }
        return a>b;
    };
    const auto followOrder=[&] {
        if (track || guide.empty()) return;
        track=true;
        for (auto& p : labels) align(p);
        for (auto& key : choices) key.drift=labels[key.index].drift;
    };
    const auto preferFeasibleBends=[&] {
        if (enforceRate || edit.open.entry || edit.open.exit) return;
        enforceRate=true;
        // The chord of a folded guide misses its return leg. Retain
        // the ordered stations after the first real density rejection.
        if (!guide.empty() && span-1>distance(guide.front().at,guide.back().at)) followOrder();
        std::make_heap(choices.begin(),choices.end(),worse);
    };
    const auto push=[&](Priority p) {
        if (track) {
            auto& label=labels[p.index];
            align(label);
            p.drift=label.drift;
        }
        choices.push_back(p);
        std::push_heap(choices.begin(),choices.end(),worse);
    };
    const auto estimate=[&](Vertex port) -> std::optional<Cost> {
        if (const auto found=returns.find(port); found!=returns.end() && found->second.settled)
            return found->second.cost;
        if (queue.empty()) return {};
        return queue.top().first;
    };
    // Optional candidate-completeness counters. They observe the existing
    // search only; nothing below reads them back.
    struct SelectionDiag {
        long generated=0, footprint=0, port=0, estimate=0, winding=0, run=0, runSeam=0, bend=0, bendPlanned=0;
        long lastMate=0, dominance=0, passage=0, outline=0, commitOther=0, completeChains=0, uniqueChains=0;
        long budgetExhausted=0;
        // Frontier state at the first exhausted pop and what the budget skipped.
        bool frontierRecorded=false;
        long frontierAtBudget=0;
        long long bestRemaining=-1;
        long remainingNearGoal=0, remainingWithoutCut=0;
        long skippedPrefix=0, skippedComplete=0;
        long popsAfterLearn=0, learnEvents=0, completeAfterLearn=0, completeHitKnownCut=0;
        long passageEffects=0;
    } diag;
    std::set<std::uint64_t> diagChains, diagPassageEffects;
    const auto diagChainHash=[&](const Prefix& p) {
        std::uint64_t h=1469598103934665603ull;
        for (const Prefix* q=&p; q; q=q->parent) {
            h^=static_cast<std::uint64_t>(static_cast<std::uint32_t>(q->step.origin.x)); h*=1099511628211ull;
            h^=static_cast<std::uint64_t>(static_cast<std::uint32_t>(q->step.origin.y)); h*=1099511628211ull;
            h^=static_cast<std::uint64_t>(q->step.shape); h*=1099511628211ull;
        }
        return h;
    };
    const auto diagHashPoints=[&](const std::vector<Point>& points) {
        std::uint64_t h=1469598103934665603ull;
        for (const auto& p : points) {
            h^=static_cast<std::uint64_t>(static_cast<std::uint32_t>(p.x)); h*=1099511628211ull;
            h^=static_cast<std::uint64_t>(static_cast<std::uint32_t>(p.y)); h*=1099511628211ull;
        }
        return h;
    };
    // Only an actual failed chain can open this check. Keep its owner
    // and passage evidence for local withdrawal. A port barrier must
    // still separate the banks with every mutable site and every ramp
    // available, for *all* mates at the fixed sockets.
    enum class Barrier { None, Entry, Pair, Retained };
    Barrier barrier=Barrier::None;
    bool testedBarrier=false;
    const auto* uncheckedRim=edit.retained;
    const bool fixedPair=work.walking && !anchor && !wholeRing && !edit.open.entry && !edit.open.exit &&
        entries.size()==1 && exits.size()==1 && start!=goal && !departures.empty() && !arrivals.empty();
    struct PortBlocks {
        std::vector<Point> first,last,retained;
        std::array<std::optional<std::size_t>,4> failures;
    };
    std::optional<PortBlocks> portBlocks;
    const auto barriers=[&]() -> PortBlocks& {
        if (portBlocks) return *portBlocks;
        auto& b=portBlocks.emplace();
        b.first=mandatoryBlocks(departures,firstCells);
        b.last=mandatoryBlocks(arrivals,lastCells);
        for (const auto& piece:work.pieces)
            for (const auto& f:catalog.Shape(piece.shape).frames) {
                const auto p=piece.origin+f.offset;
                if (ground.Contains(p) && !owners.empty() && owners[ground.Index(p)]==std::size_t(&piece-work.pieces.data())
                    && LocalWalkGraph::FrameLevel(f,piece.datum)==MapDomain::Outside) b.retained.push_back(p);
            }
        return b;
    };
    const auto failures=[&](int mode) {
        auto& b=barriers();
        if (!b.failures[mode]) {
            std::vector<Point> blocked;
            if (mode&1) blocked.insert(blocked.end(),b.first.begin(),b.first.end());
            if (mode&2) blocked.insert(blocked.end(),b.last.begin(),b.last.end());
            b.failures[mode]=work.walking->OptimisticFailures(blocked,b.retained);
        }
        return *b.failures[mode];
    };
    int budget=allowance;
    const auto flushDiag=[&](std::string_view outcome) {
        if (!selectDiag || work.stagesDir.empty()) return;
        if (fixedPair && (diag.budgetExhausted || barrier==Barrier::Entry || barrier==Barrier::Pair)) {
            const auto& b=barriers();
            const auto file=work.stagesDir/"optimistic-passages.tsv";
            const bool header=!std::filesystem::exists(file);
            std::ofstream log(file,std::ios::app);
            if (header) log<<"window\tcontour\tentry\texit\tentry_blocks\texit_blocks\tO0\tO1\tO2\tO3\n";
            log<<work.windowSerial<<'\t'<<id_<<'\t'<<Coordinate(start.cell)<<'\t'<<Coordinate(goal.cell);
            for (const auto* cells:{&b.first,&b.last}) {
                log<<'\t';
                for (auto p:*cells) log<<Coordinate(p);
            }
            for (int mode=0;mode<4;++mode) log<<'\t'<<failures(mode);
            log<<'\n';
        }
        const auto path=work.stagesDir/"native-selection-diagnostics.tsv";
        const bool fresh=!std::filesystem::exists(path);
        std::ofstream out(path,std::ios::app);
        if (fresh)
            out<<"contour\tstart-x\tstart-y\tgoal-x\tgoal-y\toutcome\tgenerated\trejected_footprint\trejected_port"
                 "\trejected_estimate\trejected_winding\trejected_run\trejected_run_seam\trejected_bend"
                 "\trejected_bend_planned\trejected_last_mate\trejected_dominance\trejected_passage"
                 "\trejected_outline\trejected_commit\tcomplete_chains\tunique_complete_chains\tbudget_exhausted"
                 "\texpanded\tchoices_left\tallowance\tused\tfrontier_at_budget\tskipped_prefix_budget"
                 "\tskipped_complete_budget\tbest_remaining_cost\tremaining_near_goal\tremaining_without_known_cut"
                 "\tpops_after_learn\tlearn_events\tcomplete_after_learn\tcomplete_hit_known_cut"
                 "\tpassage_effect_chains\twindow_serial\tplacements\treturn_labels\treverse_settled"
                 "\tinvalidated_returns\tattachment_changes\tstale_estimates\tdeferred_estimates\testimates_frozen"
                 "\tjoint_mate_checks\tjoint_mate_rejections\tport_barrier\n";
        out<<id_<<'\t'<<start.cell.x<<'\t'<<start.cell.y<<'\t'<<goal.cell.x<<'\t'<<goal.cell.y<<'\t'<<outcome<<'\t'
            <<diag.generated<<'\t'<<diag.footprint<<'\t'<<diag.port<<'\t'<<diag.estimate<<'\t'<<diag.winding<<'\t'
            <<diag.run<<'\t'<<diag.runSeam<<'\t'<<diag.bend<<'\t'<<diag.bendPlanned<<'\t'<<diag.lastMate<<'\t'
            <<diag.dominance<<'\t'<<diag.passage<<'\t'<<diag.outline<<'\t'<<diag.commitOther<<'\t'
            <<diag.completeChains<<'\t'<<diag.uniqueChains<<'\t'<<diag.budgetExhausted<<'\t'
            <<expanded.size()<<'\t'<<choices.size()<<'\t'<<allowance<<'\t'<<(allowance-std::max(0,budget))<<'\t'
            <<diag.frontierAtBudget<<'\t'<<diag.skippedPrefix<<'\t'<<diag.skippedComplete<<'\t'
            <<diag.bestRemaining<<'\t'<<diag.remainingNearGoal<<'\t'<<diag.remainingWithoutCut<<'\t'
            <<diag.popsAfterLearn<<'\t'<<diag.learnEvents<<'\t'<<diag.completeAfterLearn<<'\t'
            <<diag.completeHitKnownCut<<'\t'<<diag.passageEffects<<'\t'<<work.windowSerial<<'\t'<<costs.size()<<'\t'
            <<returns.size()<<'\t'<<settledReturns<<'\t'<<invalidatedReturns<<'\t'<<pricing.adjustments<<'\t'
            <<pricing.stalePops<<'\t'<<pricing.pendingPops<<'\t'<<int(estimatesFrozen)<<'\t'
            <<guards.front().JointChecks()<<'\t'<<guards.front().JointBlocks()<<'\t'
            <<(barrier==Barrier::Entry ? "entry" : barrier==Barrier::Pair ? "pair" :
                barrier==Barrier::Retained ? "retained" : "-")<<'\n';
    };
    const auto extend=[&](const Prefix* prefix,CliffPort entry,RunState run,const ContourHistory& prior) {
        const auto previous=std::ranges::find_if(path | std::views::reverse,[&](const Step& step) {
            return !catalog.Shape(step.shape).corner.cap;
        });
        const auto lastArt=previous==path.rend() ? precedingArt : std::optional{previous->shape};
        for (const auto& step : stepsAt(entry)) {
            if (selectDiag) ++diag.generated;
            const auto& shape=catalog.Shape(step.shape);
            if (!step.placement->fits || overlaps(shape,step.origin)) { if (selectDiag) ++diag.footprint; continue; }
            const auto touchesEdge=[&](CliffPort port) {
                return step.placement->edge || shape.DirectExit(ground.Bounds(),step.origin,port);
            };
            if (!prefix->parent && edit.open.entry && !touchesEdge(entry)) { if (selectDiag) ++diag.port; continue; }
            if (shape.portWidth && (prefix->parent || !edit.open.entry)
                && !VisibleCrossSection(ground,entry,shape.portWidth)) { if (selectDiag) ++diag.port; continue; }
            trace("candidate",entry,step.origin,step.shape,"");
            const auto change=step.placement->winding;
            const auto winding=preferWinding ? (prefix->winding^change) : prefix->winding+(change && At(shape.ports[1],step.origin)==entry ? -change : change);
            const auto suffix=estimate({step.next,sheetOf(winding)});
            if (!suffix) { if (selectDiag) ++diag.estimate; continue; }
            auto after=run;
            step.run.Append(after);
            auto style=prior;
            int repeat=style.Append(step.displacement);
            const bool arriving=edit.open.exit ? touchesEdge(Across(step.next)) : endOf(step.next);
            if (arriving && edit.enclosure && !preferWinding && winding!=edit.enclosure->winding) {
                if (selectDiag) ++diag.winding;
                trace("reject",entry,step.origin,step.shape,"wrong winding");
                continue;
            }
            if (arriving) for (auto d : opening) repeat+=style.Append(d);
            if (repeat) trace("history",entry,step.origin,step.shape,"repeated motif");
            const auto corner=shape.corner;
            const int balance=corner.pair ? (corner.width==2 ? -1 : 1)
                * std::clamp(4+2*work.cornerBalance[corner.pair],-16,42) : 0;
            const bool repeated=!allowsRepeatedArt_ && !corner.cap && shape.tileVariants.size()==1 && lastArt==step.shape && !CanMergeAdjacent(shape);
            const auto part=step.run.start.run.heading;
            const bool turns=run.heading.length && part.length && run.heading.direction!=part.direction;
            const double turning=turns ? std::lerp(8.,-8.,wave.At(entry.cell)/100.) : 0.;
            const auto finish=arriving && wholeRing ? courseHead().run : closing;
            const auto length=std::max(ContinueRun(run.heading,part).length,
                arriving ? ContinueRun(after.heading,finish.heading).length : after.heading.length);
            if (!after.Fits()) {
                if (selectDiag) ++diag.run;
                trace("reject",entry,step.origin,step.shape,"offset run");
                continue;
            }
            const int excess=std::max(0,length-(2*preferredLength+1))+repeated;
            const auto lengthSoFar=prefix->distance+rank(*step.placement);
            const auto score=prefix->style+turning+balance;
            const auto faults=prefix->faults+int(excess!=0);
            // A clipped outer lane can carry the strip while its
            // centre port lies outside the map. Only two visible
            // reciprocal centre ports join the same measured run.
            const bool split=edit.rate.minimum && prefix->parent &&
                (!ground.Contains(entry.cell) || !ground.Contains(Across(entry).cell));
            if (split && !edit.rate.FitsVisible(prefix->cells,prefix->bends,prefix->fromEntry,false)) {
                if (selectDiag) ++diag.bend;
                trace("reject",entry,step.origin,step.shape,"bend rate");
                preferFeasibleBends();
                continue;
            }
            const auto append=[&](bool terminal,Cost tail) {
                if (terminal && !after.Fits(finish.offsets)) {
                    if (selectDiag) ++diag.runSeam;
                    trace("reject",entry,step.origin,step.shape,"offset run across seam");
                    return;
                }
                labels.push_back({prefix,{step.origin,step.shape,step.next,after},path.size()+1,
                    lengthSoFar,score,faults,prefix->contacts+step.placement->contacts,terminal});
                auto& node=labels.back();
                node.winding=winding;
                node.travel=prefix->travel+distance({},step.displacement);
                if (!passageCuts.empty()) {
                    measureRecovery(node);
                    updatePressure(node);
                    std::vector<std::uint64_t> stepMask;
                    stepMaskOf(node.step,stepMask);
                    node.mask=prefix->mask;
                    if (node.mask.size()<maskWords) node.mask.resize(maskWords,0);
                    for (std::size_t i=0;i<maskWords;++i) node.mask[i]|=stepMask[i];
                    node.closesPassage=prefix->closesPassage;
                    for (std::size_t k=0; k<walkCutMasks.size() && !node.closesPassage; ++k)
                        if (closesMask(node.mask,walkCutMasks[k])) node.closesPassage=true;
                }
                if (bendWeight) {
                    // A direct remaining chord gives a provisional length.
                    // This only orders the frontier; reverse costs and
                    // feasibility keep their usual physical meaning.
                    const int chord=distance(InterfacePoint(step.next),InterfacePoint(goal));
                    node.lostBend=static_cast<int>(std::lround(bendWeight*std::max(0,2*span-node.travel-chord)));
                }
                if (edit.rate.minimum) {
                    auto& child=labels.back();
                    const auto& [a,b]=shape.ports;
                    child.fromEntry=prefix->fromEntry && !split;
                    child.cells=(split ? 0 : prefix->cells)+1+distance(a.cell,b.cell);
                    child.bends=(split ? 0 : prefix->bends)+(a.facing!=(b.facing^2));
                    if (!prefix->parent) child.cells+=edit.rate.ends[0];
                    if (terminal) child.cells+=edit.rate.ends[1];
                    auto target=goal;
                    if (!edit.open.exit && !ground.Contains(Across(goal).cell)) target=At(goal,GridStep(goal.facing));
                    child.bendDemand=terminal ? std::pair{child.bends,0} :
                        edit.rate.Required(child.cells+edit.rate.ends[1],child.bends,step.next,target);
                    if (!edit.rate.AllowsTurns(child.bendDemand.first)) {
                        if (selectDiag) ++diag.bendPlanned;
                        trace("reject",entry,step.origin,step.shape,"bend rate on planned run");
                        labels.pop_back();
                        return;
                    }
                }
                push({lengthSoFar+tail,faults,tail,score+8*repeat+12*excess,labels.size()-1});
            };
            // Reaching the rim offers a stop, it never forces one. Retain
            // the continuing prefix when its next socket is still visible.
            if (arriving) append(true,terminalCost({step.next,sheetOf(winding)}));
            if ((!arriving || edit.open.exit) && (!shape.portWidth ||
                VisibleCrossSection(ground,Across(step.next),shape.portWidth))) append(false,*suffix);
            else if (selectDiag && (!arriving || edit.open.exit)) ++diag.port;
        }
    };

    // A prefix switch only unmarks the suffix beyond the common parent.
    std::vector<const Prefix*> current,append;
    std::vector<ContourHistory> histories{history};
    const auto visit=[&](const Prefix* leaf) {
        append.clear();
        while (leaf->parent && (leaf->depth>current.size() || current[leaf->depth-1]!=leaf)) {
            append.push_back(leaf);
            leaf=leaf->parent;
        }
        while (!current.empty() && current.back()!=leaf) {
            const auto step=path.back();
            path.pop_back();
            current.pop_back();
            occupy(catalog.Shape(step.shape),step.origin,Vacant);
            trace("withdraw",path.empty() ? selection.entry : path.back().next,step.origin,step.shape,"switching prefix");
        }
        if (histories.size()>current.size()+1) histories.resize(current.size()+1);
        if (!leaf->parent) selection.entry=leaf->step.next;
        for (const auto node : append | std::views::reverse) {
            const auto& step=node->step;
            occupy(catalog.Shape(step.shape),step.origin,Current);
            current.push_back(node);
            path.push_back(step);
        }
    };
    const auto reportCuts=[&](std::string_view outcome) {
        if (!work.passageLog || passageCuts.empty()) return;
        auto& out=*work.passageLog;
        out<<id_<<'\t'<<start.cell.x<<'\t'<<start.cell.y<<'\t'<<goal.cell.x<<'\t'<<goal.cell.y
            <<'\t'<<outcome<<'\t'<<allowance-std::max(0,budget)<<'\t'<<passageCuts.size()<<'\t';
        for (const auto& cut : passageCuts) {
            if (&cut!=&passageCuts.front()) out<<' ';
            for (auto p : cut) out<<Coordinate(p);
        }
        out<<'\n';
    };
    const auto complete=[&]() {
        selection.head=courseHead();
        selection.tail=path.empty() ? incoming : path.back().run;
        std::vector<BoundaryPlacement> pieces;
        if (anchor) pieces.push_back(*anchor);
        auto port=selection.entry;
        for (const auto& step : path) {
            const auto& shape=catalog.Shape(step.shape);
            const int end=At(shape.ports[0],step.origin)==port ? 0 : 1;
            pieces.push_back({step.origin,step.shape,id_,datum_,0,end});
            port=step.next;
        }
        if (anchor) SelectBoundaryArt(work,pieces,0,seed);
        if (!edit.commit(NativeBoundaryChain(pieces))) return false;
        if (work.trace) {
            port=selection.entry;
            for (const auto& step : path) {
                trace("accept",port,step.origin,step.shape,"connected chain");
                port=step.next;
            }
        }
        return true;
    };
    // Movable endpoints enter the same frontier. One inaccessible start
    // cannot use up the search while a nearby socket can already close.
    for (const auto entry : entries) {
        const Cost displacement=12*distance(start.cell,entry.cell);
        labels.push_back({nullptr,{{},NoBoundaryPiece,entry,incoming},0,displacement,0});
        push({displacement,false,0,0,labels.size()-1});
    }
    if (!passageCuts.empty()) {
        for (const auto& cut:passageCuts) for (auto at:cut) ++demand[at];
        if (indexMaskCells()) rebuildMasks();
        while (walkCutMasks.size()<walkCuts.size()) walkCutMasks.push_back(cutMaskOf(walkCuts[walkCutMasks.size()]));
        for (auto& p : labels) {
            measureRecovery(p);
            if (!p.closesPassage)
                for (std::size_t k=0; k<walkCutMasks.size() && !p.closesPassage; ++k)
                    if (closesMask(p.mask,walkCutMasks[k])) p.closesPassage=true;
        }
        std::make_heap(choices.begin(),choices.end(),worse);
    }
    std::size_t attachmentRevision=1;
    const Prefix* deferredVisit=nullptr;
    while (!choices.empty() && !separated) {
        std::pop_heap(choices.begin(),choices.end(),worse);
        const auto [total,faults,suffix,score,index,drift]=choices.back();
        choices.pop_back();
        auto& prefix=labels[index];
        const auto next=prefix.step.next;
        const bool done=prefix.parent ? prefix.terminal
            : !wholeRing && !edit.open.entry && !edit.open.exit && endOf(next);
        if (selectDiag) ++diag.popsAfterLearn;
        if (!done && budget<0) { if (selectDiag) ++diag.skippedPrefix; continue; }
        if (entries.size()==1 && !prefix.parent && !done && stepsAt(next).empty()) continue;
        // A re-priced prefix has the same occupied frames and the same
        // fixed-port supports. Only a newly rejected attachment can
        // remove a continuation. Keep open neighbour routes live because
        // those witnesses can change while another prefix is being used.
        const bool reprice=!done && prefix.validatedAt==attachmentRevision && openArcs.empty();
        if (!reprice) {
            deferredVisit=nullptr;
            visit(&prefix);
            if (!matesLeft() || !preservesArcs()) {
                if (selectDiag) ++diag.lastMate;
                trace("reject",next,prefix.step.origin,prefix.step.shape,"last unjoined mate");
                continue;
            }
            if (prefix.parent && profile_) {
                const auto& placed=prefix.step;
                auto& site=measure(placed.shape,placed.origin);
                if (site.fits && attach(site,catalog.Shape(placed.shape),placed.origin)) {
                    if (!site.fits) {
                        ++attachmentRevision;
                        recordHit(site,selection.blockers);
                    }
                    if (selectDiag) ++pricing.adjustments;
                    if (!estimatesFrozen) changed(placed,site);
                }
                if (!site.fits) continue;
                const auto cost=prefix.parent->distance+rank(site);
                if (cost!=prefix.distance) {
                    prefix.contacts=prefix.parent->contacts+site.contacts;
                    const auto adjusted=total+(cost-prefix.distance);
                    prefix.distance=cost;
                    push({adjusted,faults,suffix,score,index});
                    continue;
                }
            }
            if (!done && (!hasNext(next) || (exits.size()==1 && std::ranges::none_of(arrivals,[&](const auto& item) {
                return !overlaps(catalog.Shape(item.second),item.first);
            })))) continue;
            prefix.validatedAt=attachmentRevision;
        } else deferredVisit=&prefix;
        // Only compare estimates through the best competing total. When
        // a lower bound increases, re-order before extending this prefix.
        const Vertex vertex{next,sheetOf(prefix.winding)};
        const auto spread=done || !prefix.parent ? 0 : expanded[vertex];
        const auto limit=passageCuts.empty()
            ? (choices.empty() ? std::numeric_limits<Cost>::max() : std::max(total,choices.front().total)-prefix.distance)
            : std::max<Cost>(Cost(0),total-prefix.distance);
        if (!done && enclosed.contains(vertex)) continue;
        const bool settled=done || (!estimatesFrozen && advance(vertex,limit));
        if (!settled && enclosed.contains(vertex)) continue;
        const auto expected=done ? std::optional<Cost>{suffix} : estimate(vertex);
        if (!expected) { if (selectDiag) ++diag.estimate; continue; }
        const bool pending=!settled && !estimatesFrozen;
        if (pending || total!=prefix.distance+*expected+spread) {
            if (selectDiag) ++(pending ? pricing.pendingPops : pricing.stalePops);
            push({prefix.distance+*expected+spread,faults,*expected,score,index});
            continue;
        }
        if (deferredVisit) {
            visit(&prefix);
            deferredVisit=nullptr;
        }
        if (!edit.commit) {
            // A reachable socket alone says nothing about which side of
            // a fixture it approaches. Keep the contacts actually met
            // while opening both halves of the same native connection.
            IncludeContacts(selection.blockers,entered);
            IncludeContacts(selection.blockers,returned);
            flushDiag("connected");
            return selection;
        }
        if (done && total>=unit && budget<0) { if (selectDiag) ++diag.skippedComplete; continue; }
        if (done && (faults || prefix.contacts) && !preferStyle && !track) {
            preferStyle=true;
            choices.push_back({total,faults,suffix,score,index});
            std::make_heap(choices.begin(),choices.end(),worse);
            continue;
        }
        if (done) {
            if (edit.rate.minimum && !edit.rate.FitsVisible(prefix.cells,prefix.bends,prefix.fromEntry,true)) {
                trace("reject",next,prefix.step.origin,prefix.step.shape,"bend rate");
                preferFeasibleBends();
                continue;
            }
            if (edit.passageCut) edit.passageCut->clear();
            if (edit.outlineCut) edit.outlineCut->clear();
            if (selectDiag) {
                ++diag.completeChains;
                if (diagChains.insert(diagChainHash(prefix)).second) ++diag.uniqueChains;
            }
            if (complete()) {
                reportCuts("connected");
                flushDiag("connected");
                return selection;
            }
            if (selectDiag) {
                if (edit.passageCut && !edit.passageCut->empty()) ++diag.passage;
                else if (edit.outlineCut && !edit.outlineCut->empty()) ++diag.outline;
                else ++diag.commitOther;
            }
            // Preserve a complete chain and its actual rejection for
            // withdrawal. A proof about the fixed joints applies to
            // every other chain in this window, never to its successor.
            if (uncheckedRim) {
                if (uncheckedRim->Separates(ground,edit.projectionGuide)) {
                    barrier=Barrier::Retained;
                    break;
                }
                uncheckedRim=nullptr;
            }
            const auto cleanCut=[](std::vector<Point>& cut) {
                std::ranges::sort(cut);
                cut.erase(std::unique(cut.begin(),cut.end()),cut.end());
            };
            std::vector<Point> diagCut;
            bool diagMatchedPrior=false;
            if (selectDiag && edit.passageCut && !edit.passageCut->empty()) {
                diagCut=*edit.passageCut;
                cleanCut(diagCut);
                if (std::ranges::find(walkCuts,diagCut)!=walkCuts.end()) diagMatchedPrior=true;
                if (auto it=work.knownPassageCuts.find(id_); it!=work.knownPassageCuts.end()
                    && std::ranges::find(it->second,diagCut)!=it->second.end()) diagMatchedPrior=true;
            }
            bool learned=false;
            const std::size_t priorWalkCuts=walkCuts.size();
            if (edit.passageCut && !edit.passageCut->empty()) {
                auto walkCut=*edit.passageCut;
                cleanCut(walkCut);
                int lastContact=0;
                if (closes(prefix,walkCut,&lastContact) &&
                    std::ranges::find(walkCuts,walkCut)==walkCuts.end()) {
                    entryCutsOnly&=lastContact<prefix.travel;
                    walkCuts.push_back(walkCut);
                    auto& known=work.knownPassageCuts[id_];
                    if (known.size()<64 && walkCut.size()<=12 &&
                        std::ranges::find(known,walkCut)==known.end()) {
                        known.push_back(walkCut);
                        std::vector<PassageObstruction::PavedOwner> dependencies;
                        if (edit.failureWitness && *edit.failureWitness)
                            for (const auto& item : (*edit.failureWitness)->obstructions)
                                for (const auto& owner : item.pavedOwners) {
                                    if (std::ranges::find(dependencies,owner)==dependencies.end())
                                        dependencies.push_back(owner);
                                }
                        work.knownPassageDependencies[id_].push_back(std::move(dependencies));
                    }
                    learned=true;
                }
            }
            if (edit.outlineCut && !edit.outlineCut->empty()) {
                auto outline=*edit.outlineCut;
                cleanCut(outline);
                if (outline.size()<=12 && closes(prefix,outline,nullptr) &&
                    std::ranges::find(passageCuts,outline)==passageCuts.end()) {
                    auto& known=work.knownOutlineCuts[id_];
                    if (known.size()<64 && std::ranges::find(known,outline)==known.end()) known.push_back(outline);
                    passageCuts.push_back(outline);
                    learned=true;
                }
            }
            for (const auto& cut:walkCuts)
                if (std::ranges::find(passageCuts,cut)==passageCuts.end()) {
                    passageCuts.push_back(cut);
                    learned=true;
                }
            if (selectDiag && !diagCut.empty()) {
                const PassageWitness witness=edit.failureWitness && *edit.failureWitness
                    ? **edit.failureWitness : PassageWitness{};
                long candidateCaused=0, pavedCaused=0, fixedCaused=0;
                for (const auto& item : witness.obstructions) {
                    if (!item.candidateContacts.empty()) ++candidateCaused;
                    if (!item.pavedOwners.empty()) ++pavedCaused;
                    if (item.fixedContact) ++fixedCaused;
                }
                const auto cutHash=diagHashPoints(diagCut);
                std::vector<Point> effect{diagCut.begin(),diagCut.end()};
                effect.push_back(witness.first); effect.push_back(witness.last);
                std::sort(effect.begin(),effect.end());
                const auto effectHash=diagHashPoints(effect);
                if (diagPassageEffects.insert(effectHash).second) ++diag.passageEffects;
                const bool closesResult=closes(prefix,diagCut);
                int firstClosingDepth=-1;
                for (const Prefix* q=&prefix; q && q->parent; q=q->parent) {
                    bool covers=true;
                    for (const auto p : diagCut) {
                        bool found=false;
                        for (const auto& frame : catalog.Shape(q->step.shape).frames)
                            if (q->step.origin+frame.offset==p
                                && LocalWalkGraph::FrameLevel(frame,datum_)==MapDomain::Outside) { found=true; break; }
                        if (!found) { covers=false; break; }
                    }
                    if (covers) firstClosingDepth=static_cast<int>(q->depth);
                }
                std::vector<Point> footprint;
                for (const Prefix* q=&prefix; q && q->parent; q=q->parent)
                    for (const auto& frame : catalog.Shape(q->step.shape).frames)
                        footprint.push_back(q->step.origin+frame.offset);
                std::sort(footprint.begin(),footprint.end());
                footprint.erase(std::unique(footprint.begin(),footprint.end()),footprint.end());
                const auto footprintHash=diagHashPoints(footprint);
                const bool cutLearned=!diagMatchedPrior && std::ranges::find(walkCuts,diagCut)!=walkCuts.end();
                std::string originList;
                bool anyChanged=false;
                for (const auto& item : witness.obstructions) for (const auto& owner : item.pavedOwners) {
                    if (!originList.empty()) originList+=' ';
                    originList+=std::to_string(owner.contour)+":"+Coordinate(owner.origin);
                    if (!work.OwnsObstruction(owner)) anyChanged=true;
                }
                const auto key=std::pair{id_,cutHash};
                const auto origin=work.cutOrigins.try_emplace(key,work.windowSerial,work.transactionSerial).first;
                if (cutLearned) origin->second={work.windowSerial,work.transactionSerial};
                const bool reusedAfterWithdraw=diagMatchedPrior && origin->second.second<work.transactionSerial;
                const bool afterLearn=diag.learnEvents>0;
                const auto learningPath=work.stagesDir/"paving-cut-learning.tsv";
                const bool fresh=!std::filesystem::exists(learningPath);
                std::ofstream out(learningPath,std::ios::app);
                if (fresh)
                    out<<"window_serial\tcontour\tstart_x\tstart_y\tgoal_x\tgoal_y\tchain_hash\tfootprint_hash"
                         "\tpassage_effect_hash\tcut_hash\tcut_size\tcandidate_caused\tpaved_caused\tfixed_caused"
                         "\tcloses_result\tlearned_new\tmatched_prior_cut\tfirst_closing_depth\tpops_since_learn"
                         "\tcut_origin_window\tcut_origin_transaction\tcut_dependency_owners\tcut_dependency_changed"
                         "\tcut_reused_after_withdraw\tcut_still_valid\tcandidate_id\tpassage_id\tfirst_origin_id"
                         "\tlast_origin_id\tfailure_kind\tcomplete_after_learn\thit_known_after_learn\n";
                out<<work.windowSerial<<'\t'<<id_<<'\t'<<start.cell.x<<'\t'<<start.cell.y<<'\t'<<goal.cell.x<<'\t'
                    <<goal.cell.y<<'\t'<<diagChainHash(prefix)<<'\t'<<footprintHash<<'\t'<<effectHash<<'\t'
                    <<cutHash<<'\t'<<diagCut.size()<<'\t'<<candidateCaused<<'\t'<<pavedCaused<<'\t'<<fixedCaused
                    <<'\t'<<(closesResult?1:0)<<'\t'<<(cutLearned?1:0)<<'\t'<<(diagMatchedPrior?1:0)<<'\t'
                    <<firstClosingDepth<<'\t'<<diag.popsAfterLearn<<'\t'<<origin->second.first<<'\t'
                    <<origin->second.second<<'\t'<<originList<<'\t'<<(anyChanged?1:0)<<'\t'
                    <<(reusedAfterWithdraw?1:0)<<'\t'<<(anyChanged?0:1)<<'\t'<<witness.candidateHash<<'\t'
                    <<witness.passageId<<'\t'<<witness.firstOriginId<<'\t'<<witness.lastOriginId<<'\t'
                    <<EscapePavingField(witness.reason)<<'\t'<<(afterLearn?1:0)<<'\t'
                    <<(afterLearn && diagMatchedPrior?1:0)<<'\n';
                if (cutLearned) { ++diag.learnEvents; diag.popsAfterLearn=0; }
                if (afterLearn) ++diag.completeAfterLearn;
                if (afterLearn && diagMatchedPrior) ++diag.completeHitKnownCut;
            }
            if (fixedPair && !testedBarrier && edit.passageCut && !edit.passageCut->empty()) {
                testedBarrier=true;
                if (failures(3) && !failures(0)) {
                    barrier=failures(1) ? Barrier::Entry : Barrier::Pair;
                    break;
                }
            }
            if (learned && !passageCuts.empty()) {
                demand.clear();
                for (const auto& cut:passageCuts) for (auto at:cut) ++demand[at];
                if (indexMaskCells()) rebuildMasks();
                while (walkCutMasks.size()<walkCuts.size()) walkCutMasks.push_back(cutMaskOf(walkCuts[walkCutMasks.size()]));
                for (auto& p : labels) {
                    measureRecovery(p);
                    if (!p.parent) { p.pressure=0; continue; }
                    updatePressure(p);
                    if (!p.closesPassage)
                        for (std::size_t k=priorWalkCuts; k<walkCutMasks.size() && !p.closesPassage; ++k)
                            if (closesMask(p.mask,walkCutMasks[k])) p.closesPassage=true;
                }
                std::make_heap(choices.begin(),choices.end(),worse);
            } else if (!learned && !track && !guide.empty() && !prefix.closesPassage) {
                followOrder();
                std::make_heap(choices.begin(),choices.end(),worse);
            }
            continue;
        }
        if (prefix.parent && --budget<0) {
            if (selectDiag && !diag.frontierRecorded) {
                diag.frontierRecorded=true;
                diag.frontierAtBudget=static_cast<long>(choices.size());
                for (const auto& key : choices) {
                    const auto cost=key.total;
                    if (diag.bestRemaining<0 || cost<diag.bestRemaining) diag.bestRemaining=cost;
                    auto& label=labels[key.index];
                    computeDistances(label);
                    if (label.remainingDistance<=4) ++diag.remainingNearGoal;
                    if (!label.closesPassage) ++diag.remainingWithoutCut;
                }
            }
            continue;
        }
        if (preferStyle && !preferRemaining && !track && prefix.parent &&
            !alternatives.emplace(vertex,prefix.distance,prefix.contacts,prefix.faults).second) {
            if (selectDiag) ++diag.dominance;
            // Competing histories have met at one port with the same
            // approach cost and violations. Keep both footprints. Once
            // a complete route is waiting, break further quality ties
            // by the settled or lower-bound cost still to traverse.
            preferRemaining=true;
            std::make_heap(choices.begin(),choices.end(),worse);
        }
        // On a return, several different histories can all follow the
        // nearby arm perfectly and postpone the same necessary detour.
        // Once more histories have reached a socket than it has exits,
        // use the reverse graph to lead toward the exit. Keep the guide
        // penalty to break ties and keep all competing footprints.
        const int visits=++expanded[vertex];
        if (track && !favorExit && !preferStyle && passageCuts.empty() && !wholeRing &&
            exits.size()==1 && visits>int(stepsAt(next).size())) {
            favorExit=true;
            std::make_heap(choices.begin(),choices.end(),worse);
        }
        // Only an expansion needs motif state. A re-queue, completed
        // chain or rejected prefix still checks its full footprint.
        while (histories.size()<=current.size()) {
            const auto i=histories.size()-1;
            const auto from=i ? current[i-1]->step.next : selection.entry;
            histories.push_back(histories.back());
            histories.back().Advance(InterfacePoint(current[i]->step.next)-InterfacePoint(from));
        }
        extend(&prefix,next,prefix.step.run,histories.back());
    }
    // The last inspected chain is part of the frozen failure record.
    if (deferredVisit) visit(deferredVisit);
    selection.cutAtEntry=barrier==Barrier::Entry ||
        (barrier==Barrier::None && entryCutsOnly && !walkCuts.empty());
    if (selectDiag && budget<0) ++diag.budgetExhausted;
    reportCuts(selection.cutAtEntry ? "entry-cut" : "unresolved");
    selection.failure=barrier==Barrier::Retained ? "retained vertices separate the fixed joints" :
        barrier!=Barrier::None ? "mandatory socket frames separate playable banks" :
        budget<0 ? "native search budget exhausted" : "no non-overlapping native connection";
    flushDiag(selection.cutAtEntry ? "entry-cut" : "unresolved");
    if (firstExclusion) selection.failure+=", excluded cell at "+Coordinate(*firstExclusion);
    if (firstFixed) selection.failure+=", encountered fixed terrain footprint or clearance at "+Coordinate(*firstFixed);
    if (firstRequired) selection.failure+=", encountered unjoined socket at "+Coordinate(*firstRequired);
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
    // A cap only closes a corner of another piece. A circle of caps
    // has matching sockets but leaves no face of the enclosed region.
    if (std::ranges::all_of(pieces,[&](const auto& piece) {
        return rules.Shape(piece.shape).corner.cap;
    })) return false;
    const auto source=TwiceDirectedArea(contour.Edges());
    return actual && source && (actual>0)==(source>0);
}

// Choose a palette for the complete, already connected chain. A forced
// repeat at one joint must not disable variation at every other joint.
// For a loop the last-to-first seam counts just like any other seam.
void AssignNativeArt(const CurvePavingWork& work,std::span<BoundaryPlacement> pieces,std::uint32_t seed)
{
    if (pieces.empty()) return;
    const auto& rules=work.catalog;
    // Minimise repeats on the whole chain, preferring a clean seam with
    // retained artwork on ties. A single legal variant is always usable.
    struct Cost {
        int total=0,retained=0;
        auto operator<=>(const Cost&) const = default;
        Cost Add(int seams,bool adjacent=false) const {
            return {total+seams+adjacent,retained+seams};
        }
    };
    struct Entry {
        int tile;
        int seams=0;
        Cost repeats;
        std::size_t parent=0;
    };
    std::vector<std::vector<Entry>> palette(pieces.size());
    std::vector<bool> joined(pieces.size());
    for (std::size_t i=0; i<pieces.size(); ++i) {
        const auto& part=pieces[i];
        const auto& shape=rules.Shape(part.shape);
        const auto& choices=shape.tileVariants;
        if (choices.empty()) throw std::logic_error("native piece without artwork");
        const auto first=Variation(part.origin,seed)%choices.size();
        for (std::size_t j=0; j<choices.size(); ++j)
            palette[i].push_back({choices[(first+j)%choices.size()]});
        for (auto& entry : palette[i])
            entry.seams=work.RetainedRepeats(shape,part.origin,part.datum,entry.tile);
        joined[i]=pieces.size()>1 && ConnectedEnd(rules,pieces[i ? i-1 : pieces.size()-1],part)>=0;
    }
    const Cost infinity{3*static_cast<int>(pieces.size())+1};
    auto best=infinity;
    for (const auto& opening : palette.front()) {
        for (auto& entry : palette.front())
            entry.repeats=joined[0] && entry.tile!=opening.tile ? infinity : Cost{}.Add(entry.seams);
        for (std::size_t i=1; i<pieces.size(); ++i) {
            const auto& previous=palette[i-1];
            for (auto& entry : palette[i]) {
                entry.repeats=infinity;
                for (std::size_t j=0; j<previous.size(); ++j) {
                    const auto& prior=previous[j];
                    const auto cost=prior.repeats.Add(entry.seams,joined[i] && prior.tile==entry.tile);
                    if (cost>=entry.repeats) continue;
                    entry.repeats=cost;
                    entry.parent=j;
                }
            }
        }
        for (const auto& last : palette.back()) {
            const auto cost=last.repeats.Add(0,joined[0] && last.tile==opening.tile);
            if (cost>=best) continue;
            best=cost;
            auto choice=last;
            for (auto i=pieces.size(); i>0; --i) {
                pieces[i-1].tile=choice.tile;
                if (i>1) choice=palette[i-2][choice.parent];
            }
        }
        if (!best.total || !joined[0]) break;
    }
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
                    if (!junction.shape->traceSockets || junction.bindings.empty()) continue;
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

void TerrainCurve::SelectBoundaryArt(const CurvePavingWork& work,std::vector<BoundaryPlacement>& pieces,
    std::size_t first,std::uint32_t seed,const std::function<bool(const BoundaryPlacement&)>& releaseCap) const
{
    const auto& rules=work.catalog;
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
    AssignNativeArt(work,course,seed);
}

namespace
{
void CheckSolution(const HeightField& ground,const CliffRules& rules,const std::vector<Contour>& contours,
    const std::vector<BoundaryPlacement>& result,std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges,std::span<const int> wet,std::span<const BoundaryJunction> junctions,
    std::span<const FixedBoundaryPiece> through)
{
    std::map<std::tuple<BoundaryFamily,int,CliffPort>,std::size_t> ports;
    std::map<std::pair<std::size_t,CliffPort>,unsigned> edgeEnds;
    std::map<Point,std::uint8_t> dryNeighborFaces;
    std::vector<std::size_t> owners(static_cast<std::size_t>(ground.Extent())*ground.Extent(),contours.size());
    const auto claim=[&](Point at,std::size_t contour) {
        if (!ground.Contains(at)) return;
        auto& owner=owners[ground.Index(at)];
        if (owner!=contours.size()) throw std::runtime_error("overlapping boundary frames at "+Coordinate(at));
        owner=contour;
    };
    const auto addPort=[&](CliffPort actual,int datum,std::size_t contour) {
        const auto family=ProfileFor(contours[contour]).family;
        if (!ports.emplace(std::tuple{family,datum,actual},contour).second)
            throw std::runtime_error("repeated boundary port at "+Coordinate(actual.cell));
    };
    const auto add = [&]<typename Shape>(const Shape& shape,Point origin,int datum,std::size_t contour) {
        for (const auto& frame : shape.frames) claim(origin+frame.offset,contour);
        for (const auto port : shape.ports) addPort(At(port,origin),datum,contour);
    };
    for (const auto& piece : result) {
        const auto& shape=rules.Shape(piece.shape);
        add(shape,piece.origin,piece.datum,piece.contour);
        const auto& contour=contours[piece.contour];
        if (!contour.closed && !contour.Edges().empty()) for (int side : {0,1}) {
            const auto vertex=side ? contour.Edges().back().End() : contour.Edges().front().Start();
            for (const auto& frame : shape.frames) {
                const auto at=piece.origin+frame.offset,d=vertex-at;
                if ((d.x==0 || d.x==1) && (d.y==0 || d.y==1) && ground.Bounds().PerimeterCell(at)) {
                    edgeEnds[{piece.contour,At(shape.ports[piece.entry^side],piece.origin)}]|=1u<<side;
                    break;
                }
            }
        }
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
    for (const auto& ramp : ramps) add(*ramp.shape,ramp.origin,ramp.datum,ramp.contour);
    for (const auto& bridge : bridges) {
        for (const auto& frame : bridge.shape->frames) {
            const int depth=bridge.shape->Depth(frame.offset);
            const auto at=bridge.origin+frame.offset;
            if (!ground.Contains(at)) continue;
            const auto id=bridge.banks[depth>=2].contour;
            const int owner=(depth==1 || depth==2) ? static_cast<int>(contours[id].waterRegion) : 0;
            if (wet[ground.Index(at)]!=owner) throw ContourSolveFailure(id,"fixed footprint lost its curve side at "+Coordinate(at),at);
            claim(at,id);
        }
        for (const auto& bank : bridge.banks) for (const auto port : bank.ports)
            addPort(port,bridge.datum,bank.contour);
    }
    for (const auto& junction : junctions) {
        for (const auto& frame : junction.shape->frames)
            claim(junction.origin+frame.offset,contours.size()+1);
        for (const auto& binding : junction.bindings)
            addPort(binding.ports[binding.Uses(1)],binding.datum,binding.contour);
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
        for (const auto port : c.ports) addPort(port,c.datum,c.contour);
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
        if (found==ports.end()) {
            if (edgeEnds.contains({owner,port})) continue;
            throw std::runtime_error("open boundary port at "+Coordinate(port.cell));
        }
        const auto peer=found->second;
        if (peer==owner) continue;
        const auto here=edgeEnds.find({owner,port}),there=edgeEnds.find({peer,mate});
        if (here!=edgeEnds.end() && there!=edgeEnds.end()) {
            if ((here->second&2) && (there->second&1) &&
                ClippedCornerJoin(ground.Bounds(),contours[owner],contours[peer],port)) continue;
            if ((there->second&2) && (here->second&1) &&
                ClippedCornerJoin(ground.Bounds(),contours[peer],contours[owner],mate)) continue;
        }
        throw std::runtime_error("boundary port crossed into another contour at "+Coordinate(port.cell));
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
                if (ground.Contains(ramp.origin+offset)) cells[ground.Index(ramp.origin+offset)]=true;
            continue;
        }
        for (const auto at : {ramp.origin+ramp.shape->upperLanding,ramp.origin+ramp.shape->lowerLanding}) {
            if (ground.Contains(at)) cells[ground.Index(at)]=true;
        }
    }
    return cells;
}
}

// Only physically joined pieces extend a run. A fixed port may interrupt
// the sequence even when the original guide was a closed ring.
static int AdjacentOffsets(const CliffRules& rules,const Contour& contour,BoundaryWindow window,bool before)
{
    const auto pieces=window.course;
    auto current=before ? window.first : window.past-1;
    const auto retained=pieces.size()-(window.past-window.first);
    int offsets=0;
    while (offsets<MaximumShoreOffsetRun && std::size_t(offsets)<retained) {
        if (!contour.closed && (before ? current==0 : current+1==pieces.size())) break;
        const auto next=(current+(before ? pieces.size()-1 : 1))%pieces.size();
        if (!rules.Shape(pieces[next].shape).lateralOffset ||
            ConnectedEnd(rules,pieces[current],pieces[next])<0) break;
        current=next;
        ++offsets;
    }
    return offsets;
}

bool NativeBoundaryRunFits(const CliffRules& rules,const Contour& contour,std::span<const BoundaryPlacement> pieces)
{
    for (std::size_t i=0; i<pieces.size(); ++i)
        if (rules.Shape(pieces[i].shape).lateralOffset &&
            AdjacentOffsets(rules,contour,{pieces,i,i+1},true)>=MaximumShoreOffsetRun) return false;
    return PreservesRing(rules,contour,pieces);
}

bool NativeBoundaryMacroFits(const CliffRules& rules,std::span<const BoundaryPlacement> pieces,
    std::span<const BoundaryPlacement> before)
{
    const auto after=FindNativeMacroReach(rules,pieces,0,before.empty());
    if (after.empty() || before.empty()) return after.empty();
    // A completed course may already carry a distant style advisory.
    // Only the exact same measured reach can survive a local exchange.
    // Compare native ports and both smoothed ends, never station numbers
    // (which move with a splice) or just the number of long reaches.
    const auto existing=FindNativeMacroReach(rules,before);
    return std::ranges::all_of(after,[&](const NativeMacroReach& reach) {
        return std::ranges::any_of(existing,[&](const NativeMacroReach& prior) {
            return prior.measure.circular==reach.measure.circular &&
                prior.measure.measuredStart==reach.measure.measuredStart &&
                prior.measure.measuredEnd==reach.measure.measuredEnd &&
                prior.ports==reach.ports;
        });
    });
}

TerrainDraft TerrainGeneration::StageKeyTerrain(const MapDomain& ground,const std::vector<PlannedRamp>& ramps,
    std::span<const WaterBridgePlacement> bridges,std::span<const BoundaryJunction> junctions,const PathGraph* paths,
    std::span<const FixedBoundaryPiece> through,std::size_t firstSection,std::span<const FixedTerrainPiece> standalone)
{
    if (std::ranges::count_if(ramps,AutomaticVeryWide)
        >MaximumVeryWideRamps) throw std::runtime_error("more than two ramps wider than 15 cells");
    const auto size=static_cast<std::size_t>(ground.Extent())*ground.Extent();
    TerrainDraft draft{std::vector<MapCell>(size),std::vector<bool>(size),RampLandings(ground,ramps),
        std::vector<bool>(size),std::vector<bool>(size),std::vector<bool>(size)};
    for (const auto& bridge : bridges) for (const auto& bank : bridge.landings) for (const auto at : bank)
        if (ground.Contains(at)) draft.clearLandings[ground.Index(at)]=true;
    enum class Binding { Surface, Boundary };
    const auto reserve=[&](Point at,MapCell cell,Binding binding,bool walkable,bool acceptsApron) {
        if (!ground.Contains(at)) return;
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
            reserve(at,{stamp.shape->tile,frame.subTile,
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
    result.excludesApron=reserved.excludesApron;
    result.boundaryClearance=reserved.boundaryClearance;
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
    std::span<const RimEdge> guide,const NativeBoundaryChain& chain,const RetainedArc& retained,
    std::string* rejection) const
{
    const auto& ground=work.domain;
    const auto remaining=[&](Point at) { return work.FrameAt(at); };
    if (!NativeBoundaryRunFits(work.catalog,*course_,chain.Pieces())) {
        if (rejection) *rejection="native run is incompatible with the contour";
        return {};
    }
    const auto incoming=NativeArcFrames(ground,work.catalog,*profile_,chain);
    auto projection=ProjectNativeArc(ground,work.fixed,work.contours,id_,original,guide,incoming,remaining,retained,rejection);
    if (!projection) return {};
    // A detour may pass through the old guide, but must not pass
    // around an entire independent, already paved cycle. Check the
    // live frame owners, including those in a local exchange.
    std::set<std::size_t> touched;
    for (const auto& [at,side] : projection->sweep) {
        const auto owner=work.FrameAt(at);
        if (owner.settled && owner.settled->closed && owner.contour!=id_) touched.insert(owner.contour);
    }
    for (auto other : touched) {
        bool complete=true;
        for (std::size_t i=0; i<work.pieces.size() && complete; ++i) if (work.pieces[i].contour==other) {
            const auto& piece=work.pieces[i];
            for (const auto& frame : work.catalog.Shape(piece.shape).frames) {
                const auto p=piece.origin+frame.offset;
                if (ground.Contains(p) && work.owners[ground.Index(p)]==i && !projection->sweep.contains(p)) {
                    complete=false;
                    break;
                }
            }
        }
        if (complete) {
            if (rejection) *rejection="arc swept an entire settled ring";
            return {};
        }
    }
    return projection;
}

bool TerrainCurve::TryWindow(const CurvePavingWork& work,BoundaryWindow window,const EditableArc& edit,std::uint32_t seed) const
{
    const auto& anchor=*edit.anchor;
    const auto& anchorShape=work.catalog.Shape(anchor.shape);
    const auto entry=At(anchorShape.ports[anchor.entry],anchor.origin);
    const auto start=Across(At(anchorShape.ports[anchor.entry^1],anchor.origin));
    const auto& last=edit.oldPieces.back();
    const auto goal=Across(At(work.catalog.Shape(last.shape).ports[last.entry^1],last.origin));
    RunState incoming,closing;
    incoming.offsets=AdjacentOffsets(work.catalog,*course_,window,true);
    closing.offsets=AdjacentOffsets(work.catalog,*course_,window,false);
    NativeRun(anchorShape,anchor.entry).Append(incoming);
    if (!incoming.Fits()) return false;
    ContourHistory history;
    history.Append(InterfacePoint(start)-InterfacePoint(entry));
    return SelectTiles(work,start,goal,{},incoming,closing,history,{},false,edit,wave_,seed).failure.empty();
}

std::vector<RimEdge> TerrainCurve::AvailableGuide(const CurvePavingWork& work,const PavedArcWindow& window,
    std::span<const RimEdge> course,const RetainedArc& retained) const
{
    const auto& ground=work.domain;
    const auto access=work.Access(id_,window.entry,Across(window.exit));
    // Follow connected free faces. An obstacle can extend farther
    // than the original guide, even when the detour is very short.
    const auto free=[&](Point at) {
        if (!ground.Contains(at)) return false;
        const auto index=ground.Index(at);
        return work.owners[index]==NoBoundaryPiece && !work.fixed.Occupied(index,datum_)
            && !work.Blocked(at,access);
    };
    const auto supported=[&](const RimEdge& edge) {
        return profile_->CoversEdge(free(edge.high),free(edge.Low()));
    };
    auto route=TraceNativeArc(ground,window.guide,course,{},supported,retained.vertices);
    return route.empty() ? std::vector<RimEdge>(course.begin(),course.end()) : route;
}

// In either direction, evaluate only the swept cells and the actual
// incoming frames. A retained frame already owns its passage level.
static void RecordPassageWitness(CurvePavingWork& work,std::size_t contour,const std::string& phase,
    const std::string& windowLabel,std::span<const BoundaryPlacement> pieces,
    const WalkPassageEvidence& evidence,const std::map<Point,int>& sweep)
{
    if (!work.passageWitnessLog && !work.passageOwnerLog) return;
    const std::size_t witnessId=work.passageWitnessSerial++;
    if (work.passageWitnessLog) {
        auto& out=*work.passageWitnessLog;
        out<<witnessId<<'\t'<<phase<<'\t'<<contour<<'\t'<<windowLabel<<'\t'<<witnessId<<'\t'
            <<evidence.reason<<'\t'<<evidence.first.x<<'\t'<<evidence.first.y<<'\t'
            <<evidence.last.x<<'\t'<<evidence.last.y<<'\t'<<evidence.cuts.size()<<'\t'<<evidence.changed.size()<<'\n';
    }
    if (!work.passageOwnerLog) return;
    auto& out=*work.passageOwnerLog;
    const auto& domain=work.domain;
    const auto& rules=work.catalog;
    std::map<Point,std::size_t> candidateCells;
    for (std::size_t i=0;i<pieces.size();++i)
        for (const auto& f : rules.Shape(pieces[i].shape).frames) candidateCells[pieces[i].origin+f.offset]=i;

    const auto pieceMovable=[&](std::size_t index) {
        const auto& piece=work.pieces[index];
        return !work.fixed.keyFrames[domain.Index(piece.origin)];
    };
    const auto probeSources=[&](Point cell) {
        std::vector<std::pair<std::string,Point>> outCells;
        outCells.push_back({"cell",cell});
        if (const auto high=evidence.coveredBy.find(cell);high!=evidence.coveredBy.end())
            outCells.push_back({"height-probe",high->second});
        return outCells;
    };
    auto emitRow=[&](const char* kind,const WalkCutLevel& c,const char* source,const char* type,
        long long ownerContour,long long ownerPiece,Point frameAt,bool movable,const std::string& why) {
        out<<witnessId<<'\t'<<kind<<'\t'<<c.at.x<<'\t'<<c.at.y<<'\t'<<c.beforeLevel<<'\t'<<c.afterLevel<<'\t'
            <<(c.proposalChanged?1:0)<<'\t'<<source<<'\t'<<type<<'\t'<<ownerContour<<'\t'<<ownerPiece<<'\t'
            <<frameAt.x<<'\t'<<frameAt.y<<'\t'<<(movable?1:0)<<'\t'<<why<<"\t-\n";
    };
    const auto attribute=[&](const char* kind,const WalkCutLevel& c) {
        bool found=false;
        for (const auto& [source,probe] : probeSources(c.at)) {
            if (!domain.Contains(probe)) continue;
            bool hit=false;
            if (const auto it=candidateCells.find(probe); it!=candidateCells.end()) {
                emitRow(kind,c,source.c_str(),"candidate",contour,it->second,probe,false,source==std::string("cell")?"candidate-frame":"candidate-height");
                found=hit=true;
            }
            const auto owner=work.owners[domain.Index(probe)];
            if (owner!=NoBoundaryPiece && owner<work.pieces.size()) {
                const auto& piece=work.pieces[owner];
                emitRow(kind,c,source.c_str(),"paved-piece",piece.contour,owner,probe,pieceMovable(owner),
                    (source=="cell"?std::string("paved-frame"):std::string("paved-height")));
                found=hit=true;
            }
            if (work.fixed.keyFrames[domain.Index(probe)] || work.fixtures.RequiresFrame(probe)) {
                emitRow(kind,c,source.c_str(),"fixed",0,-1,probe,false,
                    source=="cell"?"fixed-frame":"fixed-height");
                found=hit=true;
            }
            if (!hit && source=="cell" && sweep.contains(probe)) {
                emitRow(kind,c,source.c_str(),"sweep",contour,-1,probe,false,"candidate-sweep-ground");
                found=true;
            }
        }
        if (!found) emitRow(kind,c,"none","none",0,-1,c.at,false,"no-direct-cell-owner");
    };
    std::set<Point> emitted;
    for (const auto& c : evidence.cuts) if (emitted.insert(c.at).second) attribute("lost-contact",c);
    for (const auto& c : evidence.changed) attribute("changed",c);
    for (const auto& e : evidence.lostEdges) {
        out<<witnessId<<'\t'<<"lost-edge\t"<<e.a.x<<'\t'<<e.a.y<<'\t'<<e.aBefore<<'\t'<<e.aAfter<<'\t'
            <<e.bBefore<<'\t'<<e.a.x<<'\t'<<e.a.y<<"\tedge\t0\t0\t"<<e.b.x<<'\t'<<e.b.y
            <<"\t0\tB_after="<<e.bAfter<<'\n';
    }
}


std::optional<WalkRejection> TerrainCurve::CheckPassages(CurvePavingWork& work,const ProjectedArc& arc,
    std::span<const BoundaryPlacement> pieces,WalkConnectivity::Changes& previous,std::vector<Point>& cut,
    WalkPassageEvidence* evidence) const
{
    if (!work.walking) return {};
    WalkConnectivity::Changes changed;
    for (const auto& [at,side] : arc.sweep)
        if (work.domain.Contains(at) && work.owners[work.domain.Index(at)]==NoBoundaryPiece)
            work.walking->AddArcChange(changed,at,profile_->SurfaceForSide(*course_,side),id_,side);
    for (const auto& piece : pieces) for (const auto& frame : work.catalog.Shape(piece.shape).frames) {
        const auto at=piece.origin+frame.offset;
        if (work.domain.Contains(at)) changed[at]=WalkConnectivity::FrameContact(frame,piece.datum);
    }
    WalkPassageEvidence localEvidence;
    WalkPassageEvidence* activeEvidence=evidence ? evidence : (work.originDiagLog ? &localEvidence : nullptr);
    static const auto sampleMode=PavingEnv("NG_WALK_SNAPSHOT");
    static const auto onlyWindow=std::strtoul(sampleMode.c_str(),nullptr,10);
    const bool sampleWalk=!sampleMode.empty() && (!onlyWindow || work.windowSerial==onlyWindow);
    std::vector<WalkConnectivity::WalkSample> samples;
    if (sampleWalk && work.sampleWindow!=work.windowSerial) {
        work.sampleWindow=work.windowSerial;
        work.sampleCount=0;
    }
    auto rejection=work.walking->Accept(changed,previous,&cut,activeEvidence,
        sampleWalk && !work.stagesDir.empty() && activeEvidence && work.sampleCount<2 ? &samples : nullptr);
    if (rejection && !samples.empty()) {
        std::ofstream log(work.stagesDir/("walk-rejection-"+std::to_string(work.windowSerial)+"-"
            +std::to_string(++work.sampleCount)+".tsv"));
        log<<"contour\tx\ty\tbefore\tafter\traw\theight\tcomponent\tfirst\tlast\tfixed\towner\tcandidate\tsweep\tcut\n";
        std::set<Point> frames;
        for (const auto& piece : pieces) for (const auto& f : work.catalog.Shape(piece.shape).frames)
            frames.insert(piece.origin+f.offset);
        for (const auto& s : samples) {
            const auto i=work.domain.Index(s.at);
            const auto owner=work.owners[i];
            log<<id_<<'\t'<<s.at.x<<'\t'<<s.at.y<<'\t'<<s.before<<'\t'<<s.after<<'\t'<<s.raw<<'\t'<<s.height
                <<'\t'<<s.component<<'\t'<<s.first<<'\t'<<s.last<<'\t'<<int(work.fixed.keyFrames[i])
                <<'\t'<<(owner==NoBoundaryPiece ? -1 : int(work.pieces[owner].contour))<<'\t'<<frames.contains(s.at)
                <<'\t'<<arc.sweep.contains(s.at)<<'\t'<<(std::ranges::find(cut,s.at)!=cut.end())<<'\n';
        }
    }
    if (rejection && work.originDiagLog) {
        const auto& ev=*activeEvidence;
        auto& out=*work.originDiagLog;
        for (const auto& snap : ev.origins) {
            std::map<std::string,int> counts;
            for (const auto& s : snap.sites) ++counts[s.category];
            out<<"origin\t"<<id_<<":"<<ev.firstAreaHadSize<<":"<<ev.lastAreaHadSize<<"\t"<<ev.first.x<<","<<ev.first.y<<'\t'
                <<ev.last.x<<","<<ev.last.y<<'\t'<<snap.area<<'\t'
                <<snap.center.x<<","<<snap.center.y<<'\t'<<snap.floor<<'\t'
                <<snap.sitesCount<<'\t'<<snap.deepestCount<<'\t'
                <<snap.beforeSize<<'\t'<<snap.afterSize<<'\t'<<snap.beforeComponent<<'\t'<<snap.afterComponent<<'\t'
                <<snap.beforeWitness.x<<","<<snap.beforeWitness.y<<'\t'<<snap.afterWitness.x<<","<<snap.afterWitness.y<<'\t'
                <<(snap.beforeSplit?1:0)<<'\t'<<(snap.afterSplit?1:0)<<'\t'<<ev.rejectionKind<<'\t'
                <<counts["walk-after"]<<'\t'<<counts["direct"]<<'\t'<<counts["shadow"]<<'\t'<<counts["level-change"]<<'\t'<<counts["unwalked"]<<'\n';
        }
        // Also dump the full site list of the last origin for the first 3 witnesses.
        if (ev.lastAreaIndex>=0 && ev.lastAreaIndex<static_cast<long long>(ev.origins.size()+16)) {
            for (const auto& snap : ev.origins) {
                if (snap.area!=static_cast<std::size_t>(ev.lastAreaIndex)) continue;
                static std::set<std::pair<int,int>> dumpedLast;
                if (dumpedLast.emplace(ev.last.x,ev.last.y).second) {
                    for (const auto& s : snap.sites)
                        out<<"site\t"<<id_<<"\t"<<ev.first.x<<","<<ev.first.y<<'\t'
                            <<ev.last.x<<","<<ev.last.y<<'\t'<<snap.area<<'\t'
                            <<s.at.x<<','<<s.at.y<<"\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t"<<s.category<<"\n";
                }
            }
        }
        for (const auto& lp : ev.landingPairs) {
            out<<"pair\t"<<id_<<"\t"<<ev.first.x<<","<<ev.first.y<<'\t'
                <<ev.last.x<<","<<ev.last.y<<'\t'<<lp.from.x<<","<<lp.from.y<<'\t'<<lp.to.x<<","<<lp.to.y<<'\t'
                <<(lp.before?1:0)<<'\t'<<(lp.after?1:0)<<'\t'<<lp.fromBefore<<'\t'<<lp.toBefore<<'\t'<<lp.fromAfter<<'\t'<<lp.toAfter<<'\t'
                <<ev.rejectionKind<<"\t\t\t\t\t\n";
        }
        out.flush();
    }
    if (rejection && evidence) {
        std::map<Point,std::pair<int,int>> priorLevels;
        for (const auto& c : evidence->changed) priorLevels[c.at]={c.beforeLevel,c.afterLevel};
        // Only candidate non-walk frames that directly cover a lost walk cell or
        // cast a rock shadow that kills a prior walk cell are passage contacts.
        // closes() requires every listed cell to sit on one prefix, so keeping
        // only direct causal contacts yields a small, specific cut.
        std::map<Point,int> responsibility;
        for (const auto& piece : pieces) for (const auto& frame : work.catalog.Shape(piece.shape).frames) {
            const Point at=piece.origin+frame.offset;
            if (!work.domain.Contains(at) || LocalWalkGraph::FrameLevel(frame,piece.datum)!=MapDomain::Outside) continue;
            const auto contact=WalkConnectivity::FrameContact(frame,piece.datum);
            int cause=0;
            if (const auto it=priorLevels.find(at); it!=priorLevels.end()
                && it->second.first!=MapDomain::Outside && it->second.second==MapDomain::Outside) cause=2;
            if (contact.height>=CliffOcclusionRise) for (auto offset : BackProbes) {
                const auto it=priorLevels.find(at-offset);
                if (it!=priorLevels.end() && it->second.first!=MapDomain::Outside &&
                    it->second.second==MapDomain::Outside && CastsCliffShadow(it->second.first,contact.height))
                    cause=std::max(cause,1);
            }
            if (cause) responsibility[at]=std::max(responsibility[at],cause);
        }
        // Only contacts on the frontier that lost walking actually bridge the
        // separated banks. Map each such ground contact to its rock frame on
        // THIS candidate chain so every cell of the learned cut lies on a
        // non-walk frame that closes() can match simultaneously.
        if (!cut.empty()) return rejection;
        // LostContacts produced no cut (for instance when one observation
        // vanished). Group the candidate's responsible non-walk frames into
        // one intact cut set so closes() still tests a coherent barrier
        // footprint rather than punishing any single shared cell.
        std::vector<std::pair<int,Point>> ranked;
        for (const auto& [at,cause] : responsibility) {
            const int nearEnd=std::min(std::abs(at.x-evidence->first.x)+std::abs(at.y-evidence->first.y),
                std::abs(at.x-evidence->last.x)+std::abs(at.y-evidence->last.y));
            ranked.emplace_back(-cause*100000+nearEnd,at);
        }
        std::ranges::sort(ranked,[](const auto& a,const auto& b) {
            return std::tie(a.first,a.second.x,a.second.y)<std::tie(b.first,b.second.x,b.second.y);
        });
        std::vector<Point> chosen;
        for (const auto& [score,at] : ranked) {
            (void)score;
            chosen.push_back(at);
            if (chosen.size()>=12) break;
        }
        if (!chosen.empty()) cut=std::move(chosen);
    }
    return rejection;
}

void TerrainCurve::RefreshSeats(const CurvePavingWork& work,PendingWithdrawal& part) const
{
    const auto& window=part.window;
    const auto access=work.Access(id_,window.entry,Across(window.exit));
    const auto hold=[&](CliffPort port,bool entering) {
        std::vector<std::vector<Point>> options;
        for (auto& mate : NativeSeatFootprints(work,port,entering,access,entering ? window.straightEntry : window.straightExit))
            options.push_back(std::move(mate.cells));
        return FixedPortSeats{port,window.contour,std::move(options)};
    };
    part.seats.clear();
    const auto& native=part.hit.run->native;
    if (!native.Free(part.hit.first)) part.seats.push_back(hold(window.entry,true));
    if (!native.Free(part.hit.past)) part.seats.push_back(hold(Across(window.exit),false));
}

std::optional<ReconnectedArc> TerrainCurve::ReconnectWindow(CurvePavingWork& work,const PendingWithdrawal& part,
    const RetainedArc& retained,std::uint32_t seed,
        std::string& failure,NativeCollisions& blockers,NativeExchange& exchange,
        std::vector<PassageWitness>* passageWitnesses) const
{
    const auto& window=part.window;
    PavingWindowRequest request;
    request.mode=PavingWindowRequest::Mode::Reconnect;
    request.window=window;
    request.window.guide=AvailableGuide(work,window,window.guide,retained);
    request.window.wholeRing=false;
    request.retained=retained;
    request.originalGuide=window.guide;
    request.witnessPhase="reconnect";
    request.windowLabel=Coordinate(part.hit.run->native.Joint(part.hit.first).port.cell)+"->"
        +Coordinate(part.hit.run->native.Joint(part.hit.past).port.cell);
    request.exchange=&exchange;
    auto span=part.hit;
    if (!exchange.Expand(span,part)) request.finalOpening=part.requester;
    auto outcome=SolvePavingWindow(work,request,seed);
    auto& repaired=outcome.reconnected;
    if (repaired && request.finalOpening && work.exchanges) {
        const auto settled=[&](Point p){ return work.FrameAt(p); };
        for (const auto& piece : repaired->pieces) {
            const auto contact=AttachNativeFrame(work.domain,work.catalog,work.fixed,*profile_,
                work.catalog.Shape(piece.shape),piece.origin,datum_,settled);
            for (const auto& [shore,face] : contact.dryContacts) {
                auto& text=repaired->dryContacts;
                if (!text.empty()) text+=' ';
                text+=std::to_string(shore.x)+","+std::to_string(shore.y)+","+
                      std::to_string(face.x)+","+std::to_string(face.y);
            }
        }
    }
    if (!repaired) {
        blockers=std::move(outcome.selection.blockers);
        failure=std::move(outcome.selection.failure);
        if (!outcome.rejected.empty()) failure+=" ("+outcome.rejected+")";
        if (passageWitnesses) for (const auto& w : outcome.windowWitnesses) IncludePassageWitness(*passageWitnesses,w);
    }
    return repaired;
}

namespace
{
std::string PavingEnv(const char* name)
{
    char* value=nullptr;
    std::size_t size=0;
    if (_dupenv_s(&value,&size,name)!=0 || !value) return {};
    std::string text(value);
    free(value);
    return text;
}

std::string EscapePavingField(std::string_view text)
{
    std::string out;
    out.reserve(text.size()+4);
    for (const char c : text) {
        if (c=='\\') out+="\\\\";
        else if (c=='\t') out+="\\t";
        else if (c=='\n') out+="\\n";
        else if (c=='\r') out+="\\r";
        else out+=c;
    }
    return out;
}

// Frozen window files are plain values in a fixed order: both the writer and
// the reader below share one schema, so a replay cannot drift from the
// production inputs it is meant to restore.
class PavingBytes {
public:
    static constexpr std::uint32_t Version=2;
    void Write(const void* data,std::size_t size) { bytes_.append(static_cast<const char*>(data),size); }
    template<class T> void Pod(const T& value) {
        static_assert(std::is_trivially_copyable_v<T>,"frozen paving windows store plain values");
        static_assert(std::has_unique_object_representations_v<T>,"encode fields individually to avoid padding");
        Write(&value,sizeof value);
    }
    void Text(const std::string& value) {
        Pod<std::uint64_t>(value.size());
        Write(value.data(),value.size());
    }
    const std::string& Data() const { return bytes_; }
private:
    std::string bytes_;
};

class PavingReader {
public:
    explicit PavingReader(const std::string& data) : data_(data) {}
    template<class T> T Pod() {
        T value{};
        if (!ok_ || offset_+sizeof(T)>data_.size()) { ok_=false; return value; }
        std::memcpy(&value,data_.data()+offset_,sizeof value);
        offset_+=sizeof value;
        return value;
    }
    std::size_t Index() {
        const auto n=Pod<std::uint64_t>();
        if (n>(std::numeric_limits<std::size_t>::max)()) { ok_=false; return 0; }
        return static_cast<std::size_t>(n);
    }
    std::string Text() {
        const auto size=Pod<std::uint64_t>();
        if (!ok_ || size>data_.size()-offset_) { ok_=false; return {}; }
        std::string value(data_.data()+offset_,static_cast<std::size_t>(size));
        offset_+=static_cast<std::size_t>(size);
        return value;
    }
    bool Ok() const { return ok_; }
    bool Done() const { return ok_ && offset_==data_.size(); }
    std::size_t Offset() const { return offset_; }
private:
    const std::string& data_;
    std::size_t offset_=0;
    bool ok_=true;
};
}

std::string TerrainCurve::PavingStateDigest(const CurvePavingWork& work)
{
    std::uint64_t hash=1469598103934665603ull;
    const auto mix=[&](std::string_view text) {
        for (const char c : text) { hash^=static_cast<unsigned char>(c); hash*=1099511628211ull; }
        hash^='\n'; hash*=1099511628211ull;
    };
    const auto number=[&](long long value) { mix(std::to_string(value)); };
    const auto point=[&](Point p) { number(p.x); number(p.y); };
    mix("owners"); number(static_cast<long long>(work.owners.size()));
    for (const auto value : work.owners) number(static_cast<long long>(value));
    mix("pieces"); number(static_cast<long long>(work.pieces.size()));
    for (const auto& piece : work.pieces) {
        point(piece.origin); number(static_cast<long long>(piece.shape));
        number(static_cast<long long>(piece.contour)); number(piece.datum); number(piece.tile); number(piece.entry);
    }
    mix("contours"); number(static_cast<long long>(work.contours.size()));
    for (const auto& contour : work.contours) {
        number(contour.low); number(contour.closed); number(contour.heightStep);
        number(static_cast<long long>(contour.waterRegion));
        for (const auto& edge : contour.Edges()) { point(edge.high); number(edge.outward); }
    }
    if (!work.fixed.frameDivisions.empty()) {
        mix("frame divisions");
        number(static_cast<long long>(work.fixed.frameDivisions.size()));
        for (const auto p:work.fixed.frameDivisions) point(p);
    }
    mix("upcoming"); number(static_cast<long long>(work.upcoming.size()));
    for (const auto value : work.upcoming) number(value);
    if (work.constrainedArm) {
        mix("flanked");
        number(static_cast<long long>(*work.constrainedArm));
    }
    if (!work.apronCompetition.empty()) {
        mix("apron competition");
        number(static_cast<long long>(work.apronCompetition.size()));
        for (const auto value : work.apronCompetition) number(value);
    }
    if (work.pathSupport.ready && !work.pathSupport.open.empty()) {
        mix("pending roads");
        number(static_cast<long long>(work.pathSupport.open.size()));
        for (const auto& link:work.pathSupport.open) {
            number(static_cast<long long>(link.path->Id()));
            number(link.turnLimit);
            number(static_cast<long long>(link.footprint.size()));
            for (auto p:link.footprint) point(p);
        }
    }
    mix("seats"); number(static_cast<long long>(work.fixedPortSeats.size()));
    for (const auto& seat : work.fixedPortSeats) {
        point(seat.port.cell); number(seat.port.facing); number(seat.port.side);
        number(static_cast<long long>(seat.contour)); number(seat.sharedReach);
        number(seat.flatSide ? 1 : 0);
        if (seat.flatSide) point(*seat.flatSide);
        for (const auto& footprint : seat.footprints) {
            number(static_cast<long long>(footprint.size()));
            for (const auto& cell : footprint) point(cell);
        }
    }
    mix("connections"); number(static_cast<long long>(work.connections.size()));
    for (const auto& connection : work.connections) {
        number(static_cast<long long>(connection.contour)); number(connection.datum);
        number(connection.cut.first); number(connection.cut.last);
        for (const auto port : connection.ports) { point(port.cell); number(port.facing); number(port.side); }
        number(connection.straightApproach); number(connection.approach);
        number(static_cast<int>(connection.end));
    }
    mix("cornerBalance"); for (const int value : work.cornerBalance) number(value);
    mix("pending"); number(static_cast<long long>(work.pending.size()));
    for (const auto* part : work.pending) {
        number(static_cast<long long>(part->window.contour));
        point(part->window.entry.cell); point(part->window.exit.cell);
        number(static_cast<long long>(part->window.guide.size()));
        number(static_cast<long long>(part->retained.vertices.size()));
        number(static_cast<long long>(part->retained.edges.size()));
    }
    mix("pavedRuns"); number(static_cast<long long>(work.pavedRuns.size()));
    for (const auto& run : work.pavedRuns) {
        number(static_cast<long long>(run.contour)); number(static_cast<long long>(run.native.Size()));
    }
    const auto cuts=[&](const char* label,const std::map<std::size_t,std::vector<std::vector<Point>>>& learned) {
        mix(label); number(static_cast<long long>(learned.size()));
        for (const auto& [contour,cuts] : learned) {
            number(static_cast<long long>(contour)); number(static_cast<long long>(cuts.size()));
            for (const auto& cut : cuts) { number(static_cast<long long>(cut.size())); for (const auto& at : cut) point(at); }
        }
    };
    cuts("knownPassageCuts",work.knownPassageCuts);
    for (const auto& [contour,dependencies] : work.knownPassageDependencies)
        for (std::size_t i=0;i<dependencies.size();++i) for (const auto& owner : dependencies[i]) {
            mix("passageOwner"); number(contour); number(i); number(owner.contour);
            point(owner.origin); point(owner.frameCell); number(owner.sampledHeight);
        }
    cuts("knownOutlineCuts",work.knownOutlineCuts);
    if (work.walking) {
        std::ostringstream report;
        work.walking->Report(report);
        mix("walking"); mix(report.str());
    } else mix("nowalking");
    char buffer[32];
    snprintf(buffer,sizeof buffer,"%016llx",static_cast<unsigned long long>(hash));
    return buffer;
}

std::string TerrainCurve::EncodePavingRequest(const PavingWindowRequest& request,std::size_t serial,
    std::size_t contour,int datum,int family,std::uint32_t seed,const std::string& digest)
{
    PavingBytes writer;
    writer.Pod(PavingBytes::Version);
    writer.Pod<std::uint64_t>(contour);
    writer.Pod<std::int32_t>(datum);
    writer.Pod<std::int32_t>(family);
    writer.Pod<std::uint32_t>(seed);
    writer.Pod<std::uint64_t>(serial);
    writer.Text(digest);
    const auto& window=request.window;
    writer.Pod<std::uint64_t>(window.contour);
    writer.Pod(window.entry);
    writer.Pod(window.exit);
    writer.Pod(window.incoming);
    writer.Pod(window.closing);
    const auto history=window.history.Save();
    writer.Pod(history.turns);
    writer.Pod<std::int32_t>(history.next);
    writer.Pod<std::int32_t>(history.size);
    for (int i=0; i<ContourHistory::Window; ++i) {
        writer.Pod(history.headings[i]);
        writer.Pod<std::uint8_t>(history.suffixLengths[i]);
    }
    writer.Pod<std::uint64_t>(window.edges.size());
    for (const auto& edge : window.edges) writer.Pod(edge);
    writer.Pod<std::uint64_t>(window.guide.size());
    for (const auto& edge : window.guide) writer.Pod(edge);
    writer.Pod<std::uint8_t>(window.straightEntry ? 1 : 0);
    writer.Pod<std::uint8_t>(window.straightExit ? 1 : 0);
    writer.Pod<std::uint64_t>(window.first);
    writer.Pod<std::uint64_t>(window.past);
    writer.Pod<std::uint8_t>(window.wholeRing ? 1 : 0);
    writer.Pod<std::uint8_t>(window.open.entry);
    writer.Pod<std::uint8_t>(window.open.exit);
    writer.Pod<std::int32_t>(window.open.width);
    writer.Pod<std::int32_t>(window.open.directions);
    const auto& retained=request.retained;
    writer.Pod<std::uint8_t>(retained.closingArea ? 1 : 0);
    writer.Pod<std::int32_t>(retained.closingArea ? *retained.closingArea : 0);
    writer.Pod<std::uint64_t>(retained.vertices.size());
    for (const auto& vertex : retained.vertices) writer.Pod(vertex);
    writer.Pod<std::uint64_t>(retained.edges.size());
    for (const auto& edge : retained.edges) writer.Pod(edge);
    writer.Pod<std::uint8_t>(request.closureSeat ? 1 : 0);
    if (request.closureSeat) {
        const auto& seat=*request.closureSeat;
        writer.Pod(seat.port);
        writer.Pod<std::uint64_t>(seat.contour);
        writer.Pod<std::int32_t>(seat.sharedReach);
        writer.Pod<std::uint8_t>(seat.flatSide ? 1 : 0);
        if (seat.flatSide) writer.Pod(*seat.flatSide);
        writer.Pod<std::uint64_t>(seat.footprints.size());
        for (const auto& footprint : seat.footprints) {
            writer.Pod<std::uint64_t>(footprint.size());
            for (const auto& cell : footprint) writer.Pod(cell);
        }
    }
    writer.Pod<std::uint64_t>(request.opening.size());
    for (const auto& delta : request.opening) writer.Pod(delta);
    writer.Pod<std::uint8_t>(request.closing ? 1 : 0);
    writer.Pod(request.firstExitCell);
    writer.Pod(request.lastExitCell);
    writer.Pod<std::uint8_t>(request.interior ? 1 : 0);
    if (request.interior) writer.Pod(*request.interior);
    writer.Text(request.witnessPhase);
    writer.Text(request.windowLabel);
    writer.Pod<std::uint8_t>(request.mode==PavingWindowRequest::Mode::Reconnect ? 1 : 0);
    writer.Pod<std::uint64_t>(request.originalGuide.size());
    for (const auto& edge : request.originalGuide) writer.Pod(edge);
    writer.Pod<std::uint8_t>(request.finalOpening ? 1 : 0);
    writer.Pod<std::uint64_t>(request.finalOpening ? *request.finalOpening : 0);
    return writer.Data();
}

bool TerrainCurve::DecodePavingRequest(const std::string& text,PavingWindowRequest& request,std::size_t& serial,
    std::size_t& contour,int& datum,int& family,std::uint32_t& seed,std::string& digest,std::uint32_t& version)
{
    PavingReader reader(text);
    version=reader.Pod<std::uint32_t>();
    if (version!=1 && version!=PavingBytes::Version) return false;
    contour=reader.Index();
    datum=reader.Pod<std::int32_t>();
    family=reader.Pod<std::int32_t>();
    seed=reader.Pod<std::uint32_t>();
    serial=reader.Index();
    digest=reader.Text();
    auto& window=request.window;
    window.contour=reader.Index();
    window.entry=reader.Pod<CliffPort>();
    window.exit=reader.Pod<CliffPort>();
    window.incoming=reader.Pod<RunState>();
    window.closing=reader.Pod<RunState>();
    const auto turns=reader.Pod<std::uint64_t>();
    const auto next=reader.Pod<std::int32_t>();
    const auto size=reader.Pod<std::int32_t>();
    ContourHistory::Snapshot history{};
    history.turns=turns;
    history.next=next;
    history.size=size;
    for (int i=0; i<ContourHistory::Window; ++i) {
        history.headings[i]=reader.Pod<Point>();
        history.suffixLengths[i]=reader.Pod<std::uint8_t>();
    }
    if (!reader.Ok() || history.next<0 || history.next>=ContourHistory::Window
        || history.size<0 || history.size>ContourHistory::Window) return false;
    window.history.Restore(history);
    const auto edgeCount=reader.Pod<std::uint64_t>();
    if (edgeCount>1u<<20) return false;
    std::vector<RimEdge> edges;
    edges.reserve(static_cast<std::size_t>(edgeCount));
    for (std::uint64_t i=0; i<edgeCount; ++i) edges.push_back(reader.Pod<RimEdge>());
    const auto guideCount=reader.Pod<std::uint64_t>();
    if (guideCount>1u<<20) return false;
    window.guide.resize(static_cast<std::size_t>(guideCount));
    for (auto& edge : window.guide) edge=reader.Pod<RimEdge>();
    window.straightEntry=reader.Pod<std::uint8_t>()!=0;
    window.straightExit=reader.Pod<std::uint8_t>()!=0;
    window.first=reader.Index();
    window.past=reader.Index();
    window.wholeRing=reader.Pod<std::uint8_t>()!=0;
    window.open.entry=reader.Pod<std::uint8_t>()!=0;
    window.open.exit=reader.Pod<std::uint8_t>()!=0;
    if (version==1) reader.Pod<std::uint16_t>(); // Win32 padding before width
    window.open.width=reader.Pod<std::int32_t>();
    window.open.directions=reader.Pod<std::int32_t>();
    auto& retained=request.retained;
    const bool hasArea=reader.Pod<std::uint8_t>()!=0;
    const auto area=reader.Pod<std::int32_t>();
    if (hasArea) retained.closingArea=area;
    const auto vertexCount=reader.Pod<std::uint64_t>();
    if (vertexCount>1u<<22) return false;
    for (std::uint64_t i=0; i<vertexCount; ++i) retained.vertices.insert(reader.Pod<Point>());
    const auto retainedEdgeCount=reader.Pod<std::uint64_t>();
    if (retainedEdgeCount>1u<<20) return false;
    retained.edges.resize(static_cast<std::size_t>(retainedEdgeCount));
    for (auto& edge : retained.edges) edge=reader.Pod<RimEdge>();
    if (reader.Pod<std::uint8_t>()!=0) {
        FixedPortSeats seat;
        seat.port=reader.Pod<CliffPort>();
        seat.contour=reader.Index();
        seat.sharedReach=reader.Pod<std::int32_t>();
        if (reader.Pod<std::uint8_t>()!=0) seat.flatSide=reader.Pod<Point>();
        const auto footprintCount=reader.Pod<std::uint64_t>();
        if (footprintCount>1u<<16) return false;
        seat.footprints.resize(static_cast<std::size_t>(footprintCount));
        for (auto& footprint : seat.footprints) {
            const auto cellCount=reader.Pod<std::uint64_t>();
            if (cellCount>1u<<20) return false;
            footprint.resize(static_cast<std::size_t>(cellCount));
            for (auto& cell : footprint) cell=reader.Pod<Point>();
        }
        request.closureSeat=std::move(seat);
    }
    const auto openingCount=reader.Pod<std::uint64_t>();
    if (openingCount>1u<<20) return false;
    request.opening.resize(static_cast<std::size_t>(openingCount));
    for (auto& delta : request.opening) delta=reader.Pod<Point>();
    request.closing=reader.Pod<std::uint8_t>()!=0;
    request.firstExitCell=reader.Pod<Point>();
    request.lastExitCell=reader.Pod<Point>();
    if (reader.Pod<std::uint8_t>()!=0) request.interior=reader.Pod<Point>();
    request.witnessPhase=reader.Text();
    request.windowLabel=reader.Text();
    request.mode=reader.Pod<std::uint8_t>()!=0 ? PavingWindowRequest::Mode::Reconnect : PavingWindowRequest::Mode::Main;
    const auto originalCount=reader.Pod<std::uint64_t>();
    if (originalCount>1u<<20) return false;
    request.originalGuide.resize(static_cast<std::size_t>(originalCount));
    for (auto& edge : request.originalGuide) edge=reader.Pod<RimEdge>();
    const bool hasFinalOpening=reader.Pod<std::uint8_t>()!=0;
    const auto finalOpening=reader.Index();
    if (hasFinalOpening) request.finalOpening=finalOpening;
    // The production window passes an empty rim span; keep the field empty so
    // a frozen window cannot point at storage the replay does not own.
    if (edgeCount) return false;
    window.edges={};
    return reader.Done();
}

std::string TerrainCurve::EncodePavingOutcome(const PavingWindowOutcome& outcome)
{
    PavingBytes writer;
    const auto points=[&](const std::vector<Point>& list) {
        writer.Pod<std::uint64_t>(list.size());
        for (const auto& p : list) writer.Pod(p);
    };
    const auto& selection=outcome.selection;
    writer.Pod<std::uint8_t>(selection.failure.empty() ? 1 : 0);
    writer.Text(selection.failure);
    writer.Pod(selection.entry);
    writer.Pod(selection.tail);
    writer.Pod(selection.head.run);
    writer.Pod<std::uint8_t>(selection.head.singleHeading);
    writer.Pod<std::uint8_t>(selection.head.allOffsets);
    writer.Pod<std::uint64_t>(selection.path.size());
    for (const auto& step : selection.path) {
        writer.Pod(step.origin);
        writer.Pod<std::uint64_t>(step.shape);
        writer.Pod(step.next);
        writer.Pod(step.run);
    }
    writer.Pod<std::uint64_t>(selection.blockers.size());
    for (const auto& contact : selection.blockers) {
        writer.Pod<std::uint64_t>(contact.piece);
        writer.Pod(contact.cell);
        writer.Pod<std::uint64_t>(contact.contour);
    }
    writer.Pod<std::uint8_t>(selection.cutAtEntry ? 1 : 0);
    writer.Text(outcome.attachment);
    writer.Pod<std::uint8_t>(outcome.projected ? 1 : 0);
    if (outcome.projected) {
        writer.Pod<std::uint64_t>(outcome.projected->edges.size());
        for (const auto& edge : outcome.projected->edges) writer.Pod(edge);
        writer.Pod<std::uint64_t>(outcome.projected->sweep.size());
        for (const auto& [at,side] : outcome.projected->sweep) { writer.Pod(at); writer.Pod(side); }
    }
    writer.Pod<std::uint64_t>(outcome.previousWalk.size());
    for (const auto& [at,contact] : outcome.previousWalk) {
        writer.Pod(at);
        writer.Pod(contact.walk);
        writer.Pod(contact.height);
        writer.Pod<std::uint8_t>(contact.ordinary ? 1 : 0);
        writer.Pod<std::uint8_t>(contact.susceptible ? 1 : 0);
        writer.Pod<std::uint64_t>(contact.sweep.contour);
        writer.Pod(contact.sweep.winding);
        writer.Pod(contact.sweep.baseWalk);
        writer.Pod(contact.sweep.baseHeight);
    }
    points(outcome.cut);
    points(outcome.outlineCut);
    points(outcome.passageCutPoints);
    writer.Pod<std::uint64_t>(outcome.windowWitnesses.size());
    for (const auto& witness : outcome.windowWitnesses) {
        writer.Pod<std::uint64_t>(witness.contour);
        writer.Text(witness.phase);
        writer.Text(witness.window);
        writer.Text(witness.reason);
        writer.Pod(witness.first);
        writer.Pod(witness.last);
        points(witness.cut);
        writer.Pod<std::uint8_t>(witness.atEntry ? 1 : 0);
        writer.Pod<std::uint64_t>(witness.obstructions.size());
        for (const auto& obstruction : witness.obstructions) {
            writer.Pod(obstruction.cell);
            points(obstruction.candidateContacts);
            writer.Pod<std::uint64_t>(obstruction.pavedOwners.size());
            for (const auto& owner : obstruction.pavedOwners) {
                writer.Pod<std::uint64_t>(owner.contour);
                writer.Pod(owner.origin);
                writer.Pod(owner.frameCell);
                writer.Pod(owner.sampledHeight);
            }
            writer.Pod<std::uint8_t>(obstruction.fixedContact ? 1 : 0);
        }
    }
    writer.Pod<std::uint8_t>(outcome.reconnected ? 1 : 0);
    if (outcome.reconnected) {
        writer.Pod<std::uint64_t>(outcome.reconnected->arc.edges.size());
        for (const auto& edge : outcome.reconnected->arc.edges) writer.Pod(edge);
        writer.Pod<std::uint64_t>(outcome.reconnected->arc.sweep.size());
        for (const auto& [at,side] : outcome.reconnected->arc.sweep) { writer.Pod(at); writer.Pod(side); }
        writer.Pod<std::uint64_t>(outcome.reconnected->pieces.size());
        for (const auto& piece : outcome.reconnected->pieces) {
            writer.Pod(piece.origin);
            writer.Pod<std::uint64_t>(piece.shape);
            writer.Pod<std::uint64_t>(piece.contour);
            writer.Pod<std::int32_t>(piece.datum);
            writer.Pod<std::int32_t>(piece.tile);
            writer.Pod<std::int32_t>(piece.entry);
        }
    }
    writer.Text(outcome.rejected);
    return writer.Data();
}

TerrainCurve::PavingWindowOutcome TerrainCurve::SolvePavingWindow(CurvePavingWork& work,PavingWindowRequest& request,
    std::uint32_t seed) const
{
    const auto serial=++work.windowSerial;
    // NG_FREEZE_WINDOW=contour:ex,ey:xx,xy[:serial] records the request and
    // outcome of one production window solve. NG_REPLAY_WINDOW=<dir> reruns
    // that recorded request through this same function against the live work
    // state and compares the outcome before the run continues.
    struct Control {
        bool freeze=false, replay=false;
        std::size_t contour=0, serial=0;
        Point entry{}, exit{};
        std::string dir;
    };
    static const Control control=[] {
        Control parsed;
        parsed.dir=PavingEnv("NG_FREEZE_DIR");
        const auto freezeText=PavingEnv("NG_FREEZE_WINDOW");
        if (!freezeText.empty()) {
            std::vector<std::string> parts;
            std::size_t start=0;
            for (;;) {
                const auto colon=freezeText.find(':',start);
                if (colon==std::string::npos) { parts.push_back(freezeText.substr(start)); break; }
                parts.push_back(freezeText.substr(start,colon-start));
                start=colon+1;
            }
            const auto pairOf=[](const std::string& text,Point& at) {
                const auto comma=text.find(',');
                if (comma==std::string::npos) return false;
                try { at={std::stoi(text.substr(0,comma)),std::stoi(text.substr(comma+1))}; }
                catch (...) { return false; }
                return true;
            };
            try {
                if (parts.size()>=3 && parts.size()<=4 && pairOf(parts[1],parsed.entry) && pairOf(parts[2],parsed.exit)) {
                    const auto index=[](const std::string& text) {
                        std::size_t value{};
                        const auto end=text.data()+text.size();
                        const auto result=std::from_chars(text.data(),end,value);
                        if (result.ec!=std::errc{} || result.ptr!=end) throw std::invalid_argument("window index");
                        return value;
                    };
                    parsed.contour=index(parts[0]);
                    if (parts.size()==4) parsed.serial=index(parts[3]);
                    parsed.freeze=true;
                }
            } catch (...) { parsed.freeze=false; }
        }
        const auto replayDir=PavingEnv("NG_REPLAY_WINDOW");
        if (!replayDir.empty()) { parsed.replay=true; parsed.dir=replayDir; }
        return parsed;
    }();
    struct ReplayState {
        bool loaded=false, ready=false;
        PavingWindowRequest request;
        std::string expected, digest;
        std::size_t contour=0, serial=0;
        int datum=0, family=0;
        std::uint32_t seed=0;
        Point entry{}, exit{};
        std::filesystem::path dir;
    };
    static ReplayState replay;
    if (control.replay && !replay.loaded) {
        replay.loaded=true;
        replay.dir=control.dir;
        std::ifstream context(replay.dir/"window-context.bin",std::ios::binary);
        std::ifstream expected(replay.dir/"expected-selection.bin",std::ios::binary);
        if (!context || !expected) {
            fprintf(stderr,"REPLAY load-failed dir=%s\n",replay.dir.string().c_str());
        } else {
            const std::string contextBytes{std::istreambuf_iterator<char>(context),std::istreambuf_iterator<char>()};
            replay.expected.assign(std::istreambuf_iterator<char>(expected),std::istreambuf_iterator<char>());
            std::size_t frozenSerial=0;
            std::uint32_t version=0;
            std::string frozenDigest;
            if (DecodePavingRequest(contextBytes,replay.request,frozenSerial,replay.contour,replay.datum,
                replay.family,replay.seed,frozenDigest,version)) {
                if (version==1) {
                    // The old Win32 outcome copied the two indeterminate
                    // bytes after CourseStart's flags. Remove just these
                    // bytes from the in-memory copy of a legacy record.
                    PavingReader prior(replay.expected);
                    prior.Pod<std::uint8_t>();
                    prior.Text();
                    prior.Pod<CliffPort>();
                    prior.Pod<RunState>(); // tail
                    prior.Pod<RunState>(); // head
                    prior.Pod<std::uint8_t>();
                    prior.Pod<std::uint8_t>();
                    if (prior.Ok() && replay.expected.size()-prior.Offset()>=2)
                        replay.expected.erase(prior.Offset(),2);
                }
                replay.serial=frozenSerial;
                replay.digest=frozenDigest;
                replay.entry=replay.request.window.entry.cell;
                replay.exit=replay.request.window.exit.cell;
                replay.ready=true;
            } else {
                fprintf(stderr,"REPLAY decode-failed dir=%s\n",replay.dir.string().c_str());
            }
        }
    }
    const auto& live=request.window;
    const bool replaying=control.replay && replay.ready && !control.freeze
        && live.contour==replay.contour && live.entry.cell==replay.entry && live.exit.cell==replay.exit
        && (replay.serial==0 || replay.serial==serial);
    const bool freezing=control.freeze && !control.replay
        && live.contour==control.contour && live.entry.cell==control.entry && live.exit.cell==control.exit
        && (control.serial==0 || control.serial==serial);
    // Price the first window and any restored transaction with live
    // witnesses. A replacement is never a reservation of this route.
    PathCuts pathCuts;
    if (work.pathSupport.paths && !work.pathSupport.ready) PreservesPaths(work,{},pathCuts);
    const auto stateDigest=(freezing || replaying) ? PavingStateDigest(work) : std::string{};
    const auto solveSeed=replaying ? replay.seed : seed;
    if (replaying) request=replay.request;
    // A learned passage cut describes the contact pattern that produced it.
    // Once a paved owner it depended on has been withdrawn or replaced, the
    // cut no longer names the same obstruction; drop it instead of letting
    // stale pressure order later windows. Candidate-only cuts carry no
    // dependency and stay valid.
    {
        auto& known=work.knownPassageCuts[id_];
        auto& dependencies=work.knownPassageDependencies[id_];
        if (!known.empty()) {
            const auto present=[&](const auto& owner) { return work.OwnsObstruction(owner); };
            std::size_t kept=0;
            for (std::size_t i=0; i<known.size(); ++i) {
                if (!std::ranges::all_of(dependencies[i],present)) continue;
                if (kept!=i) {
                    known[kept]=std::move(known[i]);
                    dependencies[kept]=std::move(dependencies[i]);
                }
                ++kept;
            }
            if (kept!=known.size() && !PavingEnv("NG_SELECT_DIAG").empty())
                fprintf(stderr,"CUTPRUNE contour=%zu serial=%zu before=%zu after=%zu deps=%zu\n",
                    id_,serial,known.size(),kept,dependencies.size());
            known.resize(kept);
            dependencies.resize(kept);
        }
    }
    PavingWindowOutcome outcome;
    const auto& ground=work.domain;
    const auto& rules=work.catalog;
    auto& contour=*course_;
    auto& guide=request.window.guide;
    auto& cut=outcome.cut;
    auto& outlineCut=outcome.outlineCut;
    auto& passageCutPoints=outcome.passageCutPoints;
    auto& windowWitnesses=outcome.windowWitnesses;
    auto& attachment=outcome.attachment;
    const std::string witnessPhase=request.witnessPhase;
    const std::string windowLabel=request.windowLabel;
    std::optional<ReturnApproach> closure;
    if (request.closureSeat) closure.emplace(ground,*request.closureSeat);
    const auto keepFixtureSide=[&](EditableArc& edit,std::span<const RimEdge> original) {
        if (original.empty() || edit.open.entry || edit.open.exit) return;
        edit.retained=&request.retained;
        edit.projectionGuide=guide;
        const auto& w=request.window;
        const auto lift=[&](Point p,bool preference,bool contact=false) {
            const Point center=p+p;
            Point previous=InterfacePoint(w.entry);
            int winding=0;
            bool through=false;
            const auto append=[&](Point next) {
                through|=OnClosedSegment(previous,next,center);
                winding+=WindingStep(previous,next,center);
                previous=next;
            };
            for (auto e:original) append(e.Start()+e.Start()-Point{1,1});
            const auto end=original.back().End();
            append(end+end-Point{1,1});
            append(InterfacePoint(w.exit));
            if (through) return false;
            if (preference && !contact && winding==WindingStep(InterfacePoint(w.entry),InterfacePoint(w.exit),center)) return false;
            if (edit.enclosure) {
                if (edit.enclosure->center==center || std::ranges::any_of(edit.lobes,
                    [&](auto mark){return mark.center==center;})) return false;
                edit.lobes.push_back({center,winding,true});
            } else edit.enclosure=EditableArc::Enclosure{center,winding,preference};
            return true;
        };
        // If the straight chord cuts off an entire return, price both
        // sheets of the socket graph. Only the actual seam can decide
        // face incidence. Keep the other sheet available in the same search.
        if (work.pending.empty()) {
            // Even a straight chord has two ways around an intervening
            // body. The actual seam cannot sweep one of its fixed cells.
            // Prefer its original side early, without forbidding either
            // sheet on the approximate centreline of a native piece.
            for (auto p : work.fixed.faceWitnesses) if (lift(p,true)) return;
            // When a return must meet several transverse segments,
            // the chord can miss the entire crossing. Price the two
            // sides of a point in the deepest contact first. This is
            // only a preference on the existing graph. The committed
            // rim may meet each segment anywhere along its length.
            int reach=0;
            Point site{};
            for (const auto& line:work.fixed.crossings) {
                if (line.owner!=contour.waterRegion) continue;
                const auto offset=[&](RimEdge e) {
                    const auto p=line.Contact(e);
                    return line.first.x==line.last.x ? p.x-line.first.x : p.y-line.first.y;
                };
                const int a=offset(original.front()),b=offset(original.back());
                const int depth=std::min(std::abs(a),std::abs(b));
                if (a*b<=0 || depth<=reach) continue;
                std::optional<Point> first,last;
                for (auto e:original) if (line.Touches(e)) {
                    if (!first) first=line.Contact(e);
                    last=line.Contact(e);
                }
                if (!first) continue;
                site={(first->x+last->x)/2,(first->y+last->y)/2};
                reach=depth;
            }
            if (reach && lift(site,true)) return;
            // A reserved clearing is a face witness even before a neighbour
            // requests a withdrawal. Give a return around it the same reverse
            // distance field as a return around an explicit junction.
            if (!work.fixed.boundaryClearance.empty()) {
                std::set<Point> nearby;
                for (auto e:original) for (auto at:{e.high,e.Low()}) {
                    const auto collect=[&](Point p) {
                        if (ground.Contains(p) && work.fixed.OpenGround(ground.Index(p))) nearby.insert(p);
                    };
                    collect(at);
                    for (auto d:Direction) collect(at+d);
                }
                // Select separate clearings before redundant cells of a
                // single reservation. A third contact in the intervening
                // inlet may be on the chord's original side.
                std::vector<Point> reps;
                while (!nearby.empty()) {
                    std::vector<Point> component{*nearby.begin()};
                    nearby.erase(component.front());
                    for (std::size_t i=0;i<component.size();++i) for (auto d:Direction) {
                        const auto q=component[i]+d;
                        if (nearby.erase(q)) component.push_back(q);
                    }
                    bool separated=false;
                    for (Point p:component) if (lift(p,true)) { separated=true; break; }
                    if (!separated) reps.push_back(component.front());
                    if (edit.lobes.size()==2) return;
                }
                if (edit.enclosure) {
                    if (!edit.lobes.empty()) for (auto p:reps) if (lift(p,true,true)) break;
                    return;
                }
            }
            if (work.constrainedArm==id_) for (auto e : original) for (auto p : {e.high,e.Low()}) {
                if (!ground.Contains(p)) continue;
                const auto i=ground.Index(p);
                if (((work.fixed.keyFrames[i] && !work.fixed.boundaryFrames[i])
                    || work.fixed.OpenGround(i)) && lift(p,true,true)) return;
            }
            return;
        }
        // The other ports of a fixed junction must stay on the same side
        // of this arm during an exchange.
        for (auto p:{Across(w.entry).cell,w.exit.cell}) {
            if (ground.Contains(p) && work.fixed.keyFrames[ground.Index(p)] && lift(p,false)) break;
        }
    };
    PassageWitness latest;
    const PassageWitness* failureWitness=nullptr;
    // Learning must describe this candidate even if its witness was
    // coalesced with an earlier one or the sample is already full.
    const auto remember=[&](PassageWitness witness) {
        latest=std::move(witness);
        failureWitness=&latest;
        IncludePassageWitness(windowWitnesses,latest);
    };
    const auto stampWitness=[&](PassageWitness& witness,const NativeBoundaryChain& chain,
        const WalkPassageEvidence& evidence) {
        witness.windowSerial=work.windowSerial;
        std::uint64_t hash=1469598103934665603ull;
        for (const auto& piece : chain.Pieces()) {
            for (const long long value : {static_cast<long long>(piece.origin.x),static_cast<long long>(piece.origin.y),
                static_cast<long long>(piece.shape),static_cast<long long>(piece.contour),
                static_cast<long long>(piece.datum),static_cast<long long>(piece.tile),
                static_cast<long long>(piece.entry)}) {
                hash^=static_cast<std::uint64_t>(value);
                hash*=1099511628211ull;
            }
        }
        witness.candidateHash=hash;
        if (work.walking) {
            if (const auto id=work.walking->PassageId(evidence.first,evidence.last))
                witness.passageId=static_cast<long long>(*id);
            if (const auto id=work.walking->OriginId(evidence.first))
                witness.firstOriginId=static_cast<long long>(*id);
            if (const auto id=work.walking->OriginId(evidence.last))
                witness.lastOriginId=static_cast<long long>(*id);
        }
    };
    if (request.mode==PavingWindowRequest::Mode::Main) {
    const BoundaryWindowCommit commit=[&](const NativeBoundaryChain& chain) {
        outlineCut.clear();
        outcome.projected=ProjectArc(work,guide,guide,chain,request.retained,&attachment);
        if (!outcome.projected) {
            // Summarize the detour frames farthest from the guide so the
            // outline learner penalizes the aberrant bend, not its joins.
            std::vector<std::pair<int,Point>> ranked;
            for (const auto& piece : chain.Pieces())
                for (const auto& frame : rules.Shape(piece.shape).frames)
                    if (LocalWalkGraph::FrameLevel(frame,contour.low)==MapDomain::Outside) {
                        const auto at=piece.origin+frame.offset;
                        int near=guide.empty() ? 0 : std::numeric_limits<int>::max();
                        for (const auto& g:guide) near=std::min(near,std::abs(at.x-g.high.x)+std::abs(at.y-g.high.y));
                        ranked.emplace_back(near,at);
                    }
            std::sort(ranked.begin(),ranked.end(),[](const auto& a,const auto& b){return a.first>b.first;});
            for (const auto& [distanceToGuide,at] : ranked) {
                (void)distanceToGuide;
                if (std::ranges::find(outlineCut,at)!=outlineCut.end()) continue;
                outlineCut.push_back(at);
                if (outlineCut.size()==8) break;
            }
            return false;
        }
        if (!PreservesPaths(work,chain.Pieces(),pathCuts)) {
            attachment="separated pending path ports";
            return false;
        }
        WalkPassageEvidence evidence;
        if (const auto missing=CheckPassages(work,*outcome.projected,chain.Pieces(),outcome.previousWalk,cut,&evidence)) {
            for (const auto at : cut)
                if (std::ranges::find(passageCutPoints,at)==passageCutPoints.end())
                    passageCutPoints.push_back(at);
            attachment=std::string(missing->reason)+" "+Coordinate(missing->first)+" to "+Coordinate(missing->last);
            evidence.reason=attachment;
            RecordPassageWitness(work,id_,witnessPhase,windowLabel,chain.Pieces(),evidence,outcome.projected->sweep);
            PassageWitness witness;
            witness.contour=id_; witness.phase=witnessPhase; witness.window=windowLabel;
            witness.first=evidence.first; witness.last=evidence.last; witness.reason=evidence.reason;
            witness.cut=cut;
            witness.obstructions=ResolvePassageObstructions(work.domain,rules,chain.Pieces(),
                work.pieces,work.fixed.keyFrames,evidence,work.owners);
            stampWitness(witness,chain,evidence);
            remember(std::move(witness));
            return false;
        }
        return true;
    };
    EditableArc edit{{},nullptr,commit,{},request.window.straightEntry,request.window.straightExit,{},request.window.open};
    edit.passageCut=&cut;
    edit.outlineCut=&outlineCut;
    edit.failureWitness=&failureWitness;
    if (!request.closing && closure) edit.returnTo=&*closure;
    keepFixtureSide(edit,guide);
    outcome.selection=SelectTiles(work,request.window.entry,request.window.exit,BoundaryStations(guide),
        request.window.incoming,request.window.closing,request.window.history,
        request.closing ? std::span<const Point>(request.opening) : std::span<const Point>{},
        request.window.wholeRing,edit,wave_,solveSeed);
    } else {
        const auto original=request.originalGuide.empty()
            ? std::span<const RimEdge>(guide) : std::span<const RimEdge>(request.originalGuide);
        const BoundaryWindowCommit commit=[&](const NativeBoundaryChain& chain) {
            const auto reject=[&](std::string_view reason) { outcome.rejected=std::string(reason); return false; };
            auto projection=ProjectArc(work,original,guide,chain,request.retained);
            if (!projection) return reject("no continuous projected arc");
            std::vector<BoundaryPlacement> pieces(chain.Pieces().begin(),chain.Pieces().end());
            SelectBoundaryArt(work,pieces,0,solveSeed);
            if (!PreservesPaths(work,pieces,pathCuts)) return reject("separated pending path ports");
            WalkConnectivity::Changes previous;
            WalkPassageEvidence evidence;
            if (const auto blocked=CheckPassages(work,*projection,pieces,previous,cut,&evidence)) {
                outcome.rejected=std::string(blocked->reason);
                evidence.reason=std::string(blocked->reason)+" "+Coordinate(blocked->first)+" to "+Coordinate(blocked->last);
                RecordPassageWitness(work,id_,witnessPhase,windowLabel,pieces,evidence,projection->sweep);
                PassageWitness witness;
                witness.contour=id_; witness.phase=witnessPhase; witness.window=windowLabel;
                witness.first=evidence.first; witness.last=evidence.last; witness.reason=evidence.reason;
                witness.cut=cut;
                witness.obstructions=ResolvePassageObstructions(work.domain,rules,pieces,
                    work.pieces,work.fixed.keyFrames,evidence,work.owners);
                stampWitness(witness,chain,evidence);
                remember(std::move(witness));
                return false;
            }
            if (request.exchange) request.exchange->undo.merge(previous);
            outcome.reconnected=ReconnectedArc{std::move(*projection),std::move(pieces)};
            return true;
        };
        EditableArc edit{{},nullptr,commit,{},request.window.straightEntry,request.window.straightExit,{},request.window.open};
        edit.passageCut=&cut;
        edit.failureWitness=&failureWitness;
        if (request.finalOpening) edit.finalOpening=*request.finalOpening;
        keepFixtureSide(edit,original);
        outcome.selection=SelectTiles(work,request.window.entry,request.window.exit,BoundaryStations(guide),
            request.window.incoming,request.window.closing,request.window.history,{},false,edit,wave_,solveSeed);
    }
    static const bool windowLog=!PavingEnv("NG_WINDOW_LOG").empty();
    if (windowLog)
        fprintf(stderr,"WINDOW serial=%zu contour=%zu entry=%d,%d exit=%d,%d mode=%s label=%s outcome=%s failure=%s\n",
            serial,id_,request.window.entry.cell.x,request.window.entry.cell.y,
            request.window.exit.cell.x,request.window.exit.cell.y,
            request.mode==PavingWindowRequest::Mode::Reconnect ? "reconnect" : "main",
            EscapePavingField(request.windowLabel).c_str(),
            outcome.selection.failure.empty() ? "ok" : "failed",
            EscapePavingField(outcome.selection.failure).c_str());
    if (freezing) {
        const auto dir=!control.dir.empty() ? std::filesystem::path(control.dir) : work.frozenDir;
        if (!dir.empty()) {
            std::error_code ec;
            std::filesystem::create_directories(dir,ec);
            const auto context=EncodePavingRequest(request,serial,id_,datum_,static_cast<int>(family_),seed,stateDigest);
            const auto expected=EncodePavingOutcome(outcome);
            {
                std::ofstream out(dir/"window-context.bin",std::ios::binary|std::ios::trunc);
                out.write(context.data(),static_cast<std::streamsize>(context.size()));
            }
            {
                std::ofstream out(dir/"expected-selection.bin",std::ios::binary|std::ios::trunc);
                out.write(expected.data(),static_cast<std::streamsize>(expected.size()));
            }
            std::ofstream manifest(dir/"manifest.txt",std::ios::trunc);
            manifest << "version\t" << PavingBytes::Version << '\n'
                     << "contour\t" << id_ << '\n'
                     << "datum\t" << datum_ << '\n'
                     << "family\t" << static_cast<int>(family_) << '\n'
                     << "seed\t" << seed << '\n'
                     << "serial\t" << serial << '\n'
                     << "entry\t" << request.window.entry.cell.x << '\t' << request.window.entry.cell.y << '\n'
                     << "exit\t" << request.window.exit.cell.x << '\t' << request.window.exit.cell.y << '\n'
                     << "state-digest\t" << stateDigest << '\n'
                     << "context-bytes\t" << context.size() << '\n'
                     << "expected-bytes\t" << expected.size() << '\n'
                     << "outcome\t" << (outcome.selection.failure.empty() ? "ok" : "failed") << '\n'
                     << "failure\t" << EscapePavingField(outcome.selection.failure) << '\n'
                     << "attachment\t" << EscapePavingField(outcome.attachment) << '\n';
            fprintf(stderr,"FROZEN contour=%zu serial=%zu entry=%d,%d exit=%d,%d outcome=%s dir=%s\n",
                id_,serial,request.window.entry.cell.x,request.window.entry.cell.y,
                request.window.exit.cell.x,request.window.exit.cell.y,
                outcome.selection.failure.empty() ? "ok" : "failed",dir.string().c_str());
        }
    }
    if (replaying) {
        const auto actual=EncodePavingOutcome(outcome);
        const bool stateSame=stateDigest==replay.digest;
        const bool outcomeSame=actual==replay.expected;
        std::size_t difference=0;
        while (difference<actual.size() && difference<replay.expected.size()
            && actual[difference]==replay.expected[difference]) ++difference;
        std::ofstream result(replay.dir/"replay-result.txt",std::ios::trunc);
        result << "result\t" << (stateSame && outcomeSame ? "match" : "mismatch") << '\n'
               << "state\t" << (stateSame ? "match" : "mismatch") << '\t' << stateDigest << '\t' << replay.digest << '\n'
               << "outcome\t" << (outcomeSame ? "match" : "mismatch") << '\t'
               << actual.size() << '\t' << replay.expected.size() << '\t' << difference << '\n'
               << "live\t" << id_ << '\t' << serial << '\t' << datum_ << '\t' << static_cast<int>(family_) << '\n'
               << "frozen\t" << replay.contour << '\t' << replay.serial << '\t' << replay.datum << '\t' << replay.family << '\n'
               << "failure\t" << EscapePavingField(outcome.selection.failure) << '\n'
               << "attachment\t" << EscapePavingField(outcome.attachment) << '\n';
        result.close();
        fprintf(stderr,"REPLAY result=%s state=%s outcome=%s contour=%zu serial=%zu dir=%s\n",
            stateSame && outcomeSame ? "match" : "mismatch",stateSame ? "match" : "mismatch",
            outcomeSame ? "match" : "mismatch",id_,serial,replay.dir.string().c_str());
        std::fflush(nullptr);
        std::exit(stateSame && outcomeSame ? 0 : 3);
    }
    return outcome;
}

void TerrainCurve::Pave(CurvePavingWork& work,std::uint32_t seed) const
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
        if (ports_.empty() && contour.closed && !FreeClosingApproaches(ground,owners,port)) return false;        // A provisional split must not freeze one of the two sides
        // against an occupied frame. Leave that bend to the whole arc.
        // A temporary joint binds both native lips. If either one
        // faces the outside of the diamond, a compulsory straight
        // step can create another boundary contact on the next arm.
        // Leave this bend in the same window as its real neighbours.
        for (const auto p : {port.cell,Across(port).cell}) for (auto d : Direction) {
            const auto near=p+d;
            if (!ground.Contains(near)) return false;
            const auto i=ground.Index(near);
            // Do not pin a provisional seam beside an occupied plane.
            // It remains available to a real chain with a lower profile.
            if (owners[i]!=NoBoundaryPiece || work.fixed.Occupied(i,datum_+profile_->heightStep) ||
                work.fixtures.RequiresFrame(near)) return false;
        }
        if (std::ranges::any_of(work.fixedPortSeats,[&](const FixedPortSeats& seat) {
            if (!seat.sharedReach || work.Joined({work.family,seat.contour},seat.port)) return false;
            const auto delta=seat.port.cell-port.cell;
            // Any provisional joint inside a shared approach can fix the
            // turn before a neighboring contour clears its native seat.
            return std::abs(delta.x)+std::abs(delta.y)<=seat.sharedReach+2;
        })) return false;
        // A provisional joint must not settle the side of a squeeze
        // on behalf of the other arm. Keep both flanks mobile when
        // the guide already shares this station with an unlaid curve.
        if (work.constrainedArm==id_ && !work.upcoming.empty()) {
            const auto n=Direction[CliffOutward(port)];
            for (auto p:{port.cell,Across(port).cell})
                for (auto q:{p,p+n}) if (ground.Contains(q) && work.upcoming[ground.Index(q)]) return false;
        }
        const auto leaving=NativeSeatFootprints(work,port,false),entering=NativeSeatFootprints(work,Across(port),true);
        // A provisional socket is on the high row, but a real mate
        // can occupy the other lip as well. Avoid pinning the seam in
        // the last row before a fixed body. Both turns remain available
        // when the ordinary arc is solved without this provisional split.
        if (work.walking) {
            const auto atWall=[&](Point high,const std::vector<NativeSeat>& mates) {
                const auto normal=Direction[CliffOutward(port)];
                const auto foot=high+normal,wall=foot+normal;
                if (!ground.Contains(wall) || !work.fixed.keyFrames[ground.Index(wall)]) return false;
                return std::ranges::any_of(mates,[&](const NativeSeat& mate) {
                    const auto& frames=rules.Shape(mate.shape).frames;
                    const auto f=std::ranges::find(frames,foot-mate.origin,&CliffFrame::offset);
                    return f!=frames.end() && LocalWalkGraph::FrameLevel(*f,datum_)==MapDomain::Outside;
                });
            };
            if (atWall(port.cell,leaving) || atWall(Across(port).cell,entering)) return false;
        }
        // A provisional seam must not dictate which side of an empty
        // landing its two adjoining pieces take. Let the full arc decide.
        // A mate can occupy an adjoining passage through its clearance
        // even when all its own cells fit. Use the same physical contact
        // relation as the full window. Only the provisional split is lost.
        const auto onLanding=[&](const NativeSeat& seat) {
            for (auto p : seat.cells) if (work.fixed.clearLandings[ground.Index(p)]) return true;
            if (work.fixed.excludesApron.empty()) return false;
            const auto contact=AttachNativeFrame(ground,rules,work.fixed,*profile_,
                rules.Shape(seat.shape),seat.origin,datum_,[&](Point p){return work.FrameAt(p);});
            return contact.competes || contact.conflict.has_value();
        };
        return std::ranges::any_of(leaving,[&](const auto& before) {
            return std::ranges::any_of(entering,[&](const auto& after) {
                const auto free=[&](const auto& cells,const auto& other) {
                    return std::ranges::none_of(cells,[&](Point p) {return std::ranges::find(other,p)!=other.end();});
                };
                if (!free(before.cells,after.cells) || onLanding(before) || onLanding(after)) return false;
                const auto leaves=[&](const auto& seat,bool forward) {
                    return std::ranges::any_of(NativeSeatFootprints(work,seat.next,forward),[&](const auto& next) {
                        return free(before.cells,next.cells) && free(after.cells,next.cells)
                            && !onLanding(next);
                    });
                };
                return leaves(after,true) && leaves(before,false);
            });
        });
    };
    auto gates=FindGates(ground,contour,ports_,seatsMeet,work.fixed);
    // Confirmed reciprocal sockets already close a fully occupied ring.
    if (contour.closed && !gates.empty() && std::ranges::all_of(gates,&Gate::fixedSpanAfter)) return;
    if (gates.empty()) {
        // A free ring has no prescribed start. A tight curve can have
        // no straight at all; use a real two-sided contact on any bend.
        int seam=0;
        const auto& rim=contour.Edges();
        for (int i=0; i<static_cast<int>(rim.size()); ++i)
            if (seatsMeet(ExitAt(rim[i]))) { seam=i; break; }
        gates.push_back({seam,ExitAt(rim[seam])});
    }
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
    std::optional<ReturnApproach> closure;
    if (contour.closed && ports_.empty() && arcs>1) {
        auto incoming=ApproachAt(work,gates.front().exit,false,false,gates.back().exit);
        if (!incoming.footprints.empty()) closure.emplace(ground,std::move(incoming));
    }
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
        std::size_t gaps=0,afterGap=0;
        ProjectedArc projected;
        std::optional<CliffPort> entry;
    };
    std::map<std::size_t,ActiveRun> activeRuns;
    // A future guide supplies its intended contacts until selected.
    // Only an actual native rim or a fixed cut owns its vertices.
    RetainedArc fixedRim;
    std::vector<bool> anchored(contour.Edges().size());
    for (const auto* link : ports_) if (link->Through())
        for (int i=link->cut.first; i<=link->cut.last; ++i) {
            const auto index=i%contour.Edges().size();
            anchored[index]=true;
            fixedRim.Hold(contour.Edges()[index]);
        }
    if (contour.closed) fixedRim.closingArea=TwiceDirectedArea(contour.Edges());
    if (!contour.closed) {
        if (!gates.front().free) fixedRim.vertices.insert(contour.Edges().front().Start());
        if (!gates.back().free) fixedRim.vertices.insert(contour.Edges().back().End());
    }
    const auto currentRim=[&](int start,std::size_t skip=0) {
        const int count=static_cast<int>(contour.Edges().size());
        std::vector<const std::vector<RimEdge>*> projectedAt(count);
        std::vector<bool> covered(count);
        std::size_t gaps=0,offset=0,join=0;
        int runStart=-1;
        for (std::size_t k=0; k<selected.size(); ++k) {
            const auto& arc=selected[k];
            const int first=gates[arc.start].station;
            const auto active=activeRuns.find(k);
            if (active!=activeRuns.end()) {
                const auto& run=active->second;
                if (run.gaps) {
                    gaps+=run.gaps;
                    runStart=(first+1)%count;
                    offset=run.afterGap;
                }
                k=run.past-1;
            }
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
                if (j==runStart) join=current.edges.size()+offset;
                for (const auto& e : *edges) {
                    current.edges.push_back(e);
                    current.Hold(e);
                }
            } else if (!covered[j] && std::size_t(i-start)>=skip) {
                if (!anchored[j]) current.closingArea.reset();
                current.edges.push_back(contour.Edges()[j]);
            }
        }
        // A withdrawn part on this very ring is a real opening. When
        // joining the requester, the rest is not a cycle yet. The last
        // return sees the full physical rim, starting at its exit joint,
        // irrespective of the provisional seam in the source numbering.
        if (current.closingArea && gaps) {
            if (skip || gaps>1) current.closingArea.reset();
            else std::rotate(current.edges.begin(),current.edges.begin()+join,current.edges.end());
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
            first.straightMate,last.straightMate,0,0,closing && !start,{first.free,last.free}};
    };
    const auto attempt = [&](std::size_t start,std::size_t next,const PendingWithdrawal* seam=nullptr)
        -> std::optional<ContourSolveFailure> {
        const auto first=gates[start], last=gates[next%gates.size()];
        const bool closing=contour.closed && next==arcs;
        const int count=static_cast<int>(contour.Edges().size());
        const int end=last.station+((contour.closed && last.station<=first.station) ? count : 0);
        PavingWindowRequest request;
        request.window=describe(start,next,arcGuide(start,next));
        auto& guide=request.window.guide;
        request.retained=currentRim((first.station+1)%count,guide.size());
        // TraceArc allows the requested endpoints to touch the retained
        // rim. Only a real socket or the closing seam has that privilege.
        // A provisional joint overtaken by an earlier native arc would
        // split off a second face. Leave it inside the adjoining window.
        if (next<arcs && !last.fixedSpanAfter && request.retained.vertices.contains(guide.back().End())) {
            ContourSolveFailure failure(id_,"provisional joint on the retained rim at "+Coordinate(guide.back().End()),
                first.exit.cell,last.exit.cell);
            failure.contactEnd=next;
            return failure;
        }
        request.closing=closing;
        if (closing) request.opening=opening;
        if (!closing && closure) request.closureSeat=closure->seat;
        request.firstExitCell=first.exit.cell;
        request.lastExitCell=last.exit.cell;
        if (seam) {
            // This is a single closing window across the old indexing seam.
            // Both sockets and the history now belong to the retained chain.
            const auto& cut=seam->window;
            guide.insert(guide.end(),cut.guide.begin(),cut.guide.end());
            request.window.exit=cut.exit;
            request.lastExitCell=Across(cut.exit).cell;
            request.retained.closingArea=fixedRim.closingArea;
            request.opening.clear();
            request.window.incoming={};
            request.window.history={};
            CourseStart retainedHead;
            for (const auto& piece : std::span(result).subspan(cut.past)) {
                const auto& shape=rules.Shape(piece.shape);
                const NativeRun run(shape,piece.entry);
                retainedHead.Append(run.start);
                run.Append(request.window.incoming);
                const auto delta=InterfacePoint(Across(At(shape.ports[piece.entry^1],piece.origin)))-
                    InterfacePoint(At(shape.ports[piece.entry],piece.origin));
                request.window.history.Append(delta);
                if (request.opening.size()<12) request.opening.push_back(delta);
            }
            request.window.closing=retainedHead.run;
        }
        if (end-first.station>2)
            request.interior=contour.Edges()[(first.station+(end-first.station)/2)%count].high;
        request.witnessPhase="main";
        request.windowLabel=Coordinate(request.window.entry.cell)+"->"+Coordinate(request.window.exit.cell);
        auto outcome=SolvePavingWindow(work,request,seed);
        auto& selection=outcome.selection;
        if (!selection.failure.empty()) {
            if (!PavingEnv("NG_WINDOW_LOG").empty())
                fprintf(stderr,"ATTEMPT-FAIL serial=%zu contour=%zu entry=%d,%d exit=%d,%d guide=%zu what=%s\n",
                    work.windowSerial,id_,request.window.entry.cell.x,request.window.entry.cell.y,
                    request.window.exit.cell.x,request.window.exit.cell.y,guide.size(),
                    EscapePavingField(outcome.attachment.empty() ? selection.failure : outcome.attachment).c_str());
            const bool connected=!outcome.attachment.empty();
            ContourSolveFailure failure(id_,"contour "+std::to_string(id_)+" datum "+std::to_string(contour.low)
                +(connected ? " has a connected chain from " : " has no native connection from ")
                +Coordinate(request.firstExitCell)+" to "+Coordinate(request.lastExitCell)
                +" ("+(connected ? outcome.attachment : selection.failure)+", "+std::to_string(guide.size())+" guide edges)",
                request.firstExitCell,request.lastExitCell);
            failure.interior=request.interior;
            failure.contacts=std::move(selection.blockers);
            failure.passageCut=std::move(outcome.passageCutPoints);
            failure.cutAtEntry=selection.cutAtEntry;
            for (auto& witness : outcome.windowWitnesses) witness.atEntry=failure.cutAtEntry;
            failure.passageWitnesses=std::move(outcome.windowWitnesses);
            failure.primary=failure.contacts.size();
            failure.contactEnd=next;
            return failure;
        }
        selected.push_back({start,next,result.size(),tail,head,history,opening.size(),
            std::move(request.window.guide),std::move(*outcome.projected),std::move(outcome.previousWalk),
            selection.entry,selection.path.empty() ? selection.entry : selection.path.back().next,request.window.closing});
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
        if (obstruction.contacts.empty() && obstruction.passageCut.empty()
            && obstruction.passageWitnesses.empty()) return {};
        static const bool txnDiag=!PavingEnv("NG_TXN_DIAG").empty();
        const auto txnOn=[&] { return txnDiag && !work.stagesDir.empty(); };
        const std::size_t txnId=++work.transactionSerial;
        const std::size_t txnWindow=work.windowSerial;
        std::set<std::string> txnDone;
        std::vector<Point> txnBlocking;
        const auto txnAppend=[&](const char* file,const char* header,const std::string& row) {
            if (!txnOn()) return;
            const auto path=work.stagesDir/file;
            const bool fresh=!std::filesystem::exists(path);
            std::ofstream out(path,std::ios::app);
            if (fresh) out<<header<<'\n';
            out<<row<<'\n';
        };
        const auto txnRecord=[&](const char* phase,const std::string& candidate,
            const std::vector<std::size_t>& removed,const std::vector<std::size_t>& restored,const std::string& note) {
            if (!txnOn()) return;
            txnDone.insert(phase);
            const auto digest=PavingStateDigest(work);
            std::string firstFailure, reason;
            bool allReachable=true;
            if (work.walking) {
                const auto rows=work.walking->Inspect();
                for (const auto& row : rows) {
                    txnAppend("paving-transaction-passages.tsv",
                        "transaction_id\tphase\tkind\tpassage_id\tfirst_x\tfirst_y\tlast_x\tlast_y\treachable\treason",
                        std::to_string(txnId)+'\t'+phase+'\t'+std::string(row.kind)+'\t'+std::to_string(row.id)+'\t'
                        +std::to_string(row.first.x)+'\t'+std::to_string(row.first.y)+'\t'
                        +std::to_string(row.last.x)+'\t'+std::to_string(row.last.y)+'\t'
                        +(row.reachable ? "1" : "0")+'\t'+std::string(row.reason));
                    if (!row.reachable && allReachable) {
                        allReachable=false;
                        firstFailure=std::string(row.kind)+":"+std::to_string(row.id);
                        reason=std::string(row.reason);
                    }
                }
            }
            if (std::string_view(phase)=="W1") {
                // The failed candidate was already rolled back before the
                // transaction started; its rejection witnesses are the only
                // record of the temporarily applied state.
                for (std::size_t index=0; index<obstruction.passageWitnesses.size(); ++index) {
                    const auto& witness=obstruction.passageWitnesses[index];
                    txnAppend("paving-transaction-passages.tsv",
                        "transaction_id\tphase\tkind\tpassage_id\tfirst_x\tfirst_y\tlast_x\tlast_y\treachable\treason",
                        std::to_string(txnId)+'\t'+phase+"\twitness\t"+std::to_string(index)+'\t'
                        +std::to_string(witness.first.x)+'\t'+std::to_string(witness.first.y)+'\t'
                        +std::to_string(witness.last.x)+'\t'+std::to_string(witness.last.y)+"\t0\t"+witness.reason);
                    if (allReachable) {
                        allReachable=false;
                        firstFailure="witness:"+std::to_string(index);
                        reason=witness.reason;
                    }
                }
            }
            std::string owners;
            for (const auto p : txnBlocking) {
                if (!work.domain.Contains(p)) continue;
                const auto owner=work.owners[work.domain.Index(p)];
                if (!owners.empty()) owners+=' ';
                if (owner==NoBoundaryPiece) owners+='-';
                else owners+=std::to_string(owner)+':'+std::to_string(work.pieces[owner].contour);
            }
            const auto joinIds=[](const std::vector<std::size_t>& ids) {
                std::string text;
                for (const auto id : ids) { if (!text.empty()) text+=','; text+=std::to_string(id); }
                return text;
            };
            const auto& first=gates[start].exit.cell;
            const auto& last=gates[next%gates.size()].exit.cell;
            txnAppend("paving-transaction.tsv",
                "transaction_id\tparent_transaction_id\twindow_id\tphase\tcontour\tentry_x\tentry_y\texit_x\texit_y\tcandidate_hash\tremoved_piece_ids\trestored_piece_ids\tstate_hash\treachable\tfirst_failure\treason\tblocking_cells\tblocking_owners\tnote",
                std::to_string(txnId)+"\t0\t"+std::to_string(txnWindow)+'\t'+phase+'\t'+std::to_string(id_)+'\t'
                +std::to_string(first.x)+'\t'+std::to_string(first.y)+'\t'
                +std::to_string(last.x)+'\t'+std::to_string(last.y)+'\t'
                +candidate+'\t'+joinIds(removed)+'\t'+joinIds(restored)+'\t'+digest+'\t'
                +(allReachable ? "1" : "0")+'\t'+firstFailure+'\t'+reason+'\t'+std::to_string(txnBlocking.size())+'\t'+owners+'\t'+note);
        };
        const auto txnCell=[&](const char* phase,Point at,std::size_t piece,const std::string& note) {
            if (!txnOn()) return;
            const bool inside=work.domain.Contains(at);
            const auto owner=inside ? work.owners[work.domain.Index(at)] : NoBoundaryPiece;
            const bool referenced=piece!=NoBoundaryPiece && piece<work.pieces.size();
            txnAppend("paving-transaction-cells.tsv",
                "transaction_id\tphase\tx\ty\tcell_owner_piece\tcell_owner_contour\treferenced_piece\treferenced_contour\tinside\tnote",
                std::to_string(txnId)+'\t'+phase+'\t'+std::to_string(at.x)+'\t'+std::to_string(at.y)+'\t'
                +std::to_string(owner==NoBoundaryPiece ? std::size_t(-1) : owner)+'\t'
                +std::to_string(owner==NoBoundaryPiece ? std::size_t(-1) : work.pieces[owner].contour)+'\t'
                +std::to_string(piece)+'\t'
                +(referenced ? std::to_string(work.pieces[piece].contour) : std::string("-"))+'\t'
                +(inside ? "1" : "0")+'\t'+note);
        };
        const auto txnNotReached=[&](std::initializer_list<const char*> phases) {
            for (const char* phase : phases)
                if (!txnDone.contains(phase)) txnRecord(phase,"",{},{},"not-reached");
        };
        txnRecord("W0","",{},{ },"committed state");
        const auto addBlocking=[&](Point at) {
            if (std::ranges::find(txnBlocking,at)==txnBlocking.end()) txnBlocking.push_back(at);
        };
        for (const auto& contact : obstruction.contacts) addBlocking(contact.cell);
        for (const auto p : obstruction.passageCut) addBlocking(p);
        for (const auto& witness : obstruction.passageWitnesses) {
            for (const auto p : witness.cut) addBlocking(p);
            for (const auto& item : witness.obstructions) {
                addBlocking(item.cell);
                for (const auto& owner : item.pavedOwners) addBlocking(owner.frameCell);
            }
        }
        std::string w1Candidate="window-"+std::to_string(txnWindow);
        if (!obstruction.passageWitnesses.empty()) {
            const auto& list=obstruction.passageWitnesses;
            const auto owner=std::ranges::find_if(list,HasPavedObstruction);
            const auto& w=owner!=list.end() ? *owner : list.front();
            w1Candidate=std::to_string(w.candidateHash)+"@w"+std::to_string(w.windowSerial)
                +"p"+std::to_string(w.passageId)+"o"+std::to_string(w.firstOriginId)+"-"+std::to_string(w.lastOriginId);
        }
        txnRecord("W1",w1Candidate,{},{ },"failed candidate applied");
        std::set<std::pair<Point,std::string>> txnCellsSeen;
        const auto txnCellOnce=[&](const char* phase,Point at,std::size_t piece,const std::string& note) {
            if (!txnCellsSeen.emplace(at,note).second) return;
            txnCell(phase,at,piece,note);
        };
        for (const auto& contact : obstruction.contacts) txnCellOnce("W1",contact.cell,contact.piece,"contact");
        for (const auto& witness : obstruction.passageWitnesses) {
            for (const auto p : witness.cut) txnCellOnce("W1",p,NoBoundaryPiece,"witness-cut");
            for (const auto& item : witness.obstructions) {
                txnCellOnce("W1",item.cell,NoBoundaryPiece,"witness-obstruction");
                for (const auto& owner : item.pavedOwners) txnCellOnce("W1",owner.frameCell,NoBoundaryPiece,"paved-owner");
            }
        }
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
        // Use causal owners of the severed walk connections, resolved by
        // stable (contour, origin) identity against the live piece table.
        // Candidate-only contacts are handled by SelectTiles via cut and must
        // not trigger withdrawal of unrelated nearby pieces.
        std::vector<PassageExchangeRun> exchangeRuns;
        exchangeRuns.reserve(runs.size());
        for (const auto& run : runs)
            exchangeRuns.push_back({run.runStart,run.run->native.Size()});
        NativeCollisions passageContacts;
        for (const auto& item : SelectPassageExchangeContacts(ground,rules,work.pieces,
            work.fixed.keyFrames,exchangeRuns,obstruction.passageWitnesses,obstruction.passageCut)) {
            const NativeContact contact{item.piece,item.cell,item.contour};
            IncludeContacts(passageContacts,std::span<const NativeContact>(&contact,1));
        }
        // A candidate can close the last walk cell while a different
        // prefix hits the wall immediately across that cell. A cut alone
        // is not evidence against the wall. Require an actual collision
        // from this window and the same live owner at that contact.
        if (passageContacts.empty() && !obstruction.passageWitnesses.empty()) {
            for (const auto& hit:obstruction.contacts)
                if (ground.Contains(hit.cell) && owners[ground.Index(hit.cell)]==hit.piece &&
                    std::ranges::any_of(obstruction.passageWitnesses,[&](const auto& witness) {
                        return witness.BordersCut(hit.cell);
                    })) passageContacts.push_back(hit);
        }
        // An unseatable provisional joint can hide the obstacle. Release
        // against the first interval that actually encountered it.
        const auto failedEnd=next;
        next=std::max(next,obstruction.contactEnd);
        auto source=arcGuide(start,next);
        // A later provisional gate can reveal a second contact with
        // the same run. Solve up to that contact in this exchange,
        // even when the adjoining piece lies just off the guide.
        const auto seen=std::max(next,obstruction.observedEnd);
        const NativeCollisions* contacts=&obstruction.contacts;
        std::size_t contactPrimary=obstruction.primary;
        auto neighbor=passageContacts.empty() ? std::optional<ObstructingSegment>{}
            : LocateObstruction(work,runs,passageContacts,{ground,arcGuide(start,seen)},{},passageContacts.size());
        if (neighbor) {
            contacts=&passageContacts;
            contactPrimary=passageContacts.size();
        } else if (obstruction.passageWitnesses.empty()) {
            // Pure geometric / static contact failure without passage evidence:
            // keep the historical static obstruction lookup unchanged.
            neighbor=LocateObstruction(work,runs,obstruction.contacts,{ground,arcGuide(start,seen)},{},obstruction.primary);
        }
        const auto& initial=*contacts;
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
            const auto both=LocateObstruction(work,runs,initial,{ground,extra},{},contactPrimary);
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
            txnNotReached({"W2","W3","W4"});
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
            active.gaps=0;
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
                } else {
                    ++active.gaps;
                    active.afterGap=rim.size();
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
        // Released cells are now empty. Rebind the retained sockets after
        // each change of ownership, without preselecting a return path.
        const auto refresh=[&]() {
            for (auto* prior : work.pending) {
                const auto owner=prior->window.contour;
                auto& other=work.contours[owner];
                if (prior->hit.Active()) prior->retained=currentRim(0);
                else if (!prior->Bind(other.Edges(),prior->window.guide,other.closed)) return false;
                TerrainCurve(owner,other,ProfileFor(other),work.styles[owner],rules.WaterTile()).RefreshSeats(work,*prior);
            }
            return true;
        };
        const auto open=[&](PendingWithdrawal& part,const TerrainCurve& requester,const PavedArcWindow& desired,
            const WithdrawalCorridor& area,NativeCollisions& frontier) {
            const auto owner=part.hit.run->contour;
            auto& other=work.contours[owner];
            if (!part.hit.Active()) chain.previous.try_emplace(owner,other.Edges());
            const bool extending=part.releasedFirst!=part.releasedPast;
            if (!release(part)) return false;
            chain.Record(part,extending ? "opening adjacent joints, linked contacts" : "withdrawing");
            if (!extending) work.pending.push_back(&part);
            for (;;) {
                if (!refresh()) return false;
                // Inspect only the static reach of the same socket graph.
                // No actual chain is issued until the blocking intervals
                // are exposed and the requester can lay its pieces.
                const BoundaryWindowCommit noCommit;
                EditableArc openArc{{},nullptr,noCommit,{},desired.straightEntry,desired.straightExit,
                    {},desired.open};
                auto access=requester.SelectTiles(work,desired.entry,desired.exit,BoundaryStations(desired.guide),
                    desired.incoming,desired.closing,desired.history,{},desired.wholeRing,openArc,requester.wave_,seed);
                // Flooding a sealed component can find the entire rim of
                // a distant island. Only a collision inside this arc's
                // edit corridor can widen the current withdrawal. Actual
                // hits on the selected chain remain separate evidence.
                std::erase_if(access.blockers,[&](const auto& contact) {
                    return !area.editable.contains(contact.cell);
                });
                auto next=part.hit;
                const bool left=chain.Reaches(part,true,access.blockers);
                const bool right=chain.Reaches(part,false,access.blockers);
                if ((!left && !right) || !chain.Expand(next,part,right && !left)) {
                    if (!access.failure.empty()) frontier=std::move(access.blockers);
                    return true;
                }
                part.hit=next;
                if (!release(part)) return false;
                chain.Record(part,"opening adjacent joints, occupied socket");
            }
        };

        // A reverse traversal sees only as far as the first blocked
        // return. Expose each distinct owner on that frontier before
        // selecting any pieces for the requesting arc.
        const auto request=[&](ObstructingSegment hit,const TerrainCurve& requester,
            const PavedArcWindow& desired,PendingWithdrawal* parent) {
            auto ancestors=chain.locked;
            if (!parent && hit.Active()) ancestors.erase(requester.id_);
            const auto firstRequest=chain.requests.size();
            const WithdrawalCorridor area(ground,desired.guide);
            for (;;) {
                auto* part=chain.Include(hit,firstRequest,area);
                if (!part) part=chain.Begin(hit,requester.id_,parent);
                if (!part) {
                    cancel(*parent,"withdrawal depth limit reached");
                    return false;
                }
                NativeCollisions frontier;
                if (!open(*part,requester,desired,area,frontier)) {
                    cancel(*part,"no usable ports on withdrawn run");
                    return false;
                }
                // Static reach can skip another independently contacted
                // interval. Keep the first failure's local, actual hits
                // until the contacted intervals of this run are clear.
                if (!parent && frontier.empty()) {
                    const auto first=neighbor->runStart,past=first+neighbor->run->native.Size();
                    for (const auto& c : std::span(initial).first(contactPrimary))
                        if (c.piece>=first && c.piece<past && ground.Contains(c.cell) && work.owners[ground.Index(c.cell)]==c.piece)
                            frontier.push_back(c);
                }
                if (frontier.empty()) return true;
                // Only contacts outside the original reach or window
                // are independent sibling requests.
                const auto next=LocateObstruction(work,runs,frontier,area,ancestors,0,&chain.requests);
                if (!next) return true;
                hit=*next;
            }
        };

        const auto requested=describe(start,next,std::move(source));
        if (!request(*neighbor,*this,requested,nullptr)) return {};
        {
            std::vector<std::size_t> removed;
            for (const auto& part : chain.requests)
                for (auto p=part.releasedFirst; p<part.releasedPast; ++p) removed.push_back(p);
            const auto blocked=txnBlocking;
            txnRecord("W2","",removed,{},"responsible arcs withdrawn");
            for (const auto piece : removed)
                if (piece<work.pieces.size()) txnCell("W2",work.pieces[piece].origin,piece,"withdrawn-piece");
            for (const auto p : blocked) txnCell("W2",p,NoBoundaryPiece,"blocking-cell-after-withdraw");
        }
        // If the withdrawn prefix touches the end of the very same free
        // ring, its old start is inside the editable interval. Solve to
        // the first retained piece, with no pending port at the old seam.
        auto& prefix=chain.requests.front();
        const bool crossSeam=next==arcs && contour.closed && ports_.empty() &&
            chain.requests.size()==1 && prefix.hit.Active() && prefix.hit.selectedFirst==0 &&
            prefix.hit.selectedPast==checkpoint && prefix.window.first==firstPiece &&
            prefix.window.past<piecesBefore && prefix.window.entry==requested.exit &&
            !prefix.window.guide.empty() && requested.guide.back().End()==prefix.window.guide.front().Start();
        if (crossSeam) chain.ProtectOthers(&prefix);
        const auto failure=attempt(start,next,crossSeam ? &prefix : nullptr);
        const auto joined=failure ? moveJoint(start,next,failedEnd+nearbyJoints) : std::optional{next};
        if (!joined) return cancel(chain.requests.front(),failure->what());
        {
            txnRecord("W3","window-"+std::to_string(work.windowSerial),{},{ },"main candidate applied");
            const auto firstApplied=selected.back().firstPiece;
            for (auto piece=firstApplied; piece<result.size(); ++piece)
                txnCell("W3",result[piece].origin,piece,"applied-piece");
        }
        const auto primaryEnd=result.size();
        const auto& previousWalk=selected.back().previousWalk;
        chain.undo.insert(previousWalk.begin(),previousWalk.end());

        if (crossSeam) {
            // Preserve the order of all retained art. Rotate the original
            // guide to the same joint so a later exchange sees one run.
            auto guide=arcGuide(0,arcs);
            const auto sourceStation=prefix.hit.run->native.Joint(prefix.hit.past).source;
            std::rotate(guide.begin(),guide.begin()+sourceStation,guide.end());
            auto& rim=activeRuns.at(0).projected.edges;
            const auto& joinedEdges=selected.back().projected.edges;
            rim.insert(rim.end(),joinedEdges.begin(),joinedEdges.end());
            auto sweep=SweptArcSides(ground,guide,rim);
            if (!sweep) return cancel(prefix,"cannot trace a displaced seam");
            auto& front=selected.front();
            front.next=arcs;
            front.entry=front.exit=prefix.window.exit;
            front.closing=selected.back().closing;
            front.guide=std::move(guide);
            front.projected={std::move(rim),std::move(*sweep)};
            selected.resize(1);
            activeRuns.clear();
            result.erase(result.begin()+firstPiece,result.begin()+prefix.window.past);
            for (std::size_t i=firstPiece;i<result.size();++i) work.IndexFootprint(result[i],i);
            chain.Record(prefix,"reconnected across provisional seam",primaryEnd-piecesBefore);
            chain.Committed();
            committedArcs=selected.size();
            hasExchange=true;
            std::vector<std::size_t> restored;
            for (auto p=piecesBefore; p<primaryEnd; ++p) restored.push_back(p-prefix.hit.past);
            txnRecord("W4","",{},restored,"joined across provisional seam");
            return joined;
        }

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
                if (!refresh()) return cancel(part,"a pending interval moved");
                NativeCollisions blockers;
                std::string why;
                std::vector<PassageWitness> reconnectWitnesses;
                part.repair=displaced.ReconnectWindow(work,part,part.retained,seed,why,blockers,chain,&reconnectWitnesses);
                if (part.repair) break;
                // Feed causal paved owners learned during the failed reconnect
                // into the blocking contacts, instead of only static collisions.
                std::vector<PassagePieceContact> reconnectBlockers;
                for (const auto& b : blockers) reconnectBlockers.push_back({b.piece,b.cell,b.contour});
                AppendReconnectPassageContacts(work.domain,rules,work.pieces,
                    work.fixed.keyFrames,reconnectWitnesses,reconnectBlockers);
                blockers.clear();
                for (const auto& b : reconnectBlockers)
                    blockers.push_back({b.piece,b.cell,b.contour});
                auto wider=part.hit;
                // If just one more ordinary piece can be released,
                // prefer the end that reported the contact.
                bool past=false;
                if (part.limit-part.hit.Ordinary()==1) {
                    // The requester can close the return socket from
                    // inside the gap. Such a hit belongs to the requester,
                    // not to the retained piece beside the opening.
                    displaced.RefreshSeats(work,part);
                    const bool left=std::ranges::any_of(part.seats,[&](const auto& seat) {
                        return seat.port==part.window.entry && seat.footprints.empty();
                    });
                    const bool right=std::ranges::any_of(part.seats,[&](const auto& seat) {
                        return seat.port==Across(part.window.exit) && seat.footprints.empty();
                    });
                    past=(left!=right ? right : chain.Reaches(part,false,blockers) && !chain.Reaches(part,true,blockers))
                        && part.hit.After()>part.hit.past;
                }
                if (chain.Expand(wider,part,past)) {
                    chain.Record(part,"opening adjacent joints, "+why);
                    part.hit=wider;
                    if (!release(part)) return cancel(part,"cannot expose the adjacent segment");
                    continue;
                }
                const auto blocker=LocateObstruction(work,runs,blockers,{ground,part.window.guide},chain.locked);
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
        {
            std::vector<std::size_t> restored;
            for (const auto& part : chain.requests)
                for (const auto& piece : part.repair->pieces) restored.push_back(static_cast<std::size_t>(&piece-&part.repair->pieces.front()));
            txnRecord("W4","",{},restored,"combined state restored");
        }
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
            const auto boundary=firstAccessArc;
            const bool canRewind=selected.size()>boundary && selected.back().next==i;
            // If every cut is on the incoming half, release the previous
            // joint directly. Moving only the far end leaves that approach
            // in place. A fixed inlet must still be solved from this gate.
            if (!canRewind || !failure->cutAtEntry) {
                if (const auto next=moveJoint(i,i+1,i+1+nearbyJoints,&*failure)) {
                    work.joinedWindows.emplace_back(id_,gates[i].exit.cell);
                    i=*next-1;
                    continue;
                }
            }
            if (!canRewind) {
                if (const auto next=exchangeWindow(i,i+1,*failure,moveJoint)) {
                    i=*next-1;
                    continue;
                }
                throw *failure;
            }
            auto unwind=selected.size()-1;
            auto earliest=std::max(boundary,selected.size()-std::min(selected.size(),nearbyJoints));
            for (const auto& contact : std::span(failure->contacts).first(failure->primary)) {
                const auto blocker=contact.piece;
                if (blocker<selected[earliest].firstPiece) continue;
                while (unwind>earliest && blocker<selected[unwind].firstPiece) --unwind;
            }
            // A closing gap blocked solely by the head of a free ring
            // straddles its arbitrary indexing seam. Use the available
            // incoming joints together so the gap stays continuous when
            // the head moves. Never reach past an earlier fixed contact.
            if (contour.closed && ports_.empty() && i+1+nearbyJoints>=arcs && unwind>earliest &&
                !failure->contacts.empty() && std::ranges::all_of(failure->contacts,[&](const auto& c) {
                    return c.piece>=firstPiece && c.piece<selected[1].firstPiece;
                })) unwind=earliest;
            // A passage cut on the incoming side can come from pieces that
            // never collided with the new candidate. Rewind far enough to
            // cover the earlier segment that produced those contacts, still
            // within the original nearbyJoints bound.
            for (const auto& w : failure->passageWitnesses) {
                if (!w.atEntry && w.obstructions.empty()) continue;
                for (const auto& obs : w.obstructions) {
                    for (std::size_t k=earliest; k<unwind; ++k) {
                        const auto& g=selected[k].guide;
                        if (std::ranges::any_of(g,[&](const RimEdge& e) {
                            const Point d1{e.high.x-obs.cell.x,e.high.y-obs.cell.y};
                            const Point d2=e.Low()-obs.cell;
                            return std::abs(d1.x)+std::abs(d1.y)<=4 || std::abs(d2.x)+std::abs(d2.y)<=4;
                        })) { unwind=k; break; }
                    }
                }
            }
            const auto checkpoint=selected[unwind];
            // Keep the provisional seam editable while the neighbour
            // yields. The same obstruction on both guides does not imply
            // the old approach can still turn into the released cells.
            rewind(unwind,checkpoint.firstPiece);
            tail=checkpoint.tail;
            head=checkpoint.head;
            history=checkpoint.history;
            opening.resize(checkpoint.openingSize);
            auto joinFailure=attempt(checkpoint.start,i+1);
            if (joinFailure) {
                if (const auto next=moveJoint(checkpoint.start,i+1,i+1+nearbyJoints,&*joinFailure)) i=*next-1;
                else {
                    joinFailure->Include(*failure);
                    const auto exchanged=exchangeWindow(checkpoint.start,i+1,*joinFailure,moveJoint);
                    if (!exchanged) throw *failure;
                    i=*exchanged-1;
                    continue;
                }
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
        return OwnsBoundaryFrame(work.fixed,ground,id_,at) || (owners[index]!=NoBoundaryPiece && owners[index]>=firstPiece);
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
    try { SelectBoundaryArt(work,result,firstPiece,seed,releaseCap); }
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

// At a multi-way joint a returning arm can leave a narrow slot around a
// third arm. A free first mate at the socket is then insufficient. Find
// the two walls across the guide, before either can freeze the opening.
static void OrderJunctionApproaches(std::span<const Contour> lines,
    std::span<const BoundaryJunction> joints,ApproachOrder& priority)
{
    constexpr int reach=2*MaximumBoundaryDirectionLength;
    const auto approach=[&](const CurveConnection& arm) {
        const std::span<const RimEdge> edges=lines[arm.contour].Edges();
        const auto n=std::min<std::size_t>(edges.size(),reach);
        return arm.Uses(1) ? edges.first(n) : edges.last(n);
    };
    for (const auto& joint : joints) {
        if (joint.bindings.size()<3) continue;
        for (const auto& arm : joint.bindings) {
            if (arm.Through()) continue;
            for (const auto edge : approach(arm)) {
                const auto normal=Direction[edge.outward];
                const auto middle=edge.high+edge.Low();
                const CurveConnection* sides[2]{};
                for (const auto& other : joint.bindings) {
                    if (other.Through() || other.contour==arm.contour) continue;
                    for (const auto wall : approach(other)) {
                        const auto delta=wall.high+wall.Low()-middle;
                        if (delta.x*normal.y!=delta.y*normal.x) continue;
                        const int gap=delta.x*normal.x+delta.y*normal.y;
                        if (gap && std::abs(gap)<=2*CliffPortApproach) sides[gap>0]=&other;
                    }
                }
                if (!sides[0] || !sides[1] || sides[0]==sides[1]) continue;
                priority.Between(arm.contour,sides[0]->contour,sides[1]->contour);
                break;
            }
        }
    }
}

// A socket on a narrow strip may be constrained by two curves which
// do not belong to its fixture. Measure the opposing walls on the same
// cross section; proximity on just one side is not a bottleneck.
static void OrderNarrowApproaches(std::span<const Contour> lines,std::span<const FixedPortSeats> seats,
    std::span<const std::size_t> order,ApproachOrder& priority,std::span<const CurveCrossing> crossings,
    std::span<int> crossingGap)
{
    if (seats.empty() && crossings.empty()) return;
    // Staggered ports can have disjoint mates while their spans
    // compete. Index the two incident rows of facing arms. Where
    // one high lip needs a dry shoulder, include that row as well.
    std::vector<bool> bound(lines.size());
    for (const auto& seat:seats) bound[seat.contour]=true;
    // A transverse contact constrains an otherwise free loop as well
    // as an open arm. Index only lines belonging to the same region.
    std::vector<std::vector<const CurveCrossing*>> required(lines.size());
    if (!crossings.empty()) for (auto id:order) for (const auto& cut:crossings) {
        if (cut.owner!=lines[id].waterRegion || !std::ranges::any_of(lines[id].Edges(),
            [&](RimEdge e){return cut.Touches(e);})) continue;
        required[id].push_back(&cut);
        bound[id]=true;
    }
    const auto pinned=[&](std::size_t id,RimEdge e) {
        return std::ranges::any_of(required[id],[&](const CurveCrossing* cut) {
            return cut->Includes(e.high) || cut->Includes(e.Low());
        });
    };
    const auto hash=[](RimEdge e) { return CoordinateHash(e.high.x,e.high.y,e.outward); };
    std::unordered_multimap<RimEdge,std::size_t,decltype(hash)> strips(0,hash);
    for (auto id:order) if (bound[id]) {
        const auto& line=lines[id];
        for (const auto e:line.Edges()) {
            const auto n=Direction[e.outward];
            for (int side:{-1,1}) {
                const int reach=2+(side<0 ? FlatApronReach : 0);
                for (int step=1;step<=reach;++step) {
                    const int gap=side*step;
                    const RimEdge opposite{e.Low()+Point{gap*n.x,gap*n.y},e.outward^2};
                    auto [it,end]=strips.equal_range(opposite);
                    for (;it!=end;++it) {
                        const auto peer=it->second;
                        if (peer==id) continue;
                        if (step>2 && !ProfileFor(line).CheckDryGapWith(ProfileFor(lines[peer]))) continue;
                        // Both arms may cross the same span. Only one
                        // of them can be at the required crossing here.
                        const bool here=pinned(id,e),there=pinned(peer,opposite);
                        if (here!=there) {
                            auto& gapAtCut=crossingGap[here ? id : peer];
                            gapAtCut=std::min(gapAtCut,step);
                        }
                        priority.Compete(id,peer);
                    }
                }
            }
            strips.emplace(e,id);
        }
    }
    // Index the support of actual mates, not an arbitrary radius.
    // A transverse station is boxed in if alternatives on opposite
    // sides of its seam reach two distinct neighbouring curves.
    std::map<Point,std::vector<std::size_t>> walls;
    for (const auto& seat : seats) for (const auto& option : seat.footprints)
        for (auto p : option) walls.try_emplace(p);
    for (auto id : order) for (auto e : lines[id].Edges()) for (auto p : {e.high,e.Low()}) {
        if (auto it=walls.find(p);it!=walls.end() && (it->second.empty() || it->second.back()!=id))
            it->second.push_back(id);
    }
    for (const auto& seat : seats) {
        const auto id=seat.contour;
        const auto n=Direction[CliffOutward(seat.port)];
        std::map<int,std::array<std::set<std::size_t>,2>> across;
        for (const auto& option : seat.footprints) for (auto p : option) {
            const auto delta=p-seat.port.cell;
            const auto station=delta.x*n.y-delta.y*n.x;
            const auto side=delta.x*n.x+delta.y*n.y>0;
            for (auto other : walls.at(p)) if (other!=id && lines[other].low==lines[id].low) {
                if (across[station][side].insert(other).second) priority.Compete(id,other);
            }
        }
        for (const auto& [station,sides] : across)
            for (auto a : sides[0]) for (auto b : sides[1]) priority.Between(id,a,b);
    }
}

static std::vector<BoundaryPlacement> SolveNativeBoundaries(const MapDomain& ground,std::vector<Contour>& contours,
    const CliffRules& rules,std::span<CurveConnection> connections,const TerrainDraft& draft,
    std::span<const CurveWave> styles,std::span<BoundaryFill> fills,
    std::uint32_t seed,
    const std::vector<bool>& surfaceLocks,std::vector<std::pair<std::size_t,Point>>& joinedWindows,
    std::vector<std::pair<std::size_t,Point>>& projectedArcs,std::vector<std::pair<std::size_t,Point>>& cornerMerges,
    WalkConnectivity& walking,
    std::vector<LocalWindowExchange>& exchanges,std::ostream* timings,std::ostream* passageLog,int attempt,
    std::ostream* passageWitnessLog=nullptr,std::ostream* passageOwnerLog=nullptr,
    std::ostream* originDiagLog=nullptr,const std::filesystem::path& stages={},const PathGraph* paths=nullptr)
{
    std::vector<BoundaryPlacement> result;
    std::vector<std::size_t> owners(draft.keyFrames.size(),NoBoundaryPiece);
    std::vector<std::vector<CurveConnection*>> keys(contours.size());
    for (auto& connection : connections) keys[connection.contour].push_back(&connection);
    std::vector<std::size_t> order(contours.size());
    std::iota(order.begin(),order.end(),std::size_t{0});
    // A free pocket has no fixed socket. Settle the arms enclosing
    // it before it can freeze a provisional seam between two fixtures.
    // Freeze the same classification as the confirmed arrangement.
    // The diamond may close a small sweep for a planning edit, but an
    // open guide still owns two required ends throughout native paving.
    std::vector<bool> optional(contours.size());
    for (auto id:order) optional[id]=keys[id].empty() && IsDiscardableClosedLoop(contours[id]);
    const auto priority=[&](std::size_t id) {
        return std::pair{bool(optional[id]),-contours[id].low};
    };
    std::ranges::stable_sort(order,{},priority);
    for (auto first=order.begin(); first!=order.end();) {
        const auto& course=contours[*first];
        const auto past=std::find_if(first,order.end(),[&](std::size_t id) {
            return contours[id].low!=course.low || ProfileFor(contours[id]).family!=ProfileFor(course).family;
        });
        // Settle fully mobile perimeter intervals before neighbouring
        // fixed arms. They can then yield at either end in one exchange.
        // Free closed loops come after the arms enclosing them.
        const auto rank=[&](std::size_t id) {
            const auto& rim=contours[id];
            if (!keys[id].empty()) return 1;
            if (!rim.closed && !rim.Edges().empty()) return 0;
            return IsDiscardableClosedLoop(rim) ? 3 : 2;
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
        if (!junction.shape->traceSockets || junction.bindings.empty()) continue;
        const auto sockets=*junction.shape->traceSockets;
        const auto a=junction.bindings[sockets[0]].contour,b=junction.bindings[sockets[1]].contour;
        if (contours[a].low!=contours[b].low || group[a]==group[b]) continue;
        const auto first=std::min(group[a],group[b]),last=std::max(group[a],group[b]);
        std::ranges::replace(group,last,first);
    }
    // Keep each connected group at its earliest position.
    std::ranges::stable_sort(order,{},[&](std::size_t id) {
        return std::pair{group[id],contours[id].Edges().size()};
    });
    ApproachOrder approaches(order.size());
    OrderJunctionApproaches(contours,draft.junctions,approaches);
    CurvePavingWork work{ground,rules,draft,owners,result,joinedWindows,projectedArcs,cornerMerges,{},connections};
    work.RequireLandingPlanes();
    if (!stages.empty()) { work.frozenDir=stages/"frozen-window"; work.stagesDir=stages; }
    std::vector<FixedPortSeats> fixedPortSeats;
    for (const auto id : order) if (!keys[id].empty()) {
        const TerrainCurve curve(id,contours[id],ProfileFor(contours[id]),styles[id],rules.WaterTile(),keys[id]);
        curve.CollectFixedPortSeats(work,connections,fixedPortSeats);
    }
    work.SetApproaches(fixedPortSeats);
    work.approaches.VisitCompetitors([&](std::size_t i,std::size_t j) {
        const auto a=fixedPortSeats[i].contour,b=fixedPortSeats[j].contour;
        // Native subcells are exclusive even when two differently
        // elevated arms meet the same terrace from opposite sides.
        approaches.Compete(a,b);
    });
    constexpr int unbounded=std::numeric_limits<int>::max();
    std::vector<int> crossingGap(contours.size(),unbounded);
    OrderNarrowApproaches(contours,fixedPortSeats,order,approaches,draft.crossings,crossingGap);
    approaches.Apply(order);
    work.pathSupport.paths=paths;
    work.contours=contours;
    work.styles=styles;
    work.exchanges=&exchanges;
    work.passageLog=passageLog;
    work.passageWitnessLog=passageWitnessLog;
    work.passageOwnerLog=passageOwnerLog;
    work.originDiagLog=originDiagLog;
    if (walking.Active()) work.walking=&walking;
    const auto announce=[&](std::size_t id,bool add) {
        const auto& curve=contours[id];
        work.Announce(BoundaryStations(curve.Edges()),curve.closed,add,!ProfileFor(curve).needsFlatApron);
    };
    // A skin or a different order of visiting the same cells does not
    // provide another way out. Count distinct two-piece footprints at
    // the tightest port, against the live owners after each exchange.
    using PortOptions=std::vector<FixedPortSeats::Footprints>;
    std::vector<PortOptions> supports(contours.size());
    for (const auto& seat : fixedPortSeats) {
        auto& choices=supports[seat.contour].emplace_back(seat.footprints);
        for (auto& cells : choices) std::ranges::sort(cells);
        std::ranges::sort(choices);
        choices.erase(std::unique(choices.begin(),choices.end()),choices.end());
    }
    const auto freedom=[&](std::size_t id) {
        std::size_t bound=std::numeric_limits<std::size_t>::max();
        for (const auto& choices : supports[id]) {
            std::size_t count=0;
            for (const auto& cells : choices) {
                if (std::ranges::none_of(cells,[&](Point p){return owners[ground.Index(p)]!=NoBoundaryPiece;})) ++count;
                if (count>=bound) break;
            }
            bound=std::min(bound,count);
        }
        return bound;
    };
    // Among equally obstructed arms keep forced sockets first.
    // Resolve a contested crossing before a freely movable bend.
    // Distances and counts are separate ordering keys.
    const auto tightness=[&](std::size_t id) {
        const auto count=freedom(id);
        return std::tuple{count>1,crossingGap[id],count};
    };
    // A direct obstruction moves an arm ahead of one with room to
    // slide. A fixture or an already settled wall removes one degree of
    // freedom even when the incident rows still fit side by side.
    using Pressure=ApproachOrder::Pressure;
    const auto pressure=[&](std::size_t id) {
        const auto& curve=contours[id];
        const auto free=[&](Point p) {
            if (!ground.Contains(p)) return true;
            const auto i=ground.Index(p);
            return owners[i]==NoBoundaryPiece && !draft.clearLandings[i] && !draft.OpenGround(i)
                && (!draft.keyFrames[i] || draft.boundaryFrames[i]);
        };
        auto urgency=Pressure::Free;
        for (auto e:curve.Edges()) {
            if (!free(e.high) || !free(e.Low())) return Pressure::Displaced;
            const auto n=Direction[e.outward];
            // A one-row side step needs both space to turn and the
            // neighbouring contact. One empty row between the current
            // guide and a settled wall can already be fully committed.
            if (!free(e.high-n) || !free(e.Low()+n)) urgency=Pressure::Flanked;
            if (urgency==Pressure::Free) {
                const auto settled=[&](Point p) {
                    return ground.Contains(p) && owners[ground.Index(p)]!=NoBoundaryPiece;
                };
                if (settled(e.high-n-n) || settled(e.Low()+n+n)) urgency=Pressure::Nearby;
            }
        }
        return urgency;
    };
    for (const auto id : order) announce(id,true);
    std::ofstream scheduling;
    if (timings && !stages.empty()) {
        scheduling.open(stages/"approach-order.tsv");
        scheduling<<"rank\tprevious\tselected\tprevious_options\tselected_options\tprevious_pressure\tselected_pressure\tprevious_crossing_gap\tselected_crossing_gap\n";
    }
    for (std::size_t next=0; next<order.size(); ++next) {
        const auto previous=order[next];
        const auto urgency=approaches.Advance(std::span(order).subspan(next),tightness,pressure);
        const auto id=order[next];
        if (id!=previous && scheduling.is_open())
            scheduling<<next<<'\t'<<previous<<'\t'<<id<<'\t'<<freedom(previous)<<'\t'<<freedom(id)
                <<'\t'<<int(pressure(previous))<<'\t'<<int(urgency)<<'\t'
                <<(crossingGap[previous]==unbounded ? 0 : crossingGap[previous])<<'\t'
                <<(crossingGap[id]==unbounded ? 0 : crossingGap[id])<<'\n';
        announce(id,false);
        work.constrainedArm=urgency==Pressure::Free ? std::nullopt : std::optional{id};
        const auto started=std::chrono::steady_clock::now();
        const auto record=[&](std::string_view status) {
            if (timings) *timings << attempt << '\t' << id << '\t' << status << '\t'
                << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count() << std::endl;
        };
        const TerrainCurve curve(id,contours[id],ProfileFor(contours[id]),styles[id],rules.WaterTile(),keys[id]);
        try {
            curve.Pave(work,seed);
            record("done");
        }
        catch (ContourSolveFailure& error) {
            if (error.hasLocalExchange || !optional[id]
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
        if (draft.OverlapsNative(index,placement.datum,rules.Shape(placement.shape),frame))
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

// Retained geometry is a hard obstacle. Each disjoint edit gets a single
// native paving transaction, using the same curves, fixtures, seat checks,
// window search and side fill as a newly generated landscape.
void TerrainGeneration::CompleteBoundaries(const MapDomain& map,const CliffRules& rules,
    const SelectionOptions& options,const SelectionScene& scene,SelectionPlan& plan,
    TerrainDraft& fixed,SelectionResult& result)
{
    std::map<int,std::vector<SelectedBoundary*>> regions;
    for (auto& request : plan.boundaries) {
        const auto first=request.guide.Edges().front();
        const auto at=request.mouths ? Across(request.mouths->at(request.perimeterEnd==0)).cell : first.high;
        regions[scene.components.at(map.Index(at))].push_back(&request);
    }
    for (const auto& ring : plan.rings) for (const auto area : ring.areas)
        regions.try_emplace(area);
    for (const auto& channel : plan.channels) for (const auto area : channel.areas)
        regions.try_emplace(area);
    for (const auto& [area,requests] : regions) {
        std::vector<Contour> contours;
        std::vector<CurveConnection> connections;
        std::vector<RampPlacement> openings;
        for (const auto* item : requests) {
            const auto id=contours.size();
            auto& rim=contours.emplace_back(item->guide);
            if (item->ramp) {
                auto& ramp=openings.emplace_back(*item->ramp);
                ramp.contour=id;
                connections.push_back(RampConnection(ramp));
            }
            if (!item->mouths) continue;
            const int length=static_cast<int>(rim.Edges().size());
            for (int k : {0,1}) {
                if (k==item->perimeterEnd) continue;
                const int at=k ? length-1 : 0;
                const auto mouth=item->mouths->at(k);
                const int straight=scene.waterPassages.contains(mouth.cell) ? BankApproachLength : 0;
                connections.push_back({id,rim.low,{at,at},{mouth,mouth},straight,CliffPortApproach,
                    k ? CurveConnection::End::Finish : CurveConnection::End::Start});
            }
        }
        std::vector<bool> scope(scene.cells.size());
        auto locked=fixed;
        // Retained lips and transition caps own real shore contacts even
        // when only some arms enter this area. Through-run constraints
        // require both traces in this solve, indexed in socket order.
        auto joints=scene.junctions;
        for (auto& joint : joints) {
            for (const auto& socket : joint.shape->sockets) {
                const auto port=At(socket.port,joint.origin);
                const auto match=std::ranges::find_if(connections,[&](const auto& arc) {
                    return !arc.Through() && arc.ports[arc.Uses(1)]==port &&
                        arc.datum==joint.datum+socket.level && ProfileFor(contours[arc.contour]).family==socket.family;
                });
                if (match==connections.end()) { joint.bindings.clear(); break; }
                joint.bindings.push_back(*match);
            }
        }
        locked.junctions=joints;
        for (std::size_t i=0;i<scope.size();++i) {
            scope[i]=scene.components[i]==area && !locked.keyFrames[i];
            if (!scope[i]) locked.keyFrames[i]=true;
        }
        try {
            const HeightField domain(map.Width(),map.Height());
            const CurveRegionValues wet;
            WalkConnectivity walking(domain,wet,locked,{});
            std::vector<BoundaryFill> fills(contours.size());
            std::vector<CurveWave> styles(contours.size(),CurveWave{options.wave});
            std::vector<std::pair<std::size_t,Point>> joined,projected,merged;
            std::vector<LocalWindowExchange> exchanges;
            std::vector<BoundaryPlacement> placements;
            if (!contours.empty()) {
                placements=SolveNativeBoundaries(map,contours,rules,connections,locked,styles,fills,
                    options.seed,locked.keyFrames,joined,projected,merged,walking,exchanges,nullptr,nullptr,0);
                if (placements.empty()) throw std::runtime_error("empty boundary plan");
            }
            std::vector<bool> frames(scope.size());
            using Joint=std::pair<std::size_t,CliffPort>;
            std::set<Joint> ports;
            std::map<Joint,int> perimeter;
            const auto open=[&](std::size_t id,int side) {
                const auto& arc=*requests.at(id);
                return !arc.guide.closed && (!arc.mouths || arc.perimeterEnd==side);
            };
            for (const auto& piece : placements) {
                const auto& shape=rules.Shape(piece.shape);
                for (int end : {0,1}) if (open(piece.contour,end)) {
                    const auto port=At(shape.ports[piece.entry^end],piece.origin);
                    if (shape.DirectExit(map.Bounds(),piece.origin,port) ||
                        shape.EdgeContact(map.Bounds(),piece.origin,port.cell))
                        perimeter.emplace(Joint{piece.contour,port},end);
                }
                for (const auto& frame : shape.frames) {
                    const auto at=piece.origin+frame.offset;
                    // Even a returning curve can graze the diamond.
                    // Clip only invisible subcells, never visible frames
                    // or a required socket. Check physical exits below.
                    if (!map.Contains(at)) continue;
                    if (!scope[map.Index(at)] || frames[map.Index(at)])
                        throw std::runtime_error("incomplete native footprint at "+Coordinate(at));
                    frames[map.Index(at)]=true;
                }
                for (const auto& port : shape.ports) ports.emplace(piece.contour,At(port,piece.origin));
            }
            for (const auto& link : connections) for (int end : {0,1}) if (link.Uses(end)) {
                const auto p=link.ports[end];
                if (!ports.contains({link.contour,Across(p)}))
                    throw std::runtime_error("lost retained interface at "+Coordinate(p.cell));
                ports.emplace(link.contour,p);
            }
            std::set<std::pair<std::size_t,int>> exits;
            for (const auto& [id,p] : ports) {
                if (ports.contains({id,Across(p)})) continue;
                const auto it=perimeter.find({id,p});
                if (it==perimeter.end() || !exits.emplace(id,it->second).second)
                    throw std::runtime_error("unjoined edge at "+Coordinate(p.cell));
            }
            for (std::size_t i=0;i<requests.size();++i) for (int end : {0,1})
                if (open(i,end) && !exits.contains({i,end}))
                    throw std::runtime_error("missing physical edge contact");

            // Give all real contacts of a circuit one identity for the
            // physical face trace. This covers unbroken artwork and rings
            // completed here, even when only the old pieces touch a face.
            const auto generated=contours.size();
            const auto laid=placements.size();
            std::vector<std::size_t> ringIds(plan.rings.size());
            for (std::size_t r=0;r<plan.rings.size();++r) {
                const auto& ring=plan.rings[r];
                if (!ring.areas.contains(area)) continue;
                ringIds[r]=contours.size();
                const auto& profile=ProfileFor(ring.family);
                const auto id=contours.size();
                auto& rim=contours.emplace_back(ring.datum,true,std::vector<RimEdge>{},
                    profile.fillWater[0] ? unsigned(ring.datum+1) : 0u,profile.heightStep);
                fills.push_back(profile.MakeFill(rim,rules.WaterTile()));
                for (auto k : ring.pieces) {
                    const auto& p=scene.pieces[k];
                    const auto shape=static_cast<std::size_t>(p.shape-&rules.Shape(0));
                    placements.push_back({p.origin,shape,id,p.datum,p.tile,0});
                }
            }
            auto contacts=placements;
            for (auto& p : std::span(contacts).first(laid)) {
                const auto ring=requests.at(p.contour)->ring;
                if (ring) p.contour=ringIds.at(*ring);
            }
            const auto native=TraceNativeRegionBoundaries(map,rules,contours,contacts,locked);
            // Marker cells were locked during paving. Let the final
            // physical curves determine the level of their clear floor.
            for (const auto p : scene.areas.at(area)) {
                const auto i=map.Index(p);
                if (scene.heightOnly[i]) scope[i]=true;
            }
            // Continuous banks close a water face against the crop.
            // Insert only its end sections, after tracing the actual
            // native edges. These contacts never create bank images or
            // offer routable perimeter exits.
            const auto physical=contours.size();
            std::map<RimEdge,int> passages;
            for (const auto& channel : plan.channels) if (channel.areas.contains(area)) {
                for (const auto& cut : channel.cuts) {
                    std::vector<RimEdge> edges;
                    for (auto it=cut.rbegin();it!=cut.rend();++it) {
                        const auto index=map.Index(it->high);
                        if (!scope[index] || frames[index]) continue;
                        edges.push_back({it->Low(),it->outward^2});
                        passages.emplace(*it,channel.datum);
                    }
                    if (edges.empty()) continue;
                    auto& end=contours.emplace_back(channel.datum,false,std::move(edges),
                        unsigned(channel.datum+1),0);
                    fills.push_back(ProfileFor(end).MakeFill(end,rules.WaterTile()));
                }
            }
            const auto filled=FilledBoundarySurface::FillBoundarySurface(map,MapDomain::Outside,
                contours,fills,native,true,&scope);
            contours.erase(contours.begin()+physical,contours.end());
            // Only a wet opening between the two confirmed banks can
            // meet blank ground beyond this edit. Never extend a height
            // jump, a hole in the mask, a protected cell or an overlay.
            const auto passage=[&](Point p,int side,const MapCell& c) {
                if (c.tile!=rules.WaterTile()) return false;
                const RimEdge edge{p,side};
                const auto permit=passages.find(edge);
                if (permit==passages.end() || c.elevation!=permit->second) return false;
                const auto j=map.Index(edge.Low());
                const auto& other=result.cells[j];
                return scene.exterior[j] && !scene.occupied[j] && other.overlay==255 &&
                    !other.tile && !other.subTile && !other.slope && other.elevation==c.elevation;
            };
            auto candidate=result.cells;
            for (const auto p : scene.areas.at(area)) {
                const auto i=map.Index(p);
                if (!scope[i] || frames[i]) continue;
                auto level=filled.ground.Level(p);
                // Equal-height banks do not separate the level field.
                // The wet face still owns its water material and datum
                // even if the only height boundary is outside this cut.
                const int tile=filled.tiles.empty() ? 0 : filled.tiles[i];
                if (tile && filled.wet[i]>0) level=filled.wet[i]-1;
                if (level==MapDomain::Outside) continue;
                candidate[i]={tile,0,static_cast<std::uint8_t>(level)};
            }
            PlaceSolvedBoundaries(map,rules,std::span(placements).first(laid),locked,candidate);
            CheckRampLandings(map,candidate,openings,rules);
            // A mask closes the solve window, but is not itself a cliff
            // or a shoreline. No new exposed step may meet ordinary floor.
            const auto plain=[&](const MapCell& c) {
                return rules.IsFlatGround(c.tile,c.subTile) || c.tile==rules.WaterTile();
            };
            // On a stroke cut by the selection, the unknown side can
            // run out of the mask. Defer that whole connected face,
            // never a strip or a single conflicting cell. Native joins
            // remain committed. A subsequent closure can fill the ring.
            if (!passages.empty() || generated!=contours.size() ||
                std::ranges::any_of(requests,[](const auto* arc){return arc->canDeferSurface;})) {
                std::vector<bool> seen(scope.size());
                std::vector<Point> face;
                for (const auto seed : scene.areas.at(area)) {
                    const auto root=map.Index(seed);
                    if (!scope[root] || seen[root] || frames[root] || !plain(candidate[root])) continue;
                    const auto& c=candidate[root];
                    const auto same=[&](const MapCell& peer) {
                        return c.elevation==peer.elevation && (c.tile==rules.WaterTile())==(peer.tile==rules.WaterTile());
                    };
                    face.assign(1,seed);
                    seen[root]=true;
                    bool truncated=false;
                    for (std::size_t k=0;k<face.size();++k) for (int side=0;side<4;++side) {
                        const auto near=face[k]+Direction[side];
                        if (!map.Contains(near)) continue;
                        const auto j=map.Index(near);
                        if (seen[j] || frames[j] || !plain(candidate[j])) continue;
                        if (!scope[j]) {
                            if (scene.exterior[j] && !same(candidate[j]) && !passage(face[k],side,c)) truncated=true;
                        } else if (same(candidate[j])) {
                            seen[j]=true;
                            face.push_back(near);
                        }
                    }
                    if (truncated) for (auto p : face) {
                        const auto i=map.Index(p);
                        candidate[i]=result.cells[i];
                        // Sand on the unfilled wet side would be retained
                        // as artwork and obstruct every later closure.
                        locked.keyFrames[i]=true;
                    }
                }
            }
            for (const auto at : scene.areas.at(area)) {
                const auto index=map.Index(at);
                const auto& after=candidate[index];
                if (scene.heightOnly[index] && after.tile)
                    throw std::runtime_error("cannot flood a waypoint at "+Coordinate(at));
                if (frames[index] || !plain(after)) continue;
                const auto& before=result.cells[index];
                if (before.tile==after.tile && before.elevation==after.elevation) continue;
                for (int side=0;side<4;++side) {
                    const auto q=at+Direction[side];
                    if (!map.Contains(q) || passage(at,side,after)) continue;
                    const auto j=map.Index(q);
                    const auto& other=candidate[j];
                    if (frames[j] || !plain(other)) continue;
                    if (after.elevation!=other.elevation || (after.tile==rules.WaterTile())!=(other.tile==rules.WaterTile()))
                        throw std::runtime_error("new exposed boundary at "+Coordinate(at));
                }
            }
            // Native sand is part of a shore's contact, including its
            // flat inner row. Reserve it before grading and decoration.
            if (std::ranges::any_of(contours,[](const auto& rim){return ProfileFor(rim).needsFlatApron;})) {
                locked.cells=std::move(candidate);
                for (auto p : scene.areas.at(area)) {
                    const auto i=map.Index(p);
                    if (locked.clearLandings[i] && !scene.waterLandings.contains(p)) locked.keyFrames[i]=true;
                }
                PavingPlan shore;
                shore.beach=PaintShoreBeach(filled.ground,rules,contours,placements,{},locked,options.seed);
                shore.contours=contours;
                shore.placements=std::move(placements);
                FinishBeachWidths(map,rules,shore,locked.cells,options.seed);
                ReserveNativeAprons(map,rules,shore,locked.cells,fixed.boundaryClearance);
                candidate=std::move(locked.cells);
            }
            result.cells=std::move(candidate);
            for (auto p : scene.areas.at(area)) {
                const auto i=map.Index(p);
                if (frames[i] || result.cells[i].tile || result.cells[i].elevation!=scene.cells[i].elevation) {
                    fixed.cells[i]=result.cells[i];
                    if (frames[i] || result.cells[i].tile || !fixed.clearLandings[i]) fixed.keyFrames[i]=true;
                    fixed.boundaryFrames[i]=frames[i];
                }
            }
            contours.erase(contours.begin()+generated,contours.end());
            result.joined+=connections.size()-openings.size();
            result.fixtures+=openings.size();
            result.landforms+=std::ranges::count_if(contours,&Contour::closed);
            if (!options.stages.empty()) {
                const auto name="selection-"+std::to_string(area);
                SaveContours(options.stages/(name+"-actual.tsv"),contours);
            }
        } catch (const std::runtime_error& error) {
            // An entrance and the surrounding hill must commit together.
            for (const auto& ramp : openings) for (const auto& frame : ramp.shape->frames) {
                const auto i=map.Index(ramp.origin+frame.offset);
                result.cells[i]=fixed.cells[i]=scene.cells[i];
            }
            if (!options.stages.empty()) {
                std::ofstream out(options.stages/("selection-"+std::to_string(area)+"-blocked.txt"));
                out<<error.what()<<'\n';
            }
        }
    }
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

// Preserve the through-road measurement across structural cuts. A stop
// contributes one cell, an opposite pair of native mouths contributes the
// strip between them. The other arms of a junction have their own runs.
namespace
{
int RunCells(Point a,Point b) { return 1+std::abs(a.x-b.x)+std::abs(a.y-b.y); }

BendRate ThroughRate(const PathCurve& path,const PathIncidence& graph,
    const std::map<std::size_t,int>& paved,const MapDomain& domain)
{
    BendRate rate{path.Profile().cellsPerBend,path.RetainedBalance()};
    if (!rate.minimum) return {};
    // A detour between aligned fixed mouths must not buy its own
    // bends by lengthening the approved straight run.
    if (path.Ends()[0].fixed && path.Ends()[1].fixed &&
        path.Entry().facing==(path.Exit().facing^2)) {
        const auto d=path.Exit().cell-path.Entry().cell,u=GridStep(path.Exit().facing);
        if (u.x*d.y==u.y*d.x && u.x*d.x+u.y*d.y>=0 &&
            RunCells(path.Entry().cell,path.Exit().cell)==int(path.Guide().size()))
            rate.straightCells=int(path.Guide().size());
    }
    std::set<std::size_t> used{path.Id()};
    for (int side : {0,1}) {
        auto& balance=rate.ends[side];
        const auto* end=&path.Ends()[side];
        while (end->fixed) {
            if (end->IsStop()) {
                ++balance;
                break;
            }
            const auto& mouths=end->fixed->ports;
            const auto through=std::ranges::find_if(mouths,[&](const PathMouth& m) {
                return m.family==end->Material() && m.seam.facing==(end->Mouth().facing^2);
            });
            // At the side of a T the through run ends at the junction
            // centre. Do not discard the accumulated length and bend
            // debt just because there is no opposite approach.
            if (through==mouths.end()) {
                if (mouths.size()<3 || end->fixed->IsSpan()) return {};
                balance+=RunCells(end->terminal,end->Origin()+end->fixed->Anchor());
                rate.sideJunction=true;
                break;
            }
            const auto peer=graph.moves.find({end->socket,std::size_t(through-mouths.begin())});
            if (peer==graph.moves.end()) return {};
            const auto [id,at]=peer->second;
            if (!used.insert(id).second) return {};
            const auto& other=graph.Section(id).ends;
            balance+=RunCells(end->terminal,other[at].terminal);
            end=&other[at^1];
            if (const auto done=paved.find(id); done!=paved.end()) {
                balance+=done->second;
                continue;
            }
            // A pending straight, fixed reach earns only its direct length.
            // Defer a run with an unknown turn or exit until that reach is
            // paved. Its actual bends and length then replace the estimate.
            const auto a=other[at].socket,b=end->socket;
            const auto d=b.cell-a.cell,u=GridStep(b.facing);
            if (!end->fixed || a.facing!=(b.facing^2) || u.x*d.y!=u.y*d.x ||
                u.x*d.x+u.y*d.y<0 || !domain.Contains(a.cell) || !domain.Contains(b.cell)) return {};
            balance+=RunCells(a.cell,b.cell);
        }
    }
    return rate;
}
}

std::vector<PathSection> TerrainGeneration::PavePaths(MapDomain& domain,const CliffRules& rules,const TerrainDraft& fixed,
    const PathGraph& paths,std::vector<MapCell>& cells,std::uint32_t seed,const std::filesystem::path& stages,
    std::size_t firstSection,std::string_view stage,int strength)
{
    const auto sections=paths.Sections().subspan(firstSection);
    std::vector<PathSection> planned;
    for (const auto& path : sections) if (path.Profile().cellsPerBend) planned.push_back(path.Section());
    const PathIncidence incidence(planned);
    std::map<std::size_t,int> balances;
    std::vector<PathSection> paved;
    paved.reserve(sections.size());
    const CurveWave wave{strength};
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
        // A prescribed map exit has no terminal image but owns a
        // physical cross section, including a clipped outermost lane.
        // Movable exits have no such fixed seat.
        if (!path.Closed()) for (int side : {0,1}) {
            const auto& end=path.Ends()[side];
            if (end.fixed || path.Movable(side)) continue;
            const auto mouth=Across(end.socket);
            const auto tip=side ? line.stations : 0;
            bindings.push_back({path.Id(),path.EndLevel(side),{tip,tip},{mouth,mouth},0,0,
                side ? CurveConnection::End::Finish : CurveConnection::End::Start});
        }
    }
    std::vector<FixedPortSeats> seats;
    for (const auto& curve : curves) curve.CollectFixedPortSeats(work,bindings,seats);
    work.SetApproaches(seats);
    work.stage=stage;
    std::ofstream log;
    if (!stages.empty()) {
        log.exceptions(std::ios::badbit|std::ios::failbit);
        log.open(stages/"native-selection.tsv");
        log<<"stage\tcurve\tsection\tevent\tx\ty\tfacing\torigin-x\torigin-y\tshape\treason"
              "\tblocked-x\tblocked-y\tfirst-piece\tpast-piece\n";
        work.trace=&log;
    }
    std::map<Point,HeadingRun> arrivals;
    const CurveWave steady{0};
    PendingPassages passages(domain);
    for (int y=0;y<domain.Extent();++y) {
        const auto [left,right]=domain.AxisRange(y);
        for (int x=left;x<=right;++x) {
            const auto i=domain.Index({x,y});
            if (cells[i].tile || cells[i].slope || fixed.clearLandings[i]) passages.Block({x,y});
        }
    }
    // A complete chain can seal two distant mouths even with all
    // individual mates still free. Project the remaining fixed pairs
    // to a relaxation of the common native frame graph.
    for (const auto& path : sections | std::views::drop(1)) {
        if (path.Closed() || path.Movable(0) || path.Movable(1) || path.Entry()==Across(path.Exit())) continue;
        const auto step=rules.ContactStep(path.Profile().family);
        if (!step) continue;
        std::array<std::vector<Point>,2> ends;
        for (int i=0;i<2;++i) {
            const auto port=path.Ends()[i].socket;
            VisitCrossSection(port.cell,GridStep(port.facing),path.Profile().lanes,[&](Point p) {
                if (domain.Contains(p)) ends[i].push_back(p);
            });
        }
        passages.Add(path.Id(),*step,ends,path.Guide());
    }
    std::vector<std::vector<GuideStation>> guides;
    for (const auto& path : sections) {
        auto& guide=guides.emplace_back();
        for (const auto point : path.Guide()) guide.push_back({point,{}});
        work.Announce(guide,path.Closed(),true);
    }
    for (std::size_t ordinal=0;ordinal<sections.size();++ordinal) {
        const auto& path=sections[ordinal];
        work.section=path.Id();
        const auto& curve=curves[ordinal];
        const auto& stations=guides[ordinal];
        work.Announce(stations,path.Closed(),false);
        passages.Remove(path.Id());
        std::optional<std::size_t> separated;
        const auto first=placed.size();
        const BoundaryWindowCommit accept=[&](const NativeBoundaryChain& chain) {
            auto pieces=chain.Pieces();
            if (pieces.empty()) return false;
            if (passages.Active()) {
                std::vector<Point> footprint;
                for (const auto& piece : pieces) for (const auto& frame : rules.Shape(piece.shape).frames) {
                    const auto p=piece.origin+frame.offset;
                    if (domain.Contains(p)) footprint.push_back(p);
                }
                if (auto cut=passages.Take(footprint)) {
                    separated=cut;
                    work.Trace(path.Id(),"reject",path.Entry(),pieces.front().origin,pieces.front().shape,
                        "separates pending section "+std::to_string(*cut),{},first,first+pieces.size());
                    return false;
                }
            }
            std::vector<BoundaryPlacement> styled(pieces.begin(),pieces.end());
            AssignNativeArt(work,styled,seed);
            placed.insert(placed.end(),styled.begin(),styled.end());
            return true;
        };
        EditableArc edit{{},nullptr,accept};
        edit.excluded=path.Excluded();
        std::vector<Point> exclusions;
        if (path.Closed()) {
            // The two requested stations frame the service area. The
            // published circuit must leave its center clear and keep
            // the orientation of the directed guide around that point.
            const auto guide=path.Guide();
            const auto center=guide.front()+guide[guide.size()/2];
            int turns=0;
            auto previous=guide.back()+guide.back();
            for (auto p : guide) {
                if (OnClosedSegment(previous,p+p,center))
                    throw std::runtime_error("circuit guide crosses its enclosed target");
                turns+=WindingStep(previous,p+p,center);
                previous=p+p;
            }
            if (std::abs(turns)!=1) throw std::runtime_error("circuit guide misses its enclosed target");
            edit.enclosure=EditableArc::Enclosure{center,turns};
            exclusions.assign(edit.excluded.begin(),edit.excluded.end());
            exclusions.push_back({center.x/2,center.y/2});
            edit.excluded=exclusions;
        }
        edit.open={path.Movable(0),path.Movable(1),path.Profile().lanes,path.Profile().directions};
        edit.rate=ThroughRate(path,incidence,balances,domain);
        if (!edit.rate.minimum && (edit.open.entry || edit.open.exit)) {
            // An unpriced continuation through a fixture does not
            // contribute any cells beyond a clipped centre seam.
            edit.rate.minimum=path.Profile().cellsPerBend;
            edit.rate.deferred={!edit.open.entry,!edit.open.exit};
        }
        // Continue the measured line through a fixed mouth, including the
        // half-cell between the terminal image and the ordinary section.
        // A long deck or a grade has its own prescribed axis.
        const auto approach=[&](int side) {
            RunState state;
            const auto& end=path.Ends()[side];
            if (!end.fixed || path.Profile().fit==GuideFit::Follow) return state;
            const auto tip=end.terminal+end.terminal;
            state.heading=StepHeading(tip,InterfacePoint(end.socket));
            if (end.fixed->ports.size()>=3) {
                const auto center=end.Origin()+end.fixed->Anchor();
                state.heading=ContinueRun(StepHeading(center+center,tip),state.heading);
                // When the opposite approach is already paved, count its
                // actual last straight run through the whole junction.
                for (const auto& peer : end.fixed->ports) {
                    const auto socket=At(peer.seam,end.Origin());
                    const auto it=arrivals.find(InterfacePoint(socket));
                    if (it==arrivals.end()) continue;
                    const auto across=StepHeading(socket,end.socket);
                    if (across.direction==state.heading.direction && GridStep(socket.facing)==Point{}-across.direction)
                        state.heading=ContinueRun(it->second,across);
                }
            }
            if (side) state.heading.direction=Point{}-state.heading.direction;
            return state;
        };
        const auto selected=curve.SelectTiles(work,path.Entry(),Across(path.Exit()),stations,approach(0),approach(1),{},{},
            path.Closed(),edit,path.Profile().fit==GuideFit::Follow ? steady : wave,seed,path.Profile().fit);
        if (!selected.failure.empty()) {
            auto message="native curve at "+Coordinate(path.Entry().cell)+": "+selected.failure;
            message+=", section "+std::to_string(path.Id());
            if (separated) message+=" rejected chain separating pending section "+std::to_string(*separated);
            // A frontier can hit a distant road while exhausting a
            // connected component. Report actual guide incursions first;
            // other rejected placements do not identify a blocking cut.
            for (int side : {0,1}) {
                const auto& end=path.Ends()[side];
                if (!end.fixed) continue;
                const auto point=std::ranges::find_if(path.Guide(),[&](Point p) {
                    const auto& frames=end.fixed->frames;
                    return std::ranges::find(frames,p-end.Origin(),&CliffFrame::offset)!=frames.end();
                });
                if (point!=path.Guide().end())
                    message+=" guide enters terminal "+std::to_string(path.Section().nodes[side])+
                        " at "+Coordinate(*point);
            }
            if (!selected.blockers.empty()) {
                std::vector<Point> contacts{path.Entry().cell,path.Exit().cell};
                VisitGuideContacts(stations,path.Closed(),[&](Point p){contacts.push_back(p);});
                const auto offset=[&](const NativeContact& c) {
                    int nearest=std::numeric_limits<int>::max();
                    for (auto p : contacts)
                        nearest=std::min(nearest,std::abs(p.x-c.cell.x)+std::abs(p.y-c.cell.y));
                    return nearest;
                };
                const auto& hit=*std::ranges::min_element(selected.blockers,{},offset);
                const auto gap=offset(hit);
                message+=gap ? ", nearest rejected contact with section " : " blocked by section ";
                message+=std::to_string(hit.contour)+" at "+Coordinate(hit.cell);
                if (gap) message+=" ("+std::to_string(gap)+" steps from guide)";
            }
            throw std::runtime_error(message);
        }
        const std::array physical{selected.entry,Across(selected.path.back().next)};
        auto& section=paved.emplace_back(path.Section());
        for (int i=0; i<2; ++i) {
            if (!path.Movable(i)) {
                if (physical[i]!=section.ends[i].socket) throw std::logic_error("displaced fixed path socket");
                const auto* joint=section.ends[i].fixed;
                if (joint && joint->ports.size()>=3 && path.Profile().fit==GuideFit::Natural) {
                    // Trace from this socket into the section until the first turn.
                    CourseStart start;
                    for (std::size_t k=0; k<placed.size()-first && start.singleHeading; ++k) {
                        const auto& piece=placed[i ? placed.size()-1-k : first+k];
                        start.Append(NativeRun(rules.Shape(piece.shape),piece.entry^i).start);
                    }
                    auto run=start.run.heading;
                    run.direction=Point{}-run.direction;
                    arrivals[InterfacePoint(physical[i])]=run;
                }
                continue;
            }
            const auto& tip=i ? placed.back() : placed[first];
            section.ends[i]=PathEnd::AtBoundary(domain,physical[i],rules.Shape(tip.shape),tip.origin);
        }
        for (auto i=first; i<placed.size(); ++i) {
            work.IndexFootprint(placed[i],i);
            if (const int minimum=path.Profile().cellsPerBend) {
                const auto& [a,b]=rules.Shape(placed[i].shape).ports;
                balances[path.Id()]+=RunCells(a.cell,b.cell)-minimum*(a.facing!=(b.facing^2));
            }
        }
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
        for (const auto at : RampWalk(ramp))
            if (CoveredClear(ground,rules,cells,at))
                throw std::runtime_error("cliff covers native ramp course at "+Coordinate(at));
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
            const auto down=Direction[passage->ports.front().seam.facing];
            for (const auto& frame : passage->frames) {
                const auto at=ramp.origin+frame.offset;
                const auto& actual=cells[ground.Index(at)];
                if (actual.tile!=passage->TileAt(frame.offset) || actual.subTile!=frame.subTile || actual.slope!=frame.slope
                    || actual.elevation!=ramp.datum+frame.elevation)
                    throw std::runtime_error("incomplete native tread at "+Coordinate(at));
                if (passage->componentTiles.empty()) {
                    checkEdge(at,at+down);
                    if (frame.elevation+1==passage->ports.back().elevation) checkEdge(at-down,at);
                }
            }
            if (!passage->componentTiles.empty()) {
                // A composite crossing may turn on a horizontal shelf.
                // Check both lanes and every shoulder around reshaped cells.
                std::map<Point,const RampFrame*> frames;
                for (const auto& f : ramp.shape->frames) frames.emplace(ramp.origin+f.offset,&f);
                for (const auto& [at,f] : frames) if (!f->wing)
                    for (const auto step : Direction) {
                        const auto neighbor=frames.find(at+step);
                        if (neighbor!=frames.end() && neighbor->second->terrain!=15) checkEdge(at,at+step);
                    }
            }
        }
        if (!passage || !passage->componentTiles.empty()) {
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
    const int runs=TwiceDirectedArea(course_->edges_);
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
    CurveWaveReport report{wave_.strength,sections.bent,sections.complex};
    // For open arcs only the difference between fixed endpoints has
    // geometric meaning. Record twice the signed area to keep half cells.
    report.guideArea2=TwiceDirectedArea(guide);
    report.runsArea2=runs;
    report.macroArea2=TwiceDirectedArea(course_->edges_);
    return report;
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
        // The area limit on a prescribed water layout is shared across
        // its whole perimeter. Without it, a locked inner shoulder on
        // every bend can displace the entire coastline towards the sea.
        if (water.layout!=WaterLayout::Inland && shoreLength && water.target>0) {
            const auto room=std::max(0,WaterPlan::DraftTolerance(water.target)-std::abs(water.area-water.target));
            wave.areaAllowance=int(room*shore.Edges().size()/shoreLength);
        }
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
    // A terminal has no through interval. Its ordinary end edge fixes
    // the direction of the socket as well as the endpoint vertex.
    // Protect both faces during variation and subsequent spacing.
    std::vector<Point> terminalFaces;
    for (const auto& [key,line] : ground.Curves()) if (key.family==CurveId::Boundary)
        for (const auto& link : line.links) if (!link.arc.Through()) {
            const auto& rim=key.index<guides.size() ? guides[key.index] : water.shores.at(key.index-guides.size());
            const auto& edge=link.arc.Uses(1) ? rim.Edges().front() : rim.Edges().back();
            for (auto p : {edge.high,edge.Low()}) if (ground.Contains(p)) terminalFaces.push_back(p);
        }
    const auto keepTerminals=[&](std::vector<bool>& mask) {
        for (auto p : terminalFaces) mask[ground.Index(p)]=true;
    };
    // A free return can approach the far side of the very same
    // socket. Keep the part of its upper shoulder already present
    // during discretionary shaping. A lower shoulder can still grow.
    // These masks are released before native selection.
    const auto keepLips=[&](std::vector<bool>& mask) {
        for (const auto& [p,z] : ground.fixtures.All().room.upper.Cells())
            if (ground.Contains(p) && ground.Level(p)==z) mask[ground.Index(p)]=true;
    };
    keepTerminals(locked);
    keepLips(locked);
    std::vector<CurveWaveReport> appliedWave;
    // Keep neighboring native approaches available while proposing wave
    // geometry. The reservation follows every adopted working curve.
    // Two adjacent courses can each consume an apron. Avoid pushing a
    // wave across the last intervening walkable cell. This only limits
    // displacement; the original pair can still meet as a divider.
    constexpr int nativeApproach=CliffPortApproach;
    std::vector<int> approaches(static_cast<std::size_t>(ground.Extent())*ground.Extent());
    // Preserve just the scarce starting room during guide variation.
    // This mask never enters native selection, filling or road clearance.
    for (const auto& row : water.compactStarts) for (int x=row.first;x<row.past;++x)
        ++approaches[surface.Index({x,row.y})];
    const auto reserveFace=[&](Point face,int delta) {
        for (int dy=-nativeApproach; dy<=nativeApproach; ++dy) for (int dx=-nativeApproach; dx<=nativeApproach; ++dx) {
            if (std::abs(dx)+std::abs(dy)>nativeApproach) continue;
            const auto at=face+Point{dx,dy};
            if (surface.Contains(at)) approaches[surface.Index(at)]+=delta;
        }
    };
    // Both dry and wet courses need room for the width of a native
    // piece next to reserved ground. Only the actual footprint of the
    // reservation participates in selection and swept-area tests.
    if (!fixed.boundaryClearance.empty())
        for (int y=0;y<surface.Extent();++y) for (int x=0;x<surface.Extent();++x)
            if (fixed.OpenGround(surface.Index({x,y}))) reserveFace({x,y},1);
    const auto reserveApproach=[&](const Contour& contour,int delta) {
        for (const auto& edge : contour.Edges()) for (const auto face : {edge.high,edge.Low()})
            reserveFace(face,delta);
    };
    for (const auto& contour : actual) reserveApproach(contour,1);
    for (const auto& shore : water.shores) reserveApproach(shore,1);
    // A zero-wave draft may spend one shoulder in total. A later landing
    // or opposing turn must measure from the confirmed line as well, even
    // if ShapeRuns has already moved that section. This limit is local to
    // optional guide edits, never to native footprints or walkability.
    std::vector<bool> beyondShoulder;
    if (std::ranges::all_of(styles,[](const CurveWave& style) { return style.strength==0; })) {
        beyondShoulder.assign(approaches.size(),true);
        const auto allowShoulder=[&](const Contour& contour) {
            for (const auto& edge : contour.Edges()) for (const auto face : {edge.high,edge.Low()})
                if (surface.Contains(face)) beyondShoulder[surface.Index(face)]=false;
        };
        for (const auto& contour : guides) allowShoulder(contour);
        for (const auto& shore : water.shores) allowShoulder(shore);
    }
    const auto limitShoulders=[&](std::vector<bool>& cells) {
        for (std::size_t i=0;i<beyondShoulder.size();++i) if (beyondShoulder[i]) cells[i]=true;
    };
    const auto draftCurve=[&](Contour& contour,const std::vector<bool>& protection,std::size_t id) {
        reserveApproach(contour,-1);
        auto lockedForWave=protection;
        lockedForWave.resize(approaches.size());
        for (std::size_t cell=0; cell<approaches.size(); ++cell) if (approaches[cell]) lockedForWave[cell]=true;
        // Removing the line's own halo also removes the opposite wall of
        // a returning arm. Preserve the shared cross section where two
        // distant stations approach within the width of both shoulders.
        // This mask limits wave edits only. Native search sees no mask.
        const auto& edges=contour.Edges();
        std::map<RimEdge,int> stations;
        for (int i=0;i<int(edges.size());++i) stations.emplace(edges[i],i);
        for (const auto& [e,i]:stations) for (bool right : {false,true}) {
            // A return may narrow the high or the low side. The two
            // shoulders can also meet diagonally at a bend. Measure
            // their common section with the same diamond as reserveFace.
            const auto n=Direction[right ? e.outward^2 : e.outward];
            const auto first=right ? e.high : e.Low();
            const Point across{-n.y,n.x};
            for (int shift=1-2*nativeApproach;shift<2*nativeApproach;++shift) {
                auto last=first+Point{across.x*shift,across.y*shift};
                for (int width=1;width+std::abs(shift)<=2*nativeApproach;++width,last=last+n) {
                    const auto other=stations.find({right ? last : last+n,e.outward^2});
                    if (other==stations.end()) continue;
                    int apart=std::abs(other->second-i);
                    if (contour.closed) apart=std::min(apart,int(edges.size())-apart);
                    if (apart>2*(width+std::abs(shift)+nativeApproach))
                        for (int y=std::min(first.y,last.y);y<=std::max(first.y,last.y);++y)
                            for (int x=std::min(first.x,last.x);x<=std::max(first.x,last.x);++x)
                                if (surface.Contains({x,y})) lockedForWave[surface.Index({x,y})]=true;
                    break;
                }
            }
        }
        TerrainCurve curve(id,contour,ProfileFor(contour),styles[id],rules.WaterTile());
        appliedWave.push_back(curve.PrepareCourse(surface,lockedForWave,&wet,
            Variation(contour.Edges().front().high,seed),walking,{fixed.crossings,actual}));
        limitShoulders(lockedForWave);
        if (walking) for (const auto& ramp : plan.ramps) if (ramp.contour==id) {
            const auto offer=[&](Point landing,int side) {
                const auto room=walking->ApproachRoom(ramp.origin+landing);
                if (room.empty()) return;
                ContourEditor editor(surface,contour,lockedForWave,&wet,walking,
                    {fixed.crossings,actual});
                editor.MakeRoom({room,side},CliffPortApproach);
            };
            offer(ramp.shape->upperLanding,BoundaryProfile::RightLayer);
            offer(ramp.shape->lowerLanding,BoundaryProfile::LeftLayer);
        }
        reserveApproach(contour,1);
    };
    for (std::size_t id=0; id<actual.size(); ++id) draftCurve(actual[id],locked,id);
    auto planned=plan.ramps;
    std::vector<FixedBoundaryPiece> through(fixed.through.begin(),fixed.through.end());
    auto shoreStyleLocks=shoreLocks;
    keepTerminals(shoreStyleLocks);
    keepLips(shoreStyleLocks);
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
    keepTerminals(clearanceLocks);
    keepLips(clearanceLocks);
    limitShoulders(clearanceLocks);
    const auto protectCut=[&](const CurveConnection& connection) {
        ProtectCurveCut(surface,actual[connection.contour],connection.cut,clearanceLocks);
    };
    for (const auto& ramp : planned) protectCut(RampConnection(ramp));
    for (const auto& piece : through) protectCut(piece.arc.connection);
    for (const auto& bridge : fixedBridges) for (const auto& bank : bridge.banks) protectCut(bank);
    SpaceFacingCurves(surface,actual,clearanceLocks,wet,styles,walking,{fixed.crossings,actual});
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

TerrainGeneration::NativePaving TerrainGeneration::SolveContours(HeightField& input,const std::vector<Contour>& guides,const CliffRules& rules,
    const RampPlan& plan,std::span<const WaterBridgePlacement> bridges,const TerrainDraft& staged,
    const WaterPlan& water,const CurveRegionValues& wet,int wave,std::uint32_t seed,
    const std::filesystem::path& stages,const PathGraph* paths)
{
    // Native mate footprints only exist inside the paving transaction,
    // after the structural locks and before opening any ordinary arc.
    if (paths) ReserveNativeContacts(input,rules,staged,*paths);
    const HeightField& ground=input;
    const MapDomain domain=ground;
    // Symmetry pairs the structural guides, openings and access roles.
    // Each native course keeps the same local shaping budget as a free
    // map. ShapeRuns accounts for a closed curve's own area and clearance.
    const auto styles=MakePavingWaves(guides.size(),water,wave);
    std::string failure;
    std::ofstream retryLog,timings,curveTimings,passageLog,passageWitnessLog,passageOwnerLog,originDiagStream;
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
        passageLog.exceptions(std::ios::failbit|std::ios::badbit);
        passageLog.open(stages/"native-passage-cuts.tsv");
        passageLog<<"contour\tstart-x\tstart-y\tgoal-x\tgoal-y\twindow\texpansions\tcuts\tcontacts\n";
        char* p1DiagEnv=nullptr; std::size_t p1DiagLen=0;
        const bool verboseP1Diag=_dupenv_s(&p1DiagEnv,&p1DiagLen,"NG_P1_DIAG")==0 && p1DiagEnv!=nullptr;
        if (verboseP1Diag) {
            passageWitnessLog.exceptions(std::ios::failbit|std::ios::badbit);
            passageWitnessLog.open(stages/"native-passage-witnesses.tsv");
            passageWitnessLog<<"witness\tphase\tcontour\twindow\tcandidate\treason\tfrom-x\tfrom-y\tto-x\tto-y\tlost-contacts\tchanged-cells\n";
            passageOwnerLog.exceptions(std::ios::failbit|std::ios::badbit);
            passageOwnerLog.open(stages/"native-passage-owners.tsv");
            passageOwnerLog<<"witness\tkind\tcut-x\tcut-y\tbefore-level\tafter-level\tproposal-changed\tprobe-source\towner-type\towner-contour\towner-piece\tframe-x\tframe-y\tmovable\tevidence\tselected\n";
            originDiagStream.exceptions(std::ios::failbit|std::ios::badbit);
            originDiagStream.open(stages/"passage-origin-diagnostics.tsv");
            originDiagStream<<"row-type\tcontour\tpassage-first\tpassage-last\tarea\tcenter\tfloor\tsites-count\tdeepest-count\tbefore-size\tafter-size\tbefore-comp\tafter-comp\tbefore-witness\tafter-witness\tbefore-split\tafter-split\trejection-kind\twalk-after\tdirect\tshadow\tlevel-change\tunwalked\n";
        }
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
        evidence << "active\tneighbor\tentry\texit\twithdrawn\trestored\toutcome\tdepth\tordinary\tlimit\tsource-edges\tprojected-edges\tcommitted\tpending\tdry-contacts\n";
        for (const auto& edit : exchanges)
            evidence << edit.active << '\t' << edit.neighbor << '\t' << Coordinate(edit.entry) << '\t'
                << Coordinate(edit.exit) << '\t' << edit.withdrawn << '\t' << edit.restored << '\t' << edit.outcome
                << '\t' << edit.depth << '\t' << edit.ordinary << '\t' << edit.limit << '\t' << edit.source
                << '\t' << edit.projected << '\t' << edit.committed << '\t' << edit.pending << '\t' << edit.dryContacts << '\n';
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
        WalkConnectivity walking(ground,wet,fixed,walkingRamps,bridges,&rules);
        candidate.emplace(DraftPavingBoundaries(ground,guides,plan,water,bridges,wet,rules,fixed,shoreLocks,styles,
            seed,walking.Active() ? &walking : nullptr));
        nextPhase("select-native-tiles");
        auto& [draftSurface,actual,ramps,workingBridges,workingWet,appliedWave]=*candidate;
        for (std::size_t id=0;id<actual.size();++id) appliedWave[id].draftArea2=TwiceDirectedArea(actual[id].Edges());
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
            surfaceLocks,joinedWindows,projectedArcs,cornerMerges,walking,exchanges,
            curveTimings.is_open() ? &curveTimings : nullptr,passageLog.is_open() ? &passageLog : nullptr,attempt,
            passageWitnessLog.is_open() ? &passageWitnessLog : nullptr,passageOwnerLog.is_open() ? &passageOwnerLog : nullptr,
            originDiagStream.is_open() ? &originDiagStream : nullptr,stages,paths);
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
            windows.passageWitnessLog=passageWitnessLog.is_open() ? &passageWitnessLog : nullptr;
            windows.passageOwnerLog=passageOwnerLog.is_open() ? &passageOwnerLog : nullptr;
            windows.originDiagLog=originDiagStream.is_open() ? &originDiagStream : nullptr;
        const auto searchWindow=[&](BoundaryWindow window,const BoundaryPlacement& anchor,
            const BoundaryWindowCommit& commit,const BoundaryFrameLookup& remaining) {
            const auto oldPieces=window.Withdrawn();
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
            if (!curve.TryWindow(windows,window,{oldPieces,&anchor,commit,remaining},seed)) return false;
            projectedWindows.emplace_back(anchor.contour,anchor.origin);
            return true;
        };
        FitBoundaryWindows(domain,rules,fixed,actual,placements,seed,searchWindow,&walking);
        for (auto& bridge : workingBridges) for (auto& bank : bridge.banks)
            bank.cut=LocateFixedCurveCut(actual[bank.contour],bank.ports);
        nextPhase("scan-macro-reaches");
        const auto excesses=FindNativeMacroReach(rules,placements,0,false,false,{fixed.junctions,placements});
        if (!excesses.empty()) {
            const auto& excess=excesses.front();
            recordRetry(attempt,"macro-reach-advisory","long native course",excess.contour,excess.center);
            if (!stages.empty()) SaveBlockedMacroReach(stages,excess,domain,rules,fixed,placements);
        }
        if (std::ranges::count_if(ramps,AutomaticVeryWide)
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
            appliedWave[id].finalArea2=TwiceDirectedArea(actual[id].Edges());
            appliedWave[id].minimumMultiplier=source.Edges().empty() ? style.multiplier : minimum;
            appliedWave[id].maximumMultiplier=source.Edges().empty() ? style.multiplier : maximum;
        }
        if (!stages.empty()) {
            auto snapshot=fixed;
            PlaceSolvedBoundaries(domain,rules,placements,snapshot,snapshot.cells);
            SaveMapState(stages/"native-paving.state",domain,snapshot.cells);
            SaveContours(stages/"native-paving-contours.txt",actual);
        }
        nextPhase("select-back-access");
        auto backAccess=walking.SelectBackAccess();
        nextPhase("done");
        if (!stages.empty() && (!bridges.empty() || walking.Active())) {
            std::ofstream evidence(stages/"bridge-walk-checks.tsv");
            walking.Report(evidence,true);
        }
        return {std::move(actual),std::move(placements),std::move(fills),std::move(ramps),std::move(workingBridges),
            std::move(appliedWave),walking.Transfers(),std::move(backAccess)};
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
    auto& [actual,placements,fills,ramps,workingBridges,appliedWave,transfers,backAccess]=paved;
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
    CheckRampLandings(surface,completed.cells,ramps,rules);
    if (!stages.empty() && !solvedWet.empty())
        SaveWaterSurface(stages/"paved-water.tsv",surface,solvedWet,completed.cells);
    return {std::move(completed.cells),std::move(actual),std::move(ramps),std::move(workingBridges),
        std::move(placements),std::move(solvedWet),std::move(beach),std::move(appliedWave),std::move(transfers),
        std::move(backAccess)};
}
}
