#include "ShoreBeach.h"
#include "RampGeometry.h"
#include "../CurveConnections.h"

#include "BoundaryRules.h"
#include "../../MapGenerator/MapGenConnectionAudit.h"
#include <algorithm>
#include <set>
#include <limits>
#include <map>
#include <span>

namespace NewGenerator
{
namespace
{
constexpr int MaximumBeachRun=6;
constexpr int WidthStates=2*MaximumBeachRun;
constexpr int Unreachable=std::numeric_limits<int>::max()/2;

void PlanWidths(std::span<BeachStation> stations,bool closed,std::uint32_t seed)
{
    closed=closed && stations.size()>MaximumBeachRun;
    std::vector<std::array<int,WidthStates>> previous(stations.size());
    std::vector<int> widths(stations.size());
    auto best=Unreachable;
    for (int opening=0; opening<(closed ? WidthStates : 1); ++opening) {
        std::array<int,WidthStates> costs;
        costs.fill(Unreachable);
        if (closed) costs[opening]=0;
        else costs[MaximumBeachRun-1]=costs[WidthStates-1]=0;
        for (std::size_t i=0; i<stations.size(); ++i) {
            const auto& station=stations[i];
            const auto roll=CoordinateHash(station.inner.x,station.inner.y,seed^0x56ae91u);
            const int preference=static_cast<int>(roll%13)-6;
            std::array<int,WidthStates> next;
            next.fill(Unreachable);
            for (int from=0; from<WidthStates; ++from) {
                if (costs[from]==Unreachable) continue;
                for (int width=station.width-1; width<(station.outer ? 2 : 1); ++width) {
                    const bool same=from/MaximumBeachRun==width;
                    const int run=same ? from%MaximumBeachRun+1 : 0;
                    const bool forcedExtension=run==MaximumBeachRun;
                    const int to=width*MaximumBeachRun+std::min(run,MaximumBeachRun-1);
                    const int cost=costs[from]+(width ? preference : -preference)+(same ? 0 : 3)+(forcedExtension ? 32 : 0);
                    if (cost>=next[to]) continue;
                    next[to]=cost;
                    previous[i][to]=from;
                }
            }
            costs=next;
            if (std::ranges::min(costs)==Unreachable) break;
        }
        int tail=closed ? opening : static_cast<int>(std::ranges::min_element(costs)-costs.begin());
        if (costs[tail]>=best) continue;
        best=costs[tail];
        for (std::size_t i=stations.size(); i>0; --i) {
            widths[i-1]=tail/MaximumBeachRun+1;
            tail=previous[i-1][tail];
        }
    }
    for (std::size_t i=0; i<stations.size(); ++i) stations[i].width=widths[i];
}

void PlanBeachCourse(std::span<BeachStation> course,bool closed,std::uint32_t seed)
{
    const auto gap=std::ranges::find(course,0,&BeachStation::width);
    if (closed && gap!=course.end()) std::rotate(course.begin(),gap,course.end());
    auto remaining=std::span(course);
    while (!remaining.empty()) {
        const auto next=std::ranges::find(remaining,0,&BeachStation::width);
        const auto length=static_cast<std::size_t>(next-remaining.begin());
        if (length) PlanWidths(remaining.first(length),closed && length==course.size(),seed);
        if (next==remaining.end()) break;
        remaining=remaining.subspan(length+1);
    }
}

void ShareBendApron(std::vector<BeachStation>& stations,std::span<const Point> normals,bool closed)
{
    std::map<Point,std::size_t> inner;
    std::vector<bool> merged(stations.size());
    for (std::size_t i=0; i<stations.size(); ++i) if (stations[i].width) inner.emplace(stations[i].inner,i);
    for (;;) {
        const auto separates=[](const BeachStation& station) { return !station.width || station.outer.has_value(); };
        const auto separator=std::ranges::find_if(stations,separates);
        const std::size_t start=closed && separator!=stations.end() ? (separator-stations.begin()+1)%stations.size() : 0;
        std::vector<std::size_t> run;
        bool changed=false;
        for (std::size_t step=0; step<stations.size(); ++step) {
            const auto i=(start+step)%stations.size();
            if (merged[i]) continue;
            if (separates(stations[i])) { run.clear(); continue; }
            run.push_back(i);
            if (run.size()<=MaximumBeachRun) continue;
            for (const auto at : run) {
                auto& station=stations[at];
                const auto normal=normals[at];
                const Point tangent{normal.y,-normal.x};
                const auto behind=station.inner-normal;
                for (const auto out : {behind,behind+tangent,behind-tangent}) {
                    const auto other=inner.find(out);
                    if (other==inner.end() || stations[other->second].outer
                        || (out!=behind && normals[other->second]==normal)) continue;
                    // Where the strip turns back, a painted cell can serve
                    // two cross-sections. Give it a single physical owner.
                    station.outer=out;
                    station.width=2;
                    merged[other->second]=true;
                    inner.erase(other);
                    changed=true;
                    break;
                }
                if (changed) break;
            }
            if (changed) break;
        }
        if (!changed) break;
    }
    std::size_t out=0;
    for (std::size_t i=0; i<stations.size(); ++i) if (!merged[i]) stations[out++]=stations[i];
    stations.resize(out);
}
}

void ReserveNativeApron(const MapDomain& domain,const CliffShape& shape,Point origin,int datum,
    std::span<const MapCell> cells,std::vector<bool>& reserved)
{
    if (!ProfileFor(shape.family).needsFlatApron) return;
    const auto hold=[&](Point p) {
        if (domain.Contains(p)) reserved[domain.Index(p)]=true;
    };
    for (const auto offset : shape.beach.minimum) hold(origin+offset);
    for (const auto& frame : shape.frames) {
        const auto face=origin+frame.offset;
        if (!domain.Contains(face)) continue;
        for (int dx=-1; dx<=1; ++dx) for (int dy=-1; dy<=1; ++dy) {
            const auto p=face+Point{dx,dy};
            if (!domain.Contains(p)) continue;
            const auto& c=cells[domain.Index(p)];
            if (!c.tile && c.elevation==datum+frame.elevation) hold(p);
        }
    }
}

void ReserveNativeAprons(const MapDomain& domain,const CliffRules& rules,
    const PavingPlan& paving,std::span<const MapCell> cells,std::vector<bool>& reserved)
{
    const auto hold=[&](Point p) {
        if (domain.Contains(p)) reserved[domain.Index(p)]=true;
    };
    // The beach paint may omit the corner between two dry shore faces.
    // The native apron still owns that same-level ground, even on maps
    // without roads where no paving reservations were requested.
    for (const auto& piece : paving.placements)
        ReserveNativeApron(domain,rules.Shape(piece.shape),piece.origin,piece.datum,cells,reserved);
    for (const auto& bank : paving.beach) {
        hold(bank.inner);
        if (bank.outer && bank.width==2) hold(*bank.outer);
    }
}

// The first row belongs to the actual shore. Choose the optional width
// once, when the road surface and the bridge substrate are both known.
// Removing a second row after the DP could join two otherwise short runs.
void FinishBeachWidths(const MapDomain& domain,const CliffRules& rules,
    PavingPlan& paving,std::span<MapCell> cells,std::uint32_t seed)
{
    std::span<BeachStation> remaining=paving.beach;
    while (!remaining.empty()) {
        const auto id=remaining.front().contour;
        const auto next=std::ranges::find_if(remaining,[&](const auto& s){return s.contour!=id;});
        auto course=remaining.first(next-remaining.begin());
        for (auto& station : course) if (station.outer) {
            const auto& cell=cells[domain.Index(*station.outer)];
            if (cell.tile==rules.BeachTile()) station.width=2;
            else if (cell.tile || cell.slope || cell.overlay!=255) {
                station.outer.reset();
                station.width=1;
            }
        }
        PlanBeachCourse(course,paving.contours.at(id).closed,seed);
        for (const auto& station : course) if (station.width==2)
            cells[domain.Index(station.outer.value())].tile=rules.BeachTile();
        remaining=remaining.subspan(course.size());
    }
}

// A sand cell is visible on its own plane. During placement the only
// available heights are actual fixed and native subframes. The final
// pass reads the closed, materialized surface instead.
static bool HiddenBeach(const MapDomain& map,Point at,int level,const auto& height)
{
    return MapGenConnections::TerrainViewBlocked({at.x,at.y},level,[&](const auto& next) {
        const Point p{next.first,next.second};
        return map.Contains(p) ? height(p) : -1;
    });
}

static bool BehindNativeFace(const MapDomain& map,const TerrainDraft& fixed,Point at,int level,
    const BoundaryFrameLookup& frames,int datum)
{
    return HiddenBeach(map,at,level,[&](Point p) -> int {
        const auto i=map.Index(p);
        if (fixed.keyFrames[i]) return fixed.cells[i].elevation;
        if (!frames) return -1;
        const auto claim=frames(p);
        if (!claim.frame) return -1;
        return (claim.settled ? claim.settled->low : datum)+claim.frame->elevation;
    });
}

bool BlocksPathContact(const MapDomain& ground,const TerrainDraft& fixed,Point at,int level,
    const BoundaryFrameLookup& frames)
{
    const auto i=ground.Index(at);
    if (!fixed.excludesApron.empty() && fixed.excludesApron[i]==TerrainDraft::ApronConflict::Face) return false;
    for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy) {
        const auto q=at+Point{dx,dy};
        if (!ground.Contains(q)) continue;
        const auto other=frames(q);
        if (!other.frame || !other.settled || !ProfileFor(*other.settled).needsFlatApron) continue;
        if (MapGenConnections::RoadNeedsShoreSetback(level,other.settled->low+other.frame->elevation,true))
            return !BehindNativeFace(ground,fixed,at,level,frames,level);
    }
    return false;
}

void ReserveShoreContacts(const MapDomain& ground,const CliffRules& rules,
    const PavingPlan& paving,std::span<const MapCell> cells,TerrainDraft& fixed)
{
    if (fixed.excludesApron.empty()) fixed.excludesApron.resize(cells.size());
    for (const auto& piece : paving.placements) {
        if (!ProfileFor(paving.contours[piece.contour]).needsFlatApron) continue;
        for (const auto& frame : rules.Shape(piece.shape).frames) {
            const auto face=piece.origin+frame.offset;
            if (!ground.Contains(face)) continue;
            for (int dx=-1; dx<=1; ++dx) for (int dy=-1; dy<=1; ++dy) {
                const auto at=face+Point{dx,dy};
                if (!ground.Contains(at)) continue;
                const auto i=ground.Index(at);
                if (fixed.keyFrames[i] || cells[i].tile) continue;
                if (fixed.excludesApron[i]==TerrainDraft::ApronConflict::Face) continue;
                if (!MapGenConnections::RoadNeedsShoreSetback(cells[i].elevation,piece.datum+frame.elevation,true)) continue;
                if (!HiddenBeach(ground,at,cells[i].elevation,[&](Point p){return cells[ground.Index(p)].elevation;}))
                    fixed.excludesApron[i]=TerrainDraft::ApronConflict::Attached;
            }
        }
    }
}

// Back-facing caps can be above their socket's own water datum.
static bool TerminatesBank(const TerrainDraft& draft,Point face,Point at)
{
    for (const auto& joint : draft.junctions) for (const auto& socket : joint.shape->sockets) {
        if (!ProfileFor(socket.family).needsFlatApron) continue;
        const auto port=At(socket.port,joint.origin);
        if (port.cell==at && Across(port).cell==face) return true;
    }
    return false;
}

bool HasFlatApron(const MapDomain& ground,const CliffRules& rules,const TerrainDraft& draft,Point at,int level,
    const CliffFrame& frame,const BoundaryFrameLookup& frames)
{
    for (int dy=-FlatApronReach; dy<=FlatApronReach; ++dy) for (int dx=-FlatApronReach; dx<=FlatApronReach; ++dx) {
        const Point near=at+Point{dx,dy};
        if (!ground.Contains(near)) continue;
        const auto index=ground.Index(near);
        if (!draft.keyFrames[index]) continue;
        // The fixed boundary owns the whole tread, but a road frame
        // on that tread still needs its native eight-neighbour setback.
        // Test the visible road on its own plane, including flat turns.
        const auto& cell=draft.cells[index];
        if (cell.tile && draft.boundaryFrames[index] && rules.DecodeTrailComponent(cell.tile)
            && MapGenConnections::RoadNeedsShoreSetback(cell.elevation,level,false)
            && !BehindNativeFace(ground,draft,near,cell.elevation,frames,level-frame.elevation)) return false;
        if (BehindNativeFace(ground,draft,near,level,frames,level-frame.elevation)) continue;
        if (draft.supportsShoreApron[index]) {
            // A flat crossing carries the bank. A junction only terminates
            // it at the declared face, never at the rest of the cliff.
            if (draft.walkableFrames[index] || WetShoreFrame(frame) || std::abs(dx)+std::abs(dy)!=1) continue;
            if (!TerminatesBank(draft,at,near)) return false;
            continue;
        }
        if (!cell.tile) continue;
        // A wet face meeting a compatible low frame has no exposed land
        // seam. The attached sand cannot occupy either of those frames.
        if (WetShoreFrame(frame) && cell.elevation==level && !cell.slope) {
            const auto* piece=ground.fixtures.All().MountAt(near);
            if (!draft.boundaryFrames[index] && piece) {
                if (piece->onWater && cell.elevation==level) continue;
            } else if (rules.MatchesLowFace(cell.tile,cell.subTile,true)) continue;
        }
        // A fixed ground image occupies the apron on its own plane,
        // including corner contact (MapGenConnections::RoadNeedsShoreSetback).
        if (!draft.boundaryFrames[index] && cell.elevation==level) return false;
        if (cell.slope && cell.tile==rules.TreadTile(cell.slope) && cell.elevation==level) return false;
        if (std::abs(dx)+std::abs(dy)!=1) continue;
        const int facing=dx==1 ? 3 : dx==-1 ? 1 : dy==1 ? 0 : 2;
        const auto [a,b]=RampEdge(cell.elevation,cell.slope,facing);
        if (std::min(a,b)<=level && std::max(a,b)>=level) return false;
    }
    return true;
}

// A road can step one cell away from the bank when the landing
// and its turn still fit on that side. A retained cliff or a fixed
// mouth backing the turn removes that freedom. Inspect only the
// actual frames, without attributing material to a planning guide.
static bool RoomBehindRoad(const MapDomain& ground,const TerrainDraft& fixed,
    Point station,Point away,const BoundaryFrameLookup& settled)
{
    const auto center=station+away;
    for (int y=-FlatApronReach;y<=FlatApronReach;++y)
        for (int x=-FlatApronReach;x<=FlatApronReach;++x) {
            const auto at=center+Point{x,y};
            if (!ground.Contains(at) || fixed.keyFrames[ground.Index(at)] ||
                (settled && settled(at).frame)) return false;
        }
    return true;
}

// Invoked on a concrete placed prefix. A margin may be shared by
// compatible native frames. Conflict reports the actual blocking
// frame so a withdrawal can release both the owner and its margin.
FrameAttachment AttachNativeFrame(const MapDomain& ground,const CliffRules& rules,const TerrainDraft& fixed,
    const BoundaryProfile& profile,const CliffShape& shape,Point origin,int datum,const BoundaryFrameLookup& settled,
    std::set<Point>* competing)
{
    FrameAttachment result;
    // A reserved plot must remain buildable after ReserveNativeAprons.
    // Its clearance applies to the native first row and the unpainted
    // corners too. These checks use only the candidate's actual offsets.
    if (!fixed.boundaryClearance.empty() && profile.needsFlatApron)
        for (const auto offset:shape.beach.minimum) {
            const auto p=origin+offset;
            if (ground.Contains(p) && fixed.OpenGround(ground.Index(p))) return {p};
        }
    for (const auto& frame : shape.frames) {
        const auto at=origin+frame.offset;
        if (!ground.Contains(at)) continue;
        const bool dry=profile.needsFlatApron && !WetShoreFrame(frame);
        if (profile.needsFlatApron) {
            if (!HasFlatApron(ground,rules,fixed,at,datum+frame.elevation,frame,settled)) return {at};
            // Apply the same exposed corner setback that will be
            // attached to this shore before the road is paved. Free
            // shoulders and direct bridge landings can still yield.
            if (!fixed.excludesApron.empty() || !fixed.boundaryClearance.empty())
            for (int dy=-1; dy<=1; ++dy) for (int dx=-1; dx<=1; ++dx) {
                const auto p=at+Point{dx,dy};
                if (!ground.Contains(p)) continue;
                if (fixed.OpenGround(ground.Index(p))) return {p};
                if (fixed.excludesApron.empty()) continue;
                const auto contact=fixed.excludesApron[ground.Index(p)];
                const bool face=dry && std::abs(dx)+std::abs(dy)==1;
                // A diagonal mouth can need a cell outside the nominal
                // path strip as well. Its actual mandatory contact has
                // the same corner rule as the rest of the mouth.
                if ((face || contact!=TerrainDraft::ApronConflict::Face)
                    && ground.fixtures.Obstacles().RequiresFrame(p)
                    && !BehindNativeFace(ground,fixed,p,datum+frame.elevation,settled,datum)) return {p};
                if (contact!=TerrainDraft::ApronConflict::FaceOrCorner &&
                    contact!=TerrainDraft::ApronConflict::Flexible && !face) continue;
                if (contact!=TerrainDraft::ApronConflict::None) {
                    if (contact==TerrainDraft::ApronConflict::FaceOrCorner &&
                        !BehindNativeFace(ground,fixed,p,datum+frame.elevation,settled,datum) &&
                        !RoomBehindRoad(ground,fixed,p,{dx,dy},settled)) return {p};
                    result.competes=true;
                    if (competing) competing->insert(p);
                }
            }
            if (!profile.NeedsFreeApron(shape,frame)) continue;
        }
        for (const auto delta : Direction) {
            const auto peer=at+delta;
            if (!ground.Contains(peer)) continue;
            const auto other=settled(peer);
            if (!other.frame || !other.shape) continue;
            const auto& adjoining=ProfileFor(other.shape->family);
            if (!profile.CheckDryGapWith(adjoining)) continue;
            if (dry) {
                if (!BehindNativeFace(ground,fixed,peer,datum+frame.elevation,settled,datum)) {
                    result.conflict=peer;
                    result.dryContacts.emplace_back(at,peer);
                }
            } else if (adjoining.NeedsFreeApron(*other.shape,*other.frame)) {
                const int level=(other.settled ? other.settled->low : datum)+other.frame->elevation;
                const auto withCurrent=[&](Point p) {
                    const auto part=std::ranges::find(shape.frames,p-origin,&CliffFrame::offset);
                    return part==shape.frames.end() ? settled(p) : BoundaryFrameClaim{&*part};
                };
                if (!BehindNativeFace(ground,fixed,at,level,withCurrent,datum)) {
                    result.conflict=peer;
                    result.dryContacts.emplace_back(peer,at);
                }
            }
        }
    }
    return result;
}

void BeachFootprint::Include(const CliffShape& shape,Point origin,int datum)
{
    if (shape.beach.minimum.empty()) return;
    Point first{},last{};
    const auto include=[&](Point at) {
        first={std::min(first.x,at.x),std::min(first.y,at.y)};
        last={std::max(last.x,at.x),std::max(last.y,at.y)};
    };
    for (const auto& frame : shape.frames) include(frame.offset);
    for (const auto offset : shape.beach.minimum) required_.emplace(origin+offset,datum);
    for (const auto& offsets : {shape.beach.minimum,shape.beach.extension}) for (const auto offset : offsets) {
        include(offset);
        allowed_.insert(origin+offset);
    }
    for (int y=first.y; y<=last.y; ++y) for (int x=first.x; x<=last.x; ++x) {
        const Point at{x,y};
        if (std::ranges::find(shape.beach.minimum,at)!=shape.beach.minimum.end()
            || std::ranges::any_of(shape.frames,[&](const CliffFrame& frame) {
                const auto offset=at-frame.offset;
                return std::abs(offset.x)<=2 && std::abs(offset.y)<=2;
            })) area_.insert(origin+at);
    }
}

bool BeachFootprint::Meets(const MapDomain& map,const TerrainDraft& fixed,const BoundaryFrameLookup& frames,
    const ProjectedArc& replacement,int datum) const
{
    const auto& [edges,changed]=replacement;
    const auto wet=[&](Point p) {
        if (const auto side=changed.find(p); side!=changed.end()) return side->second==BoundaryProfile::LeftLayer;
        return std::ranges::any_of(edges,[&](const RimEdge& edge) { return edge.Low()==p; });
    };
    const auto dry=[](const BoundaryFrameClaim& other) {
        return other.frame && other.shape && ProfileFor(other.shape->family).needsFlatApron
            && !WetShoreFrame(*other.frame) && !other.frame->slope;
    };
    for (const auto& [at,level] : required_) {
        if (!map.Contains(at)) return false;
        if (BehindNativeFace(map,fixed,at,level,frames,datum)) continue;
        const auto other=frames(at);
        if (other.frame) {
            if (!dry(other) || (other.settled ? other.settled->low : datum)+other.frame->elevation!=level) return false;
        } else if (wet(at) || fixed.keyFrames[map.Index(at)] || map.fixtures.Obstacles().RequiresFrame(at)) return false;
    }
    // A decorative replacement may not erase an exposed first row
    // just because its own maximum has a notch there.
    for (const auto at : area_) {
        if (!map.Contains(at) || allowed_.contains(at) || frames(at).frame || wet(at)) continue;
        for (const auto d : Direction) if (map.Contains(at+d)) {
            const auto other=frames(at+d);
            if (dry(other) && other.shape->beach.minimum.empty() &&
                !BehindNativeFace(map,fixed,at,(other.settled ? other.settled->low : datum)+other.frame->elevation,
                    frames,datum)) return false;
        }
    }
    return true;
}

std::vector<BeachStation> PaintShoreBeach(const HeightField& ground,const CliffRules& rules,
    const std::vector<Contour>& contours,const std::vector<BoundaryPlacement>& placements,
    std::span<const WaterBridgePlacement> bridges,TerrainDraft& draft,std::uint32_t seed)
{
    std::vector<BeachStation> result;
    if (!rules.BeachTile() || (placements.empty() && bridges.empty())) return result;
    std::vector<bool> bridgeLandings(draft.cells.size());
    for (const auto& bridge : bridges) for (const auto& bank : bridge.landings) for (const auto at : bank)
        bridgeLandings[ground.Index(at)]=true;
    const auto flatGround=[&](Point at,int datum) {
        if (!ground.Contains(at)) return false;
        const auto index=ground.Index(at);
        const auto& cell=draft.cells[index];
        return !cell.tile && !cell.slope && cell.elevation==datum && !draft.keyFrames[index]
            && !HiddenBeach(ground,at,datum,[&](Point p){return draft.cells[ground.Index(p)].elevation;});
    };
    const auto available=[&](Point at,int datum) {
        if (!flatGround(at,datum) || ground.fixtures.Obstacles().RequiresFrame(at)) return false;
        const auto index=ground.Index(at);
        if (draft.OpenGround(index)) return false;
        return !draft.clearLandings[index] || bridgeLandings[index] ||
            (!draft.excludesApron.empty() && draft.excludesApron[index]==TerrainDraft::ApronConflict::Flexible);
    };
    const auto hasBeach=[&](Point at) {
        return ground.Contains(at) && draft.cells[ground.Index(at)].tile==rules.BeachTile();
    };
    const auto paint=[&](Point at) { draft.cells[ground.Index(at)].tile=rules.BeachTile(); };
    BeachFootprint margins;
    std::vector<bool> requiredFirst(draft.cells.size());
    // Only the exposed face of an actual bank creates the first row.
    // An ordinary guide can still move. Flat sand itself is walkable.
    const auto firstLayer=[&](Point at,int datum) {
        if (flatGround(at,datum)) paint(at);
        if (hasBeach(at)) requiredFirst[ground.Index(at)]=true;
    };
    std::vector<bool> wetShore(draft.cells.size());
    std::vector<std::size_t> dryShore(draft.cells.size(),contours.size());
    std::vector<std::pair<Point,std::size_t>> ordinaryLandFaces;
    for (const auto& piece : placements) {
        if (!ProfileFor(contours[piece.contour]).needsFlatApron) continue;
        const auto& shape=rules.Shape(piece.shape);
        for (const auto& frame : shape.frames) {
            const auto at=piece.origin+frame.offset;
            if (!ground.Contains(at)) continue;
            const auto index=ground.Index(at);
            if (WetShoreFrame(frame)) wetShore[index]=true;
            else {
                dryShore[index]=piece.contour;
                if (shape.beach.minimum.empty()) ordinaryLandFaces.emplace_back(at,piece.contour);
            }
        }
    }
    for (const auto& bridge : bridges) for (std::size_t i=0; i<bridge.banks.size(); ++i) {
        const int depth=i ? 3 : 0;
        const auto id=bridge.banks[i].contour;
        for (int lane=0; lane<2; ++lane) {
            const auto dry=bridge.origin+bridge.shape->Offset(lane,depth);
            dryShore[ground.Index(dry)]=id;
            wetShore[ground.Index(bridge.origin+bridge.shape->Offset(lane,i ? 2 : 1))]=true;
            const auto landing=bridge.landings[i][lane];
            firstLayer(landing,bridge.datum);
        }
    }
    for (const auto& piece : placements) {
        if (!ProfileFor(contours[piece.contour]).needsFlatApron) continue;
        const auto& shape=rules.Shape(piece.shape);
        if (shape.beach.minimum.empty()) continue;
        for (const auto offset : shape.beach.minimum) {
            const auto at=piece.origin+offset;
            firstLayer(at,piece.datum);
        }
        std::vector<Point> options;
        for (const auto offset : shape.beach.extension) {
            const auto at=piece.origin+offset;
            if (available(at,piece.datum)) options.push_back(at);
        }
        margins.Include(shape,piece.origin,piece.datum);
        const auto rank=[&](Point at) { return CoordinateHash(at.x,at.y,seed^0x62656163u); };
        std::ranges::stable_sort(options,{},rank);
        const auto extra=rank(piece.origin)%(shape.beach.extension.size()+1);
        for (std::size_t i=0; i<extra; ++i) {
            const auto next=std::ranges::find_if(options,[&](Point at) {
                return std::ranges::any_of(Direction,[&](Point step) { return hasBeach(at+step); });
            });
            if (next==options.end()) break;
            paint(*next);
            options.erase(next);
        }
    }
    // Mark the available first row before matching the outer row.
    for (const auto& [face,id] : ordinaryLandFaces) for (const auto step : Direction) {
        const auto at=face+step;
        if (!ground.Contains(at)) continue;
        const auto index=ground.Index(at);
        const auto& cell=draft.cells[index];
        const int datum=contours[id].low;
        if (wetShore[index] || cell.tile==rules.WaterTile()
            || (draft.keyFrames[index] && TerminatesBank(draft,face,at))) continue;
        if (dryShore[index]!=contours.size() && cell.elevation==datum && !cell.slope) continue;
        if (!margins.Outside(at)) firstLayer(at,datum);
    }
    for (const auto& piece : placements) {
        if (!ProfileFor(contours[piece.contour]).needsFlatApron) continue;
        const auto& shape=rules.Shape(piece.shape);
        if (!shape.beach.minimum.empty()) continue;
        for (const auto& frame : shape.frames) {
            const auto at=piece.origin+frame.offset;
            if (!ground.Contains(at)) continue;
            for (int dy=-1; dy<=1; ++dy) for (int dx=-1; dx<=1; ++dx) {
                const auto near=at+Point{dx,dy};
                if (available(near,piece.datum) && !margins.Contains(near)) paint(near);
            }
        }
    }
    struct Course {
        std::vector<BeachStation> stations;
        std::vector<Point> normals;
    };
    // A native point or the map edge can interrupt the actual green strip
    // even when the shore curve continues across it.
    std::vector<int> apronComponent(draft.cells.size(),-1);
    int component=0;
    std::vector<Point> apronQueue;
    for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
        const Point start{x,y};
        const auto index=ground.Index(start);
        if (draft.cells[index].tile!=rules.BeachTile() || apronComponent[index]>=0) continue;
        apronComponent[index]=component;
        apronQueue.assign(1,start);
        for (std::size_t i=0; i<apronQueue.size(); ++i) for (const auto step : Direction) {
            const auto at=apronQueue[i]+step;
            if (!ground.Contains(at)) continue;
            const auto next=ground.Index(at);
            if (draft.cells[next].tile!=rules.BeachTile() || apronComponent[next]>=0) continue;
            apronComponent[next]=component;
            apronQueue.push_back(at);
        }
        ++component;
    }
    std::vector<Course> courses(contours.size());
    std::vector<bool> innerUsed(draft.cells.size());
    for (std::size_t id=0; id<contours.size(); ++id) {
        const auto& contour=contours[id];
        if (!ProfileFor(contour).needsFlatApron) continue;
        auto& [course,normals]=courses[id];
        for (const auto& edge : contour.Edges()) {
            const auto normal=Direction[edge.outward];
            auto inner=edge.high;
            while (ground.Contains(inner) && dryShore[ground.Index(inner)]==id) inner=inner-normal;
            if (!hasBeach(inner) || (margins.Contains(inner) && !bridgeLandings[ground.Index(inner)])) {
                if (course.empty() || course.back().width) {
                    course.push_back({id,inner,{},0});
                    normals.push_back(normal);
                }
                continue;
            }
            const auto index=ground.Index(inner);
            if (innerUsed[index]) continue;
            if (!course.empty() && course.back().width && apronComponent[index]!=apronComponent[ground.Index(course.back().inner)]) {
                course.push_back({id,inner,{},0});
                normals.push_back(normal);
            }
            innerUsed[index]=true;
            course.push_back({id,inner,{},1});
            normals.push_back(normal);
        }
        if (contour.closed && !course.empty() && course.front().width && course.back().width
            && apronComponent[ground.Index(course.front().inner)]!=apronComponent[ground.Index(course.back().inner)]) {
            course.push_back({id,course.back().inner,{},0});
            normals.push_back({});
        }
    }
    struct OuterChoices { BeachStation* station; std::vector<Point> cells; };
    std::vector<OuterChoices> choices;
    for (std::size_t id=0; id<contours.size(); ++id) {
        const auto& contour=contours[id];
        auto& [course,normals]=courses[id];
        for (std::size_t i=0; i<course.size(); ++i) {
            auto& station=course[i];
            if (!station.width) continue;
            const auto inner=station.inner, normal=normals[i];
            const Point tangent{normal.y,-normal.x};
            auto& options=choices.emplace_back(OuterChoices{&station,{}}).cells;
            for (const auto candidate : {inner-normal,inner-normal+tangent,inner-normal-tangent}) {
                if (bridgeLandings[ground.Index(inner)] && candidate!=inner-normal) continue;
                if (!ground.Contains(candidate)) continue;
                const auto index=ground.Index(candidate);
                if (innerUsed[index] || requiredFirst[index] || margins.Contains(candidate)) continue;
                const auto& cell=draft.cells[index];
                const bool apron=cell.tile==rules.BeachTile() && cell.elevation==contour.low
                    && !draft.keyFrames[index] && !draft.clearLandings[index];
                if (apron || available(candidate,contour.low)) options.push_back(candidate);
            }
        }
    }
    // Outer cells can be reached from both sides of a bend. Match them
    // jointly so one discretionary station cannot strand another.
    std::vector<std::size_t> owner(draft.cells.size(),choices.size()), seen(owner.size(),choices.size());
    const auto assign=[&](const auto& self,std::size_t station,std::size_t pass) -> bool {
        for (const auto at : choices[station].cells) {
            const auto index=ground.Index(at);
            if (seen[index]==pass) continue;
            seen[index]=pass;
            if (owner[index]!=choices.size() && !self(self,owner[index],pass)) continue;
            owner[index]=station;
            choices[station].station->outer=at;
            return true;
        }
        return false;
    };
    for (std::size_t i=0; i<choices.size(); ++i) assign(assign,i,i);
    for (std::size_t id=0; id<contours.size(); ++id) {
        const auto& contour=contours[id];
        auto& course=courses[id].stations;
        ShareBendApron(course,courses[id].normals,contour.closed);
        result.insert(result.end(),course.begin(),course.end());
    }
    // Match the optional second row now, but keep those cells out of
    // the committed footprint until the other native curves are in place.
    for (const auto& station : result) if (station.outer) {
        const auto index=ground.Index(*station.outer);
        if (!requiredFirst[index]) draft.cells[index].tile=0;
    }
    return result;
}
}
