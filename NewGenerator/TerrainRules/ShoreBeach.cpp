#include "ShoreBeach.h"
#include "RampGeometry.h"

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

std::optional<Point> PlanWidths(std::span<BeachStation> stations,bool closed,std::uint32_t seed)
{
    closed=closed && stations.size()>MaximumBeachRun;
    std::vector<std::array<int,WidthStates>> previous(stations.size());
    std::vector<int> widths(stations.size());
    auto best=Unreachable;
    std::size_t reachable=0;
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
                    const bool forcedExtension=run==MaximumBeachRun && !width && !station.outer;
                    if (run==MaximumBeachRun && !forcedExtension) continue;
                    const int to=width*MaximumBeachRun+std::min(run,MaximumBeachRun-1);
                    const int cost=costs[from]+(width ? preference : -preference)+(same ? 0 : 3)+(forcedExtension ? 32 : 0);
                    if (cost>=next[to]) continue;
                    next[to]=cost;
                    previous[i][to]=from;
                }
            }
            costs=next;
            if (std::ranges::min(costs)==Unreachable) break;
            reachable=std::max(reachable,i+1);
        }
        int tail=closed ? opening : static_cast<int>(std::ranges::min_element(costs)-costs.begin());
        if (costs[tail]>=best) continue;
        best=costs[tail];
        for (std::size_t i=stations.size(); i>0; --i) {
            widths[i-1]=tail/MaximumBeachRun+1;
            tail=previous[i-1][tail];
        }
    }
    if (best==Unreachable) return stations[reachable%stations.size()].inner;
    for (std::size_t i=0; i<stations.size(); ++i) stations[i].width=widths[i];
    return {};
}

std::optional<Point> PlanBeachCourse(std::vector<BeachStation>& course,bool closed,std::uint32_t seed)
{
    const auto gap=std::ranges::find(course,0,&BeachStation::width);
    if (closed && gap!=course.end()) std::rotate(course.begin(),gap,course.end());
    auto remaining=std::span(course);
    while (!remaining.empty()) {
        const auto next=std::ranges::find(remaining,0,&BeachStation::width);
        const auto length=static_cast<std::size_t>(next-remaining.begin());
        if (length) if (const auto blocked=PlanWidths(remaining.first(length),closed && length==course.size(),seed)) return blocked;
        if (next==remaining.end()) break;
        remaining=remaining.subspan(length+1);
    }
    return {};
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

// After fill the real shore owns its corners, including where an
// open terminal had several choices. Keep direct bridge contacts.
std::vector<std::size_t> ReserveShoreContacts(const MapDomain& ground,const CliffRules& rules,
    const PavingPlan& paving,std::span<const MapCell> cells,TerrainDraft& fixed)
{
    std::vector<std::size_t> margins;
    for (const auto& piece : paving.placements) {
        if (!ProfileFor(paving.contours[piece.contour]).needsFlatApron) continue;
        for (const auto& frame : rules.Shape(piece.shape).frames) {
            const auto face=piece.origin+frame.offset;
            if (!ground.Contains(face)) continue;
            for (int dx=-1; dx<=1; ++dx) for (int dy=-1; dy<=1; ++dy) {
                const auto at=face+Point{dx,dy};
                if (!ground.Contains(at)) continue;
                const auto i=ground.Index(at);
                if (fixed.clearLandings[i] || fixed.keyFrames[i] || cells[i].tile) continue;
                if (!fixed.excludesApron.empty() && fixed.excludesApron[i]==TerrainDraft::ApronConflict::Face) continue;
                if (!MapGenConnections::RoadNeedsShoreSetback(cells[i].elevation,piece.datum+frame.elevation,true)) continue;
                fixed.clearLandings[i]=true;
                margins.push_back(i);
            }
        }
    }
    return margins;
}

bool HasFlatApron(const MapDomain& ground,const CliffRules& rules,const TerrainDraft& draft,Point at,int level,
    const CliffFrame& frame)
{
    for (int dy=-1; dy<=1; ++dy) for (int dx=-1; dx<=1; ++dx) {
        const Point near=at+Point{dx,dy};
        if (!ground.Contains(near)) continue;
        const auto index=ground.Index(near);
        if (!draft.excludesApron.empty()) {
            // A direct landing only competes with the first sand cell
            // on an exposed land face. A wet frame has no such apron.
            const auto claim=draft.excludesApron[index];
            if (claim==TerrainDraft::ApronConflict::FaceOrCorner
                || (claim==TerrainDraft::ApronConflict::Face && !WetShoreFrame(frame) && std::abs(dx)+std::abs(dy)==1)) return false;
        }
        if (!draft.keyFrames[index]) continue;
        if (draft.supportsShoreApron[index]) continue;
        const auto& cell=draft.cells[index];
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

std::vector<Point> NativeBeachArea(const CliffShape& shape)
{
    Point first{},last{};
    const auto include=[&](Point at) {
        first={std::min(first.x,at.x),std::min(first.y,at.y)};
        last={std::max(last.x,at.x),std::max(last.y,at.y)};
    };
    for (const auto& frame : shape.frames) include(frame.offset);
    for (const auto offset : shape.beach.minimum) include(offset);
    for (const auto offset : shape.beach.extension) include(offset);
    std::vector<Point> area;
    for (int y=first.y; y<=last.y; ++y) for (int x=first.x; x<=last.x; ++x) {
        const Point at{x,y};
        if (std::ranges::find(shape.beach.minimum,at)!=shape.beach.minimum.end()
            || std::ranges::any_of(shape.frames,[&](const CliffFrame& frame) {
                const auto offset=at-frame.offset;
                return std::abs(offset.x)<=2 && std::abs(offset.y)<=2;
            })) area.push_back(at);
    }
    return area;
}

bool NativeBeachAllows(const CliffShape& shape,Point offset)
{
    return std::ranges::find(shape.beach.minimum,offset)!=shape.beach.minimum.end()
        || std::ranges::find(shape.beach.extension,offset)!=shape.beach.extension.end();
}

ShoreBeachPlan PaintShoreBeach(const HeightField& ground,const CliffRules& rules,
    const std::vector<Contour>& contours,const std::vector<BoundaryPlacement>& placements,
    std::span<const WaterBridgePlacement> bridges,TerrainDraft& draft,std::uint32_t seed)
{
    ShoreBeachPlan result;
    if (!rules.BeachTile() || (placements.empty() && bridges.empty())) return result;
    std::vector<bool> bridgeLandings(draft.cells.size());
    for (const auto& bridge : bridges) for (const auto& bank : bridge.landings) for (const auto at : bank)
        bridgeLandings[ground.Index(at)]=true;
    const auto flatGround=[&](Point at,int datum) {
        if (!ground.Contains(at)) return false;
        const auto index=ground.Index(at);
        const auto& cell=draft.cells[index];
        return !cell.tile && !cell.slope && cell.elevation==datum && !draft.keyFrames[index];
    };
    const auto available=[&](Point at,int datum) {
        if (!flatGround(at,datum)) return false;
        const auto index=ground.Index(at);
        return !draft.clearLandings[index] || bridgeLandings[index] ||
            (!draft.excludesApron.empty() && draft.excludesApron[index]==TerrainDraft::ApronConflict::Flexible);
    };
    const auto hasBeach=[&](Point at) {
        return ground.Contains(at) && draft.cells[ground.Index(at)].tile==rules.BeachTile();
    };
    const auto paint=[&](Point at) { draft.cells[ground.Index(at)].tile=rules.BeachTile(); };
    std::vector<bool> nativeApron(draft.cells.size());
    std::vector<bool> nativeApronAllowed(draft.cells.size());
    std::vector<bool> requiredFirst(draft.cells.size());
    const auto requireFirstLayer=[&](Point at,int datum,std::size_t contour,bool free,bool allowed=true) {
        const auto alreadyCovered=[&] {
            if (!hasBeach(at)) return false;
            const auto& cell=draft.cells[ground.Index(at)];
            return cell.elevation==datum && !cell.slope;
        };
        if (!allowed || (!free && !alreadyCovered())) {
            result.blockedContour=contour;
            result.blockedAt=at;
            return false;
        }
        paint(at);
        requiredFirst[ground.Index(at)]=true;
        return true;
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
    // An actual shore socket terminates the bank. On a back-facing cap
    // its reference frame is above the socket's own water datum.
    std::set<std::pair<Point,Point>> terminalFaces;
    for (const auto& joint : draft.junctions) for (const auto& binding : joint.bindings) {
        const auto port=binding.ports[binding.Uses(1)];
        if (ProfileFor(contours[binding.contour]).needsFlatApron)
            terminalFaces.emplace(Across(port).cell,port.cell);
    }
    for (const auto& bridge : bridges) for (std::size_t i=0; i<bridge.banks.size(); ++i) {
        const int depth=i ? 3 : 0;
        const auto id=bridge.banks[i].contour;
        for (int lane=0; lane<2; ++lane) {
            const auto dry=bridge.origin+bridge.shape->Offset(lane,depth);
            dryShore[ground.Index(dry)]=id;
            wetShore[ground.Index(bridge.origin+bridge.shape->Offset(lane,i ? 2 : 1))]=true;
            const auto landing=bridge.landings[i][lane];
            if (!requireFirstLayer(landing,bridge.datum,id,available(landing,bridge.datum))) return result;
        }
    }
    for (const auto& piece : placements) {
        if (!ProfileFor(contours[piece.contour]).needsFlatApron) continue;
        const auto& shape=rules.Shape(piece.shape);
        if (shape.beach.minimum.empty()) continue;
        for (const auto offset : shape.beach.minimum) {
            const auto at=piece.origin+offset;
            const bool coveredByBank=ground.Contains(at) && dryShore[ground.Index(at)]!=contours.size()
                && draft.cells[ground.Index(at)].elevation==piece.datum;
            if (!coveredByBank && !requireFirstLayer(at,piece.datum,piece.contour,available(at,piece.datum))) return result;
            if (ground.Contains(at)) nativeApronAllowed[ground.Index(at)]=true;
        }
        std::vector<Point> options;
        for (const auto offset : shape.beach.extension) {
            const auto at=piece.origin+offset;
            if (ground.Contains(at)) nativeApronAllowed[ground.Index(at)]=true;
            if (available(at,piece.datum)) options.push_back(at);
        }
        // Leave corners of the bounding box that are outside the footprint's
        // two-cell neighborhood available to nearby ordinary banks.
        for (const auto offset : NativeBeachArea(shape)) {
            const auto at=piece.origin+offset;
            if (ground.Contains(at)) nativeApron[ground.Index(at)]=true;
        }
        const auto rank=[&](Point at) { return CoordinateHash(at.x,at.y,seed^0x62656163u); };
        std::ranges::stable_sort(options,{},rank);
        const auto extra=rank(piece.origin)%(shape.beach.extension.size()+1);
        for (std::size_t i=0; i<extra; ++i) {
            const auto next=std::ranges::find_if(options,[&](Point at) {
                return std::ranges::any_of(Direction,[&](Point step) { return hasBeach(at+step); });
            });
            if (next==options.end()) break;
            paint(*next);
            nativeApron[ground.Index(*next)]=true;
            options.erase(next);
        }
    }
    // Every exposed land face claims its first layer before width matching.
    for (const auto& [face,id] : ordinaryLandFaces) for (const auto step : Direction) {
        const auto at=face+step;
        if (!ground.Contains(at)) continue;
        const auto index=ground.Index(at);
        const auto& cell=draft.cells[index];
        const int datum=contours[id].low;
        if (wetShore[index] || cell.tile==rules.WaterTile() || terminalFaces.contains({face,at})) continue;
        if (dryShore[index]!=contours.size() && cell.elevation==datum && !cell.slope) continue;
        if (!requireFirstLayer(at,datum,id,flatGround(at,datum),!nativeApron[index] || nativeApronAllowed[index]))
            return result;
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
                if (available(near,piece.datum) && !nativeApron[ground.Index(near)]) paint(near);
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
            if (!hasBeach(inner) || (nativeApron[ground.Index(inner)] && !bridgeLandings[ground.Index(inner)])) {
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
                if (innerUsed[index] || requiredFirst[index] || nativeApron[index]) continue;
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
        if (const auto blocked=PlanBeachCourse(course,contour.closed,seed)) {
            result.blockedContour=id;
            result.blockedAt=blocked;
            result.stations=course;
            return result;
        }
        result.stations.insert(result.stations.end(),course.begin(),course.end());
    }
    for (const auto& station : result.stations) if (station.outer) {
        const auto index=ground.Index(*station.outer);
        if (station.width==2) paint(*station.outer);
        else if (!requiredFirst[index]) draft.cells[index].tile=0;
    }
    return result;
}
}
