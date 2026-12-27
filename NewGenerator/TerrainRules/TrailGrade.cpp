#include "TrailGrade.h"
#include "RampGeometry.h"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <tuple>

namespace NewGenerator
{
namespace
{
constexpr Point Corner[]{{0,0},{1,0},{1,1},{0,1}};
constexpr int Edge[][2]{{0,1},{1,2},{2,3},{3,0}};
constexpr int Unreached=std::numeric_limits<int>::max();

bool FullRow(const TrailComponent& part)
{
    const auto& a=part.ports[0];
    const auto& b=part.ports[1];
    return part.frames.size()==2 && a.cell==b.cell && a.facing<4 && b.facing==(a.facing^2);
}

// The two level shelves are outside the editable sheet. In a concave
// opening they can overlap, or require different heights at a shared corner.
bool AddLandingCell(std::vector<std::pair<Point,int>>& shelves,Point p,int z)
{
    for (const auto& [q,h] : shelves) {
        if (q==p) return h==z;
        if (h!=z && std::abs(p.x-q.x)<=1 && std::abs(p.y-q.y)<=1) return false;
    }
    shelves.emplace_back(p,z);
    return true;
}

bool AddLanding(std::vector<std::pair<Point,int>>& shelves,const TrailComponent& part,
    Point origin,CliffPort port,int z)
{
    const auto step=GridStep(port.facing);
    for (const auto& frame : part.frames)
        if (!AddLandingCell(shelves,origin+frame.offset+step,z)) return false;
    return true;
}

// Both the road strip and the complete ramp must have a physical walk.
// A socket on a two-cell strip need not be the ramp's structural landing.
std::vector<Point> TreadWalk(const std::map<Point,const RampFrame*>& cells,
    Point lower,int low,Point upper,int high)
{
    std::map<Point,Point> from{{lower,lower}};
    std::vector<Point> queue{lower};
    for (std::size_t i=0;i<queue.size();++i) {
        const auto at=queue[i];
        if (at==upper) {
            std::vector<Point> walk;
            for (auto p=at;;p=from.at(p)) {
                walk.push_back(p);
                if (p==lower) return walk;
            }
        }
        for (int side=0;side<4;++side) {
            const auto p=at+Direction[side];
            if (from.contains(p) || (p!=upper && !cells.contains(p))) continue;
            const auto a=at==lower ? std::pair{low,low}
                : RampEdge(cells.at(at)->elevation,cells.at(at)->slope,side);
            const auto b=p==upper ? std::pair{high,high}
                : RampEdge(cells.at(p)->elevation,cells.at(p)->slope,side^2);
            if (a!=b) continue;
            from.emplace(p,at);
            queue.push_back(p);
        }
    }
    return {};
}

struct Vertex {
    int original;
    std::array<int,4> neighbor{-1,-1,-1,-1};
};
struct Interval {
    int low,high;
    int Nearest(int level) const { return std::clamp(level,low,high); }
};
struct Field {
    std::vector<Interval> values;
    int change=0;
};
struct Cell {
    int frame;
    std::array<int,4> vertices;
};
struct Element {
    const TrailComponent* component;
    Point origin;
    int entry,level;
    int from,to;
    std::vector<int> footprint;
    std::vector<std::pair<int,int>> pins;
    int landingTurns=0;
    CliffPort Port(int end) const { return At(component->ports[entry^end],origin); }
    int Bends() const { return Port(0).facing!=(Port(1).facing^2); }
};
struct Station {
    std::vector<int> incoming,outgoing;
    int remaining=Unreached,landingTurns=Unreached;
};
struct Route {
    Field field;
    std::vector<bool> occupied;
    std::vector<int> steps;
    int station,bends=0,landingTurns=0;
    // All costs are monotone. The reverse distances count the minimum
    // number of remaining physical components, ignoring occupied cells.
    std::tuple<int,int,int,int,int,int> rank;
};
int Distance(Point a,Point b) { return std::abs(a.x-b.x)+std::abs(a.y-b.y); }
}

// The 19 native tread patterns are exactly the integer
// quadrilaterals whose adjacent vertices differ by at most one level.
class TrailGradeSolver {
    const CliffRules& rules;
    const TrailSlope& original;
    const TrailGradeSpace& space;
    TrailGradeReport& report;
    std::vector<Vertex> vertices;
    Field initial;
    std::map<Point,Cell> cells;
    std::map<std::pair<CliffPort,int>,int> stations;
    std::vector<Station> graph;
    std::vector<Element> elements;
    std::vector<int> starts;
    std::array<std::map<CliffPort,bool>,2> mouths;

    // Propagate lower and upper distance envelopes. The original tread
    // and both envelopes are 1-Lipschitz on the tread graph, as is their
    // pointwise median. It changes each free vertex as little as possible.
    bool Constrain(Field& field,std::span<const std::pair<int,int>> pins) const
    {
        std::vector<int> pending;
        const auto restrict=[&](int id,int low,int high) {
            auto& interval=field.values[id];
            if (interval.high<low || interval.low>high) return false;
            if (low<=interval.low && high>=interval.high) return true;
            const auto prior=vertices[id].original;
            const int before=interval.Nearest(prior);
            interval={std::max(interval.low,low),std::min(interval.high,high)};
            field.change+=std::abs(interval.Nearest(prior)-before);
            pending.push_back(id);
            return true;
        };
        for (auto [id,z] : pins) if (!restrict(id,z,z)) return false;
        for (std::size_t i=0;i<pending.size();++i) {
            const int id=pending[i];
            const auto [low,high]=field.values[id];
            for (const int neighbor : vertices[id].neighbor)
                if (neighbor>=0 && !restrict(neighbor,low-1,high+1)) return false;
        }
        return true;
    }

    bool ReadTread()
    {
        if (original.low<0 || original.high<=original.low || original.high>255) return false;
        std::map<Point,int> indices;
        int minimum=original.low,maximum=original.high;
        for (int i=0;i<int(original.editable.size());++i) {
            const auto& [at,heights]=original.editable[i];
            const auto base=*std::ranges::min_element(heights);
            if (base<0 || *std::ranges::max_element(heights)>255 || TreadPattern(heights,base)<0
                || cells.contains(at)) return false;
            auto& cell=cells[at];
            cell.frame=i;
            for (int k=0;k<4;++k) {
                minimum=std::min(minimum,heights[k]);
                maximum=std::max(maximum,heights[k]);
                const auto [where,added]=indices.emplace(at+Corner[k],int(vertices.size()));
                if (added) vertices.push_back({heights[k]});
                else if (vertices[where->second].original!=heights[k]) return false;
                cell.vertices[k]=where->second;
            }
        }
        if (cells.empty()) return false;
        std::vector<std::pair<int,int>> locked;
        for (const auto& [point,level] : original.anchors) {
            const auto it=indices.find(point);
            if (it==indices.end()) return false;
            locked.emplace_back(it->second,level);
        }
        for (const auto& [at,cell] : cells) for (int side=0;side<4;++side) {
            const auto a=cell.vertices[Edge[side][0]],b=cell.vertices[Edge[side][1]];
            vertices[a].neighbor[(side+1)%4]=b;
            vertices[b].neighbor[(side+3)%4]=a;
            if (cells.contains(at+Direction[side])) continue;
            // The perimeter includes internal holes in the editable area.
            locked.emplace_back(a,vertices[a].original);
            locked.emplace_back(b,vertices[b].original);
        }
        initial.values.assign(vertices.size(),{minimum,maximum});
        return Constrain(initial,locked);
    }

    int StationAt(CliffPort in,int level)
    {
        const auto [it,added]=stations.emplace(std::pair{in,level},int(graph.size()));
        if (added) graph.emplace_back();
        return it->second;
    }

    bool Open(const Element& element,int end)
    {
        const auto seam=element.Port(end);
        const auto step=GridStep(seam.facing);
        const int z=end ? original.high : original.low;
        for (const auto& f : element.component->frames) {
            const auto p=element.origin+f.offset+step;
            if (cells.contains(p)) return false;
        }
        // Flat and rising variants can expose the very same two cells.
        const auto [it,added]=mouths[end].emplace(seam,false);
        if (!added) return it->second;
        ++report.landings[end];
        if (space.approach && !space.approach(seam,z)) return false;
        if (space.landing) for (const auto& f : element.component->frames)
            if (!space.landing(element.origin+f.offset+step,z)) return false;
        ++report.available[end];
        it->second=true;
        return true;
    }

    void AddComponent(const TrailComponent& part,Point origin)
    {
        std::vector<int> footprint;
        std::map<int,int> pins;
        // A staggered outline can meet the two lanes on different rows.
        // Keep the original footprint, allowing the outermost whole row
        // to become a level end of the fixed crossing.
        const bool row=FullRow(part);
        int low=original.low,high=original.high-part.rise;
        for (const auto& frame : part.frames) {
            const auto found=cells.find(origin+frame.offset);
            if (found==cells.end()) return;
            const auto& cell=found->second;
            footprint.push_back(cell.frame);
            const auto heights=TreadCorners(frame.elevation,frame.slope);
            for (int k=0;k<4;++k) {
                const auto id=cell.vertices[k];
                const auto [it,added]=pins.emplace(id,heights[k]);
                if (!added && it->second!=heights[k]) return;
                const auto& bounds=initial.values[id];
                low=std::max(low,bounds.low-heights[k]);
                high=std::min(high,bounds.high-heights[k]);
                if (low>high) return;
            }
        }
        for (int z=low;z<=high;++z) for (int entry=0;entry<2-part.rise;++entry) {
            Element e{&part,origin,entry,z,0,0,footprint,{}};
            const bool start=z==original.low && !cells.contains(Across(e.Port(0)).cell);
            const bool finish=z+part.rise==original.high && !cells.contains(Across(e.Port(1)).cell);
            // Only a public socket requires a full transverse row.
            // A bend on the first or last plateau is still internal.
            if (!row && (start || finish)) continue;
            if ((start && !Open(e,0)) || (finish && !Open(e,1))) continue;
            if (space.turnsAtLanding) {
                if (start) e.landingTurns+=space.turnsAtLanding(e.Port(0),original.low);
                if (finish) e.landingTurns+=space.turnsAtLanding(e.Port(1),original.high);
            }
            if (space.playable && std::ranges::any_of(part.frames,[&](const auto& f) {
                return !space.playable(origin+f.offset,z+f.elevation,f.slope);
            })) continue;
            for (const auto [id,offset] : pins) e.pins.emplace_back(id,z+offset);
            e.from=StationAt(e.Port(0),z);
            e.to=StationAt(Across(e.Port(1)),z+part.rise);
            const auto index=int(elements.size());
            graph[e.from].outgoing.push_back(index);
            graph[e.to].incoming.push_back(index);
            if (start) starts.push_back(e.from);
            if (finish) graph[e.to].remaining=graph[e.to].landingTurns=0;
            elements.push_back(std::move(e));
        }
    }

    void ConnectShelves()
    {
        // Variants with identical real sockets and footprint describe one
        // constraint. Keep them all decodable, without duplicating states.
        std::vector<const TrailComponent*> unique;
        for (const auto& part : rules.trailComponents_) {
            if (std::ranges::any_of(unique,[&](const auto* old) {
                return old->ports==part.ports && old->frames==part.frames && old->rise==part.rise;
            })) continue;
            unique.push_back(&part);
            const auto first=part.frames.front().offset;
            for (const auto& [at,cell] : cells) AddComponent(part,at-first);
        }
        std::ranges::sort(starts);
        starts.erase(std::unique(starts.begin(),starts.end()),starts.end());
        std::vector<int> pending;
        for (int i=0;i<int(graph.size());++i) if (!graph[i].remaining) pending.push_back(i);
        for (std::size_t i=0;i<pending.size();++i) {
            const auto& station=graph[pending[i]];
            for (const int index : station.incoming) {
                auto& prior=graph[elements[index].from];
                const int turns=station.landingTurns+elements[index].landingTurns;
                if (prior.remaining<=station.remaining+1 && prior.landingTurns<=turns) continue;
                prior.remaining=std::min(prior.remaining,station.remaining+1);
                prior.landingTurns=std::min(prior.landingTurns,turns);
                pending.push_back(elements[index].from);
            }
        }
    }

    std::optional<TrailCrossing> Finish(const Route& route)
    {
        TrailCrossing grade{};
        grade.frames.resize(original.editable.size());
        const auto& first=elements[route.steps.front()];
        const auto& last=elements[route.steps.back()];
        const auto lower=first.Port(0),upper=last.Port(1);
        if (!AddLanding(grade.clearance,*first.component,first.origin,lower,original.low) ||
            !AddLanding(grade.clearance,*last.component,last.origin,upper,original.high)) return {};
        int changed=0;
        for (const auto& [at,cell] : cells) {
            auto& f=grade.frames[cell.frame];
            std::array<int,4> heights;
            for (int k=0;k<4;++k) {
                const int id=cell.vertices[k];
                heights[k]=route.field.values[id].Nearest(vertices[id].original);
            }
            const int base=*std::ranges::min_element(heights);
            const int slope=TreadPattern(heights,base);
            if (slope<0) return {};
            if (heights!=original.editable[cell.frame].heights) ++changed;
            f={at,rules.TreadTile(slope),0,static_cast<std::uint8_t>(base),static_cast<std::uint8_t>(slope)};
        }
        auto& image=grade.passage;
        image.tile=first.component->tile;
        image.ports={{lower,BoundaryFamily::Trail,original.low},{upper,BoundaryFamily::Trail,original.high}};
        std::map<Point,const RampFrame*> road;
        for (const int index : route.steps) {
            const auto& e=elements[index];
            const auto& part=*e.component;
            if (e.level==(original.low+original.high)/2 && part.rise) image.center=e.Port(0).cell;
            for (auto frame : part.frames) {
                frame.offset=frame.offset+e.origin;
                frame.elevation+=static_cast<std::uint8_t>(e.level);
                auto& f=grade.frames[cells.at(frame.offset).frame];
                if (f.slope!=frame.slope || f.elevation!=frame.elevation) return {};
                f.tile=part.tile;
                f.subTile=frame.subTile;
                f.terrain=frame.terrain;
                image.componentTiles.emplace(f.offset,part.tile);
                image.frames.push_back(frame);
                road.emplace(f.offset,&f);
            }
        }
        grade.walk=TreadWalk(road,Across(lower).cell,original.low,Across(upper).cell,original.high);
        if (grade.walk.empty() || (space.accepts && !space.accepts(grade))) return {};
        report.changedCells=changed;
        for (std::size_t i=0;i<vertices.size();++i)
            report.changedVertices+=route.field.values[i].Nearest(vertices[i].original)!=vertices[i].original;
        report.flatParts=int(route.steps.size())-(original.high-original.low);
        report.bends=route.bends;
        report.landingTurns=route.landingTurns;
        return grade;
    }

public:
    TrailGradeSolver(const CliffRules& catalog,const TrailSlope& slope,const TrailGradeSpace& allowed,
        TrailGradeReport& stats) : rules(catalog),original(slope),space(allowed),report(stats) {}

    std::optional<TrailCrossing> Solve()
    {
        report={};
        if (!ReadTread()) return {};
        ConnectShelves();
        const auto later=[](const Route& a,const Route& b) { return a.rank>b.rank; };
        std::vector<Route> open;
        int order=0;
        for (const int start : starts) if (graph[start].remaining!=Unreached)
            open.push_back({initial,std::vector<bool>(original.editable.size()),{},start,0,0,
                {graph[start].landingTurns,0,0,graph[start].remaining,0,order++}});
        std::make_heap(open.begin(),open.end(),later);
        while (!open.empty()) {
            std::pop_heap(open.begin(),open.end(),later);
            auto route=std::move(open.back());
            open.pop_back();
            const auto& here=graph[route.station];
            if (!here.remaining) {
                if (auto grade=Finish(route)) return grade;
                continue;
            }
            for (const int index : here.outgoing) {
                const auto& e=elements[index];
                const int distance=graph[e.to].remaining;
                if (distance==Unreached || std::ranges::any_of(e.footprint,
                    [&](int frame){ return route.occupied[frame]; })) continue;
                auto next=route;
                if (!Constrain(next.field,e.pins)) continue;
                for (const int frame : e.footprint) next.occupied[frame]=true;
                next.steps.push_back(index);
                next.station=e.to;
                next.bends+=e.Bends();
                next.landingTurns+=e.landingTurns;
                const int offset=Distance(Across(elements[next.steps.front()].Port(0)).cell,original.preferredLandings[0])
                    +(distance ? 0 : Distance(Across(e.Port(1)).cell,original.preferredLandings[1]));
                next.rank={next.landingTurns+graph[e.to].landingTurns,next.field.change,next.bends,
                    int(next.steps.size())+distance,offset,order++};
                open.push_back(std::move(next));
                std::push_heap(open.begin(),open.end(),later);
            }
        }
        return {};
    }
};

std::optional<TrailCrossing> SolveTrailSurface(const CliffRules& rules,const TrailSlope& slope,
    const TrailGradeSpace& space,TrailGradeReport& report)
{
    return TrailGradeSolver(rules,slope,space,report).Solve();
}

std::optional<RampShape> SolveTrailGrade(const CliffRules& rules,const RampShape& ramp,
    const TrailGradeSpace& space,TrailGradeReport& report)
{
    report={};
    if (ramp.passage) return {};
    TrailSlope patch{{},{},0,4,{ramp.lowerLanding,ramp.upperLanding}};
    std::map<Point,const RampFrame*> wings;
    for (const auto& f : ramp.frames) {
        if (f.wing) wings.emplace(f.offset,&f);
        else patch.editable.push_back({f.offset,TreadCorners(f.elevation,f.slope)});
    }
    auto fitted=ramp;
    auto allowed=space;
    allowed.landing=[&](Point at,int z) {
        return !wings.contains(at) && (!space.landing || space.landing(at,z));
    };
    const auto clear=[&](Point at,int terrain,int z) {
        return !CliffShadow(at,z,rules.CliffBacks().Converts(terrain),[&](Point p) {
            const auto f=std::ranges::find(fitted.frames,p,&RampFrame::offset);
            if (f!=fitted.frames.end()) return int(f->elevation);
            for (const auto& [at,level] : fitted.treadClearance) if (at==p) return level;
            return space.bankHeight ? space.bankHeight(p) : MapDomain::Outside;
        });
    };
    if (space.preserveRampAccess) for (auto at : patch.preferredLandings) {
        const int z=at==ramp.lowerLanding ? patch.low : patch.high;
        if (!allowed.landing(at,z) || !clear(at,0,z) || (space.playable && !space.playable(at,z,0))) return {};
    }
    allowed.accepts=[&](const TrailCrossing& crossing) {
        if (space.accepts && !space.accepts(crossing)) return false;
        auto frame=crossing.frames.begin();
        bool changed=false;
        for (std::size_t i=0;i<fitted.frames.size();++i) if (!ramp.frames[i].wing) {
            const auto& old=ramp.frames[i];
            changed|=old.elevation!=frame->elevation || old.slope!=frame->slope;
            fitted.frames[i]=*frame++;
        }
        fitted.treadClearance=crossing.clearance;
        if (space.preserveRampAccess &&
            (!AddLandingCell(fitted.treadClearance,ramp.lowerLanding,patch.low) ||
             !AddLandingCell(fitted.treadClearance,ramp.upperLanding,patch.high))) return false;
        // Include flat landings as well as native wings. The proposed
        // tread must be evaluated at its own material and elevation.
        for (auto at : crossing.walk) {
            const auto low=std::ranges::find(fitted.frames,at,&RampFrame::offset);
            const bool landing=low==fitted.frames.end();
            const int z=landing ? (at==crossing.walk.front() ? patch.high : patch.low) : low->elevation;
            if (!clear(at,landing ? 0 : low->terrain,z)) return false;
        }
        if (space.preserveRampAccess) {
            // The coordinated crossing is priced between the original
            // landings. Recompute it on this candidate's real subcells,
            // including any walkable wing. No interior step is reserved.
            std::map<Point,const RampFrame*> passable;
            for (const auto& f : fitted.frames) {
                if (f.terrain==15 || !clear(f.offset,f.terrain,f.elevation)) continue;
                if (space.playable && !space.playable(f.offset,f.elevation,f.slope)) continue;
                passable.emplace(f.offset,&f);
            }
            fitted.walk=TreadWalk(passable,ramp.lowerLanding,patch.low,ramp.upperLanding,patch.high);
            const auto count=ramp.walk.empty() ? std::size_t(ramp.LandingDistance()+1) : ramp.walk.size();
            if (fitted.walk.size()!=count) return false;
        }
        if (changed) return TraceRampTread(rules,fitted);
        fitted.treadLine=ramp.treadLine;
        return true;
    };
    auto crossing=SolveTrailSurface(rules,patch,allowed,report);
    if (!crossing) return {};
    if (!space.preserveRampAccess) {
        fitted.upperLanding=crossing->walk.front();
        fitted.lowerLanding=crossing->walk.back();
        fitted.walk=std::move(crossing->walk);
        fitted.treadClearance=std::move(crossing->clearance);
    }
    fitted.passage=std::make_shared<const PathFixture>(std::move(crossing->passage));
    return fitted;
}

std::array<CliffPort,2> ReadTrailGrade(const CliffRules& rules,std::span<const RampFrame> physical,int low,int high)
{
    const auto error=[](const char* reason,Point p) {
        return std::runtime_error("incomplete ramp "+std::string(reason)+" at ("+std::to_string(p.x)
            +","+std::to_string(p.y)+")");
    };
    struct Piece {
        const TrailComponent* part;
        Point origin;
        int level;
        bool used=false;
    };
    std::map<Point,const RampFrame*> cells;
    std::map<std::pair<int,Point>,Piece> pieces;
    for (const auto& f : physical) {
        if (!cells.emplace(f.offset,&f).second) throw error("overlap",f.offset);
        const auto* part=rules.DecodeTrailComponent(f.tile);
        if (!part) continue;
        const auto it=std::ranges::find(part->frames,f.subTile,&CliffFrame::subTile);
        if (it==part->frames.end() || f.wing) throw error("component",f.offset);
        const auto origin=f.offset-it->offset;
        pieces.try_emplace({f.tile,origin},Piece{part,origin,f.elevation-it->elevation});
    }
    if (pieces.empty()) throw std::runtime_error("incomplete ramp without a road");
    for (const auto& f : physical) if (!f.wing) for (int side=0;side<4;++side) {
        const auto near=cells.find(f.offset+Direction[side]);
        const auto profile=RampEdge(f.elevation,f.slope,side);
        if (near==cells.end()) continue;
        if (const auto& g=*near->second; g.terrain!=15 &&
            profile!=RampEdge(g.elevation,g.slope,side^2)) throw error("corner profile",f.offset);
    }
    struct Contact { Piece* piece; int side,z; };
    std::map<CliffPort,Contact> sockets;
    for (auto& [key,piece] : pieces) {
        const auto& part=*piece.part;
        for (const auto& f : part.frames) {
            const auto at=piece.origin+f.offset;
            const auto found=cells.find(at);
            if (found==cells.end()) throw error("footprint",at);
            const auto& actual=*found->second;
            if (actual.tile!=part.tile || actual.subTile!=f.subTile || actual.slope!=f.slope ||
                actual.elevation!=piece.level+f.elevation) throw error("sub-tile",at);
        }
        for (int i=0;i<2;++i) {
            const auto seam=At(part.ports[i],piece.origin);
            if (!sockets.emplace(seam,Contact{&piece,i,piece.level+i*part.rise}).second)
                throw error("duplicate mouth",seam.cell);
        }
    }
    std::array<std::optional<CliffPort>,2> ends;
    std::vector<std::pair<Point,int>> shelves;
    for (const auto& [port,contact] : sockets) {
        const auto next=sockets.find(Across(port));
        if (next==sockets.end()) {
            if (!FullRow(*contact.piece->part)) throw error("incomplete outer row",port.cell);
            if ((contact.z!=low && contact.z!=high) || ends[contact.z==high])
                throw error("dangling mouth",port.cell);
            if (!AddLanding(shelves,*contact.piece->part,contact.piece->origin,port,contact.z))
                throw error("incompatible landing heights",port.cell);
            ends[contact.z==high]=port;
        } else if (next->second.z!=contact.z) throw error("step",port.cell);
    }
    if (!ends[0] || !ends[1]) throw std::runtime_error("incomplete ramp contacts");
    auto port=*ends[0];
    std::size_t visited=0;
    for (;;) {
        const auto in=sockets.at(port);
        if (in.piece->used || (in.side && in.piece->part->rise)) throw error("direction",port.cell);
        in.piece->used=true;
        ++visited;
        const auto out=At(in.piece->part->ports[in.side^1],in.piece->origin);
        if (out==*ends[1]) break;
        port=Across(out);
    }
    if (visited!=pieces.size()) throw error("disconnected shelf",port.cell);
    return {*ends[0],*ends[1]};
}
}
