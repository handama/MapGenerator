#include "PathCurve.h"
#include "RampPlan.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <set>

namespace NewGenerator
{
namespace
{
std::ofstream Table(const std::filesystem::path& file,const char* header)
{
    std::ofstream out(file);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<header<<'\n';
    return out;
}

// Join directed traces at decoded fixture mouths. Accumulate after
// stitching: a turn inside a junction belongs to the whole route.
std::vector<Point> RouteLine(const PathIncidence& index,const PathRoute& path,const PathTraces& traces,bool fromNode=false)
{
    std::vector<Point> line;
    const auto append=[&](Point p) {
        if (line.empty() || line.back()!=p) line.push_back(p);
    };
    for (const auto& use : path) {
        const auto& section=index.Section(use.section);
        const auto& a=section.ends[use.Begin()];
        const auto& b=section.ends[use.End()];
        if (line.empty() && a.fixed && (fromNode || a.fixed->exitsMap)) {
            const auto center=a.Origin()+a.fixed->Anchor();
            append(center+center);
        }
        if (a.fixed) append(a.terminal+a.terminal);
        const auto& trace=traces.at(use.section);
        if (use.reverse) for (auto it=trace.rbegin(); it!=trace.rend(); ++it) append(*it);
        else for (auto p : trace) append(p);
        if (b.fixed) {
            append(b.terminal+b.terminal);
            // A road between two slopes has one public mouth at either
            // end. Do not invent a straight chord to a bent grade's anchor.
            if (!b.IsStop() && (fromNode || b.fixed->componentTiles.empty())) {
                const auto at=b.Origin()+b.fixed->Anchor();
                append(at+at);
            }
        }
    }
    return line;
}

struct RouteMeasure {
    double length=0;
    int turns=0;
    long long area8=0;
    explicit RouteMeasure(std::span<const Point> line) {
        const auto bend=[&](Point u,Point v) {
            if (u.x*v.y!=u.y*v.x || u.x*v.x+u.y*v.y<0) ++turns;
        };
        for (std::size_t j=1; j<line.size(); ++j) {
            const auto d=line[j]-line[j-1];
            length+=std::hypot(d.x,d.y)/2;
            area8+=DirectedAreaTerm(line[j-1],line[j]);
            if (j>1) bend(line[j-1]-line[j-2],d);
        }
        if (line.size()>2 && line.front()==line.back()) bend(line.back()-line[line.size()-2],line[1]-line[0]);
    }
};

// Follow the boundary of each face of the embedded port graph. Each
// directed incidence is visited once. No new connections are proposed.
std::vector<PathRoute> FaceWalks(const PathIncidence& index,std::span<const PathSection> sections)
{
    const auto successor=[&](PathUse use) -> std::optional<PathUse> {
        const auto& end=index.Section(use.section).ends[use.End()];
        if (!end.fixed || end.IsStop()) return {};
        const auto bearing=end.Mouth().facing;
        const int back=2*(bearing%4)+bearing/4;
        for (int step=1; step<8; ++step) {
            const auto facing=FacingFromOctant((back+8-step)%8);
            for (std::size_t out=0; out<end.fixed->ports.size(); ++out) {
                if (end.fixed->ports[out].seam.facing!=facing) continue;
                const auto it=index.moves.find({end.socket,out});
                if (it!=index.moves.end()) return PathUse{it->second.section,it->second.end!=0};
            }
        }
        return {};
    };
    std::set<std::pair<std::size_t,bool>> visited;
    std::vector<PathRoute> faces;
    for (const auto& part : sections) {
        if (part.nodes[0]==part.nodes[1]) {
            faces.push_back({{part.id}});
            continue;
        }
        for (bool reverse : {false,true}) {
            PathRoute face;
            PathUse use{part.id,reverse};
            while (visited.emplace(use.section,use.reverse).second) {
                face.push_back(use);
                const auto next=successor(use);
                if (!next) break;
                use=*next;
                if (use.section==part.id && use.reverse==reverse) {
                    faces.push_back(std::move(face));
                    break;
                }
            }
        }
    }
    return faces;
}

using ServiceTargets=std::map<Point,std::set<std::size_t>>;

void SaveCircuits(const std::filesystem::path& directory,const std::string& prefix,const PathIncidence& index,
    std::span<const PathSection> sections,const PathTraces& traces,const ServiceTargets& targets)
{
    std::ofstream metrics,arcs,points;
    std::size_t id=0;
    for (const auto& face : FaceWalks(index,sections)) {
        const auto line=RouteLine(index,face,traces,true);
        const RouteMeasure total(line);
        if (line.empty() || line.front()!=line.back() || (face.size()>1 && total.area8<=0)) continue;
        if (!metrics.is_open()) {
            metrics=Table(directory/(prefix+"loop-measures.tsv"),"loop\tperimeter\tarea\tturns\tadded-targets");
            arcs=Table(directory/(prefix+"loop-legs.tsv"),"loop\tsection\tdirection\tlength\tdetour");
            points=Table(directory/(prefix+"loop-line.tsv"),"loop\tx2\ty2");
            metrics<<std::setprecision(15);
            arcs<<std::setprecision(15);
        }
        std::set<std::size_t> members;
        for (auto use : face) members.insert(use.section);
        // Count only named targets that lose every serving section when
        // the ring is removed. A crossing or a second reference adds none.
        const auto added=std::ranges::count_if(targets,[&](const auto& target) {
            return std::ranges::includes(members,target.second);
        });
        metrics<<id<<'\t'<<total.length<<'\t'<<std::abs(total.area8)/8.<<'\t'<<total.turns<<'\t'<<added<<'\n';
        for (auto p : line) points<<id<<'\t'<<p.x<<'\t'<<p.y<<'\n';
        for (auto use : face) {
            double length=RouteMeasure(RouteLine(index,{use},traces,true)).length;
            if (face.size()==1) {
                // Two opposite service targets on an unbranched ring.
                // Project the second onto the actual trace in half-cell units.
                const auto start=index.Section(use.section).ends[0].terminal;
                for (const auto& [goal,owners] : targets) if (owners.contains(use.section) && goal!=start) {
                    const auto split=std::ranges::min_element(line,{},[&](Point p) {
                        const auto d=p-goal-goal;
                        return d.x*d.x+d.y*d.y;
                    });
                    length=RouteMeasure(std::span(line.begin(),split+1)).length;
                    break;
                }
            }
            arcs<<id<<'\t'<<use.section<<'\t'<<(use.reverse ? "reverse" : "forward")<<'\t'
                <<length<<'\t'<<total.length-length<<'\n';
        }
        ++id;
    }
}
}

void PathGraph::SavePathSections(const MapDomain& domain,const std::filesystem::path& directory,const std::string& prefix,
    std::span<const PathSection> sections,std::span<const PathRoute> paths,const PathTraces& traces) const
{
    auto nodes=Table(directory/(prefix+"path-nodes.tsv"),"node\tkind\tx\ty\tlevel");
    auto ports=Table(directory/(prefix+"path-ports.tsv"),"node\tsection\tfacing\tseam-x2\tseam-y2");
    auto edges=Table(directory/(prefix+"path-sections.tsv"),"section\tkind\tfrom\tto\tlevel");
    auto routes=Table(directory/(prefix+"routes.tsv"),"route\tsection\tdirection");
    const PathIncidence incidence(sections);
    auto groups=Table(directory/(prefix+"path-components.tsv"),"section\tkind\tnetwork\tsame-material");
    std::ofstream stops,joints,grades,mouths,moves,transits,via;
    ServiceTargets targets;
    std::set<std::size_t> written;
    std::map<std::size_t,std::pair<PathEnd,int>> stamps;
    for (const auto& [id,ends,level,profile,ids,finishLevel] : sections) {
        groups<<id<<'\t'<<profile.name<<'\t'<<incidence.connected[id]<<'\t'<<incidence.sameMaterial[id]<<'\n';
        edges<<id<<'\t'<<profile.name<<'\t'<<ids[0]<<'\t'<<ids[1]<<'\t'<<level<<'\n';
        for (std::size_t i=0; i<ends.size(); ++i) {
            const auto& end=ends[i];
            const auto seam=InterfacePoint(end.socket);
            const auto node=ids[i];
            const auto height=i ? finishLevel.value_or(level) : level;
            const auto datum=end.Datum(height);
            ports<<node<<'\t'<<id<<'\t'<<end.socket.facing<<'\t'<<seam.x<<'\t'<<seam.y<<'\n';
            const auto* image=end.fixed;
            if (image && !image->IsStop()) {
                if (!mouths.is_open()) mouths=Table(directory/(prefix+"path-mouths.tsv"),"node\tsection\tport\tx\ty\tfacing\tkind\tlevel");
                mouths<<node<<'\t'<<id<<'\t'<<end.port<<'\t'<<end.terminal.x<<'\t'<<end.terminal.y
                    <<'\t'<<end.Mouth().facing<<'\t'<<profile.name<<'\t'<<height<<'\n';
            }
            if (ids[0]!=ids[1] && (!image || image->IsStop())) targets[end.terminal].insert(id);
            if (!written.insert(node).second) continue;
            const auto at=image ? end.Origin()+image->Anchor() : end.terminal;
            const auto kind=ids[0]==ids[1] ? "loop" : !image ? "exit" : image->IsStop() ? "stop" : image->IsGrade() ? "ramp" : image->IsSpan() ? "bridge" : "junction";
            nodes<<node<<'\t'<<kind<<'\t'<<at.x<<'\t'<<at.y<<'\t'<<datum<<'\n';
            if (!image) continue;
            if (!image->IsStop()) {
                if (!moves.is_open()) moves=Table(directory/(prefix+"path-moves.tsv"),"node\tin\tout");
                for (std::size_t a=0; a<image->ports.size(); ++a) for (std::size_t b=0; b<image->ports.size(); ++b)
                    if (image->Connects(a,b)) moves<<node<<'\t'<<a<<'\t'<<b<<'\n';
            }
            if (!image->IsSpan()) stamps.emplace(node,std::pair{end,datum});
        }
    }
    // A split changes section traversal order but never the identity of a fixed node.
    for (const auto& [node,stamp] : stamps) {
        const auto& [end,datum]=stamp;
        const auto* image=end.fixed;
        const auto origin=end.Origin();
        auto& frames=image->IsStop() ? stops : image->IsGrade() ? grades : joints;
        if (!frames.is_open()) frames=Table(directory/(prefix+(image->IsStop() ? "path-stops.tsv" : image->IsGrade() ? "path-ramps.tsv" : "path-junctions.tsv")),
            "node\ttile\torigin-x\torigin-y\tfacing\tx\ty\tsubtile\tlevel");
        for (const auto& frame : image->frames) {
            const auto cell=origin+frame.offset;
            if (!domain.Contains(cell)) continue;
            frames<<node<<'\t'<<image->TileAt(frame.offset)<<'\t'<<origin.x<<'\t'<<origin.y<<'\t'<<(image->IsStop() ? end.Mouth().facing : -1)
                <<'\t'<<cell.x<<'\t'<<cell.y<<'\t'<<int(frame.subTile)<<'\t'<<datum+frame.elevation<<'\n';
        }
    }
    std::optional<DomainOutline> outline;
    std::ofstream partitions;
    auto totals=Table(directory/(prefix+"route-measures.tsv"),"route\tfrom\tto\tlength\tturns\tfrom-permit\tto-permit");
    auto travel=Table(directory/(prefix+"route-line.tsv"),"route\tx2\ty2");
    for (std::size_t route=0; route<paths.size(); ++route) {
        const auto& path=paths[route];
        if (path.empty()) continue;
        const auto& request=(originals_.empty() ? sections_ : originals_).at(route);
        const auto guide=request.Guide();
        if (request.Closed()) {
            targets[guide.front()].insert(path.front().section);
            targets[guide[guide.size()/2]].insert(path.front().section);
        }
        if (const auto district=districts_.find(route); district!=districts_.end()) {
            const auto goal=district->second.center;
            for (const auto& use : path)
                if (std::ranges::find(Part(use.section).Guide(),goal)!=Part(use.section).Guide().end()) targets[goal].insert(use.section);
        }
        if (const auto carrier=request.via_) {
            if (!via.is_open()) via=Table(directory/(prefix+"path-via.tsv"),"route\tvia");
            via<<route<<'\t'<<*carrier<<'\n';
        }
        const auto line=RouteLine(incidence,path,traces);
        const RouteMeasure measure(line);
        const auto a=path.front(),b=path.back();
        const auto& permits=request.reasons_;
        const auto& first=incidence.Section(a.section).ends[a.Begin()];
        const auto& last=incidence.Section(b.section).ends[b.End()];
        if (!request.Closed() && (!first.fixed || first.fixed->exitsMap) && (!last.fixed || last.fixed->exitsMap)) {
            if (!outline) outline.emplace(domain);
            const auto edge=[](const PathEnd& end) {
                const auto point=end.fixed ? end.Origin()+end.fixed->Anchor() : end.terminal;
                return point+point+GridStep(end.socket.facing);
            };
            const auto start=edge(first),finish=edge(last);
            // A fixed exit trace ends at the centre of the outermost
            // deck cell. Close its final half-cell on the domain rim.
            auto partition=line;
            if (first.fixed) partition.insert(partition.begin(),start);
            if (last.fixed) partition.push_back(finish);
            const auto areas=outline->Areas(partition,start,finish);
            if (!partitions.is_open()) partitions=Table(directory/(prefix+"route-areas.tsv"),
                "route\tstart-x2\tstart-y2\tend-x2\tend-y2\tright\tleft");
            partitions<<route<<'\t'<<start.x<<'\t'<<start.y<<'\t'<<finish.x<<'\t'<<finish.y<<'\t';
            if (areas) partitions<<std::setprecision(15)<<areas->first<<'\t'<<areas->second;
            else partitions<<'\t';
            partitions<<'\n';
        }
        totals<<route<<'\t'<<incidence.Section(a.section).nodes[a.Begin()]<<'\t'
            <<incidence.Section(b.section).nodes[b.End()]<<'\t'<<std::setprecision(15)<<measure.length<<'\t'
            <<measure.turns<<'\t'<<permits[0]<<'\t'<<permits[1]<<'\n';
        for (auto p : line) travel<<route<<'\t'<<p.x<<'\t'<<p.y<<'\n';
        for (std::size_t step=0; step<path.size(); ++step) {
            const auto here=path[step];
            routes<<route<<'\t'<<here.section<<'\t'<<(here.reverse ? "reverse" : "forward")<<'\n';
            if (!step) continue;
            if (!transits.is_open()) transits=Table(directory/(prefix+"path-transits.tsv"),"route\tnode\tin\tout");
            const auto prev=path[step-1];
            const auto& before=incidence.Section(prev.section);
            transits<<route<<'\t'<<before.nodes[prev.End()]<<'\t'<<before.ends[prev.End()].port<<'\t'
                <<incidence.Section(here.section).ends[here.Begin()].port<<'\n';
        }
    }
    SaveCircuits(directory,prefix,incidence,sections,traces,targets);
}

void PathGraph::Save(const MapDomain& domain,const std::filesystem::path& directory,const std::string& prefix) const
{
    std::vector<PathSection> sections;
    PathTraces traces;
    if (!districts_.empty()) {
        auto goals=Table(directory/(prefix+"path-districts.tsv"),"route\tsector\tsectors\tcells\tx\ty\tkind\tx0\ty0\tx1\ty1");
        for (const auto& [id,link] : districts_) if (!routes_[id].empty()) {
            goals<<id<<'\t'<<link.source<<'\t'<<link.count<<'\t'<<link.cells<<'\t'<<link.center.x<<'\t'
                <<link.center.y<<'\t'<<(originals_.empty() ? sections_ : originals_).at(id).Profile().name;
            for (const auto& end : link.ends) goals<<'\t'<<end.cell.x<<'\t'<<end.cell.y;
            goals<<'\n';
        }
    }
    auto limits=Table(directory/(prefix+"path-limits.tsv"),"section\tconstraint\tx\ty\trange");
    auto points=Table(directory/(prefix+"path-guide.tsv"),"section\tx\ty");
    auto contacts=Table(directory/(prefix+"path-contacts.tsv"),"section\tx\ty");
    auto sources=Table(directory/(prefix+"path-sources.tsv"),"section\troute\tfirst\tpast");
    std::ofstream permits;
    if (!changes_.empty()) {
        auto edits=Table(directory/(prefix+"path-edits.tsv"),"target\tgoal-x\tgoal-y\tresult\tx\ty\ttile\tfirst\tlast\tother\tother-first\tother-last\toverlap-x\toverlap-y");
        for (const auto& change : changes_) {
            edits<<change.target<<'\t'<<change.goal.x<<'\t'<<change.goal.y<<'\t'<<change.result<<'\t';
            if (change.origin) edits<<change.origin->x<<'\t'<<change.origin->y;
            else edits<<'\t';
            edits<<'\t'<<(change.candidate ? change.candidate->tile : -1)<<'\t'<<change.first<<'\t'<<change.last<<'\t';
            if (change.other) edits<<*change.other<<'\t'<<change.otherFirst<<'\t'<<change.otherLast;
            else edits<<"\t\t";
            if (change.overlap) edits<<'\t'<<change.overlap->x<<'\t'<<change.overlap->y;
            else edits<<"\t\t";
            edits<<'\n';
        }
    }
    for (const auto& path : sections_) {
        const auto id=path.Id();
        const auto guide=path.Guide();
        sections.push_back(path.Section());
        auto& trace=traces[id];
        trace.push_back(InterfacePoint(path.Entry()));
        for (auto at : guide) trace.push_back(at+at);
        trace.push_back(InterfacePoint(path.Exit()));
        sources<<id<<'\t'<<path.source_<<'\t'<<path.first_<<'\t'<<path.first_+guide.size()<<'\n';
        for (std::size_t i=0; i<path.Ends().size(); ++i) if (path.Ends()[i].IsStop()) {
            if (!permits.is_open()) permits=Table(directory/(prefix+"stop-permits.tsv"),"node\treason");
            permits<<path.nodes_[i]<<'\t'<<path.reasons_[i]<<'\n';
        }
        limits<<id<<"\trange\t\t\t"<<path.Range()<<'\n';
        if (path.AllowsSupport()) limits<<id<<"\tallow-support\t\t\t1\n";
        if (path.LevelOnly()) limits<<id<<"\tlevel-only\t\t\t"<<path.Level()<<'\n';
        for (const auto at : path.Excluded()) limits<<id<<"\texclude\t"<<at.x<<'\t'<<at.y<<"\t\n";
        const auto record=[&](Point at) { contacts<<id<<'\t'<<at.x<<'\t'<<at.y<<'\n'; };
        for (std::size_t i=0; i<guide.size(); ++i) {
            const auto at=guide[i];
            points<<id<<'\t'<<at.x<<'\t'<<at.y<<'\n';
            if (i || path.Closed()) VisitVertexContacts(i ? guide[i-1] : guide.back(),at,record);
            record(at);
        }
    }
    auto references=Table(directory/(prefix+"path-references.tsv"),"route\tsection\tfirst\tpast");
    for (std::size_t i=0; i<routes_.size(); ++i) for (const auto& use : routes_[i]) {
        const auto past=use.first+Part(use.section).Guide().size();
        references<<i<<'\t'<<use.section<<'\t'<<use.first<<'\t'<<past<<'\n';
    }
    SavePathSections(domain,directory,prefix,sections,routes_,traces);
}

void SavePathIntersections(const std::filesystem::path& directory,std::span<const PathIntersection> crossings,const char* file)
{
    auto out=Table(directory/file,
        "section\tstation\tcontour\tedge\tfrom-x\tfrom-y\tto-x\tto-y\tfrom-level\tto-level\tfrom-owner\tto-owner");
    for (const auto& c : crossings)
        out<<c.section<<'\t'<<c.station<<'\t'<<c.contour<<'\t'<<c.edge<<'\t'
            <<c.from.x<<'\t'<<c.from.y<<'\t'<<c.to.x<<'\t'<<c.to.y<<'\t'
            <<c.fromLevel<<'\t'<<c.toLevel<<'\t'<<c.fromOwner<<'\t'<<c.toOwner<<'\n';
}

void SavePassageBindings(const std::filesystem::path& directory,std::span<const PathIntersection> crossings,
    const RampPlan& plan)
{
    auto out=Table(directory/"path-bindings.tsv",
        "node\tsection\tstation\tcontour\tedge\tfirst\tlast\tin-x\tin-y\tin-dir\tout-x\tout-y\tout-dir\tlow\thigh");
    for (const auto& ramp : plan.ramps) if (ramp.pathNode) {
        const auto& hit=crossings.front();
        const auto binding=RampConnection(ramp);
        out<<*ramp.pathNode<<'\t'<<hit.section<<'\t'<<hit.station<<'\t'<<hit.contour<<'\t'<<hit.edge
            <<'\t'<<ramp.first<<'\t'<<ramp.last;
        for (const auto port : binding.ports) out<<'\t'<<port.cell.x<<'\t'<<port.cell.y<<'\t'<<port.facing;
        out<<'\t'<<ramp.datum<<'\t'<<ramp.datum+ramp.shape->passage->ports.back().elevation<<'\n';
        crossings=crossings.subspan(1);
    }
}

void SavePathClearance(const std::filesystem::path& directory,const std::set<Point>& footprint,
    const FootprintAvoidance& edit,const std::map<Point,std::string>& owners,std::span<const CurveFootprint> faces,
    const HeightField& ground,const CurveRegionValues& wet,std::span<const Contour> original)
{
    auto exposed=Table(directory/"clearance-faces.tsv","kind\tsource\tpart\tx\ty\tlevel\tcurve\thigh-x\thigh-y\tnormal");
    for (const auto& f : faces) if (f.fixture && f.anchor && f.anchor->root) {
        const auto& id=*f.fixture;
        const auto& anchor=*f.anchor;
        const auto& root=*anchor.root;
        const auto& rim=original[anchor.curve];
        const auto side=ProfileFor(rim).SurfaceForSide(rim,anchor.side);
        for (auto p : f.body)
            exposed<<id.Name()<<'\t'<<id.source<<'\t'<<id.part<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<side.level
                <<'\t'<<anchor.curve<<'\t'<<root.high.x<<'\t'<<root.high.y<<'\t'<<root.outward<<'\n';
    }
    auto claims=Table(directory/"path-clearance.tsv","x\ty\tlevel\towner");
    for (auto p : footprint)
        claims<<p.x<<'\t'<<p.y<<'\t'<<ground.Level(p)<<'\t'<<(wet.empty() ? 0 : wet[ground.Index(p)])<<'\n';
    auto out=Table(directory/"clearance-edits.tsv","result\tcontour\tx\ty\tdepth\towner");
    for (auto [id,p,depth] : edit.moved) out<<"move\t"<<id<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<depth<<"\t\n";
    for (auto p : edit.blocked) {
        const auto lock=edit.lockedDepth.find(p);
        out<<"blocked\t\t"<<p.x<<'\t'<<p.y<<'\t'<<(lock==edit.lockedDepth.end() ? -1 : lock->second)
            <<'\t'<<owners.at(p)<<'\n';
    }
}
}
