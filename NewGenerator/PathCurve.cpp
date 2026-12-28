#include "PathCurve.h"
#include "ContourEdit.h"
#include "TerrainRules/AccessGroups.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
int ProjectionRadius(const PathProfile& profile)
{
    return std::max(profile.lanes,(profile.cellsPerBend+3)/4);
}

// Convert an open vector stroke into ordered guide stations. Only the
// stroke and the material's directions/turn spacing enter this projection.
// The network still owns all crossings, end pieces and grade changes.
std::vector<Point> SketchStations(std::span<const Point> knots,const PathProfile& profile)
{
    std::vector<Point> line;
    auto append=[&](Point p,int) {
        if (!line.empty() && p==line.back()) return;
        if (line.size()>1 && p==line[line.size()-2]) line.pop_back();
        else line.push_back(p);
        if (line.size()>16384) throw std::runtime_error("drawn road too long");
    };
    // Sample at unit stations so a long straight leg and a densely
    // sampled curve carry equal weight per unit of physical distance.
    std::vector<Point> samples;
    int length=0;
    for (std::size_t i=1;i<knots.size();++i) {
        const Point a=knots[i-1],d=knots[i]-a;
        const int dx=std::abs(d.x),dy=std::abs(d.y),steps=std::max(dx,dy);
        length+=dx+dy;
        if (length>16384) throw std::runtime_error("drawn road too long");
        for (int j=0;j<steps;++j)
            samples.push_back({a.x+int(std::lround(double(d.x)*j/steps)),a.y+int(std::lround(double(d.y)*j/steps))});
    }
    samples.push_back(knots.back());
    if (profile.directions==8 || FollowsGridAxes(knots)) {
        for (auto p:samples) append(p,0);
    } else {
        // Project to alternating axis runs. Keep a single straight
        // section as long as its transverse spread fits the same band.
        // Unlike equally spaced corners, the band never forces a bend
        // where the drawing already follows the native road direction.
        const int pitch=std::max(1,profile.cellsPerBend);
        const int radius=ProjectionRadius(profile);
        const auto initial=samples[std::min(int(samples.size())-1,pitch)]-samples.front();
        const bool alongX=std::abs(initial.x)>=std::abs(initial.y);
        bool horizontal=alongX;
        std::vector<int> tracks;
        for (std::size_t i=0;i<samples.size() && int(tracks.size())<=length/pitch;) {
            const auto across=[&](Point p) { return horizontal ? p.y : p.x; };
            int lo=across(samples[i]),hi=lo;
            const int spread=tracks.empty() ? radius : 2*radius;
            do {
                const int v=across(samples[i]);
                if (std::max(v,hi)-std::min(v,lo)>spread) break;
                lo=std::min(lo,v);
                hi=std::max(hi,v);
                ++i;
            } while (i<samples.size());
            const int middle=(lo+hi)/2,end=across(samples.back());
            int coord=tracks.empty() ? across(samples.front()) : middle;
            if (!tracks.empty() && (i==samples.size() || int(tracks.size())==length/pitch ||
                std::abs(coord-end)<profile.lanes*2)) coord=end;
            tracks.push_back(coord);
            horizontal=!horizontal;
        }
        auto from=knots.front();
        horizontal=alongX;
        for (std::size_t i=1;i<tracks.size();++i) {
            const Point to=horizontal ? Point{tracks[i],from.y} : Point{from.x,tracks[i]};
            VisitGridLegs(from,to,horizontal,append);
            horizontal=!horizontal;
            from=to;
        }
        VisitGridLegs(from,knots.back(),horizontal,append);
        append(knots.back(),0);
    }
    if (line.size()<4) throw std::runtime_error("drawn road needs room for both terminals");
    return line;
}

// Use the separation of the opposite targets for the transverse span.
std::vector<Point> CircuitGuide(const MapDomain& domain,CliffPort from,CliffPort opposite)
{
    const int heading=from.facing^2;
    const auto along=GridStep(heading), delta=opposite.cell-from.cell;
    if (opposite.facing!=heading || delta==Point{} || delta.x*along.x+delta.y*along.y)
        throw std::runtime_error("loop needs opposite tangents across the two targets");
    const int span=std::max(std::abs(delta.x),std::abs(delta.y));
    const int turn=along.x*delta.y>along.y*delta.x ? 1 : 3;
    const int normal=heading/4*4+(heading+turn)%4;
    std::vector<Point> line;
    const auto visit=[&](Point at,int) {
        if (!domain.Contains(at)) throw std::runtime_error("loop guide leaves the map");
        line.push_back(at);
    };
    auto at=from.cell;
    for (int reverse : {0,2}) {
        VisitGridSteps(at,heading^reverse,span/2,visit);
        VisitGridSteps(at,normal^reverse,span,visit);
        VisitGridSteps(at,heading^reverse^2,span/2,visit);
    }
    if (line.size()<4 || at!=from.cell || line[line.size()/2]!=opposite.cell)
        throw std::runtime_error("loop targets cannot form a circuit");
    return line;
}

// Two parallel terminal rays need not meet each other. Their intersections
// with the same guide supply the intervening directed arc. This only uses
// original stations, before proposing any junctions or choosing materials.
std::vector<Point> ViaGuide(const PathCurve& path,const PathCurve& carrier)
{
    const auto guide=carrier.Guide();
    if (guide.empty() || carrier.Closed() || path.Level()!=carrier.Level()) return {};
    const auto from=carrier.Project(path.Entry()),to=carrier.Project(path.Exit());
    if (!from || !to || *from==*to) return {};
    std::vector<Point> line;
    const auto append=[&](Point at,int) { line.push_back(at); };
    const auto leg=[&](Point start,int facing,Point finish) {
        const auto d=finish-start;
        VisitGridSteps(start,facing,std::max(std::abs(d.x),std::abs(d.y)),append);
    };
    leg(path.Entry().cell,path.Entry().facing^2,guide[*from]);
    const auto step=*from<*to ? 1 : -1;
    for (int i=*from; i!=*to; i+=step) {
        const auto d=guide[i+step]-guide[i];
        if (path.Profile().directions==4 && d.x && d.y) return {};
        line.push_back(guide[i]);
    }
    leg(guide[*to],path.Exit().facing,path.Exit().cell);
    line.push_back(path.Exit().cell);
    return line;
}
}

bool FollowsGridAxes(std::span<const Point> guide)
{
    return std::ranges::adjacent_find(guide,[](Point a,Point b) {
        return a.x!=b.x && a.y!=b.y;
    })==guide.end();
}

// Older SVGs used smooth samples even for highways. Project once at the
// drawing boundary, so the editor, exported guide and native planner all
// see the same corners. Preserve a stem's contact with the *drawn* road
// when its carrier moves. A through stroke has no such endpoint.
void ProjectDrawnRoads(const MapDomain& domain,std::span<DrawnRoad> roads)
{
    const auto& profile=CliffRules::Highway();
    std::vector<std::vector<Point>> originals(roads.size());
    for (std::size_t i=0;i<roads.size();++i) {
        auto& road=roads[i];
        if (!road.highway || FollowsGridAxes(road.guide)) continue;
        originals[i].swap(road.guide);
        const auto stations=SketchStations(originals[i],profile);
        road.guide.push_back(stations.front());
        for (std::size_t j=1;j+1<stations.size();++j)
            if (stations[j]-stations[j-1]!=stations[j+1]-stations[j]) road.guide.push_back(stations[j]);
        road.guide.push_back(stations.back());
    }
    const int reach=(profile.lanes+1)/2;
    const auto touches=[&](Point p,std::span<const Point> line) {
        for (std::size_t k=1;k<line.size();++k) {
            const auto d=line[k]-line[k-1],v=p-line[k-1];
            const auto t=std::clamp(double(v.x*d.x+v.y*d.y)/(d.x*d.x+d.y*d.y),0.,1.);
            const double dx=v.x-t*d.x,dy=v.y-t*d.y;
            if (dx*dx+dy*dy<=reach*reach) return true;
        }
        return false;
    };
    // Compute all changes against the same set of uncut axes. A
    // previous contact must not move the next one in drawing order.
    std::vector<std::pair<Point*,Point>> changes;
    for (std::size_t i=0;i<roads.size();++i) {
        auto& branch=roads[i];
        if (!branch.highway) continue;
        auto& g=branch.guide;
        for (int end:{0,1}) {
            auto& tip=end ? g.back() : g.front();
            if (!domain.Contains(tip)) continue;
            const auto from=end ? g[g.size()-2] : g[1];
            const auto step=tip-from;
            auto at=tip;
            int best=reach+ProjectionRadius(profile)+1;
            for (std::size_t j=0;j<roads.size() && best;++j) {
                if (i==j || !roads[j].highway) continue;
                const auto& host=roads[j].guide;
                // A carrier that already follows the grid can only
                // receive a tip on its own lanes. Only a stroke that
                // originally touched a displaced road may travel farther.
                const bool follows=!originals[j].empty() && touches(tip,originals[j]);
                for (std::size_t k=1;k<host.size();++k) {
                    const auto a=host[k-1],b=host[k];
                    const Point p=step.x ? Point{a.x,tip.y} : Point{tip.x,a.y};
                    if ((step.x ? a.x!=b.x : a.y!=b.y) ||
                        !domain.Contains(p) ||
                        (step.x ? (p.y<=std::min(a.y,b.y) || p.y>=std::max(a.y,b.y))
                                : (p.x<=std::min(a.x,b.x) || p.x>=std::max(a.x,b.x))) ||
                        double(p.x-from.x)*step.x+double(p.y-from.y)*step.y<=0) continue;
                    const auto travel=std::abs(p.x-tip.x)+std::abs(p.y-tip.y);
                    if (travel<best && (travel<=reach || follows)) { best=travel; at=p; }
                }
            }
            if (at!=tip) changes.emplace_back(&tip,at);
        }
    }
    for (const auto& [tip,at]:changes) *tip=at;
}

void AppendDrawnDemands(const MapDomain& domain,std::span<const DrawnRoad> roads,
    std::vector<PathDemand>& demands)
{
    const auto initial=demands.size();
    for (const auto& road:roads) {
        const auto& profile=road.highway ? CliffRules::Highway() : CliffRules::Trail();
        const auto line=SketchStations(road.guide,profile);
        const auto before=demands.size();
        bool touches=false;
        // Clip ordered stations, never individual control points. A stroke
        // leaving and re-entering the diamond has no road between its exits.
        for (std::size_t i=0;i<line.size();) {
            if (!domain.Contains(line[i])) { ++i; continue; }
            const auto first=i;
            do { ++i; } while (i<line.size() && domain.Contains(line[i]));
            touches=true;
            if (i-first<4) continue; // a grazing contact has no editable span
            if (demands.size()-initial>=256) throw std::runtime_error("too many road requests");
            DrawnReach reach;
            reach.stations.assign(line.begin()+first,line.begin()+i);
            if (first) reach.outward[0]=line[first-1]-line[first];
            if (i<line.size()) reach.outward[1]=line[i]-line[i-1];
            demands.push_back({std::move(reach),profile});
        }
        if (demands.size()==before) throw std::runtime_error(touches ?
            "drawn road needs room for both terminals" : "road outside map");
    }
}

std::optional<int> PathCurve::Project(CliffPort ray) const
{
    const auto dir=GridStep(ray.facing^2);
    for (int i=0; i<int(guide_.size()); ++i) {
        const auto delta=guide_[i]-ray.cell;
        if (delta.x*dir.y==delta.y*dir.x && delta.x*dir.x+delta.y*dir.y>0) return i;
    }
    return {};
}

PathIncidence::PathIncidence(std::span<const PathSection> sections)
{
    const auto count=sections.empty() ? 0 : sections.back().id+1;
    AccessGroups network(count),material(count);
    for (const auto& part : sections) sections_.emplace(part.id,&part);
    std::map<CliffPort,Tip> bound;
    for (const auto& part : sections) for (int i=0; i<2; ++i) {
        const auto& end=part.ends[i];
        if (end.fixed && !end.IsStop()) bound.emplace(end.socket,Tip{part.id,i});
    }
    for (const auto& [socket,tip] : bound) {
        const auto& part=Section(tip.section);
        const auto& end=part.ends[tip.end];
        const auto& shape=*end.fixed;
        if (Across(socket)!=end.Mouth() || part.profile.family!=end.Material()) continue;
        for (std::size_t out=0; out<shape.ports.size(); ++out) {
            if (!shape.Connects(end.port,out)) continue;
            const auto target=bound.find(Across(At(shape.ports[out].seam,end.Origin())));
            if (target==bound.end()) continue;
            const auto& next=Section(target->second.section);
            const auto& mate=next.ends[target->second.end];
            if (mate.Datum(next.EndLevel(target->second.end))!=end.Datum(part.EndLevel(tip.end)) || mate.fixed!=end.fixed || mate.Origin()!=end.Origin()
                || mate.port!=out || next.profile.family!=mate.Material()) continue;
            moves.emplace(std::pair{socket,out},target->second);
            network.Join(int(part.id),int(next.id));
            if (!shape.IsGrade() && !shape.IsSpan() && part.profile.family==next.profile.family) material.Join(int(part.id),int(next.id));
        }
    }
    for (std::size_t i=0; i<count; ++i) {
        connected.push_back(network.Root(int(i)));
        sameMaterial.push_back(material.Root(int(i)));
    }
}

std::size_t PathGraph::Slot(std::size_t id) const
{
    const auto it=std::ranges::lower_bound(sections_,id,{},&PathCurve::Id);
    if (it==sections_.end() || it->Id()!=id) throw std::logic_error("missing path entity");
    return it-sections_.begin();
}

PathMaterials PathGraph::Materials(std::span<const PathDemand> demands)
{
    PathMaterials materials;
    for (const auto& demand : demands) {
        materials.highway|=demand.profile.family==BoundaryFamily::Highway;
        materials.trail|=demand.profile.family==BoundaryFamily::Trail;
    }
    return materials;
}

PathGraph PathGraph::Plan(const HeightField& domain,std::span<const PathDemand> demands,
    std::span<const PathFixture> terminals)
{
    PathGraph graph;
    for (const auto& demand : demands) {
        std::optional<std::size_t> target;
        const auto id=demand.access ? graph.access_.size() : graph.sections_.size();
        auto curve=PathCurve::ReadDemand(domain,id,demand,terminals,target);
        if (demand.access) graph.access_.push_back(std::move(curve));
        else if (target) graph.proposals_.push_back({*target,std::move(curve)});
        else {
            if (const auto* link=std::get_if<DistrictLink>(&demand.source)) {
                graph.districts_.emplace(id,*link);
                curve.ReadTerminalLevels(domain);
            } else if (curve.drawn_) curve.ReadTerminalLevels(domain);
            graph.routes_.push_back({{id}});
            graph.sections_.push_back(std::move(curve));
        }
    }
    // Resolve requested through service only after all remote targets are
    // available. The demand names another route, never a cut or an image.
    for (auto& path : graph.sections_) if (path.via_) {
        if (*path.via_==path.Id() || *path.via_>=graph.sections_.size())
            throw std::runtime_error("invalid required through route");
        path.Through(graph.sections_[*path.via_]);
    }
    for (auto& path : graph.sections_) if (path.Guide().empty()) {
        for (const auto& carrier : graph.sections_) {
            path.guide_=ViaGuide(path,carrier);
            if (!path.Guide().empty()) break;
        }
        if (path.Guide().empty()) throw std::runtime_error("guide cannot meet the requested terminal directions");
    }
    graph.nextNode_=2*graph.routes_.size();
    return graph;
}

int PathGraph::StationLevel(const PathCurve& part,std::size_t station) const
{
    auto it=grades_.upper_bound({part.source_,part.first_+station});
    if (it==grades_.begin() || (--it)->first.first!=part.source_ || it->first.second<part.first_-part.inset_[0])
        return part.Level();
    return it->second;
}

// Trace the contiguous common arc in the direction of the second guide.
// A single shared station is a crossing, not a segment.
static std::size_t CommonLength(std::span<const Point> a,std::span<const Point> b,std::size_t i,std::size_t j)
{
    const auto first=j;
    const bool forward=i+1<a.size() && j+1<b.size() && a[i+1]==b[j+1];
    while (j+1<b.size() && (forward ? i+1<a.size() : i>0)) {
        i=forward ? i+1 : i-1;
        if (a[i]!=b[j+1]) break;
        ++j;
    }
    return j-first;
}

std::optional<Point> PathGraph::CommonEnd(std::span<const Point> a,std::span<const Point> b,Point start)
{
    const auto i=std::ranges::find(a,start)-a.begin(),j=std::ranges::find(b,start)-b.begin();
    if (i==std::ssize(a) || j==std::ssize(b)) return {};
    const auto length=CommonLength(a,b,i,j);
    if (!length) return {};
    return b[j+length];
}

PathGraph PathGraph::BetweenSockets(MapDomain& map,const PathProfile& profile,int level,
    std::array<CliffPort,2> mouths,std::vector<Point> guide,std::array<int,2> retained,
    std::optional<PathEnd> exit)
{
    PathGraph graph;
    PathCurve path(0,profile);
    path.level_=level;
    path.retainedBalance_=retained;
    path.guide_=std::move(guide);
    for (int i : {0,1}) path.ends_[i]={mouths[i].cell,Across(mouths[i])};
    if (exit) {
        path.ends_[1]=*exit;
        path.exits_[1].movable=true;
    }
    if (path.guide_.empty() || path.guide_.front()!=path.Entry().cell || path.guide_.back()!=path.Exit().cell)
        throw std::logic_error("path guide lost its original mouths");
    path.intervals_=PathIntervals(int(path.guide_.size()),{PathRun::Land,level});
    graph.sections_.push_back(std::move(path));
    FixtureLayout::Curves curves;
    curves.emplace(CurveId{CurveId::Path,0},CurveRecord{int(graph.sections_.front().Guide().size()),false,{}});
    map.fixtures.Connect(std::move(curves));
    return graph;
}

void PathGraph::PlanLinks()
{
    // A later bank service contributes only new contacts. Retain the
    // complete guides and the cuts of all previously registered routes.
    const auto first=originals_.size();
    for (const auto& part : sections_) if (part.source_==originals_.size()) {
        auto found=sharedHighways_.find(part.source_);
        if (found==sharedHighways_.end()) { originals_.push_back(part); continue; }
        // Carry actual apron and exit profiles back to the logical
        // route. Each user sees the same physical bridge interval.
        auto& route=found->second;
        const auto& uses=routes_.at(part.source_);
        // A tee can split an axis before its boundary decks have a
        // level. The two exit demands come from the outer intervals,
        // not the provisional sea level at the unsplit terminals.
        const auto& head=Part(uses.front().section);
        const auto& tail=Part(uses.back().section);
        if (!route.Ends()[1].fixed) route.finishLevel_=tail.EndLevel(uses.back().End());
        if (!route.Ends()[0].fixed) route.level_=head.EndLevel(uses.front().Begin());
        route.intervals_=PathIntervals(int(route.Guide().size()),{PathRun::Land,part.Level()});
        for (const auto& use : uses) {
            const auto& section=Part(use.section);
            for (auto [at,run] : section.Intervals().Starts()) {
                const auto bounds=section.Intervals().Range(at);
                const int base=int(use.first);
                route.intervals_.Set({base+bounds.first,base+bounds.last},run);
            }
        }
        originals_.push_back(std::move(route));
    }
    sharedHighways_.clear();
    std::vector<Proposal> meetings;
    for (const auto& line : std::span(originals_).subspan(first)) {
        for (const auto& previous : std::span(originals_).first(line.source_)) {
            if (routes_[line.source_].size()>1 && std::ranges::any_of(routes_[line.source_],[&](const auto& use) {
                return std::ranges::find(routes_[previous.source_],use.section,&PathUse::section)!=routes_[previous.source_].end();
            })) continue;
            const auto a=line.Guide(),b=previous.Guide();
            for (std::size_t i=0; i<a.size(); ++i) {
                const auto hit=std::ranges::find(b,a[i]);
                if (hit==b.end() || StationLevel(line,i)!=StationLevel(previous,hit-b.begin())) continue;
                // Treat each contiguous common reach as one contact.
                // The same pair may meet again beyond a bend.
                const auto length=CommonLength(b,a,hit-b.begin(),i);
                // A bank-to-bank section can already own both tees.
                const auto* left=Locate(previous.source_,a[i]);
                const auto* right=Locate(line.source_,a[i]);
                if (!left || left!=right)
                    meetings.push_back({previous.source_,line.source_,a[i],length});
                i+=length;
            }
        }
    }
    // Cut the outside forks first. A nested fork then splits the one
    // shared section for all its users, before any transverse crossing.
    std::ranges::stable_sort(meetings,std::greater{},&Proposal::common);
    proposals_.insert(proposals_.begin(),meetings.begin(),meetings.end());
}

// Keep map exits on the full route. Only the travel query is clipped
// to the playable rectangle. Never skip an obstructed first cell.
std::array<Point,2> PathCurve::TravelGoals(const MapDomain& domain) const
{
    std::array<Point,2> goals{ends_[0].terminal,ends_[1].terminal};
    if (!closed_) for (int end=0; end<2; ++end) {
        // A drawn or generated cap may sit in the decorative margin, short of an
        // actual edge exit. Keep its artwork, but measure the playable
        // part of this route just as for an open exit. Fixed structural
        // mouths and explicit demand-file stops remain exact goals.
        if ((ends_[end].fixed && !((drawn_ || clipStops_) && ends_[end].IsStop())) ||
            domain.InsideLocalSize(goals[end],EndLevel(end))) continue;
        // A clipped approach can reach LocalSize halfway across a span
        // or grade. Only an actual dry landing is a walking vertex.
        for (int i=0; i<int(guide_.size()); ++i) {
            const int at=end ? int(guide_.size())-1-i : i;
            const auto p=guide_[at];
            int level=EndLevel(end);
            if (intervals_.Size()==int(guide_.size())) {
                const auto run=intervals_.At(at);
                if (run.form!=PathRun::Land) continue;
                level=run.level;
                const auto cut=intervals_.Range(at);
                if ((cut.first && intervals_.At(cut.first-1).level!=level && at-cut.first<2)
                    || (cut.last+1<intervals_.Size() && intervals_.At(cut.last+1).level!=level && cut.last-at<2)) continue;
            }
            if (domain.InsideLocalSize(p,level)) {
                goals[end]=p;
                break;
            }
        }
    }
    return goals;
}

// Include terminal nodes: a bridge to the map edge has only one
// adjacent section, so it is absent from the through-passage itinerary.
bool PathGraph::DrawnNode(std::size_t node) const
{
    for (std::size_t i=0;i<routes_.size() && i<originals_.size();++i) if (originals_[i].drawn_)
        for (const auto& use:routes_[i]) {
            const auto& ends=Part(use.section).nodes_;
            if (ends[0]==node || ends[1]==node) return true;
        }
    return false;
}

// The route owns its remote goals. A shared passage can keep the same
// sockets when a different set of routes uses it after an edit.
std::vector<RouteTrip> PathGraph::PassageGoals(const MapDomain& domain,std::size_t node,bool drawnOnly) const
{
    std::vector<RouteTrip> goals;
    for (std::size_t id=0; id<routes_.size(); ++id) {
        if (drawnOnly && (id>=originals_.size() || !originals_[id].drawn_)) continue;
        const auto& route=routes_[id];
        for (std::size_t i=1; i<route.size(); ++i) {
            const auto& use=route[i];
            if (Part(use.section).nodes_[use.Begin()]!=node) continue;
            const auto& incoming=route[i-1];
            const auto& entry=Part(incoming.section).Ends()[incoming.End()];
            auto gates=originals_[id].TravelGoals(domain);
            for (int end : {0,1}) {
                const auto& terminal=end ? route.back() : route.front();
                const auto& part=Part(terminal.section);
                const int side=end ? terminal.End() : terminal.Begin();
                const auto& mouth=part.Ends()[side];
                // Receding shores can extend an exit deck beyond the
                // surveyed wet stations. Its first actual dry socket
                // is the remote walk goal, never a cell below the deck.
                if (mouth.fixed && mouth.fixed->exitsMap &&
                    domain.InsideLocalSize(mouth.socket.cell,part.EndLevel(side))) gates[end]=mouth.socket.cell;
            }
            goals.push_back({id,gates,i,entry.port==1,originals_[id].drawn_});
            break;
        }
    }
    return goals;
}

bool PathGraph::HasFixtures() const
{
    return std::ranges::any_of(sections_,&PathCurve::HasFixtures);
}

void PathGraph::RecordPaving(std::span<const PathSection> sections)
{
    if (paved_.size()+sections.size()!=sections_.size()) throw std::logic_error("incomplete paving batch");
    for (const auto& physical : sections) {
        const auto& line=sections_[paved_.size()];
        if (physical.id!=line.Id()) throw std::logic_error("misordered paving batch");
        auto& part=paved_.emplace_back(line.Section());
        for (int i=0; i<2; ++i) if (physical.ends[i]!=part.ends[i]) {
            if (!line.Movable(i) || physical.ends[i].fixed) throw std::logic_error("changed fixed path terminal");
            part.ends[i]=physical.ends[i];
        }
    }
}

PathEnd PathEnd::AtBoundary(const MapDomain& domain,CliffPort socket,const CliffShape& shape,Point origin)
{
    if (shape.DirectExit(domain.Bounds(),origin,socket)) return {socket.cell,socket};
    const auto hit=shape.EdgeContact(domain.Bounds(),origin,socket.cell);
    if (!hit) throw std::runtime_error("unconnected path socket at ("+
        std::to_string(socket.cell.x)+","+std::to_string(socket.cell.y)+")");
    // Keep the center cell for a clipped multi-lane exit when it exists.
    auto center=socket.cell;
    for (int i=0; i<shape.portWidth/2 && !domain.Contains(center); ++i)
        center=center+GridStep(socket.facing^2);
    if (domain.Bounds().PerimeterCell(center) &&
        std::ranges::find(shape.frames,center-origin,&CliffFrame::offset)!=shape.frames.end()) return {center,socket};
    return {*hit,socket};
}

PathEnd PathEnd::ToBoundary(const MapDomain& domain,Point start,int facing,int lanes)
{
    const auto step=GridStep(facing);
    while (domain.Contains(start+step)) start=start+step;
    PathEnd result{start,{start,facing,CliffPort::Center}};
    auto& port=result.socket;
    // The outermost visible row may contain a side lane only.
    while (VisibleCrossSection(domain,Across(port),lanes)) port.cell=Across(port).cell;
    return result;
}

std::optional<PathEnd> PathEnd::Stop(const MapDomain& domain,std::span<const PathFixture> terminals,
    BoundaryFamily family,CliffPort anchor,const std::function<bool(Point)>& available,std::optional<int> gap)
{
    for (const auto& image : terminals) {
        if (!image.IsStop()) continue;
        const auto& port=image.ports.front();
        if (port.family!=family || port.seam.facing!=anchor.facing) continue;
        auto mouth=anchor;
        if (gap) {
            // Measure open rows from the anchor to the nearest actual frame.
            const auto step=GridStep(anchor.facing);
            int nearest=0;
            for (const auto& frame : image.frames) {
                const auto p=frame.offset-port.seam.cell;
                nearest=std::min(nearest,p.x*step.x+p.y*step.y);
            }
            const int offset=*gap+1-nearest;
            mouth.cell=anchor.cell+Point{step.x*offset,step.y*offset};
        }
        const PathEnd end{mouth.cell,Across(mouth),&image};
        if (std::ranges::all_of(image.frames,[&](const auto& frame) {
            const auto p=end.Origin()+frame.offset;
            return !domain.Contains(p) || (p!=end.socket.cell && available(p));
        })) return end;
    }
    return {};
}

PathCurve PathCurve::ReadDemand(const MapDomain& domain,std::size_t id,const PathDemand& demand,
    std::span<const PathFixture> terminals,std::optional<std::size_t>& target)
{
    const auto& profile=demand.profile;
    std::ifstream in;
    const auto* link=std::get_if<DistrictLink>(&demand.source);
    const auto* sketch=std::get_if<DrawnReach>(&demand.source);
    const auto* file=std::get_if<std::filesystem::path>(&demand.source);
    if (file) in.open(*file);
    if (file && (in>>std::ws).peek()=='b') {
        std::string type;
        std::size_t route;
        if (!(in>>type>>route) || type!="branch") throw std::runtime_error("expected branch and target route");
        target=route;
    }
    PathCurve result(id,profile);
    result.allowSupport_=(link || sketch) && !demand.access;
    result.drawn_=sketch!=nullptr;
    if (sketch) result.guide_=sketch->stations;
    const std::size_t count=target ? 1 : 2;
    for (std::size_t i=0; i<count; ++i) {
        auto& end=result.ends_[i].socket;
        if (link) {
            result.exits_[i].movable=true;
            end=link->ends[i];
            result.ends_[i].terminal=end.cell;
            continue;
        }
        if (sketch) {
            const auto& guide=result.guide_;
            const auto p=i ? guide.back() : guide.front();
            const auto step=sketch->outward[i].value_or(p-(i ? guide[guide.size()-2] : guide[1]));
            int facing=0;
            while (facing<profile.directions && GridStep(facing)!=step) ++facing;
            if (facing==profile.directions) throw std::logic_error("non-adjacent drawn road terminal");
            end={p,facing,CliffPort::Center};
            result.ends_[i].terminal=p;
            if (!ExitsMap(domain.Bounds(),end)) result.reasons_[i]="drawn";
            continue;
        }
        int inward,level;
        if (!(in>>end.cell.x>>end.cell.y>>inward>>level) || inward<0 || inward>=profile.directions || !domain.Contains(end.cell))
            throw std::runtime_error("expected two in-map terminals: x y inward level");
        end.facing=(profile.directions==8 ? FacingFromOctant(inward) : inward)^2;
        end.side=CliffPort::Center;
        result.ends_[i].terminal=end.cell;
        if (!i) result.level_=level;
        else if (level!=result.level_) result.finishLevel_=level;
    }
    std::string option;
    while (file && in>>option) {
        if (option=="loop") result.closed_=true;
        else if (option=="allow-support") result.allowSupport_=true;
        else if (option=="level-only") {
            if (result.finishLevel_) throw std::runtime_error("level-only route requires equal terminal elevations");
            result.levelOnly_=true;
        }
        else if (option=="via") {
            std::size_t route;
            if (target || result.via_ || !(in>>route)) throw std::runtime_error("expected one through route");
            result.via_=route;
        } else if (option=="stop") {
            int node;
            if (!(in>>node) || node<0 || node>1 || !result.reasons_[node].empty() || !(in>>result.reasons_[node]))
                throw std::runtime_error("expected stop, endpoint index and reason");
        } else if (option=="range") {
            if (!(in>>result.range_) || result.range_<0)
                throw std::runtime_error("expected a footprint range in map cells");
            result.range_=std::min(result.range_,2*domain.Extent());
        } else if (option=="exclude") {
            Point at;
            if (!(in>>at.x>>at.y) || !domain.Contains(at))
                throw std::runtime_error("expected an in-map excluded cell");
            result.excluded_.push_back(at);
        } else throw std::runtime_error("expected range, exclude, via, loop, stop, allow-support or level-only after two terminals");
    }
    if (demand.access && (target || result.closed_ || result.via_))
        throw std::runtime_error("walking goals cannot require a road junction or loop");
    if (target && (result.closed_ || !result.reasons_[1].empty()))
        throw std::runtime_error("branch must meet the original route");
    if (result.closed_) {
        result.nodes_[1]=result.nodes_[0];
        if (!result.reasons_[0].empty() || !result.reasons_[1].empty())
            throw std::runtime_error("a closed path has no endpoint to stop");
        result.guide_=CircuitGuide(domain,result.Entry(),result.Exit());
        const auto last=Across(result.Entry());
        result.ends_[1]={last.cell,last};
        return result;
    }
    std::set<Point> unavailable(result.excluded_.begin(),result.excluded_.end());
    for (std::size_t i=0; i<count; ++i) {
        auto& node=result.ends_[i];
        auto& end=node.socket;
        if (!result.reasons_[i].empty()) {
            // The requested cell is the mouth of the authorized end piece.
            // Only the opposite side of its seam belongs to the open arc.
            const CliffPort mouth{node.terminal,end.facing^2,CliffPort::Center};
            const auto stop=PathEnd::Stop(domain,terminals,profile.family,mouth,
                [&](Point p) { return !unavailable.contains(p); });
            if (!stop) throw std::runtime_error("no complete native stop at ("+
                std::to_string(mouth.cell.x)+","+std::to_string(mouth.cell.y)+")");
            node=*stop;
            for (const auto& frame : node.fixed->frames) {
                const auto at=node.Origin()+frame.offset;
                if (domain.Contains(at)) unavailable.insert(at);
            }
            continue;
        }
        if (demand.access) continue;
        if (!ExitsMap(domain.Bounds(),end))
            throw std::runtime_error("terminal does not point out of the map at ("+
                std::to_string(end.cell.x)+","+std::to_string(end.cell.y)+")");
        node=PathEnd::ToBoundary(domain,node.terminal,end.facing,profile.lanes);
    }
    if (target) return result;
    if (sketch) {
        // Stops own their mouth. At an open edge keep the last center
        // station plus any projected rows where only a side lane remains.
        if (result.ends_[0].IsStop()) result.guide_.erase(result.guide_.begin());
        else while (result.guide_.front()!=result.Entry().cell)
            result.guide_.insert(result.guide_.begin(),result.guide_.front()+GridStep(result.Entry().facing));
        if (result.ends_[1].IsStop()) result.guide_.pop_back();
        else while (result.guide_.back()!=result.Exit().cell)
            result.guide_.push_back(result.guide_.back()+GridStep(result.Exit().facing));
        if (result.guide_.front()!=result.Entry().cell || result.guide_.back()!=result.Exit().cell)
            throw std::logic_error("drawn road misses terminal socket");
    } else result.guide_=OpenGuide(result.Entry(),result.Exit());
    return result;
}

void PathCurve::Through(const PathCurve& carrier)
{
    if (Level()!=carrier.Level()) throw std::runtime_error("required shared segment on another level");
    const auto guide=carrier.Guide();
    if (Closed() || carrier.Closed() || guide.size()<2)
        throw std::runtime_error("missing through interval");
    if (auto projected=ViaGuide(*this,carrier); !projected.empty()) {
        guide_=std::move(projected);
        return;
    }
    // Parallel rays have no transverse meeting. Give each half the same
    // through target and tangent, then let the usual two-end construction
    // determine where each arm changes direction.
    const auto i=guide.size()/2;
    const auto step=guide[i]-guide[i-1],travel=Exit().cell-Entry().cell;
    const auto along=step.x*travel.x+step.y*travel.y;
    const auto at=guide.size()%2 ? guide[i] : std::min(guide[i-1],guide[i]);
    for (int facing=0; facing<profile_.directions; ++facing) {
        if (GridStep(facing)!=step) continue;
        const int heading=along<0 ? facing^2 : facing;
        auto before=OpenGuide(Entry(),{at,heading,CliffPort::Center});
        const auto after=OpenGuide({at,heading^2,CliffPort::Center},Exit());
        if (before.empty() || after.empty()) break;
        before.insert(before.end(),after.begin()+1,after.end());
        guide_=std::move(before);
        return;
    }
    throw std::runtime_error("terminal rays cannot reach required route");
}

std::vector<Point> PathCurve::OpenGuide(CliffPort start,CliffPort finish)
{
    // Two opposite seams can bound the same editable station.
    if (start.cell==finish.cell && start.facing==(finish.facing^2)) return {start.cell};
    std::vector<Point> line;
    const bool horizontal=start.facing%2!=0;
    const auto append=[&](Point at,int) { line.push_back(at); };
    if (start.facing>=4 || finish.facing>=4) {
        // Intersect the two directed grid rays. With a diagonal, their
        // intersection can be half-integral and must be checked explicitly.
        const auto u=GridStep(start.facing^2), v=GridStep(finish.facing);
        const auto delta=finish.cell-start.cell;
        int first=std::max(std::abs(delta.x),std::abs(delta.y)), second=0;
        if (auto lengths=GridLegLengths(start.cell,u,finish.cell,v)) {
            first=lengths->first;
            second=lengths->second;
        }
        auto at=start.cell;
        VisitGridSteps(at,start.facing^2,first,append);
        VisitGridSteps(at,finish.facing,second,append);
        if (at!=finish.cell) return {};
    } else if (start.facing==(finish.facing^2)) {
        // Opposite ends on different axes need a transverse leg.
        // Use the same bisector in either travel direction.
        const Point middle{(start.cell.x+finish.cell.x)/2,(start.cell.y+finish.cell.y)/2};
        const auto offset=horizontal ? Point{middle.x,finish.cell.y} : Point{finish.cell.x,middle.y};
        VisitGridLegs(start.cell,offset,horizontal,append);
        VisitGridLegs(offset,finish.cell,horizontal,append);
    } else VisitGridLegs(start.cell,finish.cell,horizontal,append);
    line.push_back(finish.cell);
    if (line.size()<2 || line[1]-line.front()!=GridStep(start.facing^2)
        || line.back()-line[line.size()-2]!=GridStep(finish.facing))
        return {};
    return line;
}

}
