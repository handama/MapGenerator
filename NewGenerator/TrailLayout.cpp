#include "GroundBridge.h"
#include "../MapGenerator/MapGenMacroTerrain.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/RampGeometry.h"
#include <algorithm>
#include <fstream>
#include <execution>
#include <exception>
#include <queue>
#include <limits>

namespace NewGenerator
{
namespace
{
LocalWalkGraph Walking(const TerrainPlan& terrain,const RampPlan& plan,std::span<const WaterBridgePlacement> bridges)
{
    const std::vector<RampPlacement> ramps(plan.ramps.begin(),plan.ramps.end());
    LocalWalkGraph walk(terrain.levels,terrain.wet,ramps);
    for (const auto& b : bridges) walk.Attach(b);
    return walk;
}

int Radius(Point a,Point b) { return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y)); }
Point Times(Point u,int n) { return {u.x*n,u.y*n}; }

struct Fork {
    Point at,step;
    std::size_t target;
    bool highway;
    Point Start() const { return at+Times(step,7); }
};
struct Arm {
    std::vector<Point> points;
    std::optional<Fork> fork;
    std::optional<PathEnd> terminal;
};

// Distances here describe spacing from other guides and room at a
// fixed mouth. Surface and owner always come from the current curves.
class TrailSpace {
    // Measure to guides before paving. Leave room for a terminal image,
    // the other road's outer lane and the curve's lateral displacement.
    static constexpr int tipGap=18;
    static constexpr int stopWalk=20;
    const TerrainPlan& terrain;
    const HeightField& map;
    const CliffRules& rules;
    LocalWalkGraph& walk;
    std::vector<Point> network;
    std::map<std::pair<BoundaryFamily,Point>,std::vector<Point>> branches;
    std::uint32_t seed;
    CurveWave wave;
    int extent;
    std::vector<int> edge,road,tip;
    std::size_t Index(Point p) const { return map.Index(p); }
    void Mark(std::vector<int>& field,Point p,int radius) {
        for (int y=-radius;y<=radius;++y) for (int x=-radius;x<=radius;++x) {
            const auto q=p+Point{x,y};
            if (map.Contains(q)) field[Index(q)]=std::min(field[Index(q)],Radius(p,q));
        }
    }
    bool Free(Point p) const {
        return map.Contains(p) && map.InsideLocalSize(p,map.Level(p))
            && (terrain.wet.empty() || !terrain.wet[Index(p)]) && !map.fixtures.All().body.contains(p);
    }
    bool Room(Point p) const {
        return Free(p) && edge[Index(p)]>=3 && tip[Index(p)]>tipGap;
    }
    bool Open(Point p) const { return Room(p) && road[Index(p)]>=6; }
    // The playable rectangle is an interior constraint. A final ray
    // may cross its margin to a visible, dry socket on the actual rim.
    std::optional<PathEnd> Outlet(Point p,Point out,int run) const {
        auto q=p;
        while (map.Contains(q+out)) {
            if (++run>MaximumBoundaryDirectionLength) return {};
            const auto next=q+out;
            const auto clear=[&](Point at) {
                return map.Contains(at) && map.Level(at)==map.Level(p)
                    && (terrain.wet.empty() || !terrain.wet[Index(at)])
                    && edge[Index(at)]>=3 && road[Index(at)]>tipGap && tip[Index(at)]>tipGap;
            };
            if (!clear(next) || (out.x && out.y && (!clear({q.x,next.y}) || !clear({next.x,q.y})))) return {};
            q=next;
        }
        int face=0;
        while (face<8 && GridStep(face)!=out) ++face;
        return PathEnd::ToBoundary(map,q,face,CliffRules::Trail().lanes);
    }
    std::optional<PathEnd> Stop(Point p,Point out) const {
        const auto s=p+out;
        if (!Open(s)) return {};
        if (road[Index(s)]<=stopWalk) {
            if (walk.Distance(std::array{s},network,stopWalk)>=0) return {};
            // An outlet crosses the playable margin where walking
            // distances are undefined but its pavement is visible.
            for (auto q : network)
                if (std::abs(q.x-s.x)+std::abs(q.y-s.y)<=tipGap && map.Level(q)==map.Level(s)
                    && !map.InsideLocalSize(q,map.Level(q))) return {};
        }
        int face=0;
        while (face<8 && GridStep(face)!=out) ++face;
        return PathEnd::Stop(map,rules.PathFixtures(),BoundaryFamily::Trail,{s,face^2,CliffPort::Center},
            [&](Point q){ return Open(q) && !map.fixtures.All().HoldsTier(q) && !map.fixtures.All().landings.contains(q); });
    }
    std::vector<Fork> Forks(std::span<const PathCurve> paths) const {
        std::vector<Fork> forks;
        for (const auto& line : paths) {
            const auto g=line.Guide();
            const bool highway=line.Profile().family==BoundaryFamily::Highway;
            for (int i=8;i+8<int(g.size());++i) {
                const auto step=g[i]-g[i-1];
                if (highway && step.x && step.y) continue;
                // Only the rays cut by the actual T must be straight.
                // Requiring eight straight steps rules out a waved spine.
                const int reach=highway ? 8 : 2;
                bool straight=true;
                for (int j=-reach;j<=reach;++j) if (g[i+j]!=g[i]+Times(step,j)) straight=false;
                if (!straight) continue;
                if (!Room(g[i])) continue;
                const auto rays=branches.find({line.Profile().family,step});
                if (rays==branches.end()) continue;
                for (auto dir : rays->second) {
                    Fork f{g[i],dir,line.Id(),highway};
                    if (!Open(f.Start())) continue;
                    bool clear=true;
                    for (int j=1;j<=7;++j) {
                        const auto p=f.at+Times(f.step,j);
                        if (!Room(p) || road[Index(p)]<std::min(j,6)) { clear=false; break; }
                    }
                    if (clear) forks.push_back(f);
                }
            }
        }
        return forks;
    }
public:
    TrailSpace(const TerrainPlan& land,const CliffRules& catalog,LocalWalkGraph& walking,std::uint32_t salt,int strength=0)
        : terrain(land),map(land.levels),rules(catalog),walk(walking),seed(salt),wave{strength},extent(map.Extent()),
          edge(extent*extent,8),road(edge.size(),64),tip(edge.size(),64) {
        for (const auto& fixture : rules.PathFixtures()) if (fixture.ports.size()==3)
            for (const auto& inlet : fixture.ports) {
                const auto step=GridStep(inlet.seam.facing);
                if (!std::ranges::any_of(fixture.ports,[&](const auto& port) {
                    return port.family==inlet.family && GridStep(port.seam.facing)+step==Point{};
                })) continue;
                for (const auto& port : fixture.ports) if (port.family==BoundaryFamily::Trail) {
                    const auto v=GridStep(port.seam.facing);
                    if (step.x*v.y!=step.y*v.x) branches[{inlet.family,step}].push_back(v);
                }
            }
        for (const auto& rim : land.Boundaries()) for (auto e : rim.Edges()) {
            Mark(edge,e.high,4);
            Mark(edge,e.Low(),4);
        }
        for (auto p : map.fixtures.All().body) Mark(edge,p,3);
    }
    void Restore(const TrailSpace& other) { road=other.road; tip=other.tip; network=other.network; }
    bool CanBranch(std::span<const PathCurve> paths) const { return !Forks(paths).empty(); }
    void Remember(const PathCurve& path) {
        for (auto p : path.Guide()) if (map.Contains(p)) {
            Mark(road,p,stopWalk+2);
            network.push_back(p);
        }
        for (const auto& e : path.Ends()) if (e.IsStop()) Mark(tip,e.terminal,tipGap);
    }
    bool Approach(CliffPort port) const {
        const auto u=GridStep(port.facing);
        for (int i=1;i<=5;++i) {
            const auto p=port.cell+Times(u,i);
            if (!Free(p) || road[Index(p)]<5 || tip[Index(p)]<=tipGap ||
                (i>3 && !Open(p)) || map.Level(p)!=map.Level(port.cell+u)) return false;
        }
        return true;
    }
    // One directional field per growth decision. Sources are the legal
    // outward rays of the existing network or a single preplanned port.
    Arm Grow(std::span<const PathCurve> paths,int length,int minimum,std::optional<CliffPort> port={},
        std::optional<Point> avoid={},bool trunk=false) const {
        auto forks=Forks(paths);
        struct Label { int cost=INT_MAX,steps=0,source=-1; Point back{},dir{}; int run=0; };
        std::vector<Label> labels(edge.size());
        using Entry=std::pair<int,Point>;
        std::priority_queue<Entry,std::vector<Entry>,std::greater<>> queue;
        const auto start=[&](Point at,Point dir,int index,int cost) {
            auto& l=labels[Index(at)];
            if (cost>=l.cost) return;
            l={cost,0,index,at,dir,index>=0 ? 6 : 4};
            queue.push({cost,at});
        };
        std::map<Point,int> joins;
        std::vector<Point> prefix;
        if (port) {
            const auto u=GridStep(port->facing);
            if (!Approach(*port)) return {};
            for (int i=1;i<=5;++i) prefix.push_back(port->cell+Times(u,i));
            start(prefix.back(),u,-1,0);
            for (int i=0;i<int(forks.size());++i) joins.emplace(forks[i].Start(),i);
        } else if (!trunk) {
            for (int i=0;i<int(forks.size());++i) {
                const auto& f=forks[i];
                start(f.Start(),f.step,i,(f.highway ? 240 : 0)+int(CoordinateHash(f.at.x,f.at.y,seed)%31));
            }
        } else {
            // The first independent spine serves two widely separated
            // parts of the largest open area, even without any highways.
            int best=INT_MIN;
            Point first{},u{};
            for (int y=0;y<extent;++y) for (int x=0;x<extent;++x) {
                const Point p{x,y};
                if (!Open(p) || road[Index(p)]<20 || edge[Index(p)]<6) continue;
                const int value=std::min(x,extent-x)+std::min(y,extent-y)+int(CoordinateHash(x,y,seed)%30);
                if (value<=best) continue;
                const auto d=Direction[(seed>>2)%4];
                if (!Stop(p,Point{}-d) || !Open(p+Times(d,4))) continue;
                best=value; first=p; u=d;
            }
            if (best==INT_MIN) return {};
            for (int i=0;i<5;++i) prefix.push_back(first+Times(u,i));
            start(prefix.back(),u,-1,0);
        }
        int best=INT_MIN;
        Arm arm;
        // Price the complete approach, including the rays of the future
        // junction. A sequence of short alternating diagonals can still
        // be a single long straight line or a circular arc.
        const auto consider=[&](Point end,int score,Arm candidate) {
            const int source=labels[Index(end)].source;
            if (candidate.terminal && !candidate.terminal->fixed)
                for (auto p=candidate.terminal->socket.cell;p!=end;p=p-labels[Index(end)].dir)
                    candidate.points.push_back(p);
            for (;;) {
                candidate.points.push_back(end);
                const auto back=labels[Index(end)].back;
                if (back==end) break;
                end=back;
            }
            if (source>=0) candidate.fork=forks[source];
            else {
                std::reverse(candidate.points.begin(),candidate.points.end());
                candidate.points.insert(candidate.points.begin(),prefix.begin(),prefix.end()-1);
            }
            if (candidate.fork) for (int i=6;i>=0;--i)
                candidate.points.push_back(candidate.fork->at+Times(candidate.fork->step,i));
            if (candidate.points.size()>20) {
                std::vector<MapGenMacroTerrain::Point> course;
                course.reserve(candidate.points.size());
                for (auto p : candidate.points) course.emplace_back(p.x,p.y);
                if (!MapGenMacroTerrain::Scan(course,false,0,true,true).empty()) return;
            }
            best=score;
            arm=std::move(candidate);
        };
        // Directional costs are final when a label leaves the queue.
        // Defer the more expensive whole-arm fit until endpoints are
        // ranked. Lower scoring ends cannot change an accepted choice.
        struct Goal { int score,order; Point point; bool exit; };
        std::vector<Goal> goals;
        while (!queue.empty()) {
            const auto [cost,p]=queue.top();
            queue.pop();
            const auto& label=labels[Index(p)];
            if (label.cost!=cost) continue;
            const int steps=label.steps;
            const auto u=label.dir;
            if (port && steps>=3) if (const auto j=joins.find(p);j!=joins.end()) {
                const auto& f=forks[j->second];
                // The seven reserved cells leading into a T are
                // already a full run. Approach them on a bend.
                const int score=100000-cost-(f.highway ? 100 : 0)
                    -(u+f.step==Point{} ? 1000*label.run : 0);
                if (score>best && u.x*f.step.x+u.y*f.step.y<0) {
                    consider(p,score,Arm{{},f,{}});
                }
            }
            // The straight landing already contributes four edges.
            // Count it once toward the length of a served approach.
            const int approach=port ? int(prefix.size())-1 : 0;
            if (steps+approach>=minimum && steps<=length && (!avoid || Radius(*avoid,p)>stopWalk)) {
                const int score=12*steps-cost/2+std::min(36,road[Index(p)])*3
                    +int(CoordinateHash(p.x,p.y,seed)%60);
                const bool far=!trunk || Radius(p,prefix.front())>=minimum;
                if (far && score+90>best && road[Index(p)]>tipGap) {
                    // An exit must still reach the rim in the remaining run.
                    const int n=MaximumBoundaryDirectionLength-label.run+1;
                    if (n>0 && !map.Contains(p+Times(u,n)))
                        goals.push_back({score+90,int(goals.size()),p,true});
                }
                if (far && score>best) goals.push_back({score,int(goals.size()),p,false});
            }
            if (steps>=(port ? std::max(length,extent/2) : length) || (best>50000 && cost>100000-best)) continue;
            const auto origin=p-Times(u,label.run);
            const int width=wave.RunWidth(origin,CoordinateHash(origin.x,origin.y,seed));
            for (int face=0;face<8;++face) {
                const auto v=GridStep(face),q=p+v;
                const int dot=u.x*v.x+u.y*v.y;
                if (dot<=0 || !Open(q) || map.Level(q)!=map.Level(p)) continue;
                if (v.x && v.y && (!Room({q.x,p.y}) || !Room({p.x,q.y}))) continue;
                auto& next=labels[Index(q)];
                const int run=v==u ? label.run+1 : 1;
                const int bend=v==u ? 32*std::max(0,run-width) : 3*std::max(0,width-label.run);
                const int noise=int(CoordinateHash(q.x/width,q.y/width,seed)%9);
                // Reversing a bend immediately creates a long,
                // apparently straight staircase. Price that return
                // until the new tangent has had time to develop.
                const int backtrack=v!=u && label.run>0 && label.steps>=label.run
                    && labels[Index(origin)].dir==v ? 8+5*std::max(0,width+1-label.run) : 0;
                const int rank=cost+8+noise+bend+backtrack+std::max(0,12-road[Index(q)])*2;
                if (rank>=next.cost) continue;
                next={rank,steps+1,label.source,p,v,run};
                queue.push({rank,q});
            }
        }
        const auto lower=[](const Goal& a,const Goal& b) {
            return a.score==b.score ? a.order>b.order : a.score<b.score;
        };
        std::make_heap(goals.begin(),goals.end(),lower);
        while (!goals.empty() && goals.front().score>best) {
            std::pop_heap(goals.begin(),goals.end(),lower);
            const auto goal=goals.back();
            goals.pop_back();
            const auto& label=labels[Index(goal.point)];
            auto terminal=goal.exit ? Outlet(goal.point,label.dir,label.run) : Stop(goal.point,label.dir);
            if (terminal) consider(goal.point,goal.score,Arm{{},{},*terminal});
        }
        if (best==INT_MIN) return {};
        return arm;
    }
    std::optional<PathEnd> Head(const Arm& arm) const {
        return Stop(arm.points.front(),arm.points.front()-arm.points[1]);
    }
};
}


void PathGraph::PlanWoodBridges(TerrainPlan& terrain,const RampPlan& ramps,std::span<const WaterBridgePlacement> waterBridges,
    PathBridges& bridges,const std::set<Point>& clearance,const CliffRules& rules,int density,std::uint32_t seed,
    const std::filesystem::path& directory)
{
    auto& map=terrain.levels;
    const auto surface=[&](Point p){ return ReadBoundaryCell(map,terrain.wet,p); };
    const auto rims=terrain.Boundaries();
    // Reuse scanline intervals of the original basins. A channel
    // station is often visited by many neighbouring three-lane sites.
    std::vector<std::vector<RegionSpan>> lakes,seas;
    for (const auto& region : terrain.water.regions) {
        lakes.push_back(RegionInterior(region.lakeBasins,map.Extent()));
        seas.push_back(RegionInterior(region.seaBasins,map.Extent()));
    }
    if (!directory.empty()) {
        std::ofstream basins(directory/"wood-excluded-water.tsv");
        basins<<"region\ty\tfirst\tpast\n";
        for (const auto* group : {&lakes,&seas}) for (std::size_t i=0;i<group->size();++i)
            for (auto row : (*group)[i]) basins<<i+1<<'\t'<<row.y<<'\t'<<row.first<<'\t'<<row.past<<'\n';
    }
    const auto river=[&](Point p) {
        const auto owner=surface(p).waterOwner;
        return owner && !terrain.water.regions[owner-1].bankWidths.empty()
            && !Covers(lakes[owner-1],p) && !Covers(seas[owner-1],p);
    };
    std::vector<PathCurve> axes;
    for (const auto& rim : rims) for (auto edge : rim.Edges()) {
        if (!edge.InMap(map)) continue;
        const auto step=Direction[edge.outward];
        if (step.x+step.y<0) continue;
        auto a=edge.high,b=edge.Low();
        const auto upper=surface(a),floor=surface(b);
        if (upper.waterOwner) continue;
        if (upper.level==floor.level) {
            if (!river(b)) continue;
            while (map.Contains(b) && river(b) && surface(b)==floor) b=b+step;
        } else {
            // Elevated wood uses two existing high banks and the lower
            // course between them. Never create a support or cut a ramp.
            if (upper.level-floor.level!=4) continue;
            int length=1;
            while (length<BridgeSpan::MaximumHighLength && map.Contains(b) && surface(b).level==floor.level) {
                b=b+step;
                ++length;
            }
        }
        if (!map.Contains(b) || upper!=surface(b)) continue;
        PathCurve line(axes.size(),CliffRules::Trail());
        line.guide_=PathCurve::OpenGuide({a,edge.outward^2,CliffPort::Center},{b,edge.outward,CliffPort::Center});
        axes.push_back(std::move(line));
    }
    const auto hits=Intersections(axes,map,surface,rims);
    // A narrow channel is useful only if there is room on the banks.
    // Price the same straight approaches that trail growth will need.
    auto terrainWalk=Walking(terrain,ramps,waterBridges);
    TrailSpace room(terrain,rules,terrainWalk,seed);
    for (const auto& line : sections_) room.Remember(line);
    struct Site { PathBridge bridge; int blocked; };
    std::vector<Site> candidates;
    std::set<std::pair<Point,Point>> surveyed;
    for (std::size_t i=0;i<hits.size();++i) {
        const auto pair=BankInterval(std::span(hits).subspan(i));
        if (pair.empty()) continue;
        auto bridge=PathBridges::Propose(map,surface,pair,axes[hits[i].section],rules,true);
        if (!bridge) continue;
        auto& span=bridge->span;
        // Leave two dry rows for the shore and beach before the path
        // sockets. The water crossing itself stays on its original axis.
        const auto u=span.At(1)-span.first;
        const auto offset=Point{}-bridge->passage.ports.front().seam.cell;
        if (!span.elevated) {
            span.first=span.first-Point{2*u.x,2*u.y};
            span.last=span.last+Point{2*u.x,2*u.y};
        }
        if (!span.ValidExtent() || !surveyed.emplace(span.first,span.last).second) continue;
        bool clear=true;
        for (int row=-2;clear && row<=span.Length()+2;++row) for (int lane=-1;lane<=1;++lane) {
            const auto p=span.At(row,lane);
            const bool inside=row>0 && row<span.Length();
            const int level=inside ? span.Floor() : span.level;
            const int margin=span.elevated ? 1 : 2;
            if (!map.InsideLocalSize(p,level) || map.Level(p)!=level || clearance.contains(p)
                || (surface(p).waterOwner && (!river(p) || row<margin || row>span.Length()-margin))) {
                clear=false;
                break;
            }
        }
        if (!clear) continue;
        if (span.elevated) {
            // Optional heads can occupy an exact native seam only. The
            // original contour and the other fixed cuts stay untouched.
            for (const auto& hit : bridge->banks) {
                const auto& rim=rims.at(hit.contour);
                if (!HasThroughArms(rim,hit.edge)) { clear=false; break; }
                const auto& face=rim.Edges().at(hit.edge);
                const int row=hit.fromLevel>hit.toLevel ? 0 : span.Length();
                const auto wall=BridgeSpan::HeadWall({span.At(row),face.outward});
                const auto match=std::ranges::search(rim.Edges(),wall);
                if (match.empty() || match.begin()==rim.Edges().begin() || match.end()==rim.Edges().end()) {
                    clear=false; break;
                }
                const auto head=span.Head(rules,row);
                for (const auto& frame : head.frames) {
                    const auto p=head.origin+frame.offset;
                    if (!map.Contains(p) || clearance.contains(p)
                        || (!frame.elevation && (surface(p).level!=span.Floor()
                            || surface(p).waterOwner!=int(rim.waterRegion)))) { clear=false; break; }
                }
                if (!clear) break;
            }
            if (!clear) continue;
        }
        for (const int owner : bridge->waters) for (int lane=-1;lane<=1;++lane)
            if (!span.LaneIntersects(lane,[&](Point p){ return surface(p).waterOwner==owner; })) clear=false;
        if (!clear) continue;
        // A shore socket needs its return beyond the three deck lanes.
        // Reject a bank in that space before measuring walking benefit.
        if (!span.elevated && std::ranges::any_of(terrain.water.junctions,[&](const auto& joint) {
            const auto vertex=joint.origin+joint.shape->vertex;
            return std::min(Radius(vertex,span.first),Radius(vertex,span.last))<=CliffPortApproach+2;
        })) continue;
        bridge->passage=span.Passage(offset);
        int blocked=0;
        for (const auto& port : span.Passage().ports)
            blocked+=!room.Approach(At(port.seam,span.first));
        candidates.push_back({std::move(*bridge),blocked});
    }
    std::ranges::sort(candidates,{},[&](const Site& site){
        const auto& span=site.bridge.span;
        const auto a=span.first;
        return std::tuple{span.Length()+4*site.blocked,site.blocked,CoordinateHash(a.x,a.y,seed),a};
    });
    std::ofstream log;
    if (!directory.empty()) {
        log.open(directory/"wood-sites.tsv");
        log<<"x\ty\tx2\ty2\twithout\twith\tresult\tblocked-banks\tform\tprior-highways\n";
    }
    auto baseline=terrainWalk;
    auto network=bridges.TravelNetwork(map,*this);
    // Price a proposed crossing against all earlier crossings, including
    // every highway deck. Never charge a disconnected pre-highway detour.
    const auto highways=std::ranges::count_if(bridges.spans,[](const auto& prior){return prior.span.paved;});
    for (const auto& prior : bridges.spans) prior.span.Attach(baseline);
    std::size_t next=0;
    for (const auto& [id,space] : map.fixtures.Items()) if (id.kind==FixtureId::Bridge) next=std::max(next,id.source+1);
    const int scale=(map.Width()+map.Height())*density;
    std::array remaining{(scale+8999)/9000,(scale+17999)/18000};
    // Ramps opened since the highway survey can already make a bypass
    // short. Adding any optional link can only shorten it further. Test
    // that necessary condition once per network, before pricing sites.
    bool checkedBypasses=false;
    for (auto& [b,blocked] : candidates) {
        if (!remaining[0] && !remaining[1]) break;
        const auto& s=b.span;
        if (!remaining[s.elevated]) continue;
        // A four-neighbour detour can look long on staggered banks.
        // Compare both complete axes, including a bend in the river.
        const auto sameReach=[&](const PathBridge& other) {
            const auto& t=other.span;
            const bool common=std::ranges::any_of(b.waters,[&](int id){
                return id && std::ranges::find(other.waters,id)!=other.waters.end();
            });
            const int dx=std::max({0,s.first.x-t.last.x,t.first.x-s.last.x});
            const int dy=std::max({0,s.first.y-t.last.y,t.first.y-s.last.y});
            if (common && !t.paved) return std::max(dx,dy)<=30;
            if (s.AlongX()!=t.AlongX()) return false;
            return (s.AlongX() ? dy : dx)<=20 && (s.AlongX() ? dx : dy)<=(common ? 20 : 0);
        };
        if (std::ranges::any_of(bridges.spans,sameReach)) continue;
        auto space=s.Declaration(rules,map,surface);
        if (map.fixtures.All().PlacementConflict(map,space)
            || std::ranges::any_of(bridges.spans,[&](const PathBridge& other){return s.Overlap(other.span).has_value();})) continue;
        auto with=baseline;
        const auto [before,after]=s.Measure(with);
        const auto report=[&](const char* why){
            if (log.is_open()) log<<s.first.x<<'\t'<<s.first.y<<'\t'<<s.last.x<<'\t'<<s.last.y<<'\t'
                <<before.length<<'\t'<<after.length<<'\t'<<why<<'\t'<<blocked<<'\t'
                <<(s.elevated ? "elevated" : "ground")<<'\t'<<highways<<'\n';
        };
        if (!BridgeBenefit(before,after,false,s.elevated)) { report("insufficient"); continue; }
        if (!checkedBypasses) {
            checkedBypasses=true;
            if (std::ranges::any_of(network,[&](const auto& prior) {
                const auto& deck=prior.crossing->span;
                if (!deck.paved || deck.elevated || deck.exitSide>=0 ||
                    !map.InsideLocalSize(deck.At(-1),deck.level) ||
                    !map.InsideLocalSize(deck.At(deck.Length()+1),deck.level)) return false;
                auto without=terrainWalk;
                for (const auto& t : network) if (&t!=&prior) t.crossing->span.Attach(without);
                const auto [detour,via]=deck.Measure(without);
                return detour.status==LocalWalkGraph::Status::Reached && !BridgeBenefit(detour,via,true,false);
            })) { report("prior-bypass"); break; }
        }
        auto addition=terrainWalk;
        s.Attach(addition);
        // The candidate is read-only during this batch. Each travel
        // query owns its walk graph, and all must agree before insertion.
        struct Verdict { bool rejected=false; std::exception_ptr failure; };
        std::vector<Verdict> checks(network.size());
        std::for_each(std::execution::par,checks.begin(),checks.end(),[&](Verdict& check) {
            try {
                const auto& other=network[&check-checks.data()];
                check.rejected=!other.Check(addition,network,TravelStage::Planning,nullptr,{}).empty();
            } catch (...) { check.failure=std::current_exception(); }
        });
        if (std::ranges::any_of(checks,[](const Verdict& check) {
                if (check.failure) std::rethrow_exception(check.failure);
                return check.rejected;
            }) || std::ranges::any_of(waterBridges,[&](const auto& water){
                return !WaterBridgeRoute(map,water).Issue(with).empty();
            })) { report("neighbor"); continue; }
        report("accepted");
        b.fixture=FixtureId{FixtureId::Bridge,next++};
        map.fixtures.Set(*b.fixture,std::move(space));
        b.node=nextNode_++;
        b.passage.ports.clear();
        b.unserved={"no-trail","no-trail"};
        auto& bridge=bridges.spans.emplace_back(std::move(b));
        if (bridge.span.elevated) bridges.InsertHeads(bridge,rules,bridge.ProjectHeads(rules,rims));
        accessLinks_.push_back(&bridge);
        network.emplace_back(&bridge);
        baseline=std::move(with);
        --remaining[bridge.span.elevated];
    }
    if (!bridges.spans.empty())
        bridges.CheckTravel(*this,terrainWalk,TravelStage::AsBuilt,directory.empty() ? directory : directory/"wood-travel.tsv");
}

void PathGraph::PlanTrails(TerrainPlan& terrain,RampPlan& ramps,std::span<const WaterBridgePlacement> waterBridges,
    PathBridges& bridges,std::set<Point>& clearance,const CliffRules& rules,int density,int strength,std::uint32_t seed,
    const std::filesystem::path& directory)
{
    auto& map=terrain.levels;
    const int scale=map.Width()+map.Height();
    const int minimum=std::max(13,scale/20+1);
    const int reach=std::max(minimum+8,scale/5);
    const auto profile=CliffRules::Trail();
    auto walk=Walking(terrain,ramps,waterBridges);
    for (const auto& b : bridges.spans) b.span.Attach(walk);
    TrailSpace space(terrain,rules,walk,seed,strength);
    for (const auto& section : sections_) space.Remember(section);
    std::ofstream log,grades;
    if (!directory.empty()) {
        grades.open(directory/"trail-grades.tsv");
        grades<<"node\tcontour\tlanes\tturn\tstagger\twave\tfitted\tx\ty\tremaining-tread\n";
        log.open(directory/"trail-growth.tsv");
        log<<"source\tx\ty\tlength\tend-x\tend-y\tresult\n";
    }
    int length=0;
    const int target=std::max(minimum+10,(map.Width()*map.Height()*density)/2700);
    const auto connect=[&](Arm arm,const char* source,std::optional<PathEnd> from={},std::size_t owner=0) {
        if (arm.points.empty()) return false;
        PathCurve line(sections_.empty() ? 0 : sections_.back().Id()+1,profile);
        line.source_=routes_.size();
        const auto first=arm.points.front(),last=arm.points.back();
        line.level_=map.Level(first);
        const auto head=from ? from : arm.fork ? arm.terminal : space.Head(arm);
        if (!head || head->socket.cell!=first) return false;
        line.ends_[0]=*head;
        if (head->IsStop()) line.reasons_[0]="coverage";
        line.exits_[0].movable=!head->fixed;
        const auto steps=arm.points.size()-1;
        line.guide_=std::move(arm.points);
        const auto report=[&](std::string_view reason) {
            if (log.is_open()) log<<source<<'\t'<<first.x<<'\t'<<first.y<<'\t'<<steps
                <<'\t'<<last.x<<'\t'<<last.y<<'\t'<<reason<<'\n';
        };
        if (arm.fork) {
            const auto& parent=Part(arm.fork->target);
            Proposal proposal{parent.source_,std::move(line),arm.fork->at};
            auto edit=InsertJunction(map,proposal,rules.PathFixtures());
            if (!edit.applied) { report(edit.result); return false; }
            changes_.push_back(std::move(edit));
            if (from) {
                sections_.back().nodes_[0]=owner;
                originals_.back().nodes_[0]=owner;
            }
        } else {
            if (!arm.terminal || arm.terminal->socket.cell!=last) return false;
            line.ends_[1]=*arm.terminal;
            if (arm.terminal->IsStop()) line.reasons_[1]="coverage";
            line.exits_[1].movable=!arm.terminal->fixed;
            line.nodes_={from ? owner : nextNode_++,nextNode_++};
            routes_.push_back({{line.Id()}});
            originals_.push_back(line);
            sections_.push_back(std::move(line));
        }
        report(arm.fork ? "tee" : "served");
        const auto& added=sections_.back();
        length+=int(added.Guide().size());
        space.Remember(added);
        return true;
    };
    // Give each bank its own real socket. An independent bridge is still
    // a walking connection when neither approach has room for a trail.
    for (auto& b : bridges.spans) if (b.optional && b.passage.ports.empty()) {
        const auto image=b.span.Passage();
        for (std::size_t i=0;i<2;++i) {
            const auto& port=image.ports[i];
            const auto mouth=At(port.seam,b.span.first);
            auto arm=space.Grow(Sections(),reach,minimum,mouth);
            if (arm.points.empty()) continue;
            const auto index=b.passage.ports.size();
            b.passage.ports.push_back(port);
            const PathEnd bank{mouth.cell,Across(mouth),&b.passage,index};
            if (!connect(std::move(arm),"wood",bank,b.node)) b.passage.ports.pop_back();
            else b.unserved[i].clear();
        }
    }
    // Select both approaches before exchanging a tread. A failed pair
    // leaves the ordinary ramp and its original boundary interval intact.
    for (auto& ramp : ramps.ramps) {
        if (ramp.pathNode || length>=target) continue;
        const auto* grade=rules.TrailGrade(*ramp.shape,ramp.outward);
        std::optional<RampShape> fitted;
        if (!grade) {
            fitted=FitTrailGrade(rules,*ramp.shape,[&](CliffPort port) { return space.Approach(At(port,ramp.origin)); });
            if (!fitted) continue;
            grade=&*fitted;
        }
        const auto& ports=grade->passage->ports;
        const auto a=At(ports[0].seam,ramp.origin),b=At(ports[1].seam,ramp.origin);
        if (!space.Approach(a) || !space.Approach(b)) continue;
        auto lower=space.Grow(Sections(),reach,minimum,a);
        if (lower.points.empty()) continue;
        auto upper=space.Grow(Sections(),reach,minimum,b,lower.points.back());
        if (upper.points.empty()) continue;
        // A pass between two unserved regions can start a trail spine.
        // Once it exists, prefer connecting the next pass to the network.
        if (!lower.fork && !upper.fork && length>target/2) continue;
        if (fitted) grade=&ramps.gradedShapes.emplace_back(std::move(*fitted));
        const auto& image=*grade->passage;
        auto saved=*this;
        auto prior=space;
        const int before=length;
        const auto node=nextNode_++;
        if (connect(std::move(lower),"ramp",PathEnd{a.cell,Across(a),&image,0},node)
            && connect(std::move(upper),"ramp",PathEnd{b.cell,Across(b),&image,1},node)) {
            ramp.shape=grade;
            ramp.pathNode=node;
            if (grades.is_open()) grades<<node<<'\t'<<ramp.contour<<'\t'<<grade->lanes<<'\t'<<grade->turn
                <<'\t'<<grade->stagger<<'\t'<<grade->wave<<'\t'<<bool(fitted)<<'\t'<<a.cell.x<<'\t'<<a.cell.y
                <<'\t'<<std::ranges::count(grade->frames,false,&RampFrame::wing)-image.frames.size()<<'\n';
        } else {
            if (fitted) ramps.gradedShapes.pop_back();
            if (log.is_open()) log<<"ramp\t"<<a.cell.x<<'\t'<<a.cell.y<<"\t0\t"<<b.cell.x<<'\t'<<b.cell.y<<"\trolled-back\n";
            *this=std::move(saved);
            space.Restore(prior);
            length=before;
        }
    }
    if (length==0 && !space.CanBranch(Sections()))
        connect(space.Grow(Sections(),std::min(target,reach*2),minimum,{}, {},true),"spine");
    while (length<target) {
        auto arm=space.Grow(Sections(),std::clamp(target-length,minimum+4,reach),minimum);
        if (!connect(std::move(arm),"branch")) break;
    }
    ramps.DeclareRamps(map);
    DeclareNodes(map);
    for (const auto& part : sections_) if (part.Profile().family==BoundaryFamily::Trail) {
        part.VisitFootprint(rules,[&](Point p){ if (map.Contains(p)) clearance.insert(p); });
    }
}
}
