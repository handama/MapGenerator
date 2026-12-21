#include "GroundBridge.h"
#include "PassageOrder.h"
#include "PassageBenefit.h"
#include "BankLinks.h"
#include "../MapGenerator/MapGenMacroTerrain.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/TrailGrade.h"
#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <execution>
#include <exception>
#include <queue>
#include <limits>
#include <numbers>
#include <numeric>
#include <ranges>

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

constexpr int MinimumDeadLength=13;

// A published trace includes both terminals and both exact half-cell
// interfaces. Even a native bend cutting across its guide cannot beat
// the sum of the three distances between these compulsory points.
double FixedLength(CliffPort a,CliffPort b)
{
    const auto norm=[](Point p) { return std::hypot(p.x,p.y); };
    return .5*(norm(GridStep(a.facing))+norm(InterfacePoint(a)-InterfacePoint(b))+norm(GridStep(b.facing)));
}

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
    bool shelf=false;
    std::size_t traced=0;
    double GuideLength() const {
        double distance=0;
        for (std::size_t i=1;i<points.size();++i) {
            const auto d=points[i]-points[i-1];
            distance+=std::hypot(d.x,d.y);
        }
        return distance;
    }
};

struct Mate {
    std::size_t index;
    int side;
    CliffPort port;
};
struct LandingTurn {
    Point first,second;
    bool straight;
};
struct Link {
    Mate mate{};
    std::pair<int,int> rank{INT_MAX,INT_MAX};
    Arm arm;
};

struct Reach {
    int explored=0,goals=0,terminals=0;
    double distance=0;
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
    // Pending fixture mouths should not acquire a competing dead end
    // while another branch is being planned. These counts never become
    // terrain reservations or a constraint on walking routes.
    std::vector<int> pendingTips,pendingRays;
    std::map<CliffPort,std::vector<LandingTurn>> pendingLeads;
    std::size_t Index(Point p) const { return map.Index(p); }
    void Mark(std::vector<int>& field,Point p,int radius,bool shelf=false) {
        for (int y=-radius;y<=radius;++y) for (int x=-radius;x<=radius;++x) {
            const auto q=p+Point{x,y};
            if (map.Contains(q) && (!shelf || map.Level(q)==map.Level(p)))
                field[Index(q)]=std::min(field[Index(q)],Radius(p,q));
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
    bool Forward(Point p,Point u,Point v) const {
        const auto q=p+v;
        if (u.x*v.x+u.y*v.y<=0 || !Open(q) || map.Level(q)!=map.Level(p)) return false;
        return !v.x || !v.y || (Room({q.x,p.y}) && Room({p.x,q.y}));
    }
    // Only the fixed mouth's actual approach has a prescribed tangent.
    // Both following steps are transitions in the same graph as the rest
    // of the arm. They must lead into open, level room on a real heading.
    std::vector<LandingTurn> Leads(CliffPort port) const {
        const auto u=GridStep(port.facing);
        for (int i=1;i<=CliffPortApproach;++i) {
            const auto p=port.cell+Times(u,i);
            if (!Free(p) || road[Index(p)]<5 || tip[Index(p)]<=tipGap ||
                map.Level(p)!=map.Level(port.cell+u)) return {};
        }
        const auto at=port.cell+Times(u,CliffPortApproach);
        std::vector<LandingTurn> options;
        for (int i=0;i<CliffRules::Trail().directions;++i) {
            const auto v=GridStep(i);
            if (!Forward(at,u,v)) continue;
            for (int j=0;j<CliffRules::Trail().directions;++j) {
                const auto w=GridStep(j);
                if (Forward(at+v,v,w)) options.push_back({at+v,at+v+w,v==u && w==u});
            }
        }
        return options;
    }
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
    bool StopRoom(Point s) const {
        if (!Open(s) || pendingTips[Index(s)]) return false;
        if (road[Index(s)]<=stopWalk) {
            if (walk.Distance(std::array{s},network,stopWalk)>=0) return false;
            // An outlet crosses the playable margin where walking
            // distances are undefined but its pavement is visible.
            for (auto q : network)
                if (std::abs(q.x-s.x)+std::abs(q.y-s.y)<=tipGap && map.Level(q)==map.Level(s)
                    && !map.InsideLocalSize(q,map.Level(q))) return false;
        }
        return true;
    }
    std::optional<PathEnd> Stop(Point p,Point out,std::span<const Point> stem={}) const {
        const auto s=p+out;
        if (!StopRoom(s)) return {};
        int face=0;
        while (face<8 && GridStep(face)!=out) ++face;
        // A returning guide has not yet been added to the network. The
        // stop's footprint must clear every prior station, including lane
        // cross-sections and both cells touched at a diagonal vertex.
        std::set<Point> occupied;
        for (std::size_t i=1;i<stem.size();++i) {
            const auto a=stem[i-1],b=stem[i];
            for (const auto offset : rules.CrossSection(BoundaryFamily::Trail,b-a)) {
                occupied.insert(a+offset);
                occupied.insert(b+offset);
            }
            VisitVertexContacts(a,b,[&](Point at){ occupied.insert(at); });
        }
        return PathEnd::Stop(map,rules.PathFixtures(),BoundaryFamily::Trail,{s,face^2,CliffPort::Center},
            [&](Point q){ return !occupied.contains(q) && Open(q) && !map.fixtures.All().HoldsTier(q)
                && !map.fixtures.All().landings.contains(q); });
    }
    bool ForkRoom(const Fork& f) const {
        if (!Room(f.at) || !Open(f.Start())) return false;
        for (int j=1;j<=7;++j) {
            const auto p=f.at+Times(f.step,j);
            if (!Room(p) || road[Index(p)]<std::min(j,6)) return false;
        }
        return true;
    }
    std::vector<Fork> Forks(const PathGraph& paths) const {
        std::vector<Fork> forks;
        for (const auto& line : paths.Sections()) {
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
                const auto rays=branches.find({line.Profile().family,step});
                if (rays==branches.end()) continue;
                for (auto dir : rays->second) {
                    Fork f{g[i],dir,line.Id(),highway};
                    if (ForkRoom(f) && paths.CanJoinTrail(map,line,i,f.Start(),rules.PathFixtures())) forks.push_back(f);
                }
            }
        }
        return forks;
    }
public:
    TrailSpace(const TerrainPlan& land,const CliffRules& catalog,LocalWalkGraph& walking,std::uint32_t salt,int strength=0)
        : terrain(land),map(land.levels),rules(catalog),walk(walking),seed(salt),wave{strength},extent(map.Extent()),
          edge(extent*extent,8),road(edge.size(),64),tip(edge.size(),64),
          pendingTips(edge.size()),pendingRays(edge.size()) {
        for (const auto& fixture : rules.PathFixtures()) if (fixture.ports.size()==3)
            for (const auto& inlet : fixture.ports) {
                const auto step=GridStep(inlet.seam.facing);
                if (!std::ranges::any_of(fixture.ports,[&](const auto& port) {
                    return port.family==inlet.family && GridStep(port.seam.facing)+step==Point{};
                })) continue;
                for (const auto& port : fixture.ports) if (port.family==BoundaryFamily::Trail) {
                    const auto v=GridStep(port.seam.facing);
                    if (step.x*v.y!=step.y*v.x) {
                        auto& options=branches[{inlet.family,step}];
                        if (std::ranges::find(options,v)==options.end()) options.push_back(v);
                    }
                }
            }
        for (const auto& rim : land.Boundaries()) for (auto e : rim.Edges()) {
            Mark(edge,e.high,4);
            Mark(edge,e.Low(),4);
        }
        for (auto p : map.fixtures.All().body) Mark(edge,p,3);
    }
    void Restore(const TrailSpace& other) { road=other.road; tip=other.tip; network=other.network; }
    bool CanBranch(const PathGraph& paths) const { return !Forks(paths).empty(); }
    void Remember(std::span<const Point> guide,std::span<const PathEnd> ends) {
        for (auto p : guide) if (map.Contains(p)) {
            Mark(road,p,stopWalk+2);
            network.push_back(p);
        }
        for (const auto& e : ends) if (e.IsStop()) Mark(tip,e.terminal,tipGap,true);
    }
    void Remember(const PathCurve& path) { Remember(path.Guide(),path.Ends()); }
    void Remember(const Arm& arm) {
        Remember(arm.points,arm.terminal ? std::span{&*arm.terminal,1} : std::span<const PathEnd>{});
    }
    bool Approach(CliffPort port) const { return !Leads(port).empty(); }
    // Check a complete, already chosen arm against the other side's
    // projected footprint. Do not grow a new guide or move the endpoint.
    bool Compatible(CliffPort start,const Arm& arm) const {
        if (arm.traced<CliffPortApproach || !Approach(start)) return false;
        const auto stem=std::span{arm.points}.first(arm.traced);
        auto u=GridStep(start.facing);
        int run=CliffPortApproach-1;
        for (std::size_t i=CliffPortApproach;i<stem.size();++i) {
            const auto v=stem[i]-stem[i-1];
            if (!Forward(stem[i-1],u,v)) return false;
            run=u==v ? run+1 : 1;
            u=v;
        }
        if (arm.fork) return ForkRoom(*arm.fork);
        if (!arm.terminal) return false;
        if (arm.terminal->IsStop()) {
            const auto& stop=*arm.terminal;
            return StopRoom(stop.terminal) && std::ranges::all_of(stop.fixed->frames,[&](const auto& f) {
                const auto p=stop.Origin()+f.offset;
                return !map.Contains(p) || Open(p);
            });
        }
        return Outlet(stem.back(),u,run)==arm.terminal;
    }
    bool Straight(CliffPort port) const {
        return std::ranges::any_of(Leads(port),&LandingTurn::straight);
    }
    bool Uncontested(CliffPort port) const {
        if (!Straight(port)) return false;
        const auto u=GridStep(port.facing);
        for (int i=1;i<=CliffPortApproach+2;++i)
            if (pendingRays[Index(port.cell+Times(u,i))]) return false;
        const auto end=port.cell+Times(u,CliffPortApproach+2);
        for (int i=0;i<CliffRules::Trail().directions;++i) {
            const auto d=GridStep(i);
            if (Forward(end,u,d) && !pendingRays[Index(end+d)]) return true;
        }
        return false;
    }
    bool Landing(Point at,int level) const { return Free(at) && map.Level(at)==level; }
    void Hold(CliffPort port,int change) {
        const auto u=GridStep(port.facing);
        if (change>0) {
            auto options=Leads(port);
            if (const auto it=std::ranges::find(options,true,&LandingTurn::straight);it!=options.end())
                options={*it};
            pendingLeads.emplace(port,std::move(options));
        }
        const auto& leads=pendingLeads.at(port);
        const auto mark=[&](std::vector<int>& field,Point center,int radius) {
            for (int y=-radius;y<=radius;++y) for (int x=-radius;x<=radius;++x) {
                const auto p=center+Point{x,y};
                if (map.Contains(p) && map.Level(p)==map.Level(center)) field[Index(p)]+=change;
            }
        };
        for (int i=1;i<=CliffPortApproach;++i) mark(pendingRays,port.cell+Times(u,i),5);
        mark(pendingTips,port.cell+u,tipGap);
        for (auto [first,second,straight] : leads) {
            mark(pendingRays,first,5);
            mark(pendingRays,second,5);
            mark(pendingTips,second,tipGap);
        }
        if (change<0) pendingLeads.erase(port);
    }
    // One directional field per growth decision. Sources are the legal
    // outward rays of the existing network or a single preplanned port.
    Arm Grow(const PathGraph& paths,int length,int minimum,std::optional<CliffPort> port={},
        std::span<const Point> avoid={},bool trunk=false,Reach* reach=nullptr,
        std::span<const Mate> mates={},Link* link=nullptr,bool sharedLength=false) const {
        auto forks=Forks(paths);
        // At a fixed mouth a short shelf can only be left in one
        // direction. Arrivals at the same cell with different headings
        // have different legal turns and are distinct graph states.
        struct Label {
            int cost=INT_MAX,steps=0,source=-1,back=-1;
            Point at{},dir{},prior{};
            int run=0;
            double distance=0;
            bool early=false;
        };
        const int stride=port ? CliffRules::Trail().directions : 1;
        std::vector<int> slots(edge.size()*stride,-1);
        std::deque<Label> labels;
        const auto slot=[&](Point at,int facing) {
            auto& id=slots[Index(at)*stride+(port ? facing : 0)];
            if (id<0) { id=int(labels.size()); labels.emplace_back(); }
            return id;
        };
        using Entry=std::tuple<bool,int,Point,int>;
        std::priority_queue<Entry,std::vector<Entry>,std::greater<>> queue;
        const auto start=[&](Point at,Point dir,int index,int cost) {
            const int id=slot(at,port ? port->facing : 0);
            auto& l=labels[id];
            if (cost>=l.cost) return;
            l={cost,0,index,-1,at,dir,{},index>=0 ? MaximumBoundaryDirectionLength :
                port ? CliffPortApproach-1 : 4};
            queue.push({false,cost,at,id});
        };
        std::map<Point,int> joins;
        std::multimap<Point,std::pair<Mate,LandingTurn>> targets;
        std::vector<Point> prefix;
        if (port) {
            const auto u=GridStep(port->facing);
            if (!Approach(*port)) return {};
            for (int i=1;i<=CliffPortApproach;++i) prefix.push_back(port->cell+Times(u,i));
            start(prefix.back(),u,-1,0);
            for (int i=0;i<int(forks.size());++i) joins.emplace(forks[i].Start(),i);
            if (link) for (const auto& mate : mates) {
                const auto target=mate.port;
                if (map.Level(Across(target).cell)!=map.Level(prefix.back())) continue;
                for (auto lead : Leads(target)) targets.emplace(lead.second,std::pair{mate,lead});
            }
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
        bool earlyBest=true;
        Arm arm;
        // Price the complete approach, including the rays of the future
        // junction. A sequence of short alternating diagonals can still
        // be a single long straight line or a circular arc.
        const auto consider=[&](int end,int score,Arm candidate,const Mate* mate=nullptr,const LandingTurn* lead=nullptr) {
            const int source=labels[end].source;
            const bool early=labels[end].early;
            if (candidate.terminal && !candidate.terminal->fixed)
                for (auto p=candidate.terminal->socket.cell;p!=labels[end].at;p=p-labels[end].dir)
                    candidate.points.push_back(p);
            const auto extension=candidate.points.size();
            for (;end>=0;end=labels[end].back) candidate.points.push_back(labels[end].at);
            if (source>=0) candidate.fork=forks[source];
            else {
                std::reverse(candidate.points.begin(),candidate.points.end());
                candidate.points.insert(candidate.points.begin(),prefix.begin(),prefix.end()-1);
            }
            candidate.traced=candidate.points.size()-extension;
            if (candidate.fork) for (int i=6;i>=0;--i)
                candidate.points.push_back(candidate.fork->at+Times(candidate.fork->step,i));
            if (mate) {
                candidate.points.push_back(lead->first);
                for (int i=CliffPortApproach;i>=1;--i)
                    candidate.points.push_back(mate->port.cell+Times(GridStep(mate->port.facing),i));
            }
            if (port) for (std::size_t i=0;i<candidate.points.size();++i)
                for (std::size_t j=0;j+2<i;++j)
                    if (Radius(candidate.points[i],candidate.points[j])<=CliffRules::Trail().lanes) return;
            if (candidate.points.size()>20) {
                std::vector<MapGenMacroTerrain::Point> course;
                course.reserve(candidate.points.size());
                for (auto p : candidate.points) course.emplace_back(p.x,p.y);
                if (!MapGenMacroTerrain::Scan(course,false,0,true,true).empty()) return;
            }
            if (mate) *link=Link{*mate,{int(early)+!lead->straight,score},std::move(candidate)};
            else {
                earlyBest=early;
                best=score;
                arm=std::move(candidate);
            }
        };
        // Directional costs are final when a label leaves the queue.
        // Defer the more expensive whole-arm fit until endpoints are
        // ranked. Lower scoring ends cannot change an accepted choice.
        struct Goal { int score,order,state; bool exit,early,shelf; };
        std::vector<Goal> goals;
        while (!queue.empty()) {
            const auto [early,cost,p,id]=queue.top();
            queue.pop();
            const auto& label=labels[id];
            if (label.cost!=cost || label.early!=early) continue;
            const int steps=label.steps-(port ? 2 : 0);
            const auto u=label.dir;
            // A direct link spends the two shares of the arms it
            // replaces. Count the complete guide at both landings.
            if (!targets.empty() && steps>=0 && label.steps+2*CliffPortApproach+1<=2*length) {
                const auto [begin,end]=targets.equal_range(p);
                for (auto it=begin;it!=end;++it) {
                    const auto& [mate,lead]=it->second;
                    if (std::pair{int(early)+!lead.straight,cost}>=link->rank) continue;
                    const auto v=lead.second-lead.first;
                    const auto w=lead.first-(mate.port.cell+Times(GridStep(mate.port.facing),CliffPortApproach));
                    const int tangent=lead.straight ? CliffPortApproach+1 : (v==w ? 2 : 1);
                    if (u.x*v.x+u.y*v.y>=0 || (u+v==Point{} &&
                        label.run+tangent>MaximumBoundaryDirectionLength)) continue;
                    consider(id,cost,{},&mate,&lead);
                }
            }
            if (port && steps>=3) if (const auto j=joins.find(p);j!=joins.end()) {
                const auto& f=forks[j->second];
                // The seven reserved cells leading into a T are
                // already a full run. Approach them on a bend.
                const int score=100000-cost-(f.highway ? 100 : 0)
                    -(u+f.step==Point{} ? 1000*label.run : 0);
                if ((!early || earlyBest) && score>best && u.x*f.step.x+u.y*f.step.y<0) {
                    consider(id,score,Arm{{},f,{}});
                }
            }
            // Measure the visible arm in the same units as the final native trace.
            const double visible=port ? label.distance+prefix.size()-1 : steps;
            if (reach) {
                ++reach->explored;
                reach->distance=std::max(reach->distance,visible);
            }
            // A constrained landing can have less than its share of
            // the approach length. Keep such stops after all full arms
            // in this same search. They still need the fixed-port bound
            // and enough length on the independently selected other arm.
            const bool shelf=visible<minimum;
            if ((!shelf || (sharedLength && visible+2*std::numbers::sqrt2>MinimumDeadLength-1))
                && steps<=length && (!early || earlyBest)) {
                const auto advance=port ? std::hypot(p.x-port->cell.x,p.y-port->cell.y) : steps;
                const int score=int(12*advance)-cost/2+std::min(36,road[Index(p)])*3
                    +int(CoordinateHash(p.x,p.y,seed)%60);
                const bool far=!trunk || Radius(p,prefix.front())>=minimum;
                if (far && score+90>best && road[Index(p)]>tipGap) {
                    // An exit must still reach the rim in the remaining run.
                    const int n=MaximumBoundaryDirectionLength-label.run+1;
                    if (n>0 && !map.Contains(p+Times(u,n)))
                        goals.push_back({score+90,int(goals.size()),id,true,early,shelf});
                }
                if (far && score>best) goals.push_back({score,int(goals.size()),id,false,early,shelf});
            }
            if (steps>=(port ? std::max(length,extent/2) : length) || (best>50000 && cost>100000-best)) continue;
            const auto origin=p-Times(u,label.run);
            const int width=wave.RunWidth(origin,CoordinateHash(origin.x,origin.y,seed));
            for (int face=0;face<8;++face) {
                const auto v=GridStep(face),q=p+v;
                if (!Forward(p,u,v)) continue;
                const int nextId=slot(q,face);
                auto& next=labels[nextId];
                const int run=v==u ? label.run+1 : 1;
                const int bend=v==u ? 32*std::max(0,run-width) : 3*std::max(0,width-label.run);
                const int noise=int(CoordinateHash(q.x/width,q.y/width,seed)%9);
                // Reversing a bend immediately creates a long,
                // apparently straight staircase. Price that return
                // until the new tangent has had time to develop.
                const int backtrack=v!=u && label.run>0 && label.steps>=label.run
                    && label.prior==v ? 8+5*std::max(0,width+1-label.run) : 0;
                const bool turn=early || (steps<0 && u!=v);
                const int rank=steps<0 && !turn ? cost : cost+8+noise+bend+backtrack+
                    std::max(0,12-road[Index(q)])*2+(pendingRays[Index(q)] ? stopWalk : 0);
                if (next.cost!=INT_MAX && std::pair{turn,rank}>=std::pair{next.early,next.cost}) continue;
                next={rank,label.steps+1,label.source,id,q,v,v==u ? label.prior : u,run,
                    label.distance+(v.x && v.y ? std::numbers::sqrt2 : 1.),turn};
                queue.push({turn,rank,q,nextId});
            }
        }
        const auto lower=[](const Goal& a,const Goal& b) {
            if (a.shelf!=b.shelf) return a.shelf;
            if (a.early!=b.early) return a.early;
            return a.score==b.score ? a.order>b.order : a.score<b.score;
        };
        if (reach) reach->goals=int(goals.size());
        std::make_heap(goals.begin(),goals.end(),lower);
        while (!goals.empty() && (best==INT_MIN ||
            std::tuple{!goals.front().shelf,!goals.front().early,goals.front().score}>
                std::tuple{!arm.shelf,!earlyBest,best})) {
            std::pop_heap(goals.begin(),goals.end(),lower);
            const auto goal=goals.back();
            goals.pop_back();
            const auto& label=labels[goal.state];
            const auto finish=[&]() {
                if (goal.exit) return Outlet(label.at,label.dir,label.run);
                std::vector<Point> stem;
                for (int i=goal.state;i>=0;i=labels[i].back) stem.push_back(labels[i].at);
                if (label.source<0) {
                    stem.insert(stem.end(),prefix.rbegin()+1,prefix.rend());
                    std::reverse(stem.begin(),stem.end());
                } else {
                    const auto& f=forks[label.source];
                    for (int i=6;i>=0;--i) stem.push_back(f.at+Times(f.step,i));
                }
                return Stop(label.at,label.dir,stem);
            };
            auto terminal=finish();
            if (!terminal) continue;
            if (port && terminal->IsStop() &&
                FixedLength(*port,terminal->Mouth())<=MinimumDeadLength-1) continue;
            if (terminal->IsStop() && !avoid.empty() &&
                walk.Distance(std::array{terminal->terminal},avoid,stopWalk)>=0) continue;
            if (reach) ++reach->terminals;
            consider(goal.state,goal.score,Arm{{},{},*terminal,goal.shelf});
        }
        if (best==INT_MIN) return {};
        return arm;
    }
    std::optional<PathEnd> Head(const Arm& arm) const {
        return Stop(arm.points.front(),arm.points.front()-arm.points[1],arm.points);
    }
};
}


// Reproject the same candidate domain at two different decision points:
// before ramps may consume an approach and when pricing actual crossings.
// Only the latter registers a span. No native paving or travel path locks.
struct PathGraph::WoodSurvey {
    const std::set<Point>& clearance;
    IslandRoads* roads=nullptr;
    struct Site {
        PathBridge bridge;
        bool crossesSea;
        int blocked=0;
        bool crowded=false;
    };
    std::vector<Contour> rims;
    BankNetwork banks;
    bool joinIslands=false;
    std::vector<Site> candidates;
    std::ofstream log;
    using Group=std::vector<std::size_t>;
    std::vector<Group> IslandGroups(const TerrainPlan& terrain,const PathBridges& existing,
        const CliffRules& rules,const LocalWalkGraph::Regions* walk=nullptr,
        const LocalWalkGraph* ground=nullptr);
    std::vector<Group> Groups(const TerrainPlan& terrain,const PathBridges& existing,
        const CliffRules& rules,const LocalWalkGraph::Regions& walk,
        const LocalWalkGraph& ground,const PassageOrder& order);
    void Record(Point a,Point b,int level,const char* event) {
        if (log.is_open()) log<<a.x<<'\t'<<a.y<<'\t'<<b.x<<'\t'<<b.y<<'\t'<<level<<'\t'<<event<<'\n';
    }
};

// The same bank identities and the same complete group decision apply
// before ramp placement and on the final walk graph. The latter must
// actually touch each mainland's largest walkable component at both ends.
std::vector<PathGraph::WoodSurvey::Group> PathGraph::WoodSurvey::IslandGroups(
    const TerrainPlan& terrain,const PathBridges& existing,const CliffRules& rules,
    const LocalWalkGraph::Regions* walk,const LocalWalkGraph* ground)
{
    const auto& map=terrain.levels;
    const auto& water=terrain.water;
    if (!water.settlement.JoinsIslands()) return {};
    const auto surface=[&](Point p){return ReadBoundaryCell(map,terrain.wet,p);};
    const auto coast=IslandBankValues(map,water);
    const auto ids=walk ? banks.Representatives(map,walk->label) : std::vector<std::size_t>{};
    std::vector<BankApproach> sites;
    std::vector<FixedSpace> space;
    Group index;
    for (std::size_t i=0;i<candidates.size();++i) {
        const auto& site=candidates[i];
        const auto& s=site.bridge.span;
        if (!site.crossesSea || !s.Repairable() || s.elevated) continue;
        const auto a=map.Index(s.At(-1)),b=map.Index(s.At(s.Length()+1));
        const int u=coast[a],v=coast[b];
        if (!u || !v || u==v || banks.group[u-1]!=banks.group[v-1]) continue;
        if (walk && (!ids[u-1] || !ids[v-1] || walk->label[a]!=ids[u-1] || walk->label[b]!=ids[v-1])) continue;
        auto footprint=site.bridge.Declaration(rules,map,surface);
        if (map.fixtures.All().PlacementConflict(map,footprint) || std::ranges::any_of(existing.spans,
            [&](const PathBridge& prior) { return s.Overlap(prior.span).has_value(); })) continue;
        sites.push_back({s.first,s.last,u,v,s.Length(),-site.blocked-2*int(site.crowded)});
        space.push_back(std::move(footprint));
        index.push_back(i);
    }
    // Score the complete journey, including both approaches. At this
    // stage starts are still targets, so project each onto its own main
    // land component. Do not claim any point on a shortest path.
    if (ground && walk) for (int id=1;id<=int(banks.land.size());++id) {
        if (!ids[id-1] || std::ranges::none_of(sites,[&](const auto& s){
            return s.from==id || s.to==id;
        })) continue;
        std::vector<Point> targets;
        for (const auto& slot : water.settlement.slots) if (slot.island==id) targets.push_back(slot.target);
        if (targets.empty()) targets.push_back(water.primary[id-1].center);
        for (const auto target : targets) {
            Point origin{};
            int best=std::numeric_limits<int>::max();
            for (auto row : banks.land[id-1]) for (int x=row.first;x<row.past;++x) {
                const Point p{x,row.y};
                if (walk->label[map.Index(p)]!=ids[id-1]) continue;
                const auto delta=p-target;
                const int gap=delta.x*delta.x+delta.y*delta.y;
                if (gap<best) { best=gap; origin=p; }
            }
            const auto cost=ground->Distances(origin,std::numeric_limits<int>::max()/2);
            for (std::size_t i=0;i<sites.size();++i) {
                auto& site=sites[i];
                if (site.from!=id && site.to!=id) continue;
                const auto& s=candidates[index[i]].bridge.span;
                const auto landing=s.At(site.from==id ? -1 : s.Length()+1);
                site.access[site.to==id].push_back(cost[map.Index(landing)]);
            }
        }
    }
    // Ground decks allow only longitudinal travel. Test the land graph
    // with the whole set of decks taken out. An arm cannot borrow its
    // neighbour's deck, or cross the water and come back, to reach home.
    const auto connects=[&](std::span<const std::size_t> chosen) {
        if (!ground) return true;
        std::vector<Point> deck;
        for (auto i : chosen) {
            const auto& s=candidates[index[i]].bridge.span;
            for (int row=0;row<=s.Length();++row)
                for (int lane=-1;lane<=1;++lane) deck.push_back(s.At(row,lane));
        }
        const auto land=ground->Components(deck);
        const auto main=banks.Representatives(map,land.label);
        for (auto i : chosen) {
            const auto& s=candidates[index[i]].bridge.span;
            const auto a=main[sites[i].from-1],b=main[sites[i].to-1];
            if (!a || !b || land.label[map.Index(s.At(-1))]!=a ||
                land.label[map.Index(s.At(s.Length()+1))]!=b) return false;
        }
        return true;
    };
    const auto conflict=[&](std::size_t a,std::size_t b) {
        return candidates[index[a]].bridge.span.Overlap(candidates[index[b]].bridge.span).has_value() ||
            space[a].PlacementConflict(map,space[b]) || space[b].PlacementConflict(map,space[a]);
    };
    auto groups=SelectIslandCrossings(map,water,sites,conflict,connects);
    if (roads) {
        std::vector<const PathBridge*> spans;
        for (auto i : index) spans.push_back(&candidates[i].bridge);
        roads->Fit(terrain,rules,clearance,sites,spans,groups,conflict,connects);
    }
    for (auto& group : groups) for (auto& i : group) i=index[i];
    return groups;
}

static PassageOrder::Deck Mouths(const PathBridge& b)
{
    const auto port=[](const PathIntersection& p) {return PassagePort{p.contour,int(p.edge),0};};
    return {port(b.banks.front()),port(b.banks.back())};
}

std::vector<PathGraph::WoodSurvey::Group> PathGraph::WoodSurvey::Groups(const TerrainPlan& terrain,
    const PathBridges& existing,const CliffRules& rules,
    const LocalWalkGraph::Regions& walk,const LocalWalkGraph& ground,const PassageOrder& order)
{
    const auto& action=terrain.levels.symmetry;
    std::vector<Group> groups;
    if (!action.Enabled()) {
        for (std::size_t i=0;i<candidates.size();++i) groups.push_back({i});
        return groups;
    }
    groups=IslandGroups(terrain,existing,rules,&walk,&ground);
    // Optional shortcuts are matched by the actual banks they join.
    // A long meander can place the counterpart on another native axis.
    // Physical clearance, benefit and both walking ends are still tested
    // with the complete group present in the common placement pass.
    const auto optional=[&](std::size_t i) {
        return terrain.water.primary.empty() || !candidates[i].crossesSea;
    };
    const auto& peers=order.Peers();
    using Role=std::tuple<std::size_t,std::size_t,int,bool,bool>;
    std::map<Role,Group> catalogue;
    const auto role=[&](const PathBridge& bridge,std::size_t u,std::size_t v) {
        const auto& s=bridge.span;
        return Role{std::min(u,v),std::max(u,v),s.level,s.elevated,!bridge.waters.empty()};
    };
    for (std::size_t i=0;i<candidates.size();++i) if (optional(i)) {
        const auto& b=candidates[i].bridge;
        catalogue[role(b,b.banks.front().contour,b.banks.back().contour)].push_back(i);
    }
    std::set<Group> seen;
    for (std::size_t i=0;i<candidates.size();++i) if (optional(i)) {
        const auto& source=candidates[i].bridge;
        const auto& s=source.span;
        auto from=source.banks.front().contour,to=source.banks.back().contour;
        // Reflection exchanges the two open banks of a channel. Their
        // ordered, non-crossing spans must each map to themselves: an
        // exchange of consecutive decks would invert the order on one
        // bank. A meander need not centre either mouth on the axis.
        if (action.Reflection() && from!=to && !rims[from].closed && !rims[to].closed
            && peers.at(from)==to && peers.at(to)==from) {
            groups.push_back({i});
            continue;
        }
        Group group{i};
        int k=1;
        for (;k<action.order;++k) {
            from=peers.at(from);
            to=peers.at(to);
            const auto bucket=catalogue.find(role(source,from,to));
            if (bucket==catalogue.end()) break;
            const auto a=action.Map(s.At(-1),k),b=action.Map(s.At(s.Length()+1),k);
            const auto distance=[&](std::size_t j) {
                const auto& target=candidates[j].bridge;
                const auto& t=target.span;
                const auto p=t.At(-1),q=t.At(t.Length()+1);
                const int direct=std::max(Radius(a,p),Radius(b,q)),reverse=std::max(Radius(a,q),Radius(b,p));
                const int offset=from==to ? std::min(direct,reverse)
                    : target.banks.front().contour==from ? direct : reverse;
                const int span=std::abs(s.Length()-t.Length());
                return std::tuple{std::max(offset,span),offset,span,j};
            };
            // Match the intervals between existing approaches before
            // using geometric distance to select a crossing there.
            const auto mouths=Mouths(source);
            const auto compatible=[&](std::size_t j) {
                const auto t=Mouths(candidates[j].bridge);
                return (order.Matches(mouths[0],t[0],k) && order.Matches(mouths[1],t[1],k)) ||
                    (order.Matches(mouths[0],t[1],k) && order.Matches(mouths[1],t[0],k));
            };
            auto available=bucket->second | std::views::filter(compatible);
            const auto hit=std::ranges::min_element(available,{},distance);
            if (hit==available.end()) break;
            const auto peer=*hit;
            if (std::ranges::find(group,peer)!=group.end()) {
                // One physical deck may represent both directions only
                // when the transformation really carries it onto itself.
                if (std::get<1>(distance(peer))) break;
            } else group.push_back(peer);
        }
        if (k!=action.order || action.order%group.size()) continue;
        std::ranges::sort(group);
        if (seen.insert(group).second) groups.push_back(std::move(group));
    }
    return groups;
}

PathGraph::WoodSurvey PathGraph::SurveyWood(const TerrainPlan& terrain,const std::set<Point>& clearance,
    const CliffRules& rules,const std::filesystem::path& directory) const
{
    WoodSurvey result{clearance};
    const auto& map=terrain.levels;
    const auto surface=[&](Point p){ return ReadBoundaryCell(map,terrain.wet,p); };
    result.rims=terrain.Boundaries();
    const auto& rims=result.rims;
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
    // A sea lane is eligible only for the spanning forest of the primary
    // islands. Ordinary wood proposals still exclude every sea and lake.
    result.banks=BankNetwork::Survey(map,terrain.water,surface);
    const bool joinInland=terrain.water.primary.empty() && result.banks.land.size()>1;
    const bool joinIslands=terrain.water.settlement.JoinsIslands() || joinInland;
    const auto sea=[&](Point p) {
        const auto owner=surface(p).waterOwner;
        return owner && Covers(seas[owner-1],p);
    };
    const auto channel=[&](Point p) {
        const auto owner=surface(p).waterOwner;
        if (!owner) return false;
        if (Covers(lakes[owner-1],p)) return joinInland;
        return sea(p) ? joinIslands : !terrain.water.regions[owner-1].bankWidths.empty();
    };
    result.joinIslands=joinIslands;
    if (joinIslands && !directory.empty()) {
        result.log.open(directory/"island-crossings.tsv");
        result.log<<"x\ty\tx2\ty2\tlevel\tstage\n";
    }
    std::vector<PathCurve> axes;
    for (const auto& rim : rims) for (auto edge : rim.Edges()) {
        if (!edge.InMap(map)) continue;
        const auto step=Direction[edge.outward];
        if (step.x+step.y<0) continue;
        auto a=edge.high,b=edge.Low();
        const auto upper=surface(a),floor=surface(b);
        if (upper.waterOwner) continue;
        if (upper.level==floor.level) {
            if (!channel(b)) continue;
            while (map.Contains(b) && channel(b) && surface(b)==floor) b=b+step;
        } else {
            // Elevated wood uses two existing high banks and the lower
            // course between them. Never create a support or cut a ramp.
            if (upper.level-floor.level!=4) continue;
            int length=1;
            while (length+1<BridgeSpan::MaximumWoodRows && map.Contains(b) && surface(b).level==floor.level) {
                b=b+step;
                ++length;
            }
        }
        if (!map.Contains(b) || upper!=surface(b) || !terrain.water.AllowsLink(map,a,b)) continue;
        if (b.x-a.x+b.y-a.y+1>BridgeSpan::MaximumWoodRows) continue;
        result.Record(a,b,upper.level,"axis");
        PathCurve line(axes.size(),CliffRules::Trail());
        line.guide_=PathCurve::OpenGuide({a,edge.outward^2,CliffPort::Center},{b,edge.outward,CliffPort::Center});
        axes.push_back(std::move(line));
    }
    const auto hits=Intersections(axes,map,surface,rims);
    std::set<std::pair<Point,Point>> surveyed;
    for (std::size_t i=0;i<hits.size();++i) {
        const auto pair=BankInterval(std::span(hits).subspan(i));
        if (pair.empty()) continue;
        result.Record(pair.front().from,pair.back().to,pair.front().fromLevel,"contacts");
        auto bridge=PathBridges::Propose(map,surface,pair,axes[hits[i].section],rules,true);
        if (!bridge) continue;
        auto& span=bridge->span;
        // Leave two dry rows for the shore and beach before the path
        // sockets. The water crossing itself stays on its original axis.
        const auto u=span.At(1)-span.first;
        const auto offset=Point{}-bridge->passage.ports.front().seam.cell;
        if (!span.elevated) {
            const auto setback=Times(u,BankApproach::Setback);
            span.first=span.first-setback;
            span.last=span.last+setback;
            if (terrain.water.settlement.JoinsIslands())
                CenterIslandCrossing(map.symmetry,span.first,span.last);
        }
        if (!span.ValidExtent() || !surveyed.emplace(span.first,span.last).second) continue;
        // The trial axis can be much shorter than the final bridge. Both
        // outer lanes must clear water, potentially skipping a whole cape.
        // Recheck the actual walkable ends and every dry contact on a low deck.
        const auto permitted=[&](Point p){ return terrain.water.AllowsLink(map,pair.front().from,p); };
        if (!terrain.water.islandGroups.empty() &&
            (!permitted(span.At(-1)) || !permitted(span.At(span.Length()+1)))) {
            result.Record(span.first,span.last,span.level,"foreign-approach");
            continue;
        }
        result.Record(span.first,span.last,span.level,"declared");
        bool clear=true,crossesSea=false;
        for (int row=-2;clear && row<=span.Length()+2;++row) for (int lane=-1;lane<=1;++lane) {
            const auto p=span.At(row,lane);
            const bool inside=row>0 && row<span.Length();
            const int level=inside ? span.Floor() : span.level;
            const int margin=span.elevated ? 1 : 2;
            if (!map.InsideLocalSize(p,level) || map.Level(p)!=level || clearance.contains(p)
                || (surface(p).waterOwner && (!channel(p) || row<margin || row>span.Length()-margin))) {
                clear=false;
                break;
            }
            if (!terrain.water.islandGroups.empty() && (!inside || !span.elevated) &&
                !surface(p).waterOwner && !permitted(p)) { clear=false; break; }
            if (const auto owner=surface(p).waterOwner; owner && joinIslands)
                crossesSea|=sea(p) || (joinInland && Covers(lakes[owner-1],p));
        }
        if (!clear) continue;
        result.Record(span.first,span.last,span.level,"clear");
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
        result.Record(span.first,span.last,span.level,crossesSea ? "sea" : "other");
        result.candidates.push_back({std::move(*bridge),crossesSea});
    }
    // The three-lane dry clearance may extend a proposed crossing
    // past several wet fingers. Its original short interval no longer
    // identifies the banks reached by the built axis. Intersect all
    // full axes together, using the same oriented faces as the paths.
    std::vector<PathCurve> decks;
    for (std::size_t i=0;i<result.candidates.size();++i) {
        const auto& s=result.candidates[i].bridge.span;
        if (s.elevated) continue;
        PathCurve axis(i,CliffRules::Trail());
        for (int row=0;row<=s.Length();++row) axis.guide_.push_back(s.At(row));
        decks.push_back(std::move(axis));
    }
    if (!decks.empty()) {
        const auto contacts=Intersections(decks,map,surface,rims);
        auto pending=std::span(contacts);
        for (const auto& axis : decks) {
            auto& link=result.candidates[axis.Id()].bridge;
            std::size_t count=0;
            while (count<pending.size() && pending[count].section==axis.Id()) ++count;
            if (!link.BindGroundBanks(pending.first(count),surface))
                result.Record(link.span.first,link.span.last,link.span.level,"missing-bank");
            pending=pending.subspan(count);
        }
        std::erase_if(result.candidates,[](const auto& site){return site.bridge.banks.empty();});
    }
    return result;
}

void PathGraph::ReserveBankSeats(const TerrainPlan& terrain,const PathBridges& bridges,
    const std::set<Point>& clearance,const CliffRules& rules,std::vector<bool>& reserve,
    const std::filesystem::path& directory) const
{
    const auto& water=terrain.water;
    if (!water.settlement.JoinsIslands()) return;
    const auto& map=terrain.levels;
    const auto surface=[&](Point p){ return ReadBoundaryCell(map,terrain.wet,p); };
    auto projected=SurveyWood(terrain,clearance,rules,{});
    const auto groups=map.symmetry.Enabled() ? projected.IslandGroups(terrain,bridges,rules) :
        std::vector<WoodSurvey::Group>{};
    std::set<std::size_t> selected;
    for (const auto& group : groups) selected.insert(group.begin(),group.end());
    // Coast labels are geographical. Corridor motion need not stay
    // within the initial lateral slack or use the original pair of banks.
    std::vector<int> parent(water.primary.size()+1);
    std::iota(parent.begin(),parent.end(),0);
    const auto origins=IslandBankValues(map,water);
    const auto root=[&](int i){ while (i!=parent[i]) i=parent[i]; return i; };
    const auto pair=[&](const BridgeSpan& span) -> std::pair<int,int> {
        const auto a=span.At(-1),b=span.At(span.Length()+1);
        if (!map.Contains(a) || !map.Contains(b)) return {};
        const int u=origins[map.Index(a)],v=origins[map.Index(b)];
        if (!u || !v || u==v || projected.banks.group[u-1]!=projected.banks.group[v-1]) return {};
        return std::minmax(u,v);
    };
    for (const auto& prior : bridges.spans) if (prior.span.exitSide<0) {
        const auto [u,v]=pair(prior.span);
        if (u) parent[root(u)]=root(v);
    }
    using Edge=std::pair<int,int>;
    struct Option { Edge edge; const BridgeSpan* span; };
    std::map<Edge,int> count;
    std::vector<Option> options;
    for (const auto& site : projected.candidates) {
        if (map.symmetry.Enabled() && !selected.contains(&site-projected.candidates.data())) continue;
        const auto& bridge=site.bridge;
        const auto edge=pair(bridge.span);
        if (!edge.first || (!map.symmetry.Enabled() && root(edge.first)==root(edge.second))) continue;
        if (map.fixtures.All().PlacementConflict(map,bridge.Declaration(rules,map,surface)) ||
            std::ranges::any_of(bridges.spans,[&](const auto& b){return bridge.span.Overlap(b.span).has_value();})) continue;
        ++count[edge];
        options.push_back({edge,&bridge.span});
    }
    // Secure the most constrained contacts before common alternatives.
    // Symmetric groups have already been checked together. Preserve their
    // closing crossing on a ring. Ordinary surveys use a spanning forest.
    // Only the three lanes and two dry approach rows are reserved.
    std::ranges::sort(options,{},[&](const Option& o) {
        return std::tuple{count.at(o.edge),o.span->Length(),o.span->first,o.span->last};
    });
    std::ofstream log;
    if (!directory.empty()) {
        log.open(directory/"reserved-banks.tsv");
        log<<"from\tto\toptions\tx\ty\tx2\ty2\tlevel\n";
    }
    reserve.resize(std::size_t(map.Extent())*map.Extent());
    std::vector<const BridgeSpan*> kept;
    for (const auto& [edge,s] : options) {
        const auto [u,v]=edge;
        if ((!map.symmetry.Enabled() && root(u)==root(v)) ||
            std::ranges::any_of(kept,[&](const auto* t){return s->Overlap(*t).has_value();})) continue;
        kept.push_back(s);
        parent[root(u)]=root(v);
        for (int i=-2;i<=s->Length()+2;++i) for (int lane=-1;lane<=1;++lane)
            reserve[map.Index(s->At(i,lane))]=true;
        if (log.is_open()) log<<u<<'\t'<<v<<'\t'<<count.at(edge)<<'\t'<<s->first.x<<'\t'<<s->first.y
            <<'\t'<<s->last.x<<'\t'<<s->last.y<<'\t'<<s->level<<'\n';
    }
}

void PathGraph::PlanWoodBridges(TerrainPlan& terrain,const RampPlan& ramps,std::span<const WaterBridgePlacement> waterBridges,
    PathBridges& bridges,const std::set<Point>& clearance,const CliffRules& rules,int density,std::uint32_t seed,
    const std::filesystem::path& directory)
{
    auto& map=terrain.levels;
    const auto surface=[&](Point p){ return ReadBoundaryCell(map,terrain.wet,p); };
    auto projected=SurveyWood(terrain,clearance,rules,directory);
    if (islandRoads_.density) projected.roads=&islandRoads_;
    auto& candidates=projected.candidates;
    const auto& rims=projected.rims;
    const auto& banks=projected.banks;
    const auto joinIslands=projected.joinIslands;
    using Site=WoodSurvey::Site;
    // Price the same straight approaches that trail growth will need.
    auto terrainWalk=Walking(terrain,ramps,waterBridges);
    TrailSpace room(terrain,rules,terrainWalk,seed);
    for (const auto& line : sections_) room.Remember(line);
    for (auto& site : candidates) {
        const auto& span=site.bridge.span;
        for (const auto& port : span.Passage().ports)
            site.blocked+=!room.Straight(At(port.seam,span.first));
        site.crowded=span.CrowdsApproachView(map,map.fixtures.All().room);
    }
    std::ranges::sort(candidates,{},[&](const Site& site){
        const auto& span=site.bridge.span;
        const auto a=span.first;
        return std::tuple{!site.crossesSea,site.crowded,span.Length()+4*site.blocked,site.blocked,CoordinateHash(a.x,a.y,seed),a};
    });
    std::ofstream log;
    if (!directory.empty()) {
        log.open(directory/"wood-sites.tsv");
        log<<"x\ty\tx2\ty2\twithout\twith\tresult\tblocked-banks\tform\tprior-highways\tisland-link\trequired-bank"
           <<"\twater\tlevel\tfirst-crossing\n";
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
    LocalWalkGraph::Regions regions;
    std::set<std::size_t> islands;
    const auto surveyIslands=[&] {
        regions=baseline.Components();
        const auto ids=banks.Representatives(map,regions.label);
        islands.clear();
        for (auto id : ids) if (id) islands.insert(id);
    };
    const auto needed=[&](const BridgeSpan& span) {
        if (islands.size()<2) return false;
        const auto a=regions.label[map.Index(span.At(-1))];
        const auto b=regions.label[map.Index(span.At(span.Length()+1))];
        return a!=b && islands.contains(a) && islands.contains(b);
    };
    if (joinIslands) {
        surveyIslands();
        // Required components take precedence over a shorter optional
        // detour, including across a river arm outside the sea basin.
        std::stable_partition(candidates.begin(),candidates.end(),[&](const Site& site) {
            return needed(site.bridge.span);
        });
    }
    bool checkedBypasses=false;
    struct Proposal {
        Site* site;
        FixedSpace space;
        std::pair<LocalWalkGraph::Trip,LocalWalkGraph::Trip> travel;
    };
    std::vector<bool> placed(candidates.size());
    PassageOrder order(map.symmetry,rims,ramps.ramps);
    // A fall splits a river into independently usable reaches. A short
    // crossing downstream should not consume the entire ground budget
    // before a bank pair upstream has even been considered. Keep the
    // original order among equally served sites, including the length
    // preference, and never resubmit a group that failed a check.
    std::set<int> served;
    for (const auto& prior : bridges.spans)
        if (prior.span.exitSide<0) served.insert(prior.waters.begin(),prior.waters.end());
    for (const auto& shallow : waterBridges)
        served.insert(surface(shallow.origin+shallow.shape->Offset(0,1)).waterOwner);
    const auto groups=projected.Groups(terrain,bridges,rules,regions,baseline,order);
    std::vector<std::size_t> pending(groups.size());
    std::iota(pending.begin(),pending.end(),0);
    const auto opensReach=[&](const PathBridge& bridge) {
        return std::ranges::any_of(bridge.waters,[&](int id){return !served.contains(id);});
    };
    const auto distribute=[&](auto begin) {
        // Rank legal alternatives by the remaining trips they improve.
        // Reach coverage and mandatory connectivity keep precedence.
        std::optional<PassageBenefit> benefit;
        if (!map.trips.empty() && begin!=pending.end()) benefit.emplace(baseline,map.trips);
        // Only reorder the remaining river sites. Island links and
        // high bridges retain their slots and their separate quotas.
        struct Choice {
            int category;
            PassageCost::Saving cost;
            std::size_t index;
            auto operator<=>(const Choice&) const = default;
        };
        std::vector<Choice> channel;
        const auto river=[&](std::size_t k) {
            const auto& site=candidates[groups[k].front()];
            return !site.crossesSea && !site.bridge.span.elevated;
        };
        for (auto it=begin;it!=pending.end();++it) if (river(*it)) {
            const auto& group=groups[*it];
            const bool fresh=std::ranges::any_of(group,[&](auto i) {
                return opensReach(candidates[i].bridge);
            });
            PassageCost cost;
            if (benefit) for (auto i : group) {
                const auto& s=candidates[i].bridge.span;
                cost.Include(benefit->Via(s.At(-1),s.At(s.Length()+1),s.Length()+2));
            }
            channel.push_back({needed(candidates[group.front()].bridge.span) ? 0 : fresh ? 1 : 2,cost.rank,*it});
        }
        std::ranges::sort(channel);
        auto next=channel.begin();
        for (auto it=begin;it!=pending.end();++it) if (river(*it)) *it=(next++)->index;
    };
    if (!served.empty() || !map.trips.empty()) distribute(pending.begin());
    for (auto it=pending.begin();it!=pending.end();++it) {
        const auto& group=groups[*it];
        if (std::ranges::any_of(group,[&](auto i){return placed[i];})) continue;
        const auto& first=candidates[group.front()].bridge.span;
        const bool required=needed(first);
        if (!required && int(group.size())>remaining[first.elevated]) continue;
        std::vector<Proposal> proposals;
        for (auto i : group) {
            auto& site=candidates[i];
            const auto& b=site.bridge;
            const auto& s=b.span;
            if (required!=needed(s) || (!required && site.crossesSea)) break;
            if (required) projected.Record(s.first,s.last,s.level,"connects");
            // A four-neighbour detour can look long on staggered banks.
            // Compare both complete axes, including a bend in the river.
            const auto conflicts=[&](const PathBridge& other) {
                const auto& t=other.span;
                if (s.Overlap(t)) return true;
                if (required) return false;
                const bool common=std::ranges::any_of(b.waters,[&](int id){
                    return id && std::ranges::find(other.waters,id)!=other.waters.end();
                });
                const int dx=std::max({0,s.first.x-t.last.x,t.first.x-s.last.x});
                const int dy=std::max({0,s.first.y-t.last.y,t.first.y-s.last.y});
                if (common && !t.paved) return std::max(dx,dy)<=30;
                if (s.AlongX()!=t.AlongX()) return false;
                return (s.AlongX() ? dy : dx)<=20 && (s.AlongX() ? dx : dy)<=(common ? 20 : 0);
            };
            if (std::ranges::any_of(bridges.spans,conflicts)) break;
            auto space=b.Declaration(rules,map,surface);
            if (map.fixtures.All().PlacementConflict(map,space) ||
                std::ranges::any_of(proposals,[&](const Proposal& other) {
                    return conflicts(other.site->bridge) || other.space.PlacementConflict(map,space)
                        || space.PlacementConflict(map,other.space);
                })) break;
            proposals.push_back({&site,std::move(space),{}});
        }
        if (proposals.size()!=group.size()) continue;
        // Evaluate each bridge with its partners present, before exposing
        // any fixture. An optional group can never leave a lone shortcut.
        auto with=baseline;
        bool useful=true;
        for (auto& proposal : proposals) {
            if (&proposal!=&proposals.front()) with=baseline;
            for (const auto& other : proposals)
                if (&other!=&proposal) other.site->bridge.span.Attach(with);
            const auto& s=proposal.site->bridge.span;
            proposal.travel=s.Measure(with);
            useful&=BridgeBenefit(proposal.travel.first,proposal.travel.second,false,s.elevated);
        }
        const auto report=[&](const char* why){
            if (!log.is_open()) return;
            for (const auto& proposal : proposals) {
                const auto& site=*proposal.site;
                const auto& s=site.bridge.span;
                const auto& [before,after]=proposal.travel;
                log<<s.first.x<<'\t'<<s.first.y<<'\t'<<s.last.x<<'\t'<<s.last.y<<'\t'
                    <<before.length<<'\t'<<after.length<<'\t'<<why<<'\t'<<site.blocked<<'\t'
                    <<(s.elevated ? "elevated" : "ground")<<'\t'<<highways<<'\t'<<site.crossesSea<<'\t'<<required
                    <<'\t'<<(site.bridge.waters.empty() ? 0 : site.bridge.waters.front())<<'\t'<<s.level
                    <<'\t'<<opensReach(site.bridge)<<'\n';
            }
        };
        if (!useful) { report("insufficient"); continue; }
        // A previously marginal highway cannot veto the only link
        // between required components. Its actual approaches and every
        // transit must still pass the independent physical checks.
        if (!required && !checkedBypasses) {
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
        for (const auto& proposal : proposals) proposal.site->bridge.span.Attach(addition);
        // The candidate is read-only during this batch. Each travel
        // query owns its walk graph, and all must agree before insertion.
        struct Verdict { bool rejected=false; std::exception_ptr failure; };
        std::vector<Verdict> checks(network.size());
        std::for_each(std::execution::par,checks.begin(),checks.end(),[&](Verdict& check) {
            try {
                const auto& other=network[&check-checks.data()];
                const auto stage=required && other.crossing->span.paved
                    ? TravelStage::AsBuilt : TravelStage::Planning;
                check.rejected=!other.Check(addition,network,stage,nullptr,{}).empty();
            } catch (...) { check.failure=std::current_exception(); }
        });
        if (std::ranges::any_of(checks,[](const Verdict& check) {
                if (check.failure) std::rethrow_exception(check.failure);
                return check.rejected;
            }) || std::ranges::any_of(waterBridges,[&](const auto& water){
                return !WaterBridgeRoute(map,water).Issue(with).empty();
            })) { report("neighbor"); continue; }
        if (map.symmetry.Enabled()) {
            std::vector<PassageOrder::Deck> contacts;
            for (const auto& p : proposals) contacts.push_back(Mouths(p.site->bridge));
            if (!order.Insert(contacts)) { report("port-order"); continue; }
        }
        report("accepted");
        const auto covered=served.size();
        for (auto i : group) {
            placed[i]=true;
            const auto& wet=candidates[i].bridge.waters;
            served.insert(wet.begin(),wet.end());
        }
        const auto symmetryGroup=map.symmetry.Enabled() ? bridges.spans.size()+1 : 0;
        for (auto& proposal : proposals) {
            auto& site=*proposal.site;
            auto& b=site.bridge;
            b.symmetryGroup=symmetryGroup;
            b.fixture=FixtureId{FixtureId::Bridge,next++};
            map.fixtures.Set(*b.fixture,std::move(proposal.space));
            b.node=nextNode_++;
            b.passage.ports.clear();
            b.unserved={"no-trail","no-trail"};
            auto& bridge=bridges.spans.emplace_back(std::move(b));
            if (bridge.span.elevated) bridges.InsertHeads(bridge,rules,bridge.ProjectHeads(rules,rims));
            accessLinks_.push_back(&bridge);
            network.emplace_back(&bridge);
            if (!site.crossesSea && remaining[bridge.span.elevated]) --remaining[bridge.span.elevated];
        }
        baseline=std::move(with);
        if (required) surveyIslands();
        if (covered!=served.size() || !map.trips.empty()) distribute(it+1);
    }
    if (map.symmetry.Enabled() && joinIslands && !terrain.water.primary.empty())
        banks.Check(map,regions.label,directory.empty() ? directory : directory/"symmetric-bank-links.tsv");
    if (!bridges.spans.empty())
        bridges.CheckTravel(*this,terrainWalk,TravelStage::AsBuilt,directory.empty() ? directory : directory/"wood-travel.tsv");
}

void PathGraph::PlanTrails(TerrainPlan& terrain,RampPlan& ramps,std::span<const WaterBridgePlacement> waterBridges,
    PathBridges& bridges,std::set<Point>& clearance,const CliffRules& rules,int density,int strength,std::uint32_t seed,
    const std::filesystem::path& directory)
{
    auto& map=terrain.levels;
    const int scale=map.Width()+map.Height();
    const int minimum=std::max(MinimumDeadLength,scale/20+1);
    const int reach=std::max(minimum+8,scale/5);
    const auto profile=CliffRules::Trail();
    auto walk=Walking(terrain,ramps,waterBridges);
    for (const auto& b : bridges.spans) b.span.Attach(walk);
    TrailSpace space(terrain,rules,walk,seed,strength);
    for (const auto& section : sections_) space.Remember(section);
    std::ofstream log,grades,survey,reachLog,linkLog;
    if (!directory.empty()) {
        grades.open(directory/"trail-grades.tsv");
        grades<<"node\tcontour\tlanes\tturn\tstagger\twave\tfitted\tx\ty\tremaining-tread"
            "\tramp\tflat-parts\tbends\tchanged-vertices\tchanged-cells\n";
        survey.open(directory/"trail-ramps.tsv");
        survey<<"index\tcontour\tlanes\tx\ty\tresult\tlow-mouths\thigh-mouths\topen-low\topen-high"
            "\tlow-x\tlow-y\thigh-x\thigh-y\tflat-parts\tbends\tchanged-vertices\tchanged-cells\tconstrained-mouths\n";
        log.open(directory/"trail-growth.tsv");
        log<<"source\tx\ty\tlength\tend-x\tend-y\tresult\n";
        reachLog.open(directory/"trail-reach.tsv");
        linkLog.open(directory/"trail-links.tsv");
        linkLog<<"ramp\tend\tpeer\tpeer-end\tstandalone-blocks-peer\tselected\tfirst\n";
        reachLog<<"ramp\tend\tx\ty\tlevel\tminimum\treached\tlongest\tgoals\tterminals\tarm-points\tlink-points\tpeer"
            "\tarm-length\tlink-length\tshort-shelf\tlink-turns\tstandalone-end-x\tstandalone-end-y\n";
    }
    int length=0;
    const int target=std::max(minimum+10,(map.Width()*map.Height()*density)/2700);
    const auto connect=[&](Arm arm,const char* source,std::optional<PathEnd> from={},std::size_t owner=0,
        std::optional<std::size_t> finish={}) {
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
            line.nodes_={from ? owner : nextNode_++,finish ? *finish : nextNode_++};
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
    struct Opening {
        std::size_t index;
        RampShape grade;
        TrailGradeReport report;
        std::array<CliffPort,2> ports;
        bool closed=false;
    };
    std::vector<Opening> openings;
    const auto record=[&](std::size_t index,const TrailGradeReport& report,const char* reason,
        const std::array<CliffPort,2>* ports=nullptr) {
        if (!survey.is_open()) return;
        const auto& ramp=ramps.ramps[index];
        const auto at=ramp.origin+ramp.shape->ports[0].cell;
        survey<<index<<'\t'<<ramp.contour<<'\t'<<ramp.shape->lanes<<'\t'<<at.x<<'\t'<<at.y<<'\t'<<reason;
        for (auto count : report.landings) survey<<'\t'<<count;
        for (auto count : report.available) survey<<'\t'<<count;
        if (ports) for (const auto port : *ports)
            survey<<'\t'<<Across(port).cell.x<<'\t'<<Across(port).cell.y;
        else survey<<"\t\t\t\t";
        survey<<'\t'<<report.flatParts<<'\t'<<report.bends<<'\t'<<report.changedVertices<<'\t'<<report.changedCells
            <<'\t'<<report.landingTurns<<'\n';
    };
    // Survey every selected opening before spending the density budget
    // or choosing a wood-bridge terminal beside an unserved ramp.
    for (std::size_t index=0;index<ramps.ramps.size();++index) {
        const auto& ramp=ramps.ramps[index];
        if (ramp.pathNode) { record(index,{},"bound"); continue; }
        TrailGradeSpace room;
        // Coordinated landings are hard endpoints of this grade.
        // Remove incompatible sources and sinks before reverse distances
        // and vertex propagation. Otherwise every path to an unusable
        // mouth can occupy the search queue before Finish rejects it.
        const bool coordinated=map.symmetry.Enabled();
        room.approach=[&](CliffPort p,int z) {
            if (coordinated && Across(p).cell!=(z ? ramp.shape->upperLanding : ramp.shape->lowerLanding))
                return false;
            return space.Approach(At(p,ramp.origin));
        };
        room.turnsAtLanding=[&](CliffPort p,int) { return !space.Straight(At(p,ramp.origin)); };
        room.landing=[&](Point p,int z) { return space.Landing(p+ramp.origin,z+ramp.datum); };
        room.playable=[&](Point p,int z,int slope) { return map.InsideLocalSize(p+ramp.origin,z+ramp.datum,slope); };
        TrailGradeReport report;
        // A local trail is free to choose its surface and turns. It may
        // not relocate or lengthen an already coordinated walk.
        if (coordinated) room.accepts=[&,steps=RampWalk(ramp).size()](const TrailCrossing& grade) {
            const auto& shape=*ramp.shape;
            return !grade.walk.empty() && grade.walk.front()==shape.upperLanding &&
                grade.walk.back()==shape.lowerLanding && grade.walk.size()==steps;
        };
        auto grade=SolveTrailGrade(rules,*ramp.shape,room,report);
        if (!grade) {
            record(index,report,!report.landings[0] || !report.landings[1] ? "no-full-row"
                : !report.available[0] || !report.available[1] ? "approach" : "surface");
            continue;
        }
        const auto& ends=grade->passage->ports;
        const std::array ports{At(ends[0].seam,ramp.origin),At(ends[1].seam,ramp.origin)};
        if (!report.landingTurns) for (auto port : ports) space.Hold(port,1);
        openings.push_back({index,std::move(*grade),report,ports});
    }
    std::ranges::stable_sort(openings,[&](const auto& a,const auto& b) {
        if (a.report.landingTurns!=b.report.landingTurns)
            return a.report.landingTurns<b.report.landingTurns;
        return RampWidth(ramps.ramps[a.index])>RampWidth(ramps.ramps[b.index]);
    });

    // Give each bank its own real socket. An independent bridge is still
    // a walking connection when neither approach has room for a trail.
    // As with the surveyed grades, keep the more constrained bank
    // approaches out of an open mouth's way. Each port is grown once.
    const auto bank=[&](auto& b,std::size_t i) {
        const auto image=b.span.Passage();
        const auto& port=image.ports[i];
        const auto mouth=At(port.seam,b.span.first);
        auto arm=space.Grow(*this,reach,minimum,mouth);
        if (arm.points.empty()) return;
        const auto index=b.passage.ports.size();
        b.passage.ports.push_back(port);
        const PathEnd end{mouth.cell,Across(mouth),&b.passage,index};
        if (!connect(std::move(arm),"wood",end,b.node)) b.passage.ports.pop_back();
        else b.unserved[i].clear();
    };
    std::vector<std::pair<std::size_t,std::size_t>> constrained;
    for (std::size_t j=0;j<bridges.spans.size();++j) {
        auto& b=bridges.spans[j];
        if (!b.optional || !b.passage.ports.empty()) continue;
        const auto image=b.span.Passage();
        for (std::size_t i=0;i<2;++i) {
            if (space.Uncontested(At(image.ports[i].seam,b.span.first))) bank(b,i);
            else constrained.emplace_back(j,i);
        }
    }
    // Select both approaches before exchanging a tread. A failed pair
    // leaves the ordinary ramp and its original boundary interval intact.
    // Preserve room for the least constrained through connections first.
    // A mouth which needs an immediate turn can then use free side space,
    // without a speculative straight reservation across the next bank.
    int remaining=int(std::ranges::count_if(openings,[](const auto& o){return !o.report.landingTurns;}));
    const auto close=[&](Opening& selected) {
        selected.closed=true;
        for (const auto port : selected.ports) space.Hold(port,-1);
        --remaining;
    };
    const auto publish=[&](const Opening& opening,const RampShape* grade,std::size_t node) {
        auto& ramp=ramps.ramps[opening.index];
        ramp.shape=grade;
        ramp.pathNode=node;
        const auto& report=opening.report;
        const auto& a=opening.ports[0];
        record(opening.index,report,"served",&opening.ports);
        if (grades.is_open()) grades<<node<<'\t'<<ramp.contour<<'\t'<<grade->lanes<<'\t'<<grade->turn
            <<'\t'<<grade->stagger<<'\t'<<grade->wave<<"\t1\t"<<a.cell.x<<'\t'<<a.cell.y
            <<'\t'<<std::ranges::count(grade->frames,false,&RampFrame::wing)-grade->passage->frames.size()
            <<'\t'<<opening.index<<'\t'<<report.flatParts<<'\t'<<report.bends
            <<'\t'<<report.changedVertices<<'\t'<<report.changedCells<<'\n';
    };
    const auto failed=[&](const Opening& opening,const char* reason) {
        record(opening.index,opening.report,reason,&opening.ports);
    };
    for (auto& opening : openings) {
        if (opening.closed) continue;
        if (!remaining) for (const auto& pending : openings) if (!pending.closed) {
            for (auto port : pending.ports) space.Hold(port,1);
            ++remaining;
        }
        const auto [a,b]=opening.ports;
        // Reserve a fair share for the remaining approaches at full
        // density. A successful through connection spans both arms.
        const int share=density==100 ? std::clamp((target-length)/(2*remaining),minimum+4,reach) : reach;
        close(opening);
        if (length>=target && density<100) { failed(opening,"budget"); continue; }
        if (!space.Approach(a) || !space.Approach(b)) { failed(opening,"network-conflict"); continue; }
        const auto grow=[&](const TrailSpace& terrainSpace,const Opening& start,int end,
            std::span<const Point> avoid,Link* link) {
            std::vector<Mate> mates;
            if (density==100) for (std::size_t i=0;i<openings.size();++i) {
                const auto& other=openings[i];
                if (other.closed || bool(other.report.landingTurns)!=bool(opening.report.landingTurns)) continue;
                if (!terrainSpace.Approach(other.ports[0]) || !terrainSpace.Approach(other.ports[1])) continue;
                for (int side=0;side<2;++side) mates.push_back({i,side,other.ports[side]});
            }
            const auto port=start.ports[end];
            const auto at=Across(port).cell;
            Reach stats;
            auto arm=terrainSpace.Grow(*this,share,minimum,port,avoid,false,&stats,mates,link,true);
            if (reachLog.is_open()) reachLog<<start.index<<'\t'<<end<<'\t'<<at.x<<'\t'<<at.y
                <<'\t'<<map.Level(at)<<'\t'<<minimum<<'\t'<<stats.explored<<'\t'<<stats.distance
                <<'\t'<<stats.goals<<'\t'<<stats.terminals<<'\t'<<arm.points.size()
                <<'\t'<<(link ? link->arm.points.size() : 0)<<'\t'
                <<(link && !link->arm.points.empty() ? int(openings[link->mate.index].index) : -1)
                <<'\t'<<arm.GuideLength()<<'\t'<<(link ? link->arm.GuideLength() : 0.)<<'\t'<<arm.shelf
                <<'\t'<<(link && !link->arm.points.empty() ? link->rank.first : -1)
                <<'\t'<<(arm.points.empty() ? -1 : arm.points.back().x)
                <<'\t'<<(arm.points.empty() ? -1 : arm.points.back().y)<<'\n';
            return arm;
        };
        // An outward search can end on another open ramp's actual socket.
        // Compare that link and a standalone arm in the same search. The
        // other ramp's remaining arm is planned only once, on its real side.
        std::array<Link,2> links;
        std::array<Arm,2> arms;
        // Never extend or re-route a partner to make up for a short
        // shelf. Its normal choice has to meet the joint target already.
        const auto covered=[&](const Arm& a,const Arm& b) {
            return (!a.shelf && !b.shelf) || a.GuideLength()+b.GuideLength()>=2*minimum;
        };
        arms[0]=grow(space,opening,0,{},&links[0]);
        if (arms[0].points.empty() && links[0].arm.points.empty()) { failed(opening,"lower-unserved"); continue; }
        arms[1]=grow(space,opening,1,arms[0].points,&links[1]);
        const auto prefer=[&](const Link& path,const Arm& free,const Arm& opposite,bool unique=false) {
            if (path.arm.points.empty() || opposite.points.empty() || !covered(path.arm,opposite)) return false;
            if (unique || free.points.empty() || !covered(free,opposite)) return true;
            if (path.rank.first && !opening.report.landingTurns) return false;
            return !free.fork || path.arm.points.size()<free.points.size();
        };
        // An ordinary arm can cross the last usable lead of the grade
        // to which it could connect instead. Keep that link first.
        std::array<bool,2> follow{},required{};
        int first=-1;
        for (int side=0;side<2;++side) {
            const auto& opposite=arms[side^1].points.empty() ? links[side^1].arm : arms[side^1];
            if (links[side].arm.points.empty()) continue;
            auto projected=space;
            projected.Remember(arms[side]);
            const auto& peer=openings[links[side].mate.index];
            required[side]=arms[side].points.empty() ||
                !projected.Approach(peer.ports[0]) || !projected.Approach(peer.ports[1]);
            if (!prefer(links[side],arms[side],opposite,required[side])) continue;
            follow[side]=true;
            if (first<0 || std::pair{!required[side],links[side].rank}<
                std::pair{!required[first],links[first].rank}) first=side;
        }
        // Each side may continue across several more slopes. Keep the
        // longest prefix with an open far bank, and project that choice
        // while resolving the other side. A grade is visited only once.
        if (linkLog.is_open()) for (int side=0;side<2;++side) if (!links[side].arm.points.empty()) {
            const auto& peer=links[side].mate;
            linkLog<<opening.index<<'\t'<<side<<'\t'<<openings[peer.index].index<<'\t'<<peer.side
                <<'\t'<<required[side]<<'\t'<<follow[side]<<'\t'<<(side==first)<<'\n';
        }
        std::array<std::vector<Link>,2> branches;
        const bool shared=follow[0] && follow[1] && links[0].mate.index!=links[1].mate.index;
        const auto extendBranch=[&](int side) {
            auto link=std::move(links[side]);
            if (openings[link.mate.index].closed) return;
            auto available=space;
            if (shared && side==first) available.Remember(links[side^1].arm);
            else if (!arms[side^1].points.empty()) available.Remember(arms[side^1]);
            for (const auto& edge : branches[side^1]) available.Remember(edge.arm);
            auto& chain=branches[side];
            std::size_t complete=0;
            for (;;) {
                auto& pending=openings[link.mate.index];
                if (!available.Approach(pending.ports[link.mate.side^1])) break;
                close(pending);
                for (auto port : pending.ports) available.Hold(port,-1);
                const int end=link.mate.side^1;
                Link next;
                auto out=grow(available,pending,end,{},&next);
                const bool extend=prefer(next,out,link.arm);
                if (!out.points.empty() && covered(link.arm,out)) {
                    complete=chain.size()+1;
                    arms[side]=std::move(out);
                } else if (!extend) {
                    failed(pending,!out.points.empty() ? "short-shelf" : end ? "upper-unserved" : "lower-unserved");
                    break;
                }
                chain.push_back(std::move(link));
                if (!extend) break;
                available.Remember(chain.back().arm);
                link=std::move(next);
            }
            for (std::size_t i=complete;i<chain.size();++i)
                failed(openings[chain[i].mate.index],"chain-unserved");
            chain.resize(complete);
        };
        if (first>=0) {
            // The first branch was fitted against the other connector.
            // An alternative independent arm must therefore be checked
            // against the entire chosen branch before publishing the pair.
            Arm independent;
            if (shared) independent=arms[first];
            extendBranch(first);
            // Without either a completed branch or an independent end
            // on this side, this opening cannot use the opposite partner.
            if (follow[first^1] && (!branches[first].empty() || !arms[first].points.empty()))
                extendBranch(first^1);
            if (shared && !branches[first].empty() && branches[first^1].empty()) {
                auto projected=space;
                for (const auto& edge : branches[first]) projected.Remember(edge.arm);
                projected.Remember(arms[first]);
                if (!covered(branches[first].front().arm,arms[first^1]) ||
                    !projected.Compatible(opening.ports[first^1],arms[first^1])) {
                    for (const auto& edge : branches[first])
                        failed(openings[edge.mate.index],"chain-unserved");
                    branches[first].clear();
                    arms[first]=std::move(independent);
                }
            }
        }
        const auto& low=branches[0].empty() ? arms[0] : branches[0].front().arm;
        const auto& high=branches[1].empty() ? arms[1] : branches[1].front().arm;
        if (low.points.empty() || high.points.empty() || !covered(low,high)) {
            for (const auto& chain : branches) for (const auto& edge : chain)
                failed(openings[edge.mate.index],"chain-unserved");
            failed(opening,low.points.empty() ? "lower-unserved" : high.points.empty() ? "upper-unserved" : "short-shelf");
            continue;
        }
        auto saved=*this;
        auto prior=space;
        const int before=length;
        struct Crossing {
            Opening* site;
            const RampShape* shape;
            std::size_t node;
            PathEnd End(int side) const {
                auto port=site->ports[side];
                return {port.cell,Across(port),&*shape->passage,std::size_t(side)};
            }
        };
        std::vector<Crossing> route;
        const auto add=[&](Opening& site) {
            route.push_back({&site,&ramps.gradedShapes.emplace_back(std::move(site.grade)),nextNode_++});
        };
        add(opening);
        bool connected=true;
        std::array<std::size_t,2> tip{};
        std::array<int,2> exit{0,1};
        for (int side=0;side<2;++side) for (auto& link : branches[side]) {
            add(openings[link.mate.index]);
            const auto& from=route[tip[side]];
            const auto& to=route.back();
            link.arm.terminal=to.End(link.mate.side);
            connected=connected && connect(std::move(link.arm),"between-ramps",from.End(exit[side]),from.node,to.node);
            tip[side]=route.size()-1;
            exit[side]=link.mate.side^1;
        }
        const int start=branches[0].empty() ? 0 : 1;
        for (int side : {start,start^1}) if (connected) {
            const auto& from=route[tip[side]];
            connected=connect(std::move(arms[side]),"ramp",from.End(exit[side]),from.node);
        }
        if (connected) {
            for (auto& crossing : route) publish(*crossing.site,crossing.shape,crossing.node);
            continue;
        }
        for (const auto& crossing : route) {
            failed(*crossing.site,"junction-conflict");
            ramps.gradedShapes.pop_back();
        }
        if (log.is_open()) log<<"ramp\t"<<a.cell.x<<'\t'<<a.cell.y<<"\t0\t"<<b.cell.x<<'\t'<<b.cell.y<<"\trolled-back\n";
        *this=std::move(saved);
        space.Restore(prior);
        length=before;
    }
    for (auto [bridge,side] : constrained) bank(bridges.spans[bridge],side);
    if (length==0 && !space.CanBranch(*this))
        connect(space.Grow(*this,std::min(target,reach*2),minimum,{}, {},true),"spine");
    while (length<target) {
        auto arm=space.Grow(*this,std::clamp(target-length,minimum+4,reach),minimum);
        if (!connect(std::move(arm),"branch")) break;
    }
    ramps.DeclareRamps(map);
    DeclareNodes(map);
    for (const auto& part : sections_) if (part.Profile().family==BoundaryFamily::Trail) {
        part.VisitFootprint(rules,[&](Point p){ if (map.Contains(p)) clearance.insert(p); });
    }
}
}
