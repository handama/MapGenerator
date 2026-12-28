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

// A raised deck can still be crossed on the lower floor. The parts
// shaded by the actual heads cannot be cleared by changing a tile
// under the overlay, just as in the final walking graph.
void BridgeObstructions(const MapDomain& map,const CliffRules& rules,const FixedSpace& space,
    const LocalWalkGraph& walk,std::vector<Point>& cells)
{
    for (auto p:space.body) if (!space.overlays.contains(p) && map.Contains(p)) cells.push_back(p);
    if (!rules.CliffBacks().enabled) return;
    for (auto [p,deck]:space.overhead.Cells()) if (map.Contains(p)) {
        const auto floor=walk.Level(walk.Index(p));
        if (floor<deck && CliffShadow(p,floor,true,[&](Point q) {
            return map.Contains(q) ? space.tops.Plane(q).value_or(MapDomain::Outside) : MapDomain::Outside;
        })) cells.push_back(p);
    }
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
    int station;
    CurveCut cut{};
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
    static constexpr int forkLead=8;
    static constexpr int tipGap=18;
    static constexpr int stopWalk=20;
    const TerrainPlan& terrain;
    const HeightField& map;
    const CliffRules& rules;
    LocalWalkGraph& walk;
    std::vector<Point> network;
    std::vector<Fork> pendingForks;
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
    void Mark(std::vector<int>& field,Point p,int radius,bool shelf=false,int apron=0) {
        for (int y=-radius;y<=radius;++y) for (int x=-radius;x<=radius;++x) {
            const auto q=p+Point{x,y};
            if (map.Contains(q) && (!shelf || map.Level(q)==map.Level(p)))
                field[Index(q)]=std::min(field[Index(q)],std::max(0,Radius(p,q)-apron));
        }
    }
    bool Free(Point p) const {
        return map.Contains(p) && map.InsideLocalSize(p,map.Level(p))
            && (terrain.wet.empty() || !terrain.wet[Index(p)]) && !map.fixtures.All().body.contains(p);
    }
    bool Room(Point p) const {
        return Free(p) && edge[Index(p)]>=3 && tip[Index(p)]>tipGap;
    }
    // The square distance is a cheap lower bound. At a curved
    // junction the nearest road can be off the incident axis. Measure
    // its radial distance to the nearest cell for the lead itself.
    bool LeadRoom(Point p,int gap) const {
        const int box=road[Index(p)];
        if (box>=gap) return true;
        if (2*box*box<gap*gap) return false;
        for (auto q : network) {
            const auto d=q-p;
            if (d.x*d.x+d.y*d.y<gap*gap && map.Level(p)==map.Level(q)) return false;
        }
        return true;
    }
    bool Open(Point p) const { return Room(p) && road[Index(p)]>=6; }
    bool Forward(Point p,Point u,Point v,bool fromPort=false,bool joining=false) const {
        const auto q=p+v;
        if (u.x*v.x+u.y*v.y<=0 || !Free(q) || (!joining && road[Index(q)]<6) || map.Level(q)!=map.Level(p)) return false;
        if (Room(q) && (!v.x || !v.y || (Room({q.x,p.y}) && Room({p.x,q.y})))) return true;
        // An attached trail may follow a narrow terrace. Check the
        // actual lane and the two vertex contacts, retaining a clear
        // shoulder for the adjoining native edge. The general clearance
        // pass still fits the neighbouring arcs around this guide.
        if (!fromPort) return false;
        const auto lane=[&](Point at) {
            return Free(at) && map.Level(at)==map.Level(p) && tip[Index(at)]>tipGap &&
                edge[Index(at)]>CliffRules::Trail().lanes;
        };
        if (!lane(q) || (v.x && v.y && (!lane({q.x,p.y}) || !lane({p.x,q.y})))) return false;
        for (auto offset:rules.CrossSection(BoundaryFamily::Trail,v))
            if (!lane(q+offset)) return false;
        return true;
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
            if (!Forward(at,u,v,true)) continue;
            for (int j=0;j<CliffRules::Trail().directions;++j) {
                const auto w=GridStep(j);
                if (Forward(at+v,v,w,true)) options.push_back({at+v,at+v+w,v==u && w==u});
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
        // Two arms of a grade chain are surveyed before either is
        // published. Measure to the same section ends that Split will
        // expose when the other T takes its actual interval.
        for (const auto& prior : pendingForks) if (prior.target==f.target &&
            f.station>=prior.cut.first-forkLead && f.station<=prior.cut.last+forkLead) return false;
        if (!Room(f.at)) return false;
        for (int j=1;j<=7;++j) {
            const auto p=f.at+Times(f.step,j);
            if (!Room(p) || !LeadRoom(p,std::min(j,6))) return false;
        }
        return true;
    }
    std::vector<Fork> Forks(const PathGraph& paths) const {
        std::vector<Fork> forks;
        for (const auto& line : paths.Sections()) {
            const auto g=line.Guide();
            const bool highway=line.Profile().family==BoundaryFamily::Highway;
            for (int i=forkLead;i+forkLead<int(g.size());++i) {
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
                    Fork f{g[i],dir,line.Id(),highway,i};
                    if (ForkRoom(f) && paths.CanJoinTrail(map,line,i,f.Start(),rules.PathFixtures(),f.cut)) forks.push_back(f);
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
            // Distance starts at the exposed apron, not the wet seam.
            // In particular a diagonal turn needs both vertex contacts.
            const int apron=ProfileFor(rim).needsFlatApron ? FlatApronReach : 0;
            Mark(edge,e.high,4+apron,false,apron);
            Mark(edge,e.Low(),4+apron,false,apron);
        }
        for (auto p : map.fixtures.All().body) Mark(edge,p,3);
    }
    void Restore(const TrailSpace& other) { road=other.road; tip=other.tip; network=other.network; pendingForks=other.pendingForks; }
    bool CanBranch(const PathGraph& paths) const { return !Forks(paths).empty(); }
    void Remember(std::span<const Point> guide,std::span<const PathEnd> ends) {
        for (auto p : guide) if (map.Contains(p)) {
            // Parallel roads on different terraces do not share a
            // junction or a stop. Physical fixtures are checked by Free.
            Mark(road,p,stopWalk+2,true);
            network.push_back(p);
        }
        for (const auto& e : ends) if (e.IsStop()) Mark(tip,e.terminal,tipGap,true);
    }
    void Remember(const PathCurve& path) { Remember(path.Guide(),path.Ends()); }
    void Remember(const Arm& arm) {
        if (arm.fork) pendingForks.push_back(*arm.fork);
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
            const bool joining=arm.fork && i+2>=stem.size() && LeadRoom(stem[i],6);
            if (!Forward(stem[i-1],u,v,true,joining)) return false;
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
        std::set<Point> cornerLeads;
        std::multimap<Point,std::pair<Mate,LandingTurn>> targets;
        std::vector<Point> prefix;
        if (port) {
            const auto u=GridStep(port->facing);
            if (!Approach(*port)) return {};
            for (int i=1;i<=CliffPortApproach;++i) prefix.push_back(port->cell+Times(u,i));
            start(prefix.back(),u,-1,0);
            // The final turn into a T consists of its lead and one
            // incident step. Admit a round clearance here only as a
            // terminal approach, never as an ordinary through passage.
            for (int i=0;i<int(forks.size());++i) {
                const auto lead=forks[i].Start();
                joins.emplace(lead,i);
                if (road[Index(lead)]<6) cornerLeads.insert(lead);
                for (int face=0;face<CliffRules::Trail().directions;++face) {
                    const auto v=GridStep(face),q=lead+v;
                    if (v.x*forks[i].step.x+v.y*forks[i].step.y>0 && map.Contains(q) &&
                        road[Index(q)]<6 && LeadRoom(q,6)) cornerLeads.insert(q);
                }
            }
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
            const bool corner=label.steps && cornerLeads.contains(p);
            // A direct link spends the two shares of the arms it
            // replaces. Count the complete guide at both landings.
            if (!corner && !targets.empty() && steps>=0 && label.steps+2*CliffPortApproach+1<=2*length) {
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
            // A tee replaces one arm on this grade and one new branch
            // from the existing road. Charge both shares, as for a
            // direct link. A remote tee must not consume the other ramps.
            const int horizon=sharedLength ? 2*length : port ? std::max(length,extent/2) : length;
            if (port && steps>=3 && steps<=horizon) if (const auto j=joins.find(p);j!=joins.end()) {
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
            if (!corner && (!shelf || (sharedLength && visible+2*std::numbers::sqrt2>MinimumDeadLength-1))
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
            if (steps>=horizon || (best>50000 && cost>100000-best)) continue;
            const auto origin=p-Times(u,label.run);
            const int width=wave.RunWidth(origin,CoordinateHash(origin.x,origin.y,seed));
            for (int face=0;face<8;++face) {
                const auto v=GridStep(face),q=p+v;
                if (corner && !joins.contains(q)) continue;
                if (!Forward(p,u,v,port.has_value(),cornerLeads.contains(q))) continue;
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
                    std::max(0,12-road[Index(q)])*2+(pendingRays[Index(q)] ? stopWalk : 0)
                    +std::max(0,CliffPortApproach-edge[Index(q)])*stopWalk;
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
    const PathGraph& network;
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
    std::span<const WaterBridgePlacement> shallows{};
    std::vector<Site> candidates;
    std::ofstream log;
    std::ofstream journeys;
    using Group=std::vector<std::size_t>;
    std::vector<Group> IslandGroups(const TerrainPlan& terrain,const PathBridges& existing,
        const CliffRules& rules,const LocalWalkGraph::Regions* walk=nullptr,
        const LocalWalkGraph* ground=nullptr);
    std::vector<Group> Groups(const TerrainPlan& terrain,const PathBridges& existing,
        const CliffRules& rules,const PassageOrder& order,const LocalWalkGraph::Regions* walk=nullptr,
        const LocalWalkGraph* ground=nullptr);
    bool SupportsHighway(const TerrainPlan& terrain,const PathBridge& source,const CliffRules& rules,
        bool* meetsHighway=nullptr) {
        const auto& map=terrain.levels;
        const auto surface=[&](Point p){return ReadBoundaryCell(map,terrain.wet,p);};
        auto paved=source;
        auto& s=paved.span;
        s.paved=true;
        if (!s.ValidExtent()) return false;
        paved.passage=s.Passage();
        const auto& fixed=map.fixtures.All();
        if (fixed.PlacementConflict(map,paved.Declaration(rules,map,surface))) return false;
        const auto a=BankArm(terrain,paved,0,fixed,clearance,rules);
        const auto b=BankArm(terrain,paved,1,fixed,clearance,rules);
        const bool joined=a && b && network.NeedsBankContact(terrain) &&
            (!network.BankContacts(*a).empty() || !network.BankContacts(*b).empty());
        if (meetsHighway) *meetsHighway=joined;
        Record(s.first,s.last,s.level,joined ? "linked-arms" : a && b ? "both-arms" :
            a ? "first-arm" : b ? "last-arm" : "no-arm");
        return a && b;
    }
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
    const bool alternatives=water.ExtraIslandDecks(map)>0;
    const auto surface=[&](Point p){return ReadBoundaryCell(map,terrain.wet,p);};
    const auto coast=IslandBankValues(map,water);
    const auto ids=walk ? banks.Representatives(map,walk->label) : std::vector<std::size_t>{};
    std::vector<Point> wetCrossings;
    std::vector<std::pair<Point,Point>> fixed;
    if (alternatives) for (const auto& bridge : shallows) {
        const auto a=bridge.landings[0][0],b=bridge.landings[1][0];
        const int u=coast[map.Index(a)],v=coast[map.Index(b)];
        if (!u || !v || u==v) continue;
        fixed.emplace_back(a,bridge.landings[1][1]);
        for (int row : {1,2}) for (int lane : {0,1})
            wetCrossings.push_back(bridge.origin+bridge.shape->Offset(lane,row));
    }
    std::vector<BankApproach> sites;
    std::vector<FixedSpace> space;
    Group index;
    for (std::size_t i=0;i<candidates.size();++i) {
        const auto& site=candidates[i];
        const auto& s=site.bridge.span;
        if (!site.crossesSea || !s.Repairable() || (s.elevated && !alternatives)) continue;
        const auto a=map.Index(s.At(-1)),b=map.Index(s.At(s.Length()+1));
        const int u=coast[a],v=coast[b];
        if (!u || !v || u==v || banks.group[u-1]!=banks.group[v-1]) continue;
        // A shallow tile has no parallel wooden approaches. Apply the
        // mixed-bridge clearance, as for an existing paved crossing.
        if (std::ranges::any_of(fixed,[&](const auto& entry) {
            return BankApproach::Separation(s.first,s.last,entry.first,entry.second)<=20;
        })) continue;
        if (walk && (!ids[u-1] || !ids[v-1] || walk->label[a]!=ids[u-1] || walk->label[b]!=ids[v-1])) continue;
        auto footprint=site.bridge.Declaration(rules,map,surface);
        if (map.fixtures.All().PlacementConflict(map,footprint) || std::ranges::any_of(existing.spans,
            [&](const PathBridge& prior) { return s.Overlap(prior.span).has_value(); })) continue;
        Record(s.first,s.last,s.level,"eligible");
        sites.push_back({s.first,s.last,u,v,s.Length(),-site.blocked-2*int(site.crowded)});
        sites.back().elevated=s.elevated;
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
                const int row=site.from==id ? -1 : s.Length()+1;
                auto& lanes=site.access[site.to==id].emplace_back();
                for (int k=-1;k<=1;++k) {
                    const auto p=s.At(row,k);
                    lanes[k+1]=map.Contains(p) ? cost[map.Index(p)] : std::numeric_limits<int>::max()/2;
                }
            }
        }
    }
    // Ground decks allow only longitudinal travel. Test the land graph
    // with the whole set of decks taken out. An arm cannot borrow its
    // neighbour's deck, or cross the water and come back, to reach home.
    const auto connects=[&](std::span<const std::size_t> chosen) {
        if (!ground) return true;
        auto deck=wetCrossings;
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
    std::vector<const PathBridge*> spans;
    if (roads) {
        for (auto i : index) spans.push_back(&candidates[i].bridge);
        // A deck of exactly the same length may not have space to
        // terminate both arms. Check this while the full orbit of
        // alternate bank positions is available. Rings have their
        // own continuous legs, without individual road terminals.
        if (roads->density>=50 && roads->order.empty()) for (std::size_t i=0;i<sites.size();++i)
            sites[i].highway=!sites[i].elevated &&
                SupportsHighway(terrain,*spans[i],rules,&sites[i].meetsHighway);
    }
    const int connected=!fixed.empty() && ids[0] && ids[0]==ids[1] ? int(fixed.size()) : 0;
    auto groups=SelectIslandCrossings(map,water,sites,conflict,connects,connected);
    if (roads) roads->Fit(terrain,rules,clearance,sites,spans,groups,conflict,connects);
    if (journeys.is_open()) {
        std::vector<int> selected(sites.size());
        for (std::size_t k=0;k<groups.size();++k)
            for (auto i : groups[k]) selected[i]=int(k)+1;
        for (std::size_t i=0;i<sites.size();++i) {
            const auto& site=sites[i];
            journeys<<site.from<<'\t'<<site.to<<'\t'<<site.a.x<<'\t'<<site.a.y<<'\t'
                <<site.b.x<<'\t'<<site.b.y<<'\t'<<site.length<<'\t'<<selected[i]<<'\t'<<site.highway;
            for (const auto& distances : site.access) {
                journeys<<'\t';
                for (std::size_t j=0;j<distances.size();++j) {
                    const auto& lanes=distances[j];
                    journeys<<(j ? "|" : "")<<lanes[0]<<','<<lanes[1]<<','<<lanes[2];
                }
            }
            journeys<<'\n';
        }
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
    const PassageOrder& order,const LocalWalkGraph::Regions* walk,const LocalWalkGraph* ground)
{
    const auto& action=terrain.levels.symmetry;
    std::vector<Group> groups;
    if (action.Enabled() || roads) groups=IslandGroups(terrain,existing,rules,walk,ground);
    if (!action.Enabled()) {
        // Price the fit of paved approaches before other independent
        // crossings. Retain each remaining site once for walking access.
        std::vector<bool> preferred(candidates.size());
        for (const auto& group:groups) for (auto i:group) preferred[i]=true;
        for (std::size_t i=0;i<candidates.size();++i) if (!preferred[i]) groups.push_back({i});
        return groups;
    }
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
        if (action.Reverses(rims[from].waterRegion) && from!=to && !rims[from].closed && !rims[to].closed
            && peers.at(from)==to && peers.at(to)==from) {
            groups.push_back({i});
            continue;
        }
        Group group{i};
        int k=1;
        const int turns=action.riverOrder && !source.waters.empty() ? action.riverOrder :
            terrain.water.NeedsBankLink(terrain.levels) && !source.waters.empty() &&
            from!=to && peers.at(from)==to && peers.at(to)==from ? 2 : action.order;
        for (;k<turns;++k) {
            from=peers.at(from);
            to=peers.at(to);
            const auto bucket=catalogue.find(role(source,from,to));
            if (bucket==catalogue.end()) break;
            const int turn=k*action.order/turns;
            const auto a=action.RimImage(s.At(-1),rims[from].waterRegion,turn);
            const auto b=action.RimImage(s.At(s.Length()+1),rims[to].waterRegion,turn);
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
                // On concentric boundaries both curves can be their
                // own image. Incidence alone would allow two bridges in
                // one sector and none in the opposite one. Require the
                // corresponding approach to enter from the same sector.
                if (from!=to && rims[from].closed && rims[to].closed &&
                    peers.at(from)==from && peers.at(to)==to) {
                    const auto& t=candidates[j].bridge.span;
                    const auto dir=[](Point a,Point b,Point mid) {return (a-mid)+(b-mid);};
                    const auto u=dir(a,b,action.center),v=dir(t.first,t.last,action.center);
                    const double length=std::hypot(u.x,u.y)*std::hypot(v.x,v.y);
                    if (length && u.x*v.x+u.y*v.y<=length*std::cos(std::numbers::pi/action.order)) return false;
                }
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
        if (k!=turns || turns%group.size()) continue;
        std::ranges::sort(group);
        if (seen.insert(group).second) groups.push_back(std::move(group));
    }
    return groups;
}

PathGraph::WoodSurvey PathGraph::SurveyWood(const TerrainPlan& terrain,const std::set<Point>& clearance,
    const CliffRules& rules,const std::filesystem::path& directory) const
{
    WoodSurvey result{clearance,*this};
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
    // Only the island graph can propose a sea lane. Ordinary wood
    // proposals still exclude every sea and lake.
    result.banks=BankNetwork::Survey(map,terrain.water,surface,BankNetwork::Coast::Movable);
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
        // A river can separate two mainland components even when its
        // directed banks carry no width samples for shoreline styling.
        // Use its actual reach for the same wooden crossing survey.
        const auto& reach=terrain.water.regions[owner-1];
        if (sea(p)) return joinIslands;
        return (joinInland && reach.kind==WaterKind::River) || !reach.bankWidths.empty();
    };
    result.joinIslands=joinIslands;
    if (joinIslands && !directory.empty()) {
        result.log.open(directory/"island-crossings.tsv");
        result.log<<"x\ty\tx2\ty2\tlevel\tstage\n";
        result.journeys.open(directory/"bank-costs.tsv");
        result.journeys<<"from\tto\tx\ty\tx2\ty2\tlength\tgroup\thighway-arms\tfirst-walk\tlast-walk\n";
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
        result.Record(bridge->span.first,bridge->span.last,bridge->span.level,"fit-banks");
        auto& span=bridge->span;
        // Leave two dry rows for the shore and beach before the path
        // sockets. The water crossing itself stays on its original axis.
        const auto u=span.At(1)-span.first;
        const auto offset=Point{}-bridge->passage.ports.front().seam.cell;
        if (!span.elevated) {
            const auto setback=Times(u,BankApproach::Setback);
            span.first=span.first-setback;
            span.last=span.last+setback;
            // A single central deck over a dividing river exchanges its
            // dry ends just like the same crossing between islands.
            if (joinIslands)
                CenterIslandCrossing(map.symmetry,span.first,span.last);
        }
        if (!span.ValidExtent()) {
            result.Record(span.first,span.last,span.level,"invalid-extent");
            continue;
        }
        if (!surveyed.emplace(span.first,span.last).second) continue;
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
            return BankSocketRoom{span.first,span.last}.Contains(vertex);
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
    const std::set<Point>& clearance,const CliffRules& rules,std::vector<bool>& reserve,FixedSpace& seats,
    const std::filesystem::path& directory) const
{
    const auto& water=terrain.water;
    const auto& map=terrain.levels;
    const bool inland=water.primary.empty() && Connectivity::Main(water.settlement.connectivity) &&
        map.symmetry.transform==MapSymmetry::Transform::Center && !water.sharedEdges.empty() &&
        std::ranges::any_of(water.regions,[](const auto& body){ return body.openMouths.size()==2; });
    const bool branches=water.primary.empty() && Connectivity::Main(water.settlement.connectivity) &&
        (water.approaches.size()>1 ||
         std::ranges::any_of(water.regions,[](const auto& body){ return body.openMouths.size()>2; }));
    if (!inland && !branches && !water.settlement.JoinsIslands()) return;
    const auto surface=[&](Point p){ return ReadBoundaryCell(map,terrain.wet,p); };
    // Preserve the pre-ramp survey even if one required group cannot
    // be formed. The later crossing survey sees different fixed space.
    std::filesystem::path bankSurvey;
    if (!directory.empty()) {
        bankSurvey=directory/"bank-survey";
        std::filesystem::create_directories(bankSurvey);
    }
    auto projected=SurveyWood(terrain,clearance,rules,bankSurvey);
    const auto reserveDeck=[&](const BridgeSpan& span) {
        // The guide lock keeps the grade and the edited arc off the deck.
        // Its projecting sockets can reach farther. Preserve the actual
        // clearance for the ramp survey without installing a bridge.
        seats.Add(span.Declaration(rules,map,surface));
        for (int i=-2;i<=span.Length()+2;++i) for (int lane=-1;lane<=1;++lane)
            reserve[map.Index(span.At(i,lane))]=true;
    };
    // Multiple approaches can depend on the same shelf, whether the
    // mouths belong to a fork or separate channels. Preserve a spanning
    // set of the actual deck rows and their access to the main floor.
    if (branches && projected.banks.land.size()>1) {
        const auto& land=projected.banks.land;
        std::vector<int> component(land.size()+1);
        std::iota(component.begin(),component.end(),0);
        const auto bank=[&](Point p) {
            for (std::size_t i=0;i<land.size();++i) if (Covers(land[i],p)) return int(i+1);
            return 0;
        };
        const auto join=[&](std::vector<int>& ids,const BridgeSpan& s) {
            const auto a=ids[bank(s.At(-1))],b=ids[bank(s.At(s.Length()+1))];
            if (!a || !b || a==b) return false;
            std::ranges::replace(ids,a,b);
            return true;
        };
        for (const auto& prior : bridges.spans) if (prior.span.exitSide<0) join(component,prior.span);
        PassageOrder order(map.symmetry,projected.rims,{});
        order.BindGroundCrossings(bridges);
        const auto groups=projected.Groups(terrain,bridges,rules,order);
        reserve.resize(std::size_t(map.Extent())*map.Extent());
        std::vector<const BridgeSpan*> kept;
        for (const auto& group : groups) {
            auto next=component;
            auto pending=kept;
            bool valid=true;
            for (auto i : group) {
                const auto& b=projected.candidates[i].bridge;
                const auto& s=b.span;
                if (map.fixtures.All().PlacementConflict(map,b.Declaration(rules,map,surface)) ||
                    std::ranges::any_of(bridges.spans,[&](const auto& prior){return s.Overlap(prior.span).has_value();}) ||
                    std::ranges::any_of(pending,[&](const auto* prior){return s.Overlap(*prior).has_value();})) {
                    valid=false;
                    break;
                }
                join(next,s);
                pending.push_back(&s);
            }
            if (!valid || next==component) continue;
            for (auto i : group) {
                const auto& s=projected.candidates[i].bridge.span;
                projected.Record(s.first,s.last,s.level,"reserved-bank");
                reserveDeck(s);
            }
            component=std::move(next);
            kept=std::move(pending);
        }
        return;
    }
    // Reserve just the surveyed deck and its dry returns. A centred
    // crossing has no second image to move to if a ramp takes one end.
    if (inland) {
        const BridgeSpan* best=nullptr;
        for (const auto& site:projected.candidates) {
            const auto& b=site.bridge;
            const auto& s=b.span;
            if (s.elevated || map.symmetry.Map(s.first)!=s.last ||
                (best && s.Length()>=best->Length()) ||
                map.fixtures.All().PlacementConflict(map,b.Declaration(rules,map,surface)) ||
                std::ranges::any_of(bridges.spans,[&](const auto& other){return s.Overlap(other.span).has_value();})) continue;
            best=&s;
        }
        if (best) {
            reserve.resize(std::size_t(map.Extent())*map.Extent());
            reserveDeck(*best);
        }
        return;
    }
    // A ramp can fit between two perfectly serviceable landings and
    // still split their common junction. Project the actual bank rays
    // before placing ramps, using the same geometry as the final survey.
    // The projection reserves space only. No bridge or walk is locked.
    IslandRoads junction;
    if (islandRoads_.density && std::ranges::any_of(water.primary,&PrimaryIsland::roadHub)) {
        junction.density=islandRoads_.density;
        junction.seed=islandRoads_.seed;
        projected.roads=&junction;
    }
    const auto groups=(map.symmetry.Enabled() || projected.roads) ?
        projected.IslandGroups(terrain,bridges,rules) : std::vector<WoodSurvey::Group>{};
    const bool coordinated=map.symmetry.Enabled() || !junction.spokes.empty();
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
        if (coordinated && !selected.contains(&site-projected.candidates.data())) continue;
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
    // Reserve the deck rows and the three lanes of planned turns.
    // This mask affects ramp seats only, not the walking graph.
    std::ranges::sort(options,{},[&](const Option& o) {
        return std::tuple{count.at(o.edge),o.span->Length(),o.span->first,o.span->last};
    });
    std::ofstream log;
    if (!directory.empty()) {
        log.open(directory/"reserved-banks.tsv");
        log<<"from\tto\toptions\tx\ty\tx2\ty2\tlevel\n";
    }
    reserve.resize(std::size_t(map.Extent())*map.Extent());
    const auto reserveLeg=[&](Point a,Point b) {
        const int radius=CliffRules::Highway().lanes/2;
        for (int y=std::min(a.y,b.y)-radius;y<=std::max(a.y,b.y)+radius;++y)
            for (int x=std::min(a.x,b.x)-radius;x<=std::max(a.x,b.x)+radius;++x)
                if (map.Contains({x,y})) reserve[map.Index({x,y})]=true;
    };
    for (const auto& turn : water.bankTurns) turn.EachLeg(reserveLeg);
    for (auto mouth : junction.spokes) reserveLeg(mouth,junction.hub);
    std::vector<const BridgeSpan*> kept;
    for (const auto& [edge,s] : options) {
        const auto [u,v]=edge;
        if ((!map.symmetry.Enabled() && root(u)==root(v)) ||
            std::ranges::any_of(kept,[&](const auto* t){return s->Overlap(*t).has_value();})) continue;
        kept.push_back(s);
        parent[root(u)]=root(v);
        reserveDeck(*s);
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
    projected.shallows=waterBridges;
    if (islandRoads_.density) projected.roads=&islandRoads_;
    auto& candidates=projected.candidates;
    const auto& rims=projected.rims;
    const auto& banks=projected.banks;
    const auto joinIslands=projected.joinIslands;
    const bool alternatives=terrain.water.ExtraIslandDecks(map)>0;
    using Site=WoodSurvey::Site;
    // Price the same straight approaches that trail growth will need.
    auto terrainWalk=Walking(terrain,ramps,waterBridges);
    // A deck is a new connection, but its native supports also consume
    // ground. Include existing supports before pricing any alternatives.
    const auto foundations=[&](const FixedSpace& space,std::vector<Point>& cells) {
        BridgeObstructions(map,rules,space,terrainWalk,cells);
    };
    std::vector<Point> existing;
    for (const auto& [id,space] : map.fixtures.Items())
        if (id.kind==FixtureId::Bridge) foundations(space,existing);
    terrainWalk.ExcludeFoundations(std::move(existing));
    TrailSpace room(terrain,rules,terrainWalk,seed);
    for (const auto& line : sections_) room.Remember(line);
    for (auto& site : candidates) {
        const auto& span=site.bridge.span;
        for (const auto& port : span.Passage().ports)
            site.blocked+=!room.Straight(At(port.seam,span.first));
        site.crowded=span.CrowdsApproachView(map,map.fixtures.All().room) || span.CrowdsBankTurn(map,surface);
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
    order.BindGroundCrossings(bridges);
    // The shallow decks were attached before the wood survey. They
    // divide the very same bank intervals, including the unbounded end
    // intervals of a mirrored pair of open rivers. Use the actual bound
    // stations after rejoining the banks, not the original survey cuts.
    if (map.symmetry.Enabled() && !waterBridges.empty()) {
        std::map<std::size_t,std::vector<PassageOrder::Deck>> groups;
        for (const auto& bridge : waterBridges) {
            PassageOrder::Deck mouths{};
            for (int i:{0,1}) {
                const auto& bank=bridge.banks[i];
                mouths[i]={terrain.relief.size()+bank.contour,bank.cut.first,0};
            }
            groups[bridge.symmetryGroup].push_back(mouths);
        }
        for (const auto& [group,decks] : groups)
            if (!group || !order.Insert(decks))
                throw std::logic_error("inconsistent shallow bridge approaches after bank edits");
    }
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
    const auto groups=projected.Groups(terrain,bridges,rules,order,&regions,&baseline);
    // The square frame can cut a symmetric outer district below the
    // mainland area threshold in just some sectors. A whole group is
    // needed if it serves a mandatory pair. A smaller counterpart
    // still has to connect two distinct live banks.
    const auto neededGroup=[&](const auto& group) {
        return std::ranges::any_of(group,[&](auto i){return needed(candidates[i].bridge.span);});
    };
    std::vector<std::size_t> pending(groups.size());
    std::iota(pending.begin(),pending.end(),0);
    const auto opensReach=[&](const PathBridge& bridge) {
        return std::ranges::any_of(bridge.waters,[&](int id){return !served.contains(id);});
    };
    // Price only redundant water crossings after the principal roads
    // actually exist. Dry valley links and new connections remain legal.
    using Policy=WaterPlan::Bypasses;
    const auto policy=terrain.water.bypasses;
    const bool managed=highways && policy!=Policy::Free;
    LocalWalkGraph::Regions linked;
    const auto allowsShortcut=[&](const PathBridge& b) {
        if (!managed || b.waters.empty() || (policy==Policy::NewReaches && opensReach(b))) return true;
        if (linked.label.empty()) linked=baseline.Components();
        const auto a=linked.label[map.Index(b.span.At(-1))];
        const auto z=linked.label[map.Index(b.span.At(b.span.Length()+1))];
        return !a || !z || a!=z;
    };
    // A stop facing a bank can be connected to its dry arm. Right
    // against the bridge head there is no room for a native turn or
    // tee. Price those seats together with their counterparts before
    // allocating discretionary crossings, after mandatory connectivity.
    std::map<std::pair<Point,int>,std::array<int,2>> approachTurns;
    if (projected.roads) for (const auto& path : sections_) {
        if (path.Profile().family!=BoundaryFamily::Highway) continue;
        const int gap=1+path.Profile().lanes/2;
        for (int side : {0,1}) if (const auto& e=path.Ends()[side];e.IsStop()) {
            const auto v=GridStep(e.socket.facing);
            for (int distance=gap;distance<gap+CliffPortApproach;++distance) {
                const auto turn=e.terminal+Point{distance*v.x,distance*v.y};
                auto& cost=approachTurns[{turn,path.EndLevel(side)}][v.x!=0];
                cost=std::max(cost,gap+CliffPortApproach-distance);
            }
        }
    }
    const auto crowdedTurn=[&](const BridgeSpan& s) {
        if (approachTurns.empty()) return 0;
        int shortfall=0;
        for (int offset=-CliffRules::Highway().lanes/2;offset<=CliffPortApproach+CliffRules::Highway().lanes/2;++offset)
            for (int station : {-offset,s.Length()+offset}) {
                const auto hit=approachTurns.find({s.At(station),s.level});
                if (hit!=approachTurns.end()) shortfall=std::max(shortfall,hit->second[!s.AlongX()]);
            }
        return shortfall;
    };
    // On a reach with a constrained shoulder, the cheapest first
    // crossing can leave only a second site which seals a socket.
    // Measure usable parallel frontage before committing either span.
    using Reach=std::tuple<std::size_t,std::size_t,bool>;
    const auto reachOf=[](const PathBridge& b) {
        return Reach{b.banks.front().contour,b.banks.back().contour,b.span.AlongX()};
    };
    const auto laneOf=[](const BridgeSpan& s) {return s.AlongX() ? s.first.y : s.first.x;};
    std::map<Reach,BankApproach::Frontage> usable;
    if (remaining[0]>1) {
        std::map<Reach,std::set<int>> clear;
        for (const auto& site:candidates) if (site.crowded && !site.crossesSea && !site.bridge.span.elevated)
            clear.try_emplace(reachOf(site.bridge));
        for (const auto& site:candidates) if (!site.crowded && !site.crossesSea && !site.bridge.span.elevated) {
            const auto& b=site.bridge;
            auto found=clear.find(reachOf(b));
            if (found!=clear.end() && !map.fixtures.All().PlacementConflict(map,b.Declaration(rules,map,surface)))
                found->second.insert(laneOf(b.span));
        }
        // A lone axis squeezed between two shoulders cannot slide
        // when a neighbouring reach claims a landing. Measure only
        // axes with both lateral moves for this ranking preference.
        for (const auto& [key,lanes]:clear) for (int lane:lanes)
            if (lanes.contains(lane-1) && lanes.contains(lane+1))
                usable[key].Include(lane);
    }
    // Price each optional passage once, before adding any neighbouring
    // fixtures. The selected seats still have to fit at confirmation.
    std::vector<bool> highwayBanks(candidates.size());
    if (islandRoads_.density>=50) for (std::size_t i=0;i<candidates.size();++i) {
        const auto& site=candidates[i];
        if (!site.crossesSea && !site.bridge.span.elevated) {
            bool attached=false;
            highwayBanks[i]=projected.SupportsHighway(terrain,site.bridge,rules,&attached) &&
                (attached || !NeedsBankContact(terrain));
        }
    }
    const auto distribute=[&](auto begin) {
        // Rank legal alternatives by the remaining trips they improve.
        // Reach coverage and mandatory connectivity keep precedence.
        std::optional<PassageBenefit> benefit;
        if (!map.trips.empty() && begin!=pending.end()) benefit.emplace(baseline,map.trips);
        // Only reorder the remaining river sites. Island links and
        // high bridges retain their slots and their separate quotas.
        struct Choice {
            int category;
            bool crowded,divides,flush,unserved;
            int shortfall;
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
            const int shortfall=std::ranges::max(group | std::views::transform([&](auto i) {
                return crowdedTurn(candidates[i].bridge.span);
            }));
            const bool complete=std::ranges::all_of(group,[&](auto i){return highwayBanks[i];});
            // Repricing after an accepted crossing must preserve the
            // earlier socket survey. A short deck can shadow an entire
            // turning lane of an already committed upper approach.
            const bool crowded=std::ranges::any_of(group,[&](auto i){return candidates[i].crowded;});
            const bool divides=fresh && remaining[0]>int(group.size()) && std::ranges::any_of(group,[&](auto i) {
                const auto& b=candidates[i].bridge;
                const auto found=usable.find(reachOf(b));
                return found!=usable.end() && found->second.Divides(laneOf(b.span));
            });
            channel.push_back({neededGroup(group) ? 0 : fresh ? 1 : 2,
                crowded,divides,shortfall==CliffPortApproach,!complete,shortfall,cost.rank,*it});
        }
        std::ranges::sort(channel);
        auto next=channel.begin();
        for (auto it=begin;it!=pending.end();++it) if (river(*it)) *it=(next++)->index;
    };
    if (!served.empty() || !map.trips.empty() || !approachTurns.empty() || islandRoads_.density>=50)
        distribute(pending.begin());
    std::vector<std::pair<bool,std::vector<Point>>> services;
    for (auto it=pending.begin();it!=pending.end();++it) {
        const auto& group=groups[*it];
        if (std::ranges::any_of(group,[&](auto i){return placed[i];})) continue;
        const auto& first=candidates[group.front()].bridge.span;
        const bool required=neededGroup(group);
        // A fractional last orbit is one planning decision. Rounding
        // every orbit down used to rule out all optional crossings on
        // small maps, even at full connectivity. Round to the nearest
        // whole orbit without changing the quotas of single spans.
        const int slots=remaining[first.elevated];
        if (!required && (!slots || (int(group.size())>slots &&
            (!map.symmetry.Enabled() || int(group.size())>2*slots)))) continue;
        std::vector<Proposal> proposals;
        for (auto i : group) {
            auto& site=candidates[i];
            const auto& b=site.bridge;
            const auto& s=b.span;
            if (required) {
                const auto a=regions.label[map.Index(s.At(-1))];
                const auto z=regions.label[map.Index(s.At(s.Length()+1))];
                if (!a || !z || a==z) break;
            } else if ((site.crossesSea && !alternatives) || !allowsShortcut(b)) break;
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
                if (common && !t.paved) return std::max(dx,dy)<=BankApproach::SameReachSpacing;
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
        std::vector<Point> supports;
        for (const auto& proposal : proposals) foundations(proposal.space,supports);
        auto with=baseline;
        bool useful=true;
        for (auto& proposal : proposals) {
            if (&proposal!=&proposals.front()) with=baseline;
            with.ExcludeFoundations(supports);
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
                if (std::ranges::any_of(prior.routes,&RouteTrip::drawn) ||
                    !deck.paved || deck.elevated || deck.exitSide>=0 ||
                    !map.InsideLocalSize(deck.At(-1),deck.level) ||
                    !map.InsideLocalSize(deck.At(deck.Length()+1),deck.level)) return false;
                auto without=terrainWalk;
                for (const auto& t : network) if (&t!=&prior) t.crossing->span.Attach(without);
                const auto [detour,via]=deck.Measure(without);
                return detour.status==LocalWalkGraph::Status::Reached && !BridgeBenefit(detour,via,true,false);
            })) { report("prior-bypass"); break; }
        }
        // Judge the entire group with all decks and supports present.
        // A shorter upper route cannot pay for splitting a required
        // component below it. Different old components may still merge.
        if (!supports.empty() && (joinIslands || !ramps.accessTargets.empty())) {
            if (linked.label.empty()) linked=baseline.Components();
            const auto after=with.Components();
            std::map<std::size_t,std::size_t> image;
            const auto keeps=[&](std::size_t from,std::size_t to) {
                return !from || (to && image.try_emplace(from,to).first->second==to);
            };
            bool intact=true;
            if (joinIslands) {
                const auto before=banks.Representatives(map,linked.label);
                const auto destinations=banks.Representatives(map,after.label);
                for (std::size_t i=0;i<before.size();++i) intact&=keeps(before[i],destinations[i]);
            }
            for (const auto& access : ramps.accessTargets) for (auto p : {access.upper,access.lower}) {
                const auto i=map.Index(p);
                intact&=keeps(linked.label[i],after.label[i]);
            }
            if (!intact) { report("bank-cut"); continue; }
        }
        auto addition=terrainWalk;
        addition.ExcludeFoundations(supports);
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
        if (projected.roads && !candidates[group.front()].crossesSea && !first.elevated) {
            auto& [complete,seats]=services.emplace_back();
            complete=true;
            for (auto i : group) {
                seats.push_back(candidates[i].bridge.span.first);
                complete&=highwayBanks[i];
            }
        }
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
            if ((!site.crossesSea || !required) && remaining[bridge.span.elevated]) --remaining[bridge.span.elevated];
        }
        terrainWalk.ExcludeFoundations(std::move(supports));
        baseline=std::move(with);
        linked.label.clear();
        if (required) surveyIslands();
        if (covered!=served.size() || !map.trips.empty()) distribute(it+1);
    }
    // Spend the same fraction of optional *groups* as for the primary
    // crossings. Moving a mouth along the same bank cannot change the
    // demand of that crossing or leave a lone unpaired road request.
    std::stable_partition(services.begin(),services.end(),[](const auto& group){return group.first;});
    const auto quota=(islandRoads_.density*services.size()+50)/100;
    for (std::size_t i=0;i<services.size();++i)
        for (auto p : services[i].second) islandRoads_.demand[p]=i<quota;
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
        // A turning ramp can touch separate low floors on adjacent
        // sides, including on an asymmetric map. The trail may use a
        // different row, but the structural descent must still work.
        room.preserveRampAccess=true;
        room.bankHeight=[&](Point p) {
            const auto z=map.Level(p+ramp.origin);
            return z==MapDomain::Outside ? z : z-ramp.datum;
        };
        room.approach=[&](CliffPort p,int) { return space.Approach(At(p,ramp.origin)); };
        room.turnsAtLanding=[&](CliffPort p,int) { return !space.Straight(At(p,ramp.origin)); };
        room.landing=[&](Point p,int z) { return space.Landing(p+ramp.origin,z+ramp.datum); };
        room.playable=[&](Point p,int z,int slope) { return map.InsideLocalSize(p+ramp.origin,z+ramp.datum,slope); };
        TrailGradeReport report;
        auto grade=SolveTrailGrade(rules,*ramp.shape,room,report);
        if (!grade) {
            record(index,report,!report.landings[0] || !report.landings[1] ? "no-full-row"
                : !report.available[0] || !report.available[1] ? "approach" : "surface");
            continue;
        }
        const auto& ends=grade->passage->ports;
        const std::array ports{At(ends[0].seam,ramp.origin),At(ends[1].seam,ramp.origin)};
        for (auto port : ports) space.Hold(port,1);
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
    int remaining=int(openings.size());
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
        const auto [a,b]=opening.ports;
        // Spread the remaining length over the requested fraction of
        // accessible ramps. A through connection serves two approaches.
        const int planned=std::max(1,(remaining*density+99)/100);
        const int share=std::clamp((target-length)/(2*planned),minimum+4,reach);
        const int count=remaining;
        close(opening);
        if (length>=target && density<100) { failed(opening,"budget"); continue; }
        if (!space.Approach(a) || !space.Approach(b)) { failed(opening,"network-conflict"); continue; }
        // The two ends can both propose a continuation. Count the
        // openings consumed by the first branch before taking the other.
        const auto canLink=[&]() {
            const int next=count-remaining+1;
            return density==100 || (next<=planned && target-length>=2*minimum*next);
        };
        const auto grow=[&](const TrailSpace& terrainSpace,const Opening& start,int end,
            std::span<const Point> avoid,Link* link,const Mate* paired=nullptr) {
            std::vector<Mate> mates;
            if (canLink()) for (std::size_t i=0;i<openings.size();++i) {
                const auto& other=openings[i];
                if (other.closed) continue;
                // The opposite branch already supplies the near mouth of
                // its partner. Only the unused socket needs a free lead.
                if (paired && paired->index==i) {
                    const int far=paired->side^1;
                    if (terrainSpace.Approach(other.ports[far])) mates.push_back({i,far,other.ports[far]});
                    continue;
                }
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
        std::optional<Arm> closure;
        const auto extendBranch=[&](int side) {
            auto link=std::move(links[side]);
            if (!canLink() || openings[link.mate.index].closed) return;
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
                const auto* paired=shared && side==first ? &links[side^1].mate : nullptr;
                auto out=grow(available,pending,end,{},&next,paired);
                const bool extend=prefer(next,out,link.arm);
                if (extend && paired && next.mate.index==paired->index) {
                    // Both incident arms of the far grade are known. Close
                    // its free end without growing either branch again.
                    close(openings[paired->index]);
                    branches[side^1].push_back(std::move(links[side^1]));
                    chain.push_back(std::move(link));
                    closure=std::move(next.arm);
                    return;
                }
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
            if (!closure && follow[first^1] && (!branches[first].empty() || !arms[first].points.empty()))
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
        if (closure && connected) {
            const auto& from=route[tip[first]];
            const auto& to=route[tip[first^1]];
            closure->terminal=to.End(exit[first^1]);
            connected=connect(std::move(*closure),"between-ramps",from.End(exit[first]),from.node,to.node);
        }
        for (int side : {start,start^1}) if (!closure && connected) {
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
    // A span may have been declared while it had no served banks. Publish
    // the actual accepted mouths together, including a lone far-bank arm.
    // Preserve the registered head, crossing and clearance geometry.
    for (const auto& b:bridges.spans) if (b.fixture && !b.passage.ports.empty()) {
        const auto& declared=map.fixtures.Items().at(*b.fixture);
        if (std::ranges::all_of(b.passage.ports,[&](const auto& port) {
            return declared.portSpace.contains(At(port.seam,b.span.first));
        })) continue;
        FixedSpace updated=declared;
        updated.ReserveMouths(b.passage,b.span.first);
        map.fixtures.Set(*b.fixture,std::move(updated));
    }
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
