#include <iostream>
#include "Gameplay.h"
#include "GameplayLayout.h"
#include "GameplaySymmetry.h"
#include "BankLinks.h"
#include "TerrainRules/ScenarioRules.h"
#include "../MapGenerator/MapGenConnectionAudit.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <queue>
#include <unordered_map>
#include <ranges>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
std::string ObjectLabel(const GameplayObject& object)
{
    const auto p=object.sites.front();
    return object.id+" ("+std::to_string(p.x)+","+std::to_string(p.y)+")";
}

int Squared(Point d) { return d.x*d.x+d.y*d.y; }
int Radius2(Point p,Point start)
{
    const auto d=p-start;
    return Squared({d.x*2-1,d.y*2-1});
}

constexpr bool InPad(Point d)
{
    return d.x>=-2 && d.x<=3 && d.y>=-2 && d.y<=3;
}

// Two equal circles can grow until they meet each other or the closest
// corner of the other player's 6x6 pad. The pads need not be concentric.
int PairedCapacity(Point d)
{
    const auto toPad=[](Point p) {
        return Squared(p-Point{std::clamp(p.x,-2,3),std::clamp(p.y,-2,3)});
    };
    const int distance4=std::min({Squared(d),4*toPad(d),4*toPad(Point{}-d)});
    return int(.5*std::numbers::pi*distance4);
}

std::vector<Point> DiskFringe(int area)
{
    std::vector<Point> result;
    const int limit=StartPlot::DiskSquared(area),radius=int(std::sqrt(limit));
    for (int y=-radius;y<=radius;++y) for (int x=-radius;x<=radius;++x)
        if (const Point d{x,y};Squared(d)<=limit && !InPad(d)) result.push_back(d);
    std::ranges::sort(result,{},[](Point d){return std::pair{Squared(d),d};});
    return result;
}

struct Prefer {
    bool hidden;
    int distance;
    Point cell;
    auto operator<=>(const Prefer&) const = default;
};
struct Base {
    Point center;
    int group,region;
    std::vector<Point> area;
    std::priority_queue<Prefer,std::vector<Prefer>,std::greater<>> next;
    int transfers=0;
    int protectedSize=MapGenControls::MinimumStartingArea,diskSquared=0;
};

// Plot growth is an allocation on the buildable shelf. Each increment
// claims exactly one free cell. At a blocked frontier, look for a chain
// of neighbouring plots which can pass a boundary cell back to the one
// in need. No core is transferable and every donor must stay connected.
struct PlotGrowth {
    const MapDomain& domain;
    std::span<int> level;
    std::span<const std::uint8_t> hidden;
    std::span<int> owner;
    std::vector<Base>& bases;
    std::vector<unsigned> visits;
    unsigned stamp=0;

    int Owner(Point p) const { return domain.Contains(p) ? owner[domain.Index(p)] : -1; }
    Prefer Rank(int a,Point p) const
    {
        return {bool(hidden[domain.Index(p)]),Radius2(p,bases[a].center),p};
    }
    void Take(int a,Point p)
    {
        const auto i=domain.Index(p);
        owner[i]=a;
        bases[a].area.push_back(p);
        for (auto d : Direction) {
            const auto q=p+d;
            if (!domain.Contains(q)) continue;
            const auto j=domain.Index(q);
            if (level[j]==level[i] && owner[j]==-1) bases[a].next.push(Rank(a,q));
        }
    }
    bool Removable(int a,Point leave)
    {
        const auto& plot=bases[a];
        const Point offset=leave-plot.center;
        if (InPad(offset) || Squared(offset)<=plot.diskSquared) return false;
        if (visits.empty()) visits.resize(owner.size());
        ++stamp;
        visits[domain.Index(leave)]=visits[domain.Index(plot.center)]=stamp;
        std::vector<Point> queue{plot.center};
        for (std::size_t k=0;k<queue.size();++k) for (auto d : Direction) {
            const auto q=queue[k]+d;
            if (Owner(q)!=a) continue;
            auto& mark=visits[domain.Index(q)];
            if (mark!=stamp) { mark=stamp; queue.push_back(q); }
        }
        return queue.size()+1==plot.area.size();
    }
    bool Extend(int start,bool transfers=true)
    {
        // Transfers can invalidate a queued neighbour. Recheck adjacency
        // before using it, including entries added by the original core.
        auto& queue=bases[start].next;
        while (!queue.empty()) {
            const auto p=queue.top().cell;
            queue.pop();
            if (Owner(p)==-1 && level[domain.Index(p)]>=0 &&
                std::ranges::any_of(Direction,[&](Point d){return Owner(p+d)==start;})) {
                Take(start,p);
                return true;
            }
        }
        if (!transfers) return false;
        std::vector<int> parent(bases.size(),-1),order{start};
        std::vector<Point> leave(bases.size());
        parent[start]=start;
        for (std::size_t k=0;k<order.size();++k) {
            const int a=order[k];
            std::vector<Prefer> border;
            std::optional<Prefer> free;
            for (auto p : bases[a].area) {
                if (a!=start && p==leave[a]) continue;
                for (auto d : Direction) {
                    const auto q=p+d;
                    if (!domain.Contains(q) || level[domain.Index(q)]!=level[domain.Index(p)]) continue;
                    const int b=Owner(q);
                    if (b>=0 && parent[b]>=0) continue;
                    auto candidate=Rank(a,q);
                    if (b<0) {
                        if (!free || candidate<*free) free=candidate;
                    } else {
                        // Minimise the change in squared distance to both cores.
                        candidate.distance-=Radius2(q,bases[b].center);
                        border.push_back(candidate);
                    }
                }
            }
            if (free) {
                Point gain=free->cell;
                for (int b=a;;b=parent[b]) {
                    Take(b,gain);
                    if (b==start) return true;
                    gain=leave[b];
                    std::erase(bases[b].area,gain);
                    ++bases[b].transfers;
                }
            }
            std::ranges::sort(border);
            for (const auto& seat : border) {
                const int b=Owner(seat.cell);
                if (parent[b]!=-1 || !Removable(b,seat.cell)) continue;
                parent[b]=a;
                leave[b]=seat.cell;
                order.push_back(b);
            }
        }
        return false;
    }

    // Exterior capacity can truncate every plot at a common area. Rebuild
    // the connected prefix order for donors on their final membership.
    void OrderDonor(int a,bool trim=false)
    {
        auto& plot=bases[a];
        if (!plot.transfers && !trim) return;
        const auto core=std::size_t(plot.protectedSize);
        auto prior=std::move(plot.area);
        plot.area.assign(prior.begin(),prior.begin()+core);
        for (auto p : std::span(prior).subspan(core)) if (Owner(p)==a) owner[domain.Index(p)]=-2;
        decltype(plot.next) next;
        for (std::size_t i=0;i<plot.area.size();++i) {
            for (auto d : Direction) {
                const auto q=plot.area[i]+d;
                if (Owner(q)==-2) next.push(Rank(a,q));
            }
            if (i+1<core) continue;
            while (!next.empty() && Owner(next.top().cell)!=-2) next.pop();
            if (next.empty()) break;
            const auto p=next.top().cell;
            next.pop();
            owner[domain.Index(p)]=a;
            plot.area.push_back(p);
        }
        if (plot.area.size()==prior.size()) return;
        if (!trim) throw std::logic_error("disconnected starting plot after boundary transfer");
        for (auto p : prior) if (Owner(p)==-2) owner[domain.Index(p)]=-1;
    }

    // An exterior orbit may intersect just a few fringes of large plots.
    // Keep their connected portions, then fill the vacated seats from the
    // same frontiers. Only exhaustion of a shelf reduces the common area.
    int MakeRoom(std::span<const Point> exterior,int limit)
    {
        std::vector<bool> changed(bases.size());
        for (auto p : exterior) {
            const auto i=domain.Index(p);
            level[i]=-1;
            if (owner[i]<0) continue;
            const auto& base=bases[owner[i]];
            if (InPad(p-base.center) || Squared(p-base.center)<=base.diskSquared)
                throw std::logic_error("exterior lot overlaps starting core");
            changed[owner[i]]=true;
            owner[i]=-1;
        }
        if (std::ranges::none_of(changed,[](bool b){return b;})) return limit;
        for (int a=0;a<int(bases.size());++a) if (changed[a]) OrderDonor(a,true);
        for (;;) {
            const auto least=std::ranges::min_element(bases,{},[](const Base& b){return b.area.size();});
            if (int(least->area.size())>=limit) break;
            if (!Extend(int(least-bases.begin()))) { limit=int(least->area.size()); break; }
        }
        for (int a=0;a<int(bases.size());++a) OrderDonor(a);
        return limit;
    }
};

// Count same-shelf floor in the requested growth disk. A component
// may be large but have little room beside a particular core. Prefix
// counts are local to its bounding box, not a terrain reservation.
void MeasureShelf(const MapDomain& domain,std::span<const Point> group,int radius,std::vector<int>& room,
    std::span<const Point> centres={},int protectedSquared=-1)
{
    const auto [x0,x1]=std::ranges::minmax(group,{},&Point::x);
    const auto [y0,y1]=std::ranges::minmax(group,{},&Point::y);
    const int w=x1.x-x0.x+1,h=y1.y-y0.y+1;
    std::vector<int> sums((w+1)*h);
    const auto row=[&](int y) {return sums.data()+(w+1)*y;};
    for (auto p : group) row(p.y-y0.y)[p.x-x0.x+1]=1;
    for (int y=0;y<h;++y) for (int x=0;x<w;++x) row(y)[x+1]+=row(y)[x];
    // Core offsets are -2..3. The actual centre is half a cell past
    // the waypoint on both axes, as in Radius2().
    std::vector<int> half(radius);
    for (int j=0;j<radius;++j)
        half[j]=(1+int(std::sqrt(4*radius*radius-(2*j+1)*(2*j+1))))/2;
    // A plot centre need not itself be a mineral site. Count eligible
    // cells around that centre, excluding its protected waypoint disk.
    std::vector<int> excluded;
    for (int j=0;j*j<=protectedSquared;++j)
        excluded.push_back(int(std::sqrt(protectedSquared-j*j)));
    for (auto p : centres.empty() ? group : centres) {
        const int x=p.x-x0.x,y=p.y-y0.y;
        const auto count=[&](int v,int a,int b) {
            if (v<0 || v>=h || a>=b) return 0;
            return row(v)[std::clamp(b,0,w)]-row(v)[std::clamp(a,0,w)];
        };
        int total=0;
        for (int j=0;j<radius;++j) {
            const int a=x+1-half[j],b=x+1+half[j];
            const auto available=[&](int v,int offset) {
                if (offset>=int(excluded.size())) return count(v,a,b);
                const int width=excluded[offset];
                return count(v,a,b)-count(v,std::max(a,x-width),std::min(b,x+width+1));
            };
            total+=available(y-j,j)+available(y+j+1,j+1);
        }
        room[domain.Index(p)]=total;
    }
}

// Assign whole connectivity groups to the actual walk components.
// Every component is priced only once, including when several teams
// can use it. Each transition covers a subset of the remaining groups.
struct Landing {
    static constexpr int MaxPlayers=MapGenControls::MaximumPlayers;
    std::array<int,MaxPlayers> room{},loss{};
    void Consider(int a,int space,int cost)
    {
        if (!room[a] || cost<loss[a]) loss[a]=cost;
        room[a]=std::max(room[a],space);
    }
};

std::vector<int> AssignLandings(const StartPlan& layout,std::span<const int> required,
    const std::map<int,Landing>& choices,std::span<const int> capacity,
    std::span<const std::size_t> principal,int envelope,const std::string& fixedNames)
{
    std::vector<int> groups;
    for (int group : required)
        if (group && std::ranges::find(groups,group)==groups.end()) groups.push_back(group);
    const unsigned full=(1u<<groups.size())-1;
    std::vector<unsigned> bits;
    for (int group : required) bits.push_back(group ?
        1u<<(std::ranges::find(groups,group)-groups.begin()) : 0);
    struct State {
        long long deficit=0;
        int other=0,displacement=0;
        std::array<int,Landing::MaxPlayers> ids{};
        auto operator<=>(const State&) const = default;
    };
    std::vector<std::optional<State>> plans(full+1);
    plans[0].emplace();
    for (const auto& [id,sites] : choices) {
        auto next=plans;
        for (unsigned take=1;take<=full;++take) {
            int limit=envelope,people=0;
            State extra;
            for (int a=0;a<int(bits.size());++a) if (take&bits[a]) {
                const int island=layout.slots[a].island;
                limit=std::min(limit,sites.room[a]);
                extra.displacement+=sites.loss[a];
                extra.other+=island && principal[island-1]!=std::size_t(id);
                ++people;
            }
            limit=std::min(limit,capacity[id]/people);
            if (limit<MapGenControls::MinimumStartingArea) continue;
            const long long lack=envelope-limit;
            extra.deficit=people*lack*lack;
            for (unsigned prior=full^take;;prior=(prior-1)&(full^take)) {
                if (plans[prior]) {
                    auto candidate=*plans[prior];
                    candidate.deficit+=extra.deficit;
                    candidate.other+=extra.other;
                    candidate.displacement+=extra.displacement;
                    for (int a=0;a<int(bits.size());++a) if (take&bits[a]) candidate.ids[a]=id;
                    auto& best=next[prior|take];
                    if (!best || candidate<*best) best=candidate;
                }
                if (!prior) break;
            }
        }
        plans=std::move(next);
    }
    if (!plans[full]) throw std::runtime_error("no compatible walk components for starting groups"+fixedNames);
    const auto& result=plans[full]->ids;
    return {result.begin(),result.begin()+required.size()};
}


using OrbitComponents=std::array<int,Landing::MaxPlayers>;

// Two home roles can have different geometric orbits. The equality
// relation between their walk components turns with the water network.
bool ConsistentTrips(int order,int step,const auto& first,const auto& other)
{
    if (step==order) return true;
    for (int a=0;a<order;++a) for (int b=0;b<order;++b)
        if ((first(a)==other(b))!=(first((a+step)%order)==other((b+step)%order))) return false;
    return true;
}

// A sector of a geometric symmetry can contain several independent
// teams. Join tuples on the actual required group, never the sector
// number. Price a shared walk component once for all of its occupants.
std::vector<int> AssignOrbitLandings(const PlayerOrbits& formation,const StartPlan& layout,
    std::span<const int> required,const std::map<OrbitComponents,Landing>& combinations,
    std::span<const int> capacity,std::span<const std::size_t> principal,int envelope,int step)
{
    const int order=formation.order,count=int(required.size());
    const int minimum=MapGenControls::MinimumStartingArea;
    std::vector<std::map<OrbitComponents,Landing>> roles(formation.members);
    for (const auto& [ids,sites]:combinations) for (int m=0;m<formation.members;++m) {
        if (sites.room[m]<minimum) continue;
        OrbitComponents key{};
        for (int k=0;k<order;++k) if (required[formation.Slot(m,k)]) key[k]=ids[k];
        roles[m][key].Consider(m,sites.room[m],sites.loss[m]);
    }
    std::vector<int> placed(count),assignment;
    std::optional<std::tuple<int,int,int>> best;
    const auto assign=[&](auto& self,int m,int room,int other,int cost)->void {
        if (room<minimum || (best && *best>=std::tuple{room,-other,-cost})) return;
        if (m==formation.members) {
            best=std::tuple{room,-other,-cost};
            assignment=placed;
            return;
        }
        for (const auto& [ids,sites]:roles[m]) {
            bool valid=true;
            int available=std::min(room,sites.room[m]),away=other;
            for (int k=0;k<order && valid;++k) {
                const int a=formation.Slot(m,k),id=ids[k];
                placed[a]=id;
                if (!id) continue;
                int people=1;
                for (int j=0;j<=m;++j) for (int t=0;t<(j<m ? order : k);++t) {
                    const int b=formation.Slot(j,t);
                    if (required[a]==required[b] && placed[b]!=id) valid=false;
                    people+=placed[b]==id;
                }
                available=std::min(available,capacity[id]/people);
                const int island=layout.slots[a].island;
                away+=island && principal[island-1]!=std::size_t(id);
            }
            for (int j=0;j<m && valid;++j)
                valid=ConsistentTrips(order,step,[&](int t){return ids[t];},
                    [&](int t){return placed[formation.Slot(j,t)];});
            if (valid) self(self,m+1,available,away,cost+sites.loss[m]);
        }
    };
    assign(assign,0,envelope,0,0);
    return assignment;
}

// Compare the choices that an orbit of proposed homes would give its
// occupants. Bridge lanes form a separator between primary islands.
// For homes on different islands any walk uses one of these edges, so
// min(d(a,u) + span + d(v,b)) is the network distance, even if the
// shortest route uses a second bridge. Keep the actual walk graph free.
class StartingAccess {
    using Cost=std::vector<int>;
    static constexpr int NoRoute=std::numeric_limits<int>::max()/4;
    struct Lane { Cost first,last; int length; };
    std::vector<Lane> lanes;
    std::map<std::size_t,std::vector<Cost>> groups;
    std::vector<Cost> objectives;
    LocalWalkGraph& graph;
    std::vector<int> index;

    Cost Distances(Point origin) const
    {
        const auto d=graph.Distances(origin,NoRoute);
        Cost compressed;
        for (std::size_t i=0;i<index.size();++i) if (index[i]>=0) compressed.push_back(d[i]);
        return compressed;
    }
    int Route(int a,int b) const
    {
        int best=NoRoute;
        for (const auto& lane : lanes) {
            const auto& u=lane.first;
            const auto& v=lane.last;
            best=std::min({best,u[a]+lane.length+v[b],v[a]+lane.length+u[b]});
        }
        return best;
    }

    using Markers=std::vector<Cost>;
    std::vector<Markers> earlier;
    Markers pivots;
    // At start selection the walk graph is fixed and reciprocal. A trip
    // between different connected flats has to pass through a departure
    // on either flat. Index these cuts once, including all lanes and any
    // intermediate terraces on a ramp. No route is reserved.
    std::vector<int> flat;
    std::vector<std::vector<int>> departures;
    std::map<int,Cost> labels;
    std::size_t throughCuts=0,localTrips=0;
    void IndexFlats()
    {
        flat.assign(graph.Size(),-1);
        std::vector<int> queue;
        for (int start=0;start<int(index.size());++start) {
            if (index[start]<0 || flat[start]>=0) continue;
            const int level=graph.Level(start),id=int(departures.size());
            auto& exits=departures.emplace_back();
            flat[start]=id;
            queue.assign(1,start);
            for (std::size_t k=0;k<queue.size();++k) {
                const int at=queue[k];
                bool crossing=false;
                graph.VisitOpenSteps(at,[&](auto step) {
                    if (graph.Level(step.peer)!=level) crossing=true;
                    else if (flat[step.peer]<0) {
                        flat[step.peer]=id;
                        queue.push_back(step.peer);
                    }
                    return false;
                });
                if (crossing) exits.push_back(at);
            }
        }
    }
    std::unordered_map<std::uint64_t,int> trips;
    int Trip(Point first,Point last)
    {
        const int a=graph.Index(first),b=graph.Index(last);
        const std::uint64_t key=(std::uint64_t(static_cast<std::uint32_t>(a<b ? a : b))<<32)
            |static_cast<std::uint32_t>(a<b ? b : a);
        if (const auto cached=trips.find(key); cached!=trips.end()) return cached->second;
        if (flat[a]==flat[b]) {
            ++localTrips;
            const int d=graph.Distance(std::array{first},std::array{last},-1,{},nullptr,MapDomain::Outside,{},pivots);
            const int result=d>=0 ? d : NoRoute;
            trips.emplace(key,result);
            return result;
        }
        ++throughCuts;
        const auto& left=departures[flat[a]];
        const auto& right=departures[flat[b]];
        int best=NoRoute;
        const int side=graph.Domain().Extent();
        // Each sum describes a real walk, and at least one departure is
        // on a shortest walk. Use the smaller cut, with full-graph costs
        // on both sides so that a path may leave and re-enter a flat.
        for (const int v : left.size()<=right.size() ? left : right) {
            auto [it,added]=labels.try_emplace(v);
            if (added) it->second=Distances({v%side,v/side});
            const auto& d=it->second;
            best=std::min(best,d[index[a]]+d[index[b]]);
        }
        trips.emplace(key,best);
        return best;
    }
    Markers Label(std::span<const Point> seats) const
    {
        Markers markers;
        for (const auto p : seats) markers.push_back(Distances(p));
        return markers;
    }

public:
    void Remember(std::span<const Point> seats)
    {
        earlier.push_back(Label(seats));
    }

    void Begin(std::span<const Point> initial)
    {
        // Use an actual orbit of feasible homes for distance bounds.
        // On separate land masses the bridge labels already suffice.
        if (initial.size()>2 && lanes.empty()) {
            // Preserve the off-plot labels too. The same triangle bounds
            // guide exact trips through ramps and around winding banks.
            pivots.clear();
            for (const auto p : initial) pivots.push_back(graph.Distances(p,NoRoute));
            if (flat.empty()) IndexFlats();
        }
        throughCuts=localTrips=0;
    }

    void Report(std::ostream& out) const
    {
        out<<'\t'<<throughCuts<<'\t'<<localTrips<<'\t'<<labels.size();
    }

    // All new trips to the same member of another team are one orbit.
    // Separate friendly visits from encounters with successive rivals.
    int EarlierTrips(std::span<const Point> seats) const
    {
        const int n=int(seats.size());
        int worst=0;
        for (const auto& group : earlier) for (int step=0;step<n;++step) {
            int lo=NoRoute,hi=0;
            for (int i=0;i<n;++i) {
                const int d=group[(i+step)%n][index[graph.Index(seats[i])]];
                lo=std::min(lo,d);
                hi=std::max(hi,d);
            }
            worst=std::max(worst,hi-lo);
        }
        return worst;
    }

    // For every pivot z, |d(a,z)-d(b,z)| <= d(a,b) <= d(a,z)+d(b,z).
    OrbitTripBounds BoundTrips(std::span<const Point> seats) const
    {
        return OrbitTripBounds(pivots.empty() ? 0 : int(seats.size()),[&](int i,int j) {
            const auto a=graph.Index(seats[i]),b=graph.Index(seats[j]);
            OrbitTripBounds::Interval range{0,NoRoute};
            for (const auto& row : pivots) {
                if ((row[a]==NoRoute)!=(row[b]==NoRoute)) return OrbitTripBounds::Interval{NoRoute,NoRoute};
                if (row[a]==NoRoute) continue;
                range.lo=std::max(range.lo,std::abs(row[a]-row[b]));
                range.hi=std::min(range.hi,row[a]+row[b]);
            }
            return range;
        });
    }

    int InlandTrips(std::span<const Point> seats,OrbitTripBounds& bounds,int abandon)
    {
        return bounds.Measure(abandon,[&](int i,int j) { return Trip(seats[i],seats[j]); });
    }

    StartingAccess(LocalWalkGraph& travel,const PathBridges& links,std::span<const Point> possible,
        const PlayerOrbits& players,bool islands) : graph(travel)
    {
        if (players.order==1) return;
        index.assign(travel.Size(),-1);
        for (auto p : possible) index[graph.Index(p)]=0;
        int n=0;
        for (auto& i : index) if (i==0) i=n++;
        for (const auto& link : links.spans) {
            const auto& s=link.span;
            if (!link.symmetryGroup || s.exitSide>=0 || s.scenic) continue;
            auto& distance=groups[link.symmetryGroup].emplace_back(n,NoRoute);
            for (int lane=-1;lane<=1;++lane) {
                auto a=Distances(s.At(-1,lane)),b=Distances(s.At(s.Length()+1,lane));
                for (int i=0;i<n;++i) distance[i]=std::min({distance[i],a[i],b[i]});
                if (islands) lanes.push_back({std::move(a),std::move(b),s.Length()+2});
            }
        }
    }

    // Measure the actual approaches to the closest expansion and the
    // common centre without assuming that every bank carries a deposit.
    // A closed island has no walk from a mainland seat and contributes
    // no preference. One distance transform serves all the ramp entries.
    void SurveyObjectives(std::span<const RampPlacement> ramps)
    {
        const auto& map=graph.Domain();
        const auto usable=[&](Point p) {
            return map.Contains(p) && graph.Level(graph.Index(p))!=MapDomain::Outside;
        };
        std::vector<Point> mouths;
        for (const auto& ramp:ramps) {
            const auto p=ramp.origin+ramp.shape->upperLanding;
            if (usable(p)) mouths.push_back(p);
        }
        if (!mouths.empty()) objectives.push_back(graph.DistancesFrom(mouths,NoRoute));
        if (usable(map.symmetry.center)) objectives.push_back(graph.Distances(map.symmetry.center,NoRoute));
    }

    struct ObjectiveAccess {
        int widest=-1;
        bool Comparable() const { return widest>=0 && widest<=SharedRouteTolerance; }
        std::int64_t cost=0;
    };
    ObjectiveAccess Objectives(std::span<const Point> seats) const
    {
        ObjectiveAccess result;
        for (const auto& costs:objectives) {
            const auto [low,high]=std::ranges::minmax(seats | std::views::transform([&](Point p){
                return costs[graph.Index(p)];
            }));
            if (low==NoRoute) continue;
            const int gap=high==NoRoute ? graph.Domain().Extent() : high-low;
            result.cost+=std::int64_t(gap)*gap;
            result.widest=std::max(result.widest,gap);
        }
        return result;
    }

    // Compare access to the nearest, second and subsequent alternative
    // in each group. A two-player swap has only one mutual trip, but its
    // two approaches to a shared crossing need not be equally long.
    int Disparity(std::span<const Point> seats) const
    {
        if (groups.empty()) return 0;
        const int n=int(seats.size());
        std::array<int,Landing::MaxPlayers> id{};
        for (int i=0;i<n;++i) id[i]=index[graph.Index(seats[i])];
        int worst=0;
        for (const auto& [group,portals] : groups) {
            std::vector<int> lo(portals.size(),NoRoute),hi(portals.size()),rank(portals.size());
            for (int i=0;i<n;++i) {
                for (std::size_t j=0;j<portals.size();++j) rank[j]=portals[j][id[i]];
                std::ranges::sort(rank);
                for (std::size_t j=0;j<rank.size();++j) {
                    lo[j]=std::min(lo[j],rank[j]);
                    hi[j]=std::max(hi[j],rank[j]);
                }
            }
            for (std::size_t j=0;j<lo.size();++j) worst=std::max(worst,hi[j]-lo[j]);
        }
        for (int step=1;step<=n/2 && !lanes.empty();++step) {
            int lo=NoRoute,hi=0;
            for (int i=0;i<n;++i) {
                const int length=Route(id[i],id[(i+step)%n]);
                lo=std::min(lo,length);
                hi=std::max(hi,length);
            }
            worst=std::max(worst,hi-lo);
        }
        return worst;
    }
};

// The planned inland point identifies a continuous dry floor. Roads and
// other non-buildable cells can split the buildable space on that floor,
// while ramps and bridges can join different floors in the walk graph.
// Label each occupied floor once, using the committed terrain.
std::vector<int> HomeFloors(const MapDomain& map,const StartPlan& layout,
    std::span<const MapCell> cells,std::span<const int> wet)
{
    std::vector<int> floor;
    std::vector<Point> queue;
    int id=0;
    for (const auto& slot : layout.slots) {
        if (slot.island || slot.preferredLevel<0) continue;
        if (floor.empty()) floor.resize(cells.size());
        const auto dry=[&](std::size_t i) {
            return cells[i].elevation==slot.preferredLevel && !cells[i].slope && (wet.empty() || !wet[i]);
        };
        if (!map.Contains(slot.target) || !dry(map.Index(slot.target)))
            throw std::runtime_error("missing planned starting floor at ("+
                std::to_string(slot.target.x)+","+std::to_string(slot.target.y)+")");
        const auto start=map.Index(slot.target);
        if (floor[start]) continue;
        floor[start]=++id;
        queue.assign(1,slot.target);
        for (std::size_t next=0;next<queue.size();++next) for (Point d : Direction) {
            const auto q=queue[next]+d;
            if (!map.Contains(q)) continue;
            const auto i=map.Index(q);
            if (floor[i] || !dry(i)) continue;
            floor[i]=id;
            queue.push_back(q);
        }
    }
    return floor;
}

// Solve the complete assignment on the actual centres, preserving home
// floors, islands and walk components. With eight players there are at
// most 256 subsets. Nothing changes a contour, a core, or a required link.
void MatchTargets(const StartPlan& layout,std::vector<Base>& bases,std::span<const int> required,
    PlayerOrbits players,const MapSymmetry& action,const auto& belongs)
{
    // Permute corresponding slots together. A cyclic shift is legal only
    // if projecting directly from its new representative gives every seat
    // back exactly. Oblique rotations can lose a cell on a second rounding.
    const int count=players.members;
    const unsigned full=(1u<<count)-1;
    const auto infinity=std::numeric_limits<int>::max();
    std::vector<int> cost(full+1,infinity),last(full+1,-1),shift(full+1);
    cost[0]=0;
    for (unsigned used=0;used<full;++used) {
        if (cost[used]==infinity) continue;
        const int player=std::popcount(used);
        for (unsigned bits=full^used;bits;bits&=bits-1) {
            const int b=std::countr_zero(bits);
            const auto next=used|(1u<<b);
            for (int turn=0;turn<players.order;++turn) {
                const auto first=bases[players.Slot(b,turn)].center;
                int value=cost[used];
                for (int k=0;k<players.order;++k) {
                    const int a=players.Slot(player,k),seat=players.Slot(b,(k+turn)%players.order);
                    const auto& request=layout.slots[a];
                    if (request.island!=layout.slots[seat].island || !belongs(a,bases[seat].center) ||
                        (required[a] && required[a]!=bases[seat].region) ||
                        (turn && action.Plot(first,k)!=bases[seat].center)) {
                        value=infinity;
                        break;
                    }
                    value+=Squared(bases[seat].center-request.target);
                }
                if (value<cost[next]) { cost[next]=value; last[next]=b; shift[next]=turn; }
            }
        }
    }
    if (last[full]<0) throw std::logic_error("lost initial player assignment");
    auto original=std::move(bases);
    bases.resize(original.size());
    unsigned mask=full;
    for (int player=count-1;player>=0;--player) {
        const auto b=last[mask];
        for (int k=0;k<players.order;++k) {
            const int a=players.Slot(player,k);
            bases[a]=std::move(original[players.Slot(b,(k+shift[mask])%players.order)]);
            bases[a].group=layout.slots[a].team;
        }
        mask^=1u<<b;
    }
}

std::vector<int> Lowest(const LocalWalkGraph::Regions& components,std::span<const int> levels)
{
    std::vector<int> low(components.flats.size()+1,std::numeric_limits<int>::max());
    for (std::size_t i=0;i<levels.size();++i) if (const auto id=components.label[i])
        low[id]=std::min(low[id],levels[i]);
    return low;
}

// A lower offshore flat need not be reachable from a raised mainland.
// Only the principal walk component can supply its own ground level,
// and only when it holds most of the walkable area and the planned homes.
std::size_t RaisedMainland(const MapDomain& map,const StartPlan& layout,const LocalWalkGraph::Regions& regions,
    std::size_t main,std::span<const int> low,int bottom,std::span<const StartPlot> starts={})
{
    // At low connectivity no banks are mandated. An inhabited majority
    // plateau can still be the mainland, with only offshore flats below.
    if (!main && !layout.slots.empty() && !layout.slots.front().island)
        main=regions.label[map.Index(starts.empty() ? layout.slots.front().target : starts.front().at)];
    if (!main || low[main]<bottom+4) return 0;
    for (std::size_t a=0;a<layout.slots.size();++a) {
        const auto& slot=layout.slots[a];
        if (slot.island || slot.preferredLevel!=low[main]) return 0;
        // Scenery may occupy the old planning point after the move.
        const Point p=starts.empty() ? slot.target : starts[a].at;
        if (regions.label[map.Index(p)]!=main) return 0;
    }
    std::size_t total=0;
    for (const auto& part : regions.flats) total+=part.second;
    return regions.flats[main-1].second>total/2 ? main : 0;
}
}

LocalWalkGraph PlayableMap::Walking(std::span<const std::uint8_t> slopes) const
{
    return Traffic(slopes,damage);
}

bool PlayableMap::Visible(Point p,int level) const
{
    return !MapGenConnections::TerrainViewBlocked({p.x,p.y},level,[&](MapGenConnections::XY xy) -> int {
        const Point q{xy.first,xy.second};
        return domain.Contains(q) ? cells[domain.Index(q)].elevation : -1;
    });
}

void PlayableMap::ProtectView(Point p,int level)
{
    MapGenConnections::ForEachTerrainViewHeightLimit({p.x,p.y},level,12,[&](MapGenConnections::XY xy,int) {
        const Point q{xy.first,xy.second};
        if (domain.Contains(q) && !occupied[domain.Index(q)]) Reserve(q);
    });
}

// The view limit constrains subsequent changes in terrain height.
// A level foundation or an ore overlay outside the disk raises no
// terrain. Claim the sight lines after pricing both, before relief.
void PlayableMap::ProtectStartingViews()
{
    for (const auto& base : objects.starts) {
        const int z=cells[domain.Index(base.at)].elevation;
        MapGenConnections::ForEachStartingViewCell({base.at.x,base.at.y},[&](auto xy){
            ProtectView({xy.first,xy.second},z);
        });
        for (auto q : base.ground) if (base.InDisk(q)) ProtectView(q,z);
    }
}

PlayableMap::AccessCosts PlayableMap::ChooseStarts(const PlayOptions& options,int connectivity)
{
    owner.assign(cells.size(),-1);
    const auto count=options.players;
    if (!count) return {};
    const auto& settlement=hydrology.settlement;
    std::vector<const GameplayObject*> pinned(count);
    if (layout) for (const auto& start : layout->starts) pinned.at(start.player-1)=&start;
    if (settlement.connectivity!=connectivity || int(settlement.slots.size())!=count)
        throw std::logic_error("inconsistent starting relationship plan");
    const bool separate=hydrology.primary.size()>1;
    std::vector<CurveRegionSource> sources;
    for (const auto& island : hydrology.primary)
        sources.push_back({int(sources.size()+1),island.rims});
    const CurveRegionValues origin(domain.Extent(),sources);
    // A terminal hollow is served by a single local entrance. It is
    // reachable, but cannot host a player. Locate it by its parent and
    // interior landmark on the published rims, after all local exchanges.
    std::vector<CurveRegionSource> hollows;
    if (std::ranges::any_of(domain.symmetry.fronts,[](const auto& face){ return face.terminalOf>=0; })) {
        const auto rims=std::span<const Contour>(paving.contours);
        const auto fronts=domain.symmetry.Fronts(rims);
        for (std::size_t i=0;i<rims.size();++i)
            if (fronts[i]>=0 && domain.symmetry.fronts[fronts[i]].terminalOf>=0)
                hollows.push_back({1,rims.subspan(i,1)});
    }
    const CurveRegionValues terminal(domain.Extent(),hollows);
    const auto homes=HomeFloors(domain,settlement,cells,paving.wet);
    auto walk=Walking();
    const auto regions=walk.Components();
    const auto lowest=Lowest(regions,walkable);
    const auto banks=BankNetwork::Survey(domain,hydrology,[&](Point p) {
        const auto i=domain.Index(p);
        return BoundarySurfaceCell{cells[i].elevation,paving.wet.empty() ? 0 : paving.wet[i]};
    });
    const auto main=banks.Check(domain,regions.label,stages.empty() ? stages : stages/"starting-banks.tsv");
    const auto principal=banks.Representatives(domain,regions.label);
    const int minimum=MapGenControls::MinimumStartingArea;
    const int demand=std::min(options.area,int(cells.size())/count);
    const int targetClearance=MapGenControls::StartingPlotGrowRadius(demand);
    // The same reserve that keeps the grow radius buildable also
    // provides room around the plot for production and neutral lots.
    // Prefer independent catchments when a second centre would consume
    // all the usable space on a shelf.
    const int envelope=StartingEnvelope(demand);
    const int side=domain.Extent();
    std::vector<int> floor(cells.size(),-1),clearance(cells.size()),piece(cells.size(),-1);
    std::vector<std::uint8_t> hidden(cells.size());
    std::vector<Point> frontier;
    int bottom=12;
    Each([&](Point p,std::size_t i) {
        if (!regions.label[i] || terminal[i]) return;
        const int z=walkable[i];
        bottom=std::min(bottom,z);
        // Require a visible 6x6 core, while capacity counts the entire
        // connected buildable shelf. A cliff may hide its outer fringe.
        if (startSurface[i]!=StartSurface::Excluded && cells[i].elevation==z && domain.InsideLocalSize(p,z)) {
            floor[i]=z;
            hidden[i]=!Visible(p,z);
        }
    });
    // Exact public objects compete for the same ground as a starting
    // plot. Exclude their footprint before measuring connected shelves.
    if (layout) {
        const auto exclude=[&](const GameplayObject& request,Point p) {
            for (const auto& start : layout->starts)
                if (InPad(p-start.sites.front()))
                    throw std::runtime_error(ObjectLabel(request)+": overlaps starting core "+ObjectLabel(start));
            if (domain.Contains(p)) floor[domain.Index(p)]=-1;
        };
        for (const auto& ore : layout->ore)
            if (ore.exact && !ore.player) exclude(ore,ore.sites.front());
        // Reserve the actual seeded outlines before assigning automatic
        // plots. A single excluded anchor can be surrounded by one plot.
        for (const auto& field : SurveyFields(nullptr)) {
            for (auto p:field.ore) floor[domain.Index(p)]=-1;
            for (auto p:field.pillars) floor[domain.Index(p)]=-1;
        }
        for (const auto& tech : layout->tech) if (tech.exact) {
            const auto type=std::ranges::find(TechTypes,tech.building,&TechType::name);
            if (type!=TechTypes.end()) for (auto p : type->Foundation(tech.sites.front())) exclude(tech,p);
        }
    }
    baseFloor=bottom;
    const auto mainland=RaisedMainland(domain,settlement,regions,main,lowest,bottom);
    const auto belongs=[&](int a,Point p) {
        if (pinned[a]) return pinned[a]->sites.front()==p;
        const auto i=domain.Index(p);
        const auto id=regions.label[i];
        if (id && id!=mainland && floor[i]>=bottom+4 && lowest[id]>=floor[i]) return false;
        const auto& slot=settlement.slots[a];
        if (slot.island) return origin[domain.Index(p)]==slot.island;
        return slot.preferredLevel<0 || homes[domain.Index(p)]==homes[domain.Index(slot.target)];
    };
    const auto level=[&](Point p) { return domain.Contains(p) ? floor[domain.Index(p)] : -1; };
    const PlayerOrbits formation(domain,count);
    const auto [mineralRoom,fieldMargin,anchors]=formation.order>1 ? HomeMineralRoom(options.ore) : HomeRoom{};
    std::vector<int> room,nearby(cells.size()),deposits(mineralRoom ? cells.size() : 0);
    Each([&](Point p,std::size_t i) {
        const int z=floor[i];
        if (z<0) return;
        if (std::ranges::any_of(Direction,[&](Point d){return level(p+d)!=z;})) {
            clearance[i]=1;
            frontier.push_back(p);
        }
        if (piece[i]>=0) return;
        const int id=static_cast<int>(room.size());
        std::vector<Point> group{p};
        piece[i]=id;
        for (std::size_t next=0;next<group.size();++next) for (Point d : Direction) {
            const auto q=group[next]+d;
            if (level(q)!=z) continue;
            auto& peer=piece[domain.Index(q)];
            if (peer!=-1) continue;
            peer=id;
            group.push_back(q);
        }
        room.push_back(static_cast<int>(group.size()));
        if (int(group.size())<minimum) return;
        MeasureShelf(domain,group,targetClearance,nearby);
        // Only the centres of corresponding grants must align. Count
        // their actual room to grow separately on each home shelf.
        if (mineralRoom) {
            std::vector<Point> sites;
            for (auto q : group) if (!hidden[domain.Index(q)] && FreeFlat(q,z)) sites.push_back(q);
            if (!sites.empty()) MeasureShelf(domain,sites,targetClearance+fieldMargin,deposits,
                group,StartPlot::DiskSquared(demand));
        }
    });
    std::vector<Point> possible;
    std::vector<int> capacity(lowest.size());
    for (std::size_t j=0;j<frontier.size();++j) {
        const Point p=frontier[j];
        const auto i=domain.Index(p);
        for (Point d : Direction) {
            const auto q=p+d;
            if (level(q)!=floor[i]) continue;
            auto& neighbor=clearance[domain.Index(q)];
            if (neighbor) continue;
            neighbor=clearance[i]+1;
            frontier.push_back(q);
        }
        const auto id=regions.label[i];
        if (room[piece[i]]<minimum) continue;
        if (id!=mainland && floor[i]>=bottom+4 && lowest[id]>=floor[i] &&
            std::ranges::none_of(pinned,[&](const auto* r){return r && r->sites.front()==p;})) continue;
        ++capacity[id];
        if (clearance[i]<3) continue;
        bool clear=true;
        for (int y=-2;clear && y<=3;++y) for (int x=-2; x<=3;++x)
            if (const auto q=p+Point{x,y};level(q)!=floor[i] || hidden[domain.Index(q)] ||
                regions.label[domain.Index(q)]!=id) { clear=false; break; }
        if (clear) possible.push_back(p);
    }
    auto disks=StartingRoom(domain,possible,StartPlot::DiskSquared(demand),[&](Point p) {
        const auto i=domain.Index(p);
        return hidden[i] ? -1 : floor[i];
    });
    for (auto p : possible) {
        auto& limit=disks[domain.Index(p)];
        // The first obstructed squared distance is limit+1. The area
        // whose closed disk just reaches it is never an integer.
        limit=std::min(demand,int(2*std::numbers::pi*(limit+1)));
    }
    if (!stages.empty()) {
        std::ofstream spaceLog(stages/"starting-space.tsv");
        spaceLog<<"x\ty\tlevel\tshelf\tregion\tvisible\tcapacity\n";
        Each([&](Point p,std::size_t i) {
            if (floor[i]<0) return;
            spaceLog<<p.x<<'\t'<<p.y<<'\t'<<floor[i]<<'\t'<<piece[i]<<'\t'<<regions.label[i]
                <<'\t'<<!hidden[i]<<'\t'<<std::max(0,disks[i])<<'\n';
        });
    }
    const auto seatRoom=[&](std::size_t i) {
        return disks[i]<demand ? std::min(room[piece[i]],disks[i]) : room[piece[i]];
    };
    std::vector<Base> bases(count);
    std::vector<int> used(room.size());
    // Compare a player's final plot with the capacity of its connected
    // buildable shelf, and with all the other eligible shelves on the island.
    std::vector<int> largest(sources.size()+1);
    for (const auto p : possible) {
        const auto i=domain.Index(p);
        auto& maximum=largest[sources.empty() ? 0 : origin[i]];
        maximum=std::max(maximum,room[piece[i]]);
    }
    PlotGrowth plots{domain,floor,hidden,owner,bases,{}};
    std::vector<int> groups;
    for (int a=0;a<count;++a) groups.push_back(pinned[a] ? 0 : settlement.RequiredGroup(a));
    std::string fixedNames;
    for (int a=0;a<count;++a) if (pinned[a]) {
        const auto& start=*pinned[a];
        const auto p=start.sites.front();
        if (std::ranges::find(possible,p)==possible.end() || !belongs(a,p))
            throw std::runtime_error(ObjectLabel(start)+": no visible buildable 6x6 starting core on accessible ground");
        for (int b=0;b<a;++b) if (pinned[b]) {
            const auto q=pinned[b]->sites.front();
            const auto delta=p-q;
            if (std::max(std::abs(delta.x),std::abs(delta.y))<6)
                throw std::runtime_error(ObjectLabel(start)+": starting core overlaps "+ObjectLabel(*pinned[b]));
        }
        fixedNames+=" "+ObjectLabel(start);
    }
    using Seats=std::array<Point,Landing::MaxPlayers>;
    std::vector<Seats> together;
    std::vector<int> common;
    std::vector<int> assignment(count);
    const int travelStep=formation.order>1 ? formation.order/hydrology.BankOrder(domain) : 1;
    if (formation.order==1) {
        std::map<int,Landing> landings;
        for (auto p : possible) {
            const auto i=domain.Index(p);
            const auto id=static_cast<int>(regions.label[i]);
            if (main && std::size_t(id)!=main) continue;
            for (int a=0;a<count;++a) {
                const auto& slot=settlement.slots[a];
                if (!groups[a] || !belongs(a,p)) continue;
                landings[id].Consider(a,seatRoom(i),Squared(p-slot.target));
            }
        }
        assignment=AssignLandings(settlement,groups,landings,capacity,principal,envelope,fixedNames);
    } else {
        // A candidate is a complete set of visible 6x6 cores. Component
        // choices on different teams are correlated: price the entire tuple
        // before assigning any team to a particular walk component.
        std::vector<bool> eligible(floor.size());
        for (auto p : possible) eligible[domain.Index(p)]=true;
        using Components=OrbitComponents;
        std::map<Components,Landing> combinations;
        // All cores share the geometric orbit. Trips follow the turn
        // that also preserves the island teams and their permitted links.
        for (auto p : possible) {
            Seats seats{};
            Components ids{};
            bool valid=true;
            for (int k=0;k<formation.order && valid;++k) {
                const auto q=seats[k]=domain.symmetry.Plot(p,k);
                if (!domain.Contains(q)) { valid=false; break; }
                const auto j=domain.Index(q);
                // A single coast has a principal bank even below the
                // connectivity threshold. Only required links bind a
                // player to that bank. The orbit check below still uses
                // every actual component, including unbound seats.
                if (!eligible[j] || floor[j]!=level(p)) {
                    valid=false;
                    break;
                }
                ids[k]=int(regions.label[j]);
                for (int b=0;b<k;++b) {
                    const auto d=q-seats[b];
                    if (std::max(std::abs(d.x),std::abs(d.y))<6) valid=false;
                }
            }
            if (!valid) continue;
            // Rotating the players must preserve their reachability relation,
            // including slots for which the settlement requires no particular group.
            const auto component=[&](int k) { return ids[k]; };
            if (!ConsistentTrips(formation.order,travelStep,component,component)) continue;
            auto& sites=combinations[ids];
            for (int m=0;m<formation.members;++m) {
                int roomPerPlayer=envelope,cost=0;
                for (int k=0;k<formation.order;++k) {
                    const int a=formation.Slot(m,k);
                    const auto& slot=settlement.slots[a];
                    const auto i=domain.Index(seats[k]);
                    if (!belongs(a,seats[k]) ||
                        (groups[a] && main && main!=regions.label[i])) {
                        roomPerPlayer=0;
                        break;
                    }
                    roomPerPlayer=std::min(roomPerPlayer,seatRoom(i));
                    cost+=Squared(seats[k]-slot.target);
                }
                if (roomPerPlayer) sites.Consider(m,roomPerPlayer,cost);
            }
            together.push_back(seats);
        }
        assignment=AssignOrbitLandings(formation,settlement,groups,combinations,capacity,principal,envelope,travelStep);
        if (assignment.empty()) throw std::runtime_error("no common walk components for symmetric 6x6 cores, eligible centers="+
            std::to_string(possible.size())+" complete groups="+std::to_string(together.size()));

        // Individual growth disks can be large on opposite sides of their
        // respective cores. A common mineral centre needs a visible cell on
        // every one of those same shelves after turning about the map centre.
        if (mineralRoom) {
            struct Catchment { std::vector<Point> centres,sites; };
            std::map<Components,Catchment> shelves;
            for (const auto& seats : together) {
                Components ids{};
                for (int k=0;k<formation.order;++k) ids[k]=piece[domain.Index(seats[k])];
                shelves[ids].centres.push_back(seats.front());
            }
            Each([&](Point p,std::size_t i) {
                if (floor[i]<0 || hidden[i] || !FreeFlat(p,floor[i])) return;
                Components ids{piece[i]};
                for (int k=1;k<formation.order;++k) {
                    const auto q=domain.symmetry.Map(p,k);
                    if (!domain.Contains(q)) return;
                    const auto j=domain.Index(q);
                    if (floor[j]!=floor[i] || hidden[j] || !FreeFlat(q,floor[j])) return;
                    ids[k]=piece[j];
                }
                if (auto it=shelves.find(ids);it!=shelves.end()) it->second.sites.push_back(p);
            });
            common.resize(cells.size());
            for (const auto& [ids,group] : shelves) if (!group.sites.empty())
                MeasureShelf(domain,group.sites,targetClearance,common,group.centres,StartPlot::DiskSquared(demand));
        }
    }
    if (!stages.empty()) {
        std::ofstream intent(stages/"starting-intent.tsv");
        intent<<"player\tx\ty\tcapacity\tnearby\tmineral-demand\tmineral-margin\tdeposit-room\tanchors\tcommon-sites\n";
        for (int a=0;a<count;++a) {
            const auto p=settlement.slots[a].target;
            intent<<a<<'\t'<<p.x<<'\t'<<p.y;
            if (domain.Contains(p)) {
                const auto i=domain.Index(p);
                intent<<'\t'<<std::max(0,disks[i])<<'\t'<<nearby[i]<<'\t'<<mineralRoom<<'\t'<<fieldMargin
                    <<'\t'<<(deposits.empty() ? 0 : deposits[i])<<'\t'<<anchors<<'\t';
                // The common-shelf measurement is indexed by the
                // representative centre of each player orbit.
                if (!common.empty() && a<formation.members) intent<<common[i];
            } else intent<<"\t\t\t\t\t\t\t";
            intent<<'\n';
        }
    }
    // A two-sided formation has a preferred half-plane even if a
    // plateau displaces the first player. Compare group centroids in
    // integer coordinates, leaving component and space constraints first.
    const bool halves=!separate && settlement.mode==MapGenControls::StartDistribution::Teams;
    std::array<Point,2> goals{};
    if (halves) for (const auto& slot : settlement.slots)
        goals.at(slot.team-1)=goals.at(slot.team-1)+slot.target;
    std::vector<int> reach(count,1),remaining(count,1);
    for (int a=0;a<count;++a) {
        const auto& place=settlement.slots[a];
        const int source=place.island,team=place.team,required=assignment[a];
        if (required) for (int b=0;b<count;++b)
            if (a!=b && assignment[b]==required && settlement.slots[b].island==source) ++reach[a];
        if (team && !separate) remaining[a]=int(std::ranges::count_if(std::span(settlement.slots).subspan(a),
            [&](const auto& slot){return slot.team==team;}));
    }
    // A teammate sharing an inland shelf or island with the first seat can
    // be left without a full disk. Estimate each later member's
    // nearest complete set of buildable disks on the assigned components.
    // These are preferences, never claims: later seats still see every
    // candidate and can move when a better joint distribution exists.
    std::vector<std::optional<Point>> future(count);
    for (int m=1;m<formation.members;++m) {
        const int island=settlement.slots[m].island;
        if ((!island && !settlement.slots[m].team) || std::ranges::none_of(std::span(settlement.slots).first(m),
            [&](const auto& slot){return slot.island==island;})) continue;
        std::optional<std::pair<int,int>> best;
        const auto estimate=[&](const Seats& seats) {
            int worst=0,total=0;
            for (int k=0;k<formation.order;++k) {
                const int a=formation.Slot(m,k);
                const auto& slot=settlement.slots[a];
                const auto i=domain.Index(seats[k]);
                if (!belongs(a,seats[k]) || (assignment[a] && assignment[a]!=int(regions.label[i])) ||
                    seatRoom(i)<demand) return;
                const int loss=Squared(seats[k]-slot.target);
                worst=std::max(worst,loss);
                total+=loss;
            }
            const auto rank=std::pair{worst,total};
            if (best && *best<=rank) return;
            best=rank;
            for (int k=0;k<formation.order;++k) future[formation.Slot(m,k)]=seats[k];
        };
        if (formation.order==1) for (auto p : possible) estimate(Seats{p});
        else for (const auto& seats : together) estimate(seats);
    }
    StartingAccess access(walk,bridges,possible,formation,separate);
    const bool compareObjectives=mineralRoom && !separate;
    if (compareObjectives) access.SurveyObjectives(paving.ramps);
    std::ofstream audit;
    if (!stages.empty() && !separate && formation.order>2) {
        audit.open(stages/"starting-access.tsv");
        audit<<"member\tcandidates\tbounded\tmeasured\tinitial-spread\tchosen-spread\tcut-trips\tlocal-trips\tcut-labels\tobjective-spread\tmineral-demand\tcommon-sites\n";
    }
    for (int m=0;m<formation.members;++m) {
        // Keep the requested buildable disk and total area ahead of any
        // landform preference. Among fully usable sites, a declared
        // home shelf outranks extra room on an unrelated plain.
        using Rank=std::tuple<bool,std::tuple<int,bool,bool,int>,int,int,bool,bool,std::int64_t,std::int64_t,std::uint32_t>;
        struct Offer { Rank rank; Seats positions; std::int64_t spread; };
        std::vector<Offer> offers;
        Rank best;
        std::optional<Seats> choice;
        const auto consider=[&](const Seats& seats) {
            bool served=separate && connectivity>=WaterPlan::FullConnectivity,own=true,onLevel=true;
            int roomPerPlayer=envelope,separation=side*side,support=envelope,radius=targetClearance,cost=0;
            int farthest=0;
            for (int j=0;j<m;++j)
                if (!ConsistentTrips(formation.order,travelStep,
                    [&](int k){return int(regions.label[domain.Index(seats[k])]);},
                    [&](int k){return bases[formation.Slot(j,k)].region;})) return;
            for (int k=0;k<formation.order;++k) {
                const int a=formation.Slot(m,k);
                const auto& slot=settlement.slots[a];
                const auto p=seats[k];
                const auto i=domain.Index(p);
                const int id=static_cast<int>(regions.label[i]);
                if (!belongs(a,p) || (assignment[a] && id!=assignment[a])) return;
                onLevel&=slot.preferredLevel<0 || floor[i]==slot.preferredLevel;
                int onShelf=used[piece[i]];
                const auto separateFrom=[&](Point other) {
                    const auto d=p-other;
                    separation=std::min(separation,Squared(d));
                    const int limit=PairedCapacity(d);
                    if (limit<demand) roomPerPlayer=std::min(roomPerPlayer,limit);
                };
                for (int j=0;j<formation.order;++j) {
                    onShelf+=piece[domain.Index(seats[j])]==piece[i];
                    if (j<k) separateFrom(seats[j]);
                }
                const int available=room[piece[i]]/onShelf;
                if (available<minimum) return;
                const int headroom=std::min({envelope,available,capacity[id]/reach[a],seatRoom(i)});
                const int clear=std::min(targetClearance,clearance[i]);
                roomPerPlayer=std::min(roomPerPlayer,headroom);
                radius=std::min(radius,clear);
                served=served && slot.island && principal[slot.island-1]==regions.label[i];
                support=std::min(support,room[piece[i]]/(onShelf+remaining[a]-1));
                // A narrow neck can connect a core to a large but distant
                // shelf. Corresponding plots need room beside every core.
                if (formation.order>1 || separate) support=std::min(support,nearby[i]);
                for (int b=0;b<count;++b) if (future[b] && b%formation.members>m &&
                    settlement.slots[b].island==slot.island)
                    support=std::min(support,PairedCapacity(p-*future[b]));
                const int loss=std::max(0,headroom-nearby[i]),shortfall=targetClearance-clear;
                const int shift=Squared(p-slot.target);
                farthest=std::max(farthest,shift);
                int displacement=shift+loss+shortfall*shortfall;
                // A later fixed player already has a known centre. Price it
                // exactly like an earlier choice, including the 6x6 exclusion.
                for (int b=0;b<count;++b) {
                    if (b==a || (bases[b].area.empty() && !pinned[b])) continue;
                    const auto other=bases[b].area.empty() ? pinned[b]->sites.front() : bases[b].center;
                    const auto delta=p-other;
                    if (std::max(std::abs(delta.x),std::abs(delta.y))<6) return;
                    separateFrom(other);
                    if (!separate && slot.team && settlement.slots[b].team==slot.team)
                        displacement+=Squared(delta-(slot.target-settlement.slots[b].target));
                }
                cost=std::max(cost,displacement);
                const Point scaled{p.x*(count/2),p.y*(count/2)};
                if (halves && Squared(scaled-goals[slot.team-1])>Squared(scaled-goals[2-slot.team])) own=false;
            }
            const int spacing=std::min(separation,4*targetClearance*targetClearance);
            const auto group=std::span(seats).first(formation.order);
            if (!common.empty()) {
                const int sites=common[domain.Index(seats.front())];
                if (sites<anchors) support=std::min(support,demand*sites/anchors);
                for (auto p : group) {
                    const int available=deposits[domain.Index(p)];
                    if (available<mineralRoom) support=std::min(support,demand*available/mineralRoom);
                }
            }
            const std::int64_t spread=std::max(access.Disparity(group),access.EarlierTrips(group));
            const auto objectives=access.Objectives(group);
            const auto loss=cost+spread*spread+objectives.cost;
            // Prefer a jointly reachable set of landings within the planned
            // plots. No separate resource is worth relocating a whole front.
            // Separate coasts already use bridge access labels. Their
            // groups and single seats have no shared inland objective
            // survey and must not fail its comparability test.
            const bool near=(!compareObjectives || objectives.Comparable()) &&
                farthest<=targetClearance*targetClearance;
            // A lone home and a complete orbit keep their planned positions
            // under the same capacity, affiliation and access requirements.
            const bool retained=!farthest && own && near && roomPerPlayer>=demand && support>=demand;
            const auto fit=std::tuple{std::min(roomPerPlayer,demand),onLevel,retained,roomPerPlayer};
            // Excess common floor is not a reason to move a whole group
            // away from its planned positions or to lengthen one team's
            // walk. Preserve plot capacity, then price real trips.
            const int useful=formation.order>1 ? std::min(support,demand) : support;
            const Rank rank{served,fit,separate ? std::min(support,demand) : spacing,
                separate ? spacing : useful,own,near,separate ? radius : -loss,
                separate ? -loss : radius,CoordinateHash(seats[0].x,seats[0].y,seed)};
            if (!separate && formation.order>2) offers.push_back({rank,seats,spread});
            else if (!choice || rank>best) { choice=seats; best=rank; }
        };
        if (formation.order==1) for (auto p : possible) consider(Seats{p});
        else for (const auto& seats : together) consider(seats);

        if (!offers.empty()) {
            std::ranges::stable_sort(offers,std::greater{},&Offer::rank);
            const auto tuple=[&](const Offer& item){return std::span(item.positions).first(formation.order);};
            access.Begin(tuple(offers.front()));
            int labelled=0,measured=0,initial=0,winning=0;
            for (const auto& item : offers) {
                if (choice && item.rank<=best) break;
                const auto group=tuple(item);
                const auto price=[&](std::int64_t spread) {
                    auto result=item.rank;
                    if (spread>item.spread) std::get<6>(result)-=spread*spread-item.spread*item.spread;
                    return result;
                };
                ++labelled;
                bool tied=false;
                if (choice) {
                    // The spread only lowers element 6, so a worse prefix can never win.
                    const auto prefixOf=[](const Rank& rank) {
                        return std::tuple{std::get<0>(rank),std::get<1>(rank),std::get<2>(rank),
                            std::get<3>(rank),std::get<4>(rank),std::get<5>(rank)};
                    };
                    const auto here=prefixOf(item.rank),top=prefixOf(best);
                    if (here<top) continue;
                    tied=here==top;
                }
                auto trips=access.BoundTrips(group);
                if (choice && price(trips.Lower())<=best) continue;
                int abandon=std::numeric_limits<int>::max();
                if (tied) {
                    // Largest spread that can still outrank the current choice.
                    const std::int64_t headroom=std::get<6>(item.rank)+item.spread*item.spread-std::get<6>(best);
                    const bool tieWins=std::tuple{std::get<7>(item.rank),std::get<8>(item.rank)}
                        >std::tuple{std::get<7>(best),std::get<8>(best)};
                    const auto bound=headroom-(tieWins ? 0 : 1);
                    if (bound<0) continue;
                    int root=static_cast<int>(std::sqrt(static_cast<double>(bound)));
                    while (std::int64_t(root+1)*(root+1)<=bound) ++root;
                    while (std::int64_t(root)*root>bound) --root;
                    abandon=root;
                }
                const int actual=access.InlandTrips(group,trips,abandon);
                if (!measured++) initial=actual;
                const auto rank=price(actual);
                if (!choice || rank>best) { choice=item.positions; best=rank; winning=actual; }
            }
            if (audit.is_open()) {
                audit<<m<<'\t'<<offers.size()<<'\t'<<labelled<<'\t'<<measured<<'\t'<<initial<<'\t'<<winning;
                access.Report(audit);
                audit<<'\t'<<access.Objectives(std::span(*choice).first(formation.order)).widest
                    <<'\t'<<mineralRoom<<'\t'<<(common.empty() ? 0 : common[domain.Index(choice->front())])<<'\n';
            }
        }
        if (!choice) throw std::runtime_error("no connected buildable 6x6 core for player "+std::to_string(m+1)+
            ", eligible centers="+std::to_string(possible.size())+" required component="+std::to_string(assignment[m])+fixedNames);
        if (formation.order>1 && m+1<formation.members)
            access.Remember(std::span(*choice).first(formation.order));
        for (int k=0;k<formation.order;++k) {
            const int a=formation.Slot(m,k);
            const auto p=(*choice)[k];
            const auto i=domain.Index(p);
            ++used[piece[i]];
            bases[a]={p,settlement.slots[a].team,static_cast<int>(regions.label[i]),{},{}};
            for (int y=-2;y<=3;++y) for (int x=-2;x<=3;++x) plots.Take(a,p+Point{x,y});
        }
    }
    MatchTargets(settlement,bases,assignment,formation,domain.symmetry,belongs);
    for (int a=0;a<count;++a) for (auto q : bases[a].area) owner[domain.Index(q)]=a;
    // Grow all plots at the same rate. The first exhausted connected
    // catchment sets the common area. No smaller-area reroll is needed.
    int shared=minimum;
    if (!stages.empty()) {
        std::ofstream shelves;
        shelves.exceptions(std::ios::failbit|std::ios::badbit);
        shelves.open(stages/"starting-shelves.tsv");
        shelves<<"shelf\tregion\tx\ty\tlevel\tarea\tcenters\tassigned\n";
        std::vector<int> candidates(room.size());
        for (auto p : possible) ++candidates[piece[domain.Index(p)]];
        for (auto p : possible) {
            const auto i=domain.Index(p);
            const int id=piece[i];
            if (const int centers=std::exchange(candidates[id],0))
                shelves<<id<<'\t'<<regions.label[i]<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<floor[i]<<'\t'
                    <<room[id]<<'\t'<<centers<<'\t'<<used[id]<<'\n';
        }
    }
    int allotment=demand;
    for (int i=0;i<int(room.size());++i)
        if (used[i]) allotment=std::min(allotment,room[i]/used[i]);
    for (int a=0;a<count;++a) {
        allotment=std::min(allotment,disks[domain.Index(bases[a].center)]);
        for (int b=0;b<a;++b)
            allotment=std::min(allotment,PairedCapacity(bases[a].center-bases[b].center));
    }
    // Reserve a radial prefix before the general shelf allocation. If an
    // exterior lot later limits all plots, its smaller disk is a subset
    // of this prefix. No transferred or vacated cell can split a disk.
    const auto inner=DiskFringe(allotment);
    for (int a=0;a<count;++a) {
        auto& base=bases[a];
        for (auto d : inner) {
            const auto p=base.center+d;
            if (level(p)!=level(base.center) || hidden[domain.Index(p)] || plots.Owner(p)!=-1)
                throw std::logic_error("invalid starting disk allocation");
            plots.Take(a,p);
        }
        base.protectedSize=int(base.area.size());
        base.diskSquared=StartPlot::DiskSquared(allotment);
        shared=base.protectedSize;
    }
    if (shared>allotment) throw std::logic_error("starting disk exceeds plot area");
    while (shared<allotment) {
        bool full=true;
        for (int a=0;a<count;++a) {
            if (!plots.Extend(a)) { full=false; break; }
        }
        if (!full) break;
        ++shared;
    }
    for (int a=0;a<count;++a) plots.OrderDonor(a);
    // Only the order of provisional claims is needed to measure how
    // much useful exterior will survive a common prefix of this growth.
    // No object, changed tile or path exclusion has been written here.
    for (const auto& base : bases) objects.starts.push_back({base.center,base.group,{}});
    AccessCosts vacant;
    const int grown=shared;
    if (options.ore || options.technology) {
        vacant=PlayerDistances();
        std::vector<int> until(cells.size(),shared);
        for (const auto& base : bases) for (int i=0;i<shared;++i)
            until[domain.Index(base.area[i])]=i<base.protectedSize ? 0 : i;
        const auto plan=GrowthLimit(vacant,until,shared,options);
        shared=plan.exterior.empty() ? plan.limit : plots.MakeRoom(plan.exterior,plan.limit);
    }
    // A constrained fixed seat need not cap the other fixed plots.
    // Keep the common allocation and any automatic exterior reservation
    // intact. Grow only on unclaimed land with a complete clear disk.
    std::vector<int> sizes(count,shared);
    if (!fixedNames.empty() && shared==grown && shared<demand) {
        for (int a=0;a<count;++a) if (pinned[a]) {
            auto& base=bases[a];
            int limit=disks[domain.Index(base.center)];
            for (auto d:DiskFringe(limit)) {
                const int holder=plots.Owner(base.center+d);
                if (holder!=a) {
                    limit=std::min(limit,int(2*std::numbers::pi*Squared(d)));
                    break;
                }
            }
            while (sizes[a]<limit && (int(base.area.size())>sizes[a] || plots.Extend(a,false))) ++sizes[a];
        }
    }
    std::ofstream log;
    if (!stages.empty()) {
        log.exceptions(std::ios::failbit|std::ios::badbit);
        log.open(stages/"starting-areas.tsv");
        log<<"player\tx\ty\tlevel\tteam\tlayout\trequested\tarea\tregion\tisland\tshelf\ton-shelf\tlargest-shelf\tgrown\tmode\troll\tgoal-x\tgoal-y\tgroup\tconnectivity\tnearby\tclearance\ttransfers\tdisk-limit\tdisk-r2\tfixed\n";
    }
    for (int a=0;a<count;++a) {
        auto& b=bases[a];
        while (int(b.area.size())>sizes[a]) {
            owner[domain.Index(b.area.back())]=-1;
            b.area.pop_back();
        }
        const auto p=b.center;
        for (auto q : b.area) Reserve(q);
        std::ranges::sort(b.area);
        objects.starts[a].ground=std::move(b.area);
        log<<a<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<level(p)<<'\t'<<b.group<<'\t'<<int(settlement.mode)<<'\t'
            <<options.area<<'\t'<<sizes[a]<<'\t'<<b.region<<'\t'<<settlement.slots[a].island<<'\t'
            <<room[piece[domain.Index(p)]]<<'\t'<<used[piece[domain.Index(p)]]<<'\t'
            <<largest[settlement.slots[a].island]<<'\t'<<std::max(grown,sizes[a])<<'\t'
            <<settlement.Name()<<'\t'<<settlement.roll<<'\t'<<settlement.slots[a].target.x<<'\t'<<settlement.slots[a].target.y<<'\t'
            <<settlement.RequiredGroup(a)<<'\t'<<connectivity<<'\t'
            <<nearby[domain.Index(p)]<<'\t'<<clearance[domain.Index(p)]<<'\t'<<b.transfers<<'\t'
            <<disks[domain.Index(p)]<<'\t'<<StartPlot::DiskSquared(sizes[a])<<'\t'<<bool(pinned[a])<<'\n';
    }
    return vacant;
}

void PlayableMap::CheckStarts(const MapObjects& actual,std::span<const MapCell> decoded,
    std::span<const std::uint8_t> slopes) const
{
    if (layout) for (const auto& start : layout->starts) {
        const auto index=std::size_t(start.player-1);
        if (index>=actual.starts.size() || actual.starts[index].at!=start.sites.front())
            throw std::runtime_error(ObjectLabel(start)+": YRM waypoint mismatch for player "+std::to_string(start.player));
    }
    if (actual.starts!=objects.starts) throw std::runtime_error("YRM start assignment mismatch");
    if (actual.starts.empty() && hydrology.primary.empty() &&
        (!Connectivity::Main(hydrology.settlement.connectivity) || hydrology.regions.empty())) return;
    const auto regions=Walking(slopes).Components();
    const auto banks=BankNetwork::Survey(domain,hydrology,[&](Point p) {
        const auto i=domain.Index(p);
        return BoundarySurfaceCell{decoded[i].elevation,paving.wet.empty() ? 0 : paving.wet[i]};
    });
    const auto main=banks.Check(domain,regions.label,stages.empty() ? stages : stages/"mainland-access.tsv");
    if (actual.starts.empty()) return;
    const auto low=Lowest(regions,walkable);
    const auto mainland=RaisedMainland(domain,hydrology.settlement,regions,main,low,baseFloor,actual.starts);
    std::optional<std::size_t> automaticArea;
    std::map<int,std::size_t> required;
    std::map<std::size_t,int> distinct;
    std::set<Point> assigned;
    const auto& plan=hydrology.settlement;
    const PlayerOrbits formation(domain,int(actual.starts.size()));
    std::size_t player=0;
    for (const auto& base : actual.starts) {
        const auto p=base.at;
        const auto i=domain.Index(p);
        const auto region=regions.label[i];
        const int z=decoded[i].elevation;
        const auto error=[&](const char* text,Point q) { throw std::runtime_error(std::string(text)+
            " at ("+std::to_string(q.x)+","+std::to_string(q.y)+")"); };
        const auto& slot=plan.slots.at(player);
        const int group=plan.RequiredGroup(player);
        if (formation.order>1) {
            const auto first=actual.starts[player%formation.members].at;
            if (domain.symmetry.Plot(first,int(player)/formation.members)!=p ||
                z!=decoded[domain.Index(first)].elevation) error("asymmetric starting core",p);
        }
        if (slot.team!=base.team) error("incorrect player team",p);
        if (slot.island && !Covers(hydrology.primary.at(slot.island-1).rims,p)) error("start on wrong island",p);
        ++player;
        if (!slot.fixed && !automaticArea) automaticArea=base.ground.size();
        if (!region || (!slot.fixed && base.ground.size()!=*automaticArea) ||
            base.ground.size()<MapGenControls::MinimumStartingArea) error("unusable starting point",p);
        const bool crest=region!=mainland && z>=baseFloor+4 && low[region]>=z;
        if (slot.fixed) {
            const auto peers=std::ranges::count_if(actual.starts,[&](const auto& other){
                return regions.label[domain.Index(other.at)]==region;
            });
            // Ordinary relief may lower the minimum inside the same
            // plateau. Diagnose isolation against the base, not a bump.
            const bool isolated=2*std::size_t(peers)<=actual.starts.size() || (main && region!=main);
            const bool stranded=crest || (isolated && z>=baseFloor+4 && low[region]>baseFloor);
            if (stranded || isolated)
                std::cout<<"ADVISORY layout-access="<<(stranded ? "crest" : "start")<<" id="<<player
                    <<" x="<<p.x<<" y="<<p.y<<'\n';
        }
        if (!slot.fixed && group && main && region!=main) error("player disconnected from main banks",p);
        if (!slot.fixed && group && !required.try_emplace(group,region).second && required.at(group)!=region)
            error("required player link missing",p);
        if (slot.island && hydrology.independentCoasts) {
            const int link=plan.coasts.at(slot.island-1).link;
            if (!distinct.try_emplace(region,link).second && distinct.at(region)!=link)
                error("independent islands connected by a walkable crossing",p);
        }
        if (!slot.fixed && crest) error("no descent from starting crest",p);
        std::set<Point> remaining;
        for (auto q : base.ground) {
            const auto j=domain.Index(q);
            const auto& c=decoded[j];
            const bool buildable=startSurface[j]==StartSurface::Road
                ? rules.BuildableRoad(c.tile,c.subTile) && c.overlay==255
                : startSurface[j]==StartSurface::Flat && (!c.tile || rules.MaterialOf(c.tile)!=Cover::Clear) &&
                    rules.Surface(c.tile,c.subTile).BuildableGround();
            if (!assigned.insert(q).second || !buildable || c.slope || c.elevation!=z || !domain.InsideLocalSize(q,z))
                error("invalid buildable starting area",q);
            remaining.insert(q);
        }
        for (int y=-2;y<=3;++y) for (int x=-2;x<=3;++x) {
            const auto q=p+Point{x,y};
            const auto j=domain.Index(q);
            if (!remaining.contains(q) || !Visible(q,z) || regions.label[j]!=region ||
                ((base.ground.size()>=70 || (x>=0 && x<=1 && y>=0 && y<=1)) && decoded[j].overlay!=255))
                error("blocked starting core",q);
        }
        // Reconstruct the circle from the decoded waypoint and final
        // area, independently of the growth order and ownership cache.
        const int radius=int(std::sqrt(StartPlot::DiskSquared(int(base.ground.size()))));
        for (int y=-radius;y<=radius;++y) for (int x=-radius;x<=radius;++x) {
            const auto q=p+Point{x,y};
            if (!base.InDisk(q)) continue;
            if (!remaining.contains(q) || decoded[domain.Index(q)].overlay!=255 ||
                actual.terrain.contains(q) || !Visible(q,z) || regions.label[domain.Index(q)]!=region)
                error("blocked starting disk",q);
        }
        std::vector<Point> queue{p};
        remaining.erase(p);
        for (std::size_t j=0;j<queue.size();++j) for (Point d : Direction) {
            const auto q=queue[j]+d;
            if (remaining.erase(q)) queue.push_back(q);
        }
        if (!remaining.empty()) error("split starting area",*remaining.begin());
    }
}
}
