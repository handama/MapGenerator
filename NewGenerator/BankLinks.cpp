#include "BankLinks.h"
#include "GroundBridge.h"
#include "JunctionPlan.h"
#include "ContourEdit.h"

#include <bit>
#include <cmath>
#include <fstream>
#include <numeric>
#include <stdexcept>

namespace NewGenerator
{
static BankNetwork MainlandBanks(const MapDomain& map,std::span<const LakeIsland> islands,
    const std::function<BoundarySurfaceCell(Point)>& surface,BankNetwork::Coast coast,
    std::span<const Point> terminals)
{
    using Rows=BankNetwork::Rows;
    BankNetwork network;
    Rows floor;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        int first=lo;
        for (int x=lo;x<=hi;++x) {
            const auto cell=surface({x,y});
            if (!cell.waterOwner && map.InsideLocalSize({x,y},cell.level)) continue;
            if (first<x) floor.push_back({y,first,x});
            first=x+1;
        }
        if (first<=hi) floor.push_back({y,first,hi+1});
    }
    const int minimum=map.MainlandArea();
    std::vector<Rows> objectives;
    for (const auto& island : islands)
        objectives.push_back(RegionInterior({island.rim},map.Extent()));
    for (auto& part : RegionComponents(floor)) {
        const int area=RegionArea(map,part);
        // Size identifies an unmarked mainland. A planned home or a
        // relay serving another inhabited bank already has a reason to
        // be connected, even when its dry face is smaller.
        if (area<minimum && std::ranges::none_of(terminals,[&](Point p){return Covers(part,p);})) {
            // Native shore frames may move the dry edge into the first
            // row of water. Survey a crossing before those banks grow
            // into mainland. Never add the fringe to the actual bank.
            if (coast==BankNetwork::Coast::Actual || area*5<minimum) continue;
            std::set<Point> fringe;
            const auto count=[&](Point p) {
                if (!map.Contains(p)) return;
                const auto cell=surface(p);
                if (cell.waterOwner && map.InsideLocalSize(p,cell.level)) fringe.insert(p);
            };
            for (auto row:part) {
                count({row.first-1,row.y});
                count({row.past,row.y});
                for (int x=row.first;x<row.past;++x) {
                    count({x,row.y-1});
                    count({x,row.y+1});
                }
            }
            if (area+int(fringe.size())<minimum) continue;
        }
        // A registered lake objective is an isolated goal, not a shore
        // that must join the mainland. When it exceeds MainlandArea it
        // still sits beyond bridge reach and must not demand a crossing.
        const bool objective=std::ranges::any_of(objectives,[&](const Rows& spans) {
            int shared=0;
            for (auto row : part) for (auto other : spans) if (row.y==other.y) {
                const int lo=std::max(row.first,other.first),hi=std::min(row.past,other.past);
                if (hi>lo) shared+=hi-lo;
            }
            return 2*shared>=area;
        });
        if (objective) continue;
        network.land.push_back(std::move(part));
        network.group.push_back(1);
    }
    return network;
}

// Below the mainland threshold a river forces a link only when its
// cut would change the walking relation between corresponding homes.
// Certify the entire partition, including trips between distinct roles.
// If any bank or home is unaccounted for, keep the obligation.
static bool CarriesHomeOrder(const MapDomain& map,const WaterPlan& water,const BankNetwork& banks)
{
    const auto& homes=water.settlement.slots;
    const int order=map.symmetry.order;
    if (order<=2 || homes.empty() || homes.size()%order || banks.land.size()<2) return false;
    std::vector<int> at;
    for (const auto& home:homes) {
        const auto i=std::ranges::find_if(banks.land,[&](const auto& bank) {return Covers(bank,home.target);});
        if (i==banks.land.end()) return false;
        at.push_back(int(i-banks.land.begin()));
    }
    std::vector<int> peer(banks.land.size(),-1);
    const auto step=homes.size()/order;
    for (std::size_t i=0;i<at.size();++i) {
        const auto next=at[(i+step)%at.size()];
        auto& other=peer[at[i]];
        if (other>=0 && other!=next) return false;
        other=next;
    }
    // A cyclic shift is onto. With every bank represented, a single
    // image for each bank therefore implies a permutation of the banks.
    return std::ranges::find(peer,-1)==peer.end();
}

BankNetwork BankNetwork::Survey(const MapDomain& map,const WaterPlan& water,
    const std::function<BoundarySurfaceCell(Point)>& surface,Coast coast)
{
    BankNetwork network;
    if (!water.primary.empty()) {
        for (std::size_t i=0;i<water.primary.size();++i) {
            network.land.push_back(RegionInterior(water.primary[i].rims,map.Extent()));
            network.group.push_back(water.settlement.coasts.at(i).link);
        }
    } else if ((Connectivity::Main(water.settlement.connectivity) || water.NeedsBankLink(map)) && !water.regions.empty()) {
        std::vector<Point> terminals;
        if (Connectivity::Main(water.settlement.connectivity)) {
            for (const auto& seat:water.settlement.slots) terminals.push_back(seat.target);
            for (const auto& span:water.approaches) {
                terminals.push_back(span.a);
                terminals.push_back(span.b);
            }
        }
        auto banks=MainlandBanks(map,water.islands,surface,coast,terminals);
        if (!Connectivity::Main(water.settlement.connectivity) && CarriesHomeOrder(map,water,banks)) return {};
        return banks;
    }
    return network;
}

// Remove the coastal envelope from a geographic component. Large
// interiors separated by that erosion are vulnerable to a narrowing
// mouth. They are not separate islands: the walk graph decides which
// pairs are connected before the first curve edit.
std::vector<std::vector<Point>> BankNetwork::Interiors(const MapDomain& map) const
{
    std::vector<std::vector<Point>> result;
    if (land.empty()) return result;
    std::vector<int> depth(map.Extent()*map.Extent());
    for (const auto& part : land) {
        const auto each=[&](auto visit) {
            for (auto row : part) for (int x=row.first;x<row.past;++x) visit(Point{x,row.y});
        };
        each([&](Point p){depth[map.Index(p)]=-1;});
        std::vector<Point> queue;
        each([&](Point p){
            if (std::ranges::any_of(Direction,[&](Point d){
                return !map.Contains(p+d) || !depth[map.Index(p+d)];
            })) {
                depth[map.Index(p)]=1;
                queue.push_back(p);
            }
        });
        for (std::size_t i=0;i<queue.size();++i) for (auto d : Direction) {
            const auto p=queue[i]+d;
            if (!map.Contains(p)) continue;
            auto& value=depth[map.Index(p)];
            if (value!=-1) continue;
            value=depth[map.Index(queue[i])]+1;
            queue.push_back(p);
        }

        const auto first=result.size();
        for (const auto origin : queue) {
            if (depth[map.Index(origin)]<ShoreClearance) continue;
            std::vector<Point> core{origin};
            depth[map.Index(origin)]*=-1;
            for (std::size_t i=0;i<core.size();++i) for (auto d : Direction) {
                const auto next=core[i]+d;
                auto& value=depth[map.Index(next)];
                if (value<ShoreClearance) continue;
                value*=-1;
                core.push_back(next);
            }
            if (core.size()>=MinimumMainPlateauArea) result.push_back(std::move(core));
        }
        if (result.size()==first+1) result.pop_back();
        for (auto i=first;i<result.size();++i)
            std::ranges::sort(result[i],{},[&](Point p){return std::pair{depth[map.Index(p)],p};});
        each([&](Point p){depth[map.Index(p)]=0;});
    }
    return result;
}

std::vector<std::size_t> BankNetwork::Representatives(const MapDomain& map,std::span<const std::size_t> labels) const
{
    std::vector<std::size_t> representatives;
    for (const auto& rows : land) {
        std::map<std::size_t,int> sizes;
        for (auto row : rows) for (int x=row.first;x<row.past;++x) {
            const auto id=labels[map.Index({x,row.y})];
            if (id) ++sizes[id];
        }
        representatives.push_back(sizes.empty() ? 0 :
            std::ranges::max_element(sizes,{},[](auto entry){return entry.second;})->first);
    }
    return representatives;
}

std::size_t BankNetwork::Check(const MapDomain& map,std::span<const std::size_t> labels,
    const std::filesystem::path& report) const
{
    if (land.empty()) return 0;
    const auto ids=Representatives(map,labels);
    std::ofstream log;
    if (!report.empty()) {
        log.exceptions(std::ios::failbit|std::ios::badbit);
        log.open(report);
        log<<"bank\tlink\tarea\tx\ty\tcomponent\tflats\n";
    }
    std::map<int,std::size_t> required;
    std::map<std::size_t,int> independent;
    std::string fault;
    for (std::size_t k=0;k<land.size();++k) {
        const auto id=ids[k];
        int flats=0;
        Point at{};
        for (auto row : land[k]) for (int x=row.first;x<row.past;++x) {
            const auto region=labels[map.Index({x,row.y})];
            if (!region) continue;
            if (region==id && !flats++) at={x,row.y};
            if (!independent.try_emplace(region,group[k]).second && independent.at(region)!=group[k]
                && fault.empty())
                fault="walking route joined separate coasts at ("+std::to_string(x)+","+std::to_string(row.y)+")";
        }
        if (log.is_open()) log<<k+1<<'\t'<<group[k]<<'\t'<<RegionArea(map,land[k])<<'\t'<<at.x<<'\t'
            <<at.y<<'\t'<<id<<'\t'<<flats<<'\n';
        if ((!id || (!required.try_emplace(group[k],id).second && required.at(group[k])!=id)) && fault.empty())
            fault="missing mainland connection to bank "+std::to_string(k+1)+" at ("+
                std::to_string(at.x)+","+std::to_string(at.y)+")";
    }
    if (!fault.empty()) throw std::runtime_error(fault);
    return required.size()==1 ? required.begin()->second : 0;
}

namespace
{
using Labels=std::vector<int>;

// Carry the same dry setback used when the three deck lanes are bound.
constexpr int SingleWaterGap=BridgeSpan::MaximumWoodRows-1-2*BankApproach::Setback;

// The centre line is only a sufficient length test if both outer
// lanes can still shift by one full shoulder. The same shortfall
// determines both orbit membership and the size of the dry caps.
constexpr int LandingShortfall(int length)
{
    return std::max(0,length+2*BankApproach::HalfWidth-SingleWaterGap);
}

// One direct landing, or the complete symmetry orbit when shaping a
// new dry head. Candidate indices carry the original survey preference.
using LandingOrbit=std::vector<const BankApproach*>;
using LandingIds=std::vector<std::size_t>;
struct LandingForest {
    std::vector<LandingOrbit> options;
    LandingIds best;
    int rank=0;

    static int Join(Labels& partition,const BankApproach& s) {
        const int a=partition[s.from],b=partition[s.to];
        if (a==b) return 0;
        std::ranges::replace(partition,a,b);
        return 1;
    }
    int Join(Labels& partition,std::size_t id) const {
        int gain=0;
        for (auto s:options[id]) gain+=Join(partition,*s);
        return gain;
    }
    bool Useful(const Labels& partition,std::size_t id) const {
        return std::ranges::any_of(options[id],[&](auto s){return partition[s->from]!=partition[s->to];});
    }
    bool Conflict(std::size_t a,std::size_t b) const {
        // Keep exactly the head setback in survey order, even when
        // the more constrained bank is considered first.
        if (b<a) std::swap(a,b);
        for (auto s:options[a]) for (auto t:options[b])
            if (s->Overlaps(t->a,t->b,BankApproach::Apron)) return true;
        return false;
    }

    // The rank of the unrestricted graph is an upper bound. A forest
    // with disjoint approaches supplies a witness for the lower bound.
    // Most surveys close the gap in a single linear pass.
    void Solve(const Labels& partition,const LandingIds& live,LandingIds& fixed,int merged) {
        auto relaxed=partition,witness=partition;
        int upper=merged,lower=merged;
        LandingIds kept;
        for (auto i:live) {
            upper+=Join(relaxed,i);
            if (!Useful(witness,i) || std::ranges::any_of(kept,[&](auto j){return Conflict(j,i);})) continue;
            lower+=Join(witness,i);
            kept.push_back(i);
        }
        if (lower>rank) {
            rank=lower;
            best=fixed;
            best.insert(best.end(),kept.begin(),kept.end());
        }
        if (upper<=rank) return;

        // Branch on the component with the fewest remaining exits.
        // Every forest either has a first exit there, or leaves it
        // separate. The latter matters when not all banks can join.
        std::vector<LandingIds> exits(partition.size());
        for (auto i:live) for (auto s:options[i]) {
            const int a=partition[s->from],b=partition[s->to];
            if (a!=b) for (const int k:{a,b})
                if (exits[k].empty() || exits[k].back()!=i) exits[k].push_back(i);
        }
        const LandingIds* cut=nullptr;
        for (const auto& row:exits)
            if (!row.empty() && (!cut || row.size()<cut->size())) cut=&row;
        if (!cut) return;
        const auto incident=[&](std::size_t i){return std::ranges::binary_search(*cut,i);};
        LandingIds remaining;
        remaining.reserve(live.size());
        for (auto i:*cut) {
            auto next=partition;
            const int gain=Join(next,i);
            remaining.clear();
            for (auto j:live) {
                if (j<=i && incident(j)) continue;
                if (Useful(next,j) && !Conflict(i,j)) remaining.push_back(j);
            }
            fixed.push_back(i);
            Solve(next,remaining,fixed,merged+gain);
            fixed.pop_back();
            if (upper<=rank) return;
        }
        // Omitting this whole cut loses at least one possible merge.
        if (upper-1<=rank) return;
        remaining.clear();
        for (auto j:live) if (!incident(j)) remaining.push_back(j);
        Solve(partition,remaining,fixed,merged);
    }
};

struct CrossingForest {
    std::vector<BankApproach> sites;
    int exposed=0,totalSpan=0;
    CrossingForest(const Labels& link,std::span<const BankApproach> choices,
        std::span<const BankApproach> existing={},const MapSymmetry* action=nullptr) {
        using Axis=std::pair<Point,Point>;
        std::map<Axis,const BankApproach*> projected;
        if (action && action->Enabled() && action->Exact())
            for (const auto& c:choices) if (LandingShortfall(c.length)) projected.emplace(Axis{c.a,c.b},&c);
        Labels partition(link.size());
        std::iota(partition.begin(),partition.end(),0);
        for (const auto& site:existing) LandingForest::Join(partition,site);
        LandingForest plan;
        std::set<Axis> grouped;
        LandingIds live,fixed;
        for (const auto& site:choices) {
            if (link[site.from]!=link[site.to] || grouped.contains({site.a,site.b})) continue;
            if (std::ranges::any_of(existing,[&](const auto& prior){
                return prior.Overlaps(site.a,site.b,0);
            })) continue;
            LandingOrbit orbit{&site};
            if (!projected.empty() && LandingShortfall(site.length)) {
                bool complete=true;
                for (int k=1;k<action->order;++k) {
                    auto a=action->Map(site.a,k),b=action->Map(site.b,k);
                    if (b<a) std::swap(a,b);
                    if (a==site.a && b==site.b) break;
                    const auto it=projected.find({a,b});
                    const auto near=[&](const auto& c){return c.Overlaps(a,b,BankApproach::Apron);};
                    if (it==projected.end() || it->second->length!=site.length ||
                        link[it->second->from]!=link[it->second->to] ||
                        std::ranges::any_of(existing,near) ||
                        std::ranges::any_of(orbit,near,[](const auto* c)->const auto& {return *c;})) {
                        complete=false;
                        break;
                    }
                    orbit.push_back(it->second);
                }
                if (!complete) continue;
                for (const auto* s:orbit) grouped.emplace(s->a,s->b);
            }
            const auto i=plan.options.size();
            plan.options.push_back(std::move(orbit));
            if (plan.Useful(partition,i)) live.push_back(i);
        }
        plan.Solve(partition,live,fixed,0);
        std::ranges::sort(plan.best);
        for (auto i:plan.best) for (const auto* site:plan.options[i]) {
            sites.push_back(*site);
            exposed+=BankApproach::HalfWidth-site->slack;
            totalSpan+=site->length;
        }
    }
};

// Coasts, not bridges, are assigned to teams here. Every balanced partition
// is visited once. A link must have a real three-lane projection, including
// both dry approaches. A narrow range of usable axes is easy to lose to a
// moving bank, so prefer a forest with spare room before spatial tie breaks.
void AssignReachableTeams(WaterPlan& plan,std::span<const BankApproach> choices)
{
    auto& starts=plan.settlement;
    const int count=int(starts.coasts.size());
    Labels preferred(1);
    for (const auto& coast : starts.coasts) preferred.push_back(coast.link);
    auto best=preferred;
    CrossingForest forest(best,choices);
    if (plan.layout==WaterLayout::Archipelago && starts.connectivity<WaterPlan::FullConnectivity) {
        const int teams=MapGenControls::StartingTeamCount(starts.mode,count);
        if (!teams || count%teams) throw std::logic_error("unbalanced island team contract");
        const int groupSize=count/teams;
        const auto rank=[&](const Labels& assignment,const CrossingForest& tree) {
            int moved=0,distance=0;
            for (int i=1;i<=count;++i) for (int j=1;j<i;++j) {
                const bool same=assignment[i]==assignment[j];
                moved+=same!=(preferred[i]==preferred[j]);
                if (same) {
                    const auto d=plan.primary[i-1].center-plan.primary[j-1].center;
                    distance+=std::abs(d.x)+std::abs(d.y);
                }
            }
            return std::tuple{count-teams-int(tree.sites.size()),tree.exposed,moved,distance,tree.totalSpan};
        };
        auto score=rank(best,forest);
        if (std::get<0>(score) || std::get<1>(score)) {
            Labels trial(count+1);
            const auto assign=[&](const auto& self,unsigned remaining,int team)->void {
                if (!remaining) {
                    if (trial==preferred) return;
                    CrossingForest candidate(trial,choices);
                    const auto cost=rank(trial,candidate);
                    if (cost<score) {
                        score=cost;
                        best=trial;
                        forest=std::move(candidate);
                    }
                    return;
                }
                // Fix the lowest available index. Permuting the names of
                // the remaining teams cannot improve the crossing graph.
                const unsigned first=remaining&(~remaining+1u);
                for (auto group=remaining;group;group=(group-1)&remaining) {
                    if (!(group&first) || std::popcount(group)!=groupSize) continue;
                    for (int i=0;i<count;++i) if (group&(1u<<i)) trial[i+1]=team;
                    self(self,remaining^group,team+1);
                }
            };
            assign(assign,(1u<<count)-1,1);
        }
        for (int i=1;i<=count;++i) starts.coasts[i-1].team=starts.coasts[i-1].link=best[i];
        for (auto& player : starts.slots) player.team=best.at(player.island);
    }
    plan.approaches=std::move(forest.sites);
}
}

static std::span<const Contour> CurrentIslandRims(const MapDomain& map,const WaterPlan& plan,const PrimaryIsland& island)
{
    // A macro bend may move past the original coast by more than
    // the depth of a landing. Keep the original identity, but use
    // the current closed guide wherever that identity is unambiguous.
    std::span<const Contour> land=island.rims;
    if (map.symmetry.Enabled()) {
        const auto current=[&](const Contour& rim) {
            const auto ring=std::span(&rim,1);
            if (!rim.closed || !Covers(ring,island.center) || TwiceDirectedArea(rim.Edges())<=0) return false;
            if (std::ranges::any_of(plan.primary,[&](const auto& other) {
                return &other!=&island && Covers(ring,other.center);
            })) return false;
            land=ring;
            return true;
        };
        // Fixed sockets split a guide into open arcs. The region
        // still owns the closed boundary through those same sockets.
        if (!std::ranges::any_of(plan.shores,current))
            for (const auto& region : plan.regions) if (std::ranges::any_of(region.rims,current)) break;
    }
    return land;
}

CurveRegionValues IslandBankValues(const MapDomain& map,const WaterPlan& plan)
{
    std::vector<CurveRegionSource> sources;
    for (const auto& island : plan.primary) {
        sources.push_back({int(sources.size()+1),CurrentIslandRims(map,plan,island)});
    }
    return CurveRegionValues(map.Extent(),sources);
}

void CenterIslandCrossing(const MapSymmetry& action,Point& first,Point& last)
{
    if (action.transform!=MapSymmetry::Transform::Center) return;
    const bool across=first.y==last.y;
    if (std::abs(2*(across ? first.y : first.x)-action.sum)>1) return;
    auto& a=across ? first.x : first.y;
    auto& b=across ? last.x : last.y;
    if (2*a>=action.sum || 2*b<=action.sum) return;
    // Extend the shorter dry end. No wet row or side lane is dropped.
    const int offset=action.sum-a-b;
    if (offset<0) a+=offset;
    else b+=offset;
}

namespace
{
// The original coasts are in team-major order, optionally followed by
// one fixed hub. Relay islets instead inherit the action on the oriented
// crossing. When the action exchanges the ends, station order reverses.
struct BankAction {
    const WaterPlan& plan;
    int original,members,residential;
    BankAction(const WaterPlan& water,int order) : plan(water),
        original(int(std::ranges::count(water.primary,0,&PrimaryIsland::relayPeer))),
        members(original/order),residential(members*order) {}

    int operator()(int id,int k) const {
        if (id<=residential) return 1+(id-1+k*members)%residential;
        if (id<=original) return id;
        while (k-->0) id=plan.primary.at(id-1).relayPeer;
        return id;
    }
    bool Leg(int u,int v) const { return u>original || v>original; }
};

// Long water crossings are compared as engineering choices, independently
// of the maximum overlay length supported by the game.
int Overrun(int length,bool survey) {
    return std::max(0,length-(survey ? SingleWaterGap : BridgeSpan::MaximumWoodRows-1));
}
}

// A turn can exchange one teammate with an opponent even when it maps
// every island to a valid coast. Use the largest subgroup that preserves
// the required walking partition. Team labels themselves may permute.
// A shared hub stays in place and relays inherit their parent crossing.
int WaterPlan::BankOrder(const MapDomain& map) const
{
    const int order=map.symmetry.order;
    if (order<=1) return order;
    // A rotation between neighbouring player pads need not map a river
    // onto a river. Compare journeys under the actual channel rotation.
    // An axial reflection of tributaries does not rotate the players.
    if (primary.empty()) return map.symmetry.riverOrder && map.symmetry.riverAxis==Point{} ?
        map.symmetry.riverOrder : order;
    const BankAction peer(*this,order);
    const auto& coast=settlement.coasts;
    for (int step=1;step<order;++step) if (order%step==0) {
        bool valid=true;
        for (int a=1;a<=peer.original && valid;++a) for (int b=1;b<a;++b) {
            const auto together=[&](int u,int v){return coast.at(u-1).link==coast.at(v-1).link;};
            if (together(a,b)!=together(peer(a,step),peer(b,step))) {
                valid=false;
                break;
            }
        }
        if (valid) return order/step;
    }
    return 1;
}

std::vector<std::vector<std::size_t>> SelectIslandCrossings(const MapDomain& map,const WaterPlan& plan,
    std::span<const BankApproach> choices,const std::function<bool(std::size_t,std::size_t)>& conflict,
    const std::function<bool(std::span<const std::size_t>)>& connects,int existingDecks)
{
    auto action=map.symmetry;
    action.order=plan.BankOrder(map);
    const auto& coasts=plan.settlement.coasts;
    const BankAction peer(plan,action.order);
    const int count=int(coasts.size()),members=peer.members,residential=peer.residential;
    // Half-turn teams with several islands each also have two distinct
    // cross-team edges around the perimeter. Neither has to be a single
    // deck through the centre, which may already be occupied by water.
    // A shared landing on the perimeter has two different neighbours.
    // Unlike a central hub, it participates in the angular order. The
    // reflected pair of arms at that end and the exchanged deck at the
    // other end are separate orbits of the same coastal circuit.
    const bool belt=action.Reflection() && peer.original>residential &&
        std::ranges::all_of(std::span(plan.primary).first(peer.original),&PrimaryIsland::sound);
    const bool ring=action.Enabled() && peer.original>2 && (belt || (!action.Reflection() && peer.original==residential)) &&
        plan.settlement.connectivity>=WaterPlan::FullConnectivity;
    const bool survey=plan.approaches.empty();
    const int extras=plan.ExtraIslandDecks(map)-existingDecks;
    if (extras<0) return {};
    using Edge=std::pair<int,int>;
    const auto key=[](int a,int b)->Edge { return std::minmax(a,b); };
    std::set<Edge> neighbours;
    if (ring) {
        std::vector<int> order(peer.original);
        std::iota(order.begin(),order.end(),1);
        if (belt) std::ranges::sort(order,{},[&](int id) {
            const auto d=plan.primary[id-1].center-action.center;
            return std::atan2(d.y,d.x);
        });
        for (int j=0;j<peer.original;++j)
            neighbours.insert(key(order[j],order[(j+1)%peer.original]));
    }
    std::map<Edge,std::vector<std::size_t>> catalogue;
    // Cost the actual transverse alignment of both pairs of approaches.
    // A half-cell rotation can leave every individual bridge perfectly
    // symmetric yet miss the common intersection by several lanes.
    const auto roadHub=[&](const BankApproach& s)->const PrimaryIsland* {
        for (int i : {s.from,s.to}) if (plan.primary[i-1].roadHub) return &plan.primary[i-1];
        return nullptr;
    };
    std::vector<int> pressure(choices.size()),axisOffset(choices.size());
    for (std::size_t i=0;i<choices.size();++i) {
        const auto& s=choices[i];
        if (s.from==s.to || coasts[s.from-1].link!=coasts[s.to-1].link) continue;
        // Without common land the outer ring follows the original
        // angular order. Never skip a bank or span a foreign group.
        if (peer.Leg(s.from,s.to)) {
            // Intermediate land is part of a specific crossing. A nearby
            // foreign bank must not turn it into a new branching junction.
            const auto leg=std::ranges::find_if(plan.approaches,[&](const auto& a) {
                return key(a.from,a.to)==key(s.from,s.to);
            });
            if (leg==plan.approaches.end()) continue;
            // Separate the longitudinal dry setback from a sideways
            // jump. The same line can then continue through an islet.
            axisOffset[i]=leg->a.x==leg->b.x ?
                std::max(std::abs(s.a.x-leg->a.x),std::abs(s.b.x-leg->a.x)) :
                std::max(std::abs(s.a.y-leg->a.y),std::abs(s.b.y-leg->a.y));
        } else if (const auto* hub=roadHub(s)) {
            axisOffset[i]=s.a.x==s.b.x ? std::abs(s.a.x-hub->center.x) : std::abs(s.a.y-hub->center.y);
        } else if (ring) {
            if (!neighbours.contains(key(s.from,s.to))) continue;
            if (belt && s.from<=residential && s.to<=residential) {
                // The direct link closes the far gap. It must not cross
                // the inner sea or duplicate a landing at the shared end.
                const auto cape=plan.primary[peer.original-1].center-action.center;
                const auto middle=(s.a-action.center)+(s.b-action.center);
                if (cape.x*middle.x+cape.y*middle.y>=0 || Overrun(s.length,survey)) continue;
            }
            // Two mouths now share each residential island. Compare
            // clearance for the adjoining plots and the straight lead
            // of each trail. Negative slack records blocked leads at
            // the physical survey. Neither consideration vetoes a link.
            pressure[i]=CliffPortApproach*std::max(0,-s.slack);
            const int room=MapGenControls::StartingPlotGrowRadius(plan.startArea)+BankApproach::HalfWidth;
            for (const auto& slot : plan.settlement.slots) if (slot.island==s.from || slot.island==s.to) {
                const auto d=slot.target-(slot.island==s.from ? s.a : s.b);
                pressure[i]+=std::max(0,room-int(std::hypot(d.x,d.y)));
            }
        } else if (s.from<=residential && s.to<=residential &&
            (s.from-1)/members!=(s.to-1)/members &&
            (peer.original!=residential || action.order!=2 || peer(s.from,1)!=s.to)) continue;
        catalogue[key(s.from,s.to)].push_back(i);
    }
    const auto distance=[](Point p,Point q) {
        return std::max(std::abs(p.x-q.x),std::abs(p.y-q.y));
    };
    const auto overlap=[&](std::size_t i,std::size_t j) {
        const auto& a=choices[i];
        const auto& b=choices[j];
        // Once the actual mouths exist, they supersede the survey boxes.
        return conflict ? conflict(i,j) : a.Overlaps(b.a,b.b,0) || b.Overlaps(a.a,a.b,0);
    };
    // Each endpoint represents a role, independent of span direction
    // or bridge material. At first survey only a geometric trip is
    // available. Replace it with ground distances before commitment.
    using Access=std::array<std::vector<BankApproach::LaneCosts>,2>;
    std::vector<Access> routes;
    for (const auto& s : choices) {
        auto& route=routes.emplace_back(s.access);
        for (int end=0;end<2;++end) if (route[end].empty()) {
            const int id=end ? s.to : s.from;
            const auto measure=[&](Point start) {
                const auto d=start-(end ? s.b : s.a);
                const int distance=int(std::lround(std::hypot(d.x,d.y)));
                route[end].push_back({distance,distance,distance});
            };
            for (const auto& slot : plan.settlement.slots) if (slot.island==id) measure(slot.target);
            if (route[end].empty()) measure(plan.primary[id-1].center);
        }
    }
    // Ground bridges admit longitudinal movement only. Both ends of
    // a trip must use the same lane. Retain all equally short trips,
    // since their walking distances on either bank may differ.
    const auto shortest=[](const auto& left,const auto& right) {
        int best=std::numeric_limits<int>::max();
        for (int k=0;k<3;++k) best=std::min(best,left[k]+right[k]);
        return best;
    };
    const auto imbalance=[&](std::size_t i,std::size_t j,bool reversed) {
        const auto& a=routes[i];
        const auto& b=routes[j];
        int trip=0,approach=0;
        // Compare the same pair of player slots. A shorter deck can
        // compensate a longer approach but cannot excuse a missing one.
        for (std::size_t u=0;u<a[0].size();++u) for (std::size_t v=0;v<a[1].size();++v) {
            const auto& l=a[0][u];
            const auto& r=a[1][v];
            const auto& p=b[reversed].at(u);
            const auto& q=b[!reversed].at(v);
            const auto x=shortest(l,r),y=shortest(p,q);
            trip=std::max(trip,std::abs(x-y+choices[i].length-choices[j].length));
            int gap=std::numeric_limits<int>::max();
            for (int s=0;s<3;++s) if (l[s]+r[s]==x)
                for (int t=0;t<3;++t) if (p[t]+q[t]==y)
                    gap=std::min(gap,std::max(std::abs(l[s]-p[t]),std::abs(r[s]-q[t])));
            approach=std::max(approach,gap);
        }
        return std::pair{trip,approach};
    };
    struct Group {
        std::vector<std::size_t> sites;
        int error=0,slack=BankApproach::HalfWidth,length=0,drift=0,pressure=0;
        std::pair<int,int> travel{};
        bool highway=true;
        bool alternative=false,meetsHighway=false;
    };
    std::vector<Group> groups;
    for (const auto& [edge,sites] : catalogue) {
        // Generate each orbit only from its lowest numbered pair of
        // banks. Non-grid images are always measured from this one pair.
        bool representative=true;
        for (int k=1;k<action.order;++k)
            if (key(peer(edge.first,k),peer(edge.second,k))<edge) representative=false;
        if (!representative) continue;
        // A half-turn can exchange two off-centre decks on the very
        // same pair of islands. Index exact counterparts once. The
        // centre crossing remains an independent, single-deck orbit.
        std::map<std::pair<Point,Point>,std::size_t> opposite;
        if (extras>=2 && action.transform==MapSymmetry::Transform::Center)
            for (auto i : sites) opposite.emplace(std::pair{choices[i].a,choices[i].b},i);
        // At a common island an oblique bank may have only one dry
        // three-lane approach. Seat constrained images before a wider
        // neighbour can consume their only landing. All distances still
        // use the original pair, independent of this allocation order.
        std::vector<int> turns(action.order);
        std::iota(turns.begin(),turns.end(),0);
        if (!action.Exact()) std::ranges::stable_sort(turns.begin()+1,turns.end(),{},[&](int k) {
            const auto it=catalogue.find(key(peer(edge.first,k),peer(edge.second,k)));
            return it==catalogue.end() ? std::size_t{} : it->second.size();
        });
        // At a common shore the shortest seat in isolation can steal
        // the next spoke's only short seat. Price every candidate with
        // the smallest worst span still available to each adjacent role.
        // This lower bound depends on the two contact sets, not which
        // representative or turn happened to be enumerated first.
        std::map<std::size_t,int> bottleneck;
        if (survey && !action.Exact()) {
            std::set<Edge> roles;
            for (int k : turns) roles.insert(key(peer(edge.first,k),peer(edge.second,k)));
            for (auto e : roles) if (auto found=catalogue.find(e);found!=catalogue.end()) {
                for (auto j : found->second) {
                    int length=choices[j].length;
                    for (auto f : roles) if (e!=f) {
                        const auto others=catalogue.find(f);
                        if (others==catalogue.end()) continue;
                        int best=map.Extent();
                        for (auto t : others->second)
                            if (choices[t].length<best && !overlap(j,t)) best=choices[t].length;
                        length=std::max(length,best);
                    }
                    bottleneck[j]=Overrun(length,true);
                }
            }
        }
        // Projected decks share limited space on the central bank. Discard
        // a seat if any other role has no compatible mate left. Propagate
        // those removals before ranking, independently of enumeration order.
        std::map<Edge,std::vector<std::size_t>> domains;
        if (conflict && !action.Exact()) {
            for (int k : turns) {
                auto role=key(peer(edge.first,k),peer(edge.second,k));
                if (auto it=catalogue.find(role);it!=catalogue.end()) domains.emplace(role,it->second);
            }
            bool changed=true;
            while (changed) {
                changed=false;
                for (auto& [role,options] : domains)
                    changed|=std::erase_if(options,[&](auto j) {
                        for (const auto& [other,seats] : domains) if (other!=role &&
                            std::ranges::none_of(seats,[&](auto t){return !overlap(j,t);})) return true;
                        return false;
                    })!=0;
            }
        }
        for (auto i : domains.empty() ? sites : domains.at(edge)) {
            const auto& s=choices[i];
            Group group;
            group.alternative=s.elevated;
            std::vector<bool> reversed;
            int placed=0;
            for (;placed<action.order;++placed) {
                const int k=turns[placed];
                const int u=peer(s.from,k),v=peer(s.to,k);
                const auto pair=key(u,v);
                const auto list=catalogue.find(pair);
                if (list==catalogue.end()) break;
                const auto a=action.Map(s.a,k),b=action.Map(s.b,k);
                const auto rank=[&](std::size_t j) {
                    const auto& t=choices[j];
                    const auto p=u==t.from ? t.a : t.b,q=u==t.from ? t.b : t.a;
                    const int error=std::max(distance(a,p),distance(b,q));
                    const auto travel=imbalance(i,j,u!=t.from);
                    // Minimize the worst discrepancy. A nearly equal total
                    // must not hide a long detour on one side of the crossing.
                    const int worst=std::max({travel.first,travel.second,error});
                    const int over=Overrun(t.length,survey);
                    const int lower=bottleneck.empty() ? over : bottleneck.at(j);
                    return std::tuple{std::pair{lower,axisOffset[j]},std::max(over,worst),error,travel,pressure[j],-t.slack,t.length,j};
                };
                auto j=i;
                if (k && !opposite.empty() && distance(a,s.b)>1) {
                    const auto it=opposite.find({b,a});
                    if (it==opposite.end() || it->second<=i) break;
                    j=it->second;
                    if (choices[j].to!=u || s.elevated!=choices[j].elevated || overlap(i,j)) break;
                    group.alternative=true;
                } else if (pair!=edge) {
                    auto candidates=domains.empty() ? list->second : domains.at(pair);
                    std::ranges::sort(candidates,{},rank);
                    const auto found=std::ranges::find_if(candidates,[&](auto index) {
                        if (std::ranges::any_of(group.sites,[&](auto p){return overlap(p,index);})) return false;
                        for (int pos=placed+1;!domains.empty() && pos<action.order;++pos) {
                            const auto role=key(peer(s.from,turns[pos]),peer(s.to,turns[pos]));
                            if (role==edge || role==pair) continue;
                            if (!domains.contains(role) || std::ranges::none_of(domains.at(role),[&](auto t) {
                                return !overlap(index,t) && std::ranges::none_of(group.sites,[&](auto p){return overlap(p,t);});
                            })) return false;
                        }
                        return true;
                    });
                    if (found==candidates.end()) break;
                    j=*found;
                }
                const auto fit=rank(j);
                const auto& t=choices[j];
                if (k && pair==edge && i==j) {
                    // One straight deck counts once only when its two
                    // landings exchange. A half-cell centre can put the
                    // transverse axis exactly between two grid lines.
                    const auto shift=a-t.b;
                    if (u!=t.to || shift!=b-t.a || (shift!=Point{} &&
                        (action.Reflection() || !(action.sum&1) ||
                        (t.a.x==t.b.x ? shift.y!=0 : shift.x!=0) || std::get<2>(fit)>1))) break;
                    continue;
                }
                for (std::size_t p=0;p<group.sites.size();++p) {
                    const auto other=imbalance(group.sites[p],j,reversed[p]!=(u!=t.from));
                    group.travel.first=std::max(group.travel.first,other.first);
                    group.travel.second=std::max(group.travel.second,other.second);
                }
                reversed.push_back(u!=t.from);
                group.sites.push_back(j);
                group.highway&=t.highway;
                group.meetsHighway|=t.meetsHighway;
                group.error=std::max(group.error,std::get<2>(fit));
                group.pressure=std::max(group.pressure,pressure[j]);
                group.slack=std::min(group.slack,t.slack);
                group.length=std::max(group.length,t.length);
                if (peer.Leg(t.from,t.to) || roadHub(t)) group.drift=std::max(group.drift,axisOffset[j]);
                else if (!plan.approaches.empty()) {
                    int drift=map.Extent();
                    for (const auto& original : plan.approaches)
                        if (key(original.from,original.to)==pair)
                            drift=std::min(drift,distance(original.a,t.a)+distance(original.b,t.b));
                    group.drift=std::max(group.drift,drift);
                }
            }
            if (placed==action.order) groups.push_back(std::move(group));
        }
    }
    std::ranges::sort(groups,{},[&](const Group& g) {
        const auto& s=choices[g.sites.front()];
        // Join the members of each cohort before linking the cohorts.
        // Two individually invariant decks could otherwise force the
        // corresponding pair of team links to close an avoidable cycle.
        const bool between=(s.from-1)/members!=(s.to-1)/members;
        const int worst=std::max({g.travel.first,g.travel.second,g.error});
        const bool leg=peer.Leg(s.from,s.to);
        // A spare opening can move far along its own coast. Use the
        // same short-span and clear-arm cost as the physical survey
        // before measuring drift from any of the geometric openings.
        const int approach=plan.ExtraIslandDecks(map) && !survey ? g.length+4*std::max(0,-g.slack) : 0;
        const bool spoke=roadHub(s)!=nullptr;
        return std::tuple{!leg,!spoke,between,Overrun(g.length,survey),(leg || spoke) ? g.drift : approach,
            worst,g.travel,!g.highway,!g.meetsHighway,g.pressure,g.error,g.drift,-g.slack,g.length,g.sites.front()};
    });
    // Darts on the same island form a cyclic word in actual rim
    // order. A rotation preserves the word. A reflection reverses it.
    // Origins on a closed contour are arbitrary. A shared hub is a
    // fixed face, not one island per sector.
    const auto ordered=[&](std::span<const std::size_t> chosen) {
        if (chosen.size()<3) return true;
        std::map<int,std::vector<std::pair<int,int>>> ends;
        const auto add=[&](int id,Point at,int other) {
            const auto& rim=plan.primary[id-1].rims.front().Edges();
            const auto station=std::ranges::min_element(rim,{},[&](const auto& e) {
                const auto d=e.high-at;
                return d.x*d.x+d.y*d.y;
            });
            ends[id].emplace_back(int(station-rim.begin()),other);
        };
        for (auto i : chosen) {
            const auto& site=choices[i];
            add(site.from,site.a,site.to);
            add(site.to,site.b,site.from);
        }
        for (auto& [id,list] : ends) std::ranges::sort(list);
        for (const auto& [id,list] : ends) if (list.size()>2) {
            const auto& next=ends.at(peer(id,1));
            if (list.size()!=next.size()) return false;
            const int n=int(list.size()),dir=action.Reflection() ? -1 : 1;
            const int first=peer(list[0].second,1);
            // Repeated neighbours on a two-island strait have the
            // same label. Physical mouth order is bound by PassageOrder.
            int pivot=0;
            while (pivot<n && next[pivot].second!=first) ++pivot;
            if (pivot==n) return false;
            for (int k=1;k<n;++k) if (next[(pivot+dir*k+n)%n].second!=peer(list[k].second,1)) return false;
        }
        return true;
    };
    Labels parent(count+1);
    std::iota(parent.begin(),parent.end(),0);
    std::vector<std::vector<std::size_t>> selected;
    for (const auto& group : groups) {
        if (group.alternative) continue;
        auto trial=parent;
        const auto root=[&](int id){while (trial[id]!=id) id=trial[id]; return id;};
        bool allowed=true;
        for (auto i : group.sites) {
            const auto& s=choices[i];
            const int a=root(s.from),b=root(s.to);
            // A complete angular orbit has exactly one closing edge.
            // Keep that last crossing with its partners as one unit.
            const bool closing=ring && i==group.sites.back();
            if ((a==b && !closing) || std::ranges::any_of(selected,[&](const auto& prior) {
                return std::ranges::any_of(prior,[&](auto j){
                    const auto& t=choices[j];
                    return (ring && key(s.from,s.to)==key(t.from,t.to)) || overlap(i,j);
                });
            })) { allowed=false; break; }
            trial[a]=b;
        }
        if (!allowed) continue;
        auto combined=group.sites;
        for (const auto& other : selected) combined.insert(combined.end(),other.begin(),other.end());
        if (!ordered(combined) || (connects && !connects(combined))) continue;
        selected.push_back(group.sites);
        parent=std::move(trial);
    }
    // Without an orbit these are preferred physical seats. Existing
    // roads and shallows can already join some coasts. The walking
    // graph determines the remaining edges of the actual forest.
    if (!map.symmetry.Enabled()) return selected;
    std::map<int,int> roots;
    for (int id=1;id<=count;++id) {
        auto r=id;
        while (parent[r]!=r) r=parent[r];
        const auto [it,added]=roots.try_emplace(coasts[id-1].link,r);
        if (!added && it->second!=r && !existingDecks) {
            const auto p=plan.primary[id-1].center;
            throw std::runtime_error("no complete group of corresponding "+
                std::string(plan.approaches.empty() ? "bank approaches" : "bridge sites")+
                " for island "+std::to_string(id)+" at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
        }
    }
    if (!extras || selected.empty() || Overrun(choices[selected.front().front()].length,survey)) return selected;

    // Add a route only after the required component is complete. Compare
    // journeys between corresponding player targets, allowing a different
    // crossing for each pair. At confirmation the lane costs come from
    // the LocalSize walk graph. Never extend a cape or add a relay just
    // for a shortcut. Actual detour savings are checked on the full graph.
    const auto trip=[&](std::size_t i,std::size_t a,std::size_t b) {
        const auto reverse=choices[i].from!=1;
        return choices[i].length+shortest(routes[i][reverse][a],routes[i][!reverse][b]);
    };
    auto chosen=selected.front();
    const auto& home=routes[chosen.front()];
    const auto reverse=choices[chosen.front()].from!=1;
    while (int(chosen.size())<=extras) {
        using Rank=std::tuple<int,int,int,int,int>;
        std::vector<std::pair<Rank,const Group*>> offers;
        for (const auto& group : groups) {
            if (chosen.size()+group.sites.size()>std::size_t(extras+1) || Overrun(group.length,survey)) continue;
            if (survey && std::ranges::any_of(group.sites,[&](auto i) {
                return choices[i].shortfall!=std::array<int,2>{};
            })) continue;
            int gap=map.Extent();
            auto combined=chosen;
            for (auto i : group.sites) {
                const auto& s=choices[i];
                for (auto j : combined) {
                    const auto& t=choices[j];
                    gap=std::min(gap,BankApproach::Separation(s.a,s.b,t.a,t.b));
                }
                combined.push_back(i);
            }
            if (gap<=BankApproach::SameReachSpacing) continue;
            int saved=0;
            for (std::size_t a=0;a<home[reverse].size();++a) for (std::size_t b=0;b<home[!reverse].size();++b) {
                const auto cost=[&](auto i){return trip(i,a,b);};
                const int before=cost(*std::ranges::min_element(chosen,{},cost));
                const int after=cost(*std::ranges::min_element(group.sites,{},cost));
                saved+=std::max(0,before-after);
            }
            // Compare average journey improvement against the length
            // and the cost of a blocked approach. A remote long deck
            // should not win just by being a few cells farther away.
            const int trips=int(home[0].size()*home[1].size());
            const int cost=group.length+4*std::max(0,-group.slack);
            offers.emplace_back(Rank{saved-trips*cost,int(choices[group.sites.front()].elevated),gap,group.slack,-group.length},&group);
        }
        std::ranges::stable_sort(offers,std::greater<>{},[](const auto& offer){return offer.first;});
        const auto best=std::ranges::find_if(offers,[&](const auto& offer) {
            const auto& sites=offer.second->sites;
            if (std::ranges::any_of(sites,[&](auto i) {
                return std::ranges::any_of(chosen,[&](auto j){return overlap(i,j);});
            })) return false;
            auto combined=chosen;
            combined.insert(combined.end(),sites.begin(),sites.end());
            return ordered(combined) && (!connects || connects(combined));
        });
        if (best==offers.end()) break;
        selected.push_back(best->second->sites);
        chosen.insert(chosen.end(),selected.back().begin(),selected.back().end());
    }
    return selected;
}

namespace
{
using LandingGroup=std::vector<std::size_t>;

// Split an orbit as a unit before the relief survey. A relay needs two
// opposed dry aprons; the shoreline on each side needs its own open sea.
// These are new directed land rings. Native heads and paths are chosen
// against the resulting banks by the normal crossing and fixture stages.
bool DivideCrossings(const HeightField& map,WaterPlan& plan,const BankAction& peer,
    std::span<const BankApproach> axes,std::span<const std::size_t> group,
    const CurveRegionValues& wet,std::set<Point>& claimed)
{
    constexpr int radius=BankApproach::Apron+BankApproach::HalfWidth;
    constexpr int diameter=2*radius;
    constexpr int channel=ShoreClearance+1;
    int shortest=map.Extent(),longest=0;
    for (auto i : group) {
        shortest=std::min(shortest,axes[i].length);
        longest=std::max(longest,axes[i].length);
    }
    if (longest<=SingleWaterGap) return false;
    int count=(longest+diameter-1)/(SingleWaterGap+diameter);
    const auto fits=[&](int n){return shortest>=n*diameter+(n+1)*channel;};
    if (!fits(count)) return false;
    // An exchanged crossing may share a central island. Leave at
    // least two full shore clearances between successive islands.
    const bool exchanged=group.size()==1 && map.symmetry.Enabled();
    if (exchanged && !(count%2) && shortest>=(count+1)*diameter+(count+2)*2*ShoreClearance) ++count;

    const int first=int(plan.primary.size())+1;
    auto ocean=plan.regions.front();
    std::vector<std::pair<PrimaryIsland,int>> relays;
    std::vector<BankApproach> legs;
    std::set<Point> land;
    for (int g=0;g<int(group.size());++g) {
        const auto& axis=axes[group[g]];
        const auto u=axis.a.x==axis.b.x ? Point{0,1} : Point{1,0};
        const auto at=[&](int s){return axis.a+Point{u.x*s,u.y*s};};
        const int from=peer(axis.from,1),to=peer(axis.to,1);
        const auto next=std::ranges::find_if(group,[&](auto index) {
            const auto& b=axes[index];
            return std::minmax(b.from,b.to)==std::minmax(from,to);
        });
        if (next==group.end()) return false;
        const int other=int(next-group.begin());
        const bool reverse=axes[*next].from!=from;
        int prior=axis.from,start=0;
        for (int j=0;j<count;++j) {
            const int id=first+g*count+j;
            const int image=first+other*count+(reverse ? count-1-j : j);
            const int s=int(std::lround(double(j+1)*(axis.length+diameter)/(count+1)))-radius;
            const auto center=at(s);
            // A fixed middle station can use spare water on both
            // sides. Keep a rounded outline and the minimum channel.
            const int spare=(shortest-count*diameter)/(count+1)-channel;
            const int extent=radius+(id==image && exchanged ? std::min(spare,2*BankApproach::HalfWidth) : 0);
            // A shared relay can host a contested field as well as
            // the road. Size it across the crossing so the two landing
            // stations and the navigable gap retain their full depth.
            int across=extent;
            if (id==image && exchanged && plan.startArea>0) {
                const int desired=MapGenControls::StartingPlotGrowRadius(plan.startArea);
                const auto available=[&](int width) {
                    const auto v=Point{u.y,u.x};
                    for (int sign : {-1,1}) for (int t=-extent;t<=extent;++t) {
                        const auto q=at(s+t)+Point{v.x*sign*width,v.y*sign*width};
                        if (!map.InsideLocalSize(q,0) || wet[map.Index(q)]!=1 ||
                            land.contains(q) || claimed.contains(q)) return false;
                    }
                    return true;
                };
                while (across<desired && available(across+ShoreClearance+1)) ++across;
            }
            const int rx=u.x ? extent : across,ry=u.y ? extent : across;
            std::vector<RegionSpan> rows;
            for (int y=-ry;y<=ry;++y) {
                const double v=y/(ry+.5);
                const int w=int((rx+.5)*std::sqrt(1-v*v));
                rows.push_back({center.y+y,center.x-w,center.x+w+1});
            }
            const auto salt=CoordinateHash(center.x,center.y,0x524c4159u);
            std::vector<bool> fixed(map.Extent()*map.Extent());
            for (int t=-BankApproach::Apron;t<=BankApproach::Apron;++t) for (int lane=-1;lane<=1;++lane) {
                const auto p=at(s+t)+Point{u.y*lane,u.x*lane};
                if (!map.Contains(p)) return false;
                fixed[map.Index(p)]=true;
            }
            if (!ShapeIslandGuide(map,rows,center-Point{rx,ry},center+Point{rx+1,ry+1},salt,fixed)) return false;
            auto rims=OutlineRegionSpans(rows,true);
            if (rims.size()!=1 || !rims.front().closed || !MeasureMacroReaches(rims.front()).empty()) return false;
            const auto onLand=[&](Point p) {return land.contains(p) || claimed.contains(p);};
            // Every prospective shore has an independent water collar.
            // No retained river or previous islet may be covered.
            for (auto edge : rims.front().Edges()) for (int y=-ShoreClearance;y<=ShoreClearance;++y) {
                const int w=ShoreClearance-std::abs(y);
                for (int x=-w;x<=w;++x) {
                    const auto p=edge.high+Point{x,y};
                    if (!map.InsideLocalSize(p,0) || wet[map.Index(p)]!=1 || onLand(p)) return false;
                }
            }
            // The maximum chord of a rounded guide need not be the
            // maximum *three-lane* chord. Bind both mouths to their
            // actual dry rows after shaping, retaining both aprons.
            const auto dryEnd=[&](int dir) {
                int t=0;
                for (;t<=extent;++t) {
                    const auto p=at(s+dir*t);
                    const Point v{u.y,u.x};
                    if (!Covers(rows,p-v) || !Covers(rows,p) || !Covers(rows,p+v)) break;
                }
                return t-1;
            };
            const int left=dryEnd(-1),right=dryEnd(1);
            if (std::min(left,right)<BankApproach::Apron) return false;
            for (auto row : rows) for (int x=row.first;x<row.past;++x) {
                const Point p{x,row.y};
                if (!map.Contains(p) || wet[map.Index(p)]!=1 || onLand(p) ||
                    !Covers(ocean.seaBasins,p)) return false;
                land.insert(p);
            }
            const int area=RegionArea(map,rows);
            auto& shore=rims.front();
            shore.waterRegion=1;
            shore.heightStep=0;
            ocean.rims.push_back(shore);
            ocean.seaBasins.push_back(shore);
            // Symmetry identifies counterpart seats, not their owners.
            // Each chain inherits the walking group of its own two banks.
            const int link=plan.settlement.coasts.at(axis.from-1).link;
            relays.emplace_back(PrimaryIsland{center,0,area,area,std::move(rims),{},0,image},link);
            legs.push_back({at(start),at(s-left),prior,id,s-left-start,axis.slack});
            start=s+right;
            prior=id;
        }
        legs.push_back({at(start),axis.b,prior,axis.to,axis.length-start,axis.slack});
    }
    // Avoid dividing a channel across another selected crossing, even
    // if the axes themselves had enough space to pass the initial survey.
    for (auto p : land) for (std::size_t i=0;i<axes.size();++i)
        if (std::ranges::find(group,i)==group.end() && axes[i].Overlaps(p,p,0)) return false;
    if (!WaterBodyConnected(map,ocean)) return false;
    for (auto& [relay,link] : relays) {
        plan.settlement.coasts.push_back({relay.center,0,0,link});
        plan.primary.push_back(std::move(relay));
    }
    plan.regions.front()=std::move(ocean);
    plan.approaches.insert(plan.approaches.end(),legs.begin(),legs.end());
    claimed.merge(land);
    return true;
}

// A shortfall smaller than a useful new island belongs to the dry
// approaches. Derive two rounded landing noses on the original oriented
// axis. Reserve the three dry lanes through the macro edit. In particular,
// a coast close to a corner can move along either axis without a dog-leg.
static void ProjectLandings(std::span<BankApproach> sites,bool strait,
    std::map<int,std::vector<RegionSpan>>& additions,std::vector<Point>& fixed,int originalBanks=0)
{
    constexpr int apron=BankApproach::Apron;
    constexpr int shoulder=BankApproach::HalfWidth;
    const auto narrow=std::ranges::min_element(sites,{},&BankApproach::length);
    for (auto& axis : sites) {
        // Count both shoulders even if the centre line alone fits.
        // A later bank adjustment may otherwise take away an outer
        // lane before the physical three-row crossing can be selected.
        const int need=LandingShortfall(axis.length);
        int left=need/2,right=need-left;
        // A direct crossing or an interior leg between two relays can
        // reverse under symmetry. Neither end has priority for an odd row.
        if (originalBanks && (axis.from<=originalBanks)==(axis.to<=originalBanks)) left=right;
        // A turn can reverse the axis. Assign an odd row by the role
        // of the endpoint so every image keeps the same dry approach.
        if (originalBanks && axis.from>originalBanks && axis.to<=originalBanks) std::swap(left,right);
        if (strait && &axis==&*narrow && axis.length>4)
            left=right=(axis.length-3)/2;
        // An arterial may be one or two dry rows short at a tip even
        // when the bridge itself is short enough. Move the mouth into
        // the channel only where both shore clearances will remain.
        if (axis.shortfall[0] || axis.shortfall[1]) {
            const int a=std::max(left,axis.shortfall[0]),b=std::max(right,axis.shortfall[1]);
            if (axis.length-a-b>2*ShoreClearance) {
                left=a;
                right=b;
                axis.highway=true;
            }
        }
        if (!left && !right) continue;
        const Point u=axis.a.x==axis.b.x ? Point{0,1} : Point{1,0};
        const Point v{u.y,u.x};
        const auto nose=[&](int id,Point& tip,int shift) {
            const int sign=shift<0 ? -1 : 1;
            for (int j=-apron;j<=std::abs(shift);++j) {
                const auto p=tip+Point{u.x*sign*j,u.y*sign*j};
                const int rise=std::max(0,j+apron-std::abs(shift));
                const int width=shoulder+int(std::sqrt(apron*apron-rise*rise));
                auto& rows=additions[id];
                if (v.x) rows.push_back({p.y,p.x-width,p.x+width+1});
                else for (int lane=-width;lane<=width;++lane) rows.push_back({p.y+lane,p.x,p.x+1});
            }
            tip=tip+Point{u.x*shift,u.y*shift};
            const int lead=axis.highway ? BankApproach::ArmRows+BankApproach::Setback : apron;
            for (int j=0;j<=lead;++j) for (int lane=-1;lane<=1;++lane)
                fixed.push_back(tip+Point{v.x*lane-u.x*sign*j,v.y*lane-u.y*sign*j});
        };
        if (left) nose(axis.from,axis.a,left);
        if (right) nose(axis.to,axis.b,-right);
        axis.length-=left+right;
    }
}

static bool SmallLandingInlet(const Contour& rim,std::span<const Contour> caps)
{
    const auto area=TwiceDirectedArea(rim.Edges());
    return rim.closed && area<0 && -area<2*MinimumConnectedRegionArea &&
        std::ranges::any_of(rim.Edges(),[&](auto e){return Covers(caps,e.high);});
}

static void JoinLandings(const HeightField& map,WaterPlan& plan,std::map<int,std::vector<RegionSpan>>& additions)
{
    auto& sea=plan.regions.front();
    for (auto& [id,rows] : additions) {
        auto& island=plan.primary.at(id-1);
        const auto caps=OutlineRegionSpans(UnionRegionSpans(std::move(rows)),true);
        // The axis was measured on the current coast. An old outline
        // can leave a water gap behind a perfectly seated new landing.
        auto land=CombineRegionRims(CurrentIslandRims(map,plan,island),caps,RimOperation::Join);
        // A rounded shoulder can seal a shallow inlet. The same pocket
        // then appears as a hole in the bank and an isolated negative
        // rim in the sea. Compare both with the *outer* bank, before
        // requiring a single connected island. Never merge dry fragments.
        const auto inlet=[&](const Contour& rim,std::span<const Contour> bank) {
            if (!SmallLandingInlet(rim,caps)) return false;
            for (auto row:MapInterior(map,{rim})) for (int x=row.first;x<row.past;++x)
                if (!Covers(bank,{x,row.y})) return false;
            return true;
        };
        const auto outer=std::ranges::find_if(land,[](const Contour& rim){
            return rim.closed && TwiceDirectedArea(rim.Edges())>0;
        });
        if (outer==land.end() || std::ranges::any_of(land,[&](const Contour& rim) {
            return &rim!=&*outer && !inlet(rim,std::span(&*outer,1));
        })) throw std::runtime_error("disconnected landing on island "+std::to_string(id));
        if (outer!=land.begin()) std::iter_swap(land.begin(),outer);
        land.erase(land.begin()+1,land.end());
        island.rims=std::move(land);
        island.area=RegionArea(map,RegionInterior(island.rims,map.Extent()));
        const auto extend=[&](std::vector<Contour>& water) {
            water=CombineRegionRims(water,caps,RimOperation::Subtract,false);
            std::erase_if(water,[&](const Contour& rim){return inlet(rim,island.rims);});
        };
        extend(sea.rims);
        extend(sea.seaBasins);
    }
}

bool ExtendLandings(const HeightField& map,WaterPlan& plan)
{
    std::map<int,std::vector<RegionSpan>> additions;
    std::vector<Point> fixed;
    constexpr int shoulder=BankApproach::HalfWidth;
    // A close pair of opposite capes can leave the native two- or
    // three-cell throat with at most one shoulder of growth per bank.
    // Keep a separate full-width crossing and the same rounded aprons.
    // The later shallow survey still has to bind all four bank ports.
    const auto narrow=std::ranges::min_element(plan.approaches,{},&BankApproach::length);
    const bool strait=plan.ExtraIslandDecks(map) && plan.approaches.size()>1 &&
        map.symmetry.Reflection() && plan.regions.size()==1 && plan.regions.front().course.empty() &&
        !narrow->highway && narrow->slack==shoulder && narrow->length<=4+2*shoulder;
    ProjectLandings(plan.approaches,strait,additions,fixed);
    if (fixed.empty()) return false;
    JoinLandings(map,plan,additions);
    ShapeLandings(map,plan,fixed);
    return true;
}

std::vector<BankApproach> SurveyBankAxes(const HeightField& map,const CurveRegionValues& coast,
    const CurveRegionValues& wet,std::span<const Contour> rims,int highways,bool bothDirections)
{
    const auto source=[&](Point p) {
        if (!map.InsideLocalSize(p,0) || wet[map.Index(p)]) return 0;
        return coast[map.Index(p)];
    };
    std::vector<BankApproach> choices;
    const int reach=BankApproach::Apron;
    for (const auto& rim : rims) for (auto edge : rim.Edges()) {
        auto a=edge.high;
        const auto step=Direction[edge.outward];
        int from=source(a);
        if (!from || (!bothDirections && step.x+step.y<0)) continue;
        auto b=a+step;
        if (!map.Contains(b) || !wet[map.Index(b)]) continue;
        while (map.Contains(b) && wet[map.Index(b)]) b=b+step;
        if (!map.Contains(b)) continue;
        int to=source(b);
        if (!to || from==to) continue;
        {
            // A shoulder on one side of a three-lane span can end much
            // farther inland than the centre. Survey the full dry row.
            const auto side=Direction[(edge.outward+1)%4];
            const auto dry=[&](Point& p,Point inward,int id) {
                while (source(p)==id) {
                    if (source(p-side)==id && source(p+side)==id) return true;
                    p=p+inward;
                }
                return false;
            };
            if (!dry(a,Point{}-step,from) || !dry(b,step,to)) continue;
            if (step.x+step.y<0) {
                std::swap(a,b);
                std::swap(from,to);
            }
            CenterIslandCrossing(map.symmetry,a,b);
            if (source(a)!=from || source(b)!=to) continue;
        }
        const auto gap=b-a;
        BridgeSpan span{a,b,0,false,false};
        bool fits=true;
        for (int lane=-1;lane<=1 && fits;++lane) {
            // The two side lanes can reach the shore one or two rows
            // later. A full bank must remain beyond that displacement.
            for (int j=BridgeSpan::HeadDepth;j<=reach;++j)
                if (source(span.At(-j,lane))!=from || source(span.At(span.Length()+j,lane))!=to)
                    fits=false;
            for (int j=1;j<span.Length();++j) {
                const auto p=span.At(j,lane);
                if (!map.Contains(p)) { fits=false; break; }
                const int id=source(p);
                if (id && id!=from && id!=to) { fits=false; break; }
            }
        }
        if (!fits) continue;
        auto& site=choices.emplace_back(BankApproach{a,b,from,to,gap.x+gap.y});
        if (highways>=50) {
            const int depth=BankApproach::DryDepth(highways);
            for (int j=reach+1;j<=depth;++j) for (int lane=-1;lane<=1;++lane) {
                if (source(span.At(-j,lane))!=from)
                    site.shortfall[0]=std::max(site.shortfall[0],depth+1-j);
                if (source(span.At(span.Length()+j,lane))!=to)
                    site.shortfall[1]=std::max(site.shortfall[1],depth+1-j);
            }
            site.highway=!site.shortfall[0] && !site.shortfall[1];
        }
    }
    const auto seat=[](const BankApproach& item,int offset=0){
        const bool across=item.a.y==item.b.y;
        return std::tuple{item.from,item.to,across,(across ? item.a.y : item.a.x)+offset};
    };
    std::set<std::tuple<int,int,bool,int>> lanes;
    for (const auto& item : choices) lanes.insert(seat(item));
    for (auto& item : choices) for (int i=1;i<=BankApproach::HalfWidth;++i) {
        if (!lanes.contains(seat(item,-i)) || !lanes.contains(seat(item,i))) break;
        item.slack=i;
    }
    std::ranges::sort(choices,{},[](const auto& item){return std::tuple{Overrun(item.length,true)+BankApproach::HalfWidth-item.slack,
        !item.highway,-item.slack,item.length,item.a};});
    return choices;
}

void PlanRelayIslands(const HeightField& map,WaterPlan& plan,const CurveRegionValues& wet,
    std::span<const LandingGroup> groups)
{
    if (plan.approaches.empty() || plan.regions.empty()) return;
    const BankAction peer(plan,plan.BankOrder(map));
    const auto originalRims=plan.regions.front().rims.size();
    const auto axes=std::exchange(plan.approaches,{});
    std::set<Point> claimed;
    for (const auto& group : groups) {
        if (DivideCrossings(map,plan,peer,axes,group,wet,claimed)) continue;
        for (auto i : group) plan.approaches.push_back(axes[i]);
    }
    // A long crossing can mask the only perpendicular line of sight
    // between two more banks. Its new relay shores are also real banks.
    // Continue the forest from those shores, keeping all existing legs.
    if (!map.symmetry.Enabled() && !claimed.empty()) {
        Labels links(1);
        for (const auto& coast : plan.settlement.coasts) links.push_back(coast.link);
        const std::set<int> components(links.begin()+1,links.end());
        if (plan.approaches.size()+components.size()<plan.primary.size()) {
            const auto rims=std::span(plan.regions.front().rims).subspan(originalRims);
            const auto candidates=SurveyBankAxes(map,IslandBankValues(map,plan),DescribeWaterOwners(map,plan),rims,0,true);
            const CrossingForest branches(links,candidates,plan.approaches);
            auto occupied=plan.approaches;
            const auto start=occupied.size();
            occupied.insert(occupied.end(),branches.sites.begin(),branches.sites.end());
            for (auto i=start;i<occupied.size();++i) {
                if (!DivideCrossings(map,plan,peer,occupied,std::span(&i,1),wet,claimed))
                    plan.approaches.push_back(occupied[i]);
            }
        }
    }
    if (!ExtendLandings(map,plan) && !claimed.empty()) RebuildWaterGuides(map,plan);
    plan.target=plan.area;
}
}

static std::vector<BankApproach> MainlandAxes(const HeightField& map,const BankNetwork& banks,
    const CurveRegionValues& wet,std::span<const Contour> rims)
{
    std::vector<std::vector<Contour>> parts;
    std::vector<CurveRegionSource> sources;
    for (const auto& rows : banks.land) {
        parts.push_back(OutlineRegionSpans(rows,true));
        sources.push_back({int(sources.size()+1),parts.back()});
    }
    const CurveRegionValues coast(map.Extent(),sources);
    return SurveyBankAxes(map,coast,wet,rims,0,false);
}

void BankNetwork::CombineShortCrossings(const HeightField& map,const WaterPlan& water,const CurveRegionValues& wet)
{
    if (land.size()<2) return;
    std::vector<Contour> rims;
    for (const auto& region:water.regions)
        rims.insert(rims.end(),region.rims.begin(),region.rims.end());
    auto axes=MainlandAxes(map,*this,wet,rims);
    std::erase_if(axes,[](const BankApproach& site){return site.length>SingleWaterGap;});
    // Use all three lanes, dry approaches and mutually compatible heads.
    // The crossing survey will still choose the physical bridges later.
    CrossingForest forest(Labels(land.size()+1,1),axes);
    if (forest.sites.empty()) return;
    Labels groups(land.size()+1);
    std::iota(groups.begin(),groups.end(),0);
    for (const auto& site:forest.sites) {
        const auto from=groups[site.from],to=groups[site.to];
        std::ranges::replace(groups,from,to);
    }
    std::map<int,Rows> combined;
    for (std::size_t i=0;i<land.size();++i) {
        auto& rows=combined[groups[i+1]];
        rows.insert(rows.end(),land[i].begin(),land[i].end());
    }
    land.clear();
    for (auto& [id,rows]:combined) land.push_back(UnionRegionSpans(std::move(rows)));
    group.resize(land.size());
}

namespace
{
// An approach may round a dry shoulder and project by one full landing
// plus its return. Wider gaps need another pair of independent mouths.
constexpr int MainlandReach=SingleWaterGap+2*(2*BankApproach::Apron-BankApproach::HalfWidth);

// Sweep both axes from complete dry rows. Their intersections, including
// collinear overlap, are possible centres of a common landing. No local
// terrain, paths or native pieces are installed during this survey.
struct BankRelay {
    static constexpr int Radius=2*ShoreClearance;
    Point centre;
    BankApproach first,last;
};

// A single bend has two exposed banks. A straight axis can also carry
// several islands. Split the distance between the usable three-lane rows,
// not between the outermost cells of two circular caps. The station set is
// reflected with the axis. Only a crossing exchanged with itself needs
// an even number of islands when its midpoint falls between two cells.
static std::vector<int> RelayStations(int length,bool exchanged)
{
    constexpr int r=BankRelay::Radius-1,diameter=2*r;
    constexpr int step=diameter+SingleWaterGap;
    int count=(length+diameter-1)/step;
    if (exchanged && count%2 && length%2) ++count;
    if (!count || length<count*diameter+(count+1)*(2*ShoreClearance+1)) return {};
    std::vector<int> centres(count);
    for (int j=0;j*2<count;++j) {
        const int station=((j+1)*(length+diameter)+(count+1)/2)/(count+1)-r;
        centres[j]=station;
        centres[count-1-j]=length-station;
    }
    return centres;
}

static bool RelaySpace(const HeightField& map,const CurveRegionValues& wet,Point p)
{
    if (!map.InsideLocalSize(p,0)) return false;
    const int id=wet[map.Index(p)];
    if (!id) return false;
    constexpr int extent=BankRelay::Radius+ShoreClearance;
    for (int y=-extent;y<=extent;++y) for (int x=-extent;x<=extent;++x) {
        if (x*x+y*y>extent*extent) continue;
        const auto q=p+Point{x,y};
        if (!map.InsideLocalSize(q,0) || wet[map.Index(q)]!=id) return false;
    }
    return true;
}

// On a broken channel the evenly spaced centres can fall on two
// different promontories. Project all usable stations of the complete
// orbit in one pass. A leg may use the same rounded landing allowance
// as a direct crossing. The terminal gap counts on both banks.
static std::vector<int> FitRelayStations(int length,bool exchanged,const auto& available)
{
    constexpr int r=BankRelay::Radius-1,low=2*ShoreClearance+1;
    struct Cost {
        int stretch=0,count=0,squares=0;
        auto operator<=>(const Cost&) const = default;
        void Add(int gap) {
            const int extra=std::max(0,gap-SingleWaterGap);
            stretch+=extra*extra;
            squares+=gap*gap;
        }
    };
    struct State { Cost cost; int previous; };
    const int end=exchanged ? length/2 : length-r-low;
    if (end<r+low) return {};
    std::vector<std::optional<State>> best(end+1);
    std::optional<State> goal;
    for (int s=r+low;s<=end;++s) {
        std::optional<State> row;
        const auto include=[&](Cost cost,int previous,int gap) {
            if (gap<low || gap>MainlandReach) return;
            cost.Add(gap);
            ++cost.count;
            if (!row || cost<row->cost) row=State{cost,previous};
        };
        include({},-1,s-r);
        for (int i=std::max(r+low,s-2*r-MainlandReach);i<=s-2*r-low;++i)
            if (best[i]) include(best[i]->cost,i,s-2*r-i);
        if (!row || !available(s) || (exchanged && s*2!=length && !available(length-s))) continue;
        best[s]=row;
        auto total=row->cost;
        if (exchanged) {
            total.stretch*=2;
            total.squares*=2;
            total.count=2*total.count-int(s*2==length);
        }
        if (!exchanged || s*2!=length) {
            const int gap=length-(exchanged ? 2 : 1)*(s+r);
            if (gap<low || gap>MainlandReach) continue;
            total.Add(gap);
        }
        if (!goal || total<goal->cost) goal=State{total,s};
    }
    if (!goal) return {};
    std::vector<int> stations;
    for (int s=goal->previous;s>=0;s=best[s]->previous) stations.push_back(s);
    std::ranges::reverse(stations);
    if (exchanged) for (int i=int(stations.size())-1;i>=0;--i)
        if (stations[i]*2!=length) stations.push_back(length-stations[i]);
    return stations;
}

// Only components for which neither a single landing nor a shared turn
// exists need a multi-span crossing. Pay for every member of a symmetry
// orbit together. All pads and connections enter the original water plan.
static void JoinWideReaches(const HeightField& map,const CurveRegionValues& wet,
    std::span<const BankApproach> axes,Labels& groups,std::vector<BankApproach>& chosen,
    std::vector<Point>& centres)
{
    const auto& action=map.symmetry;
    using Axis=std::pair<Point,Point>;
    std::map<Axis,const BankApproach*> placed;
    for (const auto& a:axes) if (groups[a.from]!=groups[a.to]) placed[{a.a,a.b}]=&a;
    struct Family {
        struct Line { const BankApproach* axis; bool reversed; };
        std::vector<Line> lines;
        bool exchanged;
        std::vector<int> stations;
    };
    std::vector<Family> families;
    for (auto [key,c]:placed) {
        if (c->length<2*(BankRelay::Radius+2*ShoreClearance)) continue;
        const bool exchanged=action.Enabled() && action.order%2==0 &&
            action.Map(c->a,action.order/2)==c->b && action.Map(c->b,action.order/2)==c->a;
        Family f{{{c,false}},exchanged,RelayStations(c->length,exchanged)};
        bool complete=true;
        for (int k=1;k<action.order;++k) {
            auto a=action.Map(key.first,k),b=action.Map(key.second,k);
            const bool reversed=b<a;
            if (reversed) std::swap(a,b);
            if (Axis{a,b}==key && action.order%k==0) break;
            const auto it=placed.find({a,b});
            if (it==placed.end() || it->first<key || it->second->length!=c->length ||
                std::ranges::any_of(f.lines,[&](const auto& prior) {
                    return prior.axis->Overlaps(a,b,2*BankRelay::Radius+ShoreClearance);
                })) {complete=false;break;}
            f.lines.push_back({it->second,reversed});
        }
        if (complete) families.push_back(std::move(f));
    }
    const auto rank=[](const Family& f) {
        const auto& a=*f.lines.front().axis;
        return std::tuple{f.lines.size()*(1+std::max<std::size_t>(1,f.stations.size())),-a.slack,a.length,a.a};
    };
    std::ranges::sort(families,{},rank);
    std::map<Point,bool> clearance;
    for (auto& f:families) {
        if (std::ranges::all_of(f.lines,[&](const auto& line){
            return groups[line.axis->from]==groups[line.axis->to];
        })) continue;
        if (std::ranges::any_of(f.lines,[&](const auto& line) {
            constexpr int reach=BankRelay::Radius+ShoreClearance;
            return std::ranges::any_of(chosen,[&](const auto& other) {
                return other.Overlaps(line.axis->a,line.axis->b,reach);
            });
        })) continue;
        const int length=f.lines.front().axis->length;
        const auto available=[&](int s) {
            for (const auto& [axis,reversed]:f.lines) {
                const BridgeSpan span{axis->a,axis->b,0,false,false};
                const auto p=span.At(reversed ? length-s : s,0);
                auto [it,fresh]=clearance.try_emplace(p);
                if (fresh) it->second=RelaySpace(map,wet,p);
                if (!it->second) return false;
            }
            return true;
        };
        // Equal gaps give the minimum spread with no extra projection.
        // A tight bend can move that optimum off the usable part of the
        // axis. Determine the entire chain before adding any dry cells.
        if (f.stations.empty() || !std::ranges::all_of(f.stations,available))
            f.stations=FitRelayStations(length,f.exchanged,available);
        if (f.stations.empty()) continue;
        for (const auto& [c,reversed]:f.lines) {
            auto stations=f.stations;
            if (reversed) {
                for (auto& s:stations) s=length-s;
                std::ranges::reverse(stations);
            }
            const BridgeSpan span{c->a,c->b,0,false,false};
            int prior=c->from,start=0;
            const auto leg=[&](int end,int id) {
                chosen.push_back({span.At(start,0),span.At(end,0),prior,id,end-start,c->slack});
                prior=id;
            };
            constexpr int r=BankRelay::Radius-1;
            for (int s:stations) {
                centres.push_back(span.At(s,0));
                leg(s-r,int(groups.size()+centres.size()-1));
                start=s+r;
            }
            leg(c->length,c->to);
            const int a=groups[c->from],b=groups[c->to];
            std::ranges::replace(groups,a,b);
        }
    }
}

static std::vector<BankRelay> SurveyTurns(const HeightField& map,const BankNetwork& banks,
    Labels& groups,const CurveRegionValues& wet,std::span<const Contour> rims,std::span<const BankApproach> direct)
{
    using Relay=BankRelay;
    constexpr int radius=Relay::Radius;
    struct Arm { Point tip,dir; int bank,length; };
    std::map<Point,std::vector<Arm>> arrivals;
    const auto bankAt=[&](Point p){
        for (std::size_t i=0;i<banks.land.size();++i) if (Covers(banks.land[i],p)) return int(i+1);
        return 0;
    };
    const auto& action=map.symmetry;
    for (const auto& rim:rims) for (auto edge:rim.Edges()) {
        if (!edge.InMap(map)) continue;
        const auto dir=Direction[edge.outward],side=Direction[(edge.outward+1)%4];
        const int bank=bankAt(edge.high);
        if (!bank) continue;
        const auto& land=banks.land[bank-1];
        auto a=edge.high;
        while (Covers(land,a) && (!Covers(land,a-side) || !Covers(land,a+side))) a=a-dir;
        bool dry=true;
        for (auto p=a;dry;) {
            dry=Covers(land,p) && Covers(land,p-side) && Covers(land,p+side);
            if (p==a-Point{dir.x*BankApproach::Apron,dir.y*BankApproach::Apron}) break;
            p=p-dir;
        }
        if (!dry) continue;
        const int owner=wet[map.Index(edge.Low())];
        const auto delta=edge.high-a;
        for (int t=1+std::abs(delta.x)+std::abs(delta.y);t<=radius+MainlandReach;++t) {
            const auto p=a+Point{dir.x*t,dir.y*t};
            if (!map.InsideLocalSize(p,0) || wet[map.Index(p)]!=owner) break;
            if (t<radius+2*ShoreClearance+1) continue;
            arrivals[p].push_back({a,dir,bank,t-radius});
        }
    }
    std::vector<Relay> result;
    struct Turn { Point point; Arm a,b; };
    std::vector<Turn> choices;
    const auto axis=[&](Arm arm) {
        auto a=arm.tip,b=a+Point{arm.dir.x*arm.length,arm.dir.y*arm.length};
        int from=arm.bank,to=int(banks.land.size()+result.size()+1);
        if (b<a) {std::swap(a,b);std::swap(from,to);}
        return BankApproach{a,b,from,to,arm.length};
    };
    const auto conflicts=[&](const Turn& turn,const BankApproach& deck) {
        if (deck.Overlaps(turn.point,turn.point,radius+ShoreClearance)) return true;
        for (const auto& leg:{axis(turn.a),axis(turn.b)})
            if (deck.Overlaps(leg.a,leg.b,BankApproach::Apron)) return true;
        return false;
    };
    for (const auto& [p,arms]:arrivals) for (const auto& a:arms) for (const auto& b:arms) {
        if (a.bank>=b.bank || groups[a.bank]==groups[b.bank] || a.dir==b.dir) continue;
        const Turn turn{p,a,b};
        if (std::ranges::any_of(direct,[&](const auto& deck){return conflicts(turn,deck);})) continue;
        if (RelaySpace(map,wet,p)) choices.push_back(turn);
    }
    // A turn can have a fixed centre or rotate onto a distinct landing.
    // Pair the actual tips, not only the centres: on a concave bank two
    // different mouths may lead to the very same intermediate island.
    const auto overlap=[&](const Turn& c,const Turn& other) {
        const auto d=c.point-other.point;
        constexpr int spacing=2*radius+ShoreClearance;
        if (d.x*d.x+d.y*d.y<spacing*spacing || conflicts(c,axis(other.a)) || conflicts(c,axis(other.b)))
            return true;
        for (const auto& leg:{axis(c.a),axis(c.b)})
            if (leg.Overlaps(other.point,other.point,radius+ShoreClearance)) return true;
        return false;
    };
    using Signature=std::array<Point,3>;
    const auto image=[&](const Turn& c,int k) {
        auto a=action.Map(c.a.tip,k),b=action.Map(c.b.tip,k);
        if (b<a) std::swap(a,b);
        return Signature{action.Map(c.point,k),a,b};
    };
    std::map<Signature,const Turn*> byPlace;
    if (action.Enabled()) for (const auto& c:choices) byPlace.emplace(image(c,0),&c);
    using Family=std::vector<const Turn*>;
    std::vector<Family> families;
    for (const auto& c:choices) {
        Family group{&c};
        if (action.Enabled()) {
            const auto start=image(c,0);
            for (int k=1;k<action.order;++k) {
                const auto peer=image(c,k);
                if (peer==start && action.order%k==0) break;
                const auto it=byPlace.find(peer);
                if (peer<start || it==byPlace.end() ||
                    std::ranges::any_of(group,[&](auto prior){return overlap(*prior,*it->second);})) {
                    group.clear();
                    break;
                }
                group.push_back(it->second);
            }
        }
        if (!group.empty()) families.push_back(std::move(group));
    }
    // Protect the bank with the fewest partners before allocating the
    // easy pairs. Charge and reserve every member of a family at once.
    while (!families.empty()) {
        std::vector<std::set<int>> peers(groups.size());
        std::vector<int> room(groups.size());
        for (const auto& family:families) for (auto c:family) {
            const int u=groups[c->a.bank],v=groups[c->b.bank];
            peers[u].insert(v); peers[v].insert(u);
            ++room[u]; ++room[v];
        }
        const auto rank=[&](const Family& family) {
            const auto pressure=[&](int id) {
                const int g=groups[id];
                return std::pair{peers[g].size(),room[g]};
            };
            const auto& c=*family.front();
            auto tight=pressure(c.a.bank);
            for (auto t:family) tight=std::min({tight,pressure(t->a.bank),pressure(t->b.bank)});
            const int a=c.a.length,b=c.b.length;
            return std::tuple{tight,family.size(),Overrun(a,true)+Overrun(b,true),std::max(a,b),std::abs(a-b)};
        };
        const auto best=*std::ranges::min_element(families,{},rank);
        for (const auto* member:best) {
            result.push_back({member->point,axis(member->a),axis(member->b)});
            const int u=groups[member->a.bank],v=groups[member->b.bank];
            std::ranges::replace(groups,u,v);
        }
        std::erase_if(families,[&](const Family& family) {
            return std::ranges::all_of(family,[&](auto c){return groups[c->a.bank]==groups[c->b.bank];}) ||
                std::ranges::any_of(family,[&](auto c) {
                    return std::ranges::any_of(best,[&](auto placed){return overlap(*c,*placed);});
                });
        });
    }
    return result;
}
}

// A dry tip at the intersection of two frame edges can be visible
// in one image but too small to survive exterior-cap removal in the
// other. Keep the common shoulder of those existing tips. A missing
// tip is an open channel and does not authorize filling in a new one.
static void MatchFrameCaps(const HeightField& map,std::vector<Contour>& rims,std::vector<RegionSpan>& clearings)
{
    const auto& action=map.symmetry;
    if (!action.Enabled() || !action.Exact() || rims.empty()) return;
    const auto centre=action.center;
    std::array<Point,4> tips;
    for (int i=0;i<4;++i) {
        auto p=centre;
        while (map.Contains(p+Direction[i])) p=p+Direction[i];
        tips[i]=p;
    }
    const int room=PlayableBankRoom();
    std::vector<RegionSpan> added;
    std::set<Point> done;
    const auto wet=MapInterior(map,rims);
    for (auto tip:tips) {
        if (done.contains(tip) || Covers(wet,tip)) continue;
        std::vector<std::set<Point>> caps;
        bool small=false,large=false;
        for (int k=0;k<action.order;++k) {
            const auto next=action.Map(tip,k);
            done.insert(next);
            if (!map.Contains(next) || Covers(wet,next)) break;
            std::vector<Point> front{next};
            std::set<Point> cap{next};
            bool local=true;
            for (std::size_t j=0;local && j<front.size();++j) {
                for (auto d:Direction) {
                    const auto p=front[j]+d;
                    if (!map.Contains(p) || Covers(wet,p) || !cap.insert(p).second) continue;
                    const auto v=p-next;
                    if (std::max(std::abs(v.x),std::abs(v.y))>room) {local=false;break;}
                    front.push_back(p);
                }
            }
            if (!local) break;
            if (cap.size()>=MinimumConnectedRegionArea) large=true;
            else if (std::ranges::none_of(cap,[&](Point p){return map.InsideLocalSize(p,0);})) small=true;
            caps.push_back(std::move(cap));
        }
        if (!small || !large || int(caps.size())!=action.order) continue;
        for (const auto& cap:caps) for (auto p:cap) for (int k=1;k<action.order;++k) {
            const auto include=[&](Point q) {
                const auto at=action.Map(q,k);
                if (map.Contains(at) && Covers(wet,at)) added.push_back({at.y,at.x,at.x+1});
            };
            include(p);
            // The two physical diagonals can differ by one row.
            for (auto d:Direction) if (!map.Contains(p+d)) include(p+d);
        }
    }
    if (added.empty()) return;
    added=UnionRegionSpans(std::move(added));
    auto next=CombineRegionRims(rims,OutlineRegionSpans(added,true),RimOperation::Subtract,false);
    if (next.size()!=rims.size()) return;
    rims=std::move(next);
    clearings.insert(clearings.end(),added.begin(),added.end());
}

// A dry lip between a free basin and the physical frame can disappear
// at the playable boundary. On sides where the water never touched the
// frame, preserve one coast apron through all the corresponding turns.
// True open mouths are handled by the physical crossing survey below.
static void KeepFrameBanks(const HeightField& map,std::span<ContactPlanner::Face> faces,
    std::vector<RegionSpan>& clearings,bool connect)
{
    const auto& action=map.symmetry;
    if (!action.Exact()) return;
    const auto centre=action.center;
    const auto normal=[](int i){return Direction[i]+Direction[(i+1)%4];};
    const auto projection=[&](Point p,int i){
        const auto n=normal(i),d=p-centre;
        return n.x*d.x+n.y*d.y;
    };
    std::array<int,4> physical{},interior{};
    for (int i=0;i<4;++i) {
        const auto n=normal(i);
        for (int t=0;;++t) {
            const auto p=centre+Point{n.x*((t+1)/2),n.y*(t/2)};
            if (!map.Contains(p)) break;
            physical[i]=t;
            // A dry arm can become a shared cliff bank. On the upper
            // frame the raised side loses four projected rows. Preserve
            // the shore clearance on both walkable levels before relief.
            if (map.InsideLocalSize(p,0) && (!connect || map.InsideLocalSize(p,4)))
                interior[i]=t-ShoreClearance;
        }
    }
    // Freeze which side each mouth reaches before moving any of its
    // images. At a physical corner a bay can just graze the next side.
    std::vector<std::array<bool,4>> mouths(faces.size());
    for (std::size_t k=0;k<faces.size();++k) for (const auto& rim:faces[k].rims)
        for (auto e:rim.Edges()) if (!e.InMap(map))
            for (int i=0;i<4;++i) mouths[k][i]|=projection(e.Low(),i)>=physical[i];
    const auto shared=[&](int id,int side) {
        for (int k=1;k<action.order;++k) {
            id=faces[id].next;
            if (id<0 || id>=int(faces.size())) return true;
            const auto n=action.Map(centre+normal(side),k)-action.Map(centre,k);
            for (int j=0;j<4;++j) if (normal(j)==n && !mouths[id][j]) return false;
        }
        return true;
    };
    for (int id=0;id<int(faces.size());++id) {
        auto& face=faces[id];
        if (face.next==id) MatchFrameCaps(map,face.rims,clearings);
        // An island does not protect the outer bank against a pinch
        // at the playable perimeter. Only this circuit may be moved.
        const auto outer=[](const Contour& c){return TwiceDirectedArea(c.Edges())<0;};
        if (std::ranges::count_if(face.rims,outer)!=1) continue;
        auto& rim=*std::ranges::find_if(face.rims,outer);
        std::array<int,4> bounds=physical;
        bool changed=false;
        for (int i=0;i<4;++i) {
            const int reach=projection(std::ranges::max_element(rim.Edges(),{},
                [&](auto e){return projection(e.Low(),i);})->Low(),i);
            if (reach>=physical[i]) {
                if (shared(id,i)) continue;
                // Only clip an incidental turn of a common opening.
                // Independent mouths and long secondary shores stay open.
                const auto turns=[&](int side) {
                    return mouths[id][side] && shared(id,side) &&
                        std::ranges::all_of(rim.Edges(),[&](auto e) {
                            return projection(e.Low(),i)<physical[i] ||
                                projection(e.Low(),side)>=physical[side]-2*ShoreClearance;
                        });
                };
                if (!turns((i+1)%4) && !turns((i+3)%4)) continue;
            } else if (!connect) continue;
            int limit=interior[i];
            for (int k=1;k<action.order;++k) {
                const auto n=action.Map(centre+normal(i),k)-action.Map(centre,k);
                for (int j=0;j<4;++j) if (normal(j)==n) limit=std::min(limit,interior[j]);
            }
            if (reach>limit) {bounds[i]=limit; changed=true;}
        }
        if (!changed) continue;
        std::vector<RegionSpan> skirt;
        for (int y=1;y<map.Extent();++y) {
            const auto [a,b]=map.AxisRange(y);
            int lo=a,hi=b;
            for (int i=0;i<4;++i) {
                const auto n=normal(i);
                const int x=centre.x+n.x*(bounds[i]-n.y*(y-centre.y));
                if (n.x<0) lo=std::max(lo,x);
                else hi=std::min(hi,x);
            }
            if (lo>hi) skirt.push_back({y,a,b+1});
            else {
                if (a<lo) skirt.push_back({y,a,lo});
                if (hi<b) skirt.push_back({y,hi+1,b+1});
            }
        }
        // Keep every inner circuit and its dry-side contacts intact,
        // with room for the facing shoreline along each clipped plane.
        long long islands=0;
        bool clear=true;
        for (const auto& hole:face.rims) if (&hole!=&rim) {
            islands+=TwiceDirectedArea(hole.Edges());
            for (auto e:hole.Edges()) for (int i=0;i<4;++i)
                if (bounds[i]<physical[i] && projection(e.high,i)+2*ShoreClearance>bounds[i]) clear=false;
        }
        if (!clear) continue;
        const auto clip=OutlineRegionSpans(skirt,true);
        const std::vector<Contour> shore{rim};
        auto kept=CombineRegionRims(shore,clip,RimOperation::Subtract,false);
        if (kept.size()!=1 || -TwiceDirectedArea(kept.front().Edges())-islands<2*MinimumConnectedRegionArea) continue;
        const auto removed=CombineRegionRims(shore,clip,RimOperation::Intersect);
        const auto rows=MapInterior(map,removed);
        clearings.insert(clearings.end(),rows.begin(),rows.end());
        rim=std::move(kept.front());
    }
    clearings=UnionRegionSpans(std::move(clearings));
}

// Two shoulders around a bend can seal a pocket at the same bank.
// At least one edge must be new, and the entire perimeter must lie
// on that one bank or on its own extension.
static bool EnclosedByLanding(const Contour& rim,std::span<const Contour> noses,
    const BankNetwork& banks,const std::map<int,BankNetwork::Rows>& caps)
{
    if (!SmallLandingInlet(rim,noses)) return false;
    for (const auto& [id,rows]:caps) {
        if (id>int(banks.land.size())) continue;
        const auto& original=banks.land.at(id-1);
        const auto added=UnionRegionSpans(rows);
        bool extended=false;
        if (std::ranges::all_of(rim.Edges(),[&](auto e) {
            if (Covers(original,e.high)) return true;
            extended=true;
            return Covers(added,e.high);
        }) && extended) return true;
    }
    return false;
}

std::vector<BankApproach> PlanMainlandLandings(const HeightField& map,
    std::span<ContactPlanner::Face> faces,std::vector<RegionSpan>& clearings,std::span<const Point> homes,bool connect)
{
    KeepFrameBanks(map,faces,clearings,connect);
    if (!connect) return {};
    // A basin clipped by the playable frame can split a continent just
    // as effectively as a closed ring. Use the same physical three-lane
    // survey and rounded landings before the shore is shaped. Interior
    // pools with a single rim cannot disconnect the surrounding land.
    if (std::ranges::all_of(faces,[&](const auto& face) {
        return face.rims.size()==1 && std::ranges::all_of(face.rims.front().Edges(),
            [&](auto e) { return map.InsideLocalSize(e.high,0); });
    })) return {};
    std::vector<CurveRegionSource> bodies;
    std::vector<Contour> rims;
    for (const auto& face : faces) {
        bodies.push_back({int(bodies.size()+1),face.rims});
        rims.insert(rims.end(),face.rims.begin(),face.rims.end());
    }
    const CurveRegionValues wet(map.Extent(),bodies);
    const auto banks=MainlandBanks(map,{},[&](Point p) {
        return BoundarySurfaceCell{0,wet[map.Index(p)]};
    },BankNetwork::Coast::Movable,homes);
    if (banks.land.size()<2) return {};
    const auto axes=MainlandAxes(map,banks,wet,rims);
    std::vector<BankApproach> choices;
    for (const auto& site:axes) if (site.length<=MainlandReach) choices.push_back(site);
    CrossingForest forest(Labels(banks.land.size()+1,1),choices,{},&map.symmetry);
    std::map<int,std::vector<RegionSpan>> caps;
    std::vector<Point> fixed;
    std::vector<std::size_t> extra(faces.size()+1);
    // A pair of images may connect the same two banks. Count connected
    // components, not bridge sites, before assigning turns and relays.
    Labels groups(banks.land.size()+1);
    std::iota(groups.begin(),groups.end(),0);
    for (const auto& axis:forest.sites) {
        const int a=groups[axis.from],b=groups[axis.to];
        std::ranges::replace(groups,a,b);
    }
    if (std::any_of(groups.begin()+1,groups.end(),[&](int g){return g!=groups[1];})) {
        const auto turns=SurveyTurns(map,banks,groups,wet,rims,forest.sites);
        for (const auto& turn:turns) {
            forest.sites.push_back(turn.first);
            forest.sites.push_back(turn.last);
            fixed.push_back(turn.centre);
        }
        JoinWideReaches(map,wet,axes,groups,forest.sites,fixed);
        int relay=int(banks.land.size());
        for (auto p:fixed) {
            ++extra.at(wet[map.Index(p)]);
            ++relay;
            constexpr int r=BankRelay::Radius;
            for (int dy=-r;dy<=r;++dy) {
                const int width=int(std::sqrt(r*r-dy*dy));
                caps[relay].push_back({p.y+dy,p.x-width,p.x+width+1});
            }
        }
    }
    ProjectLandings(forest.sites,false,caps,fixed,map.symmetry.Enabled() ? int(banks.land.size()) : 0);
    // A direct span still needs dry approach room during relief
    // planning, even when the existing banks need no projection.
    if (fixed.empty()) return forest.sites;
    std::vector<RegionSpan> additions;
    for (const auto& [id,rows] : caps)
        additions.insert(additions.end(),rows.begin(),rows.end());
    const auto noses=OutlineRegionSpans(UnionRegionSpans(std::move(additions)),true);
    std::vector<std::vector<Contour>> adjusted;
    for (const auto& face : faces) {
        auto next=CombineRegionRims(face.rims,noses,RimOperation::Subtract,false);
        const auto expected=face.rims.size()+extra.at(adjusted.size()+1);
        if (next.size()>expected) std::erase_if(next,[&](const Contour& rim) {
            return EnclosedByLanding(rim,noses,banks,caps);
        });
        if (next.size()!=expected) return {};
        adjusted.push_back(std::move(next));
    }
    for (std::size_t i=0;i<faces.size();++i) faces[i].rims=std::move(adjusted[i]);
    for (const auto p : fixed) clearings.push_back({p.y,p.x,p.x+1});
    clearings=UnionRegionSpans(std::move(clearings));
    return forest.sites;
}

// Survey the full set of banks before any dry shoulder takes its place.
// Keep the original wet opening until the same projection used for road
// footprints has accounted for any water removed at the map frame.
std::vector<BankApproach> PlanMainlandLandings(const HeightField& map,
    std::span<WaterBody> bodies,std::vector<RegionSpan>& clearings)
{
    std::vector<ContactPlanner::Face> faces;
    for (const auto& body:bodies) faces.push_back({body.rims,-1});
    auto links=PlanMainlandLandings(map,faces,clearings,{});
    for (std::size_t i=0;i<bodies.size();++i) {
        auto& body=bodies[i];
        auto& next=faces[i].rims;
        if (std::ranges::any_of(body.openMouths,[&](const auto& entry) {
            return entry.second.state==WaterBody::Outlet::Free && !Covers(next,entry.first);
        })) {
            WaterPlan survey;
            survey.regions.push_back(std::move(body));
            const auto wet=DescribeWaterOwners(map,survey);
            const auto cut=CombineRegionRims(survey.regions.front().rims,next,RimOperation::Subtract);
            std::set<Point> removed;
            for (auto row:MapInterior(map,cut))
                for (int x=row.first;x<row.past;++x) removed.insert({x,row.y});
            ProjectWaterJoins(map,survey,wet,removed);
            body=std::move(survey.regions.front());
        }
        body.rims=std::move(next);
    }
    return links;
}

// A prospective seat has three lanes and two deep, dry aprons. It is
// measured from the directed coast before relief or highways can consume
// the last crossing. This reserves bridge geometry only. The final span
// and any walking route are still selected against the actual banks.
void WaterPlan::SurveyApproaches(const HeightField& map,int highways,const BankSurvey& trace)
{
    if (!settlement.JoinsIslands()) return;
    const auto wet=DescribeWaterOwners(map,*this);
    const auto choices=SurveyBankAxes(map,IslandBankValues(map,*this),wet,shores,highways,false);
    if (trace) trace(*this,choices);
    std::vector<LandingGroup> groups;
    if (map.symmetry.Enabled() || std::ranges::any_of(primary,&PrimaryIsland::roadHub)) {
        groups=SelectIslandCrossings(map,*this,choices);
        for (auto& group : groups) for (auto& i : group) {
            approaches.push_back(choices[i]);
            i=approaches.size()-1;
        }
    } else {
        AssignReachableTeams(*this,choices);
        for (std::size_t i=0;i<approaches.size();++i) groups.push_back({i});
    }
    PlanRelayIslands(map,*this,wet,groups);
}

bool BankApproach::Overlaps(Point first,Point last,int margin) const
{
    const int x=margin+(a.x==b.x ? HalfWidth : Apron);
    const int y=margin+(a.y==b.y ? HalfWidth : Apron);
    return first.x<=b.x+x && last.x>=a.x-x && first.y<=b.y+y && last.y>=a.y-y;
}
}
