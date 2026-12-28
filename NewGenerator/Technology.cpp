#include "Gameplay.h"
#include "StudioRandom.h"
#include "GameplaySymmetry.h"
#include "ResourceIslands.h"
#include "TerrainRules/ScenarioRules.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <numeric>
#include <optional>

namespace NewGenerator
{
namespace
{
constexpr int Unreachable=std::numeric_limits<int>::max()/2;
struct Site {
    int cost;
    std::uint32_t tie;
    std::size_t type;
    unsigned players;
    Point at,door;
    int island;
    bool lake=false;
    auto operator<=>(const Site&) const = default;
    unsigned Exclusive() const { return TechTypes[type].unique ? 1u<<type : 0; }
    // Four bits per count accommodate an entire eight-player island orbit.
    unsigned Kind() const { return 1u<<(4*type); }
    int Credit() const { return TechTypes[type].score*ScoreUnits/std::max(1,std::popcount(players)); }
};

std::optional<Point> FoundationImage(const MapDomain& map,const Site& site,int k)
{
    const auto& type=TechTypes[site.type];
    const auto q=map.symmetry.Foundation(site.at,type.width,type.height,k);
    if (!map.Contains(q)) return {};
    if (map.symmetry.Exact()) {
        // An axis exchange cannot map a mixed-parity foundation to
        // an integral anchor while keeping the art facing unchanged.
        const Point span{type.width-1,type.height-1};
        if (map.symmetry.Map(site.at,k)+map.symmetry.Map(site.at+span,k)!=q+q+span) return {};
    }
    return q;
}

bool SharedFoundation(const MapDomain& map,PlayerOrbits formation,const Site& site)
{
    for (int k=1;k<formation.order;++k)
        if (formation.Rotate(site.players,k)!=site.players || FoundationImage(map,site,k)!=site.at) return false;
    return true;
}

// Use identical native foundations and doors before and after mineral
// pricing. Only the cells occupied by the intervening grant can change.
struct TechnologyGround {
    const MapDomain& map;
    std::span<const MapCell> cells;
    std::span<const int> walkable,islands;
    std::vector<bool> clear,lake,maritime;

    TechnologyGround(const MapDomain& domain,std::span<const MapCell> surface,std::span<const int> walk,
        std::span<const int> ids,const WaterPlan& water,const std::set<int>& goals,
        const PlayableMap::AccessCosts& distance,bool lakesOnly,const auto& open)
        : map(domain),cells(surface),walkable(walk),islands(ids),clear(cells.size()),
          lake(water.islands.size()+1),maritime(lake.size(),true)
    {
        maritime[0]=false;
        for (int id=1;id<int(lake.size());++id) lake[id]=LakeHost(water,id)!=0;
        for (int y=1;y<map.Extent();++y) {
            const auto [lo,hi]=map.AxisRange(y);
            for (int x=lo;x<=hi;++x) {
                const Point p{x,y};
                const auto i=map.Index(p);
                if (lakesOnly && !lake[islands[i]]) continue;
                const int z=cells[i].elevation;
                // An island with even one land approach enters the same
                // door competition as the mainland. Its unreachable
                // upper pockets cannot be claimed as offshore bonuses.
                if (maritime[islands[i]] && IslandLanding(i,cells,walkable,distance,Unreachable))
                    maritime[islands[i]]=false;
                // A required landing can serve as the door, never as foundation.
                clear[i]=!goals.contains(int(i)) && map.InsideLocalSize(p,z) && open(p,z);
            }
        }
    }
    bool Fits(Point p,std::size_t i,const TechType& type) const {
        for (int x=0;x<type.width;++x) for (int y=0;y<type.height;++y) {
            const auto q=p+Point{x,y};
            if (!map.Contains(q)) return false;
            const auto j=map.Index(q);
            if (!clear[j] || cells[j].elevation!=cells[i].elevation || islands[j]!=islands[i]) return false;
        }
        return true;
    }
    bool Entry(Point q,std::size_t i) const {
        const int z=cells[i].elevation;
        if (!map.InsideLocalSize(q,z)) return false;
        const auto j=map.Index(q);
        // A traversable apron or road can be an entrance.
        return walkable[j]==z && !cells[j].slope && islands[j]==islands[i];
    }
    Site Neutral(std::span<const StartPlot> starts,Point p,Point q,std::size_t t,
        std::uint32_t key,int sought) const {
        const auto interest=IslandContenders(starts,TechTypes[t],p,map);
        const int cost=int(std::lround(12*interest.spread+std::abs(interest.nearest-sought)));
        const int id=islands[map.Index(p)];
        return {cost,key,t,interest.players,p,q,id,lake[id]};
    }
};
using Lot=std::vector<const Site*>;
using Team=std::vector<int>;

// Each shared objective has one set of contenders. A singleton must
// map to itself. A repeatable type can instead occupy a complete orbit
// of real foundations, e.g. on either side of a mirror axis.
bool Independent(const Site& a,const Site& b)
{
    const auto& u=TechTypes[a.type];
    const auto& v=TechTypes[b.type];
    return a.at.x+u.width+2<=b.at.x || b.at.x+v.width+2<=a.at.x ||
           a.at.y+u.height+2<=b.at.y || b.at.y+v.height+2<=a.at.y;
}

void SharedGroups(const TechnologyGround& ground,PlayerOrbits formation,const std::vector<Site>& pool,
    const auto& legal,std::array<int,TechTypes.size()>& placed,std::vector<Lot>& contests)
{
    if (pool.empty() || formation.Rotate(pool.front().players,1)!=pool.front().players) return;
    const auto& map=ground.map;
    std::map<std::pair<Point,std::size_t>,const Site*> lookup;
    if (formation.order>1 && formation.order<=MaxSharedBuildings)
        for (const auto& site : pool) if (!site.Exclusive()) lookup.emplace(std::pair{site.at,site.type},&site);

    // Retain independent positions for each shape, so closely spaced
    // variations of one foundation do not crowd out the next building.
    std::array<std::array<Lot,MaxSharedBuildings+1>,TechTypes.size()> selected;
    std::vector<Lot> orbits;
    for (const auto& site : pool) {
        const bool fixed=SharedFoundation(map,formation,site) ||
            (site.players==(1u<<(formation.order*formation.members))-1 &&
             SharedAxis(TechTypes[site.type].CentralOffset2(site.at,map.Width()+map.Height()),map.symmetry.transform));
        if (!fixed && (site.Exclusive() || lookup.empty())) continue;
        const int size=fixed ? 1 : formation.order;
        auto& taken=selected[site.type][size];
        if (int(taken.size())+size>MaxSharedBuildings) continue;
        Lot orbit{&site};
        for (int k=1;k<size;++k) {
            const auto q=FoundationImage(map,site,k);
            if (!q || *q<=site.at) break;
            const auto found=lookup.find({*q,site.type});
            if (found==lookup.end() || found->second->lake!=site.lake ||
                ground.cells[map.Index(*q)].elevation!=ground.cells[map.Index(site.at)].elevation ||
                std::ranges::any_of(orbit,[&](auto peer){return !Independent(*found->second,*peer);})) break;
            orbit.push_back(found->second);
        }
        if (int(orbit.size())!=size) continue;
        if (!map.symmetry.Exact() && size>1) {
            // Every member represents the first team's claim. Rounding
            // from any such member must reproduce the same orbit.
            bool complete=true;
            for (int j=1;j<size;++j) for (int k=1;k<size;++k)
                if (FoundationImage(map,*orbit[j],k)!=orbit[(j+k)%size]->at) complete=false;
            if (!complete) continue;
        }
        if (!std::ranges::all_of(orbit,[&](auto peer) {
            return std::ranges::all_of(taken,[&](auto other){return Independent(*peer,*other);}) && legal(*peer);
        })) continue;
        taken.insert(taken.end(),orbit.begin(),orbit.end());
        placed[site.type]+=size;
        orbits.push_back(std::move(orbit));
    }

    // One compact placement per multiset of types. The two-cell bypass
    // collar and unique-type rule apply across all its constituent orbits.
    std::map<unsigned,std::pair<int,Lot>> groups;
    Lot sites;
    bool central=false;
    std::vector<Point> offsets;
    const int sum=map.Width()+map.Height();
    const auto compose=[&](auto&& self,std::size_t begin,unsigned unique,unsigned kinds,int cost)->void {
        for (auto i=begin;i<orbits.size();++i) {
            const auto& orbit=orbits[i];
            const auto bit=orbit.front()->Exclusive();
            const auto count=sites.size();
            if ((unique&bit) || count+orbit.size()>MaxSharedBuildings) continue;
            if (std::ranges::any_of(orbit,[&](auto peer) {
                return std::ranges::any_of(sites,[&](auto other){return !Independent(*peer,*other);});
            })) continue;
            int price=cost;
            for (auto peer : orbit) {
                price+=peer->cost;
                if (central) offsets.push_back(TechTypes[peer->type].CentralOffset2(peer->at,sum));
                for (auto other : sites) {
                    const auto d=peer->at-other->at;
                    price+=std::max(std::abs(d.x),std::abs(d.y));
                }
                sites.push_back(peer);
            }
            const unsigned key=kinds+unsigned(orbit.size())*orbit.front()->Kind();
            if (!central || CentralCluster(offsets)) {
                auto& [best,group]=groups[key];
                if (group.empty() || price<best) { best=price; group=sites; }
            }
            if (sites.size()<MaxSharedBuildings) self(self,i+1,unique|bit,key,price);
            sites.resize(count);
            if (central) offsets.resize(count);
        }
    };
    compose(compose,0,0,0,0);
    if (formation.order>1 && pool.front().players==(1u<<(formation.order*formation.members))-1) {
        // Keep one candidate per quadrant and type. A single central
        // foundation would crowd out every nearby alternative of its kind.
        std::array<std::array<const Site*,4>,TechTypes.size()> corners{};
        for (const auto& site : pool) {
            const auto d=TechTypes[site.type].CentralOffset2(site.at,sum);
            if (std::max(std::abs(d.x),std::abs(d.y))>10) continue;
            auto& pick=corners[site.type][2*(d.y<0)+(d.x<0)];
            const auto rank=[&](const Site& candidate) {
                const auto v=TechTypes[candidate.type].CentralOffset2(candidate.at,sum);
                return std::abs(std::abs(v.x)-5)+std::abs(std::abs(v.y)-5);
            };
            if ((!pick || rank(site)<rank(*pick)) && legal(site)) pick=&site;
        }
        orbits.clear();
        for (auto& row : corners) for (auto site : row) if (site) {
            orbits.push_back({site});
            ++placed[site->type];
        }
        central=true;
        compose(compose,0,0,0,0);
    }
    for (auto& [key,group] : groups) contests.push_back(std::move(group.second));
}

// Price a single complete orbit. A lake centred on the action has
// just one physical objective. Separate islands each need their own
// native foundation, entrance and independent bypass. Round every image
// from its representative, never from the previous rounded image.
std::vector<Lot> OffshoreOrbits(const TechnologyGround& ground,PlayerOrbits formation,const WaterPlan& water,
    const std::vector<Site>& pool,const auto& legal)
{
    const auto& map=ground.map;
    using Key=std::pair<std::size_t,std::vector<unsigned>>;
    std::map<std::pair<Point,std::size_t>,const Site*> lookup;
    if (formation.order>1) for (const auto& site : pool) lookup.emplace(std::pair{site.at,site.type},&site);
    struct Offer {
        Lot sites;
        int worst=0,total=0;
        auto Rank() const {
            return std::tuple{!sites.front()->lake,worst,total,sites.front()->tie};
        }
    };
    const unsigned first=(1u<<formation.members)-1;
    std::map<Key,Offer> best;
    for (const auto& site : pool) {
        if (formation.order>1 && !(site.players&first)) continue;
        const auto& type=TechTypes[site.type];
        const auto& origin=water.islands[site.island-1];
        const int level=ground.cells[map.Index(site.at)].elevation;
        Offer group{{&site},site.cost,site.cost};
        const auto complete=[&] {
            if (formation.order>1 && SharedAxis(type.CentralOffset2(site.at,map.Width()+map.Height()),
                map.symmetry.transform)) return site.players==(1u<<(formation.order*formation.members))-1;
            for (int k=1;k<formation.order;++k) {
                const auto q=FoundationImage(map,site,k);
                if (!q) return false;
                const auto found=lookup.find({*q,site.type});
                if (found==lookup.end()) return false;
                const auto peer=found->second;
                if (peer->players!=formation.Rotate(site.players,k) || peer->lake!=site.lake ||
                    ground.cells[map.Index(*q)].elevation!=level ||
                    water.islands[peer->island-1].level!=origin.level) return false;
                if (std::ranges::find(group.sites,peer)!=group.sites.end()) continue;
                for (const auto other : group.sites) if (other->island==peer->island ||
                    (type.unique && (other->players&peer->players)) ||
                    !IndependentFoundations(other->at,peer->at,type.width,type.height)) return false;
                group.sites.push_back(peer);
                group.worst=std::max(group.worst,peer->cost);
                group.total+=peer->cost;
            }
            // In a shared claim several anchors can represent the first
            // team. All such readings must identify the same group.
            for (const auto other : group.sites) if (other!=&site && (other->players&first))
                for (int k=1;k<formation.order;++k) {
                    const auto q=FoundationImage(map,*other,k);
                    if (!q || !std::ranges::any_of(group.sites,[&](const Site* peer) {
                        return peer->at==*q && peer->players==formation.Rotate(other->players,k);
                    })) return false;
                }
            return formation.order%group.sites.size()==0;
        };
        if (!complete()) continue;
        Key key{site.type,{}};
        for (auto peer : group.sites) key.second.push_back(peer->players);
        std::ranges::sort(key.second);
        auto& winner=best[key];
        if (!winner.sites.empty() && winner.Rank()<=group.Rank()) continue;
        if (std::ranges::all_of(group.sites,[&](const Site* peer){return legal(*peer);}))
            winner=std::move(group);
    }
    std::vector<Lot> groups;
    for (auto& [key,offer] : best) if (!offer.sites.empty()) groups.push_back(std::move(offer.sites));
    std::ranges::sort(groups,{},[](const Lot& group) {
        int cost=0;
        unsigned owners=0;
        for (auto site : group) { cost+=site->cost; owners|=site->players; }
        return std::tuple{!group.front()->lake,-std::popcount(owners),-int(group.size()),cost,group.front()->tie};
    });
    return groups;
}

struct Grant {
    int cost=0;
    Lot jobs;
    void Add(const Grant& other) {
        cost+=other.cost;
        jobs.insert(jobs.end(),other.jobs.begin(),other.jobs.end());
    }
};

struct Account {
    int slots,credit;
    unsigned unique;
    auto operator<=>(const Account&) const = default;
};
using Options=std::map<Account,Grant>;

// A lot offers several alternative foundations. Different lots are
// disjoint, including their bypass collars, so the accounting problem
// contains no implicit terrain edits. Keep the cheapest way to achieve
// each exact score and remaining exclusive-type allowance.
Options Combinations(const std::vector<Lot>& plots)
{
    Options current{{{0,0,0},{}}};
    for (const auto& plot : plots) {
        auto next=current;
        for (const auto& [state,grant] : current) for (const auto site : plot) {
            const unsigned bit=site->Exclusive();
            if (bit&state.unique) continue;
            const Account key{state.slots+1,state.credit+site->Credit(),state.unique|bit};
            auto [it,added]=next.try_emplace(key);
            if (!added && it->second.cost<=grant.cost+site->cost) continue;
            auto& best=it->second;
            best=grant;
            best.cost+=site->cost;
            best.jobs.push_back(site);
        }
        current=std::move(next);
    }
    return current;
}

struct Budget {
    std::vector<Team> teams;
    std::vector<Options> players;
    int largest=1,bonus=0;

    // Each team receives the same physical quota. Charge a group one
    // slot for every building the team contests, then equalise individual
    // credit with private lots. Several teammates can share an island.
    std::optional<Grant> Match(const Lot& contest,int quota,int target) const {
        Grant result;
        std::array<Account,MapGenControls::MaximumPlayers> credit{};
        for (const auto site : contest) {
            result.jobs.push_back(site);
            result.cost+=site->cost;
            for (auto bits=site->players;bits;bits&=bits-1) {
                auto& account=credit[std::countr_zero(bits)];
                if (account.unique&site->Exclusive()) return {};
                account.unique|=site->Exclusive();
                account.credit+=site->Credit();
                ++account.slots;
            }
        }
        for (const auto& team : teams) {
            if (contest.size()>1 || (!contest.empty() && (contest.front()->island ||
                contest.front()->players==(1u<<players.size())-1))) {
                int open=quota;
                for (auto site : contest)
                    if (std::ranges::any_of(team,[&](int a){return site->players&(1u<<a);})) --open;
                if (open<0) return {};
                std::vector<std::optional<Grant>> choices(open+1);
                choices[0].emplace();
                for (int a : team) {
                    std::vector<std::optional<Grant>> next(open+1);
                    for (const auto& [state,offer] : players[a]) {
                        if (state.unique&credit[a].unique) continue;
                        if (state.credit+credit[a].credit!=target) continue;
                        for (int k=state.slots;k<=open;++k) if (const auto& prev=choices[k-state.slots]) {
                            auto& pick=next[k];
                            if (pick && pick->cost<=prev->cost+offer.cost) continue;
                            pick=*prev;
                            pick->Add(offer);
                        }
                    }
                    choices=std::move(next);
                }
                if (!choices.back()) return {};
                result.Add(*choices.back());
                continue;
            }
            const int ordinary=quota/int(team.size()),extra=quota%int(team.size());
            std::vector<std::optional<Grant>> counts(extra+1);
            counts[0].emplace();
            for (int a : team) {
                const Grant* choice[2]{};
                for (const auto& [state,offer] : players[a]) {
                    const int plus=state.slots+credit[a].slots-ordinary;
                    if (plus<0 || plus>int(extra>0)) continue;
                    if (state.unique&credit[a].unique) continue;
                    if (state.credit+credit[a].credit!=target) continue;
                    if (!choice[plus] || offer.cost<choice[plus]->cost) choice[plus]=&offer;
                }
                if (!choice[0] && !choice[1]) return {};
                for (int n=extra;n>=0;--n) {
                    std::optional<Grant> best;
                    for (int i=0;i<=std::min(n,1);++i) if (counts[n-i] && choice[i] &&
                        (!best || best->cost>counts[n-i]->cost+choice[i]->cost)) {
                        best=counts[n-i];
                        best->Add(*choice[i]);
                    }
                    counts[n]=std::move(best);
                }
            }
            if (!counts.back()) return {};
            result.Add(*counts.back());
        }
        return result;
    }

    Grant Allocate(const std::vector<Lot>& contests,std::uint32_t salt,const auto& permits) const {
        const bool preferShared=salt%3!=0;
        const int desired=1+int(salt%MaxSharedBuildings);
        using Preference=std::tuple<int,bool,bool,int,std::uint32_t>;
        std::map<Preference,std::vector<const Lot*>,std::greater<>> preferences;
        for (const auto& contest : contests) {
            const bool offshore=!contest.empty() && contest.front()->island;
            bool lake=false;
            unsigned interested=0,kinds=0;
            for (auto site : contest) {
                interested|=site->players;
                lake|=site->lake;
                kinds+=site->Kind();
            }
            const int competitors=offshore ? int(std::ranges::count_if(teams,[&](const Team& group) {
                return std::ranges::any_of(group,[&](int a){return interested&(1u<<a);});
            })) : 0;
            // Draw distinct compositions independently of their score.
            // Otherwise same-score types always lose to the cheaper site.
            const int size=int(contest.size());
            const int fit=offshore ? 0 : -std::abs(size-desired);
            const auto variety=CoordinateHash(int(kinds),size,salt);
            preferences[{competitors,lake,(!contest.empty())==preferShared,fit,variety}].push_back(&contest);
        }
        // Compare all claimants for the same composition before measuring
        // routes. Only complete, equal-credit grants need a joint walk test.
        struct Bid { std::tuple<bool,int,std::uint32_t,int> rank; Grant grant; };
        for (const auto& [preference,groups] : preferences) {
            std::vector<Bid> bids;
            for (const auto* group : groups) {
                const bool offshore=!group->empty() && group->front()->island;
                const int size=int(group->size());
                int bonusCredit=0;
                for (auto site : *group) if (site->players&1u) bonusCredit+=site->Credit();
                std::set<int> targets;
                for (const auto& [s,grant] : players.front())
                    if (s.credit+bonusCredit) targets.insert(s.credit+bonusCredit);
                // A cluster normally replaces one slot. Some score splits
                // need all the original private lots for the other players.
                const int extra=offshore ? 1 : size>1 ? size : 0;
                const int limit=largest+bonus+extra;
                for (int quota=std::max(largest,offshore ? 0 : size);quota<=limit;++quota) {
                    for (auto score : targets) if (auto offer=Match(*group,quota,score)) {
                        const auto rank=std::tuple{!extra || quota<limit,quota,CoordinateHash(score,quota,salt),-offer->cost};
                        bids.push_back({rank,std::move(*offer)});
                    }
                }
            }
            std::ranges::stable_sort(bids,std::greater<>{},&Bid::rank);
            for (auto& bid : bids) if (permits(bid.grant)) return std::move(bid.grant);
        }
        return {};
    }
};

// Compare actual routes to one entrance, with all proposed obstacles
// excluded together. A trace, when requested, is only a cache key.
int DoorSpread(LocalWalkGraph& graph,std::span<const StartPlot> starts,unsigned players,
    Point door,std::span<const int> blocked,std::set<int>* dependency=nullptr)
{
    int first=Unreachable,last=0;
    std::vector<int> trace;
    for (std::size_t a=0;a<starts.size();++a) if (players&(1u<<a)) {
        const int cost=graph.Distance(std::array{starts[a].at},std::array{door},-1,blocked,
            dependency ? &trace : nullptr);
        if (cost<0) return Unreachable;
        first=std::min(first,cost);
        last=std::max(last,cost);
        if (dependency) dependency->insert(trace.begin(),trace.end());
    }
    return last-first;
}
}

bool PlayableMap::KeepsApproaches(LocalWalkGraph& graph,std::span<const Point> removed,
    std::set<int>* dependency) const
{
    // During a removal-only phase the old optimum cannot become shorter.
    // If it is touched, measure all alternatives on the actual graph.
    // No path cell is reserved and a different route is equally valid.
    if (dependency && !dependency->empty() && std::ranges::none_of(removed,[&](Point p) {
        return dependency->contains(graph.Index(p));
    })) return true;
    std::vector<int> blocked;
    if (std::ranges::any_of(removed,[&](Point p){return space.floorGoals.contains(graph.Index(p));})) return false;
    std::set<int> evidence;
    if (dependency) evidence=space.floorGoals;
    // Global connectivity can survive a blocked outer bypass via the
    // centre. Preserve each live crossing in its own window. A trace is
    // only a cache dependency: a touched crossing may switch routes.
    for (const auto& window : fixed.walkWindows) {
        if (blocked.empty()) for (auto p : removed) blocked.push_back(graph.Index(p));
        std::vector<int> trace;
        if (!window.Trace(graph,trace,blocked)) {
            if (window.Trace(graph,trace)) return false;
            continue;
        }
        if (dependency) evidence.insert(trace.begin(),trace.end());
    }
    for (int level=4;level<4*domain.symmetry.descentLevels;level+=4) {
        if (blocked.empty()) for (auto p : removed) blocked.push_back(graph.Index(p));
        std::vector<int> trace;
        if (!graph.TerraceCircuit(level,trace,preGradeFloor,blocked)) return false;
        if (dependency) evidence.insert(trace.begin(),trace.end());
    }
    for (const auto& t : paving.transfers) {
        if (blocked.empty()) for (auto p : removed) blocked.push_back(graph.Index(p));
        std::vector<int> trace;
        if (t.Length(graph,blocked,dependency ? &trace : nullptr,preGradeFloor)<0) return false;
        if (dependency) evidence.insert(trace.begin(),trace.end());
    }
    for (const auto& f : facilities) if (!f.island && std::popcount(f.players)>1) {
        if (blocked.empty()) for (auto p : removed) blocked.push_back(graph.Index(p));
        if (DoorSpread(graph,objects.starts,f.players,f.door,blocked,dependency ? &evidence : nullptr)
            >SharedRouteTolerance) return false;
    }
    // A shared mineral bank is reached through any of its cells. Use
    // the first arrival from each neighbouring team, including teammates.
    for (const auto& bank : publicBanks) {
        if (blocked.empty()) for (auto p : removed) blocked.push_back(graph.Index(p));
        std::array<int,2> costs;
        for (int side=0;side<2;++side) {
            std::vector<int> trace;
            costs[side]=graph.Distance(bank.sides[side],bank.cells,-1,blocked,dependency ? &trace : nullptr);
            if (costs[side]<0) return false;
            if (dependency) evidence.insert(trace.begin(),trace.end());
        }
        if (std::abs(costs[0]-costs[1])>SharedRouteTolerance) return false;
    }
    if (dependency) dependency->swap(evidence);
    return true;
}

void PlayableMap::ReserveLakeTechnology(const AccessCosts& distance)
{
    const auto islands=UnownedIslands();
    const PlayerOrbits formation(domain,int(objects.starts.size()));
    const int sought=objects.starts.empty() ? 0 : int(std::sqrt(objects.starts.front().ground.size()))+8;
    const auto salt=seed^0x5ae7u;
    const TechnologyGround ground(domain,cells,walkable,islands,hydrology,space.floorGoals,distance,true,
        [&](Point p,int z){return FreeFlat(p,z) && Visible(p,z);});
    std::vector<Site> pool;
    Each([&](Point p,std::size_t i) {
        if (!ground.clear[i] || !ground.maritime[islands[i]]) return;
        for (std::size_t t=0;t<TechTypes.size();++t) {
            const auto& type=TechTypes[t];
            if (!ground.Fits(p,i,type)) continue;
            for (auto door : type.Entrances(p)) if (ground.Entry(door,i)) {
                const auto key=CoordinateHash(p.x,p.y,salt+int(t));
                pool.push_back(ground.Neutral(objects.starts,p,door,t,key,sought));
                break;
            }
        }
    });
    if (pool.empty()) return;
    const auto graph=Walking();
    const auto groups=OffshoreOrbits(ground,formation,hydrology,pool,[&](const Site& site) {
        return graph.AllowsRemoval(TechTypes[site.type].Foundation(site.at));
    });
    if (groups.empty()) return;
    // Only the optional island deposits see this hold. Actual placement
    // still has to win an equal-credit grant on the post-pillar walk graph.
    for (const auto site : groups.front()) {
        for (auto p : TechTypes[site->type].Foundation(site->at)) potentialLots.push_back(p);
        potentialLots.push_back(site->door);
    }
}

void PlayableMap::CommitFacility(Point at,Facility facility)
{
    const auto& type=TechTypes[facility.type];
    for (Point q : type.Foundation(at)) {
        Block(q);
        ProtectView(q,cells[domain.Index(q)].elevation);
    }
    Reserve(facility.door);
    objects.structures.push_back({at,std::string(type.name)});
    facilities.push_back(facility);
}

void PlayableMap::PlaceRequestedFacilities(const AccessCosts& distance)
{
    const auto islands=UnownedIslands();
    TechnologyGround ground(domain,cells,walkable,islands,hydrology,space.floorGoals,distance,false,
        [&](Point p,int z){return FreeFlat(p,z) && Visible(p,z);});
    auto traffic=Walking();
    // Exact anchors have priority over flexible parcels. Preserve each
    // anchor while selecting the other parcels' foundations and doors.
    std::set<Point> anchors;
    for (const auto& mine:layout->ore) if (mine.exact && domain.Contains(mine.sites.front())) {
        ground.clear[domain.Index(mine.sites.front())]=false;
        anchors.insert(mine.sites.front());
    }
    for (const auto& item:layout->tech) if (item.exact) {
        const auto type=std::ranges::find(TechTypes,item.building,&TechType::name);
        if (type!=TechTypes.end()) for (auto p:type->Foundation(item.sites.front())) anchors.insert(p);
    }
    for (bool exact:{true,false}) for (const auto& request:layout->tech) {
        if (request.exact!=exact) continue;
        const auto type=std::ranges::find(TechTypes,request.building,&TechType::name);
        if (type==TechTypes.end()) throw std::runtime_error(request.id+": unsupported technology "+request.building);
        auto sites=request.sites;
        const auto salt=StudioRandom(seed,request.id).state;
        std::ranges::sort(sites,{},[&](Point p){return std::pair{CoordinateHash(p.x,p.y,salt),p};});
        const std::set<Point> parcel(sites.begin(),sites.end());
        int placed=0;
        for (Point p:sites) {
            if (!domain.Contains(p) || !ground.Fits(p,domain.Index(p),*type)) continue;
            const auto floor=type->Foundation(p);
            if (!exact && !std::ranges::all_of(floor,[&](Point q){return parcel.contains(q);})) continue;
            const auto entrances=type->Entrances(p);
            auto door=entrances.end();
            for (auto it=entrances.begin();it!=entrances.end();++it) {
                if (anchors.contains(*it) || !ground.Entry(*it,domain.Index(p))) continue;
                if (door==entrances.end()) door=it;
                const auto j=domain.Index(*it);
                if (request.player ? distance.at(request.player-1)[j]!=Unreachable :
                    distance.empty() || std::ranges::any_of(distance,[&](const auto& trip){return trip[j]!=Unreachable;})) {
                    door=it;
                    break;
                }
            }
            if (door==entrances.end() || !KeepsApproaches(traffic,floor) || !traffic.TryRemove(floor)) continue;
            CommitFacility(p,{std::size_t(type-TechTypes.begin()),request.player ? 1u<<(request.player-1) : 0u,
                *door,0,&request});
            for (Point q:floor) ground.clear[domain.Index(q)]=false;
            ground.clear[domain.Index(*door)]=false;
            if (++placed==request.count) break;
        }
        if (placed!=request.count) {
            const Point p=request.sites.front();
            throw std::runtime_error(request.id+": "+request.building+" at ("+std::to_string(p.x)+","+
                std::to_string(p.y)+") needs a clear level "+std::to_string(type->width)+"x"+
                std::to_string(type->height)+" foundation and clear entrance on land; placed "+
                std::to_string(placed)+" of "+std::to_string(request.count));
        }
    }
}

void PlayableMap::PlaceFacilities(const std::vector<std::vector<int>>& distance)
{
    const int n=int(distance.size());
    const PlayerOrbits formation(domain,n);
    const int sought=n ? int(std::sqrt(objects.starts.front().ground.size()))+8 : 0;
    const auto salt=seed^0x5ae7u;
    Budget budget;
    std::map<int,Team> groups;
    for (int a=0;a<n;++a) {
        const int team=objects.starts[a].team;
        groups[team ? team : -a-1].push_back(a);
    }
    for (const auto& [id,members] : groups) {
        budget.teams.push_back(members);
        budget.largest=std::max(budget.largest,int(members.size()));
    }
    const int visible=selection.empty() ? domain.LocalSize().width*domain.LocalSize().height*2 : int(selection.size());
    budget.bonus=std::min(2,(visible+int(salt%5001))/28000);
    const auto islands=UnownedIslands();
    const TechnologyGround ground(domain,cells,walkable,islands,hydrology,space.floorGoals,distance,false,
        [&](Point p,int z){return FreeFlat(p,z) && Visible(p,z);});
    std::vector<int> taken(cells.size());
    std::map<unsigned,std::vector<Site>> offers;
    std::vector<Site> offshore;
    Each([&](Point p,std::size_t i) {
        if (!ground.clear[i]) return;
        const bool lake=ground.lake[islands[i]];
        for (std::size_t t=0;t<TechTypes.size();++t) {
            const auto& type=TechTypes[t];
            if (!ground.Fits(p,i,type)) continue;
            std::optional<Site> contest,neutral;
            const auto key=CoordinateHash(p.x,p.y,salt+int(t));
            std::array<int,MapGenControls::MaximumPlayers> steps;
            steps.fill(Unreachable);
            std::array<Point,MapGenControls::MaximumPlayers> doors{};
            for (const auto q : type.Entrances(p)) {
                if (!ground.Entry(q,i)) continue;
                const auto j=domain.Index(q);
                if (!n || ground.maritime[islands[i]]) {
                    neutral=ground.Neutral(objects.starts,p,q,t,key,sought);
                    break;
                }
                int first=Unreachable;
                for (int b=0;b<n;++b) {
                    const int cost=distance[b][j];
                    first=std::min(first,cost);
                    if (cost<steps[b]) { steps[b]=cost; doors[b]=q; }
                }
                if (first==Unreachable) continue;
                const int jitter=int(key%11);
                unsigned close=0;
                int far=first;
                const auto d=type.CentralOffset2(p,domain.Width()+domain.Height());
                const bool onAxis=formation.order>1 && SharedAxis(d,domain.symmetry.transform);
                const bool central=formation.order>1 && (std::max(std::abs(d.x),std::abs(d.y))<=10 || onAxis) &&
                    std::ranges::all_of(distance,[&](const auto& route){return route[j]-first<=SharedRouteTolerance;});
                if (onAxis && !central) continue;
                for (int b=0;b<n;++b) if (central || distance[b][j]-first<=SharedRouteTolerance-2) {
                    close|=1u<<b;
                    far=std::max(far,distance[b][j]);
                }
                if (std::popcount(close)<2 || (!central && std::ranges::any_of(budget.teams,[&](const auto& team) {
                    return std::ranges::count_if(team,[&](int b){ return close&(1u<<b); })>1;
                }))) continue;
                const int middle=domain.Width()+domain.Height();
                const int offset=(std::abs(2*p.x+type.width-1-middle)+std::abs(2*p.y+type.height-1-middle))/2;
                const int cost=12*(far-first)+std::abs(first-sought)+offset+jitter-(lake ? sought : 0);
                const bool nearCenter=formation.order>1 && std::max(std::abs(d.x),std::abs(d.y))<=10;
                if (!contest || std::pair{nearCenter && !central,cost}<
                    std::pair{nearCenter && contest->players!=(1u<<n)-1,contest->cost})
                    contest=Site{cost,key,t,close,p,q,0,lake};
            }
            if (neutral) (islands[i] ? offshore : offers[0]).push_back(*neutral);
            const int a=int(std::ranges::min_element(steps)-steps.begin());
            if (steps[a]!=Unreachable) {
                int second=Unreachable;
                for (int b=0;b<n;++b) if (b!=a) second=std::min(second,steps[b]);
                if (second>steps[a]) {
                    const int cost=3*std::abs(steps[a]-sought)+5*std::max(0,steps[a]+SharedRouteTolerance-second)
                        +int(key%11)-(lake ? 3*sought : 0);
                    offers[1u<<a].push_back({cost,key,t,1u<<a,p,doors[a],0,lake});
                }
            }
            if (contest) offers[contest->players].push_back(*contest);
        }
    });

    std::ofstream catalog;
    if (!stages.empty()) {
        catalog.exceptions(std::ios::failbit|std::ios::badbit);
        catalog.open(stages/"technology-sites.tsv");
        catalog<<"players\ttype\tcandidates\tlots\n";
    }
    // Secure one foundation per independent lot before admitting any
    // alternatives. Later types may shift around its centre but cannot
    // use another lot's apron, even when that lot belongs to a teammate.
    auto traffic=Walking();
    const auto legal=[&](const Site& site,int lot=0) {
        const auto floor=TechTypes[site.type].Foundation(site.at);
        return std::ranges::none_of(floor,[&](Point q) {
            const auto id=taken[domain.Index(q)];
            return id && id!=lot;
        }) && traffic.AllowsRemoval(floor);
    };
    const auto hold=[&](const Site& site,int lot) {
        const auto& type=TechTypes[site.type];
        for (int x=-2;x<type.width+2;++x) for (int y=-2;y<type.height+2;++y) {
            const auto q=site.at+Point{x,y};
            if (!domain.Contains(q)) continue;
            auto& label=taken[domain.Index(q)];
            label=(!label || label==lot) ? lot : -1;
        }
    };
    std::vector<unsigned> priority;
    std::map<unsigned,int> required;
    const int slots=budget.largest+budget.bonus+int(n && !offshore.empty());
    for (const auto& team : budget.teams) for (int a : team)
        required[1u<<a]=(slots+int(team.size())-1)/int(team.size());
    if (!n) required[0]=1+budget.bonus;
    for (const auto& [mask,count] : required) {
        if (!n || std::countr_zero(mask)<formation.members) priority.push_back(mask);
        offers.try_emplace(mask);
    }
    for (auto& [mask,pool] : offers) std::ranges::sort(pool);
    // A private type has at most one nearest owner at each foundation.
    // Look up its teammates' counterparts by centre, preserving the native
    // orientation and checking each entrance against its own walk graph.
    std::vector<std::array<Site*,TechTypes.size()>> index;
    if (formation.order>1) {
        index.resize(cells.size());
        for (auto& [mask,pool] : offers) if (std::has_single_bit(mask))
            for (auto& site : pool) index[domain.Index(site.at)][site.type]=&site;
    }
    using Sites=std::array<Site*,MapGenControls::MaximumPlayers>;
    const auto counterparts=[&](Site& first) -> std::optional<Sites> {
        Sites sites{&first};
        const auto& type=TechTypes[first.type];
        for (int k=1;k<formation.order;++k) {
            const auto q=FoundationImage(domain,first,k);
            if (!q) return {};
            auto* other=index[domain.Index(*q)][first.type];
            if (!other || other->lake!=first.lake || other->players!=formation.Rotate(first.players,k)) return {};
            for (int b=0;b<k;++b)
                if (!IndependentFoundations(*q,sites[b]->at,type.width,type.height)) return {};
            sites[k]=other;
        }
        return sites;
    };
    std::map<unsigned,std::vector<Site*>> choices;
    for (auto mask : priority) {
        auto& candidates=choices[mask];
        for (auto& site : offers.at(mask)) {
            if (formation.order>1) {
                const auto group=counterparts(site);
                if (!group) continue;
                int cost=0,near=Unreachable,far=0;
                for (int k=0;k<formation.order;++k) {
                    const auto& peer=*(*group)[k];
                    const int steps=distance[std::countr_zero(peer.players)][domain.Index(peer.door)];
                    near=std::min(near,steps);
                    far=std::max(far,steps);
                    cost+=peer.cost;
                }
                site.cost=cost+3*(far-near);
            }
            candidates.push_back(&site);
        }
        if (formation.order>1) std::ranges::sort(candidates,{},[](const Site* p)->const Site& {return *p;});
    }
    std::ranges::sort(priority,{},[&](unsigned mask){return std::pair{choices.at(mask).size(),mask};});
    std::map<unsigned,std::vector<Lot>> lots;
    struct Anchor { unsigned player; int number,label; };
    std::vector<Anchor> anchors;
    // Identical alternative order and joint costs let the existing score,
    // exclusivity and team-quota allocation choose corresponding lots.
    const auto addGroup=[&](Site& first,int number,int label,bool alternative) {
        const auto group=counterparts(first);
        if (!group) return false;
        for (int k=0;k<formation.order;++k) {
            const auto& peer=*(*group)[k];
            if (alternative) {
                const auto& initial=*lots.at(peer.players)[number].front();
                const auto& art=TechTypes[initial.type];
                const auto center=initial.at+Point{(art.width-1)/2,(art.height-1)/2};
                const auto d=center-peer.at;
                const auto& type=TechTypes[peer.type];
                if (d.x<0 || d.x>=type.width || d.y<0 || d.y>=type.height) return false;
            }
            if (!legal(peer,alternative ? label+k : 0)) return false;
        }
        for (int k=0;k<formation.order;++k) {
            auto* peer=(*group)[k];
            peer->cost=first.cost;
            auto& teamLots=lots[peer->players];
            if (!alternative) teamLots.emplace_back();
            teamLots[number].push_back(peer);
            hold(*peer,label+k);
        }
        return true;
    };
    for (int round=0;round<slots;++round) for (auto mask : priority) {
        if (round>=required[mask] || int(lots[mask].size())!=round) continue;
        const int label=int(anchors.size())*formation.order+1;
        for (auto site : choices.at(mask)) if (addGroup(*site,round,label,false)) {
            anchors.push_back({mask,round,label});
            break;
        }
    }
    for (int k=0;k<int(anchors.size());++k) {
        const auto [mask,number,label]=anchors[k];
        std::array<bool,TechTypes.size()> seen{};
        seen[lots[mask][number].front()->type]=true;
        for (auto site : choices.at(mask))
            if (!seen[site->type] && addGroup(*site,number,label,true)) seen[site->type]=true;
    }
    // One competing group per grant. Alternative groups can overlap.
    // The empty option spends the whole budget on ordinary land lots.
    std::vector<Lot> contests(1);
    for (const auto& [mask,pool] : offers) {
        std::array<int,TechTypes.size()> candidates{},placed{};
        for (const auto& site : pool) ++candidates[site.type];
        if (std::popcount(mask)>1) SharedGroups(ground,formation,pool,legal,placed,contests);
        for (const auto& plot : lots[mask]) for (auto site : plot) ++placed[site->type];
        for (std::size_t t=0;t<TechTypes.size();++t)
            catalog<<mask<<'\t'<<TechTypes[t].name<<'\t'<<candidates[t]<<'\t'<<placed[t]<<'\n';
    }
    auto offshoreGroups=OffshoreOrbits(ground,formation,hydrology,offshore,legal);
    if (!stages.empty() && !hydrology.islands.empty()) {
        std::ofstream trace;
        trace.exceptions(std::ios::failbit|std::ios::badbit);
        trace.open(stages/"island-technology-sites.tsv");
        trace<<"island\tlake\tmaritime\tclear\tsites\tfixed\tlegal-fixed\tgroups\n";
        struct Survey { int clear=0,sites=0,centred=0,valid=0,grants=0; };
        std::vector<Survey> survey(ground.lake.size());
        for (std::size_t i=0;i<islands.size();++i)
            if (islands[i] && ground.clear[i]) ++survey[islands[i]].clear;
        for (const auto& site:offshore) {
            auto& row=survey[site.island];
            ++row.sites;
            if (formation.order<=1 || !SharedFoundation(domain,formation,site)) continue;
            ++row.centred;
            if (legal(site)) ++row.valid;
        }
        for (const auto& group:offshoreGroups) for (auto* site:group) ++survey[site->island].grants;
        for (int id=1;id<int(survey.size());++id) {
            const auto& r=survey[id];
            trace<<id<<'\t'<<ground.lake[id]<<'\t'<<ground.maritime[id]<<'\t'<<r.clear<<'\t'
                <<r.sites<<'\t'<<r.centred<<'\t'<<r.valid<<'\t'<<r.grants<<'\n';
        }
    }
    for (auto& group : offshoreGroups) contests.push_back(std::move(group));
    Grant grant;
    // The existing quota prices physical buildings. Redeem mandatory
    // foundations before checking access with the actual set of blockers.
    std::size_t target=0;
    const auto redeem=[&](Grant& offer) {
        target=offer.jobs.size();
        for (const auto& fixedSite:facilities) {
            if (offer.jobs.empty()) break;
            const auto replacement=std::ranges::max_element(offer.jobs,{},[&](const Site* site) {
                return std::tuple{fixedSite.players ? (site->players&fixedSite.players)!=0 :
                    std::popcount(site->players)>1,site->type==fixedSite.type,site->cost};
            });
            offer.jobs.erase(replacement);
        }
    };
    if (n) {
        for (int a=0;a<n;++a) budget.players.push_back(Combinations(lots[1u<<a]));
        // The initial distance field can pass straight through the
        // future building. Price each competitive grant with all its
        // foundations present, including the objective's own footprint.
        std::ofstream routes;
        if (!stages.empty()) {
            routes.exceptions(std::ios::failbit|std::ios::badbit);
            routes.open(stages/"technology-access.tsv");
            routes<<"type\tplayers\tx\ty\tbefore-spread\tblocked-spread\teligible\n";
        }
        std::set<int> approachRoutes;
        grant=budget.Allocate(contests,salt,[&](Grant& offer) {
            redeem(offer);
            // Equal credit can be split into different numbers of
            // buildings inside a team. Require complete private orbits
            // before choosing among the already enumerated bids.
            if (formation.order>1) for (const auto* job:offer.jobs) {
                if (!std::has_single_bit(job->players) || job->island) continue;
                const int owner=std::countr_zero(job->players);
                if (owner>=formation.members) {
                    if (std::ranges::none_of(offer.jobs,[&](const auto* base) {
                        return base->players==(1u<<(owner%formation.members)) &&
                            base->type==job->type && !base->island &&
                            FoundationImage(domain,*base,owner/formation.members)==job->at;
                    })) return false;
                } else for (int k=1;k<formation.order;++k) {
                    const auto at=FoundationImage(domain,*job,k);
                    if (!at || std::ranges::none_of(offer.jobs,[&](const auto* peer) {
                        return peer->players==formation.Rotate(job->players,k) &&
                            peer->type==job->type && !peer->island && peer->at==*at;
                    })) return false;
                }
            }
            if (!publicBanks.empty() || !paving.transfers.empty() || !space.floorGoals.empty()) {
                if (approachRoutes.empty() && !KeepsApproaches(traffic,{},&approachRoutes)) return false;
                std::vector<Point> removed;
                for (auto* job : offer.jobs) for (auto p : TechTypes[job->type].Foundation(job->at))
                    removed.push_back(p);
                // Alternative offers are independent. Keep the evidence
                // from the vacant sites until a single offer is committed.
                if (std::ranges::any_of(removed,[&](Point p){return approachRoutes.contains(traffic.Index(p));})
                    && !KeepsApproaches(traffic,removed)) return false;
            }
            std::vector<int> blocked;
            for (const auto* site : offer.jobs) if (!site->island && std::popcount(site->players)>1) {
                if (blocked.empty()) for (auto* job : offer.jobs)
                    for (auto p : TechTypes[job->type].Foundation(job->at)) blocked.push_back(traffic.Index(p));
                const int delta=DoorSpread(traffic,objects.starts,site->players,site->door,blocked);
                if (routes.is_open()) {
                    int low=Unreachable,high=0;
                    for (int a=0;a<n;++a) if (site->players&(1u<<a)) {
                        const int cost=distance[a][domain.Index(site->door)];
                        low=std::min(low,cost);
                        high=std::max(high,cost);
                    }
                    routes<<TechTypes[site->type].name<<'\t'<<site->players<<'\t'<<site->door.x<<'\t'
                        <<site->door.y<<'\t'<<high-low<<'\t'<<(delta==Unreachable ? -1 : delta)<<'\t'
                        <<(delta<=SharedRouteTolerance)<<'\n';
                }
                if (delta>SharedRouteTolerance) return false;
            }
            return true;
        });
    } else {
        // With no players every neutral site belongs to the same pool.
        // Include the optional island as one further lot of alternatives.
        auto& plots=lots[0];
        if (contests.size()>1) {
            auto& island=plots.emplace_back();
            for (const auto& group : contests) if (!group.empty()) island.push_back(group.front());
        }
        for (const auto& [state,offer] : Combinations(plots))
            if (offer.jobs.size()>grant.jobs.size() || (offer.jobs.size()==grant.jobs.size() && offer.cost<grant.cost))
                grant=offer;
        redeem(grant);
    }
    if (grant.jobs.empty() && target>facilities.size()) target=0;
    excessFacilities=facilities.size()-std::min(target,facilities.size());
    if (!stages.empty() && !facilities.empty()) {
        std::ofstream report;
        report.exceptions(std::ios::failbit|std::ios::badbit);
        report.open(stages/"layout-technology-budget.tsv");
        report<<"target\trequested\tautomatic\texcess\n"<<target<<'\t'<<facilities.size()<<'\t'
            <<grant.jobs.size()<<'\t'<<excessFacilities<<'\n';
    }
    if (n && !stages.empty()) {
        std::ofstream ledger;
        ledger.exceptions(std::ios::failbit|std::ios::badbit);
        ledger.open(stages/"technology-budget.tsv");
        ledger<<"player\tteam\tprivate-sites\treserved-lots\talternatives\tawards\tscore-840\tstatus\n";
        for (int a=0;a<n;++a) {
            const auto mask=1u<<a;
            const auto& sites=offers.at(mask);
            const auto& privateLots=lots[mask];
            int score=0,awards=0,alternatives=0;
            for (const auto& plot : privateLots) alternatives+=int(plot.size());
            for (auto job : grant.jobs) if (mask&job->players) {
                ++awards;
                score+=job->Credit();
            }
            const auto status=awards ? "allocated" : sites.empty() ? "no-foundation" :
                privateLots.empty() ? "no-independent-lot" : "no-common-score";
            ledger<<a<<'\t'<<objects.starts[a].team<<'\t'<<sites.size()<<'\t'<<privateLots.size()
                <<'\t'<<alternatives<<'\t'<<awards<<'\t'<<score<<'\t'<<status<<'\n';
        }
    }
    if (formation.order>1 && grant.jobs.empty())
        throw std::runtime_error("no symmetric technology grant for the required team quota");
    for (const auto site : grant.jobs)
        CommitFacility(site->at,{site->type,site->players,site->door,site->island});
}
}
