#include "Gameplay.h"
#include "GameplaySymmetry.h"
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
    auto operator<=>(const Site&) const = default;
    unsigned Exclusive() const { return TechTypes[type].unique ? 1u<<type : 0; }
    int Credit() const { return TechTypes[type].score*ScoreUnits/std::max(1,std::popcount(players)); }
};
using Lot=std::vector<const Site*>;
using Team=std::vector<int>;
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

    // Each team receives the same physical quota. Land objectives
    // count for one player per team. An offshore objective consumes just
    // one team slot even when several members share its credit.
    std::optional<Grant> Match(const Site* shared,int quota,int target) const {
        Grant result;
        if (shared) result={shared->cost,{shared}};
        for (const auto& team : teams) {
            if (shared && shared->island) {
                const int open=quota-int(std::ranges::any_of(team,[&](int a){return shared->players&(1u<<a);}));
                std::vector<std::optional<Grant>> choices(open+1);
                choices[0].emplace();
                for (int a : team) {
                    const bool owns=shared->players&(1u<<a);
                    std::vector<std::optional<Grant>> next(open+1);
                    for (const auto& [state,offer] : players[a]) {
                        if (owns && (state.unique&shared->Exclusive())) continue;
                        if (state.credit+(owns ? shared->Credit() : 0)!=target) continue;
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
                const bool owns=shared && (shared->players&(1u<<a));
                const Grant* choice[2]{};
                for (const auto& [state,offer] : players[a]) {
                    const int plus=state.slots+owns-ordinary;
                    if (plus<0 || plus>int(extra>0)) continue;
                    if (owns && (state.unique&shared->Exclusive())) continue;
                    if (state.credit+(owns ? shared->Credit() : 0)!=target) continue;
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

    Grant Allocate(const Lot& contests,std::uint32_t salt,const auto& permits) const {
        Grant out;
        std::tuple<int,bool,int,bool,std::uint32_t,int> best;
        const bool preferShared=salt%3!=0;
        Lot choices{nullptr};
        choices.insert(choices.end(),contests.begin(),contests.end());
        for (auto site : choices) {
            const bool offshore=site && site->island;
            const int competitors=offshore ? int(std::ranges::count_if(teams,[&](const Team& group) {
                return std::ranges::any_of(group,[&](int a){return site->players&(1u<<a);});
            })) : 0;
            const int bonusCredit=site && (site->players&1u) ? site->Credit() : 0;
            std::set<int> targets;
            for (const auto& [s,grant] : players.front())
                if (s.credit+bonusCredit) targets.insert(s.credit+bonusCredit);
            for (int quota=largest;quota<=largest+bonus+offshore;++quota) for (auto score : targets) {
                const auto variety=CoordinateHash(score,quota,salt);
                if (auto offer=Match(site,quota,score)) {
                    const auto rank=std::tuple{competitors,quota<=largest+bonus,quota,
                        bool(site)==preferShared,variety,-offer->cost};
                    if ((out.jobs.empty() || rank>best) && permits(*offer)) { out=std::move(*offer); best=rank; }
                }
            }
        }
        return out;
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
    const int visible=domain.LocalSize().width*domain.LocalSize().height*2;
    budget.bonus=std::min(2,(visible+int(salt%5001))/28000);
    const auto islands=UnownedIslands();
    std::vector<bool> clear(cells.size());
    std::vector<int> taken(cells.size());
    Each([&](Point p,std::size_t i) {
        const int z=cells[i].elevation;
        clear[i]=FreeFlat(p,z) && domain.InsideLocalSize(p,z) && Visible(p,z);
    });
    std::map<unsigned,std::vector<Site>> offers;
    std::vector<Site> offshore;
    Each([&](Point p,std::size_t i) {
        if (!clear[i]) return;
        const int z=cells[i].elevation;
        for (std::size_t t=0;t<TechTypes.size();++t) {
            const auto& type=TechTypes[t];
            const auto fits=[&] {
                for (int x=0;x<type.width;++x) for (int y=0;y<type.height;++y) {
                    const auto q=p+Point{x,y};
                    if (!domain.Contains(q)) return false;
                    const auto j=domain.Index(q);
                    if (!clear[j] || cells[j].elevation!=z || islands[j]!=islands[i]) return false;
                }
                return true;
            };
            if (!fits()) continue;
            std::optional<Site> contest,neutral;
            const auto key=CoordinateHash(p.x,p.y,salt+int(t));
            std::array<int,MapGenControls::MaximumPlayers> steps;
            steps.fill(Unreachable);
            std::array<Point,MapGenControls::MaximumPlayers> doors{};
            for (const auto q : type.Entrances(p)) {
                if (!domain.InsideLocalSize(q,z)) continue;
                const auto j=domain.Index(q);
                // A traversable apron or road is a valid entry even when
                // it is reserved against construction. No marker is placed.
                if (walkable[j]!=z || cells[j].slope || islands[j]!=islands[i]) continue;
                if (!n || islands[i]) {
                    const auto interest=IslandContenders(objects.starts,type,p);
                    const int cost=int(std::lround(12*interest.spread+std::abs(interest.nearest-sought)));
                    neutral=Site{cost,key,t,interest.players,p,q,islands[i]};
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
                for (int b=0;b<n;++b) if (distance[b][j]-first<=SharedRouteTolerance-2) {
                    close|=1u<<b;
                    far=std::max(far,distance[b][j]);
                }
                if (std::popcount(close)<2 || std::ranges::any_of(budget.teams,[&](const auto& team) {
                    return std::ranges::count_if(team,[&](int b){ return close&(1u<<b); })>1;
                })) continue;
                const int cost=12*(far-first)+std::abs(first-sought)+jitter;
                if (!contest || contest->cost>cost) contest=Site{cost,key,t,close,p,q,0};
            }
            if (neutral) (islands[i] ? offshore : offers[0]).push_back(*neutral);
            const int a=int(std::ranges::min_element(steps)-steps.begin());
            if (steps[a]!=Unreachable) {
                int second=Unreachable;
                for (int b=0;b<n;++b) if (b!=a) second=std::min(second,steps[b]);
                if (second>steps[a]) {
                    const int cost=3*std::abs(steps[a]-sought)+5*std::max(0,steps[a]+SharedRouteTolerance-second)+int(key%11);
                    offers[1u<<a].push_back({cost,key,t,1u<<a,p,doors[a],0});
                }
            }
            if (contest) offers[contest->players].push_back(*contest);
        }
    });

    std::ofstream log,catalog;
    if (!stages.empty()) {
        log.exceptions(std::ios::failbit|std::ios::badbit);
        catalog.exceptions(std::ios::failbit|std::ios::badbit);
        log.open(stages/"technology.tsv");
        catalog.open(stages/"technology-sites.tsv");
        log<<"type\tplayers\tscore\tx\ty\twidth\theight\tentry-x\tentry-y\tisland\n";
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
    const auto image=[&](const Site& site,int k) -> std::optional<Point> {
        const auto& type=TechTypes[site.type];
        const auto q=domain.symmetry.Foundation(site.at,type.width,type.height,k);
        if (!domain.Contains(q)) return {};
        if (domain.symmetry.Exact()) {
            // An axis exchange cannot map a mixed-parity foundation to
            // an integral anchor while keeping the art facing unchanged.
            const Point span{type.width-1,type.height-1};
            if (domain.symmetry.Map(site.at,k)+domain.symmetry.Map(site.at+span,k)!=q+q+span) return {};
        }
        return q;
    };
    using Sites=std::array<Site*,MapGenControls::MaximumPlayers>;
    const auto counterparts=[&](Site& first) -> std::optional<Sites> {
        Sites sites{&first};
        const auto& type=TechTypes[first.type];
        for (int k=1;k<formation.order;++k) {
            const auto q=image(first,k);
            if (!q) return {};
            auto* other=index[domain.Index(*q)][first.type];
            if (!other || other->players!=formation.Rotate(first.players,k)) return {};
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
    for (int k=0;n && k<int(anchors.size());++k) {
        const auto [mask,number,label]=anchors[k];
        std::array<bool,TechTypes.size()> seen{};
        seen[lots[mask][number].front()->type]=true;
        for (auto site : choices.at(mask))
            if (!seen[site->type] && addGroup(*site,number,label,true)) seen[site->type]=true;
    }
    // Only one cross-team contest is considered in the budget. Its
    // alternatives can therefore share a footprint with each other.
    Lot contests;
    const auto sharedSite=[&](const Site& site) {
        for (int k=1;k<formation.order;++k)
            if (formation.Rotate(site.players,k)!=site.players || image(site,k)!=site.at) return false;
        return legal(site);
    };
    for (const auto& [mask,pool] : offers) {
        std::array<int,TechTypes.size()> candidates{},placed{};
        for (auto& site : pool) {
            ++candidates[site.type];
            if (std::popcount(mask)>1 && !placed[site.type] && sharedSite(site)) {
                contests.push_back(&site);
                ++placed[site.type];
            }
        }
        for (const auto& plot : lots[mask]) for (auto site : plot) ++placed[site->type];
        for (std::size_t t=0;t<TechTypes.size();++t)
            catalog<<mask<<'\t'<<TechTypes[t].name<<'\t'<<candidates[t]<<'\t'<<placed[t]<<'\n';
    }
    // Offshore offers compete for the same quota as land sites. Two
    // offers with identical owners and type have identical credit and
    // exclusivity, so only the least costly legal foundation is needed.
    std::ranges::sort(offshore);
    std::set<std::pair<unsigned,std::size_t>> offered;
    for (const auto& site : offshore) {
        const auto key=std::pair{site.players,site.type};
        if (offered.contains(key) || !sharedSite(site)) continue;
        contests.push_back(&site);
        offered.insert(key);
    }
    Grant grant;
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
        grant=budget.Allocate(contests,salt,[&](const Grant& offer) {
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
            for (const auto* site : offer.jobs) if (!site->island && std::popcount(site->players)>1) {
                std::vector<int> blocked;
                for (auto* job : offer.jobs)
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
        for (const auto& plot : lots[0]) grant.jobs.push_back(plot.front());
        if (!contests.empty()) grant.jobs.push_back(contests.front());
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
    for (const auto site : grant.jobs) {
        const auto& type=TechTypes[site->type];
        const auto p=site->at;
        for (Point q : type.Foundation(p)) {
            Block(q);
            ProtectView(q,cells[domain.Index(q)].elevation);
        }
        Reserve(site->door);
        objects.structures.push_back({p,std::string(type.name)});
        facilities.push_back({site->type,site->players,site->door,site->island});
        log<<type.name<<'\t'<<site->players<<'\t'<<type.score<<'\t'<<p.x<<'\t'<<p.y<<'\t'
            <<type.width<<'\t'<<type.height<<'\t'<<site->door.x<<'\t'<<site->door.y<<'\t'<<site->island<<'\n';
    }
}
}
