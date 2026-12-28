#include "GroundBridge.h"
#include "FixedSpaceProjection.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/BendRate.h"

#include <algorithm>
#include <tuple>

namespace NewGenerator
{
namespace
{
using IslandPair=std::pair<int,int>;

IslandPair PairOf(const BankApproach& s)
{
    return std::minmax(s.from,s.to);
}

// The first decision belongs to the walking network. Measure the cost
// of changing a seat relative to that decision, in cells. Account for
// both the trip across the whole gap and the distance on either bank.
int SeatChange(const BankApproach& before,const BankApproach& after)
{
    const bool flip=before.from!=after.from;
    const auto distance=[](Point a,Point b) {
        return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y));
    };
    int change=std::max(distance(before.a,flip ? after.b : after.a),
        distance(before.b,flip ? after.a : after.b));
    for (std::size_t i=0;i<before.access[0].size();++i)
        for (std::size_t j=0;j<before.access[1].size();++j) {
            // Once a seat has been chosen, measure its displacement
            // at the fixed centreline on both banks.
            const int a=before.access[0][i][1]-after.access[flip][i][1];
            const int b=before.access[1][j][1]-after.access[!flip][j][1];
            change=std::max({change,std::abs(a),std::abs(b),std::abs(a+b+before.length-after.length)});
        }
    return change;
}

bool FreeLane(const TerrainPlan& terrain,const FixedSpace& other,const std::set<Point>& clearance,
    int level,Point p)
{
    const auto& map=terrain.levels;
    return map.InsideLocalSize(p,level) && map.Level(p)==level &&
        !ReadBoundaryCell(map,terrain.wet,p).waterOwner && !clearance.contains(p) &&
        !other.Blocks(p) && !other.apron.contains(p) && !other.landings.contains(p) &&
        !other.overhead.contains(p) && !other.sockets.contains(p) && !other.room.aprons.contains(p) &&
        !other.approaches.contains(p);
}

// Project native turn dimensions onto the straight legs. The two
// turns of an offset must fit the same transverse leg without sharing
// a cell. Keep an independent straight approach at either fixed port.
std::optional<int> Turns(std::span<const Point> guide,const CliffRules& rules)
{
    int first=CliffPortApproach,count=0;
    for (int i=1;i+1<int(guide.size());++i) {
        const auto a=guide[i-1]-guide[i],b=guide[i+1]-guide[i];
        if (a+b==Point{}) continue;
        const auto family=CliffRules::Highway().family;
        if (i-rules.TurnReach(family,a,b)<first) return {};
        first=i+rules.TurnReach(family,b,a)+1;
        ++count;
    }
    if (first+CliffPortApproach>int(guide.size())) return {};
    return count;
}
}

// Look for a single cycle in the requested bank graph, independent
// of the player count, island numbering or order of the physical spans.
void PathGraph::IslandRoads::RequestCircuit(const WaterPlan& water)
{
    if (water.primary.size()<3 || water.approaches.size()!=water.primary.size()) return;
    std::map<int,std::set<int>> peers;
    for (const auto& s : water.approaches) {
        peers[s.from].insert(s.to);
        peers[s.to].insert(s.from);
    }
    if (peers.size()!=water.primary.size() ||
        std::ranges::any_of(peers,[](const auto& p){return p.second.size()!=2;})) return;
    int previous=0,next=peers.begin()->first;
    do {
        const auto& pair=peers.at(next);
        order.push_back(next);
        next=*pair.begin()==previous ? *pair.rbegin() : *pair.begin();
        previous=order.back();
    } while (next!=order.front());
    if (order.size()!=peers.size()) order.clear();
}

// At a common island, project each eligible bridge ray only as far
// as three dry lanes will fit. Intersect the possible meeting points
// before selecting any physical seat. The old seat fixes its road
// demand and approach direction, so sliding it cannot redraw either.
bool PathGraph::IslandRoads::FitHub(const TerrainPlan& terrain,const CliffRules& rules,
    const std::set<Point>& clearance,std::span<const BankApproach> sites,
    std::span<const PathBridge* const> bridges,std::map<IslandPair,std::size_t>& selected)
{
    const auto& profile=CliffRules::Highway();
    if (selected.size()<2) return false;
    // The approach graph can have more edges than a highway junction.
    // Group only the requested paved arms, at either of their real banks.
    // Incoming directions are fixed by the approved crossing, while its
    // transverse coordinate can still slide on that same pair of coasts.
    const int lead=CliffPortApproach+profile.lanes/2;
    struct Ray { int heading; Point mouth; };
    std::map<int,std::map<IslandPair,Ray>> rays;
    for (const auto& [pair,i] : selected) if (Wants(sites[i].a)) {
        const auto& s=sites[i];
        const auto passage=bridges[i]->span.Passage();
        rays[s.from][pair]={passage.ports[0].seam.facing,s.a};
        rays[s.to][pair]={passage.ports[1].seam.facing,s.b};
    }
    const auto& map=terrain.levels;
    const auto& fixed=map.fixtures.All();
    const auto surface=[&](Point p){return ReadBoundaryCell(map,terrain.wet,p);};
    using Option=std::pair<int,std::size_t>;
    std::optional<std::tuple<int,int,int,int,int,Point>> best;
    std::map<IslandPair,Option> group;
    // Independent through pairs can coexist with the main junction.
    // Only one price per pair of candidate seats is needed, regardless
    // of how many intermediate points lie on their common line.
    using Straight=std::tuple<int,int,int,std::size_t,std::size_t,int>;
    std::set<Straight> straightPairs;
    int center=0;
    for (const auto& [island,incoming] : rays) {
        if (incoming.size()<2) continue;
        // A pair of opposing approaches can share a straight trunk.
        // A perpendicular arm that reaches it can use the same junction.
        // Prefer such a joint to two close independent tees and a stop.
        const auto benefit=[&](const Ray& a,const Ray& b) {
            const auto u=GridStep(a.heading),v=GridStep(b.heading),d=b.mouth-a.mouth;
            if (u+v==Point{} && d.x*u.x+d.y*u.y>0 &&
                std::abs(d.x*u.y-d.y*u.x)<profile.lanes+2*CliffPortApproach) return 2;
            if (const auto t=GridLegLengths(a.mouth,u,b.mouth,Point{}-v))
                if (t->first>=0 && t->second>=0 && std::min(t->first,t->second)<=lead) return 1;
            return 0;
        };
        bool useful=false;
        for (const auto& [e,a] : incoming) for (const auto& [f,b] : incoming)
            if (e<f && benefit(a,b)) useful=true;
        if (!useful) continue;

        using Offers=std::map<IslandPair,Option>;
        std::map<std::pair<Point,int>,Offers> meetings;
        for (std::size_t i=0;i<sites.size();++i) {
            const auto& s=sites[i];
            const auto pair=PairOf(s);
            const auto request=incoming.find(pair);
            if (request==incoming.end()) continue;
            auto paved=*bridges[i];
            paved.span.paved=true;
            if (!paved.span.ValidExtent()) continue;
            paved.passage=paved.span.Passage();
            const auto side=s.to==island;
            if (paved.passage.ports[side].seam.facing!=request->second.heading ||
                fixed.PlacementConflict(map,paved.Declaration(rules,map,surface)) ||
                !BankArm(terrain,paved,!side,fixed,clearance,rules)) continue;
            const auto u=GridStep(request->second.heading);
            const auto offsets=rules.CrossSection(profile.family,u);
            const int z=paved.span.level;
            const Option offer{SeatChange(sites[selected.at(pair)],s),i};
            auto p=side ? s.b : s.a;
            for (int run=1;;++run) {
                p=p+u;
                if (!std::ranges::all_of(offsets,[&](Point v){return FreeLane(terrain,fixed,clearance,z,p+v);})) break;
                if (run<=lead) continue;
                auto& choices=meetings[{p,z}];
                const auto [it,added]=choices.emplace(pair,offer);
                if (!added) it->second=std::min(it->second,offer);
            }
        }
        for (const auto& [key,choices] : meetings) {
            if (choices.size()<2) continue;
            // Two arms arriving on one heading cannot use the same port.
            std::set<int> ports;
            int straight=0,crowded=0,worst=0,total=0;
            for (const auto& [edge,offer] : choices) {
                const auto& ray=incoming.at(edge);
                ports.insert(ray.heading);
                worst=std::max(worst,offer.first);
                total+=offer.first;
                for (const auto& [other,alt] : choices) if (other<edge) {
                    const int gain=benefit(ray,incoming.at(other));
                    if (gain==2) straightPairs.emplace(std::max(offer.first,alt.first),offer.first+alt.first,
                        sites[offer.second].length+sites[alt.second].length,offer.second,alt.second,island);
                    straight+=gain==2;
                    crowded+=gain==1;
                }
            }
            if ((!straight && !crowded) || ports.size()!=choices.size()) continue;
            const auto rank=std::tuple{-straight,-crowded,-int(choices.size()),worst,total,key.first};
            if (best && *best<=rank) continue;
            best=rank;
            hub=key.first;
            center=island;
            group=choices;
        }
    }
    for (const auto& [pair,offer] : group) {
        const auto& s=sites[offer.second];
        selected.at(pair)=offer.second;
        spokes.push_back(s.to==center ? s.b : s.a);
    }
    for (const auto& [worst,total,length,i,j,island] : straightPairs) {
        const auto a=PairOf(sites[i]),b=PairOf(sites[j]);
        if (group.contains(a) || group.contains(b)) continue;
        const auto mouth=[&](std::size_t index) {
            auto span=bridges[index]->span;
            span.paved=true;
            return At(span.Passage().ports[sites[index].to==island].seam,span.first);
        };
        const auto from=mouth(i),to=mouth(j);
        auto guide=PathCurve::OpenGuide(Across(from),Across(to));
        if (guide.empty()) continue;
        const auto crosses=[&](Point u,Point v) {
            const auto low=Point{std::min(u.x,v.x),std::min(u.y,v.y)};
            const auto high=Point{std::max(u.x,v.x),std::max(u.y,v.y)};
            return std::ranges::any_of(guide,[&](Point p) {
                return std::max({low.x-p.x,p.x-high.x,low.y-p.y,p.y-high.y})<profile.lanes;
            });
        };
        if (std::ranges::any_of(spokes,[&](Point p){return crosses(p,hub);}) ||
            std::ranges::any_of(legs,[&](const auto& leg){return crosses(leg.from,leg.to);})) continue;
        group.emplace(a,Option{0,i});
        group.emplace(b,Option{0,j});
        selected.at(a)=i;
        selected.at(b)=j;
        legs.push_back({from.cell,to.cell,std::move(guide)});
    }
    return best.has_value() || !legs.empty();
}

void PathGraph::IslandRoads::Fit(const TerrainPlan& terrain,const CliffRules& rules,
    const std::set<Point>& clearance,std::span<const BankApproach> sites,
    std::span<const PathBridge* const> bridges,std::vector<std::vector<std::size_t>>& groups,
    const std::function<bool(std::size_t,std::size_t)>& conflict,
    const std::function<bool(std::span<const std::size_t>)>& connects)
{
    const auto& map=terrain.levels;
    const auto& profile=CliffRules::Highway();
    const auto& fixed=map.fixtures.All();
    const auto surface=[&](Point p){ return ReadBoundaryCell(map,terrain.wet,p); };
    const auto n=order.size();
    // Keep each edge in its original orbit. A hub, a forest, missing
    // banks or a different topology cannot acquire a closing bridge.
    std::map<IslandPair,std::size_t> original;
    bool parallel=false;
    for (const auto& group : groups) for (auto i : group)
        if (!original.emplace(PairOf(sites[i]),i).second) parallel=true;
    // Spend road density on whole orbits. Sliding one mouth along
    // the same pair of coasts must not roll a different road demand.
    // Prefer crossings where every member has dry room at both ends.
    std::vector<std::size_t> priority;
    for (std::size_t k=0;k<groups.size();++k) priority.push_back(k);
    std::ranges::sort(priority,{},[&](std::size_t k) {
        const auto& group=groups[k];
        const auto [u,v]=PairOf(sites[group.front()]);
        const bool complete=std::ranges::all_of(group,[&](auto i){return sites[i].highway;});
        return std::tuple{!complete,CoordinateHash(u,v,seed),u,v,k};
    });
    const auto quota=(density*priority.size()+50)/100;
    // Different straits between the same two islands have separate
    // road demands. Never slide one onto another by looking up only
    // the pair of banks. Each orbit keeps its approved walking seats.
    if (parallel) {
        for (std::size_t k=0;k<priority.size();++k)
            for (auto i : groups[priority[k]]) demand[sites[i].a]=k<quota;
        return;
    }
    std::map<IslandPair,bool> requests;
    for (std::size_t k=0;k<priority.size();++k)
        for (auto i : groups[priority[k]]) requests.emplace(PairOf(sites[i]),k<quota);
    for (const auto& site : sites)
        if (auto it=requests.find(PairOf(site));it!=requests.end()) demand[site.a]=it->second;
    const auto accept=[&] {
        std::vector<std::size_t> proposed;
        for (const auto& [edge,id] : original) {
            if (std::ranges::any_of(proposed,[&](auto other){return conflict(id,other);})) return false;
            proposed.push_back(id);
        }
        if (!connects(proposed)) return false;
        for (auto& group : groups) for (auto& id : group) id=original.at(PairOf(sites[id]));
        return true;
    };
    if (!n) {
        // A straight crossing through relay islands has only two outside
        // approaches. Do not terminate its road at each intermediate deck.
        // Keep the walking solver's exact seats and never take a junction
        // away from the hub planner.
        std::map<int,std::vector<std::size_t>> incident;
        for (const auto& [pair,i] : original) {
            incident[pair.first].push_back(i);
            incident[pair.second].push_back(i);
        }
        auto separate=original;
        for (const auto& [start,edges] : incident) {
            if (edges.size()!=1 || !separate.contains(PairOf(sites[edges.front()]))) continue;
            std::vector<Leg> chain;
            std::vector<std::size_t> spans;
            std::optional<CliffPort> last;
            int island=start;
            for (auto i=edges.front();;) {
                const auto& site=sites[i];
                auto deck=*bridges[i];
                deck.span.paved=true;
                if (!deck.span.ValidExtent() || (!spans.empty() && deck.span.level!=bridges[spans.front()]->span.level)) break;
                deck.passage=deck.span.Passage();
                if (fixed.PlacementConflict(map,deck.Declaration(rules,map,surface))) break;
                const bool reverse=site.to==island;
                const auto entry=At(deck.passage.ports[reverse].seam,deck.span.first);
                if (last) {
                    const auto axis=GridStep(last->facing),gap=entry.cell-last->cell;
                    if (axis+GridStep(entry.facing)!=Point{} || gap.x*axis.y!=gap.y*axis.x ||
                        gap.x*axis.x+gap.y*axis.y<=0) break;
                    auto guide=PathCurve::OpenGuide(Across(*last),Across(entry));
                    if (!Turns(guide,rules)) break;
                    chain.push_back({last->cell,entry.cell,std::move(guide)});
                }
                spans.push_back(i);
                last=At(deck.passage.ports[!reverse].seam,deck.span.first);
                island=reverse ? site.from : site.to;
                const auto& next=incident.at(island);
                if (next.size()==1) {
                    // Sample road demand once for the whole crossing.
                    if (!chain.empty() && spans.size()>2) {
                        if (Wants(std::min(sites[spans.front()].a,sites[spans.back()].a)))
                            runs.push_back(std::move(chain));
                        for (auto id : spans) {
                            separate.erase(PairOf(sites[id]));
                            throughDecks.insert(sites[id].a);
                        }
                    }
                    break;
                }
                if (next.size()!=2) break;
                i=next.front()==i ? next.back() : next.front();
            }
        }
        if (!FitHub(terrain,rules,clearance,sites,bridges,separate)) return;
        for (auto [edge,id] : separate) original.at(edge)=id;
        if (!accept()) {
            spokes.clear();
            legs.clear();
        }
        return;
    }
    if (original.size()!=n) return;
    struct Seat {
        std::size_t id;
        int change,level;
        CliffPort entry,exit;
    };
    std::vector<std::vector<Seat>> layers(n);
    for (std::size_t k=0;k<n;++k) {
        const int a=order[k],b=order[(k+1)%n];
        const IslandPair pair=std::minmax(a,b);
        if (!original.contains(pair)) return;
        const auto& before=sites[original.at(pair)];
        for (std::size_t i=0;i<sites.size();++i) {
            const auto& site=sites[i];
            if (PairOf(site)!=pair) continue;
            auto paved=*bridges[i];
            paved.span.paved=true;
            if (!paved.span.ValidExtent()) continue;
            paved.passage=paved.span.Passage();
            if (fixed.PlacementConflict(map,paved.Declaration(rules,map,surface))) continue;
            const auto port=[&](int side) {
                return Across(At(paved.passage.ports[side].seam,paved.span.first));
            };
            layers[k].push_back({i,SeatChange(before,site),paved.span.level,port(site.from!=a),port(site.from==a)});
        }
        if (layers[k].empty()) return;
    }
    // Cut the cycle at its narrowest domain. Condition on that seat,
    // then propagate compatible lanes along the chain, including the
    // last-to-first transition. Each two-bank fit is computed just once.
    std::ranges::rotate(layers,std::ranges::min_element(layers,{},[](const auto& v){return v.size();}));
    struct Link { std::size_t next; int turns; std::vector<Point> guide; };
    std::vector<std::vector<std::vector<Link>>> links(n);
    for (std::size_t k=0;k<n;++k) {
        const auto& target=layers[(k+1)%n];
        for (const auto& a : layers[k]) {
            auto& row=links[k].emplace_back();
            for (std::size_t j=0;j<target.size();++j) {
                const auto& b=target[j];
                if (a.level!=b.level) continue;
                PathCurve arm(0,profile);
                arm.ends_[0].socket=a.exit;
                arm.ends_[1].socket=b.entry;
                arm.guide_=PathCurve::OpenGuide(a.exit,b.entry);
                const auto turns=Turns(arm.guide_,rules);
                if (!turns) continue;
                bool fits=true;
                arm.VisitFootprint(rules,[&](Point p) {
                    if (fits && !FreeLane(terrain,fixed,clearance,a.level,p)) fits=false;
                });
                if (fits && !conflict(a.id,b.id)) row.push_back({j,*turns,std::move(arm.guide_)});
            }
        }
    }
    // Keep the Pareto frontier of disturbance and remaining bend
    // allowance. A cheap prefix may have spent the length needed for
    // the last corner. Neither a turn nor a bridge is counted twice.
    struct Label {
        int cost=0,turns=0,cells=0;
        std::vector<const Link*> route;
        auto Rank() const { return std::tuple{cost,turns,cells}; }
    };
    const BendRate rate{profile.cellsPerBend};
    const auto spare=[&](const Label& a){return a.cells-rate.minimum*a.turns;};
    const auto dominates=[&](const Label& a,const Label& b) {
        return a.Rank()<=b.Rank() && spare(a)>=spare(b);
    };
    std::optional<Label> best;
    for (std::size_t start=0;start<layers.front().size();++start) {
        using Layer=std::vector<std::vector<Label>>;
        Layer active(layers.front().size());
        active[start].emplace_back();
        for (std::size_t k=0;k<n;++k) {
            Layer next(layers[(k+1)%n].size());
            for (std::size_t i=0;i<active.size();++i) for (const auto& label : active[i]) {
                const auto& a=layers[k][i];
                for (const auto& link : links[k][i]) {
                    if (k+1==n && link.next!=start) continue;
                    Label l;
                    l.cost=label.cost+a.change+profile.lanes*link.turns;
                    l.turns=label.turns+link.turns;
                    l.cells=label.cells+sites[a.id].length+1+int(link.guide.size());
                    auto& dest=next[link.next];
                    if (std::ranges::any_of(dest,[&](const Label& prior){return dominates(prior,l);})) continue;
                    std::erase_if(dest,[&](const Label& prior){return dominates(l,prior);});
                    l.route=label.route;
                    l.route.push_back(&link);
                    dest.push_back(std::move(l));
                }
            }
            active=std::move(next);
        }
        for (const auto& l : active[start])
            if (rate.Fits(l.cells,l.turns) && (!best || l.Rank()<best->Rank())) best=l;
    }
    if (!best) return;
    for (std::size_t k=0;k<n;++k) {
        const auto& a=layers[k][best->route[(k+n-1)%n]->next];
        const auto& b=layers[(k+1)%n][best->route[k]->next];
        original.at(PairOf(sites[a.id]))=a.id;
        legs.push_back({Across(a.exit).cell,Across(b.entry).cell,best->route[k]->guide});
    }
    if (!accept()) legs.clear();
}

bool PathGraph::IslandRoads::Wants(Point at) const
{
    if (const auto it=demand.find(at);it!=demand.end()) return it->second;
    return int(CoordinateHash(at.x,at.y,seed)%100)<density;
}

// All branches of the same crossing use the same stop projection.
static std::optional<PathEnd> ProjectBankStop(const TerrainPlan& terrain,CliffPort mouth,int level,
    const FixedSpace& other,const std::set<Point>& clearance,const CliffRules& rules)
{
    const auto& profile=CliffRules::Highway();
    const auto step=GridStep(mouth.facing);
    const auto section=rules.CrossSection(profile.family,step);
    const auto free=[&](Point p){return FreeLane(terrain,other,clearance,level,p);};
    const auto full=[&](Point p) {
        return std::ranges::all_of(section,[&](Point offset){return free(p+offset);});
    };
    // Project the longest supported interval first. A terminal has
    // a rigid transverse frame. Leave the adjacent bank room to turn
    // if a full arm of the same width still fits on this dry run.
    auto station=mouth.cell+step;
    int rows=0;
    while (full(station)) { station=station+step; ++rows; }
    std::optional<PathEnd> longest;
    for (;rows>=BankApproach::ArmRows;--rows) {
        station=station-step;
        const auto terminal=PathEnd::Stop(terrain.levels,rules.PathFixtures(),profile.family,
            {station,mouth.facing^2,CliffPort::Center},free);
        if (!terminal || !full(terminal->socket.cell)) continue;
        if (!longest) longest=terminal;
        if (std::ranges::none_of(terminal->fixed->frames,[&](const auto& f) {
            return FixedSpaceProjection::CrowdsTurn(terrain.levels,terminal->Origin()+f.offset,
                [&](Point q){return other.room.flatArms.contains(q) || other.sockets.contains(q) || other.SurfaceBody(q);});
        })) return terminal;
    }
    return longest;
}

std::optional<PathCurve> PathGraph::BankArm(const TerrainPlan& terrain,const PathBridge& link,
    std::size_t side,const FixedSpace& other,const std::set<Point>& clearance,const CliffRules& rules)
{
    const auto& deck=link.span;
    const auto& profile=CliffRules::Highway();
    const auto mouth=At(link.passage.ports[side].seam,deck.first);
    const auto stop=ProjectBankStop(terrain,mouth,deck.level,other,clearance,rules);
    if (!stop) return {};
    PathCurve arm(0,profile);
    arm.ends_={*stop,PathEnd{mouth.cell,Across(mouth),&link.passage,side}};
    arm.level_=deck.level;
    arm.reasons_[0]="bank-service";
    arm.guide_=PathCurve::OpenGuide(arm.Entry(),arm.Exit());
    if (arm.guide_.empty()) return {};
    return arm;
}

void PathGraph::AddBankArm(TerrainPlan& terrain,PathCurve& arm,PathBridge& link,
    std::set<Point>& clearance,const CliffRules& rules)
{
    arm.ends_[1].fixed=&link.passage;
    // A preceding turn or tee may have absorbed or split a section.
    arm.id_=sections_.empty() ? 0 : sections_.back().Id()+1;
    arm.source_=routes_.size();
    if (JoinBankArm(terrain,arm,link.node,clearance,rules)) return;
    arm.nodes_={nextNode_++,link.node};
    services_.emplace(arm.source_,Service{&link,int(arm.ends_[1].port)});
    routes_.push_back({{arm.Id()}});
    originals_.push_back(arm);
    sections_.push_back(std::move(arm));
}

// Only an independent bridge needs its own approach to the network.
// Paired groups and intentionally separate coasts have their own links.
bool PathGraph::NeedsBankContact(const TerrainPlan& terrain) const
{
    return !terrain.levels.symmetry.Enabled() && !terrain.water.independentCoasts &&
        std::ranges::any_of(sections_,[](const auto& path){
            return path.Profile().family==BoundaryFamily::Highway;
        });
}

// Survey one and the same set of geometric contacts when choosing a
// bank and when fitting its physical turn or three-way junction.
std::vector<PathGraph::BankContact> PathGraph::BankContacts(const PathCurve& arm) const
{
    std::vector<BankContact> result;
    const auto& profile=arm.Profile();
    const auto& start=arm.Ends()[1];
    const auto step=GridStep(start.Mouth().facing);
    const auto cap=arm.Ends()[0].terminal;
    const auto at=cap+Point{step.x*(1+profile.lanes/2),step.y*(1+profile.lanes/2)};
    for (const auto& host : sections_) {
        if (host.Profile().family!=profile.family || host.Level()!=arm.Level() ||
            host.source_>=routes_.size() || host.Closed()) continue;
        const auto line=host.Guide();
        const auto hit=std::ranges::find(line,at);
        if (hit!=line.end() && hit!=line.begin() && hit+1!=line.end()) {
            const auto along=hit[1]-hit[0];
            if (along==hit[0]-hit[-1] && !(along.x*step.x+along.y*step.y)) {
                const int stub=2*(profile.lanes+CliffPortApproach);
                const auto gap=[&](Point p){return std::abs(at.x-p.x)+std::abs(at.y-p.y);};
                if (std::ranges::none_of(host.Ends(),[&](const PathEnd& tip) {
                    return tip.IsStop() && gap(tip.terminal)<=stub;
                })) result.push_back({host.Id(),at,-1});
            }
        }
        // A bend may take the place of a stop, never of a retained
        // crossing, ramp, branch, manual endpoint or shared section.
        const auto id=host.source_;
        if (routes_[id].size()!=1 || routes_[id].front().section!=host.Id() ||
            routes_[id].front().reverse || host.EndLevel(1)!=host.Level()) continue;
        for (int end : {0,1}) {
            const auto& tip=host.Ends()[end];
            if (!tip.IsStop() || (host.reasons_[end]!="island" && !services_.contains(id))) continue;
            const auto u=GridStep(tip.socket.facing);
            if (step.x*u.x+step.y*u.y) continue;
            // Either stop can be the one facing the side of the other
            // line. A bank arm has no commitment beyond this contact.
            // In the reverse case trim its free tail and retire the
            // local cap, keeping the original bridge mouth unchanged.
            const int gap=1+profile.lanes/2;
            const auto facing=tip.terminal+Point{u.x*gap,u.y*gap};
            const auto bank=arm.Guide();
            const bool reverse=std::ranges::find(bank,facing)!=bank.end();
            const auto corner=reverse ? facing : at;
            if (!reverse) {
                const auto d=tip.terminal-at;
                if (d.x*u.y!=d.y*u.x || d.x*u.x+d.y*u.y<0 ||
                    std::abs(d.x)+std::abs(d.y)>profile.lanes/2+CliffPortApproach) continue;
                if (hit==line.end() && tip.terminal!=at) continue;
            }
            result.push_back({host.Id(),corner,end});
        }
    }
    return result;
}

// Extend an approach into a straight host, or consume its short final
// stub when the two automatic stops actually describe one corner.
bool PathGraph::JoinBankArm(TerrainPlan& terrain,const PathCurve& arm,std::size_t node,
    std::set<Point>& clearance,const CliffRules& rules)
{
    auto& map=terrain.levels;
    const auto& profile=arm.Profile();
    const auto& start=arm.Ends()[1];
    const auto step=GridStep(start.Mouth().facing);
    const auto cap=arm.Ends()[0].terminal;
    for (const auto& [section,at,end]:BankContacts(arm)) {
        auto& host=Part(section);
        if (end<0) {
            PathCurve incoming(arm.Id(),profile);
            incoming.level_=arm.Level();
            incoming.ends_[0]=start;
            incoming.guide_.assign(arm.guide_.rbegin(),arm.guide_.rend());
            for (auto p=cap;p!=at;p=p+step) incoming.guide_.push_back(p);
            incoming.guide_.push_back(at);
            Proposal proposal{host.source_,std::move(incoming),at};
            auto edit=InsertJunction(map,proposal,rules.PathFixtures());
            if (edit.applied) {
                sections_.back().nodes_[0]=originals_.back().nodes_[0]=node;
                changes_.push_back(std::move(edit));
                return true;
            }
            continue;
        }
        const auto id=host.source_;
        const auto corner=at;
        PathCurve bend(host.Id(),profile);
        bend.level_=host.Level();
        bend.source_=id;
        bend.ends_=host.ends_;
        bend.ends_[end]=start;
        bend.nodes_=host.nodes_;
        bend.nodes_[end]=node;
        bend.reasons_[1-end]=host.reasons_[1-end];
        bend.guide_=PathCurve::OpenGuide(bend.Entry(),bend.Exit());
        if (Turns(bend.guide_,rules)!=1 || std::ranges::find(bend.guide_,corner)==bend.guide_.end()) continue;

        std::set<Point> prior,claimed;
        const auto keep=[&](Point p){prior.insert(p);};
        for (const auto* path : std::array<const PathCurve*,2>{&host,&arm}) {
            path->VisitFootprint(rules,keep);
            for (const auto& old : path->Ends()) if (old.IsStop())
                for (const auto& frame : old.fixed->frames) keep(old.Origin()+frame.offset);
        }
        const auto& fixed=map.fixtures.All();
        bool fits=true;
        bend.VisitFootprint(rules,[&](Point p) {
            if (!prior.contains(p) && !FreeLane(terrain,fixed,clearance,bend.Level(),p)) fits=false;
            claimed.insert(p);
        });
        if (!fits) continue;
        const auto& far=bend.Ends()[1-end];
        if (far.IsStop()) for (const auto& frame : far.fixed->frames) claimed.insert(far.Origin()+frame.offset);
        for (auto p : prior) if (!claimed.contains(p)) clearance.erase(p);
        clearance.insert(claimed.begin(),claimed.end());
        map.fixtures.Erase({FixtureId::PathNode,host.nodes_[end]});
        services_.erase(id);
        districts_.erase(id);
        originals_[id]=bend;
        host=std::move(bend);
        return true;
    }
    return false;
}

// Only accepted decks have physical nodes. Resolve by the actual
// mouths, never by the order in which the orbits were published.
bool PathGraph::BindIslandRoads(TerrainPlan& terrain,PathBridges& bridges,
    std::set<Point>& clearance,const CliffRules& rules)
{
    if (islandRoads_.order.empty() && islandRoads_.spokes.empty() && islandRoads_.legs.empty() && islandRoads_.runs.empty()) return false;
    auto& map=terrain.levels;
    const auto& profile=CliffRules::Highway();
    const auto surface=[&](Point p){return ReadBoundaryCell(map,terrain.wet,p);};
    const auto append=[&](PathCurve& line) {
        line.id_=sections_.empty() ? 0 : sections_.back().Id()+1;
        line.source_=routes_.size();
        routes_.push_back({{line.Id()}});
        originals_.push_back(line);
        sections_.push_back(std::move(line));
    };
    const auto bind=[&](std::span<const IslandRoads::Leg> legs,std::span<const Point> spokes) {
        if (legs.empty() && spokes.empty()) return false;
        std::set<Point> requested(spokes.begin(),spokes.end());
        for (const auto& leg : legs) {
            requested.insert(leg.from);
            requested.insert(leg.to);
        }
        struct Deck {
            PathBridge* target;
            PathBridge plan;
            FixedSpace space;
        };
        std::map<FixtureId,Deck> decks;
        std::map<Point,std::pair<Deck*,std::size_t>> ends;
        auto adjacent=map.fixtures;
        for (auto& link : bridges.spans) {
            const auto& span=link.span;
            if (!requested.contains(span.first) && !requested.contains(span.last)) continue;
            if (!link.optional || !link.fixture || !link.passage.ports.empty() ||
                span.paved || span.elevated || !span.Repairable()) return false;
            auto& deck=decks.emplace(*link.fixture,Deck{&link,link}).first->second;
            adjacent.Erase(*link.fixture);
            deck.plan.span.paved=true;
            deck.plan.passage=deck.plan.span.Passage();
            deck.plan.unserved={};
            deck.space=deck.plan.Declaration(rules,map,surface);
            ends.emplace(span.first,std::pair{&deck,0});
            ends.emplace(span.last,std::pair{&deck,1});
        }
        if (!std::ranges::all_of(requested,[&](Point p){return ends.contains(p);})) return false;
        const auto& other=adjacent.All();
        for (const auto& [id,deck] : decks) if (other.PlacementConflict(map,deck.space)) return false;
        const auto bindEnd=[&](PathCurve& line,int end,Point p) {
            const auto [deck,side]=ends.at(p);
            const auto& link=deck->plan;
            const auto mouth=At(link.passage.ports[side].seam,link.span.first);
            line.ends_[end]={p,Across(mouth),&link.passage,side};
            line.nodes_[end]=link.node;
            line.level_=link.span.level;
        };
        std::vector<PathCurve> lines;
        std::vector<std::pair<PathCurve,PathBridge*>> outer;
        for (const auto& leg : legs) {
            PathCurve line(0,profile);
            bindEnd(line,0,leg.from);
            bindEnd(line,1,leg.to);
            line.guide_=leg.guide;
            lines.push_back(std::move(line));
        }
        for (const auto& [p,port] : ends) if (!requested.contains(p)) {
            const auto [deck,side]=port;
            auto arm=BankArm(terrain,deck->plan,side,other,clearance,rules);
            if (!arm) return false;
            outer.emplace_back(std::move(*arm),deck->target);
        }
        if (spokes.size()==2) {
            PathCurve line(0,profile);
            bindEnd(line,0,spokes[0]);
            bindEnd(line,1,spokes[1]);
            line.guide_=PathCurve::OpenGuide(line.Entry(),line.Exit());
            if (!Turns(line.guide_,rules)) return false;
            lines.push_back(std::move(line));
        } else for (auto p : spokes) {
            PathCurve line(0,profile);
            bindEnd(line,0,p);
            line.ends_[1].socket={islandRoads_.hub,line.Entry().facing^2,CliffPort::Center};
            line.guide_=PathCurve::OpenGuide(line.Entry(),line.Exit());
            if (line.guide_.empty()) return false;
            lines.push_back(std::move(line));
        }
        const bool junction=spokes.size()>2;
        const auto fan=std::span(lines).subspan(legs.size());
        if (junction && !BindJunction(map,fan,rules.PathFixtures())) return false;
        FixedSpace space;
        if (junction) {
            const auto& joint=fan.front().Ends()[1];
            for (const auto& frame : joint.fixed->frames) space.Occupy(joint.Origin()+frame.offset);
        }
        const auto clear=[&](const PathCurve& line) {
            std::set<Point> claim;
            line.VisitFootprint(rules,[&](Point p){claim.insert(p);});
            for (const auto& end : line.Ends()) if (end.IsStop())
                for (const auto& frame : end.fixed->frames) claim.insert(end.Origin()+frame.offset);
            for (const auto p : claim) {
                if (space.body.contains(p) || !FreeLane(terrain,other,clearance,line.Level(),p)) return false;
                space.Occupy(p);
            }
            return true;
        };
        for (const auto& line : lines) if (!clear(line)) return false;
        for (const auto& [arm,link] : outer) if (!clear(arm)) return false;
        if (other.PlacementConflict(map,space)) return false;
        if (NeedsBankContact(terrain) && std::ranges::none_of(outer,[&](const auto& candidate) {
            return !BankContacts(candidate.first).empty();
        })) return false;
        // Publish the complete joint and its approaches at once. A leg
        // between two fixed nodes is never a withdrawable bank service.
        for (auto& [id,deck] : decks) {
            *deck.target=std::move(deck.plan);
            map.fixtures.Set(id,std::move(deck.space));
        }
        if (junction) ++nextNode_;
        clearance.insert(space.body.begin(),space.body.end());
        for (auto& line : lines) {
            for (auto& end : line.ends_) if (auto it=ends.find(end.terminal);it!=ends.end())
                end.fixed=&it->second.first->target->passage;
            append(line);
        }
        for (auto& [arm,link] : outer) AddBankArm(terrain,arm,*link,clearance,rules);
        return true;
    };
    // Bind exactly the connected components of the selected road plan.
    // The cycle shares a deck between successive legs. The junction and
    // independent through lines have disjoint deck sets, so an occupied
    // outer approach on one of them must not discard another crossing.
    const auto& roads=islandRoads_;
    if (roads.order.empty()) {
        bool bound=false;
        for (const auto& run : roads.runs) bound|=bind(run,{});
        bound|=bind({},roads.spokes);
        for (const auto& leg : roads.legs)
            bound|=bind(std::span(&leg,1),{});
        return bound;
    }
    if (bind(roads.legs,{})) return true;

    // The obligatory bridges keep their walking geometry even if only
    // independent local highways fit. These provisional lines were
    // selected on flat shelves before the physical survey.
    bool changed=false;
    for (auto& line : islandRoads_.local) {
        FixedSpace space;
        line.VisitFootprint(rules,[&](Point p){space.Occupy(p);});
        for (const auto& end : line.ends_) for (const auto& frame : end.fixed->frames)
            space.Occupy(end.Origin()+frame.offset);
        const auto& other=map.fixtures.All();
        if (other.PlacementConflict(map,space) || !std::ranges::all_of(space.body,[&](Point p){
            return FreeLane(terrain,other,clearance,line.Level(),p);
        })) continue;
        clearance.insert(space.body.begin(),space.body.end());
        line.nodes_={nextNode_++,nextNode_++};
        append(line);
        changed=true;
    }
    return changed;
}
}
