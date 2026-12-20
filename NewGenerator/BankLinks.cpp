#include "BankLinks.h"
#include "GroundBridge.h"

#include <bit>
#include <cmath>
#include <fstream>
#include <numeric>
#include <stdexcept>

namespace NewGenerator
{
BankNetwork BankNetwork::Survey(const MapDomain& map,const WaterPlan& water,
    const std::function<BoundarySurfaceCell(Point)>& surface)
{
    BankNetwork network;
    if (!water.primary.empty()) {
        for (std::size_t i=0;i<water.primary.size();++i) {
            network.land.push_back(RegionInterior(water.primary[i].rims,map.Extent()));
            network.group.push_back(water.settlement.coasts.at(i).link);
        }
    } else if (water.settlement.connectivity>50 && !water.regions.empty()) {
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
        const auto local=map.LocalSize();
        const int minimum=std::max(400,(2*local.width-1)*local.height/28);
        for (auto& part : RegionComponents(floor)) if (RegionArea(map,part)>=minimum) {
            network.land.push_back(std::move(part));
            network.group.push_back(1);
        }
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

struct CrossingForest {
    std::vector<BankApproach> sites;
    int exposed=0,totalSpan=0;
    CrossingForest(const Labels& link,std::span<const BankApproach> choices) {
        Labels parent(link.size());
        std::iota(parent.begin(),parent.end(),0);
        const auto root=[&](int n){while (parent[n]!=n) n=parent[n]; return n;};
        for (const auto& site : choices) {
            if (link[site.from]!=link[site.to]) continue;
            const int u=root(site.from),v=root(site.to);
            if (u==v || std::ranges::any_of(sites,[&](const auto& prior){
                return prior.Overlaps(site.a,site.b,BankApproach::Apron);
            })) continue;
            sites.push_back(site);
            parent[u]=v;
            exposed+=BankApproach::HalfWidth-site.slack;
            totalSpan+=site.length;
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

CurveRegionValues IslandBankValues(const MapDomain& map,const WaterPlan& plan)
{
    std::vector<CurveRegionSource> sources;
    for (const auto& island : plan.primary) {
        // A macro bend may move past the original coast by more than
        // the depth of a landing. Keep the original identity, but use
        // the current closed guide wherever that identity is unambiguous.
        std::span<const Contour> land=island.rims;
        if (map.symmetry.Enabled()) for (const auto& shore : plan.shores) {
            const auto ring=std::span(&shore,1);
            if (shore.closed && Covers(ring,island.center)) { land=ring; break; }
        }
        sources.push_back({int(sources.size()+1),land});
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

std::vector<std::vector<std::size_t>> SelectIslandCrossings(const MapDomain& map,const WaterPlan& plan,
    std::span<const BankApproach> choices,const std::function<bool(std::size_t,std::size_t)>& conflict,
    const std::function<bool(std::span<const std::size_t>)>& connects)
{
    const auto& action=map.symmetry;
    const auto& coasts=plan.settlement.coasts;
    const int count=int(coasts.size()),members=count/action.order;
    const int residential=members*action.order;
    const bool ring=action.order>2 && count==residential &&
        plan.settlement.connectivity>=WaterPlan::FullConnectivity;
    const auto peer=[&](int id,int k) {
        return id>residential ? id : 1+(id-1+k*members)%residential;
    };
    using Edge=std::pair<int,int>;
    const auto key=[](int a,int b)->Edge { return std::minmax(a,b); };
    std::map<Edge,std::vector<std::size_t>> catalogue;
    std::vector<int> pressure(choices.size());
    for (std::size_t i=0;i<choices.size();++i) {
        const auto& s=choices[i];
        if (s.from==s.to || coasts[s.from-1].link!=coasts[s.to-1].link) continue;
        // Without common land the outer ring follows the original
        // angular order. Never skip a bank or span a foreign group.
        if (ring) {
            const int gap=std::abs(s.from-s.to);
            if (gap!=1 && gap!=count-1) continue;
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
            (count!=residential || action.order!=2 || peer(s.from,1)!=s.to)) continue;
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
    using Access=std::array<std::vector<int>,2>;
    std::vector<Access> routes;
    for (const auto& s : choices) {
        auto& route=routes.emplace_back(s.access);
        for (int end=0;end<2;++end) if (route[end].empty()) {
            const int id=end ? s.to : s.from;
            const auto measure=[&](Point start) {
                const auto d=start-(end ? s.b : s.a);
                route[end].push_back(int(std::lround(std::hypot(d.x,d.y))));
            };
            for (const auto& slot : plan.settlement.slots) if (slot.island==id) measure(slot.target);
            if (route[end].empty()) measure(plan.primary[id-1].center);
        }
    }
    const auto imbalance=[&](std::size_t i,std::size_t j,bool reversed) {
        const auto& a=routes[i];
        const auto& b=routes[j];
        int trip=0,approach=0;
        // Compare the same pair of player slots. A shorter deck can
        // compensate a longer approach but cannot excuse a missing one.
        for (std::size_t u=0;u<a[0].size();++u) for (std::size_t v=0;v<a[1].size();++v) {
            const int du=a[0][u]-b[reversed].at(u);
            const int dv=a[1][v]-b[!reversed].at(v);
            trip=std::max(trip,std::abs(du+choices[i].length-choices[j].length+dv));
            approach=std::max({approach,std::abs(du),std::abs(dv)});
        }
        return std::pair{trip,approach};
    };
    struct Group {
        std::vector<std::size_t> sites;
        int error=0,slack=BankApproach::HalfWidth,length=0,drift=0,pressure=0;
        std::pair<int,int> travel{};
    };
    std::vector<Group> groups;
    for (const auto& [edge,sites] : catalogue) {
        // Generate each orbit only from its lowest numbered pair of
        // banks. Non-grid images are always measured from this one pair.
        bool representative=true;
        for (int k=1;k<action.order;++k)
            if (key(peer(edge.first,k),peer(edge.second,k))<edge) representative=false;
        if (!representative) continue;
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
        for (auto i : sites) {
            const auto& s=choices[i];
            Group group;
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
                    return std::tuple{worst,travel,error,pressure[j],-t.slack,j};
                };
                auto j=i;
                if (pair!=edge) {
                    auto candidates=list->second;
                    std::ranges::sort(candidates,{},rank);
                    const auto found=std::ranges::find_if(candidates,[&](auto index) {
                        return std::ranges::none_of(group.sites,[&](auto p){return overlap(p,index);});
                    });
                    if (found==candidates.end()) break;
                    j=*found;
                }
                const auto fit=rank(j);
                const auto& t=choices[j];
                if (k && pair==edge) {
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
                group.error=std::max(group.error,std::get<2>(fit));
                group.pressure=std::max(group.pressure,pressure[j]);
                group.slack=std::min(group.slack,t.slack);
                group.length=std::max(group.length,t.length);
                if (!plan.approaches.empty()) {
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
        return std::tuple{between,worst,g.travel,g.pressure,g.error,g.drift,-g.slack,g.length,g.sites.front()};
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
            // The forest (or one simple ring) has no parallel edges.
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
                return std::ranges::any_of(prior,[&](auto j){return overlap(i,j);});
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
    std::map<int,int> roots;
    for (int id=1;id<=count;++id) {
        auto r=id;
        while (parent[r]!=r) r=parent[r];
        const auto [it,added]=roots.try_emplace(coasts[id-1].link,r);
        if (!added && it->second!=r) {
            const auto p=plan.primary[id-1].center;
            throw std::runtime_error("no complete group of corresponding "+
                std::string(plan.approaches.empty() ? "bank approaches" : "bridge sites")+
                " for island "+std::to_string(id)+" at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
        }
    }
    return selected;
}

// A prospective seat has three lanes and two deep, dry aprons. It is
// measured from the directed coast before relief or highways can consume
// the last crossing. This reserves bridge geometry only. The final span
// and any walking route are still selected against the actual banks.
void WaterPlan::SurveyApproaches(const HeightField& map)
{
    if (!settlement.JoinsIslands()) return;
    const auto wet=DescribeWaterOwners(map,*this);
    const auto coast=IslandBankValues(map,*this);
    const auto source=[&](Point p) {
        if (!map.InsideLocalSize(p,0) || wet[map.Index(p)]) return 0;
        return coast[map.Index(p)];
    };
    std::vector<BankApproach> choices;
    const int reach=BankApproach::Apron;
    for (const auto& rim : shores) for (auto edge : rim.Edges()) {
        auto a=edge.high;
        const auto step=Direction[edge.outward];
        const int from=source(a);
        if (!from || step.x+step.y<0) continue;
        auto b=a+step;
        if (!map.Contains(b) || !wet[map.Index(b)]) continue;
        while (map.Contains(b) && wet[map.Index(b)]) b=b+step;
        if (!map.Contains(b)) continue;
        const int to=source(b);
        if (!to || from==to) continue;
        if (map.symmetry.Enabled()) {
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
        if (fits) choices.push_back({a,b,from,to,gap.x+gap.y});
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
    std::ranges::sort(choices,{},[](const auto& item){return std::tuple{-item.slack,item.length,item.a};});
    if (map.symmetry.Enabled()) {
        for (const auto& group : SelectIslandCrossings(map,*this,choices))
            for (const auto i : group) approaches.push_back(choices[i]);
        return;
    }
    AssignReachableTeams(*this,choices);
}

bool BankApproach::Overlaps(Point first,Point last,int margin) const
{
    const int x=margin+(a.x==b.x ? HalfWidth : Apron);
    const int y=margin+(a.y==b.y ? HalfWidth : Apron);
    return first.x<=b.x+x && last.x>=a.x-x && first.y<=b.y+y && last.y>=a.y-y;
}
}
