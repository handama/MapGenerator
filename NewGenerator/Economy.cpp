#include <iostream>
#include "Gameplay.h"
#include "GameplaySymmetry.h"
#include "FreeResources.h"
#include "MineralGeometry.h"
#include "StudioRandom.h"
#include "ResourceIslands.h"
#include "../MapGenerator/MapGenBridgeTiles.h"
#include "../MapGenerator/MapGenHillSurface.h"
#include "TerrainRules/ScenarioRules.h"
#include "TerrainRules/CliffRules.h"
#include "TerrainRules/WalkConnectivity.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <numeric>
#include <numbers>
#include <queue>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
constexpr int MaximumWildFields=4;
constexpr int NoRoute=std::numeric_limits<int>::max()/2;
double YieldFraction(int budget) { return std::min(1.,budget/2750.); }
// The CLI's 0..100 slider is encoded in legacy half units (55/2
// per point). Decode the nominal cash value before pricing any land.
// One draw for the map keeps every seat's purchasing power identical.
struct MineralBudget {
    int nominal,lower,upper,home,share;
    // Highest observed value ratio in the 22 original handama YRMs:
    // Eight Gates Isle has 280000 gems and 160000 gold.
    static constexpr int Gold=4,Gems=7;
    static int GemLimit(int gold) { return gold*Gems/Gold; }
    int mix;
    static constexpr int Unit=MineralPrice(true);
    static int OutsideFloor(int base) { return (3*base+4)/5; }
    explicit MineralBudget(int budget,std::uint32_t seed)
    {
        nominal=int(std::lround(100*YieldFraction(budget)))*1000;
        lower=nominal*9/10;
        upper=nominal*11/10;
        const int low=(lower+Unit-1)/Unit,high=upper/Unit;
        home=(low+int(CoordinateHash(1,0,seed^0x4d494e45u)%(high-low+1)))*Unit;
        share=60+int(CoordinateHash(0,1,seed^0x4d494e45u)%141);
        mix=int(StudioRandom(seed,"mineral-mix")()*(Gems+1));
    }
    int Outside(int base) const {
        return std::clamp((share*base+50)/100,OutsideFloor(base),base*2);
    }
};

// Estimate the number of deposits for a compact field from the
// smoothed frame of a cell with six neighbours. Every actual price
// below is computed from the full neighbourhood, including its rim.
int DepositsFor(int cash,bool gems) {
    constexpr int frame=MapGenOre::SmoothData(7);
    const int income=MineralPrice(gems)*frame;
    return (cash+income-1)/income+int(std::ceil(std::sqrt(double(cash)/income)));
}
int FieldRadius(int size) { return std::max(1,int(std::ceil(std::sqrt(size/std::numbers::pi)))); }
// A deposit on a shelf edge needs up to a half disk of growing room.
// Use that radius both to price its catchment and to bound its frontier.
int FieldReach(int size) { return std::max(1,int(std::ceil(std::sqrt(2.*size/std::numbers::pi)))); }
int Nearest(const PlayableMap::AccessCosts& distance,std::size_t i) {
    int owner=-1,best=NoRoute;
    for (int a=0;a<int(distance.size());++a) if (distance[a][i]<best) {
        best=distance[a][i];
        owner=a;
    }
    return owner;
}
int Square(int x) { return x*x; }
int Dist2(Point a,Point b) { return Square(a.x-b.x)+Square(a.y-b.y); }
std::string Where(Point p) { return "("+std::to_string(p.x)+","+std::to_string(p.y)+")"; }
std::ofstream Open(const std::filesystem::path& dir,const char* file,const char* header)
{
    std::ofstream out;
    if (!dir.empty()) {
        out.exceptions(std::ios::failbit|std::ios::badbit);
        out.open(dir/file);
        out<<header<<'\n';
    }
    return out;
}

struct Origin {
    Point p,u,v;
    Point operator()(Point delta) const {
        return {p.x+delta.x*u.x+delta.y*v.x,p.y+delta.x*u.y+delta.y*v.y};
    }
};

// Allocate exterior lots with lower bounds. A coastal player may have
// very little land in the unweighted walking Voronoi diagram even when
// there is ample room on the same island. Reassign surplus by the extra
// trip from the receiving base. Never cross an unreachable barrier.
void BalanceDistricts(const PlayableMap::AccessCosts& cost,std::vector<int>& district,
    std::span<const int> owner,const MineralBudget& money,const std::vector<bool>& reserved)
{
    const int n=int(cost.size());
    if (n<2 || !money.home) return;
    std::vector<int> count(n),room(n),group(n),goal(n),plots(n);
    for (std::size_t i=0;i<district.size();++i) {
        const int a=district[i];
        if (a<0 || a>=n) continue;
        if (owner[i]>=0) { ++plots[a]; continue; }
        ++count[a];
        int participants=0;
        for (int b=0;b<n;++b) if (cost[b][i]!=NoRoute) ++participants;
        for (int b=0;b<n;++b) if (cost[b][i]!=NoRoute) {
            ++room[b];
            group[b]=participants;
        }
    }
    std::vector<int> order;
    for (int a=0;a<n;++a) {
        // Preserve the nearby land needed for home extensions. When
        // the full grant cannot fit even at gem density, transfer land
        // for the guarantee alone. Surplus remains with its nearest base.
        const int available=room[a]/std::max(1,group[a]);
        const int request=money.Outside(money.home);
        const bool tight=plots[a]<DepositsFor(money.home,true) || available<DepositsFor(request,true);
        goal[a]=std::min(available,DepositsFor(tight ? MineralBudget::OutsideFloor(money.home) : request,false));
        if (count[a]<goal[a]) order.push_back(a);
    }
    std::ranges::sort(order,{},[&](int a){return count[a]-goal[a];});
    for (auto a : order) {
        std::vector<std::size_t> market;
        for (std::size_t i=0;i<district.size();++i) {
            const auto b=district[i];
            if (b<0 || b>=n || b==a || count[b]<=goal[b] || owner[i]>=0 || reserved[i] || cost[a][i]==NoRoute) continue;
            market.push_back(i);
        }
        std::ranges::sort(market,{},[&](auto i) {
            const auto trip=cost[a][i];
            return std::tuple{trip-cost[district[i]][i],trip,i};
        });
        for (auto i : market) {
            auto& b=district[i];
            if (count[a]>=goal[a]) break;
            if (count[b]<=goal[b]) continue;
            --count[b];
            b=a;
            ++count[a];
        }
    }
}

// A large clearance at each centre can still leave only a thin strip
// common to the actual plots. Measure the connected room around an
// anchor in field coordinates, without placing or pricing any deposits.
struct FieldRoom {
    std::vector<int> marks;
    std::vector<Point> queue;
    int stamp=0;
    int Measure(int half,int target,const auto& open)
    {
        const int side=2*half+1;
        const auto index=[&](Point p){return (p.y+half)*side+p.x+half;};
        if (int(marks.size())<side*side) marks.resize(side*side);
        marks[index({})]=++stamp;
        queue.assign(1,Point{});
        for (std::size_t i=0;i<queue.size();++i) for (auto d : Direction) {
            const auto q=queue[i]+d;
            if (Dist2(q,{})>half*half) continue;
            if (std::exchange(marks[index(q)],stamp)==stamp || !open(q)) continue;
            queue.push_back(q);
            if (int(queue.size())>=target) return target;
        }
        return int(queue.size());
    }
};

// Measure the committed flat, including its roads. A cliff beyond a
// missing ramp is still useful diagnostic information, but never earns
// a preference in a player's district. Higher shelves are independent
// even when a starting area occupies the foot of the same ridge.
struct MineralShelves {
    struct Shelf {
        Point at;
        int level,area=0,open=0,field=-1;
        bool settled=false,through=false;
    };
    std::vector<int> label;
    std::vector<Shelf> components;
    MineralShelves(const MapDomain& map,std::span<const MapCell> cells,std::span<const int> walk,
        std::span<const int> wet,std::span<const int> offshore,int floor,
        std::span<const StartPlot> starts,const PlayableMap::AccessCosts& routes,
        std::span<const int> district,const std::vector<bool>& reserved)
        : label(cells.size(),-1)
    {
        const auto flat=[&](Point p,std::size_t i) {
            const auto& c=cells[i];
            return !c.slope && c.elevation>=floor+4 && walk[i]==c.elevation &&
                (wet.empty() || !wet[i]) && !offshore[i] && map.InsideLocalSize(p,c.elevation);
        };
        std::vector<Point> queue;
        for (int y=1;y<map.Extent();++y) {
            const auto [lo,hi]=map.AxisRange(y);
            for (int x=lo;x<=hi;++x) {
                const Point at{x,y};
                const auto index=map.Index(at);
                if (label[index]>=0 || !flat(at,index)) continue;
                const int id=int(components.size());
                auto& shelf=components.emplace_back(Shelf{at,walk[index]});
                label[index]=id;
                queue.assign(1,at);
                for (std::size_t k=0;k<queue.size();++k) {
                    const auto p=queue[k];
                    const auto i=map.Index(p);
                    ++shelf.area;
                    if (district[i]>=0 && !reserved[i]) ++shelf.open;
                    // A through route already gives this shelf a role.
                    // No trace is selected, marked or protected.
                    for (std::size_t a=0;a<starts.size() && !shelf.through;++a) {
                        if (routes[a][i]==NoRoute) continue;
                        for (std::size_t b=0;b<a;++b) {
                            const int trip=routes[a][map.Index(starts[b].at)];
                            if (trip!=NoRoute && routes[a][i]+routes[b][i]==trip) {
                                shelf.through=true;
                                break;
                            }
                        }
                    }
                    for (auto d : Direction) {
                        const auto q=p+d;
                        if (!map.Contains(q)) continue;
                        const auto j=map.Index(q);
                        if (label[j]>=0 || walk[j]!=shelf.level || !flat(q,j)) continue;
                        label[j]=id;
                        queue.push_back(q);
                    }
                }
            }
        }
        for (const auto& start : starts) {
            const int id=label[map.Index(start.at)];
            if (id>=0) components[id].settled=true;
        }
    }
    struct Coverage {
        int added=0,idle=0,area=0,level=0;
    };
    // Several rotated sites can belong to the same summit. Only the
    // first deposit on each distinct unoccupied summit adds a destination.
    Coverage Measure(const MapDomain& map,std::span<const Point> sites,int minimum) const {
        Coverage result;
        std::array<int,MapGenControls::MaximumPlayers> seen{};
        for (auto p : sites) {
            const int id=label[map.Index(p)];
            if (id<0) continue;
            const auto& s=components[id];
            if (s.settled || s.field>=0 || s.area<MinimumMainPlateauArea || s.open<minimum) continue;
            const auto end=seen.begin()+result.added;
            if (std::find(seen.begin(),end,id)!=end) continue;
            seen[result.added++]=id;
            result.idle+=!s.through;
            result.area+=s.open;
            result.level+=s.level;
        }
        return result;
    }
    void Record(std::size_t i,int field) {
        const int id=label[i];
        if (id>=0 && components[id].field<0) components[id].field=field;
    }
    void Save(const std::filesystem::path& stages) const {
        if (stages.empty()) return;
        auto out=Open(stages,"mineral-shelves.tsv","x\ty\tlevel\tarea\teligible-cells\tsettled\tthrough\tfield");
        for (const auto& s : components) if (s.area>=MinimumMainPlateauArea)
            out<<s.at.x<<'\t'<<s.at.y<<'\t'<<s.level<<'\t'<<s.area<<'\t'<<s.open<<'\t'
                <<s.settled<<'\t'<<s.through<<'\t'<<s.field<<'\n';
    }
};
}

std::vector<std::vector<int>> PlayableMap::PlayerDistances(std::span<const std::uint8_t> slopes) const
{
    std::vector<std::vector<int>> out;
    if (objects.starts.empty()) return out;
    const auto graph=Walking(slopes);
    for (const auto& base : objects.starts) out.push_back(graph.Distances(base.at,NoRoute));
    return out;
}

bool PlayableMap::MineralGround(Point p,std::size_t i) const
{
    const auto& cell=cells[i];
    return !cell.slope && walkable[i]==cell.elevation &&
        // A mineral overlay with its own land type is converted even
        // on a road or a rough tile. Test the future overlay footprint.
        domain.InsideLocalSize(p,cell.elevation) && MinimumClearLevel(domain,rules,cells,p)<=cell.elevation &&
        Visible(p,cell.elevation);
}

void PlayableMap::Block(Point at)
{
    Reserve(at);
    walkable[domain.Index(at)]=MapDomain::Outside;
    space.obstacles.insert(at);
}

namespace
{
struct ExteriorSite {
    int last=0,steps=0,cost=0;
};
struct ExteriorOrbit {
    int last,cost;
    std::array<Point,MapGenControls::MaximumPlayers> sites{};
    auto Rank() const { return std::tuple{-last,cost,sites.front()}; }
};

// A mine rotates about a cell, a building about its native foundation
// centre. Only an entire orbit with the corresponding actual owners can
// be exchanged for cells of a provisional plot.
std::vector<std::vector<ExteriorOrbit>> ExteriorOrbits(const MapDomain& map,PlayerOrbits players,
    std::span<const int> district,std::span<const ExteriorSite> offers,const TechType* type)
{
    std::vector<std::vector<ExteriorOrbit>> groups(players.members);
    if (offers.empty()) return groups;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x=lo;x<=hi;++x) {
            const Point p{x,y};
            const auto i=map.Index(p);
            const int a=district[i];
            if (a<0 || a>=players.members || !offers[i].last) continue;
            ExteriorOrbit group{offers[i].last,0};
            int near=NoRoute,far=0;
            for (int k=0;k<players.order && group.last;++k) {
                const auto q=group.sites[k]=type ? map.symmetry.Foundation(p,type->width,type->height,k)
                    : map.symmetry.Map(p,k);
                if (!map.Contains(q)) { group.last=0; break; }
                const auto j=map.Index(q);
                const auto& peer=offers[j];
                if (!peer.last || district[j]!=players.Slot(a,k)) { group.last=0; break; }
                group.last=std::min(group.last,peer.last);
                group.cost=std::max(group.cost,peer.cost);
                near=std::min(near,peer.steps);
                far=std::max(far,peer.steps);
                if (type) for (int t=0;t<k;++t)
                    if (!IndependentFoundations(q,group.sites[t],type->width,type->height)) group.last=0;
            }
            if (group.last) {
                group.cost=std::max(group.cost,far-near);
                groups[a].push_back(group);
            }
        }
    }
    for (auto& g : groups) std::ranges::sort(g,{},&ExteriorOrbit::Rank);
    return groups;
}
}

// A starting area's growth can consume the entire walkable shelf on one
// side of a bridge. Price all common prefixes in a single pass. A point
// with last-use n remains available up to (and including) area n. Eroding
// this scalar field by one cell gives the last use of an intact 3x3 mine
// neighbourhood. An intervening road may be walked but cannot hold ore.
PlayableMap::GrowthPlan PlayableMap::GrowthLimit(const AccessCosts& costs,std::span<const int> until,int area,
    const PlayOptions& options)
{
    constexpr int core=MapGenControls::MinimumStartingArea;
    const int budget=options.ore;
    const int count=int(costs.size());
    const PlayerOrbits formation(domain,count);
    const bool symmetric=formation.order>1;
    GrowthPlan plan{area,{}};
    const auto islands=UnownedIslands();
    std::vector<int> district(cells.size(),-1);
    Each([&](Point p,std::size_t i) {
        if (!islands[i] && MineralGround(p,i) && FreeFlat(p,cells[i].elevation))
            district[i]=Nearest(costs,i);
    });
    const MineralBudget money(budget,seed);
    std::vector<std::vector<int>> supply(count,std::vector<int>(area+1));
    std::vector<int> open(count);
    std::vector<Point> anchor(count);
    std::vector<ExteriorSite> rings(symmetric && budget ? cells.size() : 0);
    std::vector<bool> frontage(cells.size());
    const int wildRadius=int(std::sqrt(area))+14;
    Each([&](Point p,std::size_t i) {
        const int id=district[i];
        if (id<0 || until[i]<core) return;
        int last=until[i];
        bool clear=true;
        for (int d=0;d<8;++d) {
            const auto q=p+GridStep(d);
            if (!domain.Contains(q)) { clear=false; continue; }
            const auto j=domain.Index(q);
            if (district[j]!=id || cells[j].elevation!=cells[i].elevation) clear=false;
            if (district[j]>=0 && district[j]<id) return; // inter-district gap
            last=std::min(last,until[j]);
        }
        frontage[i]=true;
        ++supply[id][last];
        if (!rings.empty() && clear && last>=core) {
            const auto steps=costs[id][i];
            rings[i]={last,steps,std::abs(steps-wildRadius)};
        }
        if (clear && last>open[id]) {
            open[id]=last;
            anchor[id]=p;
        }
    });
    // A neutral objective needs a buildable foundation outside the
    // starting plots. Price the smallest actual foundation on the same
    // growth prefixes as the ore. Its entrance is a reachability query,
    // never a reserved route. Keep one productive ore ring independent.
    std::vector<int> lotUntil(count),loss(count,NoRoute);
    std::vector<Point> lot(count);
    std::vector<ExteriorSite> foundations(symmetric && options.technology ? cells.size() : 0);
    const auto& type=*std::ranges::min_element(TechTypes,{},[](const auto& t){return t.width*t.height;});
    std::optional<LocalWalkGraph> graph;
    if (options.technology) {
        graph.emplace(Walking());
        const int desired=int(std::sqrt(area))+8;
        Each([&](Point p,std::size_t i) {
            const int id=district[i];
            if (id<0 || until[i]<core || (!symmetric && until[i]<lotUntil[id])) return;
            int last=until[i];
            const int z=cells[i].elevation;
            for (int x=0;x<type.width;++x) for (int y=0;y<type.height;++y) {
                const auto q=p+Point{x,y};
                if (!domain.Contains(q)) return;
                const auto j=domain.Index(q);
                if (district[j]!=id || cells[j].elevation!=z || space.floorGoals.contains(int(j))) return;
                const auto delta=q-anchor[id];
                if (!symmetric && budget && open[id]>=core && std::max(std::abs(delta.x),std::abs(delta.y))<=1) return;
                last=std::min(last,until[j]);
            }
            if (last<core || (!symmetric && last<lotUntil[id])) return;
            int own=NoRoute,other=NoRoute;
            for (auto q : type.Entrances(p)) {
                if (!domain.InsideLocalSize(q,z)) continue;
                const auto j=domain.Index(q);
                if (walkable[j]!=z || cells[j].slope || islands[j]) continue;
                own=std::min(own,costs[id][j]);
                for (int a=0;a<count;++a) if (a!=id) other=std::min(other,costs[a][j]);
            }
            if (own>=other) return;
            const int cost=std::abs(own-desired)+std::max(0,own+SharedRouteTolerance-other);
            if (symmetric) { foundations[i]={last,own,cost}; return; }
            if (last==lotUntil[id] && cost>=loss[id]) return;
            if (!graph->AllowsRemoval(type.Foundation(p))) return;
            lotUntil[id]=last;
            lot[id]=p;
            loss[id]=cost;
        });
    }
    if (symmetric) {
        auto mines=ExteriorOrbits(domain,formation,district,rings,nullptr);
        const auto first=MineralBudget::OutsideFloor(money.home);
        const int want=std::max(9,DepositsFor(first,true));
        const int reach=FieldReach(want);
        FieldRoom parcel;
        std::vector<bool> constrained(formation.members);
        for (int m=0;m<formation.members;++m) {
            auto& offers=mines[m];
            std::tuple<int,int,int,int> best{};
            std::size_t selected=0;
            for (std::size_t j=0;j<offers.size();++j) {
                const auto& offer=offers[j];
                if (std::get<0>(best)==want && std::get<1>(best)==want) break;
                int total=want,free=want;
                for (int k=0;k<formation.order;++k) {
                    const auto p=offer.sites[k];
                    const int a=formation.Slot(m,k),z=cells[domain.Index(p)].elevation;
                    const auto v=p-objects.starts[a].at;
                    const int vv=Dist2(v,{});
                    const auto room=[&](Point d) {
                        const auto q=p+d;
                        if (!domain.Contains(q)) return false;
                        const auto i=domain.Index(q);
                        if (!frontage[i] || district[i]!=a || cells[i].elevation!=z) return false;
                        const auto u=q-objects.starts[a].at;
                        const std::int64_t along=u.x*v.x+u.y*v.y;
                        return along>0 && along*along>std::int64_t(StartPlot::DiskSquared(area))*vv;
                    };
                    total=std::min(total,parcel.Measure(reach,want,room));
                    if (total<std::get<0>(best)) break;
                    const int openGround=int(std::ranges::count_if(parcel.queue,[&](Point d){
                        return until[domain.Index(p+d)]>=area;
                    }));
                    free=std::min(free,openGround);
                }
                const auto score=std::tuple{total,free,offer.last,-offer.cost};
                if (score>best) { best=score; selected=j; }
            }
            // The limiting copy has to borrow plot fringe to make the
            // exterior grant. Its best connected parcel is scarce even
            // when many individual 3 x 3 anchor rings are available.
            constrained[m]=!offers.empty() && std::get<1>(best)<want;
            if (selected) std::rotate(offers.begin(),offers.begin()+selected,offers.begin()+selected+1);
        }
        auto lots=ExteriorOrbits(domain,formation,district,foundations,&type);
        std::vector<int> priority(formation.members);
        std::iota(priority.begin(),priority.end(),0);
        std::ranges::stable_sort(priority,{},[&](int a){return lots[a].size();});
        auto trace=Open(stages,"starting-orbits.tsv",
            "player\trings\tfoundations\tmine-x\tmine-y\tlast-mine\tlot-x\tlot-y\tlast-tech");
        for (int m : priority) {
            // Within an orbit the districts of different owners are disjoint.
            // Compare the latest joint prefix, then the worst approach cost.
            const ExteriorOrbit* mine=mines[m].empty() ? nullptr : &mines[m].front();
            const ExteriorOrbit* lotGroup=nullptr;
            // A technology foundation can move among many full-prefix
            // sites. Prefer retaining the measured parcel over a smaller
            // neighbouring ring that happens to need fewer plot cells.
            std::tuple<bool,int,int> best{};
            for (const auto& choice : lots[m]) {
                if (std::get<0>(best) && choice.last<std::get<1>(best)) break;
                const auto independent=[&](const ExteriorOrbit& field) {
                    for (int k=0;k<formation.order;++k) {
                        const auto d=field.sites[k]-choice.sites[k];
                        if (d.x>=-1 && d.x<=type.width && d.y>=-1 && d.y<=type.height) return false;
                    }
                    return true;
                };
                const auto partner=std::ranges::find_if(mines[m],independent);
                const bool kept=!constrained[m] || partner==mines[m].begin();
                const auto rank=std::tuple{kept,partner==mines[m].end() ? (mines[m].empty() ? choice.last : 0)
                    : std::min(choice.last,partner->last),-choice.cost};
                if (lotGroup && rank<=best) continue;
                bool legal=true;
                for (int k=0;k<formation.order && legal;++k) {
                    const auto p=choice.sites[k];
                    for (int b=0;b<count;++b) if (lotUntil[b] &&
                        !IndependentFoundations(p,lot[b],type.width,type.height)) legal=false;
                    if (legal && !graph->AllowsRemoval(type.Foundation(p))) legal=false;
                }
                if (!legal) continue;
                lotGroup=&choice;
                mine=partner==mines[m].end() ? nullptr : &*partner;
                best=rank;
                if (kept && std::get<1>(best)==choice.last) break;
            }
            for (int k=0;k<formation.order;++k) {
                const int a=formation.Slot(m,k);
                open[a]=mine ? mine->last : 0;
                anchor[a]=mine ? mine->sites[k] : Point{};
                if (lotGroup) {
                    lotUntil[a]=lotGroup->last;
                    lot[a]=lotGroup->sites[k];
                    for (auto p : type.Foundation(lot[a])) {
                        plan.exterior.push_back(p);
                        if (budget) potentialLots.push_back(p);
                    }
                }
                trace<<a<<'\t'<<mines[m].size()<<'\t'<<lots[m].size()<<'\t'<<anchor[a].x<<'\t'<<anchor[a].y
                    <<'\t'<<open[a]<<'\t'<<lot[a].x<<'\t'<<lot[a].y<<'\t'<<lotUntil[a]<<'\n';
            }
        }
    }
    auto out=Open(stages,"starting-capacity.tsv","player\tgrown\toutside\tlast-3x3\tlimit\tlast-tech\tlot-x\tlot-y");
    for (int a=0;a<count;++a) {
        int n=area,available=supply[a][area];
        // Compare ore-equivalent cells at the two game prices. The final
        // choice of field shape, pillars and exact smoothed values happens
        // only after the plots are assigned. Leave room for a compact
        // anchor wherever the initial geometry admits one.
        // A compact site already surviving the full request is priced
        // by the field allocator itself. Only a shortage needs a split.
        if (budget && open[a]<area && (!symmetric || !open[a])) {
            int productive=area;
            while (n>core && ((open[a]>=core && n>open[a]) ||
                available<DepositsFor(MineralBudget::OutsideFloor(money.home),true))) {
                available+=supply[a][--n];
                if (supply[a][n] || n==open[a]) productive=n;
            }
            // Cells in the protected core have no release prefix. Cutting
            // past the last new exterior cell only destroys home anchors.
            n=productive;
        }
        plan.limit=std::min(plan.limit,n);
        out<<a<<'\t'<<area<<'\t'<<supply[a][area]<<'\t'<<open[a]<<'\t'<<n<<'\t'
            <<lotUntil[a]<<'\t'<<lot[a].x<<'\t'<<lot[a].y<<'\n';
    }
    // Shared grants may be feasible even when one player's private
    // ground is exhausted. Do not shrink both starts just to convert
    // a shared objective into a private one.
    if (!symmetric && options.technology && options.ore) {
        for (int a=0;a<count;++a) if (lotUntil[a]>=plan.limit)
            for (auto p : type.Foundation(lot[a])) potentialLots.push_back(p);
    }
    // Preserve the exterior capacity all the way through home pricing.
    // Only the centres correspond. Grow a compact usable parcel on each
    // actual shelf instead of intersecting differently oriented fringes.
    if (budget) {
        const int wanted=std::max(9,DepositsFor(MineralBudget::OutsideFloor(money.home),true));
        FieldRoom extension;
        std::vector<std::vector<Point>> parcels(count);
        for (int a=0;a<count;++a) if (open[a]) {
            const auto center=anchor[a];
            const int z=cells[domain.Index(center)].elevation;
            const auto within=[&](Point d) {
                const auto p=center+d;
                if (!domain.Contains(p)) return false;
                const auto i=domain.Index(p);
                if (district[i]!=a || cells[i].elevation!=z || !frontage[i] ||
                    std::ranges::find(potentialLots,p)!=potentialLots.end()) return false;
                if (until[i]<plan.limit && open[a]>=plan.limit && !symmetric) return false;
                const auto v=center-objects.starts[a].at,u=p-objects.starts[a].at;
                const std::int64_t along=u.x*v.x+u.y*v.y;
                if (along<=0 || along*along<=std::int64_t(StartPlot::DiskSquared(area))*Dist2(v,{})) return false;
                return true;
            };
            extension.Measure(FieldReach(wanted),wanted,within);
            for (auto d : extension.queue) parcels[a].push_back(center+d);
        }
        // A team with several bases on one shelf can have a very
        // narrow middle district. Moving individual cells after the
        // plots grow may leave no corresponding centre. Price a whole
        // spare parcel before displacing either player's home ground.
        if (symmetric && formation.members>1) {
            std::vector<std::pair<int,int>> needs;
            for (int m=0;m<formation.members;++m) {
                int free=wanted;
                for (int k=0;k<formation.order;++k) {
                    const int a=formation.Slot(m,k);
                    free=std::min(free,int(std::ranges::count_if(parcels[a],[&](Point p) {
                        return until[domain.Index(p)]>=plan.limit;
                    })));
                }
                if (free<wanted) needs.emplace_back(free,m);
            }
            std::ranges::sort(needs);
            std::vector<bool> held(cells.size());
            const auto protect=[&](Point p) {
                held[domain.Index(p)]=true;
                for (int d=0;d<8;++d)
                    if (domain.Contains(p+GridStep(d))) held[domain.Index(p+GridStep(d))]=true;
            };
            for (auto p:potentialLots) protect(p);
            for (const auto& parcel:parcels) for (auto p:parcel) protect(p);
            auto log=Open(stages,"starting-exchanges.tsv","member\tavailable\tneeded\tx\ty\tsteps\tspread");
            std::vector<int> surplus(count);
            for (int a=0;a<count;++a) surplus[a]=supply[a][area]-wanted;
            for (const auto& [free,m]:needs) {
                // Compare complete centres by the worst trip and its
                // spread. The connected fringes grow independently.
                std::vector<std::tuple<int,int,Point>> offers;
                const auto donor=[&](Point p,int k) {
                    if (!domain.Contains(p)) return -1;
                    const auto i=domain.Index(p);
                    const int id=district[i];
                    if (id<0 || id/formation.members!=k || held[i] || until[i]<area ||
                        surplus[id]<wanted || !frontage[i] || costs[formation.Slot(m,k)][i]==NoRoute)
                        return -1;
                    return id;
                };
                Each([&](Point p,std::size_t i) {
                    if (rings[i].last<area) return;
                    int near=NoRoute,far=0;
                    for (int k=0;k<formation.order;++k) {
                        const auto q=domain.symmetry.Map(p,k);
                        if (donor(q,k)<0) return;
                        const auto j=domain.Index(q);
                        if (rings[j].last<area) return;
                        const int steps=costs[formation.Slot(m,k)][j];
                        near=std::min(near,steps);
                        far=std::max(far,steps);
                    }
                    offers.emplace_back(far,far-near,p);
                });
                std::ranges::sort(offers);
                for (const auto& [trip,spread,p]:offers) {
                    std::vector<std::vector<Point>> sites(formation.order);
                    bool full=true;
                    for (int k=0;k<formation.order && full;++k) {
                        const auto q=domain.symmetry.Map(p,k);
                        const int b=donor(q,k),z=cells[domain.Index(q)].elevation;
                        const auto center=objects.starts[formation.Slot(m,k)].at;
                        const auto v=q-center;
                        full=extension.Measure(FieldReach(wanted),wanted,[&](Point d) {
                            const auto r=q+d;
                            if (donor(r,k)!=b || cells[domain.Index(r)].elevation!=z) return false;
                            const auto u=r-center;
                            const std::int64_t along=u.x*v.x+u.y*v.y;
                            return along>0 && along*along>std::int64_t(StartPlot::DiskSquared(area))*Dist2(v,{});
                        })==wanted;
                        if (full) for (auto d:extension.queue) sites[k].push_back(q+d);
                    }
                    if (!full) continue;
                    for (int k=0;k<formation.order;++k) {
                        surplus[district[domain.Index(sites[k].front())]]-=wanted;
                        for (auto r:sites[k]) protect(r);
                        parcels[formation.Slot(m,k)]=std::move(sites[k]);
                    }
                    log<<m<<'\t'<<free<<'\t'<<wanted<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<trip<<'\t'<<spread<<'\n';
                    break;
                }
            }
        }
        for (int a=0;a<count;++a) for (auto p:parcels[a]) {
            potentialMines.emplace_back(p,a);
            plan.exterior.push_back(p);
        }
    }
    return plan;
}

void PlayableMap::AllocateEconomy(const PlayOptions& options,AccessCosts vacant)
{
    const bool ore=options.ore && (!layout || layout->oreFill);
    const bool tech=options.technology && (!layout || layout->techFill);
    const bool specifiedOre=layout && !layout->ore.empty();
    const bool specifiedTech=layout && !layout->tech.empty();
    if ((specifiedOre || specifiedTech) && vacant.size()!=objects.starts.size()) vacant=PlayerDistances();
    if (specifiedTech) {
        PlaceRequestedFacilities(vacant);
        if (ore || specifiedOre || tech) vacant=PlayerDistances();
    }
    if (ore && tech && !hydrology.islands.empty()) ReserveLakeTechnology(vacant);
    if (ore || specifiedOre) {
        auto requested=specifiedOre ? RequestedFields(vacant) : std::vector<Field>{};
        if (ore) PlaceFields(options.ore,vacant,std::move(requested));
        else {
            fields=std::move(requested);
            WriteFields({});
        }
    }
    potentialLots.clear();
    potentialMines.clear();
    if (tech) {
        if (ore) vacant=PlayerDistances();
        PlaceFacilities(vacant);
    }
    if (tech || specifiedTech) {
        auto log=Open(stages,"technology.tsv","type\tplayers\tscore\tx\ty\twidth\theight\tentry-x\tentry-y\tisland");
        for (std::size_t k=0;k<facilities.size();++k) {
            const auto& site=facilities[k];
            const auto& type=TechTypes[site.type];
            const auto p=objects.structures[k].at;
            log<<type.name<<'\t'<<site.players<<'\t'<<type.score<<'\t'<<p.x<<'\t'<<p.y<<'\t'
                <<type.width<<'\t'<<type.height<<'\t'<<site.door.x<<'\t'<<site.door.y<<'\t'<<site.island<<'\n';
        }
    }
    ProtectStartingViews();
}

namespace
{
// A shared deposit is a set of equally priced copies, one from every
// owner's district. Keep the full nearest set of a site: arbitrarily
// removing a third player from a contested location misprices the site.
struct CommonGems {
    struct Offer {
        int spread,approach;
        Point at;
        auto operator<=>(const Offer&) const = default;
    };
    static constexpr int limit=MapGenControls::MaximumPlayers;
    using Group=std::array<std::optional<Offer>,limit>;
    std::map<unsigned,Group> offers;
    void Consider(const MapDomain& domain,PlayerOrbits formation,int member,std::span<const Point> sites,
        const PlayableMap::AccessCosts& distance,int radius)
    {
        unsigned first=0;
        Offer joint{0,0,sites.front()};
        for (int k=0;k<formation.order;++k) {
            const auto i=domain.Index(sites[k]);
            const int nearest=distance[formation.Slot(member,k)][i];
            if (nearest<radius || nearest==NoRoute) return;
            unsigned owners=0;
            int spread=0;
            for (int b=0;b<int(distance.size());++b) {
                const int delta=distance[b][i]-nearest;
                if (delta<0) return;
                if (delta>SharedRouteTolerance) continue;
                owners|=1u<<b;
                spread=std::max(spread,delta);
            }
            if (std::popcount(owners)<2 || std::popcount(owners)>MaximumWildFields) return;
            if (!k) first=owners;
            else if (formation.Rotate(first,k)!=owners) return;
            joint.spread+=spread;
            joint.approach+=nearest-radius;
        }
        const auto& chosen=offers[first][member];
        if (chosen && *chosen<=joint) return;
        for (int k=0;k<formation.order;++k) {
            joint.at=sites[k];
            offers[formation.Rotate(first,k)][formation.Slot(member,k)]=joint;
        }
    }
    std::vector<unsigned> Match(PlayerOrbits formation,std::vector<std::optional<Point>>& centers,int available) const
    {
        // Exact set packing over at most eight players. A district has
        // one copy to contribute and cannot belong to two groups.
        struct Choice { int members=0,spread=0,distance=0; unsigned grant=0; };
        const auto rank=[](const Choice& x){return std::tuple{x.members,-x.spread,-x.distance};};
        std::map<unsigned,Choice> groups;
        for (const auto& [mask,sites] : offers) {
            if (std::popcount(mask)>available) continue;
            Choice sum;
            unsigned participants=0;
            for (int k=0;k<formation.order;++k) {
                const auto m=formation.Rotate(mask,k);
                if (k && m==mask) break;
                if (m<mask || (m&participants)) { participants=0; break; }
                participants|=m;
                for (unsigned bits=m;bits;bits&=bits-1) {
                    const auto& site=offers.at(m)[std::countr_zero(bits)];
                    if (!site) break;
                    ++sum.members;
                    sum.spread+=site->spread;
                    sum.distance+=site->approach;
                }
            }
            if (participants && sum.members==std::popcount(participants)) {
                sum.grant=mask;
                auto& best=groups[participants];
                if (rank(sum)>rank(best)) best=sum;
            }
        }
        const unsigned full=(1u<<centers.size())-1;
        std::array<Choice,1<<limit> best{};
        for (unsigned mask=1;mask<=full;++mask) {
            const unsigned first=mask&(~mask+1u);
            auto& target=best[mask];
            target=best[mask^first];
            target.grant=0;
            for (const auto& [members,gain] : groups) {
                if (!(first&members) || (members&mask)!=members) continue;
                auto choice=best[mask^members];
                choice.members+=gain.members;
                choice.spread+=gain.spread;
                choice.distance+=gain.distance;
                choice.grant=gain.grant;
                if (rank(choice)>rank(target)) target=choice;
            }
        }
        std::vector<unsigned> sharing(centers.size());
        for (unsigned mask=full;mask;) {
            const auto group=best[mask].grant;
            if (!group) { mask&=mask-1; continue; }
            for (int k=0;k<formation.order;++k) {
                const auto m=formation.Rotate(group,k);
                if (k && m==group) break;
                for (unsigned bits=m;bits;bits&=bits-1) {
                    const auto a=std::countr_zero(bits);
                    centers[a]=offers.at(m)[a]->at;
                    sharing[a]=m;
                }
                mask^=m;
            }
        }
        return sharing;
    }
};

// One neutral objective on the fixed set of the map action. Its
// footprint is priced once. No player is charged for winning control.
// A flooded fixed point can still host a common objective. Use the
// shared shore between neighbouring teams. The matching site on another
// arm need not be at the same angle or radius on the physical shoreline.
struct PublicBank {
    Point at;
    int level;
    double room;
    int earliest=0;
};

std::vector<PublicBank> CommonBanks(const MapDomain& map,PlayerOrbits formation,
    const PlayableMap::AccessCosts& routes,std::span<const StartPlot> starts,
    std::span<const int> wet,int lake,int level,double scale,const auto& available)
{
    const int turns=formation.order;
    const int edge=int(std::ceil(scale));
    const auto free=[&](Point p) {
        if (!map.Contains(p)) return false;
        const auto i=map.Index(p);
        return available(p,i)==level &&
            std::ranges::all_of(routes,[&](const auto& costs){return costs[i]!=NoRoute;});
    };
    // The approaches include the arms of the lake, not just a disk
    // of equal area. The bank room is measured from the actual shore.
    int inside=NoRoute;
    for (const auto& s : starts) {
        const int side=map.symmetry.sum;
        inside=std::min(inside,Square(2*s.at.x-side)+Square(2*s.at.y-side));
    }
    std::vector<bool> fringe(wet.size());
    std::vector<Point> shore;
    for (int y=1;y<map.Extent();++y) {
        const auto [first,last]=map.AxisRange(y);
        for (int x=first;x<=last;++x) {
            const Point p{x,y};
            if (wet[map.Index(p)]!=lake) continue;
            for (Point step : Direction) {
                const auto q=p+step;
                if (!map.Contains(q) || wet[map.Index(q)]==lake) continue;
                for (int j=-edge;j<=edge;++j) for (int i=-edge;i<=edge;++i) {
                    const auto at=q+Point{i,j};
                    if (Square(i)+Square(j)>Square(edge) || !map.Contains(at)) continue;
                    const int side=map.symmetry.sum;
                    if (Square(2*at.x-side)+Square(2*at.y-side)>=inside) continue;
                    if (!fringe[map.Index(at)]) {
                        fringe[map.Index(at)]=true;
                        shore.push_back(at);
                    }
                }
            }
        }
    }

    // Each pair of consecutive teams shares one approach. With two
    // teams the same pair occurs twice, on opposite sides of the axis
    // between the two residential groups.
    Point axis{};
    if (turns==2) for (int m=0;m<formation.members;++m)
        axis=axis+(starts[m].at-starts[formation.Slot(m,1)].at);
    struct Site { Point at; int steps,spread,room,earliest; };
    std::vector<std::vector<Site>> offers(turns);
    for (auto p : shore) {
        if (!free(p) || !free(p+Point{0,1}) || !free(p+Point{1,0}) || !free(p+Point{1,1})) continue;
        std::array<int,MapGenControls::MaximumPlayers> eta;
        eta.fill(NoRoute);
        for (int k=0;k<turns;++k) for (int m=0;m<formation.members;++m)
            eta[k]=std::min(eta[k],routes[formation.Slot(m,k)][map.Index(p)]);
        const int first=*std::ranges::min_element(eta);
        for (int k=0;k<turns;++k) {
            if (turns==2) {
                const int side=map.symmetry.sum;
                const int cross=(2*p.x+1-side)*axis.y-(2*p.y+1-side)*axis.x;
                if (!cross || (cross<0)!=bool(k)) continue;
            }
            const int a=eta[k],b=eta[(k+1)%turns];
            if (std::min(a,b)!=first || std::abs(a-b)>SharedRouteTolerance) continue;
            // A fair point can sit on a one-cell shelf. Measure the
            // usable deposit around it before ranking the approach.
            // The first contact is at the near edge, not the anchor.
            // Estimate both arrivals over a compact core of this share.
            const double core=scale*scale/turns;
            int arrivals[2]{a,b};
            std::vector<Point> connected{p};
            std::set<Point> seen{p};
            for (std::size_t j=0;j<connected.size();++j) for (auto step:Direction) {
                const auto q=connected[j]+step;
                if (Dist2(p,q)>scale*scale || !seen.insert(q).second || !free(q)) continue;
                if (Dist2(p,q)<=core) for (int m=0;m<formation.members;++m) for (int t=0;t<2;++t)
                    arrivals[t]=std::min(arrivals[t],routes[formation.Slot(m,(k+t)%turns)][map.Index(q)]);
                connected.push_back(q);
            }
            const int earliest=std::max(arrivals[0],arrivals[1])-SharedRouteTolerance;
            const int room=int(std::ranges::count_if(connected,[&](Point q) {
                for (int m=0;m<formation.members;++m) for (int t:{k,(k+1)%turns})
                    if (routes[formation.Slot(m,t)][map.Index(q)]<earliest) return false;
                return true;
            }));
            offers[k].push_back({p,std::max(a,b),std::abs(a-b),room,earliest});
        }
    }

    // Match the earliest feasible arrival of the slowest approach.
    // Faster sides can give up some time for a fairer neighbourhood.
    int common=0;
    for (const auto& group : offers) {
        if (group.empty()) return {};
        common=std::max(common,std::ranges::min(group,{},&Site::steps).steps);
    }
    std::vector<PublicBank> banks;
    for (const auto& group : offers) {
        const auto rank=[&](const auto& s) {
            // Keep the arrival tolerance hard; within it favour a bank
            // that has the area budget for its share of the grant.
            const int quota=int(std::ceil(std::numbers::pi*scale*scale/turns));
            // Disconnected patches beyond an obstacle cannot add capacity.
            return std::tuple{std::max(0,quota-s.room),s.spread,std::abs(s.steps-common),-s.room,s.at};
        };
        const auto chosen=std::ranges::min(group,{},rank);
        const auto at=chosen.at;
        if (std::ranges::any_of(banks,[&](const auto& b){
            const double share=scale/std::sqrt(double(turns));
            return Dist2(at,b.at)<4*(share+1)*(share+1);
        })) return {};
        banks.push_back({at,level,scale/std::sqrt(double(turns)),chosen.earliest});
    }
    // A narrow shore needs more length than a compact field of the
    // same value. Use the free arc up to the next grant's contact halo.
    for (auto& bank:banks) bank.room=scale*std::sqrt(2.);
    return banks;
}

// Shared radial metric for common deposits and anchored growth fronts.
using Lobes=std::vector<std::pair<double,double>>;
double MineralRadius(double u,double v,double phase,double aspect,const Lobes& lobes)
{
    if (!lobes.empty()) {
        double r=std::numeric_limits<double>::max();
        for (const auto& [a,b]:lobes) r=std::min(r,std::hypot(u-a,v-b));
        return r;
    }
    const double along=u*std::cos(phase)+v*std::sin(phase);
    const double across=v*std::cos(phase)-u*std::sin(phase);
    return std::hypot(along/aspect,across);
}

struct PublicGems {
    Point twice{};
    int inner=0,outer=0;
    std::set<Point> cells;
    std::string_view shape="banks";
};

// A fixed point on a long mirror axis can be on the remote side of a
// lake. Price a group of neutral highlands against the single award,
// in walking steps plus the axial distance back to the map centre.
// Each highland is a meeting of two neighbours, never a private grant.
std::vector<PublicBank> CommonShelves(const MapDomain& map,PlayerOrbits formation,
    const PlayableMap::AccessCosts& routes,std::span<const StartPlot> starts,
    const MineralShelves& shelves,const PublicGems& single,int grant,double room,const auto& available)
{
    const int n=formation.order,side=map.symmetry.sum;
    const auto offset=[&](Point twice) {
        return (std::abs(twice.x-side)+std::abs(twice.y-side)+1)/2;
    };
    if (int(shelves.components.size())<n || (!single.cells.empty() && offset(single.twice)<=single.outer))
        return {};
    int limit=NoRoute;
    if (!single.cells.empty()) {
        int last=0;
        for (const auto& route : routes) {
            int first=NoRoute;
            for (auto p : single.cells) first=std::min(first,route[map.Index(p)]);
            last=std::max(last,first);
        }
        limit=last+offset(single.twice);
    }
    int inside=NoRoute;
    for (const auto& s : starts) inside=std::min(inside,Dist2(s.at+s.at,{side,side}));
    const int deposits=DepositsFor(grant,true);
    const int reach=int(std::ceil(room));
    FieldRoom field;
    std::vector<PublicBank> best;
    std::tuple<int,int,int,Point> rank;
    const auto consider=[&](Point origin) {
        std::array<Point,MapGenControls::MaximumPlayers> sites;
        int level=-1,first=NoRoute,last=0,spread=0,price=0;
        for (int k=0;k<n;++k) {
            const auto p=sites[k]=k ? map.symmetry.Map(origin,k) : origin;
            if (!map.Contains(p) || Dist2(p+p,{side,side})>=inside) return;
            const auto i=map.Index(p);
            const int id=shelves.label[i];
            if (id<0) return;
            const auto& shelf=shelves.components[id];
            if (shelf.through || shelf.settled || shelf.field>=0 || shelf.area<MinimumMainPlateauArea ||
                shelf.open<deposits || (k && shelf.level!=level) || available(p,i)!=shelf.level) return;
            for (int j=0;j<k;++j)
                if (shelves.label[map.Index(sites[j])]==id || Dist2(sites[j],p)<4*Square(reach+1)) return;
            level=shelf.level;
            std::array<int,MapGenControls::MaximumPlayers> eta;
            eta.fill(NoRoute);
            for (int t=0;t<n;++t) for (int m=0;m<formation.members;++m) {
                const int d=routes[formation.Slot(m,t)][i];
                if (d==NoRoute) return;
                eta[t]=std::min(eta[t],d);
            }
            const int a=eta[k],b=eta[(k+1)%n];
            if (std::min(a,b)!=std::ranges::min(eta)) return;
            spread=std::max(spread,std::abs(a-b));
            first=std::min(first,std::min(a,b));
            last=std::max(last,std::max(a,b));
            price=std::max(price,std::max(a,b)+offset(p+p));
            if (price>=limit || last-first>SharedRouteTolerance) return;
        }
        const auto key=std::tuple{price,spread,last-first,origin};
        if (!best.empty() && rank<=key) return;
        for (int k=0;k<n;++k) {
            const auto p=sites[k];
            const int id=shelves.label[map.Index(p)];
            if (field.Measure(reach,deposits,[&](Point d) {
                if (Dist2(d,{})>room*room || !map.Contains(p+d)) return false;
                const auto i=map.Index(p+d);
                return shelves.label[i]==id && available(p+d,i)==level;
            })<deposits) return;
        }
        rank=key;
        best.clear();
        for (int k=0;k<n;++k) best.push_back({sites[k],level,room});
    };
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x=lo;x<=hi;++x) consider({x,y});
    }
    return best;
}

PublicGems CommonGround(const MapDomain& map,PlayerOrbits formation,int minimum,int ceiling,
    const PlayableMap::AccessCosts& distances,const MineralShelves& shelves,
    std::uint32_t seed,const auto& available,const auto& road)
{
    PublicGems best;
    if (formation.order<2 || minimum<=0) return best;
    const auto& action=map.symmetry;
    const int side=action.sum;
    const bool axis=action.Reflection();
    std::set<Point> pivots;
    if (!axis) pivots.insert({side,side});
    else for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x=lo;x<=hi;++x) {
            const Point p{x,y},q=action.Map(p);
            if (std::max(std::abs(x-q.x),std::abs(y-q.y))<=1) pivots.insert(p+q);
        }
    }

    // Derive the scale from one player's entire home grant. A full cell
    // is a lower bound on the required footprint. A 2x2 corner gives a
    // useful outer scale even when roads and a pond interrupt the ring.
    constexpr int unit=MineralPrice(true);
    const auto radiusFor=[&](int count) {
        return std::sqrt(minimum/(std::numbers::pi*unit*MapGenOre::SmoothData(count)));
    };
    const double radius=std::max(1.,radiusFor(9));
    constexpr int width=2;
    const int hole=std::min(int(std::round(radius)),int((radius*radius-width*width)/(2*width)));
    // Draw the outline independently of the race to the deposit. Racing
    // to the nearest cell otherwise always favours the largest empty core.
    StudioRandom draw(seed,"common-ground");
    const double roll=draw(),phase=draw()*2*std::numbers::pi;
    const double aspect=1.+draw()*.48;
    const auto [ix,iy]=action.Project(side*.5+std::cos(phase),side*.5+std::sin(phase));
    const int copies=formation.order;
    const int groups=copies==2 && !axis && draw()<.5 ? 4 : copies;
    const bool split=roll<.4 && radiusFor(4)>=std::sqrt(4.*groups/std::numbers::pi);
    const int inner=roll>=.8 && hole>=width ? hole : 0;
    // Give each lobe its own centre, including reflected off-axis sites.
    // Their growth fronts can meet or remain distinct as the ground allows.
    std::vector<std::pair<double,double>> lobes;
    const double spacing=(radius/std::sqrt(groups)+1.)/std::sin(std::numbers::pi/groups);
    if (split) for (int j=0;j<groups;++j) {
        const auto a=phase+2*std::numbers::pi*j/groups;
        double u=std::cos(a),v=std::sin(a);
        if (axis) {
            const auto sign=j ? -1. : 1.;
            const double dx=std::cos(phase)-(ix-side*.5),dy=std::sin(phase)-(iy-side*.5);
            const double d=std::hypot(dx,dy);
            if (d>0.) {u=sign*dx/d; v=sign*dy/d;}
        }
        lobes.emplace_back(spacing*u,spacing*v);
    }
    std::tuple<int,int,int,int,int,int> rank{};
    for (auto pivot : pivots) {
        struct Site { double radial; Point at; int level; bool terrace=false; };
        std::vector<Site> sites;
        const double scale=radiusFor(4);
        // Use one catchment for either form. A full deposit can have
        // the same outer extent as a ring when roads occupy its core.
        // Stop each price front as soon as the actual value is met.
        // The price front spends mineral area, not the surface of a
        // junction. Compensate for the measured road footprint before
        // growth. Water, cliffs and other obstacles earn no extra room.
        const double target=split ? spacing+scale/std::sqrt(groups)+1. :
            inner ? std::hypot(scale,double(inner)) : scale*std::sqrt(aspect);
        const int limit=int(std::ceil(target));
        int pavement=0;
        for (int y=-limit;y<=limit;++y) for (int x=-limit;x<=limit;++x) {
            const Point p{pivot.x/2+x,pivot.y/2+y};
            if (map.Contains(p) && road(map.Index(p)) &&
                std::hypot(p.x-pivot.x*.5,p.y-pivot.y*.5)<=target) ++pavement;
        }
        const double outer=std::sqrt(target*target+pavement/std::numbers::pi);
        // A common hill can pay a single grant across its summit and
        // shoulder. Allow the width of a cliff crossing between them,
        // without increasing the catchment of a level deposit.
        const double extent=outer+(shelves.components.size()>1 ? 2*CliffPortApproach : 0);
        const int reach=int(std::ceil(extent))+1;
        for (int y=-reach;y<=reach;++y) for (int x=-reach;x<=reach;++x) {
            const Point p{pivot.x/2+x,pivot.y/2+y};
            const double u=p.x-pivot.x*.5,v=p.y-pivot.y*.5;
            const double range=std::hypot(u,v);
            if (range>extent) continue;
            double r=MineralRadius(u,v,phase,aspect,lobes);
            const double grain=std::max(1.,radius/(split ? std::sqrt(groups) : 1.));
            r-=std::sqrt(grain)*MapGenHills::Noise(p.x/grain,p.y/grain,seed);
            if (inner && (r<inner || range<inner-1)) continue;
            int level=-1;
            if (map.Contains(p)) {
                const auto i=map.Index(p);
                level=available(p,i);
                if (level>=0 && std::ranges::any_of(distances,[&](const auto& a){return a[i]==NoRoute;})) level=-1;
            }
            if (range<=outer) sites.push_back({r,p,level});
            if (level>=0 && extent>outer) {
                const int id=shelves.label[map.Index(p)];
                if (id>=0) {
                    const auto& s=shelves.components[id];
                    if (!s.settled && s.field<0 && s.area>=MinimumMainPlateauArea)
                        sites.push_back({r,p,level,true});
                }
            }
        }
        std::ranges::sort(sites,{},&Site::radial);
        {
            // Advance one radial front per level. Reprice just the 3x3
            // neighborhood of each added cell. An isolated speck waits
            // for a side contact, so it never contributes a nominal value.
            struct Front {
                std::map<Point,int> counts;
                std::set<Point> waiting;
                std::map<int,unsigned> tiers;
                int value=0;
                unsigned sectors=0;
                bool complete=false;
            };
            std::map<int,Front> fronts;
            int total=0,terraced=0;
            for (const auto& site : sites) {
                const auto p=site.at;
                const int z=site.level;
                if (site.terrace) ++terraced;
                else ++total;
                if (z<0) continue;
                auto& lot=fronts[site.terrace ? -1 : z];
                if (lot.complete) continue;
                const auto add=[&](Point q) {
                    int n=1;
                    for (int d=0;d<8;++d) {
                        auto it=lot.counts.find(q+GridStep(d));
                        if (it==lot.counts.end()) continue;
                        ++n;
                        auto& count=it->second;
                        lot.value+=unit*(MapGenOre::SmoothData(count+1)-MapGenOre::SmoothData(count));
                        ++count;
                    }
                    lot.value+=unit*MapGenOre::SmoothData(n);
                    lot.counts.emplace(q,n);
                    const auto bit=1u<<((2*q.x>=pivot.x)+2*(2*q.y>=pivot.y));
                    lot.sectors|=bit;
                    if (site.terrace)
                        lot.tiers[shelves.components[shelves.label[map.Index(q)]].level]|=bit;
                };
                bool joined=false;
                for (auto d : Direction) {
                    if (lot.waiting.erase(p+d)) add(p+d);
                    joined|=lot.counts.contains(p+d);
                }
                if (!joined) { lot.waiting.insert(p); continue; }
                add(p);
                const bool balanced=split && !site.terrace ? (lot.sectors&3) && (lot.sectors&12) &&
                    (lot.sectors&5) && (lot.sectors&10) : lot.sectors==15;
                if (lot.value<minimum || !balanced || lot.counts.size()<4) continue;
                if (site.terrace && (lot.tiers.size()<2 || !std::ranges::all_of(lot.tiers,[](auto entry) {
                    const auto mask=entry.second;
                    return (mask&3) && (mask&12) && (mask&5) && (mask&10);
                }))) continue;
                lot.complete=true;
                if (lot.value>ceiling) continue;
                std::array<int,MapGenControls::MaximumPlayers> trips;
                trips.fill(NoRoute);
                for (const auto& [at,n] : lot.counts) {
                    const auto i=map.Index(at);
                    for (std::size_t a=0;a<distances.size();++a) trips[a]=std::min(trips[a],distances[a][i]);
                }
                int spread=0;
                for (int m=0;m<formation.members;++m) {
                    int low=NoRoute,high=0;
                    for (int k=0;k<formation.order;++k) {
                        const int cost=trips[formation.Slot(m,k)];
                        low=std::min(low,cost);
                        high=std::max(high,cost);
                    }
                    spread=std::max(spread,high-low);
                }
                const int missing=(site.terrace ? terraced : total)-int(lot.counts.size());
                // Charge the travel time of the last arrival and any
                // head start beyond the tolerance for a shared objective.
                // A perfectly shaped field at the distant end of an axis
                // otherwise beats a contested route through the middle.
                const int last=*std::max_element(trips.begin(),trips.begin()+distances.size());
                const int excess=std::max(0,spread-SharedRouteTolerance);
                const auto score=std::tuple{-excess,-last,-missing,z,
                    -Dist2(pivot,{side,side}),-spread};
                if (best.cells.empty() || score>rank) {
                    rank=score;
                    best={pivot,inner,0,{},site.terrace ? "terraces" : split ? "clusters" : inner ? "ring" : "patch"};
                    for (const auto& [at,n] : lot.counts) {
                        best.cells.insert(at);
                        best.outer=std::max(best.outer,int(std::ceil(std::hypot(at.x-pivot.x*.5,at.y-pivot.y*.5))));
                    }
                }
            }
        }
    }
    return best;
}

void GrowMinerals(std::vector<Point>& growth,Origin frame,int radius,int pillars,int footprint,
    int collar,std::uint32_t salt,const auto& eligible,bool vary=false)
{
    using Entry=std::tuple<int,std::uint32_t,Point>;
    // Each anchor has its own relief, streets and growth front.
    // An independent broad drift changes the rim without moving
    // the mine into a neighbouring plot or stretching its scale.
    const auto phase=CoordinateHash(frame.p.x,frame.p.y,salt);
    const double scale=std::max(1.,radius*.5);
    StudioRandom shape(phase,"mineral-outline");
    const double angle=shape()*2*std::numbers::pi,aspect=1.55+shape()*1.25;
    Lobes lobes;
    if (vary && shape()<.62) {
        const int n=shape.choose({2,3});
        for (int i=0;i<n;++i) {
            const double turn=angle+2*std::numbers::pi*i/n+.55*shape();
            const double reach=radius*(.48+.48*shape());
            lobes.emplace_back(std::cos(turn)*reach,std::sin(turn)*reach);
        }
    }
    std::priority_queue<Entry,std::vector<Entry>,std::greater<>> frontier;
    std::set<Point> marked{{0,0}};
    frontier.emplace(0,0,Point{});
    // Include the two possible rim cuts in the surveyed front.
    // Pricing still limits every grant to the deposit budget.
    while (!frontier.empty() && int(growth.size())<footprint+2) {
        const auto p=std::get<2>(frontier.top());
        frontier.pop();
        if (std::max(std::abs(p.x),std::abs(p.y))>=collar || !eligible(frame(p))) continue;
        growth.push_back(frame(p));
        for (auto d : Direction) {
            const auto q=p+d;
            if (!marked.insert(q).second) continue;
            const auto noise=CoordinateHash(q.x,q.y,phase);
            const int distance2=Dist2(q,{});
            const double drift=MapGenHills::Noise(q.x/scale,q.y/scale,phase);
            const double radial=vary ? MineralRadius(q.x,q.y,angle,aspect,lobes) : 0.;
            const int cost=vary ? int(std::lround(radial*radial*(lobes.empty()?aspect:1.))) : distance2;
            const int rank=pillars && distance2<=2 ? distance2 :
                std::max(3,cost+int(noise%(radius+1))+int(std::lround(2*radius*drift)));
            frontier.emplace(rank,noise,q);
        }
    }
}

// A price is the sum of the game's smoothed 3x3 frames, not the
// number of tiles. Keep each field's own growth order. At each prefix
// one or two independent boundary cuts give additional exact prices.
// Their frame changes add only when the 3x3 neighbourhoods are disjoint.
struct MineralOffers {
    struct Offer { int prefix=0,first=-1,second=-1; };
    std::vector<std::vector<Offer>> offers;
    // Keep the compact rim of each prefix. Enumerate other shapes of a
    // given price only on a tie, without storing every pair of rim cuts.
    struct Rim {
        std::vector<std::pair<int,int>> cuts;
        std::vector<int> prices;
    };
    std::vector<Rim> rims;
    std::vector<Point> rods;
    static constexpr int MaxFrame=MapGenOre::SmoothData(9);
    // The greatest change of SmoothData on a single neighbour is two.
    static constexpr int MaxLoss=MaxFrame+8*2;

    static std::vector<Point> Outline(std::span<const Point> growth,Offer choice) {
        // Compare even small fields independently of their position and
        // orientation. A rotated copy is still the same configuration.
        std::vector<Point> best,shape;
        for (int dx : {-1,1}) for (int dy : {-1,1}) for (bool swap : {false,true}) {
            shape.clear();
            for (int i=0;i<choice.prefix;++i) if (i!=choice.first && i!=choice.second) {
                const auto [x,y]=growth[i];
                shape.push_back({dx*(swap ? y : x),dy*(swap ? x : y)});
            }
            std::ranges::sort(shape);
            const auto origin=shape.front();
            for (auto& p : shape) p=p-origin;
            if (best.empty() || shape<best) best=shape;
        }
        return best;
    }

    static bool Independent(Point a,Point b) {
        return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y))>2;
    }

    bool Visit(std::span<const Point> growth,int r,int price,int deposits,const auto& use) const {
        const auto first=offers[r][price];
        if (use(first)) return true;
        for (int n=first.prefix;n<=int(rims.size()) && n-r<=deposits+2;++n) {
            const auto& rim=rims[n-1];
            if (r>=int(rim.prices.size())) continue;
            const int loss=rim.prices[r]-price;
            if (loss<0 || loss>2*MaxLoss) continue;
            if (!loss && n-r<=deposits && use(Offer{n})) return true;
            for (const auto [i,a] : rim.cuts) {
                if (a>loss) continue;
                if (a==loss && n-r-1<=deposits && use(Offer{n,i})) return true;
                for (const auto [j,b] : rim.cuts) {
                    if (j>=i) break;
                    if (a+b==loss && Independent(growth[i],growth[j]) && use(Offer{n,j,i})) return true;
                }
            }
        }
        return false;
    }

    // One authored request needs only the closest price at the requested
    // pillar count. Automatic groups still intersect their full price books.
    Offer selected;
    int selectedPrice=0;
    MineralOffers(std::span<const Point> growth,int deposits,int wanted,int ceiling,const auto& permit,double target=-1) {
        const int n=int(growth.size()),maximum=std::min({ceiling,MaxFrame*n,MaxFrame*deposits});
        if (target<0) offers.assign(wanted+1,std::vector<Offer>(maximum+1));
        std::map<Point,int> index;
        for (int i=0;i<n;++i) index.emplace(growth[i],i);
        std::vector<std::array<int,8>> neighbours(n);
        for (int i=0;i<n;++i) for (int d=0;d<8;++d) {
            const auto it=index.find(growth[i]+GridStep(d));
            neighbours[i][d]=it==index.end() ? -1 : it->second;
        }
        std::vector<int> count(n),fixed(n),pillars;
        const auto contains=[&](int j) {return j>=0 && count[j];};
        const auto frame=MapGenOre::SmoothData;
        const auto loss=[&](int i) {
            int value=frame(count[i]);
            for (auto j : neighbours[i]) if (contains(j)) value+=frame(count[j])-frame(count[j]-1);
            return value;
        };
        // A full second ring gives predictable smoothing. A narrow
        // parcel may support only some such pillars. Compare the actual
        // loss on the same affordable prefix for all other complete
        // rings, before committing any of the ordered pillar sites.
        std::set<int> inner;
        if (wanted) {
            const int paid=maximum/MaxFrame;
            std::vector<int> density(paid,1);
            for (int i=0;i<paid;++i) for (int j : neighbours[i])
                if (j>=0 && j<paid) ++density[i];
            std::vector<std::pair<int,int>> sites;
            for (int i=0;i<paid;++i) if (density[i]==9) {
                int cost=frame(9);
                bool interior=true;
                for (int j : neighbours[i]) {
                    interior&=density[j]==9;
                    cost+=frame(density[j])-frame(density[j]-1);
                }
                sites.emplace_back(interior ? 0 : cost,i);
            }
            std::ranges::sort(sites);
            for (auto [cost,i] : sites) {
                if (int(inner.size())==wanted) break;
                if (std::ranges::any_of(inner,[&](int j){return Dist2(growth[i],growth[j])<9;})) continue;
                if (permit(growth[i])) inner.insert(i);
            }
        }
        const auto reservePillar=[&](int i) {
            if (count[i]!=9 || int(pillars.size())>=wanted) return;
            if (int(inner.size())==wanted && !inner.contains(i)) return;
            for (auto p : rods) if (Dist2(p,growth[i])<9) return;
            if (!permit(growth[i])) return;
            pillars.push_back(i);
            rods.push_back(growth[i]);
            // Protect both the full ring and its contribution to price.
            for (auto j : neighbours[i]) {
                fixed[j]=true;
                for (auto k : neighbours[j]) if (k>=0) fixed[k]=true;
            }
        };
        // A removable rim cell has a single connected run of supporting
        // neighbours. A cut cannot remove the anchor or open a hole.
        const auto simple=[&](int i) {
            if (fixed[i] || count[i]==9) return false;
            const auto& ring=neighbours[i];
            int arms=0,links=0;
            for (int d=0;d<4;++d) if (contains(ring[d])) {
                ++arms;
                if (contains(ring[d+4]) && contains(ring[(d+1)%4])) ++links;
            }
            return arms<4 && arms-links==1;
        };
        int total=0;
        rims.reserve(n);
        for (int h=0;h<n;++h) {
            count[h]=1;
            for (auto j : neighbours[h]) if (contains(j)) {
                ++count[h];
                total+=frame(count[j]+1)-frame(count[j]);
                ++count[j];
                reservePillar(j);
            }
            total+=frame(count[h]);
            reservePillar(h);
            int quoted=total;
            if (target>=0) {
                if (int(pillars.size())!=wanted) continue;
                if (!target) { selected={n}; break; }
                if (total+MaxLoss<target && h+1<n) continue;
                for (int i:pillars) quoted-=loss(i);
                if (quoted+MaxLoss<target && h+1<n) continue;
                if (selected.prefix && quoted-2*MaxLoss>target+std::abs(target-selectedPrice)) break;
            } else if (total-(int(pillars.size())+2)*MaxLoss>maximum && int(pillars.size())==wanted) break;
            std::array<Offer,2*MaxLoss+1> cuts{};
            cuts[0]={h+1};
            auto& rim=rims.emplace_back();
            auto& boundary=rim.cuts;
            for (int i=1;i<=h;++i) if (simple(i)) {
                const int discount=loss(i);
                cuts[discount]={h+1,i};
                for (const auto [j,other] : boundary) {
                    auto& pair=cuts[discount+other];
                    if (pair.prefix) continue;
                    if (Independent(growth[i],growth[j])) pair={h+1,j,i};
                }
                if (target>=0) {
                    // Nearby cuts share smoothing cells. Price the second on
                    // the reduced rim and check it still preserves connectivity.
                    const int saved=count[i];
                    count[i]=0;
                    for (int j:neighbours[i]) if (contains(j)) --count[j];
                    for (int dx=-2;dx<=2;++dx) for (int dy=-2;dy<=2;++dy) {
                        const auto at=index.find(growth[i]+Point{dx,dy});
                        if (at==index.end()) continue;
                        const int j=at->second;
                        if (!j || !contains(j) || !simple(j)) continue;
                        auto& pair=cuts[discount+loss(j)];
                        if (!pair.prefix) pair={h+1,std::min(i,j),std::max(i,j)};
                    }
                    for (int j:neighbours[i]) if (contains(j)) ++count[j];
                    count[i]=saved;
                }
                boundary.emplace_back(i,discount);
            }
            if (target>=0) {
                for (int discount=0;discount<=2*MaxLoss && discount<quoted;++discount) {
                    const auto offer=cuts[discount];
                    const int price=quoted-discount;
                    if (!offer.prefix) continue;
                    if (!selected.prefix || std::pair{std::abs(price-target),price}<
                        std::pair{std::abs(selectedPrice-target),selectedPrice}) {
                        selected=offer;
                        selectedPrice=price;
                    }
                }
                continue;
            }
            int value=total;
            for (int r=0;r<=int(pillars.size());++r) {
                if (r) value-=loss(pillars[r-1]);
                rim.prices.push_back(value);
                for (int discount=std::max(0,value-maximum);discount<=2*MaxLoss && discount<value;++discount) {
                    const auto offer=cuts[discount];
                    if (!offer.prefix || h+1-r-(offer.first>=0)-(offer.second>=0)>deposits) continue;
                    auto& entry=offers[r][value-discount];
                    if (!entry.prefix) entry=offer;
                }
            }
        }
    }
};

// Intersect attainable prices across the independent outlines of one grant.
int AssignFields(auto batch,int deposits,int wanted,int cap,bool needPillar,
    std::span<const MineralOffers> books,int minimum)
{
    const int rate=MineralPrice(batch.front().gems);
    for (int r=wanted;r>=int(needPillar);--r) {
        int best=0,firstPrice=0;
        std::size_t distinct=0;
        std::vector<MineralOffers::Offer> chosen;
        // Private grants grow up to the budget. A public grant starts
        // at the requested minimum. Keep shape variety within one full
        // cell of the first attainable joint price in either direction.
        const int floor=std::max(1,(minimum+rate-1)/rate);
        for (int i=0;i<=cap-floor;++i) {
            const int price=minimum ? floor+i : cap-i;
            if (firstPrice && std::abs(price-firstPrice)>MineralOffers::MaxFrame) break;
            if (!std::ranges::all_of(books,[&](const auto& book){return book.offers[r][price].prefix>0;})) continue;
            if (!firstPrice) firstPrice=price;
            // Match each field to one attainable outline. A field with
            // only one choice can displace an earlier, more flexible
            // one along an alternating path at the same exact price.
            std::map<std::vector<Point>,std::size_t> owner;
            std::vector<MineralOffers::Offer> assigned(batch.size());
            std::vector<bool> seen(batch.size());
            const auto assign=[&](auto& self,std::size_t a)->bool {
                if (seen[a]) return false;
                seen[a]=true;
                const auto& growth=batch[a].growth;
                return books[a].Visit(growth,r,price,deposits,[&](MineralOffers::Offer offer) {
                    auto [it,added]=owner.try_emplace(MineralOffers::Outline(growth,offer),a);
                    if (!added && !self(self,it->second)) return false;
                    it->second=a;
                    assigned[a]=offer;
                    return true;
                });
            };
            for (std::size_t a=0;a<batch.size();++a) {
                std::fill(seen.begin(),seen.end(),false);
                if (!assign(assign,a)) assigned[a]=books[a].offers[r][price];
            }
            if (owner.size()>distinct) {
                best=price;
                chosen=std::move(assigned);
                distinct=owner.size();
                if (distinct==batch.size()) break;
            }
        }
        if (!best) continue;
        const int price=best;
        for (std::size_t a=0;a<batch.size();++a) {
            auto& f=batch[a];
            const auto& book=books[a];
            const auto& offer=chosen[a];
            f.growth.resize(offer.prefix);
            f.pillars.assign(book.rods.begin(),book.rods.begin()+r);
            f.ore.clear();
            for (int i=0;i<offer.prefix;++i) {
                const auto p=f.growth[i];
                if (i!=offer.first && i!=offer.second && std::ranges::find(f.pillars,p)==f.pillars.end())
                    f.ore.push_back(p);
            }
            f.value=rate*price;
        }
        return price*rate;
    }
    return 0;
}

int BalanceFields(auto batch,int deposits,int wanted,int ceiling,bool needPillar,const auto& permit,
    int minimum=0)
{
    int cap=ceiling/MineralPrice(batch.front().gems);
    std::vector<MineralOffers> books;
    for (const auto& f : batch) {
        const auto& book=books.emplace_back(f.growth,deposits,wanted,cap,[&](Point p){return permit(f,p);});
        cap=std::min(cap,int(book.offers.front().size())-1);
    }
    return AssignFields(batch,deposits,wanted,cap,needPillar,books,minimum);
}

// A team member whose shelf is split can use two small fields where a
// teammate has one large one. Price corresponding seats together, then
// intersect the attainable *totals* of the different roles. Only the
// selected prefixes consume land in the published plan.
template<class Field>
struct OpeningLots {
    static constexpr int unit=MineralPrice(true);
    struct Lot {
        std::vector<Field> fields;
        std::vector<MineralOffers> books;
        int deposits,room;
    };
    struct Pick { int lot=-1,price=0; };
    std::vector<Lot> lots;
    std::vector<Pick> sums;
    int high=0;
    explicit OpeningLots(int cash) : sums(cash/unit+1) { sums[0]={0,0}; }

    bool Offer(std::vector<Field> fields,int deposits,int room) {
        const int limit=int(sums.size())-1;
        Lot entry{std::move(fields),{},deposits,room};
        int maximum=limit;
        for (const auto& f : entry.fields) {
            const auto& book=entry.books.emplace_back(f.growth,deposits,0,maximum,[](Point){return true;});
            maximum=std::min(maximum,int(book.offers.front().size())-1);
        }
        std::vector<int> prices;
        for (int v=1;v<=maximum;++v) if (std::ranges::all_of(entry.books,[&](const auto& b){
            return b.offers.front()[v].prefix!=0;
        })) prices.push_back(v);
        if (prices.empty()) return false;
        bool changed=false;
        // Descending sums prevent charging the same physical lot twice.
        for (int part=high;part>=0;--part) if (sums[part].lot>=0) {
            for (int v : prices) {
                if (v+part>limit) break;
                auto& pick=sums[v+part];
                if (pick.lot>=0) continue;
                pick={int(lots.size()),v};
                high=std::max(high,v+part);
                changed=true;
            }
        }
        if (changed) lots.push_back(std::move(entry));
        return changed;
    }

    void Assign(int total,const auto& save) {
        while (total>0) {
            const auto [index,price]=sums.at(total);
            auto& lot=lots.at(index);
            const auto value=AssignFields(std::span(lot.fields),lot.deposits,0,price,false,
                lot.books,price*unit);
            if (value!=price*unit) throw std::logic_error("opening quote no longer attainable");
            for (auto& field : lot.fields) save(std::move(field),lot.room);
            total-=price;
        }
    }
};

// Opening grants are also the estimate for ranking prospective plots.
// Let the smoothing ledger round by one full gem at the lower bound.
struct OpeningGrant {
    int target,ordinary,pillars;
    OpeningGrant(const MineralBudget& money,double density) :
        target(std::min(money.upper,std::max(money.home,
            money.lower+MineralPrice(true)*MineralOffers::MaxFrame))),
        ordinary(int(std::lround(target*std::max(.82-.20*density,
            double(money.Gold)/(money.Gold+money.mix))))),
        pillars(int(std::lround(6*density))) {}
};
}

// Estimate the common room needed by the same two grants as PlaceFields.
// Only the anchor has to line up, so surplus space carries no extra weight.
PlayableMap::HomeRoom PlayableMap::HomeMineralRoom(int budget) const
{
    if (!budget) return {};
    const OpeningGrant grant(MineralBudget(budget,seed),YieldFraction(budget));
    const int gold=std::max(grant.pillars ? 8 : 0,DepositsFor(grant.ordinary,false))+grant.pillars;
    const int gems=DepositsFor(grant.target-grant.ordinary,true);
    // The anchor is on the shelf. Its deposits may use the very same
    // margin outside the growth disk that PlaceFields prices below.
    return {gold+gems,FieldRadius(std::max(gold,gems)),int(gold>0)+int(gems>0)};
}

std::vector<int> PlayableMap::UnownedIslands() const
{
    // Unowned coast and lake islands are separate economies. A player's
    // island is never counted a second time as an offshore bonus.
    std::vector<int> offshore(cells.size());
    for (std::size_t k=0;k<hydrology.islands.size();++k) {
        const auto& rim=hydrology.islands[k].rim;
        if (std::ranges::any_of(objects.starts,[&](const auto& b) {
            return Covers(std::span(&rim,1),b.at);
        })) continue;
        for (const auto row : RegionInterior({rim},domain.Extent()))
            for (int x=row.first;x<row.past;++x)
                if (domain.Contains({x,row.y})) offshore[domain.Index({x,row.y})]=int(k+1);
    }
    return offshore;
}

std::vector<PlayableMap::Field> PlayableMap::SurveyFields(const AccessCosts* distance) const
{
    std::vector<Field> result;
    std::set<Point> deposits,anchors,priced,rods;
    std::optional<LocalWalkGraph> traffic;
    if (distance && std::ranges::any_of(layout->ore,[](const auto& r){return r.pillars>0;}))
        traffic.emplace(Walking());
    for (const auto& r:layout->ore) if (r.exact) {
        anchors.insert(r.sites.front());
        if (r.value) priced.insert(r.sites.front());
    }
    for (bool exact:{true,false}) for (const auto& r:layout->ore) {
        if (r.exact!=exact || (!distance && r.player)) continue;
        const auto origin=r.sites.front();
        const auto salt=StudioRandom(seed,r.id).state;
        const auto eligible=[&](Point p) {
            if (!domain.Contains(p) || deposits.contains(p) || rods.contains(p) || (anchors.contains(p) && p!=origin)) return false;
            // Keep separately priced deposits outside each other's smoothing
            // neighbourhood. Reserve future fixed centres before growth.
            if (r.value || !priced.empty()) for (int d=0;d<8;++d) {
                const auto q=p+GridStep(d);
                if (exact && q==origin) continue;
                if (priced.contains(q) || (r.value && (deposits.contains(q) || anchors.contains(q)))) return false;
            }
            const auto i=domain.Index(p);
            const auto& c=cells[i];
            if (c.tile || c.overlay!=255 || !MineralGround(p,i)) return false;
            if (owner[i]>=0) {
                const auto& base=objects.starts[owner[i]];
                const auto d=p-base.at;
                const int m=base.ground.size()>=70 ? 2 : 0;
                if (owner[i]+1!=r.player || base.InDisk(p) ||
                    (d.x>=-m && d.x<=m+1 && d.y>=-m && d.y<=m+1)) return false;
            } else if (occupied[i]) return false;
            return true;
        };
        const int unit=MineralPrice(r.gems);
        const int target=r.value/unit;
        // Each connected cell contributes at least one unit. Grow once,
        // leaving enough rim for the same cuts used by automatic grants.
        const int wanted=r.value ? std::min(65535,std::max(target+MineralOffers::MaxLoss,24*r.pillars)) :
            r.cells ? r.cells : exact ? std::max(12+int(salt%13),18*r.pillars) : int(r.sites.size());
        // Choose a connected shelf before growing the ordinary seeded front.
        Point center=origin;
        std::set<Point> parcel;
        if (!exact) {
            for (Point p:r.sites) if (eligible(p)) parcel.insert(p);
            auto remaining=parcel;
            bool reachable=false;
            std::vector<Point> largest;
            while (!remaining.empty()) {
                std::vector<Point> group{*remaining.begin()};
                remaining.erase(remaining.begin());
                for (std::size_t i=0;i<group.size();++i) for (auto d:Direction) {
                    const auto q=group[i]+d;
                    if (remaining.contains(q) && cells[domain.Index(q)].elevation==cells[domain.Index(group[i])].elevation) {
                        remaining.erase(q);
                        group.push_back(q);
                    }
                }
                const auto i=domain.Index(group.front());
                const bool access=!distance || distance->empty() ||
                    (r.player ? distance->at(r.player-1)[i]!=NoRoute : Nearest(*distance,i)>=0);
                if (access>reachable || (access==reachable && group.size()>largest.size())) {
                    largest=std::move(group);
                    reachable=access;
                }
            }
            if (!largest.empty()) {
                center=largest[salt%largest.size()];
                if (r.pillars) {
                    std::erase_if(largest,[&](Point p) {
                        for (int d=0;d<8;++d) if (!parcel.contains(p+GridStep(d))) return true;
                        return false;
                    });
                    if (!largest.empty()) center=largest[salt%largest.size()];
                }
            }
        }
        Field field{r.player ? 1u<<(r.player-1) : 0u,r.player!=0,r.gems,{},{},0};
        field.request=&r;
        field.center=center;
        const int scale=r.value ? std::max({2,target/MineralOffers::MaxFrame,9*r.pillars}) : wanted;
        const int footprint=std::min(65535,wanted+r.pillars);
        GrowMinerals(field.ore,{center,{1,0},{0,1}},FieldRadius(scale),r.pillars,footprint,NoRoute,salt,[&](Point p) {
            return (exact ? eligible(p) : parcel.contains(p)) &&
                cells[domain.Index(p)].elevation==cells[domain.Index(center)].elevation;
        },exact);
        if (int(field.ore.size())>footprint) field.ore.resize(footprint);
        // The start survey only reports land demand. Access and hard
        // constraints are checked in plan-economy with real player costs.
        if (!distance && int(field.ore.size())<(r.cells ? wanted+r.pillars : 2)) continue;
        if (int(field.ore.size())<(r.cells ? wanted+r.pillars : 2))
            throw std::runtime_error(r.id+": ore at "+Where(center)+" needs "+
                std::to_string(r.cells ? wanted+r.pillars : 2)+" connected free land cells; available "+
                std::to_string(field.ore.size()));
        if (r.value || r.pillars) {
            const auto permit=[&](Point p) {
                if (space.floorGoals.contains(int(domain.Index(p)))) return false;
                for (int d=0;d<8;++d) if (rods.contains(p+GridStep(d))) return false;
                return true;
            };
            const MineralOffers book(field.ore,footprint,r.pillars,
                r.value ? target+MineralOffers::MaxLoss : footprint*MineralOffers::MaxFrame,
                permit,double(r.value)/unit);
            if (!distance && int(book.rods.size())!=r.pillars) continue;
            if (int(book.rods.size())!=r.pillars)
                throw std::runtime_error(r.id+": ore pillars at "+Where(center)+" requested "+
                    std::to_string(r.pillars)+" fitted "+std::to_string(book.rods.size()));
            const auto choice=book.selected;
            if (!choice.prefix) throw std::logic_error("no priced mineral outline for "+r.id);
            field.ore.resize(choice.prefix);
            if (choice.second>=0) field.ore.erase(field.ore.begin()+choice.second);
            if (choice.first>=0) field.ore.erase(field.ore.begin()+choice.first);
            if (r.pillars) {
                field.pillars=book.rods;
                const std::set<Point> initial(book.rods.begin(),book.rods.end());
                std::erase_if(field.ore,[&](Point p){return initial.contains(p);});
                MineralGeometry::Distribute(field,permit);
                rods.insert(field.pillars.begin(),field.pillars.end());
                const std::vector<Point> blocked(rods.begin(),rods.end());
                if (traffic && !KeepsApproaches(*traffic,blocked))
                    throw std::runtime_error(r.id+": ore pillars block access at "+Where(center));
            }
            if (r.value) priced.insert(field.ore.begin(),field.ore.end());
        }
        deposits.insert(field.ore.begin(),field.ore.end());
        result.push_back(std::move(field));
    }
    return result;
}

std::vector<PlayableMap::Field> PlayableMap::RequestedFields(const AccessCosts& distance)
{
    auto result=SurveyFields(&distance);
    std::set<Point> deposits;
    for (const auto& f:result) {
        deposits.insert(f.ore.begin(),f.ore.end());
        potentialLots.insert(potentialLots.end(),f.pillars.begin(),f.pillars.end());
    }
    // Neighbouring parcels share smoothing. Leave a one-cell gap to
    // automatic offers so that their separate price books stay valid.
    for (auto& f:result) {
        for (Point p:f.ore) {
            f.value+=MineralPrice(f.gems)*MineralFrame(p,[&](Point q){return deposits.contains(q);});
            potentialLots.push_back(p);
            for (int d=0;d<8;++d) if (domain.Contains(p+GridStep(d))) potentialLots.push_back(p+GridStep(d));
        }
        if (f.request->value || f.request->pillars || !f.request->exact)
            mineralReceipts.push_back(f.request->id+" target="+std::to_string(f.request->value)+" actual="+
                std::to_string(f.value)+" cells="+std::to_string(f.ore.size())+" pillars="+std::to_string(f.pillars.size()));
    }
    return result;
}

void PlayableMap::CreditFields(std::span<const Field> requested)
{
    // Settle priced offers before committing overlays. A private grant
    // can only replace that player's starting minerals.
    std::map<unsigned,int> credits;
    for (const auto& f:requested) credits[f.players]+=f.value;
    auto report=Open(stages,"layout-mineral-budget.tsv","players\ttarget\trequested\tautomatic\texcess");
    auto changes=Open(stages,"layout-mineral-offers.tsv","original\tfield\tprice\tdeposits\tpillars");
    for (auto [mask,cash]:credits) {
        const auto applies=[&](const Field& f){return mask ? f.home && f.players==mask : !f.home;};
        // Share a public debit across the original exterior grants.
        // Taking it from a single tail lot penalizes the last player.
        int target=0;
        std::map<unsigned,int> balances;
        for (const auto& f:fields) if (applies(f)) {
            target+=f.value;
            balances[f.players]+=f.value;
        }
        excessMineralValue+=std::max(0,cash-target);
        const int available=std::max(0,target-cash);
        int spent=0;
        for (auto& [owners,amount]:balances)
            amount=target ? int(std::int64_t(amount)*available/target) : 0;
        for (auto& f:fields) if (applies(f)) {
            auto& balance=balances.at(f.players);
            if (f.value>balance) {
                const auto prior=f.pillars;
                f.value=balance && !f.growth.empty() ? BalanceFields(std::span(&f,1),int(f.ore.size()),
                    int(prior.size()),balance,!f.home && !f.gems && f.players,[&](const Field&,Point p) {
                        return std::ranges::find(prior,p)!=prior.end();
                    }) : 0;
            }
            balance-=f.value;
            spent+=f.value;
        }
        report<<mask<<'\t'<<target<<'\t'<<cash<<'\t'<<spent<<'\t'<<std::max(0,cash-target)<<'\n';
    }
    int original=0,published=0;
    for (const auto& f:fields) {
        changes<<original++<<'\t'<<(f.value ? published++ : -1)<<'\t'<<f.value<<'\t'
               <<f.ore.size()<<'\t'<<f.pillars.size()<<'\n';
    }
    std::erase_if(fields,[](const auto& f){return !f.value;});
    if (credits.contains(0)) for (auto& f:fields) f.sharing=0;
}

void PlayableMap::PlaceFields(int budget,const AccessCosts& distance,std::vector<Field> prescribed)
{
    const int players=int(objects.starts.size()),copies=std::max(1,players);
    const PlayerOrbits formation(domain,players);
    const int area=players ? int(objects.starts[0].ground.size()) : 0;
    const double density=YieldFraction(budget);
    const MineralBudget composition(budget,seed);
    const int wildPillars=std::max(1,int(std::lround(4*density)));
    const double oreScale=1.3+.004*(CoordinateHash(players,area,seed^0x9f27u)%101);
    const auto gemCount=[&](int n) {
        const int g=int(std::lround(n*(.08+.25*density)));
        return g<2 ? 0 : std::min(n-2,g);
    };
    std::vector<int> district(cells.size(),-1);
    std::vector<bool> used(cells.size()),exterior(cells.size());
    for (const auto& [p,recipient] : potentialMines) {
        exterior[domain.Index(p)]=true;
        for (int d=0;d<8;++d) if (domain.Contains(p+GridStep(d))) exterior[domain.Index(p+GridStep(d))]=true;
    }
    for (auto p : potentialLots) used[domain.Index(p)]=true;
    auto offshore=UnownedIslands();
    std::vector<int> islandSpace(hydrology.islands.size()+1);
    const auto core=[](Point p,Point center,int margin) {
        const auto d=p-center;
        return d.x>=-margin && d.x<=margin+1 && d.y>=-margin && d.y<=margin+1;
    };
    Each([&](Point p,std::size_t i) {
        const auto& c=cells[i];
        if (c.tile || c.overlay!=255 || !MineralGround(p,i)) return;
        if (owner[i]>=0) {
            const auto& base=objects.starts[owner[i]];
            if (!base.InDisk(p) && !core(p,base.at,base.ground.size()>=70 ? 2 : 0)) district[i]=owner[i];
            return;
        }
        if (occupied[i]) return;
        if (int id=offshore[i]) {
            if (!used[i]) ++islandSpace[id];
            district[i]=copies+id;
            return;
        }
        if (!players) { district[i]=0; return; }
        district[i]=Nearest(distance,i);
    });
    for (const auto& [p,a] : potentialMines) {
        const auto i=domain.Index(p);
        if (district[i]>=0 && district[i]<players && owner[i]<0 && distance[a][i]!=NoRoute)
            district[i]=a;
    }
    if (players>1) BalanceDistricts(distance,district,owner,composition,exterior);
    // Hold the contact row out of the independent price books. It is
    // available to the joint boundary pricing pass before publication.
    const auto assigned=district;
    const auto heldLots=used;
    if (players>1) {
        // Field books must be separated by one unpriced contact row.
        // Give the common edge to the smaller reachable grant, using
        // one order for the whole boundary, including triple points.
        std::vector<int> room(players);
        for (std::size_t i=0;i<assigned.size();++i)
            if (assigned[i]>=0 && assigned[i]<players && owner[i]<0 && !used[i]) ++room[assigned[i]];
        // A large exterior district does not give a base another home
        // anchor. Price the uncontested plot separately, taking the
        // smallest copy of a shared award before giving away its rim.
        const auto foreign=[&](Point p,int a) {
            if (!domain.Contains(p)) return false;
            const auto peer=assigned[domain.Index(p)];
            return peer>=0 && peer!=a;
        };
        std::vector<int> inside(players);
        for (int a=0;a<players;++a) for (auto p : objects.starts[a].ground) {
            const auto i=domain.Index(p);
            if (assigned[i]!=a || used[i] || exterior[i]) continue;
            bool shared=false;
            for (int d=0;d<8 && !shared;++d) shared=foreign(p+GridStep(d),a);
            if (!shared) ++inside[a];
        }
        for (int a=formation.members;a<players;++a) {
            auto& least=inside[a%formation.members];
            least=std::min(least,inside[a]);
        }
        // Compare the fraction of each grant that would fit without
        // the disputed rim. The home anchor can be scarce on a broad
        // continent, while a compact island may need the exterior more.
        const int homeNeed=std::max(1,HomeMineralRoom(budget).cells);
        const int awayNeed=std::max(1,DepositsFor(MineralBudget::OutsideFloor(composition.home),false));
        const auto priority=[&](std::size_t i) {
            const int id=assigned[i];
            // A fully funded plot has no competing claim. Its boundary
            // follows the same district order as the surrounding fields.
            const bool plot=owner[i]>=0 && id<players && inside[id%formation.members]<homeNeed;
            const std::int64_t supply=plot ? inside[id%formation.members] : id<players ? room[id] : INT_MAX;
            return std::tuple{supply*(plot ? awayNeed : homeNeed),!plot,id};
        };
        Each([&](Point p,std::size_t i) {
            if (assigned[i]<0) return;
            for (int d=0;d<8;++d) {
                const auto q=p+GridStep(d);
                if (!domain.Contains(q)) continue;
                const auto other=assigned[domain.Index(q)];
                if (other>=0 && other!=assigned[i] && priority(domain.Index(q))<priority(i)) { district[i]=-1; return; }
            }
        });
    }
    MineralShelves shelves(domain,cells,walkable,paving.wet,offshore,baseFloor,
        objects.starts,distance,district,used);
    std::vector<bool> scarce(players);
    // Preserve enough exterior to price the outside grant first.
    // A base may spend a surplus on wider deposits, never its only
    // reachable parcel for an expedition.
    if (players) {
        const MineralBudget money(budget,seed);
        const int reserve=DepositsFor(MineralBudget::OutsideFloor(money.home),true);
        std::vector<int> available(players);
        Each([&](Point p,std::size_t i) {
            const int id=district[i];
            if (owner[i]>=0 || id<0 || id>=players || used[i]) return;
            // Home fields consume the separation ring as well as their
            // deposits. Count an interior, not scattered boundary cells.
            for (int d=0;d<8;++d) {
                const auto q=p+GridStep(d);
                if (!domain.Contains(q)) return;
                const auto j=domain.Index(q);
                if (owner[j]>=0 || district[j]!=id || used[j] || cells[j].elevation!=cells[i].elevation) return;
            }
            ++available[id];
        });
        for (int a=0;a<players;++a) scarce[a]=available[a]<reserve;
        Each([&](Point,std::size_t i) {
            const int id=district[i];
            if (owner[i]<0 && id>=0 && id<players && scarce[id])
                exterior[i]=true;
        });
    }
    // A shortfall needs evidence on the original plots, before any
    // private fields use space. Even a solid carpet of gems cannot
    // exceed this value. Ignore off-plot extensions in this test.
    int homeCapacity=NoRoute;
    for (int a=0;a<players;++a) {
        const auto deposit=[&](Point p) {
            if (!domain.Contains(p)) return false;
            const auto i=domain.Index(p);
            return owner[i]==a && district[i]==a && !used[i] && !exterior[i];
        };
        int value=0;
        for (const auto p : objects.starts[a].ground) if (deposit(p)) {
            int count=1;
            for (int d=0;d<8;++d) count+=deposit(p+GridStep(d));
            value+=MineralPrice(true)*MapGenOre::SmoothData(count);
        }
        homeCapacity=std::min(homeCapacity,value);
    }
    // Island numbers are assigned by the water plan. Identify their
    // corresponding owners on the finished shore, including a common
    // relay island that maps back to itself.
    std::vector<std::vector<int>> islandGroups(islandSpace.size());
    if (formation.order==1) {
        for (int id=1;id<int(islandSpace.size());++id) islandGroups[id].push_back(id);
    } else if (islandSpace.size()>1) {
        std::map<std::array<int,MapGenControls::MaximumPlayers>,int> votes;
        const auto& water=hydrology.regions;
        Each([&](Point p,std::size_t i) {
            if (!offshore[i]) return;
            std::array<int,MapGenControls::MaximumPlayers> ids{offshore[i]};
            const auto& body=water.at(hydrology.islands[ids[0]-1].host-1);
            for (int k=1;k<formation.order;++k) {
                const auto q=domain.symmetry.Map(p,k);
                if (!domain.Contains(q)) return;
                const int id=ids[k]=offshore[domain.Index(q)];
                if (id<ids[0]) return;
                const auto& other=water.at(hydrology.islands[id-1].host-1);
                if (other.kind!=body.kind || other.level!=body.level) return;
            }
            ++votes[ids];
        });
        std::vector<int> largest(islandSpace.size());
        for (const auto& [ids,overlap] : votes) if (overlap>largest[ids[0]]) {
            largest[ids[0]]=overlap;
            islandGroups[ids[0]].assign(ids.begin(),ids.begin()+formation.order);
        }
    }
    // Team arrival times distinguish a meeting place from an expansion
    // even when a lake puts both on the same ring around the map centre.
    const auto style=FreeResourceStyle(seed,formation.order>1 ? budget : 0);
    const auto radial=[&](Point p) {
        const double mid=domain.Extent()*.5;
        return int(std::lround(std::hypot(p.x-mid,p.y-mid)));
    };
    int startRadius=0;
    for (const auto& start : objects.starts) startRadius+=radial(start.at);
    startRadius/=copies;
    const int belt=std::max(startRadius,int(std::min(domain.Width(),domain.Height())/std::sqrt(2.)));
    const auto arrivals=[&](int team,std::size_t i) {
        int own=NoRoute,rival=NoRoute;
        for (int a=0;a<players;++a) {
            auto& best=a/formation.members==team ? own : rival;
            best=std::min(best,distance[a][i]);
        }
        return std::pair{own,rival};
    };
    struct Trip {
        int first=NoRoute,last=0,position=0;
        MineralShelves::Coverage coverage;
        int Spread() const { return last-first; }
    };
    int wildGroups=0;
    // Keep an ordinary excursion available before sending a second
    // expansion around a long ridge. All counterparts must have enough
    // of a head start to absorb the detour and still defend the field.
    // The budget survey (radius zero) can quote both lots together.
    const auto measureTrip=[&](int member,std::span<const Point> sites,int demand,int reach,
                               int radius=0,bool middle=false) {
        Trip trip;
        bool leads=demand>0;
        bool outer=leads && formation.order>1 && !middle && (!radius || wildGroups>0);
        for (int k=0;k<formation.order;++k) {
            const auto i=domain.Index(sites[k]);
            const int steps=distance[formation.Slot(member,k)][i];
            trip.first=std::min(trip.first,steps);
            trip.last=std::max(trip.last,steps);
            if (formation.order==1) {
                if (leads) leads=std::ranges::none_of(distance,[&](const auto& route){return route[i]<steps;});
                continue;
            }
            if (!radius && !leads) continue;
            const auto [own,rival]=arrivals(k,i);
            leads&=own<=rival;
            const int margin=std::max(reach,own/4);
            const int detour=std::max(0,steps-belt-reach);
            outer&=steps!=NoRoute && (rival==NoRoute || rival-own>=margin+detour);
            if (radius && steps!=NoRoute) {
                const int lead=std::clamp(rival-own,-belt,belt);
                const int r=radial(sites[k]);
                const int cost=middle ? r+2*std::abs(lead)
                    : 2*std::abs(r-belt)+2*std::max(0,margin-lead);
                trip.position=std::max(trip.position,cost);
            }
        }
        if (leads && trip.Spread()<=SharedRouteTolerance && (trip.last<=belt+reach || outer))
            trip.coverage=shelves.Measure(domain,sites,demand);
        return trip;
    };
    auto sitesLog=Open(formation.order>1 ? stages : std::filesystem::path{},"resource-sites.tsv",
        "field\tstyle\tpreference\tx\ty\tradius\tteam-steps\trival-steps");
    auto offersLog=Open(stages,"mineral-offers.tsv",
        "field\tplayer\thome\tgems\tx\ty\troom\tgrowth\tpillars\tdeposits\tceiling\tprice");
    const auto keepClear=[&](std::vector<bool>& mask,std::span<const Point> parts) {
        for (auto p : parts) {
            mask[domain.Index(p)]=true;
            for (int d=0;d<8;++d) if (domain.Contains(p+GridStep(d))) mask[domain.Index(p+GridStep(d))]=true;
        }
    };
    const auto commitField=[&](Field&& field) {
        for (auto p : field.ore) shelves.Record(domain.Index(p),int(fields.size()));
        keepClear(used,field.ore);
        keepClear(used,field.pillars);
        fields.push_back(std::move(field));
    };
    std::vector<OpeningLots<Field>> opening;
    const auto gemRoom=[&] {
        int gold=0,gems=0;
        for (const auto& f:fields) (f.gems ? gems : gold)+=f.value;
        return std::max(0,MineralBudget::GemLimit(gold)-gems);
    };
    // Compare sites jointly, then price the independent growth fronts.
    std::optional<LocalWalkGraph> transfers;
    if (!paving.transfers.empty()) {
        transfers.emplace(Walking());
        for (const auto& f:prescribed) if (!f.pillars.empty() && !transfers->TryRemove(f.pillars))
            throw std::runtime_error(f.request->id+": ore pillars block access at "+Where(f.center));
    }
    auto plan=[&](bool home,bool gems,int count,int pillars,int ceiling,int minimum,int island=0,
                  bool contest=false,int backedFloor=0,int openingReach=0) {
        const bool privateFields=!island && players;
        const int members=privateFields ? formation.members : 1;
        const int participants=members*formation.order;
        if (gems) ceiling=std::min(ceiling,gemRoom()/participants);
        const auto districtOf=[&](int a) { return island ? copies+islandGroups[island][a] : a; };
        if (count<2 || ceiling<=0) return 0;
        const auto salt=CoordinateHash(int(fields.size()),count,seed^0x07e711u);
        // The budget counts deposits. A regeneration pillar owns an
        // additional cell, and its complete native ring has eight deposits.
        const int deposits=pillars ? std::max(count,8) : count;
        const int footprint=deposits+pillars;
        const int radius=FieldRadius(footprint);
        const int reach=privateFields ? 2*radius : FieldReach(footprint);
        std::vector<int> clearance(cells.size());
        // A home centre belongs to the player's plot. Its perimeter
        // may expand onto free ground on the same shelf, so the edge
        // of the clear disk does not dictate a crescent-shaped mine.
        // The normal growth radius bounds the catchment of this grant.
        const int homeReach=MapGenControls::StartingPlotGrowRadius(area)+radius;
        const auto available=[&](Point p,std::size_t i) {
            if (used[i] || district[i]<0 || (home && exterior[i])) return false;
            if (!home) {
                if (owner[i]>=0) return false;
                // Before pricing the opening balance, only the reserved
                // outside parcel or land beyond its catchment is free.
                if (!openingReach) return true;
                // commitField also consumes the eight-neighbour ring.
                // Do not let that ring leak back into a home catchment.
                for (int y=-1;y<=1;++y) for (int x=-1;x<=1;++x) {
                    const auto q=p+Point{x,y};
                    if (!domain.Contains(q)) continue;
                    const auto j=domain.Index(q);
                    const int a=district[j];
                    if (!used[j] && !exterior[j] && a>=0 && a<players &&
                        Dist2(q,objects.starts[a].at)<=Square(openingReach)) return false;
                }
                return true;
            }
            if (owner[i]>=0) return true;
            const int a=district[i];
            return a<players && Dist2(p,objects.starts[a].at)<=Square(homeReach);
        };
        const auto open=[&](Point p,int id,int z) {
            if (!domain.Contains(p)) return false;
            const auto i=domain.Index(p);
            return district[i]==id && available(p,i) && cells[i].elevation==z;
        };
        std::vector<Point> queue;
        Each([&](Point p,std::size_t i) {
            if (!available(p,i)) return;
            if (island ? std::ranges::find(islandGroups[island],district[i]-copies)==islandGroups[island].end()
                       : district[i]>=participants) return;
            for (int d=0;d<8;++d) if (!open(p+GridStep(d),district[i],cells[i].elevation)) {
                clearance[i]=1;
                queue.push_back(p);
                return;
            }
        });
        for (std::size_t k=0;k<queue.size();++k) {
            const auto p=queue[k];
            const auto i=domain.Index(p);
            for (int d=0;d<8;++d) {
                const auto q=p+GridStep(d);
                if (!open(q,district[i],cells[i].elevation)) continue;
                auto& gap=clearance[domain.Index(q)];
                if (gap) continue;
                gap=clearance[i]+1;
                queue.push_back(q);
            }
        }
        CommonGems shared;
        const int wildRadius=int(std::sqrt(area))+14;
        const int desired=home ? int(std::sqrt(area)) : wildRadius;
        std::vector<std::optional<Point>> centers(participants);
        const auto pose=[&](Point at,Point representative,int member,int turn) {
            const auto delta=privateFields ? representative-objects.starts[member].at : Direction[salt%4];
            const int d=std::abs(delta.x)>std::abs(delta.y) ? (delta.x>0 ? 1 : 3) : (delta.y>0 ? 2 : 0);
            // Only the anchor is rounded. Each independent frontier
            // follows native orthogonal axes, including on oblique turns.
            return Origin{at,Direction[domain.symmetry.Facing(d,turn)],Direction[domain.symmetry.Facing((d+1)%4,turn)]};
        };
        // Home lots can grow towards both tangents from their anchor.
        // Test the closest point of each radial segment against the
        // protected disk. This keeps each lot on one side of the base
        // without wasting the visible shoulders of a fragmented plot.
        const auto catchment=[&](Point p,Point center,int id,int z) {
            if (Dist2(p,center)>Square(reach) || !open(p,id,z)) return false;
            if (!privateFields) return true;
            const auto v=center-objects.starts[id].at,u=p-objects.starts[id].at;
            const std::int64_t along=u.x*v.x+u.y*v.y;
            const auto disk=StartPlot::DiskSquared(area);
            if (!home) return along>0 && along*along>std::int64_t(disk)*Dist2(v,{});
            if (along<=0) return false;
            const std::int64_t a=Dist2(u,{}),b=Dist2(v,{});
            if (std::min(a,b)<=disk) return false;
            if (along>=std::min(a,b)) return true;
            return a*b-along*along>disk*(a+b-2*along);
        };
        const bool comparePlots=privateFields && formation.order>1;
        const bool routeFirst=comparePlots && !home;
        // A common anchor may sit in the west pocket of one plot and
        // the east pocket of its mate. Taking both can strand every
        // subsequent grant. Count common anchors in independent parcels,
        // using the same four-way growth and the original disk clearance.
        using Parcel=std::array<int,MapGenControls::MaximumPlayers>;
        std::vector<int> parcel;
        std::vector<std::map<Parcel,int>> stock(members);
        const auto parcelOf=[&](Point p) {
            Parcel key{};
            for (int k=0;k<formation.order;++k) {
                const auto q=k ? domain.symmetry.Map(p,k) : p;
                if (!domain.Contains(q)) return Parcel{};
                const auto i=domain.Index(q);
                if (!parcel[i] || owner[i]!=formation.Slot(district[domain.Index(p)],k))
                    return Parcel{};
                key[k]=parcel[i];
            }
            return key;
        };
        if (home && comparePlots && fields.empty()) {
            parcel.resize(cells.size());
            int next=0;
            std::vector<Point> part;
            for (auto p : queue) {
                const auto i=domain.Index(p);
                if (parcel[i]) continue;
                part.assign(1,p);
                parcel[i]=++next;
                for (std::size_t j=0;j<part.size();++j) for (auto step : Direction) {
                    const auto q=part[j]+step;
                    if (!open(q,district[i],cells[i].elevation)) continue;
                    auto& label=parcel[domain.Index(q)];
                    if (!label) { label=next; part.push_back(q); }
                }
            }
            for (auto p : queue) {
                const int a=district[domain.Index(p)];
                if (a>=members) continue;
                const auto key=parcelOf(p);
                if (key[0]) ++stock[a][key];
            }
        }
        // Compare like-for-like approaches on the walk graph. Prefer
        // separate distance bands until the two radii no longer overlap.
        std::vector<std::vector<std::pair<int,int>>> previous(participants);
        if (privateFields && !home && !contest) for (const auto& f:fields) {
            if (!f.players || f.home || f.sharing) continue;
            const int a=std::countr_zero(f.players);
            int nearest=NoRoute;
            for (auto p:f.ore) nearest=std::min(nearest,distance[a][domain.Index(p)]);
            previous[a].emplace_back(nearest,FieldRadius(int(f.ore.size())));
        }
        // Alternate only when an entire group has actually been priced.
        const bool middle=style=="middle" || (style=="both" && (contest || wildGroups%2));
        FieldRoom room;
        const int demand=privateFields && !home && !contest && deposits>=4 ? deposits : 0;
        struct Rank {
            bool ring;
            int provision,capacity,range,added,level,idle,primary;
            bool sameLevel;
            int secondary,tertiary;
            std::uint32_t tie;
            auto operator<=>(const Rank&) const = default;
        };
        std::vector<Rank> best(members);
        std::vector<std::vector<std::array<Point,MapGenControls::MaximumPlayers>>> anchors(members);
        for (const auto p : queue) {
            const auto i=domain.Index(p);
            const int a=island ? 0 : district[i];
            if (a>=members || district[i]!=districtOf(a) || (owner[i]>=0)!=home) continue;
            std::array<Point,MapGenControls::MaximumPlayers> sites{};
            int gap=clearance[i];
            bool sameLevel=true;
            for (int k=0;k<formation.order;++k) {
                const int b=a+k*members;
                const auto q=sites[k]=k ? domain.symmetry.Map(p,k) : p;
                if (!domain.Contains(q)) { gap=0; break; }
                const auto j=domain.Index(q);
                if (district[j]!=districtOf(b) || !clearance[j] || (owner[j]>=0)!=home) { gap=0; break; }
                gap=std::min(gap,clearance[j]);
                sameLevel&=cells[i].elevation==cells[j].elevation;
                if (island) for (int t=0;t<k;++t) if (districtOf(t)==districtOf(k)) {
                    const auto d=q-sites[t];
                    gap=std::min(gap,std::max(std::abs(d.x),std::abs(d.y))/2);
                }
            }
            if (!gap) continue;
            const auto trip=privateFields ? measureTrip(a,std::span(sites).first(formation.order),demand,reach,
                routeFirst ? radius : 0,middle) : Trip{};
            if (trip.last==NoRoute) continue;
            if (backedFloor) anchors[a].push_back(sites);
            const auto key=CoordinateHash(p.x,p.y,salt);
            if (contest && gap>=2) shared.Consider(domain,formation,a,sites,distance,wildRadius);
            const int spread=privateFields ? trip.Spread() : 0;
            const auto [added,idle,land,level]=trip.coverage;
            // Compare usable interiors in the same units as walking
            // distance. A covered summit gives no further advantage.
            const int benefit=added ? FieldRadius(land/formation.order) : 0;
            const int disparity=routeFirst && !contest ? std::max(0,spread-SharedRouteTolerance) : 0;
            const int score=privateFields ? std::max({std::abs(trip.first-desired),std::abs(trip.last-desired),spread})
                +trip.position+disparity+int(key%(radius+1))-benefit : 0;
            // Once a full field fits on all copies, compare access on the
            // actual walk graph before rewarding extra unused space. A wide
            // terrace behind a long detour can otherwise outrank every
            // near-side plot. A pillar still needs its complete first ring.
            const int roomScore=std::min(radius+1,gap);
            // A pillar is optional at home. A complete but tiny ring
            // must not outrank a whole compact field when the grade
            // itself is still to be chosen from the common capacity.
            int range=0;
            if (privateFields && !previous[a].empty()) {
                for (int k=0;k<formation.order;++k) {
                    const int b=formation.Slot(a,k),steps=distance[b][domain.Index(sites[k])];
                    for (auto [prior,r]:previous[b])
                        range=std::min(range,std::abs(steps-radius-prior)-radius-r);
                }
            }
            Rank rank{!comparePlots || !pillars || home || gap>1,footprint,footprint,range,added,level,idle,
                routeFirst ? -score : roomScore,sameLevel,
                routeFirst ? -spread : -score,routeFirst ? roomScore : -spread,key};
            if (centers[a] && rank<=best[a]) continue;
            if (privateFields && gap<=reach) {
                int space=footprint;
                for (int k=0;k<formation.order && space;++k) {
                    const auto b=formation.Slot(a,k);
                    const auto frame=pose(sites[k],p,a,k);
                    const auto z=cells[domain.Index(frame.p)].elevation;
                    // Capacity is the smallest individual catchment.
                    // Corresponding corners need not be on every shelf.
                    space=std::min(space,room.Measure(reach,space,[&](Point d) {
                        return catchment(frame(d),frame.p,b,z);
                    }));
                }
                rank.provision=rank.capacity=space;
                if (!stock[a].empty() && space<footprint) {
                    const auto group=parcelOf(p);
                    int left=0;
                    for (const auto& [other,n] : stock[a]) {
                        bool free=true;
                        for (int k=0;k<formation.order;++k) if (group[k]==other[k]) { free=false; break; }
                        if (free) left+=n;
                    }
                    // A full first lot always wins. On divided plots
                    // prefer a useful remainder before a larger fragment.
                    rank.provision=std::min(footprint,space+std::min(space,left));
                }
            }
            if (!centers[a] || rank>best[a]) {
                for (int k=0;k<formation.order;++k) centers[a+k*members]=sites[k];
                best[a]=rank;
            }
        }
        if (home && gems && !opening.empty()) {
            bool added=false;
            for (int a=0;a<members;++a) {
                auto& prices=opening[a];
                if (!centers[a] || prices.high+1==int(prices.sums.size())) continue;
                std::vector<Field> group;
                for (int k=0;k<formation.order;++k) {
                    const int player=formation.Slot(a,k);
                    const auto p=*centers[player];
                    const auto frame=pose(p,*centers[a],a,k);
                    const int z=cells[domain.Index(p)].elevation;
                    Field field{1u<<player,true,true,{},{},0};
                    field.center=p;
                    field.turn=k;
                    GrowMinerals(field.growth,frame,radius,0,footprint,NoRoute,salt,
                        [&](Point q){return catchment(q,p,player,z);});
                    group.push_back(std::move(field));
                }
                if (!prices.Offer(std::move(group),deposits,best[a].capacity)) continue;
                for (const auto& f : prices.lots.back().fields) keepClear(used,f.growth);
                added=true;
            }
            return int(added);
        }
        std::vector<unsigned> sharing(participants);
        if (contest) {
            const int prior=int(std::ranges::count_if(fields,[](const auto& f){return !f.home && f.players==1u;}));
            sharing=shared.Match(formation,centers,MaximumWildFields-prior);
            if (std::ranges::none_of(sharing,[](unsigned mask){return mask!=0;})) return 0;
        }
        std::vector<Origin> poses;
        int collar=NoRoute;
        for (int a=0;a<participants;++a) {
            if (!centers[a]) return 0;
            const auto p=*centers[a];
            const int member=a%members,turn=a/members;
            poses.push_back(pose(p,*centers[member],member,turn));
            if (island) for (int b=0;b<a;++b) if (districtOf(a)==districtOf(b)) {
                const auto diff=p-poses[b].p;
                collar=std::min(collar,std::max(std::abs(diff.x),std::abs(diff.y))/2);
            }
        }
        std::vector<Field> batch;
        batch.reserve(participants);
        for (int a=0;a<participants;++a) {
            const auto& frame=poses[a];
            const int z=cells[domain.Index(frame.p)].elevation;
            Field field{privateFields ? 1u<<a : 0,home,gems,{},{},0};
            field.island=island ? islandGroups[island][a] : 0;
            field.sharing=sharing[a];
            field.center=frame.p;
            field.turn=a/members;
            field.stride=members;
            GrowMinerals(field.growth,frame,radius,pillars,footprint,collar,salt,
                [&](Point p){return catchment(p,frame.p,districtOf(a),z);});
            batch.push_back(std::move(field));
        }
        // Keep the available gold even if a compact shelf cannot pay
        // the full quote. Only the unspent balance can become gems.
        // The books use prefixes of the same list of pillars. Check
        // their joint footprint once as it grows. A smaller quote may
        // remove pillars, but cannot introduce an unchecked one.
        std::vector<Point> proposed;
        std::set<int> evidence;
        if (transfers && pillars)
            for (const auto& f : fields) proposed.insert(proposed.end(),f.pillars.begin(),f.pillars.end());
        const int value=BalanceFields(std::span(batch),deposits,pillars,ceiling,
            (privateFields || island) && !home && !gems,[&](const Field& f,Point p) {
                if (privateFields && core(p,objects.starts[std::countr_zero(f.players)].at,2)) return false;
                if (space.floorGoals.contains(int(domain.Index(p)))) return false;
                if (!transfers) return true;
                proposed.push_back(p);
                if (!evidence.empty() && !evidence.contains(transfers->Index(p))) return true;
                if (KeepsApproaches(*transfers,proposed,&evidence)) return true;
                proposed.pop_back();
                return false;
            },contest ? minimum : 0);
        if (offersLog.is_open()) for (int a=0;a<participants;++a) {
            const auto& f=batch[a];
            offersLog<<fields.size()+a<<'\t'<<a<<'\t'<<home<<'\t'<<gems<<'\t'
                <<f.center.x<<'\t'<<f.center.y<<'\t'<<best[a%members].capacity<<'\t'
                <<f.growth.size()<<'\t'<<f.pillars.size()<<'\t'<<f.ore.size()<<'\t'<<ceiling<<'\t'<<value<<'\n';
        }
        if (!value || value<minimum || (island && std::ranges::any_of(batch,[](const Field& f) {
            return f.ore.size()+f.pillars.size()<4;
        }))) return 0;
        if (value<backedFloor) {
            // A compact gold award may occupy the only usable parcel.
            // Measure the remaining room at the same complete orbits,
            // including the separation ring of the actual priced outline.
            // A fringe need not line up with its counterparts.
            std::vector<bool> blocked(cells.size());
            for (const auto& f:batch) {
                keepClear(blocked,f.ore);
                keepClear(blocked,f.pillars);
            }
            const int need=DepositsFor(backedFloor-value,true);
            const int extent=2*FieldRadius(need);
            for (int m=0;m<members;++m) {
                const bool fits=std::ranges::any_of(anchors[m],[&](const auto& sites) {
                    for (int k=0;k<formation.order;++k) {
                        const auto p=sites[k];
                        if (blocked[domain.Index(p)]) return false;
                        const int b=formation.Slot(m,k),z=cells[domain.Index(p)].elevation;
                        if (room.Measure(extent,need,[&](Point d) {
                            const auto q=p+d;
                            return catchment(q,p,b,z) && !blocked[domain.Index(q)];
                        })<need) return false;
                    }
                    return true;
                });
                if (!fits) return 0;
            }
        }
        for (auto& field : batch) {
            if (routeFirst && !stages.empty()) {
                const auto p=field.center;
                const auto [own,rival]=arrivals(field.turn,domain.Index(p));
                sitesLog<<fields.size()<<'\t'<<style<<'\t'<<(middle ? "middle" : "outer")<<'\t'
                    <<p.x<<'\t'<<p.y<<'\t'<<radial(p)<<'\t'<<own<<'\t'<<(rival==NoRoute ? -1 : rival)<<'\n';
            }
            // Only the committed field changes its neighbours’ prices.
            commitField(std::move(field));
        }
        if (routeFirst) ++wildGroups;
        return value;
    };

    // Count each physical field exactly once. Island lots and public
    // objectives spend the same exterior allowance as personal expeditions.
    std::set<Point> publicGold;
    int outsideRoom=NoRoute,publicReserve=0;
    if (!players) {
        // A map diamond contains approximately two cells per unit of
        // Width*Height. Price a selection from its actual vacant area,
        // leaving room for access and the rest of the finishing passes.
        const int areaUnits=selection.empty() ? domain.Width()*domain.Height() : int(selection.size()/2);
        const int groups=std::clamp(areaUnits/1950,2,6);
        int total=std::max(2*groups,budget/7);
        if (!selection.empty()) total=std::min(total,int(std::lround(density*selection.size()/16.)));
        const int gems=gemCount(total);
        for (int k=0;k<groups-1;++k)
            plan(false,false,int(std::lround((total-gems)*oreScale/(groups-1))),wildPillars,NoRoute,0);
        if (composition.mix) plan(false,true,gems,0,NoRoute,0);
    } else {
        const MineralBudget money(budget,seed);
        const auto [requested,ordinary,homePillars]=OpeningGrant(money,density);
        const auto book=[&](bool base,bool gems,int target,int pillars=0,int floor=1,int backedFloor=0) {
            if (target<MineralPrice(gems)*2) return 0;
            return plan(base,gems,DepositsFor(target,gems),pillars,target,floor,0,false,backedFloor);
        };
        int home=book(true,false,ordinary,homePillars);
        // A fragmented plot can have enough land but insufficient gold
        // to support the gem allowance. Price the missing ordinary share
        // on further connected plots before assigning the gem balance.
        const int main=home;
        // A tight district may have no exterior lot large enough for
        // a productive gold field. Price the mandatory outside grant
        // alongside the opening, before spending the remaining gem cap.
        const int minimumTotal=money.lower+MineralBudget::OutsideFloor(money.lower);
        const int rockMinimum=(main*2+4)/5;
        const int viable=rockMinimum+MineralPrice(false)*MineralOffers::MaxLoss;
        // A reserved, productive exterior field can carry the ordinary
        // share of the floor. Do not consume the few remaining common
        // home anchors with a second gold field when gems can finish it.
        std::vector<int> reserve(players);
        for (const auto& [p,recipient]:potentialMines) {
            const auto i=domain.Index(p);
            if (district[i]>=0 && district[i]<players && owner[i]<0 && !used[i]) ++reserve[district[i]];
        }
        // A small first lot can leave too little space on the home
        // shelf to finance even the opening. Bring the first productive
        // outside lot forward in that case. Only its *paid* gold backs
        // the gem allowance. Charge it once to the same exterior ledger,
        // pillar count and field limit as the ordinary outside grants.
        const int openingCredit=home+gemRoom()/players;
        // On a plot with little room above the gem-only floor, buying
        // more ordinary ore at home directly competes with that floor.
        const bool advance=main && homeCapacity>=money.lower && homeCapacity<money.lower+main &&
            openingCredit<minimumTotal;
        const int requestTotal=requested+MineralBudget::OutsideFloor(requested);
        const int supportGold=(requestTotal*money.Gold+money.Gold+money.Gems-1)/(money.Gold+money.Gems);
        const int advancePrice=std::min(MineralBudget::OutsideFloor(money.lower),
            std::max(rockMinimum,supportGold-main)+MineralPrice(false)*MineralOffers::MaxLoss);
        const int openingReach=MapGenControls::StartingPlotGrowRadius(area)+
            FieldRadius(DepositsFor(std::max(0,requested-main),true));
        const int earlyGold=advance ? plan(false,false,DepositsFor(advancePrice,false),std::min(2,wildPillars),
            advancePrice,rockMinimum,0,false,0,openingReach) : 0;
        if (earlyGold) {
            // The first expedition now owns its exact separation ring
            // in used. Keep the unsold parcel for the balance, without
            // charging the potential outline a second ring of its own.
            std::fill(exterior.begin(),exterior.end(),false);
            for (const auto& [p,recipient] : potentialMines) exterior[domain.Index(p)]=true;
            for (std::size_t i=0;i<district.size();++i) {
                const int a=district[i];
                if (owner[i]<0 && a>=0 && a<players && scarce[a]) exterior[i]=true;
            }
        }
        const int initialCapital=home+earlyGold+gemRoom()/players;
        const int support=rockMinimum+MineralBudget::GemLimit(rockMinimum);
        bool deferGold=!earlyGold && formation.order>1 && initialCapital>=money.lower && initialCapital<minimumTotal &&
            initialCapital+support>=minimumTotal && std::ranges::min(reserve)>=DepositsFor(viable,false)+1;
        if (deferGold) {
            // Deferring the ordinary lot also requires a distinct gem
            // parcel for the unpaid exterior balance. A reservation for
            // one dense grant cannot be counted for both kinds of ore.
            const int balance=std::max(0,MineralBudget::OutsideFloor(money.lower)-rockMinimum);
            const int need=DepositsFor(viable,false)+std::min(2,wildPillars)+DepositsFor(balance,true);
            std::vector<int> room(formation.members);
            Each([&](Point p,std::size_t i) {
                const int id=district[i];
                if (id<0 || id>=formation.members || owner[i]>=0 || used[i] || room[id]>=need) return;
                // Only complete orbits can host the second centre. The
                // interior of one district alone cannot secure a grant.
                for (int k=1;k<formation.order;++k) {
                    const auto q=domain.symmetry.Map(p,k);
                    if (!domain.Contains(q)) return;
                    const auto j=domain.Index(q);
                    if (district[j]!=formation.Slot(id,k) || owner[j]>=0 || used[j]) return;
                }
                // Count the interior after the same eight-neighbour
                // clearance used by commitField. Isolated rim cells
                // cannot accommodate a second independent field.
                for (int d=0;d<8;++d) {
                    const auto q=p+GridStep(d);
                    if (!domain.Contains(q)) return;
                    const auto j=domain.Index(q);
                    if (district[j]!=id || owner[j]>=0 || used[j] || cells[j].elevation!=cells[i].elevation) return;
                }
                ++room[id];
            });
            deferGold=std::ranges::min(room)>=need;
        }
        while (!deferGold && home+earlyGold+gemRoom()/players<minimumTotal && home<ordinary) {
            // Spend only the gold needed to support the target mix.
            // A second full-size ordinary lot can exhaust the common
            // anchor space before the denser gem grant has a seat.
            const int goldFloor=((minimumTotal)*money.Gold+money.Gold+money.Gems-1)/(money.Gold+money.Gems);
            const int paid=book(true,false,std::min(ordinary,goldFloor+MineralPrice(false)*MineralOffers::MaxLoss-earlyGold)-home,0);
            if (!paid) break;
            home+=paid;
        }
        const int homeGold=home;
        // Until another ordinary field is secured, reserve three exterior
        // credits for every five opening credits, rounded to whole gem units.
        const int capital=homeGold+earlyGold+gemRoom()/players+(deferGold ? support : 0);
        const int funded=capital/money.Unit*5/8*money.Unit;
        // An advanced lot means the opening and its outside balance
        // compete for the same small shoulder. Cover the hard floor
        // plus the usual one-cell smoothing allowance before leaving
        // the remaining land for the outstanding expedition.
        const int limit=earlyGold ? std::min(requested,money.lower+MineralPrice(true)*MineralOffers::MaxFrame) :
            requested;
        const int target=std::clamp(funded,money.lower,limit);
        // Quote additional compact lots separately. Their outlines can
        // turn in different directions around a base, but none can wind
        // round its protected disk. Spend the remainder in gems.
        // Each award consumes a new connected lot and strictly reduces
        // the deficit. A fragmented shelf need not fit in four patches.
        if (formation.members>1 && formation.order>1 && home<target && (money.mix || home<money.lower)) {
            auto before=used;
            // These lots are quoted before any are committed. All the
            // retained lots must fit the same shared gem allowance.
            const int openingRoom=std::min(target-home,gemRoom()/copies);
            for (int a=0;a<formation.members;++a) opening.emplace_back(openingRoom);
            const int unit=OpeningLots<Field>::unit;
            int price=0;
            while (unit*price<openingRoom &&
                (home+unit*price<money.lower || openingRoom-unit*price>unit*MineralOffers::MaxFrame)) {
                if (!book(true,true,openingRoom-unit*price)) break;
                price=std::ranges::min_element(opening,{},&OpeningLots<Field>::high)->high;
                while (price && std::ranges::any_of(opening,[&](const auto& o){return o.sums[price].lot<0;})) --price;
            }
            used=std::move(before);
            for (auto& menu : opening) menu.Assign(price,[&](Field&& f,int room) {
                if (offersLog.is_open()) offersLog<<fields.size()<<'\t'<<std::countr_zero(f.players)<<"\t1\t1\t"
                    <<f.center.x<<'\t'<<f.center.y<<'\t'<<room<<'\t'<<f.growth.size()<<"\t0\t"
                    <<f.ore.size()<<'\t'<<target-home<<'\t'<<f.value<<'\n';
                commitField(std::move(f));
            });
            home+=unit*price;
            opening.clear();
        } else while (home<money.lower || (money.mix && target-home>MineralPrice(true)*MineralOffers::MaxFrame)) {
            const int add=book(true,true,target-home);
            if (!add) break;
            home+=add;
        }
        const int floor=MineralBudget::OutsideFloor(home);
        const int cushion=MineralPrice(true)*MineralOffers::MaxFrame;
        const int guaranteed=std::min(2*home,floor+cushion);
        if (money.mix && formation.order>1 && players>1) {
            // A contested endowment is indivisible. Budget one starting
            // value plus the largest attainable joint-price increment.
            publicReserve=std::min((2*home-guaranteed)*players,
                std::max(home,(2*home*players+9)/10)+formation.order*MineralPrice(true)*MineralOffers::MaxLoss);
        }
        const int goal=std::clamp(money.Outside(home),guaranteed,2*home-(publicReserve+players-1)/players);
        // Use the full price of a central objective once, not once per
        // player. The global hard ceiling is also applied to actual lots.
        const int total=home+goal+(publicReserve+players-1)/players;
        const int rockGoal=std::clamp((MineralBudget::Gold*total+money.mix+3)/
            (MineralBudget::Gold+money.mix)-homeGold,0,goal);
        int wild=earlyGold,grants=int(earlyGold!=0);
        // A regeneration ring and its ordinary apron must not displace
        // the minimum grant. Under pressure prefer the denser gem lots.
        std::vector<int> roomOutside(formation.members);
        bool shelfOffer=false,separateShelves=false;
        std::vector<int> firstShelf(formation.members,-1);
        const int half=(goal+1)/2;
        const int shelfRoom=DepositsFor(half,true);
        const int shelfReach=2*FieldRadius(shelfRoom);
        Each([&](Point p,std::size_t i) {
            const int id=district[i];
            if (id<0 || id>=formation.members || owner[i]>=0 || used[i]) return;
            // A roomy district may have very little in common with
            // its partners. Budget ordinary fields from shared sites.
            std::array<Point,MapGenControls::MaximumPlayers> sites{p};
            for (int k=1;k<formation.order;++k) {
                const auto q=sites[k]=domain.symmetry.Map(p,k);
                if (!domain.Contains(q)) return;
                const auto j=domain.Index(q);
                const int peer=formation.Slot(id,k);
                if (district[j]!=peer || owner[j]>=0 || used[j]) return;
            }
            ++roomOutside[id];
            if (separateShelves || shelves.components.empty()) return;
            const auto trip=measureTrip(id,std::span(sites).first(formation.order),shelfRoom,shelfReach);
            shelfOffer|=trip.coverage.added>0;
            if (trip.coverage.added!=formation.order) return;
            auto& first=firstShelf[id];
            if (first<0) first=shelves.label[i];
            else if (first!=shelves.label[i]) separateShelves=true;
        });
        // Price the minimum gold that can carry the rest of the grant
        // at the global gem ceiling. A shortfall below the preferred
        // field size still needs one ordinary lot with a complete ring.
        // Adding g gold pays g directly and frees g * Gems/Gold in gems.
        const int deficit=std::max(0,goal-gemRoom()/players);
        const int requiredGold=wild+(std::max(0,deficit-wild)*MineralBudget::Gold+
            MineralBudget::Gold+MineralBudget::Gems-1)/(MineralBudget::Gold+MineralBudget::Gems);
        const int oreGroups=std::min((wildPillars+1)/2,
            std::max(int(requiredGold>0),rockGoal/std::max(1,rockMinimum)));
        for (int k=int(advance);k<oreGroups;++k) {
            const int cap=std::min(goal-wild,std::max({(rockGoal-wild)/(oreGroups-k),floor-wild,
                wild<requiredGold ? std::max(requiredGold-wild,viable) : 0}));
            if (cap<rockMinimum) break;
            // Keep the dense option on a tight shelf if a gold field
            // would consume the only parcel without paying the floor.
            const int backedFloor=gemRoom()/players>=floor-wild ? std::max(0,floor-wild) : 0;
            const int value=book(false,false,cap,std::min(2,wildPillars-2*k),rockMinimum,backedFloor);
            if (!value) break;
            wild+=value;
            ++grants;
        }
        if (money.mix && players>1 && style!="outer" && density>=.20 && grants+2<MaximumWildFields && wild>=floor) {
            const int compact=plan(false,true,9,0,goal-wild,1,0,true);
            grants+=int(compact!=0);
            wild+=compact;
        }
        for (;grants<MaximumWildFields && wild<goal && (money.mix || wild<floor);++grants) {
            int grant=goal-wild;
            // Where a shelf and another compact lot both fit, give the
            // second destination a real share instead of a rounding tail.
            // Two separate shelf destinations for the same orbit can
            // split the allowance when all districts have ample room.
            // In tighter quarters keep the full floor in the first quote.
            if (!grants && shelfOffer) {
                const int room=std::ranges::min(roomOutside),need=DepositsFor(goal,false);
                if (separateShelves && room>=2*need && goal-half>=9*MineralPrice(true)*MapGenOre::SmoothData(4))
                    grant=half;
                else {
                    const int first=std::max(half,floor+MineralPrice(true)*MineralOffers::MaxLoss);
                    // This quote is for two gem fields. Count the extra
                    // rim of each compact field at its own grade.
                    if (goal-first>=9*MineralPrice(true)*MineralOffers::MaxFrame &&
                        room>=DepositsFor(first,true)+DepositsFor(goal-first,true)) grant=first;
                }
            }
            // A zero-pillar gold quote can never pass the productive
            // wild-field rule. All pillar grants were priced above.
            const int add=book(false,true,grant);
            if (!add) break;
            wild+=add;
        }
        outsideRoom=(2*home-wild)*players;
        auto report=Open(stages,"mineral-budget.tsv","nominal\tmin\tmax\thome-target\thome\tpercent\twild-target\twild\twild-min\tplot-capacity");
        report<<money.nominal<<'\t'<<money.lower<<'\t'<<money.upper<<'\t'<<target<<'\t'<<home<<'\t'
            <<money.share<<'\t'<<goal<<'\t'<<wild<<'\t'<<floor<<'\t'<<homeCapacity<<'\n';
        if (home<money.lower && homeCapacity>=money.lower)
            throw std::runtime_error("unspent home mineral budget, home="+std::to_string(home)+
                " minimum="+std::to_string(money.lower)+" plot capacity="+std::to_string(homeCapacity));
        if (!home || wild<floor) throw std::runtime_error("insufficient accessible exterior mineral capacity, home="+
            std::to_string(home)+" outside="+std::to_string(wild)+" required="+std::to_string(floor));
    }
    // A lake island at the pivot is a single contested objective. Never
    // sell its surface as several small offshore grants first.
    const int side=domain.symmetry.sum;
    const auto mid=formation.order>1 ? domain.Index({side/2,side/2}) : 0;
    const int host=formation.order>1 && players>1 ? LakeHost(hydrology,offshore[mid]) : 0;
    const int hub=host ? offshore[mid] : 0;
    for (int id=1;id<int(islandSpace.size());++id) {
        const auto& group=islandGroups[id];
        if (group.empty() || (hub && std::ranges::find(group,hub)!=group.end())) continue;
        int available=islandSpace[id];
        for (int other : group) available=std::min(available,islandSpace[other]);
        if (available<4) continue;
        const bool lake=LakeHost(hydrology,id)!=0;
        const auto roll=CoordinateHash(id,0,seed^0x4e85du);
        if (!lake && roll%100>=40) continue;
        const int size=lake ? std::clamp(available/12,8,24) : std::max(4,2+int(std::lround(6*density)));
        const int shares=int(std::ranges::count(group,id));
        const int perField=std::max(4,(size+shares-1)/shares);
        const auto islandGrant=[&](bool gems,int cells,int rods) {
            const int cap=(outsideRoom-publicReserve)/formation.order;
            const int price=plan(false,gems,cells,rods,cap,0,id);
            outsideRoom-=price*formation.order;
            return price;
        };
        if (!composition.mix) islandGrant(false,std::max(8,perField),1);
        else if (islandGrant(true,perField,0) && lake &&
            fields.back().ore.size()*shares>=12 && (roll>>9)%4==0) islandGrant(false,8,1);
    }
    outsideRoom=std::min(outsideRoom,gemRoom());
    if (composition.mix && players>1 && formation.order>1 && outsideRoom>=1) {
        // A public field uses only the remaining outside allowance.
        std::vector<int> homes(players);
        for (const auto& f : fields) if (f.home)
            for (int a=0;a<players;++a) if (f.players&(1u<<a)) homes[a]+=f.value;
        const int homeValue=std::ranges::max(homes);
        // Ten percent of the final exterior value includes the prize itself.
        int other=0;
        for (const auto& f:fields) if (!f.home) other+=f.value;
        const int threshold=(other+8)/9;
        const int minimum=std::max(threshold,std::min(homeValue,outsideRoom));
        const auto ground=[&](Point p,std::size_t i,int island) {
            const int z=cells[i].elevation;
            return !used[i] && offshore[i]==island && owner[i]<0 && FreeFlat(p,z) && MineralGround(p,i) ? z : -1;
        };
        const auto available=[&](Point p,std::size_t i) { return ground(p,i,0); };
        const int lake=host ? host : paving.wet.empty() ? 0 : paving.wet[mid];
        PublicGems bonus;
        const bool lakeside=lake>0 &&
            (host || hydrology.regions.at(lake-1).kind==WaterKind::Lake);
        if (hub || !lakeside || domain.symmetry.Reflection()) bonus=CommonGround(domain,formation,minimum,outsideRoom,distance,shelves,seed,
            [&](Point p,std::size_t i){return ground(p,i,hub);},
            [&](std::size_t i){return startSurface[i]==StartSurface::Road;});
        if (minimum && ((!hub && !lakeside) || bonus.cells.empty())) {
            // Split one endowment among contested sites. Each lot
            // has its own connected growth and its own exact price book.
            constexpr int unit=MineralPrice(true);
            const int per=(minimum+formation.order-1)/formation.order;
            const int limit=std::min(per+unit*MineralOffers::MaxLoss,outsideRoom/formation.order);
            const int capacity=(limit+unit-1)/unit;
            const double scale=std::sqrt(minimum/(std::numbers::pi*unit*MapGenOre::SmoothData(4)));
            const auto banks=lakeside ? CommonBanks(domain,formation,distance,objects.starts,paving.wet,lake,
                hydrology.regions.at(lake-1).level,scale,available) :
                CommonShelves(domain,formation,distance,objects.starts,shelves,bonus,per,scale,available);
            std::vector<Field> lots;
            for (const auto& bank : banks) {
                auto& lot=lots.emplace_back(Field{0,false,true,{},{},0});
                const Origin local{bank.at,{1,0},{0,1}};
                const int radius=int(std::ceil(bank.room));
                GrowMinerals(lot.growth,local,radius,0,capacity,radius+1,seed,[&](Point p) {
                    if (Dist2(bank.at,p)>bank.room*bank.room || !domain.Contains(p)) return false;
                    // A shore can turn away from the other sites. Clip only
                    // the facing edge, keeping an eight-neighbour price halo
                    // across each perpendicular bisector.
                    if (lakeside) for (const auto& peer:banks) if (peer.at!=bank.at) {
                        const auto d=bank.at-peer.at;
                        if (Dist2(peer.at,p)-Dist2(bank.at,p)<=std::abs(d.x)+std::abs(d.y)) return false;
                    }
                    const auto i=domain.Index(p);
                    // Reserve both approaches to the core. The final
                    // prefix is checked again with real pillar obstacles.
                    if (lakeside) {
                        const int turn=int(lots.size())-1;
                        for (int m=0;m<formation.members;++m) for (int t:{turn,(turn+1)%formation.order})
                            if (distance[formation.Slot(m,t)][i]<bank.earliest) return false;
                    }
                    return available(p,i)==bank.level &&
                        std::ranges::all_of(distance,[&](const auto& c){return c[i]!=NoRoute;});
                });
            }
            // Check the actual footprint and all existing ore pillars
            // before recording a competitive offer for the later stages.
            const auto fair=[&]() {
                for (std::size_t k=0;k<banks.size();++k) {
                    auto& contest=publicBanks.emplace_back();
                    contest.cells=lots[k].ore;
                    for (int m=0;m<formation.members;++m) for (int t=0;t<2;++t)
                        contest.sides[t].push_back(objects.starts[formation.Slot(m,int((k+t)%banks.size()))].at);
                }
                auto graph=Walking();
                std::vector<Point> pillars;
                for (const auto& f : fields) pillars.insert(pillars.end(),f.pillars.begin(),f.pillars.end());
                if (KeepsApproaches(graph,pillars)) return true;
                publicBanks.clear();
                return false;
            };
            const bool priced=limit>=per && !lots.empty() && BalanceFields(std::span(lots),capacity,0,limit,false,
                [](const Field&,Point){return true;},per);
            const bool claimed=priced && fair();
            if (lakeside) {
                auto prices=Open(stages,"public-shore-offer.tsv",
                    "minimum\tceiling\tturns\tsites\tpriced\taccessible");
                prices<<minimum<<'\t'<<outsideRoom<<'\t'<<formation.order<<'\t'<<lots.size()<<'\t'
                    <<priced<<'\t'<<claimed<<'\n';
                auto sites=Open(stages,"public-shore-sites.tsv","x\ty\tavailable\tprice");
                for (std::size_t i=0;i<lots.size();++i)
                    sites<<banks[i].at.x<<'\t'<<banks[i].at.y<<'\t'<<lots[i].growth.size()<<'\t'<<lots[i].value<<'\n';
            }
            if (claimed) {
                bonus={{side,side},domain.Extent(),0,{}};
                auto trace=Open(stages,lakeside ? "public-gem-banks.tsv" : "public-gem-shelves.tsv",
                    "field\tturn\tx\ty\tlevel\tradius\tvalue\tcells");
                for (std::size_t k=0;k<banks.size();++k) {
                    const auto& b=banks[k];
                    const auto& lot=lots[k];
                    trace<<fields.size()<<'\t'<<k<<'\t'<<b.at.x<<'\t'<<b.at.y<<'\t'<<b.level<<'\t'
                        <<b.room<<'\t'<<lot.value<<'\t'<<lot.ore.size()<<'\n';
                    for (auto p : lot.ore) {
                        bonus.cells.insert(p);
                        const auto dist=std::hypot(p.x-side*.5,p.y-side*.5);
                        bonus.inner=std::min(bonus.inner,int(std::floor(dist)));
                        bonus.outer=std::max(bonus.outer,int(std::ceil(dist)));
                    }
                }
            }
        }
        if (!bonus.cells.empty()) {
            Field field{0,false,true,{},{},0};
            field.publicGems=true;
            field.center={bonus.twice.x/2,bonus.twice.y/2};
            for (auto p : bonus.cells) {
                field.ore.push_back(p);
                shelves.Record(domain.Index(p),int(fields.size()));
                field.value+=MineralPrice(true)*MineralFrame(p,[&](Point q){return bonus.cells.contains(q);});
            }
            // A single common patch can have a gold apron. The smoothing
            // kernel includes both minerals. Converting a frame to gold
            // costs 25 credits and removes 50 credits from the gem part.
            if (bonus.shape!="banks" && (CoordinateHash(side,other,seed)&1u)) {
                auto edge=field.ore;
                std::ranges::sort(edge,std::greater<>(),[&](Point p) {
                    return Dist2(p,field.center);
                });
                int room=std::min(field.value-threshold,field.value/3);
                for (auto p:edge) {
                    const int cost=MineralPrice(false)*MineralFrame(p,[&](Point q){return bonus.cells.contains(q);});
                    if (cost>room || !cost || publicGold.size()*2>=field.ore.size()-1) continue;
                    publicGold.insert(p);
                    room-=cost;
                    field.value-=cost;
                }
            }
            auto trace=Open(stages,"public-gems.tsv","field\tcenter2x\tcenter2y\tinner\touter\tcells\tvalue\thome-value\tshape");
            trace<<fields.size()<<'\t'<<bonus.twice.x<<'\t'<<bonus.twice.y<<'\t'<<bonus.inner<<'\t'
                <<bonus.outer<<'\t'<<field.ore.size()<<'\t'<<field.value<<'\t'<<homeValue<<'\t'<<bonus.shape<<'\n';
            fields.push_back(std::move(field));
        }
    }
    if (!prescribed.empty()) CreditFields(prescribed);
    // Relax the provisional pillars over the whole priced field. A move
    // may not alter the price, a mandatory landing or an existing passage.
    std::vector<Point> moved;
    for (auto& f:fields) {
        const auto player=std::countr_zero(f.players);
        const auto before=f.pillars;
        MineralGeometry::Distribute(f,[&](Point p) {
            return !space.floorGoals.contains(int(domain.Index(p))) &&
                (!f.players || !core(p,objects.starts[player].at,2));
        });
        if (transfers && f.pillars!=before) {
            moved.clear();
            for (const auto& g:fields) moved.insert(moved.end(),g.pillars.begin(),g.pillars.end());
            if (!KeepsApproaches(*transfers,moved)) {
                for (auto p:before) std::erase(f.ore,p);
                for (auto p:f.pillars) if (std::ranges::find(before,p)==before.end()) f.ore.push_back(p);
                f.pillars=before;
            }
        }
    }
    auto contacts=Open(stages,"mineral-contacts.tsv","field\tadded\tremoved\tjoined");
    MineralGeometry::Contacts{}.Join(fields,[&](const Field& f,Point p) {
        if (!domain.Contains(p)) return false;
        const auto i=domain.Index(p);
        const int a=std::countr_zero(f.players);
        return !heldLots[i] && assigned[i]==a && (f.home || owner[i]<0) &&
            cells[i].elevation==cells[domain.Index(f.center)].elevation &&
            distance[a][i]!=NoRoute;
    },contacts);
    for (auto& f:prescribed) fields.push_back(std::move(f));
    // CreditFields may trim or remove automatic fields. Publish the first
    // final deposit on each shelf using the same indices as minerals.tsv.
    if (!prescribed.empty()) {
        for (auto& shelf:shelves.components) shelf.field=-1;
        for (int k=0;k<int(fields.size());++k)
            for (auto p:fields[k].ore) shelves.Record(domain.Index(p),k);
    }
    shelves.Save(stages);
    WriteFields(publicGold);
}

void PlayableMap::WriteFields(const std::set<Point>& publicGold)
{
    auto file=Open(stages,"minerals.tsv","field\tplayers\thome\tkind\tvalue\tx\ty\toverlay\tframe\tisland");
    auto groups=Open(domain.symmetry.Enabled() ? stages : std::filesystem::path{},"mineral-groups.tsv",
        "field\treference\tturn\tx\ty\tisland\tplayers");
    std::vector<bool> deposits(cells.size());
    for (const auto& field : fields) for (auto p : field.ore) deposits[domain.Index(p)]=true;
    for (std::size_t k=0;k<fields.size();++k) {
        const auto& field=fields[k];
        const auto reference=k-field.turn*field.stride;
        if (domain.symmetry.Enabled())
            groups<<k<<'\t'<<reference<<'\t'<<field.turn<<'\t'<<field.center.x<<'\t'<<field.center.y
                <<'\t'<<field.island<<'\t'<<field.players<<'\n';
        const auto record=[&](Point p,const char* kind,const MapCell& c) {
            file<<k<<'\t'<<field.players<<'\t'<<field.home<<'\t'<<kind<<'\t'<<field.value<<'\t'
                <<p.x<<'\t'<<p.y<<'\t'<<int(c.overlay)<<'\t'<<int(c.overlayData)<<'\t'<<field.island<<'\n';
        };
        for (std::size_t n=0;n<field.ore.size();++n) {
            const auto p=field.ore[n];
            auto& c=cells[domain.Index(p)];
            const bool gem=field.gems && !publicGold.contains(p);
            c.overlay=static_cast<std::uint8_t>(MineralTile(gem,CoordinateHash(p.x,p.y,seed)));
            c.overlayData=static_cast<std::uint8_t>(MineralFrame(p,[&](Point at) {
                return domain.Contains(at) && deposits[domain.Index(at)];
            }));
            Reserve(p);
            record(p,gem ? "gems" : "ore",c);
        }
        for (const auto p : field.pillars) {
            objects.terrain.emplace(p,"TIBTRE01");
            Block(p);
            record(p,"pillar",cells[domain.Index(p)]);
        }
    }
}

void PlayableMap::AuditEconomy(const MapObjects& actual,std::span<const MapCell> decoded,
    std::span<const std::uint8_t> slopes) const
{
    if (actual.terrain!=objects.terrain || actual.structures!=objects.structures)
        throw std::runtime_error("scenario terrain or structure readback mismatch");
    if (actual.structures.size()!=facilities.size()) throw std::runtime_error("missing technology record");
    // Test the decoded object layer against the actual deck projection.
    const auto overlay=[&](int x,int y) -> int {
        return domain.Contains({x,y}) ? decoded[domain.Index({x,y})].overlay : -1;
    };
    for (const auto p : space.obstacles)
        if (MapGenBridgeTiles::HighDeckObjectClearance(p.x,p.y,overlay))
            throw std::runtime_error("object in elevated deck clearance "+Where(p));
    CheckRegionalAccess(slopes);
    const auto distance=PlayerDistances(slopes);
    const auto players=distance.size();
    const bool manualOre=layout && !layout->ore.empty();
    const bool manualTech=layout && !layout->tech.empty();
    std::map<const GameplayObject*,int> fulfilled;
    auto requests=Open(manualOre || manualTech ? stages : std::filesystem::path{},"layout-economy.tsv",
        "id\tkind\tplayer\tx\ty\tcells\tvalue");
    const auto verifyRequest=[&](const GameplayObject& r,Point p,std::span<const Point> footprint,
        std::string_view kind,int value) {
        if (r.exact) {
            if (p!=r.sites.front()) throw std::runtime_error(r.id+": displaced anchor at "+Where(p));
        } else {
            const std::set<Point> allowed(r.sites.begin(),r.sites.end());
            for (auto q:footprint) if (!allowed.contains(q))
                throw std::runtime_error(r.id+": outside parcel at "+Where(q));
        }
        ++fulfilled[&r];
        requests<<r.id<<'\t'<<kind<<'\t'<<r.player<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<footprint.size()<<'\t'<<value<<'\n';
    };
    const PlayerOrbits formation(domain,int(players));
    if (formation.order>1) {
        // Use the same walk graph as the resource audit, after bridge
        // damage and scenery. Only the presence of a trip is categorical.
        // A two-player swap compares an undirected edge with itself.
        const auto travelStride=players/hydrology.BankOrder(domain);
        auto trips=Open(stages,"symmetry-trips.tsv","first\tlast\tsteps\tpeer-first\tpeer-last\tpeer-steps");
        for (std::size_t a=0;a<players;++a) for (auto b=a+1;b<players;++b) {
            const auto u=(a+travelStride)%players,v=(b+travelStride)%players;
            const int here=distance[a][domain.Index(actual.starts[b].at)];
            const int there=distance[u][domain.Index(actual.starts[v].at)];
            if ((here==NoRoute)!=(there==NoRoute))
                throw std::runtime_error("unpaired player access "+Where(actual.starts[a].at)+" to "+
                    Where(actual.starts[b].at)+" vs "+Where(actual.starts[u].at)+" to "+Where(actual.starts[v].at));
            trips<<a<<'\t'<<b<<'\t'<<(here==NoRoute ? -1 : here)<<'\t'
                <<std::min(u,v)<<'\t'<<std::max(u,v)<<'\t'<<(there==NoRoute ? -1 : there)<<'\n';
        }
    }
    std::vector<int> base(players),wild(players),score(players),primary(players),nWild(players);
    std::vector<std::int64_t> wildCredit(players);
    auto file=Open(stages,"economy-access.tsv","player\tkind\tx\ty\tsteps\tvalue");
    const auto reportAccess=[&](const GameplayObject& r,const char* kind,Point p) {
        const auto i=domain.Index(p);
        if (players && (r.player ? distance.at(r.player-1)[i]==NoRoute : Nearest(distance,i)<0))
            std::cout<<"ADVISORY layout-access="<<kind<<" id="<<r.id<<" x="<<p.x<<" y="<<p.y<<'\n';
    };
    const auto audit=[&](unsigned members,std::string_view kind,std::span<const Point> points,int value,bool authored=false) {
        for (std::size_t a=0;a<players;++a) if (members&(1u<<a)) {
            const auto closest=std::ranges::min_element(points,{},[&](Point p){return distance[a][domain.Index(p)];});
            if (closest==points.end()) throw std::runtime_error("empty resource field");
            const auto p=*closest;
            const int steps=distance[a][domain.Index(p)];
            if (steps==NoRoute && !authored) throw std::runtime_error("player "+std::to_string(a)+" cannot reach "+std::string(kind)+" "+Where(p));
            file<<a<<'\t'<<kind<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<(steps==NoRoute ? -1 : steps)<<'\t'<<value<<'\n';
        }
    };
    // Final hills, objects and broken bridges can change the nearest
    // costs. Award a group atomically only if every copy still qualifies.
    // Otherwise every district retains its original, equal-price deposit.
    std::map<unsigned,std::vector<std::size_t>> proposed;
    std::vector<int> wildFields(players),spreads(fields.size());
    std::vector<unsigned> rights;
    for (std::size_t k=0;k<fields.size();++k) {
        const auto& f=fields[k];
        rights.push_back(f.players);
        if (f.home || !f.players) continue;
        ++wildFields[std::countr_zero(f.players)];
        if (f.sharing) proposed[f.sharing].push_back(k);
    }
    std::set<unsigned> accepted;
    for (const auto& [mask,group] : proposed) {
        const int count=std::popcount(mask);
        unsigned offered=0;
        bool valid=true;
        for (auto k : group) {
            const auto& field=fields[k];
            if (!field.gems || field.value!=fields[group.front()].value || (offered&field.players))
                throw std::logic_error("unbalanced gem sharing proposal");
            offered|=field.players;
            int nearest=NoRoute,furthest=0,outsider=NoRoute;
            for (std::size_t a=0;a<players;++a) {
                int steps=NoRoute;
                for (auto p : field.ore) steps=std::min(steps,distance[a][domain.Index(p)]);
                if (mask&(1u<<a)) {
                    if (wildFields[a]+count-1>MaximumWildFields) valid=false;
                    nearest=std::min(nearest,steps);
                    furthest=std::max(furthest,steps);
                } else outsider=std::min(outsider,steps);
            }
            spreads[k]=furthest-nearest;
            if (furthest==NoRoute || outsider<nearest || spreads[k]>SharedRouteTolerance) valid=false;
        }
        if (offered!=mask || int(group.size())!=count) throw std::logic_error("missing gem copy");
        if (valid) accepted.insert(mask);
    }
    for (const auto& [mask,group] : proposed) {
        bool complete=true;
        for (int k=0;k<formation.order;++k) complete&=accepted.contains(formation.Rotate(mask,k));
        if (complete) for (auto k : group) rights[k]=mask;
    }
    int publicValue=0,publicRich=0,offshoreValue=0,gold=0,gems=0;
    auto awards=Open(stages,"resource-rights.tsv","field\tplayers\taward\tisland\tvalue\tdifference");
    for (std::size_t k=0;k<fields.size();++k) {
        const auto& f=fields[k];
        const unsigned members=rights[k];
        if (!f.request && !f.turn && !f.publicGems) for (int t=1;t<formation.order;++t) {
            const auto j=k+t*f.stride;
            const auto& peer=fields.at(j);
            if (peer.center!=domain.symmetry.Map(f.center,t) || peer.turn!=t || formation.Rotate(members,t)!=rights[j] ||
                peer.value!=f.value || peer.home!=f.home || peer.gems!=f.gems || peer.pillars.size()!=f.pillars.size())
                throw std::runtime_error("asymmetric mineral claim "+Where(f.center));
        }
        const bool shared=std::popcount(members)>1;
        const auto kind=f.publicGems ? "public" : shared ? "shared" : f.home ? "home" :
            f.island ? "offshore" : f.players ? "wild" : "neutral";
        const int spread=shared ? spreads[k] : 0;
        awards<<k<<'\t'<<members<<'\t'<<kind<<'\t'<<f.island<<'\t'<<f.value<<'\t'<<spread<<'\n';
        const auto verifySite=[&](Point p) {
            const auto& cell=decoded[domain.Index(p)];
            if (!domain.InsideLocalSize(p,cell.elevation,cell.slope) || CoveredClear(domain,rules,decoded,p))
                throw std::runtime_error("mineral outside playable ground "+Where(p));
        };
        int price=0;
        for (const auto p : f.ore) {
            verifySite(p);
            for (std::size_t a=0;a<players;++a)
                if (!f.request && (f.publicGems || (members&(1u<<a))) && distance[a][domain.Index(p)]==NoRoute)
                    throw std::runtime_error("unreachable mineral cell for player "+std::to_string(a)+" "+Where(p));
            const auto& c=decoded[domain.Index(p)];
            const auto frame=MineralFrame(p,[&](Point q) {
                return domain.Contains(q) && IsDeposit(decoded[domain.Index(q)].overlay);
            });
            const bool gem=MapGenOre::OverlayKind(c.overlay)==MapGenOre::Kind::Gems;
            if (!IsDeposit(c.overlay) || c.slope || frame!=c.overlayData || (!f.publicGems && gem!=f.gems))
                throw std::runtime_error("invalid mineral overlay "+Where(p));
            const int cash=frame*MineralPrice(gem);
            price+=cash;
            (gem ? gems : gold)+=cash;
            if (gem && f.publicGems) publicRich+=cash;
        }
        if (price!=f.value) throw std::runtime_error("mineral value mismatch "+Where(f.ore.front()));
        if (f.request) {
            const auto& r=*f.request;
            if ((r.cells && int(f.ore.size())!=r.cells) || f.gems!=r.gems || int(f.pillars.size())!=r.pillars)
                throw std::runtime_error(r.id+": wrong mineral kind or quantity at "+Where(f.center));
            if (!f.ore.empty()) reportAccess(r,"ore",f.ore.front());
            if (!r.exact) for (auto p:f.pillars)
                if (std::ranges::find(r.sites,p)==r.sites.end())
                    throw std::runtime_error(r.id+": pillar outside parcel at "+Where(p));
            verifyRequest(r,f.center,f.ore,r.gems ? "gems" : "ore",price);
            if (!r.player) publicValue+=price;
        }
        if (f.island) offshoreValue+=price;
        for (auto p : f.pillars) {
            verifySite(p);
            if ((f.gems && !f.request) || actual.terrain.at(p)!="TIBTRE01" || decoded[domain.Index(p)].overlay!=255)
                throw std::runtime_error("invalid ore pillar "+Where(p));
            const auto ring=f.gems ? MapGenOre::Kind::Gems : MapGenOre::Kind::Ore;
            for (int d=0;d<8;++d) if (MapGenOre::OverlayKind(decoded[domain.Index(p+GridStep(d))].overlay)!=ring)
                throw std::runtime_error("incomplete pillar ring "+Where(p));
        }
        if (f.publicGems) {
            if (!f.gems || members || f.home || f.island || formation.order<2 || !f.pillars.empty())
                throw std::logic_error("invalid public deposit");
            publicValue=price;
            audit((1u<<players)-1,"public",f.ore,price);
        } else {
            if (std::ranges::find(f.ore,f.center)==f.ore.end() &&
                std::ranges::find(f.pillars,f.center)==f.pillars.end())
                throw std::runtime_error("missing mineral anchor "+Where(f.center));
            audit(members,f.gems ? "gems" : "ore",f.ore,price,f.request!=nullptr);
        }
        for (std::size_t a=0;a<players;++a) if (members&(1u<<a)) {
            if (f.home) base[a]+=price;
            else wildCredit[a]+=std::int64_t(price)*ScoreUnits/std::popcount(members);
            if (f.home && !f.gems && !primary[a]) primary[a]=price;
            if (!f.home) {
                ++nWild[a];
                if (!f.gems && (f.pillars.empty() || (!manualOre && 5*price<2*primary[a])))
                    throw std::runtime_error("small unproductive wild mine "+Where(f.ore.front()));
            }
        }
    }
    std::array<unsigned,TechTypes.size()> granted{};
    std::set<std::size_t> commonTypes;
    std::map<int,int> teamCounts;
    for (std::size_t a=0;a<players;++a) {
        if (wildCredit[a]%ScoreUnits) throw std::logic_error("fractional wild plot after grouping");
        wild[a]=int(wildCredit[a]/ScoreUnits);
        teamCounts.try_emplace(actual.starts[a].team ? actual.starts[a].team : -int(a)-1,0);
    }
    const auto islands=facilities.empty() ? std::vector<int>{} : UnownedIslands();
    auto maritime=Open(stages,"offshore-technology.tsv","x\ty\tisland\tplayers\tnearest\tspread");
    std::set<Point> matched;
    std::set<int> offshoreSites;
    std::vector<Point> centralOffsets;
    const unsigned everyone=(1u<<players)-1;
    if (formation.order>1) for (std::size_t k=0;k<facilities.size();++k) {
        const auto& site=facilities[k];
        if (!site.island && site.players==everyone)
            centralOffsets.push_back(TechTypes[site.type].CentralOffset2(actual.structures[k].at,
                domain.Width()+domain.Height()));
    }
    const bool centralGroup=CentralCluster(centralOffsets);
    for (std::size_t k=0;k<facilities.size();++k) {
        const auto& facility=facilities[k];
        const auto& type=TechTypes[facility.type];
        const auto p=actual.structures[k].at;
        if (formation.order>1 && facility.players==everyone &&
            ((!facility.island && centralGroup) || SharedAxis(type.CentralOffset2(p,domain.Width()+domain.Height()),domain.symmetry.transform))) {
            matched.insert(p);
        } else if (formation.order>1 && (facility.players&((1u<<formation.members)-1))) {
            for (int t=0;t<formation.order;++t) {
                const auto at=domain.symmetry.Foundation(p,type.width,type.height,t);
                const auto other=std::ranges::find(actual.structures,at,&Structure::at);
                if (other==actual.structures.end() || other->name!=type.name ||
                    facilities[other-actual.structures.begin()].players!=formation.Rotate(facility.players,t))
                    throw std::runtime_error("asymmetric technology grant "+Where(p));
                if (facility.island && (!facilities[other-actual.structures.begin()].island ||
                    decoded[domain.Index(at)].elevation!=decoded[domain.Index(p)].elevation))
                    throw std::runtime_error("unequal offshore technology levels "+Where(p));
                matched.insert(at);
            }
        }
        const int level=decoded[domain.Index(p)].elevation;
        if (!facility.request && ((players && !facility.players) ||
            (type.unique && ((granted[facility.type]&facility.players) ||
                (!facility.island && std::popcount(facility.players)>1 && !commonTypes.insert(facility.type).second)))))
            throw std::runtime_error("invalid technology award "+Where(p));
        if (!facility.request) granted[facility.type]|=facility.players;
        const int land=islands[domain.Index(p)];
        for (auto q : type.Foundation(p)) {
            const auto i=domain.Index(q);
            const auto& c=decoded[i];
            if (islands[i]!=land || c.tile || c.overlay!=255 || c.slope || c.elevation!=level || !Visible(q,level) ||
                walkable[i]>=0 || actual.terrain.contains(q)) throw std::runtime_error("blocked foundation "+Where(q));
        }
        const auto entrances=type.Entrances(p);
        if (std::ranges::find(entrances,facility.door)==entrances.end() ||
            islands[domain.Index(facility.door)]!=land ||
            walkable[domain.Index(facility.door)]!=level) throw std::runtime_error("missing entrance "+Where(p));
        if (facility.request) {
            const auto& r=*facility.request;
            if (actual.structures[k].name!=r.building)
                throw std::runtime_error(r.id+": invalid technology at "+Where(p));
            reportAccess(r,"tech",facility.door);
            verifyRequest(r,p,type.Foundation(p),type.name,type.score);
            audit(facility.players,r.id,std::array{facility.door},type.score,true);
            continue;
        }
        if (facility.island) {
            if (facility.island!=land || !offshoreSites.insert(land).second ||
                std::ranges::any_of(distance,[&](const auto& trip){return trip[domain.Index(facility.door)]!=NoRoute;}))
                throw std::runtime_error("invalid offshore technology site "+Where(p));
            const auto claim=IslandContenders(actual.starts,type,p,domain);
            if (claim.players!=facility.players) throw std::runtime_error("wrong island claim "+Where(p));
            maritime<<p.x<<'\t'<<p.y<<'\t'<<facility.island<<'\t'<<claim.players<<'\t'
                <<claim.nearest<<'\t'<<claim.spread<<'\n';
        } else {
            audit(facility.players,type.name,std::array{facility.door},type.score);
            int first=NoRoute,last=0;
            for (std::size_t a=0;a<players;++a) if (facility.players&(1u<<a)) {
                const int cost=distance[a][domain.Index(facility.door)];
                first=std::min(first,cost);
                last=std::max(last,cost);
            }
            if (last-first>SharedRouteTolerance)
                throw std::runtime_error("unequal shared technology routes "+Where(facility.door));
        }
        std::set<int> counted;
        for (std::size_t a=0;a<players;++a) if (facility.players&(1u<<a)) {
            score[a]+=type.score*ScoreUnits/std::popcount(facility.players);
            const int team=actual.starts[a].team ? actual.starts[a].team : -int(a)-1;
            if (counted.insert(team).second) ++teamCounts.at(team);
            else if (!facility.island && facility.players!=everyone)
                throw std::runtime_error("double counted team "+Where(p));
        }
    }
    if (layout) {
        for (const auto& r:layout->tech) if (fulfilled[&r]!=r.count)
            throw std::runtime_error(r.id+": wrong technology count at "+Where(r.sites.front()));
        for (const auto& r:layout->ore) if (fulfilled[&r]!=1)
            throw std::runtime_error(r.id+": missing mineral field at "+Where(r.sites.front()));
    }
    if (!offshoreSites.empty()) Each([&](Point p,std::size_t i) {
        if (islands[i] && offshoreSites.contains(islands[i]) && IslandLanding(i,decoded,walkable,distance,NoRoute))
            throw std::runtime_error("land access to offshore technology island "+Where(p));
    });
    if (formation.order>1 && matched.size()!=facilities.size())
        throw std::runtime_error("unmatched technology foundation");
    for (auto [team,count] : teamCounts) if (!manualTech && count!=teamCounts.begin()->second)
        throw std::runtime_error("unequal building quotas between teams");
    const int homeTotal=std::accumulate(base.begin(),base.end(),0);
    const int personal=std::accumulate(wild.begin(),wild.end(),0);
    const int outside=personal+publicValue+offshoreValue;
    if (!manualOre && publicValue && (10*publicValue<outside || 2*publicRich<publicValue))
        throw std::runtime_error("insufficient public mineral value or gem share");
    auto mix=Open(stages,"mineral-mix.tsv","gold\tgems\tgem-limit");
    mix<<gold<<'\t'<<gems<<'\t'<<MineralBudget::GemLimit(gold)<<'\n';
    if (!manualOre && gems>MineralBudget::GemLimit(gold))
        throw std::runtime_error("gem value exceeds 7:4 against gold after YRM readback");
    auto physical=Open(stages,"mineral-map.tsv","players\thome\tassigned\tpublic\toffshore\toutside\tminimum\tmaximum");
    physical<<players<<'\t'<<homeTotal<<'\t'<<personal<<'\t'<<publicValue<<'\t'<<offshoreValue<<'\t'
        <<outside<<'\t'<<MineralBudget::OutsideFloor(homeTotal)<<'\t'<<2*homeTotal<<'\n';
    if (!manualOre && players && (outside<MineralBudget::OutsideFloor(homeTotal) || outside>2*homeTotal))
        throw std::runtime_error("published exterior mineral total outside the players' combined budget");
    auto summary=Open(stages,"resource-totals.tsv","player\tbase\tprimary\twild\tfields\ttech-score-840");
    for (std::size_t a=0;a<players;++a) {
        summary<<a<<'\t'<<base[a]<<'\t'<<primary[a]<<'\t'<<wild[a]<<'\t'<<nWild[a]<<'\t'<<score[a]<<'\n';
        if ((!manualOre && (base[a]!=base.front() || wild[a]!=wild.front() ||
                wild[a]<MineralBudget::OutsideFloor(base[a]) || wild[a]>2*base[a])) ||
            nWild[a]>MaximumWildFields || (!manualTech && score[a]!=score.front()))
            throw std::runtime_error("imbalanced starting resources for player "+std::to_string(a));
    }
}
}
