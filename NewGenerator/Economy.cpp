#include "Gameplay.h"
#include "GameplaySymmetry.h"
#include "../MapGenerator/MapGenBridgeTiles.h"
#include "../MapGenerator/MapGenHillSurface.h"
#include "TerrainRules/ScenarioRules.h"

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
int HomeQuantity(int area,double density) { return std::max(2,int(std::lround(area*.31*density))); }
int MinimumOutside(int players) { return players<=4 ? 2 : 1; }
int FieldRadius(int size) { return std::max(1,int(std::ceil(std::sqrt(size/std::numbers::pi)))); }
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

// A large clearance at each centre can still leave only a thin strip
// common to the actual plots. Measure the connected room around an
// anchor in field coordinates, without placing or pricing any deposits.
struct FieldRoom {
    std::vector<int> marks;
    std::vector<Point> queue;
    int stamp=0;
    int Measure(int radius,int target,const auto& open)
    {
        const int half=2*radius,side=2*half+1;
        const auto index=[&](Point p){return (p.y+half)*side+p.x+half;};
        if (marks.empty()) marks.resize(side*side);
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
}

std::vector<std::vector<int>> PlayableMap::PlayerDistances(std::span<const std::uint8_t> slopes) const
{
    std::vector<std::vector<int>> out;
    if (objects.starts.empty()) return out;
    const auto graph=Walking(slopes);
    for (const auto& base : objects.starts) out.push_back(graph.Distances(base.at,NoRoute));
    return out;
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
        int z=cells[i].elevation;
        if (!islands[i] && domain.InsideLocalSize(p,z) && FreeFlat(p,z) && Visible(p,z))
            district[i]=Nearest(costs,i);
    });
    const auto density=YieldFraction(budget);
    std::vector<std::vector<int>> supply(count,std::vector<int>(area+1));
    std::vector<int> open(count);
    std::vector<Point> anchor(count);
    std::vector<ExteriorSite> rings(symmetric && budget ? cells.size() : 0);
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
                if (district[j]!=id || cells[j].elevation!=z) return;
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
            std::pair<int,int> best{};
            for (const auto& choice : lots[m]) {
                if (choice.last<best.first) break;
                const auto independent=[&](const ExteriorOrbit& field) {
                    for (int k=0;k<formation.order;++k) {
                        const auto d=field.sites[k]-choice.sites[k];
                        if (d.x>=-1 && d.x<=type.width && d.y>=-1 && d.y<=type.height) return false;
                    }
                    return true;
                };
                const auto partner=std::ranges::find_if(mines[m],independent);
                const auto rank=std::pair{partner==mines[m].end() ? (mines[m].empty() ? choice.last : 0)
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
                if (best.first==choice.last) break;
            }
            // On crowded maps a single 3x3 ring would leave very little
            // outside value. Use the same ore-to-gems price ratio as the
            // supply bound below to size a connected, common extension.
            // Only the cells that all copies can actually use are vacated.
            FieldRoom extension;
            std::array<Origin,MapGenControls::MaximumPlayers> frames{};
            if (mine && mine->last<area) {
                const int value=HomeQuantity(area,density)*MinimumOutside(count)*MineralPrice(false);
                const int wanted=(value+MineralPrice(true)-1)/MineralPrice(true);
                for (int k=0;k<formation.order;++k)
                    frames[k]={mine->sites[k],Direction[domain.symmetry.Facing(1,k)],Direction[domain.symmetry.Facing(2,k)]};
                if (wanted>9) extension.Measure(FieldRadius(wanted),wanted,[&](Point d) {
                    for (int k=0;k<formation.order;++k) {
                        const auto q=frames[k](d);
                        if (!domain.Contains(q)) return false;
                        const auto i=domain.Index(q);
                        if (until[i]<core || district[i]!=formation.Slot(m,k) ||
                            cells[i].elevation!=cells[domain.Index(frames[k].p)].elevation) return false;
                        if (lotGroup) {
                            const auto delta=q-lotGroup->sites[k];
                            if (delta.x>=0 && delta.x<type.width && delta.y>=0 && delta.y<type.height) return false;
                        }
                    }
                    return true;
                });
            }
            for (int k=0;k<formation.order;++k) {
                const int a=formation.Slot(m,k);
                open[a]=mine ? mine->last : 0;
                anchor[a]=mine ? mine->sites[k] : Point{};
                if (mine) {
                    plan.exterior.push_back(anchor[a]);
                    for (int d=0;d<8;++d) plan.exterior.push_back(anchor[a]+GridStep(d));
                    for (auto d : extension.queue) if (std::max(std::abs(d.x),std::abs(d.y))>1)
                        plan.exterior.push_back(frames[k](d));
                }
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
            while (n>core && ((open[a]>=core && n>open[a]) ||
                available*MineralPrice(true)<HomeQuantity(n,density)*MinimumOutside(count)*MineralPrice(false)))
                available+=supply[a][--n];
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
    return plan;
}

void PlayableMap::AllocateEconomy(const PlayOptions& options,AccessCosts vacant)
{
    if (options.ore) PlaceFields(options.ore,vacant);
    potentialLots.clear();
    if (options.ore) vacant.clear();
    // Resource pillars have physical collision. Rank the doors against
    // the new walk graph, not a preceding search trace.
    if (options.technology) {
        if (options.ore) vacant=PlayerDistances();
        PlaceFacilities(vacant);
    }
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
    struct Site { Point at; int steps,spread; };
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
            offers[k].push_back({p,std::max(a,b),std::abs(a-b)});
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
            return std::tuple{s.spread,std::abs(s.steps-common),s.at};
        };
        const auto at=std::ranges::min(group,{},rank).at;
        if (std::ranges::any_of(banks,[&](const auto& b){
            return Dist2(at,b.at)<4*(scale+1)*(scale+1);
        })) return {};
        banks.push_back({at,level,scale});
    }
    return banks;
}

struct PublicGems {
    Point twice{};
    int inner=0,outer=0;
    std::set<Point> cells;
};

PublicGems CommonGround(const MapDomain& map,PlayerOrbits formation,int minimum,
    const PlayableMap::AccessCosts& distances,std::uint32_t seed,const auto& available)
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
    std::tuple<int,int,int,int,int,int> rank{};
    for (auto pivot : pivots) {
        struct Site { double radial; Point at; int level; };
        std::vector<Site> sites;
        const double scale=radiusFor(4);
        // Use one catchment for either form. A full deposit can have
        // the same outer extent as a ring when roads occupy its core.
        // Stop each price front as soon as the actual value is met.
        const double outer=std::hypot(scale,double(std::max(0,hole)));
        const int reach=int(std::ceil(outer))+1;
        for (int y=-reach;y<=reach;++y) for (int x=-reach;x<=reach;++x) {
            const Point p{pivot.x/2+x,pivot.y/2+y};
            const double r=std::hypot(p.x-pivot.x*.5,p.y-pivot.y*.5)-
                MapGenHills::Noise(p.x/radius,p.y/radius,seed);
            if (r>reach-1) continue;
            int level=-1;
            if (map.Contains(p)) {
                const auto i=map.Index(p);
                level=available(p,i);
                if (level>=0 && std::ranges::any_of(distances,[&](const auto& a){return a[i]==NoRoute;})) level=-1;
            }
            sites.push_back({r,p,level});
        }
        std::ranges::sort(sites,{},&Site::radial);
        for (const bool ring : {false,true}) {
            if (ring && hole<width) continue;
            const int inner=ring ? hole : 0;
            // Advance one radial front per level. Reprice just the 3x3
            // neighborhood of each added cell. An isolated speck waits
            // for a side contact, so it never contributes a nominal value.
            struct Front {
                std::map<Point,int> counts;
                std::set<Point> waiting;
                int value=0;
                unsigned sectors=0;
                bool complete=false;
            };
            std::map<int,Front> fronts;
            int total=0;
            for (const auto& [r,p,z] : sites) {
                if (inner && r<inner) continue;
                if (r>outer) break;
                ++total;
                if (z<0) continue;
                auto& lot=fronts[z];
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
                    lot.sectors|=1u<<((2*q.x>=pivot.x)+2*(2*q.y>=pivot.y));
                };
                bool joined=false;
                for (auto d : Direction) {
                    if (lot.waiting.erase(p+d)) add(p+d);
                    joined|=lot.counts.contains(p+d);
                }
                if (!joined) { lot.waiting.insert(p); continue; }
                add(p);
                if (lot.value<minimum || lot.sectors!=15 || lot.counts.size()<4) continue;
                lot.complete=true;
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
                const int missing=total-int(lot.counts.size());
                // Charge the travel time of the last arrival and any
                // head start beyond the tolerance for a shared objective.
                // A perfectly shaped field at the distant end of an axis
                // otherwise beats a contested route through the middle.
                const int last=*std::max_element(trips.begin(),trips.begin()+distances.size());
                const int excess=std::max(0,spread-SharedRouteTolerance);
                const auto score=std::tuple{-(last+excess),-excess,-missing,int(inner>0),
                    -Dist2(pivot,{side,side}),-spread};
                if (best.cells.empty() || score>rank) {
                    rank=score;
                    best={pivot,inner,int(std::ceil(r)),{}};
                    for (const auto& [at,n] : lot.counts) best.cells.insert(at);
                }
            }
        }
    }
    return best;
}

void GrowMinerals(std::vector<Point>& growth,Origin frame,int radius,int pillars,int footprint,
    int collar,std::uint32_t salt,const auto& eligible)
{
    using Entry=std::tuple<int,std::uint32_t,Point>;
    // Each anchor has its own relief, streets and growth front.
    // An independent broad drift changes the rim without moving
    // the mine into a neighbouring plot or stretching its scale.
    const auto phase=CoordinateHash(frame.p.x,frame.p.y,salt);
    const double scale=std::max(1.,radius*.5);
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
            const int rank=pillars && distance2<=2 ? distance2 :
                std::max(3,distance2+int(noise%(radius+1))+int(std::lround(2*radius*drift)));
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

    MineralOffers(std::span<const Point> growth,int deposits,int wanted,int ceiling,const auto& permit) {
        const int n=int(growth.size()),maximum=std::min({ceiling,MaxFrame*n,MaxFrame*deposits});
        offers.assign(wanted+1,std::vector<Offer>(maximum+1));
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
        const auto reservePillar=[&](int i) {
            if (count[i]!=9 || int(pillars.size())>=wanted) return;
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
            if (total-(int(pillars.size())+2)*MaxLoss>maximum && int(pillars.size())==wanted) break;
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
                boundary.emplace_back(i,discount);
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

// Intersect price schedules, not silhouettes. Both the initial grant
// and any reduction to match the available exterior use the same quote.
int BalanceFields(auto batch,int deposits,int wanted,int ceiling,bool needPillar,const auto& permit,
    int minimum=0)
{
    const int rate=MineralPrice(batch.front().gems);
    std::vector<MineralOffers> books;
    int cap=ceiling/rate;
    for (const auto& f : batch) {
        const auto& book=books.emplace_back(f.growth,deposits,wanted,cap,[&](Point p){return permit(f,p);});
        cap=std::min(cap,int(book.offers.front().size())-1);
    }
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

void PlayableMap::PlaceFields(int budget,const std::vector<std::vector<int>>& distance)
{
    const int players=int(objects.starts.size()),copies=std::max(1,players);
    const PlayerOrbits formation(domain,players);
    const int area=players ? int(objects.starts[0].ground.size()) : 0;
    const double density=YieldFraction(budget);
    const int homePillars=int(std::lround(6*density)),wildPillars=int(std::lround(4*density));
    const double oreScale=1.3+.004*(CoordinateHash(players,area,seed^0x9f27u)%101);
    const auto gemCount=[&](int n) {
        const int g=int(std::lround(n*(.08+.25*density)));
        return g<2 ? 0 : std::min(n-2,g);
    };
    std::vector<int> district(cells.size(),-1);
    std::vector<bool> used(cells.size());
    for (auto p : potentialLots) used[domain.Index(p)]=true;
    auto offshore=UnownedIslands();
    std::vector<int> islandSpace(hydrology.islands.size()+1);
    const auto core=[](Point p,Point center,int margin) {
        const auto d=p-center;
        return d.x>=-margin && d.x<=margin+1 && d.y>=-margin && d.y<=margin+1;
    };
    Each([&](Point p,std::size_t i) {
        const auto& c=cells[i];
        if (c.tile || c.overlay!=255 || c.slope || walkable[i]!=c.elevation || !domain.InsideLocalSize(p,c.elevation)) return;
        if (!Visible(p,c.elevation)) return;
        if (owner[i]>=0) {
            const auto& base=objects.starts[owner[i]];
            if (!base.InDisk(p) && !core(p,base.at,area>=70 ? 2 : 0)) district[i]=owner[i];
            return;
        }
        if (occupied[i]) return;
        if (int id=offshore[i]) {
            ++islandSpace[id];
            district[i]=copies+id;
            return;
        }
        if (!players) { district[i]=0; return; }
        district[i]=Nearest(distance,i);
    });
    // Fields from adjacent districts are grown concurrently. Leave a
    // separating row so no foreign overlay can change a copy's price.
    if (players>1) {
        const auto assigned=district;
        Each([&](Point p,std::size_t i) {
            if (assigned[i]<0) return;
            for (int d=0;d<8;++d) {
                const auto q=p+GridStep(d);
                if (!domain.Contains(q)) continue;
                const auto other=assigned[domain.Index(q)];
                if (other>=0 && other<assigned[i]) { district[i]=-1; return; }
            }
        });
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
    // Compare sites jointly, then price the independent growth fronts.
    std::optional<LocalWalkGraph> transfers;
    if (!paving.transfers.empty()) transfers.emplace(Walking());
    auto plan=[&](bool home,bool gems,int count,int pillars,int ceiling,int minimum,int island=0,bool contest=false) {
        const bool privateFields=!island && players;
        const int members=privateFields ? formation.members : 1;
        const int participants=members*formation.order;
        const auto districtOf=[&](int a) { return island ? copies+islandGroups[island][a] : a; };
        if (count<2 || ceiling<=0) return 0;
        const auto salt=CoordinateHash(int(fields.size()),count,seed^0x07e711u);
        // The budget counts deposits. A regeneration pillar owns an
        // additional cell, and its complete native ring has eight deposits.
        const int deposits=pillars ? std::max(count,8) : count;
        const int footprint=deposits+pillars;
        const int radius=FieldRadius(footprint);
        std::vector<int> clearance(cells.size());
        // A home centre belongs to the player's plot. Its perimeter
        // may expand onto free ground on the same shelf, so the edge
        // of the clear disk does not dictate a crescent-shaped mine.
        // The normal growth radius bounds the catchment of this grant.
        const int homeReach=MapGenControls::StartingPlotGrowRadius(area)+radius;
        const auto available=[&](Point p,std::size_t i) {
            if (used[i] || district[i]<0) return false;
            if (!home) return owner[i]<0;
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
        const bool comparePlots=privateFields && formation.order>1;
        FieldRoom room;
        std::vector<std::tuple<bool,int,int,bool,int,int,std::uint32_t>> best(members);
        for (const auto p : queue) {
            const auto i=domain.Index(p);
            const int a=island ? 0 : district[i];
            if (a>=members || district[i]!=districtOf(a) || (owner[i]>=0)!=home) continue;
            std::array<Point,MapGenControls::MaximumPlayers> sites{};
            int gap=clearance[i],nearest=NoRoute,furthest=0;
            bool sameLevel=true;
            for (int k=0;k<formation.order;++k) {
                const int b=a+k*members;
                const auto q=sites[k]=k ? domain.symmetry.Map(p,k) : p;
                if (!domain.Contains(q)) { gap=0; break; }
                const auto j=domain.Index(q);
                if (district[j]!=districtOf(b) || !clearance[j] || (owner[j]>=0)!=home) { gap=0; break; }
                gap=std::min(gap,clearance[j]);
                sameLevel&=cells[i].elevation==cells[j].elevation;
                if (privateFields) {
                    nearest=std::min(nearest,distance[b][j]);
                    furthest=std::max(furthest,distance[b][j]);
                }
                if (island) for (int t=0;t<k;++t) if (districtOf(t)==districtOf(k)) {
                    const auto d=q-sites[t];
                    gap=std::min(gap,std::max(std::abs(d.x),std::abs(d.y))/2);
                }
            }
            if (!gap || furthest==NoRoute) continue;
            const auto key=CoordinateHash(p.x,p.y,salt);
            if (contest && gap>=2) shared.Consider(domain,formation,a,sites,distance,wildRadius);
            const int spread=privateFields ? furthest-nearest : 0;
            const int score=privateFields ? std::max({std::abs(nearest-desired),std::abs(furthest-desired),spread})
                +int(key%(radius+1)) : 0;
            // Once a full field fits on all copies, compare access on the
            // actual walk graph before rewarding extra unused space. A wide
            // terrace behind a long detour can otherwise outrank every
            // near-side plot. A pillar still needs its complete first ring.
            const bool routeFirst=comparePlots && !home;
            const int roomScore=std::min(radius+1,gap);
            auto rank=std::tuple{!comparePlots || !pillars || gap>1,footprint,
                routeFirst ? -score : roomScore,sameLevel,
                routeFirst ? -spread : -score,routeFirst ? roomScore : -spread,key};
            if (centers[a] && rank<=best[a]) continue;
            if (privateFields && (home || comparePlots) && gap<=radius) {
                int space=footprint;
                for (int k=0;k<formation.order && space;++k) {
                    const auto b=formation.Slot(a,k);
                    const auto frame=pose(sites[k],p,a,k);
                    const auto z=cells[domain.Index(frame.p)].elevation;
                    // Capacity is the smallest individual catchment.
                    // Corresponding corners need not be on every shelf.
                    space=std::min(space,room.Measure(radius,space,[&](Point d) {
                        return open(frame(d),b,z);
                    }));
                }
                std::get<1>(rank)=space;
            }
            if (!centers[a] || rank>best[a]) {
                for (int k=0;k<formation.order;++k) centers[a+k*members]=sites[k];
                best[a]=rank;
            }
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
                [&](Point p){return open(p,districtOf(a),z);});
            batch.push_back(std::move(field));
        }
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
            });
        if (!value || value<minimum || (island && std::ranges::any_of(batch,[](const Field& f) {
            return f.ore.size()+f.pillars.size()<4;
        }))) return 0;
        for (auto& field : batch) {
            // A shorter home quote can retain an earlier fringe cell.
            // Keep the enclosing prefix clear until both budgets settle.
            for (auto p : field.growth) {
                used[domain.Index(p)]=true;
                for (int d=0;d<8;++d) if (domain.Contains(p+GridStep(d))) used[domain.Index(p+GridStep(d))]=true;
            }
            fields.push_back(std::move(field));
        }
        return value;
    };

    if (!players) {
        const int groups=std::clamp(domain.Width()*domain.Height()/1950,2,6);
        const int total=std::max(2*groups,budget/7),gems=gemCount(total);
        for (int k=0;k<groups-1;++k)
            plan(false,false,int(std::lround((total-gems)*oreScale/(groups-1))),wildPillars,NoRoute,0);
        plan(false,true,gems,0,NoRoute,0);
    } else {
        const int minerals=HomeQuantity(area,density),gems=gemCount(minerals);
        const int main=plan(true,false,int(std::lround((minerals-gems)*oreScale)),homePillars,NoRoute,0);
        const int home=main+plan(true,true,gems,0,NoRoute,0);
        const auto homeFields=fields.size();
        const int minimum=MinimumOutside(players);
        const int goal=(minimum+1)*home;
        const int rockGoal=int(std::lround((.8-.37*density)*goal));
        const int floor=(main*2+4)/5;
        int wild=0;
        const int oreGroups=(wildPillars+1)/2;
        for (int k=0;k<oreGroups;++k) {
            const int cap=std::max(floor,(rockGoal-wild)/(oreGroups-k));
            const int n=std::min(2,wildPillars-2*k);
            wild+=plan(false,false,cap/(8*MineralPrice(false))+9,n,cap,floor);
        }
        const bool share=players>1 && density>=.20 && oreGroups+2<MaximumWildFields;
        const int compact=share ? plan(false,true,9,0,goal-wild,1,0,true) : 0;
        wild+=compact;
        const int gemBudget=goal-wild;
        const int count=gemBudget/(8*MineralPrice(true))+6;
        // Reserve one split budget on large maps. Any remainder is priced
        // from the actual previous field, including its irregular fringe.
        const int groups=std::clamp(count/std::max(1,minerals),1,MaximumWildFields-oreGroups-(compact!=0));
        for (int k=0;k<groups;++k) {
            const int cap=(goal-wild)/(groups-k);
            wild+=plan(false,true,cap/(8*MineralPrice(true))+6,0,cap,1);
        }
        while (wild<minimum*home && (fields.size()-homeFields)/players<MaximumWildFields) {
            const int cap=goal-wild;
            const auto extra=plan(false,true,cap/(8*MineralPrice(true))+6,0,cap,1);
            if (!extra) break;
            wild+=extra;
        }
        if (!home || wild<minimum*home) {
            // All copies are still proposals. Select a legal price interval
            // before any deposit, pillar or blocking cell reaches the map.
            int allowance=wild/minimum;
            for (std::size_t n=0;n<fields.size() && fields[n].home;n+=players) {
                auto batch=std::span(fields).subspan(n,players);
                if (batch.front().value>allowance) {
                    const int limit=int(std::ranges::max_element(batch,{},[](const Field& f){return f.ore.size();})->ore.size());
                    if (!BalanceFields(batch,limit,int(batch.front().pillars.size()),allowance,false,
                        [](const Field& f,Point p){return std::ranges::find(f.pillars,p)!=f.pillars.end();}))
                        for (auto& f : batch) f.value=0;
                }
                allowance-=fields[n].value;
            }
            const int adjusted=wild/minimum-allowance;
            if (!adjusted || wild>(minimum+2)*adjusted)
                throw std::runtime_error("insufficient walkable land for balanced ore and outside resources");
            std::erase_if(fields,[](const Field& field) { return !field.value; });
        }
    }
    for (int id=1;id<int(islandSpace.size());++id) {
        const auto& group=islandGroups[id];
        if (group.empty()) continue;
        int available=islandSpace[id];
        for (int other : group) available=std::min(available,islandSpace[other]);
        if (available<4) continue;
        const auto& island=hydrology.islands[id-1];
        const auto& body=hydrology.regions.at(island.host-1);
        const bool lake=body.kind==WaterKind::Lake || (!body.lakeBasins.empty() &&
            Covers(body.lakeBasins,island.rim.Edges().front().high));
        const auto roll=CoordinateHash(id,0,seed^0x4e85du);
        if (!lake && roll%100>=40) continue;
        const int size=lake ? std::clamp(available/12,8,24) : std::max(4,2+int(std::lround(6*density)));
        const int shares=int(std::ranges::count(group,id));
        const int perField=std::max(4,(size+shares-1)/shares);
        if (plan(false,true,perField,0,NoRoute,0,id) && lake &&
            fields.back().ore.size()*shares>=12 && (roll>>9)%4==0) plan(false,false,8,1,NoRoute,0,id);
    }
    if (players>1 && formation.order>1) {
        // The bonus follows the ore setting. It is independent of the
        // personal and contested grants and cannot displace their lots.
        std::vector<int> homes(players);
        for (const auto& f : fields) if (f.home)
            for (int a=0;a<players;++a) if (f.players&(1u<<a)) homes[a]+=f.value;
        const int minimum=std::ranges::max(homes);
        const auto available=[&](Point p,std::size_t i) {
            const int z=cells[i].elevation;
            return !used[i] && !offshore[i] && owner[i]<0 && FreeFlat(p,z) &&
                domain.InsideLocalSize(p,z) && Visible(p,z) ? z : -1;
        };
        const int side=domain.symmetry.sum;
        const auto mid=domain.Index({side/2,side/2});
        const int lake=paving.wet.empty() ? 0 : paving.wet[mid];
        PublicGems bonus;
        if (minimum && !domain.symmetry.Reflection() && lake>0 &&
            hydrology.regions.at(lake-1).kind==WaterKind::Lake) {
            // Split one endowment among contested shores. Each lot
            // has its own connected growth and its own exact price book.
            constexpr int unit=MineralPrice(true);
            const int per=(minimum+formation.order-1)/formation.order;
            const int limit=per+unit*MineralOffers::MaxLoss;
            const int capacity=(limit+unit-1)/unit;
            const double scale=std::sqrt(minimum/(std::numbers::pi*unit*MapGenOre::SmoothData(4)));
            const auto banks=CommonBanks(domain,formation,distance,objects.starts,paving.wet,lake,
                hydrology.regions.at(lake-1).level,scale,available);
            std::vector<Field> lots;
            for (const auto& bank : banks) {
                auto& lot=lots.emplace_back(Field{0,false,true,{},{},0});
                const Origin local{bank.at,{1,0},{0,1}};
                const int radius=int(std::ceil(bank.room));
                GrowMinerals(lot.growth,local,radius,0,capacity,radius+1,seed,[&](Point p) {
                    if (Dist2(bank.at,p)>bank.room*bank.room || !domain.Contains(p)) return false;
                    const auto i=domain.Index(p);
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
            if (!lots.empty() && BalanceFields(std::span(lots),capacity,0,limit,false,
                [](const Field&,Point){return true;},per) && fair()) {
                bonus={{side,side},domain.Extent(),0,{}};
                auto trace=Open(stages,"public-gem-banks.tsv","field\tturn\tx\ty\tlevel\tradius\tvalue\tcells");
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
        } else bonus=CommonGround(domain,formation,minimum,distance,seed,available);
        if (!bonus.cells.empty()) {
            Field field{0,false,true,{},{},0};
            field.publicGems=true;
            field.center={bonus.twice.x/2,bonus.twice.y/2};
            for (auto p : bonus.cells) {
                field.ore.push_back(p);
                field.value+=MineralPrice(true)*MineralFrame(p,[&](Point q){return bonus.cells.contains(q);});
            }
            auto trace=Open(stages,"public-gems.tsv","field\tcenter2x\tcenter2y\tinner\touter\tcells\tvalue\thome-value");
            trace<<fields.size()<<'\t'<<bonus.twice.x<<'\t'<<bonus.twice.y<<'\t'<<bonus.inner<<'\t'
                <<bonus.outer<<'\t'<<field.ore.size()<<'\t'<<field.value<<'\t'<<minimum<<'\n';
            fields.push_back(std::move(field));
        }
    }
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
            c.overlay=static_cast<std::uint8_t>(MineralTile(field.gems,CoordinateHash(p.x,p.y,seed)));
            c.overlayData=static_cast<std::uint8_t>(MineralFrame(p,[&](Point at) {
                return domain.Contains(at) && deposits[domain.Index(at)];
            }));
            Reserve(p);
            record(p,field.gems ? "gems" : "ore",c);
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
    const PlayerOrbits formation(domain,int(players));
    if (formation.order>1) {
        // Use the same walk graph as the resource audit, after bridge
        // damage and scenery. Only the presence of a trip is categorical.
        // A two-player swap compares an undirected edge with itself.
        auto trips=Open(stages,"symmetry-trips.tsv","first\tlast\tsteps\tpeer-first\tpeer-last\tpeer-steps");
        for (std::size_t a=0;a<players;++a) for (auto b=a+1;b<players;++b) {
            const auto u=(a+formation.members)%players,v=(b+formation.members)%players;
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
    const auto audit=[&](unsigned members,std::string_view kind,std::span<const Point> points,int value) {
        for (std::size_t a=0;a<players;++a) if (members&(1u<<a)) {
            const auto closest=std::ranges::min_element(points,{},[&](Point p){return distance[a][domain.Index(p)];});
            if (closest==points.end()) throw std::runtime_error("empty resource field");
            const auto p=*closest;
            const int steps=distance[a][domain.Index(p)];
            if (steps==NoRoute) throw std::runtime_error("player "+std::to_string(a)+" cannot reach "+std::string(kind)+" "+Where(p));
            file<<a<<'\t'<<kind<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<steps<<'\t'<<value<<'\n';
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
    int publicValue=0;
    auto awards=Open(stages,"resource-rights.tsv","field\tplayers\taward\tisland\tvalue\tdifference");
    for (std::size_t k=0;k<fields.size();++k) {
        const auto& f=fields[k];
        const unsigned members=rights[k];
        if (!f.turn && !f.publicGems) for (int t=1;t<formation.order;++t) {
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
        int price=0;
        for (const auto p : f.ore) {
            const auto& c=decoded[domain.Index(p)];
            const auto frame=MineralFrame(p,[&](Point q) {
                return domain.Contains(q) && IsDeposit(decoded[domain.Index(q)].overlay);
            });
            if (!IsDeposit(c.overlay) || c.slope || frame!=c.overlayData ||
                (MapGenOre::OverlayKind(c.overlay)==MapGenOre::Kind::Gems)!=f.gems)
                throw std::runtime_error("invalid mineral overlay "+Where(p));
            price+=frame*MineralPrice(f.gems);
        }
        if (price!=f.value) throw std::runtime_error("mineral value mismatch "+Where(f.ore.front()));
        for (auto p : f.pillars) {
            if (f.gems || actual.terrain.at(p)!="TIBTRE01" || decoded[domain.Index(p)].overlay!=255)
                throw std::runtime_error("invalid ore pillar "+Where(p));
            for (int d=0;d<8;++d) if (MapGenOre::OverlayKind(decoded[domain.Index(p+GridStep(d))].overlay)!=MapGenOre::Kind::Ore)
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
            audit(members,f.gems ? "gems" : "ore",f.ore,price);
        }
        for (std::size_t a=0;a<players;++a) if (members&(1u<<a)) {
            if (f.home) base[a]+=price;
            else wildCredit[a]+=std::int64_t(price)*ScoreUnits/std::popcount(members);
            if (f.home && !f.gems) primary[a]=price;
            if (!f.home) {
                ++nWild[a];
                if (!f.gems && (f.pillars.empty() || 5*price<2*primary[a]))
                    throw std::runtime_error("small unproductive wild mine "+Where(f.ore.front()));
            }
        }
    }
    if (publicValue && publicValue<std::ranges::max(base))
        throw std::runtime_error("public gems worth less than a starting deposit");
    std::array<unsigned,TechTypes.size()> granted{};
    std::map<int,int> teamCounts;
    for (std::size_t a=0;a<players;++a) {
        if (wildCredit[a]%ScoreUnits) throw std::logic_error("fractional wild plot after grouping");
        wild[a]=int(wildCredit[a]/ScoreUnits);
        teamCounts.try_emplace(actual.starts[a].team ? actual.starts[a].team : -int(a)-1,0);
    }
    const auto islands=facilities.empty() ? std::vector<int>{} : UnownedIslands();
    auto maritime=Open(stages,"offshore-technology.tsv","x\ty\tisland\tplayers\tnearest\tspread");
    std::set<Point> matched;
    for (std::size_t k=0;k<facilities.size();++k) {
        const auto& facility=facilities[k];
        const auto& type=TechTypes[facility.type];
        const auto p=actual.structures[k].at;
        if (formation.order>1 && (facility.players&((1u<<formation.members)-1))) {
            for (int t=0;t<formation.order;++t) {
                const auto at=domain.symmetry.Foundation(p,type.width,type.height,t);
                const auto other=std::ranges::find(actual.structures,at,&Structure::at);
                if (other==actual.structures.end() || other->name!=type.name ||
                    facilities[other-actual.structures.begin()].players!=formation.Rotate(facility.players,t))
                    throw std::runtime_error("asymmetric technology grant "+Where(p));
                matched.insert(at);
            }
        }
        const int level=decoded[domain.Index(p)].elevation;
        if ((players && !facility.players) ||
            (type.unique && (granted[facility.type]&facility.players)))
            throw std::runtime_error("invalid technology award "+Where(p));
        granted[facility.type]|=facility.players;
        for (auto q : type.Foundation(p)) {
            const auto i=domain.Index(q);
            const auto& c=decoded[i];
            if (islands[i]!=facility.island || c.tile || c.overlay!=255 || c.slope || c.elevation!=level || !Visible(q,level) ||
                walkable[i]>=0 || actual.terrain.contains(q)) throw std::runtime_error("blocked foundation "+Where(q));
        }
        const auto entrances=type.Entrances(p);
        if (std::ranges::find(entrances,facility.door)==entrances.end() ||
            walkable[domain.Index(facility.door)]!=level) throw std::runtime_error("missing entrance "+Where(p));
        if (facility.island) {
            const auto claim=IslandContenders(actual.starts,type,p);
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
            else if (!facility.island) throw std::runtime_error("double counted team "+Where(p));
        }
    }
    if (formation.order>1 && matched.size()!=facilities.size())
        throw std::runtime_error("unmatched technology foundation");
    for (auto [team,count] : teamCounts) if (count!=teamCounts.begin()->second)
        throw std::runtime_error("unequal building quotas between teams");
    auto summary=Open(stages,"resource-totals.tsv","player\tbase\tprimary\twild\tfields\ttech-score-840");
    for (std::size_t a=0;a<players;++a) {
        summary<<a<<'\t'<<base[a]<<'\t'<<primary[a]<<'\t'<<wild[a]<<'\t'<<nWild[a]<<'\t'<<score[a]<<'\n';
        const int minimum=MinimumOutside(int(players));
        if (base[a]!=base.front() || wild[a]!=wild.front() || wild[a]<minimum*base[a] ||
            wild[a]>(minimum+2)*base[a] || nWild[a]>MaximumWildFields || score[a]!=score.front())
            throw std::runtime_error("imbalanced starting resources for player "+std::to_string(a));
    }
}
}
