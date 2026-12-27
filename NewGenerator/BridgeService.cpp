#include "BridgeService.h"
#include "../MapGenerator/MapGenOre.h"

#include "ContourSolver.h"
#include "TerrainRules/AccessGroups.h"
#include "../MapGenerator/MapGenHillSurface.h"
#include "../MapGenerator/MapGenConnectionAudit.h"

#include <algorithm>
#include <cmath>
#include <fstream>

namespace NewGenerator
{
void RepairHut::VisitClearance(const std::function<void(Point)>& visit) const
{
    visit(at);
    MapGenConnections::ForEachTerrainViewHeightLimit({at.x,at.y},level,12,
        [&](MapGenConnections::XY xy,int) {visit({xy.first,xy.second});});
}

std::vector<Point> RepairEnd::Sites() const
{
    std::vector<Point> sites;
    for (int row=elevated ? 1 : 0; row<=(elevated ? 1 : 2); ++row)
        for (int lane : {-3,-2,2,3}) {
            const auto [x,y]=bank.ApronCell(lane);
            const auto p=Point{x,y},step=Outward();
            sites.push_back(row==1 ? p : row==0 ? p-step : p+step);
        }
    return sites;
}

std::array<Point,3> RepairEnd::Lanes() const
{
    std::array<Point,3> cells;
    for (int lane=-1; lane<=1; ++lane) {
        const auto [x,y]=bank.ApronCell(lane);
        cells[lane+1]=Point{x,y}-Outward();
    }
    return cells;
}

int RepairEnd::DistanceSquared(Point p) const
{
    auto d=p-Center();
    return d.x*d.x+d.y*d.y;
}

namespace
{
// A closed bridge can graze the playable margin. The actual site
// and its wheel route must be local, not every lane at the far end.
std::vector<RepairEnd> PhysicalEnds(std::span<const BridgeSpan> spans)
{
    std::vector<RepairEnd> ends;
    for (int i=0; i<int(spans.size()); ++i) {
        const auto& span=spans[i];
        if (!span.Repairable()) continue;
        for (int row : {0,span.Length()})
            ends.push_back({span.Landing(row),span.elevated,i,row!=0});
    }
    return ends;
}

struct Ground {
    const MapDomain& map;
    const CliffRules& rules;
    std::span<const MapCell> cells;
    const ServiceSpace& space;

    int Overlay(int x,int y) const {
        return map.Contains({x,y}) ? cells[map.Index({x,y})].overlay : -1;
    }

    bool HutObscured(Point p,NativeSurface frame) const {
        if (frame.slope || !MapGenHills::CanBeCoveredByCliff(frame.terrain)) return false;
        return MapGenHills::HasCliffBackAbove(p.x,p.y,cells[map.Index(p)].elevation,[&](int x,int y,int z) {
            if (!map.Contains({x,y})) return -1;
            const auto& cell=cells[map.Index({x,y})];
            return cell.elevation<z ? -1 : rules.Surface(cell.tile,cell.subTile).terrain;
        }) && !MapGenBridgeTiles::UnderHighDeck(p.x,p.y,[&](int x,int y) { return Overlay(x,y); });
    }

    LocalWalkGraph Wheels(std::span<const RepairEnd> ends) const {
        std::vector<LocalWalkGraph::Contact> surface(cells.size());
        for (int y=0; y<map.Extent(); ++y) for (int x=0; x<map.Extent(); ++x) {
            const Point p{x,y};
            if (!map.Contains(p) || space.obstacles.contains(p)) continue;
            const auto i=map.Index(p);
            const auto& c=cells[i];
            if (c.overlay!=255 && !MapGenBridgeTiles::High(c.overlay) &&
                MapGenOre::OverlayKind(c.overlay)==MapGenOre::Kind::None) continue;
            const auto f=rules.Surface(c.tile,c.subTile);
            if (!f.Wheel() || CoveredClear(map,rules,cells,p)) continue;
            if (std::ranges::find(rules.BridgeHeads(),c.tile,&BridgeHeadShape::Tile)!=rules.BridgeHeads().end()
                || std::ranges::find(rules.WaterBridges(),c.tile,&WaterBridgeShape::tile)!=rules.WaterBridges().end()) continue;
            surface[i]={c.elevation,f.slope};
        }
        // Launch from all valid end lanes. No other repair route can
        // enter a launch cell, cross its span or jump to the deck above.
        for (const auto& end : ends) for (auto p : end.Lanes()) {
            if (!map.Contains(p) || space.obstacles.contains(p)) continue;
            const auto& c=cells[map.Index(p)];
            const auto f=rules.Surface(c.tile,c.subTile);
            if (c.elevation!=end.bank.z || f.slope || CoveredClear(map,rules,cells,p)) continue;
            if (end.elevated ? !f.Wheel() : !MapGenBridgeTiles::Low(c.overlay)) continue;
            surface[map.Index(p)]={c.elevation,0,true};
        }
        return LocalWalkGraph(map,surface);
    }

    std::string_view Reject(Point p,const RepairEnd& owner,std::span<const RepairEnd> ends) const {
        if (!map.Contains(p)) return "outside";
        const auto i=map.Index(p);
        const auto& c=cells[i];
        const auto f=rules.Surface(c.tile,c.subTile);
        if (!map.InsideLocalSize(p,c.elevation,f.slope)) return "outside";
        if (c.elevation!=owner.bank.z) return "height";
        if (f.slope) return "slope";
        if (MapGenBridgeTiles::HighDeckObjectClearance(p.x,p.y,[&](int x,int y) { return Overlay(x,y); }))
            return "deck-clearance";
        if (c.overlay!=255 || space.obstacles.contains(p)) return "occupied";
        if (!f.Wheel()) return "terrain";
        if (HutObscured(p,f) || CoveredClear(map,rules,cells,p)) return "covered";
        if ((!space.reserved.empty() && space.reserved[i]) || space.floorGoals.contains(int(i))) return "reserved";
        if (!rules.IsFlatGround(c.tile,c.subTile)) {
            const auto* shape=rules.DecodeShape(c.tile);
            if (!shape || shape->family!=BoundaryFamily::Shore || f.terrain!=14) return "structure";
        }
        for (const auto& end : ends) if (&owner!=&end && owner.bank.z==end.bank.z &&
            end.DistanceSquared(p)<=owner.DistanceSquared(p)) return "ownership";
        return {};
    }
};
}

BridgeService::BridgeService(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,
    std::span<const BridgeSpan> spans,const ServiceSpace& space,const std::filesystem::path& log)
    : ends_(PhysicalEnds(spans)),sites_(ends_.size()),wheels_(Ground{domain,rules,cells,space}.Wheels(ends_))
{
    std::ofstream out;
    if (!log.empty()) {
        out.exceptions(std::ios::failbit|std::ios::badbit);
        out.open(log);
        out<<"end-x\tend-y\tlevel\tx\ty\td2\tresult\tsteps\n";
    }
    const Ground ground{domain,rules,cells,space};
    for (std::size_t i=0; i<ends_.size(); ++i) {
        const auto& end=ends_[i];
        for (auto p : end.Sites()) {
            auto why=ground.Reject(p,end,ends_);
            ServiceSite site{p};
            int steps=-1;
            if (why.empty()) {
                steps=wheels_.Distance(end.Lanes(),std::array{p},-1,{},&site.walk);
                if (steps<0) why="no-route";
                else {
                    site.visible=!MapGenConnections::TerrainViewBlocked({p.x,p.y},end.bank.z,[&](auto xy) {
                        const Point at{xy.first,xy.second};
                        return domain.Contains(at) ? cells[domain.Index(at)].elevation : -1;
                    });
                    if (!site.visible) why="occluded";
                    if (!space.homeCores.empty())
                        RepairHut{p,end.Center(),end.bank.z}.VisitClearance([&](Point q) {
                            site.homeCells+=Covers(space.homeCores,q);
                        });
                    sites_[i].push_back(std::move(site));
                }
            }
            if (out.is_open()) out<<end.Center().x<<'\t'<<end.Center().y<<'\t'<<end.bank.z<<'\t'<<p.x<<'\t'<<p.y
                <<'\t'<<end.DistanceSquared(p)<<'\t'<<(why.empty() ? "available" : why)<<'\t'<<steps<<'\n';
        }
    }
}

namespace
{
// A witness is evidence of access, never a reservation. On contact with
// another foundation only its endpoints survive, not the original route.
struct ServiceWalk {
    int end;
    Point target;
    bool required;
    std::vector<int> trace,bypass;
    const ShelfTransfer* transfer=nullptr;
    int homeCells=0;
};
using Layout=std::vector<ServiceWalk>;

struct ServiceGroup {
    std::vector<int> ends;
    std::vector<Layout> alternatives;
};

int Served(const Layout& layout)
{
    return static_cast<int>(std::ranges::count(layout,false,&ServiceWalk::required));
}

int SeparationSquared(Point a,Point b)
{
    const auto d=a-b;
    return d.x*d.x+d.y*d.y;
}

// Physical ends occur in pairs. Cover every repairable span first, then
// compare the legal placements in the order of §21. All terms are additive.
struct ServiceCost {
    // Preserve bridge and end coverage first. A hut still needs its
    // view clear after the player plots have been populated.
    int uncovered=0,unserved=0,homeCells=0;
    std::int64_t shortfall=0;
    int close=0,crowding=0,central=0,mirror=0;
    std::int64_t lane=0,steps=0;
    std::uint64_t tie=0;
    auto operator<=>(const ServiceCost&) const = default;
};

struct Assignment {
    ServiceCost cost;
    std::vector<int> choices;
    std::vector<const ServiceWalk*> huts;

    void Add(const ServiceWalk& w,std::span<const RepairEnd> ends,bool nearby,std::uint32_t seed)
    {
        const auto& end=ends[w.end];
        const auto c=end.Center(),p=w.target;
        --cost.unserved;
        cost.homeCells+=w.homeCells;
        if (!huts[w.end^1]) --cost.uncovered;
        cost.tie+=CoordinateHash(p.x,p.y,CoordinateHash(c.x,c.y,seed));
        if (nearby) {
            const double own=std::sqrt(end.DistanceSquared(p));
            double margin=1;
            for (const auto& other : ends) if (&other!=&end && other.bank.z==end.bank.z)
                margin=std::min(margin,std::sqrt(other.DistanceSquared(p))-own);
            cost.shortfall+=std::llround((1-margin)*1e6);
            const auto lane=std::ranges::min(end.Lanes(),{},[&](Point a) { return SeparationSquared(p,a); });
            cost.lane+=std::llround(std::sqrt(SeparationSquared(p,lane))*1e6);
            cost.steps+=w.trace.size()-1;
        }
        for (auto other : huts) if (other) {
            if (other->end==(w.end^1)) {
                const auto a=p-c,b=other->target-ends[other->end].Center();
                if (a+b==Point{}) --cost.central;
                else if (end.Outward().x ? a==Point{-b.x,b.y} : a==Point{b.x,-b.y}) --cost.mirror;
            }
            if (nearby) {
                const int d2=SeparationSquared(p,other->target);
                cost.close+=d2<25;
                if (d2<64) cost.crowding+=(64-d2)*(64-d2);
            }
        }
        huts[w.end]=&w;
    }
};

std::vector<int> ChooseServiceLayouts(const std::vector<ServiceGroup>& groups,std::span<const RepairEnd> ends,
    const std::vector<std::vector<ServiceSite>>& sites,std::uint32_t seed)
{
    // A span couples its two banks even when they are far apart. Other
    // spans interact only through nearby sites. Ownership is already fixed.
    const int count=static_cast<int>(groups.size());
    std::vector<int> owner(ends.size());
    std::vector<bool> nearby(ends.size()/2);
    std::vector<std::set<int>> edges(count);
    for (int i=0; i<count; ++i) for (int e : groups[i].ends) owner[e]=i;
    for (int i=0; i<int(ends.size()); ++i) for (int j=0; j<i; ++j) {
        if (i/2!=j/2) {
            const bool adjacent=std::ranges::any_of(sites[i],[&](const auto& a) {
                return a.visible && std::ranges::any_of(sites[j],[&](const auto& b) {
                    return b.visible && SeparationSquared(a.at,b.at)<64;
                });
            });
            if (adjacent || SeparationSquared(ends[i].Center(),ends[j].Center())<64)
                nearby[i/2]=nearby[j/2]=true;
            if (!adjacent) continue;
        }
        if (owner[i]==owner[j]) continue;
        edges[owner[i]].insert(owner[j]);
        edges[owner[j]].insert(owner[i]);
    }

    // Keep only the best prefix for each set of choices still visible to
    // future banks. A chain of spans needs only its open bank as state.
    using Key=std::vector<int>;
    std::map<Key,Assignment> states;
    auto& initial=states[{}];
    initial.choices.resize(count,-1);
    initial.huts.resize(ends.size());
    std::vector<bool> done(count);
    for (int step=0; step<count; ++step) {
        int next=-1;
        std::pair<int,int> best;
        for (int i=0; i<count; ++i) if (!done[i]) {
            const int past=static_cast<int>(std::ranges::count_if(edges[i],[&](int j) { return done[j]; }));
            const std::pair rank{-past,int(edges[i].size())-past};
            if (next<0 || rank<best) { next=i; best=rank; }
        }
        done[next]=true;
        std::vector<int> open;
        for (int i=0; i<count; ++i)
            if (done[i] && std::ranges::any_of(edges[i],[&](int j) { return !done[j]; })) open.push_back(i);
        const auto& options=groups[next].alternatives;
        if (options.empty()) throw std::logic_error("lost empty service alternative");
        std::map<Key,Assignment> extended;
        for (const auto& [key,state] : states) for (int i=0; i<int(options.size()); ++i) {
            auto candidate=state;
            candidate.choices[next]=i;
            for (const auto& w : options[i]) if (!w.required) candidate.Add(w,ends,nearby[w.end/2],seed);
            Key boundary;
            for (int j : open) boundary.push_back(candidate.choices[j]);
            auto [it,first]=extended.try_emplace(std::move(boundary),std::move(candidate));
            if (!first && candidate.cost<it->second.cost) it->second=std::move(candidate);
        }
        states.swap(extended);
    }
    return states.begin()->second.choices;
}

void WriteWalk(std::ostream& out,const std::vector<int>& trace,int width)
{
    for (int i : trace) out<<i%width<<','<<i/width<<' ';
}
}

std::vector<RepairHut> BridgeService::AllocateRepairHuts(const PathBridges& bridges,std::span<const int> walkable,
    std::span<const RampPlacement> ramps,const std::filesystem::path& directory,std::uint32_t seed,
    std::span<const ShelfTransfer> transfers)
{
    const auto& map=wheels_.Domain();
    std::optional<LocalWalkGraph> through;
    if (!transfers.empty()) {
        through.emplace(map,walkable,ramps);
        for (const auto& link : bridges.spans) link.span.Attach(*through);
    }
    const auto reach=[&](ServiceWalk& walk,const std::vector<int>& blocked) {
        if (walk.transfer) return walk.transfer->Length(*through,blocked,&walk.trace)>=0;
        const auto& end=ends_[walk.end];
        const std::array goals{walk.target};
        if (!walk.required)
            return wheels_.Distance(end.Lanes(),goals,-1,blocked,&walk.trace)>=0;
        // A nearby stop must still be accessible without crossing its own bridge.
        LocalWalkGraph graph(map,walkable,ramps);
        for (int j=0; j<int(bridges.spans.size()); ++j)
            if (j!=ends_[walk.end].spanIndex) bridges.spans[j].span.Attach(graph);
        return graph.Distance(std::array{Point{end.bank.x,end.bank.y}},goals,-1,blocked,&walk.trace)>=0;
    };
    // A hut can be reachable from the bridge and still cut the bank in
    // half. Keep the contacts of each foundation connected on the dry
    // floor itself, even if the deck goes out of service. A bypass is
    // evidence for grouping dependent choices, never a reserved route.
    std::optional<LocalWalkGraph> bank;
    if (!walkable.empty()) {
        bank.emplace(map,walkable,ramps);
        // Low decks replace the ground. Even a flat native head cannot
        // serve as a sideways detour. Elevated spans retain the floor.
        for (const auto& link : bridges.spans) if (!link.span.elevated) {
            const auto& span=link.span;
            std::vector<Point> deck;
            for (int row=0;row<=span.Length();++row) for (int lane=-1;lane<=1;++lane) {
                const auto p=span.At(row,lane);
                if (map.Contains(p)) deck.push_back(p);
            }
            bank->RestrictToAxis(std::move(deck),MapDomain::Outside,span.AlongX());
        }
    }
    const auto preservesBank=[&](ServiceWalk& w,std::span<const int> closed) {
        if (!bank) return true;
        const int index=bank->Index(w.target),width=map.Extent();
        std::vector<Point> contacts;
        bank->VisitOpenSteps(index,[&](LocalWalkGraph::Step link) {
            const int i=link.peer;
            if (std::ranges::find(closed,i)==closed.end()) contacts.push_back({i%width,i/width});
            return false;
        });
        w.bypass.clear();
        for (std::size_t k=1;k<contacts.size();++k) {
            std::vector<int> trace;
            if (bank->Distance(std::array{contacts.front()},std::array{contacts[k]},-1,closed,&trace)<0)
                return false;
            w.bypass.insert(w.bypass.end(),trace.begin(),trace.end());
        }
        return true;
    };
    std::vector<ServiceGroup> groups;
    for (int i=0; i<int(ends_.size()); ++i) {
        ServiceGroup group{{i},{}};
        for (const auto& site : sites_[i]) if (site.visible) {
            ServiceWalk w{i,site.at,false,site.walk,{},nullptr,site.homeCells};
            if (preservesBank(w,std::array{wheels_.Index(site.at)}))
                group.alternatives.push_back({std::move(w)});
        }
        group.alternatives.emplace_back(); // A single bank may lack a legal site.
        groups.push_back(std::move(group));
        if (const auto& stop=bridges.spans[ends_[i].spanIndex].nearby[ends_[i].side]) {
            ServiceWalk access{i,stop->terminal,true,{}};
            if (!reach(access,{})) throw std::runtime_error("unreachable bank service before construction");
            groups.push_back({{},{{std::move(access)}}});
        }
    }
    // Let a hut displace a transfer if another route of competitive
    // length survives. The same dependency components handle alternative
    // sites, several huts on one route, and the next route they expose.
    for (const auto& t : transfers) {
        ServiceWalk link{-1,t.last,true,{},{},&t};
        if (!reach(link,{})) throw std::runtime_error("lost shelf transfer before bridge service");
        groups.push_back({{},{{std::move(link)}}});
    }
    const auto compatible=[&](Layout& layout) {
        std::vector<int> occupied;
        for (auto& w : layout) if (!w.required) {
            const int id=wheels_.Index(w.target);
            if (std::ranges::find(occupied,id)!=occupied.end()) return false;
            // Prove removal by induction. Earlier footprints are closed
            // when testing the next one. A new dependency may merge more
            // groups; re-evaluate the witness against this whole prefix.
            occupied.push_back(id);
            if (!preservesBank(w,occupied)) return false;
        }
        for (auto& w : layout) {
            const bool touched=std::ranges::any_of(occupied,[&](int cell) {
                return (w.required || cell!=wheels_.Index(w.target)) &&
                    std::ranges::find(w.trace,cell)!=w.trace.end();
            });
            if (!touched) continue;
            auto blocked=occupied;
            if (!w.required) std::erase(blocked,wheels_.Index(w.target));
            if (!reach(w,blocked)) return false;
        }
        return true;
    };
    // A foundation can only invalidate a route it actually touches. Join
    // those local groups, including any new contacts made by a detour.
    // Each merge strictly decreases the number of independent groups.
    std::ranges::stable_sort(groups,{},[](const auto& g) { return g.alternatives.size(); });
    for (;;) {
        AccessGroups links(groups.size());
        std::map<int,int> owners;
        for (int i=0; i<int(groups.size()); ++i) for (int end : groups[i].ends)
            for (const auto& site : sites_[end]) if (site.visible) {
                const auto [it,unique]=owners.emplace(wheels_.Index(site.at),i);
                if (!unique) links.Join(i,it->second);
            }
        for (int i=0; i<int(groups.size()); ++i) for (const auto& layout : groups[i].alternatives)
            for (const auto& w : layout) for (auto path : {&w.trace,&w.bypass})
                for (int p : *path) if (auto it=owners.find(p);it!=owners.end()) links.Join(i,it->second);
        std::map<int,ServiceGroup> merged;
        for (int i=0; i<int(groups.size()); ++i) {
            auto& part=groups[i];
            auto [it,first]=merged.try_emplace(links.Root(i),std::move(part));
            if (first) continue;
            auto& group=it->second;
            group.ends.insert(group.ends.end(),part.ends.begin(),part.ends.end());
            std::vector<Layout> combined;
            for (const auto& a : group.alternatives) for (const auto& b : part.alternatives) {
                auto both=a;
                both.insert(both.end(),b.begin(),b.end());
                if (compatible(both)) combined.push_back(std::move(both));
            }
            group.alternatives=std::move(combined);
        }
        const bool done=merged.size()==groups.size();
        groups.clear();
        for (auto& [id,group] : merged) groups.push_back(std::move(group));
        if (done) break;
    }

    const auto picked=ChooseServiceLayouts(groups,ends_,sites_,seed);
    std::ofstream choices,selected;
    if (!directory.empty()) {
        choices.exceptions(std::ios::failbit|std::ios::badbit);
        selected.exceptions(std::ios::failbit|std::ios::badbit);
        choices.open(directory/"repair-options.tsv");
        selected.open(directory/"repair-huts.tsv");
        choices<<"group\toption\tserved\twalks\n";
        selected<<"end-x\tend-y\tlevel\tresult\tx\ty\twalk\n";
    }
    std::vector<RepairHut> huts;
    for (std::size_t id=0; id<groups.size(); ++id) {
        const auto& group=groups[id];
        const auto& options=group.alternatives;
        if (choices.is_open()) for (std::size_t j=0; j<options.size(); ++j) {
            choices<<id<<'\t'<<j<<'\t'<<Served(options[j])<<'\t';
            for (const auto& w : options[j]) {
                choices<<w.end<<'/'<<(w.required ? -1 : ends_[w.end].DistanceSquared(w.target))<<'/';
                WriteWalk(choices,w.trace,map.Extent());
            }
            choices<<'\n';
        }
        const auto& best=options[picked[id]];
        for (int i : group.ends) {
            const auto& end=ends_[i];
            const auto c=end.Center();
            const auto hut=std::ranges::find_if(best,[&](const auto& w) { return w.end==i && !w.required; });
            if (hut!=best.end()) huts.push_back({hut->target,c,end.bank.z});
            if (!selected.is_open()) continue;
            selected<<c.x<<'\t'<<c.y<<'\t'<<end.bank.z<<'\t';
            if (hut==best.end()) selected<<(std::ranges::any_of(sites_[i],&ServiceSite::visible) ? "conflict" : "no-site")<<"\t\t\t";
            else {
                selected<<"placed\t"<<hut->target.x<<'\t'<<hut->target.y<<'\t';
                WriteWalk(selected,hut->trace,map.Extent());
            }
            selected<<'\n';
        }
    }
    return huts;
}

void BridgeService::VerifyRepairHuts(std::span<const Point> buildings,std::span<const RepairHut> expected,
    const std::filesystem::path& directory)
{
    std::ofstream out;
    if (!directory.empty()) {
        out.exceptions(std::ios::failbit|std::ios::badbit);
        out.open(directory/"readback-repair.tsv");
        out<<"x\ty\tend-x\tend-y\tlevel\twalk\n";
    }
    const auto location=[](Point p) { return " at ("+std::to_string(p.x)+","+std::to_string(p.y)+")"; };
    std::set<Point> served;
    for (auto p : buildings) {
        const auto owner=std::ranges::find_if(sites_,[&](const auto& sites) {
            const auto site=std::ranges::find(sites,p,&ServiceSite::at);
            return site!=sites.end() && site->visible;
        });
        if (owner==sites_.end()) throw std::runtime_error("invalid repair site or access"+location(p));
        const auto& end=ends_[owner-sites_.begin()];
        const auto c=end.Center();
        if (!served.insert(c).second) throw std::runtime_error("duplicate service for bank"+location(c));
        std::vector<int> blocked,trace;
        for (auto other : buildings) if (other!=p) blocked.push_back(wheels_.Index(other));
        if (wheels_.Distance(end.Lanes(),std::array{p},-1,blocked,&trace)<0)
            throw std::runtime_error("blocked repair access"+location(p));
        if (std::ranges::find(expected,RepairHut{p,c,end.bank.z})==expected.end())
            throw std::runtime_error("unexpected repair hut or wrong bank"+location(p));
        if (out.is_open()) {
            out<<p.x<<'\t'<<p.y<<'\t'<<c.x<<'\t'<<c.y<<'\t'<<end.bank.z<<'\t';
            WriteWalk(out,trace,wheels_.Domain().Extent());
            out<<'\n';
        }
    }
    for (const auto& hut : expected) if (std::ranges::find(buildings,hut.at)==buildings.end())
        throw std::runtime_error("missing repair hut"+location(hut.at));
}

void SaveRepairEnds(const MapDomain&,const CliffRules&,const PathBridges& bridges,const std::filesystem::path& file)
{
    std::ofstream out(file);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<"node\tx\ty\tlevel\tbank-x\tbank-y\televated\n";
    for (const auto& bridge : bridges.spans) {
        const auto& span=bridge.span;
        if (!span.Repairable()) continue;
        for (int i : {0,span.Length()}) {
            const RepairEnd end{span.Landing(i),span.elevated};
            const auto c=end.Center();
            out<<bridge.node<<'\t'<<c.x<<'\t'<<c.y<<'\t'<<end.bank.z<<'\t'<<end.bank.x<<'\t'<<end.bank.y
               <<'\t'<<end.elevated<<'\n';
        }
    }
}
}
