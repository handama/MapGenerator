#include "OrdinarySurface.h"
#include "WalkConnectivity.h"
#include "RampGeometry.h"
#include "ShoreBeach.h"
#include "StartTransition.h"
#include "../BridgeService.h"
#include "../../MapGenerator/MapGenConnectionAudit.h"
#include "../../MapGenerator/MapGenHighwayGeometry.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numeric>
#include <queue>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
constexpr int Highest=12; // RandomMapGenerator::kMaxTerrainLevel in MapGenerator/MapGen.h
constexpr Point Corner[]{{0,0},{1,0},{1,1},{0,1}};

std::string Location(Point p)
{
    return "("+std::to_string(p.x)+","+std::to_string(p.y)+")";
}

std::ofstream Log(const std::filesystem::path& path)
{
    std::ofstream out;
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out.open(path);
    return out;
}
}

OrdinarySurface OrdinarySurface::DeclareRelief(const MapDomain& domain,int density,int wave,std::uint32_t seed,
    const std::filesystem::path& directory)
{
    OrdinarySurface plan;
    plan.density_=density;
    plan.wave_=wave;
    plan.seed_=seed;
    for (const auto kind : {FixtureId::Ramp,FixtureId::Bridge,FixtureId::WaterBridge,FixtureId::IslandHead,
        FixtureId::PathNode,FixtureId::Junction,FixtureId::ReturnGrade})
        domain.ProtectFootprints(kind,plan.excluded_);
    if (!directory.empty()) {
        auto out=Log(directory/"hill-plan.tsv");
        out<<"density\tseed\tprotected\tsurface\troad\twave\n"<<density<<'\t'<<seed<<'\t'
            <<std::ranges::count(plan.excluded_,true)<<"\tinterior-dry\trigid-or-transverse-row\t"<<wave<<"\n";
    }
    return plan;
}

namespace
{
// A road image contributes either one rigid plateau or two transverse
// sections. Geometry and the palette of interchangeable rows come from TMP.
struct Road {
    Point origin;
    const CliffShape* shape;
    int tile,axis;
    bool movable=true;
    bool split=false;
    int Station(Point p) const {
        return axis<0 ? 0 : axis ? p.y-origin.y : p.x-origin.x;
    }
    Point Offset(int row) const { return axis ? Point{0,row} : Point{row,0}; }
};

struct Cell {
    Point at;
    int datum,road,clearLevel;
    std::array<int,4> nodes{};
};

struct ElevationField {
    // Scales, amplitude, angle and noise salts follow the main relief
    // field in MapGenerator/MapGenOrganicHills.cpp::GenerateOrganicHills.
    std::uint32_t seed;
    double amount,cs,sn,broadScale,detailScale;
    int budget;
    StartTransition transition;

    ElevationField(int density,std::uint32_t mapSeed,std::span<const int> owner) :
        seed(MapGenHills::Hash(int(mapSeed),0,0x01A7E5u)), amount(density/100.),
        transition(owner,seed^0x5A72Fu) {
        const double angle=(seed%6283)*.001;
        cs=std::cos(angle);
        sn=std::sin(angle);
        broadScale=64-34*amount;
        detailScale=24/(1+5*amount+.65*std::pow(std::sin(3.141592653589793*amount),4));
        budget=2+int(std::round(amount*2));
    }

    // Use the legacy broad, middle and detail fields at physical corners.
    // A highway takes the broad component across its entire carriageway.
    double Sample(Point p,int datum,bool highway,int distance) const {
        using MapGenHills::Noise;
        const auto x=p.x*cs-p.y*sn+5*Noise(p.x/31.,p.y/31.,seed^0x71A3u);
        const auto y=p.x*sn+p.y*cs+5*Noise(p.x/31.,p.y/31.,seed^0x52B1u);
        const auto broad=Noise(x/broadScale,y/broadScale,seed^0xBB31u);
        const auto middle=Noise(x/(38-28*amount),y/(38-28*amount),seed^0xA57u);
        double rise;
        if (highway) rise=std::clamp((3.2*broad+1.8*middle)*amount,-1.,1.);
        else {
            const auto detail=Noise(x/detailScale,y/detailScale,seed);
            const auto peak=Noise(x/(18-10*amount),y/(18-10*amount),seed^0xD31Fu);
            const auto extra=amount*amount*std::clamp((std::abs(peak)-.24)*6.,0.,2.);
            rise=std::clamp(5.8*(.40*broad+.30*middle+.30*detail),-2.,2.)+std::copysign(extra,peak);
        }
        if (datum==0) rise=std::abs(rise);
        if (datum==Highest) rise=-std::abs(rise);
        return datum+rise*transition.Weight(p,distance);
    }

    // Sample the pair midpoint at the scale of the broad relief, with an
    // independent phase. Ease into the two limits without a sharp join.
    double BendMultiplier(Point a,Point b) const {
        const double x=(a.x+b.x)*.5,y=(a.y+b.y)*.5;
        const double region=MapGenHills::Noise((x*cs-y*sn)/broadScale,
            (x*sn+y*cs)/broadScale,seed^0x76E1u);
        const double t=std::clamp(2*region,-1.,1.);
        return 1+.30*t*(1.5-.5*t*t);
    }
};

struct Vertex {
    struct Arc { int peer,limit; };
    std::vector<Arc> out,in;
    int low=0,high=Highest;
    double sum=0.;
    int samples=0;
    Point at{};
    bool highwayProfile=false,road=false;
    double Mean() const { return sum/samples; }
};

// Each edge u -> v expresses h(v) <= h(u) + limit. Bidirectional unit
// edges give exactly the 19 native corner patterns. A zero-cost edge
// fixes the orientation of a highway joint without requiring a rise.
class Elevations {
    std::vector<Vertex> nodes_;
    void Order(int a,int b,int limit) {
        if (a==b) return;
        nodes_[a].out.push_back({b,limit});
        nodes_[b].in.push_back({a,limit});
    }

    // The integer range is bounded, so a bucket traversal computes the
    // tight envelope with one final visit per vertex. The lower envelope
    // uses the reverse graph and the complementary height.
    std::vector<int> Envelope(std::vector<int> z,bool upper) const {
        std::array<std::vector<int>,Highest+1> buckets;
        for (int i=0; i<int(z.size()); ++i) {
            if (z[i]<0 || z[i]>Highest) throw std::runtime_error("ordinary terrain anchor outside height range");
            if (!upper) z[i]=Highest-z[i];
            buckets[z[i]].push_back(i);
        }
        for (int h=0; h<=Highest; ++h) while (!buckets[h].empty()) {
            const int i=buckets[h].back();
            buckets[h].pop_back();
            if (z[i]!=h) continue;
            for (const auto [j,gap] : upper ? nodes_[i].out : nodes_[i].in)
                if (z[j]>h+gap) {
                    z[j]=h+gap;
                    buckets[z[j]].push_back(j);
                }
        }
        if (!upper) for (int& level : z) level=Highest-level;
        return z;
    }
public:
    int Add(Point p) {
        nodes_.emplace_back().at=p;
        return int(nodes_.size())-1;
    }
    void Sample(int i,int low,int high,double target,bool highway,bool road) {
        auto& v=nodes_[i];
        v.road|=road;
        v.low=std::max(v.low,low);
        v.high=std::min(v.high,high);
        // A crossing between a road and open ground uses the same
        // vertex. Give all carriageway corners the broad profile.
        if (highway && !v.highwayProfile) { v.sum=0; v.samples=0; v.highwayProfile=true; }
        if (highway==v.highwayProfile) { v.sum+=target; ++v.samples; }
    }
    void Adjacent(int a,int b) {
        Order(a,b,1);
        Order(b,a,1);
    }
    // One corner is enough to bound the upper tile's base. The lower
    // tile may change which corner is lowest during propagation.
    void VisibleBelow(std::span<const int> corners,int peak) {
        for (int low : corners) Order(low,peak,CliffOcclusionRise-1);
    }
    void ApplyCeilings(std::vector<int>& z) const { z=Envelope(std::move(z),true); }
    // Use physical edges only, before adding the one-way highway constraints.
    std::vector<int> FromStarts(std::vector<int> queue,int far) const {
        std::vector<int> distance(nodes_.size(),far);
        for (int i : queue) distance[i]=0;
        for (std::size_t h=0; h<queue.size(); ++h) {
            const int i=queue[h];
            if (distance[i]+1>=far) continue;
            for (auto edge : nodes_[i].out) if (distance[edge.peer]==far) {
                distance[edge.peer]=distance[i]+1;
                queue.push_back(edge.peer);
            }
        }
        return distance;
    }
    void Joint(int before,int seam,int after) {
        if (nodes_[before].Mean()>nodes_[after].Mean()) std::swap(before,after);
        // Adjacent joints with opposite gradients share a full flat row.
        Order(seam,before,0);
        Order(after,seam,0);
    }
    // Move short pieces of a level boundary without adding another height
    // field. Each corner may trade its height once with a nearby corner one
    // level away. Every prefix preserves the area at every elevation.
    void BendContours(std::vector<int>& z,const ElevationField& field,int wave,
        std::span<const int> distance,std::ostream* trace=nullptr) const {
        if (!wave) return;
        // The reference has small lobes of a few cells; a pair can
        // span one lobe on each side, sharing the crossing edge.
        constexpr int lobe=3,reach=2*lobe-1;
        const auto seed=field.seed^0xB37Du;
        auto profile=z;
        struct Exchange { int i,j; double priority; };
        std::vector<Exchange> exchanges;
        std::vector<double> signal(z.size());
        std::vector<int> order;
        const auto movable=[&](int i) {
            return !nodes_[i].road && nodes_[i].low<nodes_[i].high;
        };
        for (int i=0; i<int(z.size()); ++i) if (movable(i)) {
            const auto p=nodes_[i].at;
            const double drift=MapGenHills::Noise((p.x*field.cs-p.y*field.sn)/lobe,
                (p.x*field.sn+p.y*field.cs)/lobe,seed);
            signal[i]=reach*drift*field.transition.Weight(p,distance[i]);
            if (std::abs(signal[i])>=.5) order.push_back(i);
        }
        std::ranges::sort(order,[&](int i,int j) {
            const auto a=std::abs(signal[i]),b=std::abs(signal[j]);
            return a!=b ? a>b : i<j;
        });

        // All variable corners here are single ground vertices. Rigid
        // images, transverse rows and their directed joints stay at base.
        const auto accepts=[&](const std::vector<int>& heights,int i,int height) {
            if (height<nodes_[i].low || height>nodes_[i].high) return false;
            // Keep tips and narrow peaks. Count the change in unit
            // contour edges. Trading adjacent endpoints leaves their
            // common edge intact, so this is a conservative lower bound.
            int contact=0;
            for (auto [j,gap] : nodes_[i].out) {
                if (std::abs(heights[j]-height)>gap) return false;
                if (heights[j]==height) ++contact;
            }
            if (contact) return 2*contact<=int(nodes_[i].out.size());
            // One intervening corner permits notches and small pockets,
            // but a remote patch of drift cannot seed a new hill.
            for (const auto edge : nodes_[i].out) if (movable(edge.peer))
                for (const auto step : nodes_[edge.peer].out)
                    if (heights[step.peer]==height) return true;
            return false;
        };
        if (trace) *trace<<"x\ty\tmate-x\tmate-y\tmultiplier\n";
        std::vector<int> seen(z.size(),-1),requested(z.size(),-1),queue;
        for (const int i : order) {
            const int next=z[i]+(signal[i]>0 ? 1 : -1);
            if (!accepts(profile,i,next)) continue;
            // Stay on the two original terraces of this transition. No
            // shortcuts through a wall, a protected corner or a road.
            queue.assign(1,i);
            seen[i]=i;
            int mate=-1;
            std::size_t head=0;
            for (int d=1; d<=reach && mate<0 && head<queue.size(); ++d) {
                const auto end=queue.size();
                for (;head<end;++head) {
                    const int from=queue[head];
                    for (auto [j,gap] : nodes_[from].out) {
                        if (!gap || seen[j]==i || !movable(j)) continue;
                        if (z[j]!=z[from] && z[j]!=next) continue;
                        seen[j]=i;
                        queue.push_back(j);
                        if (z[j]==next && requested[j]==z[i] &&
                            (mate<0 || std::abs(signal[j])>std::abs(signal[mate])) && accepts(profile,j,z[i])) mate=j;
                    }
                }
            }
            if (mate<0) requested[i]=next;
            else {
                requested[mate]=-1;
                const auto a=nodes_[i].at,b=nodes_[mate].at;
                const double multiplier=field.BendMultiplier(a,b);
                // Rank is the original signal quantile times a common
                // factor. A stronger region reaches the same rank sooner.
                exchanges.push_back({i,mate,(double(exchanges.size())+.5)/multiplier});
                if (trace) *trace<<a.x<<'\t'<<a.y<<'\t'<<b.x<<'\t'<<b.y<<'\t'<<multiplier<<'\n';
                std::swap(profile[i],profile[mate]);
            }
        }
        // The slider takes a prefix of one regional ordering, up to 70%
        // of the original legal pairs. Round once even on short contours.
        std::ranges::sort(exchanges,[](const Exchange& a,const Exchange& b) {
            return a.priority!=b.priority ? a.priority<b.priority : a.i<b.i;
        });
        auto remaining=(exchanges.size()*7*wave+500)/1000;
        for (const auto& pair : exchanges) {
            if (!remaining) break;
            // Endpoints are disjoint, but a neighbour that supported a
            // move in the original ordering may no longer have moved.
            const int i=pair.i,j=pair.j;
            if (!accepts(z,i,z[j]) || !accepts(z,j,z[i])) continue;
            std::swap(z[i],z[j]);
            --remaining;
        }
    }

    std::vector<int> Solve() const {
        std::vector<int> low,high;
        for (const auto& v : nodes_) {
            if (v.low>v.high || !v.samples) throw std::runtime_error("incompatible terrain height bounds");
            low.push_back(v.low);
            high.push_back(v.high);
        }
        low=Envelope(std::move(low),false);
        high=Envelope(std::move(high),true);
        std::vector<int> target;
        for (int i=0; i<int(nodes_.size()); ++i) {
            if (low[i]>high[i]) throw std::runtime_error("incompatible ordinary ground anchors");
            target.push_back(std::clamp(int(std::round(nodes_[i].Mean())),low[i],high[i]));
        }
        // Both directed envelopes satisfy all hard bounds. Their rounded
        // midpoint does too, without favoring a cut over an embankment.
        auto upper=Envelope(target,true);
        auto lower=Envelope(std::move(target),false);
        for (int i=0; i<int(upper.size()); ++i) upper[i]=(upper[i]+lower[i]+1)/2;
        return upper;
    }
};

class SharedCorners {
    std::vector<int> parent_;
public:
    explicit SharedCorners(std::size_t count) : parent_(4*count) {
        std::iota(parent_.begin(),parent_.end(),0);
    }
    int Root(int a) {
        while (parent_[a]!=a) { parent_[a]=parent_[parent_[a]]; a=parent_[a]; }
        return a;
    }
    void Join(int a,int b) { parent_[Root(b)]=Root(a); }
};

struct Sheet {
    const MapDomain& map;
    std::vector<Cell> cells;
    std::vector<Road> roads;
    std::vector<int> index;
    std::map<Point,std::pair<int,int>> goals;
    explicit Sheet(const MapDomain& domain) : map(domain),index(std::size_t(map.Extent())*map.Extent(),-1) {}

    int At(Point p) const { return map.Contains(p) ? index[map.Index(p)] : -1; }

    // Clip the height interval, not the surface. A formerly playable
    // flat must remain playable even on the top or bottom edge. If all
    // corners are <= high, a sloping cell starts at most at high-1,
    // leaving the extra row required by LocalSize for a raised corner.
    // Outside cells still share vertices and can take any native grade.
    std::pair<int,int> LocalRange(const Cell& cell) const {
        const auto p=cell.at;
        if (!map.InsideLocalSize(p,cell.datum)) return {cell.clearLevel,Highest};
        int low=cell.datum,high=low;
        while (low>0 && map.InsideLocalSize(p,low-1)) --low;
        while (high<Highest && map.InsideLocalSize(p,high+1)) ++high;
        return {std::max(low,cell.clearLevel),high};
    }

    void RecordGoal(Point p) {
        const int i=At(p);
        if (i<0) return;
        const auto [low,high]=LocalRange(cells[i]);
        if (low || high<Highest) goals.emplace(p,std::pair{low,high});
    }

    // An excluded frame fixes the whole image, including the other visible
    // frames of a sparse bend. Empty slots remain independent ground cells.
    void Collect(const CliffRules& rules,std::span<const MapCell> surface,const std::vector<bool>& excluded) {
        std::map<std::pair<int,Point>,int> seen;
        for (int y=0; y<map.Extent(); ++y) for (int x=0; x<map.Extent(); ++x) {
            const Point at{x,y};
            if (!map.Contains(at)) continue;
            const auto i=map.Index(at);
            if (excluded[i]) continue;
            const auto& f=surface[i];
            int road=-1;
            if (f.tile) {
                const auto* image=rules.DecodeShape(f.tile);
                if (!image || !CliffRules::Material(image->family)) continue;
                const auto sub=std::ranges::find(image->frames,f.subTile,&CliffFrame::subTile);
                if (sub==image->frames.end()) throw std::runtime_error("unknown road subcell at "+Location(at));
                const Point origin=at-sub->offset;
                const auto [key,first]=seen.try_emplace({f.tile,origin},int(roads.size()));
                road=key->second;
                if (first) {
                    const auto along=GridStep(image->ports.front().facing);
                    int axis=along.x ? 0 : 1;
                    if (rules.GradedTile(f.tile,axis+1)<0 || rules.GradedTile(f.tile,axis+3)<0) axis=-1;
                    auto& item=roads.emplace_back(Road{origin,image,f.tile,axis});
                    for (const auto& frame : image->frames) {
                        const auto p=origin+frame.offset;
                        if (!map.Contains(p) || excluded[map.Index(p)]) { item.movable=false; break; }
                        const auto& cell=surface[map.Index(p)];
                        if (cell.tile!=f.tile || cell.subTile!=frame.subTile || cell.elevation!=f.elevation)
                            throw std::runtime_error("incomplete ordinary road at "+Location(p));
                    }
                }
                if (!roads[road].movable) continue;
            }
            if (f.elevation>Highest) throw std::runtime_error("invalid original height at "+Location(at));
            index[i]=int(cells.size());
            // A slope takes the minimum of its four vertices. Lowering
            // one corner may put a previously visible cell behind rock.
            // Bind that floor before solving shared terrain and road nodes.
            const int visible=MinimumClearLevel(map,rules,surface,at);
            cells.push_back({at,int(f.elevation),road,std::min(int(f.elevation),visible)});
        }
    }

    // MinimumClearLevel already accounts for all original heights. A
    // raised cell can still shade a simultaneously lowered one. Constrain
    // their actual bases (minimum of four corners) after the wave exchanges.
    void PreserveVisibility(Elevations& graph,std::vector<int>& z,const CliffRules& rules,
        std::span<const MapCell> surface,std::span<const int> walkable) const {
        if (!rules.CliffBacks().enabled) return;
        const auto bottom=[&](const Cell& c) {
            return std::ranges::min(c.nodes,{},[&](int i){return z[i];});
        };
        bool changed=false;
        for (const auto& high : cells) {
            const int peak=bottom(high);
            if (z[peak]<=high.datum) continue;
            for (auto d : BackProbes) {
                const auto p=high.at-d;
                if (!map.Contains(p)) continue;
                const auto i=map.Index(p);
                if (walkable[i]==MapDomain::Outside) continue;
                const int j=index[i];
                const auto& low=surface[i];
                const int base=j<0 ? int(low.elevation) : z[bottom(cells[j])];
                // All old datums satisfy the graph. A decreasing envelope
                // therefore cannot cross min(proposal,datum). Include links
                // that could become active when a third cell lowers this one.
                if (!CastsCliffShadow(std::min(base,int(low.elevation)),z[peak]) ||
                    !rules.CliffBacks().Converts(rules.Surface(low.tile,low.subTile).terrain,low.overlay)) continue;
                changed|=CastsCliffShadow(base,z[peak]);
                if (j<0) z[peak]=std::min(z[peak],base+CliffOcclusionRise-1);
                else graph.VisibleBelow(cells[j].nodes,peak);
            }
        }
        if (changed) graph.ApplyCeilings(z);
    }

    static constexpr int edge[][2]{{0,1},{1,2},{3,2},{0,3}};
    SharedCorners Bind(std::vector<bool>& pinned) const {
        SharedCorners sets(cells.size());
        for (int i=0; i<int(cells.size()); ++i) {
            const auto& cell=cells[i];
            for (int d=0; d<4; ++d) {
                const int j=At(cell.at+Direction[d]);
                // No vertex may pass through a wall or into another storey.
                for (int end=0; end<2; ++end) {
                    const int k=4*i+edge[d][end];
                    if (j<0 || cells[j].datum!=cell.datum) pinned[k]=true;
                    else if (i<j) sets.Join(k,4*j+edge[d^2][end]);
                }
            }
        }
        for (const auto& road : roads) if (road.movable) {
            std::map<int,int> anchor;
            for (const auto& frame : road.shape->frames) {
                const int pos=At(road.origin+frame.offset);
                for (int k=0; k<4; ++k) {
                    const int side=road.Station(road.origin+frame.offset+Corner[k]);
                    const int id=4*pos+k;
                    const auto [same,first]=anchor.try_emplace(side,id);
                    if (!first) sets.Join(same->second,id);
                }
            }
        }
        return sets;
    }

    std::vector<int> Solve(const ElevationField& field,int wave,std::span<const int> owner,
        std::span<const MapCell> surface,const CliffRules& rules,std::span<const int> walkable,std::ostream* bends) {
        std::vector<bool> pinned(4*cells.size());
        auto sets=Bind(pinned);
        Elevations graph;
        std::vector<int> variable(4*cells.size(),-1),perimeter;
        for (int i=0; i<int(cells.size()); ++i) {
            auto& c=cells[i];
            for (int k=0; k<4; ++k) {
                int& node=variable[sets.Root(4*i+k)];
                if (node<0) node=graph.Add(c.at+Corner[k]);
                c.nodes[k]=node;
            }
            for (int d=0; d<4; ++d) {
                graph.Adjacent(c.nodes[d],c.nodes[(d+1)%4]);
                const auto p=c.at+Direction[d];
                if (!map.Contains(p)) continue;
                const auto j=map.Index(p);
                if (owner[j]>=0 && surface[j].elevation==c.datum)
                    for (int k : edge[d]) perimeter.push_back(c.nodes[k]);
            }
        }
        const auto distance=graph.FromStarts(std::move(perimeter),field.transition.Reach());
        for (int i=0; i<int(cells.size()); ++i) {
            const auto& c=cells[i];
            const bool highway=c.road>=0 && roads[c.road].shape->family==BoundaryFamily::Highway;
            const auto [low,high]=LocalRange(c);
            for (int k=0; k<4; ++k) {
                const int node=c.nodes[k];
                const int amount=pinned[4*i+k] ? 0 : highway ? 1 : field.budget;
                graph.Sample(node,std::max(low,c.datum-amount),std::min(high,c.datum+amount),
                    field.Sample(c.at+Corner[k],c.datum,highway,distance[node]),highway,c.road>=0);
            }
        }
        for (const auto& road : roads) {
            if (!road.movable || road.axis<0 || road.shape->family!=BoundaryFamily::Highway) continue;
            const int first=At(road.origin);
            const int next=At(road.origin+Direction[1+road.axis]);
            if (first<0 || next<0 || cells[next].road<0) continue;
            const auto& other=roads[cells[next].road];
            if (other.axis!=road.axis || other.shape->family!=road.shape->family) continue;
            const auto forward=road.axis ? 3 : 1;
            const auto& a=cells[first].nodes;
            const auto& b=cells[next].nodes;
            if (a[forward]==b[0]) graph.Joint(a[0],b[0],b[forward]);
        }
        auto heights=graph.Solve();
        graph.BendContours(heights,field,wave,distance,bends);
        PreserveVisibility(graph,heights,rules,surface,walkable);
        return heights;
    }
};

MapCell GradedCell(const CliffRules& rules,const Cell& c,const Road* road,const MapCell& old,int base,int pattern)
{
    auto cell=old;
    const int tile=!road ? rules.TreadTile(pattern) :
        (!pattern && !road->split) ? old.tile : rules.GradedTile(old.tile,pattern);
    if (road && road->split) {
        const auto origin=road->origin+road->Offset(road->Station(c.at));
        const auto* row=pattern ? rules.DecodeGradeRow(tile) : rules.DecodeShape(tile);
        if (!row) throw std::runtime_error("missing split road image at "+Location(c.at));
        const auto sub=std::ranges::find(row->frames,c.at-origin,&CliffFrame::offset);
        if (sub==row->frames.end()) throw std::runtime_error("unmatched split road cell at "+Location(c.at));
        cell.subTile=sub->subTile;
    }
    if (tile<0 || rules.Surface(tile,cell.subTile).slope!=pattern)
        throw std::runtime_error("missing transverse row at "+Location(c.at));
    cell.tile=tile;
    cell.elevation=std::uint8_t(base);
    cell.slope=std::uint8_t(pattern);
    return cell;
}
}

// Retain all physical corner heights along the cut. A straight TMP may
// split into graded transverse rows, using the same palette and subtiles
// as ordinary relief. A bend with conflicting heights remains unresolved.
void OrdinarySurface::JoinRoadGrades(const MapDomain& map,const CliffRules& rules,
    std::span<const MapCell> before,std::span<MapCell> cells)
{
    std::vector<bool> excluded(cells.size(),true);
    bool grade=false;
    for (std::size_t i=0;i<cells.size();++i) {
        if (before[i].tile || !cells[i].tile) continue;
        const auto* shape=rules.DecodeShape(cells[i].tile);
        if (!shape || !CliffRules::Material(shape->family)) continue;
        excluded[i]=false;
        grade|=before[i].elevation!=cells[i].elevation;
    }
    if (!grade) return;
    Sheet sheet(map);
    sheet.Collect(rules,cells,excluded);
    std::vector<bool> pinned(4*sheet.cells.size());
    auto sets=sheet.Bind(pinned);
    std::vector<int> fixed(pinned.size(),-1),floor(pinned.size(),-1);
    for (int i=0;i<int(sheet.cells.size());++i) {
        auto& c=sheet.cells[i];
        for (int k=0;k<4;++k) {
            const int node=sets.Root(4*i+k);
            c.nodes[k]=node;
            floor[node]=std::max(floor[node],int(before[map.Index(c.at)].elevation));
        }
        for (int d=0;d<4;++d) {
            const auto neighbor=c.at+Direction[d];
            if (!map.Contains(neighbor) || sheet.At(neighbor)>=0) continue;
            const auto& f=cells[map.Index(neighbor)];
            if (!f.slope && !rules.IsFlatGround(f.tile,f.subTile) && !rules.BuildableRoad(f.tile,f.subTile)) continue;
            const auto [a,b]=RampEdge(f.elevation,f.slope,d^2);
            for (int end=0;end<2;++end) {
                int& claim=fixed[c.nodes[Sheet::edge[d][end]]];
                const int z=end ? b : a;
                if (claim>=0 && claim!=z) throw std::runtime_error("conflicting retained road corners at "+Location(c.at));
                claim=z;
            }
        }
    }
    for (std::size_t i=0;i<fixed.size();++i) if (fixed[i]<0) fixed[i]=floor[i];
    for (const auto& c : sheet.cells) {
        auto& road=sheet.roads.at(c.road);
        const auto& n=c.nodes;
        if (road.axis>=0 && rules.GradedTile(road.tile,0)!=road.tile &&
            (fixed[n[0]]!=fixed[n[1]] || fixed[n[0]]!=fixed[n[3]])) road.split=true;
    }
    for (const auto& c : sheet.cells) {
        auto& f=cells[map.Index(c.at)];
        std::array<int,4> corners{};
        for (int k=0;k<4;++k) corners[k]=fixed[c.nodes[k]];
        const auto base=std::ranges::min(corners);
        const auto slope=TreadPattern(corners,base);
        if (slope<0 || base<0 || base>14) throw std::runtime_error("unavailable road grade at "+Location(c.at));
        f=GradedCell(rules,c,&sheet.roads.at(c.road),f,base,slope);
    }
}

void OrdinarySurface::CommitRelief(const MapDomain& domain,const CliffRules& rules,const TerrainDraft& fixed,
    const PavingPlan& paving,const PathGraph* paths,const PathBridges& bridges,
    const ServiceSpace& space,std::span<const RepairHut> huts,std::span<const int> owner,
    std::vector<MapCell>& cells,std::vector<int>& walkable,const std::filesystem::path& directory)
{
    if (!density_ || !slopes_.empty() || excluded_.size()!=cells.size() || owner.size()!=cells.size())
        throw std::logic_error("ordinary surface requires one declared transaction");
    const ElevationField field(density_,seed_,owner);
    const auto hold=[&](Point p) {
        if (domain.Contains(p)) excluded_[domain.Index(p)]=true;
    };
    for (const auto& ramp : paving.ramps) {
        hold(ramp.origin+ramp.shape->lowerLanding);
        hold(ramp.origin+ramp.shape->upperLanding);
        for (const auto& row : ramp.shape->treadClearance) hold(ramp.origin+row.first);
    }
    ReserveNativeAprons(domain,rules,paving,cells,excluded_);
    if (paths) for (const auto& section : paths->PavedSections()) for (const auto& end : section.ends) {
        hold(end.terminal);
        hold(end.socket.cell);
    }
    for (const auto& hut : huts) {
        hold(hut.at);
        MapGenConnections::ForEachTerrainViewHeightLimit({hut.at.x,hut.at.y},hut.level,Highest,
            [&](MapGenConnections::XY xy,int) { hold({xy.first,xy.second}); });
    }
    for (int y=0; y<domain.Extent(); ++y) for (int x=0; x<domain.Extent(); ++x) {
        const Point p{x,y};
        if (!domain.Contains(p)) continue;
        const auto i=domain.Index(p);
        const auto& c=cells[i];
        // LocalSize clips movement only. The surface and its shared
        // vertices extend to the boundary of the physical map diamond.
        if (excluded_[i] || fixed.keyFrames[i] || fixed.clearLandings[i] || fixed.boundaryFrames[i] ||
            (!fixed.excludesApron.empty() && fixed.excludesApron[i]==TerrainDraft::ApronConflict::Attached) ||
            (!space.reserved.empty() && space.reserved[i]) || (!paving.wet.empty() && paving.wet[i]) ||
            (!fixed.viewCeiling.empty() && (fixed.viewCeiling[i].visible || fixed.viewCeiling[i].cliffBack)) ||
            (!fixed.overhead.empty() && fixed.overhead[i]) || c.slope || c.overlay!=255 || walkable[i]!=c.elevation ||
            MapGenHills::HasCliffBackAbove(x,y,c.elevation,[&](int u,int v,int h) {
                if (!domain.Contains({u,v})) return -1;
                const auto& above=cells[domain.Index({u,v})];
                return above.elevation==h ? rules.Surface(above.tile,above.subTile).terrain : -1;
            })) excluded_[i]=true;
    }
    Sheet sheet(domain);
    sheet.Collect(rules,cells,excluded_);
    if (!directory.empty()) {
        if (paths) for (const auto& travel : bridges.TravelNetwork(domain,*paths))
            for (const auto& route : travel.routes) for (const auto p : route.goals) sheet.RecordGoal(p);
        auto goals=Log(directory/"hill-goals.tsv");
        goals<<"x\ty\tlow\thigh\n";
        for (const auto& [p,range] : sheet.goals)
            goals<<p.x<<'\t'<<p.y<<'\t'<<range.first<<'\t'<<range.second<<'\n';
    }
    std::ofstream bends;
    if (!directory.empty() && wave_) bends=Log(directory/"hill-bends.tsv");
    const auto z=sheet.Solve(field,wave_,owner,cells,rules,walkable,bends.is_open() ? &bends : nullptr);
    slopes_.resize(cells.size());
    std::ofstream log,images;
    if (!directory.empty()) {
        log=Log(directory/"hill-surface.tsv");
        log<<"x\ty\told-tile\told-subtile\told-level\ttile\tsubtile\tlevel\tslope\tkind\n";
        images=Log(directory/"hill-images.tsv");
        images<<"original-x\toriginal-y\toriginal-tile\tstation\torigin-x\torigin-y\ttile\tlevel\tslope\n";
    }
    for (const auto& c : sheet.cells) if (c.road>=0) {
        auto& road=sheet.roads[c.road];
        if (road.axis>=0 && rules.GradedTile(road.tile,0)!=road.tile &&
            (z[c.nodes[0]]!=z[c.nodes[1]] || z[c.nodes[0]]!=z[c.nodes[3]])) road.split=true;
    }
    for (const auto& c : sheet.cells) {
        const auto i=domain.Index(c.at);
        std::array<int,4> corners{};
        for (int k=0; k<4; ++k) corners[k]=z[c.nodes[k]];
        const int base=std::ranges::min(corners);
        const int pattern=TreadPattern(corners,base);
        if (pattern<0 || !domain.Contains(c.at))
            throw std::runtime_error("invalid ordinary surface corners at "+Location(c.at));
        if (domain.InsideLocalSize(c.at,c.datum) && !domain.InsideLocalSize(c.at,base,pattern))
            throw std::runtime_error("ordinary slope clipped playable ground at "+Location(c.at));
        const Road* road=c.road<0 ? nullptr : &sheet.roads[c.road];
        if (!pattern && base==c.datum && !(road && road->split)) continue;
        const auto& old=cells[i];
        const auto cell=GradedCell(rules,c,road,old,base,pattern);
        edits_.push_back({c.at,old,cell});
        if (log.is_open()) {
            const auto* kind=c.road<0 ? "ground" : CliffRules::Material(sheet.roads[c.road].shape->family)->name;
            log<<c.at.x<<'\t'<<c.at.y<<'\t'<<old.tile<<'\t'<<int(old.subTile)<<'\t'<<int(old.elevation)
                <<'\t'<<cell.tile<<'\t'<<int(cell.subTile)<<'\t'<<base<<'\t'<<pattern<<'\t'<<kind<<'\n';
        }
    }
    // The immutable frame allocation and physical image were checked above.
    // Publish the entire height solution and its walking levels together.
    for (const auto& edit : edits_) {
        const auto i=domain.Index(edit.at);
        cells[i]=edit.after;
        walkable[i]=edit.after.elevation;
        slopes_[i]=edit.after.slope;
    }
    if (images.is_open()) for (const auto& road : sheet.roads) if (road.split) {
        const auto& ends=road.shape->ports;
        const int last=std::max(road.Station(road.origin+ends[0].cell),road.Station(road.origin+ends[1].cell));
        for (int station=0; station<=last; ++station) {
            const auto origin=road.origin+road.Offset(station);
            const auto& row=cells[domain.Index(origin)];
            images<<road.origin.x<<'\t'<<road.origin.y<<'\t'<<road.tile<<'\t'<<station<<'\t'
                <<origin.x<<'\t'<<origin.y<<'\t'<<row.tile<<'\t'<<int(row.elevation)<<'\t'<<int(row.slope)<<'\n';
        }
    }
}

void OrdinarySurface::VerifyRelief(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> decoded) const
{
    std::vector<bool> changed(decoded.size());
    for (const auto& edit : edits_) {
        const auto i=domain.Index(edit.at);
        const auto& c=decoded[i];
        // A raised or lowered plain is still paintable. Only its recorded
        // flat material may change in the final LAT pass, never a road or slope.
        const bool covered=!edit.after.tile && !edit.after.slope && rules.MaterialOf(c.tile)!=Cover::Clear &&
            rules.Surface(c.tile,c.subTile).BuildableGround();
        if (changed[i] || excluded_[i] || (c.tile!=edit.after.tile && !covered) || c.subTile!=edit.after.subTile ||
            c.elevation!=edit.after.elevation || c.slope!=edit.after.slope || c.overlay!=255 ||
            rules.Surface(c.tile,c.subTile).slope!=c.slope || !domain.Contains(edit.at))
            throw std::runtime_error("unplanned ordinary terrain at "+Location(edit.at));
        changed[i]=true;
    }
    for (const auto& edit : edits_) {
        const auto& c=decoded[domain.Index(edit.at)];
        for (int d=0; d<4; ++d) {
            const auto adjacent=edit.at+Direction[d];
            const auto edge=RampEdge(c.elevation,c.slope,d);
            if (domain.Contains(adjacent) && changed[domain.Index(adjacent)]) {
                const auto& peer=decoded[domain.Index(adjacent)];
                if (edge!=RampEdge(peer.elevation,peer.slope,d^2))
                    throw std::runtime_error("ordinary terrain seam at "+Location(edit.at));
            } else if (edge.first!=edit.before.elevation || edge.second!=edit.before.elevation) {
                throw std::runtime_error("displaced fixed terrain edge at "+Location(edit.at));
            }
        }
    }
}
}
