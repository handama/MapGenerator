#include "JunctionPlan.h"
#include "FixedSpaceProjection.h"
#include "CurveConnections.h"
#include "TerrainRules/BoundaryRules.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
using Spans=std::vector<RegionSpan>;

// The first wet cell on the cross section, its flow and its wet
// width. No template, bank cap, socket or fixed claim belongs here.
struct Mouth {
    Point origin;
    int direction,width;
    bool Horizontal() const { return direction%2==0; }
    bool Front() const { return direction==1 || direction==2; }
    Point XY(int u,int v) const { return origin+(Horizontal() ? Point{u,v} : Point{v,u}); }
    int U(Point p) const { return Horizontal() ? p.x-origin.x : p.y-origin.y; }
    int V(Point p) const { return Horizontal() ? p.y-origin.y : p.x-origin.x; }
    RimEdge Edge(int u) const { return {XY(u,Front() ? -1 : 0),direction}; }
    bool High(int v) const { return (v<0)==Front(); }
    bool Above(Point p) const { return High(V(p)); }

    bool Divides(const WaterBody& river) const {
        const auto high=[&](Point p) { return Above(p); };
        if (!high(river.course.front()) || high(river.course.back()) ||
            !std::ranges::is_partitioned(river.course,high)) return false;
        if (river.containsLake && (river.lakeMouths.empty() || std::ranges::any_of(river.lakeMouths,high)))
            return false;
        for (const auto& branch : river.tributaries) {
            if (branch.empty()) return false;
            for (auto p : branch)
                if (high(p)!=high(branch.front()) || std::abs(V(p))<8) return false;
        }
        return true;
    }
};

std::optional<Mouth> SelectSection(const MapDomain& map,const WaterBody& river,const Spans& footprint,
    int minWidth,int maxWidth,std::uint32_t seed)
{
    const auto& line=river.course;
    if (line.size()<16 || std::ranges::all_of(Direction,[&](Point d) {
        return map.Contains(line.front()+Point{6*d.x,6*d.y}); }))
        return {};
    const auto transposed=TransposeSpans(footprint);
    const auto preferred=line.size()*(38+seed%25)/100;
    std::optional<Mouth> best;
    int bestCost=std::numeric_limits<int>::max();
    for (std::size_t i=7; i+7<line.size(); ++i) {
        const auto d=line[i+1]-line[i-1];
        const bool horizontal=std::abs(d.y)>std::abs(d.x);
        const int dir=horizontal ? (d.y>0 ? 2 : 0) : (d.x>0 ? 1 : 3);
        const auto& rows=horizontal ? footprint : transposed;
        const int u=horizontal ? line[i].x : line[i].y,v=horizontal ? line[i].y : line[i].x;
        auto section=std::ranges::lower_bound(rows,v,{},&RegionSpan::y);
        if (section==rows.end() || section->y!=v || section->first>u || section->past<=u) continue;
        // The lip is the overlap of the two incident banks. Keep
        // every original edge, including bends right up to the divide.
        const auto prior=std::ranges::lower_bound(rows,v-1,{},&RegionSpan::y);
        if (prior==rows.end() || prior->y!=v-1) continue;
        const int first=std::max(section->first,prior->first);
        const int width=std::min(section->past,prior->past)-first;
        if (width<minWidth || width>maxWidth) continue;
        Mouth mouth{horizontal ? Point{first,v} : Point{v,first},dir,width};
        if (!mouth.High(mouth.V(line.front())) || mouth.High(mouth.V(line.back()))) continue;
        int drift=std::abs(section->first-prior->first)+std::abs(section->past-prior->past);
        bool fits=true;
        for (int j=-5; j<5; ++j) {
            auto row=std::ranges::lower_bound(rows,v+j,{},&RegionSpan::y);
            if (row==rows.end() || row->y!=v+j || (row+1!=rows.end() && row[1].y==row->y)
                || !map.Contains(mouth.XY(-11,j)) || !map.Contains(mouth.XY(width+10,j))) { fits=false; break; }
            const auto shift=std::max(std::abs(row->first-section->first),std::abs(row->past-section->past));
            if (shift>std::min(4,width-1)) { fits=false; break; }
            drift+=shift;
        }
        if (!fits) continue;
        const int cost=std::abs(static_cast<int>(i)-static_cast<int>(preferred))+3*drift;
        if (cost<bestCost) { best=mouth; bestCost=cost; }
    }
    return best;
}

// Each socket refers back to its own incident vertex, even if the
// fixture moves. A divider has two vertices, a confluence just one.
struct JointSource {
    std::vector<Point> vertices;
    std::vector<FixedSeam> seams;
    int basin=0;
};
using JointSources=std::map<std::size_t,JointSource>;
void SeatDrop(const MapDomain& map,Mouth& mouth,const JunctionShape& shape,int datum,
    const FixedSpace& required,std::span<const RimEdge> retained,std::span<const BoundaryJunction> joints);

void BindDrops(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    const WallSpace& space,JointSources& sources,std::span<const RimEdge> retained={})
{
    for (auto [upper,lower] : water.drops) {
        const auto lip=water.DropLine(upper,lower);
        if (lip.empty()) throw std::runtime_error("river lost its drop line");
        const int dir=lip.front().outward;
        const auto wet=std::ranges::min_element(lip,{},[](auto e){return e.high.x+e.high.y;})->high;
        Mouth mouth{wet,dir,int(lip.size())};
        if (mouth.Front()) mouth.origin=wet+Direction[dir];
        const auto& shapes=rules.Waterfalls();
        const auto it=std::ranges::find_if(shapes,[&](const JunctionShape& shape) {
            return shape.direction==dir && shape.width==mouth.width+2;
        });
        if (it==shapes.end()) throw std::runtime_error("no native waterfall for the river section");
        const auto& shape=*it;
        const int datum=water.regions[lower].level;
        const int first=mouth.Front() ? -shape.depth/2 : 0;
        const auto section=mouth;
        SeatDrop(map,mouth,shape,datum,space(dir),retained,water.junctions);
        BoundaryJunction joint{&shape,mouth.XY(-1,first),datum,{},{}};
        auto& origin=sources[water.junctions.size()];
        for (const auto& socket : shape.sockets) {
            const bool left=mouth.U(At(socket.port,joint.origin).cell)<0;
            const auto edge=section.Edge(left ? 0 : section.width-1);
            const int side=left ? 0 : section.width;
            origin.vertices.push_back(section.U(edge.Start())==side ? edge.Start() : edge.End());
        }
        for (auto e : lip) origin.seams.push_back({e,datum,datum+4,int(lower+1),int(upper+1)});
        const auto mid=mouth.Edge(mouth.width/2);
        water.regions.at(upper).course.back()=mid.high;
        water.regions.at(lower).course.front()=mid.Low();
        for (int u=-1; u<=mouth.width; ++u) {
            const bool channel=u>=0 && u<mouth.width;
            if (channel && std::ranges::find(lip,section.Edge(u))==lip.end())
                throw std::runtime_error("curved river drop line");
            joint.seams.push_back({mouth.Edge(u),datum,datum+4,channel ? int(lower+1) : 0,channel ? int(upper+1) : 0});
        }
        for (int v=first; v<first+shape.depth; ++v) {
            const int level=datum+(mouth.High(v) ? 4 : 0);
            const int owner=int((mouth.High(v) ? upper : lower)+1);
            for (int u : {-1,mouth.width})
                joint.seams.push_back({{mouth.XY(u,v),(mouth.Horizontal() ? 1 : 2)^(u<0 ? 0 : 2)},level,level,owner,0});
        }
        water.junctions.push_back(std::move(joint));
    }
    water.drops.clear();
}

Spans Intersection(const Spans& a,const Spans& b);

// Divide the directed ring into two paths. The common line closes
// them in opposite senses. The original shoreline is unchanged, even
// when a fixed piece is eventually placed away from this line.
bool DivideReach(const HeightField& map,const Mouth& mouth,WaterBody& lower,WaterBody& upper)
{
    if (!mouth.Divides(lower)) return false;
    std::vector<RimEdge> upstream,downstream;
    for (const auto& ring : lower.rims) for (auto edge : ring.Edges())
        (mouth.Above(edge.Low()) ? upstream : downstream).push_back(edge);
    for (int u=0; u<mouth.width; ++u) {
        const auto e=mouth.Edge(u);
        upstream.push_back({e.Low(),e.outward^2});
        downstream.push_back(e);
    }
    auto close=[](WaterBody& body,std::vector<RimEdge> edges) {
        auto rings=TryOrderRegionRims(std::move(edges));
        if (!rings || rings->empty() || !std::ranges::all_of(*rings,&Contour::closed)) return false;
        body.rims=std::move(*rings);
        return true;
    };
    if (!close(upper,std::move(upstream)) || !close(lower,std::move(downstream))) return false;
    const auto high=[&](Point p) { return mouth.Above(p); };
    const auto cut=std::ranges::find_if_not(lower.course,high);
    upper.course.assign(lower.course.begin(),cut);
    lower.course.erase(lower.course.begin(),cut);
    // A sampled point on the approach is not the endpoint of
    // the reach. Both ends meet the same directed cross section.
    const auto seam=mouth.Edge(mouth.width/2);
    if (upper.course.back()!=seam.high) upper.course.push_back(seam.high);
    if (lower.course.front()!=seam.Low()) lower.course.insert(lower.course.begin(),seam.Low());
    upper.level=lower.level+4;
    upper.tributaries.clear();
    upper.joinedRivers.clear();
    upper.lakeMouths.clear();
    upper.containsLake=false;
    upper.lakeBasins.clear();
    upper.seaBasins.clear();
    for (const auto& branch : lower.tributaries) if (high(branch.front())) upper.tributaries.push_back(branch);
    std::erase_if(lower.tributaries,[&](const auto& branch) { return high(branch.front()); });
    std::erase_if(lower.openMouths,[&](const auto& end) { return high(end.first); });
    std::erase_if(upper.openMouths,[&](const auto& end) { return !high(end.first); });
    std::erase_if(lower.bankWidths,[&](const auto& sample) { return high(sample.at); });
    std::erase_if(upper.bankWidths,[&](const auto& sample) { return !high(sample.at); });
    return WaterBodyConnected(map,upper) && WaterBodyConnected(map,lower);
}

Spans Difference(const Spans&,const Spans&);

std::vector<Contour> EncloseReach(const HeightField& map,const Mouth& mouth,const WaterBody& upper,int margin,
    std::uint32_t seed,std::span<const Contour> parent,const WaterPlan& water,int owner)
{
    Spans required;
    Point lo{map.Extent(),map.Extent()},hi{0,0};
    const auto core=RegionInterior(upper.rims,map.Extent());
    for (const auto s : core) {
        lo={std::min(lo.x,s.first-margin-8),std::min(lo.y,s.y-margin-8)};
        hi={std::max(hi.x,s.past+margin+8),std::max(hi.y,s.y+margin+8)};
        for (int j=-margin; j<=margin; ++j) required.push_back({s.y+j,s.first-margin,s.past+margin});
    }
    // Apply the existing rim constraint to optional growth as well.
    // The enclosing curve still has to contain the entire upper reach.
    const auto wet=DescribeWaterOwners(map,water);
    const std::array source{CurveRegionSource{1,parent}};
    const CurveRegionValues inside(map.Extent(),source);
    const auto permits=[&](Point p) {
        if (!map.Contains(p)) return true;
        const int region=wet[map.Index(p)];
        return (!region || region==owner) && (parent.empty() || inside[map.Index(p)]);
    };
    required=UnionRegionSpans(std::move(required));
    auto area=SelectAnchoredPlateau(map,required,lo,hi,seed,parent,6,0,permits);
    const int plane=mouth.Horizontal() ? mouth.origin.y : mouth.origin.x;
    for (auto& row : area) {
        if (mouth.Horizontal()) {
            if (!mouth.High(row.y-mouth.origin.y)) row.past=row.first;
        } else if (mouth.Front()) row.past=std::min(plane,row.past);
        else row.first=std::max(plane,row.first);
    }
    std::erase_if(area,[](auto s) { return s.first>=s.past; });
    auto rims=OutlineRegionSpans(area,true);
    // A new, simply connected terrace takes the exterior enclosing the
    // required inlet. The optional noise has no pre-existing hole owners.
    if (rims.size()>1) {
        std::erase_if(rims,[&](const Contour& rim) {
            return !rim.closed || !Difference(core,RegionInterior({rim},map.Extent())).empty();
        });
    }
    if (rims.size()!=1 || !rims.front().closed) return {};
    auto arcs=ClipContourToMap(map,rims.front());
    if (arcs.size()>1) {
        // Optional growth can graze the diagonal map edge. Retire only
        // actual perimeter pockets and keep the required inlet untouched.
        for (const auto& arc : arcs) if (auto pocket=SmallLoopRim(map,arc)) {
            const auto loop=std::span(&*pocket,1);
            const auto spans=RegionInterior({*pocket},map.Extent());
            if (!Intersection(required,spans).empty() || std::ranges::any_of(spans,[&](RegionSpan s) {
                return !map.Contains({s.first,s.y}) || !map.Contains({s.past-1,s.y});
            })) return {};
            const auto op=TwiceDirectedArea(pocket->Edges())<0 ? RimOperation::Join : RimOperation::Subtract;
            rims=CombineRegionRims(rims,loop,op);
        }
        if (rims.size()!=1 || !rims.front().closed) return {};
        arcs=ClipContourToMap(map,rims.front());
    }
    if (arcs.size()!=1 || arcs.front().closed) return {};
    for (const auto s : RegionInterior(rims,map.Extent()))
        for (int x=s.first; x<s.past; ++x) if (!permits({x,s.y})) return {};
    for (const auto& edge : arcs.front().Edges()) if (!permits(edge.high)) return {};
    return rims;
}
}

static void ConnectBankArms(HeightField&,WaterPlan&,std::vector<RegionGuide>&,
    std::span<const Contour>,const JointSources&,std::span<const RimEdge>);

std::vector<RegionGuide> PlanWaterfalls(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    int density,std::uint32_t seed,const WallSpace& projected)
{
    std::vector<RegionGuide> terraces{{0,0,{}}};
    if (!density || water.regions.empty() || rules.Waterfalls().empty()) return terraces;
    const int dry=map.Height()*(2*map.Width()-1)-water.area;
    const int budget=31*dry*density/10000;
    const auto [narrow,wide]=std::ranges::minmax_element(rules.Waterfalls(),{},&JunctionShape::width);
    const auto original=water.regions.size();
    for (std::size_t i=0; i<original; ++i) {
        const auto& river=water.regions[i];
        if (river.kind!=WaterKind::River || !river.joinedRivers.empty() || river.course.size()<16) continue;
        const auto rank=CoordinateHash(static_cast<int>(i),map.Width(),seed^0x77617472u);
        if (rank%100>=static_cast<unsigned>(density)) continue;
        std::size_t id=i,parent=0;
        const bool nested=river.course.size()>=40 && density>=65 && (rank/100)%3==0;
        for (int tier=0; tier<=(nested ? 1 : 0); ++tier) {
            auto lower=water.regions[id], upper=lower;
            const auto footprint=RegionInterior(lower.rims,map.Extent());
            auto mouth=SelectSection(map,lower,footprint,narrow->width-2,wide->width-2,rank+17*tier);
            if (!mouth || !DivideReach(map,*mouth,lower,upper)) break;
            auto rims=EncloseReach(map,*mouth,upper,nested && !tier ? 23 : 11,
                rank+31*tier,terraces[parent].rims,water,int(id+1));
            if (rims.empty()) break;
            if (!tier && RegionArea(map,RegionInterior(rims,map.Extent()))>budget) break;
            water.drops.emplace_back(water.regions.size(),id);
            terraces.push_back({parent,4,std::move(rims)});
            parent=terraces.size()-1;
            water.regions[id]=std::move(lower);
            id=water.regions.size();
            water.regions.push_back(std::move(upper));
        }
        if (water.drops.empty()) continue;
        RebuildWaterGuides(map,water);
        if (!water.openContacts) {
            auto draft=map;
            auto originalArms=ReliefArcs(DescribeRegionLevels(terraces,draft),water);
            originalArms.insert(originalArms.end(),water.shores.begin(),water.shores.end());
            JointSources sources;
            BindDrops(draft,water,rules,projected,sources);
            water.DeclareContacts(draft,rules);
            ConnectBankArms(draft,water,terraces,originalArms,sources,{});
        }
        break;
    }
    return terraces;
}

namespace
{
Spans Difference(const Spans& a,const Spans& b)
{
    Spans result;
    for (auto s : a) {
        auto t=std::ranges::lower_bound(b,s.y,{},&RegionSpan::y);
        for (; t!=b.end() && t->y==s.y && t->first<s.past; ++t) {
            if (s.first<t->first) result.push_back({s.y,s.first,t->first});
            s.first=std::max(s.first,t->past);
        }
        if (s.first<s.past) result.push_back(s);
    }
    return result;
}

Spans Intersection(const Spans& a,const Spans& b)
{
    Spans result;
    auto other=b.begin();
    for (const auto s : a) {
        while (other!=b.end() && (other->y<s.y || (other->y==s.y && other->past<=s.first))) ++other;
        for (auto t=other; t!=b.end() && t->y==s.y && t->first<s.past; ++t)
            result.push_back({s.y,std::max(t->first,s.first),std::min(t->past,s.past)});
    }
    return result;
}

using EdgeSet=std::set<RimEdge>;
EdgeSet SharedRim(const std::vector<Contour>& land,const std::vector<Contour>& water)
{
    EdgeSet shore,result;
    for (const auto& rim : water) shore.insert(rim.Edges().begin(),rim.Edges().end());
    for (const auto& rim : land) for (auto e : rim.Edges()) if (shore.contains(e)) result.insert(e);
    return result;
}

constexpr int ContactReach=5;
constexpr int ContactSpacing=2*ContactReach+2;
// The turn belongs to the three directed guides. It can disappear
// in a later union and owns neither a template nor a reservation.
struct Crossing {
    Point vertex;
    int direction;
    bool leading;

    const JunctionShape& Shape(const CliffRules& rules) const {
        const auto& catalog=rules.Transitions();
        const auto it=std::ranges::find_if(catalog,[&](const JunctionShape& candidate) {
            return candidate.direction==direction && candidate.leading==leading;
        });
        if (it==catalog.end()) throw std::runtime_error("no native transition");
        return *it;
    }
};

std::vector<Crossing> ContactVertices(const std::vector<Contour>& land,const EdgeSet& shared,
    std::span<const Contour> banks,std::string* reason)
{
    const auto reject=[&](const char* cause) {
        if (reason) *reason=cause;
        return std::vector<Crossing>{};
    };
    std::vector<Crossing> result;
    for (const auto& rim : land) {
        const auto& edges=rim.Edges();
        if (!rim.closed || edges.empty()) return reject("invalid initial ring");
        const auto n=edges.size();
        std::vector<std::size_t> stations;
        for (std::size_t i=0; i<n; ++i)
            if (shared.contains(edges[i])!=shared.contains(edges[(i+n-1)%n])) stations.push_back(i);
        if (stations.empty()) {
            if (shared.contains(edges.front())) return reject("no dry return");
            continue;
        }
        // Only the change of ownership matters. Ordinary lengths and the
        // distance between two raw vertices say nothing about the native
        // footprint. Its placement follows after both rings are complete.
        const auto direction=[&](std::size_t i,Point p,bool entering) {
            const auto reach=std::min<std::size_t>(ContactReach,n-1);
            const auto delta=edges[(i+reach)%n].Start()-edges[(i+n-reach)%n].Start();
            const auto vertex=edges[i].Start();
            const auto wet=entering ? edges[(i+reach)%n].Start()-vertex : vertex-edges[(i+n-reach)%n].Start();
            const auto dry=delta-wet;
            const auto tangent=[&](Point along) {
                const int sign=entering ? 1 : -1;
                const bool east=along.y>=3 && sign*dry.x>=2;
                const bool south=-along.x>=3 && sign*dry.y>=2;
                if (east || south) return east && (!south || along.y>-along.x) ? 1 : 2;
                if (along.x>=3 && dry.x>=3) return 0;
                if (along.y<=-3 && dry.y<=-3) return 3;
                return -1;
            };
            int outward=tangent(wet);
            // A bend at the end of the window can return over the
            // incident arm. Its direct approach is still a real tangent.
            for (int distance=int(reach)-1; outward<0 && distance>0; --distance) {
                const auto tip=edges[(i+n+(entering ? distance : -distance))%n].Start();
                outward=tangent(entering ? tip-vertex : vertex-tip);
            }
            // At a perpendicular lake entry the tangent on the dry and
            // submerged portions is identical. Use the third, surviving
            // bank to orient the native junction in that case.
            if (outward<0) for (const auto& bank : banks) {
                const auto& line=bank.Edges();
                const auto at=std::ranges::find(line,p,&RimEdge::Start);
                if (at==line.end()) continue;
                const auto k=at-line.begin(),m=static_cast<std::ptrdiff_t>(line.size());
                const auto r=std::min<std::ptrdiff_t>(ContactReach,m-1);
                outward=tangent(entering ? p-line[(k+m-r)%m].Start() : line[(k+r)%m].Start()-p);
                break;
            }
            // A straight incident cliff still has an unambiguous
            // water side. Its free return can be swept to the native
            // socket when the third arm enters across that cliff.
            if (outward<0) {
                const auto face=edges[i].outward;
                if (face==edges[(i+n-1)%n].outward &&
                    std::ranges::any_of(banks,[&](const auto& bank) {
                        return std::ranges::any_of(bank.Edges(),[&](auto e) {
                            return (e.Start()==p || e.End()==p) && (e.outward%2!=face%2);
                        });
                    })) outward=face;
            }
            return outward;
        };
        for (auto i : stations) {
            const auto p=edges[i].Start();
            const bool entering=shared.contains(edges[i]);
            auto outward=direction(i,p,entering);
            // At a tight bend use the actual incident water-cliff normal.
            if (outward<0) outward=edges[entering ? i : (i+n-1)%n].outward;
            result.push_back({p,outward,(outward<2)==entering});
        }
    }
    return result;
}

BoundaryJunction ConnectVertex(Crossing c,const JunctionShape& shape,int owner,int datum)
{
    const auto p=c.vertex;
    const auto xy=[&](int u,int v) { return p+(shape.direction%2 ? Point{v,u} : Point{u,v}); };
    const auto dir=[&](int d) { return shape.direction%2 ? 3-d : d; };
    const bool back=CliffSide(shape.direction)==2;
    BoundaryJunction junction{&shape,p-shape.vertex,datum,{},{}};
    for (const auto& socket : shape.sockets) {
        // A rear shore ends at the high frame; no shore edge crosses it.
        if (back && socket.family==BoundaryFamily::Shore) continue;
        const RimEdge edge{junction.origin+socket.port.cell,CliffOutward(socket.port)};
        junction.seams.push_back({edge,datum,datum+(socket.family==BoundaryFamily::Shore ? 0 : 4),
            socket.family==BoundaryFamily::Cliff ? 0 : owner,0});
    }
    if (!back && shape.leading) {
        junction.seams.push_back({{xy(0,-1),dir(3)},datum,datum+4,0,0});
        junction.seams.push_back({{xy(-1,-2),dir(2)},datum,datum+4,0,0});
    }
    return junction;
}

}

// Keep only connected parts sharing an actual attachment.
Spans AttachedHigh(const MapDomain& map,const Spans& high,const Spans& anchors,const Spans& strip)
{
    Spans attached;
    for (const auto& rim : OutlineRegionSpans(high,true)) {
        if (!rim.closed || rim.Edges().empty()) return {};
        auto part=RegionInterior({rim},map.Extent());
        if (!Covers(part,rim.Edges().front().high) || !RegionSpansMeet(part,anchors)
            || (!strip.empty() && !RegionSpansMeet(part,strip))) continue;
        attached.insert(attached.end(),part.begin(),part.end());
    }
    return Intersection(high,UnionRegionSpans(std::move(attached)));
}


// Closing a moved sector can detach a tip or surround a pocket. Only
// newly cut rings of the same owner are eligible for the public editor's
// small-loop rule. Existing holes and the other face remain intact.
static void RetireCutTips(const MapDomain& map,std::span<const Contour> original,
    RimSet& rims,const Spans& opposite,const std::vector<bool>& locks)
{
    if (rims.size()<=original.size()) return;
    std::erase_if(rims,[&](const Contour& ring) {
        if (!IsDiscardableClosedLoop(ring)) return false;
        if (std::ranges::any_of(original,[&](const auto& old) {
            return old.Edges()==ring.Edges();
        })) return false;
        const auto part=RegionInterior({ring},map.Extent());
        if (part.empty() || !Intersection(part,opposite).empty()) return false;
        auto fragment=ring;
        return DiscardSmallLoop(map,fragment,locks,nullptr);
    });
}

// Retire only newly enclosed loops incident on both owners. A removed
// loop changes the enclosing bank as a whole, never individual faces.
static void CloseBankReturns(const MapDomain& map,const RimSet& high,RimSet& banks,
    const std::vector<bool>& locks,const RimSet& previous,const RimSet& reserved={})
{
    const auto both=CombineRegionRims(high,banks,RimOperation::Join);
    const auto upper=MapInterior(map,high),lower=MapInterior(map,banks),prior=MapInterior(map,previous);
    for (const auto& ring : both) {
        const auto& edges=ring.Edges();
        if (!IsDiscardableClosedLoop(ring) || TwiceDirectedArea(edges)>=0 ||
            std::ranges::none_of(edges,[&](auto e){return Covers(upper,e.high);}) ||
            std::ranges::none_of(edges,[&](auto e){return Covers(lower,e.high);})) continue;
        if (std::ranges::all_of(edges,[&](auto e) {
            return Covers(prior,e.high) && !Covers(prior,e.Low());
        })) continue;
        const auto hole=std::span(&ring,1);
        if (!CombineRegionRims(hole,both,RimOperation::Intersect).empty() ||
            !CombineRegionRims(hole,reserved,RimOperation::Intersect).empty()) continue;
        auto fragment=ring;
        if (DiscardSmallLoop(map,fragment,locks,nullptr))
            banks=CombineRegionRims(banks,hole,RimOperation::Join,false);
    }
}

// When required land joins an island to another bank their two
// directed boundaries have one successor. Every former ring must
// contribute surviving edges to one ring, and every successor needs
// an origin. A split, a new hole or a lost source is not a union.
static bool JoinedBankRings(std::span<const Contour> before,std::span<const Contour> after,
    const Spans& required)
{
    if (after.size()>=before.size()) return false;
    std::map<RimEdge,std::size_t> edges;
    for (std::size_t i=0; i<after.size(); ++i) for (auto e : after[i].Edges())
        if (!edges.emplace(e,i).second) return false;
    std::map<std::size_t,std::vector<bool>> sources;
    for (const auto& ring : before) {
        std::optional<std::size_t> next;
        bool contact=false;
        for (auto e : ring.Edges()) {
            const auto it=edges.find(e);
            if (it==edges.end()) {
                if (Covers(required,e.Low())) contact=true;
                continue;
            }
            if (next && *next!=it->second) return false;
            next=it->second;
        }
        if (!next) return false;
        sources[*next].push_back(contact);
    }
    if (sources.size()!=after.size()) return false;
    for (const auto& [id,origins] : sources)
        if (origins.size()>1 && std::ranges::find(origins,false)!=origins.end()) return false;
    return true;
}

static std::vector<RegionGuide> IntersectPlateau(const WaterPlan& before,
    const HeightField& map,WaterPlan& water,const CliffRules& rules,
    const Spans& footprint,const Spans& core,int budget,const Spans& required,std::string* reason,const FixedSpace* fixtures,
    std::span<const RimEdge> retained={},const Spans& neighbors={})
{
    const auto reject=[&](const char* cause) {
        if (reason && reason->empty()) *reason=cause;
        return std::vector<RegionGuide>{};
    };
    if (rules.Transitions().empty()) return reject("missing transition inventory");
    std::vector<Spans> basins;
    for (const auto& body : water.regions) basins.push_back(RegionInterior(body.rims,map.Extent()));
    std::vector<std::size_t> touched;
    for (std::size_t i=0; i<basins.size(); ++i)
        if (RegionSpansMeet(footprint,basins[i])) touched.push_back(i);
    if (touched.empty()) return reject("no touched water");
    const bool lake=touched.size()==1 && water.regions[touched.front()].kind==WaterKind::Lake;
    Spans high;
    std::map<std::size_t,RimSet> changed;
    // The support may close an inlet of an existing high region. Its
    // own outline is not the boundary that will receive the junctions.
    const bool natural=water.openContacts && !required.empty();
    const bool merging=!neighbors.empty() || (natural && std::ranges::any_of(water.sharedEdges,[&](RimEdge e) {
        return Covers(footprint,e.high) || Covers(footprint,e.Low());
    }));
    const auto combined=[&](Spans side) {
        if (!neighbors.empty()) FitPlateau(side,neighbors,{});
        return side;
    };
    std::vector<bool> locks;
    if (natural) {
        locks=water.FixtureLocks(map);
        locks.resize(std::size_t(map.Extent())*map.Extent());
        ProtectWaterEndpoints(map,water,locks);
        const auto hold=[&](Point p) { if (map.Contains(p)) locks[map.Index(p)]=true; };
        for (auto edge : retained) {hold(edge.high);hold(edge.Low());}
        for (auto p : map.fixtures.All().body) hold(p);
        for (auto [p,z] : map.fixtures.All().landings.Cells()) hold(p);
        if (fixtures) for (auto [p,z] : fixtures->landings.Cells()) hold(p);
    }
    // Intersect whole rings before selecting any junction. A river
    // can separate the two dry sides of a massif. A mandatory support
    // contributes its own contour and can share part of either bank.
    auto outline=OutlineRegionSpans(footprint,true);
    if (!lake && !natural) {
        for (auto id : touched)
            outline=CombineRegionRims(outline,water.regions[id].rims,RimOperation::Subtract);
        if (!required.empty())
            outline=CombineRegionRims(outline,OutlineRegionSpans(required,true),RimOperation::Join);
    }
    high=RegionInterior(outline,map.Extent());
    if (!required.empty() && !natural) high=AttachedHigh(map,high,required);
    else if (!core.empty() && !lake) high=AttachedHigh(map,high,core);
    if (high.empty()) return reject("no attached high region");
    if (!Difference(required,high).empty()) return reject("lost supporting footprint");
    outline=OutlineRegionSpans(high,true);
    for (auto id : touched) {
        const auto& body=water.regions[id];
        auto banks=CombineRegionRims(body.rims,outline,RimOperation::Subtract,false);
        if (SharedRim(outline,banks).empty()) continue;
        if (body.level) return reject("different water level");
        changed.emplace(id,std::move(banks));
    }
    if (changed.empty()) return reject("no shared bank");
    auto proposal=water;
    auto rims=std::move(outline);
    const int area=RegionArea(map,high);
    if (rims.empty() || !area) return reject("empty high region");
    if (water.enforceDesignTargets && ((budget && area>budget) || area>map.Height()*(2*map.Width()-1)/2))
        return reject("area");
    EdgeSet common;
    for (auto& [id,banks] : changed) {
        // Projecting the opposite bank can temporarily surround
        // ground consumed by the new plateau. Compare the joined
        // edit with the original basin, never its intermediate cut.
        const auto& original=before.regions.at(id).rims;
        const auto side=combined(high);
        const auto joined=neighbors.empty() ? rims : OutlineRegionSpans(side,true);
        if (natural) {
            const auto previous=combined(basins[id]);
            CloseBankReturns(map,joined,banks,locks,OutlineRegionSpans(previous,true));
            if (banks.size()>original.size()) {
                const auto prior=banks;
                RetireCutTips(map,original,banks,side,locks);
                const auto lost=CombineRegionRims(prior,banks,RimOperation::Subtract);
                if (!lost.empty()) std::erase_if(proposal.sharedEdges,[&](RimEdge edge){return Covers(lost,edge.Low());});
            }
        }
        if (!std::ranges::all_of(banks,&Contour::closed) ||
            (banks.size()!=original.size() && !(merging && JoinedBankRings(original,banks,required))))
            return reject("water topology");
        const auto shared=SharedRim(joined,banks);
        if (shared.empty()) return reject("lost shared bank");
        common.insert(shared.begin(),shared.end());
        proposal.regions[id].rims=std::move(banks);
        if (!WaterBodyConnected(map,proposal.regions[id])) return reject("water connectivity");
    }
    std::vector<RegionGuide> result;
    std::vector<Spans> interiors;
    for (const auto& rim : rims) {
        if (!rim.closed || rim.Edges().empty()) return reject("invalid contact ring");
        auto inside=RegionInterior({rim},map.Extent());
        if (!Covers(inside,rim.Edges().front().high)) continue;
        if (water.enforceDesignTargets && RegionArea(map,inside)<MinimumMainPlateauArea) return reject("small high region");
        if (water.enforceDesignTargets) for (const auto& arc : ClipContourToMap(map,rim)) if (!arc.closed) {
            const auto d=arc.Edges().back().high-arc.Edges().front().high;
            if (arc.Edges().size()<10 || std::abs(d.x)+std::abs(d.y)<6) return reject("short open rim");
        }
        result.push_back({0,4,{rim}});
        interiors.push_back(std::move(inside));
    }
    // A hole in an area-targeted massif stays on its owning polygon, not
    // a separate raised fragment with a second copy of the same footprint.
    for (const auto& rim : rims) {
        const auto edge=rim.Edges().front();
        if (Covers(RegionInterior({rim},map.Extent()),edge.high)) continue;
        auto owner=std::ranges::find_if(interiors,[&](const auto& part) { return Covers(part,edge.high); });
        if (owner==interiors.end() || (water.enforceDesignTargets && rim.Edges().size()<12)) return reject("unattached or small hole");
        result[owner-interiors.begin()].rims.push_back(rim);
    }
    if (!required.empty() && result.size()!=1) return reject("disconnected high region");
    if (merging) std::erase_if(proposal.sharedEdges,[&](RimEdge edge) {
        return Covers(high,edge.Low());
    });
    proposal.sharedEdges.insert(common.begin(),common.end());
    proposal.openContacts=true;
    RebuildWaterGuides(map,proposal);
    if (natural) for (auto id : touched) proposal.pendingBankReach.insert(int(id+1));
    if (water.enforceDesignTargets && !merging) for (const auto& arc : proposal.shores)
        if ((!proposal.pendingBankReach.contains(int(arc.waterRegion)) && arc.Edges().size()<10)
            || !MeasureMacroReaches(arc).empty()) return reject("shoreline shape");
    // A standalone edit owns all of its incident guides. Normal
    // generation defers this same transaction until all supports exist.
    if (!water.openContacts) {
        auto draft=map;
        auto owners=std::vector<RegionGuide>{{0,0,{}}};
        owners.insert(owners.end(),result.begin(),result.end());
        try {
            const auto relief=BindBankContacts(draft,proposal,owners,rules,fixtures ? *fixtures : FixedSpace{},
                retained,water.shores);
            if (water.enforceDesignTargets && std::ranges::any_of(relief,[](const Contour& c) {
                return c.Edges().size()<10;
            })) return reject("short cliff arc");
        } catch (const std::runtime_error& error) {
            if (reason) *reason=error.what();
            return {};
        }
        result.assign(std::make_move_iterator(owners.begin()+1),std::make_move_iterator(owners.end()));
    }
    water=std::move(proposal);
    return result;
}

bool MovableContact(const BoundaryJunction& joint,const CliffRules& rules)
{
    return std::ranges::any_of(rules.Transitions(),[&](const auto& shape){return &shape==joint.shape;});
}

void WaterPlan::DeclareContacts(MapDomain& map,const CliffRules&) const
{
    auto next=map.fixtures;
    next.Erase(FixtureId::Junction);
    for (std::size_t i=0; i<junctions.size(); ++i) {
        const auto& joint=junctions[i];
        auto space=joint.Space();
        next.Set({FixtureId::Junction,i},std::move(space));
    }
    map.fixtures=std::move(next);
}

// A translating socket must not take the mouth of an incident road.
// The extra room is not a landing. No map surface is assigned to it.
void DeclareRoadApproaches(FixedSpace& space,const MapDomain& domain,const WaterPlan& water,const FixturePlanes& strips)
{
    space.landings.Include(strips);
    if (strips.empty()) return;
    std::set<Point> banks;
    const auto add=[&](RimEdge e){banks.insert(e.high); banks.insert(e.Low());};
    for (const auto& coast : water.shores) for (auto e : coast.Edges()) add(e);
    for (const auto& joint : water.junctions) for (const auto& seam : joint.seams) add(seam.edge);
    for (const auto& strip : strips.Parts()) {
        std::vector<Point> room;
        for (auto center : strip.footprint) {
            bool touches=false;
            VisitClearanceVicinity(domain,center,[&](Point p){touches|=banks.contains(p);});
            if (touches) VisitClearanceVicinity(domain,center,[&](Point p) {
                if (!space.Blocks(p) && !space.landings.contains(p) && !space.HitsOverhead(p,strip.datum))
                    room.push_back(p);
            });
        }
        space.approaches.Add(strip.datum,std::move(room));
    }
}

// Pure geometry of the translated reservation. The caller owns the
// three regions and checks the exposed interval ends against their arcs.
static void ReserveContactOffsets(Spans& rows,const FixedSpace& space,
    std::span<const BoundaryJunction> joints,const BoundaryJunction* site,
    const std::set<const BoundaryJunction*>* pending)
{
    // Translate the real reservation against each already seated
    // neighbour. An unbound peer moves with its own incident curves.
    for (const auto& other : joints) {
        if (&other==site || (pending && pending->contains(&other))) continue;
        const auto blocked=FixedSpaceProjection(other.Space()).Offsets(space);
        rows.insert(rows.end(),blocked.begin(),blocked.end());
    }
    rows=UnionRegionSpans(std::move(rows));
}

static std::vector<Point> ContactPositions(const MapDomain& map,Point point,Point normal,int datum,
    const FixedSpace& required,const FixedSpaceProjection& claims,Point along,std::optional<int> stop,
    const FixedSpace& space,const std::set<Point>& frame,std::span<const BoundaryJunction> joints={},
    const BoundaryJunction* site=nullptr,const std::set<const BoundaryJunction*>* pending=nullptr)
{
    auto rows=claims.Offsets(space);
    if (!joints.empty()) ReserveContactOffsets(rows,space,joints,site,pending);
    // A retained wall keeps its incident approach. A free
    // vertex releases the former apron when it moves. The full
    // reservation against other fixtures was projected above.
    auto footprint=space;
    if (site) {
        if (stop) for (auto [p,z] : space.room.aprons.Cells()) footprint.clearance.insert(p);
        else footprint.clearance.clear();
    }
    FixedOffsets offsets{rows,footprint};
    std::optional<int> plane;
    for (const auto* part : {&space.body,&space.clearance}) for (auto a : *part)
        if (auto seat=required.landings.Plane(a)) plane=*seat;
    const int side=plane && *plane==datum ? 1 : -1;
    std::vector<Point> positions;
    const auto project=[&](Point axis,int sign) {
        const auto offset=offsets.Project(axis,sign,stop.has_value(),[&](Point d) {
            if (stop && d.x*along.x+d.y*along.y>=*stop) return false;
            for (auto p : frame) if (!map.Contains(p+d)) return false;
            return true;
        });
        if (!offset) return;
        const auto q=point+*offset;
        if (std::ranges::find(positions,q)==positions.end()) positions.push_back(q);
    };
    for (int sign : {side,-side}) project(along,sign);
    if (!stop) for (int sign : {-side,side}) project(normal,sign);
    return positions;
}

static std::vector<Point> ContactPositions(const MapDomain& map,const BoundaryJunction& j,std::span<const BoundaryJunction> joints,
    const FixedSpace& required,const FixedSpaceProjection& claims,
    Point along,std::optional<int> stop,const FixedSpace& space,const std::set<const BoundaryJunction*>& pending)
{
    const auto point=j.origin+j.shape->vertex,normal=Direction[j.shape->direction];
    auto frame=space.body;
    for (const auto& socket : j.shape->sockets) {
        const auto first=ApproachEdge(At(socket.port,j.origin),1);
        frame.insert(first.high);
        frame.insert(first.Low());
    }
    return ContactPositions(map,point,normal,j.datum,required,claims,along,stop,space,frame,joints,&j,&pending);
}

namespace
{
// The divider already split the source river. Only the fixed body
// and the actual retained contacts constrain its placement. The six
// incident arms carry the change to the three closed owners.
void SeatDrop(const MapDomain& map,Mouth& mouth,const JunctionShape& shape,int datum,
    const FixedSpace& required,std::span<const RimEdge> retained,std::span<const BoundaryJunction> joints)
{
    const auto site=[&]() {
        return BoundaryJunction{&shape,mouth.XY(-1,mouth.Front() ? -shape.depth/2 : 0),datum,{},{}};
    };
    const auto fixed=site().Space();
    const auto along=mouth.Horizontal() ? Point{1,0} : Point{0,1};
    auto positions=ContactPositions(map,mouth.origin,Direction[mouth.direction],datum,
        required,FixedSpaceProjection(required),along,{},fixed,fixed.body,joints);
    std::erase_if(positions,[&](Point p) {
        const auto d=p-mouth.origin;
        return std::ranges::any_of(retained,[&](RimEdge e) {
            return fixed.body.contains(e.high-d) || fixed.body.contains(e.Low()-d);
        });
    });
    if (positions.empty()) throw std::runtime_error(SpaceConflict{mouth.origin,"occupied divider"}.Describe());
    mouth.origin=*std::ranges::min_element(positions,{},[&](Point p) {
        const auto d=p-mouth.origin;
        return std::abs(d.x)+std::abs(d.y);
    });
    if (const auto conflict=required.Conflict(site().Space())) throw std::runtime_error(conflict.Describe());
}
}

static std::map<RimEdge,int> SharedBankOwners(const WaterPlan& water)
{
    std::map<RimEdge,int> owners;
    for (std::size_t id=0; id<water.regions.size(); ++id)
        for (const auto& bank : water.regions[id].rims) for (auto e : bank.Edges())
            if (water.sharedEdges.contains(e)) owners.emplace(e,int(id+1));
    return owners;
}

// Both a new footprint and a displaced rim join only peers on
// their own level and parent. Cache interiors for this edit only.
struct PlateauContacts {
    const MapDomain& map;
    const std::vector<RegionGuide>& regions;
    const std::vector<std::size_t>& absorbed;
    std::map<std::size_t,Spans> interiors{};

    const Spans& Inside(std::size_t id) {
        auto [pos,added]=interiors.try_emplace(id);
        if (added) pos->second=RegionInterior(regions[id].rims,map.Extent());
        return pos->second;
    }
    std::vector<std::size_t> Joins(std::size_t parent,int step,const Spans& footprint,std::size_t base=0) {
        std::vector<std::size_t> joins;
        if (base) joins.push_back(base);
        for (std::size_t id=1; id<regions.size(); ++id) {
            const auto& peer=regions[id];
            if (id==base || absorbed[id] || peer.heightDifference!=step
                || RegionRoot(absorbed,peer.parent)!=parent) continue;
            if (RegionSpansMeet(footprint,Inside(id))) joins.push_back(id);
        }
        return joins;
    }
};

static RimSet WithLandings(RimSet outline,const FixedSpace& space)
{
    for (const auto& row : space.landings.Parts()) AppendRims(outline,OutlineCellRegion(row.footprint,true));
    return CombineRegionRims(outline,{},RimOperation::Join);
}

void GuideAvoidance::Passage(RimSet envelope,int datum,int channel)
{
    if (envelope.empty()) return;
    AppendRims(routes_[datum],envelope);
    AppendRims(channels_[channel],std::move(envelope));
}

void GuideAvoidance::Overhang(RimSet envelope,int ceiling)
{
    AppendRims(overhangs_[ceiling],std::move(envelope));
}

void GuideAvoidance::Wall(const FixedSeam& seam,const RimSet& envelope)
{
    auto sides=SplitEnvelope(domain_,envelope,seam.edge);
    Passage(std::move(sides.right),seam.rightLevel,seam.rightWater);
    Passage(std::move(sides.left),seam.leftLevel,seam.leftWater);
}

void GuideAvoidance::Project(const FixedSpace& fixture)
{
    for (const auto& part : fixture.landings.Parts())
        Passage(OutlineCellRegion(part.footprint,true),part.datum);
    for (const auto& part : fixture.overhead.Parts())
        Overhang(OutlineCellRegion(part.footprint,true),part.datum);
}

RimSides GuideAvoidance::Tier(int top) const
{
    RimSides tier;
    for (const auto& [z,arcs] : routes_) {
        const bool above=z>=top;
        // Each intervening contour needs its own edge. On the
        // incident tier the physical outline alone is sufficient.
        const int depth=(above ? z-top : top-4-z)/4;
        AppendRims(above ? tier.right : tier.left,depth
            ? ExpandRegionRims(domain_,CombineRegionRims(arcs,{},RimOperation::Join),depth,false)
            : arcs);
    }
    for (const auto& [z,arcs] : overhangs_) if (top>=z) AppendRims(tier.left,arcs);
    tier.left=CombineRegionRims(tier.left,{},RimOperation::Join);
    tier.right=CombineRegionRims(tier.right,{},RimOperation::Join);
    const auto overlap=CombineRegionRims(tier.left,tier.right,RimOperation::Intersect);
    if (!overlap.empty()) {
        const auto p=overlap.front().Edges().front().high;
        throw std::runtime_error("opposing intervals overlap at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
    }
    return tier;
}

static std::vector<int> TerraceLevels(const TerrainPlan& terrain)
{
    std::vector<int> levels(terrain.regions.size(),terrain.levels.BaseLevel());
    for (std::size_t i=1; i<levels.size(); ++i) {
        const auto& r=terrain.regions[i];
        levels[i]=levels[r.parent]+r.heightDifference;
    }
    return levels;
}

void GuideAvoidance::FollowTerraces(TerrainPlan& draft) const
{
    const auto& map=draft.levels;
    auto& regions=draft.regions;
    if (regions.empty()) regions.push_back({0,0,{}});
    auto levels=TerraceLevels(draft);
    int top=std::ranges::max(levels);
    if (!routes_.empty()) top=std::max(top,routes_.rbegin()->first);
    std::vector<std::size_t> absorbed(regions.size());
    for (int z=map.BaseLevel()+4; z<=top; z+=4) {
        auto sides=Tier(z);
        auto outside=MapInterior(map,sides.left);
        // A depression keeps its parent until it joins an exterior cut.
        for (std::size_t i=1; i<regions.size(); ++i) {
            auto& r=regions[i];
            if (absorbed[i] || r.heightDifference>=0 || levels[r.parent]!=z) continue;
            auto rest=CombineRegionRims(r.rims,sides.right,RimOperation::Subtract,false);
            const auto inside=MapInterior(map,rest);
            // A passage wholly inside a depression has not crossed
            // its rim. Only the part that cuts through can fuse it.
            const auto exposed=Difference(outside,inside);
            if (rest.empty() || RegionSpansMeet(inside,exposed)) {
                sides.left=CombineRegionRims(sides.left,rest,RimOperation::Join);
                outside=MapInterior(map,sides.left);
                AbsorbRegionSource(regions,absorbed,r.parent,i);
            } else {
                sides.left=CombineRegionRims(sides.left,rest,RimOperation::Subtract);
                outside=exposed;
                r.rims=std::move(rest);
            }
        }
        RimSet kept;
        for (std::size_t i=1; i<regions.size(); ++i) {
            auto& r=regions[i];
            if (absorbed[i] || r.heightDifference<=0 || levels[i]!=z) continue;
            r.rims=CombineRegionRims(r.rims,sides.left,RimOperation::Subtract);
            AppendRims(kept,r.rims);
        }
        PlateauContacts contacts{map,regions,absorbed};
        const auto added=CombineRegionRims(sides.right,kept,RimOperation::Subtract);
        for (const auto& side : RegionComponents(MapInterior(map,added))) {
            std::size_t parent=0;
            if (z!=map.BaseLevel()+4) {
                const Point anchor{side.front().first,side.front().y};
                for (std::size_t i=1; i<regions.size(); ++i)
                    if (!absorbed[i] && levels[i]==z-4 && Covers(contacts.Inside(i),anchor)) { parent=i; break; }
                if (!parent || !Difference(side,contacts.Inside(parent)).empty())
                    throw std::runtime_error("detached tier above "+std::to_string(z-4));
            }
            auto joins=contacts.Joins(parent,4,side);
            if (joins.empty()) {
                regions.push_back({parent,4,OutlineRegionSpans(side,true)});
                levels.push_back(z);
                absorbed.push_back(0);
            } else {
                if (!MergePlateaus(map,regions,absorbed,joins,side,0,std::numeric_limits<int>::max(),false))
                    throw std::runtime_error("failed curve union at ("+std::to_string(side.front().first)+","+
                        std::to_string(side.front().y)+")");
                contacts.interiors.erase(joins.front());
            }
        }
    }
    const auto index=CompactRegions(regions,absorbed);
    for (auto& island : draft.water.islands) island.relief=index.at(island.relief);
}

void GuideAvoidance::FollowShores(TerrainPlan& draft,const std::vector<RimSet>& prior) const
{
    auto& [map,regions,relief,water,wet,relays,source]=draft;
    const auto levels=TerraceLevels(draft);
    std::map<int,RimSet> terraces;
    for (std::size_t i=1; i<regions.size(); ++i)
        AppendRims(terraces[std::max(levels[i],levels[regions[i].parent])],regions[i].rims);
    std::vector<RimSet> original;
    if (const auto occupied=channels_.find(0); occupied!=channels_.end()) {
        const auto envelope=CombineRegionRims(occupied->second,{},RimOperation::Join);
        std::set<Point> footprint;
        for (auto row : MapInterior(map,envelope))
            for (int x=row.first; x<row.past; ++x) footprint.insert({x,row.y});
        ProjectWaterJoins(map,water,wet,footprint,water.FixtureLocks(map));
    }
    int id=0;
    for (auto& body : water.regions) {
        ++id;
        original.push_back(body.rims);
        // A bank ends at a higher rim. Their common, equally directed
        // interval is a water cliff and has only one visible owner.
        auto banks=body.rims;
        if (const auto it=channels_.find(id); it!=channels_.end())
            banks=CombineRegionRims(banks,it->second,RimOperation::Join,false);
        RimSet outside;
        for (const auto& [owner,arcs] : channels_) if (owner!=id) AppendRims(outside,arcs);
        const auto reserved=CombineRegionRims(outside,{},RimOperation::Join);
        AppendRims(outside,terraces[body.level+4]);
        if (body.level>map.BaseLevel())
            banks=CombineRegionRims(banks,terraces.at(body.level),RimOperation::Intersect,false);
        const auto previous=CombineRegionRims(body.rims,prior.at(id-1),RimOperation::Join);
        body.rims=CombineRegionRims(banks,outside,RimOperation::Subtract,false);
        const auto high=CombineRegionRims(terraces[body.level+4],{},RimOperation::Join);
        CloseBankReturns(map,high,body.rims,{},previous,reserved);
    }
    const auto border=MapRims(map);
    GuideAvoidance newArcs(map);
    for (std::size_t i=0; i<water.regions.size(); ++i) {
        auto& body=water.regions[i];
        if (WaterBodyConnected(map,body)) continue;
        // Only occupied intervals can divide the remaining space. A
        // movable contour can follow the eventual common reach.
        RimSet obstacles;
        for (const auto& [owner,arcs] : channels_) if (owner!=int(i+1)) AppendRims(obstacles,arcs);
        for (std::size_t j=0; j<water.regions.size(); ++j) if (j!=i)
            AppendRims(obstacles,CombineRegionRims(water.regions[j].rims,{},RimOperation::Join));
        const auto free=CombineRegionRims(border,obstacles,RimOperation::Subtract);
        const auto channel=channels_.find(int(i+1));
        const auto contacts=channel==channels_.end() ? Spans{} :
            MapInterior(map,CombineRegionRims(channel->second,{},RimOperation::Join));
        const auto groups=RegionComponents(MapInterior(map,free));
        const auto parts=RegionComponents(MapInterior(map,body.rims));
        // A cut can leave a side lobe on the far side of a complete
        // barrier. Only a lobe without a through passage can retreat.
        const auto removed=Difference(MapInterior(map,original[i]),MapInterior(map,body.rims));
        const auto loose=ChannelReturns(map,body,removed,water.FixtureLocks(map));
        RimSet detached;
        for (const auto& part : parts) {
            if (!Intersection(contacts,part).empty() || !Difference(part,loose).empty()) continue;
            const Point p{part.front().first,part.front().y};
            for (const auto& pool : groups) if (Covers(pool,p)) {
                if (Intersection(pool,contacts).empty() && !contacts.empty())
                    AppendRims(detached,OutlineRegionSpans(part,true));
                break;
            }
        }
        auto candidate=CombineRegionRims(body.rims,detached,RimOperation::Subtract,false);
        if (!ReconnectRims(map,candidate,free,false)) continue;
        auto addition=CombineRegionRims(candidate,body.rims,RimOperation::Subtract);
        if (!addition.empty()) newArcs.Passage(std::move(addition),body.level,int(i+1));
        body.rims=std::move(candidate);
    }
    if (!newArcs.routes_.empty()) newArcs.FollowTerraces(draft);
}

void GuideAvoidance::Apply(TerrainPlan& draft) const
{
    const auto levels=TerraceLevels(draft);
    std::vector<RimSet> prior(draft.water.regions.size());
    for (std::size_t k=0; k<prior.size(); ++k)
        for (std::size_t i=1; i<levels.size(); ++i)
            if (std::max(levels[i],levels[draft.regions[i].parent])==draft.water.regions[k].level+4)
                AppendRims(prior[k],draft.regions[i].rims);
    FollowTerraces(draft);
    FollowShores(draft,prior);
    auto& [map,regions,relief,water,wet,relays,source]=draft;
    RejoinRegionEdits(map,regions,water,{}, {},{});
    RebuildWaterGuides(map,water);
    relief=DescribeRegionLevels(regions,map);
    wet=DescribeWaterOwners(map,water);
}

// Bind all arms using the old directed endpoints, then emit one
// exchange. A changed tangent is not a missing socket.
static void ConnectBankArms(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    std::span<const Contour> original,const JointSources& sources,std::span<const RimEdge> retained)
{
    if (water.junctions.empty()) return;
    using End=std::tuple<Point,BoundaryFamily,int,bool>;
    std::map<End,std::size_t> incident;
    for (std::size_t i=0; i<original.size(); ++i) {
        const auto& arc=original[i];
        if (arc.closed || arc.Edges().empty()) continue;
        for (bool first : {true,false}) {
            const auto p=first ? arc.Edges().front().Start() : arc.Edges().back().End();
            const End end{p,ProfileFor(arc).family,arc.low,first};
            if (!incident.emplace(end,i).second) throw std::logic_error("ambiguous original boundary end");
        }
    }
    auto lines=ReindexPassages(map,original,{},false);
    FootprintAvoidance edit;
    for (std::size_t id=0; id<water.junctions.size(); ++id) {
        const auto& joint=water.junctions[id];
        std::size_t number=0;
        for (const auto& socket : joint.shape->sockets) {
            const auto port=At(socket.port,joint.origin);
            const auto tip=ApproachEdge(port,1);
            const bool first=PortAtEdge(tip,true)==Across(port);
            // Existing seams already expose a vertex but the ordinary
            // arm need not yet face the socket. Align it in this exchange.
            const auto source=sources.find(id);
            const auto point=source==sources.end() ? (first ? tip.Start() : tip.End()) :
                source->second.vertices.at(number);
            const End key{point,socket.family,joint.datum+socket.level,first};
            const auto match=incident.find(key);
            if (match==incident.end()) throw std::runtime_error("no incident boundary at ("+
                std::to_string(point.x)+","+std::to_string(point.y)+") family "+std::to_string(int(socket.family))+
                " entering "+std::to_string(first));
            const auto i=match->second;
            incident.erase(match);
            lines.at({CurveId::Boundary,i}).links.push_back(
                {{FixtureId::Junction,id},number++,TerminalConnection(i,original[i],port,first)});
            if (source==sources.end()) continue;
            const auto& origin=source->second;
            const int basin=int(original[i].waterRegion);
            if (origin.basin && basin && origin.basin!=basin)
                throw std::runtime_error("terminal faces another boundary owner");
            auto& exchange=edit.seams[i];
            const auto collect=[&](std::span<const FixedSeam> seams,std::vector<RimEdge>& edges) {
                for (const auto& seam : seams) {
                    const auto e=seam.edge;
                    if (basin && seam.rightWater==basin) edges.push_back({e.Low(),e.outward^2});
                    if (seam.leftWater==basin && (seam.rightWater ||
                        seam.rightLevel-seam.leftLevel==original[i].heightStep)) edges.push_back(e);
                    if (!basin && seam.leftWater && seam.rightWater &&
                        seam.rightLevel-seam.leftLevel==original[i].heightStep) edges.push_back(e);
                }
            };
            collect(origin.seams,exchange.before);
            collect(joint.seams,exchange.after);
        }
    }
    map.fixtures.Connect(std::move(lines));
    std::vector<Contour> connected(original.begin(),original.end());
    if (const auto conflict=ReconnectTerminals(map,connected,retained))
        throw std::runtime_error(conflict.Describe());
    RejoinRegionEdits(map,regions,water,original,connected,edit);
    for (const auto& body : water.regions)
        if (!WaterBodyConnected(map,body)) throw std::runtime_error("terminal edit cuts channel");
}

static std::vector<Contour> PublishBoundaryLinks(HeightField& map,WaterPlan& water,
    const std::vector<RegionGuide>& regions,std::span<const Contour> sourceBanks)
{
    auto relief=BindRegionGuides(map,water,DescribeRegionLevels(regions,map),sourceBanks);
    auto lines=ReindexPassages(map,relief,water.shores,true);
    for (std::size_t id=0; id<water.junctions.size(); ++id) {
        std::size_t port=0;
        for (const auto& c : water.junctions[id].bindings)
            lines.at({CurveId::Boundary,c.contour}).links.push_back({{FixtureId::Junction,id},port++,c});
    }
    map.fixtures.Connect(std::move(lines));
    return relief;
}

std::vector<Contour> ProjectBankContacts(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    const CliffRules& rules,const FixedSpace& required,std::span<const RimEdge> retained,
    std::span<const Contour> sourceBanks)
{
    std::set<std::size_t> conflicts;
    TransitionConflict(water,required,&conflicts);
    if (conflicts.empty()) return ReliefArcs(DescribeRegionLevels(regions,map),water);

    auto draft=map;
    auto proposal=water;
    auto owners=regions;
    auto original=ReliefArcs(DescribeRegionLevels(regions,draft),water);
    original.insert(original.end(),water.shores.begin(),water.shores.end());
    std::vector<RimEdge> anchors(retained.begin(),retained.end());
    for (const auto& c : original) for (auto e : c.Edges()) for (auto p : {e.high,e.Low()}) {
        if (!water.anchors.contains(p)) continue;
        anchors.push_back(e);
        break;
    }
    // A previous junction has a different original vertex for each
    // arm. Keep those incidences even when all three tangents change.
    JointSources sources;
    const FixedSpaceProjection claims(required);
    std::set<const BoundaryJunction*> pending;
    for (auto id : conflicts) pending.insert(&proposal.junctions.at(id));
    for (auto id : conflicts) {
        auto& joint=proposal.junctions.at(id);
        pending.erase(&joint);
        if (!MovableContact(joint,rules)) throw std::runtime_error("fixed water structure blocks contact");
        auto& origin=sources[id];
        origin.seams=joint.seams;
        Point tangent{};
        std::optional<int> stop;
        for (const auto& socket : joint.shape->sockets) {
            const auto port=At(socket.port,joint.origin);
            auto tip=ApproachEdge(port,1);
            origin.vertices.push_back(PortAtEdge(tip,true)==Across(port) ? tip.Start() : tip.End());
            if (socket.family!=BoundaryFamily::WaterCliff) continue;
            tangent=Direction[port.facing];
            for (int n=1; water.sharedEdges.contains(tip); ++n,tip.high=tip.high+tangent) {
                if (std::ranges::find(anchors,tip)==anchors.end()) continue;
                stop=n;
                break;
            }
        }
        const auto point=joint.origin+joint.shape->vertex;
        const auto space=joint.Space();
        auto positions=ContactPositions(draft,joint,proposal.junctions,required,claims,tangent,stop,space,pending);
        std::erase_if(positions,[&](Point target) {
            const auto delta=target-point;
            return std::ranges::any_of(anchors,[&](auto e) {
                return space.body.contains(e.high-delta) || space.body.contains(e.Low()-delta);
            });
        });
        if (positions.empty()) throw std::runtime_error(SpaceConflict{point,"occupied bank fixture"}.Describe());
        const auto delta=*std::ranges::min_element(positions,{},[&](Point target) {
            const auto d=target-point;
            return d.x*d.x+d.y*d.y;
        })-point;
        joint.origin=joint.origin+delta;
        for (auto& seam : joint.seams) seam.edge.high=seam.edge.high+delta;
    }
    proposal.DeclareContacts(draft,rules);
    ConnectBankArms(draft,proposal,owners,original,sources,anchors);
    RebuildWaterGuides(draft,proposal);
    if (auto p=TransitionConflict(proposal,required))
        throw std::runtime_error(SpaceConflict{*p,"relocated bank fixture still occupied"}.Describe());
    auto arcs=PublishBoundaryLinks(draft,proposal,owners,sourceBanks);
    map=std::move(draft);
    water=std::move(proposal);
    regions=std::move(owners);
    return arcs;
}

static std::vector<Contour> AttachBankContacts(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    const CliffRules& rules,const FixedSpace& required,std::span<const RimEdge> retained,
    std::span<const Contour> sourceBanks)
{
    if (!water.openContacts) throw std::logic_error("bank contacts already closed");
    RebuildWaterGuides(map,water);
    auto original=ReliefArcs(DescribeRegionLevels(regions,map),water);
    original.insert(original.end(),water.shores.begin(),water.shores.end());
    JointSources sources;
    const auto assigned=FixedSeamEdges(water.junctions);
    BindDrops(map,water,rules,[&](int){return required;},sources,retained);
    water.DeclareContacts(map,rules);
    const FixedSpaceProjection claims(required);
    // Water and land may have fused or split since the first survey.
    // Resolve ownership directly on the two closed sets of rings.
    const auto owners=SharedBankOwners(water);
    EdgeSet shared;
    for (std::size_t id=1; id<regions.size(); ++id) {
        const auto first=water.junctions.size();
        for (const auto& rim : regions[id].rims) {
            const auto& edges=rim.Edges();
            std::map<Point,int> ends;
            std::set<Point> clipped;
            for (std::size_t i=0; i<edges.size(); ++i) {
                const auto a=owners.find(edges[(i+edges.size()-1)%edges.size()]),b=owners.find(edges[i]);
                if (b!=owners.end()) shared.insert(edges[i]);
                if ((a!=owners.end())!=(b!=owners.end())) {
                    ends.emplace(edges[i].Start(),(a!=owners.end() ? a : b)->second);
                    const auto prior=i ? edges[i-1] : edges.back();
                    if (!edges[i].InMap(map) || !prior.InMap(map) || assigned.contains(prior) || assigned.contains(edges[i]))
                        clipped.insert(edges[i].Start());
                }
            }
            if (ends.empty()) continue;
            std::string reason;
            // The shore is the third incident tangent, including when
            // a support has absorbed the original dry return.
            std::vector<Contour> joined;
            std::set<int> basinIds;
            for (const auto& [p,owner] : ends) basinIds.insert(owner);
            const auto& single=water.regions.at(*basinIds.begin()-1).rims;
            if (basinIds.size()>1) for (auto owner : basinIds) {
                const auto& bank=water.regions.at(owner-1).rims;
                joined.insert(joined.end(),bank.begin(),bank.end());
            }
            const auto turns=ContactVertices({rim},water.sharedEdges,joined.empty() ? single : joined,&reason);
            if (turns.size()!=ends.size()) {
                const auto p=ends.begin()->first;
                throw std::runtime_error("cannot bind bank at ("+std::to_string(p.x)+","+std::to_string(p.y)+") "+reason);
            }
            for (const auto& turn : turns) {
                // Off-map closing edges are not incident arms. A clipped
                // curve may simply end at the map perimeter.
                if (clipped.contains(turn.vertex)) continue;
                const auto owner=ends.at(turn.vertex);
                const auto& shape=turn.Shape(rules);
                const auto datum=water.regions[owner-1].level;
                const auto joint=ConnectVertex(turn,shape,owner,datum);
                const auto along=Direction[(shape.direction+1)%4];
                const auto positions=ContactPositions(map,joint,water.junctions,required,claims,along,{},joint.Space(),{});
                if (positions.empty()) throw std::runtime_error("no available frame at ("+
                    std::to_string(turn.vertex.x)+","+std::to_string(turn.vertex.y)+")");
                const auto nearest=std::ranges::min_element(positions,{},[&](Point p) {
                    const auto d=p-turn.vertex;
                    return d.x*d.x+d.y*d.y;
                });
                auto placed=turn;
                placed.vertex=*nearest;
                auto candidate=ConnectVertex(placed,shape,owner,datum);
                auto space=candidate.Space();
                if (auto why=required.Conflict(space)) throw std::runtime_error(why.Describe());
                map.fixtures.Set({FixtureId::Junction,water.junctions.size()},std::move(space));
                sources.emplace(water.junctions.size(),JointSource{
                    std::vector<Point>(shape.sockets.size(),turn.vertex),{},owner});
                water.junctions.push_back(std::move(candidate));
            }
        }
        for (auto& island : water.islands) if (island.relief==id) {
            island.firstJunction=first;
            island.junctions=water.junctions.size()-first;
        }
    }
    if (shared!=water.sharedEdges) throw std::runtime_error("bank contact lost its opposite owner");
    ConnectBankArms(map,water,regions,original,sources,retained);
    water.openContacts=false;
    RebuildWaterGuides(map,water);
    water.pendingBankReach.clear();
    return PublishBoundaryLinks(map,water,regions,sourceBanks);
}

std::vector<Contour> BindBankContacts(HeightField& map,WaterPlan& water,std::vector<RegionGuide>& regions,
    const CliffRules& rules,const FixedSpace& required,std::span<const RimEdge> retained,
    std::span<const Contour> sourceBanks)
{
    // Expose the revised rims, fixtures and both directions of the
    // endpoint index together, only after all three arms are attached.
    auto draft=map;
    auto proposal=water;
    auto owners=regions;
    auto relief=AttachBankContacts(draft,proposal,owners,rules,required,retained,sourceBanks);
    map=std::move(draft);
    water=std::move(proposal);
    regions=std::move(owners);
    return relief;
}

namespace
{
// A single ring needs neither the inland plateau's ramp frontage nor a
// separate dry landing. Mixed islands still need room on both sides.
constexpr int MinimumIslandArea=80;

// A maximal inscribed square on the interval geometry gives a conservative
// placement envelope. Only the preceding scan line is needed. Neither
// surface heights nor a wet/dry tile image are produced here.
struct BasinSeat {
    Point center{};
    int span=0;
};

BasinSeat SurveyBasin(const MapDomain& map,const Spans& spans,std::uint32_t seed,
    std::span<const RegionSpan> core={})
{
    BasinSeat best;
    std::uint32_t rank=0;
    std::vector<int> previous(map.Extent()+1),line(previous.size());
    auto row=spans.begin();
    for (int y=0; y<map.Extent(); ++y) {
        std::ranges::fill(line,0);
        for (; row!=spans.end() && row->y==y; ++row) for (int x=row->first; x<row->past; ++x) {
            const int span=line[x+1]=1+std::min({previous[x],previous[x+1],line[x]});
            if (span<best.span) continue;
            if (std::ranges::any_of(core,[&](auto r) {
                return r.first<x+1-span || r.past>x+1 || r.y<y+1-span || r.y>y;
            })) continue;
            const auto score=CoordinateHash(x,y,seed);
            if (span==best.span && score<=rank) continue;
            rank=score;
            best={{x+1-span/2,y+1-span/2},span};
        }
        std::swap(line,previous);
    }
    return best;
}

// Cut the upper footprint at a low shore. A broad headland also has room
// for two separate coves. The crossings are found from the resulting
// polygons, not prescribed as ports on particular tiles.
Spans ClipIslandCoves(const Spans& island,Point at,int width,int height,std::uint32_t rank)
{
    if (island.empty()) return {};
    const int x=at.x+static_cast<int>((rank>>8)%7)-3;
    const int y=at.y+static_cast<int>((rank>>16)%7)-3;
    const bool separate=std::min(width,height)>=4*ContactSpacing && (rank&1);
    const int reach=ContactSpacing+2;
    const auto side=std::min(width,height)>=3*ContactSpacing ? rank%3 : 0;
    const int endX=at.x+(separate ? 0 : reach/2),endY=at.y+(separate ? 0 : reach/2);
    const int right=std::ranges::max(island,{},&RegionSpan::past).past,bottom=island.back().y+1;
    RimSet coves;
    const auto box=[&](int left,int top,int past,int end) {
        if (left>=past || top>=end) return;
        Spans rows;
        for (int j=top; j<end; ++j) rows.push_back({j,left,past});
        AppendRims(coves,OutlineRegionSpans(rows,true));
    };
    if (!separate && !side) box(x,y,right,bottom);
    else {
        if (separate || side==1) box(x+CliffPortApproach,endY-reach,right,endY);
        if (separate || side==2) box(endX-reach,y+CliffPortApproach,endX,bottom);
    }
    const auto rim=CombineRegionRims(OutlineRegionSpans(island,true),coves,RimOperation::Subtract);
    return RegionInterior(rim,bottom);
}

}

static std::optional<std::size_t> SupportingRegion(const HeightField& map,std::span<const RegionGuide> regions,
    const Spans& footprint,int datum)
{
    if (datum==map.BaseLevel()) return 0;
    std::vector<int> levels(regions.size(),map.BaseLevel());
    for (std::size_t i=1; i<regions.size(); ++i) {
        levels[i]=levels[regions[i].parent]+regions[i].heightDifference;
        if (levels[i]==datum && Difference(footprint,RegionInterior(regions[i].rims,map.Extent())).empty())
            return i;
    }
    return {};
}

const char* AddIsland(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& relief,std::vector<Contour>& originalBanks,std::size_t id,
    Spans island,Spans high,int budget,int raisedBudget)
{
    const auto& body=water.regions[id];
    const auto basin=RegionInterior(body.rims,map.Extent());
    const auto single=[](const auto& rings) { return rings.size()==1 && rings.front().closed && !rings.front().Edges().empty(); };
    auto outside=OutlineRegionSpans(island,true);
    if (!single(outside) || !Difference(island,basin).empty()) return "outline";
    auto heights=OutlineRegionSpans(high,true);
    if (!high.empty() && !single(heights)) return "high-outline";
    auto common=SharedRim(heights,outside);
    auto proposal=water;
    const auto first=proposal.junctions.size();
    const bool mixed=!common.empty() && common.size()!=outside.front().Edges().size();
    const int area=RegionArea(map,island), raised=RegionArea(map,high);
    if (!area) return "empty island";
    if (water.enforceDesignTargets && (area<MinimumIslandArea || area>budget || raised>raisedBudget
        || (raised && raised!=area && raised<MinimumMainPlateauArea))) return "area";
    if (mixed) {
        const auto low=Difference(island,high);
        const auto lobes=OutlineRegionSpans(low,true);
        if (lobes.empty()) return "missing-lowland";
        for (const auto& rim : lobes)
            if (!rim.closed || (water.enforceDesignTargets &&
                RegionArea(map,RegionInterior({rim},map.Extent()))<MinimumMainPlateauArea)) return "lowland-area";
    }
    const auto parent=SupportingRegion(map,relief,island,body.level);
    if (!parent) return "support";
    auto& rim=outside.front();
    // A detached ring needs water on the other side of every edge.
    // Opposing dry edges cancel in an area count but not in a curve.
    for (const auto& edge : rim.Edges())
        if (map.Contains(edge.Low()) && !Covers(basin,edge.Low())) return "island touches bank";
    rim.low=body.level;
    rim.waterRegion=id+1;
    rim.heightStep=0;
    // A site reaching the perimeter is a bay in the water owner,
    // not a second ring with the opposite hidden closure. Take the
    // directed difference once. The site's own source stays intact.
    if (std::ranges::any_of(rim.Edges(),[&](RimEdge e){return !map.Contains(e.Low());})) {
        auto rings=CombineRegionRims(body.rims,outside,RimOperation::Subtract,false);
        if (rings.empty()) return "open bank at map edge";
        proposal.regions[id].rims=std::move(rings);
        std::erase_if(common,[&](RimEdge e){return !map.Contains(e.Low());});
    } else proposal.regions[id].rims.push_back(rim);
    if (!WaterBodyConnected(map,proposal.regions[id])) return "water connectivity";
    proposal.sharedEdges.insert(common.begin(),common.end());
    if (mixed) proposal.openContacts=true;
    RebuildWaterGuides(map,proposal);
    if (water.area-proposal.area!=area) return "balance";
    // Only the appended ring belongs to this proposal. Clip its arms
    // exactly as in RebuildWaterGuides. Existing shores keep their own
    // source contracts and still participate in final guide validation.
    const auto arms=proposal.GuideArcs(ClipContourToMap(map,rim,id+1));
    for (const auto& arc : arms)
        if (water.enforceDesignTargets && (!MeasureMacroReaches(arc).empty() ||
            (!arc.closed && arc.Edges().size()<10))) return "shore-reach";
    if (mixed) {
        heights.front().low=body.level;
        const auto arcs=ReliefArcs(heights,proposal);
        if (arcs.empty() || (water.enforceDesignTargets &&
            std::ranges::any_of(arcs,[](const auto& c) { return c.Edges().size()<10; }))) return "dry-reach";
    }
    proposal.islands.push_back({id+1,raised ? relief.size() : 0,originalBanks.size(),first,
        proposal.junctions.size()-first,body.level,area,raised,rim});
    if (mixed && !water.openContacts) {
        auto draft=map;
        auto banks=originalBanks;
        banks.push_back(rim);
        auto owners=relief;
        owners.push_back({*parent,4,std::move(heights)});
        try { BindBankContacts(draft,proposal,owners,rules,{}, {},banks); }
        catch (const std::runtime_error&) { return "island socket connection"; }
        relief=std::move(owners);
    } else if (raised) relief.push_back({*parent,4,std::move(heights)});
    originalBanks.push_back(rim);
    water=std::move(proposal);
    return nullptr;
}

bool IslandSpace::Contains(Point p) const { return Covers(room,p); }

// Keep the actual low cell of every existing wall. A proposal using
// that cell must join the bank instead of appending a separate ring.
void IslandSpace::KeepBankFaces(const MapDomain& map,const WaterBody& body)
{
    std::set<Point> faces;
    for (const auto& rim : body.rims) for (auto e : rim.Edges())
        if (map.Contains(e.high)) faces.insert(e.Low());
    room=Difference(room,FixedSpaceProjection::Rows(faces));
}

// When a complete natural window fits, center growth in the available
// room, keeping the path anchors. Otherwise leave the offer free to join
// a bank through the same contact planner as a mixed plateau.
void IslandSpace::FitWindow(const MapDomain& map,std::span<const RegionSpan> core,
    Point& low,Point& high,std::uint32_t seed) const
{
    if (room.empty()) return;
    Spans window;
    for (int y=low.y; y<high.y; ++y) window.push_back({y,low.x,high.x});
    if (Difference(window,room).empty()) return;
    const auto seat=SurveyBasin(map,room,seed,core);
    if (!seat.span) return;
    const int size=std::max(12,seat.span);
    const Point extent{std::min(high.x-low.x,size),std::min(high.y-low.y,size)};
    const auto fit=[&](int start,int width,int center) {
        const int edge=center-(seat.span+1)/2;
        // For a smaller basin keep it inside the envelope. Shoreline
        // contacts remain eligible outside the inscribed square.
        const int other=edge+seat.span-width;
        return std::clamp(start,std::min(edge,other),std::max(edge,other));
    };
    low={fit(low.x,extent.x,seat.center.x),fit(low.y,extent.y,seat.center.y)};
    high=low+extent;
}

static int WaterAllowance(const WaterPlan& water)
{
    const int reserve=water.target/(water.layout==WaterLayout::Inland ? 20 : 32);
    return water.area-water.target+reserve;
}

IslandSpace IslandRoom(const HeightField& map,const WaterPlan& water,std::size_t id,IslandRange range,
    const std::set<RimEdge>& retained)
{
    const auto& body=water.regions[id];
    const bool sea=range==IslandRange::LakesAndSea && body.kind==WaterKind::Coast;
    auto spans=RegionInterior(body.rims,map.Extent());
    if (range!=IslandRange::ConnectedWater && body.kind!=WaterKind::Lake &&
        !(sea && body.seaBasins.empty() && body.course.empty())) {
        auto basins=sea ? CombineRegionRims(body.lakeBasins,body.seaBasins,RimOperation::Join) : body.lakeBasins;
        if (basins.empty()) return {};
        spans=MapInterior(map,CombineRegionRims(body.rims,basins,RimOperation::Intersect));
    }
    std::set<Point> excluded;
    // An independent island cannot claim the water face of an existing
    // shared cliff. A plateau that needs that face belongs to bank union.
    for (const auto& edge : retained) {
        const auto p=edge.Low();
        excluded.insert(p);
    }
    const auto protect=[&](const auto& course) {
        for (const auto p : course) {
            if (range!=IslandRange::Lakes && p!=course.front() && p!=course.back()) continue;
            if (body.EndsInBasin(p) || (range==IslandRange::ConnectedWater && !body.HoldsEndpoint(map,p))) continue;
            excluded.insert(p);
        }
    };
    protect(body.course);
    for (const auto& path : body.tributaries) protect(path);
    for (const auto& path : body.joinedRivers) protect(path);
    for (const auto& j : water.junctions) for (const auto& frame : j.shape->frames) {
        const auto p=j.origin+frame.offset;
        excluded.insert(p);
    }
    auto room=Difference(spans,FixedSpaceProjection::Rows(excluded));
    const auto hostArea=RegionArea(map,room);
    int used=0;
    for (const auto& island : water.islands) if (island.host==id+1) used+=island.area;
    const int budget=std::min((hostArea+used)/8-used,WaterAllowance(water));
    return {std::move(room),budget};
}

// Project mandatory faces onto a bank within the growth window or
// the declared lower approach. Keep the bank's own elevation. Where
// that is a shared cliff it must already lie within the proposed high.
struct BankContact {
    Spans base;
    bool raised=false;
};

static BankContact BankReturn(const HeightField& map,const WaterPlan& water,const Spans& required,
    PlateauWindow window,int datum,const Spans& proposal,std::size_t owner=0)
{
    int distance=std::numeric_limits<int>::max();
    Point from{},to{};
    BankContact contact;
    for (const auto& shore : water.shores) for (auto edge : shore.Edges()) {
        const auto p=edge.high;
        if (!map.Contains(p) || shore.low!=datum || (owner && shore.waterRegion!=owner)) continue;
        const bool wall=water.sharedEdges.contains(edge);
        if (map.Level(p)!=datum+(wall ? 4 : 0)) continue;
        const bool outside=p.x<window.low.x || p.y<window.low.y || p.x>=window.high.x || p.y>=window.high.y;
        // A mandatory plateau can reach another terrace in its own
        // growth window. Its lower rows and all earlier walls stay free.
        const bool editable=water.openContacts && window.requiredContact && window.fixtures;
        if (wall && !editable && !Covers(proposal,p)) continue;
        if (std::ranges::find(window.retained,edge)!=window.retained.end()) continue;
        for (auto row : required) {
            const Point q{std::clamp(p.x,row.first,row.past-1),row.y};
            const int gap=std::abs(p.x-q.x)+std::abs(p.y-q.y);
            if (gap>distance || (gap==distance && (!editable || !wall || contact.raised))) continue;
            if (outside && (wall || (gap>1 && !Covers(window.lowerAccess,p)))) continue;
            // This strip is raised only when joining an upper wall.
            // A dry return may pass under the deck and through its
            // own low frames. The bank edit retains all earlier seams.
            if (wall) {
                bool inside=true;
                for (int y=std::min(p.y,q.y); y<=std::max(p.y,q.y); ++y)
                    for (int x=std::min(p.x,q.x); x<=std::max(p.x,q.x); ++x) {
                        const Point at{x,y};
                        if (Covers(proposal,at)) continue;
                        if (!editable) { if (at!=p) inside=false; continue; }
                        if (window.fixtures->body.contains(at) || window.fixtures->sockets.contains(at) ||
                            std::ranges::any_of(window.retained,[&](auto e) {return at==e.Low();})) inside=false;
                    }
                if (!inside) continue;
            }
            contact.raised=wall;
            distance=gap;
            from=p;
            to=q;
        }
    }
    if (distance!=std::numeric_limits<int>::max())
        for (int y=std::min(from.y,to.y); y<=std::max(from.y,to.y); ++y)
            contact.base.push_back({y,std::min(from.x,to.x),std::max(from.x,to.x)+1});
    return contact;
}

// Keep the independent dry part of the same proposal when a pair of
// transitions does not fit. A land cliff owns the high and low cells
// of each of its edges. Only its mandatory faces can displace a bank.
Spans DryBankReturn(const HeightField& map,const WaterPlan& water,const Spans& required,std::size_t owner)
{
    const auto& body=water.regions.at(owner-1);
    const PlateauWindow window{{},{map.Extent(),map.Extent()}};
    return BankReturn(map,water,required,window,body.level,{},owner).base;
}

// The return is the exposed outline of a proposal, its actual seat
// and the approach arms of its sockets. No side is painted in advance.
struct BankReturnSpace {
    std::set<Point> outline,seat,arms;

    void IncludeArms(const MapDomain& map,const FixedSpace* fixtures) {
        if (fixtures) for (const auto& [p,z] : fixtures->approaches.Cells())
            if (map.Contains(p) && !seat.contains(p)) arms.insert(p);
    }
};

struct BoundArms {
    CurveFootprints faces,objects;
};
enum class BankRoot { Flat, Raised, Contact };

static BoundArms BindReturnFaces(const HeightField& map,const WaterPlan& water,const CurveRegionValues& owners,
    const Spans& high,const Spans& base,const BankReturnSpace& space,BankRoot kind)
{
    // A return rooted on one bank can sweep right through a narrow
    // channel. Carry its original arc so the public editor can displace
    // the opposite bank as well.
    std::map<int,std::set<std::size_t>> sources;
    std::map<std::size_t,std::vector<RimEdge>> roots;
    for (std::size_t i=0; i<water.shores.size(); ++i) {
        const auto& shore=water.shores[i];
        if (kind!=BankRoot::Contact && bool(shore.heightStep)!=(kind==BankRoot::Raised)) continue;
        for (auto e : shore.Edges()) if (Covers(high,e.high) || Covers(base,e.high)) {
            if (kind==BankRoot::Contact && !space.outline.contains(e.Low())) continue;
            roots[i].push_back(e);
            sources[int(shore.waterRegion)].insert(i);
        } else if (space.seat.contains(e.high) || space.arms.contains(e.high)) {
            // Keep the existing face under the seat as a local root.
            // The seat alone cannot select a different bank.
            roots[i].push_back(e);
        }
    }
    // When a footprint reaches both banks, keep the larger dry
    // attachment. Its original bank advances across the channel and
    // the opposite bank yields through the same paired-face sweep.
    for (auto& [owner,arcs] : sources) if (arcs.size()>1) {
        const auto dry=Difference(high,RegionInterior(water.regions.at(owner-1).rims,map.Extent()));
        const auto attachment=[&](std::size_t id) {
            Spans strip;
            for (const auto& edge : roots.at(id)) if (Covers(dry,edge.high))
                strip.push_back({edge.high.y,edge.high.x,edge.high.x+1});
            const auto part=AttachedHigh(map,dry,UnionRegionSpans(std::move(strip)));
            // Equal attachments keep the same original edge even when
            // the input contours arrive in a different order.
            return std::pair{RegionArea(map,part),std::ranges::min(roots.at(id))};
        };
        // If the proposal already connects several existing rims on
        // the same side, the whole patch can unite them. A single
        // incoming arm would incorrectly displace its own far end.
        std::set<std::size_t> attached;
        for (auto id : arcs)
            if (std::ranges::any_of(roots.at(id),[&](RimEdge e) {
                return Covers(high,e.high) && Covers(high,e.Low());
            })) attached.insert(id);
        if (attached.size()>1) {
            const auto& body=water.regions.at(owner-1);
            const auto rest=CombineRegionRims(body.rims,OutlineRegionSpans(high,true),RimOperation::Subtract,false);
            if (!ConnectedInLocalSize(map,rest,body.level)) attached.clear();
        }
        if (attached.size()>1) arcs=std::move(attached);
        else {
            const auto primary=*std::ranges::max_element(arcs,{},attachment);
            arcs={primary};
        }
    }
    // Where the proposal rests on one bank and an actual seat
    // rests on another, the required ground belongs to both. Let
    // the common footprint editor join them if the opposite layer
    // remains connected. An arm reaching past a seat is not a root.
    for (const auto& [id,edges] : roots) {
        const auto& rim=water.shores[id];
        const auto owner=sources.find(int(rim.waterRegion));
        if (owner==sources.end() || owner->second.size()!=1 || owner->second.contains(id)) continue;
        if (!rim.closed && !water.shores[*owner->second.begin()].closed) continue;
        if (std::ranges::any_of(edges,[&](RimEdge e) {
            return space.seat.contains(e.high);
        })) owner->second.insert(id);
    }
    BoundArms bound;
    // An entire contact patch belongs to one incoming arm. If two
    // arms of the same region already support it, either may yield.
    const auto attach=[&](std::set<Point> remaining,bool flat,bool arm) {
        while (!remaining.empty()) {
            auto strip=TakeFootprintComponent(remaining);
            std::set<std::size_t> arcs;
            std::set<int> basins;
            const auto collect=[&](Point p) {
                const auto owner=owners[map.Index(p)];
                if (!owner) return;
                basins.insert(owner);
                if (const auto near=sources.find(owner); near!=sources.end())
                    arcs.insert(near->second.begin(),near->second.end());
            };
            for (auto p : strip) {
                if (flat) VisitClearanceVicinity(map,p,collect);
                else collect(p);
            }
            if (arcs.empty() && sources.size()==1 && basins.empty()) arcs=sources.begin()->second;
            std::optional<ArcAnchor> anchor;
            if (arcs.size()==1) {
                const auto id=*arcs.begin();
                const auto root=*std::ranges::min_element(roots.at(id),{},[&](RimEdge edge) {
                    int distance=map.Extent()*2;
                    for (auto p : strip) {
                        const auto d=edge.Low()-p;
                        distance=std::min(distance,std::abs(d.x)+std::abs(d.y));
                    }
                    return std::pair{distance,edge};
                });
                anchor=ArcAnchor{id,BoundaryProfile::RightLayer,ArcAnchor::Arm,root};
            } else if (!arcs.empty()) {
                anchor=ArcAnchor{*arcs.begin(),BoundaryProfile::RightLayer,ArcAnchor::Region};
            } else if (!basins.empty() && kind==BankRoot::Flat) {
                anchor=BankSide(water.shores,*basins.begin(),BoundaryProfile::RightLayer);
            }
            // An arm wholly inland keeps its own contact and cannot
            // pull a shore across an intervening terrace.
            if (arm && std::ranges::none_of(strip,[&](Point p) {
                if (owners[map.Index(p)]) return true;
                return std::ranges::any_of(Direction,[&](Point step) {
                    return map.Contains(p+step) && owners[map.Index(p+step)];
                });
            })) continue;
            if (!anchor && kind==BankRoot::Contact) continue;
            (flat ? bound.objects : bound.faces).push_back({std::move(strip),anchor});
        }
    };
    attach(space.outline,false,false);
    attach(space.seat,true,false);
    attach(space.arms,true,true);
    return bound;
}

// Clip the physical exposure against the current rims. Every result
// belongs to this one intersection query, never to an editable surface.
struct BankOverlap {
    Spans outside;
    std::vector<Spans> contacts;

    BankOverlap(const MapDomain& map,const WaterPlan& water,const std::set<Point>& footprint)
        : outside(FixedSpaceProjection::Rows(footprint))
    {
        for (const auto& body : water.regions) {
            if (outside.empty()) break;
            auto cut=Intersection(outside,RegionInterior(body.rims,map.Extent()));
            if (cut.empty()) continue;
            outside=Difference(outside,cut);
            contacts.push_back(std::move(cut));
        }
    }
};

static BankOverlap SeatOverlap(const MapDomain& map,const WaterPlan& water,const BankReturnSpace& space)
{
    std::set<Point> exposure;
    for (const auto* part : {&space.seat,&space.arms}) for (auto at : *part)
        VisitClearanceVicinity(map,at,[&](Point p){exposure.insert(p);});
    return {map,water,exposure};
}

// Keep the actual candidate contours, including holes. No cell carries
// a proposed water owner or a prescribed ground elevation.
static std::map<int,RimSet> SeparatedWaterCuts(const MapDomain& map,const WaterPlan& water,
    std::span<const RegionSpan> required,const FixedSpace* fixtures=nullptr)
{
    auto solid=OutlineRegionSpans(required,true);
    if (fixtures) {
        std::vector<Point> parts(fixtures->body.begin(),fixtures->body.end());
        for (const auto& arm : fixtures->approaches.Parts()) for (auto p : arm.footprint)
            VisitClearanceVicinity(map,p,[&](Point q){parts.push_back(q);});
        solid=CombineRegionRims(solid,OutlineCellRegion(parts,true),RimOperation::Join);
    }
    std::map<int,RimSet> cuts;
    int id=0;
    for (const auto& body : water.regions) {
        ++id;
        if (CombineRegionRims(body.rims,solid,RimOperation::Intersect).empty()) continue;
        auto rest=CombineRegionRims(body.rims,solid,RimOperation::Subtract,false);
        if (!ConnectedInLocalSize(map,rest,body.level)) cuts.emplace(id,std::move(rest));
    }
    return cuts;
}

bool CutsWaterConnection(const TerrainPlan& plan,std::span<const RegionSpan> required)
{
    return !SeparatedWaterCuts(plan.levels,plan.water,required).empty();
}

// Several fixtures sharing one dry return can jointly seal an inlet
// even when each individual socket fits. Project only their mandatory
// ground, before placing the interval or growing an optional outline.
bool KeepsInletsConnected(const HeightField& map,const WaterPlan& water,const CurveRegionValues& wet,
    std::span<const RegionSpan> required,const FixedSpace& fixtures)
{
    for (auto& [id,rest] : SeparatedWaterCuts(map,water,required,&fixtures)) {
        const auto& body=water.regions.at(id-1);
        const auto envelope=WithLandings(OutlineRegionSpans(required,true),fixtures);
        const auto high=MapInterior(map,envelope);
        BankReturnSpace space;
        for (auto row : high) for (int x=row.first; x<row.past; ++x) space.outline.insert({x,row.y});
        for (const auto& rim : OutlineRegionSpans(high,true)) for (auto e : rim.Edges())
            if (map.Contains(e.Low())) space.outline.insert(e.Low());
        for (auto p : fixtures.body) if (map.Contains(p) && !Covers(high,p)) space.seat.insert(p);
        space.IncludeArms(map,&fixtures);
        auto roots=SeatOverlap(map,water,space).outside;
        roots.insert(roots.end(),high.begin(),high.end());
        const auto bound=BindReturnFaces(map,water,wet,UnionRegionSpans(std::move(roots)),{},space,BankRoot::Flat);
        RimSet returns;
        for (const auto& arc : DisplacedArcs(map,water.shores,bound.objects,&wet,bound.faces)) {
            if (arc.anchor->side==BoundaryProfile::LeftLayer &&
                water.shores[arc.anchor->curve].waterRegion==std::size_t(id))
                AppendRims(returns,OutlineCellRegion(arc.body,true));
        }
        if (!returns.empty()) {
            const auto outside=CombineRegionRims(envelope,body.rims,RimOperation::Join);
            auto extended=CombineRegionRims(returns,outside,RimOperation::Subtract);
            rest=CombineRegionRims(rest,extended,RimOperation::Join,false);
            if (ConnectedInLocalSize(map,rest,body.level)) continue;
        }
        int parts=0;
        bool detached=false;
        // Keep both open arms eligible for a joint channel shift. Only
        // a new interior wet component requires another location.
        for (const auto& rim : rest) {
            if (IsDiscardableClosedLoop(rim)) continue;
            if (!Covers(RegionInterior({rim},map.Extent()),rim.Edges().front().Low())) continue;
            ++parts;
            detached|=std::ranges::all_of(rim.Edges(),[&](RimEdge e){return map.Contains(e.high);});
            if (parts>1 && detached) return false;
        }
    }
    return true;
}

void BindSeatClearance(const HeightField& map,const WaterPlan& water,const CurveRegionValues& owners,
    const std::set<Point>& exposure,std::size_t offset,
    const std::set<Point>& flat,CurveFootprints& faces)
{
    auto overlap=BankOverlap(map,water,exposure);
    const auto excluded=FixedSpaceProjection::Rows(flat);
    std::vector<Spans> patches;
    for (const auto& cut : overlap.contacts)
        for (auto& part : RegionComponents(Difference(cut,excluded))) patches.push_back(std::move(part));
    if (patches.empty()) return;
    const auto& roots=overlap.outside;
    // Keep each existing attachment on its actual directed edge.
    std::set<Point> incident;
    for (std::size_t i=0; i<water.shores.size(); ++i) for (auto e : water.shores[i].Edges()) {
        if (flat.contains(e.high) || !Covers(roots,e.high) || !incident.insert(e.high).second) continue;
        ContactArea(faces,{offset+i,BoundaryProfile::RightLayer,ArcAnchor::Through,e}).push_back(e.high);
    }
    // Two separated contacts on the same basin must keep independent
    // roots, even when one is on a raised bank.
    for (const auto& part : patches) {
        BankReturnSpace patch;
        for (auto row : part) for (int x=row.first; x<row.past; ++x) patch.outline.insert({x,row.y});
        auto bound=BindReturnFaces(map,water,owners,roots,{},patch,BankRoot::Contact);
        for (auto& arc : bound.faces) {
            arc.anchor->curve+=offset;
            arc.anchor->kind=ArcAnchor::Through;
            faces.push_back(std::move(arc));
        }
    }
}

// A dry seat can move the opposite bank without touching it. Survey
// the same low frames and induced faces as the public clearance edit,
// before a station is fixed. The contours and all locks remain intact.
bool ClearsRetainedBanks(const HeightField& map,const WaterPlan& water,const CurveRegionValues& wet,
    const CliffRules& rules,const FixedTerrainPiece& piece,std::span<const RimEdge> retained,const FixedSpace* fixtures)
{
    if (wet.empty()) return true;
    const auto held=[&](Point p) {
        return std::ranges::any_of(retained,[&](RimEdge e){ return e.high==p || e.Low()==p; });
    };
    BankReturnSpace space;
    for (auto f : piece.frames) if (!f.elevation) space.seat.insert(piece.origin+f.offset);
    space.IncludeArms(map,fixtures);
    const auto seat=SeatOverlap(map,water,space);
    if (seat.contacts.empty()) return true;
    for (const auto& patch : seat.contacts) for (auto edge : retained)
        if (Covers(patch,edge.high) || Covers(patch,edge.Low())) return false;
    const auto bound=BindReturnFaces(map,water,wet,seat.outside,{},space,BankRoot::Flat);
    const auto shifted=DisplacedArcs(map,water.shores,bound.objects,&wet,{});
    // The moving bank may not bisect a separate flat socket approach.
    // Compare its actual swept arc with the whole retained footprint.
    for (const auto& contact : bound.objects) for (auto p : contact.body) space.arms.erase(p);
    while (!space.arms.empty()) {
        const auto arm=TakeFootprintComponent(space.arms);
        for (const auto& arc : shifted) {
            const auto count=std::ranges::count_if(arm,[&](Point p) {
                return std::ranges::find(arc.body,p)!=arc.body.end();
            });
            if (count && std::size_t(count)<arm.size()) return false;
        }
    }
    for (const auto& arc : shifted) {
        if (std::ranges::any_of(arc.body,held)) return false;
        if (arc.anchor->side!=BoundaryProfile::LeftLayer) continue;
        // The far bank can move a provisional joint as a whole, but
        // cannot break a separate inland wall by moving just its foot.
        for (auto p : arc.body) {
            if (map.Level(p)==piece.datum) continue;
            if (std::ranges::none_of(Direction,[&](Point d) {
                const auto q=p+d;
                return map.Contains(q) && !wet[map.Index(q)] && map.Level(q)==piece.datum;
            })) continue;
            const auto joint=water.junctionOwner.find(p);
            if (joint==water.junctionOwner.end() || !MovableContact(water.junctions.at(joint->second),rules)) return false;
            for (auto q : arc.body) if (map.Level(q)!=piece.datum) {
                const auto owner=water.junctionOwner.find(q);
                if (owner==water.junctionOwner.end() || joint->second!=owner->second) return false;
            }
        }
    }
    return true;
}

std::optional<Point> ProjectBankFootprint(HeightField& ground,WaterPlan& water,
    std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed,CurveRegionValues& owners,
    std::span<const CurveFootprint> objects,const std::vector<bool>& locks,std::span<const CurveFootprint> faces)
{
    auto original=water.shores;
    // Bank source indices refer to the leading shore arcs. Include
    // the live relief as well: a held face can move a cliff before
    // it reaches any ordinary shore, or move both owners at once.
    auto relief=ReliefArcs(DescribeRegionLevels(regions,ground),water);
    for (auto& rim : relief) original.push_back(std::move(rim));
    auto arcs=original;
    const auto edit=AvoidObstacles(ground,arcs,objects,locks,&owners,faces,MapEnds(arcs));
    if (!edit.blocked.empty()) return edit.blocked.front();
    RejoinRegionEdits(ground,regions,water,original,arcs,edit,absorbed);
    return {};
}

static Spans SeparatePlateau(const HeightField& map,WaterPlan& water,Spans high,
    const Spans& required,int datum,std::string& reason,PlateauWindow window,BankContact contact,
    const CliffRules& rules,std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed)
{
    const auto proposal=high;
    auto outline=OutlineRegionSpans(proposal,true);
    RimSet shoulders;
    for (const auto& body : water.regions) {
        if (!RegionSpansMeet(proposal,RegionInterior(body.rims,map.Extent()))) continue;
        outline=CombineRegionRims(outline,body.rims,RimOperation::Subtract);
        AppendRims(shoulders,ExpandRegionRims(map,body.rims,1,false));
    }
    high=RegionInterior(outline,map.Extent());
    // A standalone land cliff cannot take the low face of another
    // cliff as its dry apron. If the two low faces coincide, that same
    // water cliff supplies the return. Retain both original high sides.
    std::vector<Point> joint;
    const bool rooted=RegionSpansMeet(high,required);
    for (const auto& e : water.sharedEdges) {
        // A return already attached to a dry bank must not acquire
        // the opposite wall merely because its low face is nearby.
        if (rooted && !Covers(proposal,e.high)) continue;
        if (map.Level(e.high)!=datum+4 || std::ranges::find(window.retained,e)!=window.retained.end()) continue;
        if (!Covers(required,e.Low()) && !Covers(required,e.Low()+Direction[e.outward])) continue;
        joint.insert(joint.end(),{e.high,e.Low()});
    }
    if (!joint.empty()) contact={MapInterior(map,OutlineCellRegion(joint,true)),true};
    const auto& base=contact.base;
    if (contact.raised || !rooted) {
        if (base.empty()) contact=BankReturn(map,water,required,window,datum,proposal);
        if (base.empty()) { reason+="; no bank within proposal"; return {}; }
    }
    const auto dry=contact.raised ? CombineRegionRims(outline,OutlineRegionSpans(base,true),RimOperation::Join) : outline;
    auto fitted=CombineRegionRims(outline,shoulders,RimOperation::Subtract);
    if (contact.raised) fitted=CombineRegionRims(fitted,OutlineRegionSpans(base,true),RimOperation::Join);
    fitted=CombineRegionRims(fitted,OutlineRegionSpans(required,true),RimOperation::Join);
    high=AttachedHigh(map,RegionInterior(fitted,map.Extent()),required);
    auto rims=OutlineRegionSpans(high,true);
    if (rims.empty() || !std::ranges::all_of(rims,&Contour::closed) || !Difference(required,high).empty()) return {};
    if (rims.size()>1) {
        // Preserve a wet interior as an inner boundary of the same high.
        // Only a clipped, originally dry return may be restored. Never
        // bridge an exclusion or join disconnected outer components.
        int outer=0;
        RimSet enclosed;
        for (const auto& rim : rims) {
            if (TwiceDirectedArea(rim.Edges())>0) { ++outer; continue; }
            const auto hole=std::span(&rim,1);
            if (!CombineRegionRims(hole,OutlineRegionSpans(proposal,true),RimOperation::Subtract).empty()) return {};
            if (CombineRegionRims(hole,dry,RimOperation::Subtract).empty()) enclosed.push_back(rim);
        }
        if (outer!=1) return {};
        rims=CombineRegionRims(rims,enclosed,RimOperation::Join);
        high=RegionInterior(rims,map.Extent());
    }

    auto owners=DescribeWaterOwners(map,water);
    // When the anchors already meet an existing water cliff, its
    // shared wall moves as one edge. The subsequent union absorbs the
    // new high part into that very same terrace.
    const bool shared=std::ranges::any_of(water.sharedEdges,[&](RimEdge e) {
        return Covers(high,e.high) && Covers(high,e.Low()) && map.Level(e.high)==datum+4;
    });
    BankReturnSpace space;
    const auto claim=[&](Point p) {
        if (map.Contains(p) && (owners[map.Index(p)] || (!shared && map.Level(p)==datum))) space.outline.insert(p);
    };
    for (auto row : required) for (int x=row.first; x<row.past; ++x) claim({x,row.y});
    for (auto row : base) for (int x=row.first; x<row.past; ++x) claim({x,row.y});
    if (!shared) {
        for (const auto& rim : rims) for (auto e : rim.Edges()) claim(e.Low());
        // A fixed footprint is an object, not a boundary seam. The
        // common editor supplies the two native faces around it.
        for (auto p : window.dryFoot) if (map.Contains(p)) space.seat.insert(p);
        space.IncludeArms(map,window.fixtures);
    }
    if (space.outline.empty() && space.seat.empty() && space.arms.empty()) return high;
    // A return can enclose a small inlet between two adjacent faces.
    // Include only closed remnants at the changed interface, subject to
    // the same lock and connectivity checks as the original request.
    std::vector<Point> sweep;
    for (const auto* part : {&space.outline,&space.seat,&space.arms})
        sweep.insert(sweep.end(),part->begin(),part->end());
    const auto cut=OutlineCellRegion(sweep,true);
    const auto held=MapInterior(map,cut);
    RimSet returns;
    auto pinned=water.FixtureLocks(map);
    pinned.resize(map.Extent()*map.Extent());
    ProtectWaterEndpoints(map,water,pinned);
    for (auto e : window.retained) for (auto p : {e.high,e.Low()})
        if (map.Contains(p)) pinned[map.Index(p)]=true;
    for (const auto& body : water.regions) {
        if (CombineRegionRims(body.rims,cut,RimOperation::Intersect).empty()) continue;
        for (const auto& ring : CombineRegionRims(body.rims,cut,RimOperation::Subtract,false)) {
            if (!IsDiscardableClosedLoop(ring) || TwiceDirectedArea(ring.Edges())>=0) continue;
            const auto inside=RegionInterior({ring},map.Extent());
            if (!RegionSpansMeet(inside,held)) continue;
            auto fragment=ring;
            if (DiscardSmallLoop(map,fragment,pinned,nullptr)) returns.push_back(ring);
        }
    }
    // A detached loop on a shared bank has one new boundary for both
    // owners. Its projection only describes the swept part of the arm.
    if (!returns.empty()) {
        for (auto row : MapInterior(map,returns)) for (int x=row.first; x<row.past; ++x) claim({x,row.y});
        if (shared) {
            rims=CombineRegionRims(rims,returns,RimOperation::Join);
            high=RegionInterior(rims,map.Extent());
        }
    }

    // A separate dry return now has its exact low faces. Relocate
    // tentative junctions before their new positions are locked. The
    // caller publishes both owners only with an accepted proposal.
    auto draft=map;
    const auto bind=[&] {
        return BindReturnFaces(draft,water,owners,high,base,space,shared ? BankRoot::Raised : BankRoot::Flat);
    };
    auto bound=bind();
    if (window.requiredContact && !shared && !water.junctionOwner.empty()) {
        FixedSpace approach;
        approach.body=space.seat;
        approach.clearance=space.outline;
        approach.clearance.insert(space.arms.begin(),space.arms.end());
        for (const auto& arc : DisplacedArcs(map,water.shores,bound.objects,&owners,bound.faces))
            approach.clearance.insert(arc.body.begin(),arc.body.end());
        if (TransitionConflict(water,approach)) {
            ProjectBankContacts(draft,water,regions,rules,approach,window.retained,water.shores);
            DescribeRegionLevels(regions,draft);
            owners=DescribeWaterOwners(draft,water);
            bound=bind();
        }
    }
    auto locks=water.FixtureLocks(map);
    locks.resize(map.Extent()*map.Extent());
    const auto protect=[&](Point p) { if (map.Contains(p)) locks[map.Index(p)]=true; };
    ProtectWaterEndpoints(map,water,locks);
    for (auto edge : window.retained) { protect(edge.high); protect(edge.Low()); }
    // A shared bank has two owners, not two independent locks.
    // Move both rings together while retaining fixed sockets, water
    // endpoints and all previously committed wall faces.
    if (const auto p=ProjectBankFootprint(draft,water,regions,absorbed,owners,bound.objects,locks,bound.faces)) {
        reason+="; blocked shore ("+std::to_string(p->x)+","+std::to_string(p->y)+")";
        return {};
    }
    for (const auto& body : water.regions) {
        auto wet=RegionInterior(body.rims,map.Extent());
        if (!Intersection(high,wet).empty() || !Intersection(base,wet).empty()) {
            reason+="; incomplete shore displacement";
            return {};
        }
        if (!WaterBodyConnected(map,body)) { reason+="; water connectivity"; return {}; }
        for (const auto& rim : rims) for (auto e : rim.Edges())
            if (Covers(wet,e.Low()) && !water.sharedEdges.contains(e)) return {};
    }
    return high;
}

// The same connection operation also joins a divided channel during
// route planning. Only its new arc enters the common footprint editor.
static CurveFootprints OuterContactFaces(const HeightField& map,const WaterPlan& water,const Spans& high)
{
    CurveFootprints faces;
    for (auto& [id,parts] : SeparatedWaterCuts(map,water,high)) {
        const auto& body=water.regions.at(id-1);
        auto pins=water.FixtureLocks(map);
        ProtectWaterEndpoints(map,water,pins);
        RetireCutTips(map,body.rims,parts,high,pins);
        if (ConnectedInLocalSize(map,parts,body.level)) continue;
        const auto side=BankSide(water.shores,id,BoundaryProfile::LeftLayer);
        if (!side) continue;
        auto obstacles=WithLandings(OutlineRegionSpans(high,true),map.fixtures.All());
        for (const auto& other : water.regions) if (&other!=&body)
            AppendRims(obstacles,CombineRegionRims(other.rims,{},RimOperation::Join));
        const auto free=CombineRegionRims(MapRims(map),obstacles,RimOperation::Subtract);
        if (!ReconnectRims(map,parts,free,false)) continue;
        const auto joined=CombineRegionRims(parts,body.rims,RimOperation::Subtract);
        for (const auto& part : RegionComponents(MapInterior(map,joined))) {
            std::vector<Point> contact;
            for (auto row : part) for (int x=row.first; x<row.past; ++x) contact.push_back({x,row.y});
            faces.push_back({std::move(contact),side});
        }
    }
    return faces;
}

std::vector<RegionGuide> IntersectPlateau(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    const Spans& footprint,const Spans& core,int budget,const Spans& required,std::string* reason,const FixedSpace* fixtures)
{
    return IntersectPlateau(water,map,water,rules,footprint,core,budget,required,reason,fixtures);
}

// Apply an anchored plateau to the current region geometry. The contour,
// not the request's center, determines whether and how it meets a bank.
PlateauProposal AddPlateau(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed,std::vector<Contour>& originalBanks,
    Spans footprint,const Spans& required,int datum,int budget,PlateauWindow window)
{
    const auto parent=SupportingRegion(map,regions,footprint,datum);
    if (!parent) return "missing supporting tier";
    const int available=*parent || !water.enforceDesignTargets ? std::numeric_limits<int>::max() : budget;
    const auto next=regions.size();
    bool contact=false;
    BankContact projection;
    for (std::size_t i=0; i<water.regions.size(); ++i) {
        const auto basin=RegionInterior(water.regions[i].rims,map.Extent());
        if (!RegionSpansMeet(footprint,basin)) continue;
        if (Difference(footprint,basin).empty()) {
            auto space=IslandRoom(map,water,i,IslandRange::ConnectedWater,water.sharedEdges);
            space.KeepBankFaces(map,water.regions[i]);
            // A declared low approach can already touch a dry bank,
            // even when the entire raised core is still in the channel.
            const bool attached=!window.lowerAccess.empty() &&
                std::ranges::any_of(window.lowerAccess,[&](RegionSpan row) {
                    for (int x=row.first; x<row.past; ++x) {
                        const Point p{x,row.y};
                        if (map.Contains(p) && !Covers(basin,p)) return true;
                    }
                    return false;
                });
            if (attached || !Difference(footprint,space.room).empty()) {
                // A footprint taking an existing bank face must join
                // that bank instead of declaring an independent island.
                projection=BankReturn(map,water,required,window,datum,footprint);
                if (projection.base.empty()) return "island outside permitted basin";
                if (water.openContacts && projection.raised)
                    FitPlateau(footprint,projection.base,{});
                contact=true;
                continue;
            }
            if (const auto fault=AddIsland(map,water,rules,regions,originalBanks,i,footprint,footprint,std::numeric_limits<int>::max(),available))
                return std::string("island support rejected: ")+fault;
            absorbed.resize(regions.size());
            return RaisedPlateau{next,std::move(footprint)};
        }
        contact=true;
    }
    // IntersectPlateau publishes a new bank on success. Keep that bank
    // private until the corresponding upland union is accepted as well.
    std::optional<WaterPlan> banks;
    std::optional<std::vector<RegionGuide>> projected;
    std::vector<std::size_t> pending;
    if (contact) {
        std::string reason;
        banks.emplace(water);
        if (water.openContacts) {
            auto wet=DescribeWaterOwners(map,water);
            auto outside=OuterContactFaces(map,water,footprint);
            if (!outside.empty()) {
                auto view=map;
                auto locks=water.FixtureLocks(map);
                locks.resize(map.Extent()*map.Extent());
                ProtectWaterEndpoints(map,water,locks);
                for (auto e : window.retained) for (auto p : {e.high,e.Low()}) if (map.Contains(p)) locks[map.Index(p)]=true;
                pending=absorbed;
                if (const auto p=ProjectBankFootprint(view,*banks,projected.emplace(regions),pending,wet,{},locks,outside))
                    return std::string("opposite contact blocked at (")+std::to_string(p->x)+","+std::to_string(p->y)+")";
            }
        }
        PlateauContacts neighbors{map,projected ? *projected : regions,projected ? pending : absorbed};
        Spans joining;
        for (auto id : neighbors.Joins(RegionRoot(neighbors.absorbed,*parent),4,footprint))
            FitPlateau(joining,neighbors.Inside(id),{});
        auto parts=IntersectPlateau(water,map,*banks,rules,footprint,{},available,required,&reason,window.fixtures,window.retained,joining);
        if (parts.empty()) {
            if (!projected) { projected.emplace(regions); pending=absorbed; }
            footprint=SeparatePlateau(map,*banks,std::move(footprint),required,datum,reason,window,std::move(projection),
                rules,*projected,pending);
            if (footprint.empty()) return "no continuous bank contact for support: "+reason;
        } else footprint=RegionInterior(parts.front().rims,map.Extent());
    }
    auto& owners=projected ? *projected : regions;
    auto& merged=projected ? pending : absorbed;
    const auto base=RegionRoot(merged,*parent);
    const auto publish=[&]() {
        if (projected) {
            regions=std::move(*projected);
            absorbed=std::move(pending);
        }
        if (banks) water=std::move(*banks);
    };
    PlateauContacts contacts{map,owners,merged};
    const auto joins=contacts.Joins(base,4,footprint);
    auto added=footprint;
    // An incident arm can have moved as part of this proposal.
    // Account from the original owner in that case.
    for (auto id : joins)
        added=Difference(added,projected ? RegionInterior(regions[id].rims,map.Extent()) : contacts.Inside(id));
    // A depression owns its own negative ring. Extending the outer
    // plateau alone cannot claim a landing inside that ring. Remove
    // only the mandatory area, preserving all remaining components.
    std::map<std::size_t,std::vector<Contour>> returns;
    for (std::size_t i=1; i<owners.size(); ++i) {
        if (merged[i] || owners[i].heightDifference>=0) continue;
        const auto parentId=RegionRoot(merged,owners[i].parent);
        if (std::ranges::find(joins,parentId)==joins.end()) continue;
        const auto inside=RegionInterior(owners[i].rims,map.Extent());
        const auto reclaimed=Intersection(inside,required);
        if (reclaimed.empty()) continue;
        auto rings=CombineRegionRims(owners[i].rims,OutlineRegionSpans(required,true),RimOperation::Subtract,false);
        if (!std::ranges::all_of(rings,&Contour::closed)) return "open inner return";
        returns.emplace(i,std::move(rings));
        added.insert(added.end(),reclaimed.begin(),reclaimed.end());
    }
    if (!returns.empty()) added=UnionRegionSpans(std::move(added));
    // A dry proposal has not changed any owner yet. Measure the union
    // delta, not its enclosing rectangle or its nominal footprint.
    if (RegionArea(map,added)>available) return "raised land budget exceeded";
    if (!joins.empty()) {
        if (!MergePlateaus(map,owners,merged,joins,std::move(footprint),0,available))
            return "cannot merge raised region";
        for (auto& [id,rims] : returns) {
            if (rims.empty()) merged[id]=joins.front();
            owners[id].rims=std::move(rims);
        }
        publish();
        return RaisedPlateau{joins.front(),std::move(added)};
    }
    auto edges=OutlineRegionSpans(footprint,true);
    if (edges.empty()) throw std::runtime_error("open support region");
    owners.push_back({base,4,std::move(edges)});
    merged.resize(owners.size());
    publish();
    return RaisedPlateau{next,std::move(added)};
}

int IslandSpan(int area)
{
    return static_cast<int>(std::sqrt(std::max(0,area)/.74));
}

int CompactIslandArea(int share,std::uint32_t rank)
{
    const int maximum=std::clamp(share,MinimumIslandArea,SmallIslandArea);
    return MinimumIslandArea+static_cast<int>((rank/100)%(maximum-MinimumIslandArea+1));
}

int CompactIslandTarget(int width,int height,int share,int draw)
{
    // Reserve the overhang of the last whole sample, as in free islands.
    const int lastSample=((width+2)/3)*((height+2)/3);
    return std::clamp(draw,MinimumIslandArea,
        std::max(MinimumIslandArea,std::min(share,SmallIslandArea)-lastSample+1));
}

void FitPlateau(std::vector<RegionSpan>& area,std::span<const RegionSpan> required,std::vector<RegionSpan> low)
{
    area=Difference(area,UnionRegionSpans(std::move(low)));
    area.insert(area.end(),required.begin(),required.end());
    area=UnionRegionSpans(std::move(area));
}

bool ShapeIslandGuide(const HeightField& map,std::vector<RegionSpan>& island,Point start,Point end,
    std::uint32_t seed,const std::vector<bool>& locked,const RegionContains& allowed)
{
    // Give the entire noise outline the same macro shaping as a
    // plateau before any material changes or fixed sockets split it.
    auto outer=OutlineRegionSpans(island,true);
    if (outer.size()!=1 || !outer.front().closed) return false;
    if (!MeasureMacroReaches(outer.front()).empty()) {
        auto view=map;
        auto curves=DescribeRegionLevels({{0,0,{}},{0,4,outer}},view);
        if (curves.size()!=1 || !curves.front().closed) return false;
        ContourEditor(view,curves.front(),locked).ShapeMacroGuide(seed,[&](const RimEdge& e) {
            const auto p=e.high;
            return p.x>=start.x && p.y>=start.y && p.x<end.x && p.y<end.y && (!allowed || allowed(p));
        });
        island=RegionInterior(curves,map.Extent());
    }
    return true;
}

void PlanLakeIslands(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& relief,std::vector<Contour>& originalBanks,int density,std::uint32_t seed)
{
    // Stay within the host water allocation and leave room for the normal
    // shoreline projection. Island relief is charged against dry coverage.
    const int total=map.Height()*(2*map.Width()-1);
    int raisedBudget=(total-water.area)*density/100;
    for (std::size_t i=1; i<relief.size(); ++i)
        if (!relief[i].parent) raisedBudget-=RegionArea(map,RegionInterior(relief[i].rims,map.Extent()));
    raisedBudget=std::max(0,raisedBudget);
    for (std::size_t id=0; id<water.regions.size(); ++id) {
        auto [room,budget]=IslandRoom(map,water,id,IslandRange::Lakes);
        if (budget<MinimumIslandArea) continue;
        const auto salt=CoordinateHash(static_cast<int>(id),map.Width(),seed^0x69736c65u);
        const int count=1+static_cast<int>(salt%std::min(3,1+budget/(4*MinimumMainPlateauArea)));
        for (int index=0; index<count && budget>=MinimumIslandArea; ++index) {
            const auto rank=CoordinateHash(index,static_cast<int>(id),salt);
            const auto seat=SurveyBasin(map,room,rank);
            // A pair of native approaches and the local terminal window
            // stay entirely inside this basin, including on a merged river.
            const int available=seat.span-2*(ContactReach+CliffPortApproach);
            const int share=budget/(count-index);
            if (available<12 || share<MinimumIslandArea) break;
            // Draw an area independently of the shape. Small islands use the
            // common noise selector's area target even in a very large lake.
            // The three-by-three minimum noise lattice remains intact.
            const auto size=CoordinateHash(static_cast<int>(id),index,rank^0x73697a65u);
            const bool small=share<=SmallIslandArea || size%100<30;
            const int draw=small ? CompactIslandArea(share,size) : share;
            const int span=std::clamp(IslandSpan(draw),12,available);
            const int skew=static_cast<int>(rank%5)*span/20;
            const int width=std::max(12,span-(rank&8 ? skew : 0)),height=std::max(12,span-(rank&8 ? 0 : skew));
            const auto at=seat.center;
            const Point start{at.x-width/2,at.y-height/2},end=start+Point{width,height};
            // A compact envelope spans three noise samples on each axis.
            // Allow for the final whole sample crossing the area target.
            const int target=small ? CompactIslandTarget(width,height,share,draw) : 0;
            auto island=SelectAnchoredPlateau(map,{},start,end,rank,{},0,target);
            if (island.empty()) continue;
            if (!ShapeIslandGuide(map,island,start,end,rank)) continue;
            Spans high;
            if (raisedBudget>=MinimumIslandArea && (rank>>8)%100<static_cast<unsigned>(density)) {
                const auto type=(rank>>16)%5;
                if (std::min(width,height)<2*ContactSpacing || !type) high=island;
                else if (type==1) {
                    const auto parent=OutlineRegionSpans(island,true);
                    high=SelectAnchoredPlateau(map,{},start,end,rank^0x7065616bu,parent,CliffPortApproach+1);
                } else high=ClipIslandCoves(island,at,width,height,rank);
            }
            IslandSurvey survey{id+1,at,width,height,budget,target,RegionArea(map,island),RegionArea(map,high),"accepted"};
            const auto reason=AddIsland(map,water,rules,relief,originalBanks,id,std::move(island),std::move(high),budget,raisedBudget);
            if (reason) survey.result=reason;
            water.islandSurvey.push_back(survey);
            if (reason) continue;
            budget-=water.islands.back().area;
            raisedBudget-=water.islands.back().raised;
            room=Difference(room,RegionInterior({water.islands.back().rim},map.Extent()));
        }
    }
}


ContactPlanner PlanContacts(const HeightField& map,WaterPlan& water,const CliffRules& rules)
{
    ContactPlanner planner;
    planner.envelope=[&] { return water.SurveyExtent(map); };
    if (rules.Transitions().empty() || std::ranges::none_of(water.regions,[](const auto& b) { return !b.level; }))
        return planner;
    planner.intersect=[&](const Spans& footprint,const Spans& core,int budget) {
        return IntersectPlateau(map,water,rules,footprint,core,budget);
    };
    return planner;
}

std::vector<Contour> ReliefArcs(std::vector<Contour> relief,const WaterPlan& water)
{
    auto arcs=water.GuideArcs(std::move(relief));
    std::erase_if(arcs,[&](const Contour& c) {
        return !water.sharedEdges.empty() && std::ranges::all_of(c.Edges(),[&](auto edge) {
            return water.sharedEdges.contains(edge);
        });
    });
    return arcs;
}

std::vector<Contour> BindRegionGuides(const MapDomain& map,WaterPlan& water,
    const std::vector<Contour>& original,std::span<const Contour> banks)
{
    auto arcs=ReliefArcs(original,water);
    if (!water.junctions.empty()) {
        BindJunctions(map,water.junctions,arcs,water.shores);
        CaptureJunctionSources(water.junctions,arcs,water.shores,original,banks);
    }
    return arcs;
}

void SaveJunctions(const std::filesystem::path& directory,std::span<const BoundaryJunction> junctions)
{
    std::ofstream ports(directory/"junction-ports.tsv"),seams(directory/"junction-seams.tsv"),frames(directory/"junction-frames.tsv");
    std::ofstream arcs(directory/"junction-arcs.tsv");
    arcs.exceptions(std::ios::failbit|std::ios::badbit);
    arcs << "junction\tsocket\tcontour\tbank\tguide\tstation\tlength\tfirst\tpast\tapproach\n";
    ports.exceptions(std::ios::failbit|std::ios::badbit);
    seams.exceptions(std::ios::failbit|std::ios::badbit);
    frames.exceptions(std::ios::failbit|std::ios::badbit);
    ports << "junction\tx\ty\tfacing\tside\tlevel\tfamily\tcontour\tstart\twidth\tdirection\n";
    seams << "junction\tx\ty\toutward\tleft-level\tright-level\tleft-owner\tright-owner\n";
    frames << "junction\tx\ty\ttile\tsubTile\tlevel\tterrain\n";
    for (std::size_t i=0; i<junctions.size(); ++i) {
        const auto& j=junctions[i];
        for (std::size_t k=0; k<j.bindings.size(); ++k) {
            const auto& c=j.bindings[k];
            const auto p=c.ports[c.Uses(1)];
            const auto& a=j.sources.at(k);
            arcs << i << '\t' << k << '\t' << c.contour << '\t' << a.bank << '\t' << a.guide << '\t'
                << a.station << '\t' << a.length << '\t' << a.first << '\t' << a.past << '\t' << c.approach << '\n';
            ports << i << '\t' << p.cell.x << '\t' << p.cell.y << '\t' << p.facing << '\t' << p.side << '\t' << c.datum
                << '\t' << static_cast<int>(j.shape->sockets[k].family) << '\t' << c.contour << '\t' << c.Uses(1)
                << '\t' << j.shape->width << '\t' << j.shape->direction << '\n';
        }
        for (const auto& [edge,a,b,c,d] : j.seams)
            seams << i << '\t' << edge.high.x << '\t' << edge.high.y << '\t' << edge.outward << '\t' << a << '\t'
                << b << '\t' << c << '\t' << d << '\n';
        for (const auto& f : j.shape->frames)
            frames << i << '\t' << j.origin.x+f.offset.x << '\t' << j.origin.y+f.offset.y << '\t' << f.tile << '\t'
                << int(f.subTile) << '\t' << j.datum+f.elevation << '\t' << int(f.terrain) << '\n';
    }
}
}
