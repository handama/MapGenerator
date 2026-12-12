#include "JunctionPlan.h"
#include "TerrainRules/BoundaryRules.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
using Spans=std::vector<RegionSpan>;

int Area(const MapDomain& map,const Spans& spans)
{
    int area=0;
    for (const auto s : spans) for (int x=s.first; x<s.past; ++x) area+=map.Contains({x,s.y});
    return area;
}

Spans Transpose(const Spans& spans)
{
    Spans result;
    for (const auto s : spans) for (int x=s.first; x<s.past; ++x) result.push_back({x,s.y,s.y+1});
    return UnionRegionSpans(std::move(result));
}

struct Mouth {
    const JunctionShape* shape;
    Point origin;
    std::size_t station;
    bool Horizontal() const { return shape->direction%2==0; }
    bool Front() const { return shape->depth==4; }
    int Lip() const { return Front() ? 2 : 0; }
    Point XY(int u,int v) const { return origin+(Horizontal() ? Point{u,v} : Point{v,u}); }
    int U(Point p) const { return Horizontal() ? p.x-origin.x : p.y-origin.y; }
    int V(Point p) const { return Horizontal() ? p.y-origin.y : p.x-origin.x; }
    bool High(int v) const { return (v<Lip())==Front(); }
};

std::optional<Mouth> SelectMouth(const MapDomain& map,const WaterBody& river,const Spans& footprint,
    std::span<const JunctionShape> shapes,std::uint32_t seed)
{
    const auto& line=river.course;
    if (line.size()<16 || std::ranges::all_of(Direction,[&](Point d) {
        return map.Contains(line.front()+Point{6*d.x,6*d.y}); }))
        return {};
    const auto transposed=Transpose(footprint);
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
        const int width=section->past-section->first+2;
        auto native=std::ranges::find_if(shapes,[&](const auto& s) { return s.direction==dir && s.width==width; });
        if (native==shapes.end()) continue;
        const int first=section->first-1,base=v-(native->depth==4 ? 2 : 0);
        Mouth mouth{&*native,horizontal ? Point{first,base} : Point{base,first},i};
        if (!mouth.High(mouth.V(line.front())) || mouth.High(mouth.V(line.back()))) continue;
        int drift=0;
        bool fits=true;
        for (int j=-5; j<native->depth+5; ++j) {
            auto row=std::ranges::lower_bound(rows,base+j,{},&RegionSpan::y);
            if (row==rows.end() || row->y!=base+j || (row+1!=rows.end() && row[1].y==row->y)
                || !map.Contains(mouth.XY(-10,j)) || !map.Contains(mouth.XY(width+9,j))) { fits=false; break; }
            const auto shift=std::max(std::abs(row->first-section->first),std::abs(row->past-section->past));
            if (shift>std::min(4,width-3)) { fits=false; break; }
            drift+=shift;
        }
        if (!fits) continue;
        const int cost=std::abs(static_cast<int>(i)-static_cast<int>(preferred))+3*drift;
        if (cost<bestCost) { best=mouth; bestCost=cost; }
    }
    return best;
}

BoundaryJunction MakeDrop(const Mouth& mouth,int datum,int upper,int lower)
{
    const auto& shape=*mouth.shape;
    BoundaryJunction result{&shape,mouth.origin,datum,{},{}};
    const int lip=mouth.Front() ? 1 : 0;
    for (int u=0; u<shape.width; ++u) {
        const bool wet=u>0 && u<shape.width-1;
        result.seams.push_back({{mouth.XY(u,lip),shape.direction},datum,datum+4,wet ? lower : 0,wet ? upper : 0});
    }
    for (int v=0; v<shape.depth; ++v) {
        const int level=datum+(mouth.High(v) ? 4 : 0);
        const int owner=mouth.High(v) ? upper : lower;
        for (int u : {0,shape.width-1})
            result.seams.push_back({{mouth.XY(u,v),(mouth.Horizontal() ? 1 : 2)^(u ? 2 : 0)},level,level,owner,0});
    }
    return result;
}

// Split only the original river polygon. A single transverse section must
// separate the two reaches, including any tributaries and the terminal lake.
bool DivideReach(const MapDomain& map,const Mouth& mouth,const Spans& original,WaterBody& lower,WaterBody& upper)
{
    const int u0=-mouth.U({}), v0=-mouth.V({});
    Spans above,below;
    for (auto s : mouth.Horizontal() ? original : Transpose(original)) {
        const int v=s.y-v0;
        if (v>=-3 && v<mouth.shape->depth+3) {
            s.first=u0+1;
            s.past=u0+mouth.shape->width-1;
        }
        (mouth.High(v) ? above : below).push_back(s);
    }
    upper.rims=OutlineRegionSpans(mouth.Horizontal() ? above : Transpose(above),false);
    lower.rims=OutlineRegionSpans(mouth.Horizontal() ? below : Transpose(below),false);
    const auto single=[](const WaterBody& region) { return region.rims.size()==1 && region.rims.front().closed; };
    if (!single(upper) || !single(lower)) return false;
    const auto high=[&](Point p) { return mouth.High(mouth.V(p)); };
    const auto cut=std::ranges::find_if_not(lower.course,high);
    if (cut==lower.course.end() || cut==lower.course.begin() || std::any_of(cut,lower.course.end(),high)) return false;
    upper.course.assign(lower.course.begin(),cut);
    lower.course.erase(lower.course.begin(),cut);
    upper.level=lower.level+4;
    upper.tributaries.clear();
    upper.joinedRivers.clear();
    upper.lakeMouths.clear();
    upper.containsLake=false;
    upper.lakeBasins.clear();
    if (lower.containsLake && (lower.lakeMouths.empty() || std::ranges::any_of(lower.lakeMouths,high))) return false;
    for (const auto& branch : lower.tributaries) {
        if (branch.empty()) return false;
        if (std::ranges::any_of(branch,[&](Point at) {
            return high(at)!=high(branch.front()) || std::abs(mouth.V(at)-mouth.Lip())<8;
        })) return false;
        if (high(branch.front())) upper.tributaries.push_back(branch);
    }
    std::erase_if(lower.tributaries,[&](const auto& branch) { return high(branch.front()); });
    std::erase_if(lower.bankWidths,[&](const auto& sample) { return high(sample.at); });
    std::erase_if(upper.bankWidths,[&](const auto& sample) { return !high(sample.at); });
    for (const auto* body : {&upper,&lower}) {
        const std::array source{CurveRegionSource{1,body->rims}};
        const CurveRegionValues inside(map.Extent(),source);
        for (const auto p : body->course) if (!inside[map.Index(p)]) return false;
    }
    return true;
}

std::vector<Contour> EncloseReach(const HeightField& map,const Mouth& mouth,const WaterBody& upper,int margin,
    std::uint32_t seed,std::span<const Contour> parent)
{
    Spans required;
    Point lo{map.Extent(),map.Extent()},hi{0,0};
    for (const auto s : RegionInterior(upper.rims,map.Extent())) {
        lo={std::min(lo.x,s.first-margin-8),std::min(lo.y,s.y-margin-8)};
        hi={std::max(hi.x,s.past+margin+8),std::max(hi.y,s.y+margin+8)};
        for (int j=-margin; j<=margin; ++j) required.push_back({s.y+j,s.first-margin,s.past+margin});
    }
    auto area=SelectAnchoredPlateau(map,UnionRegionSpans(std::move(required)),lo,hi,seed,parent);
    const int plane=(mouth.Horizontal() ? mouth.origin.y : mouth.origin.x)+mouth.Lip();
    for (auto& row : area) {
        if (mouth.Horizontal()) {
            if (!mouth.High(row.y-mouth.origin.y)) row.past=row.first;
        } else if (mouth.Front()) row.past=std::min(plane,row.past);
        else row.first=std::max(plane,row.first);
    }
    std::erase_if(area,[](auto s) { return s.first>=s.past; });
    return OutlineRegionSpans(area,true);
}

bool ClearTerrace(const HeightField& map,const WaterPlan& water,std::size_t owner,
    const std::vector<Contour>& rims,const std::vector<RegionGuide>& regions,std::size_t parent)
{
    if (rims.size()!=1 || !rims.front().closed) return false;
    const auto wet=DescribeWaterOwners(map,water);
    const auto parentRims=parent ? std::span<const Contour>(regions[parent].rims) : std::span<const Contour>{};
    const std::array source{CurveRegionSource{1,parentRims}};
    const CurveRegionValues inside(map.Extent(),source);
    for (const auto s : RegionInterior(rims,map.Extent())) for (int x=s.first; x<s.past; ++x) {
        const Point p{x,s.y};
        if (!map.Contains(p)) continue;
        const auto region=wet[map.Index(p)];
        if (region && static_cast<std::size_t>(region)!=owner) return false;
        if (parent && !inside[map.Index(p)]) return false;
    }
    const auto arcs=ClipContourToMap(map,rims.front());
    if (arcs.size()!=1 || arcs.front().closed) return false;
    for (const auto& edge : arcs.front().Edges()) for (int i=-6; i<=6; ++i) for (int j=-6; j<=6; ++j) {
        const auto p=edge.high+Point{i,j};
        if (!map.Contains(p)) continue;
        const auto region=wet[map.Index(p)];
        if (region && static_cast<std::size_t>(region)!=owner) return false;
        if (parent && !inside[map.Index(p)]) return false;
    }
    return true;
}
}

std::vector<RegionGuide> PlanWaterfalls(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    int density,std::uint32_t seed)
{
    std::vector<RegionGuide> terraces{{0,0,{}}};
    if (!density || water.regions.empty() || rules.Waterfalls().empty()) return terraces;
    const int dry=map.Height()*(2*map.Width()-1)-water.area;
    const int budget=31*dry*density/10000;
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
            const auto mouth=SelectMouth(map,lower,footprint,rules.Waterfalls(),rank+17*tier);
            if (!mouth || !DivideReach(map,*mouth,footprint,lower,upper)) break;
            auto rims=EncloseReach(map,*mouth,upper,nested && !tier ? 23 : 11,rank+31*tier,terraces[parent].rims);
            if (!ClearTerrace(map,water,id+1,rims,terraces,parent)) break;
            if (!tier && Area(map,RegionInterior(rims,map.Extent()))>budget) break;
            auto junction=MakeDrop(*mouth,lower.level,static_cast<int>(water.regions.size()+1),static_cast<int>(id+1));
            terraces.push_back({parent,4,std::move(rims)});
            parent=terraces.size()-1;
            water.regions[id]=std::move(lower);
            id=water.regions.size();
            water.regions.push_back(std::move(upper));
            water.junctions.push_back(std::move(junction));
        }
        if (water.junctions.empty()) continue;
        RebuildWaterGuides(map,water);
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
bool TooClose(Point a,Point b)
{
    return std::max(std::abs(a.x-b.x),std::abs(a.y-b.y))<ContactSpacing;
}

struct Crossing {
    Point vertex;
    const JunctionShape* shape;
};

std::vector<Crossing> ContactVertices(const std::vector<Contour>& land,const EdgeSet& shared,
    std::span<const JunctionShape> shapes,std::span<const Contour> banks={})
{
    std::vector<Crossing> result;
    for (const auto& rim : land) {
        const auto& edges=rim.Edges();
        if (!rim.closed || edges.empty()) return {};
        const auto n=edges.size();
        std::vector<std::size_t> stations;
        for (std::size_t i=0; i<n; ++i)
            if (shared.contains(edges[i])!=shared.contains(edges[(i+n-1)%n])) stations.push_back(i);
        if (stations.empty()) {
            if (shared.contains(edges.front())) return {};
            continue;
        }
        for (std::size_t j=0; j<stations.size(); ++j) {
            const auto i=stations[j];
            const auto length=(stations[(j+1)%stations.size()]+n-i)%n;
            if (length<14) return {};
            const auto p=edges[i].Start();
            const bool entering=shared.contains(edges[i]);
            const auto delta=edges[(i+5)%n].Start()-edges[(i+n-5)%n].Start();
            const auto wet=entering ? edges[(i+5)%n].Start()-p : p-edges[(i+n-5)%n].Start();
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
            // At a perpendicular lake entry the tangent on the dry and
            // submerged portions is identical. Use the third, surviving
            // bank to orient the native junction in that case.
            if (outward<0) for (const auto& bank : banks) {
                const auto& line=bank.Edges();
                const auto at=std::ranges::find(line,p,&RimEdge::Start);
                if (at==line.end() || line.size()<12) continue;
                const auto k=at-line.begin(),m=static_cast<std::ptrdiff_t>(line.size());
                outward=tangent(entering ? p-line[(k+m-5)%m].Start() : line[(k+5)%m].Start()-p);
                break;
            }
            if (outward<0) return {};
            const bool leading=(outward<2)==entering;
            const auto shape=std::ranges::find_if(shapes,[&](const JunctionShape& candidate) {
                return candidate.direction==outward && candidate.leading==leading;
            });
            if (shape==shapes.end()) return {};
            for (const auto& other : result) if (TooClose(other.vertex,p)) return {};
            result.push_back({p,&*shape});
        }
    }
    return result;
}

// Clip the three incident regions against the actual socket approaches.
// Only the box around this vertex is replaced. The fixed seams are carried
// separately so no ordinary arc can be paved through the junction.
BoundaryJunction ConnectVertex(Crossing c,int owner,Spans& land,Spans& water,int datum)
{
    const auto& shape=*c.shape;
    const auto p=c.vertex;
    const auto xy=[&](int u,int v) { return p+(shape.direction%2 ? Point{v,u} : Point{u,v}); };
    const auto dir=[&](int d) { return shape.direction%2 ? 3-d : d; };
    const bool back=CliffSide(shape.direction)==2;
    constexpr int reach=ContactReach;
    Spans window,above,below;
    for (int y=p.y-reach; y<p.y+reach; ++y) window.push_back({y,p.x-reach,p.x+reach});
    const auto rectangle=[&](Spans& parts,int u0,int v0,int u1,int v1) {
        const auto a=xy(u0,v0), b=xy(u1,v1);
        for (int y=a.y; y<b.y; ++y) parts.push_back({y,a.x,b.x});
    };
    if (back) {
        rectangle(above,-reach,0,reach,reach);
        rectangle(below,shape.leading ? 0 : -reach,-reach,shape.leading ? reach : 0,0);
    } else {
        rectangle(below,-reach,0,reach,reach);
        if (shape.leading) {
            rectangle(above,-1,-reach,reach,-1);
            rectangle(above,0,-1,reach,0);
        } else rectangle(above,-reach,-reach,0,0);
    }
    const auto replace=[&](Spans& original,const Spans& added) {
        auto retained=Difference(original,window);
        retained.insert(retained.end(),added.begin(),added.end());
        original=UnionRegionSpans(std::move(retained));
    };
    replace(land,above);
    replace(water,below);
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

bool Covers(const Spans& spans,Point at)
{
    auto it=std::ranges::lower_bound(spans,at.y,{},&RegionSpan::y);
    for (; it!=spans.end() && it->y==at.y && it->first<=at.x; ++it)
        if (at.x<it->past) return true;
    return false;
}

// The retained dry interior and the original noise contour bound the strip
// that can reach the water. Follow each covered interval in bank order. The
// ends need independent socket approaches; the middle may turn either way.
struct BankCut {
    std::size_t basin;
    Crossing first,last;
};

// The rear cap terminates the shore on a high cell. Measure separation
// between the actual vertices, including this inward offset.
Point BankVertex(Point p,const JunctionShape& shape)
{
    const auto normal=Direction[shape.direction];
    return CliffSide(shape.direction)==1 ? p :
        p-Point{CliffPortApproach*normal.x,CliffPortApproach*normal.y};
}

void CollectBankCuts(const HeightField& map,const WaterPlan& water,std::span<const JunctionShape> shapes,
    const Spans& footprint,const Spans& core,const Spans& basin,std::size_t id,std::vector<BankCut>& cuts,Spans& restore)
{
    constexpr int depth=2*ContactReach+2;
    for (const auto& bank : water.shores) {
        if (bank.waterRegion!=id+1 || bank.heightStep) continue;
        const auto& edges=bank.Edges();
        const int n=static_cast<int>(edges.size());
        const auto edge=[&](int i) { return edges[(i+n)%n]; };
        const auto covered=[&](RimEdge e) {
            return map.InsideLocalSize(e.high,4) && map.InsideLocalSize(e.Low(),0)
                && Covers(footprint,e.high) && Covers(footprint,e.Low());
        };
        int start=0;
        if (bank.closed) {
            while (start<n && covered(edge(start))) ++start;
            if (start==n) continue;
        }
        const auto socket=[&](int i,bool entering,const Point* first=nullptr) -> const JunctionShape* {
            if (!bank.closed && (i<ContactSpacing || n-i<ContactSpacing)) return nullptr;
            const auto p=edge(i).Start();
            const auto before=p-edge(i-ContactReach).Start(),after=edge(i+ContactReach).Start()-p;
            for (const auto& shape : shapes) {
                if (shape.leading!=((shape.direction<2)==entering)) continue;
                const auto normal=Direction[shape.direction],along=Direction[(shape.direction+1)%4];
                const auto forward=[&](Point step) { return step.x*along.x+step.y*along.y; };
                if (forward(before)<3 || forward(after)<3) continue;
                const auto at=[&](int u,int v) {
                    return p+Point{u*along.x-v*normal.x,u*along.y-v*normal.y};
                };
                if (!Covers(core,at(0,depth)) || !Covers(footprint,at(0,ContactReach))) continue;
                const auto vertex=BankVertex(p,shape);
                if ((first && TooClose(*first,vertex)) || std::ranges::any_of(cuts,[&](const auto& cut) {
                    return TooClose(vertex,cut.first.vertex) || TooClose(vertex,cut.last.vertex);
                })) continue;
                bool clear=true;
                if (CliffSide(shape.direction)==2) {
                    // Check the dry shoulder immediately outside the turn.
                    // A returning bank here would create a one-edge fourth
                    // branch just beyond the fixed three-way socket.
                    const auto corner=at(entering ? -ContactReach : ContactReach,CliffPortApproach);
                    for (int dx=-1; dx<=1; ++dx) for (int dy=-1; dy<=1; ++dy)
                        if (Covers(basin,corner+Point{dx,dy})) clear=false;
                }
                for (const auto& joint : water.junctions) {
                    const auto d=vertex-joint.origin;
                    if (std::max(std::abs(d.x),std::abs(d.y))<joint.shape->width+ContactSpacing) clear=false;
                }
                for (int u : {-ContactReach,ContactReach}) for (int v : {-ContactReach,ContactReach})
                    if (!map.InsideLocalSize(at(u,v),4)) clear=false;
                if (clear) return &shape;
            }
            return nullptr;
        };
        for (int k=start; k<start+n;) {
            if (!covered(edge(k))) { ++k; continue; }
            int first=k;
            while (k<start+n && covered(edge(k))) ++k;
            int past=k;
            const JunctionShape *a=nullptr,*b=nullptr;
            while (past-first>=14 && !(a=socket(first,true))) ++first;
            if (!a) continue;
            const auto startVertex=BankVertex(edge(first).Start(),*a);
            while (past-first>=14 && !(b=socket(past,false,&startVertex))) --past;
            if (!b) continue;
            const auto p=edge(first).Start(),q=edge(past).Start();
            cuts.push_back({id,{startVertex,a},{BankVertex(q,*b),b}});
            // Trim at the normals of the two terminals. Only restore the
            // part of H adjacent to this interval; the channel is subtracted
            // below, so bends retain their exact directed bank edges.
            Spans strip;
            EdgeSet incident;
            for (int i=first; i<past; ++i) {
                incident.insert(edge(i));
                const auto cell=edge(i).high;
                int left=cell.x-depth, right=cell.x+depth+1, top=cell.y-depth, bottom=cell.y+depth+1;
                if (i-first<2*depth) {
                    if (a->direction==0) left=std::max(left,p.x);
                    if (a->direction==1) top=std::max(top,p.y);
                    if (a->direction==2) right=std::min(right,p.x);
                    if (a->direction==3) bottom=std::min(bottom,p.y);
                }
                if (past-i<=2*depth) {
                    if (b->direction==0) right=std::min(right,q.x);
                    if (b->direction==1) bottom=std::min(bottom,q.y);
                    if (b->direction==2) left=std::max(left,q.x);
                    if (b->direction==3) top=std::max(top,q.y);
                }
                if (left<right) for (int y=top; y<bottom; ++y) strip.push_back({y,left,right});
            }
            // Subtract the channel before joining the bank to its support.
            // On a narrow river the strip can extend to the opposite shore.
            // Only restore components that actually own this directed arc.
            strip=Difference(Intersection(footprint,UnionRegionSpans(std::move(strip))),basin);
            for (const auto& rim : OutlineRegionSpans(strip,true)) {
                if (!rim.closed || std::ranges::none_of(rim.Edges(),[&](RimEdge e) { return incident.contains(e); })) continue;
                auto part=RegionInterior({rim},map.Extent());
                if (!Covers(part,rim.Edges().front().high)) continue;
                auto land=Intersection(strip,part);
                restore.insert(restore.end(),land.begin(),land.end());
            }
        }
    }
}

std::vector<RegionGuide> IntersectPlateau(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    const Spans& footprint,const Spans& core,int budget,const std::vector<Spans>& basins)
{
    std::vector<std::size_t> touched;
    for (std::size_t i=0; i<basins.size(); ++i)
        if (RegionSpansMeet(footprint,basins[i])) touched.push_back(i);
    if (touched.empty()) return {};
    const bool lake=touched.size()==1 && water.regions[touched.front()].kind==WaterKind::Lake;
    Spans high;
    std::vector<std::pair<std::size_t,Crossing>> vertices;
    std::map<std::size_t,Spans> changed;
    if (lake || core.empty()) {
        if (touched.size()!=1) return {};
        const auto id=touched.front();
        if (water.regions[id].level) return {};
        high=lake ? footprint : Difference(footprint,basins[id]);
        auto& wet=changed[id];
        wet=lake ? Difference(basins[id],footprint) : basins[id];
        const auto initial=OutlineRegionSpans(high,true);
        const auto shoreline=OutlineRegionSpans(wet,false);
        for (const auto c : ContactVertices(initial,SharedRim(initial,shoreline),rules.Transitions(),shoreline))
            vertices.emplace_back(id,c);
    } else {
        std::vector<BankCut> cuts;
        Spans restore;
        for (auto id : touched) {
            const auto& body=water.regions[id];
            if (!body.level && body.kind!=WaterKind::Lake)
                CollectBankCuts(map,water,rules.Transitions(),footprint,core,basins[id],id,cuts,restore);
        }
        if (cuts.empty()) return {};
        for (auto [id,a,b] : cuts) {
            changed.try_emplace(id,basins[id]);
            vertices.emplace_back(id,a);
            vertices.emplace_back(id,b);
        }
        high=UnionRegionSpans(std::move(restore));
        for (const auto id : touched) high=Difference(high,basins[id]);
        const auto strip=high;
        high.insert(high.end(),core.begin(),core.end());
        high=UnionRegionSpans(std::move(high));
        // Only reinstate the side attached to the surviving land. A bend
        // can bring an unrelated sliver of the far bank into the same box.
        Spans attached;
        for (const auto& rim : OutlineRegionSpans(high,true)) {
            if (!rim.closed) return {};
            auto part=RegionInterior({rim},map.Extent());
            if (!RegionSpansMeet(part,core) || !RegionSpansMeet(part,strip)
                || !Covers(part,rim.Edges().front().high)) continue;
            attached.insert(attached.end(),part.begin(),part.end());
        }
        high=Intersection(high,UnionRegionSpans(std::move(attached)));
    }
    if (vertices.empty()) return {};
    auto proposal=water;
    for (const auto& [id,crossing] : vertices) {
        for (const auto& other : water.junctions) {
            const auto d=crossing.vertex-other.origin;
            if (std::max(std::abs(d.x),std::abs(d.y))<other.shape->width+ContactSpacing) return {};
        }
        proposal.junctions.push_back(ConnectVertex(crossing,static_cast<int>(id+1),high,changed.at(id),water.regions[id].level));
    }
    auto rims=OutlineRegionSpans(high,true);
    // Joining the two strips can enclose a tiny gap entirely inside the
    // original plateau. Restore only such gaps, never an inlet or a pit.
    Spans gaps;
    for (const auto& rim : rims) {
        if (!rim.closed || rim.Edges().empty()) return {};
        if (rim.Edges().size()>=12) continue;
        auto part=RegionInterior({rim},map.Extent());
        if (Covers(part,rim.Edges().front().high) || !Difference(part,footprint).empty()) return {};
        for (auto id : touched)
            if (RegionSpansMeet(part,changed.contains(id) ? changed.at(id) : basins[id])) return {};
        gaps.insert(gaps.end(),part.begin(),part.end());
    }
    if (!gaps.empty()) {
        high.insert(high.end(),gaps.begin(),gaps.end());
        high=UnionRegionSpans(std::move(high));
        rims=OutlineRegionSpans(high,true);
    }
    const int area=Area(map,high);
    if (rims.empty() || (budget && area>budget) || area>map.Height()*(2*map.Width()-1)/2) return {};
    EdgeSet common;
    for (const auto& [id,wet] : changed) {
        const auto& body=water.regions[id];
        auto banks=OutlineRegionSpans(wet,false);
        if (banks.size()!=body.rims.size() || !std::ranges::all_of(banks,&Contour::closed)) return {};
        const auto shared=SharedRim(rims,banks);
        if (shared.empty()) return {};
        common.insert(shared.begin(),shared.end());
        if (lake) {
            const int original=water.lakeBudgets[id];
            if (4*(original-Area(map,wet))>=original || 4*(Area(map,basins[id])-Area(map,wet))>=original) return {};
        }
        const auto remainsWet=[&](Point at) { return !map.Contains(at) || Covers(wet,at); };
        if (!std::ranges::all_of(body.course,remainsWet)) return {};
        for (const auto& path : body.tributaries) if (!std::ranges::all_of(path,remainsWet)) return {};
        for (const auto& path : body.joinedRivers) if (!std::ranges::all_of(path,remainsWet)) return {};
        for (const auto& e : shared) {
            if (!map.InsideLocalSize(e.high,4) || !map.InsideLocalSize(e.Low(),0)) return {};
            const auto step=Direction[e.outward];
            const Point along{step.y,-step.x};
            const auto low=e.Low(),deep=low+step;
            if (!remainsWet(low+along) && !remainsWet(low-along) && !remainsWet(deep)) return {};
            if (lake && !remainsWet(deep)) return {};
        }
        proposal.regions[id].rims=std::move(banks);
    }
    const auto ports=ContactVertices(rims,common,rules.Transitions());
    if (ports.size()!=vertices.size()) return {};
    for (const auto& [id,port] : vertices) if (std::ranges::none_of(ports,[&](auto other) {
        return other.vertex==port.vertex && other.shape==port.shape;
    })) return {};
    std::vector<RegionGuide> result;
    std::vector<Spans> interiors;
    for (const auto& rim : rims) {
        if (!rim.closed || rim.Edges().empty()) return {};
        auto inside=RegionInterior({rim},map.Extent());
        if (!Covers(inside,rim.Edges().front().high)) continue;
        if (Area(map,inside)<MinimumMainPlateauArea) return {};
        for (const auto& arc : ClipContourToMap(map,rim)) if (!arc.closed) {
            const auto d=arc.Edges().back().high-arc.Edges().front().high;
            if (arc.Edges().size()<10 || std::abs(d.x)+std::abs(d.y)<6) return {};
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
        if (owner==interiors.end() || rim.Edges().size()<12) return {};
        result[owner-interiors.begin()].rims.push_back(rim);
    }
    proposal.sharedEdges.insert(common.begin(),common.end());
    RebuildWaterGuides(map,proposal);
    for (const auto& arc : proposal.shores)
        if (arc.Edges().size()<10 || !MeasureMacroReaches(arc).empty()) return {};
    auto test=map;
    auto regions=std::vector<RegionGuide>{{0,0,{}}};
    regions.insert(regions.end(),result.begin(),result.end());
    const auto relief=ReliefArcs(DescribeRegionLevels(regions,test),proposal);
    if (std::ranges::any_of(relief,[](const Contour& c) { return c.Edges().size()<10; })) return {};
    auto added=std::span(proposal.junctions).subspan(water.junctions.size());
    BindJunctions(map,added,relief,proposal.shores);
    // A short dry arm may be served by another ramp or a later bridge.
    // Only geometry and the actual fixed sockets constrain this cut.
    water=std::move(proposal);
    return result;
}

// A single ring needs neither the inland plateau's ramp frontage nor a
// separate dry landing. Mixed islands still need room on both sides.
constexpr int MinimumIslandArea=80;
constexpr int SmallIslandArea=150;

// A maximal inscribed square on the interval geometry gives a conservative
// placement envelope. Only the preceding scan line is needed. Neither
// surface heights nor a wet/dry tile image are produced here.
struct BasinSeat {
    Point center{};
    int span=0;
};

BasinSeat SurveyBasin(const MapDomain& map,const Spans& spans,std::uint32_t seed)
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
Spans ReserveLowShore(const Spans& island,Point at,int width,int height,std::uint32_t rank)
{
    Spans low;
    const int x=at.x+static_cast<int>((rank>>8)%7)-3;
    const int y=at.y+static_cast<int>((rank>>16)%7)-3;
    const bool separate=std::min(width,height)>=4*ContactSpacing && (rank&1);
    const int reach=ContactSpacing+2;
    const auto side=std::min(width,height)>=3*ContactSpacing ? rank%3 : 0;
    for (auto row : island) {
        if (!separate && !side) {
            if (row.y<y) continue;
            row.first=std::max(row.first,x);
            if (row.first<row.past) low.push_back(row);
        } else {
            const int endX=at.x+(separate ? 0 : reach/2),endY=at.y+(separate ? 0 : reach/2);
            if ((separate || side==1) && row.y>=endY-reach && row.y<endY && row.past>x+CliffPortApproach)
                low.push_back({row.y,std::max(row.first,x+CliffPortApproach),row.past});
            if ((separate || side==2) && row.y>=y+CliffPortApproach && row.first<endX && row.past>endX-reach)
                low.push_back({row.y,std::max(row.first,endX-reach),std::min(row.past,endX)});
        }
    }
    return Difference(island,UnionRegionSpans(std::move(low)));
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
    auto wet=Difference(basin,island);
    auto heights=OutlineRegionSpans(high,true);
    if (!high.empty() && !single(heights)) return "high-outline";
    auto common=SharedRim(heights,outside);
    auto proposal=water;
    const auto first=proposal.junctions.size();
    const bool mixed=!common.empty() && common.size()!=outside.front().Edges().size();
    if (mixed) {
        const auto crossings=ContactVertices(heights,common,rules.Transitions(),outside);
        if (crossings.empty()) return "intersection";
        for (const auto c : crossings) {
            for (const auto& other : water.junctions)
                if (TooClose(c.vertex,other.origin)) return "occupied";
            proposal.junctions.push_back(ConnectVertex(c,static_cast<int>(id+1),high,wet,body.level));
        }
        island=Difference(basin,wet);
        outside=OutlineRegionSpans(island,true);
        heights=OutlineRegionSpans(high,true);
        if (!single(outside) || !single(heights) || !Difference(high,island).empty()) return "cut-topology";
        common=SharedRim(heights,outside);
        const auto actual=ContactVertices(heights,common,rules.Transitions());
        if (actual.size()!=crossings.size()) return "cut-ports";
        for (const auto c : crossings) if (std::ranges::none_of(actual,[&](auto port) {
            return c.vertex==port.vertex && c.shape==port.shape;
        })) return "cut-orientation";
    }
    const int area=Area(map,island), raised=Area(map,high);
    if (area<MinimumIslandArea || area>budget || raised>raisedBudget
        || (raised && raised!=area && raised<MinimumMainPlateauArea)) return "area";
    if (mixed) {
        const auto low=Difference(island,high);
        const auto lobes=OutlineRegionSpans(low,true);
        if (lobes.empty()) return "missing-lowland";
        for (const auto& rim : lobes)
            if (!rim.closed || Area(map,RegionInterior({rim},map.Extent()))<MinimumMainPlateauArea) return "lowland-area";
    }
    std::size_t parent=0;
    if (body.level) {
        // The surrounding terrace supplies the host datum even on a flat
        // island. An elevated basin without its supporting terrace is invalid.
        std::vector<int> levels(relief.size());
        for (std::size_t i=1; i<relief.size(); ++i) {
            levels[i]=levels[relief[i].parent]+relief[i].heightDifference;
            if (levels[i]==body.level && Difference(island,RegionInterior(relief[i].rims,map.Extent())).empty())
                parent=i;
        }
        if (!parent) return "support";
    }
    auto& rim=outside.front();
    rim.low=body.level;
    rim.waterRegion=id+1;
    rim.heightStep=0;
    proposal.regions[id].rims.push_back(rim);
    proposal.sharedEdges.insert(common.begin(),common.end());
    RebuildWaterGuides(map,proposal);
    if (water.area-proposal.area!=area) return "balance";
    for (const auto& arc : proposal.shores)
        if (!MeasureMacroReaches(arc).empty() || (!arc.closed && arc.Edges().size()<10)) return "shore-reach";
    if (mixed) {
        heights.front().low=body.level;
        const auto arcs=ReliefArcs(heights,proposal);
        if (arcs.empty() || std::ranges::any_of(arcs,[](const auto& c) { return c.Edges().size()<10; })) return "dry-reach";
        BindJunctions(map,std::span(proposal.junctions).subspan(first),arcs,proposal.shores);
    }
    proposal.islands.push_back({id+1,raised ? relief.size() : 0,originalBanks.size(),first,
        proposal.junctions.size()-first,body.level,area,raised,rim});
    originalBanks.push_back(rim);
    if (raised) relief.push_back({parent,4,std::move(heights)});
    water=std::move(proposal);
    return nullptr;
}
}

void PlanLakeIslands(const HeightField& map,WaterPlan& water,const CliffRules& rules,
    std::vector<RegionGuide>& relief,std::vector<Contour>& originalBanks,int density,std::uint32_t seed)
{
    // Stay within the host water allocation and leave room for the normal
    // shoreline projection. Island relief is charged against dry coverage.
    const int total=map.Height()*(2*map.Width()-1);
    int raisedBudget=(total-water.area)*density/100;
    for (std::size_t i=1; i<relief.size(); ++i)
        if (!relief[i].parent) raisedBudget-=Area(map,RegionInterior(relief[i].rims,map.Extent()));
    raisedBudget=std::max(0,raisedBudget);
    for (std::size_t id=0; id<water.regions.size(); ++id) {
        const auto& body=water.regions[id];
        if (body.kind!=WaterKind::Lake && body.lakeBasins.empty()) continue;
        auto spans=RegionInterior(body.rims,map.Extent());
        if (body.kind!=WaterKind::Lake) spans=Intersection(spans,body.lakeBasins);
        Spans excluded;
        const auto protect=[&](const auto& course) {
            for (const auto p : course) excluded.push_back({p.y,p.x,p.x+1});
        };
        protect(body.course);
        for (const auto& path : body.tributaries) protect(path);
        for (const auto& path : body.joinedRivers) protect(path);
        for (const auto& j : water.junctions) for (const auto& frame : j.shape->frames) {
            const auto p=j.origin+frame.offset;
            excluded.push_back({p.y,p.x,p.x+1});
        }
        auto room=Difference(spans,UnionRegionSpans(std::move(excluded)));
        const auto hostArea=Area(map,room);
        const int reserve=water.target/(water.layout==WaterLayout::Inland ? 20 : 32);
        int budget=std::min(hostArea/8,water.area-water.target+reserve);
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
            const int draw=small ? MinimumIslandArea+static_cast<int>((size/100)%
                (std::min(share,SmallIslandArea)-MinimumIslandArea+1)) : share;
            const int span=std::clamp(static_cast<int>(std::sqrt(draw/.74)),12,available);
            const int skew=static_cast<int>(rank%5)*span/20;
            const int width=std::max(12,span-(rank&8 ? skew : 0)),height=std::max(12,span-(rank&8 ? 0 : skew));
            const auto at=seat.center;
            const Point start{at.x-width/2,at.y-height/2},end=start+Point{width,height};
            // A compact envelope spans three noise samples on each axis.
            // Allow for the final whole sample crossing the area target.
            const int lastSample=((width+2)/3)*((height+2)/3);
            const int target=small ? std::clamp(draw,MinimumIslandArea,
                std::max(MinimumIslandArea,std::min(share,SmallIslandArea)-lastSample+1)) : 0;
            auto island=SelectAnchoredPlateau(map,{},start,end,rank,{},0,target);
            if (island.empty()) continue;
            // Give the entire noise outline the same macro shaping as a
            // plateau before any material changes or fixed sockets split it.
            auto outer=OutlineRegionSpans(island,true);
            if (outer.size()!=1 || !outer.front().closed) continue;
            if (!MeasureMacroReaches(outer.front()).empty()) {
                auto view=map;
                auto curves=DescribeRegionLevels({{0,0,{}},{0,4,outer}},view);
                if (curves.size()!=1 || !curves.front().closed) continue;
                const std::vector<bool> unlocked;
                ContourEditor(view,curves.front(),unlocked).ShapeMacroGuide(rank,[&](const RimEdge& e) {
                    const auto p=e.high;
                    return p.x>=start.x && p.y>=start.y && p.x<end.x && p.y<end.y;
                });
                island=RegionInterior(curves,map.Extent());
            }
            Spans high;
            if (raisedBudget>=MinimumIslandArea && (rank>>8)%100<static_cast<unsigned>(density)) {
                const auto type=(rank>>16)%5;
                if (std::min(width,height)<2*ContactSpacing || !type) high=island;
                else if (type==1) {
                    const auto parent=OutlineRegionSpans(island,true);
                    high=SelectAnchoredPlateau(map,{},start,end,rank^0x7065616bu,parent,CliffPortApproach+1);
                } else high=ReserveLowShore(island,at,width,height,rank);
            }
            IslandSurvey survey{id+1,at,width,height,budget,target,Area(map,island),Area(map,high),"accepted"};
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
    if (rules.Transitions().empty() || std::ranges::none_of(water.regions,[](const auto& b) { return !b.level; }))
        return {};
    water.lakeBudgets.clear();
    ContactPlanner planner;
    std::vector<Spans> basins;
    for (const auto& body : water.regions) {
        basins.push_back(RegionInterior(body.rims,map.Extent()));
        water.lakeBudgets.push_back(Area(map,basins.back()));
    }
    planner.intersect=[&,basins=std::move(basins)](const Spans& footprint,const Spans& core,int budget) mutable {
        auto fragments=IntersectPlateau(map,water,rules,footprint,core,budget,basins);
        if (!fragments.empty()) for (std::size_t i=0; i<basins.size(); ++i)
            basins[i]=RegionInterior(water.regions[i].rims,map.Extent());
        return fragments;
    };
    return planner;
}

std::vector<Contour> ReliefArcs(std::vector<Contour> relief,const WaterPlan& water)
{
    auto arcs=CutFixedSeams(std::move(relief),water.junctions);
    std::erase_if(arcs,[&](const Contour& c) {
        return !water.sharedEdges.empty() && std::ranges::all_of(c.Edges(),[&](auto edge) {
            return water.sharedEdges.contains(edge);
        });
    });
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
