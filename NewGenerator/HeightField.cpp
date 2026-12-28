#include "HeightField.h"
#include "FreeComposition.h"
#include "FrameContacts.h"
#include "StudioRandom.h"
#include "GroundBridge.h"
#include "WaterPlan.h"
#include "ContourEdit.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <numbers>
#include <numeric>
#include <map>
#include <random>
#include <ranges>
#include <queue>
#include <stdexcept>
#include <tuple>

namespace NewGenerator
{
namespace
{
template<class Cross>
void VisitRegionCrossings(std::span<const Contour> rims,Cross cross)
{
    for (const auto& rim : rims) {
        if (!rim.closed) throw std::runtime_error("open region guide");
        for (const auto& edge : rim.Edges()) {
            const auto a=edge.Start(),b=edge.End();
            if (a.x==b.x) cross(a.x,std::min(a.y,b.y));
        }
    }
}

std::vector<std::vector<int>> RegionCrossingsByRow(std::span<const Contour> rims,int extent,int top=0)
{
    std::vector<std::vector<int>> crossings(extent);
    VisitRegionCrossings(rims,[&](int x,int y) {
        if (y>=top && y-top<extent) crossings[y-top].push_back(x);
    });
    for (auto& row : crossings) {
        if (row.size()%2) throw std::runtime_error("unpaired crossings in region guide");
        std::ranges::sort(row);
    }
    return crossings;
}
}

CurveRegionValues::CurveRegionValues(int extent,std::span<const CurveRegionSource> regions,int background)
    : extent_(extent),background_(background)
{
    if (regions.empty()) return;
    auto rows=std::make_shared<Rows>(extent);
    for (const auto& region : regions) {
        auto crossings=RegionCrossingsByRow(region.rims,extent);
        for (int y=0; y<extent; ++y) {
            auto& row=crossings[y];
            if (!row.empty()) (*rows)[y].push_back({region.value,std::move(row)});
        }
    }
    rows_=std::move(rows);
}

int CurveRegionValues::operator[](std::size_t index) const
{
    if (empty()) return background_;
    const int x=static_cast<int>(index%extent_),y=static_cast<int>(index/extent_);
    const auto crosses=[x](const std::vector<int>& line) {
        // Rings and swept arcs both contribute sorted pairs. Most
        // rows have a single interval or lie wholly beside the query.
        if (x<line.front() || x>=line.back()) return false;
        if (line.size()==2) return true;
        if (line.size()==4) return x<line[1] || x>=line[2];
        return (std::ranges::upper_bound(line,x)-line.begin())%2!=0;
    };
    int value=background_;
    // Later sources mask earlier ones. Edits, in contrast, compose in
    // their original order because a swap depends on the current side.
    for (const auto& region : (*rows_)[y] | std::views::reverse) if (crosses(region.x)) {
        value=region.value;
        break;
    }
    if (arcs_.empty()) return value;
    if (auto row=arcs_.find(y); row!=arcs_.end()) for (const auto& arm : row->second)
        if (crosses(arm.x)) value=value==arm.left ? arm.right : arm.left;
    return value;
}

void CurveRegionValues::Exchange(const Contour& rim,bool bank,const std::map<int,std::vector<int>>& crossings)
{
    // The old and new directed intervals close one swept polygon.
    // Adjacent edits between the same two regions compose by parity.
    const int left=bank ? int(rim.waterRegion) : rim.low;
    const int right=bank ? 0 : rim.low+rim.heightStep;
    for (const auto& [y,line] : crossings) {
        if (line.empty() || y<0 || y>=extent_) continue;
        auto& row=arcs_[y];
        if (row.empty() || row.back().left!=left || row.back().right!=right)
            row.push_back({left,right,{}});
        auto& prior=row.back().x;
        std::vector<int> next;
        const auto toggle=[&](int x) {
            if (!next.empty() && next.back()==x) next.pop_back();
            else next.push_back(x);
        };
        auto it=prior.begin();
        for (int x : line) {
            while (it!=prior.end() && *it<=x) toggle(*it++);
            toggle(x);
        }
        next.insert(next.end(),it,prior.end());
        prior=std::move(next);
        if (prior.empty()) row.pop_back();
    }
}

MapDomain::MapDomain(int width, int height) : fixtures(MapBounds{width,height}),bounds_{width,height},extent_(0)
{
    if (width < 12 || height < 12 || width > 499 || height > 499 || width+height >= 512)
        throw std::runtime_error("map dimensions must be at least 12 and their sum must be below 512");
    extent_=width+height;
    // The frame also exists when the only transform is the identity.
    symmetry.sum=extent_;
    symmetry.center={extent_/2,extent_/2};
}

std::size_t MapDomain::Index(Point at) const
{
    return static_cast<std::size_t>(at.y)*extent_+at.x;
}

int HeightField::Level(Point at) const
{
    if (!Contains(at)) return Outside;
    const auto index=Index(at);
    return HasFilledLevels() ? filledLevels_[index] : regionLevels_[index];
}

void HeightField::UseRegionLevels(CurveRegionValues levels)
{
    regionLevels_=std::move(levels);
}

std::pair<int,int> MapBounds::AxisRange(int lane) const
{
    return Diamond().AxisRange(lane);
}

bool MapBounds::Contains(Point at) const
{
    return Diamond().Contains(at.x,at.y);
}

std::pair<int,int> MapDomain::AxisRange(int lane) const { return bounds_.AxisRange(lane); }
bool MapDomain::Contains(Point at) const { return bounds_.Contains(at); }

bool MapDomain::InsideLocalSize(Point at,int level,int slope) const
{
    return level!=Outside && Contains(at) && LocalSize().Contains(Width(),{at.x,at.y},level,slope);
}

// A closed interior shelf needs a playable skirt at both elevations.
// The projection is a diamond, so the four extreme cells suffice.
// Shores crossing the map perimeter and open river terraces have their
// own terminal geometry and do not request an interior shelf.
bool MapDomain::FitsInteriorShelf(Point at,int base,int top,int margin) const
{
    for (const auto d : Direction) {
        const auto p=at+Point{d.x*margin,d.y*margin};
        if (!InsideLocalSize(p,base) || (base!=top && !InsideLocalSize(p,top))) return false;
    }
    return true;
}

void HeightField::UseFilledLevels(std::vector<int> levels)
{
    if (levels.size()!=static_cast<std::size_t>(Extent())*Extent())
        throw std::runtime_error("filled surface has a different extent");
    filledLevels_=std::move(levels);
}

Point RimEdge::Start() const
{
    constexpr std::array<Point,4> offset{{{0,0},{1,0},{1,1},{0,1}}};
    return high+offset[outward];
}

Point RimEdge::End() const { return Start()+Direction[(outward+1)%4]; }

std::uint32_t CoordinateHash(int x,int y,std::uint32_t salt)
{
    auto bits=static_cast<std::uint32_t>(x)*0x9e3779b1u ^ static_cast<std::uint32_t>(y)*0x85ebca77u
        ^ (salt+0x165667b1u)*0xc2b2ae3du;
    bits=(bits^(bits>>15))*0x2c1b3c6du;
    bits=(bits^(bits>>12))*0x297a2d39u;
    return bits^(bits>>15);
}

// On an isometric map an evenly stepped diagonal is a horizontal or
// vertical sawtooth. Ease the advance within a run, keeping its endpoints
// fixed. Only initial, unbound scan intervals pass through this function.
void VaryDiagonalRuns(std::span<RegionSpan> rows,std::uint32_t seed,const std::function<bool(Point)>& allowed)
{
    for (int side : {-1,1}) {
        std::vector<bool> shaped(rows.size());
        const auto edge=[&](RegionSpan& s)->int& { return side<0 ? s.first : s.past; };
        for (std::size_t i=0; i<rows.size(); ++i) {
            if (shaped[i]) continue;
            const int start=edge(rows[i]),y=rows[i].y;
            const auto rank=CoordinateHash(start,y,seed);
            const int limit=6+rank%5;
            std::array<std::size_t,11> chain{i};
            int n=0,dir=0;
            for (std::size_t j=i+1; j<rows.size() && n<limit; ++j) {
                if (rows[j].y==y+n) continue;
                if (rows[j].y!=y+n+1) break;
                const int dx=edge(rows[j])-edge(rows[chain[n]]);
                if (std::abs(dx)>2 || (dir && dir*dx<0)) continue;
                if (!dir && dx) dir=dx>0 ? 1 : -1;
                if (std::abs(edge(rows[j])-start-dir*(n+1))>2) break;
                chain[++n]=j;
            }
            if (n<5 || std::abs(edge(rows[chain[n]])-start)<4) continue;
            const int end=edge(rows[chain[n]]);
            // A shoulder can extend into free space or recede on a broad
            // ridge. Never narrow a river, export an unsupported sample,
            // or bridge the gap to another run on the same scanline.
            const bool inset=allowed && (rank&16) && std::ranges::all_of(
                std::span(chain).first(n+1),[&](auto j) { return rows[j].past-rows[j].first>=11; });
            const int sign=inset ? -side : side;
            for (int k=1; k<n; ++k) {
                const auto j=chain[k];
                auto& x=edge(rows[j]);
                const double t=double(k)/n;
                const double u=sign==dir ? 1-(1-t)*(1-t)*(1-t) : t*t*t;
                const int target=static_cast<int>(std::lround(std::lerp(double(start),double(end),u)));
                for (int moved=0; moved<3 && sign*(target-x)>0; ++moved) {
                    if (!inset) {
                        const int cell=side<0 ? x-1 : x;
                        if ((allowed && !allowed({cell,y+k})) ||
                            (side<0 && j && rows[j-1].y==y+k && cell-rows[j-1].past<4) ||
                            (side>0 && j+1<rows.size() && rows[j+1].y==y+k && rows[j+1].first-cell<=4)) break;
                    }
                    x+=sign;
                }
            }
            for (int k=0; k<n; ++k) shaped[chain[k]]=true;
        }
    }
}

namespace
{
// Assign a dense id on the first visit to each corner. The caller
// supplies a bound on the number of ends. No erasure or rehashing is
// needed while a single proposed guide is being checked or assembled.
class RimCorners {
    struct Entry { Point at{}; std::size_t id=0; };
    std::vector<Entry> entries;
    std::size_t count=0;
public:
    explicit RimCorners(std::size_t capacity)
        : entries(std::bit_ceil(capacity+capacity/2+1)) {}
    std::size_t Index(Point p) {
        const auto mask=entries.size()-1;
        auto i=CoordinateHash(p.x,p.y,0)&mask;
        while (entries[i].id && entries[i].at!=p) i=(i+1)&mask;
        if (!entries[i].id) entries[i]={p,++count};
        return entries[i].id-1;
    }
};
}

bool ContinuousGuide(const std::vector<RimEdge>& edges,bool closed)
{
    if (edges.empty() || closed!=(edges.back().End()==edges.front().Start())) return false;
    RimCorners corners(edges.size()+1);
    for (std::size_t i=0;i<edges.size();++i) {
        const auto at=edges[i].Start();
        if (i && edges[i-1].End()!=at) return false;
        if (corners.Index(at)!=i) return false;
    }
    return closed || corners.Index(edges.back().End())==edges.size();
}

namespace
{
class AmbiguousRim : public std::runtime_error {
public:
    AmbiguousRim() : std::runtime_error("ambiguous cliff contour") {}
};

auto TraceOrder(const RimEdge& edge)
{
    const auto low=edge.Low();
    return std::tuple{low.y,low.x,edge.outward^2};
}

std::vector<Contour> OrderEdges(const std::vector<RimEdge>& edges)
{
    const std::size_t stop=edges.size();
    // One region at a time, before assigning the rim its map datum.
    // Preserve the first occurrence of a directed edge and the input
    // order of all traces, including arcs sharing a diagonal contact.
    struct Vertex {
        std::array<std::size_t,4> outgoing{};
        std::size_t station=0;
    };
    RimCorners corners(2*stop);
    std::vector<Vertex> vertices;
    vertices.reserve(stop+1);
    const auto corner=[&](Point at) {
        const auto id=corners.Index(at);
        if (id==vertices.size()) vertices.emplace_back();
        return id;
    };
    for (std::size_t i=0;i<stop;++i) {
        auto& next=vertices[corner(edges[i].Start())].outgoing[edges[i].outward];
        if (!next) next=i+1;
    }
    std::vector<std::size_t> successors(stop,stop),ends(stop);
    std::vector<bool> preceded(stop), used(stop);
    for (std::size_t i=0;i<stop;++i) {
        ends[i]=corner(edges[i].End());
        const auto& outgoing=vertices[ends[i]].outgoing;
        // A right turn keeps diagonally touching regions on separate rings.
        for (int turn : {1,0,3}) {
            const auto next=outgoing[(edges[i].outward+turn)%4];
            if (!next) continue;
            if (preceded[next-1]) throw AmbiguousRim();
            successors[i]=next-1;
            preceded[next-1]=true;
            break;
        }
    }
    std::vector<Contour> result;
    const auto trace = [&](std::size_t first) {
        std::vector<RimEdge> path;
        vertices[corners.Index(edges[first].Start())].station=0;
        for (auto i=first;i!=stop && !used[i];i=successors[i]) {
            used[i]=true;
            path.push_back(edges[i]);
            auto& start=vertices[ends[i]].station;
            // A station in a removed lobe or an earlier trace is stale
            // unless that precise corner is still on the current path.
            if (start>=path.size() || path[start].Start()!=edges[i].End()) {
                start=path.size();
                continue;
            }
            if (!start) {
                result.emplace_back(0,true,std::move(path));
                path.clear();
            } else {
                const auto from=path.begin()+start;
                result.push_back({0,true,{from,path.end()}});
                path.erase(from,path.end());
            }
        }
        if (!path.empty()) result.emplace_back(0,false,std::move(path));
    };
    for (std::size_t i=0;i<stop;++i) if (!preceded[i] && !used[i]) trace(i);
    for (std::size_t i=0;i<stop;++i) if (!used[i]) trace(i);
    return result;
}

struct Bounds {
    int left, top, right, bottom;
    int Width() const { return right-left; }
    int Height() const { return bottom-top; }
};

// Gradient noise in map coordinates. Shifts and rotations keep
// successive frequency bands off the square lattice of the guide samples.
double ShapeNoise(double x,double y,std::uint32_t seed)
{
    constexpr double h=.7071067811865475;
    constexpr std::array<std::pair<double,double>,8> gradients{{
        {1,0},{h,h},{0,1},{-h,h},{-1,0},{-h,-h},{0,-1},{h,-h}}};
    const int i=static_cast<int>(std::floor(x)),j=static_cast<int>(std::floor(y));
    x-=i;
    y-=j;
    const auto dot=[&](int u,int v) {
        const auto [dx,dy]=gradients[CoordinateHash(i+u,j+v,seed)&7];
        return dx*(x-u)+dy*(y-v);
    };
    const auto fade=[](double t) { return t*t*t*(t*(6*t-15)+10); };
    const double w=fade(x);
    return std::lerp(std::lerp(dot(0,0),dot(1,0),w),std::lerp(dot(0,1),dot(1,1),w),fade(y));
}

struct ReliefNoise {
    double scale;
    std::uint32_t seed;

    double operator()(double x,double y) const
    {
        x/=scale;
        y/=scale;
        // Two independent low frequencies displace the whole stack.
        const double u=x+.45*ShapeNoise(.8*x,.8*y,seed^0x742ade91u);
        const double v=y+.45*ShapeNoise(.8*x,.8*y,seed^0xe218c5f3u);
        x=u;
        y=v;
        double result=0;
        for (int octave=0; double amplitude : {1.,.56,.31,.17}) {
            result+=amplitude*ShapeNoise(x,y,CoordinateHash(octave++,17,seed));
            const double next=1.6*x-1.2*y+.37;
            y=1.2*x+1.6*y+.61;
            x=next;
        }
        return result;
    }
};

// Extra room for the outside of a closed shelf. This is a correlated
// setback along the frame, never an alteration to the playable bounds.
int FrameShoulder(Point p,std::uint32_t seed)
{
    const ReliefNoise noise{3.*MinimumPlateauSection,seed^0x7192d3adu};
    const double roll=std::clamp(.6+1.45*noise(p.x,p.y),0.,1.6);
    return int(std::lround(MinimumPlateauSection*roll));
}

enum class InteriorSide { Right, Left };

// An oblique image of a map corner can lie outside the map. A
// continuous upper shelf beyond the common disk has no unmatched
// terminal. Charge its whole visible area before drawing the inner rim.
static bool OuterShelf(const MapDomain& map,Point p)
{
    const auto d=p-map.symmetry.center;
    const int r=std::min(map.Width(),map.Height())-2*MinimumPlateauSection;
    return 2*(d.x*d.x+d.y*d.y)>=r*r || !map.FitsInteriorShelf(p,0,4,2*MinimumPlateauSection+CliffPortApproach);
}

class NoiseRegion {
    // Local noise samples have no terrain material, height or owner.
    // Only the resulting closed outlines leave the sampler.
    using Mask=std::vector<std::uint8_t>;
    using Landform=std::vector<Contour>;
public:
    static int Cutoff(std::uint32_t seed) { return 25+(seed>>16)%14; }
    static double FadeWidth(int span) { return std::clamp(.23*span,3.,18.); }
    int SupportWidth() const { return std::max(2,MinimumPlateauSection/pitch_); }
    explicit NoiseRegion(Bounds bounds,int pitch=1)
        : bounds_(bounds), columns_(bounds.Width()/pitch), rows_(bounds.Height()/pitch),
          count_(static_cast<std::size_t>(columns_)*rows_),pitch_(pitch) {}

    Landform SelectLandform(std::uint32_t seed,InteriorSide side) const
    {
        return Outline(SelectShape(Mask(count_,1),seed),side);
    }

    // A shared lake or massif is drawn once with the normal noise.
    // The clearance belongs to this one face, even on a rectangle.
    Landform Central(const MapDomain& map,int target,int margin,std::uint32_t seed,InteriorSide side,
        std::span<const Point> arms,const LandformPreference& bankDistance,
        const LandformPreference& radialDistance={},Point offset={}) const
    {
        const auto& group=map.symmetry;
        const double mid=.5*group.sum;
        const double radius=std::sqrt(target/std::numbers::pi);
        const ReliefNoise noise{std::clamp(radius,17.,88.),seed};
        Mask support(count_),selected(count_);
        std::vector<std::pair<double,std::size_t>> costs;
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            const auto p=CellBounds({x,y});
            const double x0=p.left-mid-offset.x,y0=p.top-mid-offset.y;
            const auto d=std::hypot(x0,y0);
            // A shared body occurs once. It can use real space that
            // would not fit another copy in a different sector.
            const int clearance=std::min(map.Width()-margin-1-std::abs(p.left-p.top),
                map.Height()-margin-1-std::abs(p.left+p.top-group.sum));
            if (clearance<0) continue;
            const double gap=bankDistance ? bankDistance({p.left,p.top}) : std::numeric_limits<double>::infinity();
            if (gap<=0) continue;
            if (radialDistance) {
                // Nested shorelines share one ordering of the samples.
                // Rescaling the noise per radius can make the banks cross.
                const auto id=Index({x,y});
                support[id]=1;
                costs.emplace_back(radialDistance({p.left,p.top}),id);
                continue;
            }
            const double ripple=noise(p.left,p.top);
            double distance=d;
            if (!arms.empty()) {
                // Distance to the union of medials. Each arm may grow
                // different banks; the shared spine remains connected.
                for (const auto arm : arms) {
                    const double t=std::clamp((x0*arm.x+y0*arm.y)/(arm.x*arm.x+arm.y*arm.y),0.,1.);
                    distance=std::min(distance,std::hypot(x0-t*arm.x,y0-t*arm.y));
                }
            }
            const auto id=Index({x,y});
            support[id]=1;
            const double edge=std::max(0.,1.-std::min(double(clearance),gap*std::numbers::sqrt2)/std::max(1,margin));
            costs.emplace_back(distance*std::exp(-ripple+edge*edge),id);
        }
        if (costs.empty() || target<=0) return {};
        auto limit=costs.begin()+std::min(target,int(costs.size()))-1;
        std::nth_element(costs.begin(),limit,costs.end());
        for (const auto& [cost,id] : costs) selected[id]=cost<=limit->first;
        return Outline(KeepMainLandform(SupportedCells(selected),support),side);
    }

    // A footprint is one proposal together with all its images. In particular,
    // the gap between two arms is a proposal too. Do not pick a largest lobe
    // and then eliminate its neighbours according to their scan order.
    FreeComposition::Bands Bands(const MapDomain& map,std::uint32_t seed,FreeComposition::BandSurvey& stats,
        const std::function<bool(Point)>& eligible,const LandformPreference& preference,
        const Landform* parent,bool open=false,int minimumFace=MinimumMainPlateauArea,
        double minimumScore=-std::numeric_limits<double>::infinity(),bool supportsUpper=false) const
    {
        // Only turns preserving the rectangular frame act on the upper
        // perimeter. Keep the full action on the inhabited inner cut.
        std::optional<MapSymmetry> frame;
        if (open && parent && map.symmetry.frameOrder) {
            frame=map.symmetry;
            frame->order=frame->frameOrder;
        }
        const auto& action=frame ? *frame : map.symmetry;
        const Point origin{bounds_.left,bounds_.top};
        const auto quota=stats.target;
        const bool water=stats.water;
        constexpr int fullReach=2*ShoreClearance+MinimumPlateauSection+CliffPortApproach;
        const bool compact=water && quota<action.order*fullReach*fullReach;
        // An oblique lake can split the playable perimeter in just one
        // sector. Intersect the whole bank apron with LocalSize before
        // ranking continuous arms. For separate compact pools the focus
        // survey below already checks the playable core of every image.
        const bool interiorBanks=water && !parent && !compact &&
            !(action.Exact() && (action.order==2 || map.Width()==map.Height()));
        auto room=parent ? Interior(SamplesInside(*parent),MinimumPlateauSection,seed,false,water ? nullptr : &map) : Mask(count_,1);
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            const Point p{x,y};
            if (room[Index(p)] && (!eligible(p+origin) ||
                (interiorBanks && !map.FitsInteriorShelf(p+origin,0,0,ShoreClearance)))) room[Index(p)]=0;
        }
        // Only the immediate lip needs a common station across the
        // frame. Preserve the real noise coordinate over the rest of
        // the approach, including the oblique run of a ridge.
        std::vector<std::size_t> station;
        // A lake and its images must agree on whether their outlines
        // cross the frame. Use the same normal as a cliff approach, but
        // only across the shore clearance of a free, uncontained lake.
        const bool edgeWater=water && !parent && action.Exact() &&
            (action.order==2 || map.Width()==map.Height());
        if (edgeWater || (open && (action.Exact() || parent))) {
            station.resize(count_);
            Mask blocked(count_);
            const int depth=std::min(std::min(map.Width(),map.Height())/4,
                edgeWater ? ShoreClearance : CliffPortApproach);
            const auto inset=[&](int v,int span) {
                // Keep parity so both projected coordinates land on a
                // cell centre even after a reflection or a quarter turn.
                const int limit=span-depth;
                const int cap=limit-(std::abs(v-limit)%2);
                return std::clamp(v,-cap,cap);
            };
            for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
                const Point p{x,y},at=p+origin;
                const int sum=map.Width()+map.Height();
                const int u=at.x-at.y,v=at.x+at.y-sum;
                const int a=inset(u,map.Width()),b=inset(v,map.Height());
                const Point sample=Point{(sum+a+b)/2,(sum-a+b)/2}-origin;
                const auto i=Index(p);
                if (!Has(room,sample)) { room[i]=0; station[i]=i; continue; }
                station[i]=Index(sample);
                if (!room[i] && map.Contains(at)) blocked[station[i]]=1;
            }
            for (std::size_t i=0;i<count_;++i) if (blocked[station[i]]) room[i]=0;
        }
        // Only the shared playable domain has images in every sector.
        // At oblique angles a coastline may grow into a corner that has no
        // counterpart off the short side. Treat it as an extension of its
        // parent, without letting that corner cast a shadow on the others.
        const auto projected=[&](Point p,int k){return action.Map(p+origin,k)-origin;};
        const auto exterior=[&](Point q) {
            return !water && (open ? !action.Exact() && !map.Contains(q+origin) :
                !parent && !map.FitsInteriorShelf(q+origin,0,4));
        };
        Mask support=room;
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            const Point p{x,y};
            for (int k=1;k<action.order && support[Index(p)];++k) {
                const auto q=projected(p,k);
                support[Index(p)]=Has(room,q) || exterior(q);
            }
        }

        support=water && !action.Exact() ? RoundRoom(support,SupportWidth()/2) :
            SupportedCells(support,SupportWidth());
        const auto margin=RoomMargin(support);
        const double fadeWidth=FadeWidth(std::min(columns_,rows_));
        // A hard rectangular clip under a long ridge produces a straight
        // wall with a continuous blind strip behind it. Vary the requested
        // ledge depth at the sampling stage. Price its width out of the
        // available surplus: a crowded face keeps its minimum section.
        const auto capacity=int(std::ranges::count(support,1));
        const auto rim=std::ranges::count(margin,1);
        const double surplus=std::clamp(double(capacity-quota)/std::max<double>(1.,rim),
            0.,double(MinimumPlateauSection));
        const ReliefNoise ledge{3.*MinimumPlateauSection,seed^0x7192d3adu};
        std::vector<double> scores(count_),ranked;
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            const Point p{x,y};
            const auto id=Index(p);
            if (!support[id]) continue;
            double distance=margin[id];
            for (int k=1;k<action.order;++k) {
                const auto q=projected(p,k);
                distance+=Has(support,q) ? margin[Index(q)] : margin[id];
            }
            const double fade=std::max(0.,1.-(distance/action.order-1.)/fadeWidth);
            // Quantize only the score, so that ties in a reflected pair
            // cannot be decided by the order of floating-point additions.
            double value=preference(p+origin);
            if (!water && !parent && surplus>0 && distance<2*surplus*action.order) {
                double roll=0;
                for (int k=0;k<action.order;++k) {
                    const auto q=projected(p,k)+origin;
                    roll+=ledge(q.x,q.y);
                }
                const auto depth=surplus*std::clamp(1.+roll/std::sqrt(double(action.order)),0.,2.);
                const auto shift=std::clamp((depth+1.-distance/action.order)/CliffPortApproach,0.,1.);
                value-=shift*std::max(0.,value+1.);
            }
            scores[id]=std::round((value-.62*fade*fade)*1.e7);
            // A free water stroke can continue beyond the diamond.
            // Only its in-map section spends the requested water area.
            if (!open && !edgeWater && (!water || map.Contains(p+origin))) ranked.push_back(scores[id]);
        }
        if (open || edgeWater) {
            for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
                const auto i=Index({x,y});
                if (!support[i]) continue;
                if (!station.empty()) {
                    if (!support[station[i]]) { support[i]=0; continue; }
                    scores[i]=scores[station[i]];
                } else if (OuterShelf(map,Point{x,y}+origin)) scores[i]=std::numeric_limits<double>::max();
                if (map.Contains(Point{x,y}+origin)) ranked.push_back(scores[i]);
            }
        }
        stats.room=int(ranked.size());
        if (ranked.empty()) return {};
        // A nested tier is priced against its entire parent, including
        // the strips already lost to inset, water and homes. Preserve a
        // walkable shoulder in the remaining room instead of tracing the
        // parent at constant minimum offset when the quota exceeds it.
        const int shelfLimit=parent && !water && minimumFace>MinimumMainPlateauArea ?
            std::max(minimumFace*action.order,stats.room*MinimumPlateauSection/
                (MinimumPlateauSection+CliffPortApproach)) : stats.room;
        const auto cutoff=[&]() {
            auto cut=ranked.end()-std::min({int(ranked.size()),quota,shelfLimit});
            std::nth_element(ranked.begin(),cut,ranked.end());
            return std::max(*cut,minimumScore*1.e7);
        };
        double threshold=compact ? 0. : cutoff();
        // Even a large grant can be spread over several parallel
        // ridges, each narrower than one supported section. Measure
        // the width of the score peaks before distributing the area.
        const auto thin=[&] {
            if (!water) return false;
            Mask peaks(count_);
            for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
                const auto i=Index({x,y});
                peaks[i]=support[i] && scores[i]>=threshold && map.Contains(Point{x,y}+origin);
            }
            if (!action.Exact()) return std::ranges::count(RoundRoom(peaks,SupportWidth()/2),1)==0;
            bool found=false;
            EachSquare(peaks,SupportWidth(),[&](Point){found=true;});
            return !found;
        };
        // A small allowance spread over all stroke peaks can leave no
        // complete cross section. Concentrate it on the strongest orbit
        // with room for the equivalent disks and both shore aprons.
        if (compact || thin()) {
            // Below one minimum face per sector only an invariant
            // centre or a point on a mirror axis can support the grant.
            // Keep the full symmetry when grouping the resulting rim.
            const int images=quota<action.order*MinimumConnectedRegionArea ? 1 : action.order;
            const int radius=int(std::ceil(std::sqrt(quota/(std::numbers::pi*images))));
            Point focus{};
            // A channel can carry the quota longitudinally. Rank by
            // common inscribed radius first, then by the stroke score.
            // The requested equivalent disk need not fit across it.
            // At the minimum area a disk can have many cells but no
            // complete square section. Rank a whole supported core as a
            // single level set before distributing the remaining cells.
            const int narrow=std::max(SupportWidth(),int(std::sqrt(MinimumConnectedRegionArea)));
            const int wide=(MinimumConnectedRegionArea+narrow-1)/narrow;
            const bool core=quota<=images*(wide+1)*(wide+1);
            const int minimum=core ? wide/2 : SupportWidth()/2;
            std::pair<int,double> best{minimum-1,0.};
            for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
                const Point p{x,y};
                if (images<action.order && projected(p,1)!=p) continue;
                int clearRadius=std::min(radius,margin[Index(p)]-1);
                const double score=scores[Index(p)];
                if (std::pair{clearRadius,score}<=best) continue;
                for (int k=0;k<images && clearRadius>=minimum;++k) {
                    const auto q=projected(p,k);
                    if (!Has(support,q)) { clearRadius=0; break; }
                    clearRadius=std::min(clearRadius,margin[Index(q)]-1);
                    if (k) clearRadius=std::min(clearRadius,int(std::ceil(std::hypot(q.x-x,q.y-y)/2))-ShoreClearance-2);
                    if (!map.FitsInteriorShelf(q+origin,0,0,minimum)) clearRadius=0;
                }
                if (clearRadius>=minimum && std::pair{clearRadius,score}>best) { focus=p; best={clearRadius,score}; }
            }
            if (best.first>=minimum) {
                ranked.clear();
                for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
                    const Point p{x,y};
                    if (!Has(support,p)) continue;
                    int d=columns_*columns_+rows_*rows_;
                    bool nucleus=false;
                    for (int k=0;k<images;++k) {
                        const auto q=projected(focus,k)-p;
                        d=std::min(d,q.x*q.x+q.y*q.y);
                        if (!core || std::max(std::abs(q.x),std::abs(q.y))>wide/2) continue;
                        if (action.Exact()) {
                            // Rotate the half-cell bias with the pool.
                            const auto v=projected(p,(action.order-k)%action.order)-focus;
                            nucleus|=std::abs(v.x)<=narrow/2 && v.y>=-wide/2 && v.y<(wide+1)/2;
                        } else {
                            // Match the rounded support used by oblique turns.
                            const int r=SupportWidth()/2;
                            const int dx=std::max(0,std::abs(q.x)-1),dy=std::max(0,std::abs(q.y)-1);
                            nucleus|=dx*dx+dy*dy<=r*r;
                        }
                    }
                    scores[Index(p)]=nucleus ? 1. : -d+.25*std::tanh(scores[Index(p)]/1.e7);
                    if (map.Contains(p+origin)) ranked.push_back(scores[Index(p)]);
                }
            }
            threshold=cutoff();
        }
        // The area grant is a ceiling. A valley between separate
        // shoulders stays low even when unused area remains.
        Mask shape(count_);
        for (std::size_t i=0;i<count_;++i) shape[i]=support[i] && scores[i]>=threshold;

        // Open the two sides of the same level set. Narrow notches between
        // facing banks close together. An excluded core can never be filled.
        const int gap=water ? 2*ShoreClearance+2 : MinimumPlateauSection;
        const auto complement=[&](Mask m) {
            for (auto& a:m) a=!a;
            return m;
        };
        const auto clear=complement(RoundRoom(complement(shape),gap/2));
        for (std::size_t i=0;i<count_;++i) shape[i]=support[i] && clear[i];
        // Oblique rotations must use the same cross-section irrespective
        // of the direction in which each arc happens to meet the grid.
        const auto supported=[&](const Mask& mask) {
            return water && !action.Exact() ? RoundRoom(mask,SupportWidth()/2) :
                SupportedCells(mask,SupportWidth());
        };
        // Only a supported section in the physical diamond can join
        // two water faces. Remove thin links before comparing aprons.
        if (water) for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            if (!map.Contains(Point{x,y}+origin)) shape[Index({x,y})]=0;
        }
        shape=supported(shape);
        // Exterior continuations support the next ledge but do not
        // buy area, votes or a new playable region.
        const auto visibleArea=[&] {
            if (!open) return int(std::ranges::count(shape,1));
            int area=0;
            for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x)
                area+=shape[Index({x,y})] && map.Contains(Point{x,y}+origin);
            return area;
        };
        stats.selected=visibleArea();
        using Lobe=std::vector<Point>;
        std::vector<int> labels(count_,-1);
        const auto partition=[&]() {
            std::ranges::fill(labels,-1);
            std::vector<Lobe> parts;
            for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
                const Point a{x,y};
                if (!Has(shape,a) || labels[Index(a)]>=0) continue;
                const int id=int(parts.size());
                auto& queue=parts.emplace_back(1,a);
                labels[Index(a)]=id;
                for (std::size_t i=0;i<queue.size();++i) for (auto d:Direction) {
                    const Point b=queue[i]+d;
                    if (!Has(shape,b) || labels[Index(b)]>=0) continue;
                    labels[Index(b)]=id;
                    queue.push_back(b);
                }
            }
            return parts;
        };
        auto parts=partition();

        // Oblique rounding can join two lobes along one axis and leave
        // their rotated images apart. A frame extension can do the same
        // thing to two shelves near a clipped corner.
        // Recover their common cores before spacing the shoulders. Grow
        // each extension only from its own core, stopping on the bisector.
        // A declared continuous frame connects the corners by design.
        // Cutting it back to the common core would erase its off-map
        // support and detach its extremities as isolated capes.
        if ((water || (!parent && !open)) && !action.Exact() && parts.size()>1) {
            const int minimum=water ? MinimumConnectedRegionArea : MinimumMainPlateauArea;
            const bool split=std::ranges::any_of(parts,[&](const Lobe& part) {
                std::map<int,int> overlap;
                int peers=0;
                for (auto p:part) {
                    const auto q=projected(p,1);
                    if (Has(shape,q) && ++overlap[labels[Index(q)]]==minimum && ++peers>1)
                        return true;
                }
                return false;
            });
            if (split) {
                const auto extent=shape;
                for (const auto& part:parts) for (auto p:part)
                    for (int k=1;k<action.order;++k) if (!Has(extent,projected(p,k))) {
                        shape[Index(p)]=0;
                        break;
                    }
                shape=supported(shape);
                auto cores=partition();
                std::vector<Point> queue;
                for (const auto& core:cores) queue.insert(queue.end(),core.begin(),core.end());
                Mask divide(count_);
                for (std::size_t i=0;i<queue.size();++i) for (auto d:Direction) {
                    const auto p=queue[i],q=p+d;
                    if (!Has(extent,q)) continue;
                    auto& owner=labels[Index(q)];
                    if (owner<0) {
                        owner=labels[Index(p)];
                        queue.push_back(q);
                    } else if (owner!=labels[Index(p)]) divide[Index(p)]=divide[Index(q)]=1;
                }
                for (std::size_t i=0;i<count_;++i) shape[i]=extent[i] && !divide[i];
                parts=partition();
            }
        }

        // Distinct faces must have room for BOTH aprons. The medial bisector
        // trims both tips equally, even if they are rotated images of one
        // another. Never let the first accepted component own the whole gap.
        if (parts.size()>1) {
            const auto depth=RoomMargin(shape);
            Mask trim(count_);
            for (const auto& part:parts) for (const auto p:part) {
                const auto i=Index(p);
                if (water) {
                    // A bank owns a square, its neighbour a diamond (see
                    // WaterPlan::SurveyExtent). Their sum is an octagon,
                    // plus one edge on each water face. At a diagonal tip
                    // a one-cell inset can change taxicab depth by two.
                    // Compare conflicting pairs before trimming either.
                    constexpr int diagonal=3*ShoreClearance+2;
                    if (depth[i]>diagonal) continue;
                    for (int v=-gap;v<=gap && !trim[i];++v) {
                        const int r=std::min(gap,diagonal-std::abs(v));
                        for (int u=-r;u<=r;++u) {
                            const auto q=p+Point{u,v};
                            if (!Has(shape,q)) continue;
                            const auto j=Index(q);
                            if (labels[i]!=labels[j] && depth[i]<=depth[j]) { trim[i]=1; break; }
                        }
                    }
                } else if (depth[i]==1) {
                    for (int v=-gap;v<=gap;++v) for (int u=-gap;u<=gap;++u) {
                        const auto q=p+Point{u,v};
                        if (!Has(shape,q) || labels[i]==labels[Index(q)]) continue;
                        if (std::max(std::abs(u),std::abs(v))+depth[Index(q)]<=gap+1)
                            trim[Index(q)]=1;
                    }
                }
            }
            for (std::size_t i=0;i<count_;++i) if (trim[i]) shape[i]=0;
            shape=supported(shape);
            const auto original=water ? labels : std::vector<int>{};
            parts=partition();
            if (water) {
                // A medial cut can split one lake into two bodies which
                // never competed for clearance. Within each former lake
                // allocate the new banks by area, retaining detached arms
                // only where both aprons still fit.
                std::map<int,int> siblings;
                for (const auto& part:parts) ++siblings[original[Index(part.front())]];
                std::vector<int> order;
                for (int i=0;i<int(parts.size());++i)
                    if (siblings[original[Index(parts[i].front())]]>1) order.push_back(i);
                std::ranges::stable_sort(order,[&](int i,int j){return parts[i].size()>parts[j].size();});
                std::vector<bool> kept(parts.size());
                for (int i:order) {
                    const bool conflict=std::ranges::any_of(parts[i],[&](Point p) {
                        for (int v=-gap;v<=gap;++v) {
                            const int radius=std::min(gap,3*ShoreClearance+2-std::abs(v));
                            for (int u=-radius;u<=radius;++u) {
                                const auto q=p+Point{u,v};
                                if (Has(shape,q) && original[Index(q)]==original[Index(p)] &&
                                    kept[labels[Index(q)]]) return true;
                            }
                        }
                        return false;
                    });
                    kept[i]=!conflict;
                    if (conflict) for (auto p:parts[i]) shape[Index(p)]=0;
                }
                if (!order.empty()) parts=partition();
            }
        }

        if (!water) {
            // Supporting squares can meet at a single corner. Give
            // their shared neck the same room as a lowland passage,
            // without growing through a reserved clearing or apron.
            auto outside=complement(shape);
            WidenNecks(outside,{},support);
            shape=complement(std::move(outside));
            // The diamond includes one extra diagonal on its far side.
            // Rounding a low notch can leave it one cell short of that
            // edge, joining two open arcs in just one sector. Carry the
            // existing lip clearance through the last approach as well.
            // Nested shelves already have an inset from their parent.
            // Transferring the lower lip there would split short upper arcs.
            if (open && action.Exact() && !station.empty()) {
                // Only symmetry needs a common station. An isolated
                // point contact splits a face even on a single sector.
                if (action.Enabled() && !parent) for (std::size_t i=0;i<count_;++i)
                    if (!shape[station[i]]) shape[i]=0;
                if (pitch_==1) {
                    const auto high=[&](Point p){return Has(shape,p-origin);};
                    // A single tangent corner still splits an upper
                    // rim. Retract just the tip on a nested shelf,
                    // leaving its own open lips independent of the base.
                    for (auto p:TangentFrameTips(map,high,parent!=nullptr)) shape[Index(p-origin)]=0;
                }
            }
            if (open && !parent && pitch_==1) {
                const auto high=[&](Point p){return Has(shape,p-origin);};
                const auto free=[&](Point p){return Has(support,p-origin);};
                for (auto p:PlayableFrameSkirts(map,action,4,high,free)) shape[Index(p-origin)]=1;
            }
            parts=partition();
            if (open && pitch_==1 && action.Exact() &&
                SmoothFrameRecesses(map,action,origin,shape,support,labels,minimumFace,4*stats.tier))
                parts=partition();
            // Check a nested shelf at its own projected elevation. An
            // outer edge can be visible on one turn and completely hidden
            // on its peer even though the base of both shelves is live.
            if (open && pitch_==1 && action.Exact() && action.Enabled() &&
                CompleteFrameLandings(map,action,origin,shape,support,parts,labels,minimumFace,4*stats.tier,supportsUpper))
                parts=partition();
        }
        if (pitch_==1 && action.Exact() && action.Enabled() && !station.empty() &&
            AlignFrameContacts(map,action,origin,shape,support,station)) parts=partition();
        if (open && !water && pitch_==1 && action.Exact() && action.Enabled()) {
            const auto tips=DetachedFrameTips(map,action,[&](Point p){return Has(shape,p-origin);},4*stats.tier);
            for (auto p:tips) shape[Index(p-origin)]=0;
            if (!tips.empty()) parts=partition();
        }
        if (open && !water && pitch_==1 && action.Exact() && (parent || supportsUpper)) {
            const int level=4*(stats.tier+1);
            const auto high=[&](Point p){return Has(shape,p-origin);};
            const auto free=[&](Point p){return Has(support,p-origin);};
            const auto extend=[&](const std::vector<Point>& added) {
                if (added.empty()) return;
                for (auto p:added) shape[Index(p-origin)]=1;
                auto extended=partition();
                // A strip must never absorb a separate face, even where
                // only the supporting square touches that face.
                if (extended.size()<parts.size()) {
                    for (auto p:added) shape[Index(p-origin)]=0;
                    parts=partition();
                } else parts=std::move(extended);
            };
            if (supportsUpper) {
                const auto section=Interior(shape,MinimumPlateauSection,seed,false);
                const auto inset=[&](Point p){return Has(section,p-origin);};
                extend(FrameSkirtFootings(map,action,level+4,inset,high,free));
            }
            if (parent) {
                // A decorative setback may yield to the playable strip.
                // The parent's physical clearance and reservations cannot.
                Mask mandatory;
                const auto fits=[&](Point p) {
                    if (free(p)) return true;
                    if (mandatory.empty()) mandatory=Interior(SamplesInside(*parent),MinimumPlateauSection,seed,false);
                    return Has(mandatory,p-origin) && eligible(p);
                };
                extend(PlayableFrameSkirts(map,action,level,high,fits));
                extend(CompleteFrameFronts(map,action,level-4,high,fits));
            }
        }
        if (open && !water && pitch_==1 && action.Enabled() && action.Exact()) {
            // A grazing shelf may touch the shorter diagonal in only
            // some sectors. Keep an outer contact only when that contact
            // exists at every in-map image. Where a notch reaches the
            // shorter edge, continue it through the extra outer row.
            std::vector<Point> retreat;
            const auto high=[&](Point p){return Has(shape,p-origin);};
            for(int y=1;y<map.Extent();++y) {
                const auto [lo,hi]=map.AxisRange(y);
                for(int x:{lo,hi}) {
                    const Point p{x,y};
                    if (!map.Contains(p)) continue;
                    for(int k=1;k<action.order;++k) {
                        const auto q=action.Map(p,k);
                        if (!map.Contains(q) || !high(p) || high(q)) continue;
                        if (std::ranges::any_of(Direction,[&](Point d){return !map.Contains(q+d);})) continue;
                        retreat.push_back(p);
                        for (auto d:Direction) if (map.Contains(p+d) && high(p+d) &&
                            !map.InsideLocalSize(p+d,4*stats.tier)) retreat.push_back(p+d);
                    }
                    if (high(p)) continue;
                    for (auto d:Direction) if (!map.Contains(p+d)) {
                        for(int k=1;k<action.order;++k) {
                            const auto q=action.Map(p+d,k);
                            if (map.Contains(q) && high(q) && !high(action.Map(p,k))) retreat.push_back(q);
                        }
                    }
                }
            }
            for(auto p:retreat) shape[Index(p-origin)]=0;
            if(!retreat.empty()) parts=partition();
            const auto tips=UnevenFrameContacts(map,action,[&](Point p){return Has(shape,p-origin);});
            for (auto p:tips) shape[Index(p-origin)]=0;
            if (!tips.empty()) parts=partition();
        }
        stats.spaced=visibleArea();
        // Identify a face by the overlap of its entire projected interior.
        // A shared hub maps to itself only if its interior really does.
        const int n=int(parts.size());
        std::vector<int> next(n,-1),output(n,-1);
        for (int i=0;i<n;++i) {
            const auto& part=parts[i];
            std::vector<int> cover(n);
            int visible=0,area=0;
            Point first=part.front()+origin;
            for (auto p:part) {
                if (open && !map.Contains(p+origin)) continue;
                if (!area++) first=p+origin;
                const auto q=projected(p,1);
                if (Has(shape,q) && (!open || map.Contains(q+origin))) ++cover[labels[Index(q)]];
                if (!exterior(q) || (!open && Has(shape,q))) ++visible;
            }
            const auto best=std::ranges::max_element(cover);
            if (area>=(water ? MinimumConnectedRegionArea : minimumFace) && 2*(*best)>visible) {
                // An exterior continuation may be broad while its visible
                // tip cannot seat a landing. Check before linking peers so
                // the remaining members cannot reference a missing face.
                bool hasLanding=true;
                if (!water) {
                    std::vector<RegionSpan> cells;
                    cells.reserve(area);
                    for (auto local:part) {
                        const auto p=local+origin;
                        if (map.Contains(p)) cells.push_back({p.y,p.x,p.x+1});
                    }
                    hasLanding=RoomCentre(UnionRegionSpans(std::move(cells)),action.center,
                        MinimumPlateauSection).has_value();
                }
                if (hasLanding) next[i]=int(best-cover.begin());
            }
            stats.faces.push_back({first,area,visible,*best,next[i],-1});
        }
        FreeComposition::Bands bands;
        Mask selected(count_);
        for (int i=0;i<n;++i) {
            int peer=i;
            for (int k=0;k<action.order && peer>=0;++k) peer=next[peer];
            if (peer!=i) continue;
            for (auto p:parts[i]) selected[Index(p)]=1;
            auto rims=Outline(selected,water ? InteriorSide::Left : InteriorSide::Right);
            for (auto p:parts[i]) selected[Index(p)]=0;
            output[i]=int(bands.size());
            stats.faces[i].output=output[i];
            stats.grouped+=stats.faces[i].area;
            bands.push_back({std::move(rims),next[i]});
        }
        for (auto& band:bands) band.next=output.at(band.next);
        return bands;
    }

    Landform SelectBasin(const HeightField& map,std::uint32_t seed,int target,int openSide,
        const std::function<bool(Point)>& allowed,const LandformPreference& preference) const
    {
        Mask support(count_);
        std::vector<int> coverage(count_);
        constexpr int margin=8;
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            const auto box=CellBounds({x,y});
            const std::array<int,4> rim{{box.left-box.bottom+map.Width(), map.Width()-box.right+box.top,
                box.left+box.top-map.Width()-1, map.Width()+2*map.Height()-box.right-box.bottom+2}};
            bool eligible=true;
            for (int edge=0; edge<4; ++edge) if (edge!=openSide && rim[edge]<margin) eligible=false;
            if (!eligible || (allowed && !allowed({box.left,box.top}))) continue;
            const auto index=Index({x,y});
            for (int yy=box.top; yy<box.bottom; ++yy) for (int xx=box.left; xx<box.right; ++xx)
                coverage[index]+=map.Contains({xx,yy});
            support[index]=coverage[index]>0;
        }
        auto rims=Outline(SelectShape(support,seed,coverage,target,{},nullptr,preference),InteriorSide::Left);
        // A basin owns no unplanned islet smaller than the smallest
        // walkable region. Never cover a reserved interior in doing this.
        std::erase_if(rims,[&](const Contour& rim) {
            const auto area=TwiceDirectedArea(rim.Edges());
            if (area<=0 || area>=2*MinimumConnectedRegionArea) return false;
            if (allowed) for (auto row : MapInterior(map,{rim}))
                for (int x=row.first;x<row.past;++x) if (!allowed({x,row.y})) return false;
            return true;
        });
        return rims;
    }

    // Choose the sampling lattice before drawing the landform.
    // Full coarse samples can miss all of a legal anchored section.
    template<typename CanUse>
    bool HoldsAnchor(std::span<const RegionSpan> required,CanUse canUse,const HeightField& map,int target) const
    {
        if (required.empty()) return true;
        if (columns_<3 || rows_<3) return false;
        Mask support(count_);
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x)
            support[Index({x,y})]=canUse(CellBounds({x,y}));
        // Only samples that can survive the cross-section clip count.
        // A partly visible sample contributes just its in-map cells.
        const auto cells=SupportedCells(support);
        bool anchored=false;
        int available=0;
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            if (!cells[Index({x,y})]) continue;
            const auto box=CellBounds({x,y});
            for (int row=box.top; row<box.bottom; ++row) {
                const auto [a,b]=map.AxisRange(row);
                const int lo=std::max(a,box.left),past=std::min(b+1,box.right);
                if (lo>=past) continue;
                available+=past-lo;
                anchored|=std::ranges::any_of(required,[&](RegionSpan r) {
                    return r.y==row && r.first<past && r.past>lo;
                });
            }
            if (anchored && available>=target) return true;
        }
        return false;
    }

    template<typename CanUse>
    Landform SelectPlateau(std::uint32_t seed,CanUse canUse,const HeightField& boundary,int target,
        std::span<const RegionSpan> required={},const LandformPreference& preference={},int maximum=0) const
    {
        Mask support(count_);
        std::vector<int> coverage(target ? count_ : 0);
        std::vector<Point> anchors;
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            const auto cell=Index({x,y});
            const auto box=CellBounds({x,y});
            support[cell]=canUse(box);
            if (!support[cell]) continue;
            const bool anchored=std::ranges::any_of(required,[&](RegionSpan row) {
                return box.top<=row.y && row.y<box.bottom && row.first<box.right && row.past>box.left;
            });
            if (anchored) anchors.push_back({x,y});
            else if (!required.empty()) {
                // Keep mandatory plots, even near the playable skirt.
                // Only shape the extra growth around a closed plot.
                const Point at{box.left,box.top};
                if (!boundary.FitsInteriorShelf(at,0,4,3*MinimumPlateauSection) &&
                    boundary.FitsInteriorShelf(at,0,4) &&
                    !boundary.FitsInteriorShelf(at,0,4,MinimumPlateauSection+FrameShoulder(at,seed))) {
                    support[cell]=0;
                    continue;
                }
            }
            if (!target) continue;
            for (int yy=box.top; yy<box.bottom; ++yy) for (int xx=box.left; xx<box.right; ++xx)
                coverage[cell]+=boundary.Contains({xx,yy});
        }
        std::vector<double> scores;
        auto samples=SelectShape(support,seed,coverage,target,anchors,nullptr,preference,maximum ? &scores : nullptr);
        if (samples.empty()) return {};
        if (preference && !anchors.empty()) WidenNecks(samples,anchors);
        if (!std::ranges::all_of(support,[](auto cell) { return cell!=0; })) {
            samples=KeepMainLandform(SupportedCells(samples,SupportWidth()),support);
            if (samples.empty()) return {};
        }
        if (maximum && target) FitArea(samples,anchors,required,coverage,scores,maximum);
        return Outline(samples,InteriorSide::Right);
    }

    template<typename CanUse>
    Landform ClipPlateau(const Landform& plateau,CanUse canUse,Landform* banks=nullptr) const
    {
        auto support=SamplesInside(plateau);
        bool changed=false;
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            auto& sample=support[Index({x,y})];
            if (sample && !canUse(CellBounds({x,y}))) {
                sample=0;
                changed=true;
            }
        }
        return changed ? SupportedPlateau(support,support,banks) : plateau;
    }

    Landform Pit(const Landform& parent,std::uint32_t seed) const
    {
        const auto available=Interior(SamplesInside(parent),8/pitch_,seed);
        auto basin=SelectShape(available,seed);
        if (basin.empty()) return {};
        // An enclosed lower shelf loses ground to the inside of the
        // wall on every side. Give the principal floor space for an
        // approach and its receiving room before drawing its contour.
        const int width=(2*MinimumPlateauSection+pitch_-1)/pitch_;
        Point start{};
        int best=0;
        EachSquare(available,width,[&](Point p) {
            int retained=0;
            for (int y=0;y<width;++y) for (int x=0;x<width;++x)
                retained+=Has(basin,p+Point{x,y});
            if (retained>best) { best=retained; start=p; }
        });
        if (!best) return {};
        for (int y=0;y<width;++y) for (int x=0;x<width;++x) basin[Index(start+Point{x,y})]=1;
        return Outline(basin,InteriorSide::Left);
    }

    std::vector<Landform> Peaks(const Landform& parent,int inset,std::uint32_t seed,bool split=true) const
    {
        std::vector<Landform> rims;
        // Use one isolevel across the entire parent. Additional peaks
        // are disconnected regions of that same field, never two halves
        // produced by a predetermined partition of the long axis.
        const auto support=Interior(SamplesInside(parent),4*inset/pitch_,seed);
        std::vector<Mask> secondary;
        const auto main=SelectShape(support,seed,{},0,{},split ? &secondary : nullptr);
        if (!main.empty()) rims.push_back(Outline(main,InteriorSide::Right));
        for (const auto& island : secondary) rims.push_back(Outline(island,InteriorSide::Right));
        return rims;
    }

    // The diamond has a spare diagonal on one side. A closed island or
    // summit can meet the frame after rotation even when the two outlines
    // overlap almost everywhere. Mark the exterior components on both
    // sides of the proposal. Only at a disputed contact, extend the common
    // interior section through the same end strip used to sample the noise.
    bool AlignFrameContacts(const MapDomain& map,const MapSymmetry& action,Point origin,
        Mask& shape,const Mask& support,std::span<const std::size_t> station) const
    {
        Mask exterior(count_);
        std::vector<Point> queue;
        const auto offer=[&](Point p) {
            if (p.x<0 || p.x>=columns_ || p.y<0 || p.y>=rows_ || exterior[Index(p)]) return;
            exterior[Index(p)]=1;
            queue.push_back(p);
        };
        for (int y=1;y<map.Extent();++y) {
            const auto [a,b]=map.AxisRange(y);
            if (a>b) continue;
            for (int x:{a,b}) offer(Point{x,y}-origin);
        }
        for (std::size_t i=0;i<queue.size();++i) {
            const auto p=queue[i];
            for (auto d:Direction) {
                const auto q=p+d;
                if (map.Contains(q+origin) && Has(shape,q)==Has(shape,p)) offer(q);
            }
        }
        const auto at=[&](std::size_t i){return Point{int(i%columns_),int(i/columns_)};};
        Mask disputed;
        for (std::size_t i=0;i<count_;++i) if (station[i]!=i && support[i]) {
            const auto p=at(station[i]);
            if (!map.Contains(p+origin)) continue;
            for (int k=1;k<action.order;++k) {
                const auto q=action.Map(p+origin,k)-origin;
                if (!map.Contains(q+origin) || !Has(support,q) || Has(shape,p)!=Has(shape,q) ||
                    exterior[Index(p)]==exterior[Index(q)]) continue;
                if (disputed.empty()) disputed.resize(count_);
                for (int j=0;j<action.order;++j) {
                    const auto image=action.Map(p+origin,j)-origin;
                    constexpr int w=MinimumPlateauSection;
                    for (int y=std::max(0,image.y-w);y<=std::min(rows_-1,image.y+w);++y)
                        for (int x=std::max(0,image.x-w);x<=std::min(columns_-1,image.x+w);++x)
                            disputed[Index({x,y})]=1;
                }
                break;
            }
        }
        if (disputed.empty()) return false;
        bool changed=false;
        for (std::size_t i=0;i<count_;++i) if (station[i]!=i && support[i] && disputed[i]) {
            const auto p=at(station[i]);
            if (!map.Contains(at(i)+origin)) continue;
            bool inside=shape[station[i]]!=0;
            for (int k=1;k<action.order && inside;++k) inside=Has(shape,action.Map(p+origin,k)-origin);
            if (bool(shape[i])!=inside) { shape[i]=inside; changed=true; }
        }
        return changed;
    }

private:
    // An edited parent can cut through a sample box. Only an intact
    // box is eligible for another tier. Include the off-map closure.
    Mask SamplesInside(const Landform& source) const
    {
        const auto rows=RegionCrossingsByRow(source,bounds_.Height(),bounds_.top);
        Mask support(count_);
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            const auto box=CellBounds({x,y});
            bool inside=true;
            for (int j=box.top; inside && j<box.bottom; ++j) {
                const auto& line=rows[j-bounds_.top];
                const auto exit=std::ranges::upper_bound(line,box.left);
                inside=(exit-line.begin())%2 && exit!=line.end() && *exit>=box.right;
            }
            support[Index({x,y})]=inside;
        }
        return support;
    }

    static constexpr std::array<Point,4> Block{{{0,0},{1,0},{0,1},{1,1}}};
    template<class Visit>
    void EachSquare(const Mask& mask,int width,Visit visit) const
    {
        // Track supported horizontal windows across consecutive rows.
        std::vector<int> heights(columns_);
        for (int y=0; y<rows_; ++y) {
            int run=0;
            for (int x=0; x<columns_; ++x) {
                run=Has(mask,{x,y}) ? run+1 : 0;
                heights[x]=run>=width ? heights[x]+1 : 0;
                if (heights[x]<width) continue;
                visit(Point{x-width+1,y-width+1});
            }
        }
    }

    Mask SupportedCells(const Mask& mask,int width=2) const
    {
        Mask supported(count_);
        EachSquare(mask,width,[&](Point p) {
            for (int dy=0;dy<width;++dy) for (int dx=0;dx<width;++dx)
                supported[Index(p+Point{dx,dy})]=1;
        });
        return supported;
    }

    // The low side of a shelf cut by the diamond can itself become a
    // separate room. Treat it like a face during the noise survey, before
    // there are any named curves or ports. A shallow bite in one shoulder
    // must not create an access obligation on just a subset of its turns.
    bool SmoothFrameRecesses(const MapDomain& map,const MapSymmetry& action,Point origin,
        Mask& shape,const Mask& support,const std::vector<int>& labels,int minimum,int datum) const
    {
        std::vector<int> pocket(count_,-1);
        std::vector<std::vector<Point>> parts;
        for (int y=1;y<map.Extent();++y) {
            const auto [a,b]=map.AxisRange(y);
            if (a>b) continue;
            for (int x:{a,b}) {
                const auto start=Point{x,y}-origin;
                if (!Has(support,start) || Has(shape,start) || pocket[Index(start)]>=0) continue;
                const int id=int(parts.size());
                auto& cells=parts.emplace_back(1,start);
                pocket[Index(start)]=id;
                int owner=-1;
                bool free=true;
                for (std::size_t i=0;i<cells.size();++i) for (auto d:Direction) {
                    const auto q=cells[i]+d;
                    if (Has(shape,q)) {
                        if (owner>=0 && owner!=labels[Index(q)]) free=false;
                        owner=labels[Index(q)];
                    } else if (map.Contains(q+origin)) {
                        if (!Has(support,q)) free=false;
                        else if (pocket[Index(q)]<0) {
                            pocket[Index(q)]=id;
                            cells.push_back(q);
                        }
                    }
                }
                if (!free || owner<0) cells.clear();
            }
        }
        // Require a complete permutation. One protected station, a second
        // shelf, or a passage to a real lowland vetoes the entire group.
        const int n=int(parts.size());
        std::vector<int> peer(n,-1),visible(n);
        for (int i=0;i<n;++i) for (auto p:parts[i]) {
            visible[i]+=map.InsideLocalSize(p+origin,datum);
            const auto q=action.Map(p+origin)-origin;
            if (!map.Contains(q+origin) || Has(shape,q)) continue;
            if (!Has(support,q) || pocket[Index(q)]<0 ||
                (peer[i]>=0 && peer[i]!=pocket[Index(q)])) {peer[i]=-1;break;}
            peer[i]=pocket[Index(q)];
        }
        bool changed=false;
        for (int i=0;i<n;++i) {
            int j=i,most=0,least=minimum,size=0;
            for (int k=0;k<action.order && j>=0;++k,j=peer[j]) {
                most=std::max(most,visible[j]);
                least=std::min(least,visible[j]);
                size=std::max(size,int(parts[j].size()));
            }
            if (j!=i) continue;
            const bool outside=!most && size<=MaximumDiscardedLoopArea;
            const bool partial=most>=MinimumConnectedRegionArea && least<MinimumConnectedRegionArea && most<minimum;
            if (!outside && !partial) continue;
            for (auto p:parts[i]) shape[Index(p)]=1;
            changed=true;
        }
        return changed;
    }

    // A visible edge can lie entirely outside LocalSize on the raised
    // side of one turn. A wide physical outline is not evidence that
    // the two landing levels have a common section. Extend only affected
    // first-tier lips into their own available room before pairing rims.
    bool CompleteFrameLandings(const MapDomain& map,const MapSymmetry& action,Point origin,
        Mask& shape,const Mask& support,const std::vector<std::vector<Point>>& parts,
        const std::vector<int>& labels,int minimum,int datum,bool supportsUpper) const
    {
        Mask deficient(parts.size()),child;
        for (std::size_t id=0;id<parts.size();++id) {
            const auto& part=parts[id];
            if (int(part.size())<minimum) continue;
            int area=0;
            bool outer=false;
            std::vector<RegionSpan> shared;
            for (auto local:part) {
                const auto p=local+origin;
                if (!map.Contains(p)) continue;
                ++area;
                bool live=true;
                for (int k=0;k<action.order && live;++k) {
                    const auto q=action.Map(p,k);
                    live=map.InsideLocalSize(q,datum) && map.InsideLocalSize(q,datum+4);
                }
                if (live) shared.push_back({p.y,p.x,p.x+1});
                else outer=true;
            }
            if (!outer || area<minimum) continue;
            deficient[id]=!RoomCentre(UnionRegionSpans(std::move(shared)),action.center,MinimumPlateauSection);
            // A second shelf inherits a full square inset from this base.
            // Only find room for it where that physical inset already exists.
            if (!deficient[id] && supportsUpper) {
                constexpr int pad=MinimumPlateauSection;
                if (child.empty()) child=Interior(shape,pad,0,false);
                std::vector<RegionSpan> inner,live;
                for (auto local:part) {
                    const auto p=local+origin;
                    if (!map.Contains(p) || !child[Index(local)]) continue;
                    bool fits=true;
                    inner.push_back({p.y,p.x,p.x+1});
                    for (int k=0;k<action.order && fits;++k) {
                        const auto q=action.Map(p,k);
                        fits=map.InsideLocalSize(q,datum+4) && map.InsideLocalSize(q,datum+8);
                    }
                    if (fits) live.push_back(inner.back());
                }
                deficient[id]=int(inner.size())>=minimum && RoomCentre(UnionRegionSpans(std::move(inner)),action.center,pad)
                    && !RoomCentre(UnionRegionSpans(std::move(live)),action.center,pad);
            }
        }
        if (std::ranges::none_of(deficient,[](auto v){return v;})) return false;

        // Grow the upper and lower apron together. Do not consume the
        // clearance of another substantial face or cross a planning claim.
        constexpr int reach=2*MinimumPlateauSection;
        auto owner=labels;
        std::vector<Point> queue;
        for (std::size_t id=0;id<parts.size();++id) {
            if (deficient[id]) queue.insert(queue.end(),parts[id].begin(),parts[id].end());
            else if (int(parts[id].size())<minimum) for (auto p:parts[id]) owner[Index(p)]=-1;
        }
        Mask room=shape;
        std::size_t first=0;
        for (int depth=1;depth<=reach && first<queue.size();++depth) {
            const auto last=queue.size();
            for (;first<last;++first) {
                const auto p=queue[first];
                for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
                    const auto q=p+Point{dx,dy};
                    if (!Has(support,q) || owner[Index(q)]>=0 || !map.Contains(q+origin)) continue;
                    owner[Index(q)]=owner[Index(p)];
                    queue.push_back(q);
                    room[Index(q)]=1;
                }
            }
        }
        for (auto p:queue) if (!shape[Index(p)]) {
            for (int y=-MinimumPlateauSection;y<=MinimumPlateauSection;++y)
                for (int x=-MinimumPlateauSection;x<=MinimumPlateauSection;++x) {
                    const auto q=p+Point{x,y};
                    if (Has(room,q) && owner[Index(q)]>=0 && owner[Index(q)]!=owner[Index(p)])
                        room[Index(p)]=0;
                }
        }
        const auto sections=SupportedCells(room,MinimumPlateauSection);
        for (auto p:queue) if (!shape[Index(p)] && sections[Index(p)]) {
            bool complete=true;
            for (int k=1;k<action.order && complete;++k)
                complete=Has(sections,action.Map(p+origin,k)-origin);
            if (complete) shape[Index(p)]=1;
        }
        return true;
    }

    // Union of the round sections fitting on one side of the isolevel.
    // A square would impose four favoured bearings on a six/eight-way
    // composition. Sliding row intervals keep this O(area * radius).
    Mask RoundRoom(const Mask& room,int radius) const
    {
        std::vector<int> half;
        for (int d=-radius;d<=radius;++d)
            half.push_back(int(std::sqrt(radius*radius-d*d)));
        std::vector<int> run(count_),delta(count_);
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            const auto i=Index({x,y});
            if (room[i]) run[i]=1+(x ? run[i-1] : 0);
        }
        for (int y=radius;y<rows_-radius;++y) for (int x=radius;x<columns_-radius;++x) {
            if (!room[Index({x,y})]) continue;
            const auto fits=[&] {
                for (int j=-radius;j<=radius;++j) {
                    const int w=half[j+radius];
                    if (run[Index({x+w,y+j})]<2*w+1) return false;
                }
                return true;
            };
            if (!fits()) continue;
            for (int j=-radius;j<=radius;++j) {
                const int w=half[j+radius];
                ++delta[Index({x-w,y+j})];
                if (x+w+1<columns_) --delta[Index({x+w+1,y+j})];
            }
        }
        Mask result(count_);
        for (int y=0;y<rows_;++y) {
            int depth=0;
            for (int x=0;x<columns_;++x) {
                const auto i=Index({x,y});
                depth+=delta[i];
                result[i]=depth>0;
            }
        }
        return result;
    }

    // A square that can stand on each side of a bend may still be
    // unable to pass through it. Label translations of one whole
    // cross-section first. Expanding the footprints before this flood
    // would merge rooms at a staggered throat narrower than the square.
    std::vector<int> OpenRooms(const Mask& open,int width,Mask& seam) const
    {
        Mask positions(count_);
        EachSquare(open,width,[&](Point p){positions[Index(p)]=1;});
        std::vector<int> owners(count_),seen(count_);
        std::vector<Point> queue,room;
        int id=0;
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            const Point start{x,y};
            if (!Has(positions,start)) continue;
            ++id;
            positions[Index(start)]=0;
            queue.assign(1,start);
            room.clear();
            for (std::size_t k=0;k<queue.size();++k) {
                const auto at=queue[k];
                for (auto d : Direction) if (Has(positions,at+d)) {
                    positions[Index(at+d)]=0;
                    queue.push_back(at+d);
                }
                for (int dy=0;dy<width;++dy) for (int dx=0;dx<width;++dx) {
                    const auto p=at+Point{dx,dy};
                    if (seen[Index(p)]==id) continue;
                    seen[Index(p)]=id;
                    room.push_back(p);
                }
            }
            if (room.size()*pitch_*pitch_<MinimumConnectedRegionArea) continue;
            for (auto p : room) {
                auto& owner=owners[Index(p)];
                if (owner) seam[Index(p)]=1;
                else owner=id;
            }
        }
        return owners;
    }

    // One consecutive run on each side of the point. A diagonal touch
    // alone cannot carry a land connection or an opening.
    bool SimpleEdge(const Mask& land,Point p) const
    {
        int turns=0,neighbors=0;
        bool last=Has(land,p+GridStep(FacingFromOctant(7)));
        for (int i=0;i<8;++i) {
            const auto here=Has(land,p+GridStep(FacingFromOctant(i)));
            turns+=here!=last;
            if (!(i%2)) neighbors+=here;
            last=here;
        }
        return turns==2 && neighbors>0 && neighbors<4;
    }

    // Several separated anchors can meet late in the ranked flood. At
    // that point area spent growing free branches may exceed the budget.
    // Peel only expendable leaves of the SAME growth, before tracing a
    // rim. Preserve connectivity of the shape and of the translations
    // of a full supporting square. No path between the anchors is frozen.
    void FitArea(Mask& land,std::span<const Point> anchors,std::span<const RegionSpan> required,
        std::span<const int> coverage,std::span<const double> scores,int maximum) const
    {
        int total=0;
        for (std::size_t i=0;i<count_;++i) if (land[i]) total+=coverage[i];
        // An exact anchor can fall between clipped coarse samples.
        // Those cells will be included by the final union either way.
        for (auto [y,first,past] : required) for (int x=first;x<past;++x)
            if (x<bounds_.left || y<bounds_.top ||
                !Has(land,{(x-bounds_.left)/pitch_,(y-bounds_.top)/pitch_})) ++total;
        if (total<=maximum) return;
        const int width=SupportWidth();
        Mask held(count_),origins(count_),queued(count_);
        for (auto p : anchors) held[Index(p)]=1;
        std::vector<int> owned(count_);
        const auto square=[&](Point corner,auto visit) {
            for (int y=0;y<width;++y) for (int x=0;x<width;++x)
                if (!visit(corner+Point{x,y})) return false;
            return true;
        };
        EachSquare(land,width,[&](Point p) {
            origins[Index(p)]=1;
            square(p,[&](Point q){++owned[Index(q)]; return true;});
        });
        const auto rank=[&](Point p){return std::pair{scores[Index(p+Point{width/2,width/2})],p};};
        const auto later=[&](Point a,Point b){return rank(a)>rank(b);};
        std::priority_queue<Point,std::vector<Point>,decltype(later)> tips(later);
        const auto offer=[&](Point p) {
            if (!Has(origins,p) || Has(queued,p) || !SimpleEdge(origins,p)) return;
            queued[Index(p)]=1;
            tips.push(p);
        };
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) offer({x,y});
        while (total>maximum && !tips.empty()) {
            const auto p=tips.top();
            tips.pop();
            queued[Index(p)]=0;
            if (!SimpleEdge(origins,p)) continue;
            // Charge the union. One position may leave without changing
            // the footprint at all, until its last overlap is withdrawn.
            if (!square(p,[&](Point q){return !Has(held,q) || owned[Index(q)]>1;})) continue;
            origins[Index(p)]=0;
            square(p,[&](Point q) {
                const auto i=Index(q);
                if (!--owned[i]) {
                    land[i]=0;
                    total-=coverage[i];
                }
                return true;
            });
            for (int i=0;i<8;++i) offer(p+GridStep(FacingFromOctant(i)));
        }
    }

    // Widen only where substantial rooms meet. Their footprints
    // can overlap, touch, or be linked by unsupported open samples.
    // This remains a noise envelope, with no terrain or route bound.
    void WidenNecks(Mask& land,std::span<const Point> anchors,const Mask& allowed={}) const
    {
        if (land.empty()) return;
        Mask open(count_),seam(count_);
        for (std::size_t i=0;i<count_;++i) open[i]=!land[i];
        const int width=SupportWidth();
        const auto rooms=OpenRooms(open,width,seam);
        std::vector<Point> cells,necks;
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            const Point p{x,y};
            const auto start=Index(p);
            if (!open[start]) continue;
            if (rooms[start]) {
                if (seam[start] || std::ranges::any_of(Direction,[&](Point d){
                    return Has(open,p+d) && rooms[Index(p+d)] && rooms[Index(p+d)]!=rooms[start];
                })) necks.push_back(p);
                continue;
            }
            open[start]=0;
            cells.assign(1,p);
            int neighbor=0;
            bool joins=false;
            for (std::size_t k=0;k<cells.size();++k) for (auto d : Direction) {
                const auto q=cells[k]+d;
                if (!Has(open,q)) continue;
                const int other=rooms[Index(q)];
                if (other) {
                    if (neighbor && neighbor!=other) joins=true;
                    neighbor=other;
                } else {
                    open[Index(q)]=0;
                    cells.push_back(q);
                }
            }
            if (joins) necks.insert(necks.end(),cells.begin(),cells.end());
        }
        if (necks.empty()) return;
        std::vector<bool> held(count_);
        for (auto p : anchors) held[Index(p)]=true;
        for (int radius=0;radius<width/2 && !necks.empty();++radius) {
            cells.clear();
            for (auto p : necks) for (int i=0;i<8;++i) {
                const auto q=p+GridStep(i);
                if (!Has(land,q) || held[Index(q)] || (!allowed.empty() && !Has(allowed,q)) ||
                    !SimpleEdge(land,q)) continue;
                land[Index(q)]=0;
                cells.push_back(q);
            }
            necks.swap(cells);
        }
    }

    Landform SupportedPlateau(const Mask& mask,const Mask& support,std::vector<Contour>* banks=nullptr) const
    {
        auto supported=SupportedCells(mask,SupportWidth());
        auto main=KeepMainLandform(supported,support);
        if (main.empty()) return {};
        // Both sides of a river can support the same original plateau.
        // Keep all supported components for the cut, and just the main
        // one for an ordinary plateau without junctions.
        if (banks) {
            for (std::size_t i=0; i<count_; ++i) supported[i]|=main[i];
            if (supported!=main) *banks=Outline(supported,InteriorSide::Right);
        }
        return Outline(main,InteriorSide::Right);
    }

    Bounds Extent(const Mask& support) const
    {
        Bounds area{columns_,rows_,0,0};
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            if (!Has(support,{x,y})) continue;
            area.left=std::min(area.left,x);
            area.top=std::min(area.top,y);
            area.right=std::max(area.right,x+1);
            area.bottom=std::max(area.bottom,y+1);
        }
        return area;
    }

    // Distance in sampling steps to the nearest unusable interval.
    // The same fade used at a rectangular noise window should also
    // follow the edge of the actual room, including a neighbouring
    // inlet or a tilted LocalSize border. Never turn the score into an
    // exclusion: an anchor can still reach the edge of its envelope.
    std::vector<int> RoomMargin(const Mask& support) const
    {
        std::vector<int> depth(count_);
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            const auto i=Index({x,y});
            if (support[i]) depth[i]=1+std::min(x ? depth[i-1] : 0,y ? depth[i-columns_] : 0);
        }
        for (int y=rows_;y-->0;) for (int x=columns_;x-->0;) {
            const auto i=Index({x,y});
            depth[i]=std::min(depth[i],1+std::min(x+1<columns_ ? depth[i+1] : 0,
                y+1<rows_ ? depth[i+columns_] : 0));
        }
        return depth;
    }

    Mask SelectShape(const Mask& support,std::uint32_t seed,const std::vector<int>& coverage={},int target=0,
        std::span<const Point> anchors={},std::vector<Mask>* secondary=nullptr,
        const LandformPreference& preference={},std::vector<double>* priorities=nullptr,double roughness=1.,
        int separation=4) const
    {
        const auto area=Extent(support);
        if (area.Width()<3 || area.Height()<3) return {};
        const int span=std::min(area.Width(),area.Height())*pitch_;
        const ReliefNoise noise{std::clamp(.82*span,17.,88.),seed};
        const double border=FadeWidth(span);
        std::vector<double> scores(count_);
        std::vector<double> values;
        Mask result(count_);
        const auto margin=preference ? RoomMargin(support) : std::vector<int>{};
        for (int y=area.top; y<area.bottom; ++y) for (int x=area.left; x<area.right; ++x) {
            const Point at{x,y};
            if (!Has(support,at)) continue;
            const auto box=CellBounds(at);
            const int clearance=margin.empty() ? std::min({box.left-bounds_.left,bounds_.right-box.right,
                box.top-bounds_.top,bounds_.bottom-box.bottom}) : (margin[Index(at)]-1)*pitch_;
            const double fade=std::max(0.,1-clearance/border);
            const double score=roughness*noise((box.left+box.right)*.5,(box.top+box.bottom)*.5)-.62*fade*fade;
            scores[Index(at)]=score+(preference ? preference({box.left,box.top}) : 0.);
            if (!target || secondary) values.push_back(scores[Index(at)]);
        }
        // A composite envelope has one area quota across all its peaks.
        // Flooding out of the strongest peak alone loses disconnected arms.
        if (!target || secondary) {
            const auto cutoff=values.begin()+(target ? values.size()-std::min(values.size(),std::size_t(target))
                : values.size()*Cutoff(seed)/100);
            std::nth_element(values.begin(),cutoff,values.end());
            for (std::size_t i=0; i<count_; ++i) result[i]=support[i] && scores[i]>=*cutoff;
        }
        // A natural terrace already meeting the core needs no regrowth.
        // Use the same full cross section as SupportedPlateau, since a
        // single touching sample can disappear when the rim is clipped.
        const bool attached=std::ranges::any_of(anchors,[&](Point p) {
            return std::ranges::any_of(Block,[&](Point offset) {
                return std::ranges::all_of(Block,[&](Point d) { return Has(result,p-offset+d); });
            });
        });
        if ((target && !secondary) || (!anchors.empty() && !attached)) {
            const bool bounded=target>0;
            if (!target) target=static_cast<int>(std::ranges::count(result,1));
            const auto rank=[&](Point at) { return std::pair{scores[Index(at)],at}; };
            const auto farther=[&](Point a,Point b) { return rank(a)<rank(b); };
            Point center{area.left,area.top};
            for (int y=area.top; y<area.bottom; ++y) for (int x=area.left; x<area.right; ++x) {
                const Point at{x,y};
                if (Has(support,at) && (!Has(support,center) || rank(center)<rank(at))) center=at;
            }
            std::priority_queue<Point,std::vector<Point>,decltype(farther)> frontier(farther);
            Mask queued(count_);
            result=Mask(count_);
            int areaTaken=0;
            // A shared face may have several disjoint cores. Flood from
            // all of them on the same noise field. Join fronts only if
            // the whole section that survives SupportedPlateau fits.
            // Count the union of their areas once, including overlaps.
            const bool join=preference && anchors.size()>1 && bounded;
            const int width=join ? SupportWidth() : 1;
            const auto section=[&](Point at,auto visit) {
                for (int y=0;y<width;++y) for (int x=0;x<width;++x)
                    if (!visit(at+Point{x-width/2,y-width/2})) return false;
                return true;
            };
            std::vector<int> roots(join ? count_ : 0,-1);
            int parts=0;
            const auto root=[&](int id) {
                while (roots[id]!=id) {
                    roots[id]=roots[roots[id]];
                    id=roots[id];
                }
                return id;
            };
            const auto include=[&](Point at) {
                const int id=int(Index(at));
                if (join) {
                    if (roots[id]>=0 || !section(at,[&](Point p){return Has(support,p);})) return;
                    roots[id]=id;
                    ++parts;
                } else if (Has(result,at)) return;
                section(at,[&](Point p) {
                    if (!Has(result,p)) {
                        result[Index(p)]=1;
                        areaTaken+=coverage.empty() ? 1 : coverage[Index(p)];
                    }
                    return true;
                });
                for (const auto step : Direction) {
                    const auto next=at+step;
                    if (!Has(support,next)) continue;
                    if (join && roots[Index(next)]>=0) {
                        const int peer=root(int(Index(next)));
                        if (peer!=id) { roots[peer]=id; --parts; }
                        continue;
                    }
                    if (Has(queued,next) || (!join && Has(result,next))) continue;
                    queued[Index(next)]=1;
                    frontier.push(next);
                }
            };
            if (anchors.empty()) include(center);
            Mask mandatory(join ? count_ : 0);
            if (join) for (auto at : anchors) mandatory[Index(at)]=1;
            for (const auto at : anchors) {
                if (join) {
                    // Only start complete sections inside a core. An
                    // outer half-width of forced growth would emboss
                    // each starting disk on the free contour.
                    if (section(at,[&](Point p){return Has(mandatory,p);})) include(at);
                    continue;
                }
                // A coarse block is free growth, not a mandatory cell.
                // The exact spans are joined by SelectAnchoredPlateau.
                if (bounded && (areaTaken>=target || Has(result,at))) continue;
                // Start with a supported cross section at every mandatory
                // anchor. The same condition is used when clipping a terrace.
                Point origin=at;
                double best=std::numeric_limits<double>::lowest();
                for (auto offset : Block) {
                    const auto corner=at-offset;
                    double score=0;
                    if (!std::ranges::all_of(Block,[&](Point d) {
                        if (!Has(support,corner+d)) return false;
                        score+=scores[Index(corner+d)];
                        return true;
                    })) continue;
                    if (score>best) { best=score; origin=corner; }
                }
                if (best!=std::numeric_limits<double>::lowest())
                    for (auto d : Block) include(origin+d);
            }
            // Clipped plateaus later lose every sample outside a
            // complete cross section. Charge the same visible area
            // here, while the original growth frontier is still live.
            // The untrimmed count is a cheap necessary condition.
            const bool clipped=bounded && !join && !anchors.empty() &&
                std::ranges::find(support,0)!=support.end();
            // Required spans are added at full resolution. In the growth
            // domain their supported sections can be disconnected, even
            // when those spans already join them. Once the quota is met,
            // only join components reachable by a full section. Otherwise
            // an unreachable partner drains the entire optional frontier.
            const auto reachableGroups=[&] {
                Mask open(count_);
                EachSquare(support,width,[&](Point p) {
                    open[Index(p+Point{width/2,width/2})]=1;
                });
                std::vector<Point> queue;
                int groups=0;
                for (auto p:anchors) {
                    if (roots[Index(p)]<0 || !Has(open,p)) continue;
                    ++groups;
                    queue.assign(1,p);
                    open[Index(p)]=0;
                    for (std::size_t k=0;k<queue.size();++k) for (auto d:Direction) {
                        const auto q=queue[k]+d;
                        if (!Has(open,q)) continue;
                        open[Index(q)]=0;
                        queue.push_back(q);
                    }
                }
                return groups;
            };
            int groups=0;
            const auto enough=[&] {
                if (areaTaken<target) return false;
                if (parts>1) {
                    if (!groups) groups=reachableGroups();
                    if (parts>groups) return false;
                }
                if (!clipped) return true;
                const auto surviving=SupportedCells(result,SupportWidth());
                int visible=0;
                for (std::size_t i=0;i<surviving.size();++i)
                    if (surviving[i]) visible+=coverage.empty() ? 1 : coverage[i];
                return visible>=target;
            };
            while (!frontier.empty() && !enough()) {
                const auto at=frontier.top();
                frontier.pop();
                include(at);
            }
        }

        // Close a diagonal pinch with the cell most consistent with the noise.
        // The support mask stays authoritative, even when it limits a turn.
        for (int y=area.top; y+1<area.bottom; ++y) for (int x=area.left; x+1<area.right; ++x) {
            const Point a{x,y}, b{x+1,y}, c{x,y+1}, d{x+1,y+1};
            const bool primary=Has(result,a) && Has(result,d) && !Has(result,b) && !Has(result,c);
            const bool other=Has(result,b) && Has(result,c) && !Has(result,a) && !Has(result,d);
            if (!primary && !other) continue;
            const Point first=primary ? b : a, second=primary ? c : d;
            const bool useFirst=Has(support,first) && (!Has(support,second) || scores[Index(first)]>=scores[Index(second)]);
            const Point fill=useFirst ? first : second;
            if (Has(support,fill)) result[Index(fill)]=1;
        }
        // Sampling pitch must not become the width of a viable ridge.
        // Preserve the exact structural core, which is united separately.
        if (anchors.empty()) {
            if (pitch_==1) {
                std::vector<RegionSpan> rows;
                for (int y=0; y<rows_; ++y) for (int x=0; x<columns_;) {
                    if (!Has(result,{x,y})) { ++x; continue; }
                    const int first=x;
                    while (Has(result,{x,y})) ++x;
                    rows.push_back({y,first,x});
                }
                VaryDiagonalRuns(rows,seed,[&](Point p) { return Has(support,p); });
                std::ranges::fill(result,std::uint8_t{});
                for (const auto row : rows) for (int x=row.first; x<row.past; ++x)
                    result[Index({x,row.y})]=1;
            }
            result=SupportedCells(result,(secondary && target ? MinimumPlateauSection : 4)/pitch_);
        }
        if (priorities) *priorities=std::move(scores);
        return KeepMainLandform(result,support,anchors,secondary,separation);
    }

    Mask Interior(const Mask& plateau,int clearance,std::uint32_t seed,bool vary=true,
        const MapDomain* frame=nullptr) const
    {
        // Compute square inset distances on the parent samples. Preserve
        // the mandatory shelf, but do not copy the lower rim onto the peak.
        std::vector<int> depth(count_);
        const auto distance=[&](Point p) { return Has(plateau,p) ? depth[Index(p)] : 0; };
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            if (!Has(plateau,{x,y})) continue;
            depth[Index({x,y})]=1+std::min({distance({x-1,y}),distance({x-1,y-1}),
                distance({x,y-1}),distance({x+1,y-1})});
        }
        Mask interior(count_);
        const ReliefNoise variation{19.,seed^0x7192d3adu};
        for (int y=rows_-1; y>=0; --y) for (int x=columns_-1; x>=0; --x) {
            auto& value=depth[Index({x,y})];
            if (!value) continue;
            value=std::min(value,1+std::min({distance({x+1,y}),distance({x-1,y+1}),
                distance({x,y+1}),distance({x+1,y+1})}));
            if (value<=clearance) continue;
            const auto p=CellBounds({x,y});
            // A parent cut from the domain also contains its invisible
            // straight closure. Do not echo it on the next terrace.
            if (frame && value<=clearance+MinimumPlateauSection) {
                const Point at{p.left,p.top};
                const int depthToFrame=std::min(frame->Width()-std::abs(at.x-at.y),
                    frame->Height()-std::abs(at.x+at.y-frame->Extent()));
                if (depthToFrame<=2*value && value<=clearance+FrameShoulder(at,seed)/2) continue;
            }
            const int extra=!vary || value>clearance+3 ? 0 :
                std::clamp(int(std::lround(1.+4*variation(p.left,p.top))),0,3);
            interior[Index({x,y})]=value>clearance+extra;
        }
        return interior;
    }

    Landform Outline(const Mask& mask,InteriorSide side) const
    {
        if (mask.empty()) return {};
        std::vector<RimEdge> edges;
        const auto append = [&](Point inside,int outward) {
            if (side==InteriorSide::Right) edges.push_back({inside,outward});
            else edges.push_back({inside+Direction[outward],outward^2});
        };
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            if (!Has(mask,{x,y})) continue;
            const auto [left,top,right,bottom]=CellBounds({x,y});
            if (!Has(mask,{x,y-1})) for (int q=left; q<right; ++q) append({q,top},0);
            if (!Has(mask,{x+1,y})) for (int q=top; q<bottom; ++q) append({right-1,q},1);
            if (!Has(mask,{x,y+1})) for (int q=left; q<right; ++q) append({q,bottom-1},2);
            if (!Has(mask,{x-1,y})) for (int q=top; q<bottom; ++q) append({left,q},3);
        }
        std::ranges::sort(edges,{},TraceOrder);
        return OrderEdges(edges);
    }

private:
    Bounds CellBounds(Point at) const
    {
        return {bounds_.left+at.x*bounds_.Width()/columns_,bounds_.top+at.y*bounds_.Height()/rows_,
            bounds_.left+(at.x+1)*bounds_.Width()/columns_,bounds_.top+(at.y+1)*bounds_.Height()/rows_};
    }

    std::size_t Index(Point at) const { return static_cast<std::size_t>(at.y)*columns_+at.x; }

    bool Has(const Mask& cells, Point at) const
    {
        return at.x>=0 && at.x<columns_ && at.y>=0 && at.y<rows_ && cells[Index(at)]!=0;
    }

    Mask KeepMainLandform(const Mask& mask,const Mask& support,std::span<const Point> anchors={},
        std::vector<Mask>* secondary=nullptr,int separation=4) const
    {
        Mask visited(count_),anchor(count_);
        for (auto p : anchors) anchor[Index(p)]=1;
        bool attached=false;
        std::vector<Point> main;
        std::vector<std::vector<Point>> others;
        std::vector<Point> queue;
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            const Point at{x,y};
            if (!Has(mask,at) || Has(visited,at)) continue;
            visited[Index(at)]=1;
            queue.assign(1,at);
            for (std::size_t i=0; i<queue.size(); ++i) for (const auto step : Direction) {
                const auto next=queue[i]+step;
                if (!Has(mask,next) || Has(visited,next)) continue;
                queue.push_back(next);
                visited[Index(next)]=1;
            }
            const bool meets=std::ranges::any_of(queue,[&](Point p){return Has(anchor,p);});
            if (std::pair{meets,queue.size()}>std::pair{attached,main.size()}) {
                main.swap(queue);
                attached=meets;
            }
            if (secondary && queue.size()>=MinimumMainPlateauArea) others.push_back(queue);
        }
        if (main.size()<4) return {};

        // Fill one-cell hollows and narrow inward notches in the sampled outline.
        // Purposeful pits are planned with their own closed contour.
        Mask result(count_);
        for (const auto at : main) result[Index(at)]=1;
        auto regularized=result;
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            const Point at{x,y};
            if (!Has(support,at) || Has(result,at)) continue;
            const auto neighbors=std::ranges::count_if(Direction,[&](Point step) { return Has(result,at+step); });
            if (neighbors>=3) regularized[Index(at)]=1;
        }

        // A threshold can isolate a low sample just behind a narrow
        // neck. Only close pockets wholly inside the available support.
        std::ranges::fill(visited,std::uint8_t{});
        for (int y=0; y<rows_; ++y) for (int x=0; x<columns_; ++x) {
            const Point at{x,y};
            if (!Has(support,at) || Has(regularized,at) || Has(visited,at)) continue;
            bool enclosed=true;
            queue.assign(1,at);
            visited[Index(at)]=1;
            for (std::size_t i=0; i<queue.size(); ++i) for (auto step : Direction) {
                const auto next=queue[i]+step;
                if (!Has(support,next)) { enclosed=false; continue; }
                if (Has(regularized,next) || Has(visited,next)) continue;
                queue.push_back(next);
                visited[Index(next)]=1;
            }
            if (enclosed && queue.size()*pitch_*pitch_<=MaximumDiscardedLoopArea)
                for (auto p : queue) regularized[Index(p)]=1;
        }
        if (!others.empty()) {
            std::ranges::sort(others,{},[](const auto& component) { return -int(component.size()); });
            Mask occupied=regularized;
            for (const auto& part : others) {
                const auto separate=[&](Point p) {
                    for (int dy=-separation; dy<=separation; ++dy) for (int dx=-separation; dx<=separation; ++dx)
                        if (Has(occupied,p+Point{dx,dy})) return false;
                    return true;
                };
                if (!std::ranges::all_of(part,separate)) continue;
                auto& peak=secondary->emplace_back(count_);
                for (auto p : part) occupied[Index(p)]=peak[Index(p)]=1;
            }
        }
        return regularized;
    }

    Bounds bounds_;
    int columns_, rows_;
    std::size_t count_;
    int pitch_;
};

void AppendPlateau(std::vector<RegionGuide>& regions,const NoiseRegion& region,
    std::vector<Contour> plateau,int top,std::mt19937& random,const std::vector<Contour>* support=nullptr)
{
    const auto base=regions.size();
    regions.push_back({0,4,std::move(plateau)});
    const auto& parent=support ? *support : regions.back().rims;
    if (parent.empty()) return;
    if (top==0) {
        auto pit=region.Pit(parent,random());
        if (!pit.empty()) regions.push_back({base,-4,std::move(pit)});
    } else if (top>=8) {
        const auto layerSeed=random();
        // Select the next tier only from the current supporting rims.
        const bool threeTiers=top==12;
        const int inset=threeTiers || layerSeed%3 ? 1 : 2;
        for (auto& summit : region.Peaks(parent,inset,layerSeed,!threeTiers)) {
            const auto shelf=regions.size();
            regions.push_back({base,4,std::move(summit)});
            if (threeTiers) {
                for (auto& peak : region.Peaks(regions[shelf].rims,1,random()))
                    regions.push_back({shelf,4,std::move(peak)});
            }
        }
    }
}

}

// The centre of a supported square is stable under small independent
// rim movements. Choose in physical map space. No projected mask or
// sampled height participates in this survey.
std::optional<Point> RoomCentre(std::span<const RegionSpan> rows,Point aim,int minimum)
{
    if (rows.empty()) return {};
    int left=rows.front().first,right=rows.front().past;
    for (const auto row : rows) {
        left=std::min(left,row.first);
        right=std::max(right,row.past);
    }
    std::vector<int> run(right-left+1),last(right-left+1,rows.front().y-2);
    int size=0;
    double best=std::numeric_limits<double>::max();
    std::optional<Point> answer;
    for (const auto row : rows) {
        int diagonal=0;
        for (int x=row.first;x<row.past;++x) {
            const int i=x-left+1;
            const int above=last[i]==row.y-1 ? run[i] : 0;
            const int width=1+std::min({x==row.first ? 0 : run[i-1],diagonal,above});
            diagonal=above;
            run[i]=width;
            last[i]=row.y;
            if (width<minimum || width<size) continue;
            const Point p{x-(width-1)/2,row.y-(width-1)/2};
            const auto distance=std::hypot(aim.x-p.x,aim.y-p.y);
            if (width>size || distance<best) { answer=p; size=width; best=distance; }
        }
    }
    return answer;
}

namespace
{
// The focus of a shelf need not be round. Measure the principal axes
// of the available intervals. Add the variance of a disk of the requested
// area so a thin finger cannot dictate the whole shape. Normalising the
// determinant keeps the same area scale for a slanted or elongated shelf.
struct ShelfFocus {
    double xx=0,xy=0,yy=0;
    Point focus;

    ShelfFocus(std::span<const RegionSpan> room,Point origin,int area) : focus(origin) {
        double x=0,y=0,count=0;
        for (const auto& row : room) {
            const double width=row.past-row.first;
            const double u=.5*(row.past+row.first-1)-origin.x,v=row.y-origin.y;
            x+=width*u;
            y+=width*v;
            count+=width;
            xx+=width*(u*u+(width*width-1)/12);
            xy+=width*u*v;
            yy+=width*v*v;
        }
        const double base=area/(4*std::numbers::pi);
        xx=(xx-x*x/count)/count+base;
        xy=(xy-x*y/count)/count;
        yy=(yy-y*y/count)/count+base;
        const double scale=-.5*std::numbers::pi/(area*std::sqrt(xx*yy-xy*xy));
        xx*=scale;
        xy*=scale;
        yy*=scale;
    }

    double operator()(Point p) const {
        const auto d=p-focus;
        return yy*d.x*d.x-2*xy*d.x*d.y+xx*d.y*d.y;
    }
};

// Density sets the scale of a district, not the wavelength of a wall.
struct RidgeSpacing {
    const double rate,period,strength;
    static double Rate(int density) {
        constexpr double samples[]={0,13,24,36,50,65,78,94,110,127,145};
        const int i=std::min(density/10,9);
        return std::lerp(samples[i],samples[i+1],(density-10*i)*.1);
    }
    explicit RidgeSpacing(int density)
        : rate(Rate(density)),period(std::clamp(2550./std::max(1.,rate),2.5*MinimumPlateauSection,60.)),
          strength(std::clamp((rate-15.)/100.,0.,1.)) {}
};

// Compact skeletal primitives. Two tapered arms meet at a shoulder.
// Each has its own end and direction. Overlap takes the stronger
// shoulder rather than accumulating elevation along a chain of peaks.
class RidgeField : public RidgeSpacing {
    struct Arm {
        double x,y,dx,dy,span,width,taper;
        double Score(double u,double v) const {
            const double a=u-x,b=v-y;
            const double t=std::clamp(a*dx+b*dy,0.,span);
            const double r=width-t*taper;
            const double ex=a-t*dx,ey=b-t*dy;
            return 1.-(ex*ex+ey*ey)/(r*r);
        }
    };
    const std::uint32_t seed;
    const double pitch;
    const int stride;
    std::vector<std::vector<Arm>> nearby;
public:
    RidgeField(int density,std::uint32_t salt,int extent)
        : RidgeSpacing(density),seed(salt),pitch(1.85*period),
          stride(int(std::ceil(extent/pitch))+2),nearby(strength ? stride*stride : 0) {
        if (!strength) return;
        for (int j=-2;j<=stride;++j) for (int i=-2;i<=stride;++i) {
            StudioRandom draw(CoordinateHash(i,j,salt),"ridge-spine");
            const double x=i+.1+.8*draw(),y=j+.1+.8*draw();
            const double bearing=draw()*std::numbers::pi;
            const double width=.29+.18*draw();
            const double bend=(draw()-.5)*1.65;
            for (int side:{-1,1}) {
                const double angle=bearing+(side<0 ? std::numbers::pi : bend);
                const double span=.18+.55*draw();
                const Arm arm{x,y,std::cos(angle),std::sin(angle),span,width,width*draw()*.42/span};
                // Index finite supports once. The margin covers both
                // shoulder warp and the negative falloff past a tip.
                const double reach=span+1.6*width+.25;
                for (int b=std::max(0,int(std::floor(y-reach))+1);b<stride && b<=y+reach+1;++b)
                    for (int a=std::max(0,int(std::floor(x-reach))+1);a<stride && a<=x+reach+1;++a)
                        nearby[b*stride+a].push_back(arm);
            }
        }
    }
    double operator()(Point p) const {
        const double x=p.x/pitch,y=p.y/pitch;
        const int i=int(std::floor(x))+1,j=int(std::floor(y))+1;
        if (i<0 || i>=stride || j<0 || j>=stride) return -1.;
        const double u=x+.24*ShapeNoise(1.4*x,1.4*y,seed^0x7fd124abu);
        const double v=y+.24*ShapeNoise(1.4*x,1.4*y,seed^0x939b55c3u);
        double peak=-1.;
        for (const auto& arm:nearby[j*stride+i]) peak=std::max(peak,arm.Score(u,v));
        return peak+.18*ShapeNoise(3.*x,3.*y,seed^0xbca132d9u);
    }
};

class PlateauRoom {
public:
    explicit PlateauRoom(std::vector<RegionSpan> spans={}) : rows_(std::move(spans)) {}

    bool IsClear(Bounds area) const
    {
        for (auto i=std::ranges::lower_bound(rows_,area.top,{},&RegionSpan::y);
            i!=rows_.end() && i->y<area.bottom; ++i)
            if (area.left<i->past && i->first<area.right) return false;
        return true;
    }

    // A reservation is a lower bound, not a template for the next rim.
    // At the shoulder let an independent, continuous field vary how much
    // ground the new landform gives up. Test the unmodified hard limit too.
    bool Fits(Bounds box,std::uint32_t seed) const
    {
        if (rows_.empty()) return true;
        const auto padded=[&](int d) {
            return Bounds{box.left-d,box.top-d,box.right+d,box.bottom+d};
        };
        if (IsClear(padded(8))) return true;
        if (!IsClear(box)) return false;
        const double setback=ReliefNoise{23.,seed}(box.left,box.top);
        const int margin=std::clamp(int(std::lround(3.5+7*setback)),0,8);
        return !margin || IsClear(padded(margin));
    }

    bool Contains(Point p) const { return Covers(rows_,p); }
    bool Empty() const { return rows_.empty(); }
    void Reserve(const std::vector<RegionSpan>& spans)
    {
        constexpr int separation=8;
        for (auto s : spans) for (int j=-separation; j<=separation; ++j)
            rows_.push_back({s.y+j,s.first-separation,s.past+separation});
        rows_=UnionRegionSpans(std::move(rows_));
    }

private:
    std::vector<RegionSpan> rows_;
};


}

FreeComposition::Bands FreeComposition::Boundaries(const HeightField& map,std::uint32_t seed,
    int area,bool water,int tier,const std::function<bool(Point)>& eligible,const std::vector<Contour>* parent,bool open,int density,std::span<const Point> riverBanks)
{
    if (area<=0) return {};
    Bounds box{0,0,map.Extent(),map.Extent()};
    if (parent) {
        box={map.Extent(),map.Extent(),0,0};
        for (const auto& rim:*parent) for (const auto& e:rim.Edges()) {
            box.left=std::min(box.left,e.high.x-1);
            box.top=std::min(box.top,e.high.y-1);
            box.right=std::max(box.right,e.high.x+2);
            box.bottom=std::max(box.bottom,e.high.y+2);
        }
    }
    const RidgeField ridges(density,seed,map.Extent());
    // A river can incise either a mountain range or a plain. Measure
    // distance to the nearer real shore, irrespective of how many
    // courses reach it. Do not add overlapping scores at junctions.
    StudioRandom valleyDraw(seed,"river-valley");
    const double valleyGain=riverBanks.empty() ? 0. : std::max(0.,valleyDraw()*1.35-.24);
    const double ledge=ShoreClearance+CliffPortApproach+valleyDraw()*MinimumPlateauSection;
    const double breadth=MinimumPlateauSection*(1.2+valleyDraw());
    const int bin=int(std::ceil(ledge+2*breadth));
    const int stride=map.Extent()/bin+2;
    std::vector<std::vector<Point>> nearby;
    if (valleyGain>0.) {
        nearby.resize(stride*stride);
        for (auto q:riverBanks) nearby[(q.y/bin)*stride+q.x/bin].push_back(q);
    }
    const auto valleyWall=[&](Point p) {
        if (nearby.empty()) return 0.;
        double distance=bin*bin;
        const int x=p.x/bin,y=p.y/bin;
        for (int j=std::max(0,y-1);j<=std::min(stride-1,y+1);++j)
            for (int i=std::max(0,x-1);i<=std::min(stride-1,x+1);++i)
                for (auto q:nearby[j*stride+i]) {
                    const auto v=p-q;
                    distance=std::min(distance,double(v.x*v.x+v.y*v.y));
                }
        const double d=std::sqrt(distance);
        const double slope=(d-ledge)/breadth;
        return valleyGain*(std::exp(-slope*slope)-std::clamp((ledge-d)/MinimumPlateauSection,0.,1.));
    };
    // A valley-only drawing has no positive relief stroke. Its empty
    // ridge envelope (-4) is a sentinel, not an instruction to depress
    // every bank. The valley itself is already excluded by its contours.
    const bool hasDrawing=water ? !strokes.empty() : std::ranges::any_of(strokes,[](const auto& s) {
        return s.layer==Ridge || s.layer==Peak;
    });
    // A journey gives a range a reason to separate two inhabited
    // districts. It supplies neither a crest line nor a fixed pass.
    // Measure support in the unmodified ridge field on both flanks of
    // the trip. A shoulder already growing across it can gain prominence.
    struct Influence { double x,y,dx,dy,width,reach,gain; };
    std::vector<Influence> districts;
    const bool foundation=!water && tier==std::max(descentLevels,int(upperBanks || !valley.cuts.empty()));
    if (foundation && ridges.strength) for (auto [a,b,shortcut]:map.trips) {
        if (shortcut) continue;
        const auto d=b-a;
        const auto length=std::hypot(d.x,d.y);
        if (length<8*MinimumPlateauSection) continue;
        const double dx=d.x/length,dy=d.y/length;
        // A nearby third home offers a possible bypass. Leave more of
        // the direct corridor open where there is no such alternative.
        double bypass=0.;
        for (auto c:map.residences) if (c!=a && c!=b) {
            const double around=std::hypot(c.x-a.x,c.y-a.y)+std::hypot(c.x-b.x,c.y-b.y);
            bypass=std::max(bypass,std::clamp(2.-around/length,0.,1.));
        }
        const double flank=std::clamp(.22*length,2.*MinimumPlateauSection,1.5*ridges.period);
        double mass=0.,moment=0.;
        // Quadrature over the central half of the journey, symmetric in
        // its endpoints. No path or preferred elevation is written.
        for (int i=-3;i<=3;++i) {
            const double t=.5+i/12.;
            double support=0.;
            for (int side:{-1,0,1}) {
                const Point q{int(std::lround(a.x+t*d.x-side*dy*flank)),
                              int(std::lround(a.y+t*d.y+side*dx*flank))};
                if (map.Contains(q) && eligible(q))
                    support+=std::clamp(.5+.35*ridges(q),0.,1.);
            }
            mass+=support*support;
            moment+=t*support*support;
        }
        if (!mass) continue;
        const double focus=moment/mass;
        districts.push_back({a.x+focus*d.x,a.y+focus*d.y,dx,dy,
            std::clamp(.25*length,2.*MinimumPlateauSection,5.*MinimumPlateauSection),
            .55*length,(.55+.55*bypass)*std::min(1.,std::sqrt(mass/14.))});
    }
    // A dry saddle can carry a road on its crest. Measure the common
    // shoulder on both sides of the centre before favouring a long
    // divide. Water, homes and the parent setback still clip the result.
    const double mid=.5*map.symmetry.sum;
    double saddleReach=0.;
    if (foundation && ridges.strength && area>=12*ridges.period*ridges.period) {
        double best=0.;
        Influence spine{};
        for (int i=0;i<24;++i) {
            const auto angle=i*std::numbers::pi/24.;
            const double dx=std::cos(angle),dy=std::sin(angle);
            double reach=0.,support=0.;
            for (double t=0;t<=.72*scale;t+=MinimumPlateauSection) {
                double mass=0.;
                int room=0;
                for (int side:{-1,1}) for (int j:{-1,0,1}) {
                    const double w=j*MinimumPlateauSection;
                    const Point q{int(std::lround(mid+side*t*dx-w*dy)),
                                  int(std::lround(mid+side*t*dy+w*dx))};
                    if (!map.Contains(q) || !eligible(q) || (parent && !Covers(*parent,q))) continue;
                    ++room;
                    mass+=1.+.45*ridges(q);
                }
                if (room<5) break;
                support+=mass;
                reach=t;
            }
            if (reach>=ridges.period && support>best) {
                best=support;
                spine={mid,mid,-dy,dx,1.35*ridges.period,reach,1.05};
            }
        }
        if (best) {
            if (landmark=="ridge") {
                // Keep a long common base under independently shaped
                // summits. Both image directions share this same divide.
                spine.reach*=1.32;
                spine.width*=1.30;
                spine.gain*=1.55;
            }
            districts.push_back(spine);
            saddleReach=spine.reach;
        }
    }
    // The central street can pass over a shoulder on each long leg.
    // Keep the elbows level and put each shoulder far enough inside
    // the frame for both grade approaches. Higher tiers remain free
    // to develop away from the carriageway.
    const auto prior=districts.size();
    if (foundation && ridges.strength && roads=="graded-parallel") for (const auto& s:passages) {
        if (!s.arterial || s.reach<scale*.35) continue;
        const double station=(s.x-mid)*s.dx+(s.y-mid)*s.dy;
        if (std::abs(std::abs(station)-s.reach)>.5) continue;
        const double span=std::min(.42*s.reach,1.6*ridges.period);
        districts.push_back({s.x,s.y,s.dx,s.dy,span,span*1.25,1.1});
    }
    const auto influence=[&](Point p) {
        double best=0.;
        for (const auto& s:districts) {
            const double x=p.x-s.x,y=p.y-s.y;
            const double across=(x*s.dx+y*s.dy)/s.width,along=(y*s.dx-x*s.dy)/s.reach;
            best=std::max(best,s.gain*(1.-across*across-along*along));
        }
        return best;
    };
    const ReliefNoise broad{std::clamp(scale*.46,17.,88.),seed};
    const ReliefNoise shoulder{3.*MinimumPlateauSection,seed^0x7468726fu};
    // Through roads can climb onto the main range. Keep their crest
    // free of additional steps and preserve finite and ring approaches.
    const bool overland=saddleReach>0. && !perimeter && landmark!="parallel" &&
        std::ranges::none_of(passages,[](const auto& s){ return s.arterial && s.reach; });
    const auto room=[&](Point p) {
        double lateral=PassageDistance(p,water);
        if (lateral<=2*ShoreClearance) for (auto i=prior;i<districts.size();++i) {
            const auto& s=districts[i];
            lateral=std::max(lateral,s.width-std::hypot(p.x-s.x,p.y-s.y));
        }
        // Outside the measured divide keep the low approaches. Otherwise
        // every isolated foothill on the chord would need two more grades.
        if (overland && lateral<=2*ShoreClearance)
            lateral=std::max(lateral,saddleReach-std::hypot(p.x-mid,p.y-mid));
        if (lateral>2*ShoreClearance) return lateral;
        double change=0.;
        for (int k=0;k<map.symmetry.order;++k) {
            const auto q=map.symmetry.Map(p,k);
            change+=shoulder(q.x,q.y);
        }
        const double cap=water || !map.symmetry.Exact() ? 1. : CliffPortApproach;
        return lateral+std::clamp(change*ShoreClearance/std::sqrt(double(map.symmetry.order)),-cap,cap);
    };
    const auto value=[&](Point p) {
        // An initial isolevel controls the entire family. Local variation
        // belongs to the edges, after the number of faces is known.
        // Halfway between axial and diagonal bearings. Subtract the
        // maximum projection to keep all exponential weights in [0,1].
        const auto projection=[](Point q) { return q.x+(std::numbers::sqrt2-1)*q.y; };
        double peak=projection(p);
        if (ridges.strength) for (int k=1;k<map.symmetry.order;++k)
            peak=std::max(peak,projection(map.symmetry.Map(p,k)));
        double common=0,spurs=0,weight=0,crossing=0,extension=-1.,valley=0.;
        for (int k=0;k<map.symmetry.order;++k) {
            const auto q=map.symmetry.Map(p,k);
            common+=broad(q.x,q.y);
            // The relief can have a different order from the water.
            // Average the bank influence over the same images as the
            // spurs, even for a single meander. With one image this is
            // exactly the local distance to the actual bank.
            valley+=valleyWall(q);
            if (ridges.strength) {
                // Keep a shoulder intact inside its sector. Blend only
                // where two symmetry images approach their seam.
                const double w=std::exp((projection(q)-peak)/(.5*MinimumPlateauSection));
                const double crest=ridges(q);
                spurs+=w*crest;
                // Let a spur continue into the next sector up to its
                // natural width. A weighted mean alone cuts off the
                // stronger shoulder where its image lies in a hollow.
                if (foundation && map.symmetry.order>1)
                    extension=std::max(extension,crest-(peak-projection(q))/ridges.period);
                crossing+=influence(q);
                weight+=w;
            }
        }
        const auto u=std::clamp(1.-room(p)/ShoreClearance,0.,1.);
        const auto pressure=u*u*(3.-2.*u);
        const auto macro=hasDrawing ? Score(p,water,tier) : 0.;
        // Keep the full ridge and branch amplitudes, including in
        // heavily travelled districts. A natural notch can remain open.
        const double bias=crossing/map.symmetry.order;
        const auto wall=valley/map.symmetry.order;
        const auto level=wall+macro*(1.-.8*ridges.strength)+
            (weight ? ridges.strength*(.48*std::max(extension,spurs/weight)+bias) : 0.);
        const bool longChannel=water && (centralArms ||
            (wet==Reaches && map.symmetry.order==2 && scale>=45. && !armPitch));
        return 10*(level-pressure*(std::max(0.,level)+double(PlayableBankRoom())/scale))+
            (longChannel ? .18 : .65)*grain*common/std::sqrt(double(map.symmetry.order));
    };
    const auto available=[&](Point p) {
        // A cut through the original drawing must survive the area
        // threshold. The width is a terrain design constraint here. No
        // cell is reserved for walking, routing or native piece selection.
        if (water || open) {
            const int pad=water ? 2*MinimumPlateauSection : 2*MinimumPlateauSection*(tiers-tier);
            if (std::abs(p.x-p.y)>=map.Width()+pad || p.x+p.y<=map.Width()-pad ||
                p.x+p.y>map.Width()+2*map.Height()+pad) return false;
        }
        return eligible(p) && room(p)>0.;
    };
    auto& stats=surveys.emplace_back(BandSurvey{water,tier,area});
    // Dense ranges have room for two landing districts per detached
    // face. Apply the threshold before matching the whole orbit, not
    // to spurs still attached to a larger shelf or to reserved cuts.
    const int district=MinimumPlateauSection+CliffPortApproach;
    const int extra=std::min(2*district*district,area/(8*map.symmetry.order));
    const int minimumFace=MinimumMainPlateauArea+int(ridges.strength*extra);
    const double ridgeFloor=water || !ridges.strength ? -std::numeric_limits<double>::infinity() :
        -8.*(1.-ridges.strength);
    auto result=NoiseRegion(box).Bands(map,seed,stats,available,value,parent,open,minimumFace,ridgeFloor,tier+1<tiers);
    for (auto& band:result) {
        // Remove only enclosed noise specks wholly within the permitted
        // room. A reserved island, landing or home is never filled.
        std::erase_if(band.rims,[&](const Contour& rim) {
            const auto a=TwiceDirectedArea(rim.Edges())*(water?1:-1);
            if (a<=0) return false;
            // A playable terminal pocket must host a landing plus its
            // approach. Area alone admits thin rings with no ramp seat.
            // Keep all reserved cuts, including water and home clearings.
            const auto floor=MapInterior(map,{rim});
            if (a>=2*MinimumConnectedRegionArea && (water || a>=2*minimumFace ||
                (a>=2*(minimumFace-MinimumMainPlateauArea) &&
                    RoomCentre(floor,map.symmetry.center,district)))) return false;
            for (auto row:floor) for (int x=row.first;x<row.past;++x)
                if (!eligible({x,row.y})) return false;
            return true;
        });
    }
    return result;
}

static void ClipSpans(const MapDomain& map,std::vector<RegionSpan>& spans);

namespace {
// Offset intervals of the original face. The section of a ball
// depends on the clearance metric, while clipping and winding do not.
template<class HalfWidth>
std::vector<Contour> OffsetRims(const MapDomain& map,const std::vector<Contour>& rims,
    int reach,HalfWidth halfWidth)
{
    std::vector<RegionSpan> spans;
    for (auto r:MapInterior(map,rims)) for (int dy=-reach;dy<=reach;++dy) {
        const int dx=halfWidth(dy);
        spans.push_back({r.y+dy,r.first-dx,r.past+dx});
    }
    ClipSpans(map,spans);
    return OutlineRegionSpans(UnionRegionSpans(std::move(spans)),true);
}

// A shared angular profile survives rotation/reflection. Only the
// envelope repeats; native coasts and individual ledges have local noise.
struct RimProfile {
    int lobes;
    double angle;
    RimProfile(const MapSymmetry& group,StudioRandom& draw) {
        lobes=group.order;
        if (lobes==2 && draw()<.5) lobes*=2;
        const auto axis=group.Map(group.center+Point{1,0})-group.center;
        angle=group.Reflection() ? .5*std::atan2(double(axis.y),double(axis.x)) :
            draw()*2*std::numbers::pi/lobes;
    }
    double operator()(double x,double y) const {
        return std::cos(lobes*(std::atan2(y,x)-angle));
    }
};

// A variable offset is the envelope of disks on the original rim.
// The minimum radius is the through ledge. The maximum is charged
// against the room for every subsequent level before any rim is drawn.
std::vector<Contour> LedgeEnvelope(const MapDomain& map,const std::vector<Contour>& floor,
    const RimProfile& profile,int narrow,int wide,Point center)
{
    auto spans=MapInterior(map,floor);
    for (const auto& rim:floor) for (auto e:rim.Edges()) {
        const auto p=e.high;
        const auto d=p-center;
        // A diagonal pair of native wings consumes clearance on both
        // grid axes. Project that square onto the local radial normal.
        const double projected=(std::abs(d.x)+std::abs(d.y))/std::max(1.,std::hypot(d.x,d.y));
        const int approach=int(std::ceil((MinimumPlateauSection+CliffPortApproach)*projected));
        const int r=std::clamp(int(std::lround(std::lerp(double(narrow),double(wide),
            .5+.5*profile(d.x,d.y)))),std::min(approach,wide),wide);
        for (int y=-r;y<=r;++y) {
            const int dx=int(std::sqrt(r*r-y*y));
            spans.push_back({p.y+y,p.x-dx,p.x+dx+1});
        }
    }
    ClipSpans(map,spans);
    return OutlineRegionSpans(UnionRegionSpans(std::move(spans)),true);
}

std::vector<Contour> BasinRimsAt(const MapDomain& map,int area,int margin,std::uint32_t seed,bool depression,
    std::span<const Point> arms,const LandformPreference& bankDistance,Point offset)
{
    const int span=std::min(map.Extent(),std::max(12,int(std::ceil(3*std::sqrt(double(area))))));
    const int start=(map.symmetry.sum-span+1)/2;
    const auto at=Point{start,start}+offset;
    const NoiseRegion region({at.x,at.y,at.x+span,at.y+span});
    return region.Central(map,area,margin,seed,depression ? InteriorSide::Left : InteriorSide::Right,
        arms,bankDistance,{},offset);
}

// The central floor and its tributaries cut into a continuous upland.
// Measure the room for the whole descent before drawing any of the
// levels. A shore already includes its own landing clearance.
int PlanUpland(FreeComposition& art,HeightField& map,std::uint32_t seed,int density,
    const ContactPlanner::Spans& shore,const ContactPlanner& contacts,
    std::vector<RegionGuide>& regions)
{
    auto& action=map.symmetry;
    const auto& homes=contacts.clearings;
    auto center=action.center;
    const double mid=.5*action.sum;
    // Both facing cliffs need an approach. Neither one's ramp wings
    // can spend the other one's allowance or the walkable ledge.
    constexpr int landing=MinimumPlateauSection+2*CliffPortApproach;
    double room=art.scale-3*MinimumPlateauSection;
    if (!action.Enabled() && shore.empty()) {
        // A free basin has no fixed point. Find the broadest unclaimed
        // district before drawing a single contour, keeping all homes.
        std::vector<RegionSpan> available;
        for (int y=1;y<map.Extent();++y) {
            const auto [lo,hi]=map.AxisRange(y);
            int first=-1;
            for (int x=lo;x<=hi+1;++x) {
                const bool open=x<=hi && map.FitsInteriorShelf({x,y},0,4,MinimumPlateauSection)
                    && !Covers(homes,{x,y});
                if (open && first<0) first=x;
                if (!open && first>=0) { available.push_back({y,first,x}); first=-1; }
            }
        }
        const auto at=RoomCentre(available,center,2*landing);
        if (!at) return 0;
        center=*at;
        const int edge=std::min(map.Width()-std::abs(center.x-center.y),
            map.Height()-std::abs(center.x+center.y-action.sum));
        room=std::min(room,(edge-MinimumPlateauSection)/std::numbers::sqrt2);
    }
    const auto offset=center-action.center;
    const double cx=mid+offset.x,cy=mid+offset.y;
    for (auto row:homes) {
        const double x=std::clamp(cx,double(row.first),double(row.past-1));
        room=std::min(room,std::hypot(x-cx,row.y-cy)-CliffPortApproach);
    }
    if (room<2*landing) return 0;
    // A through channel has two different outside banks. Only a single
    // inland receiving basin can share a closed, inward-facing rim.
    const auto basin=[](std::vector<Contour> rims) {
        // The low floor includes dry land inside the receiving lake.
        // The actual inner shore still belongs to its water region.
        std::erase_if(rims,[](const Contour& rim) { return TwiceDirectedArea(rim.Edges())<0; });
        return rims;
    };
    auto floor=basin(OutlineRegionSpans(shore,true));
    if (!shore.empty() && (floor.size()!=1 || !Covers(floor,center))) return 0;
    // Project the landing reserve onto a diagonal wall. Keep the
    // minimum for axial walls when the available room is smaller.
    const int diagonal=int(std::ceil(landing*std::numbers::sqrt2));
    const int preferred=std::max(diagonal,int(room/4));
    const int bands=std::min(2,std::max(0,art.tiers-1));
    int width=density>65 ? std::min(bands*preferred,int(room-2*landing)) : 0;
    for (const auto row:shore) {
        // Use the same physical setback at a bend as along an axis.
        // The closest pair of intervals limits the whole descent.
        for (auto h=std::ranges::lower_bound(homes,row.y-width,{},&RegionSpan::y);
             h!=homes.end() && h->y<=row.y+width;++h) {
            const int dx=std::max({0,row.first-h->past+1,h->first-row.past+1});
            const int dy=h->y-row.y;
            if (!dx && !dy) return 0;
            width=std::min(width,int(std::sqrt(dx*dx+dy*dy-1)));
        }
        // A round offset projects by at most sqrt(2) on either
        // diagonal of LocalSize. Both endpoints bound the full row.
        int span=0;
        for (;span<=width;++span) {
            const int top=span>=2*landing ? 12 : span ? 8 : 4,margin=MinimumPlateauSection+int(span*std::numbers::sqrt2);
            if (!map.FitsInteriorShelf({row.first,row.y},0,top,margin) ||
                !map.FitsInteriorShelf({row.past-1,row.y},0,top,margin)) break;
        }
        if (!span) return 0;
        width=span-1;
    }
    StudioRandom shape(seed,"upland-spacing");
    int depth=width>=2*landing && bands==2 && shape()<density*.01 ? 3 : width>=landing ? 2 : 1;
    // A small pit cannot spend the entire elevation range just by
    // nesting rims. Compare its plausible visible edge length with
    // the same dry-area rate used for the outer ridges. Leave height
    // for at least one independent tier on a substantial outer shelf.
    if (depth==art.tiers && depth>1 && density>=50) {
        const double envelope=std::numbers::pi*room*room;
        const double exterior=map.Height()*(2*map.Width()-1)-envelope;
        const double edges=2*std::numbers::pi*room*depth;
        if (exterior>envelope && edges<RidgeSpacing::Rate(density)*exterior/1000.)
            depth=exterior>3*envelope ? 1 : depth-1;
    }
    std::array<int,3> gap{},remaining{};
    for (int i=depth-1;i>0;--i) {
        const int available=std::min(preferred,width-remaining[i]-(i-1)*landing);
        const int reserve=std::min(diagonal,available);
        gap[i]=std::min(available,reserve+int(shape()*(available-reserve+1)));
        remaining[i-1]=remaining[i]+gap[i];
    }
    const RimProfile form(action,shape);
    // The landing on an inward-facing cliff occupies part of the dry
    // annulus. When there is no water-cliff contact, keep the available
    // approach outside the shore survey, including at diagonal bends.
    const int apron=std::min(CliffPortApproach,width-remaining[0]);
    if (apron>0 && !floor.empty() && !art.shoreContact)
        floor=LedgeEnvelope(map,floor,form,apron,apron,center);
    const double amplitude=std::min(.32,1.4/form.lobes)*shape();
    const auto outside=MapRims(map);
    // A valley stroke points into a lobe of the floor, never through
    // a district. The two ledges can have different widths and bends.
    std::vector<Point> arms;
    for (const auto& s:art.strokes) if (s.layer==FreeComposition::Valley && s.path.size()>1) {
        const auto& end=s.path.back();
        const double dx=end.x-mid,dy=end.y-mid;
        const double r=.34*room/std::max(1.,std::hypot(dx,dy));
        const Point arm{int(std::lround(dx*r)),int(std::lround(dy*r))};
        if (arm!=Point{}) arms.push_back(arm);
    }
    std::size_t parent=0;
    bool waterFloor=false;
    for (int tier=0;tier<depth;++tier) {
        const double limit=room-remaining[tier];
        const double radius=limit*(.48+.0016*density+.14*tier/std::max(1,depth-1));
        const int area=int(std::numbers::pi*radius*radius);
        const auto bowl=BasinRimsAt(map,area,MinimumPlateauSection,CoordinateHash(tier,0,seed),false,
            arms,[&](Point p) {
                const double x=p.x-cx,y=p.y-cy;
                return limit*(1.-amplitude*(1.-form(x,y))*.5)-std::hypot(x,y);
            },offset);
        if (tier) {
            const RimProfile ledge(action,shape);
            // The inward wall can mask the back of a neighbouring
            // walkable tile. Keep an approach beyond the clear ledge.
            // Both neighbouring walls may open here. Reserve the two
            // landing approaches in addition to the through strip.
            const int reserve=std::min(diagonal,gap[tier]);
            const int narrow=reserve+int(shape()*(gap[tier]-reserve+1));
            floor=LedgeEnvelope(map,floor,ledge,narrow,gap[tier],center);
        }
        const int capacity=map.Height()*(2*map.Width()-1)-RegionArea(map,MapInterior(map,floor));
        floor=basin(CombineRegionRims(floor,bowl,RimOperation::Join));
        if (floor.size()!=1 || !Covers(floor,center))
            throw std::runtime_error("disconnected central descent");
        auto shelf=CombineRegionRims(outside,floor,RimOperation::Subtract);
        // Only the lowest shelf faces the lake. Its dry shoulders may
        // advance together to the water. Keep the next setback measured
        // from the original floor so this never narrows the upper ledge.
        if (!tier && !shore.empty() && art.shoreContact && contacts.coast) {
            ContactPlanner::Face bank{std::move(shelf),0};
            contacts.coast(std::span(&bank,1),art.shoreContact,[&](Point p) {
                return map.FitsInteriorShelf(p,0,4) && !Covers(homes,p) && art.PassageDistance(p,false)>0.;
            },[](Point){return 1.;});
            shelf=std::move(bank.rims);
            waterFloor=contacts.shared && std::ranges::any_of(shelf,[&](const Contour& rim) {
                return !rim.Edges().empty() && std::ranges::all_of(rim.Edges(),contacts.shared);
            });
        }
        const auto spans=MapInterior(map,shelf);
        const int size=RegionArea(map,spans);
        int visible=0,overlap=0;
        for (const auto row:spans) for (int x=row.first;x<row.past;++x) {
            const auto image=action.Map({x,row.y});
            visible+=map.Contains(image);
            overlap+=Covers(spans,image);
        }
        auto& stats=art.surveys.emplace_back(FreeComposition::BandSurvey{
            false,tier,map.Height()*(2*map.Width()-1)-area,capacity,size,size,size});
        stats.faces.push_back({{spans.front().first,spans.front().y},size,visible,overlap,0,0});
        regions.push_back({parent,4,std::move(shelf)});
        parent=regions.size()-1;
    }
    // Index the inward curves from outside in. The common high face
    // has no visible exterior edge. Each descent is a full circuit
    // shared by all players, not a terminal hollow off a single ridge.
    int enclosing=-1;
    for (int tier=depth-1;tier>=int(waterFloor);--tier) {
        // A wholly wet bottom has only the lake witness. Demanding
        // a second dry rim here would also demand ramps into water.
        const auto id=int(action.fronts.size());
        const int period=action.riverOrder && Covers(shore,center) ? action.riverOrder : action.order;
        action.fronts.push_back({center,center,id,4*tier,action.order,false,0,period,-1,enclosing});
        enclosing=id;
    }
    art.descentLevels=depth;
    map.symmetry.descentLevels=depth;
    return 4*depth;
}

int PlanUpperBanks(FreeComposition& art,HeightField& map,
    const ContactPlanner::Spans& valley,const ContactPlanner& contacts,std::vector<RegionGuide>& regions);

void RegisterValleyFronts(HeightField& map,const std::vector<Contour>& cuts,bool divided)
{
    auto& group=map.symmetry;
    const auto first=int(group.fronts.size());
    // Open walls have no face slot. Resolve both ends of the
    // permutation in the compact sequence of actual closed cuts.
    std::vector<const Contour*> closed;
    for (const auto& rim:cuts)
        if (std::ranges::all_of(rim.Edges(),[&](auto e){return e.InMap(map);})) closed.push_back(&rim);
    for (int i=0;i<int(closed.size());++i) {
        const auto p=RoomCentre(MapInterior(map,{*closed[i]}),group.center,MinimumPlateauSection);
        if (!p) throw std::runtime_error("missing valley interior");
        // An island left inside the low cut is an upper face.
        const bool hill=TwiceDirectedArea(closed[i]->Edges())<0;
        int next=first+i;
        // A connected floor can leave several distinct islands. The
        // floor's divider flag describes the low side alone.
        if (hill || (divided && !group.Reflection())) {
            const auto target=group.Map(*p);
            const auto peer=std::ranges::find_if(closed,[&](const auto* rim) {
                return (TwiceDirectedArea(rim->Edges())<0)==hill && Covers(std::span(rim,1),target);
            });
            if (peer==closed.end()) throw std::runtime_error("unpaired valley tip");
            next=first+int(peer-closed.begin());
        }
        group.fronts.push_back({*p,*p,next,0,next!=first+i ? 1 : group.order,hill,0,group.order});
    }
}

// The valley, its water bodies and the inner rock are different faces.
// A gap in the water does not raise the floor. Only disjoint low cuts
// leave a land saddle at the original upper datum.
int PlanValleyRelief(FreeComposition& art,HeightField& map,const ContactPlanner::Spans& shore,
    const ContactPlanner& contacts,std::vector<RegionGuide>& regions)
{
    auto& group=map.symmetry;
    const auto& valley=art.valley;
    auto cuts=valley.cuts;
    if (!shore.empty()) cuts=CombineRegionRims(cuts,OutlineRegionSpans(shore,true),RimOperation::Join);
    // A sub-tile pocket between the shoulder of a meander and the
    // surveyed floor cannot support a separate cliff. Real summits
    // are surveyed up front and kept as explicit remnant regions.
    std::erase_if(cuts,[](const Contour& c) {
        return TwiceDirectedArea(c.Edges())<0 && IsDiscardableClosedLoop(c);
    });
    if (regions.size()!=1 || cuts.size()!=valley.cuts.size()) {
        std::string detail="valley clearance changed the number of cuts";
        for (const auto& c:cuts) {
            const auto p=c.Edges().front().high;
            detail+=" ("+std::to_string(p.x)+","+std::to_string(p.y)+") area2="+
                std::to_string(TwiceDirectedArea(c.Edges()));
        }
        throw std::logic_error(detail);
    }
    for (auto home:map.residences) if (Covers(cuts,home))
        throw std::runtime_error("valley entered a residential bank");
    if (art.upperBanks) {
        // A through cut actually separates the two plateaus. Use the
        // same ownership, frontage and approach survey as a wet gorge.
        PlanUpperBanks(art,map,MapInterior(map,cuts),contacts,regions);
    } else {
        RegisterValleyFronts(map,cuts,valley.divided);
        auto upper=CombineRegionRims(MapRims(map),cuts,RimOperation::Subtract);
        if ((art.drainage==InlandWater::Parallel || art.wet==FreeComposition::Through ||
            art.wet==FreeComposition::Fork) && art.shoreContact && contacts.coast) {
            // One upper datum can have several detached banks. Submit
            // them as one support before allocating any higher shelves.
            FreeComposition::Band support{std::move(upper),0};
            contacts.coast(std::span(&support,1),art.shoreContact,[&](Point p) {
                return map.Contains(p) && !Covers(contacts.lowApproaches,p);
            },[&](Point p) {
                return art.scale/(art.scale+std::hypot(p.x-group.center.x,p.y-group.center.y));
            });
            upper=std::move(support.rims);
        }
        const int area=RegionArea(map,MapInterior(map,upper));
        art.surveys.push_back({false,0,area,area,area,area,area});
        regions.push_back({0,4,std::move(upper)});
    }
    if (!valley.remnant.empty()) {
        const auto& ridge=valley.remnant;
        const auto room=ExpandRegionRims(map,ridge,CliffPortApproach);
        if (!CombineRegionRims(room,cuts,RimOperation::Subtract).empty() ||
            std::ranges::any_of(shore,[&](auto row) {
                for (int x=row.first;x<row.past;++x) if (Covers(room,{x,row.y})) return true;
                return false;
            })) throw std::runtime_error("valley remnant overlaps a bank");
        const int first=int(group.fronts.size()),count=int(ridge.size());
        for (int i=0;i<count;++i) {
            auto inside=RoomCentre(MapInterior(map,{ridge[i]}),group.center,MinimumPlateauSection);
            if (!inside) throw std::runtime_error("no usable summit in valley");
            const auto at=count==1 ? group.center : *inside;
            const auto peer=group.Map(at);
            if (!Covers(std::span(&ridge[(i+1)%count],1),peer))
                throw std::runtime_error("lost valley summit correspondence");
            group.fronts.push_back({at,at,first+(i+1)%count,0,count==1 ? group.order : 1,true});
            regions.push_back({0,4,{ridge[i]}});
        }
    }
    return 4;
}

// A through valley separates the exterior into several banks. Keep the
// map-edge closures in the region plan. Only the exposed arcs reach the
// cliff planner, so a highway can cross the valley at the upper datum.
int PlanUpperBanks(FreeComposition& art,HeightField& map,
    const ContactPlanner::Spans& valley,const ContactPlanner& contacts,std::vector<RegionGuide>& regions)
{
    auto& action=map.symmetry;
    const int count=action.order;
    const auto floor=OutlineRegionSpans(valley,true);
    // A diameter that exchanges ends is a complete orbit. It carries
    // no ordered terminals, so let the faces vote for their peers.
    const bool directed=std::ranges::any_of(art.passages,[](const auto& a){return a.reach>0;});
    if (floor.empty() || regions.size()!=1 || (directed && int(art.passages.size())!=count))
        throw std::logic_error("missing common valley floor for raised banks");
    auto outside=CombineRegionRims(MapRims(map),floor,RimOperation::Subtract);
    std::vector<FreeComposition::Band> banks;
    std::vector<ContactPlanner::Spans> interiors;
    for (auto& rim:outside) {
        const auto arcs=ClipContourToMap(map,rim);
        // A dry island inside the water belongs to the basin. It is not
        // a fifth upper bank and cannot serve as an outside abutment.
        if (arcs.empty() || arcs.front().closed) continue;
        // A diagonal mouth can leave a detached tip of the clearance
        // envelope with no interior cells at all. It belongs to the
        // low apron. Only connected land extending inward can rise.
        auto spans=MapInterior(map,{rim});
        const bool interior=std::ranges::any_of(spans,[&](RegionSpan row) {
            const auto [lo,hi]=map.AxisRange(row.y);
            return std::max(row.first,lo+1)<std::min(row.past,hi);
        });
        if (!interior) continue;
        // A tip several cells deep can still lie entirely beyond the
        // playable rectangle at both elevations. It has no bank landing.
        if (RegionArea(map,spans)<MinimumConnectedRegionArea &&
            std::ranges::none_of(spans,[&](RegionSpan row) {
                for (int x=row.first;x<row.past;++x)
                    if (map.InsideLocalSize({x,row.y},0) || map.InsideLocalSize({x,row.y},4)) return true;
                return false;
            })) continue;
        if (arcs.size()!=1 || !SeparatedExits(map,rim,8)) {
            std::string detail="fragmented cliff at a valley inlet";
            for (const auto& arc:arcs) {
                const auto p=arc.Edges().front().high;
                detail+=" ("+std::to_string(p.x)+","+std::to_string(p.y)+") length="+
                    std::to_string(arc.Edges().size());
            }
            throw std::runtime_error(detail);
        }
        banks.push_back({{std::move(rim)},-1});
        interiors.push_back(std::move(spans));
    }
    int faces=int(banks.size());
    const bool fork=art.wet==FreeComposition::Fork;
    const int expected=action.Enabled() ? count+int(fork) : 2;
    if (faces!=expected) {
        std::string detail="wrong number of raised valley banks: "+std::to_string(faces);
        for (const auto& b:interiors) detail+=" area="+std::to_string(RegionArea(map,b))+
            " at "+std::to_string(b.front().first)+","+std::to_string(b.front().y);
        throw std::runtime_error(detail);
    }
    const auto owner=[&](Point p) {
        for (int i=0;i<faces;++i) if (Covers(interiors[i],p)) return i;
        throw std::runtime_error("missing upper bank at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
    };
    // The oriented cross streets and the places must induce the same
    // circuit. Bank order does not depend on scan order or rim numbers.
    if (directed) for (const auto& axis:art.passages) {
        const auto end=[&](double t) {
            return owner({int(std::lround(axis.x+axis.dx*t)),int(std::lround(axis.y+axis.dy*t))});
        };
        const int a=end(-axis.reach),b=end(axis.reach);
        if (a==b || banks[a].next!=-1) throw std::runtime_error("valley crossings do not pair the banks");
        banks[a].next=b;
    }
    // A bend may put the reflected centre in water. Pair whole banks
    // first. Only the divide between two inlets maps onto itself.
    if (!directed) for (int i=0;i<faces;++i) {
        std::vector<int> votes(faces);
        for (const auto row:interiors[i]) for (int x=row.first;x<row.past;++x) {
            const auto q=action.Map({x,row.y});
            for (int j=0;j<faces;++j) if (Covers(interiors[j],q)) ++votes[j];
        }
        banks[i].next=int(std::ranges::max_element(votes)-votes.begin());
    }
    int fixed=0;
    for (int i=0;i<faces;++i) {
        const int peer=banks[i].next;
        if (peer<0 || (count==2 && banks[peer].next!=i)) throw std::runtime_error("unpaired upper banks");
        fixed+=peer==i;
    }
    if (fixed!=(action.Enabled() ? int(fork) : faces)) throw std::runtime_error("wrong number of shared upper banks");
    // A shared divide needs room for two independent approaches.
    // A narrow tongue stays on the valley floor and keeps its
    // low landings on *both* sides available to the bridge survey.
    ContactPlanner::Spans approaches;
    for (int i=0;i<faces;++i) if (fork && banks[i].next==i) {
        // This frontage is reached from either inlet. The two approach
        // fans meet at its apex and share the same low shelf; give the
        // entrances their return depth in addition to the bank apron.
        constexpr int depth=2*CliffPortApproach;
        const auto apron=OffsetRims(map,floor,depth,[](int dy) {
            return int(std::sqrt(depth*depth-dy*dy));
        });
        // Both inlets must admit the same approach to this shared face.
        // Transfer the valley clearance, not the opposite shoreline.
        const auto paired=CombineRegionRims(apron,action.Images(apron),RimOperation::Join);
        auto shelf=CombineRegionRims(banks[i].rims,paired,RimOperation::Subtract);
        // An inlet can leave small detached spurs at the outer edge.
        // Only the part carrying the actual divide can rise.
        std::erase_if(shelf,[&](const Contour& rim) {
            return !RoomCentre(MapInterior(map,{rim}),action.center,MinimumPlateauSection);
        });
        auto spans=MapInterior(map,shelf);
        if (shelf.size()==1 && RoomCentre(spans,action.center,2*(BankApproach::Apron+BankApproach::ArmRows))) {
            banks[i].rims=std::move(shelf);
            interiors[i]=std::move(spans);
            break;
        }
        constexpr int room=2*BankApproach::Apron+BankApproach::ArmRows;
        approaches=MapInterior(map,OffsetRims(map,banks[i].rims,room,[](int dy) {
            return int(std::sqrt(room*room-dy*dy));
        }));
        banks.erase(banks.begin()+i);
        interiors.erase(interiors.begin()+i);
        --faces;
        for (auto& bank:banks) if (bank.next>i) --bank.next;
        break;
    }
    if (art.shoreContact && contacts.coast) {
        contacts.coast(banks,art.shoreContact,[&](Point p) {
            return map.FitsInteriorShelf(p,0,4) && !Covers(contacts.clearings,p) && !Covers(approaches,p) &&
                art.PassageDistance(p,false)>0.;
        },[&](Point p) {
            return art.scale/(art.scale+std::hypot(p.x-action.center.x,p.y-action.center.y));
        });
        for (int i=0;i<faces;++i) interiors[i]=MapInterior(map,banks[i].rims);
    }
    const int first=int(action.fronts.size());
    const int capacity=map.Height()*(2*map.Width()-1)-RegionArea(map,valley);
    auto& stats=art.surveys.emplace_back(FreeComposition::BandSurvey{false,0,capacity,capacity});
    for (int i=0;i<faces;++i) {
        const auto& rows=interiors[i];
        auto& bank=banks[i];
        const int area=RegionArea(map,rows);
        int visible=0,overlap=0;
        ContactPlanner::Spans common;
        for (auto row:rows) {
            int start=row.first;
            for (int x=row.first;x<row.past;++x) {
                const auto q=action.Map({x,row.y});
                visible+=map.Contains(q);
                if (Covers(interiors[bank.next],q)) { ++overlap; continue; }
                if (start<x) common.push_back({row.y,start,x});
                start=x+1;
            }
            if (start<row.past) common.push_back({row.y,start,row.past});
        }
        const auto site=RoomCentre(common,action.center,MinimumPlateauSection);
        if (!site) throw std::runtime_error("no shared interior on raised valley bank");
        stats.faces.push_back({*site,area,visible,overlap,bank.next,i});
        stats.grouped+=area;
        action.fronts.push_back({*site,*site,first+bank.next,0,bank.next==i ? count : 1,true,0,count});
        regions.push_back({0,4,std::move(bank.rims)});
    }
    stats.selected=stats.spaced=stats.grouped;
    return 4;
}
}

int FreeComposition::Relief(HeightField& map,int density,std::uint32_t seed,int waterArea,
    std::vector<RegionGuide>& regions,const ContactPlanner& contacts)
{
    if (regions.empty()) regions.push_back({0,0,{}});
    if (!density) return 0;
    auto shore=contacts.envelope ? contacts.envelope() : ContactPlanner::Spans{};
    if (!divides.empty() && land==4) {
        // Each cut exposes a lower face. Build the supporting regions
        // bottom up, then register the inward walls from outside in.
        auto& group=map.symmetry;
        const int count=group.order;
        const auto outside=MapRims(map);
        for (int level=0;level<tiers;++level) {
            const auto& cuts=divides[tiers-1-level];
            auto shelf=CombineRegionRims(outside,cuts,RimOperation::Subtract);
            if (shelf.size()!=outside.size()+cuts.size()) throw std::logic_error("joined narrow cuts");
            const int size=RegionArea(map,MapInterior(map,shelf));
            surveys.push_back({false,level,size,size,size,size,size});
            regions.push_back({regions.size()-1,4,std::move(shelf)});
        }
        for (int tier=0;tier<tiers;++tier) {
            const int first=int(group.fronts.size());
            for (int i=0;i<count;++i) {
                auto site=RoomCentre(MapInterior(map,{divides[tier][i]}),group.center,MinimumPlateauSection);
                if (!site) throw std::runtime_error("missing narrow trough landing");
                group.fronts.push_back({*site,*site,first+(i+1)%count,4*(tiers-tier-1),1,false,
                    0,count,-1,tier ? first+i-count : -1});
                const auto& head=strokes[tier*count+i].path.back();
                group.fronts.back().goal={int(std::lround(head.x)),int(std::lround(head.y))};
                group.fronts.back().approachRadius=head.r+CliffPortApproach;
            }
        }
        return 4*tiers;
    }
    if (!valley.cuts.empty()) return PlanValleyRelief(*this,map,shore,contacts,regions);
    if (upperBanks) return PlanUpperBanks(*this,map,shore,contacts,regions);
    // The outer shelf is a support in its own right. A descent consumes
    // part of the relief budget, leaving room for ridges above the rim.
    const bool upland=land==8 && density>0 && regions.size()==1;
    if (upland && wet!=Islands && !pool.innerArea) {
        if (const int level=PlanUpland(*this,map,seed,density,shore,contacts,regions)) {
            if (descentLevels<tiers && density>=50)
                GrowRanges(map,density,seed,waterArea,regions,contacts,std::move(shore),false,{regions.size()-1});
            return level;
        }
    }
    const bool belt=upland && contacts.coastalBelt;
    return GrowRanges(map,density,seed,waterArea,regions,contacts,std::move(shore),belt);
}

int FreeComposition::GrowRanges(HeightField& map,int density,std::uint32_t seed,int waterArea,
    std::vector<RegionGuide>& regions,const ContactPlanner& contacts,ContactPlanner::Spans shore,
    bool belt,std::vector<std::size_t> parents)
{
    PlateauRoom occupied;
    const bool onBanks=!parents.empty();
    // A bank inside a closed circuit has an independent relief budget.
    // Measure its dry shoulder from the actual surveyed inner shore.
    // Do not let the exterior noise field consume this island as one
    // of its disconnected minor lobes.
    std::vector<RegionSpan> island;
    if (pool.innerArea) {
        for (const auto& rim:OutlineRegionSpans(shore,true))
            if (TwiceDirectedArea(rim.Edges())<0 && Covers(std::span(&rim,1),map.symmetry.center))
                island=MapInterior(map,{rim});
    }
    const PlateauRoom banks(std::move(shore));
    const PlateauRoom homes(belt ? contacts.lowApproaches : contacts.clearings);
    int budget=DryPlateauLimits(map,density,seed,waterArea).target;
    if (belt) budget=(map.Height()*(2*map.Width()-1)-waterArea)*(50+density/2)/100;
    const std::size_t base=contacts.raisedIsland ? 1u : 0u;
    for (std::size_t id=base+1;id<regions.size();++id) if (bool(regions[id].parent)==onBanks) {
        const auto rows=MapInterior(map,regions[id].rims);
        occupied.Reserve(rows);
        budget-=RegionArea(map,rows);
    }
    if (contacts.waterCoverage) budget+=contacts.waterCoverage().base;
    auto& action=map.symmetry;
    // The coast itself already spends the first tier. Give its interior
    // the same support and home clearance checks as any raised shelf.
    if (!onBanks) parents.push_back(base);
    bool exteriorBase=false;
    const int startTier=onBanks ? std::max(1,descentLevels) : int(contacts.raisedIsland);
    for (int tier=startTier;tier<(belt ? 1 : tiers) && !parents.empty();++tier) {
        std::vector<std::size_t> next;
        int first=int(action.fronts.size());
        std::vector<Contour> support;
        for (auto parent:parents) if (parent) {
            const auto& bottom=regions[parent].rims;
            support.insert(support.end(),bottom.begin(),bottom.end());
        }
        const auto commonShelf=[&] {
            if (tier || action.order%2 || !passages.empty() || regions.size()!=1) return false;
            int cost=0;
            for (int y=1;y<map.Extent();++y) {
                const auto [lo,hi]=map.AxisRange(y);
                for (int x=lo;x<=hi;++x) {
                    const Point p{x,y};
                    if (!OuterShelf(map,p)) continue;
                    if (++cost>budget || homes.Contains(p) || banks.Contains(p) || occupied.Contains(p)) return false;
                }
            }
            return cost>0;
        };
        const bool open=!belt && divides.empty() && (action.Exact() ?
            (action.order!=4 || map.Width()==map.Height()) : exteriorBase || commonShelf());
        // On a shared outer bank an oblique turn can close just some
        // home clearings against the frame. Keep the first shelf inside
        // the common playable extent before deriving its holes.
        const bool sharedFrame=!open && !tier && !action.Exact() && pool.innerArea &&
            int(map.residences.size())==action.order && divides.empty();
        // On a closed shelf the playable inset is a lower bound, not
        // an outline. Vary its depth before taking the common support
        // of all images, so even a saturated band retains headlands.
        const auto frameSeed=CoordinateHash(tier,31,seed);
        const auto eligible=[&](Point p) {
            if (sharedFrame) for (int k=1;k<action.order;++k)
                if (!map.FitsInteriorShelf(action.Map(p,k),0,4,MinimumPlateauSection)) return false;
            if (!open && !map.FitsInteriorShelf(p,4*tier,4*(tier+1),3*MinimumPlateauSection)) {
                // The common support intersects every rotated skirt.
                // Split its depth allowance across oblique images.
                const int extra=FrameShoulder(p,frameSeed);
                const int inset=MinimumPlateauSection+(action.Exact() ? extra : (extra+1)/2);
                if (!map.FitsInteriorShelf(p,4*tier,4*(tier+1),inset)) return false;
            }
            return !homes.Contains(p) && !banks.Contains(p) && !occupied.Contains(p) &&
                (tier || island.empty() || !Covers(island,p));
        };
        int quota=tier ? int(RegionArea(map,MapInterior(map,support))*(.27+.003*density)) : budget;
        if (onBanks && tier==startTier) {
            // Count exposed edges irrespective of which side is high.
            // Invisible closures along the domain buy no relief. Convert
            // the outstanding length to the area of half-period ridges.
            int exposed=0;
            for (const auto& rim:support) for (auto e:rim.Edges()) exposed+=e.InMap(map);
            if (descentLevels>1)
                for (auto id=regions[parents.front()].parent;id;id=regions[id].parent)
                    for (const auto& rim:regions[id].rims) for (auto e:rim.Edges()) exposed+=e.InMap(map);
            const RidgeSpacing spacing(density);
            const int dry=map.Height()*(2*map.Width()-1)-waterArea;
            const double missing=std::max(0.,spacing.rate*dry/1000.-exposed);
            quota=std::min(quota,int(missing*spacing.period/4.));
        }
        if (quota<MinimumMainPlateauArea) break;
        const auto salt=CoordinateHash(tier,0,seed);
        Bands bands;
        if (!divides.empty()) {
            auto& stats=surveys.emplace_back(BandSurvey{false,tier,quota});
            const auto& walls=divides[tier];
            const int count=int(walls.size());
            for (int i=0;i<count;++i) {
                const int peer=(i+1)%count;
                const auto rows=MapInterior(map,{walls[i]});
                const int area=RegionArea(map,rows);
                int overlap=0;
                for (auto row:rows) for (int x=row.first;x<row.past;++x)
                    overlap+=Covers(std::span(&walls[peer],1),action.Map({x,row.y}));
                stats.faces.push_back({walls[i].Edges().front().high,area,area,overlap,peer,i});
                stats.selected+=area;
                bands.push_back({{walls[i]},peer});
            }
            stats.room=stats.spaced=stats.grouped=stats.selected;
        } else if (belt) {
            auto& stats=surveys.emplace_back(BandSurvey{false,tier,quota});
            bands=NoiseRegion({0,0,map.Extent(),map.Extent()}).Bands(map,salt,stats,eligible,
                [&](Point p){return Score(p,false);},nullptr);
        } else bands=Boundaries(map,salt,quota,false,tier,eligible,tier ? &support : nullptr,open,density,
            tier ? std::span<const Point>{} : std::span<const Point>{contacts.riverBanks});
        const int peak=int(bands.size());
        if (!tier && !island.empty() && density>25) {
            // One common summit needs space for a full family of ramps
            // and an independent low landing at the foot of each one.
            const int size=RegionArea(map,island);
            // SurveyExtent has already set back this interior by one
            // full bank apron, including the diagonal turns.
            // The inner bank may itself be a starting district.
            // Price the summit out of its free centre, including the
            // dry strip each home needs between the cliff and water.
            int target=std::min(quota/2,size/2);
            for (const auto p:map.residences) if (Covers(island,p)) {
                double room=std::hypot(p.x-action.center.x,p.y-action.center.y);
                for (auto row:island) for (int x=row.first;x<row.past;++x)
                    if (homes.Contains({x,row.y}))
                        room=std::min(room,std::hypot(x-action.center.x,row.y-action.center.y));
                target=std::min(target,int(std::numbers::pi*std::pow(std::max(0.,room-MinimumPlateauSection),2)));
                break;
            }
            const int arc=MinimumPlateauSection+2*CliffPortApproach;
            if (target>=std::max(MinimumMainPlateauArea,action.order*arc*CliffPortApproach)) {
                // A summit shared by every sector needs comparable
                // approaches. Average its radial perturbation over the
                // orbit before spending the common dry shoulder.
                const double mid=.5*action.sum;
                const ReliefNoise ripple{std::max(17.,std::sqrt(target/std::numbers::pi)),salt};
                const auto profile=[&](Point p) {
                    double change=0.;
                    for (int k=0;k<action.order;++k) {
                        const auto q=action.Map(p,k);
                        change+=ripple(q.x,q.y);
                    }
                    return std::hypot(p.x-mid,p.y-mid)-CliffPortApproach*change/action.order;
                };
                const int start=std::min(island.front().y,std::ranges::min(island,{},&RegionSpan::first).first);
                const int end=std::max(island.back().y+1,std::ranges::max(island,{},&RegionSpan::past).past);
                auto top=NoiseRegion({start,start,end,end}).Central(map,target,MinimumPlateauSection,salt,
                    InteriorSide::Right,{},[&](Point p){return Covers(island,p) ? double(ShoreClearance) : 0.;},profile);
                if (top.size()==1 && Covers(top,action.center)) {
                    const auto rows=MapInterior(map,top);
                    const int count=RegionArea(map,rows);
                    int overlap=0;
                    for (auto r:rows) for (int x=r.first;x<r.past;++x)
                        overlap+=Covers(rows,action.Map({x,r.y}));
                    auto& stats=surveys.back();
                    stats.faces.push_back({action.center,count,count,overlap,int(stats.faces.size()),peak});
                    stats.selected+=count;
                    stats.grouped+=count;
                    stats.spaced+=count;
                    bands.push_back({std::move(top),peak});
                }
            }
        }
        if (!tier && shoreContact && contacts.coast && !bands.empty()) {
            std::vector<Contour> inward;
            if (belt) for (const auto& band:bands) for (const auto& rim:band.rims)
                if (TwiceDirectedArea(rim.Edges())<0 && Covers(std::span(&rim,1),action.center))
                    inward.push_back(rim);
            contacts.coast(bands,shoreContact,[&](Point p) {
                if (!divides.empty()) for (std::size_t k=0;k<divides.front().size();++k) {
                    const auto cap=strokes[k].path.back();
                    if (std::hypot(p.x-cap.x,p.y-cap.y)<=cap.r+2*MinimumPlateauSection) return false;
                }
                return map.FitsInteriorShelf(p,0,4) && !homes.Contains(p) && !occupied.Contains(p) &&
                    PassageDistance(p,false)>0.;
            },[&](Point p){
                if (Covers(inward,p)) return 1.;
                if (int(bands.size())>peak && Covers(bands.back().rims,action.center) &&
                    std::hypot(p.x-action.center.x,p.y-action.center.y)<std::sqrt(pool.innerArea/std::numbers::pi)+ShoreClearance)
                    return 1.;
                // A slender wall has no broad noise shoulder outside
                // its footprint. Measure the available bank reach from
                // the surveyed axis, independently of water pressure.
                if (!divides.empty()) {
                    const auto f=Envelope(p.x,p.y,false,true);
                    return f[Ridge]*scale+ShoreClearance+2*CliffPortApproach;
                }
                return strokes.empty() ? 0. : Score(p,false);
            });
        }
        if (open && !action.Exact() && !tier) {
            // The common shelf may surround other independent pinnacles.
            // Remove its invisible outside from the list of ordinary
            // faces, retaining every inner island and its original peer.
            const auto frame=std::ranges::find_if(bands,[&](const auto& band) {
                return std::ranges::any_of(band.rims, [&](const auto& rim) {
                    return TwiceDirectedArea(rim.Edges())>0 && ClipContourToMap(map,rim).empty();
                });
            });
            if (frame==bands.end() || frame->next!=frame-bands.begin()) {
                std::string why="missing raised perimeter";
                for (auto& b:bands) for (auto& r:b.rims) why+=" area="+std::to_string(TwiceDirectedArea(r.Edges())/2)+
                    " arcs="+std::to_string(ClipContourToMap(map,r).size());
                for (const auto& face:surveys.back().faces) why+=" face="+std::to_string(face.area)+"/"+std::to_string(face.overlap);
                throw std::runtime_error(why);
            }
            const int index=int(frame-bands.begin());
            auto& rims=frame->rims;
            for (const auto& rim:rims) if (TwiceDirectedArea(rim.Edges())<0) {
                const auto at=RoomCentre(MapInterior(map,{rim}),action.center,1);
                if (!at) throw std::runtime_error("empty common cut");
                const int id=int(action.fronts.size());
                // A common cut around a central basin follows the actual
                // exchange of its banks. Several adjacent home sectors
                // can descend to the same arm of the lower floor.
                const int period=action.riverOrder && banks.Contains(action.center) &&
                    Covers(std::span(&rim,1),action.center) ? action.riverOrder : action.order;
                action.fronts.push_back({*at,*at,id,0,action.order,false,0,period});
            }
            const auto frameId=regions.size();
            regions.push_back({0,4,std::move(rims)});
            bands.erase(frame);
            for (auto& band:bands) if (band.next>index) --band.next;
            first=int(action.fronts.size());
            next.push_back(frameId);
            frameOrder=std::gcd(action.order,map.Width()==map.Height() ? 4 : 2);
            action.frameOrder=frameOrder;
            exteriorBase=true;
        }
        for (int i=0;i<int(bands.size());++i) {
            auto& band=bands[i];
            auto rows=MapInterior(map,band.rims);
            auto site=RoomCentre(rows,action.center,MinimumPlateauSection);
            if (!site) throw std::runtime_error("unsupported ridge in free composition");
            const auto parent=std::ranges::find_if(parents,[&](std::size_t id) {
                return !id || Covers(regions[id].rims,*site);
            });
            if (parent==parents.end()) throw std::logic_error("upper shelf has no supporting face");
            if (!action.Enabled()) {
                next.push_back(regions.size());
                regions.push_back({*parent,4,std::move(band.rims)});
                continue;
            }
            const int localOrder=exteriorBase && tier ? frameOrder : action.order;
            int entrances=band.next==i ? localOrder : 0;
            // Overlap after one turn only identifies the face. A clipped
            // lobe may overlap itself without carrying a full circuit of
            // landings. On a common summit, leave a wall and both port
            // approaches between adjacent upper landings.
            // The shared-landing reduction belongs to a closed circuit.
            // Clipping against the frame produces directed open arcs
            // whose ports still exchange in the full symmetry group.
            const bool circuit=entrances && std::ranges::all_of(band.rims.front().Edges(),
                [&](const auto& edge){return edge.InMap(map);});
            if (circuit && action.Reflection() && tier>0) {
                // A shared summit centred on the mirror can have room
                // for only one approach across its transverse section.
                // Keep that passage shared instead of pairing overlapping wings.
                const int span=MinimumPlateauSection+2*CliffPortApproach;
                double breadth=0.;
                for (const auto e:band.rims.front().Edges()) {
                    const auto d=e.high-action.Map(e.high);
                    breadth=std::max(breadth,std::hypot(d.x,d.y));
                }
                if (breadth<2*span) entrances=1;
            }
            if (circuit && !action.Reflection() && (!action.Exact() || tier>0)) {
                const auto& rim=band.rims.front();
                int radius=map.Extent();
                for (const auto& e:rim.Edges()) {
                    const auto d=e.high-action.center;
                    radius=std::min(radius,int(std::hypot(d.x,d.y)));
                }
                const int room=MinimumPlateauSection+2*CliffPortApproach;
                for (;entrances>1;--entrances) {
                    if (action.order%entrances) continue;
                    // Keep the full port approach inside the rim.
                    // A turn that does not preserve the native axes
                    // needs a second wall on a common straight section.
                    constexpr int inset=CliffPortApproach;
                    const int span=room+(4%entrances ? MinimumPlateauSection : 0);
                    if (2*(radius-inset)*std::sin(std::numbers::pi/entrances)<span) {
                        // A narrow waist says nothing about the landings
                        // on the two broad ends of a shared range. Check
                        // separated approach squares in the actual face.
                        const auto peer=action.Map(*site);
                        const int half=(span+1)/2;
                        const auto fits=[&](Point p) {
                            for (int y=p.y-half;y<=p.y+half;++y) {
                                if (std::ranges::none_of(rows,[&](const auto& row) {
                                    return row.y==y && row.first<=p.x-half && row.past>p.x+half;
                                })) return false;
                            }
                            return true;
                        };
                        if (action.order!=2 || std::max(std::abs(peer.x-site->x),std::abs(peer.y-site->y))<=2*half ||
                            !fits(*site) || !fits(peer)) continue;
                    }
                    int k=1;
                    while (k<entrances && Covers(rows,action.Map(*site,k*action.order/entrances))) ++k;
                    if (k==entrances) break;
                }
            }
            // If a common outer rim runs beyond its rotated playable
            // image, the native approaches cannot form that full orbit.
            // Give neighbouring homes one shared gate on their bisector.
            Point goal=*site;
            if (!tier && entrances==action.order && !action.Exact() && entrances%2==0 &&
                int(map.residences.size())==entrances && divides.empty() &&
                std::ranges::any_of(band.rims,[](const auto& r){return TwiceDirectedArea(r.Edges())<0;})) {
                const auto& outer=band.rims.front();
                const bool clipped=std::ranges::any_of(outer.Edges(),[&](auto e){
                    return !map.FitsInteriorShelf(action.Map(e.high),0,4,CliffPortApproach);
                });
                if (clipped) {
                    const auto a=map.residences.front(),b=action.Map(a);
                    goal={(a.x+b.x)/2,(a.y+b.y)/2};
                    entrances/=2;
                }
            }
            action.fronts.push_back({*site,goal,first+band.next,4*tier,entrances,true,0,
                entrances ? (entrances==action.order ? 0 : entrances) : (localOrder==action.order ? 0 : localOrder)});
            if (!divides.empty()) {
                const auto& head=strokes[tier*action.order+i].path.back();
                action.fronts.back().goal={int(std::lround(head.x)),int(std::lround(head.y))};
                action.fronts.back().approachRadius=head.r+CliffPortApproach;
            }
            next.push_back(regions.size());
            regions.push_back({*parent,4,std::move(band.rims)});
        }
        if (!action.Enabled()) {
            parents=std::move(next);
            continue;
        }
        const int offset=int(next.size()-bands.size());
        std::map<int,const Contour*> throughBanks;
        for (int i=0;i<int(bands.size());++i) {
            for (const auto& rim:regions[next[i+offset]].rims) if (TwiceDirectedArea(rim.Edges())<0) {
                const auto at=RoomCentre(MapInterior(map,{rim}),action.fronts[first+i].inside,1);
                if (!at) continue;
                // A shore around another hill is a shared landing, not a
                // terminal hollow. The two hills have the same signed
                // level. Identify the inner one by its enclosing circuit.
                const auto hole=std::span(&rim,1);
                // A shared bank divides the circuit into separate dry
                // landings. They must have corresponding entrances.
                const bool inhabited=std::ranges::any_of(map.residences,[&](Point p){return Covers(hole,p);});
                bool through=inhabited || (contacts.shared && std::ranges::any_of(rim.Edges(),contacts.shared));
                for (int j=0;j<int(bands.size());++j) if (j!=i && Covers(hole,action.fronts[first+j].inside)) {
                    action.fronts[first+j].enclosing=first+i;
                    through=true;
                }
                // A higher ring can surround a depression on its support.
                // Its inner bank then leads down to the older depression.
                // Neither bank is a terminal directly on its outer shelf.
                // Both shores of an inhabited annulus use the same
                // realizable entrance orbit (including paired sectors).
                int period=inhabited ? action.AccessOrder(first+i) : action.order;
                for (int j=0;j<first;++j) {
                    auto& lower=action.fronts[j];
                    if (lower.hill || lower.basin || lower.low+4!=4*tier || !Covers(hole,lower.inside)) continue;
                    if (lower.terminalOf>=0) {
                        lower.enclosing=lower.terminalOf;
                        lower.terminalOf=-1;
                    }
                    if (!through) period=action.AccessOrder(first+i);
                    through=true;
                }
                if (through) action.fronts.push_back({*at,*at,int(action.fronts.size()),4*tier,period,
                    false,0,period,-1,first+i});
                else action.fronts.push_back({*at,*at,int(action.fronts.size()),4*tier,1,false,0,1,first+i});
                if (through) throughBanks.emplace(int(action.fronts.size())-1,&rim);
            }
        }
        action.LinkThroughBanks(throughBanks);
        if (offset) next.resize(1); // Only the continuous frame carries the reduced upper orbit.
        parents=std::move(next);
    }
    return (belt || contacts.raisedIsland) && regions.size()>1 ? 4 : 0;
}

std::vector<RegionSpan> SelectAnchoredPlateau(const HeightField& domain,std::span<const RegionSpan> required,
    Point low,Point high,std::uint32_t seed,std::span<const Contour> parent,int inset,int target,
    const std::function<bool(Point)>& allowed,const LandformPreference& preference,int maximum)
{
    const Bounds bounds{low.x,low.y,high.x,high.y};
    const std::array source{CurveRegionSource{1,parent}};
    const CurveRegionValues inside(domain.Extent(),source);
    // At a diagonal map edge a partially visible sample still owns
    // its in-bounds area. Test and publish exactly the same interval.
    const auto clip=[&](RegionSpan row) {
        const auto [first,last]=domain.AxisRange(row.y);
        return RegionSpan{row.y,std::max(row.first,first),std::min(row.past,last+1)};
    };
    const auto usable=[&](Bounds box) {
        if (allowed) {
            bool visible=false;
            for (int y=box.top; y<box.bottom; ++y) {
                const auto row=clip({y,box.left,box.right});
                visible|=row.first<row.past;
                for (int x=row.first; x<row.past; ++x) if (!allowed({x,y})) return false;
            }
            if (!visible) return false;
        }
        if (parent.empty()) return true;
        // Only the mandatory inlet may reach the map edge on a nested tier.
        for (int y=box.top-inset; y<box.bottom+inset; ++y)
            for (int x=box.left-inset; x<box.right+inset; ++x)
                if (!domain.Contains({x,y}) || !inside[domain.Index({x,y})]) return false;
        return true;
    };
    const NoiseRegion coarse(bounds,2);
    const auto region=coarse.HoldsAnchor(required,usable,domain,target) ? coarse : NoiseRegion(bounds,1);
    auto shape=region.SelectPlateau(seed,usable,domain,target,required,preference,maximum);
    auto area=RegionInterior(shape,domain.Extent());
    if (allowed) {
        for (auto& row : area) row=clip(row);
        std::erase_if(area,[](const auto& row){ return row.first>=row.past; });
    }
    if (!required.empty() && !RegionSpansMeet(required,area)) area.clear();
    area.insert(area.end(),required.begin(),required.end());
    area=UnionRegionSpans(std::move(area));
    // Coarse growth and the exact anchor can enclose a new hollow.
    // Keep the entire loop if any part belongs to an excluded face.
    if (required.empty()) return area;
    auto rims=OutlineRegionSpans(area,true);
    if (rims.size()>1 && std::erase_if(rims,[&](const Contour& ring) {
        if (!IsDiscardableClosedLoop(ring) || TwiceDirectedArea(ring.Edges())>=0) return false;
        const auto rows=RegionInterior({ring},domain.Extent());
        return !rows.empty() && std::ranges::all_of(rows,[&](RegionSpan row) {
            return row.first>=low.x && row.past<=high.x && row.y>=low.y && row.y<high.y &&
                domain.Contains({row.first,row.y}) && domain.Contains({row.past-1,row.y}) &&
                usable({row.first,row.y,row.past,row.y+1});
        });
    })) area=RegionInterior(rims,domain.Extent());
    return area;
}

std::vector<Contour> PlanCentralRims(const MapDomain& map,int area,int margin,std::uint32_t seed,bool depression,
    std::span<const Point> arms,const LandformPreference& bankDistance)
{
    return BasinRimsAt(map,area,margin,seed,depression,arms,bankDistance,{});
}

std::vector<Contour> FreeComposition::PoolRims(const MapDomain& map,int area,std::uint32_t seed) const
{
    const double mid=.5*map.symmetry.sum;
    const int outer=area+pool.innerArea;
    const double radius=std::sqrt(outer/std::numbers::pi);
    const ReliefNoise noise{radius,seed};
    StudioRandom style(seed,"pool-outline");
    const RimProfile outline(map.symmetry,style);
    const double free=std::max(0.,pool.limit-radius-CliffPortApproach);
    const double stretch=pool.paired || style()<.5 ? 0. : std::min({free/radius,1.6/outline.lobes,
        pool.innerArea ? .24 : .46});
    const auto distance=[&](Point p) {
        const double x=p.x-mid,y=p.y-mid,r=std::hypot(x,y);
        const double sector=2*std::numbers::pi/std::max(1,pool.sides);
        const double delta=std::remainder(std::atan2(y,x)-pool.angle,sector);
        const double normal=pool.paired ? 1.-std::min(free/radius,1./pool.sides)*std::cos(pool.sides*delta) :
            pool.sides ? std::cos(delta) : 1.;
        // Shared facets carry the large form. Close banks drift together,
        // with finer local differences left to the common shore solver.
        const double ripple=std::clamp(noise(p.x,p.y),-1.,1.);
        return r*normal/(1.+stretch*outline(x,y))-std::min(r/radius,1.)*grain*CliffPortApproach*ripple;
    };
    const auto room=[&](Point p){return pool.limit-std::hypot(p.x-mid,p.y-mid);};
    const int margin=int(std::ceil(pool.limit))+1;
    const int low=int(mid)-margin,high=int(mid)+margin+1;
    const NoiseRegion field({low,low,high,high});
    // A wet circuit is crossed in the native directions. In the
    // common profile draw the two banks towards each other at those
    // stations and return the displaced water to the flanking bays.
    const double gap=radius-std::sqrt(pool.innerArea/std::numbers::pi);
    const double span=BridgeSpan::MaximumWoodRows-2*(BankApproach::Setback+CliffPortApproach)-1;
    const double shift=pool.innerArea ? std::max(0.,(gap-span)*.5) : 0.;
    const auto neck=[&](Point p) {
        const double d=std::min(std::abs(p.x-mid),std::abs(p.y-mid));
        return shift*std::max(0.,1.-d*d/(4.*ShoreClearance*ShoreClearance));
    };
    auto rims=field.Central(map,outer,ShoreClearance,seed,InteriorSide::Left,{},room,
        [&](Point p){return distance(p)+neck(p);});
    if (pool.innerArea) {
        auto core=field.Central(map,pool.innerArea,ShoreClearance,seed,InteriorSide::Right,{},room,
            [&](Point p){return distance(p)-neck(p);});
        if (core.size()!=1) throw std::runtime_error("missing interior bank in closed water circuit");
        rims.push_back(std::move(core.front()));
    }
    return rims;
}

std::vector<Contour> PlanLakeRims(Point center,int width,int height,std::uint32_t seed)
{
    return PlanLandformRims(center,width,height,seed,true);
}

std::vector<Contour> PlanLandformRims(Point center,int width,int height,std::uint32_t seed,bool depression)
{
    const int left=center.x-width/2, top=center.y-height/2;
    const NoiseRegion basin({left,top,left+width,top+height});
    return basin.SelectLandform(seed,depression ? InteriorSide::Left : InteriorSide::Right);
}

std::vector<Contour> PlanBroadLakeRims(const HeightField& boundary,Point center,int span,int area,int openSide,
    std::uint32_t seed,const std::function<bool(Point)>& allowed,const LandformPreference& preference)
{
    const int left=center.x-span/2, top=center.y-span/2;
    const NoiseRegion basin({left,top,left+span,top+span});
    return basin.SelectBasin(boundary,seed,area,openSide,allowed,preference);
}

std::vector<RegionSpan> UnionRegionSpans(std::vector<RegionSpan> spans)
{
    std::ranges::sort(spans,{},[](RegionSpan span) { return std::pair{span.y,span.first}; });
    std::vector<RegionSpan> united;
    for (const auto span : spans) {
        if (!united.empty() && united.back().y==span.y && span.first<=united.back().past)
            united.back().past=std::max(united.back().past,span.past);
        else united.push_back(span);
    }
    return united;
}

static std::vector<RimEdge> OutlineSpanEdges(std::span<const RegionSpan> spans,bool insideOnRight)
{
    std::vector<RimEdge> edges;
    const auto add=[&](Point inside,int side) {
        edges.push_back(insideOnRight ? RimEdge{inside,side} : RimEdge{inside+Direction[side],side^2});
    };
    for (const auto span : spans) {
        add({span.first,span.y},3);
        add({span.past-1,span.y},1);
        for (int side : {0,2}) {
            const int adjacent=span.y+Direction[side].y;
            auto other=std::ranges::lower_bound(spans,adjacent,{},&RegionSpan::y);
            int x=span.first;
            for (; other!=spans.end() && other->y==adjacent && other->first<span.past; ++other) {
                for (; x<std::min(span.past,other->first); ++x) add({x,span.y},side);
                x=std::max(x,other->past);
            }
            for (; x<span.past; ++x) add({x,span.y},side);
        }
    }
    return edges;
}

std::vector<Contour> OutlineRegionSpans(std::span<const RegionSpan> spans,bool insideOnRight)
{
    return TryOrderRegionRims(OutlineSpanEdges(spans,insideOnRight)).value_or(std::vector<Contour>{});
}

bool Covers(std::span<const Contour> rims,Point at)
{
    bool inside=false;
    VisitRegionCrossings(rims,[&](int x,int y) { if (y==at.y && x<=at.x) inside=!inside; });
    return inside;
}

bool Covers(std::span<const RegionSpan> spans,Point at)
{
    auto it=std::ranges::lower_bound(spans,at.y,{},&RegionSpan::y);
    for (; it!=spans.end() && it->y==at.y && it->first<=at.x; ++it)
        if (at.x<it->past) return true;
    return false;
}

bool RegionSpansMeet(std::span<const RegionSpan> a,std::span<const RegionSpan> b)
{
    for (const auto span : a) {
        auto start=std::ranges::lower_bound(b,span.y-1,{},&RegionSpan::y);
        for (; start!=b.end() && start->y<=span.y+1; ++start) {
            const int overlap=std::min(span.past,start->past)-std::max(span.first,start->first);
            if (overlap>0 || (overlap==0 && start->y==span.y)) return true;
        }
    }
    return false;
}

int RegionArea(const MapDomain& map,std::span<const RegionSpan> spans)
{
    int area=0;
    for (const auto s : spans) {
        const auto [a,b]=map.AxisRange(s.y);
        area+=std::max(0,std::min(b+1,s.past)-std::max(a,s.first));
    }
    return area;
}

PlateauLimits DryPlateauLimits(const MapDomain& map,int density,std::uint32_t seed,int waterArea)
{
    if (!density) return {};
    const int width=map.Width(),height=map.Height(),scale=std::min(width,height);
    // Narrow crests cannot all support upper tiers. Allow the first shelf
    // to spend more of the existing weighted coverage at high density.
    const int mapArea=height*(2*width-1), dryArea=mapArea-waterArea;
    const bool largeMassif=ReliefCoverage::UsesWeightedTarget(density) && scale>=82 && CoordinateHash(width,height,seed^0x6372696du)%5==0;
    const int share=largeMassif ? 50 : 31+std::max(0,density-50)*17/50;
    const int target=std::max(MinimumMainPlateauArea,int(1LL*share*dryArea*density/10000));
    const int tolerance=std::max(64,target/20);
    const int spacing=std::clamp(scale/4,17,49);
    return {target,tolerance,spacing,largeMassif};
}

bool PreferPlateauMerge(Point center,std::uint32_t seed)
{
    return CoordinateHash(center.x,center.y,seed)%3==0;
}

// A single ring may leave and re-enter the diamond several times.
// Compare both ends of every arc, including tips on different arcs.
bool SeparatedExits(const MapDomain& map,const Contour& rim,int minimum)
{
    std::vector<Point> exits;
    for (const auto& arc : ClipContourToMap(map,rim)) if (!arc.closed) {
        if (int(arc.Edges().size())<minimum) return false;
        for (auto p : {arc.Edges().front().high,arc.Edges().back().high}) {
            for (auto q : exits) if (std::abs(p.x-q.x)+std::abs(p.y-q.y)<6) return false;
            exits.push_back(p);
        }
    }
    return true;
}

std::optional<PlateauUnion> MergePlateaus(const MapDomain& map,std::vector<RegionGuide>& regions,
    std::vector<std::size_t>& absorbed,std::span<const std::size_t> joins,
    std::vector<RegionSpan> footprint,int minimum,int budget,bool retainLongArcs)
{
    const auto base=joins.front();
    const bool addSource=!footprint.empty();
    int prior=0;
    for (auto id : joins) {
        const auto part=RegionInterior(regions[id].rims,map.Extent());
        footprint.insert(footprint.end(),part.begin(),part.end());
        prior+=RegionArea(map,part);
    }
    auto united=UnionRegionSpans(std::move(footprint));
    // A union of already edited owners introduces no new area.
    // In particular their overlapping cells count only once.
    const int added=addSource ? RegionArea(map,united)-prior : 0;
    // The half-map limit applies to a standalone plateau. A union
    // can connect several existing regions and consumes only its delta.
    if (added<minimum || added>budget) return {};
    auto rims=OutlineRegionSpans(united,true);
    if (rims.empty() || !std::ranges::all_of(rims,&Contour::closed)) return {};
    // Joining supported shapes can trap a sliver between their returns.
    // Decline that union while the original outlines are still independent.
    if (retainLongArcs && std::ranges::any_of(rims,[](const Contour& ring) {
        return TwiceDirectedArea(ring.Edges())<0 && IsDiscardableClosedLoop(ring);
    })) return {};
    if (retainLongArcs) for (const auto& rim : rims) if (!SeparatedExits(map,rim,8)) return {};
    regions[base].rims=std::move(rims);
    if (addSource) ++regions[base].sourceCount;
    for (auto id : joins.subspan(1)) AbsorbRegionSource(regions,absorbed,base,id);
    return PlateauUnion{std::move(united),added};
}

void AbsorbRegionSource(std::vector<RegionGuide>& regions,std::vector<std::size_t>& absorbed,
    std::size_t base,std::size_t other)
{
    // The source ID remains addressable until compaction. Its
    // boundary already belongs to the union, including while
    // later fixed contacts are still editing this draft.
    regions[other].rims.clear();
    absorbed[other]=base;
    regions[base].sourceCount+=regions[other].sourceCount;
    if (!regions[base].source) regions[base].source=regions[other].source;
}

std::vector<std::size_t> CompactRegions(std::vector<RegionGuide>& regions,std::span<const std::size_t> absorbed)
{
    std::vector<std::size_t> reindex(regions.size());
    std::vector<RegionGuide> active;
    for (std::size_t i=0; i<regions.size(); ++i) if (!absorbed[i]) {
        reindex[i]=active.size();
        active.push_back(std::move(regions[i]));
    }
    for (std::size_t i=1; i<regions.size(); ++i) if (absorbed[i])
        reindex[i]=reindex[RegionRoot(absorbed,i)];
    for (auto& region : active) {
        region.parent=reindex[region.parent];
        if (region.source) region.source=reindex[region.source];
    }
    regions=std::move(active);
    return reindex;
}

ReliefCoverage MeasureRelief(const MapDomain& domain,std::span<const RegionGuide> regions,int waterArea)
{
    // Water is excluded only from the denominator. A lake on a
    // plateau still covers every underlying raised tier.
    ReliefCoverage result{domain.Height()*(2*domain.Width()-1)-waterArea};
    std::vector<int> tiers(regions.size());
    for (std::size_t i=1;i<regions.size();++i) {
        const auto& r=regions[i];
        const int parent=tiers[r.parent];
        const int level=tiers[i]=parent+r.heightDifference/4;
        if (r.rims.empty()) continue;
        const int area=RegionArea(domain,MapInterior(domain,r.rims));
        // A pit takes back precisely the tiers that it lowers.
        for (int k=std::min(parent,level)+1;k<=std::max(parent,level);++k)
            (k==1 ? result.base : k==2 ? result.second : result.third)+=parent<level ? area : -area;
    }
    return result;
}

std::vector<RegionGuide> PlanDryGuides(HeightField& boundary,int density,std::uint32_t seed,
    int waterArea,std::vector<RegionGuide> regions,const ContactPlanner& contacts,
    FreeComposition* composition)
{
    if (density < 0 || density > 100) throw std::runtime_error("cliffs must be in the range 0 to 100");
    if (regions.empty()) regions.push_back({0,0,{}});
    if (density == 0) return regions;
    const int width=boundary.Width(), height=boundary.Height();
    const int scale = std::min(width,height);
    if (scale < 28) return regions;

    // A free layout is one sector without a transform. Survey the whole
    // stack before distributing residual patches with the ordinary merger.
    const bool surveyRanges=!boundary.symmetry.Enabled() && scale>=40 &&
        (density>=30 || (composition && composition->tiers));
    if (surveyRanges) {
        FreeComposition ranges;
        ranges.scale=scale/std::numbers::sqrt2;
        ranges.tiers=1+int(density>25)+int(density>65);
        ranges.shoreContact=density*.01;
        // Keep the same range sketch, shore contact and road corridors
        // that were surveyed with the water. Charge their actual area
        // before the residual merger spends any of the relief budget.
        auto& sketch=composition && composition->tiers ? *composition : ranges;
        sketch.Relief(boundary,density,seed,waterArea,regions,contacts);
    }
    const int mapArea=height*(2*width-1);
    const auto [initialTarget,tolerance,spacing,largeMassif]=DryPlateauLimits(boundary,density,seed,waterArea);
    int target=initialTarget;
    const int center = (width+height)/2;
    std::mt19937 random(seed);
    PlateauRoom room;
    PlateauRoom clearings(contacts.clearings);
    // A residual contour must respect the same finite approaches as the
    // range field. Long open roads can still climb and cross the relief.
    if (composition && std::ranges::any_of(composition->passages,
            [](const auto& p){return p.arterial && p.reach; })) {
        std::vector<RegionSpan> approaches;
        for (int y=1;y<boundary.Extent();++y) {
            const auto [lo,hi]=boundary.AxisRange(y);
            int first=-1;
            for (int x=lo;x<=hi+1;++x) {
                const bool approach=x<=hi && composition->PassageDistance({x,y},false)<=0.;
                if (approach && first<0) first=x;
                if (!approach && first>=0) { approaches.push_back({y,first,x}); first=-1; }
            }
        }
        clearings.Reserve(approaches);
    }
    const auto survey=[&] { return PlateauRoom(contacts.envelope ? contacts.envelope() : ContactPlanner::Spans{}); };
    auto banks=survey();
    struct Base { std::size_t region; std::vector<RegionSpan> footprint; };
    std::vector<Base> bases;
    std::vector<std::size_t> merged(regions.size());
    int raised=0;
    const auto centered = [](Point at,int w,int h) {
        return Bounds{at.x-w/2,at.y-h/2,at.x+(w+1)/2,at.y+(h+1)/2};
    };
    const auto mapFootprint=[&](std::vector<RegionSpan> spans) {
        for (auto& span : spans) {
            span.first=std::max({span.first,span.y-width+1,width+1-span.y});
            span.past=std::min({span.past,span.y+width,width+2*height-span.y+1});
        }
        std::erase_if(spans,[](RegionSpan span) { return span.first>=span.past; });
        return spans;
    };
    const auto areaOf=[](const std::vector<RegionSpan>& spans) {
        int area=0;
        for (const auto span : spans) area+=span.past-span.first;
        return area;
    };
    for (std::size_t id=1; id<regions.size(); ++id) {
        if (regions[id].parent) continue;
        auto mask=RegionInterior(regions[id].rims,boundary.Extent());
        const auto spans=mapFootprint(mask);
        const auto area=areaOf(spans);
        room.Reserve(spans);
        bases.push_back({id,std::move(mask)});
        raised+=area;
    }
    // The upper reaches are already inside the starting terraces.
    // Reserve the entire footprint for separation, but charge the dry
    // land quota only for what remains above the waterline. New bank
    // contacts cut ground-level water and leave these reaches intact.
    if (contacts.waterCoverage) raised-=contacts.waterCoverage().base;
    auto& action=boundary.symmetry;
    // A run of supporting ridges follows the districts it serves, even
    // if the remaining gaps between them have become small. The number
    // of players need not be the number of faces on this branch.
    int landscapeOrder=action.order;
    for (const auto& front : action.fronts)
        if (front.accessOrder>1) landscapeOrder=std::min(landscapeOrder,front.accessOrder);
    const auto family=[&](Bounds bounds,int top,std::uint32_t salt) {
        const int order=landscapeOrder;
        const int stride=action.order/order;
        const int budget=(target+tolerance-raised)/order;
        if (budget<MinimumMainPlateauArea) return;
        const Point origin{(bounds.left+bounds.right)/2,(bounds.top+bounds.bottom)/2};
        const int w=int(std::lround(bounds.Width()*std::sqrt(stride)));
        const int h=int(std::lround(bounds.Height()*std::sqrt(stride)));
        // Keep the area of the offered patch separate from its sampling
        // window. This lets the noise move material beyond any of the four
        // sides without increasing the total allowance.
        // Let a clipped patch follow an open slope past the original
        // window. A full gap budget is useful as search room, never as
        // a required amount of terrain in a narrow valley.
        const int side=std::min(spacing,int(std::ceil(std::sqrt(double(budget)))));
        const int margin=int(std::ceil(NoiseRegion::FadeWidth(std::max(side,std::min(w,h)))));
        std::vector<Point> centres;
        for (int k=0;k<order;++k) centres.push_back(action.Map(origin,k*stride));
        struct Member {
            std::vector<RegionGuide> layers{{0,0,{}}};
            std::vector<RegionSpan> footprint;
            std::vector<RegionSpan> available;
            Bounds window{};
            Point nucleus{};
            std::uint32_t salt;
            int capacity=0;
        };
        std::vector<Member> batch(order);
        for (int k=0;k<order;++k) {
            auto& m=batch[k];
            const auto centre=centres[k];
            m.salt=CoordinateHash(centre.x,centre.y,salt);
            const auto delta=action.Map(origin+Point{w,0},k*stride)-centre;
            const bool swap=std::abs(delta.y)>std::abs(delta.x);
            m.window=centered(centre,std::max(side,swap ? h : w)+2*margin,
                std::max(side,swap ? w : h)+2*margin);
            struct Limit { double x,y,d; };
            std::vector<Limit> limits;
            for (int b=0;b<order;++b) if (k!=b) {
                const auto d=centres[b]-centre;
                const auto len=std::hypot(d.x,d.y);
                if (len<=10) return;
                limits.push_back({d.x/len,d.y/len,len*.5-5});
            }
            const auto eligible=[&](Point p) {
                const auto d=p-centre;
                for (const auto& q : limits) if (q.x*d.x+q.y*d.y>q.d) return false;
                return boundary.FitsInteriorShelf(p,0,4) && !clearings.Contains(p)
                    && !banks.Contains(p) && room.Fits({p.x,p.y,p.x+1,p.y+1},m.salt^0x67902c4du);
            };
            const auto box=m.window;
            for (int y=box.top;y<box.bottom;++y) for (int x=box.left;x<box.right;) {
                if (!eligible({x,y})) { ++x; continue; }
                const auto a=x++;
                while (x<box.right && eligible({x,y})) ++x;
                m.available.push_back({y,a,x});
            }
            // One cramped corner used to shrink every other ridge,
            // leaving the same deficit to be spent in repeated groups
            // of tiny knobs. Match access, never the bounding area.
            m.capacity=std::min(w*h,areaOf(m.available));
            if (m.capacity<MinimumMainPlateauArea) return;
            const NoiseRegion region(box);
            const auto focus=RoomCentre(m.available,centre,region.SupportWidth());
            if (!focus) return;
            m.nucleus=*focus;
        }
        // The rectangles and bisectors above distribute capacity and
        // choose good nuclei. They do not prescribe a boundary. Decide
        // whether the nuclei share ground before drawing any outline.
        const auto free=[&](Point p,std::uint32_t key) {
            return boundary.FitsInteriorShelf(p,0,4) && !clearings.Contains(p) &&
                !banks.Contains(p) && room.Fits({p.x,p.y,p.x+1,p.y+1},key^0x67902c4du);
        };
        const auto allowance=[&](const Member& m) {
            return std::clamp(m.capacity*(100-NoiseRegion::Cutoff(m.salt))/100,
                MinimumMainPlateauArea,budget);
        };
        std::vector<ShelfFocus> attraction;
        int combined=0;
        for (auto& m : batch) {
            const int area=allowance(m);
            combined+=area;
            attraction.emplace_back(m.available,m.nucleus,area);
            // A patch that lies against a sampling window can continue
            // beyond it. Bound the influence by its area about the
            // actual nucleus, even when the nominal centre was wet.
            const int pad=int(std::ceil(2*std::sqrt(area/std::numbers::pi)))+margin;
            auto& r=m.window;
            r={std::min(r.left,m.nucleus.x-pad),std::min(r.top,m.nucleus.y-pad),
                std::max(r.right,m.nucleus.x+pad+1),std::max(r.bottom,m.nucleus.y+pad+1)};
        }
        const auto compatible=[&](const Member& a,const Member& b) {
            const auto d=b.nucleus-a.nucleus;
            const auto radius=[](int amount) { return std::sqrt(amount/std::numbers::pi); };
            const auto length=std::hypot(d.x,d.y);
            if (length>radius(allowance(a))+radius(allowance(b))+MinimumPlateauSection) return false;
            // Test a full dry section between the two areas. Required
            // clearings, riverbanks and previous districts are barriers.
            // No path, connecting cells or native pieces are reserved.
            const int steps=std::max(1,int(std::ceil(length)));
            for (int i=0;i<=steps;++i) {
                const Point p=a.nucleus+Point{int(std::lround(double(d.x)*i/steps)),
                    int(std::lround(double(d.y)*i/steps))};
                constexpr int r=MinimumPlateauSection/2;
                for (int y=-r;y<=r;++y) for (int x=-r;x<=r;++x)
                    if (!free(p+Point{x,y},salt)) return false;
            }
            return true;
        };
        bool shared=order>1;
        for (int k=0;k<order && shared;++k)
            shared=compatible(batch[k],batch[(k+1)%order]);
        // A shelf can have several boundaries. Only the outside wall
        // relates neighbouring districts. A dry hollow created inside
        // the shelf can be a leaf with at most one way back to it.
        // Do not give other owners or a reserved clearing that role.
        const auto oneShelf=[&](std::vector<Contour>& rims,const auto& eligible) {
            if (std::ranges::count_if(rims,[](const Contour& r) {
                return TwiceDirectedArea(r.Edges())>0;
            })!=1) return false;
            for (const auto& ring : rims) if (TwiceDirectedArea(ring.Edges())<0)
                for (auto s : RegionInterior({ring},boundary.Extent()))
                    for (int x=s.first;x<s.past;++x)
                        if (!eligible({x,s.y,x+1,s.y+1})) return false;
            // Only absorb specks the common outline rules already discard.
            std::erase_if(rims,[](const Contour& ring) {
                return TwiceDirectedArea(ring.Edges())<0 && IsDiscardableClosedLoop(ring);
            });
            return true;
        };
        const auto hollows=[&](const std::vector<Contour>& rims,int owner) {
            const int low=action.fronts[owner].low;
            for (const auto& ring : rims) if (TwiceDirectedArea(ring.Edges())<0) {
                const auto inside=RoomCentre(MapInterior(boundary,{ring}),origin,1);
                if (!inside) throw std::logic_error("empty hollow on a planned shelf");
                const int id=int(action.fronts.size());
                action.fronts.push_back({*inside,*inside,id,low,1,false,0,1,owner});
            }
        };
        // An enclosed floor belongs to this shelf even where it drops
        // back to the original level. No later proposal may build in it.
        const auto reserveShelf=[&](const std::vector<Contour>& rims,const auto& area) {
            room.Reserve(area);
            for (const auto& ring : rims) if (TwiceDirectedArea(ring.Edges())<0)
                room.Reserve(MapInterior(boundary,{ring}));
        };
        std::vector<Contour> field;
        std::vector<RegionSpan> footprint;
        int total=0;
        if (shared) {
            std::vector<RegionSpan> anchors;
            auto domain=batch.front().window;
            for (const auto& m : batch) {
                const auto& box=m.window;
                domain={std::min(domain.left,box.left),std::min(domain.top,box.top),
                    std::max(domain.right,box.right),std::max(domain.bottom,box.bottom)};
                const auto q=m.nucleus;
                constexpr int r=MinimumPlateauSection/2;
                for (int y=q.y-r;y<=q.y+r;++y) anchors.push_back({y,q.x-r,q.x+r+1});
            }
            const auto eligible=[&](Bounds cell) { return free({cell.left,cell.top},salt); };
            const auto weight=[&](Point p) {
                double best=std::numeric_limits<double>::lowest();
                for (const auto& f : attraction) best=std::max(best,f(p));
                return best;
            };
            field=NoiseRegion(domain).SelectPlateau(salt,eligible,boundary,combined,anchors,weight);
            if (!oneShelf(field,eligible)) return;
            footprint=MapInterior(boundary,field);
            total=areaOf(footprint);
            if (total<order*MinimumMainPlateauArea || total>budget*order) return;
            for (const auto& m : batch) if (!Covers(footprint,m.nucleus)) return;
        }
        // Distinct uplands on a common base may still face each other.
        // Their usable strip meanders with one shared field. Use the
        // same signed offset on both sides of every such strip.
        const ReliefNoise drift{double(spacing),salt};
        const auto separated=[&](int k,Point p) {
            const auto q=p-centres[k];
            for (int j=0;j<order;++j) if (j!=k) {
                const auto d=centres[j]-centres[k];
                const double length=std::hypot(d.x,d.y);
                const double offset=std::min(length*.25,double(margin))*drift(p.x,p.y);
                if ((q.x*d.x+q.y*d.y)/length>length*.5-5+(k<j ? offset : -offset)) return false;
            }
            return true;
        };
        std::size_t common=0;
        for (int k=0;k<order;++k) {
            auto& m=batch[k];
            const NoiseRegion region(m.window);
            const auto p=m.nucleus;
            const std::array core{RegionSpan{p.y,p.x,p.x+1}};
            std::mt19937 local(m.salt);
            if (shared) {
                // Only upper levels are individual. A cut in this
                // support cannot become a cliff on the common floor.
                const auto cap=region.ClipPlateau(field,[&](Bounds cell) {
                    return separated(k,{cell.left,cell.top});
                });
                AppendPlateau(m.layers,region,{},top,local,&cap);
            } else {
                const auto eligible=[&](Bounds cell) {
                    const Point at{cell.left,cell.top};
                    return free(at,m.salt) && separated(k,at);
                };
                auto base=region.SelectPlateau(m.salt,eligible,boundary,allowance(m),core,attraction[k]);
                if (!oneShelf(base,eligible)) return;
                m.footprint=MapInterior(boundary,base);
                const int size=areaOf(m.footprint);
                if (size<MinimumMainPlateauArea || size>budget) return;
                total+=size;
                AppendPlateau(m.layers,region,std::move(base),top,local);
            }
            common=k ? std::min(common,m.layers.size()) : m.layers.size();
            for (std::size_t j=2;j<common;++j) {
                const auto& first=batch.front().layers[j];
                auto& next=m.layers[j];
                // A small secondary patch carries no separate front
                // until it has room for a stable interior like a base.
                if (first.parent!=next.parent || first.heightDifference!=next.heightDifference ||
                    (next.heightDifference<0 ? next.rims.size()!=1 :
                        !oneShelf(next.rims,[](Bounds) { return true; })) ||
                    areaOf(MapInterior(boundary,next.rims))<MinimumMainPlateauArea)
                    common=j;
            }
        }
        // Register each related face with a witness inside its own
        // boundary. There is no need to infer identity from the nearest
        // projected centroid after the banks have moved.
        const std::size_t sharedId=regions.size();
        const std::size_t first=shared ? 2 : 1;
        if (shared) {
            const int face=int(action.fronts.size());
            const auto inside=RoomCentre(footprint,origin,1);
            if (!inside) throw std::logic_error("common plateau without a dry interior");
            action.fronts.push_back({*inside,batch.front().nucleus,face,0,order,true,0,order});
            hollows(field,face);
            reserveShelf(field,footprint);
            regions.push_back({0,4,std::move(field)});
        }
        for (std::size_t j=first;j<common;++j) {
            const int start=int(action.fronts.size());
            for (int k=0;k<order;++k) {
                const auto& m=batch[k];
                const auto& layer=m.layers[j];
                int z=0;
                for (auto ancestor=layer.parent;ancestor;ancestor=m.layers[ancestor].parent)
                    z+=m.layers[ancestor].heightDifference;
                const auto inside=RoomCentre(MapInterior(boundary,layer.rims),m.nucleus,1);
                if (!inside) throw std::logic_error("empty plateau in a planned family");
                action.fronts.push_back({*inside,*inside,start+(k+1)%order,
                    std::min(z,z+layer.heightDifference),0,layer.heightDifference>0,0,order==action.order ? 0 : order});
            }
            for (int k=0;k<order;++k) {
                const auto& layer=batch[k].layers[j];
                if (layer.heightDifference>0) hollows(layer.rims,start+k);
            }
        }
        for (auto& m : batch) {
            if (!shared) reserveShelf(m.layers[1].rims,m.footprint);
            const auto offset=regions.size()-first;
            for (std::size_t j=first;j<common;++j) {
                auto& layer=m.layers[j];
                if (shared && layer.parent==1) layer.parent=sharedId;
                else if (layer.parent) layer.parent+=offset;
                regions.push_back(std::move(layer));
            }
        }
        raised+=total;
        merged.resize(regions.size());
    };
    const auto place=[&](Bounds bounds,int top,bool mayMerge=false,int regionTarget=0) {
        const NoiseRegion region(bounds);
        // Choose the entire base before consulting the banks, including
        // large massifs, pits, merging candidates and multi-tier plateaus.
        const auto shapeSeed=random();
        if (action.Enabled()) {
            family(bounds,top,shapeSeed);
            return;
        }
        auto plateau=region.SelectPlateau(shapeSeed,[&](Bounds cell) {
            return clearings.IsClear(cell) && (mayMerge || room.Fits(cell,shapeSeed^0x67902c4du));
        },boundary,regionTarget);
        if (plateau.empty()) return;
        auto footprint=RegionInterior(plateau,boundary.Extent());
        if (!banks.Empty() && !banks.IsClear(bounds)) {
            std::vector<Contour> bankRims;
            auto core=region.ClipPlateau(plateau,[&](Bounds cell) {
                return banks.Fits(cell,shapeSeed^0x95ad74f1u);
            },&bankRims);
            if (core.empty()) return;
            if (!std::ranges::equal(core,plateau,{},&Contour::Edges,&Contour::Edges)) {
                auto dry=RegionInterior(core,boundary.Extent());
                // Existing terraces may be merged on the dry side, but their
                // fixed terminals and the land supporting them stay intact.
                const bool occupied=mayMerge && std::ranges::any_of(footprint,[&](RegionSpan row) {
                    return !room.IsClear({row.first,row.y,row.past,row.y+1});
                });
                if (contacts && !occupied) {
                    const auto separated=bankRims.empty() ? std::vector<RegionSpan>{} : RegionInterior(bankRims,boundary.Extent());
                    auto fragments=contacts(footprint,separated.empty() ? dry : separated,target+tolerance-raised,
                        [&](Point p){return !room.Contains(p) && !clearings.Contains(p);});
                    if (!fragments.empty()) {
                        const auto source=regions.size();
                        const std::array original{CurveRegionSource{1,plateau}};
                        const CurveRegionValues beforeCut(boundary.Extent(),original);
                        for (auto& fragment : fragments) {
                            auto parts=RegionInterior(fragment.rims,boundary.Extent());
                            const auto visible=mapFootprint(parts);
                            const int fragmentArea=areaOf(visible);
                            raised+=fragmentArea;
                            room.Reserve(visible);
                            bases.push_back({regions.size(),std::move(parts)});
                            // Derive the usable interior separately on each
                            // side of a river. Higher tiers cannot span a cut.
                            const std::array owner{CurveRegionSource{1,fragment.rims}};
                            const CurveRegionValues inside(boundary.Extent(),owner);
                            auto support=region.ClipPlateau(fragment.rims,[&](Bounds box) {
                                // Interior leaves at least four cells on each side.
                                // Widen this shelf only at the new dry returns
                                // where a ramp can land outside the shore reserve.
                                constexpr int shoulder=2;
                                for (int y=box.top-shoulder; y<box.bottom+shoulder; ++y)
                                    for (int x=box.left-shoulder; x<box.right+shoulder; ++x) {
                                        const bool within=x>=box.left && x<box.right && y>=box.top && y<box.bottom;
                                        if (!boundary.Contains({x,y})) {
                                            if (within) return false;
                                            continue;
                                        }
                                        const auto at=boundary.Index({x,y});
                                        if (!inside[at] && (within || (!banks.Contains({x,y}) && beforeCut[at]))) return false;
                                    }
                                return true;
                            });
                            const auto base=regions.size();
                            AppendPlateau(regions,region,std::move(fragment.rims),top,random,&support);
                            regions[base].source=source;
                        }
                        banks=survey();
                        merged.resize(regions.size());
                        return;
                    }
                }
                plateau=std::move(core);
                footprint=std::move(dry);
            }
        }
        auto spans=mapFootprint(footprint);
        const int area=areaOf(spans);
        std::vector<std::size_t> joins;
        Base* base=nullptr;
        if (mayMerge) for (auto& other : bases) {
            if (merged[other.region] || !RegionSpansMeet(footprint,other.footprint)) continue;
            if (!base) base=&other;
            joins.push_back(other.region);
        }
        if (base) {
            auto result=MergePlateaus(boundary,regions,merged,joins,std::move(footprint),
                MinimumMainPlateauArea,target+tolerance-raised);
            if (!result) return;
            base->footprint=std::move(result->footprint);
            room.Reserve(spans);
            raised+=result->added;
            return;
        }
        if (area<MinimumMainPlateauArea
            || area>mapArea/2 || raised+area>target+tolerance || (mayMerge && !room.IsClear(bounds))) return;
        const auto previous=regions.size();
        AppendPlateau(regions,region,std::move(plateau),top,random);
        for (std::size_t id=previous; id<regions.size(); ++id) for (const auto& rim : regions[id].rims) {
            if (!SeparatedExits(boundary,rim,8)) {
                regions.resize(previous);
                return;
            }
        }
        room.Reserve(spans);
        merged.resize(regions.size());
        bases.push_back({previous,std::move(footprint)});
        raised+=area;
    };
    if (!surveyRanges && density>=30 && scale>=82) {
        const int span=scale*(largeMassif ? 102+int(random()%40) : 32+int(random()%46))/100;
        const int halfDrift=std::max(2,(scale-span-7)/5);
        const auto drift = [&]() { return static_cast<int>(random()%(2*halfDrift+1))-halfDrift; };
        auto massif=centered({center+drift(),center+drift()},span,span-3);
        if (action.Enabled()) {
            // Place a broad feature in one of the sectors, away from
            // their common origin. Symmetric copies share the total quota.
            const double angle=2*std::numbers::pi*random()/std::mt19937::max();
            const int radius=scale/3;
            const Point at{center+int(radius*std::cos(angle)),center+int(radius*std::sin(angle))};
            const int size=std::min(span,int(std::sqrt(double(std::max(0,target-raised))/action.order)));
            massif=centered(at,std::max(1,size),std::max(1,size-3));
        }
        place(massif,density>=70 ? 12 : 8,false,largeMassif ? target-tolerance/2 : 0);
    }
    // A broad second or third level can satisfy the dense setting
    // without filling in every open plain. Continue the same survey
    // with the remaining dry-area allowance, never restart the draw.
    int measured=-1;
    bool satisfied=false;
    const auto enough=[&] {
        if (!ReliefCoverage::UsesWeightedTarget(density)) return raised && raised>=initialTarget-tolerance;
        if (measured==raised) return satisfied;
        measured=raised;
        const auto wet=contacts.waterCoverage ? contacts.waterCoverage() : WaterCoverage{waterArea};
        const int deficit=MeasureRelief(boundary,regions,wet.area).Dry(wet).Deficit(density);
        satisfied=!deficit;
        target=std::max(initialTarget,raised+deficit);
        return satisfied;
    };
    for (const int pitch : {spacing,std::max(12,spacing/2)}) {
        if (enough()) break;
        std::vector<Point> centers;
        const int phase=center%pitch;
        for (int y=phase; y<boundary.Extent(); y+=pitch) for (int x=phase; x<boundary.Extent(); x+=pitch) {
            if (!boundary.Contains({x,y})) continue;
            const int drift=pitch/5;
            const int dx=static_cast<int>(random()%(2*drift+1))-drift;
            const int dy=static_cast<int>(random()%(2*drift+1))-drift;
            centers.push_back({x+dx,y+dy});
        }
        std::shuffle(centers.begin(),centers.end(),random);
        for (const auto at : centers) {
            if (enough()) break;
            const int maxSpan=std::max(16,static_cast<int>(std::sqrt(2.*(target+tolerance-raised)/action.order)));
            // The survey pitch spaces candidates, it does not prescribe
            // their size. A shared random scale preserves broad basins and
            // small outcrops, with a long tail of much larger massifs.
            const double draw=double(random())/std::mt19937::max();
            const double span=17+pitch*(.33+2.8*draw*draw*draw);
            const double aspect=.68+.64*double(random())/std::mt19937::max();
            const int w=std::clamp(int(std::lround(span*aspect)),15,maxSpan);
            const int h=std::clamp(int(std::lround(span/aspect)),15,maxSpan);
            const int selector=static_cast<int>(random()%100);
            const int top=selector<10 ? 0 : selector<20+density/3 ? 8 : 4;
            const bool merge=PreferPlateauMerge(at,seed);
            place(centered(at,w,h),top,merge);
        }
    }
    if (!raised && banks.Empty()) {
        if (action.Enabled()) {
            auto central=PlanCentralRims(boundary,initialTarget,8,seed,false);
            if (!central.empty()) {
                regions.push_back({0,4,std::move(central)});
                merged.resize(regions.size());
            }
        } else place(centered({center,center},std::max(15,scale/3),std::max(15,scale/3)),4);
    }
    CompactRegions(regions,merged);
    return regions;
}

std::vector<RegionSpan> RegionInterior(const std::vector<Contour>& rims,int extent)
{
    const auto crossings=RegionCrossingsByRow(rims,extent);
    std::vector<RegionSpan> interior;
    for (int y=0; y<extent; ++y) {
        const auto& row=crossings[y];
        for (std::size_t j=0; j<row.size(); j+=2) {
            const int first=std::max(0,row[j]),past=std::min(extent,row[j+1]);
            if (first<past) interior.push_back({y,first,past});
        }
    }
    return interior;
}

static void ClipSpans(const MapDomain& map,std::vector<RegionSpan>& spans)
{
    for (auto& row : spans) {
        const auto [a,b]=map.AxisRange(row.y);
        row.first=std::max(a,row.first);
        row.past=std::min(b+1,row.past);
    }
    std::erase_if(spans,[](RegionSpan r){ return r.first>=r.past; });
}

std::vector<RegionSpan> MapInterior(const MapDomain& map,const std::vector<Contour>& rims)
{
    auto result=RegionInterior(rims,map.Extent());
    ClipSpans(map,result);
    return result;
}

bool ConnectedInLocalSize(const MapDomain& map,const std::vector<Contour>& rims,int datum)
{
    // A connection beyond LocalSize may join two playable reaches. Require
    // a single component among those intersecting LocalSize.
    bool local=false;
    const auto parts=RegionComponents(MapInterior(map,rims));
    for (const auto& part : parts) {
        const bool visible=std::ranges::any_of(part,[&](RegionSpan row) {
            for (int x=row.first; x<row.past; ++x)
                if (map.InsideLocalSize({x,row.y},datum)) return true;
            return false;
        });
        if (visible && local) return false;
        local|=visible;
    }
    return !parts.empty();
}

std::vector<Contour> MapRims(const MapDomain& map)
{
    std::vector<RegionSpan> spans;
    for (int y=0; y<map.Extent(); ++y) {
        const auto [a,b]=map.AxisRange(y);
        if (a<=b) spans.push_back({y,a,b+1});
    }
    return OutlineRegionSpans(spans,true);
}

std::vector<std::vector<RegionSpan>> RegionComponents(std::span<const RegionSpan> rows,
    std::span<const RimEdge> dividers)
{
    // A hydraulic seam is a cut, not a missing row of water. Split
    // vertical contacts within a span and horizontal ones between rows.
    std::set<Point> vertical,horizontal;
    std::vector<RegionSpan> split;
    if (!dividers.empty()) {
        for (auto e:dividers) {
            auto p=std::min(e.Start(),e.End());
            (e.outward%2 ? vertical : horizontal).insert(p);
        }
        for (auto r:rows) {
            for (int x=r.first+1;x<r.past;++x) if (vertical.contains({x,r.y})) {
                split.push_back({r.y,r.first,x});
                r.first=x;
            }
            split.push_back(r);
        }
        rows=split;
    }
    // Scan only overlapping intervals on successive rows. The smallest
    // incident index identifies a component even when two arms rejoin.
    std::vector<std::size_t> groups;
    const auto root=[&](std::size_t i) {
        while (groups[i]!=i) i=groups[i]=groups[groups[i]];
        return i;
    };
    std::size_t first=0;
    for (std::size_t i=0; i<rows.size(); ++i) {
        const auto& r=rows[i];
        groups.push_back(i);
        while (first<i && (rows[first].y<r.y-1 ||
            (rows[first].y==r.y-1 && rows[first].past<=r.first))) ++first;
        for (auto j=first; j<i && rows[j].y==r.y-1 && rows[j].first<r.past; ++j) {
            if (!horizontal.empty()) {
                int x=std::max(r.first,rows[j].first),past=std::min(r.past,rows[j].past);
                while (x<past && horizontal.contains({x,r.y})) ++x;
                if (x==past) continue;
            }
            const auto a=root(j),b=root(i);
            groups[std::max(a,b)]=std::min(a,b);
        }
    }
    std::vector<std::vector<RegionSpan>> result;
    std::vector<std::size_t> ids(groups.size());
    for (std::size_t i=0; i<rows.size(); ++i) {
        const auto a=root(i);
        if (i==a) {
            ids[i]=result.size();
            result.emplace_back();
        }
        result[ids[a]].push_back(rows[i]);
    }
    return result;
}

std::vector<Contour> ExpandRegionRims(const MapDomain& map,const std::vector<Contour>& rims,int reach,bool square)
{
    if (reach<0) throw std::invalid_argument("negative outline offset");
    return OffsetRims(map,rims,reach,[&](int dy) { return square ? reach : reach-std::abs(dy); });
}

std::vector<Contour> OrderRegionRims(std::vector<RimEdge> edges)
{
    std::ranges::sort(edges,{},TraceOrder);
    return OrderEdges(edges);
}

std::vector<Contour> CombineRegionRims(std::span<const Contour> a,std::span<const Contour> b,
    RimOperation operation,bool insideOnRight)
{
    // Sweep each family of parallel unit edges along its normal. At a
    // coincidence both windings change together. Only a change across
    // the combined boundary emits an edge, even at a shared corner.
    struct Event {
        int axis,line,position,operand,delta;
        auto operator<=>(const Event&) const = default;
    };
    std::vector<Event> events;
    const auto add=[&](std::span<const Contour> rims,int operand) {
        for (const auto& rim : rims) {
            if (!rim.closed) throw std::invalid_argument("open arc in region composition");
            for (auto e : rim.Edges()) {
                const auto v=e.Start();
                if (e.outward%2)
                    events.push_back({1,e.high.y,v.x,operand,e.outward==3 ? 1 : -1});
                else
                    events.push_back({0,e.high.x,v.y,operand,e.outward==0 ? 1 : -1});
            }
        }
    };
    add(a,0);
    add(b,1);
    std::ranges::sort(events);
    std::vector<RimEdge> edges;
    for (std::size_t i=0; i<events.size();) {
        const auto axis=events[i].axis,line=events[i].line;
        int winding[2]{};
        const auto interior=[&] {
            if (operation==RimOperation::Join) return winding[0] || winding[1];
            if (operation==RimOperation::Intersect) return winding[0] && winding[1];
            return winding[0] && !winding[1];
        };
        const auto same=[&]{ return i<events.size() && events[i].axis==axis && events[i].line==line; };
        while (same()) {
            const bool before=interior();
            const int at=events[i].position;
            do {
                const auto& e=events[i++];
                winding[e.operand]+=e.delta;
            } while (same() && events[i].position==at);
            if (before==interior()) continue;
            RimEdge edge=axis ? RimEdge{{at,line},3} : RimEdge{{line,at},0};
            if (before==insideOnRight) edge={edge.Low(),edge.outward^2};
            edges.push_back(edge);
        }
        if (winding[0] || winding[1]) throw std::invalid_argument("unbalanced region winding");
    }
    return OrderRegionRims(std::move(edges));
}

std::optional<std::vector<Contour>> TryOrderRegionRims(std::vector<RimEdge> edges)
{
    try { return OrderRegionRims(std::move(edges)); }
    catch (const AmbiguousRim&) { return {}; }
}

std::vector<Contour> ClipContourToMap(const MapDomain& boundary,const Contour& rim,std::size_t waterRegion)
{
    if (rim.Edges().empty()) return {};
    const auto visible=[&](const RimEdge& edge) {
        return edge.InMap(boundary);
    };
    const auto hidden=std::ranges::find_if_not(rim.Edges(),visible);
    if (hidden==rim.Edges().end()) return {{rim.low,rim.closed,rim.Edges(),waterRegion}};
    const std::size_t count=rim.Edges().size();
    const std::size_t start=rim.closed ? (static_cast<std::size_t>(hidden-rim.Edges().begin())+1)%count : 0;
    std::vector<Contour> clipped;
    std::vector<RimEdge> arc;
    for (std::size_t i=0; i<count; ++i) {
        const auto& edge=rim.Edges()[(start+i)%count];
        if (visible(edge)) arc.push_back(edge);
        else if (!arc.empty()) {
            clipped.emplace_back(rim.low,false,std::move(arc),waterRegion);
            arc.clear();
        }
    }
    if (!arc.empty()) clipped.emplace_back(rim.low,false,std::move(arc),waterRegion);
    return clipped;
}

// Inverse of ClipContourToMap. Keep the original off-map closure and reject
// edits that change the order or the anchors of the visible intervals.
void RejoinVisibleArcs(const MapDomain& domain,Contour& rim,std::span<const Contour> arcs,
    const std::set<RimEdge>& seams)
{
    const auto inMap=[&](const RimEdge& e) { return e.InMap(domain); };
    const auto visible=[&](const RimEdge& e) { return inMap(e) && !seams.contains(e); };
    const auto& source=rim.Edges();
    // Map clipping precedes the cut at fixed seams. Match its order
    // even when a fixed seam precedes the first hidden edge.
    auto hidden=std::ranges::find_if_not(source,inMap);
    if (hidden==source.end()) hidden=std::ranges::find_if_not(source,visible);
    if (hidden==source.end() && rim.closed) {
        if (arcs.size()!=1 || !arcs.front().closed || arcs.front().Edges().empty())
            throw std::logic_error("lost closed region during guide edit");
        rim={rim.low,true,arcs.front().Edges(),rim.waterRegion};
        return;
    }
    const auto start=rim.closed ? (hidden-source.begin()+1)%source.size() : 0;
    const auto at=[&](std::size_t i) -> const RimEdge& { return source[(start+i)%source.size()]; };
    std::vector<RimEdge> joined;
    for (std::size_t i=0; i<source.size();) {
        if (!visible(at(i))) { joined.push_back(at(i++)); continue; }
        const auto first=i;
        while (i<source.size() && visible(at(i))) ++i;
        if (arcs.empty() || arcs.front().closed || arcs.front().Edges().empty()
            || arcs.front().Edges().front().Start()!=at(first).Start() || arcs.front().Edges().back().End()!=at(i-1).End())
            throw std::logic_error("edited interval lost its original map-edge anchors");
        const auto& run=arcs.front().Edges();
        joined.insert(joined.end(),run.begin(),run.end());
        arcs=arcs.subspan(1);
    }
    if (!arcs.empty()) throw std::logic_error("unexpected interval in edited region");
    rim={rim.low,rim.closed,std::move(joined),rim.waterRegion};
}

std::vector<Contour> OutlineCellRegion(std::span<const Point> geometry,bool insideOnRight)
{
    std::vector<RegionSpan> spans;
    spans.reserve(geometry.size());
    for (const auto at : geometry) spans.push_back({at.y,at.x,at.x+1});
    return OrderRegionRims(OutlineSpanEdges(UnionRegionSpans(std::move(spans)),insideOnRight));
}

std::vector<Contour> DescribeRegionLevels(const std::vector<RegionGuide>& regions,HeightField& view)
{
    std::vector<int> levels(regions.size(),view.BaseLevel());
    std::vector<Contour> guides;
    std::vector<CurveRegionSource> sources;
    for (std::size_t i=1; i<regions.size(); ++i) {
        const auto& region=regions[i];
        const int outside=levels[region.parent];
        levels[i]=outside+region.heightDifference;
        sources.push_back({levels[i],region.rims});
        for (auto rim : region.rims) {
            rim.low=std::min(levels[i],outside);
            auto clipped=ClipContourToMap(view,rim);
            guides.insert(guides.end(),std::make_move_iterator(clipped.begin()),std::make_move_iterator(clipped.end()));
        }
    }
    view.UseRegionLevels(CurveRegionValues(view.Extent(),sources,view.BaseLevel()));
    std::ranges::sort(guides,{},[](const Contour& contour) { return TraceOrder(contour.Edges().front()); });
    return guides;
}

HeightField ReadHeightField(const std::filesystem::path& path,std::vector<RegionGuide>& regions)
{
    std::ifstream input(path);
    int width=0, height=0;
    if (!(input>>width>>height)) throw std::runtime_error("invalid height field header");
    HeightField ground(width,height);
    // Import is a decoder for supplied observations. Convert their
    // original outlines at the input boundary, before planning starts.
    std::array<std::vector<RegionSpan>,3> tiers;
    Point at{};
    int level;
    while (input>>at.x) {
        if (!(input>>at.y>>level)) throw std::runtime_error("incomplete height field record");
        if (!ground.Contains(at) || level<0 || level>12 || level%4)
            throw std::runtime_error("invalid dry terrain cell or elevation");
        for (int k=0; k<level/4; ++k) tiers[k].push_back({at.y,at.x,at.x+1});
    }
    if (!input.eof()) throw std::runtime_error("invalid height field record");
    const int size=(2*width-1)*height;
    for (auto& layer : tiers) {
        layer=UnionRegionSpans(std::move(layer));
        if (RegionArea(ground,layer)==size) ground.baseLevel_+=4;
    }
    regions={{0,0,{}}};
    std::set<RimEdge> boundaries;
    for (int k=ground.baseLevel_/4; k<int(tiers.size()) && !tiers[k].empty(); ++k) {
        auto rims=OutlineRegionSpans(tiers[k],true);
        if (rims.empty()) throw std::runtime_error("invalid source region in height field");
        // Nested tiers sharing a visible edge would jump more than one
        // level. Check the actual contours, including open-ended ledges.
        for (const auto& rim : rims) for (auto e : rim.Edges())
            if (e.InMap(ground) && !boundaries.insert(e).second) {
                const auto p=e.Low();
                throw std::runtime_error("unseparated cliff tiers at ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
            }
        regions.push_back({regions.size()-1,4,std::move(rims)});
    }
    return ground;
}
}
