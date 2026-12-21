#include "HeightField.h"
#include "ContourEdit.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <numbers>
#include <map>
#include <random>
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
    const auto crosses=[&](const auto& line) {return (std::ranges::upper_bound(line,x)-line.begin())%2;};
    int value=background_;
    for (const auto& region : (*rows_)[y]) if (crosses(region.x)) value=region.value;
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
using EdgeKey = std::tuple<int,Point,int>;
class AmbiguousRim : public std::runtime_error {
public:
    AmbiguousRim() : std::runtime_error("ambiguous cliff contour") {}
};

auto TraceOrder(const RimEdge& edge)
{
    const auto low=edge.Low();
    return std::tuple{low.y,low.x,edge.outward^2};
}

std::vector<Contour> OrderEdges(const std::vector<RimEdge>& edges,const std::vector<int>& datums)
{
    std::map<EdgeKey,std::size_t> index;
    for (std::size_t i=0; i<edges.size(); ++i)
        index.emplace(EdgeKey{datums[i],edges[i].Start(),edges[i].outward},i);
    const std::size_t stop=edges.size();
    std::vector<std::size_t> successors(stop,stop);
    std::vector<bool> preceded(stop), used(stop);
    for (std::size_t i=0; i<stop; ++i) {
        // A right turn keeps diagonally touching regions on separate rings.
        for (const int turn : {1,0,3}) {
            const auto next=index.find({datums[i],edges[i].End(),(edges[i].outward+turn)%4});
            if (next==index.end()) continue;
            if (preceded[next->second]) throw AmbiguousRim();
            successors[i]=next->second;
            preceded[next->second]=true;
            break;
        }
    }
    std::vector<Contour> result;
    const auto trace = [&](std::size_t first) {
        std::vector<RimEdge> path;
        std::map<Point,std::size_t> stations{{edges[first].Start(),0}};
        std::size_t edge=first;
        while (edge!=stop && !used[edge]) {
            used[edge]=true;
            path.push_back(edges[edge]);
            const auto [join,added]=stations.try_emplace(edges[edge].End(),path.size());
            if (!added) {
                // A lobe may touch another lobe or an open rim at one
                // corner. Extract the closed interval at that vertex.
                const auto start=join->second;
                if (!start) {
                    result.emplace_back(datums[first],true,std::move(path));
                    path.clear();
                    stations.clear();
                    stations.emplace(edges[edge].End(),0);
                } else {
                    const auto from=path.begin()+start;
                    result.push_back({datums[first],true,{from,path.end()}});
                    for (auto part=from+1; part!=path.end(); ++part) stations.erase(part->Start());
                    path.erase(from,path.end());
                }
            }
            edge=successors[edge];
        }
        if (!path.empty()) result.emplace_back(datums[first],false,std::move(path));
    };
    for (std::size_t i=0; i<stop; ++i) if (!preceded[i] && !used[i]) trace(i);
    for (std::size_t i=0; i<stop; ++i) if (!used[i]) trace(i);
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

enum class InteriorSide { Right, Left };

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
        std::span<const Point> arms) const
    {
        const auto& group=map.symmetry;
        const double mid=.5*group.sum;
        const double radius=std::sqrt(target/std::numbers::pi);
        const ReliefNoise noise{std::clamp(radius,17.,88.),seed};
        Mask support(count_),selected(count_);
        std::vector<std::pair<double,std::size_t>> costs;
        for (int y=0;y<rows_;++y) for (int x=0;x<columns_;++x) {
            const auto p=CellBounds({x,y});
            const auto d=std::hypot(p.left-mid,p.top-mid);
            // A shared body occurs once. It can use real space that
            // would not fit another copy in a different sector.
            const int clearance=std::min(map.Width()-margin-1-std::abs(p.left-p.top),
                map.Height()-margin-1-std::abs(p.left+p.top-group.sum));
            if (clearance<0) continue;
            const double ripple=noise(p.left,p.top);
            double distance=d;
            if (!arms.empty()) {
                // Distance to the union of medials. Each arm may grow
                // different banks; the shared spine remains connected.
                for (const auto arm : arms) {
                    const double x0=p.left-mid,y0=p.top-mid;
                    const double t=std::clamp((x0*arm.x+y0*arm.y)/(arm.x*arm.x+arm.y*arm.y),0.,1.);
                    distance=std::min(distance,std::hypot(x0-t*arm.x,y0-t*arm.y));
                }
            }
            const auto id=Index({x,y});
            support[id]=1;
            const double edge=std::max(0.,1.-double(clearance)/std::max(1,margin));
            costs.emplace_back(distance*std::exp(-ripple+edge*edge),id);
        }
        if (costs.empty() || target<=0) return {};
        auto limit=costs.begin()+std::min(target,int(costs.size()))-1;
        std::nth_element(costs.begin(),limit,costs.end());
        for (const auto& [cost,id] : costs) selected[id]=cost<=limit->first;
        return Outline(KeepMainLandform(SupportedCells(selected),support),side);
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
            if (std::ranges::any_of(required,[&](RegionSpan row) {
                return box.top<=row.y && row.y<box.bottom && row.first<box.right && row.past>box.left;
            })) anchors.push_back({x,y});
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
    void WidenNecks(Mask& land,std::span<const Point> anchors) const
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
                if (!Has(land,q) || held[Index(q)] || !SimpleEdge(land,q)) continue;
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
        const LandformPreference& preference={},std::vector<double>* priorities=nullptr) const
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
            const double score=noise((box.left+box.right)*.5,(box.top+box.bottom)*.5)-.62*fade*fade;
            scores[Index(at)]=score+(preference ? preference({box.left,box.top}) : 0.);
            if (!target) values.push_back(scores[Index(at)]);
        }
        if (!target) {
            const auto cutoff=values.begin()+values.size()*Cutoff(seed)/100;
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
        if (target || (!anchors.empty() && !attached)) {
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
            while (!frontier.empty() && (areaTaken<target || parts>1)) {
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
            result=SupportedCells(result,4/pitch_);
        }
        if (priorities) *priorities=std::move(scores);
        return KeepMainLandform(result,support,anchors,secondary);
    }

    Mask Interior(const Mask& plateau,int clearance,std::uint32_t seed) const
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
            const int extra=value>clearance+3 ? 0 :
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
        return OrderEdges(edges,std::vector<int>(edges.size(),0));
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
        std::vector<Mask>* secondary=nullptr) const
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
                    for (int dy=-4; dy<=4; ++dy) for (int dx=-4; dx<=4; ++dx)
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
    std::span<const Point> arms)
{
    const int span=std::min(map.Extent(),std::max(12,int(std::ceil(3*std::sqrt(double(area))))));
    const int start=(map.symmetry.sum-span+1)/2;
    const NoiseRegion region({start,start,start+span,start+span});
    return region.Central(map,area,margin,seed,depression ? InteriorSide::Left : InteriorSide::Right,arms);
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
    // At the legacy 100 setting the inland planner targets about 31% raised
    // dry land. Count each footprint once, including underneath upper tiers.
    const int mapArea=height*(2*width-1), dryArea=mapArea-waterArea;
    const bool largeMassif=ReliefCoverage::UsesWeightedTarget(density) && scale>=82 && CoordinateHash(width,height,seed^0x6372696du)%5==0;
    const int target=std::max(MinimumMainPlateauArea,(largeMassif ? 50 : 31)*dryArea*density/10000);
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
    int waterArea,std::vector<RegionGuide> regions,const ContactPlanner& contacts)
{
    if (density < 0 || density > 100) throw std::runtime_error("cliffs must be in the range 0 to 100");
    if (regions.empty()) regions.push_back({0,0,{}});
    if (density == 0) return regions;
    const int width=boundary.Width(), height=boundary.Height();
    const int scale = std::min(width,height);
    if (scale < 28) return regions;

    const int mapArea=height*(2*width-1);
    const auto [initialTarget,tolerance,spacing,largeMassif]=DryPlateauLimits(boundary,density,seed,waterArea);
    int target=initialTarget;
    const int center = (width+height)/2;
    std::mt19937 random(seed);
    PlateauRoom room;
    const PlateauRoom clearings(contacts.clearings);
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
                    auto fragments=contacts(footprint,separated.empty() ? dry : separated,target+tolerance-raised);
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
    if (density>=30 && scale>=82) {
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

std::vector<std::vector<RegionSpan>> RegionComponents(std::span<const RegionSpan> rows)
{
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
    std::vector<RegionSpan> spans;
    for (auto r : MapInterior(map,rims)) for (int y=-reach; y<=reach; ++y) {
        const int delta=square ? reach : reach-std::abs(y);
        spans.push_back({r.y+y,r.first-delta,r.past+delta});
    }
    ClipSpans(map,spans);
    return OutlineRegionSpans(UnionRegionSpans(std::move(spans)),true);
}

std::vector<Contour> OrderRegionRims(std::vector<RimEdge> edges)
{
    std::ranges::sort(edges,{},TraceOrder);
    return OrderEdges(edges,std::vector<int>(edges.size(),0));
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
