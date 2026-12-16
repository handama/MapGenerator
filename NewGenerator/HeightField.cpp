#include "HeightField.h"
#include "ContourEdit.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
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

MapDomain::MapDomain(int width, int height) : width_(width), height_(height), extent_(0)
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

std::pair<int,int> MapDomain::AxisRange(int lane) const
{
    // Both diagonal bounds and the width of the diamond apply.
    // An outside lane has an empty interval.
    return {std::abs(width_-lane)+1,std::min(width_+lane-1,width_+2*height_-lane)};
}

bool MapDomain::Contains(Point at) const
{
    const auto [first,last]=AxisRange(at.y);
    return at.x>=first && at.x<=last;
}

bool MapDomain::InsideLocalSize(Point at,int level,int slope) const
{
    return level!=Outside && Contains(at) && LocalSize().Contains(width_,{at.x,at.y},level,slope);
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

double LatticeValue(std::uint32_t seed,int x,int y)
{
    return (static_cast<int>(CoordinateHash(x,y,seed)%257)-128)/128.;
}

// The original generator's fixed-point ShapeNoise. Periods are measured in
// actual map cells, so the variation scale is independent of the planning grid.
double ShapeNoise(int x,int y,int period,std::uint32_t seed)
{
    const auto axis=[period](int position) {
        const int knot=position>=0 ? position/period : (position+1)/period-1;
        const int fraction=(position-knot*period)*256/period;
        return std::pair{knot,fraction*fraction*(768-2*fraction)/65536};
    };
    const auto [cx,wx]=axis(x);
    const auto [cy,wy]=axis(y);
    const auto corner=[seed](int a,int b) { return static_cast<int>(CoordinateHash(a,b,seed)%257)-128; };
    const int top=corner(cx,cy)*(256-wx)+corner(cx+1,cy)*wx;
    const int bottom=corner(cx,cy+1)*(256-wx)+corner(cx+1,cy+1)*wx;
    return ((top*(256-wy)+bottom*wy)/65536)/128.;
}

enum class InteriorSide { Right, Left };

class NoiseRegion {
    // Local noise samples have no terrain material, height or owner.
    // Only the resulting closed outlines leave the sampler.
    using Mask=std::vector<std::uint8_t>;
    using Landform=std::vector<Contour>;
public:
    explicit NoiseRegion(Bounds bounds,int pitch=4)
        : bounds_(bounds), columns_(bounds.Width()/pitch), rows_(bounds.Height()/pitch),
          count_(static_cast<std::size_t>(columns_)*rows_) {}

    Landform SelectLandform(std::uint32_t seed,InteriorSide side) const
    {
        return Outline(SelectShape(Mask(count_,1),seed),side);
    }

    Landform SelectBasin(const HeightField& map,std::uint32_t seed,int target,int openSide) const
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
            if (!eligible) continue;
            const auto index=Index({x,y});
            for (int yy=box.top; yy<box.bottom; ++yy) for (int xx=box.left; xx<box.right; ++xx)
                coverage[index]+=map.Contains({xx,yy});
            support[index]=coverage[index]>0;
        }
        return Outline(SelectShape(support,seed,coverage,target),InteriorSide::Left);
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
        std::span<const RegionSpan> required={}) const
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
        const auto samples=SelectShape(support,seed,coverage,target,anchors);
        if (samples.empty()) return {};
        if (std::ranges::all_of(support,[](auto cell) { return cell!=0; }))
            return Outline(samples,InteriorSide::Right);
        return SupportedPlateau(samples,support);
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
        return Outline(SelectShape(Interior(SamplesInside(parent),2),seed),InteriorSide::Left);
    }

    std::vector<Landform> Peaks(const Landform& parent,int inset,std::uint32_t seed,bool split=true) const
    {
        std::vector<Landform> rims;
        for (const auto& sample : Summits(Interior(SamplesInside(parent),inset),seed,split))
            rims.push_back(Outline(sample,InteriorSide::Right));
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
    Mask SupportedCells(const Mask& mask) const
    {
        // Keep enough cross section for both faces of a native terrace.
        Mask supported(count_);
        for (int y=0; y+1<rows_; ++y) for (int x=0; x+1<columns_; ++x) {
            const Point origin{x,y};
            if (std::ranges::all_of(Block,[&](Point d) { return Has(mask,origin+d); }))
                for (auto d : Block) supported[Index(origin+d)]=1;
        }
        return supported;
    }

    Landform SupportedPlateau(const Mask& mask,const Mask& support,std::vector<Contour>* banks=nullptr) const
    {
        auto supported=SupportedCells(mask);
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

    Mask SelectShape(const Mask& support,std::uint32_t seed,const std::vector<int>& coverage={},int target=0,
        std::span<const Point> anchors={}) const
    {
        const auto area=Extent(support);
        if (area.Width()<3 || area.Height()<3) return {};

        const double angle=std::numbers::pi*LatticeValue(seed,0,0);
        const double sine=std::sin(angle), cosine=std::cos(angle);
        const double thickness=0.76+0.21*LatticeValue(seed,1,0);
        const double bend=0.56*LatticeValue(seed,0,1);
        const int broad=std::clamp(2*std::min(area.Width(),area.Height()),8,28);
        constexpr int fine=5;
        std::vector<double> scores(count_);
        Mask result(count_);
        // Sample coherent noise over the entire area. Coarse samples leave
        // room for native corners along the resulting threshold.
        for (int y=area.top; y<area.bottom; ++y) for (int x=area.left; x<area.right; ++x) {
            const Point at{x,y};
            if (!Has(support,at)) continue;
            const double px=2*(x+0.5-area.left)/area.Width()-1;
            const double py=2*(y+0.5-area.top)/area.Height()-1;
            const double along=px*cosine+py*sine;
            const double across=(-px*sine+py*cosine-bend*(along*along-0.26))/thickness;
            const int cellX=bounds_.left+(2*x+1)*bounds_.Width()/(2*columns_);
            const int cellY=bounds_.top+(2*y+1)*bounds_.Height()/(2*rows_);
            const double activity=.5+.5*ShapeNoise(cellX,cellY,20,seed^0xd81bfu);
            const double gain=std::min(1.,1.+.14*(2*activity-1));
            const double noise=.64*ShapeNoise(cellX,cellY,broad,seed^0x51c7u)
                              +.36*ShapeNoise(cellX,cellY,fine,seed^0x35a1u);
            const double score=1-along*along-across*across+.80*gain*noise;
            scores[Index(at)]=score;
            result[Index(at)]=score>0;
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
            const auto include=[&](Point at) {
                if (Has(result,at)) return;
                result[Index(at)]=1;
                areaTaken+=coverage.empty() ? 1 : coverage[Index(at)];
                for (const auto step : Direction) {
                    const auto next=at+step;
                    if (!Has(support,next) || Has(queued,next) || Has(result,next)) continue;
                    queued[Index(next)]=1;
                    frontier.push(next);
                }
            };
            if (anchors.empty()) include(center);
            for (const auto at : anchors) {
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
            while (!frontier.empty() && areaTaken<target) {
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
        return KeepMainLandform(result,support,anchors);
    }

    Mask Interior(const Mask& plateau,int clearance) const
    {
        Mask interior(count_);
        for (int y=clearance; y<rows_-clearance; ++y)
            for (int x=clearance; x<columns_-clearance; ++x) {
                bool inset=true;
                for (int dy=-clearance; dy<=clearance && inset; ++dy)
                    for (int dx=-clearance; dx<=clearance && inset; ++dx)
                        inset=Has(plateau,{x+dx,y+dy});
                interior[Index({x,y})]=inset;
            }
        return interior;
    }

    std::vector<Mask> Summits(const Mask& support,std::uint32_t seed,bool allowSplit=true) const
    {
        const auto area=Extent(support);
        if (allowSplit && (area.Width()>=7 || area.Height()>=7)) {
            // A broad draw keeps the terrace whole. A smaller draw leaves room
            // for independently seeded peaks and a lower passage between them.
            const int share=25+static_cast<int>((seed>>16)%56);
            const bool vertical=area.Height()>area.Width();
            const int length=vertical ? area.Height() : area.Width();
            const int start=vertical ? area.top : area.left;
            if (share<66 && length>=8) {
                const int cut=start+std::clamp(length*(40+static_cast<int>((seed>>1)%21))/100,3,length-4);
                auto a=support, b=support;
                for (int y=area.top; y<area.bottom; ++y) for (int x=area.left; x<area.right; ++x) {
                    const int pos=vertical ? y : x;
                    if (pos>=cut) a[Index({x,y})]=0;
                    if (pos<=cut) b[Index({x,y})]=0;
                }
                auto first=SelectShape(a,CoordinateHash(cut,0,seed));
                auto second=SelectShape(b,CoordinateHash(cut,1,seed));
                if (!first.empty() && !second.empty()) return {std::move(first),std::move(second)};
            }
        }
        auto peak=SelectShape(support,seed);
        if (peak.empty()) return {};
        return {std::move(peak)};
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

    Mask KeepMainLandform(const Mask& mask,const Mask& support,std::span<const Point> anchors={}) const
    {
        Mask visited(count_),anchor(count_);
        for (auto p : anchors) anchor[Index(p)]=1;
        bool attached=false;
        std::vector<Point> main;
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
        }
        if (main.size()<4) return {};

        // Fill one-cell hollows and narrow inward notches in the coarse field.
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
        return regularized;
    }

    Bounds bounds_;
    int columns_, rows_;
    std::size_t count_;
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
    const std::function<bool(Point)>& allowed)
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
    const NoiseRegion coarse(bounds);
    const auto region=coarse.HoldsAnchor(required,usable,domain,target) ? coarse : NoiseRegion(bounds,1);
    auto shape=region.SelectPlateau(seed,usable,domain,target,required);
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

std::vector<Contour> PlanLakeRims(Point center,int width,int height,std::uint32_t seed)
{
    const int left=center.x-width/2, top=center.y-height/2;
    const NoiseRegion basin({left,top,left+width,top+height});
    return basin.SelectLandform(seed,InteriorSide::Left);
}

std::vector<Contour> PlanBroadLakeRims(const HeightField& boundary,Point center,int span,int area,int openSide,std::uint32_t seed)
{
    const int left=center.x-span/2, top=center.y-span/2;
    const NoiseRegion basin({left,top,left+span,top+span});
    return basin.SelectBasin(boundary,seed,area,openSide);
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
    const bool largeMassif=density>=85 && scale>=82 && CoordinateHash(width,height,seed^0x6372696du)%5==0;
    const int target=std::max(MinimumMainPlateauArea,(largeMassif ? 50 : 31)*dryArea*density/10000);
    const int tolerance=std::max(64,target/20);
    const int spacing=std::clamp(scale/4,17,49);
    return {target,tolerance,spacing,largeMassif};
}

bool PreferPlateauMerge(Point center,std::uint32_t seed)
{
    return CoordinateHash(center.x,center.y,seed)%3==0;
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
    if (retainLongArcs) for (const auto& rim : rims) for (const auto& arc : ClipContourToMap(map,rim)) {
        if (arc.closed) continue;
        const auto delta=arc.Edges().back().high-arc.Edges().front().high;
        if (arc.Edges().size()<8 || std::abs(delta.x)+std::abs(delta.y)<6) return {};
    }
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

std::vector<RegionGuide> PlanDryGuides(const HeightField& boundary,int density,std::uint32_t seed,
    int waterArea,std::vector<RegionGuide> regions,const ContactPlanner& contacts)
{
    if (density < 0 || density > 100) throw std::runtime_error("cliffs must be in the range 0 to 100");
    if (regions.empty()) regions.push_back({0,0,{}});
    if (density == 0) return regions;
    const int width=boundary.Width(), height=boundary.Height();
    const int scale = std::min(width,height);
    if (scale < 28) return regions;

    const int mapArea=height*(2*width-1);
    const auto [target,tolerance,spacing,largeMassif]=DryPlateauLimits(boundary,density,seed,waterArea);
    const int center = (width+height)/2;
    std::mt19937 random(seed);
    PlateauRoom room;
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
    const auto place=[&](Bounds bounds,int top,bool mayMerge=false,int regionTarget=0) {
        const NoiseRegion region(bounds);
        // Choose the entire base before consulting the banks, including
        // large massifs, pits, merging candidates and multi-tier plateaus.
        auto plateau=region.SelectPlateau(random(),[&](Bounds cell) { return mayMerge || room.IsClear(cell); },
            boundary,regionTarget);
        if (plateau.empty()) return;
        auto footprint=RegionInterior(plateau,boundary.Extent());
        if (!banks.Empty() && !banks.IsClear(bounds)) {
            std::vector<Contour> bankRims;
            auto core=region.ClipPlateau(plateau,[&](Bounds cell) { return banks.IsClear(cell); },&bankRims);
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
                                // Interior leaves one coarse cell on each side.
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
        if (area<std::max(MinimumMainPlateauArea,bounds.Width()*bounds.Height()/7)
            || area>mapArea/2 || raised+area>target+tolerance || (mayMerge && !room.IsClear(bounds))) return;
        const auto previous=regions.size();
        AppendPlateau(regions,region,std::move(plateau),top,random);
        for (std::size_t id=previous; id<regions.size(); ++id) for (const auto& rim : regions[id].rims) {
            const auto clipped=ClipContourToMap(boundary,rim);
            const auto pinchesAtEdge=[](const Contour& arc) {
                if (arc.closed) return false;
                // A plateau grazing the rim can leave two open tips almost
                // on top of one another. Leave room for both native exits.
                const auto delta=arc.Edges().back().high-arc.Edges().front().high;
                return arc.Edges().size()<8 || std::abs(delta.x)+std::abs(delta.y)<6;
            };
            if (std::ranges::any_of(clipped,pinchesAtEdge)) {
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
        const int span=scale*((largeMassif ? 127 : 38)+static_cast<int>(random()%9))/100;
        const int halfDrift=std::max(2,(scale-span-7)/5);
        const auto drift = [&]() { return static_cast<int>(random()%(2*halfDrift+1))-halfDrift; };
        const auto massif=centered({center+drift(),center+drift()},span,span-3);
        place(massif,density>=70 ? 12 : 8,false,largeMassif ? target-tolerance/2 : 0);
    }
    for (const int pitch : {spacing,std::max(12,spacing/2)}) {
        if (raised>=target-tolerance && raised) break;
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
            if (raised>=target-tolerance && raised) break;
            const int maxSpan=std::max(16,static_cast<int>(std::sqrt(2.*(target+tolerance-raised))));
            const auto size=[&] { return std::clamp(pitch*(95+static_cast<int>(random()%58))/100,15,maxSpan); };
            const int w=size(), h=size();
            const int selector=static_cast<int>(random()%100);
            const int top=selector<10 ? 0 : selector<20+density/3 ? 8 : 4;
            const bool merge=PreferPlateauMerge(at,seed);
            place(centered(at,w,h),top,merge);
        }
    }
    if (!raised && banks.Empty())
        place(centered({center,center},std::max(15,scale/3),std::max(15,scale/3)),4);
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
