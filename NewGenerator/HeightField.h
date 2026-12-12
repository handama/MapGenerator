#pragma once

#include "../MapGenerator/MapLocalSize.h"

#include <array>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

namespace NewGenerator
{
struct Point {
    int x, y;
    auto operator<=>(const Point&) const = default;
};

constexpr Point operator+(Point a, Point b) { return {a.x+b.x, a.y+b.y}; }
constexpr Point operator-(Point a, Point b) { return {a.x-b.x, a.y-b.y}; }
inline constexpr std::array<Point,4> Direction{{{0,-1},{1,0},{0,1},{-1,0}}};
inline constexpr int MinimumMainPlateauArea=96;
std::uint32_t CoordinateHash(int x,int y,std::uint32_t salt);

struct Contour;
struct RegionGuide;
class ContourEditor;

struct CurveRegionSource {
    int value;
    std::span<const Contour> rims;
};

// Index vertical curve edges. A point query tests the crossing parity of
// each relevant region. Local edits track the cells swept by changed arcs.
class CurveRegionValues {
public:
    CurveRegionValues() = default;
    CurveRegionValues(int extent,std::span<const CurveRegionSource> regions);
    bool empty() const { return !rows_; }
    std::size_t size() const { return static_cast<std::size_t>(extent_)*extent_; }
    int operator[](std::size_t index) const;

private:
    friend class ContourEditor;
    friend class HeightField;
    void Set(std::size_t index,int value);
    struct RegionCrossings {
        int value;
        std::vector<int> x;
    };
    using Rows=std::vector<std::vector<RegionCrossings>>;
    int Planned(std::size_t index) const;
    int extent_=0;
    std::shared_ptr<const Rows> rows_;
    std::unordered_map<std::size_t,int> edits_;
};

class MapDomain {
public:
    static constexpr int Outside = -1;
    MapDomain(int width, int height);
    int Width() const { return width_; }
    int Height() const { return height_; }
    int Extent() const { return extent_; }
    bool Contains(Point at) const;
    MapGenConnections::LocalSizeRect LocalSize() const { return {3,5,width_-6,height_-11}; }
    bool InsideLocalSize(Point at,int level,int slope=0) const;
    std::size_t Index(Point at) const;

private:
    int width_, height_, extent_;
};

class HeightField : public MapDomain {
public:
    using MapDomain::MapDomain;
    int BaseLevel() const { return baseLevel_; }
    int Level(Point at) const;
    bool HasFilledLevels() const { return !filledLevels_.empty(); }

private:
    friend class ContourEditor;
    friend std::vector<Contour> DescribeRegionLevels(const std::vector<RegionGuide>& regions,HeightField& view);
    friend HeightField ReadHeightField(const std::filesystem::path& path);
    friend struct FilledBoundarySurface;
    void EditRegionLevel(Point at, int level);
    void UseRegionLevels(CurveRegionValues levels);
    void UseFilledLevels(std::vector<int> levels);
    int baseLevel_=0;
    std::vector<int> filledLevels_;
    CurveRegionValues regionLevels_;
};

// The high or dry side is on the right. A hole reverses the winding
// while preserving the side of the reference cell.
struct RimEdge {
    Point high;
    int outward;
    Point Low() const { return high + Direction[outward]; }
    Point Start() const;
    Point End() const;
    auto operator<=>(const RimEdge&) const = default;
};

struct CurveConnection;

struct Contour {
    Contour(int datum,bool loop,std::vector<RimEdge> course,std::size_t owner=0,int rise=-1)
        : low(datum),closed(loop),waterRegion(owner),heightStep(rise<0 ? (owner ? 0 : 4) : rise),edges_(std::move(course)) {}
    int low;
    bool closed;
    std::size_t waterRegion;
    int heightStep;
    const std::vector<RimEdge>& Edges() const { return edges_; }

private:
    friend class ContourEditor;
    friend class TerrainCurve;
    friend void BindCurveConnections(std::span<const Contour>,std::span<Contour>,std::span<CurveConnection>);
    std::vector<RimEdge> edges_;
};

void RejoinVisibleArcs(const MapDomain& domain,Contour& rim,std::span<const Contour> arcs);

struct RegionGuide {
    std::size_t parent;
    int heightDifference;
    std::vector<Contour> rims;
    std::size_t sourceCount=1;
    std::size_t source=0;
};

struct RegionSpan {
    int y, first, past;
};

std::vector<RegionSpan> UnionRegionSpans(std::vector<RegionSpan> spans);
bool RegionSpansMeet(std::span<const RegionSpan> a,std::span<const RegionSpan> b);
std::vector<Contour> OutlineRegionSpans(std::span<const RegionSpan> spans,bool insideOnRight);

struct ContactPlanner {
    using Spans=std::vector<RegionSpan>;
    std::function<std::vector<RegionGuide>(const Spans&,const Spans&,int)> intersect;
    explicit operator bool() const { return bool(intersect); }
    std::vector<RegionGuide> operator()(const Spans& region,const Spans& core={},int budget=0) const {
        return intersect(region,core,budget);
    }
};
std::vector<RegionGuide> PlanDryGuides(const HeightField& boundary,int density,std::uint32_t seed,
    const std::vector<bool>& reserved={},int waterArea=0,std::vector<RegionGuide> initial={},const ContactPlanner& contacts={});
std::vector<RegionSpan> SelectAnchoredPlateau(const HeightField& domain,std::span<const RegionSpan> required,
    Point low,Point high,std::uint32_t seed,std::span<const Contour> parent={},int inset=6,int target=0);
std::vector<Contour> PlanLakeRims(Point center,int width,int height,std::uint32_t seed);
std::vector<Contour> PlanBroadLakeRims(const HeightField& boundary,Point center,int span,int area,int openSide,std::uint32_t seed);
std::vector<RegionSpan> RegionInterior(const std::vector<Contour>& rims,int extent);
std::vector<Contour> OrderRegionRims(std::vector<RimEdge> edges);
std::optional<std::vector<Contour>> TryOrderRegionRims(std::vector<RimEdge> edges);
std::vector<Contour> ClipContourToMap(const MapDomain& boundary,const Contour& rim,std::size_t waterRegion=0);
std::vector<Contour> OutlineCellRegion(std::span<const Point> geometry,bool insideOnRight);
std::vector<Contour> DescribeRegionLevels(const std::vector<RegionGuide>& regions,HeightField& view);
std::vector<Contour> TraceContours(const HeightField& ground);
HeightField ReadHeightField(const std::filesystem::path& path);
}
