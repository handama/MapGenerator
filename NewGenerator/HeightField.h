#pragma once

#include "../MapGenerator/MapLocalSize.h"

#include <array>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <unordered_map>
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
    void Set(std::size_t index,int value);

private:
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

class HeightField {
public:
    static constexpr int Outside = -1;
    HeightField(int width, int height);
    int Width() const { return width_; }
    int Height() const { return height_; }
    int Extent() const { return extent_; }
    int BaseLevel() const { return baseLevel_; }
    bool Contains(Point at) const;
    MapGenConnections::LocalSizeRect LocalSize() const { return {3,5,width_-6,height_-11}; }
    bool InsideLocalSize(Point at,int level,int slope=0) const;
    std::size_t Index(Point at) const;
    int Level(Point at) const;
    void EditRegionLevel(Point at, int level);
    void UseRegionLevels(CurveRegionValues levels);
    void UseFilledLevels(std::vector<int> levels);
    bool HasFilledLevels() const { return !filledLevels_.empty(); }

private:
    friend HeightField ReadHeightField(const std::filesystem::path& path);
    int width_, height_, extent_;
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

struct Contour {
    int low;
    bool closed;
    std::vector<RimEdge> edges;
    std::size_t waterRegion=0;
};

struct RegionGuide {
    std::size_t parent;
    int heightDifference;
    std::vector<Contour> rims;
    std::size_t sourceCount=1;
};

struct RegionSpan {
    int y, first, past;
};

std::vector<RegionSpan> UnionRegionSpans(std::vector<RegionSpan> spans);
bool RegionSpansMeet(std::span<const RegionSpan> a,std::span<const RegionSpan> b);
std::vector<Contour> OutlineRegionSpans(std::span<const RegionSpan> spans,bool insideOnRight);

std::vector<RegionGuide> PlanDryGuides(const HeightField& boundary,int density,std::uint32_t seed,
    const std::vector<bool>& reserved={},int waterArea=0);
std::vector<Contour> PlanLakeRims(Point center,int width,int height,std::uint32_t seed);
std::vector<Contour> PlanBroadLakeRims(const HeightField& boundary,Point center,int span,int area,int openSide,std::uint32_t seed);
std::vector<RegionSpan> RegionInterior(const std::vector<Contour>& rims,int extent);
std::vector<Contour> OrderRegionRims(std::vector<RimEdge> edges);
std::optional<std::vector<Contour>> TryOrderRegionRims(std::vector<RimEdge> edges);
std::vector<Contour> ClipContourToMap(const HeightField& boundary,const Contour& rim,std::size_t waterRegion=0);
std::vector<Contour> OutlineWaterRegion(const HeightField& boundary,const std::vector<Point>& geometry);
std::vector<Contour> DescribeRegionLevels(const std::vector<RegionGuide>& regions,HeightField& view);
std::vector<Contour> TraceContours(const HeightField& ground);
HeightField ReadHeightField(const std::filesystem::path& path);
}
