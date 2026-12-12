// Compile the solver itself to inspect its translation-unit-local work type.
#include "../ContourSolver.cpp"

#include <concepts>

namespace NewGenerator
{
static_assert(std::same_as<decltype(std::declval<Contour&>().Edges()),const std::vector<RimEdge>&>);
static_assert(std::same_as<decltype(CurvePavingWork::domain),const MapDomain>);

static_assert(requires(const MapDomain& domain,Point at) {
    { domain.Contains(at) } -> std::same_as<bool>;
    { domain.Index(at) } -> std::same_as<std::size_t>;
    { domain.Extent() } -> std::same_as<int>;
    { domain.InsideLocalSize(at,4,0) } -> std::same_as<bool>;
});

static_assert(requires(const HeightField& field,Point at) {
    { field.Level(at) } -> std::same_as<int>;
});

using TraceArc = std::vector<RimEdge> (*)(const MapDomain&,std::span<const RimEdge>,std::span<const RimEdge>,
    std::span<const Point>,const BoundaryEdgeSupport&,const std::set<Point>&);
static_assert(std::same_as<decltype(&TraceNativeArc),TraceArc>);

}
