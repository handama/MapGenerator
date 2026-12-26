// Compile the solver itself to inspect its translation-unit-local work type.
#include "../ContourSolver.cpp"

#include <concepts>

namespace NewGenerator
{
static_assert(std::same_as<decltype(std::declval<Contour&>().Edges()),const std::vector<RimEdge>&>);
static_assert(std::same_as<decltype(CurvePavingWork::domain),const MapDomain>);
static_assert(std::same_as<decltype(std::declval<CurveRegionValues&>()[0]),int>);
static_assert(std::same_as<decltype(BoundarySurfaceCell::level),const int>);
static_assert(std::same_as<decltype(BoundarySurfaceCell::waterOwner),const int>);

static_assert(requires(const MapDomain& domain,Point at) {
    { domain.Contains(at) } -> std::same_as<bool>;
    { domain.Index(at) } -> std::same_as<std::size_t>;
    { domain.Extent() } -> std::same_as<int>;
    { domain.InsideLocalSize(at,4,0) } -> std::same_as<bool>;
});

static_assert(requires(const HeightField& field,Point at) {
    { field.Level(at) } -> std::same_as<int>;
});

static_assert([] {
    constexpr Point expected[]={{0,-1},{1,-1},{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1}};
    for (int i=0; i<8; ++i) {
        const CliffPort port{{1,2},FacingFromOctant(i),CliffPort::Center};
        const auto mate=Across(port);
        if (mate.cell!=port.cell+expected[i] || mate.facing!=FacingFromOctant((i+4)%8)
            || Across(mate)!=port || InterfacePoint(port)!=InterfacePoint(mate)) return false;
    }
    return true;
}());

using PathAudit = void (*)(const MapDomain&,const CliffRules&,std::span<const MapCell>,
    const PathGraph&,const std::filesystem::path&,std::span<const RampPlacement>,std::span<const std::uint8_t>);
static_assert(std::same_as<decltype(&VerifyPath),PathAudit>);
static_assert(std::same_as<decltype(std::declval<PathGraph&>().Sections()),std::span<const PathCurve>>);
static_assert(std::same_as<decltype(std::declval<PathCurve&>().Guide()),std::span<const Point>>);

using TraceArc = std::vector<RimEdge> (*)(const MapDomain&,std::span<const RimEdge>,std::span<const RimEdge>,
    std::span<const Point>,const BoundaryEdgeSupport&,const std::set<Point>&,const GuideIncidence*,bool*,std::size_t,
    TraceStatus*);
static_assert(std::same_as<decltype(&TraceNativeArc),TraceArc>);

}
