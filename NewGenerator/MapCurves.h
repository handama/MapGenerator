#pragma once

#include "CurveArrangement.h"
#include "GroundBridge.h"
#include "ContourSolver.h"

namespace NewGenerator
{
// One map owns the directed guides. A boundary key addresses relief
// followed by shores. A path key is a section id, never a vector slot.
// The reciprocal incidence indexes are published with the fixtures.
struct MapCurves {
    TerrainPlan terrain;
    std::optional<PathGraph> paths;
    std::optional<PavingPlan> paved;
    PavingPlan& Accept(PavingPlan result);

    const Contour& Boundary(std::size_t id) const;
    CurveArrangement Arrangement() const;
    void Connect(const RampPlan& plan,const PathBridges& spans,std::span<const WaterBridgePlacement> bridges);
};
}
