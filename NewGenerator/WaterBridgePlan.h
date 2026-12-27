#pragma once

#include "RampPlan.h"
#include "WaterPlan.h"

#include <iosfwd>
#include <string_view>

namespace NewGenerator
{
class LocalWalkGraph;
struct PathBridges;

inline constexpr int BankApproachLength=2;

struct WaterBridgePlacement {
    const WaterBridgeShape* shape;
    Point origin;
    int datum, originalWidth, routeBefore;
    std::array<CurveConnection,2> banks;
    std::array<std::array<Point,2>,2> landings;
    std::size_t symmetryGroup=0;
    FixedSpace Space() const;
};

class WaterBridgeRoute {
public:
    WaterBridgeRoute(const MapDomain& domain,const WaterBridgePlacement& bridge);
    bool CouldChangeAt(Point at) const;
    int Bypass(LocalWalkGraph& walking,int limit=-1) const;
    std::string_view CrossingIssue(LocalWalkGraph& walking) const;
    std::string_view Issue(LocalWalkGraph& walking) const;
    Point FirstLanding() const { return landings_[0][0]; }
    Point LastLanding() const { return landings_[1][0]; }

private:
    std::array<std::array<Point,2>,2> landings_;
    std::array<int,4> wetDeck_;
};

std::vector<WaterBridgePlacement> PlanWaterBridges(HeightField& ground,WaterPlan& water,CurveRegionValues& wet,
    const CliffRules& rules,std::span<const PlannedRamp> ramps,const std::vector<bool>& occupied,
    int connectivity,std::uint32_t seed,
    std::ostream* surveyLog=nullptr,const PathBridges* prior=nullptr);
void CheckWaterBridgeRoutes(const MapDomain& domain,std::span<const int> walkable,std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges,std::span<const std::uint8_t> slopes={});
}
