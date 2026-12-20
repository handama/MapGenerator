#include "Paired.h"
#include <cstdlib>
#include <map>
#include <optional>
#include <stdexcept>
#include <tuple>

namespace SeaStudy {
using namespace NewGenerator;

// Limit the experiment to the requested, connected, two-player sea.
// The inland planner in the same executable retains its ordinary policy.
inline bool Active(const WaterPlan& plan) {
    const char* op=std::getenv("MAP_PROBE_ACTION");
    return op && *op && plan.layout==WaterLayout::Archipelago &&
        plan.settlement.slots.size()==2 && plan.settlement.coasts.size()>=2 &&
        plan.settlement.connectivity>=WaterPlan::FullConnectivity &&
        plan.settlement.coasts[0].link==plan.settlement.coasts[1].link;
}

// Reflection across the two screen axes interchanges the map-grid axes.
// A straight deck on one axis therefore needs an independent second arm.
inline bool NeedsRelay(const MapDomain& map) {
    const SymmetryStudy::Action action(map);
    const auto u=action.Map(Point{1,0})-action.Map(Point{0,0});
    return u.y!=0;
}

struct Route {
    Point home,far;
    int island;
    auto operator<=>(const Route&) const = default;
    Route Image(const SymmetryStudy::Action& action) const {
        return {action.Map(home),action.Map(far),3-island};
    }
    bool Direct(const SymmetryStudy::Action& action) const {
        return action.Map(home)==far && action.Map(far)==home;
    }
};

// Identity follows the land containing the approach. Native span ordering
// can reverse under a rotation, including for a single self-paired span.
inline std::optional<Route> Orient(bool relay,int a,int b,Point p,Point q) {
    if (relay) {
        if (a==3) { std::swap(a,b); std::swap(p,q); }
        if ((a==1 || a==2) && b==3) return Route{p,q,a};
    } else {
        if (a==2) { std::swap(a,b); std::swap(p,q); }
        if (a==1 && b==2) return Route{p,q,a};
    }
    return {};
}
} // namespace SeaStudy
