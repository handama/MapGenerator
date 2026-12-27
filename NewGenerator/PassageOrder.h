#pragma once

#include "RampPlan.h"

namespace NewGenerator
{
// A port sits on a directed rim, independent of the kind of piece
// providing it. Its image advances one district, not a fixed distance.
struct PassagePort {
    std::size_t contour;
    int first;
    std::size_t next;
};

enum class OrderFeasibility { Impossible, Undetermined };

enum class OrderConflict {
    None,
    InvalidPeriod,
    TerminalConflict,
    FixedPortConflict,
    ImageContourMismatch,
    DuplicatePort,
    OpenOrderInversion,
    ExcessWraps
};

struct OrderPrediction {
    OrderFeasibility feasibility=OrderFeasibility::Undetermined;
    OrderConflict reason=OrderConflict::None;
};

class PassageOrder {
public:
    using Deck=std::array<PassagePort,2>;
    enum class Domain { WithRelief, ShoresOnly };

    // Conservative necessary condition: Impossible only when a fixed-order
    // relationship (cyclic port order on non-overlapping cuts) proves the
    // full PassageOrder::Ramps check must also fail.
    static OrderPrediction PredictRamps(const MapSymmetry& action,std::span<const Contour> curves,
        std::span<const int> fronts,std::span<const PlannedRamp> ramps);
    static OrderPrediction CheckPortsOrder(bool reflect,std::span<const Contour> curves,
        std::span<const PassagePort> ports);
    PassageOrder(const MapSymmetry& action,std::span<const Contour> rims,
        std::span<const PlannedRamp> ramps,Domain domain=Domain::WithRelief);

    // Corresponding bridge mouths must be in corresponding intervals
    // of the *existing* order. This is independent of physical length.
    bool Matches(const PassagePort& from,const PassagePort& to,int turns) const;
    // The caller has already established the owner of each family member.
    bool MatchesInterval(const PassagePort& from,const PassagePort& to,int turns) const;
    bool Insert(std::span<const Deck> group);
    void BindGroundCrossings(const struct PathBridges& prior);
    static void BindApproaches(MapSymmetry& action,std::span<const Contour> rims,
        const struct PathBridges& bridges);
    const std::vector<std::size_t>& Peers() const { return peers_; }

    static bool Contacts(const MapSymmetry& action,std::span<const Contour> rims,
        std::span<const PassagePort> ports);
    static bool Ramps(const MapSymmetry& action,std::span<const Contour> curves,
        std::span<const int> fronts,std::span<const PlannedRamp> ramps);
private:
    const MapSymmetry& action_;
    std::span<const Contour> rims_;
    std::vector<std::size_t> peers_;
    std::vector<PassagePort> ports_;
};
}
