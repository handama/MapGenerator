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

class PassageOrder {
public:
    using Deck=std::array<PassagePort,2>;
    PassageOrder(const MapSymmetry& action,std::span<const Contour> rims,
        std::span<const PlannedRamp> ramps);

    // Corresponding bridge mouths must be in corresponding intervals
    // of the *existing* order. This is independent of physical length.
    bool Matches(const PassagePort& from,const PassagePort& to,int turns) const;
    bool Insert(std::span<const Deck> group);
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
