#pragma once

#include "GroundBridge.h"

namespace NewGenerator
{
// A service end belongs to a physical bank, independent of route references.
struct RepairEnd {
    MapGenRoads::BridgeLanding bank;
    bool elevated;
    int spanIndex=0,side=0;
    Point Outward() const { return GridStep(FacingFromOctant(bank.dir)); }
    Point Center() const { return Point{bank.x,bank.y}-Outward(); }
    std::vector<Point> Sites() const;
    std::array<Point,3> Lanes() const;
    int DistanceSquared(Point p) const;
};

// Distinguish cells unavailable for construction from obstacles to movement.
struct ServiceSpace {
    std::vector<bool> reserved;
    std::set<Point> obstacles;
    // Existing approach endpoints can be graded or paved, but not blocked.
    std::set<int> floorGoals;
    // Prefer service sites whose viewing clearance misses planned homes.
    std::span<const RegionSpan> homeCores;
};

struct ServiceSite {
    Point at;
    std::vector<int> walk;
    // Another level does not compete for ground access, but its
    // projected terrain can still hide a building at this site.
    bool visible=true;
    int homeCells=0;
};

struct RepairHut {
    Point at,center;
    int level;
    bool operator==(const RepairHut&) const = default;
    void VisitClearance(const std::function<void(Point)>& visit) const;
};

class BridgeService {
public:
    BridgeService(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,
        std::span<const BridgeSpan> spans,const ServiceSpace& space,const std::filesystem::path& log={});
    std::vector<RepairHut> AllocateRepairHuts(const PathBridges& bridges,std::span<const int> walkable,
        std::span<const RampPlacement> ramps,const std::filesystem::path& directory,std::uint32_t seed=0,
        std::span<const ShelfTransfer> transfers={});
    void VerifyRepairHuts(std::span<const Point> buildings,std::span<const RepairHut> expected,
        const std::filesystem::path& directory);
    std::span<const RepairEnd> Ends() const { return ends_; }
    std::span<const ServiceSite> Sites(int index) const { return sites_[index]; }

private:
    std::vector<RepairEnd> ends_;
    std::vector<std::vector<ServiceSite>> sites_;
    LocalWalkGraph wheels_;
};

void SaveRepairEnds(const MapDomain& map,const CliffRules& rules,const PathBridges& bridges,const std::filesystem::path& file);
}
