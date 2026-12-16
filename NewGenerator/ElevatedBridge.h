#pragma once

#include "PathCurve.h"
#include <set>

namespace NewGenerator
{
struct IslandSpace;

// Live views of one planning draft. The same retained faces constrain
// the first contact, an intervening platform and its final wall.
struct SupportBanks {
    const HeightField& map;
    const WaterPlan& water;
    const CurveRegionValues& wet;
    std::span<const RimEdge> retained;
    bool HasConstraints() const { return !wet.empty() && (!retained.empty() || !water.sharedEdges.empty()); }
    std::optional<FixedSpace> HeadSpace(const CliffRules& rules,Point at,Point outward,
        int datum,const PathProfile& profile) const;
};

// The road approach, native wall and overhanging span are independent
// geometry. Only the closed supporting rim owns a height difference.
struct SupportSite {
    Point low{},high{};
    RimSet approachRims,overhang;
    std::vector<RimEdge> heads;
    struct Approach {
        Point road,step;
        PathProfile profile;
        // Engaged for a physical mouth from a classified path. Zero
        // denotes a land wall. Unbound approaches are still proposals.
        std::optional<int> owner;
    };
    std::vector<Approach> approaches;
    void FixHead(Point center,Point outward);
    bool LocateHeads(const SupportBanks& banks,std::vector<RegionSpan>& plateau,
        const CliffRules& rules,int datum,const PathProfile& profile,const FixedSpace& transverse={});
    std::size_t host=0;
    void IncludeApproach(std::span<const Point> footprint);

    std::vector<RegionSpan> Select(const HeightField& map,const PathCurve& path,
        const PathSurface& surface,int level,std::uint32_t seed,int share,const IslandSpace& space,bool joinsBank,
        const FixedSpace& transverse={}) const;
};

// Endpoints of a cut are the first ordinary sockets on either side.
// A single island owns all the approaches, even for a mixed junction.
struct JunctionAxis {
    const PathCurve& path;
    int first,last;
};
using JunctionSupport=std::variant<int,std::string>; // added area or rejection
JunctionSupport ProposeJunctionIsland(const HeightField& map,const CurveRegionValues& wet,
    WaterPlan& water,std::vector<RegionGuide>& regions,std::vector<Contour>& banks,
    std::span<const JunctionAxis> axes,Point center,const std::set<Point>& footprint,
    const CliffRules& rules,std::uint32_t seed,SupportSite& site,FixedSpace& heads,
    std::span<const RimEdge> retained);

// The first upper landing can be shared with the terminal descent.
FixedSpace ReturnGradeSpace(const CliffRules& rules,Point upper,int direction,int datum,const PathProfile& profile);
}
