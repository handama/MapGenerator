#pragma once

#include "WaterPlan.h"
#include "TerrainRules/BoundaryRules.h"

namespace NewGenerator
{
// A shore turn has to leave its native return outside the three deck
// lanes. Use the same dry endpoints in the early contact projection
// and in the physical survey after the shoreline has been attached.
struct BankSocketRoom {
    Point first,last;
    static constexpr int Room=CliffPortApproach+BankApproach::HalfWidth;
    static BankSocketRoom Project(const BankApproach& bank) {
        const auto d=bank.a.x==bank.b.x ? Point{0,BankApproach::Setback} : Point{BankApproach::Setback,0};
        return {bank.a-d,bank.b+d};
    }
    void ExcludeOffsets(Point vertex,std::vector<RegionSpan>& spans) const {
        for (auto p : {first,last}) {
            const auto d=p-vertex;
            for (int y=d.y-Room;y<=d.y+Room;++y) spans.push_back({y,d.x-Room,d.x+Room+1});
        }
    }
    // Only a lateral move away from a surveyed return releases its
    // shoulder. Sliding up the bank axis can stretch a crossing past
    // its reach even when the new vertex misses both endpoint boxes.
    bool CrowdsReturn(Point before,Point after) const {
        if (Contains(after)) return true;
        if (!Contains(before)) return false;
        const auto side=[&](Point p) { return first.x==last.x ? p.x-first.x : p.y-first.y; };
        return std::abs(side(after))<=Room || side(before)*side(after)<0;
    }
    bool Contains(Point vertex) const {
        return BankApproach::Separation(first,first,vertex,vertex)<=Room ||
            BankApproach::Separation(last,last,vertex,vertex)<=Room;
    }
};

std::vector<BankApproach> PlanMainlandLandings(const HeightField& map,
    std::span<ContactPlanner::Face> faces,std::vector<RegionSpan>& clearings,std::span<const Point> homes,
    bool connect=true);
std::vector<BankApproach> PlanMainlandLandings(const HeightField& map,
    std::span<WaterBody> bodies,std::vector<RegionSpan>& clearings);

// Geographic land and travel connectivity are independent partitions.
// Each required coast is represented by its largest walkable component.
struct BankNetwork {
    using Rows=std::vector<RegionSpan>;
    std::vector<Rows> land;
    std::vector<int> group;
    enum class Coast { Actual, Movable };
    static BankNetwork Survey(const MapDomain& map,const WaterPlan& water,
        const std::function<BoundarySurfaceCell(Point)>& surface,Coast coast=Coast::Actual);
    // Only distinct banks beyond the reach of a shared short crossing
    // compete for frontage on a through highway.
    void CombineShortCrossings(const HeightField& map,const WaterPlan& water,const CurveRegionValues& wet);
    std::vector<std::vector<Point>> Interiors(const MapDomain& map) const;
    std::vector<std::size_t> Representatives(const MapDomain& map,std::span<const std::size_t> labels) const;
    std::size_t Check(const MapDomain& map,std::span<const std::size_t> labels,
        const std::filesystem::path& report) const;
};
}
