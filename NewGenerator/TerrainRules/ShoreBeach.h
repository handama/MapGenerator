#pragma once

#include "BoundaryWindows.h"

namespace NewGenerator
{
void ReserveNativeApron(const MapDomain& domain,const CliffShape& shape,Point origin,int datum,
    std::span<const MapCell> cells,std::vector<bool>& reserved);
void ReserveNativeAprons(const MapDomain& domain,const CliffRules& rules,
    const PavingPlan& paving,std::span<const MapCell> cells,std::vector<bool>& reserved);
void FinishBeachWidths(const MapDomain& domain,const CliffRules& rules,
    PavingPlan& paving,std::span<MapCell> cells,std::uint32_t seed);
void ReserveShoreContacts(const MapDomain& ground,const CliffRules& rules,
    const PavingPlan& paving,std::span<const MapCell> cells,TerrainDraft& fixed);
bool BlocksPathContact(const MapDomain& ground,const TerrainDraft& fixed,Point at,int level,
    const BoundaryFrameLookup& frames);
// A native frame can require a shared adjoining cell, for instance
// the first row of flat sand along the dry face of a selected bank.
struct FrameAttachment {
    std::optional<Point> conflict;
    bool competes=false;
    // Dry shore and the ordinary face occupying its extra sand cell.
    // A hard conflict never carries this evidence.
    std::vector<std::pair<Point,Point>> dryContacts;
};
FrameAttachment AttachNativeFrame(const MapDomain& ground,const CliffRules& rules,const TerrainDraft& fixed,
    const BoundaryProfile& profile,const CliffShape& shape,Point origin,int datum,const BoundaryFrameLookup& settled,
    std::set<Point>* competing=nullptr);
bool HasFlatApron(const MapDomain& ground,const CliffRules& rules,const TerrainDraft& draft,Point at,int level,
    const CliffFrame& frame,const BoundaryFrameLookup& frames={});
// A native insert declares a minimum and a maximum. An ordinary
// bank may use its neighbour's flat dry frame as its first row.
class BeachFootprint {
public:
    void Include(const CliffShape& shape,Point origin,int datum);
    bool Meets(const MapDomain& map,const TerrainDraft& fixed,const BoundaryFrameLookup& frames,
        const ProjectedArc& replacement,int datum) const;
    bool Outside(Point p) const { return area_.contains(p) && !allowed_.contains(p); }
    bool Contains(Point p) const { return area_.contains(p); }
private:
    std::set<Point> area_,allowed_;
    std::set<std::pair<Point,int>> required_;
};
std::vector<BeachStation> PaintShoreBeach(const HeightField& ground,const CliffRules& rules,
    const std::vector<Contour>& contours,const std::vector<BoundaryPlacement>& placements,
    std::span<const WaterBridgePlacement> bridges,TerrainDraft& draft,std::uint32_t seed);
}
