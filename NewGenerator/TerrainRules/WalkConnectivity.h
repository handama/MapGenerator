#pragma once

#include "../RampPlan.h"

#include <map>
#include <optional>

namespace NewGenerator
{
struct TerrainDraft;
struct BoundarySurfaceCell;

class WalkConnectivity {
public:
    using Changes=std::map<Point,int>;

    WalkConnectivity(const HeightField& ground,const CurveRegionValues& wet,const TerrainDraft& fixed,
        std::span<const RampPlacement> ramps,std::span<const MainCliffAccess> links);
    bool Active() const { return !links_.empty(); }
    static int GroundLevel(BoundarySurfaceCell cell);
    static int FrameLevel(const CliffFrame& frame,int datum);
    void AddGroundChange(Changes& proposed,Point at,BoundarySurfaceCell cell) const;
    std::optional<MainCliffAccess> RejectKnownCut(const Changes& proposed);
    std::optional<MainCliffAccess> Accept(const Changes& proposed,Changes& previous);
    void Undo(const Changes& previous);
    void Report(std::ostream& output,std::span<const int> actual={}) const;

private:
    struct WalkEdge {
        int a,b;
        bool ramp;
    };

    int Level(Point at,int proposed) const;
    bool FindPath(const MainCliffAccess& link,std::vector<int>& route);
    bool TouchesChanges(const std::vector<int>& route) const;
    void ClearChanges(const Changes& changes);
    bool EdgeOpen(WalkEdge edge) const;
    void RememberCut(std::size_t link,const Changes& changed);
    bool CutStillClosed(const Changes& proposed) const;

    const HeightField& ground_;
    const TerrainDraft& fixed_;
    std::vector<MainCliffAccess> links_;
    std::vector<MainCliffAccess> missingAtStart_;
    std::vector<int> levels_, parents_;
    std::vector<std::uint32_t> seen_;
    std::vector<unsigned char> searchSide_;
    std::vector<std::array<int,4>> neighbors_;
    std::vector<std::vector<int>> crossings_;
    std::uint32_t traversal_=0;
    std::array<std::vector<int>,2> frontiers_;
    std::vector<std::vector<int>> witnesses_, candidateWitnesses_;
    std::vector<std::size_t> recheckedLinks_;
    std::vector<bool> changedCells_;
    std::optional<unsigned char> exhaustedSide_;
    std::vector<bool> cutSide_;
    std::vector<WalkEdge> baseCutCrossings_;
    std::optional<std::size_t> cutLink_;
    std::optional<std::size_t> lastDisconnected_;
    std::size_t acceptedReroutes_=0, disconnectedCandidates_=0;
    std::size_t pathChecks_=0, expandedCells_=0, reusedCuts_=0;
};
}
