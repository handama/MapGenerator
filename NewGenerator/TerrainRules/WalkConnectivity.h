#pragma once

#include "../WaterBridgePlan.h"

#include <map>
#include <optional>

namespace NewGenerator
{
struct TerrainDraft;
struct BoundarySurfaceCell;


struct WalkRejection {
    Point first, last;
    std::string_view reason;
};

class LocalWalkGraph {
public:
    struct Step {
        int peer, length=1;
        int fromLevel=MapDomain::Outside, toLevel=MapDomain::Outside;

        bool Open(int from,int to) const {
            if (fromLevel!=MapDomain::Outside) return from==fromLevel && to==toLevel;
            return from!=MapDomain::Outside && from==to;
        }
    };

    LocalWalkGraph(const HeightField& ground,const CurveRegionValues& wet,std::span<const RampPlacement> ramps);
    LocalWalkGraph(const MapDomain& domain,std::span<const int> walkable,std::span<const RampPlacement> ramps);

    const MapDomain& Domain() const { return domain_; }
    std::size_t Size() const { return levels_.size(); }
    int Index(Point at) const { return static_cast<int>(domain_.Index(at)); }
    int Level(int index) const { return levels_[index]; }
    int PlayableLevel(Point at,int level) const;
    void SetLevel(Point at,int level);
    static int GroundLevel(BoundarySurfaceCell cell);
    static int FrameLevel(const CliffFrame& frame,int datum);

    template<class Visit> bool VisitSteps(int at,const Visit& visit) const {
        for (const int peer : neighbors_[at]) if (peer>=0 && visit(Step{peer})) return true;
        for (const auto step : crossings_[at]) if (visit(step)) return true;
        return false;
    }

    template<class Visit> bool VisitOpenSteps(int at,const Visit& visit) const {
        const int from=Level(at);
        return VisitSteps(at,[&](Step step) { return step.Open(from,Level(step.peer)) && visit(step); });
    }

    int Distance(std::span<const Point> starts,std::span<const Point> goals,int limit=-1,std::span<const int> blocked={});

private:
    template<class ReadLevel>
    LocalWalkGraph(const MapDomain& domain,std::span<const RampPlacement> ramps,ReadLevel readLevel);

    MapDomain domain_;
    std::vector<int> levels_;
    std::vector<std::array<int,4>> neighbors_;
    std::vector<std::vector<Step>> crossings_;
    std::vector<int> distances_;
    std::vector<std::uint32_t> reached_;
    std::uint32_t traversal_=0;
};

struct ConnectivityReport {
    std::size_t components=0, majorComponents=0, disconnected=0, unavailable=0;
};

ConnectivityReport ReportConnectivity(const MapDomain& domain,std::span<const int> walkable,
    std::span<const RampPlacement> ramps,std::span<const MainCliffAccess> targets,const std::filesystem::path& stages);

// The only paths constrained during paving belong to fixed water bridges.
class WalkConnectivity {
public:
    using Changes=std::map<Point,int>;

    WalkConnectivity(const HeightField& ground,const CurveRegionValues& wet,const TerrainDraft& fixed,
        std::span<const RampPlacement> ramps,
        std::span<const WaterBridgePlacement> bridges={});
    bool Active() const { return !bridgeRoutes_.empty(); }
    static int FrameLevel(const CliffFrame& frame,int datum) { return LocalWalkGraph::FrameLevel(frame,datum); }
    void AddGroundChange(Changes& proposed,Point at,BoundarySurfaceCell cell) const;
    std::optional<WalkRejection> Accept(const Changes& proposed,Changes& previous);
    void Undo(const Changes& previous);
    void Report(std::ostream& output) const;

private:
    std::optional<LocalWalkGraph> graph_;
    const TerrainDraft& fixed_;
    std::vector<WaterBridgeRoute> bridgeRoutes_;
    std::vector<WalkRejection> bridgeIssuesAtStart_;
    std::size_t bridgeChecks_=0, bridgeRejections_=0;
};
}
