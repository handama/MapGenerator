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

    // Actual surface contacts are checked on their shared edge. A source
    // may leave a structure without opening it to traffic from the ground.
    struct Contact {
        int level=MapDomain::Outside, slope=0;
        bool sourceOnly=false;
    };
    LocalWalkGraph(const MapDomain& domain,std::span<const Contact> surface);

    const MapDomain& Domain() const { return domain_; }
    std::size_t Size() const { return neighbors_.size(); }
    int Index(Point at) const { return static_cast<int>(domain_.Index(at)); }
    int Level(int index) const;
    int PlayableLevel(Point at,int level) const;
    void SetLevel(Point at,int level);
    void Connect(Point from,int fromLevel,Point to,int toLevel,int length);
    void RestrictToAxis(std::vector<Point> deck,int level,bool alongX);
    void Attach(const WaterBridgePlacement& bridge);
    static int GroundLevel(BoundarySurfaceCell cell);
    static int FrameLevel(const CliffFrame& frame,int datum);

    template<class Visit> bool VisitSteps(int at,const Visit& visit) const {
        for (const int peer : neighbors_[at]) if (peer>=0 && visit(Step{peer})) return true;
        for (int i=crossings_[at]; i>=0; i=links_[i].next) if (visit(links_[i].step)) return true;
        return false;
    }

    template<class Visit> bool VisitOpenSteps(int at,const Visit& visit) const {
        const int from=Level(at);
        return VisitSteps(at,[&](Step step) { return step.Open(from,Level(step.peer)) && visit(step); });
    }

    struct Regions {
        std::vector<std::size_t> label; // zero is unwalkable
        std::vector<std::pair<int,std::size_t>> flats; // representative and size
    };
    Regions Components() const;

    enum class Status { Reached, Disconnected, Blocked, Limited };
    struct Trip {
        Status status;
        int length;
    };
    Trip Measure(Point first,Point last,int limit=-1);
    int Distance(std::span<const Point> starts,std::span<const Point> goals,int limit=-1,std::span<const int> blocked={},
        std::vector<int>* trace=nullptr);

private:
    friend class WalkConnectivity;
    struct Guides {
        HeightField land;
        CurveRegionValues water;
        FixturePlanes frames;
        int At(Point at,int index) const;
    };
    LocalWalkGraph(const MapDomain& domain,std::span<const RampPlacement> ramps);
    void ApplyPavingContact(Point at,int level);

    MapDomain domain_;
    std::optional<Guides> guides_;
    // Available only to the paving transaction after key frames lock.
    std::map<int,int> paving_;
    // Filled terrain and imported walk tests use the actual contacts.
    std::vector<int> actual_;
    std::vector<std::array<int,4>> neighbors_;
    // Most cells have only the four grid neighbours. Store extra links
    // sparsely so a bridge survey can copy just the actual crossings.
    struct Link { Step step; int next; };
    std::vector<int> crossings_;
    std::vector<Link> links_;
    bool gridMetric_=true;
    void AddLink(int at,Step step) {
        links_.push_back({step,crossings_[at]});
        crossings_[at]=int(links_.size())-1;
    }
    std::vector<int> distances_,parents_;
    std::vector<std::uint32_t> reached_;
    std::uint32_t traversal_=0;
};

struct ConnectivityReport {
    std::size_t components=0, majorComponents=0, disconnected=0, unavailable=0;
};

ConnectivityReport ReportConnectivity(const LocalWalkGraph& graph,
    std::span<const MainCliffAccess> targets,const std::filesystem::path& stages);

// Fixed structures may require a landing or a route, never a chosen walk trace.
class WalkConnectivity {
public:
    using Changes=std::map<Point,int>;

    WalkConnectivity(const HeightField& ground,const CurveRegionValues& wet,const TerrainDraft& fixed,
        std::span<const RampPlacement> ramps,
        std::span<const WaterBridgePlacement> bridges={});
    bool Active() const;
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
