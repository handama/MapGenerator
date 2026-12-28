#pragma once

#include "ContourSolver.h"
#include "MapObjects.h"
#include "PathCurve.h"
#include "GroundBridge.h"

namespace NewGenerator
{
// Coordinates and subtiles in this interface always use IsoMapPack5 order.
struct SelectionOptions {
    std::filesystem::path source,stages;
    std::uint32_t seed;
    int cliffs,water,slopes,wave,connectivity,trails,highways;
    const PlayOptions& play;
};

struct SelectionResult {
    std::vector<MapCell> cells;
    MapObjects objects;
    std::size_t open=0,joined=0,landforms=0,paths=0,restored=0,fixtures=0,changed=0;
};

// Existing mouths point out of the retained template. The ordinary
// arc owns the opposite half of each interface.
struct SelectedPath {
    BoundaryFamily family;
    int datum;
    std::array<CliffPort,2> mouths;
    std::vector<Point> guide;
    std::vector<PathEnd> stops;
    std::optional<PathEnd> exit; // real perimeter, including a clipped outer lane

    bool Straight() const {
        const auto [a,b]=mouths;
        const auto step=GridStep(a.facing);
        const int n=static_cast<int>(guide.size())+1;
        return a.facing==(b.facing^2) && b.cell-a.cell==Point{step.x*n,step.y*n};
    }

    void VisitApproach(const CliffRules& rules,const auto& visit) const {
        for (std::size_t k=0;k<guide.size();++k) {
            const auto step=k ? guide[k]-guide[k-1] : GridStep(mouths.front().facing);
            for (const auto delta : rules.CrossSection(family,step)) visit(guide[k]+delta);
        }
    }
};

struct SelectedBoundary {
    Contour guide;
    std::optional<std::array<CliffPort,2>> mouths;
    std::optional<PlannedRamp> ramp;
    bool canDeferSurface=false;
    std::optional<std::size_t> ring; // common physical face after the last join
    int perimeterEnd=-1; // the other end still belongs to a retained socket
};

// The available through run ends at the first free continuation,
// including on a multi-piece carriageway with a retained turn.
struct HighwayRun {
    int balance=0;
    std::optional<CliffPort> end;
    int level=0;
};
HighwayRun TraceHighway(const MapDomain& map,const CliffRules& rules,std::span<const MapCell> cells,
    CliffPort port,int level);

// A seat is fully specified in map coordinates. Every public socket is
// assigned exactly one retained mouth before any of its frames is staged.
struct SelectionSeat {
    enum Kind { Ramp, RoadRamp, Crossing, Transition, Fall, WaterBridge, Stop, Support, Wing };
    Kind kind;
    int area;
    std::vector<std::pair<Point,MapCell>> frames;
    std::vector<std::pair<Point,int>> landings;
    std::vector<JunctionSocket> sockets;
    std::vector<std::size_t> tips;
    std::optional<BoundaryJunction> junction;
    bool pairedTransition=false;
    // Existing wings joined by this tread now share one physical rim.
    std::vector<std::size_t> wings;
};

struct RetainedRing {
    BoundaryFamily family;
    int datum;
    std::vector<std::size_t> pieces;
    std::set<int> areas;
};

// A channel has one or two measured openings on the outer crop. At
// the other end the banks can also meet or reach the map perimeter.
// Only the final surface fill uses these sections, after native paving.
struct SelectedChannel {
    int datum;
    std::array<std::vector<RimEdge>,2> cuts;
    std::set<int> areas;
};

struct SelectionPlan {
    std::vector<SelectionSeat> seats;
    std::vector<SelectedBoundary> boundaries;
    std::vector<SelectedPath> paths;
    std::vector<RetainedRing> rings;
    std::vector<SelectedChannel> channels;
    std::map<Point,int> overhead; // deck ceiling above a planned bank
};

struct SelectionScene {
    std::vector<MapCell> cells;
    std::vector<bool> selected,occupied,writable,editable,heightOnly,exterior;
    std::vector<int> components;
    struct Piece {
        Point origin;
        int tile,datum;
        const CliffShape* shape;
        const PathFixture* fixture;
        std::optional<BoundaryFamily> boundary;
    };
    std::vector<Piece> pieces;
    std::set<int> sharedWalls;
    std::set<Point> fixtureFrames,waterPassages,waterLandings;
    std::vector<BoundaryJunction> junctions;
    struct Mouth {
        BoundaryFamily family;
        CliffPort port;
        int datum;
        std::size_t piece;
        std::size_t anchor=piece; // fixture at the far end of a retained run
    };
    std::vector<Mouth> mouths,attachments;
    struct WingEnd { CliffPort wall; Point tread; int datum; std::size_t owner; };
    std::vector<WingEnd> wings;
    // On a sketched span, the banks and the floor under the deck
    // have yet to be filled by the ordinary closed contours.
    struct Crossing {
        BridgeSpan span;
        std::vector<std::pair<Point,DeckFrame>> deck;
        // A planned opposite abutment is provisional until the
        // approaches and the complete overlay have been read back.
        std::vector<std::pair<Point,MapCell>> mounts;
    };
    std::vector<Crossing> crossings;
    std::set<Point> deckFloor;
    std::set<CliffPort> approaches;
    std::vector<BridgeSpan> restoredBridges;
    std::vector<std::pair<Point,int>> landings;
    std::vector<std::pair<Point,MapCell>> fragments;
    std::vector<std::vector<Point>> areas;
    std::vector<bool> repair;
    std::set<std::pair<int,int>> roadNetworks; // component, level
};

// A retained three-way junction beside a bridge head exposes both
// a dry return behind the landing and a shore facing down the channel.
struct HeadFlank {
    CliffPort wet,dry,shore;
};
std::optional<HeadFlank> FindHeadFlank(const MapDomain& map,const SelectionScene& scene,
    std::span<const SelectionScene::Mouth> mouths,CliffPort lip,int datum);
void IndexSelectionFixtures(const MapDomain& map,const CliffRules& rules,SelectionScene& scene);
std::optional<SelectionSeat> OpenSelectionFixture(const CliffRules& rules,const SelectionOptions& options,
    Point center,int area,int level,int clearance);
std::vector<SelectionSeat> SelectionSeats(const MapDomain& map,const CliffRules& rules,
    const SelectionScene& scene,const SelectionOptions& options);
SelectionScene ReadSelection(const MapDomain& map,const CliffRules& rules,const std::filesystem::path& source);
SelectionPlan PlanSelection(const MapDomain& map,const CliffRules& rules,SelectionScene& scene,const SelectionOptions& options);
void CheckSelectionResult(const MapDomain& map,const CliffRules& rules,const SelectionScene& scene,
    SelectionResult& result);
}
