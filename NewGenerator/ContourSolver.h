#pragma once

#include "WaterBridgePlan.h"
#include "../MapGenerator/MapGenHillSurface.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/WalkConnectivity.h"

#include <set>
#include <span>

namespace NewGenerator
{
struct BoundaryPlacement {
    Point origin;
    std::size_t shape, contour;
    int datum, tile;
    int entry;
};

struct MapCell {
    int tile=0;
    std::uint8_t subTile=0, elevation=0, slope=0;
    std::uint8_t overlay=255, overlayData=0;
};

struct TerrainDraft {
    std::vector<MapCell> cells;
    std::vector<bool> keyFrames, clearLandings, walkableFrames;
    // Occupying a cell does not imply a native face can close an edge.
    std::vector<bool> supportsShoreApron,boundaryFrames;
    std::span<const BoundaryJunction> junctions{};
    // These flat surface claims cannot share a native shore apron.
    // A walkable landing alone can, so clearLandings is insufficient.
    // Flexible shoulders must stay on dry ground. The first sand row
    // can occupy them if the unfixed terminal has lateral alternatives.
    // Once the native boundary has been committed, Attached records
    // the contact of a real piece, independent of any guiding strip.
    enum class ApronConflict : std::uint8_t { None, Face, FaceOrCorner, Flexible, Attached };
    std::vector<ApronConflict> excludesApron{};
    // Only the walkable elevation is required. Dry native frames are allowed.
    struct Landing { Point at; int level; std::optional<Point> destination; };
    std::vector<Landing> walkLandings{};
    std::vector<std::vector<Point>> walkInteriors{};
    std::vector<Point> walkEntrances{}; // Landings and surveyed destinations, with no prescribed approach.
    std::span<const FixedBoundaryPiece> through{};
    // Bottom elevation of an occupied upper layer. A lower native
    // footprint may share the cell only if its entire height fits.
    std::vector<std::uint8_t> overhead{};
    std::vector<CurveCrossing> crossings{};
    // Exclusive upper limit for the actual native subcell facing
    // a visible fixture. Zero denotes an unobstructed projection.
    std::vector<FrameCeiling> viewCeiling{};
    // An open ground claim can carry a road. It is not a locked
    // surface or a reservation against ordinary ground operations.
    std::vector<bool> boundaryClearance{};
    // Sparse landmarks of the confirmed arrangement. They carry no
    // material, elevation or occupied footprint.
    std::vector<Point> faceWitnesses{};
    std::set<Point> frameDivisions{};
    std::vector<WalkWindow> walkWindows{};
    // Low bridge lanes replace the floor. The bank cannot use a
    // sideways step across the deck, even at a dry landing.
    std::array<std::vector<Point>,2> groundDecks{};
    // Only the image owning the matching socket counts as a neighbour.
    // An adjacent raised sub-tile need not even belong to that image.
    std::map<std::tuple<BoundaryFamily,CliffPort,int>,int> retainedArt{};
    bool OpenGround(std::size_t index) const {
        return !boundaryClearance.empty() && boundaryClearance[index];
    }

    // An unfilled landing is a preference, not a physical frame. Use
    // this predicate at both selection and placement of ordinary pieces.
    bool OverlapsNative(std::size_t index,int datum,const CliffShape& shape,const CliffFrame& frame) const {
        if (OpenGround(index) && !CliffRules::Material(shape.family)) return true;
        if (keyFrames[index] || (!excludesApron.empty() && excludesApron[index]==ApronConflict::Attached)) return true;
        // Project the actual subcell against registered fixture faces.
        // No planned surface, neighbour level or guide width is involved.
        if (!viewCeiling.empty()) {
            const auto [visible,back]=viewCeiling[index];
            const int top=datum+frame.elevation;
            if ((visible && top>=visible) || (back && top>=back)) return true;
        }
        if (overhead.empty() || !overhead[index]) return false;
        // A face with a low foot can still rise into the occupied deck.
        // The native image supplies the vertical extent, not the old surface.
        return std::ranges::any_of(shape.frames,[&](const CliffFrame& part) {
            return datum+part.elevation>=overhead[index];
        });
    }

    bool Occupied(std::size_t index,int top) const {
        return clearLandings[index] || keyFrames[index] || OpenGround(index)
            || (!overhead.empty() && overhead[index] && top>=overhead[index]);
    }

    bool HoldsSurface(std::size_t index) const {
        return clearLandings[index] || (keyFrames[index] && !boundaryFrames[index]);
    }

    // Used after region closure. Standalone frames have a native
    // material but no stored owner. Compare the filled result across
    // the whole piece, taking its first subcell as the reference.
    bool SupportsFixedFrame(const MapDomain& map,Point at,BoundarySurfaceCell surface,const auto& owners) const
    {
        const auto index=map.Index(at);
        if (!keyFrames[index] || boundaryFrames[index]) return true;
        // A raised frame can be above its foot. The closed surface
        // carries the base of the whole piece, never the deck itself.
        const auto* mount=map.fixtures.All().MountAt(at);
        if (surface.level!=(mount ? mount->datum : cells[index].elevation)) return false;
        if (!mount || !mount->onWater) return !surface.waterOwner;
        return surface.waterOwner && !owners.empty() &&
            surface.waterOwner==owners[map.Index(mount->origin+mount->frames.front().offset)];
    }
};

struct BeachStation {
    std::size_t contour;
    Point inner;
    std::optional<Point> outer;
    int width;
};

struct CurveWaveReport {
    int strength, bentSections, complexSections;
    double minimumMultiplier=1., maximumMultiplier=1.;
    int guideArea2=0,runsArea2=0,macroArea2=0,draftArea2=0,finalArea2=0;
};

struct PavingPlan {
    std::vector<MapCell> cells;
    std::vector<Contour> contours;
    std::vector<RampPlacement> ramps;
    std::vector<WaterBridgePlacement> bridges;
    std::vector<BoundaryPlacement> placements;
    std::vector<int> wet;
    std::vector<BeachStation> beach;
    std::vector<CurveWaveReport> wave;
    std::vector<ShelfTransfer> transfers;
    std::vector<Point> backAccess;
};

// Causal owner of a passage cut cell or a lost walk edge. Used by both the
// main window and withdrawn-window reconnect so neither falls back to a
// blind 5x5 neighbourhood around unrelated contacts.
struct PassageObstruction {
    Point cell{};
    std::vector<Point> candidateContacts;
    struct PavedOwner {
        std::size_t contour;
        Point origin;
        Point frameCell;
        int sampledHeight=MapDomain::Outside;
        bool Matches(const CliffFrame& frame,int datum) const {
            return sampledHeight==MapDomain::Outside ? LocalWalkGraph::FrameLevel(frame,datum)==MapDomain::Outside
                : datum+frame.elevation==sampledHeight;
        }
        bool operator==(const PavedOwner&) const = default;
    };
    std::vector<PavedOwner> pavedOwners;
    bool fixedContact=false;
    bool candidateOnly() const {
        return !candidateContacts.empty() && pavedOwners.empty() && !fixedContact;
    }
};

// One rejected CheckPassages candidate chain. Cut contacts are frame cells of
// this candidate; owners reference settled pieces by stable (contour, origin).
struct PassageWitness {
    std::size_t contour=0;
    std::string phase;   // "main" or "reconnect"
    std::string window;
    Point first{}, last{};
    std::string reason;
    std::vector<Point> cut;
    std::vector<PassageObstruction> obstructions;
    bool atEntry=false;
    // Identity of the failed production candidate that produced this witness.
    // Diagnostics only; equality still compares the physical evidence above.
    std::size_t windowSerial=0;
    std::uint64_t candidateHash=0;
    long long passageId=-1, firstOriginId=-1, lastOriginId=-1;
    bool BordersCut(Point cell) const;
    bool operator==(const PassageWitness& other) const;
};

void IncludePassageWitness(std::vector<PassageWitness>& target,const PassageWitness& witness);

std::vector<PassageObstruction> ResolvePassageObstructions(
    const MapDomain& domain,const CliffRules& rules,
    std::span<const BoundaryPlacement> candidatePieces,
    std::span<const BoundaryPlacement> pavedPieces,
    const std::vector<bool>& fixedKeyFrames,
    const WalkPassageEvidence& evidence,std::span<const std::size_t> liveOwners={});

struct PassagePieceContact {
    std::size_t piece;
    Point cell;
    std::size_t contour;
    bool operator==(const PassagePieceContact&) const = default;
};

// Re-resolve saved PavedOwners against the current piece table. Piece indices
// stored by value are never trusted; stale owners whose origin or contour no
// longer matches are dropped, and each contact must still stand on `cell`.
std::vector<PassagePieceContact> CurrentPassageContacts(
    const MapDomain& domain,const CliffRules& rules,
    std::span<const BoundaryPlacement> currentPieces,
    const std::vector<PassageWitness>& witnesses,
    std::size_t* matchedWitnesses=nullptr);

struct PassageExchangeRun {
    std::size_t first, count; // half-open range of piece indices in this run
};

// Decide which settled native pieces an exchange window should withdraw for
// passage obstruction. Only causal paved owners are eligible; candidate-only
// cuts and fixed frames never select a piece.
std::vector<PassagePieceContact> SelectPassageExchangeContacts(
    const MapDomain& domain,const CliffRules& rules,
    std::span<const BoundaryPlacement> currentPieces,
    const std::vector<bool>& fixedKeyFrames,
    std::span<const PassageExchangeRun> runs,
    const std::vector<PassageWitness>& witnesses,
    std::span<const Point> legacyPassageCut={});

void AppendReconnectPassageContacts(
    const MapDomain& domain,const CliffRules& rules,
    std::span<const BoundaryPlacement> currentPieces,
    const std::vector<bool>& fixedKeyFrames,
    const std::vector<PassageWitness>& reconnectWitnesses,
    std::vector<PassagePieceContact>& blockers);

class PathGraph;
struct PathSection;
struct GenerationOptions;
struct SelectionOptions;
struct SelectionResult;
struct SelectionPlan;
struct SelectionScene;

class TerrainGeneration {
public:
    static void Generate(GenerationOptions& settings,const std::filesystem::path& executable,const char*& stage);

private:
    static SelectionResult CompleteSelection(const MapDomain& map,const CliffRules& rules,
        const SelectionOptions& options,const std::function<void(const char*)>& next);
    static void CompleteBoundaries(const MapDomain& map,const CliffRules& rules,
        const SelectionOptions& options,const SelectionScene& scene,SelectionPlan& plan,
        TerrainDraft& fixed,SelectionResult& result);
    static void DecorateLandforms(class PlayableMap& world,int wave);
    struct NativePaving {
        std::vector<Contour> contours;
        std::vector<BoundaryPlacement> placements;
        std::vector<BoundaryFill> fills;
        std::vector<RampPlacement> ramps;
        std::vector<WaterBridgePlacement> bridges;
        std::vector<CurveWaveReport> wave;
        std::vector<ShelfTransfer> transfers;
        std::vector<Point> backAccess;
    };

    static TerrainDraft StageKeyTerrain(const MapDomain& ground,const std::vector<PlannedRamp>& ramps,
        std::span<const WaterBridgePlacement> bridges,std::span<const BoundaryJunction> junctions={},
        const PathGraph* path=nullptr,std::span<const FixedBoundaryPiece> through={},std::size_t firstSection=0,
        std::span<const FixedTerrainPiece> standalone={});
    static void PlaceFixedTerrain(const TerrainDraft& reserved,std::span<MapCell> cells);
    static void ReserveNativeContacts(MapDomain& domain,const CliffRules& rules,const TerrainDraft& fixed,
        const PathGraph& paths);
    static NativePaving SolveContours(HeightField& input,const std::vector<Contour>& guides,const CliffRules& rules,
        const RampPlan& plan,std::span<const WaterBridgePlacement> bridges,const TerrainDraft& fixed,
        const WaterPlan& water,const CurveRegionValues& wet,int wave,std::uint32_t seed,const std::filesystem::path& stages,
        const PathGraph* paths=nullptr);
    static PavingPlan CloseAndFillTerrain(const MapDomain& domain,int baseLevel,std::span<const int> waterLevels,
        const CliffRules& rules,const TerrainDraft& fixed,
        NativePaving paved,std::uint32_t seed,const std::filesystem::path& stages);
    static void RecordNativeMates(MapDomain& domain,CurveId::Family family,const CliffRules& rules,
        std::span<const BoundaryPlacement> placements);
    static std::vector<PathSection> PavePaths(MapDomain& domain,const CliffRules& rules,const TerrainDraft& fixed,
        const PathGraph& path,std::vector<MapCell>& cells,std::uint32_t seed,const std::filesystem::path& stages,
        std::size_t firstSection=0,std::string_view stage="pave-roads",int strength=0);
    static void CheckRampLandings(const MapDomain& ground,const std::vector<MapCell>& cells,
        const std::vector<RampPlacement>& ramps,const CliffRules& rules);
};
bool NativeBoundaryRunFits(const CliffRules& rules,const Contour& contour,std::span<const BoundaryPlacement> pieces);
bool NativeBoundaryMacroFits(const CliffRules& rules,std::span<const BoundaryPlacement> pieces,
    std::span<const BoundaryPlacement> before={});
}
