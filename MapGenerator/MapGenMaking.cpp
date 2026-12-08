// ============================================================================
// MapGenMaking.cpp - the "Making regions" stage of the random map generator
//
//   MakeRegions             sub_598960 @ 0x598D44   stage body - the only
//                                                   function in this file
//
// The stage's six calls are the subordinate functions, and every one of them
// lives in MapGenMakingSub.cpp, one function per vanilla routine:
//
//   [MapGenMakingSub.cpp]
//   RebuildRegionBodies     sub_58EBC0   rebuild every region body + settle/merge
//   SplitOrDropRegion       sub_58D620   split / drop one large region
//   RegionNodePriority      sub_58C6F0   the growth node priority key
//   ReseedRegions           sub_58EF10   destroy + re-seed, adjacency, ramps
//   CliffPass               sub_579010   one recursive cliff-blob step
//   LinkRegionNeighbours    sub_58F0C0   a region's neighbour-id vector
//   CarveRegionRamps        sub_5905D0   ramps between neighbouring regions
//   FixCliffLevels          sub_5A19E0   cliff edge / corner +-4 Level fix-up
//   PlaceCliffs             sub_578E60   cliff placement driver
//   CorrectCliffTiles       sub_5A17F0   cliff correction pass
//   FillGreenPlaceholders   sub_59B740   fill the leftovers next to green ground
//
// The stage sits between "RMG: Init regions" (0x598C24, MapGenRegion.cpp) and
// "RMG: Recalculating cell attributes" (0x598E1F): its debug string is at
// 0x82BEEC and referenced only from 0x598D44. Five of the six calls are gated on
// LandType 3 / 4 (Inland / Mountainous) - the line this project targets; the
// last one runs for every land type.
//
// Vanilla body (disasm slice 0x598D44 - 0x598E1E; annotated copy with the raw
// listing: 598D44_MakingRegions.c in the project's decompile folder):
//   0x598D55  landType = this[0x3C]
//   0x598D58  if (landType == 4 || landType == 3)
//   {
//   0x598D62      sub_58EBC0()
//   0x598D67      sub_58EF10()
//   0x598D6E      sub_5A19E0(this)
//   0x598D7B      sub_578E60(0, -1)
//   0x598D82      sub_5A17F0(this)
//   }
//   0x598D87  ... UI / session / psub_48D1D0 tail - NOT ported (see below)
//   0x598E1A  sub_59B740(this)
//
// Deliberately not ported: the 0x598D87 - 0x598E18 tail - the progress-bar
// reset / session notification (sub_643C50 / sub_69AE90), the WM_PAINT repaint
// (sub_641140 / SendMessageA / sub_5E7EB0) and the psub_48D1D0 hook callback.
// This tool only generates maps and has no multiplayer, and the tail touches
// neither the work array, the region array, the cells nor the RNG (checked
// against the full dst_ @0xABE890 xref inventory).
//
// The subordinates are declared and called in the vanilla order. They used to
// live below this point; they now sit in MapGenMakingSub.cpp, which also carries
// each one's ported / still-stub status and the decompile pointer. The
// decompiles themselves are in the project's decompile folder (58EBC0.c,
// 58EF10.c, 5A19E0.c, 578E60.c, 5A17F0.c, 59B740.c plus the second-level files
// listed in 598D44_MakingRegions.c).
// ============================================================================

#include "pch.h"
#include "MapGen.h"
#include "MapGenBridgeTiles.h"
#include "MapGenPathStyle.h"
#include "MapGenTiming.h"
#include <algorithm>
#include <fstream>
#include <set>

// ---------------------------------------------------------------------------
// MakeRegions - the "RMG: Making regions" stage of sub_598960, 0x598D44 ..
// 0x598E1E.
//
// The initial water layout is already settled. All land types now share
// the same relief, bridge, and shore-connection passes.
// ---------------------------------------------------------------------------
void RandomMapGenerator::CaptureRegionHeightField(RegionStageCheckpoint& checkpoint) const
{
    checkpoint.cells.assign(cellPool_,cellPool_+cellCount_);
    checkpoint.work.assign(workCells_,workCells_+GetWorkCellCount());
    checkpoint.decoration = decorativeTerrain_;
    checkpoint.plateauPondWater = plateauPondWater_;
    checkpoint.shoreStyle = shoreStyleCells_;
    checkpoint.bridges = placedBridges_;
    checkpoint.bridgeLandings = woodBridgeLandings_;
    checkpoint.elevatedHighways = elevatedHighwayGuides_;
    checkpoint.landRoutes = protectedLandRouteCells_;
    checkpoint.highwayReservation = highwayTerrainReservation_;
    checkpoint.highwayPaving = frozenHighwayPaving_;
    checkpoint.terrainReservations = frozenTerrainReservations_;
    checkpoint.fixedHighwayAnchors = highwayAnchorsBeforeCliffs_;
    checkpoint.fixedWaterContactAnchors = plateauWaterContactAnchorsFixed_;
    checkpoint.scenicDecks = scenicHighwayDecks_;
    checkpoint.rng = rng_;
    checkpoint.globalRng = globalRng_;
    checkpoint.base = baseLevel_;
    checkpoint.waterfallChain = riverFallWitness_;
    checkpoint.cliffFailures = cliffPieceFail_;
    checkpoint.cliffFallbacks = cliffFallbackUsed_;
    checkpoint.seamFixes = seamFixes_;
    checkpoint.waterCells = usedWaterCells_;
    checkpoint.basins = generatedBasins_;
}

void RandomMapGenerator::RestoreRegionHeightField(const RegionStageCheckpoint& checkpoint)
{
    std::copy(checkpoint.cells.begin(),checkpoint.cells.end(),cellPool_);
    std::copy(checkpoint.work.begin(),checkpoint.work.end(),workCells_);
    decorativeTerrain_ = checkpoint.decoration;
    plateauPondWater_ = checkpoint.plateauPondWater;
    plannedPlateauBasinEdits_.clear();
    shoreStyleCells_ = checkpoint.shoreStyle;
    placedBridges_ = checkpoint.bridges;
    woodBridgeLandings_ = checkpoint.bridgeLandings;
    elevatedHighwayGuides_ = checkpoint.elevatedHighways;
    protectedLandRouteCells_ = checkpoint.landRoutes;
    highwayTerrainReservation_ = checkpoint.highwayReservation;
    scenicHighwayDecks_ = checkpoint.scenicDecks;
    frozenHighwayPaving_ = checkpoint.highwayPaving;
    frozenTerrainReservations_ = checkpoint.terrainReservations;
    highwayAnchorsBeforeCliffs_ = checkpoint.fixedHighwayAnchors;
    plateauWaterContactAnchorsFixed_ = checkpoint.fixedWaterContactAnchors;
    rng_ = checkpoint.rng;
    globalRng_ = checkpoint.globalRng;
    baseLevel_ = checkpoint.base;
    riverFallWitness_ = checkpoint.waterfallChain;
    cliffPieceFail_ = checkpoint.cliffFailures;
    cliffFallbackUsed_ = checkpoint.cliffFallbacks;
    seamFixes_ = checkpoint.seamFixes;
    usedWaterCells_ = checkpoint.waterCells;
    generatedBasins_ = checkpoint.basins;
    beforeCliffs_.clear();
    beforeCliffDecor_.clear();
    cliffStamps_.clear();
    cliffGroundLevels_.clear();
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
}

void RandomMapGenerator::RestoreRegionStageCheckpoint()
{
    if (regionalLayoutDraft_) regionalLayoutDraft_->SelectDraft(true);
    beforeRegions_.viewHeightLimits.clear();
    RestoreRegionHeightField(beforeRegions_);
    plateauWaterContacts_.clear();
    plateauWaterContactsAssembled_ = false;
    plateauWaterContactCells_.clear();
    ordinaryFusionShoulders_.clear();
    ordinaryPlateauCells_.clear();
    placedRamps_.clear();
    rampTransactions_.clear();
    plannedCliffExits_.clear();
    InitRegions();
}

void RandomMapGenerator::CaptureRegionRampCheckpoint(RegionRampCheckpoint& checkpoint) const
{
    CaptureRegionHeightField(checkpoint.heightField);
    checkpoint.regions.clear();
    checkpoint.regions.reserve(regions_.size());
    for (const auto* region : regions_) checkpoint.regions.push_back(*region);
    checkpoint.nextRegion = regionIdCounter_;
    checkpoint.contacts = plateauWaterContacts_;
    checkpoint.contactCells = plateauWaterContactCells_;
    checkpoint.ordinaryPlateau = ordinaryPlateauCells_;
    checkpoint.fusionShoulders = ordinaryFusionShoulders_;
    checkpoint.cliffExits = plannedCliffExits_;
    checkpoint.contactsAssembled = plateauWaterContactsAssembled_;
    checkpoint.ramps = placedRamps_;
    checkpoint.rampEdits = rampTransactions_;
}

void RandomMapGenerator::RestoreRegionRampCheckpoint(const RegionRampCheckpoint& checkpoint)
{
    RestoreRegionHeightField(checkpoint.heightField);
    ClearRegions();
    regions_.reserve(checkpoint.regions.size());
    for (const auto& region : checkpoint.regions) regions_.push_back(new MapRegion(region));
    regionIdCounter_ = checkpoint.nextRegion;
    plateauWaterContacts_ = checkpoint.contacts;
    plateauWaterContactCells_ = checkpoint.contactCells;
    ordinaryPlateauCells_ = checkpoint.ordinaryPlateau;
    ordinaryFusionShoulders_ = checkpoint.fusionShoulders;
    plannedCliffExits_ = checkpoint.cliffExits;
    plateauWaterContactsAssembled_ = checkpoint.contactsAssembled;
    placedRamps_ = checkpoint.ramps;
    rampTransactions_ = checkpoint.rampEdits;
}

#if RMG_DEV || defined(RMG_RELEASE_TIMING)
void RandomMapGenerator::SaveContourStage(const std::wstring& prefix,
    const MapGenConnections::Snapshot* proposal, bool includeObjects) const
{
    const auto path = outputDir_ + prefix + std::to_wstring(config_.mapRngSeed) + L".state";
    std::ofstream output(path.c_str());
    output << size_.mapWidth << ' ' << size_.mapHeight << ' ' << baseLevel_ << '\n';
    const auto live = proposal ? MapGenConnections::Snapshot{} : CaptureTerrainConnections();
    const auto& cells = proposal ? proposal->cells : live.cells;
    for (const auto& [at, cell] : cells) {
        const size_t mark = at.first + size_.workSide * at.second;
        const int decoration = mark < decorativeTerrain_.size() ? decorativeTerrain_[mark] : 0;
        output << at.first << ' ' << at.second << ' ' << cell.tile << ' ' << cell.sub << ' '
            << cell.level << ' ' << cell.ramp << ' ' << cell.locked << ' ' << decoration << ' '
            << cell.overlay << ' ' << cell.overlayData << '\n';
    }
    if (includeObjects) {
        std::ofstream objects((path + L".objects").c_str());
        for (const auto& start : startingPoints_)
            objects << "start " << start.index << ' ' << start.coords.X << ' ' << start.coords.Y << '\n';
        for (const auto& item : terrainObjects_) if (item.typeName)
            objects << "terrain " << item.typeName << ' ' << item.coords.X << ' ' << item.coords.Y << '\n';
        for (const auto& item : structures_) if (item.typeName)
            objects << "structure " << item.typeName << ' ' << item.coords.X << ' ' << item.coords.Y << ' ' << item.facing << '\n';
    }
    // A guide exists before its road tiles do. Keep the accepted straight
    // spans beside the cell dump so a review can draw the planned alignment.
    if (!highwayGuides_.empty() && GetEnvironmentVariableA("RMG_CAPTURE_PIPELINE", nullptr, 0)) {
        std::ofstream guides((path + L".guides").c_str());
        for (const auto& leg : highwayGuides_)
            guides << leg.route << ' ' << (leg.alongX ? 'X' : 'Y') << ' ' << leg.line << ' '
                << leg.first << ' ' << leg.last << ' ' << leg.openFirst << ' ' << leg.openLast << '\n';
    }
}
#endif

bool RandomMapGenerator::MakeRegions(bool allowSmallerStartingAreas,MapGenConnections::Audit* failedAudit,
    bool allowLayoutRecovery)
{
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    const auto capture = [&](const char* flag, const wchar_t* stage) {
        if (GetEnvironmentVariableA(flag, nullptr, 0)) SaveContourStage(stage);
    };
#endif
#if RMG_DEV
    capture("RMG_CAPTURE_INITIAL_SHORES", L"initial-shores-");
    if (GetEnvironmentVariableA("RMG_CAPTURE_RIVER_COURSES",nullptr,0)) {
        const auto path = outputDir_ + L"river-courses-" + std::to_wstring(config_.mapRngSeed) + L".txt";
        std::ofstream output(path.c_str());
        for (size_t i = 0; i < riverCourses_.size(); ++i)
            for (const auto at : riverCourses_[i].stations) output << "trunk " << i << ' ' << at.first << ' ' << at.second << '\n';
        for (size_t i = 0; i < tributaryCourses_.size(); ++i)
            for (const auto at : tributaryCourses_[i]) output << "branch " << i << ' ' << at.first << ' ' << at.second << '\n';
    }
#endif
    MapGenTiming::Steps timing("regions",0,true);
    const bool islandRelief = PlanPrimaryIslandRelief(allowSmallerStartingAreas);
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    if (islandRelief) capture("RMG_CAPTURE_PIPELINE", L"pipeline-primary-island-relief-");
#endif
#if RMG_DEV
    capture("RMG_CAPTURE_RELIEF_STAGES", L"primary-island-relief-");
#endif
    timing.Mark("primary-island-relief");
    if (islandRelief) InitRegions();
    // Flat starting areas share the initial grade. Ordinary cliffs and
    // later hills check this reservation before stamping any native image.
    CreateStartingPoints(nullptr, allowSmallerStartingAreas);
    timing.Mark("starting-areas");
    if (startingAreas_.size() != static_cast<size_t>(config_.playerCount)) return false;
    bool plannedBend = false;
    MapGenConnections::Audit rejected;
    regionRepairMemo_ = MapGenConnections::MakeRegionRepairMemo();
    RegionRampCheckpoint rampCheckpoint;
    const bool canRefitRamps = allowLayoutRecovery && !config_.editorSelection[0] && !beforeRegions_.cells.empty();
    bool assembled = AssembleRegionTerrain(rejected,true,&plannedBend,false,canRefitRamps ? &rampCheckpoint : nullptr);
    const bool firstReliefBuilt = assembled;
    timing.Mark("first-layout");
    if (allowLayoutRecovery && !assembled && !beforeRegions_.cells.empty()) {
#if RMG_DEV
        capture("RMG_CAPTURE_PLATEAU_RETRY", L"plateau-contact-rejected-");
#endif
        const auto checkpointBridgeLedge = [&](const MapGenConnections::Issue& issue) {
            if (!issue.hard || issue.code != "unpainted_height_edge") return false;
            const auto* first = GetCellAt(issue.x,issue.y);
            if (!first || first->IsoTileTypeIndex != issue.tile || first->Level != issue.expected) return false;
            for (const auto at : {MapGenConnections::XY{issue.x+1,issue.y},{issue.x,issue.y+1}}) {
                const auto* peer = GetCellAt(at.first,at.second);
                if (!peer || peer->IsoTileTypeIndex != issue.otherTile || peer->Level != issue.actual) continue;
                const bool firstHigher = first->Level > peer->Level;
                const auto* high = firstHigher ? first : peer;
                const auto* low = firstHigher ? peer : first;
                const MapGenConnections::XY crest = firstHigher ? MapGenConnections::XY{issue.x,issue.y} : at;
                const auto& oldHigh = beforeRegions_.cells[high-cellPool_];
                const auto& oldLow = beforeRegions_.cells[low-cellPool_];
                if (islandBridgeReservations_.count(crest) && IsShoreTile(low)
                    && !IsPlateauWaterContactCell(issue.x,issue.y) && !IsPlateauWaterContactCell(at.first,at.second)
                    && oldHigh.Level-oldLow.Level == high->Level-low->Level
                    && oldLow.IsoTileTypeIndex == low->IsoTileTypeIndex && oldLow.Height == low->Height)
                    return true;
            }
            return false;
        };
        if (std::any_of(rejected.issues.begin(),rejected.issues.end(),checkpointBridgeLedge)) {
            // This cliff step already existed at a reserved crossing in
            // the checkpoint. All local layout retries restore the same
            // crossing grade and shoreline. Re-survey the terrain instead.
            DiagLog("REGION-PLAN rejected preserved bridge grade at shoreline");
            fixedWaterReservationRejected_ = true;
            triedDryCliffRidge_ = false;
            beforeRegions_ = {};
            regionRepairMemo_.reset();
            timing.Mark("layout-recovery");
            if (failedAudit) *failedAudit = std::move(rejected);
            return false;
        }
        if (triedDryCliffRidge_) {
            // The optional ridge has already failed on this layout. Keep
            // the water and starts, and refit the dry shelves here while
            // the region checkpoint is still available.
            dryCliffProfile_ = DryCliffProfile::Standard;
            triedDryCliffRidge_ = false;
            DiagLog("REGION-PLAN use standard dry shelves for layout recovery");
        }
        const auto onReservedCrossing = [&](const MapGenConnections::Issue& issue) {
            if (issue.code != "cliff_port" || !issue.hard) return false;
            for (const auto at : {MapGenConnections::XY{issue.x,issue.y},
                 {issue.x-1,issue.y},{issue.x+1,issue.y},{issue.x,issue.y-1},{issue.x,issue.y+1}}) {
                const auto* cell = GetCellAt(at.first,at.second);
                if (!cell || cell->IsoTileTypeIndex != issue.otherTile) continue;
                if (highwayTerrainReservation_.count(at) && (IsPavedRoadTile(cell) || IsPavedRoadEndTile(cell)))
                    return true;
                if (!IsWaterTile(cell)) continue;
                if (IsPlateauWaterContactCell(at.first,at.second) || IsReservedTerrainCorridor(at.first,at.second)
                    || highwayTerrainReservation_.count(at)) return true;
            }
            return false;
        };
        const bool bankPortsOnly = plateauWaterContactsAssembled_ && rejected.HardErrors() > 0
            && std::all_of(rejected.issues.begin(),rejected.issues.end(),[&](const auto& issue) {
                return !issue.hard || (issue.code == "cliff_port" && IsPlateauWaterContactCell(issue.x,issue.y));
            });
        // A new dry layout can repair a cliff step, even when that step
        // came from the water checkpoint. If two independent layouts leave
        // the same exposed step and native wall room, let the generation
        // pipeline choose the next layout. A LAT repaint cannot close a ledge.
        using Ledge = std::pair<int,int>;
        const auto inheritedLedges = [&] {
            std::map<Ledge,std::vector<std::array<int,6>>> windows;
            for (const auto& issue : rejected.issues) {
                if (!issue.hard || issue.code != "unpainted_height_edge") continue;
                const auto* a = GetCellAt(issue.x,issue.y);
                if (!a || a->Level != issue.expected) continue;
                // Native feet can move the exposed step by a tile as
                // NormalizeTerrainDatum shifts the entire bank vertically.
                int low = kMaxTerrainLevel, high = 0;
                for (int y=issue.y-2; y<=issue.y+2; ++y) for (int x=issue.x-2; x<=issue.x+2; ++x) {
                    const auto* c = GetCellAt(x,y);
                    if (!c) continue;
                    const int level = beforeRegions_.cells[c-cellPool_].Level;
                    low = (std::min)(low,level);
                    high = (std::max)(high,level);
                }
                if (high-low < 4) continue;
                const auto [entry,inserted] = windows.try_emplace({issue.x,issue.y});
                if (!inserted) continue; // both directions can report a step at one cell
                auto& window = entry->second;
                // Include the ramp repair reach (five) and its adjacent
                // endpoint. Keep native art, grade, slopes and barriers exact.
                constexpr int room = 6;
                window.reserve((2*room+1)*(2*room+1));
                for (int y=issue.y-room; y<=issue.y+room; ++y) for (int x=issue.x-room; x<=issue.x+room; ++x) {
                    const auto* c = GetCellAt(x,y);
                    if (!c) { window.push_back({-1,0,0,0,0,0}); continue; }
                    const bool ground = !c->SlopeIndex && (IsPlaceholderTile(c) || IsGreenGroundTile(c));
                    const int locks = int(IsPlateauWaterContactCell(x,y)) | (int(IsReservedWaterfallApron(x,y)) << 1)
                        | (IsStartTerrainReserved(x,y) << 2) | (int(highwayTerrainReservation_.count({x,y})) << 3);
                    window.push_back({ground ? 0 : c->IsoTileTypeIndex,ground ? 0 : c->Height,
                        c->Level,c->SlopeIndex,c->OverlayTypeIndex,locks});
                }
            }
            return windows;
        };
        auto previousLedges = inheritedLedges();
        bool needsNewWaterLayout = false;
        const auto retryLayout = [&](int attempt, bool allowBentBanks, bool reuseWaterContacts = false) {
            if (needsNewWaterLayout) return;
            regionStageAttempt_ = attempt;
            RestoreRegionStageCheckpoint();
            assembled = AssembleRegionTerrain(rejected,allowBentBanks,nullptr,reuseWaterContacts);
            if (!assembled) {
                auto currentLedges = inheritedLedges();
                for (const auto& [at,window] : currentLedges) {
                    const auto previous = previousLedges.find(at);
                    if (previous == previousLedges.end() || previous->second != window) continue;
                    DiagLog("REGION-PLAN repeated checkpoint ledge at=%d,%d attempt=%d",at.first,at.second,attempt);
                    needsNewWaterLayout = true;
                    break;
                }
                previousLedges = std::move(currentLedges);
            }
            regionStageAttempt_ = 0;
        };
        bool triedStraight = false, triedCompact = false;
        bool retriedOtherBanks = false;
        if (std::any_of(rejected.issues.begin(),rejected.issues.end(),onReservedCrossing)) {
            // An open cliff end touches protected water or a through road.
            // Give a new bank plan the first chance at their narrow joint.
            DiagLog("PLATEAU-CONTACT retry=straight-banks-after-reserved-crossing-conflict");
            retryLayout(plannedBend ? 0 : 1,false);
            triedStraight = true;
            triedCompact = !plannedBend;
        }
        if (!assembled && bankPortsOnly && !needsNewWaterLayout && !triedCompact && !beforeRegions_.waterContactsBeforeFusion.empty()) {
            auto& plans = beforeRegions_.waterContactsBeforeFusion;
            if (!triedStraight && plans.size() > 2) {
                std::set<size_t> implicated;
                for (const auto& issue : rejected.issues) {
                    if (!issue.hard) continue;
                    size_t owner = plans.size();
                    int distance = 5;
                    for (size_t i = 0; i < plans.size(); ++i) for (const auto& edit : plans[i].edits) {
                        const int gap = (std::max)(std::abs(edit.at.first-issue.x),std::abs(edit.at.second-issue.y));
                        if (gap >= distance) continue;
                        distance = gap;
                        owner = i;
                    }
                    if (owner == plans.size()) { implicated.clear(); break; }
                    implicated.insert(owner);
                }
                if (!implicated.empty() && implicated.size() <= 2 && implicated.size() < plans.size()) {
                    // Keep independently fitted banks when a couple of
                    // contacts left open ends. Replay still checks every
                    // retained bank's inputs before building the dry layout.
                    std::vector<PlateauWaterContact> retained;
                    retained.reserve(plans.size()-implicated.size());
                    for (size_t i = 0; i < plans.size(); ++i)
                        if (!implicated.count(i)) retained.push_back(plans[i]);
                    DiagLog("PLATEAU-CONTACT retry=retain-unaffected-banks retained=%zu removed=%zu",
                        retained.size(),implicated.size());
                    plans.swap(retained);
                    retryLayout(1,true,true);
                    plans.swap(retained);
                    retriedOtherBanks = true;
                }
            }
            if (!assembled) {
                // Give unresolved bank joins a new coast plan.
                DiagLog("PLATEAU-CONTACT retry=replan-bank-ports");
                retryLayout(1,false);
                triedCompact = true;
            }
        }
        // Keep the fitted native coast for repairs on the dry side.
        if (!assembled && !needsNewWaterLayout && !retriedOtherBanks && !beforeRegions_.waterContactsBeforeFusion.empty()) {
            DiagLog("PLATEAU-CONTACT retry=dry-layout-with-fitted-coast");
            retryLayout(1,true,true);
        }
        // Retry a rejected optional curve using the same water and the normal
        // straight-bank planner. Smaller contacts remain the last fallback.
        if (!assembled && !needsNewWaterLayout && plannedBend && !triedStraight) {
            DiagLog("PLATEAU-CONTACT retry=straight-banks");
            retryLayout(0,false);
        }
        for (int attempt = triedCompact ? 2 : 1; !assembled && !needsNewWaterLayout && attempt <= 2; ++attempt) {
            DiagLog("PLATEAU-CONTACT retry=%d", attempt);
            retryLayout(attempt,false);
        }
    }
    timing.Mark("layout-recovery");
    regionStageAttempt_ = 0;
    if (firstReliefBuilt && !rampCheckpoint.heightField.cells.empty() && !placedRamps_.empty()) {
        using namespace MapGenConnections;
        const auto unresolvedWings = [&](double minimumLength) {
            using Wing = std::array<int,3>;
            const auto scene = CaptureTerrainConnections();
            const auto audit = SurveyCliffContourImages(scene);
            RampFlankPairs pairs;
            std::set<Wing> wings;
            for (const auto& run : CliffDirectionRuns(scene,audit,&pairs)) {
                if (run.length < minimumLength) continue;
                for (const auto& step : run.steps) {
                    const auto& p = step.piece;
                    if (scene.shapes.at(p.tile).kind == Kind::Ramp) wings.insert({p.x,p.y,p.datum});
                }
            }
            for (const auto& pair : pairs) {
                const Wing a{pair[0],pair[1],pair[2]}, b{pair[3],pair[4],pair[5]};
                if (wings.count(a) || wings.count(b)) {
                    wings.insert(a);
                    wings.insert(b);
                }
            }
            std::set<std::array<int,4>> placed;
            for (const auto& p : audit.pieces) {
                if (!wings.count({p.x,p.y,p.datum})) continue;
                const auto& shape = scene.shapes.at(p.tile);
                if (shape.kind != Kind::Ramp) continue;
                const auto builtInRegions = [&](const Frame& frame) {
                    const auto* c = GetCellAt(p.x+frame.x,p.y+frame.y);
                    if (!c) return false;
                    const auto& previous = beforeRegions_.cells[c-cellPool_];
                    return previous.IsoTileTypeIndex != p.tile || previous.Height != frame.sub;
                };
                if (std::any_of(shape.frames.begin(),shape.frames.end(),builtInRegions)) placed.insert({p.x,p.y,p.tile,p.datum});
            }
            return placed;
        };
        constexpr double SevereRun = MapGenPathStyle::NativeCliffDirectionLimit+2;
        constexpr double HardRun = MapGenPathStyle::NativeCliffDirectionLimit+1e-7;
        // The direction check now measures rows of adjoining ramps on their
        // own. Only the treads or their placement can shorten such a row.
        if (!unresolvedWings(SevereRun).empty()) {
            MapGenTiming::Steps directionTiming("ramp-direction-recovery");
            ShapeCliffRampDirections(true);
            rejectedRampWings_ = unresolvedWings(SevereRun);
            directionTiming.Mark("refit-treads");
            if (!rejectedRampWings_.empty()) {
                RegionRampCheckpoint originalApertures;
                if (assembled) CaptureRegionRampCheckpoint(originalApertures);
                // Replan the row from the structural height field. Keep the
                // original native fit available until the new terrain has
                // passed the same whole-row proof.
                assembled = AssembleRegionTerrain(rejected,true,nullptr,false,&rampCheckpoint);
                directionTiming.Mark("assemble-alternative");
                rejectedRampWings_.clear();
                if (assembled && !unresolvedWings(HardRun).empty()) {
                    ShapeCliffRampDirections(true);
                }
                directionTiming.Mark("fit-alternative-treads");
                if (!assembled || !unresolvedWings(HardRun).empty()) {
                    if (!originalApertures.heightField.cells.empty()) {
                        RestoreRegionRampCheckpoint(originalApertures);
                        assembled = true;
                    } else {
                        assembled = AssembleRegionTerrain(rejected,true,nullptr,false,&rampCheckpoint);
                        if (assembled) ShapeCliffRampDirections(true);
                    }
                    directionTiming.Mark("restore-best-opening");
                }
            }
            timing.Mark("plan-ramp-contour-retry");
        }
    }
    rampCheckpoint = {};
    beforeRegions_ = {};
    regionRepairMemo_.reset();
    if (!assembled) {
        // Anchor and fixed-frame failures can happen before any ordinary
        // cliff is stamped. Never pass an unassembled draft to later writers.
        if (!rejected.HardErrors()) rejected = AuditTerrainConnections(CaptureTerrainConnections(),"regions");
        if (!rejected.HardErrors()) rejected.issues.push_back({"region_assembly_unfinished"});
        if (failedAudit) *failedAudit = std::move(rejected);
        return false;
    }
    {
        // The structural height field and native ramp approaches are
        // ready for construction. Keep the sea open for all crossings.
#if RMG_DEV
        capture("RMG_CAPTURE_NATIVE_BASE",L"region-walls-");
#endif
        EnsureShoreBeach();
        // Initial shores already have fitted outlines.
        // Keep their beach collar for road planning, then finish the visible
        // runs once the final cliffs, bridges and relief are in place.
        if (MapGenConnections::Check(CaptureTerrainConnections()).HardErrors())
            RefineConnectedTiles(true, false, 0, false, true);
        timing.Mark("contours-and-beach");
        // The island reservation protects complete native images during
        // region assembly. Now those same images are eligible as bridge
        // heads. Starts, ramp landings and wheel routes retain their locks.
        primaryIslandReliefCells_.clear();
        // Some bank paths were surveyed on the bare height field. Once
        // a cell holds an impassable wall, it cannot be a wheel path.
        // Release that provisional claim before fitting the wall, while
        // leaving both the real grades and any overhead crossings reserved.
        const auto cliffCatalogue = CaptureTerrainCatalogue();
        const auto isWallWithoutDeck = [&](const MapGenConnections::XY& at) {
            const auto* cell = GetCellAt(at.first,at.second);
            if (!cell || cell->OverlayTypeIndex >= 0 || IsHighWoodBridgeClearance(at.first,at.second)) return false;
            const auto shape = cliffCatalogue.shapes.find(cell->IsoTileTypeIndex);
            return shape != cliffCatalogue.shapes.end() && MapGenConnections::IsCliffFace(shape->second.kind);
        };
        for (auto at = protectedLandRouteCells_.begin(); at != protectedLandRouteCells_.end(); ) {
            if (isWallWithoutDeck(*at)) at = protectedLandRouteCells_.erase(at);
            else ++at;
        }
        if (assembled) PlacePlateauBasins(PlateauBasinPass::Decoration);
        timing.Mark("finish-plateau-basins");
        // Close the structural ramp approaches before surveying road
        // grades. Hold off on scenic cliff and shore replacements until
        // the complete road network has claimed its real footprint.
        if (assembled) ShapeCliffRampDirections(true);
        timing.Mark("prepare-ramp-approaches");
        // The structural channel is the water witness for construction.
        // Keep its interior water through road cuts, the scenic shore fit
        // and surface decoration.
        const auto protectRiver = [&](const auto& stations) {
            for (size_t i = 5; i + 8 < stations.size(); ++i) {
                const auto [x,y] = stations[i];
                for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) {
                    if (dx*dx+dy*dy > 4) continue;
                    const auto* cell = GetCellAt(x+dx,y+dy);
                    if (cell && IsWaterTile(cell)) riverOpenWater_.emplace(x+dx,y+dy);
                }
            }
        };
        for (const auto& course : riverCourses_) protectRiver(course.stations);
        for (const auto& course : tributaryCourses_) protectRiver(course);
        if (!FinishRegionalRoadNetwork()) return false;
        timing.Mark("plan-road-network");
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture("RMG_CAPTURE_PIPELINE", L"pipeline-before-water-cliffs-");
#endif
        const bool islandLayout = UsesIslandWaterLayout(config_.landType);
        // Raised islands share the cliff finish pass. Keep their choice of
        // open water independent of the shoreline styling done by that pass.
        PlaceWaterCliffs(true);
        if (!CheckPlannedContours("water-cliffs-and-islands").code.empty()) return false;
        timing.Mark("sea-islands");
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture("RMG_CAPTURE_PIPELINE", L"pipeline-after-water-cliffs-");
#endif
        // Close remaining dry joints while the ordinary contour still owns
        // these cells. A closure can join a short wall to the +2 ramp tread
        // and make a long run that only the direction pass below can see.
        if (AuditTerrainConnections().HardErrors())
            RefineConnectedTiles(false);
        timing.Mark("close-land-contour-joints");
        if (assembled) {
            MapGenTiming::Steps contourTiming("built-contour-style",regionStageAttempt_);
            // All structural grades, spans and ordinary banks are present.
            // Fit the native examples once while their dry collars are free.
            RefineCliffContours(CliffContourPass::RegionExamples);
            contourTiming.Mark("native-cliff-examples");
#if RMG_DEV
            capture("RMG_CAPTURE_NATIVE_BASE",L"before-shore-fit-");
#endif
            if (waterAmount_ > 0 || islandLayout) {
                RefineConnectedTiles(true, false, 0, true, true, ShoreStyleSearch::NativeExamples);
                contourTiming.Mark("native-shore-examples");
            }
        }
        timing.Mark("refine-built-contours");
        {
            // Both the assembled and retained drafts have passed the same
            // contour-plan check above. A remaining joint elsewhere must
            // not postpone direction fixes on complete arcs until scenery
            // and protected ground routes occupy their edit windows.
            MapGenTiming::Steps contourTiming("built-contour-directions",regionStageAttempt_);
            if (waterAmount_ > 0 || islandLayout) {
                RefineConnectedTiles(true,false,0,false,false,ShoreStyleSearch::DirectionLimit);
                contourTiming.Mark("shore-direction-limit");
            }
            RefineCliffContours(CliffContourPass::CliffDirection);
            contourTiming.Mark("cliff-direction-limit");
            // Keep the ordinary wall pass separate from any remaining
            // ramp-row fit on the editable +2 tread surface.
            ShapeCliffRampDirections();
            contourTiming.Mark("ramp-direction-style");
            RefineCliffContours(CliffContourPass::CornerRepeats);
            contourTiming.Mark("cliff-corners-and-strips");
        }
        timing.Mark("seal-contour-directions");
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture("RMG_CAPTURE_HIGHWAY_BASE",L"after-region-contours-");
#endif
        if (failedAudit && !config_.editorSelection[0]) {
            using namespace MapGenConnections;
            const auto planned = CaptureTerrainConnections();
            const auto images = SurveyCliffContourImages(planned);
            const auto lines = CliffDirectionRuns(planned,images);
            const auto blockedRamp = std::find_if(lines.begin(),lines.end(),[&](const NativeDirectionRun& run) {
                return std::any_of(run.steps.begin(),run.steps.end(),[&](const NativeDirectionStep& step) {
                    return planned.shapes.at(step.piece.tile).kind == Kind::Ramp;
                });
            });
            if (blockedRamp != lines.end()) {
                const auto& run = *blockedRamp;
                const auto& part = run.steps[run.steps.size()/2].piece;
                failedAudit->issues.push_back({"cliff_direction_length",part.x,part.y,part.tile,-1,
                    static_cast<int>(MapGenPathStyle::NativeCliffDirectionLimit),
                    static_cast<int>(run.length),-1,true,run.length});
                return false;
            }
        }
        DiagLog("CONTOUR-PLAN phase=after-highways patches=%zu",earlyContourPatches_.size());
        if (!CheckPlannedContours("regional-contour-proof").code.empty()) return false;
        if (regionalLayoutDraft_) regionalLayoutDraft_->PublishTerrain();
        timing.Mark("publish-regional-terrain");

        // Flat islands use the finished coast to check clearance. They
        // bring their own validated shore image to the decoration phase.
        if (islandLayout) PlaceNativeIslands(DecorativeLandformQuota(), false, true);
        else if (!lakeSourceCodes_.empty())
            PlaceNativeIslands(DecorativeLandformQuota(), false, true, NativeIslandPass::LargeLake);
        timing.Mark("shore-islands");
        if(!CheckPlannedContours("shore-islands").code.empty()) return false;
    }
    return true;
}

bool RandomMapGenerator::FinishRegionalRoadNetwork()
{
    using namespace MapGenConnections;
    MapGenTiming::Steps timing("regional-road-network",regionStageAttempt_,true);
    PlanIslandConnections();
    timing.Mark("required-island-links");
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    const auto capture = [&](const wchar_t* stage) {
        if (GetEnvironmentVariableA("RMG_CAPTURE_HIGHWAY_BASE",nullptr,0)) SaveContourStage(stage);
    };
    capture(L"before-highways-");
#endif
    const bool islands = UsesIslandWaterLayout(config_.landType);
    const bool candidatesForBanks = islands ? !primaryIslandRelief_.empty()
        : GetWaterAmount() < 70 && !riverCourses_.empty();
    const bool editorSelection = config_.editorSelection[0];
    if (editorSelection) {
        // The editor starts with a partly built map and can ask to join
        // a selected area to an existing road outside its own layout.
        PlaceHighways();
    }
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    capture(L"after-highway-plan-");
#endif
    if (!CheckPlannedContours("place-highways").code.empty()) return false;
    highwayTerrainReservation_.clear();
    protectPavedHighwayShoulders_ = false;
    if (editorSelection) JoinHighwayApproaches();
    timing.Mark("fixed-highways");

    // Paved routes have been settled. Check the remaining travel links
    // after the native walls and all paved crossings are in place.
    const bool noHighway = config_.highwayDensity <= 0 || pavedRoadsIndex_ < 0 || pavedRoadEndsIndex_ < 0;
    const auto bridgesBefore = placedBridges_.size();
    PlaceRequiredIslandBridges(true);
    PlaceHighWoodBridges(false,noHighway && candidatesForBanks);
    PlaceRequiredIslandBridges();
    PlaceLowBridges();
    if (placedBridges_.size() != bridgesBefore && frozenTerrainReservations_)
        RegisterFixedTerrain();
    if (!CheckPlannedContours("place-bridges").code.empty()) return false;
    timing.Mark("crossings");
    if (editorSelection) {
        ExtendHighwayEnds();
        if (!CheckPlannedContours("join-and-extend-highways").code.empty()) return false;
        timing.Mark("continue-editor-roads");
    }
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    capture(L"after-road-network-");
#endif
    if (scenicHighwayDecks_.empty()) return true;

    // The broken native frame requires open water on the far side. Give
    // that verified three-lane gap to the island and shoreline stages.
    const auto terrain = CaptureTerrainConnections();
    const int side = size_.workSide;
    islandSeaLanes_.resize(GetWorkCellCount());
    for (const auto end : terrain.scenicHighwayDecks) {
        const auto terminal = ScenicBridgeEndAt(terrain,end);
        if (!terminal) continue;
        const bool alongX = terminal->alongX;
        const int direction = terminal->outward;
        for (int step = 1; ; ++step) {
            const XY row{end.first+direction*step*alongX,end.second+direction*step*!alongX};
            if (!terrain.cells.count(row) || !OpenScenicBridgeWater(terrain,row,alongX,terminal->datum,true)) break;
            for (int lane = -1; lane <= 1; ++lane) {
                const XY at{row.first+lane*!alongX,row.second+lane*alongX};
                const auto cell = terrain.cells.find(at);
                if (cell != terrain.cells.end() && IsWetSurface(terrain,cell->second))
                    islandSeaLanes_[at.first+at.second*side] = 1;
            }
            if (PavedScenicBridgeLeavesMap(terrain,row,alongX,direction,terminal->datum)) break;
        }
    }
    timing.Mark("scenic-water-gaps");
    return true;
}

bool RandomMapGenerator::AssembleRegionTerrain(MapGenConnections::Audit& rejected, bool allowBentBanks,
    bool* plannedBend, bool reuseWaterContacts, RegionRampCheckpoint* rampCheckpoint)
{
    rejected = {};
    MapGenTiming::Steps timing("region-layout",regionStageAttempt_,true);
    if (regionalLayoutDraft_) regionalLayoutDraft_->pendingRoadContourCells.clear();
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    if (regionalLayoutDraft_) regionalLayoutDraft_->buildingOrdinaryContours = false;
#endif
    highwayGuides_.clear();
    const bool refitsRamps = rampCheckpoint && !rampCheckpoint->heightField.cells.empty();
    if (!refitsRamps && elevatedHighwayGuides_.empty()) highwayTerrainReservation_.clear();
    protectPavedHighwayShoulders_ = !elevatedHighwayGuides_.empty();
    auto started = GetTickCount64();
    const auto profile = [&](const char* stage) {
        const auto now = GetTickCount64();
        DiagLog("REGION-STEP stage=%s attempt=%d ms=%llu", stage, regionStageAttempt_, now - started);
        started = now;
    };
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    const auto capture = [&](const wchar_t* stage) {
        if (GetEnvironmentVariableA("RMG_CAPTURE_RELIEF_STAGES", nullptr, 0))
            SaveContourStage(std::wstring(stage) + L"-r" + std::to_wstring(regionStageAttempt_) + L"-");
    };
#endif
    // Both continental and island layouts use native cliffs. At zero
    // density the ordinary slope solver still adds relief.
    const bool hasCliffs = globalOptions_.cliffDensity != 0;
    RegionalContourPlan contours;
    const auto previousReservations = frozenTerrainReservations_;
    struct RestoreTerrainReservations {
        std::shared_ptr<const MapGenConnections::TerrainReservations>& current;
        const std::shared_ptr<const MapGenConnections::TerrainReservations>& previous;
        bool keep = false;
        ~RestoreTerrainReservations() { if (!keep) current = previous; }
    } terrainReservations{frozenTerrainReservations_,previousReservations};
    struct RestoreBridgeViewLimits {
        const std::vector<uint8_t>*& active;
        const std::vector<uint8_t>* previous;
        ~RestoreBridgeViewLimits() { active = previous; }
    } restoreBridgeViewLimits{activeBridgeViewHeightLimits_,activeBridgeViewHeightLimits_};
    bool fittedHighways = false;
    if (hasCliffs)
    {
        if (refitsRamps) {
            if (regionalLayoutDraft_) regionalLayoutDraft_->SelectDraft(true);
            RestoreRegionRampCheckpoint(*rampCheckpoint);
            timing.Mark("restore-height-field");
        } else {
            auto& viewHeights = beforeRegions_.viewHeightLimits;
            viewHeights.clear();
            RebuildRegionBodies();
            NormalizeTerrainDatum();
            if (!placedBridges_.empty()) {
                const auto limits = MapGenConnections::TerrainViewHeightLimits(CaptureTerrainConnections());
                if (!limits.empty()) {
                    // All plateau candidates in this layout see the same deck
                    // and hut heights. Index the audit's diagonal ceilings once
                    // so a footprint can check them without another map scan.
                    viewHeights.assign(GetWorkCellCount(), kMaxTerrainLevel);
                    for (const auto& [at, height] : limits)
                        viewHeights[at.first + size_.workSide * at.second] = static_cast<uint8_t>(height);
                    DiagLog("REGION-VIEW protected=%zu", limits.size());
                }
            }
            TrimUnwallableCliffRim();
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            capture(L"relief-before-plateaus");
#endif
            timing.Mark("height-field");
            profile("height-field");
            const bool plannedPlateaus = BuildCliffPlateaus(allowBentBanks, reuseWaterContacts);
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            capture(L"relief-planned-plateaus");
#endif
            timing.Mark("plateaus");
            if (reuseWaterContacts && !plannedPlateaus) return false;
            profile("plateaus");
            if (plannedBend) *plannedBend = std::any_of(plateauWaterContacts_.begin(), plateauWaterContacts_.end(),
                [](const PlateauWaterContact& contact) { return contact.bendStation >= 0; });
            SmoothCliffShape();
            TrimUnwallableCliffRim();
            EnforceMaxLevelStep();
            // Resolve the footprint of adjacent highlands while the terrain
            // still has no road or ramp. ReseedRegions can then vary and
            // connect the surviving shoreline and cliff boundaries.
            MergeNarrowCliffGaps();
            timing.Mark("smooth-height-field");
            if (rampCheckpoint) CaptureRegionRampCheckpoint(*rampCheckpoint);
        }
        fittedHighways = ReseedRegions(/*prepareCliffHeights=*/true,&contours); // 0x598d67  sub_58EF10
        timing.Mark("reseed-regions");
        profile("region-layout");

        // After carving the initial ramps, add crossings between plateaux
        // still separated by cliffs. This runs before spawn placement, so
        // inter-region access must be established explicitly here.
        ConnectRegions();
        timing.Mark("connect-regions");

#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture(L"relief-after-region-links");
#endif
        PlaceRiverbankRamps();

        // ConnectRegions handles connected areas of at least 200 cells, and
        // the ramp quota can leave small plateaux uncovered. Check after
        // the access routes are planned and before placing cliffs.
        // A flat placeholder beside a cardinal neighbour four levels higher
        // will become a wall cell. Treat it as blocked while the ramp
        // corridors can still be carved without replacing native art.
        EnsurePlateauReachability();
        PlaceLongCliffRoutes();
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture(L"relief-before-cliff-art");
#endif
        timing.Mark("ramp-fit");
        if (regionalLayoutDraft_) regionalLayoutDraft_->pendingRoadContourCells.clear();
        profile("ramps");

        // SmoothCliffShape varies the contour in the height field.
        // RoughenCliffEdges raises low cells to add convex corners and has
        // been disabled here because the extra corners form repeated runs.
        // RoughenCliffEdges();

    } else if (regionalLayoutDraft_) {
        timing.Mark("flat-height-field");
    }

    // All structural crossings share the same handoff. Road fitters can
    // leave native witnesses for the neighbouring ordinary reaches.
    if (!fittedHighways && !config_.editorSelection[0] && config_.highwayDensity) {
        const bool fitted = hasCliffs && !highwayGuides_.empty() && PlaceHighways(HighwayPlacementPass::Reserved,&contours);
        fittedHighways = fitted || PlaceHighways(HighwayPlacementPass::Network,&contours);
    }
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    if (regionalLayoutDraft_ && highwayAnchorsBeforeCliffs_) regionalLayoutDraft_->timelineContourPreview = &contours;
#endif
    timing.Mark("fit-highway-network");
    if (fittedHighways) {
        PlanRegionalHighwayDepartures(contours,hasCliffs);
        timing.Mark("continue-planned-highway-ends");
        PlaceDecorativeHighwayBridges(contours);
        PlanDecorativeHighwayExits(contours);
        timing.Mark("plan-decorative-highway-crossings");
        FinalizeHighwayLayout(&contours);
        timing.Mark("settle-highway-draft");
    }
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    if (regionalLayoutDraft_) regionalLayoutDraft_->timelineContourPreview = nullptr;
#endif
    if (regionalLayoutDraft_ && !plateauWaterContacts_.empty()) {
        const auto site = plateauWaterContacts_.front().shore;
        if (!MaterializePlateauWaterContacts(nullptr,PlateauWaterContactPass::FixAnchors,&contours)) {
            rejected.issues.push_back({"plateau_water_contact_anchor",site.first,site.second});
            return false;
        }
    }
    FreezeRegionalHighwayPlan(contours);
    activeBridgeViewHeightLimits_ = &contours.bridgeViewHeightLimits;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    if (regionalLayoutDraft_) regionalLayoutDraft_->timelineContourPreview = &contours;
#endif
    timing.Mark("freeze-structural-plan");
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    if (regionalLayoutDraft_) regionalLayoutDraft_->timelineContourPreview = nullptr;
#endif
    if (regionalLayoutDraft_) {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        if (GetEnvironmentVariableA("RMG_CAPTURE_PIPELINE", nullptr, 0)) {
            const auto surface = regionalLayoutDraft_->CaptureSurfacePlan(true,&contours);
            SaveContourStage(L"pipeline-highways-planned-r" + std::to_wstring(regionStageAttempt_) + L"-",&surface);
        }
#endif
        RegisterFixedTerrain(&contours);
        MapGenConnections::XY conflict;
        if (!regionalLayoutDraft_->PrepareOrdinaryContours(contours,conflict)) {
            rejected.issues.push_back({"fixed_terrain_conflict",conflict.first,conflict.second});
            timing.Mark("fixed-terrain-conflict");
            return false;
        }
    }
    timing.Mark("fixed-highway-crossings");
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    capture(L"relief-fixed-highway-crossings");
#endif
    if (hasCliffs) {
        PlaceCliffs(nullptr, /*mergeGaps=*/false, &contours);   // 0x598d7b  sub_578E60
        timing.Mark("stamp-ordinary-contours");
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture(L"relief-native-cliff-stamp");
#endif
        CorrectCliffTiles();                        // 0x598d82  sub_5A17F0
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture(L"relief-cliff-variants");
#endif
        RepairCliffPieces();                        // port-only swallowed-piece repair
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture(L"relief-cliff-piece-repair");
#endif

        // Resolve seams after repairing cliff pieces. Retire incomplete
        // images as a whole and fill exposed cells with green ground before
        // FillGreenPlaceholders extends that ground to adjacent placeholders.
        ResolveTerrainSeams();
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture(L"relief-cliff-seams");
#endif
        timing.Mark("cliff-images-and-seams");
        profile("cliff-images");
    } else {
        PublishRegionalContourFrames(contours);
        timing.Mark("stamp-ordinary-contours");
    }

    // ---- 0x598e1a: runs for every land type ------------------------------
    FillGreenPlaceholders();                        // sub_59B740
    timing.Mark("ground-fill");
    const bool completed = FinalizeRegionConnections(true,&rejected);
    // Native returns may still need every seat during cliff seam repair.
    // Release their alternative seats once the contour is complete.
    if (completed && frozenTerrainReservations_ && !frozenTerrainReservations_->rampApproach.empty()) {
        auto reservations = std::make_shared<MapGenConnections::TerrainReservations>(*frozenTerrainReservations_);
        reservations->rampApproach.clear();
        frozenTerrainReservations_ = std::move(reservations);
    }
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    capture(L"relief-after-native-joints");
#endif
    plannedPlateauBasinEdits_.clear();
    timing.Mark("close-native-joints");
    profile("native-joins");
    terrainReservations.keep = completed;
    return completed;
}

bool RandomMapGenerator::FinalizeRegionConnections(bool allowRampRollback, MapGenConnections::Audit* rejected)
{
    MapGenTiming::Steps timing("native-joints", regionStageAttempt_);
    // The old walking-ramp recovery restores the entire map and stamps it
    // again without the road's planned returns. With a fixed highway plan,
    // only the local native repair can own an open seam on this draft.
    const bool canRestoreRamps = allowRampRollback && !frozenTerrainReservations_ && frozenHighwayPaving_.empty()
        && !beforeCliffs_.empty() && !rampTransactions_.empty();
    const auto unfusedContacts = canRestoreRamps ? plateauWaterContacts_ : std::vector<PlateauWaterContact>{};
    PlateauFusionReplay fusionReplay;
    // Complete the reserved height/shore joint before global shore refinement.
    const bool materialized = MaterializePlateauWaterContacts(canRestoreRamps ? &fusionReplay : nullptr);
    timing.Mark("materialize-water-contacts");
    if (!materialized) return false;
    if (frozenTerrainReservations_ && !frozenTerrainReservations_->rampApproach.empty())
        RefreshRampApproachReservations(CaptureTerrainCatalogue());
    constexpr int RampRepairReach = 5;
    const auto repairReach = [&](const MapGenConnections::Issue& issue) {
        const auto flank = [&](int tile) {return slopeSetPiecesIndex_>=0 && tile>=slopeSetPiecesIndex_
            && tile<slopeSetPiecesIndex_+10;};
        // A displaced ramp flank can span the full repair window. An
        // ordinary wall depends on the ramp only where its crest or foot
        // overlaps the changed ground or the two neighbouring rows.
        return flank(issue.tile) || flank(issue.otherTile) ? RampRepairReach : 2;
    };
    const auto distanceToRamp = [](const auto& cell, const MapGenConnections::Issue& issue) {
        const int x = cell.cell.MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(cell.cell.MapCoords) >> 16;
        return std::abs(x-issue.x)+std::abs(y-issue.y);
    };
    const auto nearRamp = [&](const MapGenConnections::Issue& issue) {
        return std::any_of(rampTransactions_.begin(),rampTransactions_.end(),[&](const auto& ramp) {
            return std::any_of(ramp.before.begin(),ramp.before.end(),[&](const auto& cell) {
                return distanceToRamp(cell,issue) <= repairReach(issue);
            });
        });
    };
    const auto fixedHighwayRamp = [&](const RampTransaction& ramp) {
        return highwayAnchorsBeforeCliffs_ && std::any_of(ramp.before.begin(),ramp.before.end(),[&](const auto& saved) {
            return highwayTerrainReservation_.count({saved.cell.MapCoords&0xffff,
                static_cast<uint32_t>(saved.cell.MapCoords)>>16}) != 0;
        });
    };
    const auto onlyDryRampEnds = [&](const MapGenConnections::Audit& audit) {
        bool hasEnd = false;
        for (const auto& issue : audit.issues) {
            if (!issue.hard) continue;
            if ((issue.code != "cliff_port" && issue.code != "unpainted_height_edge") || !nearRamp(issue))
                return false;
            // A port references the adjoining frame and the ground on
            // either side. A distant reserved fall apron stays intact
            // and does not turn a broken dry lip into a shore repair.
            constexpr int jointContext = 2;
            for (int dy=-jointContext;dy<=jointContext;++dy) {
                const int width = jointContext-std::abs(dy);
                for (int dx=-width;dx<=width;++dx) {
                    const int x = issue.x+dx, y = issue.y+dy;
                    const auto* cell = GetCellAt(x,y);
                    if (cell && (IsWaterTile(cell) || IsShoreTile(cell) || IsPlateauWaterContactCell(x,y)))
                        return false;
                }
            }
            if (issue.code == "cliff_port") hasEnd |= std::any_of(rampTransactions_.begin(),rampTransactions_.end(),
                [&](const auto& ramp) {
                    return !fixedHighwayRamp(ramp) && std::any_of(ramp.before.begin(),ramp.before.end(),[&](const auto& cell) {
                        return distanceToRamp(cell,issue) <= repairReach(issue);
                    });
                });
        }
        return hasEnd;
    };
    bool deferredShore = false;
    const auto settle = [&](bool canDeferShore) {
        MapGenTiming::Steps repair("settle-joints", regionStageAttempt_);
        const auto localRepair = [&](int candidates = 128, int commits = 8) {
            // The installed paving, deck, ramps and native sockets already
            // own their cells. A grading guide may also cover bare ground
            // shared with a walking ramp; use that ground to join the fixed
            // ends. Keep the guide for the later island crossing survey.
            struct RestoreGuide {
                std::set<MapGenConnections::XY>& live;
                std::set<MapGenConnections::XY> saved;
                bool released;
                ~RestoreGuide() { if (released) live.swap(saved); }
            } guide{highwayTerrainReservation_,{},regionalLayoutDraft_ && !frozenHighwayPaving_.empty()};
            if (guide.released) guide.live.swap(guide.saved);
            return RepairTerrainConnections(candidates,commits,MapGenConnections::RepairScope::All,true);
        };
        const auto refine = [&](bool shore) { RefineConnectedTiles(shore,true,0,false,true); };
        RepairRampCliffCorners();
        RepairWaterfallCliffSides();
        // Resolve measured wet/dry conflicts before the general cliff solver
        // tries to connect ports across shore tiles it cannot move.
        const bool repairedCoast = RepairCoastalContacts() != 0;
        MapGenConnections::RepairResult direct;
        if (repairedCoast) direct = localRepair();
        repair.Mark("coast-before-cliffs");
        // Most exposed connections need only a small authored replacement.
        // Resolve those windows before running the general contour search.
        // A coastal edit may already have left a complete proof. Nothing
        // writes cells between these passes, so reuse that audit when clean.
        if (!repairedCoast || direct.after.HardErrors()) direct = localRepair(256,16);
        // On a crowded map the window pass can exhaust its candidate budget
        // while it is still closing joins. Continue from the proven edits
        // before paying for the general contour search over the map.
        for (int pass = 0; pass < 3 && direct.after.HardErrors()
            && direct.budgetExhausted && direct.accepted > 0; ++pass)
            direct = localRepair(256,16);
        repair.Mark("close-local-joints");
        const auto openCliffWindows = [&](const MapGenConnections::Audit& audit) {
            using CellState = std::array<int,7>;
            std::vector<CellState> states;
            int ends = 0;
            for (const auto& issue : audit.issues) {
                if (!issue.hard) continue;
                if (issue.code != "cliff_port" || ++ends > 6) return std::vector<CellState>{};
            }
            // A later pass can improve distant strip art without changing
            // any of these open ends. Keep the actual frame, grade and
            // occupancy around each end, with room for its native return.
            constexpr int reach = 26;
            const int side = size_.workSide;
            states.reserve(ends * (1 + (2*reach+1)*(2*reach+1)));
            for (const auto& issue : audit.issues) {
                if (!issue.hard) continue;
                states.push_back({issue.x,issue.y,issue.tile,issue.otherTile,issue.expected,issue.actual,0});
                for (int y = (std::max)(0,issue.y-reach); y <= (std::min)(side-1,issue.y+reach); ++y)
                for (int x = (std::max)(0,issue.x-reach); x <= (std::min)(side-1,issue.x+reach); ++x) {
                    const auto* cell = GetCellAt(x,y);
                    const size_t index = x+side*y;
                    if (cell) states.push_back({cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex,
                        cell->OverlayTypeIndex,static_cast<int>(cell->AltFlags),
                        index < decorativeTerrain_.size() ? decorativeTerrain_[index] & 8 : 0});
                    else states.push_back({-1,0,0,0,0,0,0});
                }
            }
            return states;
        };
        auto previousWindows = openCliffWindows(direct.after);
        if (direct.after.HardErrors()) refine(false);
        else RefineWaterCliffTiles();
        repair.Mark("cliff-refinement");
        RepairWaterfallCliffSides();
        repair.Mark("waterfall-side-repair");
        if (canDeferShore && canRestoreRamps && direct.after.HardErrors()) {
            // Prove the remaining dry seam before reshaping any coast. If
            // only ordinary ramp ends are still broken, the ramp checkpoint
            // will restore the old shoreline before it can use those edits.
            const auto dry = MapGenConnections::Check(CaptureTerrainConnections());
            if (onlyDryRampEnds(dry)) {
                auto tested = localRepair();
                if (!tested.accepted && onlyDryRampEnds(tested.after)) {
                    deferredShore = true;
                    repair.Mark("defer-shore-until-ramp-closure");
                    return tested;
                }
            }
        }
        refine(true);
        repair.Mark("shore-refinement");
        auto closure = localRepair();
        if (closure.after.Count("cliff_shore_clearance") && RepairCoastalContacts())
            closure = localRepair();
        repair.Mark("joint-repair");
        if (canRestoreRamps && !closure.accepted && closure.after.HardErrors()
            && std::all_of(closure.after.issues.begin(),closure.after.issues.end(),[&](const auto& issue) {
                return !issue.hard || (issue.code == "cliff_port" && nearRamp(issue));
            })) {
            // The general solver and local windows have already tried
            // these ramp ends. Undo the implicated ramp while its saved
            // height field is available, then prove the new contour.
            EnsureShoreBeach();
            repair.Mark("defer-ramp-ends-to-rollback");
            return closure;
        }
        // A replacement near a waterfall may expose a second dependent join.
        // Retry only unresolved layouts through the same transaction checker.
        const auto geometry = [&] {
            uint64_t hash = 14695981039346656037ULL;
            CellIterator cells;
            cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
            while (const auto* cell = cells.Next()) {
                const uint64_t image = cell->IsoTileTypeIndex | (uint64_t(cell->Height) << 16)
                    | (uint64_t(cell->Level) << 24) | (uint64_t(cell->SlopeIndex) << 32);
                hash = (hash ^ image) * 1099511628211ULL;
            }
            return hash;
        };
        bool beachCurrent = false;
        for (int retry = 0; retry < 2 && closure.after.HardErrors() > 0; ++retry) {
            auto windows = openCliffWindows(closure.after);
            if (!windows.empty() && windows == previousWindows) {
                DiagLog("REGION-JOINT unchanged cliff windows attempt=%d retry=%d hard=%d",
                    regionStageAttempt_,retry,closure.after.HardErrors());
                repair.Mark("unchanged-cliff-windows");
                break;
            }
            previousWindows = std::move(windows);
            const auto prior = geometry();
            refine(false);
            RepairWaterfallCliffSides();
            refine(true);
            EnsureShoreBeach();
            beachCurrent = true;
            if (geometry() == prior) {
                DiagLog("REGION-JOINT unchanged attempt=%d retry=%d hard=%d", regionStageAttempt_,retry,closure.after.HardErrors());
                repair.Mark("unchanged-joint-retry");
                break;
            }
            closure = localRepair(256,16);
            beachCurrent = closure.accepted == 0;
            repair.Mark("joint-retry");
        }
        // A failed window search publishes no terrain. Keep the beach just
        // painted by the retry, including its LAT edges.
        if (!beachCurrent) EnsureShoreBeach();
        repair.Mark("finish-beach");
        return closure;
    };
    auto closure=settle(true);
    timing.Mark("settle-joints");
    for(int attempt=0;canRestoreRamps && attempt<3 && closure.after.HardErrors()>0
        && !beforeCliffs_.empty() && !rampTransactions_.empty();++attempt) {
        // Rolling back a ramp can close its flanks. A remote height step or
        // a remote open end on the optional dry ridge will need a new dry
        // layout, so use the region checkpoint before rebuilding the ramps.
        const auto unrelated = std::find_if(closure.after.issues.begin(),closure.after.issues.end(),[&](const auto& issue) {
            if (!issue.hard) return false;
            const bool independentDryPort = issue.code == "cliff_port"
                && !IsPlateauWaterContactCell(issue.x,issue.y) && !IsReservedWaterfallApron(issue.x,issue.y);
            return (issue.code == "unpainted_height_edge" || independentDryPort) && !nearRamp(issue);
        });
        if (unrelated != closure.after.issues.end()) {
            DiagLog("RAMP-ROLLBACK skip remote %s at=%d,%d",unrelated->code.c_str(),unrelated->x,unrelated->y);
            break;
        }
        int chosen=-1,best=RampRepairReach;
        for(size_t i=0;i<rampTransactions_.size();++i)for(const auto& issue:closure.after.issues) {
            if(!issue.hard || issue.code!="cliff_port")continue;
            if (fixedHighwayRamp(rampTransactions_[i])) continue;
            for(const auto& cell:rampTransactions_[i].before) {
                const int distance=distanceToRamp(cell,issue);
                if(distance<=best && distance<=repairReach(issue)){best=distance;chosen=static_cast<int>(i);}
            }
        }
        if(chosen<0)break;
        const auto previousHard=closure.after.HardErrors();
        std::vector<uint8_t> removed(rampTransactions_.size(),0);removed[chosen]=1;
        std::set<std::pair<int,int>> touched;
        const auto include=[&](size_t i){for(const auto& old:rampTransactions_[i].before)touched.emplace(old.cell.MapCoords&0xffff,static_cast<uint32_t>(old.cell.MapCoords)>>16);};
        include(chosen);
        for(size_t i=chosen+1;i<rampTransactions_.size();++i) {
            for(const auto& old:rampTransactions_[i].before)if(touched.count({old.cell.MapCoords&0xffff,static_cast<int>(static_cast<uint32_t>(old.cell.MapCoords)>>16)})){removed[i]=1;break;}
            if(removed[i])include(i);
        }
        bool touchesHighway = false;
        for (size_t i=chosen; i<removed.size() && !touchesHighway; ++i)
            touchesHighway = removed[i] && fixedHighwayRamp(rampTransactions_[i]);
        if (touchesHighway) break;
        const auto& failed = rampTransactions_[chosen];
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        if (MapGenTiming::DetailEnabled()) {
            std::printf("RAMP-ROLLBACK-START region=%d trial=%d anchor=%d,%d hard=%d cells=%zu\n",
                regionStageAttempt_,attempt,failed.x,failed.y,previousHard,touched.size());
            for (const auto& issue : closure.after.issues) if (issue.hard)
                std::printf("RAMP-ROLLBACK-ISSUE code=%s at=%d,%d tile=%d other=%d expected=%d actual=%d\n",
                    issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile,issue.expected,issue.actual);
        }
        if (GetEnvironmentVariableA("RMG_CAPTURE_RAMP_ROLLBACK",nullptr,0)) {
            // Freeze the actual failed native art and its report before any
            // old terrain is restored. The final map no longer shows it.
            const auto prefix = L"ramp-rollback-r" + std::to_wstring(regionStageAttempt_)
                + L"-a" + std::to_wstring(attempt) + L"-";
            SaveContourStage(prefix);
            const auto base = outputDir_ + prefix + std::to_wstring(config_.mapRngSeed);
            std::ofstream report((base+L".audit.json").c_str());
            report << closure.after.Json();
            std::ofstream footprints((base+L".ramps.txt").c_str());
            for(size_t i=chosen;i<rampTransactions_.size();++i)if(removed[i]) {
                const auto& ramp = rampTransactions_[i];
                footprints << "ramp " << ramp.x << ' ' << ramp.y << ' ' << ramp.level << '\n';
                for (const auto& old : ramp.before) {
                    const auto& cell = old.cell;
                    footprints << (cell.MapCoords&0xffff) << ' ' << (static_cast<uint32_t>(cell.MapCoords)>>16) << ' '
                        << cell.IsoTileTypeIndex << ' ' << static_cast<int>(cell.Height) << ' '
                        << static_cast<int>(cell.Level) << ' ' << static_cast<int>(cell.SlopeIndex) << '\n';
                }
            }
        }
#endif
        for(const auto& old:beforeCliffs_) {
            const int x=old.cell.MapCoords&0xffff,y=static_cast<uint32_t>(old.cell.MapCoords)>>16;
            *GetCellAt(x,y)=old.cell;WorkAt(x,y)=old.work;
        }
        decorativeTerrain_=beforeCliffDecor_;
        for(int i=static_cast<int>(rampTransactions_.size())-1;i>=chosen;--i)if(removed[i])for(const auto& old:rampTransactions_[i].before) {
            const int x=old.cell.MapCoords&0xffff,y=static_cast<uint32_t>(old.cell.MapCoords)>>16;
            *GetCellAt(x,y)=old.cell;WorkAt(x,y)=old.work;
        }
        for(size_t i=0;i<rampTransactions_.size();++i)if(removed[i]) {
            const auto& transaction=rampTransactions_[i];
            placedRamps_.erase(std::remove_if(placedRamps_.begin(),placedRamps_.end(),[&](const PlacedRamp& p) {
                if (p.x==transaction.x && p.y==transaction.y && p.level==transaction.level) return true;
                return std::any_of(transaction.linked.begin(),transaction.linked.end(),[&](const PlacedRamp& peer) {
                    return p.x==peer.x && p.y==peer.y && p.level==peer.level;
                });
            }),placedRamps_.end());
        }
        DiagLog("RAMP-ROLLBACK anchor=(%d,%d) before=%d cells=%zu",failed.x,failed.y,closure.after.HardErrors(),touched.size());
        for(int i=static_cast<int>(rampTransactions_.size())-1;i>=chosen;--i)if(removed[i])rampTransactions_.erase(rampTransactions_.begin()+i);
        beforeCliffs_.clear();beforeCliffDecor_.clear();connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        plateauWaterContacts_ = unfusedContacts;
        plateauWaterContactsAssembled_ = false;
        PlaceCliffs(nullptr, /*mergeGaps=*/false);
        CorrectCliffTiles();RepairCliffPieces();ResolveTerrainSeams();FillGreenPlaceholders();
        if (!MaterializePlateauWaterContacts(&fusionReplay)) return false;
        deferredShore = false;
        closure=settle(false);
        if (closure.after.HardErrors()>=previousHard) {
            // Rebuilding every wall around another nearby ramp cannot be
            // justified by an undo that left at least as many hard faults.
            // Let the region retry use its fitted shoreline checkpoint.
            DiagLog("RAMP-ROLLBACK no progress hard=%d prior=%d",closure.after.HardErrors(),previousHard);
            break;
        }
    }
    // A linked slope can turn out to share a protected road grade. When
    // recovery declines it, keep the normal seam and shoreline pass.
    if (deferredShore) closure = settle(false);
    timing.Mark("ramp-rollback");
    const int remaining = closure.after.HardErrors();
    if (regionalLayoutDraft_ && !highwayTerrainReservation_.empty() && remaining > 0
        && remaining == closure.after.Count("cliff_port") + closure.after.Count("unpainted_height_edge")) {
        // The planned roadway and bridge deck are already native images.
        // Their tiles and overlays keep their own locks in the connection
        // snapshot. Let remaining wall ports use the provisional aprons
        // that protected the road site before those images were placed.
        const auto provisionalAprons = highwayTerrainReservation_.size();
        std::set<MapGenConnections::XY> savedAprons;
        savedAprons.swap(highwayTerrainReservation_);
        RefineConnectedTiles(false);
        const auto draft = CaptureTerrainConnections();
        closure.after = AuditTerrainConnections(draft,"finish-dry-ports");
        // Bridge planning uses these finished banks in FinishRegionalRoadNetwork.
        // Regional link validation runs after that planner installs the crossings.
        // The subsequent island connection survey still reads the planning
        // marks. Its ordinary handoff retires them from the live map.
        savedAprons.swap(highwayTerrainReservation_);
        if (MapGenTiming::DetailEnabled())
            std::printf("REGION-DRY-PORTS attempt=%d before=%d after=%d provisional-aprons=%zu\n",
                regionStageAttempt_,remaining,closure.after.HardErrors(),provisionalAprons);
        timing.Mark("finish-dry-ports");
    }
    if (regionalLayoutDraft_ && frozenTerrainReservations_ && !rampBoundaryLevels_.empty()
        && !frozenHighwayPaving_.empty() && closure.after.HardErrors()) {
        using namespace MapGenConnections;
        const auto coordinates = [](const MapCell& cell) -> XY {
            const auto packed = static_cast<uint32_t>(cell.MapCoords);
            return {packed&0xffff,packed>>16};
        };
        const auto withdrawWalkingRamp = [&](const RampTransaction& ramp, int datum) {
            const auto reject = [&](const char* reason) {
                if (MapGenTiming::DetailEnabled())
                    std::printf("RAMP-WITHDRAW-REJECT at=%d,%d datum=%d reason=%s\n",ramp.x,ramp.y,datum,reason);
                return false;
            };
            auto original = CaptureTerrainConnections();
            std::map<XY,const RampCellBackup*> journal;
            for (const auto& saved : ramp.before)
                journal.try_emplace(coordinates(saved.cell),&saved);
            if (journal.empty()) return false;

            auto reservations = std::make_shared<TerrainReservations>(*frozenTerrainReservations_);
            std::set<XY> withdrawnFrames, wallFrames;
            for (const auto& [at,saved] : journal) {
                const auto& cell = original.cells.at(at);
                if (cell.overlay >= 0 || original.roadShapes.count(cell.tile)
                    || reservations->elevatedDeckFloor.count(at) || protectedLandRouteCells_.count(at)
                    || std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),at)
                    || IsStartTerrainReserved(at.first,at.second) || IsPendingPlateauWaterFootprint(at.first,at.second)
                    || IsReservedWaterfallApron(at.first,at.second)) return reject("protected-terrain");
                if (const auto other = CliffOwnerAt(original,at); other && original.shapes.at(other->tile).kind == Kind::Ramp) {
                    for (const auto& part : original.shapes.at(other->tile).frames)
                        if (!journal.count({other->x+part.x,other->y+part.y})) return reject("other-ramp");
                } else if (original.shapes.count(cell.tile) && original.shapes.at(cell.tile).kind != Kind::Cliff)
                    return reject("other-native-image");
                if (IsRampArtCell(GetCellAt(at.first,at.second)) && !IsRampArtCell(&saved->cell))
                    withdrawnFrames.insert(at);
            }
            if (withdrawnFrames.empty()) return reject("no-walking-ramp");
            for (const auto at : withdrawnFrames) reservations->frames.erase(at);
            for (auto binding = reservations->sockets.begin(); binding != reservations->sockets.end();) {
                auto& ports = binding->second;
                ports.erase(std::remove_if(ports.begin(),ports.end(),[&](const auto& owner) {
                    return withdrawnFrames.count({owner.second.x,owner.second.y}) != 0;
                }),ports.end());
                if (ports.empty()) binding = reservations->sockets.erase(binding);
                else ++binding;
            }
            reservations->rampApproach.clear();
            for (const auto& issue : closure.after.issues) {
                if (!issue.hard || issue.code != "cliff_port" || issue.piece < 0) continue;
                const auto& part = closure.after.pieces[issue.piece];
                if (part.complete && original.shapes.at(part.tile).kind == Kind::Ramp
                    && std::none_of(original.shapes.at(part.tile).frames.begin(),original.shapes.at(part.tile).frames.end(),
                        [&](const Frame& f) { return withdrawnFrames.count({part.x+f.x,part.y+f.y}); }))
                    ReserveRampApproach(*reservations,original,part);
            }

            // Reopen only complete ordinary images next to the removed grade.
            // Their flat ground comes from the height plan underneath the art.
            std::set<std::tuple<int,int,int>> walls;
            for (const auto& [at,saved] : journal) for (int dy=-1; dy<=1; ++dy) for (int dx=-1; dx<=1; ++dx) {
                const auto owner = CliffOwnerAt(original,{at.first+dx,at.second+dy});
                if (!owner || !owner->complete || owner->datum != datum) continue;
                const auto& shape = original.shapes.at(owner->tile);
                if (shape.kind != Kind::Cliff || !walls.emplace(owner->x,owner->y,owner->tile).second) continue;
                for (const auto& frame : shape.frames) {
                    const XY footprint{owner->x+frame.x,owner->y+frame.y};
                    if (!original.cells.count(footprint)) continue;
                    if (reservations->FixedFrame(footprint) || original.cells.at(footprint).overlay >= 0)
                        return reject("locked-adjoining-wall");
                    wallFrames.insert(footprint);
                }
            }
            for (const auto& [at,saved] : journal) if (reservations->FixedFrame(at)
                || (original.shapes.count(original.cells.at(at).tile) && !withdrawnFrames.count(at) && !wallFrames.count(at)))
                return reject("locked-ramp-journal");

            int left=journal.begin()->first.first, right=left, top=journal.begin()->first.second, bottom=top;
            const auto bound = [&](XY at) {
                left=(std::min)(left,at.first); right=(std::max)(right,at.first);
                top=(std::min)(top,at.second); bottom=(std::max)(bottom,at.second);
            };
            for (const auto& [at,saved] : journal) bound(at);
            for (const auto at : wallFrames) bound(at);
            constexpr int Halo = 5;
            std::vector<RampCellBackup> backup;
            for (int y=top-Halo; y<=bottom+Halo; ++y) for (int x=left-Halo; x<=right+Halo; ++x)
                if (const auto* cell = GetCellAt(x,y)) backup.push_back({*cell,WorkAt(x,y)});
            const auto previousReservations = frozenTerrainReservations_;
            const auto rng = rng_;
            const auto stampCount = cliffStamps_.size();
            const auto pieceFailures = cliffPieceFail_, fallbacks = cliffFallbackUsed_;
            const auto previousType = currentBuildingType_;
            const auto preview = foundationPreview_;
            frozenTerrainReservations_ = reservations;
            std::set<XY> guide;
            guide.swap(highwayTerrainReservation_);
            std::vector<MapCell*> window;
            for (const auto at : wallFrames) {
                auto* cell = GetCellAt(at.first,at.second);
                const auto index=at.first+size_.workSide*at.second;
                const int grade=rampBoundaryLevels_[index];
                cell->IsoTileTypeIndex=0;
                cell->Height=cell->SlopeIndex=0;
                if (grade==datum || grade==datum+4) cell->Level=static_cast<uint8_t>(grade);
            }
            for (const auto& [at,saved] : journal) {
                *GetCellAt(at.first,at.second)=saved->cell;
                WorkAt(at.first,at.second)=saved->work;
            }
            for (const auto& saved : backup) {
                const auto at = coordinates(saved.cell);
                auto* cell = GetCellAt(at.first,at.second);
                if (at.first < left-1 || at.first > right+1 || at.second < top-1 || at.second > bottom+1
                    || IsFixedTerrainCell(at.first,at.second) || cell->SlopeIndex || !IsPlaceholderTile(cell)
                    || IsStartTerrainReserved(at.first,at.second)) continue;
                WorkAt(at.first,at.second).Byte(74)=1;
                window.push_back(cell);
            }
            RepairCliffHeightfield(&window);
            CaptureCliffGround();
            std::stable_sort(window.begin(),window.end(),[&](const auto* a,const auto* b) {
                return CliffGroundLevel(a) > CliffGroundLevel(b);
            });
            // Avoid CliffPass's recursive grade expansion outside the patch.
            for (auto* cell : window)
                if (!cell->SlopeIndex && IsPlaceholderTile(cell) && CliffMask(cell)) PlaceCliffPiece(cell,-1);
            cliffGroundLevels_.clear();
            auto draft = CaptureTerrainCatalogue();
            draft.terrainReservations = reservations;
            TerrainCells::Entries cropped;
            for (const auto& saved : backup) {
                const auto at = coordinates(saved.cell);
                const auto* cell = GetCellAt(at.first,at.second);
                auto prior = original.cells.at(at);
                if (withdrawnFrames.count(at) || journal.count(at) || wallFrames.count(at)) {
                    prior.locked = reservations->FixedFrame(at) || reservations->sockets.count(at);
                    prior.reservedTerrainPort = prior.locked && !reservations->FixedFrame(at);
                    original.cells.at(at).locked = prior.locked;
                    original.cells.at(at).reservedTerrainPort = prior.reservedTerrainPort;
                }
                prior.tile = cell->IsoTileTypeIndex;
                prior.sub = cell->Height;
                prior.level = cell->Level;
                prior.ramp = cell->SlopeIndex;
                prior.sand = IsGreenGroundTile(cell);
                cropped.emplace_back(at,prior);
                *GetCellAt(at.first,at.second)=saved.cell;
                WorkAt(at.first,at.second)=saved.work;
            }
            draft.cells.Assign(std::move(cropped));
            rng_=rng;
            cliffStamps_.resize(stampCount);
            cliffPieceFail_=pieceFailures;
            cliffFallbackUsed_=fallbacks;
            currentBuildingType_=previousType;
            foundationPreview_=preview;
            guide.swap(highwayTerrainReservation_);
            original.terrainReservations = reservations;
            RepairRegionWindows(draft,128,8,RepairScope::Cliffs);
            auto combined = original;
            for (const auto& [at,cell] : draft.cells) combined.cells.at(at) = cell;
            auto proof = Check(combined);
            if (MapGenTiming::DetailEnabled()) {
                std::printf("RAMP-WITHDRAW-PROOF at=%d,%d hard=%d->%d\n",ramp.x,ramp.y,
                    closure.after.HardErrors(),proof.HardErrors());
                for (const auto& issue : proof.issues)
                    if (issue.hard && issue.x >= left-Halo && issue.x <= right+Halo
                        && issue.y >= top-Halo && issue.y <= bottom+Halo)
                        std::printf("RAMP-WITHDRAW-ISSUE at=%d,%d code=%s\n",issue.x,issue.y,issue.code.c_str());
            }
            if (proof.HardErrors() >= closure.after.HardErrors()
                || !PreservesHardConstraints(original,combined,closure.after,proof) || !PreservesLandAccess(original,combined)
                || !WaterLandformsIntact(combined) || !ApplyTerrainConnectionChanges(draft)) {
                frozenTerrainReservations_ = previousReservations;
                return reject("native-proof");
            }
            closure.after = std::move(proof);
            placedRamps_.erase(std::remove_if(placedRamps_.begin(),placedRamps_.end(),[&](const PlacedRamp& p) {
                return (p.x==ramp.x && p.y==ramp.y && p.level==ramp.level)
                    || std::any_of(ramp.linked.begin(),ramp.linked.end(),[&](const PlacedRamp& peer) {
                        return p.x==peer.x && p.y==peer.y && p.level==peer.level;
                    });
            }),placedRamps_.end());
            if (MapGenTiming::DetailEnabled())
                std::printf("RAMP-WITHDRAW at=%d,%d datum=%d remaining=%d\n",ramp.x,ramp.y,datum,closure.after.HardErrors());
            return true;
        };
        bool withdrawn = false;
        for (const auto& issue : closure.after.issues) {
            if (!issue.hard || issue.code != "cliff_port" || issue.piece < 0 || !IsBigRampPiece(GetCellAt(issue.x,issue.y))) continue;
            const XY at{issue.x,issue.y};
            if (std::none_of(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),[&](XY road) {
                const auto* cell = GetCellAt(road.first,road.second);
                return std::abs(at.first-road.first)+std::abs(at.second-road.second) <= 10 && cell->SlopeIndex;
            })) continue;
            const auto ramp = std::find_if(rampTransactions_.begin(),rampTransactions_.end(),[&](const RampTransaction& entry) {
                return std::any_of(entry.before.begin(),entry.before.end(),[&](const RampCellBackup& saved) {
                    return coordinates(saved.cell)==at;
                });
            });
            if (ramp != rampTransactions_.end() && withdrawWalkingRamp(*ramp,closure.after.pieces[issue.piece].datum)) {
                rampTransactions_.erase(ramp);
                withdrawn = true;
                break;
            }
        }
        if (withdrawn) timing.Mark("withdraw-blocked-walking-ramp");
    }
    if (!closure.after.HardErrors()) {
        const auto cliffCatalogue = CaptureTerrainCatalogue();
        for (const auto& transaction : rampTransactions_) {
            protectedLandRouteCells_.insert(transaction.landings.begin(),transaction.landings.end());
            for (const auto at : transaction.bankCells) {
                const auto* cell = GetCellAt(at.first,at.second);
                if (!cell) continue;
                const auto shape = cliffCatalogue.shapes.find(cell->IsoTileTypeIndex);
                // The bare bank supplied provisional surface evidence. A
                // framed wall is impassable and is no longer part of that
                // route. Locking it here would also prohibit an otherwise
                // legal turn in the final cliff line.
                if (shape == cliffCatalogue.shapes.end() || !MapGenConnections::IsCliffFace(shape->second.kind))
                    protectedLandRouteCells_.insert(at);
            }
        }
    }
    rampTransactions_.clear();beforeCliffs_.clear();beforeCliffDecor_.clear();
    // Reject a broken port while region planning can still choose a different
    // layout. Spawns, roads and relief would otherwise occupy the repair area.
    if (closure.after.HardErrors()) {
        const auto first = std::find_if(closure.after.issues.begin(), closure.after.issues.end(),
            [](const MapGenConnections::Issue& issue) { return issue.hard; });
        DiagLog("REGION-LAYOUT rejected attempt=%d hard=%d code=%s xy=%d,%d",
            regionStageAttempt_, closure.after.HardErrors(), first->code.c_str(), first->x, first->y);
#if RMG_DEV
        for (const auto& issue : closure.after.issues) {
            if (!issue.hard || (issue.code != "unpainted_height_edge" && issue.code != "cliff_port")) continue;
            for (const auto at : {MapGenConnections::XY{issue.x,issue.y},{issue.x+1,issue.y},{issue.x,issue.y+1}}) {
                const auto* cell = GetCellAt(at.first,at.second);
                if (!cell || beforeRegions_.cells.size() != static_cast<size_t>(cellCount_)) continue;
                const auto& old = beforeRegions_.cells[cell-cellPool_];
                DiagLog("REGION-LAYOUT seam xy=%d,%d tile=%d@%d prior=%d@%d start=%d road=%d bank=%d passage=%d",
                    at.first,at.second,cell->IsoTileTypeIndex,cell->Level,old.IsoTileTypeIndex,old.Level,
                    IsStartTerrainReserved(at.first,at.second),int(highwayTerrainReservation_.count(at)),
                    IsPlateauWaterContactCell(at.first,at.second),int(islandBridgeReservations_.count(at)));
            }
        }
#endif
        if (rejected) *rejected = std::move(closure.after);
        return false;
    }
    return !plateauWaterContactsAssembled_ || WaterLandformsIntact(CaptureTerrainConnections());
}
