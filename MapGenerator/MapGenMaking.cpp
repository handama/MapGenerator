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
    checkpoint.rng = rng_;
    checkpoint.globalRng = globalRng_;
    checkpoint.base = baseLevel_;
    checkpoint.waterfallChain = riverFallWitness_;
    checkpoint.cliffFailures = cliffPieceFail_;
    checkpoint.cliffFallbacks = cliffFallbackUsed_;
    checkpoint.seamFixes = seamFixes_;
}

void RandomMapGenerator::RestoreRegionHeightField(const RegionStageCheckpoint& checkpoint)
{
    std::copy(checkpoint.cells.begin(),checkpoint.cells.end(),cellPool_);
    std::copy(checkpoint.work.begin(),checkpoint.work.end(),workCells_);
    decorativeTerrain_ = checkpoint.decoration;
    plateauPondWater_ = checkpoint.plateauPondWater;
    shoreStyleCells_ = checkpoint.shoreStyle;
    rng_ = checkpoint.rng;
    globalRng_ = checkpoint.globalRng;
    baseLevel_ = checkpoint.base;
    riverFallWitness_ = checkpoint.waterfallChain;
    cliffPieceFail_ = checkpoint.cliffFailures;
    cliffFallbackUsed_ = checkpoint.cliffFallbacks;
    seamFixes_ = checkpoint.seamFixes;
    beforeCliffs_.clear();
    beforeCliffDecor_.clear();
    cliffStamps_.clear();
    cliffGroundLevels_.clear();
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
}

void RandomMapGenerator::RestoreRegionStageCheckpoint()
{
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
    checkpoint.landRoutes = protectedLandRouteCells_;
    checkpoint.highwayReservation = highwayTerrainReservation_;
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
    protectedLandRouteCells_ = checkpoint.landRoutes;
    highwayTerrainReservation_ = checkpoint.highwayReservation;
}

#if RMG_DEV || defined(RMG_RELEASE_TIMING)
void RandomMapGenerator::SaveContourStage(const std::wstring& prefix) const
{
    const auto path = outputDir_ + prefix + std::to_wstring(config_.mapRngSeed) + L".state";
    std::ofstream output(path.c_str());
    output << size_.mapWidth << ' ' << size_.mapHeight << ' ' << baseLevel_ << '\n';
    for (const auto& [at, cell] : CaptureTerrainConnections().cells) {
        const size_t mark = at.first + size_.workSide * at.second;
        const int decoration = mark < decorativeTerrain_.size() ? decorativeTerrain_[mark] : 0;
        output << at.first << ' ' << at.second << ' ' << cell.tile << ' ' << cell.sub << ' '
            << cell.level << ' ' << cell.ramp << ' ' << cell.locked << ' ' << decoration << ' '
            << cell.overlay << ' ' << cell.overlayData << '\n';
    }
}
#endif

bool RandomMapGenerator::MakeRegions(bool allowSmallerStartingAreas,MapGenConnections::Issue* earlyIssue)
{
#if RMG_DEV
    const auto capture = [&](const char* flag, const wchar_t* stage) {
        if (GetEnvironmentVariableA(flag, nullptr, 0)) SaveContourStage(stage);
    };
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
#if RMG_DEV
    capture("RMG_CAPTURE_RELIEF_STAGES", L"primary-island-relief-");
#endif
    timing.Mark("primary-island-relief");
    // Survey a through route while both banks have room for native grades.
    // Island relief and existing reservations still constrain the survey.
    const bool wetThrough = (PrefersIslandHighwaySplit() || (broadLake_ && NeedsHighwayCliffCrossing()))
        && elevatedHighwayGuides_.empty()
        && PlaceWetHighwayWithBanks();
    if (islandRelief || wetThrough) InitRegions();
    timing.Mark("wet-through-route");
    // Flat starting areas share the initial grade. Ordinary cliffs and
    // later hills check this reservation before stamping any native image.
    CreateStartingPoints(nullptr, allowSmallerStartingAreas);
    timing.Mark("starting-areas");
    if (startingAreas_.size() != static_cast<size_t>(config_.playerCount)) return false;
    PlanIslandConnections();
    timing.Mark("plan-island-connections");
    if (islandRelief && config_.highwayDensity > 50 && elevatedHighwayGuides_.empty()) {
        // Reserve the opposite bank using the same native fit as the
        // later highway pass. Paving here would expose the ramp images to
        // the ordinary wall fitter and its height-field repairs.
        PlanWaterBridgeBanks(false, BridgeBankMode::ReserveHighway);
    }
    timing.Mark("reserve-island-elevated-bank");
    bool plannedBend = false;
    MapGenConnections::Audit rejected;
    regionRepairMemo_ = MapGenConnections::MakeRegionRepairMemo();
    RegionRampCheckpoint rampCheckpoint;
    const bool canRefitRamps = !config_.editorSelection[0] && !beforeRegions_.cells.empty();
    bool assembled = AssembleRegionTerrain(rejected,true,&plannedBend,false,canRefitRamps ? &rampCheckpoint : nullptr);
    const bool firstReliefBuilt = assembled;
    timing.Mark("first-layout");
    if (!assembled && !beforeRegions_.cells.empty()) {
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
        // Short excesses can still close beside their final coast. Reopen
        // the native grade when it supplies a substantially longer span.
        if (!unresolvedWings(SevereRun).empty()) {
            MapGenTiming::Steps directionTiming("ramp-direction-recovery");
            ShapeCliffRampDirections(true);
            rejectedRampWings_ = unresolvedWings(SevereRun);
            directionTiming.Mark("refit-treads");
            if (assembled && rampCheckpoint.rebuiltRampJoints && !rejectedRampWings_.empty()) {
                // The current apertures already passed a native rebuild.
                // Fit their attached cliffs before considering another
                // region assembly. Keep those proven ramp treads fixed.
                RefineCliffContours(CliffContourPass::RampDirection);
                rejectedRampWings_ = unresolvedWings(SevereRun);
                directionTiming.Mark("refit-rebuilt-ramp-walls");
            }
            if (!rejectedRampWings_.empty()) {
                RegionRampCheckpoint originalApertures;
                bool retainedOpenings = false;
                if (assembled) {
                    // These ramp treads and waterside joints are already
                    // legal. Give their neighbouring walls the complete
                    // direction fit while this terrain is still in place.
                    RefineCliffContours(CliffContourPass::CliffDirection);
                    retainedOpenings = unresolvedWings(HardRun).empty();
                    if (!retainedOpenings) CaptureRegionRampCheckpoint(originalApertures);
                    directionTiming.Mark("refit-original-walls");
                }
                if (!retainedOpenings) {
                    // The alternative starts from the proved height field.
                    // Keep the first wall fit available if a different
                    // aperture also leaves an unresolved direction run.
                    assembled = AssembleRegionTerrain(rejected,true,nullptr,false,&rampCheckpoint);
                    directionTiming.Mark("assemble-alternative");
                    rejectedRampWings_.clear();
                    if (assembled && !unresolvedWings(HardRun).empty()) {
                        ShapeCliffRampDirections(true);
                        RefineCliffContours(CliffContourPass::CliffDirection);
                    }
                    directionTiming.Mark("finish-alternative-walls");
                    if (!assembled || !unresolvedWings(HardRun).empty()) {
                        if (!originalApertures.heightField.cells.empty()) {
                            RestoreRegionRampCheckpoint(originalApertures);
                            assembled = true;
                        } else {
                            assembled = AssembleRegionTerrain(rejected,true,nullptr,false,&rampCheckpoint);
                            if (assembled) {
                                ShapeCliffRampDirections(true);
                                RefineCliffContours(CliffContourPass::CliffDirection);
                            }
                        }
                        directionTiming.Mark("restore-best-opening");
                    }
                }
                rejectedRampWings_.clear();
            }
            timing.Mark("plan-ramp-contour-retry");
        }
    }
    rampCheckpoint = {};
    beforeRegions_ = {};
    regionRepairMemo_.reset();
    if (!assembled && rejected.issues.empty()) rejected = MapGenConnections::Check(CaptureTerrainConnections());
    if (!assembled && rejected.Count("unpainted_height_edge")) {
        // The regional seam solver already tried this heightfield. Surface,
        // roads and decoration depend on a complete wall around its ledges.
        // Return the failed draft for recovery before those edits start.
        DiagLog("REGION-PLAN rejected unresolved dry height edges");
        return false;
    }
    {
        // The region walls and their ramp mouths are already proven.
        // Place short, known cliff variants while there is still room
        // around them, before the road and decoration reservations.
#if RMG_DEV
        capture("RMG_CAPTURE_NATIVE_BASE",L"region-walls-");
#endif
        PlaceWaterCliffs(true);
        if(!CheckPlannedContours("water-cliffs-and-islands").code.empty()) return false;
        timing.Mark("sea-islands");
        EnsureShoreBeach();
        // Initial shores and newly placed islands have fitted outlines.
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
        // Survey the new shelves before detailed contour fitting reserves
        // their shoulders. Subsequent work sees the completed basin rim.
        if (assembled) PlacePlateauBasins();
        timing.Mark("plateau-basins");
        // A wet extension can supply the second arm of an inland cliff as
        // well as of an island. Survey once, after both arms and their ramp
        // mouths exist and before highways reserve either shoulder.
        if (assembled) {
            ShapeCliffRampDirections(true);
            RefineCliffContours(CliffContourPass::BeforeRoads);
        }
        timing.Mark("plan-cliff-contour-art");
#if RMG_DEV
        capture("RMG_CAPTURE_NATIVE_BASE",L"before-shore-fit-");
#endif
        if (assembled && (waterAmount_ > 0 || UsesIslandWaterLayout(config_.landType)))
            RefineConnectedTiles(true, false, 0, true, true, ShoreStyleSearch::NativeExamples);
        // A shoreline joint can also move the low side of a wet cliff.
        // Check its contour after laying that joint and before paving.
        if (assembled) RefineCliffContours(CliffContourPass::CliffDirection);
        timing.Mark("plan-shore-contour-art");
        if (earlyIssue && assembled && !config_.editorSelection[0]) {
            using namespace MapGenConnections;
            const auto planned = CaptureTerrainConnections();
            const auto lines = CliffDirectionRuns(planned,SurveyCliffContourImages(planned));
            const auto blockedRamp = std::find_if(lines.begin(),lines.end(),[&](const NativeDirectionRun& run) {
                return std::any_of(run.steps.begin(),run.steps.end(),[&](const NativeDirectionStep& step) {
                    return planned.shapes.at(step.piece.tile).kind == Kind::Ramp;
                });
            });
            if (blockedRamp != lines.end()) {
                // Native ramp and shoulder fitting has exhausted this
                // layout. Roads would lock these cells while attempting
                // to use them. Send the same hard contour issue to the
                // recovery planner before doing any of that work.
                const auto& run = *blockedRamp;
                const auto& part = run.steps[run.steps.size()/2].piece;
                *earlyIssue = {"cliff_direction_length",part.x,part.y,part.tile,-1,
                    static_cast<int>(MapGenPathStyle::NativeCliffDirectionLimit),
                    static_cast<int>(std::ceil(run.length-1e-8)),-1,true,run.length};
                return false;
            }
        }
        DiagLog("CONTOUR-PLAN phase=before-highways patches=%zu",earlyContourPatches_.size());
        // Native shore fitting has established the shaped channel. Keep its
        // interior water through later bank repairs and surface decoration.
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
#if RMG_DEV
        capture("RMG_CAPTURE_HIGHWAY_BASE", L"before-highways-");
#endif
        // Resolve the native shore and cliff shoulders before fitting a
        // bridgehead. Build the highway approaches in the same transaction,
        // ahead of the wooden crossings and their detour measurements.
        int gradedExits = 0;
        if (!UsesIslandWaterLayout(config_.landType))
            for (const auto& guide : highwayGuides_) gradedExits += guide.openFirst + guide.openLast;
        // A reservation can supply the through route on easy terrain. A
        // cliff crossing gets the full native search before optional roads.
        const bool useReservedNetwork = gradedExits >= 2 && GetWaterAmount() > 0 && !NeedsHighwayCliffCrossing();
        const bool throughHighway = !UsesIslandWaterLayout(config_.landType) && config_.highwayDensity > 50;
        bool preferredHighway = !elevatedHighwayGuides_.empty();
        if (!preferredHighway && throughHighway && gradedExits >= 2 && NeedsHighwayCliffCrossing()) {
            // Relief planning may already provide a continuous grade
            // across the highlands, including both actual exits. Reuse it
            // only if it satisfies the same balanced crossing proof.
            preferredHighway = PlaceHighways(true);
        }
        if (!preferredHighway && config_.highwayDensity) {
            // The planning methods publish terrain only on success. A
            // failed through route and its interior fallback can reuse
            // the same native cuts on the same input.
            const auto highwayTerrain = CaptureTerrainConnections();
            HighwayOpeningFits openingFits;
            preferredHighway = PlaceCentralHighway(highwayTerrain,openingFits,throughHighway)
                || (!useReservedNetwork && PlacePreferredElevatedHighway(nullptr,nullptr,nullptr,gradedExits >= 2,
                    &highwayTerrain,&openingFits))
                || (throughHighway && PlaceCentralHighway(highwayTerrain,openingFits,false));
        }
#if RMG_DEV
        if (preferredHighway) capture("RMG_CAPTURE_HIGHWAY_BASE", L"after-highway-plan-");
#endif
        timing.Mark("preferred-elevated-highway");
        MapGenTiming::Steps highwayTiming("highway-layout",regionStageAttempt_);
        const bool islandLayout = UsesIslandWaterLayout(config_.landType);
        const bool candidatesForBanks = islandLayout ? !primaryIslandRelief_.empty()
            : GetWaterAmount() < 70 && !riverCourses_.empty();
        if (!preferredHighway && islandLayout && candidatesForBanks
            && config_.highwayDensity > 50 && !config_.editorSelection[0])
            PlanWaterBridgeBanks(false, BridgeBankMode::Highway);
        highwayTiming.Mark("reserve-bridge-banks");
        PlaceHighways();
        if(!CheckPlannedContours("place-highways").code.empty()) return false;
        highwayTiming.Mark("place-corridors");
        highwayTerrainReservation_.clear();
        protectPavedHighwayShoulders_ = false;
        JoinHighwayApproaches();
        highwayTiming.Mark("join-approaches");
        timing.Mark("highways");
        const bool noHighway = config_.highwayDensity <= 0 || pavedRoadsIndex_ < 0 || pavedRoadEndsIndex_ < 0;
        // Real opposing cliffs get first use. If they leave no useful river
        // crossing, the wooden bridge can still fit its own bank pair.
        const bool fitWoodBanks = noHighway && candidatesForBanks;
        // A required elevated link reserves its native heads before
        // optional bridges. Leave other high crossings ahead of low spans.
        PlaceRequiredIslandBridges(true);
        PlaceHighWoodBridges(false, fitWoodBanks);
        timing.Mark("high-bridges");
        PlaceRequiredIslandBridges();
        timing.Mark("required-island-crossings");
        PlaceLowBridges();
        if(!CheckPlannedContours("place-bridges").code.empty()) return false;
        timing.Mark("low-bridges");
        // Complete the road network against the actual walkable topology
        // with all required and optional crossings in place. In particular,
        // two island roads may now share a bridge that can carry their paving.
        ExtendHighwayEnds();
        if(!CheckPlannedContours("join-and-extend-highways").code.empty()) return false;
        timing.Mark("complete-highway-network");
        if (islandLayout) {
            DemoteIsolatedIslandHighways();
            PlaceDecorativeHighwayBridges();
            if (!CheckPlannedContours("island-highway-connections").code.empty()) return false;
            timing.Mark("island-highway-connections");
        }
        // A new bridge approach can turn the old end of its trunk into a
        // short branch. Review the graph once all approaches are committed.
        PruneShortHighways();
        timing.Mark("trim-highway-branches");
        if (!scenicHighwayDecks_.empty()) {
            // The native broken frame is only valid while the water past
            // it stays open. Reserve the proved three-lane gap before
            // decorative islands or the final shoreline can fill it.
            const auto bridges = CaptureTerrainConnections();
            const int side = size_.workSide;
            islandSeaLanes_.resize(GetWorkCellCount());
            for (const auto end : bridges.scenicHighwayDecks) {
                const auto terminal = ScenicBridgeEndAt(bridges,end);
                if (!terminal) continue;
                const bool alongX = terminal->alongX;
                const int direction = terminal->outward;
                for (int step = 1; ; ++step) {
                    const std::pair<int,int> row{end.first+direction*step*alongX,end.second+direction*step*!alongX};
                    if (!bridges.cells.count(row) || !OpenScenicBridgeWater(bridges,row,alongX,terminal->datum)) break;
                    for (int lane = -1; lane <= 1; ++lane) {
                        const std::pair<int,int> at{row.first+lane*!alongX,row.second+lane*alongX};
                        if (bridges.cells.count(at)) islandSeaLanes_[at.first+at.second*side] = 1;
                    }
                }
            }
        }
        if (UsesIslandWaterLayout(config_.landType)) PlaceNativeIslands(DecorativeLandformQuota(), false, true);
        else if (!lakeSourceCodes_.empty())
            PlaceNativeIslands(DecorativeLandformQuota(), false, true, NativeIslandPass::LargeLake);
        timing.Mark("shore-islands");
        if(!CheckPlannedContours("shore-islands").code.empty()) return false;
        // The terrain and bridge kits are now structurally fitted. Finish
        // native cliff variation after the remaining roads and relief have
        // chosen their footprints and left their final contour edits.
    }
    return true;
}

bool RandomMapGenerator::AssembleRegionTerrain(MapGenConnections::Audit& rejected, bool allowBentBanks,
    bool* plannedBend, bool reuseWaterContacts, RegionRampCheckpoint* rampCheckpoint)
{
    rejected = {};
    MapGenTiming::Steps timing("region-layout",regionStageAttempt_,true);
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
    if (globalOptions_.cliffDensity != 0)
    {
        if (refitsRamps) {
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
            timing.Mark("smooth-height-field");
            if (rampCheckpoint) CaptureRegionRampCheckpoint(*rampCheckpoint);
        }
        ReseedRegions();                            // 0x598d67  sub_58EF10
        timing.Mark("reseed-regions");
        profile("region-layout");

        // After carving the initial ramps, add crossings between plateaux
        // still separated by cliffs. This runs before spawn placement, so
        // inter-region access must be established explicitly here.
        ConnectRegions();
        timing.Mark("connect-regions");

        FixCliffLevels();                           // 0x598d6e  sub_5A19E0
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture(L"relief-after-cliff-levels");
#endif
        PlaceRiverbankRamps();

        // ConnectRegions handles connected areas of at least 200 cells, and
        // the ramp quota can leave small plateaux uncovered. FixCliffLevels
        // can also move edges under masks 131, 56 and 224, closing an exit.
        // Check after the final height adjustment and before placing cliffs.
        // A flat placeholder beside a cardinal neighbour four levels higher
        // will become a wall cell. Treat it as blocked while the ramp
        // corridors can still be carved without replacing native art.
        EnsurePlateauReachability();
        PlaceLongCliffRoutes();
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture(L"relief-before-cliff-art");
#endif
        timing.Mark("ramp-fit");
        profile("ramps");

        // SmoothCliffShape varies the contour in the height field.
        // RoughenCliffEdges raises low cells to add convex corners and has
        // been disabled here because the extra corners form repeated runs.
        // RoughenCliffEdges();

        PlaceCliffs();                              // 0x598d7b  sub_578E60
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        capture(L"relief-native-cliff-stamp");
#endif
        CorrectCliffTiles();                        // 0x598d82  sub_5A17F0
        RepairCliffPieces();                        // port-only swallowed-piece repair

        // Resolve seams after repairing cliff pieces. Retire incomplete
        // images as a whole and fill exposed cells with green ground before
        // FillGreenPlaceholders extends that ground to adjacent placeholders.
        ResolveTerrainSeams();
        timing.Mark("cliff-images-and-seams");
        profile("cliff-images");
    }

    // ---- 0x598e1a: runs for every land type ------------------------------
    FillGreenPlaceholders();                        // sub_59B740
    timing.Mark("ground-fill");
    const bool completed = FinalizeRegionConnections(true,&rejected,
        rampCheckpoint && !refitsRamps ? &rampCheckpoint->rebuiltRampJoints : nullptr);
    timing.Mark("close-native-joints");
    profile("native-joins");
    return completed;
}

bool RandomMapGenerator::FinalizeRegionConnections(bool allowRampRollback, MapGenConnections::Audit* rejected,
    bool* rebuiltRampJoints)
{
    MapGenTiming::Steps timing("native-joints", regionStageAttempt_);
    // The cliff rollback restores the terrain from before the water contacts
    // were joined to ordinary walls. Replay the contact plans from that same
    // point, before fusion changes their wall witnesses.
    const bool canRestoreRamps = allowRampRollback && !beforeCliffs_.empty() && !rampTransactions_.empty();
    const auto unfusedContacts = canRestoreRamps ? plateauWaterContacts_ : std::vector<PlateauWaterContact>{};
    PlateauFusionReplay fusionReplay;
    // Complete the reserved height/shore joint before global shore refinement.
    const bool materialized = MaterializePlateauWaterContacts(canRestoreRamps ? &fusionReplay : nullptr);
    timing.Mark("materialize-water-contacts");
    if (!materialized) return false;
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
    const auto settle = [&]() {
        MapGenTiming::Steps repair("settle-joints", regionStageAttempt_);
        const auto localRepair = [&](int candidates = 128, int commits = 8) {
            return RepairTerrainConnections(candidates,commits,MapGenConnections::RepairScope::All,true);
        };
        const auto refine = [&](bool shore) { RefineConnectedTiles(shore,true,0,false,true); };
        RepairRampCliffCorners();
        RepairWaterfallCliffSides();
        // Resolve measured wet/dry conflicts before the general cliff solver
        // tries to connect ports across shore tiles it cannot move.
        if (RepairCoastalContacts()) localRepair();
        repair.Mark("coast-before-cliffs");
        // Most exposed connections need only a small authored replacement.
        // Resolve those windows before running the general contour search.
        auto direct = localRepair(256,16);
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
        refine(true);
        repair.Mark("shore-refinement");
        auto closure = localRepair();
        if (closure.after.Count("cliff_shore_clearance") && RepairCoastalContacts())
            closure = localRepair();
        repair.Mark("joint-repair");
        if (allowRampRollback && !closure.accepted && closure.after.HardErrors() && !beforeCliffs_.empty()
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
            if (geometry() == prior) {
                DiagLog("REGION-JOINT unchanged attempt=%d retry=%d hard=%d", regionStageAttempt_,retry,closure.after.HardErrors());
                repair.Mark("unchanged-joint-retry");
                break;
            }
            closure = localRepair(256,16);
            repair.Mark("joint-retry");
        }
        EnsureShoreBeach();
        repair.Mark("finish-beach");
        return closure;
    };
    auto closure=settle();
    timing.Mark("settle-joints");
    for(int attempt=0;allowRampRollback && attempt<3 && closure.after.HardErrors()>0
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
            for(const auto& cell:rampTransactions_[i].before) {
                const int distance=distanceToRamp(cell,issue);
                if(distance<=best && distance<=repairReach(issue)){best=distance;chosen=static_cast<int>(i);}
            }
        }
        if(chosen<0)break;
        if (rebuiltRampJoints) *rebuiltRampJoints = true;
        const auto previousHard=closure.after.HardErrors();
        std::vector<uint8_t> removed(rampTransactions_.size(),0);removed[chosen]=1;
        std::set<std::pair<int,int>> touched;
        const auto include=[&](size_t i){for(const auto& old:rampTransactions_[i].before)touched.emplace(old.cell.MapCoords&0xffff,static_cast<uint32_t>(old.cell.MapCoords)>>16);};
        include(chosen);
        for(size_t i=chosen+1;i<rampTransactions_.size();++i) {
            for(const auto& old:rampTransactions_[i].before)if(touched.count({old.cell.MapCoords&0xffff,static_cast<int>(static_cast<uint32_t>(old.cell.MapCoords)>>16)})){removed[i]=1;break;}
            if(removed[i])include(i);
        }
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
            for (size_t i = chosen; i < rampTransactions_.size(); ++i) if (removed[i]) {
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
        PlaceCliffs();CorrectCliffTiles();RepairCliffPieces();ResolveTerrainSeams();FillGreenPlaceholders();
        if (!MaterializePlateauWaterContacts(&fusionReplay)) return false;
        closure=settle();
        if (closure.after.HardErrors()>=previousHard) {
            // Rebuilding every wall around another nearby ramp cannot be
            // justified by an undo that left at least as many hard faults.
            // Let the region retry use its fitted shoreline checkpoint.
            DiagLog("RAMP-ROLLBACK no progress hard=%d prior=%d",closure.after.HardErrors(),previousHard);
            break;
        }
    }
    timing.Mark("ramp-rollback");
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
