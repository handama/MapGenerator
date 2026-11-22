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
#include "MapGenTiming.h"
#include <algorithm>
#include <fstream>
#include <set>

// ---------------------------------------------------------------------------
// MakeRegions - the "RMG: Making regions" stage of sub_598960, 0x598D44 ..
// 0x598E1E.
//
// The gate is the only land-type dependency: LandType 3 (Inland) / 4
// (Mountainous) run the whole cliff / region-merge / ramp chain, every other
// land type jumps straight to the placeholder fill. The vanilla UI / session
// tail between the gate and the last call is not ported - see the file header.
// ---------------------------------------------------------------------------
void RandomMapGenerator::RestoreRegionStageCheckpoint()
{
    std::copy(beforeRegions_.cells.begin(), beforeRegions_.cells.end(), cellPool_);
    std::copy(beforeRegions_.work.begin(), beforeRegions_.work.end(), workCells_);
    decorativeTerrain_ = beforeRegions_.decoration;
    shoreStyleCells_ = beforeRegions_.shoreStyle;
    rng_ = beforeRegions_.rng;
    globalRng_ = beforeRegions_.globalRng;
    baseLevel_ = beforeRegions_.base;
    riverFallWitness_ = beforeRegions_.waterfallChain;
    cliffPieceFail_ = beforeRegions_.cliffFailures;
    cliffFallbackUsed_ = beforeRegions_.cliffFallbacks;
    seamFixes_ = beforeRegions_.seamFixes;
    plateauWaterContacts_.clear();
    plateauWaterContactsAssembled_ = false;
    plateauWaterContactCells_.clear();
    ordinaryFusionShoulders_.clear();
    ordinaryPlateauCells_.clear();
    placedRamps_.clear();
    rampTransactions_.clear();
    beforeCliffs_.clear();
    beforeCliffDecor_.clear();
    cliffStamps_.clear();
    cliffGroundLevels_.clear();
    plannedCliffExits_.clear();
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    InitRegions();
}

void RandomMapGenerator::MakeRegions()
{
    MapGenTiming::Steps timing("regions");
    bool plannedBend = false;
    bool assembled = AssembleRegionTerrain(true, &plannedBend);
    timing.Mark("first-layout");
    if (!assembled && !beforeRegions_.cells.empty()) {
        if (GetEnvironmentVariableA("RMG_CAPTURE_PLATEAU_RETRY", nullptr, 0)) {
            const auto path = outputDir_ + L"plateau-contact-rejected-" + std::to_wstring(config_.mapRngSeed) + L".state";
            std::ofstream output(path.c_str());
            output << size_.mapWidth << ' ' << size_.mapHeight << ' ' << baseLevel_ << '\n';
            const auto scene = CaptureTerrainConnections();
            for (const auto& entry : scene.cells) {
                const auto& at = entry.first;
                const auto& cell = entry.second;
                const size_t mark = at.first + size_.workSide * at.second;
                const int decoration = mark < decorativeTerrain_.size() ? decorativeTerrain_[mark] : 0;
                output << at.first << ' ' << at.second << ' ' << cell.tile << ' ' << cell.sub << ' '
                    << cell.level << ' ' << cell.ramp << ' ' << cell.locked << ' ' << decoration << ' '
                    << cell.overlay << ' ' << cell.overlayData << '\n';
            }
        }
        // A dry extension can interfere with an already fitted shoreline.
        // Keep the validated coastal contour and rebuild only the dry layout
        // before considering a wholly different coast.
        if (!beforeRegions_.waterContactsBeforeFusion.empty()) {
            DiagLog("PLATEAU-CONTACT retry=dry-layout-with-fitted-coast");
            regionStageAttempt_ = 1;
            RestoreRegionStageCheckpoint();
            assembled = AssembleRegionTerrain(true, nullptr, true);
            regionStageAttempt_ = 0;
        }
        // Retry a rejected optional curve using the same water and the normal
        // straight-bank planner. Smaller contacts remain the last fallback.
        if (!assembled && plannedBend) {
            DiagLog("PLATEAU-CONTACT retry=straight-banks");
            RestoreRegionStageCheckpoint();
            assembled = AssembleRegionTerrain(false);
        }
        for (regionStageAttempt_ = 1; !assembled && regionStageAttempt_ <= 2; ++regionStageAttempt_) {
            DiagLog("PLATEAU-CONTACT retry=%d", regionStageAttempt_);
            RestoreRegionStageCheckpoint();
            assembled = AssembleRegionTerrain(false);
        }
    }
    timing.Mark("layout-recovery");
    regionStageAttempt_ = 0;
    beforeRegions_ = {};
    const int landType = static_cast<int>(config_.landType);
    if (landType == 3 || landType == 4) {
        PlaceWaterCliffs(true);
        timing.Mark("sea-islands");
        // The contour is complete enough to see both dry and wet chains.
        // Leave its shallow turns room before assigning bridge landings.
        RefineCliffContours();
        EnsureShoreBeach();
        timing.Mark("contours-and-beach");
        // The bridge proves its native landings here. CreateDirtRoads seeds
        // approach roads later, after the rest of the crossing network exists.
        PlaceHighWoodBridges(false, false);
        timing.Mark("high-bridges");
        PlaceLowBridges();
        timing.Mark("low-bridges");
    }
}

bool RandomMapGenerator::AssembleRegionTerrain(bool allowBentBanks, bool* plannedBend, bool reuseWaterContacts)
{
    MapGenTiming::Steps timing("region-layout", regionStageAttempt_);
    auto started = GetTickCount64();
    const auto profile = [&](const char* stage) {
        const auto now = GetTickCount64();
        DiagLog("REGION-STEP stage=%s attempt=%d ms=%llu", stage, regionStageAttempt_, now - started);
        started = now;
    };
    // ---- 0x598d55 - 0x598d60: the LandType 3/4 gate ----------------------
    const int landType = static_cast<int>(config_.landType);

    // At zero cliff density, skip native cliffs, including the original
    // RebuildRegionBodies map-wide cliffs. CreateHills still adds relief.
    if ((landType == 3 || landType == 4)
        && globalOptions_.cliffDensity != 0)
    {
        // ReseedRegions rebuilds the height regions. The old region IDs
        // cannot be used to merge the new height field.
        RebuildRegionBodies();
        NormalizeTerrainDatum();
        TrimUnwallableCliffRim();
        timing.Mark("height-field");
        profile("height-field");
        const bool plannedPlateaus = BuildCliffPlateaus(allowBentBanks, reuseWaterContacts);
        timing.Mark("plateaus");
        if (reuseWaterContacts && !plannedPlateaus) return false;
        profile("plateaus");
        if (plannedBend) *plannedBend = std::any_of(plateauWaterContacts_.begin(), plateauWaterContacts_.end(),
            [](const PlateauWaterContact& contact) { return contact.bendStation >= 0; });
        SmoothCliffShape();
        TrimUnwallableCliffRim();
        EnforceMaxLevelStep();
        timing.Mark("smooth-height-field");
        // [SNAPSHOT-OFF] SaveStageSnapshot("RebuildRegionBodies");
        ReseedRegions();                            // 0x598d67  sub_58EF10
        timing.Mark("reseed-regions");
        profile("region-layout");
        // [SNAPSHOT-OFF] SaveStageSnapshot("ReseedRegions");

        // After carving the initial ramps, add crossings between plateaux
        // still separated by cliffs. This runs before spawn placement, so
        // inter-region access must be established explicitly here.
        ConnectRegions();
        timing.Mark("connect-regions");
        // [SNAPSHOT-OFF] SaveStageSnapshot("ConnectRegions");

        FixCliffLevels();                           // 0x598d6e  sub_5A19E0
        PlaceRiverbankRamps();
        // [SNAPSHOT-OFF] SaveStageSnapshot("FixCliffLevels");

        // ConnectRegions handles connected areas of at least 200 cells, and
        // the ramp quota can leave small plateaux uncovered. FixCliffLevels
        // can also move edges under masks 131, 56 and 224, closing an exit.
        // Check after the final height adjustment and before placing cliffs.
        // A flat placeholder beside a cardinal neighbour four levels higher
        // will become a wall cell. Treat it as blocked while the ramp
        // corridors can still be carved without replacing native art.
        EnsurePlateauReachability();
        timing.Mark("ramp-fit");
        profile("ramps");

        // SmoothCliffShape varies the contour in the height field.
        // RoughenCliffEdges raises low cells to add convex corners and has
        // been disabled here because the extra corners form repeated runs.
        // RoughenCliffEdges();

        PlaceCliffs();                              // 0x598d7b  sub_578E60
        // [SNAPSHOT-OFF] SaveStageSnapshot("PlaceCliffs");
        CorrectCliffTiles();                        // 0x598d82  sub_5A17F0
        // [SNAPSHOT-OFF] SaveStageSnapshot("CorrectCliffTiles");
        RepairCliffPieces();                        // port-only swallowed-piece repair
        // [SNAPSHOT-OFF] SaveStageSnapshot("RepairCliffPieces");

        // Resolve seams after repairing cliff pieces. Retire incomplete
        // images as a whole and fill exposed cells with green ground before
        // FillGreenPlaceholders extends that ground to adjacent placeholders.
        ResolveTerrainSeams();
        timing.Mark("cliff-images-and-seams");
        profile("cliff-images");
        // [SNAPSHOT-OFF] SaveStageSnapshot("ResolveTerrainSeams");
    }

    // ---- 0x598e1a: runs for every land type ------------------------------
    FillGreenPlaceholders();                        // sub_59B740
    timing.Mark("ground-fill");
    const bool completed = FinalizeRegionConnections();
    timing.Mark("close-native-joints");
    profile("native-joins");
    return completed;
}

bool RandomMapGenerator::FinalizeRegionConnections(bool allowRampRollback)
{
    MapGenTiming::Steps timing("native-joints", regionStageAttempt_);
    // Complete the reserved height/shore joint before global shore refinement.
    const bool materialized = MaterializePlateauWaterContacts();
    timing.Mark("materialize-water-contacts");
    if (!materialized) return false;
    const bool inland = config_.landType == RmLandType::Inland || config_.landType == RmLandType::Mountainous;
    const auto settle = [&]() {
        MapGenTiming::Steps repair("settle-joints", regionStageAttempt_);
        RepairRampCliffCorners();
        RepairWaterfallCliffSides();
        // Resolve measured wet/dry conflicts before the general cliff solver
        // tries to connect ports across shore tiles it cannot move.
        if (inland && RepairCoastalContacts()) RepairTerrainConnections();
        repair.Mark("coast-before-cliffs");
        RefineConnectedTiles(false);
        repair.Mark("cliff-refinement");
        RepairWaterfallCliffSides();
        RefineConnectedTiles(true);
        repair.Mark("shore-refinement");
        auto closure = RepairTerrainConnections();
        if (closure.after.Count("cliff_shore_clearance") && RepairCoastalContacts())
            closure = RepairTerrainConnections();
        repair.Mark("joint-repair");
        // A replacement near a waterfall may expose a second dependent join.
        // Retry only unresolved layouts through the same transaction checker.
        for (int retry = 0; retry < 2 && closure.after.HardErrors() > 0; ++retry) {
            RefineConnectedTiles(false);
            RepairWaterfallCliffSides();
            RefineConnectedTiles(true);
            EnsureShoreBeach();
            closure = RepairTerrainConnections(512, 16);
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
        int chosen=-1,best=5;
        for(size_t i=0;i<rampTransactions_.size();++i)for(const auto& issue:closure.after.issues) {
            if(!issue.hard || issue.code!="cliff_port")continue;
            for(const auto& cell:rampTransactions_[i].before) {
                const int x=cell.cell.MapCoords&0xffff,y=static_cast<uint32_t>(cell.cell.MapCoords)>>16;
                const int distance=std::abs(x-issue.x)+std::abs(y-issue.y);
                if(distance<=best){best=distance;chosen=static_cast<int>(i);}
            }
        }
        if(chosen<0)break;
        const auto& failed=rampTransactions_[chosen];
        std::vector<uint8_t> removed(rampTransactions_.size(),0);removed[chosen]=1;
        std::set<std::pair<int,int>> touched;
        const auto include=[&](size_t i){for(const auto& old:rampTransactions_[i].before)touched.emplace(old.cell.MapCoords&0xffff,static_cast<uint32_t>(old.cell.MapCoords)>>16);};
        include(chosen);
        for(size_t i=chosen+1;i<rampTransactions_.size();++i) {
            for(const auto& old:rampTransactions_[i].before)if(touched.count({old.cell.MapCoords&0xffff,static_cast<int>(static_cast<uint32_t>(old.cell.MapCoords)>>16)})){removed[i]=1;break;}
            if(removed[i])include(i);
        }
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
            placedRamps_.erase(std::remove_if(placedRamps_.begin(),placedRamps_.end(),[&](const PlacedRamp& p){return p.x==transaction.x && p.y==transaction.y && p.level==transaction.level;}),placedRamps_.end());
        }
        DiagLog("RAMP-ROLLBACK anchor=(%d,%d) before=%d cells=%zu",failed.x,failed.y,closure.after.HardErrors(),touched.size());
        for(int i=static_cast<int>(rampTransactions_.size())-1;i>=chosen;--i)if(removed[i])rampTransactions_.erase(rampTransactions_.begin()+i);
        beforeCliffs_.clear();beforeCliffDecor_.clear();connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        plateauWaterContactsAssembled_ = false;
        PlaceCliffs();CorrectCliffTiles();RepairCliffPieces();ResolveTerrainSeams();FillGreenPlaceholders();
        if (!MaterializePlateauWaterContacts()) return false;
        closure=settle();
    }
    timing.Mark("ramp-rollback");
    rampTransactions_.clear();beforeCliffs_.clear();beforeCliffDecor_.clear();
    // Reject a broken port while region planning can still choose a different
    // layout. Spawns, roads and relief would otherwise occupy the repair area.
    if (inland && closure.after.HardErrors()) {
        const auto first = std::find_if(closure.after.issues.begin(), closure.after.issues.end(),
            [](const MapGenConnections::Issue& issue) { return issue.hard; });
        DiagLog("REGION-LAYOUT rejected attempt=%d hard=%d code=%s xy=%d,%d",
            regionStageAttempt_, closure.after.HardErrors(), first->code.c_str(), first->x, first->y);
        return false;
    }
    return !plateauWaterContactsAssembled_ || WaterLandformsIntact(CaptureTerrainConnections());
}
