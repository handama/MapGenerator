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
// The initial water layout is already settled. All land types now share
// the same relief, bridge, and shore-connection passes.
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
    // Engineering takes place on the traced shore before ordinary cliffs
    // occupy the bridge ramps. Keep the proved route when a separate
    // region or shore joint needs to be laid out again.
    if (PlaceDryHighwayWithBanks() || (NeedsHighwayCliffCrossing() && !beforeRegions_.cells.empty() && PlaceWetHighwayWithBanks()))
        InitRegions();
    timing.Mark("engineered-highway-crossing");
    const bool islandRelief = PlanPrimaryIslandRelief();
    timing.Mark("primary-island-relief");
    // On a selected island route, survey native bank supports after the
    // relief and starts have their protected ground. A failed survey leaves
    // the coast available for the ordinary local or one-ended highway.
    const bool islandThrough = PrefersIslandHighwaySplit() && elevatedHighwayGuides_.empty()
        && PlaceWetHighwayWithBanks();
    if (islandRelief || islandThrough) InitRegions();
    timing.Mark("optional-island-through-route");
    // Flat starting areas share the initial grade. Ordinary cliffs and
    // later hills check this reservation before stamping any native image.
    CreateStartingPoints();
    timing.Mark("starting-areas");
    if (startingAreas_.size() != static_cast<size_t>(config_.playerCount)) return;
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
    {
        PlaceWaterCliffs(true);
        timing.Mark("sea-islands");
        EnsureShoreBeach();
        // Finish native shore curves before the relief or route planners
        // occupy the dry cells needed for their one-cell beach collar.
        RefineConnectedTiles(true, false, 0, true);
        timing.Mark("contours-and-beach");
        // The island reservation protects complete native images during
        // region assembly. Now those same images are eligible as bridge
        // heads. Starts, ramp landings and wheel routes retain their locks.
        primaryIslandReliefCells_.clear();
        // Resolve the native shore and cliff shoulders before fitting a
        // bridgehead. Build the highway approaches in the same transaction,
        // ahead of the wooden crossings and their detour measurements.
        const bool preferredHighway = !elevatedHighwayGuides_.empty() || PlacePreferredElevatedHighway();
        timing.Mark("preferred-elevated-highway");
        const bool candidatesForBanks = UsesIslandWaterLayout(config_.landType) ? !primaryIslandRelief_.empty()
            : GetWaterAmount() < 70 && !riverCourses_.empty();
        if (!preferredHighway && config_.highwayDensity > 50 && !config_.editorSelection[0]
            && candidatesForBanks) PlanWaterBridgeBanks(false, BridgeBankMode::Highway);
        PlaceHighways();
        highwayTerrainReservation_.clear();
        protectPavedHighwayShoulders_ = false;
        JoinHighwayApproaches();
        timing.Mark("highways");
        // Wood bridges and cliff styling cannot complete a missing paved
        // route. Let the pipeline reject this layout before fitting either.
        // The pipeline still checks the final surface on successful maps.
        const bool needsCore = RequiresCoreHighway();
        if (needsCore && !MapGenConnections::FindBalancedHighway(CaptureTerrainConnections(),NeedsHighwayCliffCrossing()).Balanced()) {
            DiagLog("HIGHWAY-CORE unavailable before wooden bridges and cliff styling");
            return;
        }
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
        timing.Mark("low-bridges");
        // A usable bridge needs a straight run of native wall at each end.
        // Give the roads and bridges first choice of those runs. The style
        // pass works around the occupied heads, approaches and start plots.
        RefineCliffContours();
        timing.Mark("cliff-style");
    }
}

bool RandomMapGenerator::AssembleRegionTerrain(bool allowBentBanks, bool* plannedBend, bool reuseWaterContacts)
{
    MapGenTiming::Steps timing("region-layout", regionStageAttempt_);
    highwayGuides_.clear();
    if (elevatedHighwayGuides_.empty()) highwayTerrainReservation_.clear();
    protectPavedHighwayShoulders_ = !elevatedHighwayGuides_.empty();
    coreHighwayRamps_ = {};
    coreHighwayRidge_ = {};
    dryHighwayBridgeCenter_ = {-1,-1};
    dryHighwayBridgeBanks_.clear();
    auto started = GetTickCount64();
    const auto profile = [&](const char* stage) {
        const auto now = GetTickCount64();
        DiagLog("REGION-STEP stage=%s attempt=%d ms=%llu", stage, regionStageAttempt_, now - started);
        started = now;
    };
    // Both continental and island layouts use native cliffs. At zero
    // density the ordinary slope solver still adds relief.
    if (globalOptions_.cliffDensity != 0)
    {
        // Fit a recovery crossing on the existing dry plane before
        // region splitting puts different levels on its ramp approaches.
        if (designCoreCliffCrossing_ || !elevatedHighwayGuides_.empty()) ReserveCoreHighway();
        else if (waterAmount_ > 0 && NeedsHighwayCliffCrossing()) ReserveCoreHighway(true);
        RebuildRegionBodies();
        NormalizeTerrainDatum();
        TrimUnwallableCliffRim();
        timing.Mark("height-field");
        profile("height-field");
        // Let the main route use the same massifs as the rest of the map.
        // Recovery can reserve a pair of cliff ramps before fitting the other massifs.
        if (highwayGuides_.empty() && (!NeedsHighwayCliffCrossing() || designCoreCliffCrossing_))
            ReserveCoreHighway();
        timing.Mark("reserve-core-highway");
        // The existing height field can already offer two opposing cliffs.
        // Shape their heads while the ordinary and wet contours are still free.
        ReserveDryHighwayBridgeBanks();
        timing.Mark("reserve-bridge-heads");
        const bool plannedPlateaus = BuildCliffPlateaus(allowBentBanks, reuseWaterContacts);
        timing.Mark("plateaus");
        if (reuseWaterContacts && !plannedPlateaus) return false;
        profile("plateaus");
        if (plannedBend) *plannedBend = std::any_of(plateauWaterContacts_.begin(), plateauWaterContacts_.end(),
            [](const PlateauWaterContact& contact) { return contact.bendStation >= 0; });
        // New massifs may create a gap where the initial height field had
        // none. It still gets a planned head before native cliff art is laid.
        ReserveDryHighwayBridgeBanks();
        timing.Mark("dry-highway-bridge-banks");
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

        // A recovery corridor has already reserved its cut and built both
        // approaches. Close the pavement before any cliff corner can claim
        // its three lanes. The native terrain audit still checks the grades.
        if (coreHighwayRamps_[0].crest.X && highwayGuides_.size() == 1) {
            const auto& guide = highwayGuides_.front();
            if (guide.openFirst && guide.openLast && PaveStraightHighway(guide.alongX,guide.line,baseLevel_,true))
                DiagLog("HIGHWAY-CORE paved reserved grade axis=%c line=%d",guide.alongX ? 'X' : 'Y',guide.line);
        }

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
    } else {
        ReserveCoreHighway();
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
    const auto ridgeConflict = [&](const MapGenConnections::Audit& audit) {
        const auto& ridge = coreHighwayRidge_;
        constexpr int NativeWallReach = 3;
        return ridge.origin.first >= 0 && std::any_of(audit.issues.begin(),audit.issues.end(),
            [&](const MapGenConnections::Issue& issue) {
                return issue.hard && (issue.code == "cliff_port" || issue.code == "unpainted_height_edge")
                    && issue.x >= ridge.left-NativeWallReach && issue.x <= ridge.right+NativeWallReach
                    && issue.y >= ridge.top-NativeWallReach && issue.y <= ridge.bottom+NativeWallReach;
            });
    };
    const auto rejectRidge = [&] {
        const auto at = coreHighwayRidge_.origin;
        rejectedHighwayGradeSites_.insert(at);
        DiagLog("HIGHWAY-CORE replan ridge at=%d,%d",at.first,at.second);
    };
    if (regionStageAttempt_ == 0 && coreHighwayRidge_.canRelocate && !beforeRegions_.cells.empty()) {
        // Try the local seam before opening the map-wide connection search.
        // A surveyed alternate can move a failed road formation on this same
        // water layout. On the retry, give normal native repair its full pass.
        const auto local = RepairTerrainConnections(128,8,MapGenConnections::RepairScope::Cliffs,true);
        timing.Mark("verify-highway-wall");
        if (ridgeConflict(local.after)) {
            rejectRidge();
            return false;
        }
    }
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
        refine(false);
        repair.Mark("cliff-refinement");
        RepairWaterfallCliffSides();
        refine(true);
        repair.Mark("shore-refinement");
        auto closure = localRepair();
        if (closure.after.Count("cliff_shore_clearance") && RepairCoastalContacts())
            closure = localRepair();
        repair.Mark("joint-repair");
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
        if (std::any_of(coreHighwayRamps_.begin(),coreHighwayRamps_.end(),[&](const CoreHighwayRamp& ramp) {
            return ramp.crest.X == failed.x && ramp.crest.Y == failed.y;
        })) {
            // Removing a required ramp can close the wall but leaves the
            // core road broken. Try a different mouth on the same water.
            rejectedHighwayGradeSites_.emplace(failed.x,failed.y);
            DiagLog("HIGHWAY-CORE replan failed ramp at=%d,%d hard=%d",failed.x,failed.y,closure.after.HardErrors());
            return false;
        }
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
    if (closure.after.HardErrors()) {
        const auto first = std::find_if(closure.after.issues.begin(), closure.after.issues.end(),
            [](const MapGenConnections::Issue& issue) { return issue.hard; });
        if (ridgeConflict(closure.after)) rejectRidge();
        DiagLog("REGION-LAYOUT rejected attempt=%d hard=%d code=%s xy=%d,%d",
            regionStageAttempt_, closure.after.HardErrors(), first->code.c_str(), first->x, first->y);
        return false;
    }
    return !plateauWaterContactsAssembled_ || WaterLandformsIntact(CaptureTerrainConnections());
}
