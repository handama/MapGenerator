#include "pch.h"
#include "MapGen.h"
#include "MapGenTiming.h"

#include <algorithm>
#include <iterator>
#include <limits>

namespace
{
    using namespace MapGenConnections;

    struct LandRoutes
    {
        XY origin{};
        std::vector<XY> destinations;

        void Check(const std::map<XY, XY>& parents, const char* issueCode, std::vector<Issue>& issues) const
        {
            for (const auto& goal : destinations)
                if (!parents.count(goal))
                    issues.push_back({issueCode, goal.first, goal.second});
        }

        std::set<XY> Reserve(const std::map<XY, XY>& parents) const
        {
            std::set<XY> cells;
            for (auto goal : destinations)
                for (; goal != origin; goal = parents.at(goal))
                    if (!cells.insert(goal).second)
                        break;
            if (!destinations.empty())
                cells.insert(origin);
            return cells;
        }
    };

    void CheckStructureProjection(const Snapshot& plan, const Snapshot& actual, bool dry, std::vector<Issue>& issues)
    {
        for (const auto& entry : plan.cells)
        {
            const auto& at = entry.first;
            const auto& before = entry.second;
            const auto found = actual.cells.find(at);
            if (found != actual.cells.end())
            {
                const auto& after = found->second;
                const bool structural = plan.shapes.count(before.tile) || actual.shapes.count(after.tile)
                    || plan.roadShapes.count(before.tile) || actual.roadShapes.count(after.tile);
                if (before.level == after.level && before.ramp == after.ramp
                    && (!structural || (before.tile == after.tile && before.sub == after.sub))
                    && (before.overlay < 0 || (before.overlay == after.overlay
                        && before.overlayData == after.overlayData)))
                    continue;
            }
            issues.push_back({dry ? "dry_structure_changed" : "structure_changed", at.first, at.second});
            return;
        }
        if (plan.foundations != actual.foundations)
            issues.push_back({dry ? "dry_foundation_changed" : "foundation_changed"});
    }
}

std::set<MapGenConnections::XY> RandomMapGenerator::OccupiedLandCells(const MapGenConnections::Snapshot& scene) const
{
    std::set<MapGenConnections::XY> cells;
    for (const auto& object : terrainObjects_)
        cells.emplace(object.coords.X, object.coords.Y);
    for (const auto& entry : scene.cells)
        if (IsRockOverlay(entry.second.overlay))
            cells.insert(entry.first);
    for (const auto& foundation : scene.foundations)
        cells.insert(foundation.begin(), foundation.end());
    return cells;
}

RandomMapGenerator::StartingTravelRoutes RandomMapGenerator::SurveyStartingTravelRoutes(
    const MapGenConnections::Snapshot& scene, const std::set<MapGenConnections::XY>& occupied) const
{
    StartingTravelRoutes routes{occupied,MapGenConnections::WheelNetwork(scene,occupied,true),{}};
    routes.fromStarts.reserve(startingPoints_.size());
    for (const auto& start : startingPoints_)
        routes.fromStarts.push_back(routes.wheel.RoutesFrom({start.coords.X,start.coords.Y}));
    return routes;
}

bool RandomMapGenerator::IsBuildableStartingSurface(const MapGenConnections::Snapshot& scene,
    const MapGenConnections::Cell& cell) const
{
    // Shore TMPs include walkable beach frames. Building plots require
    // ordinary ground, including where the frame's Wheel cost is nonzero.
    if (cell.ramp || cell.waterfallPlane || scene.shapes.count(cell.tile)
        || TileCellRampType(cell.tile,cell.sub)) return false;
    const int land = TileCellLandType(cell.tile,cell.sub);
    const auto& ground = GroundTypeFor(land);
    return land != 2 && land != 3 && ground.buildable && ground.cost[2] > .01f;
}

bool RandomMapGenerator::HasClearStartingFootprint(const MapGenConnections::Snapshot& scene,
    const std::set<MapGenConnections::XY>& occupied, CellStruct start,
    MapGenConnections::XY* obstruction, int withinArea) const
{
    const auto center = scene.cells.find({start.X, start.Y});
    if (center == scene.cells.end())
    {
        if (obstruction) *obstruction = {start.X, start.Y};
        return false;
    }
    for (int dy = -kStartClearOuter; dy <= kStartClearOuter + 1; ++dy)
        for (int dx = -kStartClearOuter; dx <= kStartClearOuter + 1; ++dx)
        {
            const MapGenConnections::XY at{start.X + dx, start.Y + dy};
            const auto cell = scene.cells.find(at);
            const auto road = cell == scene.cells.end() ? scene.roadShapes.end() : scene.roadShapes.find(cell->second.tile);
            if (cell == scene.cells.end() || cell->second.level != center->second.level
                || !IsBuildableStartingSurface(scene,cell->second) || cell->second.overlay >= 0 || occupied.count(at)
                || (road != scene.roadShapes.end() && road->second.family >= 0)
                || (withinArea && startAreaMask_[at.first + size_.workSide*at.second] != withinArea))
            {
                if (obstruction) *obstruction = at;
                return false;
            }
        }
    return !StartingViewBlocked(scene, {start.X, start.Y}, obstruction);
}

void RandomMapGenerator::CheckStartingPointClearance(const MapGenConnections::Snapshot& scene,
    const std::set<MapGenConnections::XY>& occupied, std::vector<MapGenConnections::Issue>& issues) const
{
    using MapGenConnections::XY;
    if (!startingAreas_.empty()) {
        std::set<XY> orePillars;
        for (const auto& object : terrainObjects_)
            if (object.typeName && std::strncmp(object.typeName,"TIBTRE",6) == 0)
                orePillars.emplace(object.coords.X,object.coords.Y);
        for (size_t i = 0; i < startingAreas_.size(); ++i) {
            const auto start = startingPoints_[i].coords;
            const int expected = scene.cells.at({start.X,start.Y}).level;
            for (const auto at : startingAreas_[i]) {
                const auto& cell = scene.cells.at(at);
                const bool core = at.first >= start.X && at.first <= start.X+1
                    && at.second >= start.Y && at.second <= start.Y+1;
                const bool occupiedByObject = occupied.count(at)
                    && (core || !orePillars.count(at));
                const auto road = scene.roadShapes.find(cell.tile);
                const bool pavedApron = road != scene.roadShapes.end() && road->second.family >= 0
                    && IsStartBuildingApron(at.first,at.second);
                if (cell.level == expected && IsBuildableStartingSurface(scene,cell) && !pavedApron && !occupiedByObject
                    && (cell.overlay < 0 || (!core && ToTiberiumIdx(cell.overlay) >= 0))) continue;
                issues.push_back({"starting_area_clearance",at.first,at.second,cell.tile,-1,expected,cell.level});
                return;
            }
        }
        if (primaryIslandRelief_.empty()) return;

        // The expansion was grown from each base at its own height. Make
        // sure the exact reserved cells still exist after roads, relief,
        // ore and vegetation. Ore allowed in a base uses a separate mask.
        std::array<int,MapGenControls::MaximumPlayers> expansion{};
        for (const auto& entry : scene.cells) {
            const auto at = entry.first;
            const auto marker = startAreaMask_[at.first+size_.workSide*at.second];
            if (marker <= kStartTerrainShoulder) continue;
            const size_t i = marker-kStartTerrainShoulder-1;
            const auto start = startingPoints_[i].coords;
            const int datum = scene.cells.at({start.X,start.Y}).level;
            const auto& cell = entry.second;
            if (cell.level == datum && IsBuildableStartingSurface(scene,cell) && cell.overlay < 0 && !occupied.count(at)) {
                ++expansion[i];
                continue;
            }
            issues.push_back({"starting_crest_clearance",at.first,at.second,cell.tile,-1,datum,cell.level});
            return;
        }
        const int minimum = MapGenControls::StartingCrestArea(config_.startingArea)-config_.startingArea;
        std::set<int> auditedIslands;
        for (size_t i = 0; i < startingPoints_.size(); ++i) {
            const auto start = startingPoints_[i].coords;
            const int island = SourceIslandAt({start.X,start.Y},0);
            if (!island || primaryIslandRelief_[island] == IslandRelief::Flat) continue;
            if (expansion[i] < minimum) {
                issues.push_back({"starting_crest_capacity",start.X,start.Y,-1,-1,minimum,expansion[i]});
                return;
            }
            if (!auditedIslands.insert(island).second) continue;
            const auto ramps = MeasurePrimaryIslandRamps(scene,island,true);
            DiagLog("STARTING-CLIFF-EXITS island=%d exits=%d width=%d directions=%u spread=%d",
                island,ramps.count,ramps.treadLanes,ramps.directions,ramps.spread);
            if (ramps.count < 2)
                issues.push_back({"starting_cliff_exits",start.X,start.Y,-1,-1,2,ramps.count});
            else if (!ramps.MeetsWidth())
                issues.push_back({"starting_cliff_ramp_width",start.X,start.Y,-1,-1,150,100*ramps.treadLanes/ramps.count});
            if (!ramps.MeetsDistribution())
                issues.push_back({"starting_cliff_ramp_distribution",start.X,start.Y});
        }
        return;
    }
    XY at;
    for (const auto& start : startingPoints_)
        if (!HasClearStartingFootprint(scene, occupied, start.coords, &at))
        {
            issues.push_back({"starting_point_clearance", at.first, at.second});
            return;
        }
}

std::vector<RandomMapGenerator::RiverBankRoute> RandomMapGenerator::ReserveRiverBankRoutes(
    std::vector<MapGenConnections::Issue>& issues)
{
    using namespace MapGenConnections;
    std::vector<RiverBankRoute> routes;
    if (plateauWaterContacts_.empty() && protectedLandRouteCells_.empty()) return routes;

    const auto scene = CaptureTerrainConnections();
    const auto occupied = OccupiedLandCells(scene);
    ReservePeninsulaFloors(scene);
    for (const auto& contact : plateauWaterContacts_)
    {
        if (!config_.connectivity || contact.bendStation < 0) continue;
        const auto& upper = contact.core;
        const auto parents = LandRouteParents(scene, upper, occupied);
        XY lower{};
        int closest = (std::numeric_limits<int>::max)();
        for (const auto& edit : contact.edits)
        {
            const auto& cell = scene.cells.at(edit.at);
            const auto art = scene.shapes.find(cell.tile);
            if (cell.level != contact.datum || art == scene.shapes.end() || art->second.kind != Kind::Ramp) continue;
            for (const XY offset : {XY{0,-1}, XY{-1,0}, XY{1,0}, XY{0,1}})
            {
                const XY at{edit.at.first + offset.first, edit.at.second + offset.second};
                if (!parents.count(at)) continue;
                const auto& landing = scene.cells.at(at);
                const int distance = std::abs(at.first - upper.first) + std::abs(at.second - upper.second);
                if (landing.level != contact.datum || landing.ramp || scene.shapes.count(landing.tile)
                    || distance >= closest) continue;
                lower = at;
                closest = distance;
            }
        }
        if (closest == (std::numeric_limits<int>::max)() || scene.cells.at(upper).level != contact.datum + 4)
        {
            issues.push_back({"river_bank_land_route", upper.first, upper.second});
            continue;
        }

        // Keep this route clear of obstacles during contour and surface work.
        routes.push_back({lower, upper});
        for (XY at = lower; ; at = parents.at(at))
        {
            protectedLandRouteCells_.insert(at);
            if (at == upper) break;
        }
        DiagLog("PLATEAU-CONTACT bank access river=%d side=%d lower=%d,%d upper=%d,%d",
            contact.river, contact.bank, lower.first, lower.second, upper.first, upper.second);
    }
    if (!protectedLandRouteCells_.empty())
    {
        for (const auto& at : protectedLandRouteCells_)
        {
            WorkAt(at.first, at.second).Byte(69) = 1;
            WorkAt(at.first, at.second).Byte(71) = 1;
        }
    }
    return routes;
}

const char* MapGenerationStageName(MapGenerationStage stage)
{
    switch (stage)
    {
    case MapGenerationStage::Initialize: return "initialize";
    case MapGenerationStage::Terrain: return "terrain";
    case MapGenerationStage::ShorePreparation: return "prepare-shores";
    case MapGenerationStage::WaterDecoration: return "decorate-water";
    case MapGenerationStage::Regions: return "regions";
    case MapGenerationStage::StartingContent: return "starting-content";
    case MapGenerationStage::Hills: return "hills";
    case MapGenerationStage::Surface: return "surface";
    case MapGenerationStage::FinalAudit: return "final-audit";
    case MapGenerationStage::Complete: return "complete";
    }
    return "unknown";
}

const char* MapFallbackModeName(MapFallbackMode mode)
{
    switch (mode) {
    case MapFallbackMode::None: return "none";
    case MapFallbackMode::AlternateWater: return "alternate-water";
    case MapFallbackMode::OptionalHighway: return "optional-highway";
    case MapFallbackMode::Flat: return "flat";
    case MapFallbackMode::SmallerStartingArea: return "smaller-starting-area";
    }
    return "none";
}

MapGenerationResult RandomMapGenerator::GenerateMap(const MapGenConfig& cfg,
                                                     const MapGenerationOptions& options)
{
    const bool islandLayout = UsesIslandWaterLayout(cfg.landType);
    const auto sink = progressSink_;
    auto* context = progressContext_;
    const auto generatePrimary = [&](DryCliffProfile profile) {
        return GenerateMapAttempt(cfg, options, cfg.mapRngSeed, false, nullptr, profile);
    };
    auto result = generatePrimary(DryCliffProfile::Ridge);
    const auto needsRecovery = [&] {
        return result.stage != MapGenerationStage::Initialize && result.audit.HardErrors() > 0;
    };
    if (options.recoverTerrain && needsRecovery() && triedDryCliffRidge_
        && !result.audit.Count("inland_land_link_missing")) {
        // Keep the requested water and cliff density when the new contours
        // fail the whole-map audit. Retry the same seed with standard shelves.
        DiagLog("GENERATION recovery=standard-dry-cliffs after=%s", result.reason.c_str());
        SetProgressSink(sink, context);
        result = generatePrimary(DryCliffProfile::Standard);
    }
    const auto onlyRoadFailures = [](const Audit& audit) {
        return audit.HardErrors() == audit.Count("highway_parallel_spacing");
    };
    const auto recordFallback = [&](MapGenerationResult generated, MapFallbackMode mode, int attempt) {
        generated.terrainAttempt = attempt;
        generated.fallback = {mode, result.stage, result.audit.HardErrors(), result.reason};
        DiagLog("GENERATION fallback=%s after=%s", MapFallbackModeName(mode), result.reason.c_str());
        return generated;
    };
    while (options.recoverTerrain && needsRecovery()) {
        // Keep traced water for cliff and shore repairs when possible.
        // The island coast is surveyed again only after a hard failure.
        auto alternate = cfg;
        const bool rerollIslandCoast = islandLayout
            && (result.stage == MapGenerationStage::ShorePreparation || !primaryIslandRelief_.empty()
                || result.audit.Count("primary_island_coverage")
                || result.audit.Count("island_link_missing") || result.audit.Count("island_link_forbidden"));
        const bool missingInlandLink = result.audit.Count("inland_land_link_missing") != 0;
        const bool cannotReuseWater = fixedWaterReservationRejected_;
        const bool keepWater = !rerollIslandCoast && !result.audit.Count("starting_area_capacity")
            && !missingInlandLink && !cannotReuseWater
            && (cfg.waterAmount >= 70 || onlyRoadFailures(result.audit));
        alternate.mapRngSeed += 0x9E3779B9u;
        DiagLog("GENERATION recovery=alternate map-seed=%u after=%s", alternate.mapRngSeed, result.reason.c_str());
        SetProgressSink(sink, context);
        result = GenerateMapAttempt(alternate, options, cfg.mapRngSeed, false, keepWater ? &cfg : nullptr);
        result.terrainAttempt = 1;
        if (!needsRecovery()) return result;
        if (!islandLayout && result.audit.Count("starting_area_capacity")) break;

        // Survey a distinct layout under the same controls. Returning to
        // the original seed with waterfalls disabled could repeat the exact
        // first terrain on maps that had no waterfalls to begin with.
        auto resurvey = cfg;
        resurvey.mapRngSeed = alternate.mapRngSeed + 0x9E3779B9u;
        const bool retryWithFixedWater = !islandLayout && !cannotReuseWater && !fixedWaterReservationRejected_
            && !result.audit.Count("inland_land_link_missing") && (keepWater || onlyRoadFailures(result.audit));
        DiagLog("GENERATION recovery=resurvey map-seed=%u after=%s", resurvey.mapRngSeed, result.reason.c_str());
        SetProgressSink(sink, context);
        result = GenerateMapAttempt(resurvey, options, cfg.mapRngSeed, islandLayout,
            retryWithFixedWater ? &cfg : nullptr);
        result.terrainAttempt = 2;
        break;
    }
    if (!options.recoverTerrain || !needsRecovery()) return result;

    // A non-flat request can use another surveyed layout under the same
    // controls. Only an already-flat request can enter the capacity fallback.
    if (islandLayout || cfg.waterAmount != 0 || cfg.global.cliffDensity != 0 || cfg.slopeDensity != 0) {
        const auto layoutFailed = [](const Audit& audit) {
            return audit.Count("unpainted_height_edge") || audit.Count("cliff_port")
                || audit.Count("cliff_direction_length") || audit.Count("shore_port")
                || audit.Count("shore_direction_length") || audit.Count("island_link_missing")
                || audit.Count("inland_land_link_missing") || audit.Count("river_bank_land_route");
        };
        // An unlucky bank or massif can still leave an impossible joint
        // after the local recovery. Offer two more independent surveys for
        // structural failures. Each keeps the requested start distribution
        // and every terrain setting, and still has to pass the whole audit.
        for (unsigned survey = 3; survey <= 5; ++survey) {
            auto newLayout = cfg;
            newLayout.mapRngSeed += survey * 0x9E3779B9u;
            DiagLog("GENERATION recovery=same-controls map-seed=%u after=%s", newLayout.mapRngSeed, result.reason.c_str());
            SetProgressSink(sink, context);
            auto retry = GenerateMapAttempt(newLayout, options, cfg.mapRngSeed, false);
            const int attempt = static_cast<int>(survey)+3;
            if (retry.Succeeded()) return recordFallback(std::move(retry), MapFallbackMode::AlternateWater, attempt);
            retry.terrainAttempt = attempt;
            result = std::move(retry);
            if (!needsRecovery() || !layoutFailed(result.audit)) break;
        }
        return result;
    }

    SetProgressSink(sink, context);
    auto flat = GenerateFlatFallback(cfg, options);
    if (flat.Succeeded()) return recordFallback(std::move(flat), MapFallbackMode::Flat, 5);
    flat.reason += " after " + result.reason;
    return flat;
}

MapGenerationResult RandomMapGenerator::GenerateFlatFallback(MapGenConfig cfg, const MapGenerationOptions& options)
{
    cfg.landType = RmLandType::Inland;
    cfg.waterAmount = cfg.global.waterAmount = 0;
    cfg.global.cliffDensity = cfg.slopeDensity = 0;
    cfg.roadDensity = cfg.highwayDensity = 0;
    cfg.effectiveVegetation = 0;

    MapGenerationResult result;
    result.mapSeed = cfg.mapRngSeed;
    const auto initializeFlat = [&] {
        if (!GenerateMapBody(cfg) || !TileCellHasFrame(0, 0)) return false;
        CellIterator cells;
        cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (auto* cell = cells.Next()) {
            cell->IsoTileTypeIndex = 0;
            cell->Height = cell->SlopeIndex = 0;
            cell->Level = baseLevel_;
        }
        PlanStartingDistribution(cfg.mapRngSeed);
        CreateStartingPoints();
        if (startingPoints_.size() != static_cast<size_t>(cfg.playerCount) && cfg.startingArea > MapGenControls::MinimumStartingArea) {
            config_.startingArea = MapGenControls::MinimumStartingArea;
            CreateStartingPoints();
        }
        return true;
    };

    if (!initializeFlat()) {
        result.reason = "Could not initialize the flat fallback terrain";
        SetProgressSink(nullptr, nullptr);
        return result;
    }
    if (options.allowFallbackResize && startingPoints_.size() != static_cast<size_t>(cfg.playerCount)
        && (size_.mapWidth < 36 || size_.mapHeight < 44)) {
        // Room for independent 6x6 starts on maps smaller than the planner
        // can use. An editor patch keeps its existing extent.
        cfg.overrideMapWidth = (std::min)(2048 - 44, (std::max)(36, size_.mapWidth));
        cfg.overrideMapHeight = (std::min)(2048 - cfg.overrideMapWidth, (std::max)(44, size_.mapHeight));
        cfg.startingArea = MapGenControls::MinimumStartingArea;
        if (!initializeFlat()) {
            result.reason = "Could not enlarge the flat fallback terrain";
            SetProgressSink(nullptr, nullptr);
            return result;
        }
    }

    if (startingPoints_.size() != static_cast<size_t>(cfg.playerCount)) {
        // Keep separate, playable waypoints even when a full starting area
        // cannot fit. Choose the next ground cell farthest from the others.
        const auto scene = CaptureTerrainConnections();
        std::vector<XY> ground, playable;
        for (const auto& entry : scene.cells) {
            const auto at = entry.first;
            ground.push_back(at);
            if (IsWithinUsableArea({static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)}, true))
                playable.push_back(at);
        }
        auto& candidates = playable.size() >= static_cast<size_t>(cfg.playerCount) ? playable : ground;
        std::vector<XY> chosen;
        while (chosen.size() < static_cast<size_t>(cfg.playerCount) && !candidates.empty()) {
            const auto score = [&](XY at) {
                int distance = (std::numeric_limits<int>::max)();
                for (const auto other : chosen) {
                    const int dx = at.first - other.first, dy = at.second - other.second;
                    distance = (std::min)(distance, dx * dx + dy * dy);
                }
                return std::pair{distance, CoordHash(at.first, at.second, cfg.mapRngSeed)};
            };
            const auto next = std::max_element(candidates.begin(), candidates.end(),
                [&](XY a, XY b) { return score(a) < score(b); });
            chosen.push_back(*next);
            candidates.erase(next);
        }
        startingPoints_.clear();
        startingTeams_ = SpatialStartingTeams(chosen);
        startingPointCount_ = static_cast<int>(chosen.size());
        config_.startingArea = 0;
        for (int i = 0; i < startingPointCount_; ++i) {
            const CellStruct start{static_cast<int16_t>(chosen[i].first), static_cast<int16_t>(chosen[i].second)};
            startingPoints_.emplace_back(i, start);
            waypoints_[i] = start;
        }
    } else if (OreBudget() > 0) {
        AddTiberium();
        std::vector<Issue> oreIssues;
        AuditResources(CaptureTerrainConnections(), oreIssues);
        if (!oreIssues.empty()) {
            // Can return a clear fallback even when a balanced field plan
            // exceeds the remaining capacity of its starting areas.
            terrainObjects_.clear();
            resourceOwners_.clear();
            resourceApproaches_.clear();
            startingResourceBudgets_ = {};
            wildResourceBudget_ = {};
            CellIterator cells;
            cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
            while (auto* cell = cells.Next()) {
                cell->OverlayTypeIndex = -1;
                cell->OverlayData = 0;
            }
        }
    }

    AddTechBuildings();
    PaintSurfacePatterns();
    PaintMineralGround();
    RecalculateCellAttributes();
    Cleanup();
    result.stage = MapGenerationStage::FinalAudit;
    result.audit = Done();
    if (result.audit.HardErrors()) {
        result.reason = "Flat fallback failed terrain validation";
        return result;
    }
    result.stage = MapGenerationStage::Complete;
    if (options.observe) options.observe(options.context, result.stage, *this);
    return result;
}

MapGenerationResult RandomMapGenerator::GenerateMapAttempt(const MapGenConfig& cfg,
    const MapGenerationOptions& options, uint32_t requestedSeed, bool allowLateShoreRecovery,
    const MapGenConfig* waterLayout, DryCliffProfile dryCliffProfile)
{
    MapGenTiming::Steps timing("generation",0,true);
    MapGenerationResult result;
    result.mapSeed = cfg.mapRngSeed;
    const auto refuseInitialization = [&](const char* reason) {
        progressPercent_ = 0;
        SetProgressSink(nullptr, nullptr);
        DiagLog("GENERATION failed stage=initialize reason=%s", reason);
        MapGenerationResult failure;
        failure.reason = reason;
        return failure;
    };
    const auto completed = [&](MapGenerationStage stage) {
        DiagLog("GENERATION stage=%s", MapGenerationStageName(stage));
        if (options.observe)
            options.observe(options.context, stage, *this);
    };
    const auto recordAuditRejection = [&](MapGenerationStage stage, const Audit& audit) {
        const auto issue = std::find_if(audit.issues.begin(), audit.issues.end(),
                                        [](const auto& entry) { return entry.hard; });
        if (issue == audit.issues.end())
            return false;
        result.stage = stage;
        result.reason = issue->code + " at (" + std::to_string(issue->x) + ","
            + std::to_string(issue->y) + ")";
        DiagLog("GENERATION failed stage=%s hard=%d reason=%s",
                MapGenerationStageName(stage), audit.HardErrors(), result.reason.c_str());
#if RMG_DEV
        if (MapGenTiming::Enabled()) {
            std::printf("GENERATION-REJECT stage=%s hard=%d reason=%s\n",
                MapGenerationStageName(stage),audit.HardErrors(),result.reason.c_str());
            for (const auto& error : audit.issues) if (error.hard)
                std::printf("GENERATION-ISSUE code=%s at=%d,%d tile=%d other=%d expected=%d actual=%d\n",
                    error.code.c_str(),error.x,error.y,error.tile,error.otherTile,error.expected,error.actual);
        }
        if (GetEnvironmentVariableA("RMG_CAPTURE_REJECTED_LAYOUT",nullptr,0)) SaveContourStage(L"rejected-terrain-");
#endif
        return true;
    };
    const auto rejectStructure = [&](Audit audit) {
        terrainAudit_.connectionHardErrors = audit.HardErrors();
        result.audit = std::move(audit);
        Cleanup();
        progressPercent_ = 0;
        SetProgressSink(nullptr, nullptr);
        return std::move(result);
    };

    const bool explicitExtent = cfg.overrideMapWidth != 0 || cfg.overrideMapHeight != 0;
    if (explicitExtent && (cfg.overrideMapWidth <= 4 || cfg.overrideMapHeight < 12
        || cfg.overrideMapWidth > 2048 - cfg.overrideMapHeight))
        return refuseInitialization("Invalid map extent (width > 4, height >= 12, width + height <= 2048 required)");
    if (cfg.landType < RmLandType::Archipelago || cfg.landType > RmLandType::Mountainous)
        return refuseInitialization("Unsupported terrain mode");
    if (cfg.playerCount < 0 || cfg.playerCount > MapGenControls::MaximumPlayers
        || (cfg.playerCount > 0 && cfg.startingArea < MapGenControls::MinimumStartingArea))
        return refuseInitialization("Invalid starting area size or player count");
    if (cfg.theater != 0 && cfg.theater != 1)
        return refuseInitialization("Unsupported theater");
    if (!GenerateMapBody(waterLayout ? *waterLayout : cfg))
        return refuseInitialization("Map initialization refused the requested size");

    dryCliffProfile_ = dryCliffProfile;
    const bool islandLayout = UsesIslandWaterLayout(cfg.landType);
    if (!TileCellHasFrame(0, 0) || !TileCellHasFrame(greenTileIndex_, 0)
        || ((islandLayout || GetWaterAmount() != 0) && !TileCellHasFrame(WaterFillTile(), 0)))
    {
        Cleanup();
        return refuseInitialization("Missing required theater INI settings or TMP frames");
    }

    if (options.slopeOverrides && slopeSetPiecesIndex_ >= 0)
    {
        // The theater INI resolves the absolute slope tile range during initialization.
        const auto& slopes = *options.slopeOverrides;
        const size_t first = static_cast<size_t>(slopeSetPiecesIndex_);
        const size_t count = (std::min)(slopes.size(), size_t{10});
        if (tileCellAttrs_.size() < first + count)
            tileCellAttrs_.resize(first + count);
        std::copy_n(slopes.begin(), count, tileCellAttrs_.begin() + first);
    }
    // Every snapshot in this generation uses the same theater and rules.
    // Install the catalogue after the host's slope overrides. Keep it scoped
    // to this attempt so a later map or standalone editor edit sees new art.
    const auto catalogue = CaptureTerrainCatalogue();
    struct CatalogueScope {
        const MapGenConnections::Snapshot*& active;
        const MapGenConnections::Snapshot* previous;
        ~CatalogueScope() { active = previous; }
    } scope{activeTerrainCatalogue_,activeTerrainCatalogue_};
    activeTerrainCatalogue_ = &catalogue;
    completed(MapGenerationStage::Initialize);
    timing.Mark("initialize");

    PlanStartingDistribution(requestedSeed);
    if (islandLayout)
    {
        GenerateTerrain(requestedSeed);
        result.terrain = MapTerrainBranch::Ocean;
    }
    else if (GetWaterAmount() != 0)
    {
        GenerateSpecialTerrain();
        result.terrain = MapTerrainBranch::InlandWater;
    }
    completed(MapGenerationStage::Terrain);
    timing.Mark("initial-water");
    if (islandLayout) {
        const auto& footprint = primaryIslandFootprint_;
        const int low = footprint.MinimumCells(), high = footprint.MaximumCells();
        if (footprint.cells < low || footprint.cells > high) {
            Audit audit;
            audit.issues.push_back({"primary_island_coverage",0,0,-1,-1,
                footprint.cells < low ? low : high,footprint.cells});
            recordAuditRejection(MapGenerationStage::Terrain,audit);
            result.reason = "Primary islands occupy " + std::to_string(footprint.cells) + " cells, expected "
                + std::to_string(low) + " to " + std::to_string(high) + " with the sea margin";
            return rejectStructure(std::move(audit));
        }
    }

    if (NeedsInlandConnections()) {
        PlanIslandConnections();
        // Commit necessary decks while their three dry landing lanes still
        // exist. Plan their repair huts once, after the cliffs and roads have
        // settled, so a provisional hut cannot force a whole relief retry.
        if (requiredIslandBridges_.connected && !requiredIslandBridges_.low.empty())
            PlaceRequiredIslandBridges(false, BridgeRepairHutTiming::AfterRoads);
    }
    PrepareWaterShores();
    if (waterAmount_ || islandLayout)
        RefineConnectedTiles(true,false,0,false,false,ShoreStyleSearch::DirectionLimit);
    ReportProgress(55);
    ReportProgress(60);
    completed(MapGenerationStage::ShorePreparation);
    timing.Mark("prepare-shores");
    if (islandLayout) {
        auto coast = Check(CaptureTerrainConnections());
        // A dry relief retry reuses these native coast pieces. If the shore
        // pass cannot close them, survey a different coast before investing
        // in relief. The third survey still allows the later joints
        // to recover a coast after two surveys have been tried.
        const bool surveyAnotherCoast = options.recoverTerrain && !allowLateShoreRecovery && coast.Count("shore_port");
        if ((coast.Count("incomplete_image") || surveyAnotherCoast)
            && recordAuditRejection(MapGenerationStage::ShorePreparation, coast))
            return rejectStructure(std::move(coast));
    }

    if (waterLayout) {
        // Only the relief and road choices use the retry seed. Water
        // provenance, lake/river layout and the traced shore are settled.
        config_.mapRngSeed = cfg.mapRngSeed;
        globalOptions_.cliffDensity = cfg.global.cliffDensity;
        if (cfg.mapRngSeed != waterLayout->mapRngSeed) rng_.Seed(cfg.mapRngSeed);
        DiagLog("GENERATION fixed-water map-seed=%u relief-seed=%u",waterLayout->mapRngSeed,cfg.mapRngSeed);
    }
    InitRegions();
    ReportProgress(65);
    timing.Mark("initialize-regions");
    Issue earlyRegionIssue;
    const bool regionTopologyReady = MakeRegions(options.recoverTerrain,&earlyRegionIssue);
    ReportProgress(70);
    completed(MapGenerationStage::Regions);
    timing.Mark("assemble-regions");
    if (startingAreas_.size() != static_cast<size_t>(cfg.playerCount)) {
        Issue capacity{"starting_area_capacity"};
        capacity.expected = cfg.playerCount;
        capacity.actual = static_cast<int>(startingAreas_.size());
        Audit audit;
        audit.issues.push_back(std::move(capacity));
        recordAuditRejection(MapGenerationStage::Regions,audit);
        result.reason += " (requested " + std::to_string(cfg.playerCount) + " x "
            + std::to_string(cfg.startingArea) + " cells)";
        return rejectStructure(std::move(audit));
    }
    if (!regionTopologyReady) {
        auto audit = earlyRegionIssue.code.empty() ? AuditTerrainConnections(CaptureTerrainConnections(), "regions") : Audit{};
        if (!earlyRegionIssue.code.empty()) audit.issues.push_back(std::move(earlyRegionIssue));
        if (recordAuditRejection(MapGenerationStage::Regions, audit))
            return rejectStructure(std::move(audit));
    }
    // Both the shore witnesses and the primary road belong to the layout.
    // Check them before starts, terrain detail and vegetation use the map.
    const bool checkSpacing = cfg.highwayDensity > 0 && !cfg.editorSelection[0];
    if (checkSpacing || plateauWaterContactsAssembled_ || riverFallWitness_.low >= 0 || !earlyContourPatches_.empty())
    {
        const auto scene = CaptureTerrainConnections();
        const auto spacing = checkSpacing ? HighwaySpacingIssue(scene) : Issue{};
        if (!spacing.code.empty() || !WaterLandformsIntact(scene))
        {
            auto audit = AuditTerrainConnections(scene, "regions");
            if (!spacing.code.empty()) audit.issues.push_back(spacing);
            if (recordAuditRejection(MapGenerationStage::Regions, audit))
                return rejectStructure(std::move(audit));
        }
    }
    if (NeedsInlandConnections()) {
        auto scene = CaptureTerrainConnections();
        std::vector<Issue> links;
        AuditIslandConnections(scene, links);
        if (!links.empty() && PlaceWaterBridges(scene) > 0) {
            EnsureShoreBeach(ShoreBeachCells(scene));
            links.clear();
            AuditIslandConnections(CaptureTerrainConnections(), links);
        }
        if (!links.empty()) {
            Audit disconnected;
            disconnected.issues = std::move(links);
            recordAuditRejection(MapGenerationStage::Regions,disconnected);
            return rejectStructure(std::move(disconnected));
        }
    }

    PreferRaisedStartingPoints();
    timing.Mark("select-raised-starts");
    RecalculateCellAttributes();
    ReportProgress(75);
    timing.Mark("recalculate-starting-surface");

    std::vector<MapGenConnections::Issue> planIssues;
    const auto bankRoutes = ReserveRiverBankRoutes(planIssues);
    const auto checkBankRoutes = [&](const Snapshot& scene, const std::set<XY>& occupied, const char* phase) {
        for (const auto& route : bankRoutes)
        {
            const auto parents = LandRouteParents(scene, route.lower, occupied);
            const bool height = scene.cells.at(route.upper).level == scene.cells.at(route.lower).level + 4;
            const bool connected = height && parents.count(route.upper);
            DiagLog("PLATEAU-CONTACT %s access lower=%d,%d upper=%d,%d connected=%d",
                    phase, route.lower.first, route.lower.second, route.upper.first, route.upper.second, connected);
            if (!connected)
                planIssues.push_back({"river_bank_land_route", route.upper.first, route.upper.second});
        }
    };
    const bool planDry = result.terrain == MapTerrainBranch::Dry;
    const char* routeIssue = planDry ? "dry_land_route" : "starting_point_land_route";
    std::vector<LandRoutes> landRoutes;
    if (!startingPoints_.empty()) {
        const auto scene = CaptureTerrainConnections();
        const auto occupied = OccupiedLandCells(scene);
        std::vector<XY> starts;
        for (const auto& start : startingPoints_) starts.emplace_back(start.coords.X,start.coords.Y);
        std::set<XY> covered;
        for (size_t i = 0; i < starts.size(); ++i) {
            if (!covered.insert(starts[i]).second) continue;
            LandRoutes routes;
            routes.origin = starts[i];
            const auto reachable = LandRouteParents(scene,routes.origin,occupied);
            // A map can intentionally have separate landmasses. Preserve
            // the paths that actually join starts on the same wheel network.
            for (const auto at : starts) {
                if (reachable.count(at) && covered.insert(at).second) routes.destinations.push_back(at);
            }
            const auto& startCell = scene.cells.at(routes.origin);
            if (startCell.level >= scene.baseLevel + 4) {
                // Reserve an actual lower landing for this connected group.
                // Separately generated islands may remain disconnected. A
                // player's own raised floor must still have a way down.
                auto landing = reachable.end();
                int nearest = (std::numeric_limits<int>::max)();
                for (auto candidate = reachable.begin(); candidate != reachable.end(); ++candidate) {
                    const auto at = candidate->first;
                    const auto& floor = scene.cells.at(at);
                    if (floor.ramp || floor.level > startCell.level - 4 || !IsDryIslandCell(scene, floor)) continue;
                    const int gap = std::abs(at.first - routes.origin.first) + std::abs(at.second - routes.origin.second);
                    if (gap < nearest) { nearest = gap; landing = candidate; }
                }
                if (landing == reachable.end()) {
                    planIssues.push_back({"starting_plateau_no_descent",routes.origin.first,routes.origin.second,
                        startCell.tile,-1,startCell.level-4,startCell.level});
                } else {
                    routes.destinations.push_back(landing->first);
                    DiagLog("START-PLATEAU-DESCENT start=%d,%d level=%d landing=%d,%d level=%d",
                        routes.origin.first,routes.origin.second,startCell.level,landing->first.first,landing->first.second,
                        scene.cells.at(landing->first).level);
                }
            }
            if (planDry && i == 0 && !placedRamps_.empty())
            {
                // Take a pair of nearby landings from the actual ramp surface.
                // The selected anchors remain fixed through relief and vegetation.
                for (const auto& ramp : placedRamps_)
                {
                    XY lower{}, upper{};
                    constexpr int reach = 12;
                    int lowerDistance = reach + 1, upperDistance = reach + 1;
                    for (const auto& entry : reachable)
                    {
                        const auto& at = entry.first;
                        const int distance = std::abs(at.first - ramp.x) + std::abs(at.second - ramp.y);
                        const auto& cell = scene.cells.at(at);
                        if (distance > reach || cell.ramp || scene.shapes.count(cell.tile))
                            continue;
                        if (cell.level == ramp.level - 4 && distance < lowerDistance)
                        {
                            lower = at;
                            lowerDistance = distance;
                        }
                        if (cell.level == ramp.level && distance < upperDistance)
                        {
                            upper = at;
                            upperDistance = distance;
                        }
                    }
                    if (lowerDistance <= reach && upperDistance <= reach)
                    {
                        routes.destinations.push_back(lower);
                        routes.destinations.push_back(upper);
                        DiagLog("DRY-RAMP anchors=(%d,%d)-(%d,%d) route-origin=(%d,%d)",
                                lower.first, lower.second, upper.first, upper.second,
                                routes.origin.first, routes.origin.second);
                        break;
                    }
                }
            }
            if (routes.destinations.empty()) continue;
            const auto path = routes.Reserve(reachable);
            protectedLandRouteCells_.insert(path.begin(),path.end());
            for (const auto at : path)
                WorkAt(at.first,at.second).Byte(69) = 1;
            landRoutes.push_back(std::move(routes));
        }
    }
    if (std::any_of(planIssues.begin(), planIssues.end(), [](const Issue& issue) {
        return issue.code == "starting_plateau_no_descent";
    })) {
        Audit inaccessible;
        inaccessible.issues = std::move(planIssues);
        recordAuditRejection(MapGenerationStage::Regions, inaccessible);
        return rejectStructure(std::move(inaccessible));
    }
    timing.Mark("reserve-land-routes");
    AddTechBuildings();
    RecalculateCellAttributes();
    ReportProgress(80);
    ReportProgress(85);
    completed(MapGenerationStage::StartingContent);
    timing.Mark("tech-buildings");

    // Test only the sparse footprint of accepted banks, immediately after
    // each writer. A failure retains the first writer's name and location
    // for the existing layout retry. Timing and terrain use the same name.
    Audit lostContours;
    const auto structureIntact = [&](const char* stage, Issue lost = {}) {
        timing.Mark(stage);
        if (lost.code.empty()) lost = CheckPlannedContours(stage);
        if (lost.code.empty()) return true;
        lostContours.issues.push_back(std::move(lost));
        recordAuditRejection(MapGenerationStage::Hills,lostContours);
        return false;
    };
    if (!structureIntact("plan-land-structure", PlanLandStructure(false)))
        return rejectStructure(std::move(lostContours));
    if (OreBudget() > 0)
        AddTiberium(&protectedLandRouteCells_);
    timing.Mark("ore");
    GenerateOrganicHills();
    if (!structureIntact("organic-relief")) return rejectStructure(std::move(lostContours));
    if (!planDry) {
        if (!structureIntact("late-decoration", AddDecorativeTerrain()))
            return rejectStructure(std::move(lostContours));
    }
    GenerateOrganicHills(true);
    if (!structureIntact("decorative-relief")) return rejectStructure(std::move(lostContours));
    // The placement proofs cover new landforms and ramps. Reopen structural
    // joins only if relief left an actual defect, then finish native style.
    {
        const auto relief = CaptureTerrainConnections();
        const auto audit = AuditTerrainConnections(relief,nullptr);
        if (audit.HardErrors()) RefineConnectedTiles(false,true,0,false,true);
    }
    RefineCliffContours(CliffContourPass::Finish);
    ShapeCliffRampDirections();
    // Survey the native shore before freezing its dry collar for the
    // surface pass. Wet-cliff direction fits can also change cliff corners.
    if (!planDry) {
        const auto coast = CaptureTerrainConnections();
        if (!ShoreStyleRuns(coast,Check(coast)).empty()) RefineConnectedTiles(true,false,0,true,true);
    }
    // Cliffs, bridges and scenic shoreline edits can expose new stretches.
    // Fit those final banks while their beach and decoration are still free.
    if (waterAmount_ || islandLayout)
        RefineConnectedTiles(true,false,0,false,false,ShoreStyleSearch::DirectionLimit);
    RefineCliffContours(CliffContourPass::CliffDirection);
    // The last relief edit merges close small corners and breaks close large
    // pairs after both direction passes, without reopening the wider search.
    RefineCliffContours(CliffContourPass::CornerRepeats);
    if (!structureIntact("finish-native-art")) return rejectStructure(std::move(lostContours));
    PlaceHighwayDamage();
    timing.Mark("highway-damage");

    auto landPlan = CaptureTerrainConnections();
    const auto beach = ShoreBeachCells(landPlan);
    EnsureShoreBeach(beach,&landPlan);
    auto occupied = OccupiedLandCells(landPlan);
    std::optional<StartingTravelRoutes> landTravel;
    if (!resourceApproaches_.empty()) {
        landTravel.emplace(SurveyStartingTravelRoutes(landPlan,occupied));
        if (RefitSharedResources(landPlan,&*landTravel)) {
            // A moved field can also move a pillar. Read the new occupancy
            // and build fresh routes before reserving the approaches.
            landPlan = CaptureTerrainConnections();
            occupied = OccupiedLandCells(landPlan);
            landTravel.emplace(SurveyStartingTravelRoutes(landPlan,occupied));
        }
    }
    auto reserved = protectedLandRouteCells_;
    if (landTravel) {
        // Relief can reroute access to the same deposit. Keep the shortest
        // paths on the settled surface clear of trees and rocks.
        for (size_t i = 0; i < landTravel->fromStarts.size(); ++i) {
            for (const auto& approach : resourceApproaches_)
                if (approach.second & (1u << i))
                    landTravel->wheel.ReserveRoute(landTravel->fromStarts[i],approach.first,reserved);
        }
    }
    {
        CheckStartingPointClearance(landPlan, occupied, planIssues);
        if (planDry)
        {
            const auto wet = std::find_if(landPlan.cells.begin(), landPlan.cells.end(), [&](const auto& entry) {
                const auto art = landPlan.shapes.find(entry.second.tile);
                if (art == landPlan.shapes.end()) return false;
                return art->second.kind == Kind::Water
                    || std::any_of(art->second.frames.begin(), art->second.frames.end(), [&](const Frame& frame) {
                        return frame.sub == entry.second.sub && (frame.terrain == 9 || frame.terrain == 10);
                    });
            });
            if (wet != landPlan.cells.end())
                planIssues.push_back({"dry_structure_water", wet->first.first, wet->first.second, wet->second.tile});
        }
        for (const auto& routes : landRoutes)
        {
            const auto parents = LandRouteParents(landPlan, routes.origin, occupied);
            routes.Check(parents, routeIssue, planIssues);
            if (planIssues.empty())
            {
                const auto paths = routes.Reserve(parents);
                reserved.insert(paths.begin(), paths.end());
            }
        }
        checkBankRoutes(landPlan, occupied, "structure");
        CheckTechAccess(landPlan, occupied, planIssues, &reserved, &landTravel);
        auto audit = AuditTerrainConnections(landPlan, "structure");
        for (auto& issue : planIssues)
            audit.issues.push_back(std::move(issue));
        planIssues.clear();
        if (recordAuditRejection(MapGenerationStage::Hills, audit))
            return rejectStructure(std::move(audit));
    }
    landTravel.reset();
    DiagLog("STRUCTURE frozen cells=%zu foundations=%zu land-destinations=%zu bank-routes=%zu reserved=%zu",
            landPlan.cells.size(), landPlan.foundations.size(), landRoutes.size(),
            bankRoutes.size(), reserved.size());
    ReportProgress(90);
    completed(MapGenerationStage::Hills);
    timing.Mark("prove-land-structure");

    auto surfaceReservations = reserved;
    // Routes reserve space for movement. Flat, unoccupied route cells
    // can still carry surface art with the same movement and build costs.
    std::set<XY> groundRoutes;
    for (const auto at : reserved) {
        const auto* cell = GetCellAt(at.first, at.second);
        if (!cell || !IsPlaceholderTile(cell) || cell->Height || cell->SlopeIndex
            || cell->OverlayTypeIndex >= 0 || occupied.count(at) || beach.count(at)
            || IsWoodBridgeLanding(at.first, at.second) || IsHighWoodBridgeClearance(at.first, at.second))
            continue;
        groundRoutes.insert(at);
    }
    for (const auto& entry : beach) surfaceReservations.insert(entry.first);
    for (const auto& entry : landPlan.cells) {
        const auto road = landPlan.roadShapes.find(entry.second.tile);
        // Rough ground below a cliff back can expose a sealed bank.
        if ((road != landPlan.roadShapes.end() && road->second.family >= 0)
            || MapGenConnections::IsCliffBackCovered(landPlan,entry.first)) {
            surfaceReservations.insert(entry.first);
            groundRoutes.erase(entry.first);
        }
    }
    for (const auto& at : surfaceReservations)
        WorkAt(at.first, at.second).Byte(69) = 1;
    RecalculateCellAttributes();
    FinishRegionPlanning();
    DiagLog("RESOURCES after structure reserved=%zu beach=%zu", surfaceReservations.size(), beach.size());
    PaintSurfacePatterns(surfaceReservations, groundRoutes);
    ScatterSurfaceRocks(surfaceReservations);
    DressDecorativeTerrain(surfaceReservations);
    RebuildVegetation(surfaceReservations);
    PaintMineralGround(beach);
    ReportProgress(95);
    RecalculateCellAttributes();
    PruneTerrainTrees();
    completed(MapGenerationStage::Surface);
    timing.Mark("surface-and-vegetation");

    auto actual = CaptureTerrainConnections();
    CheckStructureProjection(landPlan, actual, planDry, planIssues);
    // Compare the shallow crossing against the finished banks, including
    // relief, vegetation and other bridge decks.
    if (!planDry && planIssues.empty())
    {
        for (const auto& at : reserved)
            actual.cells.at(at).locked = true;
        if (PlaceWaterBridges(actual) > 0)
        {
            EnsureShoreBeach(ShoreBeachCells(actual));
            RecalculateCellAttributes();
            actual = CaptureTerrainConnections();
        }
    }
    timing.Mark("surface-proof-and-water-bridges");
    {
        const auto actualOccupied = OccupiedLandCells(actual);
        std::optional<StartingTravelRoutes> actualTravel;
        CheckStartingPointClearance(actual, actualOccupied, planIssues);
        CheckTechAccess(actual, actualOccupied, planIssues, nullptr, &actualTravel);
        for (const auto& routes : landRoutes)
            routes.Check(LandRouteParents(actual, routes.origin, actualOccupied), routeIssue, planIssues);
        checkBankRoutes(actual, actualOccupied, "final");
        if (!NeedsInlandConnections())
            AuditIslandConnections(actual,planIssues,actualTravel ? &actualTravel->wheel : nullptr);
        AuditResources(actual,planIssues,&actualTravel);
    }
#if RMG_DEV
    if (MapGenTiming::Enabled() && std::any_of(planIssues.begin(),planIssues.end(),
        [](const Issue& issue) { return issue.code == "resource_access"; })) {
        const auto blocked = OccupiedLandCells(actual);
        const WheelNetwork plannedNetwork(landPlan,occupied,true), finishedNetwork(actual,blocked);
        for (const auto& [target,owners] : resourceApproaches_) for (size_t i=0; i<startingPoints_.size(); ++i) {
            if (!(owners & (1u << i))) continue;
            const auto start = startingPoints_[i].coords;
            const XY origin{start.X,start.Y};
            const int arrival = finishedNetwork.Component(target);
            if (arrival >= 0 && arrival == finishedNetwork.Component(origin)) continue;
            const auto routes = plannedNetwork.RoutesFrom(origin);
            DiagLog("RESOURCE-PROOF owner=%zu from=%d,%d to=%d,%d planned=%d final=%d,%d",i,origin.first,origin.second,
                target.first,target.second,plannedNetwork.DistanceAt(routes,target),finishedNetwork.Component(origin),arrival);
            std::set<XY> path;
            plannedNetwork.ReserveRoute(routes,target,path);
            for (const auto at : path) {
                const auto& old = landPlan.cells.at(at);
                const auto& now = actual.cells.at(at);
                if (finishedNetwork.Component(at) == finishedNetwork.Component(origin)
                    || (std::tie(old.tile,old.sub,old.level,old.ramp,old.overlay)
                        == std::tie(now.tile,now.sub,now.level,now.ramp,now.overlay) && !blocked.count(at))) continue;
                DiagLog("RESOURCE-PROOF route=%d,%d tile=%d/%d to=%d/%d level=%d,%d ramp=%d,%d overlay=%d,%d occupied=%d held=%d",
                    at.first,at.second,old.tile,old.sub,now.tile,now.sub,old.level,now.level,old.ramp,now.ramp,
                    old.overlay,now.overlay,blocked.count(at)!=0,surfaceReservations.count(at)!=0);
            }
        }
    }
#endif
    timing.Mark("final-land-routes");
    DecorateWaterTiles();
    completed(MapGenerationStage::WaterDecoration);
    timing.Mark("water-detail");
    // Apply bridge art after the surface is settled. Route calculations use
    // the complete deck across recognized breaks.
    PlaceBridgeDamage(actual);
    timing.Mark("bridge-damage");
    RecheckLowWoodBridgeBenefits();
    timing.Mark("bridge-travel-benefits");
    FinishNativeStraightStrips();
    if (NeedsInlandConnections()) AuditIslandConnections(CaptureTerrainConnections(), planIssues);
    timing.Mark("straight-strip-art");
    Cleanup();
    result.stage = MapGenerationStage::FinalAudit;
    result.audit = Done(std::move(planIssues));
    completed(MapGenerationStage::FinalAudit);
    timing.Mark("final-audit");
    if (recordAuditRejection(MapGenerationStage::FinalAudit, result.audit))
        return result;

    if (config_.startingArea < cfg.startingArea) {
        result.fallback = {MapFallbackMode::SmallerStartingArea, MapGenerationStage::Regions, 1,
            "starting_area_capacity (" + std::to_string(cfg.playerCount) + " players, "
            + std::to_string(cfg.startingArea) + " -> " + std::to_string(config_.startingArea) + " cells each)"};
    }
    result.stage = MapGenerationStage::Complete;
    completed(MapGenerationStage::Complete);
    return result;
}
