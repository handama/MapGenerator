#include "pch.h"
#include "MapGen.h"
#include "MapGenTiming.h"

#include <algorithm>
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
            if (cell == scene.cells.end() || cell->second.level != center->second.level
                || !IsBuildableStartingSurface(scene,cell->second) || cell->second.overlay >= 0 || occupied.count(at)
                || scene.roadShapes.count(cell->second.tile)
                || (withinArea && startAreaMask_[at.first + size_.workSide*at.second] != withinArea))
            {
                if (obstruction) *obstruction = at;
                return false;
            }
        }
    return true;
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
                // The planner permits level pavement along the outer edge.
                // A later road pass must leave the building apron clear.
                const bool pavedApron = scene.roadShapes.count(cell.tile)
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

        // The actual ramp and its landings have passed. Keep the whole path
        // clear through later contour variation, hills and surface detail.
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
        if (startHillFlats_.empty()) startHillFlats_.assign(GetWorkCellCount(), 0);
        for (const auto& at : protectedLandRouteCells_)
        {
            WorkAt(at.first, at.second).Byte(69) = 1;
            WorkAt(at.first, at.second).Byte(71) = 1;
            startHillFlats_[at.first + size_.workSide * at.second] = 1;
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

MapGenerationResult RandomMapGenerator::GenerateMap(const MapGenConfig& cfg,
                                                     const MapGenerationOptions& options)
{
    const auto sink = progressSink_;
    auto* context = progressContext_;
    auto result = GenerateMapAttempt(cfg, options, cfg.mapRngSeed, false);
    const auto needsRecovery = [&] {
        return result.stage != MapGenerationStage::Initialize && result.audit.HardErrors() > 0;
    };
    if (!options.recoverTerrain || !needsRecovery()) return result;

    // Keep the traced water for ordinary cliff and shore repairs. On
    // islands, a missing through road can be a property of the original
    // sea channels. Give the early bridge planner another initial coast
    // with the same sea, relief, and starting-area settings.
    auto alternate = cfg;
    const bool designCoreHighway = result.audit.Count("highway_core_missing") != 0;
    const bool islandLayout = UsesIslandWaterLayout(cfg.landType);
    const bool rerollIslandCoast = islandLayout
        && (designCoreHighway || result.stage == MapGenerationStage::ShorePreparation || !primaryIslandRelief_.empty()
            || result.audit.Count("island_link_missing") || result.audit.Count("island_link_forbidden"));
    const auto onlyRoadFailures = [](const Audit& audit) {
        return audit.HardErrors() == audit.Count("highway_core_missing") + audit.Count("highway_parallel_spacing");
    };
    const bool keepWater = !rerollIslandCoast && !result.audit.Count("starting_area_capacity")
        && (cfg.waterAmount >= 70 || onlyRoadFailures(result.audit));
    alternate.mapRngSeed += 0x9E3779B9u;
    DiagLog("GENERATION recovery=alternate map-seed=%u after=%s", alternate.mapRngSeed, result.reason.c_str());
    SetProgressSink(sink, context);
    result = GenerateMapAttempt(alternate, options, cfg.mapRngSeed, false, designCoreHighway, keepWater ? &cfg : nullptr);
    result.terrainAttempt = 1;
    if (!needsRecovery() || result.audit.Count("starting_area_capacity")) return result;

    // Keep the selected water plan if the remaining problem is a highway.
    // Where there is no required cliff crossing, simplify the relief.
    auto conservative = cfg;
    const bool keepCliffsForHighway = cfg.highwayDensity > 50 && !cfg.editorSelection[0];
    if (rerollIslandCoast) conservative.mapRngSeed = alternate.mapRngSeed + 0x9E3779B9u;
    if (!keepCliffsForHighway && !islandLayout) conservative.global.cliffDensity = 0;
    DiagLog("GENERATION recovery=conservative-water map-seed=%u after=%s", conservative.mapRngSeed, result.reason.c_str());
    SetProgressSink(sink, context);
    result = GenerateMapAttempt(conservative, options, cfg.mapRngSeed, true, keepCliffsForHighway,
        !rerollIslandCoast && (keepWater || onlyRoadFailures(result.audit)) ? &cfg : nullptr);
    result.terrainAttempt = 2;
    return result;
}

MapGenerationResult RandomMapGenerator::GenerateMapAttempt(const MapGenConfig& cfg,
    const MapGenerationOptions& options, uint32_t requestedSeed, bool conservativeRelief, bool designCoreHighway,
    const MapGenConfig* waterLayout)
{
    MapGenTiming::Steps timing("generation");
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
    if (explicitExtent && (cfg.overrideMapWidth <= 4 || cfg.overrideMapHeight <= 12
        || cfg.overrideMapWidth > 2048 - cfg.overrideMapHeight))
        return refuseInitialization("Invalid map extent (width > 4, height > 12, width + height <= 2048 required)");
    if (cfg.landType < RmLandType::Archipelago || cfg.landType > RmLandType::Mountainous)
        return refuseInitialization("Unsupported terrain mode");
    if (cfg.playerCount < 0 || cfg.playerCount > MapGenControls::MaximumPlayers
        || (cfg.playerCount > 0 && cfg.startingArea < MapGenControls::MinimumStartingArea))
        return refuseInitialization("Invalid starting area size or player count");
    if (cfg.theater != 0 && cfg.theater != 1)
        return refuseInitialization("Unsupported theater");
    if (!GenerateMapBody(waterLayout ? *waterLayout : cfg))
        return refuseInitialization("Map initialization refused the requested size");

    const bool islandLayout = UsesIslandWaterLayout(cfg.landType);
    designCoreCliffCrossing_ = designCoreHighway && NeedsHighwayCliffCrossing();
    rejectedHighwayGradeSites_.clear();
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
    completed(MapGenerationStage::Initialize);
    timing.Mark("initialize");

    PlanStartingDistribution(requestedSeed);
    if (islandLayout)
    {
        GenerateTerrain();
        result.terrain = MapTerrainBranch::Ocean;
    }
    else if (GetWaterAmount() != 0)
    {
        GenerateSpecialTerrain(waterLayout || !conservativeRelief);
        result.terrain = MapTerrainBranch::InlandWater;
    }
    completed(MapGenerationStage::Terrain);
    timing.Mark("initial-water");

    PrepareWaterShores();
    ReportProgress(55);
    ReportProgress(60);
    completed(MapGenerationStage::ShorePreparation);
    timing.Mark("prepare-shores");
    if (islandLayout) {
        auto coast = Check(CaptureTerrainConnections());
        // A truncated shore piece has no legal port for a later bridge or
        // cliff. Recover the native coast here, before rebuilding any relief.
        if (coast.Count("incomplete_image") && recordAuditRejection(MapGenerationStage::ShorePreparation,coast))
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
    MakeRegions();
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
    // Both the shore witnesses and the primary road belong to the layout.
    // Check them before starts, terrain detail and vegetation use the map.
    const bool needsCore = RequiresCoreHighway();
    const bool checkSpacing = cfg.highwayDensity > 0 && !cfg.editorSelection[0];
    if (checkSpacing || plateauWaterContactsAssembled_ || riverFallWitness_.low >= 0)
    {
        const auto scene = CaptureTerrainConnections();
        const bool lacksCore = needsCore && !FindBalancedHighway(scene,NeedsHighwayCliffCrossing()).Balanced();
        const auto spacing = checkSpacing ? HighwaySpacingIssue(scene) : Issue{};
        if (lacksCore || !spacing.code.empty() || !WaterLandformsIntact(scene))
        {
            auto audit = AuditTerrainConnections(scene, "regions");
            if (lacksCore) audit.issues.push_back({"highway_core_missing",0,0,-1,-1,30,0});
            if (!spacing.code.empty()) audit.issues.push_back(spacing);
            if (recordAuditRejection(MapGenerationStage::Regions, audit))
                return rejectStructure(std::move(audit));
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
            if (startHillFlats_.empty()) startHillFlats_.assign(GetWorkCellCount(),0);
            protectedLandRouteCells_.insert(path.begin(),path.end());
            for (const auto at : path) {
                WorkAt(at.first,at.second).Byte(69) = 1;
                startHillFlats_[at.first+size_.workSide*at.second] = 1;
            }
            landRoutes.push_back(std::move(routes));
        }
    }
    timing.Mark("reserve-land-routes");
    AddTechBuildings();
    RecalculateCellAttributes();
    ReportProgress(80);
    ReportProgress(85);
    completed(MapGenerationStage::StartingContent);
    timing.Mark("tech-buildings");

    PlanLandStructure();
    timing.Mark("plan-land-structure");
    if (!planDry)
        AddDecorativeTerrain(); // Retry small landforms on the settled relief.
    timing.Mark("late-decoration");
    GenerateOrganicHills(true);
    timing.Mark("decorative-relief");
    // The placement proofs cover new landforms and ramps. Reopen structural
    // joins only if relief left an actual defect, then finish native style.
    {
        const auto relief = CaptureTerrainConnections();
        const auto audit = AuditTerrainConnections(relief,nullptr);
        if (audit.HardErrors()) RefineConnectedTiles(false);
    }
    RefineCliffContours(true);
    // Cliff shaping is the last relief edit. Survey the finished native
    // shore here, before its dry collar and wheel routes are frozen for ore.
    if (!planDry) {
        const auto coast = CaptureTerrainConnections();
        if (!ShoreStyleRuns(coast,Check(coast)).empty()) RefineConnectedTiles(true,false,0,true);
    }
    timing.Mark("finish-native-art");
    PlaceHighwayDamage();
    timing.Mark("highway-damage");

    auto landPlan = CaptureTerrainConnections();
    const auto beach = ShoreBeachCells(landPlan);
    if (!beach.empty())
    {
        EnsureShoreBeach(beach);
        landPlan = CaptureTerrainConnections();
    }
    auto reserved = protectedLandRouteCells_;
    {
        const auto occupied = OccupiedLandCells(landPlan);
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
        auto audit = AuditTerrainConnections(landPlan, "structure");
        for (auto& issue : planIssues)
            audit.issues.push_back(std::move(issue));
        planIssues.clear();
        if (recordAuditRejection(MapGenerationStage::Hills, audit))
            return rejectStructure(std::move(audit));
    }
    DiagLog("STRUCTURE frozen cells=%zu foundations=%zu land-destinations=%zu bank-routes=%zu reserved=%zu",
            landPlan.cells.size(), landPlan.foundations.size(), landRoutes.size(),
            bankRoutes.size(), reserved.size());
    ReportProgress(90);
    completed(MapGenerationStage::Hills);
    timing.Mark("prove-land-structure");

    auto surfaceReservations = reserved;
    for (const auto& entry : beach)
        surfaceReservations.insert(entry.first);
    // Paving participates in the relief solve. Reserve the resulting road
    // surface for ore and decoration after all of its grades are settled.
    for (const auto& entry : landPlan.cells) {
        const auto art = landPlan.roadShapes.find(entry.second.tile);
        if (art != landPlan.roadShapes.end() && art->second.family >= 0)
            surfaceReservations.insert(entry.first);
        // The structural audit allows clear ground under a cliff back.
        // Painting a rough LAT there can expose an otherwise sealed bank.
        else if (MapGenConnections::IsCliffBackCovered(landPlan,entry.first))
            surfaceReservations.insert(entry.first);
    }
    for (const auto& at : surfaceReservations)
        WorkAt(at.first, at.second).Byte(69) = 1;
    RecalculateCellAttributes();
    AddTiberium(&surfaceReservations);
    FinishRegionPlanning();
    DiagLog("RESOURCES after structure reserved=%zu beach=%zu", surfaceReservations.size(), beach.size());
    timing.Mark("ore");
    PaintSurfacePatterns(surfaceReservations);
    DressDecorativeTerrain(surfaceReservations);
    RebuildVegetation(surfaceReservations);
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
        const auto occupied = OccupiedLandCells(actual);
        CheckStartingPointClearance(actual, occupied, planIssues);
        for (const auto& routes : landRoutes)
            routes.Check(LandRouteParents(actual, routes.origin, occupied), routeIssue, planIssues);
        checkBankRoutes(actual, occupied, "final");
    }
    AuditIslandConnections(actual, planIssues);
    AuditResources(actual,planIssues);
    timing.Mark("final-land-routes");
    DecorateWaterTiles();
    completed(MapGenerationStage::WaterDecoration);
    timing.Mark("water-detail");
    Cleanup();
    result.stage = MapGenerationStage::FinalAudit;
    result.audit = Done(std::move(planIssues));
    completed(MapGenerationStage::FinalAudit);
    timing.Mark("final-audit");
    if (recordAuditRejection(MapGenerationStage::FinalAudit, result.audit))
        return result;

    result.stage = MapGenerationStage::Complete;
    completed(MapGenerationStage::Complete);
    return result;
}
