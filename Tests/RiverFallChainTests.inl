    struct FrozenRiverFall
    {
        using Site = RandomMapGenerator::RiverFallSite;
        static constexpr int z = 4, firstX = 28, lastX = 118, bankY = 72, width = 8, depth = 4;
        static constexpr int centerY = bankY + width / 2;
        static constexpr Site upper{48, bankY, width, 0}, lower{88, bankY, width, 0};
        static constexpr uint32_t salt = 0xFA115u;
    };

    std::unique_ptr<RandomMapGenerator> MakeFrozenRiverFall(int board = 80)
    {
        using F = FrozenRiverFall;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(123u, 0, 100, 50);
        cfg.overrideMapWidth = cfg.overrideMapHeight = board;
        cfg.roadDensity = 0;
        LoadTheaterFixture(*map, 0);
        const bool ready = map->GenerateMapBody(cfg) && map->waterTileIndex_ >= 0 && map->waterFamily4Base_[0] >= 0;
        Check(ready, "temperate river-fall fixture loads its native water and mouth tiles");
        if (!ready) return {};
        map->baseLevel_ = F::z;
        map->genCode_ = 1;
        // Frozen six-cell wet strip flowing in +X. Both mouths use the
        // four-cell-deep native family-0 layout.
        const int offset = (board - 80) / 2;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            x -= offset;
            y -= offset;
            const bool water = x >= F::firstX && x <= F::lastX && y > F::bankY && y < F::bankY + F::width - 1;
            cell->IsoTileTypeIndex = water ? map->waterTileIndex_ + 8 : 0;
            cell->Level = F::z;
            cell->Height = cell->SlopeIndex = cell->OverlayData = cell->AltFlags = 0;
            cell->OverlayTypeIndex = -1;
        });
        return map;
    }

    bool CompleteFrozenRiverMouth(const RandomMapGenerator& map, const MapGenConnections::Audit& audit,
        const FrozenRiverFall::Site& site, int datum)
    {
        // The eight-cell opening uses two-cell caps on either side of
        // single, wide and single body images.
        constexpr std::pair<int, int> images[] = {{0, 4}, {2, 2}, {3, 3}, {5, 2}, {6, 1}};
        for (const auto [offset, slot] : images) {
            const int tile = map.waterFamily4Base_[site.family] + slot - 1;
            const bool found = std::any_of(audit.pieces.begin(), audit.pieces.end(), [&](const auto& piece) {
                return piece.complete && piece.x == site.x && piece.y == site.y + offset
                    && piece.datum == datum && piece.tile == tile;
            });
            if (!found) return false;
        }
        return true;
    }

    void CheckFrozenRiverFallRouteEdits(const RandomMapGenerator& map, const MapGenConnections::Snapshot& reference)
    {
        using F = FrozenRiverFall;
        using MapGenConnections::Snapshot;
        using MapGenConnections::XY;
        constexpr int middle = F::z + 4, wetY = F::bankY + 1;
        const int water = map.waterTileIndex_ + 8;
        const bool intact = map.riverFallWitness_.low == F::z && map.WaterLandformsIntact(reference);
        Check(intact, "the recorded chain passes the water-landform guard used by bridge placement and repair");
        if (!intact) return;

        const auto reject = [&](const Snapshot& trial, const char* name, const char* message) {
            const auto audit = MapGenConnections::Check(trial);
            const bool mouths = CompleteFrozenRiverMouth(map, audit, F::upper, middle)
                && CompleteFrozenRiverMouth(map, audit, F::lower, F::z)
                && audit.Count("waterfall_body") == 0 && audit.Count("waterfall_water_plane") == 0;
            const bool accepted = map.WaterLandformsIntact(trial);
            Check(mouths, "the route control preserves both native mouths and their adjacent water planes");
            Check(!accepted, message);
            std::printf("RIVER-FALL-ROUTE %s mouths=%d accepted=%d\n", name, mouths, accepted);
        };

        // Cut one cross-section at the bridge's X coordinate. Both endpoints
        // stay wet, and the upstream half still has more than 18 wet cells.
        auto cut = reference;
        constexpr int cutX = (F::upper.x + F::lower.x) / 2;
        bool open = true;
        for (int y = wetY; y < F::bankY + F::width - 1; ++y) {
            auto& cell = cut.cells.at({cutX, y});
            open &= cell.tile == water && cell.sub == 0 && cell.level == middle;
            cell.tile = 0;
        }
        Check(open, "the cross-section edit cuts all six cells of open middle water");
        reject(cut, "middle-cut", "the guard rejects a divided middle reach with two intact mouths");

        // Route around each fall on dry land outside the stamped shore frames.
        // The bypass changes datum once, so a same-level flood alone misses it.
        for (const auto& site : {F::upper, F::lower}) {
            auto bypass = reference;
            const bool upper = site.x == F::upper.x;
            const int low = upper ? middle : F::z;
            const int beforeX = site.x - 3, afterX = site.x + F::depth + 2;
            constexpr int bank = F::bankY - 3;
            const auto openAt = [&](XY at, int level) {
                const auto& cell = reference.cells.at(at);
                return cell.tile == water && cell.sub == 0 && cell.level == level;
            };
            bool path = openAt({beforeX, wetY}, low + 4) && openAt({afterX, wetY}, low);
            const auto addWater = [&](XY at, int level) {
                auto& cell = bypass.cells.at(at);
                path &= cell.tile == 0 && cell.sub == 0 && cell.ramp == 0;
                cell.tile = water;
                cell.level = level;
            };
            for (int x = beforeX; x <= afterX; ++x)
                addWater({x, bank}, x < site.x ? low + 4 : low);
            for (int y = bank + 1; y < wetY; ++y) {
                addWater({beforeX, y}, low + 4);
                addWater({afterX, y}, low);
            }
            Check(path, "the bypass connects both water levels through cells that were flat dry land");
            reject(bypass, upper ? "upper-bypass" : "lower-bypass",
                "the guard rejects an uninterrupted wet path around a complete fall across two datums");
        }
    }

    void RiverFallMixedDirections()
    {
        using F = FrozenRiverFall;
        auto map = MakeFrozenRiverFall();
        if (!map) return;
        LoadRampAttrs(*map);
        constexpr F::Site lower{85, 105, 8, 2};
        constexpr int riverCode = 7;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            const bool water = (x >= 28 && x <= 90 && y >= 74 && y <= 77)
                || (x >= 87 && x <= 90 && y >= 74 && y <= 125);
            cell->IsoTileTypeIndex = water ? map->waterTileIndex_ : 0;
            map->WorkAt(x, y).data[14] = water ? riverCode : 0;
        });
        const auto useOpenWater = [&] {
            ForCells(*map, [&](MapCell* cell, int, int) {
                if (map->IsWaterTile(cell)) {
                    cell->IsoTileTypeIndex = map->waterTileIndex_ + 8;
                    cell->Height = cell->SlopeIndex = 0;
                }
            });
        };
        const bool painted = map->BuildWaterShore(riverCode, 0, true);
        useOpenWater();
        const bool built = painted && map->BuildRiverFallChain(F::upper, lower, F::salt);
        Check(built, "two different native mouth orientations build on the same turning river");
        if (!built) return;
        useOpenWater();
        map->EnforceMaxLevelStep();
        map->PlaceCliffs();
        map->CorrectCliffTiles();
        map->RepairCliffPieces();
        map->ResolveTerrainSeams();
        map->FinalizeRegionConnections(false);
        const auto scene = map->CaptureTerrainConnections();
        const auto audit = map->AuditTerrainConnections(scene, "mixed-directions");
        const bool connected = map->RiverFallChainIntact(scene);
        std::printf("RIVER-FALL-MIXED families=%d,%d levels=%d,%d,%d connected=%d hard=%d\n",
            F::upper.family, lower.family, F::z + 8, F::z + 4, F::z, connected, audit.HardErrors());
        Check(connected && audit.HardErrors() == 0, "the complete native cliffs and the three wet planes survive the turn");
        const std::filesystem::path output("MapGenerator/Release/WaterfallQA/mixed-directions");
        std::filesystem::create_directories(output);
        WriteConnectionState(*map, output / "turning-river.state");
        std::ofstream(output / "turning-river.json") << audit.Json();
    }

    void CheckFrozenWideRiverFall()
    {
        using F = FrozenRiverFall;
        using MapGenConnections::XY;
        constexpr int board = 200, offset = (board - 80) / 2;
        constexpr F::Site site{F::upper.x + offset, F::upper.y + offset, F::width, F::upper.family};
        auto map = MakeFrozenRiverFall(board);
        if (!map) return;

        RandomMapGenerator::RiverFallPlan plan;
        const bool surveyed = map->PlanRiverFall(site, plan);
        Check(surveyed, "the broad dry fixture preserves the native site survey");
        if (!surveyed) return;
        for (const auto at : plan.raised)
            map->GetCellAt(at.first, at.second)->Level = plan.low + 4;
        const bool stamped = map->BuildRiverFallMouth(site, plan.low);
        Check(stamped, "the broad dry fixture constructs the native mouth");
        if (!stamped) return;

        // Leave a low gap between the bearing area and an existing broad
        // deck. The contour has to make a real same-level dry connection.
        constexpr XY terrace{site.x - 28, site.y + 33};
        for (int y = terrace.second - 16; y <= terrace.second + 16; ++y)
            for (int x = terrace.first - 14; x <= terrace.first + 14; ++x)
                map->GetCellAt(x, y)->Level = plan.low + 4;
        const auto reachesTerrace = [&](const auto& bearing) {
            const auto highDry = [&](XY at) {
                const auto* cell = map->GetCellAt(at.first, at.second);
                return cell && cell->Level == plan.low + 4
                    && (map->IsPlaceholderTile(cell) || map->IsGreenGroundTile(cell));
            };
            std::vector<XY> floor;
            std::set<XY> seen;
            for (const auto at : bearing)
                if (highDry(at) && seen.insert(at).second) floor.push_back(at);
            for (size_t i = 0; i < floor.size(); ++i) {
                if (floor[i] == terrace) return true;
                for (const XY step : {XY{1,0}, XY{-1,0}, XY{0,1}, XY{0,-1}}) {
                    const XY at{floor[i].first + step.first, floor[i].second + step.second};
                    if (highDry(at) && seen.insert(at).second) floor.push_back(at);
                }
            }
            return false;
        };
        const auto bearing = plan.raised;
        Check(!reachesTerrace(bearing), "the former highland starts detached at the same elevation");
        map->ExtendRiverFallHighland(site, plan, nullptr, F::salt);
        const auto added = plan.raised.size() - bearing.size();
        const bool joined = reachesTerrace(bearing);
        Check(added >= 2300, "the waterfall grows a dry landform on the scale of a normal large plateau");
        Check(joined, "the broad waterfall landform and neighbouring deck have a continuous dry floor");
        std::printf("WATERFALL-HIGHLAND-WIDE required=%zu added=%zu joined=%d\n", bearing.size(), added, joined);
    }

    void CheckFrozenStackedHighland(RandomMapGenerator& map)
    {
        using F = FrozenRiverFall;
        int bankDepth[3] = {};
        size_t dry = 0;
        ForCells(map, [&](MapCell* cell, int x, int y) {
            if (cell->Level != F::z + 8 || (!map.IsPlaceholderTile(cell) && !map.IsGreenGroundTile(cell))) return;
            ++dry;
            if (x < F::firstX || x >= F::upper.x) return;
            const int section = 3 * (x - F::firstX) / (F::upper.x - F::firstX);
            const int distance = (std::max)(F::bankY + 1 - y, y - (F::bankY + F::width - 2));
            bankDepth[section] = (std::max)(bankDepth[section], distance);
        });
        Check(dry >= 500, "the upper river has a substantial dry highland beyond the required banks");
        Check(*std::min_element(std::begin(bankDepth), std::end(bankDepth)) > 10,
            "the upper cliff is free to leave the river along the full reach");
        Check(*std::max_element(std::begin(bankDepth), std::end(bankDepth)) >
            *std::min_element(std::begin(bankDepth), std::end(bankDepth)) + 2,
            "the upper highland has varying setbacks along its raised reach");
        std::printf("WATERFALL-HIGHLAND-STACKED dry=%zu setbacks=%d,%d,%d\n",
            dry, bankDepth[0], bankDepth[1], bankDepth[2]);
    }

    void RiverFallChain()
    {
        CheckFrozenWideRiverFall();
        using F = FrozenRiverFall;
        using Site = F::Site;
        using Plan = RandomMapGenerator::RiverFallPlan;
        constexpr auto upper = F::upper, lower = F::lower;
        constexpr int z = F::z, depth = F::depth, bankY = F::bankY, centerY = F::centerY;
        constexpr CellStruct object{static_cast<int16_t>(upper.x + 1), centerY};
        constexpr uint32_t salt = F::salt;

        auto map = MakeFrozenRiverFall();
        if (!map) return;
        const bool built = map->BuildRiverFallChain(upper, lower, salt);
        Check(built, "two native falls build on the frozen straight river");
        if (built) {
            CheckFrozenStackedHighland(*map);
            const auto wet = [&](int x, int y, int level) {
                const auto* cell = map->GetCellAt(x, y);
                return map->IsRiverFallWater(cell) && cell->Level == level;
            };
            const auto wetRun = [&](int from, int to, int level) {
                for (int x = from; x <= to; ++x) if (!wet(x, centerY, level)) return false;
                return true;
            };
            Check(wetRun(F::firstX, upper.x - 1, z + 8), "the upstream wet run rises to z+8");
            Check(wetRun(lower.x + depth, F::lastX, z), "the downstream wet run remains at z");
            bool middle = wetRun(upper.x + depth, lower.x - 1, z + 4);
            for (int y = bankY + 1; y < centerY; ++y)
                middle = middle && wet(upper.x + depth, y, z + 4) && wet(lower.x - 1, y, z + 4);
            Check(middle, "the upper outlet and lower inlet share the contiguous z+4 wet run");

            const auto scene = map->CaptureTerrainConnections();
            const auto audit = MapGenConnections::Check(scene);
            Check(CompleteFrozenRiverMouth(*map, audit, upper, z + 4) && CompleteFrozenRiverMouth(*map, audit, lower, z)
                && audit.Count("waterfall_body") == 0,
                "each mouth has its full native cap and body assembly at the intended datum");
            CheckFrozenRiverFallRouteEdits(*map, scene);

            auto island = MakeFrozenRiverFall();
            if (island) {
                const int side = island->size_.workSide;
                island->sourceIslandLabels_.assign(static_cast<size_t>(side) * side, 1);
                RandomMapGenerator::RiverCourse islandCourse;
                islandCourse.islandSource = true;
                for (int x = F::firstX; x <= F::lastX; ++x) islandCourse.stations.emplace_back(x, centerY);
                const bool islandBuilt = island->BuildRiverFallChain(upper, lower, salt, false, &islandCourse);
                const auto islandScene = island->CaptureTerrainConnections();
                Check(islandBuilt && island->RiverFallChainIntact(islandScene),
                    "independent island banks preserve both native mouths and three wet reaches");
                Check(std::equal(islandScene.cells.begin(), islandScene.cells.end(), scene.cells.begin(),
                    [](const auto& left, const auto& right) {
                        return left.first == right.first && left.second.level == right.second.level;
                    }), "island and inland waterfalls share the same shelf in identical dry terrain");
            }

            map->waterAmount_ = 60;
            map->InitRegions();
            map->NormalizeTerrainDatum();
            Check(map->riverFallWitness_.low == 0
                && map->RiverFallChainIntact(map->CaptureTerrainConnections()),
                "normalizing terrain also moves the existing waterfall chain's datum");
            map->regionStageAttempt_ = 1;
            map->RestoreRegionStageCheckpoint();
            Check(map->riverFallWitness_.low == z
                && map->RiverFallChainIntact(map->CaptureTerrainConnections()),
                "retry restores the waterfall chain with the original terrain");
            map->NormalizeTerrainDatum();
            Check(map->riverFallWitness_.low == 0
                && map->RiverFallChainIntact(map->CaptureTerrainConnections()),
                "normalization after retry moves the chain exactly once");
        }

        auto blocked = MakeFrozenRiverFall();
        if (!blocked) return;
        // PlanRiverFall accepts this terrain object. The mouth stamp checks
        // the object footprint when the upstream mouth is installed second.
        blocked->terrainObjects_.emplace_back(object, "QA_RIVER_FALL_LOCK");
        const auto saveBytes = [](const void* source, size_t size) {
            std::vector<unsigned char> bytes(size);
            std::memcpy(bytes.data(), source, size);
            return bytes;
        };
        const auto cells = saveBytes(blocked->cellPool_, size_t(blocked->GetCellCount()) * sizeof(MapCell));
        const auto work = saveBytes(blocked->GetWorkCells(), size_t(blocked->GetWorkCellCount()) * sizeof(WorkCell));
        const auto rng = saveBytes(&blocked->RNG(), sizeof(R250Random));
        const auto globalRng = saveBytes(&blocked->globalRng_, sizeof(R250Random));
        const auto decoration = blocked->decorativeTerrain_;
        const auto apron = blocked->waterfallApron_;
        const bool rejected = !blocked->BuildRiverFallChain(upper, lower, salt);
        Check(rejected, "an occupied second mouth rejects the entire fall chain");
        const auto sameBytes = [](const auto& saved, const void* live) {
            return std::memcmp(saved.data(), live, saved.size()) == 0;
        };
        const bool restored = sameBytes(cells, blocked->cellPool_) && sameBytes(work, blocked->GetWorkCells())
            && sameBytes(rng, &blocked->RNG()) && sameBytes(globalRng, &blocked->globalRng_)
            && decoration == blocked->decorativeTerrain_ && apron == blocked->waterfallApron_;
        Check(restored, "second-mouth failure restores terrain, work cells, RNG, decoration and apron for both mouths");
        if (!rejected || !restored) return;

        // Replay the stages on the restored fixture to prove the blocker
        // leaves the first stamp and the second site's replan viable.
        const auto stamp = [&](const Site& site, const Plan& plan) {
            for (const auto& xy : plan.raised) blocked->GetCellAt(xy.first, xy.second)->Level = plan.low + 4;
            return blocked->BuildWaterfallMouth(site.x, site.y, site.family, site.width - 4, plan.low, blocked->genCode_);
        };
        Plan head, foot;
        const bool initiallyPlanned = blocked->PlanRiverFall(upper, head) && blocked->PlanRiverFall(lower, foot)
            && head.low == z && foot.low == z;
        Check(initiallyPlanned, "both sites pass initial planning with the second-mouth object present");
        if (!initiallyPlanned) return;
        // Reserve both the upstream crest and the flat approach on the
        // middle plane as the chain does before it commits the lower fall.
        std::set<MapGenConnections::XY> bearing(foot.raised.begin(), foot.raised.end());
        bearing.insert(head.raised.begin(), head.raised.end());
        for (int x = upper.x - 3; x < upper.x + depth + 3; ++x)
            for (int y = upper.y - 3; y < upper.y + upper.width + 3; ++y) bearing.emplace(x, y);
        foot.raised.assign(bearing.begin(), bearing.end());
        const bool firstStamped = stamp(lower, foot);
        Check(firstStamped, "the downstream mouth installs before the second-mouth collision");
        if (!firstStamped) return;
        const bool replanned = blocked->PlanRiverFall(upper, head) && head.low == z + 4;
        Check(replanned, "the upstream site still plans on the raised middle plane");
        if (replanned) Check(!stamp(upper, head), "the second native mouth stamp encounters the terrain object");
    }
