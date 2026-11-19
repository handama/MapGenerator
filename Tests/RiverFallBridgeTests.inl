    void RiverFallBridge()
    {
        using F = FrozenRiverFall;
        using MapGenConnections::XY;
        constexpr int middleZ = F::z + 4;
        // Replay the +Y WaterCliffWoodSpan: translate the two complete banks,
        // use its wet slot-5 head and shorten the 29-cell span to four cells.
        constexpr int nearY = 72, farY = 78, headX = 66, deckX = headX + 2;
        constexpr XY outlet{F::upper.x + F::depth, F::bankY + 1};
        constexpr XY inlet{F::lower.x - 1, F::bankY + 1};
        constexpr XY beneathBridge{deckX, F::centerY};
        auto map = MakeFrozenRiverFall();
        if (!map) return;
        LoadRampAttrs(*map);
        // The bank painter expands the four-cell open strip by one wet
        // shore frame on each side. Keep both width-eight mouth sites on
        // that straight section and widen only the middle for the donor banks.
        constexpr int riverCode = 7;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            const bool straight = x >= F::firstX && x <= F::lastX
                && y >= F::bankY + 2 && y <= F::bankY + F::width - 3;
            const bool basin = x >= 60 && x <= 77 && y >= 66 && y <= 86;
            const bool wet = straight || basin;
            cell->IsoTileTypeIndex = wet ? map->waterTileIndex_ : 0;
            map->WorkAt(x, y).data[14] = wet ? riverCode : 0;
        });
        const auto plainWater = [&]() {
            // Keep unadorned open water as a complete single-cell image.
            // The mouth planner expects plain water rather than reef variants.
            ForCells(*map, [&](MapCell* cell, int, int) {
                if (map->IsWaterTile(cell)) {
                    cell->IsoTileTypeIndex = map->waterTileIndex_ + 8;
                    cell->Height = cell->SlopeIndex = 0;
                }
            });
        };
        const bool painted = map->SmoothWaterBody(riverCode, 0, true);
        plainWater();
        const bool closed = painted && map->AuditTerrainConnections().HardErrors() == 0;
        Check(closed, "the frozen river has complete native shores before the two lifts");
        if (!closed) return;
        const bool built = map->BuildRiverFallChain(F::upper, F::lower, F::salt);
        Check(built, "both native waterfall mouths install on the closed shoreline");
        if (!built) return;
        // The mouth stamp uses unadorned placeholder water next to its caps.
        plainWater();

        // Both lifts raise the same upstream apron in places. Give the upper
        // rim a four-cell shelf at the middle datum so the native cliff art
        // can close two separate four-level steps. Only widen unpainted low
        // ground upstream of the donor bridge banks.
        constexpr int shelfRadius = 4, shelfEndX = F::upper.x + F::depth + 2;
        std::vector<MapCell*> shelf;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            if (x > shelfEndX || cell->Level != F::z || !map->IsPlaceholderTile(cell)) return;
            for (int dy = -shelfRadius; dy <= shelfRadius; ++dy) {
                for (int dx = -shelfRadius; dx <= shelfRadius; ++dx) {
                    const auto* high = map->GetCellAt(x + dx, y + dy);
                    if (high && high->Level == F::z + 8) {
                        shelf.push_back(cell);
                        return;
                    }
                }
            }
        });
        for (auto* cell : shelf) cell->Level = middleZ;
        std::printf("RIVER-FALL-BRIDGE shelf cells=%zu\n", shelf.size());
        map->EnforceMaxLevelStep();

        // Join the native caps to the dry walls with the shared terrain passes.
        map->PlaceCliffs();
        map->CorrectCliffTiles();
        map->RepairCliffPieces();
        map->ResolveTerrainSeams();
        map->FinalizeRegionConnections(false);

        std::ifstream donor("MapGenerator/Tests/Fixtures/WoodBridges/reference.txt");
        const int wood = map->woodBridgeSetIndex_;
        int sourceX, sourceY, tile, sub, level;
        bool nearHead = false, farHead = false;
        while (donor >> sourceX >> sourceY >> tile >> sub >> level) {
            if (sourceX < 127 || sourceX > 136) continue;
            const bool nearBank = sourceY >= 63 && sourceY <= 67;
            const bool farBank = sourceY >= 96 && sourceY <= 100;
            if (!nearBank && !farBank) continue;
            const int x = headX + sourceX - 129, y = nearBank ? nearY + sourceY - 65 : farY + sourceY - 96;
            const int cliffSlot = tile - map->shoreTileIndex_;
            if (cliffSlot >= 0 && cliffSlot < 22) tile = map->waterCliffsIndex_ + cliffSlot;
            else if (nearBank && tile == wood + 3) tile = wood + 4;
            else if (tile == 0 && level == 0) tile = map->waterTileIndex_ + 8;
            auto* cell = map->GetCellAt(x, y);
            cell->IsoTileTypeIndex = tile;
            cell->Height = static_cast<uint8_t>(sub);
            cell->Level = level + middleZ;
            if (tile == wood + 4 || tile == wood + 5) {
                const auto* frame = map->TileCellAttrAt(tile, sub);
                if (!frame || !frame->hasFrame) {
                    Check(false, "the shortened span has the donor's native head frames");
                    return;
                }
                cell->Level = middleZ + frame->heightOffset;
                nearHead |= nearBank && sub == 0 && tile == wood + 4;
                farHead |= farBank && sub == 0 && tile == wood + 5;
            }
        }
        Check(donor.eof() && nearHead && farHead, "the published wood-span fixture supplies both native heads");
        if (!donor.eof() || !nearHead || !farHead) return;
        for (int y = nearY + 2; y < farY; ++y) {
            auto* cell = map->GetCellAt(deckX, y);
            cell->OverlayTypeIndex = MapGenWoodBridges::OverlayY;
            cell->OverlayData = 9;
            for (int x = deckX - 1; x <= deckX + 1; ++x) map->WorkAt(x, y).Byte(69) = 1;
        }
        map->placedBridges_.push_back({static_cast<int16_t>(beneathBridge.first), static_cast<int16_t>(beneathBridge.second)});

        const auto waterAt = [&](XY at, int datum) {
            const auto* cell = map->GetCellAt(at.first, at.second);
            return map->IsRiverFallWater(cell) && cell->Level == datum;
        };
        const auto verify = [&](const char* stage, bool requireLandingProtection) {
            const auto scene = map->CaptureTerrainConnections();
            const auto audit = MapGenConnections::Check(scene);
            const auto headAt = [&](int y, int tile) {
                return std::any_of(audit.pieces.begin(), audit.pieces.end(), [&](const auto& piece) {
                    return piece.complete && piece.x == headX && piece.y == y && piece.tile == tile && piece.datum == middleZ;
                });
            };
            const bool mouths = CompleteFrozenRiverMouth(*map, audit, F::upper, middleZ)
                && CompleteFrozenRiverMouth(*map, audit, F::lower, F::z)
                && audit.Count("waterfall_body") == 0 && audit.Count("waterfall_water_plane") == 0;
            const bool shores = std::none_of(audit.issues.begin(), audit.issues.end(), [](const auto& issue) {
                return issue.hard && (issue.code.find("shore_") == 0
                    || issue.code == "cliff_shore_clearance");
            });
            const bool planes = waterAt({F::upper.x - 1, outlet.second}, F::z + 8)
                && waterAt(outlet, middleZ) && waterAt(inlet, middleZ)
                && waterAt({F::lower.x + F::depth, inlet.second}, F::z);
            std::set<XY> reached;
            std::vector<XY> wet;
            if (waterAt(outlet, middleZ)) { reached.insert(outlet); wet.push_back(outlet); }
            constexpr XY directions[] = {{1,0}, {-1,0}, {0,1}, {0,-1}};
            for (size_t i = 0; i < wet.size(); ++i) for (const auto& d : directions) {
                const XY next{wet[i].first + d.first, wet[i].second + d.second};
                if (waterAt(next, middleZ) && reached.insert(next).second) wet.push_back(next);
            }
            const bool joined = reached.count(inlet) && reached.count(beneathBridge);
            const bool chain = map->riverFallWitness_.low == F::z && map->RiverFallChainIntact(scene, stage);

            bool bridge = headAt(nearY, wood + 4) && headAt(farY, wood + 5);
            const auto overlays = std::count_if(scene.cells.begin(), scene.cells.end(), [](const auto& entry) {
                return MapGenWoodBridges::Overlay(entry.second.overlay);
            });
            bridge &= overlays == farY - nearY - 2;
            for (int y = nearY + 2; y < farY; ++y) for (int x = deckX - 1; x <= deckX + 1; ++x) {
                const auto* cell = map->GetCellAt(x, y);
                bridge &= cell && cell->Level == middleZ && cell->SlopeIndex == 0
                    && cell->OverlayTypeIndex == (x == deckX ? MapGenWoodBridges::OverlayY : -1)
                    && (x != deckX || cell->OverlayData == 9) && map->BridgeWalkLevel(cell) == middleZ + 4
                    && (y == nearY + 2 || map->IsWaterTile(cell));
            }
            bridge &= std::none_of(audit.issues.begin(), audit.issues.end(), [&](const auto& issue) {
                return issue.hard && (issue.code.find("wood_bridge_") == 0 || (issue.piece >= 0
                    && scene.shapes.at(audit.pieces[issue.piece].tile).kind == MapGenConnections::Kind::WoodBridge));
            });
            bool landings = true, protectedLandings = true;
            for (int y : {nearY - 1, farY + 2}) for (int x = deckX - 1; x <= deckX + 1; ++x) {
                const auto* cell = map->GetCellAt(x, y);
                protectedLandings &= map->IsWoodBridgeLanding(x, y);
                landings &= cell && cell->Level == middleZ + 4 && !cell->SlopeIndex && cell->OverlayTypeIndex < 0
                    && !(cell->AltFlags & AltCellFlags_ContainsBuilding) && !map->IsCliffFamilyTile(cell)
                    && !map->IsRiverFallWater(cell) && !MapGenConnections::IsCliffBackCovered(scene, {x,y});
            }
            for (const auto& object : map->terrainObjects_) {
                const int x = object.coords.X, y = object.coords.Y;
                if (x < deckX - 1 || x > deckX + 1) continue;
                if (y >= nearY + 2 && y < farY) bridge = false;
                else if (y == nearY - 1 || y == farY + 2) landings = false;
                else continue;
                std::printf("RIVER-FALL-BRIDGE %s occupied (%d,%d) %s\n", stage, x, y,
                    object.typeName ? object.typeName : "<unnamed>");
            }
            const auto hardIn = [&](int minX, int minY, int maxX, int maxY) {
                return static_cast<int>(std::count_if(audit.issues.begin(), audit.issues.end(), [&](const auto& issue) {
                    return issue.hard && issue.x >= minX && issue.x <= maxX && issue.y >= minY && issue.y <= maxY;
                }));
            };
            // Include each cap's rim and the neighboring shore frames, as
            // well as both bridge banks and their dry approaches.
            const auto rimHard = [&](const F::Site& site) {
                return hardIn(site.x - 4, site.y - 3, site.x + F::depth + 2, site.y + site.width + 2);
            };
            const int upperHard = rimHard(F::upper), lowerHard = rimHard(F::lower);
            const int bridgeHard = hardIn(deckX - 8, nearY - 2, deckX + 8, farY + 4);
            const bool localClean = upperHard == 0 && lowerHard == 0 && bridgeHard == 0;
            const int hard = audit.HardErrors();
            std::printf("RIVER-FALL-BRIDGE %s mouths=%d shores=%d planes=%d joined=%d wet=%zu chain=%d bridge=%d landings=%d protected=%d rim_hard=%d/%d bridge_hard=%d hard=%d\n",
                stage, mouths, shores, planes, joined, wet.size(), chain, bridge, landings, protectedLandings,
                upperHard, lowerHard, bridgeHard, hard);
            const bool passed = mouths && shores && planes && joined && chain && bridge && landings && localClean && hard == 0
                && (!requireLandingProtection || protectedLandings);
            if (!passed || std::strcmp(stage, "input") == 0 || std::strcmp(stage, "done") == 0) {
                const auto path = std::filesystem::path("MapGenerator/Release/RiverFallBridgeQA") / stage;
                WriteConnectionState(*map, path.string() + ".state");
                std::ofstream(path.string() + ".json") << audit.Json();
            }
            Check(mouths && shores && planes && joined, "both falls retain their native shores and share the bridged wet reach");
            Check(chain, "the recorded waterfall chain passes the production wet-route audit");
            Check(bridge && landings, "both native bridge heads and their three dry landing lanes remain traversable");
            Check(!requireLandingProtection || protectedLandings, "the shared stages reserve all six bridge landing cells");
            Check(localClean, "both native waterfall rims and the wood bridge neighborhood remain free of hard connection errors");
            Check(hard == 0, "the complete frozen waterfall and bridge map passes every hard connection check");
            return passed;
        };

        map->RecalculateCellAttributes();
        if (!verify("input", false)) return;
        map->CreateHills();
        verify("hills", true);
        map->CreateLATs();
        verify("lats", true);
        map->RecalculateCellAttributes();
        map->PruneTerrainTrees();
        map->Cleanup();
        verify("cleanup", true);
        map->Done();
        verify("done", true);
    }
