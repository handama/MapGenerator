    void IslandSlopeFrozenReplay()
    {
        const auto input=std::filesystem::path("MapGenerator/Tests/Fixtures/WaterCliffs/251179750-water100-ramp-island-input.bin");
        const auto output=std::filesystem::path("MapGenerator/Release/IslandSlopeBalance/frozen-v1");
        std::filesystem::create_directories(output);
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(mix(251179750u^0xB7E15162u),0,100,100);
        cfg.global=map->RollGlobalOptions(mix(251179750u^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=cfg.global.waterAmount=cfg.waterAmount=100;
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.landType=RmLandType::Inland;cfg.playerCount=2;cfg.connectivity=64;
        cfg.SetEditorControls(83,37,false,100);
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the frozen island slope field initializes");LoadRampAttrs(*map);
        if (!ReadWaterCliffCapture(*map, input)) return;
        Check(map->AuditTerrainConnections().HardErrors()==0,"the original frozen water is legal");
        const auto before=map->CaptureTerrainConnections();
        std::set<std::tuple<int, int, int>> existingRamps;
        for (const auto& piece : MapGenConnections::Check(before).pieces)
            if (before.shapes.at(piece.tile).kind == MapGenConnections::Kind::Ramp)
                existingRamps.emplace(piece.x, piece.y, piece.tile);
        const unsigned islandSeed=RandomMapGenerator::CoordHash(104,148,cfg.mapRngSeed^0x57A7E2u);
        Check(map->GrowConnectedMicro(104,148,2,islandSeed,180,false),"the frozen water creates a compact footing before the ramp assembly");
        Check(map->AuditTerrainConnections().HardErrors()==0,"the wider temporary island has complete native low shore");
        map->config_.mapRngSeed ^= 2u; // Select the first front kit on the same prepared island.
        RandomMapGenerator::s_bDiagLogEnabled=true;RandomMapGenerator::s_diagDir_=std::filesystem::absolute(output).wstring()+L"/";
        const int built=map->BuildCoastalCliffs(1,104,148,80,&before);
        RandomMapGenerator::s_bDiagLogEnabled=false;
        const auto scene=map->CaptureTerrainConnections();
        const auto audit=MapGenConnections::Check(scene);int front=0,back=0;
        for(const auto& p:audit.pieces) {
            const auto& shape=scene.shapes.at(p.tile);
            if(p.complete && shape.kind==MapGenConnections::Kind::Ramp
                && !existingRamps.count({p.x,p.y,p.tile})) {
                front+=shape.slot<=4;back+=shape.slot>=5;
            }
        }
        WriteConnectionState(*map,output/"after.state");std::ofstream(output/"after.json")<<audit.Json();
        std::printf("ISLAND-FROZEN built=%d front=%d back=%d hard=%d\n",built,front,back,audit.HardErrors());
        Check(built>0 && front>0 && audit.HardErrors()==0,"the same frozen island receives a complete legal front-facing coastal ramp");
    }

    void StartingCliffExitLayout()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(77193,0,100,31);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        LoadTheaterFixture(*map,0);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"the starting cliff outlet fixture initializes");
            return;
        }
        LoadRampAttrs(*map);
        map->sourceIslandLabels_.assign(map->GetWorkCellCount(),1);
        const auto catalogue = map->CaptureTerrainConnections();
        const auto measure = [&](XY first,int firstSlope,int firstWidth,XY second,int secondSlope,int secondWidth) {
            auto board = catalogue;
            std::map<XY,Cell> terrain;
            for (int x = 90; x <= 110; ++x) for (int y = 90; y <= 110; ++y)
                terrain.emplace(XY{x,y},Cell{0,0,board.baseLevel+4});
            const auto add = [&](XY origin,int slope,int width) {
                const auto recipe = NativeCliffRamp(map->slopeSetPiecesIndex_,map->rampBaseIndex_,slope,width);
                for (const auto& flank : recipe.flanks) for (const auto& frame : board.shapes.at(flank.tile).frames)
                    terrain[{origin.first+flank.x+frame.x,origin.second+flank.y+frame.y}]
                        = {flank.tile,frame.sub,board.baseLevel+frame.z,frame.ramp};
                const auto smooth = std::find_if(board.surfaceRamps->begin(),board.surfaceRamps->end(),[&](const auto& item) {
                    return item.first.first >= map->rampSmoothIndex_ && item.first.first < map->rampSmoothIndex_+12
                        && item.second == slope;
                });
                Check(smooth != board.surfaceRamps->end(),"the theatre exposes smoothed art for this slope");
                for (const auto& frame : recipe.tread) {
                    const auto art = smooth == board.surfaceRamps->end() ? XY{recipe.treadTile,0} : smooth->first;
                    terrain[{origin.first+frame.x,origin.second+frame.y}]
                        = {art.first,art.second,board.baseLevel+frame.z,frame.ramp};
                }
            };
            add(first,firstSlope,firstWidth);
            add(second,secondSlope,secondWidth);
            board.cells.Assign(TerrainCells::Entries(terrain.begin(),terrain.end()));
            return map->MeasurePrimaryIslandRamps(board,1);
        };
        const auto narrow = measure({72,97},1,0,{122,97},3,0);
        Check(narrow.count == 2 && narrow.treadLanes == 0 && !narrow.MeetsWidth(),
            "two touching native flanks still expose a zero-width outlet");
        const auto mixed = measure({72,97},1,1,{122,97},3,2);
        Check(mixed.count == 2 && mixed.treadLanes == 3 && mixed.MeetsWidth() && mixed.MeetsDistribution(),
            "one and two inserted treads average 1.5 after terrain smoothing");
        const auto aligned = measure({72,97},3,2,{122,97},3,2);
        Check(aligned.MeetsWidth() && aligned.spread && !aligned.MeetsDistribution(),
            "distant outlets on one facing direction fail the direction rule");
        const auto corner = measure({147,88},1,2,{146,112},3,2);
        Check(corner.MeetsWidth() && !corner.spread && !corner.MeetsDistribution(),
            "outlets on different faces can still be clustered around one corner");

        auto crest = catalogue;
        TerrainCells::Entries crestCells;
        for (int x = 90; x <= 100; ++x) for (int y = 90; y <= 96; ++y) {
            if (x == 95 && y != 90 && y != 96) continue;
            const int level = crest.baseLevel + (x == 95 && y == 90 ? 3 : 4);
            crestCells.push_back({{x,y}, Cell{0,0,level}});
        }
        crest.cells.Assign(std::move(crestCells));
        const BridgeBankAreas highGround(crest, [&](XY at) {
            return crest.cells.at(at).level >= crest.baseLevel + 4;
        });
        std::set<XY> pinned;
        highGround.ReserveRoutes(crest, {{91,91}}, {{99,91}}, pinned);
        Check(pinned.count({91,91}) && pinned.count({99,91}) && pinned.count({95,96})
            && !pinned.count({95,90}) && !pinned.count({90,95}),
            "the reserved ramp approach stays on the crest and leaves surrounding ground editable");

        auto bent = catalogue;
        RandomMapGenerator::PrimaryIslandDraft draft;
        draft.island = 1;
        const auto recipe = NativeCornerRamp(map->slopeSetPiecesIndex_,CliffTurn::SouthWest,{110,100},5,6);
        for (const auto& flank : recipe.flanks) for (const auto& frame : bent.shapes.at(flank.tile).frames)
            bent.cells[{flank.x+frame.x,flank.y+frame.y}] =
                {flank.tile,frame.sub,bent.baseLevel+frame.z,frame.ramp};
        for (const auto& frame : recipe.tread) {
            const XY at{frame.x,frame.y};
            const Cell cell{map->rampBaseIndex_+frame.ramp-1,0,bent.baseLevel+frame.z,frame.ramp};
            bent.cells[at] = cell;
            draft.edits.emplace_back(at,cell);
        }
        const auto flexible = map->PrimaryIslandCornerRelief(bent,draft);
        Check(flexible.count({107,102}) && flexible.count({108,103})
            && !flexible.count({107,103}) && !flexible.count({107,97}) && !flexible.count({112,103}),
            "both ordinary fan edges can receive relief while the diagonal and through treads remain available");
    }

    void NativeIslandOrientations()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(77193, 0, 100, 90);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        LoadTheaterFixture(*map, 0);
        if (!map->GenerateMapBody(cfg)) {
            Check(false, "the native island tests initialize");
            return;
        }
        LoadRampAttrs(*map);
        const auto fillWater = [&] {
            map->decorativeTerrain_.clear();
            map->decorativeIslands_ = 0;
            ForCells(*map, [&](MapCell* cell, int x, int y) {
                cell->IsoTileTypeIndex = map->WaterFillTile();
                cell->Height = cell->SlopeIndex = cell->Level = 0;
                cell->OverlayTypeIndex = -1;
                cell->AltFlags = 0;
                map->WorkAt(x, y).Byte(69) = map->WorkAt(x, y).Byte(71) = 0;
            });
        };
        // These are the starts of the four actual ramp assemblies. A full
        // water field gives each preferred side equal room to be selected.
        const int firstRampSlot[] = {3, 1, 8, 5};
        for (unsigned direction = 0; direction < 4; ++direction) {
            fillWater();
            uint32_t seed = 1;
            while ((RandomMapGenerator::CoordHash(seed, cfg.global.seed04C, 0x57A7E2u) >> 16) % 4 != direction) ++seed;
            map->config_.mapRngSeed = seed;
            const int built = map->PlaceNativeIslands(1, true);
            const auto scene = map->CaptureTerrainConnections();
            auto proof = MapGenConnections::Check(scene);
            const int expected = map->slopeSetPiecesIndex_ + firstRampSlot[direction] - 1;
            bool hasRamp = false;
            for (const auto& entry : scene.cells) {
                if (map->decorativeTerrain_.empty()
                    || !(map->decorativeTerrain_[entry.first.first + map->size_.workSide * entry.first.second] & WaterCliffIslandMark)) continue;
                hasRamp |= entry.second.tile == expected;
                AuditIslandShoreCell(scene, entry.first, entry.second, proof);
            }
            if (built!=1 || !hasRamp || proof.HardErrors())
                std::printf("native island direction=%u expected-tile=%d built=%d ramp=%d hard=%d\n",
                    direction,expected,built,hasRamp,proof.HardErrors());
            Check(built == 1 && hasRamp && proof.HardErrors() == 0,
                "the chosen cardinal slope direction has its actual ramp and a closed native shoreline");
        }
        fillWater();
        const int smallCount = map->PlaceNativeIslands(4, false);
        const auto scene = map->CaptureTerrainConnections();
        const auto proof = MapGenConnections::Check(scene);
        CheckShoreIslandOutlines(*map,scene,4);
        const bool narrow = std::any_of(proof.pieces.begin(), proof.pieces.end(), [&](const Placement& piece) {
            const auto& shape = scene.shapes.at(piece.tile);
            return shape.kind == Kind::Shore && (shape.width == 1 || shape.height == 1);
        });
        Check(smallCount == 4 && map->decorativeIslands_ == 4 && narrow && proof.HardErrors() == 0,
            "the open-water field also accepts four complete small shore islands");

        map->RefineConnectedTiles(true,false,0,true);
        const auto styled = map->CaptureTerrainConnections();
        CheckShoreIslandOutlines(*map,styled,4);
        Check(std::all_of(scene.cells.begin(),scene.cells.end(),[&](const auto& entry) {
            return !entry.second.builtIsland
                || IsDryIslandCell(scene,entry.second) == IsDryIslandCell(styled,styled.cells.at(entry.first));
        }),"shoreline styling preserves the dry footprint of placed small islands");
    }
