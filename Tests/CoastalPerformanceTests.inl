    // Opt-in benchmark: the editor's stage order, with validation and state
    // serialization outside the generation timer. Run one process at a time.
    void CoastalPerformance()
    {
        if(std::getenv("RMG_BENCH_WATER_STAGE")){WaterCliff220Stage();return;}
        if(std::getenv("RMG_BENCH_CONNECTIVITY_HOTSPOT")){ConnectivityPerformance();return;}
        const auto output=std::filesystem::path("MapGenerator/Release/CoastalPerformance");
        std::filesystem::create_directories(output);
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        const char* selected=std::getenv("RMG_BENCH_SEED");
        const char* repeats=std::getenv("RMG_BENCH_REPEATS");
        const char* road=std::getenv("RMG_BENCH_ROADS");
        const int count=repeats?(std::max)(1,std::atoi(repeats)):1;
        const std::vector<uint32_t> seeds=selected?std::vector<uint32_t>{static_cast<uint32_t>(std::strtoul(selected,nullptr,10))}
            :std::vector<uint32_t>{216004203u,52791u,9137319u,220227671u};
        const std::vector<int> densities=road?std::vector<int>{std::atoi(road)}:std::vector<int>{0,70,100};
        for(uint32_t seed:seeds) {
            for(int density:densities) {
                uint64_t expected=0;
                for(int repeat=0;repeat<count;++repeat) {
                    const auto started=GetTickCount64();
                    auto map=std::make_unique<RandomMapGenerator>();
                    auto settings=map->GetSettings();settings.MinTiberium=settings.MaxTiberium=0;
                    settings.VegetationMinimums.assign(5,37);settings.VegetationMaximums.assign(5,37);map->SetSettings(settings);
                    auto cfg=Config(mix(seed^0xB7E15162u),0,100,100);
                    cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
                    cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=100;
                    cfg.overrideMapWidth=80;cfg.overrideMapHeight=seed==216004203u?80:120;
                    cfg.landType=RmLandType::Inland;cfg.playerCount=2;cfg.connectivity=64;cfg.oreDensity=0;
                    if(const char* water=std::getenv("RMG_BENCH_WATER"))cfg.global.waterAmount=cfg.waterAmount=std::clamp(std::atoi(water),0,100);
                    if(const char* players=std::getenv("RMG_BENCH_PLAYERS"))cfg.playerCount=std::clamp(std::atoi(players),2,8);
                    cfg.SetEditorControls(83,37,false,density);
                    const auto measure=[&](const char* stage,auto run) {
                        const auto t=GetTickCount64();run();
                        std::printf("COAST-PERF seed=%u roads=%d repeat=%d stage=%s ms=%llu\n",seed,density,repeat,stage,GetTickCount64()-t);
                        if(const char* stages=std::getenv("RMG_BENCH_STAGES")) {
                            std::filesystem::create_directories(stages);
                            WriteConnectionState(*map,std::filesystem::path(stages)/(std::to_string(seed)+"-"+stage+".state"));
                        }
                    };
                    measure("resources",[&]{LoadTheaterFixture(*map,0);});
                    measure("initialize",[&]{Check(map->GenerateMapBody(cfg),"coastal benchmark initializes");LoadRampAttrs(*map);});
                    measure("water",[&]{map->GenerateSpecialTerrain();});
                    measure("decorate",[&]{map->PrepareWaterShores();});
                    measure("regions",[&]{map->InitRegions();map->MakeRegions();});
                    measure("objects",[&]{map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();});
                    measure("hill-connections",[&]{map->RefineConnectedTiles(false);});
                    measure("decorations",[&]{map->AddDecorativeTerrain();});
                    measure("roads",[&]{map->CreateDirtRoads();});
                    measure("hill-surface",[&]{map->GenerateOrganicHills();});
                    measure("lat-scatter",[&]{map->PrepareLATDensities();map->ScatterLATBlobs();map->ResetLATDensityFields();map->ScatterRocks();});
                    measure("micro-decoration",[&]{map->AddDecorativeTerrain();map->GenerateOrganicHills(true);map->DressDecorativeTerrain();});
                    measure("lat-connections",[&]{map->RefineCliffContours();map->RefineConnectedTiles(true,false,0,true);map->EnsureShoreBeach();});
                    measure("lat-roads",[&]{map->CreateDirtRoads();});
                    measure("vegetation",[&]{map->RebuildVegetation();});
                    measure("finish",[&]{map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();});
                    const auto total=GetTickCount64()-started;
                    const auto name=std::to_string(seed)+"-roads-"+std::to_string(density);
                    const auto audit=map->AuditTerrainConnections();
                    const auto hash=Fingerprint(*map);
                    if(repeat)Check(hash==expected,"repeated benchmark preserves deterministic terrain");
                    expected=hash;
                    Check(audit.HardErrors()==0,"the complete benchmark output satisfies every hard terrain constraint");
                    WriteConnectionState(*map,output/(name+".state"));
                    std::ofstream(output/(name+".json"))<<audit.Json();
                    std::printf("COAST-TOTAL seed=%u roads=%d repeat=%d width=%d height=%d ms=%llu hash=%llu hard=%d\n",
                        seed,density,repeat,cfg.overrideMapWidth,cfg.overrideMapHeight,total,hash,audit.HardErrors());
                }
            }
        }
    }

    bool ReadWaterCliffCapture(RandomMapGenerator& map, const std::filesystem::path& path)
    {
        std::ifstream in(path, std::ios::binary);
        const auto read=[&](auto& value){in.read(reinterpret_cast<char*>(&value),sizeof(value));};
        uint32_t magic=0,rngSize=0,count=0,objects=0,starts=0,bridges=0;int side=0;
        read(magic);read(rngSize);read(map.baseLevel_);read(map.genCode_);read(side);read(map.random25Flag_);
        const bool layout = in && magic==0x57434631 && rngSize==sizeof(R250Random) && side==map.size_.workSide;
        Check(layout, "frozen water-cliff input matches the generator layout");
        if (!layout) return false;
        read(map.rng_);in.read(reinterpret_cast<char*>(map.workCells_),side*side*sizeof(WorkCell));read(count);
        for(uint32_t i=0;i<count;++i){MapCell cell;read(cell);auto* target=map.GetCellAt(cell.MapCoords&0xffff,static_cast<uint32_t>(cell.MapCoords)>>16);if(!target){Check(false,"captured cell remains in the map");return false;}*target=cell;}
        read(count);map.decorativeTerrain_.resize(count);in.read(reinterpret_cast<char*>(map.decorativeTerrain_.data()),count);
        read(count);map.riverChannelMask_.resize(count);in.read(reinterpret_cast<char*>(map.riverChannelMask_.data()),count);
        read(objects);read(starts);read(bridges);
        const bool complete = in && !objects && !starts && !bridges;
        Check(complete, "the frozen water-cliff capture has work data with no external objects");
        return complete;
    }

    void WaterCliff220Stage()
    {
        const char* selectedOutput=std::getenv("RMG_BENCH_WATER_OUT");
        const auto output=std::filesystem::path(selectedOutput?selectedOutput:"MapGenerator/Release/WaterCliff220Stage");
        std::filesystem::create_directories(output);
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        const char* selectedSeed=std::getenv("RMG_BENCH_SEED");
        const uint32_t seed=selectedSeed?static_cast<uint32_t>(std::strtoul(selectedSeed,nullptr,10)):220227671u;
        auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
        settings.MinTiberium=settings.MaxTiberium=0;settings.VegetationMinimums.assign(5,37);settings.VegetationMaximums.assign(5,37);map->SetSettings(settings);
        auto cfg=Config(mix(seed^0xB7E15162u),0,100,100);
        cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=100;
        if(const char* water=std::getenv("RMG_BENCH_WATER"))cfg.global.waterAmount=cfg.waterAmount=std::clamp(std::atoi(water),0,100);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.landType=RmLandType::Inland;cfg.playerCount=2;cfg.connectivity=64;cfg.oreDensity=0;
        if(const char* players=std::getenv("RMG_BENCH_PLAYERS"))cfg.playerCount=std::clamp(std::atoi(players),2,8);
        cfg.SetEditorControls(83,37,false,100);
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"220 water cliff stage initializes");LoadRampAttrs(*map);
        const char* selectedInput=std::getenv("RMG_BENCH_WATER_INPUT");
        if (!ReadWaterCliffCapture(*map, selectedInput ? std::filesystem::path(selectedInput) : output/"actual-before.bin")) return;
        WriteConnectionState(*map,output/"before.state");
        const auto start=GetTickCount64();map->PlaceWaterCliffs();
        int wet=0;ForCells(*map,[&](MapCell* c,int,int){wet+=c->IsoTileTypeIndex>=map->waterCliffsIndex_ && c->IsoTileTypeIndex<map->waterCliffsIndex_+28;});
        const auto audit=map->AuditTerrainConnections();WriteConnectionState(*map,output/"after.state");
        std::ofstream(output/"after.json")<<audit.Json();
        std::printf("WATER-STAGE seed=%u stage-ms=%llu wet=%d hard=%d\n",seed,GetTickCount64()-start,wet,audit.HardErrors());
        Check(audit.HardErrors()==0,"the actual 220 water cliff stage retains whole-map native constraints");
    }

    void ConnectivityPerformance()
    {
        const auto output=std::filesystem::path("MapGenerator/Release/ConnectivityPerformance");
        std::filesystem::create_directories(output);
        const uint32_t seed=37684046u;
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
        settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
        auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);
        cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;
        cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.landType=RmLandType::Inland;
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=50;
        const auto start=GetTickCount64();
        const auto measure=[&](const char* stage,auto run) {
            std::printf("CONNECTIVITY-PERF START %s\n",stage);const auto tick=GetTickCount64();run();
            std::printf("CONNECTIVITY-PERF END %s ms=%llu\n",stage,GetTickCount64()-tick);
        };
        measure("initialize",[&]{LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"connectivity hotspot initializes");LoadRampAttrs(*map);});
        measure("water",[&]{map->GenerateSpecialTerrain();});
        measure("decorate",[&]{map->PrepareWaterShores();});
        measure("regions-init",[&]{map->InitRegions();});
        measure("regions-shape",[&]{map->RebuildRegionBodies();map->NormalizeTerrainDatum();map->TrimUnwallableCliffRim();map->BuildCliffPlateaus();map->SmoothCliffShape();map->TrimUnwallableCliffRim();map->EnforceMaxLevelStep();});
        measure("ramps",[&]{map->ReseedRegions();map->ConnectRegions();map->FixCliffLevels();map->PlaceRiverbankRamps();map->EnsurePlateauReachability();});
        measure("cliffs",[&]{map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->ResolveTerrainSeams();});
        measure("connections",[&]{map->FillGreenPlaceholders();map->FinalizeRegionConnections();});
        WriteConnectionState(*map,output/"before-water-cliffs.state");
        measure("water-cliffs",[&]{map->PlaceWaterCliffs();});
        measure("wood-bridges",[&]{map->PlaceHighWoodBridges(true);});
        measure("low-bridges",[&]{map->PlaceLowBridges();});
        measure("low-bridges-repeat",[&]{map->PlaceLowBridges();});
        measure("objects",[&]{map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();});
        measure("hill-connections",[&]{map->RefineConnectedTiles(false);});
        measure("decorations",[&]{map->AddDecorativeTerrain();});
        WriteConnectionState(*map,output/"before-roads.state");
        measure("roads",[&]{map->CreateDirtRoads();});
        measure("organic-hills",[&]{map->GenerateOrganicHills();});
        measure("lat",[&]{ReplayLegacySurface(*map);});
        measure("finish",[&]{map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();});
        const auto audit=map->AuditTerrainConnections();WriteConnectionState(*map,output/"final.state");
        std::ofstream(output/"final.json")<<audit.Json();
        std::printf("CONNECTIVITY-PERF TOTAL ms=%llu hard=%d hash=%llu\n",GetTickCount64()-start,audit.HardErrors(),Fingerprint(*map));
        Check(audit.HardErrors()==0,"the complete connectivity hotspot output satisfies every hard constraint");
    }
