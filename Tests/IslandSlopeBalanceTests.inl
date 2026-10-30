    void IslandSlopeFrozenReplay()
    {
        const auto input=std::filesystem::path("MapGenerator/Release/ShoreDiversityFeedback/IslandSlopes");
        const auto output=std::filesystem::path("MapGenerator/Release/IslandSlopeBalance/frozen-v1");
        std::filesystem::create_directories(output);
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(mix(251179750u^0xB7E15162u),0,100,100);
        cfg.global=map->RollGlobalOptions(mix(251179750u^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=cfg.global.waterAmount=cfg.waterAmount=100;
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.landType=RmLandType::Inland;cfg.playerCount=2;cfg.connectivity=64;
        cfg.SetEditorControls(83,37,false,100);
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the frozen island slope field initializes");LoadRampAttrs(*map);
        Check(ReplayConnectionState(*map,input/"capture-104-148-water.state",true,true)==0,"the original frozen water is legal");
        const auto before=map->CaptureTerrainConnections();
        const unsigned islandSeed=RandomMapGenerator::CoordHash(104,148,cfg.mapRngSeed^0x57A7E2u);
        Check(map->GrowConnectedMicro(104,148,2,islandSeed,120,false),"the frozen water creates a compact footing before the ramp assembly");
        Check(map->AuditTerrainConnections().HardErrors()==0,"the wider temporary island has complete native low shore");
        RandomMapGenerator::s_bDiagLogEnabled=true;RandomMapGenerator::s_diagDir_=std::filesystem::absolute(output).wstring()+L"/";
        const int built=map->BuildCoastalCliffs(1,104,148,80,&before);
        RandomMapGenerator::s_bDiagLogEnabled=false;
        const auto scene=map->CaptureTerrainConnections();
        const auto audit=MapGenConnections::Check(scene);int front=0,back=0;
        for(const auto& p:audit.pieces) {
            const auto& shape=scene.shapes.at(p.tile);
            if(p.complete && shape.kind==MapGenConnections::Kind::Ramp){front+=shape.slot<=4;back+=shape.slot>=5;}
        }
        WriteConnectionState(*map,output/"after.state");std::ofstream(output/"after.json")<<audit.Json();
        std::printf("ISLAND-FROZEN built=%d front=%d back=%d hard=%d\n",built,front,back,audit.HardErrors());
        Check(built>0 && front>0 && audit.HardErrors()==0,"the same frozen island receives a complete legal front-facing coastal ramp");
    }
