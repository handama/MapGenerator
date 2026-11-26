    void RaisedCliffPocket264919312()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,78);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=64;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the reported four-cell coastal pocket initializes");LoadRampAttrs(*map);
        const auto fixtures=std::filesystem::path("MapGenerator/Tests/Fixtures/ReliefShapeFeedback/baseline-20261030-135304/before-264919312");
        const std::vector<XY> targets{{33,91},{34,91},{32,92},{33,92}};
        for(const char* name:{"264919312-hill-connections.state","final.state"}) {
            ReplayConnectionState(*map,fixtures/name,true,true);
            const auto original=map->CaptureTerrainConnections();const auto before=CheckScene(original);
            Check(before.Count("cliff_ground_plane")==4,"the immutable four-cell failure is rejected by the shared whole-map checker");
            for(const auto at:targets) {
                std::vector<XY> group;
                Check(EnclosedCliffGroundPlane(original,at,&group)==0 && group.size()==4,
                    "all four reported cells belong to the same independently proven low-side pocket");
            }
            Check(EnclosedCliffGroundPlane(original,{36,93})<0,"a genuine neighbouring upper plateau keeps its elevation");
            auto protectedScene=original;protectedScene.cells.at(targets.front()).locked=true;
            const auto protectedBefore=protectedScene.cells;
            Repair(protectedScene,16,1,RepairScope::Cliffs);
            bool unchanged=true;
            for(const auto at:targets)unchanged&=protectedScene.cells.at(at).level==protectedBefore.at(at).level;
            Check(unchanged,"a protected cell prevents a partial lowering of the same connected pocket");
            Check(map->RepairCoastalContacts()>0,"the original frozen pocket repairs without regenerating its coastline");
            for(const auto at:targets)Check(map->GetCellAt(at.first,at.second)->Level==0,"every reported outside square returns to the low plane");
            Check(map->AuditTerrainConnections().HardErrors()==0,"the repaired original complete map satisfies all hard terrain constraints");
        }
        ReplayConnectionState(*map,fixtures/"264919312-objects.state",true,true);
        Check(map->GetCellAt(33,92)->IsoTileTypeIndex==map->shoreTileIndex_+27 && map->GetCellAt(33,92)->Height==3,
            "the frozen refinement input still contains the original sparse back piece");
        map->RefineConnectedTiles(false);
        for(const auto at:targets)Check(map->GetCellAt(at.first,at.second)->Level==0,"retiring sparse backs settles the entire low-side component atomically");
        Check(map->AuditTerrainConnections().HardErrors()==0,"the exact original refinement replay retains a legal complete map");
        const auto output=std::filesystem::path("MapGenerator/Release/ReliefShapeFeedback");
        std::filesystem::create_directories(output);
        WriteConnectionState(*map,output/"264919312-pocket-repaired.state");
        std::ofstream(output/"264919312-pocket-repaired.json")<<map->AuditTerrainConnections().Json();
    }
