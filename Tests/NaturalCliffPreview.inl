    void NaturalCliffRectanglePreview()
    {
        auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);Prepare(*map,42);
        map->terrainObjects_.clear();map->structures_.clear();map->decorativeTerrain_.clear();map->plannedCliffExits_.clear();
        map->config_.connectivity=0;map->baseLevel_=0;map->globalOptions_.cliffDensity=100;
        const int cx=map->size_.mapWidth,cy=map->size_.mapHeight;
        ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;
            c->Level=std::abs(x-cx)<=13 && std::abs(y-cy)<=9?4:0;c->OverlayTypeIndex=-1;c->AltFlags=0;});
        const auto output=std::filesystem::path("MapGenerator/Release/NaturalCliffDevelopment");
        std::filesystem::create_directories(output);
        const auto random=map->RNG();map->VaryCliffRuns();
        auto expected=random,actual=map->RNG();Check(expected.Next()==actual.Next(),"natural cliff shaping preserves the main random stream");
        map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->RepairRampCliffCorners();map->RefineConnectedTiles(false);
        const auto audit=map->AuditTerrainConnections();
        Check(audit.HardErrors()==0 && IncompleteStructuralImages(*map)==0,"the shaped rectangle uses complete and connected native cliff images");
        const char* selected=std::getenv("RMG_CLIFF_PREVIEW_LABEL");const std::string label=selected?selected:"rectangle";
        WriteConnectionState(*map,output/(label+".state"));std::ofstream(output/(label+".json"))<<audit.Json();
        std::printf("CLIFF-PREVIEW pieces=%zu hard=%d\n",audit.pieces.size(),audit.HardErrors());
    }
