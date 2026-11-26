    void RiverShoreStyleBudget()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(317, 0, 50, 51);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "river shore budget initializes from real TMP metadata");
        const int side = map->size_.workSide;
        map->riverChannelMask_.assign(static_cast<size_t>(side) * side, 0);
        const auto water = [&](int x, int y) {
            map->GetCellAt(x, y)->IsoTileTypeIndex = map->WaterFillTile();
            map->riverChannelMask_[x + y * side] = 1;
        };
        auto& course = map->riverCourses_.emplace_back();
        for (int y = 88; y <= 118; ++y) {
            course.stations.emplace_back(75, y);
            water(75, y);
        }
        // Sample an eight-cell reach, a pinch, then a seven-cell reach
        // along the same surveyed river.
        for (int y = 88; y <= 96; ++y)
            for (int x = 71; x <= 78; ++x) water(x, y);
        for (int y = 113; y <= 118; ++y)
            for (int x = 72; x <= 78; ++x) water(x, y);
        course.outlet.at = {91, 105};
        course.outlet.lake = true;
        for (int x = 87; x <= 94; ++x) for (int y = 100; y <= 110; ++y) {
            water(x, y);
            course.outlet.lakeCells.emplace_back(x, y);
        }
        map->PrepareRiverShoreStyle();
        using Cell = RandomMapGenerator::RiverShoreCell;
        Check(map->riverShoreStyle_[69 + 105 * side] == Cell::River
            && map->riverShoreStyle_[68 + 105 * side] == Cell::BeyondWetLimit,
            "an ordinary river can wet land six cardinal cells from the original bed");
        Check(map->riverShoreStyle_[66 + 92 * side] == Cell::WideRiver
            && map->riverShoreStyle_[65 + 92 * side] == Cell::BeyondWetLimit,
            "a wide river can wet land at most five cells from its original bed");
        Check(map->riverShoreStyle_[66 + 116 * side] == Cell::River
            && map->riverShoreStyle_[65 + 116 * side] == Cell::BeyondWetLimit,
            "a seven-cell reach keeps the six-cell adjustment limit");
        Check(map->riverShoreStyle_[96 + 105 * side] == Cell::Other,
            "the real lake footprint retains its own shoreline policy even in the river's source group");
        water(69, 105);
        Check(map->riverShoreStyle_[68 + 105 * side] == Cell::BeyondWetLimit,
            "a later contour pass measures from the original river rather than its new wet cells");

        map->waterfallApron_.assign(static_cast<size_t>(side) * side, 0);
        for (int y = 88; y <= 96; ++y) for (int x = 66; x <= 81; ++x) {
            map->GetCellAt(x, y)->Level += 4;
            map->waterfallApron_[x + y * side] = 1;
        }
        map->PrepareRiverShoreStyle();
        Check(map->riverShoreStyle_[68 + 92 * side] == Cell::DryCliffRim
            && map->riverShoreStyle_[69 + 92 * side] == Cell::WideRiver,
            "wide shore styling reserves the future dry cliff crest and keeps room behind it");
    }

    void ShoreCliffPolish()
    {
        const auto out=std::filesystem::path("MapGenerator/Release/ShoreCliffPolish/Focused");
        std::filesystem::create_directories(out);
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(317,0,100,30);
        cfg.overrideMapWidth=cfg.overrideMapHeight=100;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"native style field initializes");LoadRampAttrs(*map);
        map->baseLevel_=0;map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();
        ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=0;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y)=WorkCell();});
        std::vector<std::pair<MapCell*,int>> plateau;
        for(int y=85;y<115;++y)for(int x=80;x<120;++x)plateau.emplace_back(map->GetCellAt(x,y),4);
        Check(map->RepairCliffLayout(plateau),"long rectangle provides a legal native cliff source");
        for(const auto& p:plateau)p.first->Level=p.second;
        map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->ResolveTerrainSeams();
        Check(map->AuditTerrainConnections().HardErrors()==0,"native rectangle has complete cliff ports before cosmetic edits");
        const auto before=map->CaptureTerrainConnections();WriteConnectionState(*map,out/"cliff-before.state");
        const auto random=map->RNG();const int changed=map->RefineCliffContours();
        const auto after=map->CaptureTerrainConnections();auto actual=map->RNG(),expected=random;
        Check(changed>0,"final native-port refinement changes long walls after all elevation shaping has finished");
        Check(MapGenConnections::PreservesHardConstraints(before,after,MapGenConnections::Check(before),MapGenConnections::Check(after))
            && MapGenConnections::PreservesLandAccess(before,after),"native cliff bends retain art, levels and real routes including covered back cells");
        Check(actual.Next()==expected.Next(),"native final cliff styling preserves the generation RNG");
        WriteConnectionState(*map,out/"cliff-after.state");
        int maximumShare=0,minimumShare=100;
        for(uint32_t sample=1;sample<=24;++sample) {
            const uint32_t seed=sample*2654435761u;constexpr int rx=65,ry=50;
            const auto contour=map->PlateauContour(rx,ry,2,seed);
            const auto levels=map->PlateauElevations(contour,rx,ry,2,0,seed,false);
            int parent=0,upper=0;
            for(size_t i=0;i<levels.size();++i)if(contour[i]){++parent;upper+=levels[i]>=8;}
            const int share=parent?upper*100/parent:0;maximumShare=(std::max)(maximumShare,share);minimumShare=(std::min)(minimumShare,share);
            Check(upper*100<=parent*80,"upper terraces remain within the requested eighty-percent area budget");
        }
        Check(maximumShare>=65 && minimumShare<40,"upper areas vary from compact summits to most of their supporting plateau");
        // The same real shoreline is refined with both water slider values.
        // A slider changes water quantity, never its local contour vocabulary.
        uint64_t shoreHash=0;int shoreChanges=0;
        for(int water:{30,78}) {
            auto lake=std::make_unique<RandomMapGenerator>();auto lc=Config(317,0,100,water);
            lc.overrideMapWidth=lc.overrideMapHeight=100;
            LoadTheaterFixture(*lake,0);Check(lake->GenerateMapBody(lc),"lake style field initializes");LoadRampAttrs(*lake);
            lake->baseLevel_=0;lake->terrainObjects_.clear();lake->structures_.clear();lake->startingPoints_.clear();
            ForCells(*lake,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=0;c->OverlayTypeIndex=-1;c->AltFlags=0;lake->WorkAt(x,y)=WorkCell();});
            if(water==30) {
                for(int y=85;y<115;++y)for(int x=83;x<117;++x){auto*c=lake->GetCellAt(x,y);c->IsoTileTypeIndex=lake->waterTileIndex_;lake->WorkAt(x,y).data[14]=27;}
                Check(lake->BuildWaterShore(27,0) && lake->ExpandWaterBody(27,1,0,0,512,512,0,0),"common lake source has native closed shores");
                ForCells(*lake,[&](MapCell*c,int x,int y){if(lake->WorkAt(x,y).data[14]==27 && lake->IsPlaceholderTile(c))c->IsoTileTypeIndex=lake->greenTileIndex_;if(c->IsoTileTypeIndex==lake->waterTileIndex_)c->IsoTileTypeIndex=lake->waterTileIndex_+8;});
                Check(lake->AuditTerrainConnections().HardErrors()==0,"immutable lake input starts with complete water and shore images");
                WriteConnectionState(*lake,out/"lake-before.state");
            } else {
                ReplayConnectionState(*lake,out/"lake-before.state",true,true);
                ForCells(*lake,[&](MapCell*c,int x,int y){if(lake->IsWaterTile(c) || lake->IsShoreTile(c))lake->WorkAt(x,y).data[14]=27;});
            }
            const auto source=lake->CaptureTerrainConnections();shoreChanges+=lake->VaryNaturalShore(27);
            Check(lake->AuditTerrainConnections().HardErrors()==0,"both water slider settings preserve every native shoreline constraint");
            if(water==30)shoreHash=Fingerprint(*lake);
            else Check(shoreHash==Fingerprint(*lake),"small-water and large-water settings share exactly the same shore style on identical geometry");
            WriteConnectionState(*lake,out/("lake-after-"+std::to_string(water)+".state"));
        }
        Check(shoreChanges>0,"bounded common lake styling produces real contour variation");
        std::printf("SHORE-CLIFF-POLISH native-bends=%d upper-share=%d..%d shore-changes=%d\n",changed,minimumShare,maximumShare,shoreChanges);
    }

    void NativeCliffFrozenStyle()
    {
        wchar_t source[32768]={};Check(GetEnvironmentVariableW(L"RMG_NATIVE_STYLE_STATE",source,32768)>0,"native style review requires an immutable final map");
        if(!source[0])return;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(317,0,100,78);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"native frozen style map initializes");LoadRampAttrs(*map);
        const char* inherited=std::getenv("RMG_NATIVE_STYLE_EXPECT_ERRORS");
        const int expectedErrors=inherited?std::atoi(inherited):0;
        Check(ReplayConnectionState(*map,std::filesystem::path(source),true,true)==expectedErrors,
            "native style starts with exactly the declared frozen defects, defaulting to a clean input");
        const auto before=map->CaptureTerrainConnections();const auto random=map->RNG();
        const auto beforeAudit=MapGenConnections::Check(before);
        SetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS","1");
        map->RefineCliffContours();
        if (std::getenv("RMG_NATIVE_STYLE_SHORES")) {
            map->RefineConnectedTiles(true,false,0,true);
            map->EnsureShoreBeach();
        }
        SetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",nullptr);
        const auto after=map->CaptureTerrainConnections();auto a=random,b=map->RNG();
        const auto afterAudit=MapGenConnections::Check(after);
        Check(afterAudit.HardErrors()<=expectedErrors && MapGenConnections::PreservesHardConstraints(before,after,beforeAudit,afterAudit)
            && MapGenConnections::PreservesLandAccess(before,after) && a.Next()==b.Next(),"native frozen style retains constraints, routes and RNG");
        wchar_t output[32768]={};GetEnvironmentVariableW(L"RMG_NATIVE_STYLE_OUTPUT",output,32768);
        WriteConnectionState(*map,output[0]?std::filesystem::path(output):std::filesystem::path("MapGenerator/Release/ShoreCliffPolish/native-replay-after.state"));
    }
