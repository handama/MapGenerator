    void MicroEdgeDecorations()
    {
        const auto output=std::filesystem::path("MapGenerator/Release/DirectionFeedback/MicroEdgeDecorations");
        std::filesystem::create_directories(output);
        int successes=0,nearWalls=0;
        for(int sample=0;sample<2;++sample) {
            auto map=std::make_unique<RandomMapGenerator>();
            auto cfg=Config(271061750u+sample,0,100,0);cfg.overrideMapWidth=cfg.overrideMapHeight=80;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"small-plateau edge decoration initializes");LoadRampAttrs(*map);
            map->baseLevel_=0;
            const int cx=map->size_.mapWidth,cy=map->size_.mapHeight,rx=sample?9:12,ry=sample?7:9;
            ForCells(*map,[&](MapCell*c,int x,int y){
                c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=0;c->OverlayTypeIndex=-1;c->AltFlags=0;
                map->WorkAt(x,y)=WorkCell();
            });
            std::vector<std::pair<MapCell*,int>> plateau;
            for(int y=cy-ry;y<=cy+ry;++y)for(int x=cx-rx;x<=cx+rx;++x)plateau.emplace_back(map->GetCellAt(x,y),4);
            Check(map->RepairCliffLayout(plateau),"small outer plateau has a native cliff layout");
            for(const auto& p:plateau)p.first->Level=p.second;
            map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->ResolveTerrainSeams();map->RefineConnectedTiles(false);
            Check(map->AuditTerrainConnections().HardErrors()==0,"small outer plateau starts with complete native cliffs");
            const auto before=map->CaptureTerrainConnections();
            std::set<std::pair<int,int>> oldWall;
            ForCells(*map,[&](MapCell*c,int x,int y){if(map->IsCliffFamilyTile(c))oldWall.emplace(x,y);});
            WriteConnectionState(*map,output/(std::to_string(sample)+"-before.state"));
            map->AddDecorativeTerrain();
            int nested=0,nearest=10000;
            ForCells(*map,[&](MapCell*c,int x,int y){
                const auto& old=before.cells.at({x,y});
                if(oldWall.count({x,y}))Check(old.tile==c->IsoTileTypeIndex && old.sub==c->Height && old.level==c->Level,
                    "edge decoration preserves every original cliff subframe");
                if(old.level!=4 || map->decorativeTerrain_.empty() || !(map->decorativeTerrain_[x+map->size_.workSide*y]&3))return;
                if(c->Level!=old.level || c->IsoTileTypeIndex!=old.tile) {
                    ++nested;for(const auto wall:oldWall)nearest=(std::min)(nearest,(std::max)(std::abs(x-wall.first),std::abs(y-wall.second)));
                }
            });
            successes+=nested>0;nearWalls+=nested>0 && nearest<=2;
            Check(map->AuditTerrainConnections().HardErrors()==0 && IncompleteStructuralImages(*map)==0,
                "decorations next to existing cliff edges retain every native hard constraint");
            CheckHeightRange(*map);
            WriteConnectionState(*map,output/(std::to_string(sample)+"-after.state"));
            std::printf("MICRO-EDGE sample=%d bounds=%dx%d changed-upper=%d native-wall-gap=%d\n",sample,2*rx+1,2*ry+1,nested,nearest);
        }
        Check(successes==2 && nearWalls>0,"small existing plateaus receive nested decoration at the original cliff shoulder");
    }
