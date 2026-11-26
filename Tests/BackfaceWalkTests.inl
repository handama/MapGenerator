    void BackfaceWalkability()
    {
        using namespace MapGenConnections;
        Snapshot route;
        route.cells[{0,0}]={0,0,0,0};
        route.cells[{1,0}]={500,0,0,1};
        route.cells[{2,0}]={0,0,1,0};
        route.cells[{3,0}]={0,0,1,0};
        Shape rock;rock.tile=100;rock.kind=Kind::Cliff;rock.width=rock.height=1;
        rock.frames={{0,0,0,0,0,15}};route.shapes[rock.tile]=rock;
        auto covered=route;covered.cells[{3,1}]={100,0,5,0};
        Check(IsCliffBackCovered(covered,{2,0}),"a high native rock frame covers the flat clear cell one diagonal step behind");
        Check(!OnlyAddsLand(route,covered) && !PreservesLandAccess(route,covered),
            "adding only a covering rock cannot bypass route preservation for unchanged upper ground");
        Check(OnlyAddsLand(covered,route) && PreservesLandAccess(covered,route),
            "removing a covering rock can restore an old inaccessible route");
        auto distantBefore=route,distantAfter=covered;
        distantBefore.cells[{1000000,1000000}]={0,0,0,0};distantAfter.cells[{1000000,1000000}]={0,0,0,0};
        Check(!PreservesLandAccess(distantBefore,distantAfter),"sparse access flooding applies the same cliff-back exclusion");
        auto highGround=covered;highGround.cells[{3,1}].tile=0;
        Check(!IsCliffBackCovered(highGround,{2,0}) && OnlyAddsLand(route,highGround),
            "high flat land without a rock frame does not invent back-face coverage");
        auto second=route;second.cells[{4,2}]={100,0,9,0};
        Check(IsCliffBackCovered(second,{2,0}),"the second diagonal probe also covers cells across larger height differences");
        auto tooLow=covered;tooLow.cells[{3,1}].level=4;
        Check(!IsCliffBackCovered(tooLow,{2,0}),"a rock fewer than four levels above the clear cell does not cover it");
        auto wrongSide=route;wrongSide.cells[{1,-1}]={100,0,5,0};
        Check(!IsCliffBackCovered(wrongSide,{2,0}),"the opposite diagonal is not the native back-face direction");
        auto ramp=covered;ramp.cells[{2,0}].ramp=1;
        Check(!IsCliffBackCovered(ramp,{2,0}),"a real slope is excluded from the flat clear back-face rule");
        auto bridge=covered;bridge.cells[{2,1}]={0,0,1,0};bridge.cells[{2,1}].overlay=MapGenWoodBridges::OverlayX;
        Check(!IsCliffBackCovered(bridge,{2,0}),"the separately elevated high bridge deck remains a usable surface in every lane");
        auto metadata=std::make_shared<SurfaceTerrains>();(*metadata)[{0,0}]=0;(*metadata)[{7000,0}]=8;
        auto groundRock=route;groundRock.surfaceTerrains=metadata;groundRock.cells[{3,1}]={7000,0,5,0};
        Check(IsCliffBackCovered(groundRock,{2,0}),"ordinary rock TMPs use their terrain metadata even outside the cliff family");
        (*metadata)[{0,0}]=11;
        Check(!IsCliffBackCovered(groundRock,{2,0}),"non-clear ground keeps its own native terrain classification");

        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(271061750u,0,100,0);
        cfg.overrideMapWidth=cfg.overrideMapHeight=80;LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"native back-face passability initializes");LoadRampAttrs(*map);
        int rockTile=-1,rockSub=0;
        for(int tile=map->shoreTileIndex_;tile<map->shoreTileIndex_+40 && rockTile<0;++tile)
            for(size_t sub=0;sub<map->tileCellAttrs_[tile].size();++sub) {
                const auto& f=map->tileCellAttrs_[tile][sub];
                if(f.hasFrame && RandomMapGenerator::LandTypeFromTerrainType(f.terrainType)==3){rockTile=tile;rockSub=static_cast<int>(sub);break;}
            }
        Check(rockTile>=0,"the actual theater contains native rock cliff subframes");
        if(rockTile<0)return;
        const int x=map->size_.mapWidth,y=map->size_.mapHeight;
        auto* own=map->GetCellAt(x,y);auto* high=map->GetCellAt(x+1,y+1);
        own->IsoTileTypeIndex=0;own->Height=own->SlopeIndex=0;own->Level=4;own->OverlayTypeIndex=-1;
        high->IsoTileTypeIndex=rockTile;high->Height=static_cast<uint8_t>(rockSub);high->Level=8;
        const auto scene=map->CaptureTerrainConnections();
        Check(map->IsCliffBackCovered(own) && IsCliffBackCovered(scene,{x,y}),
            "live placement and snapshot access checks agree on the actual Lua back-face condition");
        high->Level=7;
        Check(!map->IsCliffBackCovered(own) && !IsCliffBackCovered(map->CaptureTerrainConnections(),{x,y}),
            "both path models immediately see a changed covering rock height without stale caches");
        high->Level=8;high->IsoTileTypeIndex=0;high->Height=0;
        Check(!map->IsCliffBackCovered(own),"the live path model checks the actual rock terrain rather than height alone");
        std::printf("BACKFACE-WALK route-preservation=dense+sparse native-rock=%d/%d probes=1,2\n",rockTile,rockSub);
    }
