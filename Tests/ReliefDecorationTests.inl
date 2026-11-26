    void LowlandReliefBudget()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,78);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.SetEditorControls(83,37,false,100);
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the actual lowland relief input initializes");LoadRampAttrs(*map);
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/ReliefShapeFeedback/baseline-20261030-135304/before-264919312/264919312-hill-connections.state",true,true);
        map->RefineConnectedTiles(false);
        const auto original=map->CaptureTerrainConnections();const auto random=map->RNG();
        int highest=0;for(const auto& e:original.cells)highest=(std::max)(highest,e.second.level);
        Check(highest==8 && map->baseLevel_==0,"the original feedback has two actual cliff tiers above a zero datum");
        map->ReserveOrganicReliefDatum();const auto shifted=map->CaptureTerrainConnections();bool rigid=true;
        for(const auto& e:original.cells) {
            const auto& c=shifted.cells.at(e.first);const auto& prior=e.second;
            rigid&=std::tie(c.tile,c.sub,c.ramp,c.overlay,c.overlayData)==std::tie(prior.tile,prior.sub,prior.ramp,prior.overlay,prior.overlayData)
                && c.level==prior.level+2;
        }
        Check(rigid && map->baseLevel_==2 && MapGenConnections::Check(shifted).HardErrors()==0,
            "the spare real height budget lifts water, coast and every native cliff/ramp together without changing any joins");
        map->ReserveOrganicReliefDatum();bool repeat=true;
        ForCells(*map,[&](MapCell* c,int x,int y){repeat&=c->Level==shifted.cells.at({x,y}).level;});
        Check(repeat,"reserving relief datum again does not raise a completed map twice");
        map->GenerateOrganicHills();int hollows=0,lowlandSlopes=0;
        ForCells(*map,[&](MapCell* c,int x,int y) {
            if(original.cells.at({x,y}).level!=0 || map->IsWaterTile(c) || map->IsShoreTile(c) || map->IsCliffFamilyTile(c))return;
            hollows+=c->Level<map->baseLevel_;lowlandSlopes+=c->SlopeIndex!=0;
        });
        Check(hollows>0 && lowlandSlopes>0,"the actual feedback now includes real bottom-layer depressions and slopes");
        CheckHeightRange(*map);Check(map->AuditTerrainConnections().HardErrors()==0,"bidirectional lowland relief retains every native join");
        auto expected=random,actual=map->RNG();Check(expected.Next()==actual.Next(),"datum reservation and ordinary relief preserve the terrain random stream");

        // The highest actual corner can already consume the cap even when
        // every stored cell level is below twelve.
        ForCells(*map,[&](MapCell* c,int,int){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=0;});
        map->baseLevel_=0;auto* cap=map->GetCellAt(80,80);cap->IsoTileTypeIndex=map->rampBaseIndex_+12;cap->SlopeIndex=13;cap->Level=10;
        map->ReserveOrganicReliefDatum();Check(map->baseLevel_==0 && cap->Level==10,"an existing twelve-high steep corner prevents a datum lift");
        // Keep the ceiling in this synthetic field without a disconnected
        // ground edge between the isolated cap and the editable floor.
        cap->IsoTileTypeIndex = map->WaterFillTile();
        cap->SlopeIndex = 0;
        cap->Level = 12;
        map->GenerateOrganicHills();
        int risingSlopes = 0;
        ForCells(*map, [&](MapCell* cell, int, int) {
            risingSlopes += cell != cap && cell->SlopeIndex > 0 && cell->Level < 4;
        });
        Check(map->baseLevel_ == 0 && cap->Level == 12 && risingSlopes > 0,
            "a capped map gains upslope relief on its bottom floor without shifting the datum");
        CheckHeightRange(*map);
    }

    void CoastalFloorDecoration()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,100);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.SetEditorControls(83,37,false,100);
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the actual coastal decoration input initializes");LoadRampAttrs(*map);
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/251179750-water100-objects-before-refinement.state",true,true);
        map->RefineConnectedTiles(false);
        ForCells(*map,[&](MapCell*,int x,int y) {
            const int index=x+map->size_.workSide*y;
            if(map->decorativeTerrain_[index]&(16|32))map->WorkAt(x,y).Byte(69)=1;
        });
        const auto original=map->CaptureTerrainConnections();
        map->PrepareLATDensities();map->ScatterLATBlobs();int island=0,coast=0;bool structural=true;
        const auto after=map->CaptureTerrainConnections();
        for(const auto& e:original.cells) {
            const auto& a=e.second;const auto& b=after.cells.at(e.first);const int mark=map->decorativeTerrain_[e.first.first+map->size_.workSide*e.first.second];
            const bool surface=b.tile!=0 && !after.shapes.count(b.tile);
            if(surface && b.level>map->baseLevel_ && !b.ramp){if(mark&16)++island;else if(mark&32)++coast;}
            if(original.shapes.count(a.tile) || a.locked)structural&=std::tie(a.tile,a.sub,a.level,a.ramp)==std::tie(b.tile,b.sub,b.level,b.ramp);
        }
        Check(island>0 && coast>0,"both lake cliff islands and mainland coastal cliff floors receive ground decoration despite their shape protection");
        Check(structural && map->AuditTerrainConnections().HardErrors()==0,"coastal dressing preserves native water, shores, ramps, cliff art and protected cells");
    }
