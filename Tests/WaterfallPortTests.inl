    void WaterfallRampPorts()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(869380406u,0,100,60);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the frozen mixed waterfall/ramp port fixture initializes");LoadRampAttrs(*map);
        const auto path=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Tests/Fixtures/WaterfallPorts/869380406-final.txt";
        std::ifstream input(path);Check(static_cast<bool>(input),"the unchanged full mixed-port output is available");
        size_t expected=0;ForCells(*map,[&](MapCell*,int,int){++expected;});
        int x,y,t,sub,z,slope;size_t count=0;
        while(input>>x>>y>>t>>sub>>z>>slope) {
            auto* c=map->GetCellAt(x,y);Check(c!=nullptr,"all frozen port-fixture coordinates remain in the real map diamond");
            if(!c)continue;++count;c->IsoTileTypeIndex=t;c->Height=sub;c->Level=z;c->SlopeIndex=slope;c->OverlayTypeIndex=-1;c->AltFlags=0;
        }
        Check(input.eof() && count==expected,"every cell of the mixed-port map is replayed");
        Check(OpenWaterfallCliffPorts(*map)==0,"a real ordinary ramp terminal closes the nearby waterfall's continuing cliff chain");
        const auto* ramp=map->GetCellAt(100,11);const auto* art=map->TileCellAttrAt(ramp->IsoTileTypeIndex,0);
        Check(map->IsBigRampPiece(ramp) && art && art->cellsInX>0,"the reported false open port actually meets native ramp art");
        if(!art || art->cellsInX<=0)return;
        const int tile=ramp->IsoTileTypeIndex,ax=100-ramp->Height%art->cellsInX,ay=11-ramp->Height/art->cellsInX;
        std::vector<std::pair<MapCell*,MapCell>> saved;
        ForCells(*map,[&](MapCell* c,int x,int y){
            if(c->IsoTileTypeIndex!=tile || x-c->Height%art->cellsInX!=ax || y-c->Height/art->cellsInX!=ay)return;
            saved.emplace_back(c,*c);c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;
        });
        Check(OpenWaterfallCliffPorts(*map)>0,"removing the actual paired ramp owner exposes a real cliff port instead of being silently accepted");
        for(const auto& cell:saved)*cell.first=cell.second;
        Check(OpenWaterfallCliffPorts(*map)==0,"restoring the same native ramp owner restores the closed interface");
    }
