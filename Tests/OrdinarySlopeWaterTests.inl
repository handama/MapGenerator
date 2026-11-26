    void OrdinarySlopeWaterEdges()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(862388203u,0,100,60);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.SetEditorControls(83,0,false,0);
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the exact ordinary slope/water regression field initializes");LoadRampAttrs(*map);
        map->structures_.clear();map->terrainObjects_.clear();map->startingPoints_.clear();map->baseLevel_=0;
        map->decorativeTerrain_.assign(static_cast<size_t>(map->size_.workSide)*map->size_.workSide,0);
        size_t expected=0;ForCells(*map,[&](MapCell* c,int,int){++expected;c->IsoTileTypeIndex=0;c->Height=c->Level=c->SlopeIndex=0;c->OverlayTypeIndex=-1;c->AltFlags=0;});
        const auto path=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Tests/Fixtures/OrdinarySlopeWater/862388203-final.txt";
        std::ifstream input(path);Check(static_cast<bool>(input),"the immutable original six-column final layout is available");
        int x,y,t,sub,z,slope;size_t count=0;
        while(input>>x>>y>>t>>sub>>z>>slope) {
            auto* c=map->GetCellAt(x,y);Check(c!=nullptr,"the frozen slope/water cells remain in the original diamond");
            if(!c)continue;++count;c->IsoTileTypeIndex=t;c->Height=sub;c->Level=z;c->SlopeIndex=slope;
        }
        Check(input.eof() && count==expected,"the complete final counterexample loads without altering its original format");
        // The source dump did not store overlays. Restore only the uniquely
        // determined span between its two complete native wood bridge heads
        // in this test copy; otherwise missing deck context is an unrelated
        // negative control and exposes protected bridge aprons to the hills.
        const auto terrain=map->CaptureTerrainConnections();const auto heads=CheckScene(terrain);
        const auto head=[&](int x,int tile) {
            return std::count_if(heads.pieces.begin(),heads.pieces.end(),[&](const Placement& p){return p.complete && p.x==x && p.y==137 && p.tile==tile && p.datum==0;})==1;
        };
        Check(head(92,map->woodBridgeSetIndex_) && head(110,map->woodBridgeSetIndex_+2),
            "the six-column fixture uniquely retains both complete native bridge heads for the test-copy deck context");
        for(int bx=94;bx<=109;++bx) {
            auto* c=map->GetCellAt(bx,139);c->OverlayTypeIndex=MapGenWoodBridges::OverlayX;c->OverlayData=0;
        }
        const auto original=map->CaptureTerrainConnections();const auto before=CheckScene(original);
        for(const auto xy:{XY{176,187},XY{177,186}}) {
            const auto* c=map->GetCellAt(xy.first,xy.second);const auto* f=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            Check(f && f->hasFrame && f->terrainType==13 && f->heightOffset==0 && f->rampType==c->SlopeIndex,
                "both reported sources are native walkable Rmpfx slopes, never impassable ramp rock");
            Check(std::any_of(before.issues.begin(),before.issues.end(),[&](const Issue& i){return i.hard && i.code=="ordinary_slope_water_edge" && i.x==xy.first && i.y==xy.second;}),
                "each real raised ordinary edge over the original low water remains a separate negative control");
        }
        Check(before.HardErrors()==2 && before.Count("ordinary_slope_water_edge")==2,
            "with complete native bridge context the original terrain retains exactly its two high-edge/water defects");
        for(int overlay:{80,MapGenWoodBridges::OverlayX}) {
            auto fake=original;fake.cells.at({176,187}).overlay=overlay;
            Check(CheckScene(fake).Count("ordinary_slope_water_edge")==2,
                "a lone low-bridge center or wood-deck fragment cannot waive a native ordinary slope/water defect");
        }
        // The isolated native-walk component contains four cells, not just
        // the two reported straight slopes. Its other edges meet only water
        // or shared rock backs. Exercise the full lower-plane transaction,
        // including the third corner slope and the remaining flat diamond.
        auto lower=original;
        for(const auto xy:{XY{176,187},XY{176,188},XY{177,186},XY{177,187}}) {
            auto& c=lower.cells.at(xy);c.tile=0;c.sub=c.ramp=0;c.level=0;c.sand=false;
        }
        const auto after=CheckScene(lower);
        Check(after.HardErrors()==0 && PreservesHardConstraints(original,lower,before,after) && PreservesLandAccess(original,lower),
            "the complete low-side role contrast preserves every interface and actual existing land route");
        for(const auto& e:lower.cells) {
            auto* c=map->GetCellAt(e.first.first,e.first.second);c->IsoTileTypeIndex=e.second.tile;c->Height=e.second.sub;c->Level=e.second.level;c->SlopeIndex=e.second.ramp;
        }
        const auto rng=map->RNG();map->GenerateOrganicHills();
        const auto regenerated=map->AuditTerrainConnections();
        Check(regenerated.HardErrors()==0,"ordinary hill regeneration keeps the complete repaired map legal at every native wet edge");
        for(const auto xy:{XY{176,187},XY{177,186}}) {
            const auto* c=map->GetCellAt(xy.first,xy.second);
            const int edge=c->SlopeIndex;
            Check(c->Level==0 && !edge,"wet incident corners cannot grow another isolated high-end slope over the water");
        }
        auto wanted=rng,actual=map->RNG();Check(wanted.Next()==actual.Next(),"native wet-edge protection preserves the main terrain random stream");
    }
