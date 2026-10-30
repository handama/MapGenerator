    void WaterGroundResidue265218171()
    {
        using namespace MapGenConnections;
        const auto output=std::filesystem::path("MapGenerator/Release/ReliefShapeFeedback/water-ground-regression");
        std::filesystem::create_directories(output);
        const std::set<XY> targets{{176,115},{177,115},{176,116}};
        for(const auto& fixtures:{
            std::filesystem::path("MapGenerator/Tests/Fixtures/ReliefShapeFeedback/baseline-20261030-135304/before-265218171"),
            std::filesystem::path("MapGenerator/Tests/Fixtures/ReliefShapeFeedback/wet-shore-variant-after-v1-265218171")}) {
        const bool wetShoreVariant=fixtures.filename()=="wet-shore-variant-after-v1-265218171";
        for(const auto* stage:{"265218171-water.state","final.state"}) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,78);
            cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.landType=RmLandType::Inland;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the original water-ground failure keeps its complete map extent");LoadRampAttrs(*map);
            ReplayConnectionState(*map,fixtures/stage,true,true);
            auto original=map->CaptureTerrainConnections();
            // The water-stage snapshot precedes DecorateWaterTiles: its raw
            // per-cell Water01 raster is not yet a set of complete 2x2 TMPs.
            // Normalize only that raster for the native transaction proof,
            // exactly as GenerateCoastalSea does before checking its candidate.
            if(std::string(stage)!="final.state")for(auto& e:original.cells)
                if(e.second.tile==map->waterTileIndex_ && !e.second.sub)e.second.tile=map->waterTileIndex_+8;
            if(wetShoreVariant) {
                const auto& c=original.cells.at({178,115});const auto art=original.shapes.find(c.tile);
                const auto* frame=map->TileCellAttrAt(c.tile,c.sub);
                Check(art!=original.shapes.end() && art->second.kind==Kind::Shore && frame && frame->terrainType==10,
                    "the immutable failed candidate retains its genuinely wet shore frame beside the three ground cells");
            }
            const auto before=MapGenConnections::Check(original);
            std::set<XY> reported;
            for(const auto& i:before.issues)if(i.code=="water_ground_residue")reported.emplace(i.x,i.y);
            Check(reported==targets,"the original sea and final snapshots expose exactly the three reported uncoasted ground cells");
            auto repaired=original;
            Check(ClearUnsupportedWaterGround(repaired,&before)==3,"only the three proven water-ground residue cells are converted");
            const auto after=MapGenConnections::Check(repaired);
            Check(after.Count("water_ground_residue")==0,"the original water-ground counterexample closes after repair");
            Check(PreservesHardConstraints(original,repaired,before,after),"water-ground repair preserves every unrelated native constraint");
            for(const auto& e:original.cells)if(!targets.count(e.first)) {
                const auto& a=e.second;const auto& b=repaired.cells.at(e.first);
                Check(std::tie(a.tile,a.sub,a.level,a.ramp,a.overlay,a.overlayData)==std::tie(b.tile,b.sub,b.level,b.ramp,b.overlay,b.overlayData),
                    "the residue transaction leaves the bridge, coastline, mainland and all other cells unchanged");
            }
            auto locked=original;locked.cells.at({176,115}).locked=true;
            Check(ClearUnsupportedWaterGround(locked)==0,"a protected cell prevents removal of its entire connected ground pocket");
            auto overlay=original;overlay.cells.at({176,115}).overlay=74;
            Check(ClearUnsupportedWaterGround(overlay)==0,"the repair preserves real overlay ownership inside a ground pocket");
            if(std::string(stage)=="final.state") {
                Check(map->RepairCoastalContacts()>0,"the normal coastal repair also replays the immutable final counterexample");
                Check(map->AuditTerrainConnections().Count("water_ground_residue")==0,"coastal replay closes the final residue without rebuilding the map");
                WriteConnectionState(*map,output/(wetShoreVariant?"265218171-wet-shore-final-repaired.state":"265218171-frozen-final-repaired.state"));
            }
        }
        }
    }

    void WaterGroundResidueIslandControl()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,100);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the real ramp-island control initializes");LoadRampAttrs(*map);
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/251179750-water100-objects-before-refinement.state",true,true);
        const auto original=map->CaptureTerrainConnections();auto repaired=original;
        int islandFloor=0;
        for(const auto& e:original.cells)if((map->decorativeTerrain_[e.first.first+map->size_.workSide*e.first.second]&16)
            && !original.shapes.count(e.second.tile) && e.second.level>=4)++islandFloor;
        Check(islandFloor>=80,"the positive control contains an actual substantial island floor");
        Check(UnsupportedWaterGround(original).empty(),"native island shore and ramp boundaries do not match unsupported ground");
        Check(ClearUnsupportedWaterGround(repaired)==0,"a real coastal island is preserved instead of deleting legal small islands");
    }
