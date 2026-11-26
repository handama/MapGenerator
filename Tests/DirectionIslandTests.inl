    void DirectionIsland271061750()
    {
        using namespace MapGenConnections;
        const auto fixtures=std::filesystem::path("MapGenerator/Tests/Fixtures/DirectionFeedback/baseline-271061750/before-271061750");
        const auto output=std::filesystem::path("MapGenerator/Release/DirectionFeedback/island-regression");
        std::filesystem::create_directories(output);
        const std::set<XY> expected{{123,101},{123,103},{125,103},{125,101}};
        for(const auto* stage:{"271061750-regions.state","final.state"}) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,78);
            cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.landType=RmLandType::Inland;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the immutable near-ramp shore-ring counterexample initializes");LoadRampAttrs(*map);
            ReplayConnectionState(*map,fixtures/stage,true,true);
            const auto original=map->CaptureTerrainConnections();const auto before=MapGenConnections::Check(original);
            const auto groups=UnsupportedShoreIslands(original,before);std::vector<Placement> ring;
            for(const auto& group:groups) {
                std::set<XY> anchors;for(const auto& p:group)anchors.emplace(p.x,p.y);
                if(anchors==expected)ring=group;
            }
            Check(ring.size()==4,"the checker exposes the exact four native shore images buried beside the real ramp landing");
            if(ring.size()!=4)continue;
            auto repaired=original;
            Check(FillUnsupportedShoreIslands(repaired,&before)>=4,"the proven false ring is filled as one complete native transaction");
            const auto after=MapGenConnections::Check(repaired);
            Check(after.Count("shore_island_on_land")==0 && after.HardErrors()==0,
                "the complete original map closes every hard constraint after the false ring is repaired");
            Check(PreservesHardConstraints(original,repaired,before,after) && PreservesLandAccess(original,repaired),
                "the repair preserves all native joins and the real island ramp route");
            std::set<XY> footprint;
            for(const auto& p:ring)for(const auto& f:original.shapes.at(p.tile).frames)footprint.emplace(p.x+f.x,p.y+f.y);
            for(const auto& e:original.cells) {
                const auto& a=e.second;const auto& b=repaired.cells.at(e.first);
                Check(a.level==b.level && a.overlay==b.overlay && a.overlayData==b.overlayData && a.locked==b.locked,
                    "the false-ring transaction preserves heights, bridge overlays and protected ownership everywhere");
                if(!footprint.count(e.first))Check(std::tie(a.tile,a.sub,a.ramp,a.sand)==std::tie(b.tile,b.sub,b.ramp,b.sand),
                    "all real water, shoreline, cliff, island floor and native ramp cells outside the four-image footprint stay unchanged");
            }
            auto locked=original;locked.cells.at({124,103}).locked=true;
            Check(FillUnsupportedShoreIslands(locked)==0,"a protected frame prevents the entire false-ring transaction");

            const int datum=ring.front().datum;
            auto ocean=original;for(auto& e:ocean.cells)e.second={map->waterTileIndex_+8,0,datum,0,false,false};
            Snapshot island;Check(StageReplacement(ocean,{},ring,island),"the same four native images can form a genuine island in open water");
            Check(MapGenConnections::Check(island).HardErrors()==0 && FillUnsupportedShoreIslands(island)==0,
                "a real small island retains its complete native shore ring");
            auto land=ocean;for(auto& e:land.cells)e.second={land.beachTile,0,datum,0,false,true};
            const int shore=map->shorePieces_;
            const std::vector<Placement> pond{{80,120,shore+32,datum,true},{82,120,shore+38,datum,true},
                {82,122,shore+36,datum,true},{80,122,shore+34,datum,true}};
            Snapshot lake;Check(StageReplacement(land,{},pond,lake),"the pond control uses inward-facing native shore corners");
            Check(MapGenConnections::Check(lake).HardErrors()==0 && FillUnsupportedShoreIslands(lake)==0,
                "a real pond preserves water inside its opposite-facing shoreline");
            Check(FillUnsupportedShoreIslands(repaired)==0,"the repaired mainland floor is idempotent");
            Check(map->RepairCoastalContacts()>0,"the normal coastal repair replays the original full near-ramp counterexample");
            Check(map->AuditTerrainConnections().HardErrors()==0,"normal coastal repair leaves the complete frozen map legal");
            WriteConnectionState(*map,output/(std::string(stage)+"-repaired.state"));
        }
    }
