    void NativeStripCompaction()
    {
        using namespace MapGenConnections;
        const auto output=std::filesystem::path("MapGenerator/Release/ShoreDiversityFeedback/Compaction");
        std::filesystem::create_directories(output);
        const std::set<XY> target{{158,109},{158,110},{165,113},{166,113},{165,114},{166,114}};
        for(int protection=0;protection<3;++protection) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(317,0,100,100);
            cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"strip compaction initializes the actual native theater");LoadRampAttrs(*map);
            ForCells(*map,[&](MapCell* c,int,int){c->IsoTileTypeIndex=map->waterTileIndex_+8;c->Height=c->SlopeIndex=0;c->Level=2;c->OverlayTypeIndex=-1;c->AltFlags=0;});
            Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/NativeStripCompaction/289898546-island.state",true,true)==0,
                "the exact original reported island has complete native images before compaction");
            Check(map->GetCellAt(158,109)->IsoTileTypeIndex==map->shoreTileIndex_+37
                && map->GetCellAt(158,110)->IsoTileTypeIndex==map->shoreTileIndex_+37
                && map->GetCellAt(165,113)->IsoTileTypeIndex==map->waterCliffsIndex_+7
                && map->GetCellAt(166,113)->IsoTileTypeIndex==map->waterCliffsIndex_+7,
                "both immutable C38 and WC8 pairs are present at the reported coordinates");
            // Keep this a short replay of the two exact strip candidates.
            // Their neighbouring port owners are protected, so the final
            // style entry cannot replace their contour with another shape.
            ForCells(*map,[&](MapCell*,int x,int y){if(!target.count({x,y}))
                map->terrainObjects_.emplace_back(CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)},"QA_STRIP_LOCK");});
            if(protection==1)map->terrainObjects_.emplace_back(CellStruct{158,109},"QA_STRIP_LOCK");
            if(protection==2)map->GetCellAt(165,113)->OverlayTypeIndex=1;
            const auto before=map->CaptureTerrainConnections();const auto random=map->RNG();
            const int changes=map->RefineCliffContours(true);const auto after=map->CaptureTerrainConnections();
            auto a=random,b=map->RNG();
            Check(changes==(protection?1:2),"final native style compacts each unprotected pair exactly once");
            const auto dry=map->GetCellAt(158,109),wet=map->GetCellAt(165,113);
            if(protection!=1)Check(dry->IsoTileTypeIndex>=map->shoreTileIndex_+34 && dry->IsoTileTypeIndex<=map->shoreTileIndex_+36
                && map->GetCellAt(158,110)->IsoTileTypeIndex==dry->IsoTileTypeIndex && map->GetCellAt(158,110)->Height==1,
                "the two reported dry one-cell strips become one native two-cell strip");
            if(protection!=2)Check(wet->IsoTileTypeIndex>=map->waterCliffsIndex_+4 && wet->IsoTileTypeIndex<=map->waterCliffsIndex_+6
                && map->GetCellAt(166,113)->IsoTileTypeIndex==wet->IsoTileTypeIndex && map->GetCellAt(166,113)->Height==1
                && map->GetCellAt(165,114)->Height==2 && map->GetCellAt(166,114)->Height==3,
                "the two reported wet one-cell strips become one complete native two-cell facade");
            Check(MapGenConnections::Check(after).HardErrors()==0 && PreservesLandAccess(before,after) && a.Next()==b.Next(),
                "native compaction preserves all connection rules, access and random state");
            for(const auto& entry:before.cells) {
                const auto& old=entry.second;const auto& now=after.cells.at(entry.first);
                Check(std::tie(old.level,old.ramp,old.locked,old.overlay,old.overlayData,old.sand,old.waterfallPlane)
                    ==std::tie(now.level,now.ramp,now.locked,now.overlay,now.overlayData,now.sand,now.waterfallPlane),
                    "strip compaction preserves every level, ramp, protection and overlay value");
                if(old.locked || old.overlay>=0)Check(std::tie(old.tile,old.sub)==std::tie(now.tile,now.sub),
                    "object and overlay protected strip frames retain their exact original art");
            }
            WriteConnectionState(*map,output/("fixture-after-"+std::to_string(protection)+".state"));
            std::printf("NATIVE-STRIP-COMPACTION protection=%d merged=%d hard=%d\n",protection,changes,MapGenConnections::Check(after).HardErrors());
        }

        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(317, 0, 100, 100);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "the six-cell strip uses the actual native theater");
        const auto theater = map->CaptureTerrainConnections();
        constexpr int datum = 2;
        {
            Snapshot bank;
            bank.shapes = theater.shapes;
            const int shore = map->shorePieces_;
            const Placement first{100,120,shore+11,datum,true};
            const Placement second{100,121,shore+11,datum,true};
            for (const auto& piece : {first,second})
                for (const auto& frame : bank.shapes.at(piece.tile).frames)
                    bank.cells[{piece.x+frame.x,piece.y+frame.y}] = {piece.tile,frame.sub,datum+frame.z,frame.ramp};
            auto& deck = bank.cells.at({101,121});
            deck.overlay = MapGenBridgeTiles::PavedHighX;
            deck.overlayData = 2;
            deck.locked = true;
            Check(!ReframeNativeStrip(bank,{first,second},{{100,120,shore+8,datum,true}},false),
                "ordinary strip fitting cannot change a reserved bridge bank");
            bool merged = false;
            for (int tile = shore+8; tile <= shore+10 && !merged; ++tile)
                merged = ReframeNativeStrip(bank,{first,second},{{100,120,tile,datum,true}},true);
            Check(merged && deck.locked && deck.overlay == MapGenBridgeTiles::PavedHighX
                && deck.overlayData == 2 && deck.level == datum,
                "surface-equivalent shoreline art preserves a raised highway deck and its frame");
        }
        ForCells(*map, [&](MapCell* cell, int x, int) {
            cell->IsoTileTypeIndex = map->clearTileIndex_;
            cell->Height = cell->SlopeIndex = 0;
            cell->Level = x <= 100 ? datum + 4 : datum;
        });
        const auto strip = [&](int slot, int y) {
            const int tile = map->shoreTileIndex_ + slot - 1;
            for (const auto& f : theater.shapes.at(tile).frames) {
                auto* cell = map->GetCellAt(100 + f.x, y + f.y);
                cell->IsoTileTypeIndex = tile;
                cell->Height = static_cast<uint8_t>(f.sub);
                cell->Level = datum + f.z;
            }
        };
        strip(15, 100);
        strip(16, 102);
        strip(18, 104);
        strip(18, 105);
        const auto runs = [&] {
            const auto scene = map->CaptureTerrainConnections();
            return CliffStyleRuns(scene, MapGenConnections::Check(scene));
        };
        const auto before = runs();
        Check(before.size() == 1 && before.front().repeatedGeometry && before.front().length == 2,
            "the pair of identical short strips is the only style violation in the six-cell run");
        Check(map->RefineCliffContours(true) == 0,
            "compaction must not replace two short strips with a third wide shape in the same run");
        const auto after = runs();
        Check(after.size() == 1 && after.front().repeatedGeometry && after.front().length == 2,
            "compaction leaves the two-cell violation for the contour reshaping pass");
    }
