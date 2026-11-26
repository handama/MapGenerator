    void WaterBridgeBankOpportunities()
    {
        using namespace MapGenConnections;using namespace MapGenWoodBridges;
        const auto wet=[](const Snapshot& scene,const Cell& c) {
            const auto shape=scene.shapes.find(c.tile);if(shape==scene.shapes.end())return false;
            if(shape->second.kind==Kind::Water)return true;
            for(const auto& frame:shape->second.frames)if(frame.sub==c.sub)
                return (shape->second.kind==Kind::Shore && (frame.terrain==9 || frame.terrain==10))
                    || (shape->second.kind==Kind::WaterCliff && frame.z==0)
                    || (shape->second.kind==Kind::WoodBridge && ((shape->second.slot==2 && frame.x>0) || (shape->second.slot==5 && frame.y>0)));
            return false;
        };
        const auto waterLevel=[](const Snapshot& scene,const Cell& cell) {
            const auto shape=scene.shapes.find(cell.tile);
            if(shape!=scene.shapes.end() && shape->second.kind==Kind::WoodBridge)
                for(const auto& frame:shape->second.frames)if(frame.sub==cell.sub)return cell.level-frame.z;
            return cell.level;
        };
        const auto preservesChannel=[&](const Snapshot& source,const Snapshot& after) {
            int addedShore=0;
            for(const auto& entry:source.cells) {
                const auto& cell=after.cells.at(entry.first);
                if(wet(source,entry.second)) {
                    // Native wet heads raise the three deck frames over
                    // their original water. Compare the underlying datum,
                    // rather than mistaking their deck height for dry land.
                    if(!wet(after,cell) || waterLevel(after,cell)!=waterLevel(source,entry.second))return false;
                } else if(wet(after,cell)) {
                    const auto shape=source.shapes.find(entry.second.tile);
                    if(shape==source.shapes.end() || shape->second.kind!=Kind::Shore || ++addedShore>16)return false;
                }
            }
            return true;
        };
        const auto output=std::filesystem::path("MapGenerator/Release/ShoreCliffPolish/BridgeOpportunities");std::filesystem::create_directories(output);
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(31001u,0,100,78);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=64;cfg.oreDensity=0;cfg.SetEditorControls(83,37,false,100);
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the flat-bank river opportunity initializes");LoadRampAttrs(*map);
        map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();map->baseLevel_=0;
        ForCells(*map,[&](MapCell* c,int x,int y) {
            c->IsoTileTypeIndex=std::abs(x-100)<=3?map->waterTileIndex_+8:0;c->Height=c->SlopeIndex=0;c->Level=0;c->OverlayTypeIndex=-1;c->AltFlags=0;
            map->WorkAt(x,y).Byte(69)=map->WorkAt(x,y).Byte(71)=0;map->WorkAt(x,y).data[14]=std::abs(x-100)<=3?7:0;
        });
        Check(map->BuildWaterShore(7,0,true),"a real narrow river receives complete native shore art before planning");map->PrepareWaterShores();
        const auto before=map->CaptureTerrainConnections();const auto random=map->RNG();
        Check(CheckScene(before).HardErrors()==0,"the flat-bank opportunity starts with a legal river and no manufactured cliffs");
        WriteConnectionState(*map,output/"flat-banks-before.state");
        const bool built=map->PlanWaterBridgeBanks(true);int overWater=0,ramps=0,heads=0,wetHeads=0;
        ForCells(*map,[&](MapCell* c,int,int){wetHeads+=!c->Height && (c->IsoTileTypeIndex==map->woodBridgeSetIndex_+1 || c->IsoTileTypeIndex==map->woodBridgeSetIndex_+4);overWater+=Overlay(c->OverlayTypeIndex) && map->IsWaterTile(c);ramps+=map->IsBigRampPiece(c);heads+=!c->Height && c->IsoTileTypeIndex>=map->woodBridgeSetIndex_ && c->IsoTileTypeIndex<map->woodBridgeSetIndex_+6;});
        Check(built && overWater>0 && heads>=2 && wetHeads==1 && ramps>0,
            "one planned axis grows a native wet head and a dry opposite bank with ramp access");
        std::printf("WET-BANK-OPPORTUNITY built=%d wet-heads=%d heads=%d\n",built?1:0,wetHeads,heads);
        const auto after=map->CaptureTerrainConnections();
        Check(preservesChannel(before,after) && CheckScene(after).HardErrors()==0,
            "bridge banks retain every original wet subframe and its water plane; native transitions wet at most sixteen old dry shore cells and no ordinary land");
        auto expected=random,actual=map->RNG();Check(expected.Next()==actual.Next(),"coordinated bank and bridge selection preserves the terrain random stream");
        WriteConnectionState(*map,output/"flat-banks-after.state");std::ofstream(output/"flat-banks-after.json")<<CheckScene(after).Json();

        // A protected bank cannot be raised just to manufacture a pair.
        for(const auto& e:before.cells){auto* c=map->GetCellAt(e.first.first,e.first.second);c->IsoTileTypeIndex=e.second.tile;c->Height=e.second.sub;c->Level=e.second.level;c->SlopeIndex=e.second.ramp;c->OverlayTypeIndex=e.second.overlay;c->OverlayData=e.second.overlayData;c->AltFlags=0;}
        map->structures_.clear();map->terrainObjects_.clear();map->placedBridges_.clear();map->decorativeTerrain_.clear();
        ForCells(*map,[&](MapCell* c,int,int){if(!map->IsWaterTile(c) && !map->IsShoreTile(c))c->AltFlags|=AltCellFlags_ContainsBuilding;});
        const auto protectedBefore=Fingerprint(*map);
        Check(!map->PlanWaterBridgeBanks(true) && Fingerprint(*map)==protectedBefore,"protected banks reject bridge opportunities without changing terrain or water");

        for(uint32_t seed:{271061750u,265218171u}) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto actualMap=std::make_unique<RandomMapGenerator>();auto actualCfg=Config(mix(seed^0xB7E15162u),0,100,78);
            actualCfg.global=actualMap->RollGlobalOptions(mix(seed^0x243F6A88u));actualCfg.randomSeed=static_cast<uint32_t>(actualCfg.global.seed04C);
            actualCfg.global.cliffDensity=100;actualCfg.global.waterAmount=actualCfg.waterAmount=78;
            actualCfg.overrideMapWidth=80;actualCfg.overrideMapHeight=120;actualCfg.playerCount=2;actualCfg.landType=RmLandType::Inland;actualCfg.connectivity=64;actualCfg.SetEditorControls(83,37,false,100);
            LoadTheaterFixture(*actualMap,0);Check(actualMap->GenerateMapBody(actualCfg),"the original feedback bridge opportunity initializes");LoadRampAttrs(*actualMap);
            const auto input=seed==271061750u
                ?std::filesystem::path("MapGenerator/Tests/Fixtures/DirectionFeedback/baseline-271061750/before-271061750/pre-water.bin.state")
                :std::filesystem::path("MapGenerator/Tests/Fixtures/ReliefShapeFeedback/baseline-20261030-135304/before-265218171/pre-water.bin.state");
            ReplayConnectionState(*actualMap,input,true,true);const auto original=actualMap->CaptureTerrainConnections();
            const auto beforeRandom=actualMap->RNG();const auto beforeHash=Fingerprint(*actualMap);
            const bool made=actualMap->PlanWaterBridgeBanks(true);const auto current=actualMap->CaptureTerrainConnections();
            int crossed=0,wetHeads=0;
            for(const auto& p:CheckScene(current).pieces) {
                const auto& shape=current.shapes.at(p.tile);
                wetHeads+=p.complete && shape.kind==Kind::WoodBridge && (shape.slot==2 || shape.slot==5);
            }
            for(const auto& e:original.cells) {
                const auto s=original.shapes.find(e.second.tile);if(s==original.shapes.end() || s->second.kind!=Kind::Water)continue;
                const auto& c=current.cells.at(e.first);
                crossed+=Overlay(c.overlay);
            }
            if(made) Check(crossed>0,"a successful feedback opportunity crosses actual original water");
            else Check(Fingerprint(*actualMap)==beforeHash,"an unavailable feedback opportunity restores every original terrain cell");
            if (seed==271061750u) Check(made,"the frozen reach with a useful crossing receives an elevated bridge");
            // The frozen reach is short enough to go around on foot. Its
            // best surveyed route saves 16 cells and the wet-bank planner
            // requires 30. Keep it as a negative fixture for unnecessary bridges.
            else Check(!made,"a frozen reach below the elevated bridge travel threshold remains unchanged");
            auto savedRandom=beforeRandom,newRandom=actualMap->RNG();
            const bool waterPreserved=preservesChannel(original,current);
            const bool constraintsPreserved=PreservesHardConstraints(original,current,CheckScene(original),CheckScene(current));
            const bool randomPreserved=savedRandom.Next()==newRandom.Next();
            std::printf("WOOD-BANK-PRESERVED water=%d constraints=%d rng=%d\n",waterPreserved,constraintsPreserved,randomPreserved);
            Check(waterPreserved && constraintsPreserved && randomPreserved,"feedback bank planning retains the original river, every existing constraint and the random stream");
            WriteConnectionState(*actualMap,output/(std::to_string(seed)+"-after.state"));
            std::ofstream(output/(std::to_string(seed)+"-after.json"))<<CheckScene(current).Json();
            std::printf("WOOD-BANK-FROZEN seed=%u built=%d wet-heads=%d original-water-crossed=%d hard=%d->%d\n",seed,made?1:0,wetHeads,crossed,CheckScene(original).HardErrors(),CheckScene(current).HardErrors());
        }
    }
