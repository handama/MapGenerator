    void CoastalBackshore216004203()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();
        auto cfg=Config(1915351701u,0,100,100);
        cfg.global=map->RollGlobalOptions(1557928549u);cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=cfg.global.waterAmount=cfg.waterAmount=100;
        cfg.connectivity=64;cfg.SetEditorControls(83,37,false,0);
        cfg.overrideMapWidth=cfg.overrideMapHeight=80;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the original backshore replay initializes");LoadRampAttrs(*map);
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/216004203-before-watercliff.state",true,true);
        const auto reference=map->CaptureTerrainConnections();
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/216004203-final.state",true,true);
        const auto original=map->CaptureTerrainConnections();const auto random=map->RNG();
        const auto kind=[](const Snapshot& scene,const Cell& c) {
            const auto s=scene.shapes.find(c.tile);return s==scene.shapes.end()?Kind::Ground:s->second.kind;
        };
        const auto bare=[&](const Snapshot& scene,XY dry,XY wet) {
            const auto a=scene.cells.find(dry),b=scene.cells.find(wet);
            return a!=scene.cells.end() && b!=scene.cells.end() && a->second.level==b->second.level
                && kind(scene,a->second)==Kind::Ground && kind(scene,b->second)==Kind::Water;
        };
        Check(bare(original,{103,59},{103,58}) && bare(original,{110,70},{110,69}),"the exact old backshore has both reported exposed dry-water seams");
        for(const XY xy:{XY{103,59},XY{110,70}}) {
            Check(kind(reference,reference.cells.at(xy))==Kind::Shore && reference.cells.at(xy).level==0,
                "the immutable pre-cliff source retains each true low shore frame");
            Check(original.cells.at(xy).level==0,"the reported backshore is already at its correct low datum");
        }
        Check(map->RepairCoastalContacts(&reference)>0,"complete native shores reconnect around the original shared back cliffs");
        const auto repaired=map->CaptureTerrainConnections();const auto audit=CheckScene(repaired);
        Check(!bare(repaired,{103,59},{103,58}) && !bare(repaired,{110,70},{110,69}),"both frozen exposed seams are replaced by a continuous native coastline");
        Check(audit.HardErrors()==2 && audit.Count("low_bridge_landing")==2,
            "the full frozen coast is repaired while the two independent original bridge negative controls remain");
        for(const auto& entry:original.cells) {
            const auto& next=repaired.cells.at(entry.first);const auto& old=entry.second;
            Check(next.overlay==old.overlay && next.overlayData==old.overlayData,"backshore repair preserves all original bridge overlay bytes");
            Check(next.level==old.level,"backshore restoration never raises or flattens the original land planes");
        }
        for(const auto& piece:CheckScene(original).pieces) {
            const auto& shape=original.shapes.at(piece.tile);
            if(shape.kind!=Kind::Cliff || shape.slot<23 || !piece.complete)continue;
            for(const auto& frame:shape.frames) {
                const XY xy{piece.x+frame.x,piece.y+frame.y};const auto& old=original.cells.at(xy);const auto& next=repaired.cells.at(xy);
                Check(std::tie(old.tile,old.sub,old.level,old.ramp)==std::tie(next.tile,next.sub,next.level,next.ramp),
                    "every original shared back and filler frame retains its native image and height");
            }
        }
        auto expected=random,actual=map->RNG();bool sameRandom=true;
        for(int i=0;i<1024;++i)sameRandom&=expected.Next()==actual.Next();
        Check(sameRandom,"native backshore retiling does not consume the terrain random stream");
        const auto fingerprint=Fingerprint(*map);
        Check(map->RepairCoastalContacts(&reference)==0 && Fingerprint(*map)==fingerprint,"the repaired frozen backshore is idempotent");
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/coastal-backshore-216004203-final-repaired.state");
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/216004203-after-watercliff.state",true,true);
        Check(map->RepairCoastalContacts(&reference)>0 && map->AuditTerrainConnections().HardErrors()==0,
            "the same original pre-bridge coast restores its shore and passes all native constraints");
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/coastal-backshore-216004203-repaired.state");
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/216004203-final.state",true,true);
        Check(map->RepairCoastalContacts()>0,"the no-op controls start after ordinary contact repair");
        Check(bare(map->CaptureTerrainConnections(),{103,59},{103,58}),"the no-op controls retain an actually missing backshore");
        const auto unchanged=[&](const Snapshot& input,const char* message) {
            const auto before=map->CaptureTerrainConnections();
            const auto marks=map->decorativeTerrain_;
            const auto randomBefore=map->RNG();
            std::vector<std::tuple<int,int,int>> work;
            ForCells(*map,[&](MapCell*,int x,int y){work.emplace_back(x,y,map->WorkAt(x,y).Byte(69));});
            const int count=map->RepairCoastalContacts(&input);
            const auto after=map->CaptureTerrainConnections();bool same=count==0 && before.cells.size()==after.cells.size();
            for(const auto& e:before.cells) {
                const auto found=after.cells.find(e.first);
                if(found==after.cells.end()){same=false;continue;}
                const auto& a=e.second;const auto& b=found->second;
                same&=std::tie(a.tile,a.sub,a.level,a.ramp,a.locked,a.sand,a.waterfallPlane,a.overlay,a.overlayData)
                    ==std::tie(b.tile,b.sub,b.level,b.ramp,b.locked,b.sand,b.waterfallPlane,b.overlay,b.overlayData);
            }
            for(const auto& e:work)same&=map->WorkAt(std::get<0>(e),std::get<1>(e)).Byte(69)==std::get<2>(e);
            auto expectedRandom=randomBefore,actualRandom=map->RNG();
            for(int n=0;n<1024;++n)same&=expectedRandom.Next()==actualRandom.Next();
            Check(same && marks==map->decorativeTerrain_,message);
        };
        Snapshot empty;
        unchanged(empty,"an empty shore reference is a complete terrain, work, marker and RNG no-op");
        auto wrongDatum=reference;
        for(auto& e:wrongDatum.cells)e.second.level+=RandomMapGenerator::kMaxTerrainLevel+1;
        unchanged(wrongDatum,"an unusable shore reference cannot change any map state");
        std::vector<std::pair<MapCell*,int>> flags;
        ForCells(*map,[&](MapCell* c,int,int){flags.emplace_back(c,c->AltFlags);c->AltFlags|=AltCellFlags_ContainsBuilding;});
        unchanged(reference,"a fully protected coast cannot change terrain, work, marker bits or RNG");
        for(const auto& saved:flags)saved.first->AltFlags=static_cast<decltype(saved.first->AltFlags)>(saved.second);
    }
