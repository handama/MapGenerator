    void CoastalFeedback216004203()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();
        auto settings=map->GetSettings();settings.MinTiberium=settings.MaxTiberium=0;
        settings.VegetationMinimums.assign(5,37);settings.VegetationMaximums.assign(5,37);map->SetSettings(settings);
        auto cfg=Config(1915351701u,0,100,100);
        cfg.global=map->RollGlobalOptions(1557928549u);cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=cfg.global.waterAmount=cfg.waterAmount=100;
        cfg.connectivity=64;cfg.playerCount=2;cfg.oreDensity=0;cfg.SetEditorControls(83,37,false,0);
        cfg.overrideMapWidth=cfg.overrideMapHeight=80;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"reported coastal feedback replay initializes");LoadRampAttrs(*map);
        const int hard=ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/216004203-final.state",true,true);
        const auto original=map->CaptureTerrainConnections();const auto audit=CheckScene(original);
        Check(original.cells.size()==12720,"the complete reported eighty-by-eighty field is restored");
        Check(hard==9 && audit.Count("water_cliff_water_side")==6 && audit.Count("cliff_shore_clearance")==1
            && audit.Count("low_bridge_landing")==2,"the immutable original distinguishes the reported shore-surface defects from independent bridge defects");
        std::set<int> wetOwners;
        for(const auto xy:{XY{138,80},XY{139,81},XY{139,82},XY{140,83},XY{140,84},XY{140,85}}) {
            auto found=std::find_if(audit.issues.begin(),audit.issues.end(),[&](const Issue& i){return i.hard && i.code=="water_cliff_water_side" && i.x==xy.first && i.y==xy.second;});
            Check(found!=audit.issues.end(),"every original wet cliff foot touching the shore's fully dry frame is rejected");
            if(found!=audit.issues.end())wetOwners.insert(found->piece);
        }
        Check(wetOwners.size()==3,"all three water cliff images identified by the user are covered");
        // Deleting a bridge is only a contrast, never a shore-surface fix.
        auto noBridge=original;
        for(int x=137;x<=139;++x)for(int y=72;y<=80;++y){auto& c=noBridge.cells.at({x,y});c.overlay=-1;c.overlayData=0;}
        const auto contrast=CheckScene(noBridge);
        Check(contrast.HardErrors()==7 && contrast.Count("water_cliff_water_side")==6 && contrast.Count("cliff_shore_clearance")==1,
            "deleting bridge overlays does not fix or conceal the reported water-cliff surface problem");
        const auto rng=map->RNG();Check(map->RepairCoastalContacts()>0,"the exact final cliff layout receives an audited native shore repair");
        const auto repaired=map->CaptureTerrainConnections();const auto after=CheckScene(repaired);
        Check(after.Count("water_cliff_water_side")==0 && after.Count("cliff_shore_clearance")==0,
            "the repaired original layout clears every reported wet/dry and land-cliff shoreline contact");
        Check(after.HardErrors()==2 && after.Count("low_bridge_landing")==2,
            "shore repair preserves the independent original bridge negative controls without new defects");
        for(const auto& e:original.cells) {
            const auto& next=repaired.cells.at(e.first);
            Check(next.overlay==e.second.overlay && next.overlayData==e.second.overlayData,"shore repair preserves every original bridge overlay byte");
        }
        auto expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"shore repair preserves the terrain random stream");
        auto legal=repaired;
        for(int x=137;x<=139;++x)for(int y=72;y<=80;++y){auto& c=legal.cells.at({x,y});c.overlay=-1;c.overlayData=0;}
        Check(CheckScene(legal).HardErrors()==0,"the repaired complete terrain is legal independently of the historical bridge");
        for(const auto scope:{RepairScope::All,RepairScope::Shores,RepairScope::Cliffs}) {
            auto input=legal;const auto result=Repair(input,512,16,scope);
            Check(result.before.HardErrors()==0 && result.after.HardErrors()==0 && result.candidates==0
                && result.accepted==0 && result.rejected==0 && !result.budgetExhausted,"legal full maps skip impossible repair searches");
        }
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/216004203-after-watercliff.state",true,true)==7,
            "the original pre-bridge layout independently reproduces all seven surface-contact errors");
        Check(map->RepairCoastalContacts()>0 && map->AuditTerrainConnections().HardErrors()==0,
            "the same frozen coastal geometry repairs completely before bridges are considered");
        map->PlaceHighWoodBridges(true);map->PlaceLowBridges();int ends=0;
        ForCells(*map,[&](MapCell* c,int,int){ends+=c->OverlayData==1 && (c->OverlayTypeIndex==92 || c->OverlayTypeIndex==94 || c->OverlayTypeIndex==96 || c->OverlayTypeIndex==98);});
        Check(ends>=2,"the repaired original coast still receives a useful low bridge");
        Check(map->AuditTerrainConnections().HardErrors()==0,"all cliff, shoreline, bridge and height constraints pass on the complete repaired layout");
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/coastal-feedback-216004203-repaired.state");
    }
