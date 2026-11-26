    int RampReachableWaterIslands(RandomMapGenerator& map)
    {
        using namespace MapGenConnections;
        const auto scene=map.CaptureTerrainConnections();
        const auto pass=[&](const Cell& c) {
            if(c.ramp<0 || c.ramp>=19)return false;
            const auto art=scene.shapes.find(c.tile);if(art==scene.shapes.end())return true;
            const auto* f=CoastSnapshotFrame(scene,c);
            return f && (art->second.kind==Kind::Shore?f->terrain==14:art->second.kind==Kind::Ramp && f->terrain!=15);
        };
        static const int z[19][4]={{0,0,0,0},{0,1,1,0},{0,0,1,1},{1,0,0,1},{1,1,0,0},
            {0,0,1,0},{0,0,0,1},{1,0,0,0},{0,1,0,0},{0,1,1,1},{1,0,1,1},{1,1,0,1},
            {1,1,1,0},{0,1,2,1},{1,0,1,2},{2,1,0,1},{1,2,1,0},{0,1,0,1},{1,0,1,0}};
        const int dx[]={1,0,-1,0},dy[]={0,1,0,-1};
        const int aedge[4][2]={{1,2},{3,2},{0,3},{0,1}},bedge[4][2]={{0,3},{0,1},{1,2},{3,2}};
        std::set<XY> marked;
        for(const auto& e:scene.cells)if(map.decorativeTerrain_[e.first.first+map.size_.workSide*e.first.second]&16)marked.insert(e.first);
        int accessible=0;
        while(!marked.empty()) {
            std::vector<XY> group{*marked.begin()};marked.erase(marked.begin());
            for(size_t q=0;q<group.size();++q)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                const XY at{group[q].first+xx,group[q].second+yy};if(marked.erase(at))group.push_back(at);
            }
            int left=group.front().first,right=left,top=group.front().second,bottom=top,wetWalls=0;
            for(const auto at:group) {
                left=(std::min)(left,at.first);right=(std::max)(right,at.first);top=(std::min)(top,at.second);bottom=(std::max)(bottom,at.second);
                const auto art=scene.shapes.find(scene.cells.at(at).tile);wetWalls+=art!=scene.shapes.end() && art->second.kind==Kind::WaterCliff;
            }
            if(!wetWalls)continue;
            using State=std::tuple<int,int,int>;std::set<State> seen;std::vector<State> queue;
            const auto inside=[&](XY at){return at.first>=left-6 && at.first<=right+6 && at.second>=top-6 && at.second<=bottom+6;};
            for(const auto& e:scene.cells) {
                const auto art=scene.shapes.find(e.second.tile);
                if(inside(e.first) && e.second.level==map.baseLevel_ && art!=scene.shapes.end() && art->second.kind==Kind::Shore && pass(e.second)) {
                    State start{e.first.first,e.first.second,0};if(seen.insert(start).second)queue.push_back(start);
                }
            }
            for(size_t q=0;q<queue.size();++q) {
                const auto [x,y,phase]=queue[q];const auto& a=scene.cells.at({x,y});
                for(int d=0;d<4;++d) {
                    const XY at{x+dx[d],y+dy[d]};const auto b=scene.cells.find(at);if(!inside(at) || b==scene.cells.end() || !pass(b->second))continue;
                    bool joined=true;for(int k=0;k<2;++k)joined&=a.level+z[a.ramp][aedge[d][k]]==b->second.level+z[b->second.ramp][bedge[d][k]];
                    if(!joined)continue;
                    const auto art=scene.shapes.find(b->second.tile);const bool ramp=art!=scene.shapes.end() && art->second.kind==Kind::Ramp;
                    int next=phase;
                    if(!phase){if(ramp)next=1;else if(b->second.level>=map.baseLevel_+4)continue;}
                    else if(phase==1 && !ramp)next=art==scene.shapes.end() && b->second.level>=map.baseLevel_+4?2:0;
                    State step{at.first,at.second,next};if(seen.insert(step).second)queue.push_back(step);
                }
            }
            int upper=0,reached=0;
            for(const auto at:group) {
                const auto& c=scene.cells.at(at);
                if(!scene.shapes.count(c.tile) && c.level>=map.baseLevel_+4){++upper;reached+=seen.count({at.first,at.second,2})!=0;}
            }
            std::printf("RAMP-ISLAND-PROOF bbox=%d,%d-%d,%d upper=%d via-native-ramp=%d\n",left,top,right,bottom,upper,reached);
            if(upper>=80 && reached==upper)++accessible;
        }
        return accessible;
    }

    void ReplayRampIslandFixture(const char* fixture,const char* directory,const char* uiSeed,const char* amount,const char* playerCount="2")
    {
        const char* input=std::getenv("RMG_BENCH_WATER_INPUT");const std::string oldInput=input?input:"";
        const char* output=std::getenv("RMG_BENCH_WATER_OUT");const std::string oldOutput=output?output:"";
        const char* seed=std::getenv("RMG_BENCH_SEED");const std::string oldSeed=seed?seed:"";
        const char* water=std::getenv("RMG_BENCH_WATER");const std::string oldWater=water?water:"";
        const char* players=std::getenv("RMG_BENCH_PLAYERS");const std::string oldPlayers=players?players:"";
        struct Restore {std::string input,output,seed,water,players;~Restore(){_putenv_s("RMG_BENCH_WATER_INPUT",input.c_str());_putenv_s("RMG_BENCH_WATER_OUT",output.c_str());_putenv_s("RMG_BENCH_SEED",seed.c_str());_putenv_s("RMG_BENCH_WATER",water.c_str());_putenv_s("RMG_BENCH_PLAYERS",players.c_str());}} restore{oldInput,oldOutput,oldSeed,oldWater,oldPlayers};
        _putenv_s("RMG_BENCH_SEED",uiSeed);_putenv_s("RMG_BENCH_WATER",amount);_putenv_s("RMG_BENCH_PLAYERS",playerCount);
        _putenv_s("RMG_BENCH_WATER_INPUT",fixture);_putenv_s("RMG_BENCH_WATER_OUT",directory);
        WaterCliff220Stage();
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,100);cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the frozen ramp-island result initializes");LoadRampAttrs(*map);
        ReplayConnectionState(*map,std::filesystem::path(directory)/"after.state",true,true);
        Check(RampReachableWaterIslands(*map)>0,"the original water-stage input produces a substantial island reached from dry shore through actual native ramp frames");
        ForCells(*map,[&](MapCell* c,int,int){if(map->IsBigRampPiece(c)){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;}});
        Check(RampReachableWaterIslands(*map)==0,"removing native ramps exposes the inaccessible-island counterexample instead of accepting a slope-free fallback");
    }

    void WaterCliffRampIsland220()
    {
        ReplayRampIslandFixture("MapGenerator/Tests/Fixtures/WaterCliffs/220227671-ramp-island-input.bin",
            "MapGenerator/Release/CoastalArtifactFeedback/ramp-island-220","220227671","100");
    }

    void WaterCliffRampIsland251()
    {
        ReplayRampIslandFixture("MapGenerator/Tests/Fixtures/WaterCliffs/251179750-water100-ramp-island-input.bin",
            "MapGenerator/Release/CoastalArtifactFeedback/ramp-island-251-water100","251179750","100");
        ReplayRampIslandFixture("MapGenerator/Tests/Fixtures/WaterCliffs/251179750-water84-ramp-island-input.bin",
            "MapGenerator/Release/CoastalArtifactFeedback/ramp-island-251-water84","251179750","84","8");
    }

    void WaterCliffIslandSurface251()
    {
        using namespace MapGenConnections;
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(mix(251179750u^0xB7E15162u),0,100,100);
        cfg.global=map->RollGlobalOptions(mix(251179750u^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=cfg.global.waterAmount=cfg.waterAmount=100;
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.landType=RmLandType::Inland;cfg.connectivity=64;
        cfg.SetEditorControls(83,37,false,100);
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the actual island refinement input initializes");LoadRampAttrs(*map);
        const char* input="MapGenerator/Tests/Fixtures/WaterCliffs/251179750-water100-objects-before-refinement.state";
        ReplayConnectionState(*map,input,true,true);const auto original=map->CaptureTerrainConnections();
        std::set<XY> floor;
        for(const auto& e:original.cells)if((map->decorativeTerrain_[e.first.first+map->size_.workSide*e.first.second]&16)
            && e.second.tile==0 && e.second.level==map->baseLevel_+4 && !e.second.ramp)floor.insert(e.first);
        Check(floor.size()==127,"the exact frozen island retains all 127 original upper ground cells before refinement");
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/251179750-water100-final-lost-floor.state",true,true);
        const auto negative=map->CaptureTerrainConnections();int replaced=0;
        for(const auto at:floor)replaced+=negative.shapes.count(negative.cells.at(at).tile)!=0;
        Check(replaced==4,"the frozen final output independently exposes four island ground cells consumed by cliff art");
        ReplayConnectionState(*map,input,true,true);const auto rng=map->RNG();map->RefineConnectedTiles(false);
        const auto repaired=map->CaptureTerrainConnections();bool preserved=true;
        for(const auto at:floor) {
            const auto& c=repaired.cells.at(at);
            preserved&=!repaired.shapes.count(c.tile) && c.level==original.cells.at(at).level;
        }
        Check(preserved,"cosmetic cliff joins preserve every original walkable upper island cell and its plane");
        Check(CheckScene(repaired).HardErrors()==0 && RampReachableWaterIslands(*map)>0,
            "the exact refinement replay retains complete native joins and real low-shore-to-ramp island access");
        auto expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"protecting the existing island top preserves the terrain random stream");
        WriteConnectionState(*map,"MapGenerator/Release/CoastalArtifactFeedback/251179750-top-preserved.state");
    }

    void CoastalArtifacts220227671()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,100);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=64;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"reported coastal artifacts initialize");LoadRampAttrs(*map);
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/220227671-feedback-before.state",true,true);
        const auto original=map->CaptureTerrainConnections();const auto before=CheckScene(original);
        std::printf("COAST-ARTIFACTS before=%d dry-in-water=%d ground-plane=%d\n",before.HardErrors(),before.Count("land_cliff_water_side"),before.Count("cliff_ground_plane"));
        Check(before.Count("land_cliff_water_side")>=6,"the original six land faces in water are independent checker negatives");
        Check(EnclosedCliffGroundPlane(original,{89,61})==0,"the original enclosed upper square belongs to the low cliff plane");
        const auto rng=map->RNG();
        Check(map->RepairCoastalContacts()>0,"native wet counterparts repair the original reported faces and enclosed ground");
        const auto repaired=map->CaptureTerrainConnections();
        for(const XY at:{XY{49,93},XY{59,81},XY{61,83},XY{150,133},XY{161,116},XY{163,119}}) {
            const auto& c=repaired.cells.at(at);const auto art=repaired.shapes.find(c.tile);
            Check(art!=repaired.shapes.end() && art->second.kind==Kind::WaterCliff,"every reported low-water cliff uses a native water version");
        }
        Check(map->GetCellAt(89,61)->Level==0,"the exact reported square is lowered without removing neighbouring cliffs");
        Check(map->AuditTerrainConnections().HardErrors()==0,"the entire repaired frozen map satisfies all terrain constraints");
        Check(map->RefineWaterCliffTiles()>0,"the original wet staircase merges small turns into native large turns");
        const auto styled=map->CaptureTerrainConnections();const auto styledAudit=CheckScene(styled);
        int largeTurns=0,smallTurns=0;
        for(const auto& p:styledAudit.pieces)if(p.x>=47 && p.x<=56 && p.y>=90 && p.y<=101) {
            const auto& s=styled.shapes.at(p.tile);if(s.kind==Kind::WaterCliff){largeTurns+=s.slot==1;smallTurns+=s.slot==2;}
        }
        Check(largeTurns>0 && smallTurns>0,"the reported staircase mixes large and small wet turns");
        Check(styledAudit.HardErrors()==0 && PreservesLandAccess(repaired,styled),"corner variation preserves whole-map constraints and existing routes");
        auto expected=rng,actual=map->RNG();bool same=true;for(int n=0;n<1024;++n)same&=expected.Next()==actual.Next();
        Check(same,"the frozen repairs preserve the terrain random stream");
        const auto fingerprint=Fingerprint(*map);
        Check(map->RepairCoastalContacts()==0 && map->RefineWaterCliffTiles()==0 && Fingerprint(*map)==fingerprint,"reported coastal repairs are idempotent");
        WriteConnectionState(*map,"MapGenerator/Release/CoastalArtifactFeedback/220227671-repaired.state");
        std::ofstream("MapGenerator/Release/CoastalArtifactFeedback/220227671-repaired.json")<<styledAudit.Json();

        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/220227671-feedback-micro-decoration.state",true,true);
        Check(map->GetCellAt(89,61)->IsoTileTypeIndex==map->shoreTileIndex_+26,"the frozen final-connection input still owns the original sparse back image");
        map->RepairCoastalContacts();map->RefineConnectedTiles(false);
        Check(map->GetCellAt(89,61)->Level==0,"retiring the original sparse image settles its low-side hole in the same transaction");
        Check(map->AuditTerrainConnections().HardErrors()==0,"the exact final-connection replay leaves the complete map legal");
        WriteConnectionState(*map,"MapGenerator/Release/CoastalArtifactFeedback/220227671-final-connection-repaired.state");
    }

    void ShoreIsland251179750()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,84);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=64;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the reported inland shore island initializes");LoadRampAttrs(*map);
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/251179750-water84-before.state",true,true);
        const auto original=map->CaptureTerrainConnections();const auto before=CheckScene(original);
        const auto islands=UnsupportedShoreIslands(original,before);
        Check(before.Count("shore_island_on_land")==4 && islands.size()==1 && islands.front().size()==4,
            "the original four-piece island on mainland is an independent checker negative");
        if(islands.empty())return;
        auto repaired=original;
        Check(FillUnsupportedShoreIslands(repaired,&before)==4,"the unsupported closed ring rejoins its surrounding dry mainland");
        std::set<XY> footprint;
        for(const auto& p:islands.front())for(const auto& f:original.shapes.at(p.tile).frames)footprint.emplace(p.x+f.x,p.y+f.y);
        auto clipped = original;
        clipped.cells.erase(*footprint.begin());
        Check(FillUnsupportedShoreIslands(clipped,&before)==0,
              "a local draft may not replace an unsupported ring that extends past its cell set");
        bool bounded=true;
        for(const auto& e:original.cells) {
            const auto& a=e.second;const auto& b=repaired.cells.at(e.first);
            bounded&=a.level==b.level && a.overlay==b.overlay && a.overlayData==b.overlayData && a.locked==b.locked;
            if(!footprint.count(e.first))bounded&=std::tie(a.tile,a.sub,a.ramp,a.sand)==std::tie(b.tile,b.sub,b.ramp,b.sand);
        }
        Check(bounded,"removing the invalid ring preserves all real coasts, water, cliffs, roads, levels and overlays outside its complete footprint");
        const auto after=CheckScene(repaired);
        Check(after.Count("shore_island_on_land")==0 && PreservesHardConstraints(original,repaired,before,after)
            && PreservesLandAccess(original,repaired),"repair clears the shoreline negative without sacrificing native constraints or land access");
        auto locked=original;locked.cells.at({89,123}).locked=true;
        Check(FillUnsupportedShoreIslands(locked)==0 && locked.cells.at({89,123}).tile==original.cells.at({89,123}).tile,
            "a protected shore frame prevents the entire ring transaction");

        auto ocean=original;for(auto& e:ocean.cells)e.second={map->waterTileIndex_+8,0,0,0,false,false};
        Snapshot island;
        Check(StageReplacement(ocean,{},islands.front(),island),"the exact same four shore images form a native island in real water");
        Check(CheckScene(island).HardErrors()==0 && FillUnsupportedShoreIslands(island)==0,
            "a genuine four-piece island surrounded by water is preserved");
        auto land=ocean;for(auto& e:land.cells)e.second={land.beachTile,0,0,0,false,true};
        const int shore=map->shorePieces_;
        const std::vector<Placement> pond{{80,120,shore+32,0,true},{82,120,shore+38,0,true},
            {82,122,shore+36,0,true},{80,122,shore+34,0,true}};
        Snapshot lake;Check(StageReplacement(land,{},pond,lake),"native inward shore corners form the pond positive control");
        Check(CheckScene(lake).HardErrors()==0 && FillUnsupportedShoreIslands(lake)==0,
            "a small pond keeps its water inside and is not mistaken for an unsupported island");
        Check(FillUnsupportedShoreIslands(repaired)==0,"the repaired mainland shore ring is idempotent");
        for(const auto& e:repaired.cells) {
            auto* c=map->GetCellAt(e.first.first,e.first.second);c->IsoTileTypeIndex=e.second.tile;c->Height=static_cast<uint8_t>(e.second.sub);
        }
        map->RepairCoastalContacts();
        Check(map->AuditTerrainConnections().HardErrors()==0,"the original complete water84 final map passes all strengthened constraints after repair");
        WriteConnectionState(*map,"MapGenerator/Release/CoastalArtifactFeedback/251179750-water84-repaired.state");
    }

    void WaterCliffStrip251179750()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,84);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=64;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the actual repeated wet strip initializes");LoadRampAttrs(*map);
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/251179750-water84-post-change-corners.state",true,true);
        const auto original=map->CaptureTerrainConnections();
        Check(CheckScene(original).HardErrors()==0,"the actual four repeated wet strips are a visual counterexample despite valid native joins");
        for(int y=85;y<=88;++y)Check(map->GetCellAt(132,y)->IsoTileTypeIndex==map->waterCliffsIndex_+17,
            "the frozen same-art WC18 sequence has four real native pieces");
        const auto random=map->RNG();Check(map->RefineWaterCliffTiles()>0,"repeated one-cell wet strips merge into wide native strips");
        const auto repaired=map->CaptureTerrainConnections();
        for(int y=85;y<=88;++y) {
            const auto& s=repaired.shapes.at(map->GetCellAt(132,y)->IsoTileTypeIndex);
            Check(s.kind==Kind::WaterCliff && s.slot>=15 && s.slot<=17,"every part of the original run now belongs to a two-cell wet strip");
        }
        Check(CheckScene(repaired).HardErrors()==0 && PreservesLandAccess(original,repaired),"wet strip compression preserves complete native images, shores and land access");
        auto expected=random,actual=map->RNG();Check(expected.Next()==actual.Next(),"wet strip compression preserves the terrain random stream");
        const auto hash=Fingerprint(*map);Check(map->RefineWaterCliffTiles()==0 && Fingerprint(*map)==hash,"wet strip compression and art variation are idempotent");
        WriteConnectionState(*map,"MapGenerator/Release/CoastalArtifactFeedback/251179750-wet-strips-repaired.state");
    }
