    static double NativeDirectionExcess(const MapGenConnections::Snapshot& scene)
    {
        using namespace MapGenConnections;
        constexpr int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        const auto audit=MapGenConnections::Check(scene);
        using Key=std::tuple<int,int,int,int,int>;
        std::map<Key,std::pair<int,int>> ports;
        std::set<int> remaining;
        for(size_t i=0;i<audit.pieces.size();++i) {
            const auto& p=audit.pieces[i];const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff) || s.ports.size()!=2
                || s.ports[0].domain!=Domain::Cliff || s.ports[1].domain!=Domain::Cliff)continue;
            remaining.insert(static_cast<int>(i));
            for(int end=0;end<2;++end){const auto& e=s.ports[end];ports[{p.x+e.x,p.y+e.y,e.dir,e.side,p.datum+e.datum}]={static_cast<int>(i),end};}
        }
        const auto next=[&](int id,int end) {
            const auto& p=audit.pieces[id];const auto& e=scene.shapes.at(p.tile).ports[end];
            const auto it=ports.find({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.datum+e.datum});
            return it==ports.end()?std::pair<int,int>{-1,-1}:it->second;
        };
        double excess=0;
        while(!remaining.empty()) {
            int root=*remaining.begin(),enter=0;
            for(int id:remaining)for(int e=0;e<2;++e)if(next(id,e).first<0){root=id;enter=e;goto foundStart;}
        foundStart:
            std::vector<std::pair<double,double>> line;
            int id=root,in=enter;
            const auto point=[&](int n,int e) {
                const auto& p=audit.pieces[n];const auto& port=scene.shapes.at(p.tile).ports[e];
                return std::pair<double,double>{p.x+port.x+.5*dx[port.dir],p.y+port.y+.5*dy[port.dir]};
            };
            line.push_back(point(id,in));
            while(remaining.erase(id)) {
                line.push_back(point(id,in^1));
                const auto n=next(id,in^1);id=n.first;in=n.second;if(id<0)break;
            }
            if(id==root)for(size_t i=1,n=(std::min)(line.size(),size_t{9});i<n;++i)line.push_back(line[i]);
            excess+=MapGenPathStyle::DirectionRunExcess(line,6);
        }
        return excess;
    }

    void EarlyNativeCliffDiversity()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(127954674u,0,100,31);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=100;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the immutable reported map initializes");LoadRampAttrs(*map);
        ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WadingFeedback/90741328-regions.state",true,true);
        const auto before=map->CaptureTerrainConnections();const auto random=map->RNG();
        const double old=NativeDirectionExcess(before);
        Check(old>0,"the original pre-decoration layout retains its real over-six-cell cliff runs");
        map->RefineConnectedTiles(false,true,0,true);
        const auto after=map->CaptureTerrainConnections();const double current=NativeDirectionExcess(after);
        std::printf("EARLY-NATIVE-DIVERSITY excess=%.3f->%.3f hard=%d\n",old,current,CheckScene(after).HardErrors());
        Check(current<1e-7,"all native directions in the frozen complete map obey the six-cell limit before hills and objects");
        Check(CheckScene(after).HardErrors()==0 && PreservesLandAccess(before,after),"early native bends retain complete images, ports and land access");
        auto actual=map->RNG(),expected=random;Check(actual.Next()==expected.Next(),"early geometry edits do not change the random stream");
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/early-native-feedback.state");
    }

    void FrozenRiverCliffPlateauFusion()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();
        auto cfg=Config(958434327u,0,100,31);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=100;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"the reported river plateau map initializes");
        LoadRampAttrs(*map);
        Check(ReplayConnectionState(*map,
            "MapGenerator/Tests/Fixtures/WadingFeedback/91151250-before-plateau-fusion.state",true,true)==0,
            "both original cliffs are complete before fusion");
        const auto before=map->CaptureTerrainConnections();
        constexpr XY inlandSeed{60,29}, coastalSeed{57,39}, gap{60,32};
        const auto raisedFloor=[](const Snapshot& scene,XY start) {
            std::set<XY> seen{start};
            std::vector<XY> queue{start};
            constexpr XY steps[]={{1,0},{-1,0},{0,1},{0,-1}};
            for(size_t i=0;i<queue.size();++i) for(const auto& step:steps) {
                const XY at{queue[i].first+step.first,queue[i].second+step.second};
                const auto cell=scene.cells.find(at);
                if(cell==scene.cells.end())continue;
                const auto& c=cell->second;
                if(c.level==4 && !c.ramp && !c.sand && !c.locked && !c.waterfallPlane
                    && !scene.shapes.count(c.tile) && seen.insert(at).second)queue.push_back(at);
            }
            return seen;
        };
        const auto inland=raisedFloor(before,inlandSeed);
        const auto coast=raisedFloor(before,coastalSeed);
        Check(!inland.count(coastalSeed) && before.cells.at(gap).level==0,
            "the two raised floors start separated by the low strip at 60,32");

        // The terrain capture omits the planner state. Restore the observed
        // contact, the native wall from its matching ports, and the wet cells
        // of the narrow channel below that wall.
        auto& contact=map->plateauWaterContacts_.emplace_back();
        contact.core=coastalSeed;contact.shore={55,47};contact.river=0;contact.station=30;contact.intoY=1;
        contact.dryCore.assign(coast.begin(),coast.end());
        constexpr XY wallAnchors[]={
            {61,45},{60,43},{60,45},{60,41},{59,46},{60,40},{58,47},
            {61,39},{58,48},{62,37},{56,47},{62,35},{54,46},{61,33},
            {53,46},{60,33},{53,44},{58,33},{56,33},{55,35},{53,36}
        };
        const auto audit=CheckScene(before);
        for(const auto& at:wallAnchors) {
            const auto piece=std::find_if(audit.pieces.begin(),audit.pieces.end(),[&](const Placement& p) {
                const auto kind=before.shapes.at(p.tile).kind;
                return p.x==at.first && p.y==at.second && p.complete && p.datum==contact.datum
                    && (kind==Kind::Cliff || kind==Kind::WaterCliff);
            });
            Check(piece!=audit.pieces.end(),"the recorded coastal wall image is present");
            if(piece==audit.pieces.end())return;
            contact.wall.push_back(*piece);
        }
        // Each pair is an inclusive wet interval along Y, for X=53 to 61.
        constexpr XY wetIntervals[]={{48,54},{48,51},{49,51},{49,52},{50,52},{49,53},{48,53},{47,53},{46,54}};
        for(size_t i=0;i<std::size(wetIntervals);++i) {
            const int x=53+static_cast<int>(i);
            const auto [y0,y1]=wetIntervals[i];
            contact.channel.emplace_back(x,y0);
            for(int y=y0;y<=y1;++y)contact.channelArea.emplace(x,y);
        }
        const int side=map->size_.workSide;
        map->ordinaryPlateauCells_.assign(static_cast<size_t>(side)*side,0);
        for(const auto& [x,y]:inland)map->ordinaryPlateauCells_[x+y*side]=1;
        map->plateauWaterContactsAssembled_=true;
        Check(map->WaterLandformsIntact(before),"the restored contact witnesses a continuous river and native bank");

        map->MergePlateauWaterContacts();
        const auto after=map->CaptureTerrainConnections();
        const auto joined=raisedFloor(after,inlandSeed);
        std::printf("FROZEN-PLATEAU-FUSION width=%d retained=%zu floor=%zu\n",
            contact.fusionWidth,contact.ordinaryWall.size(),contact.mergedGround.size());
        Check(contact.fusionWidth>=5 && !contact.ordinaryWall.empty() && !contact.mergedGround.empty()
            && joined.count(gap) && joined.count(coastalSeed),
            "the original raised floors connect through the gap with a retained ordinary cliff wall");
        Check(CheckScene(after).HardErrors()==0 && PreservesLandAccess(before,after)
            && map->WaterLandformsIntact(after),
            "the retained wall connects by native ports to the wet bank and preserves river and land access");
    }

    void NativeWaterBridgeCrossings()
    {
        using namespace MapGenConnections;
        const auto output=std::filesystem::path("MapGenerator/Release/WaterCliffQA/NativeWaterBridges");
        std::filesystem::create_directories(output);
        for (bool acrossY : {false,true}) for (int width : {2,3,4,8}) {
            auto map=std::make_unique<RandomMapGenerator>();
            auto cfg=Config(491u,0,100,31);cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=100;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"native shallow crossing field initializes");LoadRampAttrs(*map);
            map->baseLevel_=0;
            ForCells(*map,[&](MapCell* cell,int x,int y) {
                const int depth=acrossY?y:x;
                const bool water=depth>=90 && depth<90+width;
                cell->IsoTileTypeIndex=water?map->waterTileIndex_:0;
                cell->Height=cell->SlopeIndex=0;cell->Level=0;cell->OverlayTypeIndex=-1;cell->AltFlags=0;
                map->WorkAt(x,y)=WorkCell();map->WorkAt(x,y).data[14]=water?7:0;
            });
            Check(map->SmoothWaterBody(7,0,true),"the crossing begins on real native river shores");
            ForCells(*map,[&](MapCell* cell,int,int) {if(map->IsWaterTile(cell)){cell->IsoTileTypeIndex=map->waterTileIndex_+8;cell->Height=0;}});
            const auto before=map->CaptureTerrainConnections();
            Check(CheckScene(before).HardErrors()==0,"the original narrow/wide river is fully closed");
            const auto rng=map->RNG();
            const int built=map->PlaceWaterBridges();
            const auto after=map->CaptureTerrainConnections();
            const auto audit=CheckScene(after);
            std::printf("NATIVE-WATER-BRIDGE axis=%d width=%d built=%d hard=%d\n",acrossY,width,built,audit.HardErrors());
            if(width==2)Check(built>0,"a narrow channel receives the actual WaterBridge set before wood or road bridges");
            if(width==8)Check(!built,"wide water is never filled just to manufacture a shallow crossing");
            Check(audit.HardErrors()==0 && PreservesLandAccess(before,after),"both complete banks, all four shore terminals and the old land routes survive");
            auto actual=map->RNG(),expected=rng;Check(actual.Next()==expected.Next(),"shallow crossing selection preserves the random stream");
            const auto hash=Fingerprint(*map);Check(map->PlaceWaterBridges()==0 && Fingerprint(*map)==hash,"native shallow crossings respect spacing and are idempotent");
            WriteConnectionState(*map,output/(std::to_string(acrossY)+"-"+std::to_string(width)+".state"));
            if(built) {
                auto broken=after;
                const auto piece=std::find_if(audit.pieces.begin(),audit.pieces.end(),[&](const Placement& p){return after.shapes.at(p.tile).kind==Kind::WaterBridge;});
                const auto& shape=after.shapes.at(piece->tile);
                const auto& f=shape.frames.back();broken.cells.at({piece->x+f.x,piece->y+f.y}).tile=0;
                Check(CheckScene(broken).Count("incomplete_image")>0,"a missing native crossing subtile is a real structural defect");
            }
        }
    }

    void LongWadingRiverBank()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(127954674u,0,100,31);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=100;
        cfg.global.cliffDensity=100;cfg.global.cliffMassifs=4;cfg.global.cliffTerraces=2;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"a long real river bank initializes");LoadRampAttrs(*map);
        map->baseLevel_=0;map->genCode_=7;
        ForCells(*map,[&](MapCell* cell,int x,int y) {
            const bool water=x>=95 && x<=110 && y>=60 && y<=140;
            cell->IsoTileTypeIndex=water?map->waterTileIndex_:0;cell->Height=cell->SlopeIndex=0;
            cell->Level=0;cell->OverlayTypeIndex=-1;cell->AltFlags=0;
            map->WorkAt(x,y)=WorkCell();map->WorkAt(x,y).data[14]=water?7:0;
        });
        Check(map->SmoothWaterBody(7,0,true),"the long river receives real complete shore images");
        ForCells(*map,[&](MapCell* cell,int,int) {if(map->IsWaterTile(cell)){cell->IsoTileTypeIndex=map->waterTileIndex_+8;cell->Height=0;}});
        std::vector<MapGenConnections::XY> course;
        for(int y=66;y<=134;++y)course.emplace_back(102,y);
        map->riverCourses_.push_back(course);map->plannedRiverPaths_=1;
        // Exercise the same candidate planning and complete native seam
        // transaction, with qualified dry cores frozen independently of the
        // unrelated multi-tier plateau/ramp generator.
        map->waterSourceCodes_.assign(static_cast<size_t>(map->size_.workSide)*map->size_.workSide,-1);
        std::vector<RandomMapGenerator::PlateauCandidate> candidates;
        ForCells(*map,[&](MapCell* cell,int x,int y) {
            if(map->IsWaterTile(cell) || map->IsShoreTile(cell))map->waterSourceCodes_[x+map->size_.workSide*y]=7;
            if(!map->IsPlaceholderTile(cell))return;
            bool clear=true;
            for(int yy=-3;yy<=3 && clear;++yy)for(int xx=-3;xx<=3;++xx) {
                const auto* next=map->GetCellAt(x+xx,y+yy);
                if(!next || !map->IsPlaceholderTile(next)){clear=false;break;}
            }
            if(clear)candidates.push_back({x,y,0,map->CoordHash(x,y,cfg.mapRngSeed)});
        });
        Check(map->BuildPlateauWaterContacts(2,cfg.mapRngSeed,candidates)>0,"the shared ordinary plateau planner accepts a long bank");
        Check(map->MaterializePlateauWaterContacts(),"the shared production transaction materializes both native banks");
        int longest=0;
        for(const auto& contact:map->plateauWaterContacts_)longest=(std::max)(longest,contact.bankSpan);
        const auto scene=map->CaptureTerrainConnections();const auto audit=CheckScene(scene);
        std::printf("LONG-WADING-RIVER contacts=%zu longest-bank=%d direction-excess=%.3f hard=%d\n",
            map->plateauWaterContacts_.size(),longest,NativeDirectionExcess(scene),audit.HardErrors());
        Check(longest>=31,"a suitable long original river bank produces more than thirty consecutive water stations");
        Check(map->WaterLandformsIntact(scene) && audit.HardErrors()==0,"the long bank keeps its native joins and complete continuous river water");
        Check(NativeDirectionExcess(scene)<1e-7,"a long wading bank uses actual direction changes within every six cells");
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/long-wading-river.state");
    }

    void WaterCliffToeResidue()
    {
        using namespace MapGenConnections;
        auto map=WaterCliffTeachingMap();auto scene=map->CaptureTerrainConnections();
        // A wet cliff toe is as much a water boundary as a wet shore frame.
        // Freeze a small pocket against the real native W08 foot.
        const XY at{52,75};
        scene.cells.at(at)={0,0,0,0,false,false};
        for (const XY step : {XY{51,75},XY{53,75},XY{52,76}})
            scene.cells.at(step)={map->waterTileIndex_+8,0,0,0,false,false};
        const auto& cliff=scene.cells.at({52,74});
        Check(scene.shapes.count(cliff.tile) && scene.shapes.at(cliff.tile).kind==Kind::WaterCliff,"the frozen residue abuts the real wet cliff foot");
        const auto groups=UnsupportedWaterGround(scene);
        Check(std::any_of(groups.begin(),groups.end(),[&](const auto& group){return std::find(group.begin(),group.end(),at)!=group.end();}),
            "plain land next to a wet cliff toe cannot escape the residue checker");
        auto repaired=scene;Check(ClearUnsupportedWaterGround(repaired)>0 && repaired.cells.at(at).tile!=0,"the native toe pocket returns to complete single-cell water");
        auto protectedPocket=scene;protectedPocket.cells.at(at).locked=true;
        ClearUnsupportedWaterGround(protectedPocket);Check(protectedPocket.cells.at(at).tile==0,"protected toe ground is retained as one transaction");

        // Local footprint from seed 90741328 at the reported editor sliders.
        // The two clear cells sit against the high frames of real C29/C38.
        auto backPocket=map->CaptureTerrainConnections();
        backPocket.cells.clear();
        for(int y=82;y<=85;++y)for(int x=128;x<=129;++x)
            backPocket.cells[{x,y}]={map->waterTileIndex_+8,0,2,0,false,false};
        for(int y=83;y<=84;++y)backPocket.cells.at({129,y}).tile=0;
        backPocket.cells[{130,83}]={map->shoreTileIndex_+28,0,6,0,false,false};
        backPocket.cells[{130,84}]={map->shoreTileIndex_+37,0,6,0,false,false};
        auto dryExit=backPocket;
        dryExit.cells.at({128,83}).tile=0;
        Check(UnsupportedWaterGround(dryExit).empty(),"a longer dry ledge is not treated as a small residue pocket");
        Check(ClearUnsupportedWaterGround(backPocket)==2,"the reported two-cell back-wall pocket becomes water");
    }
    void UnseamedWaterCliffPocket()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(91398656u, 0, 100, 31);
        cfg.overrideMapWidth = 80; cfg.overrideMapHeight = 120; cfg.connectivity = 100;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "the reported water pocket fixture initializes");
        LoadRampAttrs(*map);
        ReplayConnectionState(*map, "MapGenerator/Tests/Fixtures/WadingFeedback/91398656-unseamed-cliff-pocket.state", true, true);
        const auto before = map->CaptureTerrainConnections();
        const auto audit = MapGenConnections::Check(before);
        Check(audit.Count("unseamed_water_cliff_pocket") == 1, "the original water against bare land is reported");

        const XY pool{144, 92}, wetToe{143, 92}, road{144, 90};
        auto protectedPocket = before;
        protectedPocket.cells.at(pool).locked = true;
        Check(!Repair(protectedPocket, 4, 1).accepted, "a protected pocket is never partially dried");

        const auto repair = map->RepairTerrainConnections(16, 4);
        const auto after = map->CaptureTerrainConnections();
        const auto& toe = after.cells.at(wetToe);
        Check(repair.accepted == 1 && CheckScene(after).HardErrors() == 0, "the whole puddle and its water cliff retire in one repair");
        Check(after.cells.at(pool).tile == 0 && after.shapes.at(toe.tile).kind == Kind::Cliff
            && toe.level == before.cells.at(wetToe).level, "the reported low plane is dry beside an ordinary cliff at the original elevation");
        Check(after.cells.at(road).tile == before.cells.at(road).tile, "the nearby trail is retained");
    }
