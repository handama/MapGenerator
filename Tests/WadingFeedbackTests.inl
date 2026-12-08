    static double NativeDirectionExcess(const MapGenConnections::Snapshot& scene)
    {
        double excess = 0;
        const auto audit = MapGenConnections::Check(scene);
        for (const auto& run : MapGenConnections::CliffStyleRuns(scene, audit)) {
            // A repeating turn may change direction at every piece. Its
            // pattern length is measured separately from a straight run.
            if (!run.repeatedGeometry && !run.repeatedCorners && !run.repeatedPattern && !run.directionPenalty
                && !run.horizontalWetRepeat && !run.horizontalDryRepeat) excess += run.length - run.limit;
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
        map->RefineCliffContours();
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
        ReplayConnectionState(*map,
            "MapGenerator/Tests/Fixtures/WadingFeedback/91151250-before-plateau-fusion.state",true,true);
        auto before=map->CaptureTerrainConnections();
        const auto sourceAudit = CheckScene(before);
        // The old capture predates the ramp apron check. Close that native
        // shore joint in the working copy before exercising the dry fusion.
        if (sourceAudit.HardErrors()) {
            Check(sourceAudit.HardErrors() == 1 && sourceAudit.Count("ramp_shore_clearance") == 1
                && RefitIslandRampShore(before, sourceAudit, cfg.mapRngSeed),
                "the frozen ramp apron is closed by the shared shore fit");
            map->ApplyTerrainConnectionChanges(before);
            before = map->CaptureTerrainConnections();
        }
        Check(CheckScene(before).HardErrors() == 0, "both original cliffs and their shore are complete before fusion");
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
            const int center = (y0 + y1) / 2;
            contact.riverSections.push_back({static_cast<int>(i), {x,center}, 0, center-y0, y1-center});
            for(int y=y0;y<=y1;++y)contact.channelArea.emplace(x,y);
        }
        const int side=map->size_.workSide;
        map->ordinaryPlateauCells_.assign(static_cast<size_t>(side)*side,0);
        for(const auto& [x,y]:inland)map->ordinaryPlateauCells_[x+y*side]=1;
        Check(map->PlateauWaterContactsIntact(before),"the restored contact witnesses a continuous river and native bank");

        Check(map->MaterializePlateauWaterContacts(),"the production contact plan commits both the bank and the dry return");
        if (map->plateauWaterContacts_.empty()) return;
        const auto& result = map->plateauWaterContacts_.front();
        const auto after=map->CaptureTerrainConnections();
        const auto joined=raisedFloor(after,inlandSeed);
        std::printf("FROZEN-PLATEAU-FUSION width=%d retained=%zu floor=%zu\n",
            result.fusionWidth,result.ordinaryWall.size(),result.mergedGround.size());
        Check(result.fusionWidth>=5 && !result.ordinaryWall.empty() && !result.mergedGround.empty()
            && joined.count(gap) && joined.count(coastalSeed),
            "the original raised floors connect through the gap with a retained ordinary cliff wall");
        Check(CheckScene(after).HardErrors()==0 && PreservesLandAccess(before,after)
            && map->WaterLandformsIntact(after),
            "the retained wall connects by native ports to the wet bank and preserves river and land access");
    }

    void FrozenRiverBendSections()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(123, 0, 0);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 80;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "the temperate bend fixture loads native shapes");
        LoadRampAttrs(*map);

        auto bend = map->CaptureTerrainConnections();
        bend.cells.clear();
        std::ifstream input("MapGenerator/Tests/Fixtures/WadingFeedback/river-valley-bend.txt");
        int x, y, tile, sub, level, ramp;
        while (input >> x >> y >> tile >> sub >> level >> ramp)
            bend.cells[{x, y}] = {tile, sub, level, ramp};
        Check(bend.cells.size() == 254, "the original bend and adjacent cells are present");
        if (bend.cells.size() != 254) return;

        const int wet = map->waterCliffsIndex_, cliff = map->shoreTileIndex_;
        const std::vector<Placement> wall{
            {42,81,wet+15,0,true}, {43,79,wet+8,0,true}, {45,78,wet+2,0,true},
            {42,80,cliff+33,0,true}, {44,78,cliff+33,0,true}
        };
        Snapshot bare, restored;
        const bool closed = StageReplacement(bend, wall, {}, bare) && StageReplacement(bare, {}, wall, restored);
        Check(closed, "the original bend is restored with complete native TMP footprints");
        if (!closed) return;
        const auto before = CheckScene(bend);
        const auto after = CheckScene(restored);
        Check(PreservesHardConstraints(bend, restored, before, after),
              "restoring the native bend keeps the original surrounding ports");

        RandomMapGenerator::PlateauWaterContact contact;
        contact.river = 0;
        contact.bendStation = 2;
        contact.wall = wall;
        contact.riverSections = {
            {0,{44,82},3,1,0}, {1,{44,81},3,1,0}, {2,{44,80},3,1,0},
            {3,{45,80},0,1,0}, {4,{46,81},0,1,0}
        };
        for (const auto& section : contact.riverSections)
            contact.channelArea.insert(section.center);
        contact.channelArea.emplace(45, 81);
        const std::set<int> all{0, 1, 2, 3, 4};
        Check(map->ReadRiverBankSections(restored, contact) == all,
              "one bank meets the real wetted surface across both local directions");
        const auto upper = LandRouteParents(restored, {40,75});
        Check(upper.count({46,75}) == 1, "the native bend keeps the reference land anchors connected");

        auto blocked = restored;
        blocked.cells.at({44,81}) = {0,0,0,0};
        Check(map->ReadRiverBankSections(blocked, contact).empty(),
              "the designated bend cannot borrow a wet shortcut outside the frozen channel");

        auto wrong = contact;
        for (auto& section : wrong.riverSections)
            section.outward ^= 2;
        Check(map->ReadRiverBankSections(restored, wrong).empty(),
              "reversing local directions cannot credit the same native wall to the opposite bank");

        auto misplaced = wall;
        ++misplaced[1].x;
        Snapshot broken;
        const bool placed = StageReplacement(bare, {}, misplaced, broken);
        Check(!placed || !PreservesHardConstraints(bend, broken, before, CheckScene(broken)),
              "a shifted wet corner cannot keep all of the original native joins");
    }

    void FrozenValleyShoulders()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(123, 0, 0);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "the valley shoulders load temperate shapes");
        LoadRampAttrs(*map);

        auto fixture = map->CaptureTerrainConnections();
        fixture.cells.clear();
        std::ifstream input("MapGenerator/Tests/Fixtures/WadingFeedback/river-valley-shoulders.txt");
        int x, y, tile, sub, level, ramp;
        while (input >> x >> y >> tile >> sub >> level >> ramp)
            fixture.cells[{x, y}] = {tile, sub, level, ramp};
        Check(fixture.cells.size() == 427, "both reference transitions include their surroundings");
        if (fixture.cells.size() != 427) return;

        const int wet = map->waterCliffsIndex_, cliff = map->shoreTileIndex_, shore = map->shorePieces_;
        const std::vector<Placement> entry{{49,93,wet+24}, {49,92,cliff+33}, {50,91,wet+8},
                                           {47,92,cliff}, {50,94,shore+8}};
        const std::vector<Placement> exit{{115,58,wet+25}, {114,58,wet+7},
                                          {115,57,cliff+17}, {117,58,shore+2}};
        for (const auto* shoulder : {&entry, &exit}) {
            Snapshot bare, rebuilt;
            const bool fit = StageReplacement(fixture, *shoulder, {}, bare)
                && StageReplacement(bare, {}, *shoulder, rebuilt);
            Check(fit, "each reference shoulder restamps all three native branches");
            if (!fit) continue;

            const auto& transition = shoulder->front();
            const auto report = CheckScene(rebuilt);
            const auto atTransition = [&](const Audit& audit, const Issue& issue) {
                if (!issue.hard || issue.piece < 0) return false;
                const auto& piece = audit.pieces[issue.piece];
                return piece.x == transition.x && piece.y == transition.y && piece.tile == transition.tile;
            };
            Check(std::none_of(report.issues.begin(), report.issues.end(), [&](const Issue& issue) {
                return atTransition(report, issue);
            }), "the transition meets dry cliff, wet cliff and shore at the original datum");

            Snapshot missingShore;
            const bool removed = StageReplacement(rebuilt, {shoulder->back()}, {}, missingShore);
            Check(removed, "the negative fixture removes just the native shore mate");
            if (!removed) continue;
            const auto broken = CheckScene(missingShore);
            Check(std::any_of(broken.issues.begin(), broken.issues.end(), [&](const Issue& issue) {
                return issue.code == "shore_port" && atTransition(broken, issue);
            }), "matched cliff ports alone cannot accept a missing third shore port");
        }
    }

    void NativeWaterBridgeCrossings()
    {
        using namespace MapGenConnections;
        const auto output=std::filesystem::path("MapGenerator/Release/WaterCliffQA/NativeWaterBridges");
        std::filesystem::create_directories(output);
        {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(1029474175u, 0, 100, 51);
            cfg.overrideMapWidth = 80;
            cfg.overrideMapHeight = 120;
            LoadTheaterFixture(*map, 0);
            Check(map->GenerateMapBody(cfg), "the crossing from seed 1029474175 initializes");
            LoadRampAttrs(*map);
            ReplayConnectionState(*map, "MapGenerator/Tests/Fixtures/WadingFeedback/1029474175-crossing.state", true, true);
            const auto scene = map->CaptureTerrainConnections();
            const auto before = MapGenConnections::Check(Crop(scene, 111, 74, 125, 87));
            Check(std::any_of(before.issues.begin(), before.issues.end(), [&](const Issue& issue) {
                return issue.hard && issue.code == "shore_port" && issue.x == 117 && issue.y == 81
                    && issue.tile == map->waterBridgeIndex_ + 1;
            }), "the frozen crossing fails because its corner turns the shore edge back into the waterway");
        }
        struct Reach { int width, length; };
        const Reach reaches[] = {{2,0}, {3,0}, {4,0}, {8,0}, {2,10}, {2,60}};
        for (bool acrossY : {false,true}) for (const auto& reach : reaches) {
            const int width = reach.width;
            auto map=std::make_unique<RandomMapGenerator>();
            auto cfg=Config(491u,0,100,31);cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.connectivity=100;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"native shallow crossing field initializes");LoadRampAttrs(*map);
            map->baseLevel_=0;
            ForCells(*map,[&](MapCell* cell,int x,int y) {
                const int depth=acrossY?y:x;
                const int along = acrossY ? x : y;
                const bool water=depth>=90 && depth<90+width
                    && (!reach.length || std::abs(along - 100) < reach.length / 2);
                cell->IsoTileTypeIndex=water?map->waterTileIndex_:0;
                cell->Height=cell->SlopeIndex=0;cell->Level=0;cell->OverlayTypeIndex=-1;cell->AltFlags=0;
                map->WorkAt(x,y)=WorkCell();map->WorkAt(x,y).data[14]=water?7:0;
            });
            Check(map->BuildWaterShore(7,0,true),"the crossing begins on real native river shores");
            ForCells(*map,[&](MapCell* cell,int,int) {if(map->IsWaterTile(cell)){cell->IsoTileTypeIndex=map->waterTileIndex_+8;cell->Height=0;}});
            const auto before=map->CaptureTerrainConnections();
            Check(CheckScene(before).HardErrors()==0,"the original narrow/wide river is fully closed");
            const auto rng=map->RNG();
            auto plan=before;
            const int built=map->PlaceWaterBridges(plan);
            const auto after=map->CaptureTerrainConnections();
            const auto audit=CheckScene(after);
            std::printf("NATIVE-WATER-BRIDGE axis=%d width=%d length=%d built=%d hard=%d\n",acrossY,width,reach.length,built,audit.HardErrors());
            if(width==2 && reach.length!=10)Check(built>0,"a narrow channel with a useful crossing receives the actual WaterBridge set");
            if(reach.length==10)Check(!built,"the short detour around a small pool does not justify a shallow bridge");
            if(width==8)Check(!built,"wide water is never filled just to manufacture a shallow crossing");
            Check(audit.HardErrors()==0 && PreservesLandAccess(before,after),"both complete banks, all four shore terminals and the old land routes survive");
            if (built) Check(audit.Count("beach_missing") == 0, "the crossing publishes the green apron with its banks");
            auto actual=map->RNG(),expected=rng;Check(actual.Next()==expected.Next(),"shallow crossing selection preserves the random stream");
            const auto hash=Fingerprint(*map);Check(map->PlaceWaterBridges(plan)==0 && Fingerprint(*map)==hash,"native shallow crossings respect spacing and are idempotent");
            WriteConnectionState(*map,output/(std::to_string(acrossY)+"-"+std::to_string(width)
                + (reach.length ? "-" + std::to_string(reach.length) : "") + ".state"));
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
        Check(map->BuildWaterShore(7,0,true),"the long river receives real complete shore images");
        ForCells(*map,[&](MapCell* cell,int,int) {if(map->IsWaterTile(cell)){cell->IsoTileTypeIndex=map->waterTileIndex_+8;cell->Height=0;}});
        std::vector<MapGenConnections::XY> course;
        for(int y=66;y<=134;++y)course.emplace_back(102,y);
        map->riverCourses_.push_back({std::move(course), {}});map->plannedRiverPaths_=1;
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
        for (const auto& bank : map->plateauWaterContacts_) {
            Check(bank.HasRiverJunctions() && !bank.AwaitsRiverContour() && !bank.edits.empty(),
                "the highway survey receives the complete dry and wet contour draft");
            for (const auto& end : bank.riverJunctions) {
                Check(std::any_of(bank.edits.begin(),bank.edits.end(),[&](const auto& edit) {
                    return edit.result.tile == end.piece.tile && edit.result.level >= end.piece.datum;
                }),"the closed draft keeps the two selected native transition images");
            }
        }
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

    void BackedRiverShoreSplice()
    {
        using namespace MapGenConnections;
        std::ifstream file("MapGenerator/Tests/Fixtures/WadingShore/inner-bank-isolated-shore.state");
        int width, height, base;
        if (!(file >> width >> height >> base)) {
            Check(false,"the original isolated river shore window is available");
            return;
        }
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(127954674u,0);
        cfg.overrideMapWidth = width;
        cfg.overrideMapHeight = height;
        LoadTheaterFixture(*map,0);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"the original shoreline fixture initializes");
            return;
        }
        LoadRampAttrs(*map);
        auto scene = map->CaptureTerrainCatalogue();
        scene.baseLevel = base;
        TerrainCells::Entries cells;
        int x,y,tile,sub,level,ramp,locked,decor,overlay,data;
        while (file >> x >> y >> tile >> sub >> level >> ramp >> locked >> decor >> overlay >> data)
            cells.push_back({{x,y},{tile,sub,level,ramp,locked!=0,tile==scene.beachTile,false,overlay,data}});
        if (cells.size() != 783) {
            Check(false,"the captured river window contains every original frame");
            return;
        }
        scene.cells.Assign(std::move(cells));
        const auto original = scene;
        const auto audit = MapGenConnections::Check(scene);
        const std::set<XY> oldSplice{{97,97},{97,98},{98,97},{98,98}};
        const std::set<XY> exposed{{95,97},{95,98},{96,97},{96,98}};
        Check(std::any_of(audit.issues.begin(),audit.issues.end(),[](const Issue& issue) {
            return issue.hard && issue.code=="shore_water_side" && issue.x==97 && issue.y==98;
        }),"the original obsolete shore splice still reproduces the wrong water side");
        auto protectedScene = scene;
        protectedScene.cells.at({97,98}).locked = true;
        Check(!RetireBackedShoreSplices(protectedScene,audit,oldSplice,exposed),
            "a fixed gameplay cell prevents reclaiming the whole spare splice");
        Check(RetireBackedShoreSplices(scene,audit,oldSplice,exposed)==6,
            "the unused shore image and its two exposed sand frames return to the river together");
        const int water = WaterFillTile(scene);
        for (const auto& [at, prior] : original.cells) {
            const auto& cell = scene.cells.at(at);
            const bool retired = oldSplice.count(at) || at==XY{95,98} || at==XY{96,98};
            Check(retired ? cell.tile==water && cell.level==prior.level
                : std::tie(cell.tile,cell.sub,cell.level,cell.ramp)==std::tie(prior.tile,prior.sub,prior.level,prior.ramp),
                "retiring the side splice preserves the live shore at 100,97 and every other native frame");
        }
    }

    void LongBentValley()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(127954674u, 0, 100, 31);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.connectivity = 100;
        cfg.global.cliffDensity = 100;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "the controlled valley field initializes");
        LoadRampAttrs(*map);
        map->baseLevel_ = 0;
        map->genCode_ = 7;
        std::vector<XY> course;
        for (int x = 65; x <= 104; ++x) course.emplace_back(x, 91);
        for (int step = 1; step <= 24; ++step) {
            const double angle = step * 1.5707963267948966 / 24;
            const XY center{104 + static_cast<int>(std::lround(13 * std::sin(angle))),
                             104 - static_cast<int>(std::lround(13 * std::cos(angle)))};
            if (course.back() != center) course.push_back(center);
        }
        for (int y = 105; y <= 140; ++y) course.emplace_back(117, y);
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            const bool water = std::any_of(course.begin(), course.end(), [&](XY at) {
                const int dx = at.first - x, dy = at.second - y;
                return dx * dx + dy * dy <= 25;
            });
            cell->IsoTileTypeIndex = water ? map->waterTileIndex_ : 0;
            cell->Height = cell->SlopeIndex = cell->Level = 0;
            cell->OverlayTypeIndex = -1; cell->AltFlags = 0;
            map->WorkAt(x, y) = WorkCell();
            map->WorkAt(x, y).data[14] = water ? 7 : 0;
        });
        Check(map->BuildWaterShore(7, 0, true), "the prepared bend has native shores");
        ForCells(*map, [&](MapCell* cell, int, int) {
            if (map->IsWaterTile(cell)) {
                cell->IsoTileTypeIndex = map->waterTileIndex_ + 8;
                cell->Height = 0;
            }
        });
        map->riverCourses_.push_back({std::move(course), {}});
        map->plannedRiverPaths_ = 1;
        map->waterSourceCodes_.assign(map->GetWorkCellCount(), -1);
        std::vector<RandomMapGenerator::PlateauCandidate> candidates;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            if (map->IsWaterTile(cell) || map->IsShoreTile(cell))
                map->waterSourceCodes_[x + map->size_.workSide * y] = 7;
            if (!map->IsPlaceholderTile(cell)) return;
            for (int dy = -3; dy <= 3; ++dy) for (int dx = -3; dx <= 3; ++dx) {
                const auto* next = map->GetCellAt(x + dx, y + dy);
                if (!next || !map->IsPlaceholderTile(next)) return;
            }
            candidates.push_back({x, y, 0, map->CoordHash(x, y, cfg.mapRngSeed)});
        });
        const std::filesystem::path out("MapGenerator/Release/WadingBendProbe");
        std::filesystem::create_directories(out);
        map->SetOutputDir(out.wstring());
        WriteConnectionState(*map, out / "input.state");
        RandomMapGenerator::RegionalLayoutDraft draft(*map);
        const int banks = map->BuildPlateauWaterContacts(2, cfg.mapRngSeed, candidates);
        Check(banks == 2 && std::all_of(map->plateauWaterContacts_.begin(), map->plateauWaterContacts_.end(),
            [](const auto& bank) { return bank.bendStation >= 0 && bank.HasRiverJunctions() && !bank.AwaitsRiverContour(); }),
            "both banks close their native dry returns and wet arcs on the height draft");
        RandomMapGenerator::RegionalContourPlan contours;
        const bool anchors = map->MaterializePlateauWaterContacts(nullptr,
            RandomMapGenerator::PlateauWaterContactPass::FixAnchors, &contours);
        if (anchors) {
            XY conflict;
            Check(draft.PrepareOrdinaryContours(contours,conflict),"the fixed water contacts accept their planned contour frames");
            WriteConnectionState(*map, out / "anchors.state");
            map->PublishRegionalContourFrames(contours);
        }
        const bool committed = anchors && map->MaterializePlateauWaterContacts();
        if (committed) draft.PublishTerrain();
        const auto scene = map->CaptureTerrainConnections();
        WriteConnectionState(*map, out / "output.state");
        const auto& plans = map->plateauWaterContacts_;
        const int hardErrors = CheckScene(scene).HardErrors();
        std::printf("LONG-BEND-VALLEY planned=%d committed=%d contacts=%zu hard=%d\n",
                    banks, committed, plans.size(), hardErrors);
        Check(hardErrors == 0, "the complete frozen valley passes the map-wide native audit");
        if (plans.size() == 2) {
            const auto a = map->ReadRiverBankSections(scene, plans[0]);
            const auto b = map->ReadRiverBankSections(scene, plans[1]);
            int begin = plans[0].bendStation, end = begin;
            if (a.count(begin) && b.count(begin)) {
                while (a.count(begin - 1) && b.count(begin - 1)) --begin;
                while (a.count(end + 1) && b.count(end + 1)) ++end;
            }
            std::printf("LONG-BEND-VALLEY turn=%d,%d water-stations=%zu,%zu overlap=%d,%d\n",
                        plans[0].bendStation, plans[1].bendStation, a.size(), b.size(), begin, end);
            Check(committed && plans[0].bendStation >= 0 && plans[0].bendStation == plans[1].bendStation
                  && end - begin + 1 >= 31 && map->WaterLandformsIntact(scene),
                  "both native banks share more than thirty continuous wet stations around one bend");
        } else {
            Check(false, "the controlled valley commits two native banks around the same turn");
        }

        std::vector<Issue> routeIssues;
        const auto routes = map->ReserveRiverBankRoutes(routeIssues);
        Check(routeIssues.empty() && routes.size() == 2, "each bend bank reserves an actual lower landing and its planned crest");
        if (routes.size() != 2) return;
        // The noise field is fitted after the two transition blocks. Use
        // the crest of the fitted height plan as the upper witness. The
        // slope must reach it on this bank after reading back the tiles.
        const auto routeObstacles = map->OccupiedLandCells(scene);
        for (const auto& plan : plans) {
            const auto route = std::find_if(routes.begin(),routes.end(),[&](const auto& candidate) {
                return candidate.upper == plan.core;
            });
            if (route == routes.end()) {
                Check(false,"each route belongs to its own bank's planned crest");
                continue;
            }
            const auto base = scene.cells.find(route->lower);
            const auto crest = scene.cells.find(plan.core);
            const auto access = LandRouteParents(scene,route->lower,routeObstacles);
            const bool adjacentToRamp = std::any_of(plan.edits.begin(),plan.edits.end(),[&](const auto& edit) {
                const auto& cell = scene.cells.at(edit.at);
                const auto shape = scene.shapes.find(cell.tile);
                return cell.level == plan.datum && shape != scene.shapes.end() && shape->second.kind == Kind::Ramp
                    && std::abs(edit.at.first-route->lower.first)+std::abs(edit.at.second-route->lower.second) == 1;
            });
            std::printf("LONG-BEND-ACCESS bank=%d lower=%d,%d planned-crest=%d,%d reachable=%d\n",
                plan.bank,route->lower.first,route->lower.second,route->upper.first,route->upper.second,
                static_cast<int>(access.count(plan.core)));
            Check(adjacentToRamp && base != scene.cells.end() && base->second.level == plan.datum
                  && crest != scene.cells.end() && crest->second.level == plan.datum + 4
                  && access.count(plan.core),
                "the bent bank keeps a real slope route from its own low landing to its highland");
        }
        const auto reserved = map->CaptureTerrainConnections();
        for (const auto& route : routes) {
            const XY at = route.upper;
            const int datum = reserved.cells.at(at).level - 4;
            const std::vector<Placement> cliff{{at.first, at.second, map->shoreTileIndex_ + 38, datum, true}};
            Snapshot trial;
            Check(StageReplacement(scene, {}, cliff, trial), "a native C39 footprint fits the unreserved crest");
            Check(!StageReplacement(reserved, {}, cliff, trial), "the same C39 cannot take the reserved landing");
        }
        for (const auto& at : map->protectedLandRouteCells_) {
            // Bank routes have their own reservation; startHillFlats_ is the
            // optional starting-area mask and is not initialized by this
            // fixture. Check the actual snapshot and work-cell protections.
            Check(reserved.cells.at(at).locked && map->WorkAt(at.first, at.second).Byte(69)
                  && map->WorkAt(at.first, at.second).Byte(71),
                "the retained bank path is reserved against terrain and decoration");
        }
        map->RebuildVegetation(map->protectedLandRouteCells_);
        const auto finished = map->CaptureTerrainConnections();
        std::set<XY> occupied;
        for (const auto& object : map->terrainObjects_)
            occupied.emplace(object.coords.X, object.coords.Y);
        for (const auto& foundation : finished.foundations)
            occupied.insert(foundation.begin(), foundation.end());
        for (const auto& route : routes)
            Check(finished.cells.at(route.upper).level == finished.cells.at(route.lower).level + 4
                && LandRouteParents(finished, route.lower, occupied).count(route.upper),
                "vegetation preserves the designated landing and four-level ascent on each bank");
        Check(map->WaterLandformsIntact(finished) && CheckScene(finished).HardErrors() == 0,
              "the finished valley keeps its banks, water and native joins after route reservation");
        WriteConnectionState(*map, out / "reserved-surface.state");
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
        Check(std::any_of(groups.begin(),groups.end(),[&](const auto& group){return std::find(group.cells.begin(),group.cells.end(),at)!=group.cells.end();}),
            "plain land next to a wet cliff toe cannot escape the residue checker");
        auto repaired=scene;Check(ClearUnsupportedWaterGround(repaired)>0 && repaired.cells.at(at).tile!=0,"the native toe pocket returns to complete single-cell water");
        auto protectedPocket=scene;protectedPocket.cells.at(at).locked=true;
        ClearUnsupportedWaterGround(protectedPocket);Check(protectedPocket.cells.at(at).tile==0,"protected toe ground is retained as one transaction");

        // A retired wet cliff can leave its bare crest at the upper grade.
        auto raised=scene;
        raised.cells.at(at).level=4;
        const auto raisedProof=MapGenConnections::Check(raised);
        Check(std::any_of(raisedProof.issues.begin(),raisedProof.issues.end(),[&](const auto& issue) {
            return issue.code=="water_ground_residue" && XY{issue.x,issue.y}==at && issue.expected==0 && issue.actual==4;
        }),"a detached crest four levels above the wet toe is also reported");
        Check(ClearUnsupportedWaterGround(raised,&raisedProof)>0 && raised.cells.at(at).tile==map->WaterFillTile()
            && raised.cells.at(at).level==0,"repair uses the surrounding water plane for the detached crest");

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

        // Seed 109686703 has two exposed water cells and a separate wet toe.
        // The slopes facing the water start one level below its surface.
        Snapshot sloped = before;
        sloped.cells.clear();
        sloped.foundations.clear();
        std::ifstream input("MapGenerator/Tests/Fixtures/WadingFeedback/109686703-sloped-cliff-pocket.state");
        int width, height, x, y, locked, mark;
        Cell cell;
        input >> width >> height >> sloped.baseLevel;
        while (input >> x >> y >> cell.tile >> cell.sub >> cell.level >> cell.ramp
                     >> locked >> mark >> cell.overlay >> cell.overlayData) {
            cell.locked = locked != 0;
            cell.sand = cell.tile == sloped.beachTile;
            sloped.cells.emplace(XY{x, y}, cell);
        }
        Check(input.eof() && sloped.cells.size() == 340, "the original sloped cliff pocket region is restored");
        if (sloped.cells.size() != 340) return;
        const auto slopedAudit = MapGenConnections::Check(sloped);
        Check(slopedAudit.Count("unseamed_water_cliff_pocket") == 2,
              "both the puddle against lower ramps and the isolated wet toe are reported");
        const auto fixed = Repair(sloped, 16, 4);
        Check(fixed.accepted == 2 && fixed.after.Count("unseamed_water_cliff_pocket") == 0,
              "the sloped pocket and its detached wet toe repair independently");
        const auto& dryToe = sloped.cells.at({55, 81});
        Check(sloped.cells.at({51, 79}).tile == 0 && sloped.cells.at({52, 79}).tile == 0
              && sloped.shapes.at(dryToe.tile).kind == Kind::Cliff && dryToe.level == 2,
              "drying the two pockets keeps their native cliff heights");
    }
