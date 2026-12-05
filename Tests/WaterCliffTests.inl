    std::unique_ptr<RandomMapGenerator> WaterCliffTeachingMap()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(317);
        cfg.overrideMapWidth=cfg.overrideMapHeight=80;cfg.connectivity=100;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"water-cliff teaching map initializes");LoadRampAttrs(*map);
        map->structures_.clear();map->startingPoints_.clear();
        ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=0;c->OverlayTypeIndex=-1;c->AltFlags=0;});
        const int hard=ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/reference.state",true,true);
        Check(hard==5 && map->AuditTerrainConnections().Count("cliff_shore_clearance")==1,
            "the immutable teaching map retains four open ports and its separate C1 foot touching a fully dry shore frame");
        // The source remains unchanged. Two clear upper cells in this single
        // example lack C34 filler art, independent of the six transitions.
        for(const auto p:{std::pair<int,int>{108,100},{109,99}})
            map->PlaceWaterDetailTile(map->shoreTileIndex_+33,p.first|(p.second<<16),0,4);
        Check(map->RepairCoastalContacts()>0,"the teaching-map copy restores a green strip at its independent C1/shore dry contact");
        Check(map->AuditTerrainConnections().HardErrors()==0,"all six transitions, shared backs, slopes and both water wood bridges pass together");
        return map;
    }

    void WaterCliffReference()
    {
        using namespace MapGenConnections;
        auto map=WaterCliffTeachingMap();const auto scene=map->CaptureTerrainConnections();const auto audit=CheckScene(scene);
        std::set<int> transitions;int wetHeads=0;
        for(const auto& p:audit.pieces) {
            const auto& s=scene.shapes.at(p.tile);
            if(s.kind==Kind::WaterCliff && s.slot>=23)transitions.insert(s.slot);
            wetHeads+=s.kind==Kind::WoodBridge && (s.slot==2 || s.slot==5);
        }
        Check(transitions==std::set<int>{23,24,25,26,27,28} && wetHeads==2,"reference coverage includes six distinct transitions and the two native wet head orientations");
        for(const auto xy:{XY{49,69},XY{99,98},XY{116,70}}) {
            bool rejected=false;for(const auto& i:audit.issues)rejected|=i.hard && i.x==xy.first && i.y==xy.second;
            Check(!rejected,"the user's hidden-back shoreline terminals are valid at the lower plane");
        }
        int materialChecks=0;
        for(const auto& p:audit.pieces) {
            const auto& s=scene.shapes.at(p.tile);if(s.kind!=Kind::WaterCliff || s.slot<3 || s.slot>8)continue;
            Placement dry=p;dry.tile=map->shoreTileIndex_+s.slot-1;Snapshot broken;
            if(StageReplacement(scene,{p},{dry},broken)) {
                Check(MapGenConnections::Check(broken).Count("cliff_port")>0,"a visible dry face cannot replace a wet face without a transition");
                if(++materialChecks==3)break;
            }
        }
        Check(materialChecks==3,"wet/dry negative controls use three complete real images");
        for(const auto& a:scene.shapes)if(a.second.kind==Kind::WaterCliff && a.second.slot<=22)
            for(const auto& p:a.second.ports)
                for(const auto& b:scene.shapes)if(b.second.kind==Kind::Ramp)for(const auto& q:b.second.ports)
                    Check(!CompatibleCliffPorts(a.second,p,b.second,q),"no water face accepts an ordinary earth-ramp terminal");
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/reference-approved.state");
        std::ofstream("MapGenerator/Release/WaterCliffQA/reference-approved.json")<<audit.Json();
    }

    void WaterCliffPlateauJunction()
    {
        using namespace MapGenConnections;
        auto map = WaterCliffTeachingMap();
        const auto scene = map->CaptureTerrainConnections();
        // W23 joins the dry back (-Y), W08 (+X) and S02 (-X).
        constexpr Placement junction{50,72,170,0}, back{50,71,86,0};
        constexpr Placement wetFace{52,73,155,0}, shore{48,73,90,0};
        constexpr XY tail{51,74}; // Effective W23 frame 5, away from the anchor.

        const auto saveBytes = [](const void* source, size_t size) {
            std::vector<unsigned char> bytes(size);
            std::memcpy(bytes.data(), source, size);
            return bytes;
        };
        const auto cellBytes = saveBytes(map->cellPool_, size_t(map->GetCellCount()) * sizeof(MapCell));
        const auto workBytes = saveBytes(map->GetWorkCells(), size_t(map->GetWorkCellCount()) * sizeof(WorkCell));
        const auto rngBytes = saveBytes(&map->RNG(), sizeof(R250Random));
        const auto globalRngBytes = saveBytes(&map->globalRng_, sizeof(R250Random));
        const auto checkLive = [&](const char* message) {
            const auto same = [](const auto& saved, const void* live) {
                return std::memcmp(saved.data(), live, saved.size()) == 0;
            };
            Check(same(cellBytes, map->cellPool_) && same(workBytes, map->GetWorkCells())
                && same(rngBytes, &map->RNG()) && same(globalRngBytes, &map->globalRng_), message);
        };
        const auto hasPiece = [](const Audit& audit, const Placement& wanted) {
            return std::any_of(audit.pieces.begin(), audit.pieces.end(), [&](const Placement& p) {
                return p.complete && p.x == wanted.x && p.y == wanted.y && p.tile == wanted.tile && p.datum == wanted.datum;
            });
        };

        Snapshot cleared, trial;
        const bool restored = StageReplacement(scene, {junction}, {}, cleared)
            && StageReplacement(cleared, {}, {junction}, trial);
        Check(restored, "the frozen W23 can be removed and restaged on its original footprint");
        if (!restored) return;
        const auto approved = MapGenConnections::Check(trial);
        Check(hasPiece(approved, back) && hasPiece(approved, junction) && hasPiece(approved, wetFace) && hasPiece(approved, shore),
            "the frozen C38, W23, W08 and S02 are complete at datum zero");
        Check(approved.HardErrors() == 0 && ClosesChangedImages(cleared, trial, approved),
            "W23 closes the ordinary back, wet face and shore in the restored junction");

        const auto checkOpenBack = [&](const Snapshot& before, const Snapshot& after, const Placement& candidate,
            int neighborTile, const char* message) {
            const auto audit = MapGenConnections::Check(after);
            const bool openBack = std::any_of(audit.issues.begin(), audit.issues.end(), [&](const Issue& issue) {
                return issue.hard && issue.code == "cliff_port" && issue.x == junction.x && issue.y == junction.y
                    && issue.tile == junction.tile && issue.otherTile == neighborTile && issue.expected == candidate.datum;
            });
            Check(hasPiece(audit, candidate) && openBack && !ClosesChangedImages(before, after, audit), message);
        };

        // C26 uses the same single back frame but has X-facing ports.
        constexpr Placement turnedBack{50,71,74,0};
        Snapshot turnedBase;
        const bool turned = StageReplacement(cleared, {back}, {turnedBack}, turnedBase)
            && StageReplacement(turnedBase, {}, {junction}, trial);
        Check(turned, "C26 and W23 fit the original footprint at the original height");
        if (turned)
        {
            checkOpenBack(turnedBase, trial, junction, turnedBack.tile, "the turned C26 leaves a hard open W23 back port");
            auto originalSeam = scene;
            const XY edit{back.x, back.y};
            for (auto& entry : originalSeam.cells)
                entry.second.locked = entry.first != edit;
            auto changedSeam = originalSeam;
            changedSeam.cells.at(edit) = trial.cells.at(edit);
            Issue failure;
            Check(ValidateSelectionTerrain(originalSeam, originalSeam, failure),
                "selection preflight accepts the C38 back against the retained W23");
            Check(changedSeam.cells.at({junction.x, junction.y}).locked
                && !ValidateSelectionTerrain(originalSeam, changedSeam, failure)
                && failure.code == "cliff_port" && failure.otherTile == turnedBack.tile
                && originalSeam.cells.at({failure.x, failure.y}).locked,
                "selection preflight rejects a complete turned back against the unchanged W23");
            std::printf("SELECTION seam=%s at=(%d,%d) retained_w23=(%d,%d)\n",
                failure.code.c_str(), failure.x, failure.y, junction.x, junction.y);
        }
        checkLive("wrong-direction W23 replay leaves live MapCell, WorkCell and RNG state unchanged");

        auto raised = junction;
        raised.datum += 4;
        const bool higher = StageReplacement(scene, {junction}, {raised}, trial);
        Check(higher, "all W23 frames can be staged one cliff level higher");
        if (higher) checkOpenBack(scene, trial, raised, back.tile, "the higher W23 fails closure against C38 at datum zero");
        checkLive("wrong-height W23 replay leaves live MapCell, WorkCell and RNG state unchanged");

        const auto& orphan = scene.cells.at(tail);
        Check(orphan.tile == junction.tile && orphan.sub == 5 && cleared.cells.at(tail).tile == 0,
            "the occupancy control restores an effective non-anchor W23 frame");
        auto occupied = cleared;
        occupied.cells.at(tail) = orphan;
        Check(!StageReplacement(occupied, {}, {junction}, trial), "W23 preflight rejects an orphan frame in its footprint");
        checkLive("partial-occupancy W23 replay leaves live MapCell, WorkCell and RNG state unchanged");

        auto protectedFootprint = cleared;
        protectedFootprint.cells.at(tail).locked = true;
        Check(!StageReplacement(protectedFootprint, {}, {junction}, trial), "W23 preflight rejects a protected frame in its footprint");
        checkLive("protected-footprint W23 replay leaves live MapCell, WorkCell and RNG state unchanged");
    }

    MapGenConnections::Audit CheckScene(const MapGenConnections::Snapshot& scene) {return MapGenConnections::Check(scene);}

    void IslandShoreGap()
    {
        using namespace MapGenConnections;
        Snapshot scene;
        Shape water;
        water.tile = 322;
        water.slot = 9;
        water.kind = Kind::Water;
        water.width = water.height = 1;
        water.frames.push_back({0, 0, 0, 0, 0, 9});
        scene.shapes[water.tile] = water;
        // A lower shelf remains joined to ordinary ground along its back.
        // Its open edge still needs shore art even though the shelf is not
        // an isolated ground pocket.
        for (int y = 0; y < 5; ++y) {
            scene.cells[{0, y}] = {0, 0, 2};
            scene.cells[{1, y}] = {493, 0, 2};
            scene.cells[{2, y}] = {water.tile, 0, 2};
        }
        Audit audit;
        AuditIslandShoreCell(scene, {1, 2}, scene.cells.at({1, 2}), audit);
        Check(audit.HardErrors() == 1 && audit.Count("island_shore_gap") == 1,
            "an exposed island shelf is a shoreline defect even beside a connected lower floor");
        Audit readback;
        AuditShoreCoverage(scene, readback);
        Check(readback.Count("unbanked_land_edge") == 5, "saved terrain needs no island marks to expose a missing shoreline");
        Shape shore = water;
        shore.tile = 89;
        shore.kind = Kind::Shore;
        scene.shapes[shore.tile] = shore;
        scene.cells.at({2, 2}).tile = shore.tile;
        Audit covered;
        AuditIslandShoreCell(scene, {1, 2}, scene.cells.at({1, 2}), covered);
        Check(!covered.HardErrors(), "a native shoreline frame closes the bare water edge");

        Snapshot clipped;
        clipped.mapWidth = clipped.mapHeight = 10;
        clipped.shapes[water.tile] = water;
        for (int x = 1; x <= 20; ++x) for (int y = 1; y <= 20; ++y)
            if (!OutsideMap(clipped,{x,y})) clipped.cells[{x,y}] = {water.tile,0,2};
        clipped.cells.at({19,10}).tile = 493;
        clipped.cells.at({18,10}).tile = 493;
        Check(RepairUnbankedMapEdge(clipped) == 2, "a clipped, shoreless remnant is flooded before relief is assigned");
        Audit shoreline;
        AuditShoreCoverage(clipped,shoreline);
        Check(!shoreline.HardErrors(), "the clipped repair removes the actual bare land edge");
        for (auto& entry : clipped.cells) entry.second.tile = 0;
        clipped.cells.at({19,10}).tile = water.tile;
        clipped.cells.at({18,10}).tile = water.tile;
        Check(RepairUnbankedMapEdge(clipped) == 2, "a small unbanked water pocket can be filled against a real map edge");
    }

    void WaterCliffIslands()
    {
        const char* selected=std::getenv("RMG_WATER_ISLAND_SEED");
        const uint32_t seed=selected?static_cast<uint32_t>(std::strtoul(selected,nullptr,10)):52791u;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(seed,0,75,100);
        const bool largeField=std::getenv("RMG_WATER_ISLAND_LARGE_FIELD")!=nullptr;
        cfg.overrideMapWidth=largeField?150:100;cfg.overrideMapHeight=largeField?200:150;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"open-water island field initializes");LoadRampAttrs(*map);
        map->baseLevel_=0;map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();
        ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=map->waterTileIndex_+8;c->Height=c->SlopeIndex=0;c->Level=0;
            c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=map->WorkAt(x,y).Byte(71)=0;});
        const auto before=Fingerprint(*map);map->globalOptions_.cliffDensity=0;map->PlaceWaterCliffs();
        Check(Fingerprint(*map)==before,"zero cliff density leaves every water cell unchanged");
        map->globalOptions_.cliffDensity=75;const auto random=map->RNG();map->PlaceWaterCliffs();
        int waterCliffs=0,land=0,backs=0;
        ForCells(*map,[&](MapCell*c,int,int){waterCliffs+=c->IsoTileTypeIndex>=map->waterCliffsIndex_ && c->IsoTileTypeIndex<map->waterCliffsIndex_+28;
            land+=c->Level==4 && !map->IsCliffFamilyTile(c);backs+=c->IsoTileTypeIndex>=map->shoreTileIndex_+22 && c->IsoTileTypeIndex<map->shoreTileIndex_+40;});
        auto actual=map->RNG(),expected=random;Check(actual.Next()==expected.Next(),"water cliffs preserve the terrain random stream");
        const auto audit=map->AuditTerrainConnections();
        std::printf("WATER-ISLAND walls=%d land=%d backs=%d hard=%d\n",waterCliffs,land,backs,audit.HardErrors());
        Check(waterCliffs>0 && land>=24 && backs>0 && audit.HardErrors()==0,"water islands have a usable upper platform, shared back/filler images and complete legal native walls");
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/islands.state");std::ofstream("MapGenerator/Release/WaterCliffQA/islands.json")<<audit.Json();
    }

    void WaterCliffWoodBridges()
    {
        using namespace MapGenWoodBridges;
        for(int axis=0;axis<2;++axis) {
            auto map=WaterCliffTeachingMap();const int type=axis?OverlayY:OverlayX;
            ForCells(*map,[&](MapCell*c,int,int){if(c->OverlayTypeIndex==type)c->OverlayTypeIndex=-1;});
            const std::vector<std::array<int,4>> heads=axis?std::vector<std::array<int,4>>{{115,82,5,8},{115,92,6,26}}
                :std::vector<std::array<int,4>>{{96,75,2,18},{112,75,3,38}};
            for(const auto& h:heads) {
                const auto* a=map->TileCellAttrAt(map->woodBridgeSetIndex_+h[2]-1,0);
                for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                    auto*c=map->GetCellAt(h[0]+xx,h[1]+yy);c->IsoTileTypeIndex=map->waterTileIndex_+8;c->Height=c->SlopeIndex=0;c->Level=0;
                }
                for(int u=0;u<5;++u) {
                    const int x=h[0]+(h[2]==3?1:0)+(axis?u:0),y=h[1]+(h[2]==6?1:0)+(axis?0:u);
                    const int base=(h[2]==2 || h[2]==5)?map->waterCliffsIndex_:map->shoreTileIndex_;
                    map->PlaceWaterDetailTile(base+h[3]-1,x|(y<<16),0,4);
                }
            }
            Check(map->AuditTerrainConnections().HardErrors()==0,"wet-front/common-back cliff banks are legal before bridge discovery");
            WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/wood-"+std::to_string(axis)+"-before.state");
            if (map->TileCellHasFrame(map->bridgeSetIndex_, 0) && map->TileCellHasFrame(map->pavedRoadEndsIndex_, 0)) {
                using namespace MapGenConnections;
                // Use the original wet cliff banks to exercise the direct
                // concrete placement before the wooden pass writes anything.
                const auto coast = map->CaptureTerrainConnections();
                const auto concrete = map->SurveyElevatedBridges(coast, CheckScene(coast).pieces, true);
                bool fits = false;
                for (const auto& layout : concrete.layouts) {
                    if (!layout.water) continue;
                    const auto& a = concrete.sites[layout.a];
                    const auto& b = concrete.sites[layout.b];
                    if (a.head.x != heads[0][0] || a.head.y != heads[0][1]
                        || b.head.x != heads[1][0] || b.head.y != heads[1][1]) continue;
                    Snapshot staged;
                    if (!map->StageElevatedBridge(coast, a, b, layout.length, true, staged)) continue;
                    for (const auto* site : {&a, &b}) {
                        const auto& direction = Heads[site->direction];
                        const int slot = direction.dx ? (direction.dx > 0 ? 2 : 0) : (direction.dy > 0 ? 1 : 3);
                        const int x = site->head.x+direction.entryX-std::abs(direction.dy);
                        const int y = site->head.y+direction.entryY-std::abs(direction.dx);
                        const auto& cap = staged.roadShapes.at(map->pavedRoadEndsIndex_+slot);
                        for (const auto& frame : cap.frames) {
                            auto& cell = staged.cells.at({x+frame.x, y+frame.y});
                            cell.tile = cap.tile;
                            cell.sub = frame.sub;
                            cell.locked = true;
                        }
                    }
                    auto audit = CheckScene(staged);
                    if (audit.HardErrors()) map->RepairElevatedBridgeShoulders(staged, audit, {&a, &b});
                    fits = !audit.HardErrors();
                    if (fits) break;
                }
                Check(fits, "the native wet banks accept a directly planned concrete span with complete paving");
            }
            const auto& head=Heads[axis?5:4];const int crossing=(axis?8:14)+5;
            const int detour=map->BridgeLandDistance(heads[0][0]+head.entryX-head.dy,heads[0][1]+head.entryY-head.dx,head.dx,head.dy,crossing);
            const auto banks = map->MeasureBridgeBanks(map->CaptureTerrainConnections());
            const auto& back = Heads[axis ? 3 : 1];
            const bool largeBanks = banks.Supports({heads[0][0]+head.entryX,heads[0][1]+head.entryY})
                && banks.Supports({heads[1][0]+back.entryX,heads[1][1]+back.entryY});
            const auto random=map->RNG();map->PlaceHighWoodBridges();auto actual=map->RNG(),expected=random;
            const auto audit=map->AuditTerrainConnections();int wet=0;
            ForCells(*map,[&](MapCell*c,int,int){wet+=!c->Height && c->IsoTileTypeIndex==map->woodBridgeSetIndex_+(axis?4:1);});
            std::printf("WATER-WOOD axis=%d before=%d crossing=%d built=%zu hard=%d\n",axis,detour,crossing,map->placedBridges_.size(),audit.HardErrors());
            Check(detour!=-2 && audit.HardErrors()==0,"water-front/common-back bridge candidates retain valid approaches and native connections");
            Check(SavesTravel(detour,crossing) == (axis == 1), "the teaching map exercises both sides of the travel threshold");
            const bool expectedBridge = SavesTravel(detour,crossing) && largeBanks;
            Check(expectedBridge ? wet == 1 && !map->placedBridges_.empty() : wet == 0 && map->placedBridges_.empty(),
                "water wood bridges require sufficient travel benefit and reachable ground on both banks");
            Check(actual.Next()==expected.Next(),"wet bridge discovery preserves the terrain random stream");
            WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/wood-"+std::to_string(axis)+".state");
            std::ofstream("MapGenerator/Release/WaterCliffQA/wood-"+std::to_string(axis)+".json")<<audit.Json();
        }
    }

    void WaterCliffWoodSpan()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(317);cfg.connectivity=100;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"maximum water wood bridge field initializes");LoadRampAttrs(*map);
        map->baseLevel_=0;map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();
        ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=map->waterTileIndex_+8;c->Height=c->SlopeIndex=0;c->Level=0;c->AltFlags=0;
            c->OverlayTypeIndex=-1;map->WorkAt(x,y).Byte(69)=map->WorkAt(x,y).Byte(71)=0;});
        std::ifstream input("MapGenerator/Tests/Fixtures/WoodBridges/reference.txt");int x,y,t,sub,z;
        while(input>>x>>y>>t>>sub>>z)if(t==0 || (t>=map->shoreTileIndex_ && t<map->shoreTileIndex_+40)) {
            auto*c=map->GetCellAt(x,y);if(!c)continue;c->IsoTileTypeIndex=t==0 && !z?map->waterTileIndex_+8:t;c->Height=static_cast<uint8_t>(sub);c->Level=z;
        }
        std::set<std::tuple<int,int,int,int>> faces;
        ForCells(*map,[&](MapCell*c,int xx,int yy){if(c->IsoTileTypeIndex<map->shoreTileIndex_ || c->IsoTileTypeIndex>=map->shoreTileIndex_+22)return;
            const auto* a=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);if(a)faces.emplace(xx-c->Height%a->cellsInX,yy-c->Height/a->cellsInX,c->IsoTileTypeIndex-map->shoreTileIndex_,c->Level-a->heightOffset);});
        for(const auto& f:faces)map->PlaceWaterDetailTile(map->waterCliffsIndex_+std::get<2>(f),std::get<0>(f)|(std::get<1>(f)<<16),std::get<3>(f),4);
        for(const auto& h:std::vector<std::array<int,4>>{{84,72,2,18},{115,72,3,38},{129,65,5,8},{129,96,6,26}})
            for(int u=0;u<5;++u) {
                const int xx=h[0]+(h[2]==3?1:0)+(h[2]>=4?u:0),yy=h[1]+(h[2]==6?1:0)+(h[2]<4?u:0);
                map->PlaceWaterDetailTile(((h[2]==2 || h[2]==5)?map->waterCliffsIndex_:map->shoreTileIndex_)+h[3]-1,xx|(yy<<16),0,4);
            }
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/wood-max-before.state");
        const auto before=map->AuditTerrainConnections();std::ofstream("MapGenerator/Release/WaterCliffQA/wood-max-before.json")<<before.Json();
        Check(before.HardErrors()==0,"the original maximal land-bridge contours also form legal water-front/shared-back banks");
        map->PlaceHighWoodBridges();
        Check(map->placedBridges_.empty(), "the small teaching ledges are below the production bank threshold");
        // Keep the hand-built ledges as a maximum-span geometry fixture.
        // Fit the original heads directly to still exercise all deck lanes.
        auto scene = map->CaptureTerrainConnections();
        const auto survey = map->SurveyElevatedBridges(scene, before.pieces, false);
        int fitted = 0;
        for (const auto& layout : survey.layouts) {
            if (!layout.water || layout.length != MapGenWoodBridges::MaxOverlayCells) continue;
            const auto& first = survey.sites[layout.a];
            const auto& last = survey.sites[layout.b];
            const auto& direction = MapGenWoodBridges::Heads[first.direction];
            const MapGenConnections::XY seaLane{first.head.x+2+direction.dx*layout.length/2,
                first.head.y+2+direction.dy*layout.length/2};
            auto reserved = scene;
            auto& tread = reserved.cells.at(seaLane);
            tread.locked = true;
            MapGenConnections::Snapshot blocked;
            Check(!map->StageElevatedBridge(reserved,first,last,layout.length,false,blocked),
                "ordinary terrain reservations still stop an elevated deck");
            tread.reservedSeaLane = true;
            MapGenConnections::Snapshot trial;
            if (!map->StageElevatedBridge(reserved,first,last,layout.length,false,trial)) continue;
            Check(trial.cells.at(seaLane).tile == tread.tile && trial.cells.at(seaLane).level == tread.level,
                "the deck crosses a reserved sea lane without replacing its water");
            auto proof = CheckScene(trial);
            if (proof.HardErrors() && !map->RepairElevatedBridgeShoulders(trial,proof,{&first,&last})) continue;
            scene = std::move(trial);
            ++fitted;
        }
        ForCells(*map,[&](MapCell* cell,int cx,int cy) {
            const auto& next = scene.cells.at({cx,cy});
            cell->IsoTileTypeIndex = next.tile;
            cell->Height = static_cast<uint8_t>(next.sub);
            cell->Level = next.level;
            cell->SlopeIndex = static_cast<uint8_t>(next.ramp);
            cell->OverlayTypeIndex = next.overlay;
            cell->OverlayData = static_cast<uint8_t>(next.overlayData);
        });
        const auto audit=map->AuditTerrainConnections();int wetHeads=0,overlays=0,wetOverlays=0;
        ForCells(*map,[&](MapCell*c,int,int){wetHeads+=!c->Height && (c->IsoTileTypeIndex==map->woodBridgeSetIndex_+1 || c->IsoTileTypeIndex==map->woodBridgeSetIndex_+4);
            if(MapGenWoodBridges::Overlay(c->OverlayTypeIndex)){++overlays;wetOverlays+=map->IsWaterTile(c);}});
        std::printf("WATER-WOOD-MAX heads=%d bridges=%d overlays=%d water=%d hard=%d\n",wetHeads,fitted,overlays,wetOverlays,audit.HardErrors());
        Check(wetHeads==2 && fitted==2 && overlays==58 && wetOverlays>40 && audit.HardErrors()==0,
            "both water-front/land-back wood bridges fit at the shared twenty-nine-cell maximum span");
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/wood-max.state");std::ofstream("MapGenerator/Release/WaterCliffQA/wood-max.json")<<audit.Json();
        std::map<MapGenConnections::XY, std::pair<int, int>> deck;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            if (map->IsHighWoodBridgeClearance(x, y) && map->IsWaterTile(cell))
                deck[{x, y}] = {cell->OverlayTypeIndex, cell->Level};
        });
        Check(deck.size() > static_cast<size_t>(wetOverlays), "the fixture has water below the side lanes as well as the deck overlay");
        map->DecorateWaterTiles();
        for (const auto& entry : deck) {
            const auto* cell = map->GetCellAt(entry.first.first, entry.first.second);
            const bool sameDeck = cell->OverlayTypeIndex == entry.second.first && cell->Level == entry.second.second;
            Check(sameDeck && map->IsWaterTile(cell) && cell->IsoTileTypeIndex != map->WaterFillTile(),
                "all deck lanes use final water art without moving the overlay or changing the water plane");
        }
        Check(map->AuditTerrainConnections().HardErrors() == 0, "the final deck underlay passes the terrain audit");
        WriteConnectionState(*map, "MapGenerator/Release/WaterCliffQA/wood-max-smoothed.state");
    }

    void WaterCliffValleyBridge()
    {
        using namespace MapGenConnections;
        using namespace MapGenWoodBridges;
        const std::filesystem::path out("MapGenerator/Release/WaterCliffValleyBridgeQA");
        std::filesystem::create_directories(out);
        constexpr int front = 90, datum = 0;
        for (const int span : {1, 5}) {
            const int back = front + span + 3;
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(317, 0, 100, 60);
            cfg.overrideMapWidth = 80;
            cfg.overrideMapHeight = 120;
            cfg.connectivity = 25;
            LoadTheaterFixture(*map, 0);
            Check(map->GenerateMapBody(cfg), "the direct wet cliff bridge field initializes");
            LoadRampAttrs(*map);
            map->baseLevel_ = datum;
            // The two teaching maps use a wet Ovrpsb05 front and a shared
            // Ovrpsb06 back. Give those native heads complete continuous banks.
            ForCells(*map, [&](MapCell* cell, int x, int y) {
                const bool river = y > front && y < back;
                cell->IsoTileTypeIndex = river ? map->waterTileIndex_ + 8 : 0;
                cell->Level = river ? datum : datum + 4;
                cell->Height = cell->SlopeIndex = cell->AltFlags = 0;
                cell->OverlayTypeIndex = -1;
                map->WorkAt(x, y) = WorkCell();
            });
            ForCells(*map, [&](MapCell*, int x, int y) {
                if (y == front)
                    map->PlaceWaterDetailTile(map->waterCliffsIndex_ + 7, x | (y << 16), datum, 4);
                if (y == back)
                    map->PlaceWaterDetailTile(map->shoreTileIndex_ + 25, x | (y << 16), datum, 4);
            });
            const auto stem = out / (std::to_string(span) + "-cell-wet-bridge");
            const auto before = map->AuditTerrainConnections();
            Check(before.HardErrors() == 0, "both complete valley walls end in native wet ground");
            WriteConnectionState(*map, stem.string() + "-before.state");
            std::ofstream(stem.string() + "-before.json") << before.Json();
            if (before.HardErrors()) continue;

            if (span == 5) {
                // The same real TMP banks represent two islands with no
                // base-level landing. Their required link needs the wet head.
                map->config_.connectivity = 100;
                map->config_.landType = RmLandType::Archipelago;
                map->sourceIslandLabels_.assign(map->GetWorkCellCount(),0);
                map->sourceIslandSizes_ = {0,0,0};
                map->primaryIslandIds_ = {1,2};
                ForCells(*map,[&](MapCell*,int x,int y) {
                    const int island = y <= front ? 1 : y >= back ? 2 : 0;
                    map->sourceIslandLabels_[x + map->size_.workSide*y] = island;
                    ++map->sourceIslandSizes_[island];
                });
                map->PlanIslandConnections();
                const auto& plan = map->requiredIslandBridges_;
                Check(plan.connected && plan.low.empty() && plan.elevated.size() == 1,
                    "required island planning accepts a real high crossing where no low bridge can connect");
                Check(!plan.elevatedFootprint.empty() && !map->islandBridgeReservations_.empty(),
                    "the native heads and span are reserved before later terrain passes");
                map->PlaceRequiredIslandBridges(true);
                std::vector<Issue> connectivity;
                map->AuditIslandConnections(map->CaptureTerrainConnections(),connectivity);
                Check(map->placedBridges_.size() == 1 && connectivity.empty(),
                    "the reserved elevated island link is installed by the normal wood bridge builder");
            } else {
                map->PlaceHighWoodBridges(false, false);
            }
            map->ProtectWoodBridgeLandings();
            map->RecalculateCellAttributes();
            const auto scene = map->CaptureTerrainConnections();
            const auto audit = map->AuditTerrainConnections(scene, nullptr);
            int deck = 0, underWater = 0, heads = 0;
            XY upLanding{}, downLanding{};
            auto blocked = map->OccupiedLandCells(scene);
            for (const auto& p : audit.pieces) {
                const auto& art = scene.shapes.at(p.tile);
                if (!p.complete || art.kind != Kind::WoodBridge) continue;
                for (const auto& frame : art.frames) blocked.emplace(p.x + frame.x, p.y + frame.y);
                if (art.slot == 5) { upLanding = {p.x + 2, p.y - 1}; ++heads; }
                if (art.slot == 6) { downLanding = {p.x + 2, p.y + 2}; ++heads; }
            }
            ForCells(*map, [&](MapCell* cell, int x, int y) {
                if (map->IsHighWoodBridgeClearance(x, y)) blocked.emplace(x, y);
                if (cell->OverlayTypeIndex != OverlayY) return;
                ++deck;
                underWater += map->IsWaterTile(cell);
            });
            const bool approach = heads == 2
                && LandRouteParents(scene, upLanding, blocked).count({upLanding.first, upLanding.second - 15})
                && LandRouteParents(scene, downLanding, blocked).count({downLanding.first, downLanding.second + 15});
            const auto* center = map->GetCellAt(upLanding.first, front + 2);
            bool channel = heads == 2 && center && center->OverlayTypeIndex == OverlayY;
            for (int x = upLanding.first - 8; x <= upLanding.first + 8 && channel; ++x) {
                const auto* cell = map->GetCellAt(x, front + 2);
                channel = cell && cell->Level == center->Level && !cell->SlopeIndex
                    && (map->IsWaterTile(cell) || (cell->IsoTileTypeIndex == map->woodBridgeSetIndex_ + 4 && cell->Height >= 10));
            }
            std::printf("WET-VALLEY-BRIDGE span=%d overlays=%d open-water=%d heads=%d banks=%d channel=%d hard=%d\n",
                span, deck, underWater, heads, approach, channel, audit.HardErrors());
            Check(deck == span && underWater == span - 1 && approach && channel && audit.HardErrors() == 0,
                "the wet span crosses the river and both heads walk back to their own high banks");
            WriteConnectionState(*map, stem.string() + ".state");
            std::ofstream(stem.string() + ".json") << audit.Json();
        }
    }

    void WaterCliffMaps()
    {
        const auto out=std::filesystem::path("MapGenerator/Release/WaterCliffQA/Maps");std::filesystem::create_directories(out);
        int waterWalls=0,transitions=0;
        for(uint32_t seed:{7319u,9137319u,44556677u}) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(seed,0,100,seed==44556677u?100:75);
            cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=100;cfg.SetEditorControls(40,40,false,0);
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"complete water-cliff map initializes");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();
            WriteConnectionState(*map,out/(std::to_string(seed)+"-regions.state"));
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();
            map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            const auto audit=map->AuditTerrainConnections();int wet=0,joins=0;
            ForCells(*map,[&](MapCell*c,int,int){wet+=c->IsoTileTypeIndex>=map->waterCliffsIndex_ && c->IsoTileTypeIndex<map->waterCliffsIndex_+28;
                joins+=!c->Height && c->IsoTileTypeIndex>=map->waterCliffsIndex_+22 && c->IsoTileTypeIndex<map->waterCliffsIndex_+28;});
            waterWalls+=wet;transitions+=joins;std::printf("WATER-CLIFF-MAP seed=%u walls=%d transitions=%d hard=%d\n",seed,wet,joins,audit.HardErrors());
            WriteConnectionState(*map,out/(std::to_string(seed)+".state"));std::ofstream(out/(std::to_string(seed)+".json"))<<audit.Json();
            std::ofstream dump(out/(std::to_string(seed)+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<c->Level<<' '<<int(c->SlopeIndex)<<'\n';});
            Check(audit.HardErrors()==0,"complete coast, cliffs, slopes, roads and wooden bridges remain legal after all later stages");
        }
        Check(waterWalls>0 && transitions>0,"natural complete maps include water islands and native land/water cliff transitions");
    }

    void WaterCliffNaturalCoast()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(77193,0,100,100);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=100;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"fixed natural coast initializes");LoadRampAttrs(*map);
        map->baseLevel_=0;map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();
        // Seed the unpainted half sea with the same one-cell water
        // images used by production before its final smoothing pass.
        ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=y>=130?map->WaterFillTile():0;c->Height=c->SlopeIndex=0;c->Level=0;c->AltFlags=0;
            c->OverlayTypeIndex=-1;map->WorkAt(x,y).Byte(69)=map->WorkAt(x,y).Byte(71)=0;map->WorkAt(x,y).data[14]=y>=130?7:0;});
        Check(map->BuildWaterShore(7,0,true),"the original coast is tiled before cliff placement");map->PrepareWaterShores();
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/natural-coast-before.state");
        const auto before=map->CaptureTerrainConnections();Check(MapGenConnections::Check(before).HardErrors()==0,"the unchanged natural shoreline is legal");
        RandomMapGenerator::s_bDiagLogEnabled=true;RandomMapGenerator::s_diagDir_=std::filesystem::absolute("MapGenerator/Release/WaterCliffQA").wstring()+L"/";
        const int built=map->BuildCoastalCliffs(2);
        RandomMapGenerator::s_bDiagLogEnabled=false;
        const auto after=map->CaptureTerrainConnections();int waterGrowth=0,wet=0,ramps=0;
        ForCells(*map,[&](MapCell*c,int x,int y){const auto& old=before.cells.at({x,y});
            waterGrowth+=!before.shapes.count(old.tile) && map->IsWaterTile(c);
            wet+=c->IsoTileTypeIndex>=map->waterCliffsIndex_ && c->IsoTileTypeIndex<map->waterCliffsIndex_+28;
            ramps+=map->IsBigRampPiece(c);});
        const auto audit=MapGenConnections::Check(after);
        std::printf("NATURAL-COAST built=%d wet=%d ramps=%d water-growth=%d hard=%d\n",built,wet,ramps,waterGrowth,audit.HardErrors());
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/natural-coast.state");std::ofstream("MapGenerator/Release/WaterCliffQA/natural-coast.json")<<audit.Json();
        Check(built>0 && wet>0 && ramps>0 && waterGrowth==0 && audit.HardErrors()==0,"coastal cliffs raise mainland along the existing shore, include a small native ramp and never extend water into dry mainland");
    }

    void WaterCliffHighWater()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(52791,0,100,100);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"high-water continent initializes");LoadRampAttrs(*map);
        RandomMapGenerator::s_bDiagLogEnabled=true;RandomMapGenerator::s_diagDir_=std::filesystem::absolute("MapGenerator/Release/WaterCliffQA").wstring()+L"/";
        map->GenerateSpecialTerrain();map->PrepareWaterShores();RandomMapGenerator::s_bDiagLogEnabled=false;
        int water=0,total=0;ForCells(*map,[&](MapCell*c,int,int){++total;water+=map->IsWaterTile(c);});
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/high-water.state");const auto audit=map->AuditTerrainConnections();
        std::ofstream("MapGenerator/Release/WaterCliffQA/high-water.json")<<audit.Json();
        std::printf("HIGH-WATER water=%d total=%d fraction=%.4f hard=%d\n",water,total,water/double(total),audit.HardErrors());
        Check(water>=total*48/100 && water<=total*53/100,"water one hundred makes approximately half of the complete map sea");
        int dryBorder=0,wetBorder=0;
        ForCells(*map,[&](MapCell*c,int x,int y){
            if(!map->GetCellAt(x-1,y) || !map->GetCellAt(x+1,y) || !map->GetCellAt(x,y-1) || !map->GetCellAt(x,y+1)) {
                wetBorder+=map->IsWaterTile(c);dryBorder+=c->IsoTileTypeIndex==0;
            }
        });
        Check(dryBorder>20 && wetBorder>20,"the mainland and sea both reach the map boundary instead of enclosing a large island");
        Check(audit.HardErrors()==0,"the open sea has complete connected native shores");
    }

    void WaterCliffFrozenCoast()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(77193,0,100,100);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the exact failed coastal layout initializes");LoadRampAttrs(*map);
        const int hard=ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/coast-77193-rejected.state",true,true);
        Check(hard>=13 && map->AuditTerrainConnections().Count("shore_port")==13,"the original misplaced transition terminals remain a checker negative control");
        const auto before=Fingerprint(*map);
        Check(map->BuildCoastalCliffs(1)==0 && Fingerprint(*map)==before,"coastal generation refuses an already broken shoreline without changing the original failure");
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/half-sea-52791-rejected.state",true,true)>0,
            "the exact original half-sea border seam remains a checker negative control");
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/diverse-sea-52791-rejected.state",true,true)>0,
            "the original two river/sea shore terminals remain a checker negative control");
    }

    void WaterCliffCoastReplay()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(44556677,0,100,100);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=100;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen natural coast initializes");LoadRampAttrs(*map);
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/natural-44556677-before.state",true,true)==0,"the exact unchanged original water and mainland remain legal");
        RandomMapGenerator::s_bDiagLogEnabled=true;RandomMapGenerator::s_diagDir_=std::filesystem::absolute("MapGenerator/Release/WaterCliffQA").wstring()+L"/";
        const auto before=Fingerprint(*map);const int built=map->BuildCoastalCliffs(1);RandomMapGenerator::s_bDiagLogEnabled=false;
        const auto audit=map->AuditTerrainConnections();std::printf("COAST-REPLAY built=%d hard=%d\n",built,audit.HardErrors());
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/coast-replay.state");std::ofstream("MapGenerator/Release/WaterCliffQA/coast-replay.json")<<audit.Json();
        Check(audit.HardErrors()==0 && (built>0 || Fingerprint(*map)==before),"legacy island layouts either receive a complete coastal transaction or retain their exact original terrain");
    }

    void WaterCliffSeaCoastReplay()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(52791,0,100,100);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=100;cfg.SetEditorControls(40,40,false,0);
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen half-map sea initializes");LoadRampAttrs(*map);
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/half-sea-52791-before.state",true,true)==0,"the frozen sea and mainland have complete native shores");
        RandomMapGenerator::s_bDiagLogEnabled=true;RandomMapGenerator::s_diagDir_=std::filesystem::absolute("MapGenerator/Release/WaterCliffQA").wstring()+L"/";
        const int built=map->BuildCoastalCliffs(1);RandomMapGenerator::s_bDiagLogEnabled=false;
        const auto audit=map->AuditTerrainConnections();int joins=0,wet=0,ramps=0;
        ForCells(*map,[&](MapCell*c,int,int){joins+=!c->Height && c->IsoTileTypeIndex>=map->waterCliffsIndex_+22 && c->IsoTileTypeIndex<map->waterCliffsIndex_+28;
            wet+=c->IsoTileTypeIndex>=map->waterCliffsIndex_ && c->IsoTileTypeIndex<map->waterCliffsIndex_+28;ramps+=map->IsBigRampPiece(c);});
        std::printf("SEA-COAST-REPLAY built=%d wet=%d joins=%d ramps=%d hard=%d\n",built,wet,joins,ramps,audit.HardErrors());
        WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/sea-coast-replay.state");std::ofstream("MapGenerator/Release/WaterCliffQA/sea-coast-replay.json")<<audit.Json();
        Check(built>0 && joins>0 && wet>0 && ramps>0 && audit.HardErrors()==0,"natural half-sea coasts include wet/dry transitions and a native small ramp");
    }

    void SeaShoreBoundaryReplay()
    {
        // Preview seed 533546389 left one shore port three cells from the
        // playable boundary on otherwise recoverable sea outlines.
        constexpr uint32_t globalSeed = 3623435498u;
        constexpr uint32_t mapSeed = 1490983714u;
        auto map = std::make_unique<RandomMapGenerator>();
        auto settings = map->GetSettings();
        settings.MinTiberium = settings.MaxTiberium = 0;
        settings.VegetationMinimums.assign(5, 37);
        settings.VegetationMaximums.assign(5, 37);
        map->SetSettings(settings);
        auto cfg = Config(mapSeed, 0, 100, 100);
        cfg.global = map->RollGlobalOptions(globalSeed);
        cfg.randomSeed = cfg.global.seed04C;
        cfg.global.cliffDensity = cfg.global.waterAmount = 100;
        cfg.landType = RmLandType::Inland;
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.playerCount = 2;
        cfg.connectivity = 100;
        cfg.SetEditorControls(83, 37, false, 100);
        LoadTheaterFixture(*map, 0);
        const bool initialized = map->GenerateMapBody(cfg);
        Check(initialized, "the recorded sea and river layout initializes");
        if (!initialized) return;
        LoadRampAttrs(*map);
        map->GenerateSpecialTerrain();
        int wet = 0, total = 0;
        ForCells(*map, [&](MapCell* cell, int, int) { wet += map->IsWaterTile(cell); ++total; });
        Check(map->seaWaterCode_ >= 0 && map->plannedRiverPaths_ > 0 && std::abs(wet * 100 - total * 50) <= total,
            "the river and native shore close against the map edge at the requested sea coverage");
        Check(map->AuditTerrainConnections().HardErrors() == 0, "the recovered sea has complete native shoreline ports");
    }

    void WaterCliffZeroConnectivity()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(52791,0,100,100);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=0;cfg.roadDensity=0;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"zero-connectivity coastal field initializes");LoadRampAttrs(*map);
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WaterCliffs/half-sea-52791-before.state",true,true)==0,"the original coast has no hard error");
        map->PlaceWaterCliffs();int ramps=0;ForCells(*map,[&](MapCell*c,int,int){ramps+=map->IsBigRampPiece(c);});
        Check(ramps==0 && map->placedBridges_.empty() && map->AuditTerrainConnections().HardErrors()==0,"coastal plateaus also respect zero connectivity without adding a ramp or bridge");
    }

    bool PlanEdgeBasinForTest(RandomMapGenerator& map)
    {
        // Exercise the edge-basin planner directly. The density slider now
        // calls it only when ordinary river and lake footprints are too small.
        ++map.genCode_;
        for (int attempt = 0; attempt < 12; ++attempt) {
            RandomMapGenerator::RiverCourse course;
            int start = 0;
            if (!map.GenerateRiver(&start, 0.0, &course.stations, nullptr, &course.outlet))
                continue;
            ++map.genCode_;
            map.riverCourses_.push_back(std::move(course));
            ++map.plannedRiverPaths_;
            break;
        }
        return map.GenerateCoastalSea(map.cellCount_ / 2);
    }

    void WaterCliffSeaLayouts()
    {
        int varied=0;
        const auto shoreHash=[&](RandomMapGenerator& map) {
            uint64_t hash=14695981039346656037ULL;
            ForCells(map,[&](MapCell*c,int x,int y){if(map.IsShoreTile(c)){hash^=static_cast<uint32_t>(x+y*512+c->IsoTileTypeIndex*262144+c->Height);hash*=1099511628211ULL;}});
            return hash;
        };
        for(int layout=0;layout<4;++layout) {
            char focused[8]={};if(GetEnvironmentVariableA("RMG_QA_SEA_LAYOUT",focused,sizeof(focused)) && layout!=std::atoi(focused))continue;
            uint32_t seed=7319;auto cfg=Config(seed,0,100,100);
            while(RandomMapGenerator::CoordHash(4,cfg.global.seed04C,(seed^0x5EA100u)^0xA21u)%4!=static_cast<unsigned>(layout)){++seed;cfg=Config(seed,0,100,100);}
            cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.SetEditorControls(40,40,false,0);
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"the selected sea layout initializes");LoadRampAttrs(*map);
            RandomMapGenerator::s_bDiagLogEnabled=true;RandomMapGenerator::s_diagDir_=std::filesystem::absolute("MapGenerator/Release/WaterCliffQA").wstring()+L"/";
            Check(PlanEdgeBasinForTest(*map), "the recorded edge-basin geometry can be planned");
            const auto before=shoreHash(*map);map->PrepareWaterShores();varied+=before!=shoreHash(*map);RandomMapGenerator::s_bDiagLogEnabled=false;
            std::filesystem::copy_file("MapGenerator/Release/WaterCliffQA/rmg_diag.log","MapGenerator/Release/WaterCliffQA/sea-layout-"+std::to_string(layout)+".log",std::filesystem::copy_options::overwrite_existing);
            const auto audit=map->AuditTerrainConnections();
            std::set<std::pair<int,int>> pending;
            ForCells(*map,[&](MapCell* c,int x,int y){ if (map->IsRiverFallWater(c)) pending.emplace(x,y); });
            const int wet=static_cast<int>(pending.size()),total=map->cellCount_;
            int seas=0;
            while(!pending.empty()) {
                std::vector<std::pair<int,int>> group{*pending.begin()};pending.erase(pending.begin());
                for(size_t q=0;q<group.size();++q)for(const auto d:{std::pair<int,int>{0,1},{1,0},{0,-1},{-1,0}}) {
                    const auto next=std::make_pair(group[q].first+d.first,group[q].second+d.second);if(pending.erase(next))group.push_back(next);
                }
                seas+=group.size()>static_cast<size_t>(total/20);
            }
            std::printf("SEA-LAYOUT kind=%d seed=%u seas=%d rivers=%d land=%d water=%.4f varied=%d hard=%d\n",layout,seed,seas,map->plannedRiverPaths_,map->CountLandMasses(),wet/double(total),before!=shoreHash(*map),audit.HardErrors());
            Check(wet>=total*48/100 && wet<=total*53/100 && audit.HardErrors()==0,"every sea layout retains half-map water coverage and complete native shores");
            Check(seas>=((layout==1 || layout==2)?2:1) && map->plannedRiverPaths_>0,"multiple sea fronts retain distinct large bodies and an inland river reaches the sea");
            if(layout==2)for(const auto xy:{std::pair<int,int>{100,1},{1,100},{249,150},{150,249}}) {
                int cornerWater=0;
                for(int yy=-3;yy<=3;++yy)for(int xx=-3;xx<=3;++xx){const auto*c=map->GetCellAt(xy.first+xx,xy.second+yy);cornerWater+=c && map->IsWaterTile(c);}
                Check(cornerWater>0,"each corner contains sea grown by the lake engine; touching corner seas may merge naturally");
            }
            WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/sea-layout-"+std::to_string(layout)+".state");
        }
        Check(varied>0,"the same native lakeshore refinement also changes sea shore geometry after decoration");
    }

    void RoadGenerationBenchmark()
    {
        for(int density:{0,70}) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(9137319,0,100,75);
            cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.roadDensity=density;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"fixed road performance field initializes");LoadRampAttrs(*map);
            Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/LocalTrailDetail/9137319-roads.state",true,true)==0,"road timing reuses the exact same frozen terrain and objects");
            const auto before=Fingerprint(*map);const auto random=map->RNG();int oldRoads=0;
            ForCells(*map,[&](MapCell*c,int,int){oldRoads+=map->IsDirtRoadTile(c);});
            const auto start=GetTickCount64();map->CreateDirtRoads();const auto elapsed=GetTickCount64()-start;
            const auto audit=map->AuditTerrainConnections();int roads=0;ForCells(*map,[&](MapCell*c,int,int){roads+=map->IsDirtRoadTile(c);});
            auto actual=map->RNG(),expected=random;Check(actual.Next()==expected.Next(),"road density does not change the terrain random stream");
            if(!density)Check(Fingerprint(*map)==before && roads==oldRoads,"zero road density returns before any route search or terrain edit");
            else Check(roads>oldRoads,"density seventy retains the established road generator");
            Check(audit.HardErrors()==0,"the timed road output retains complete native images and legal junctions");
            std::printf("ROAD-BENCH density=%d ms=%llu before=%d after=%d hash=%llu hard=%d\n",density,elapsed,oldRoads,roads,Fingerprint(*map),audit.HardErrors());
            WriteConnectionState(*map,"MapGenerator/Release/WaterCliffQA/road-benchmark-"+std::to_string(density)+".state");
        }
    }
