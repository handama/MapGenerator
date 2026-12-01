    MapGenConnections::Snapshot LoadShoreArtifactFixture(RandomMapGenerator& map,
        const MapGenConnections::Snapshot& metadata, const char* name, int expectedWidth, int expectedHeight)
    {
        using namespace MapGenConnections;
        auto scene=metadata;scene.cells.clear();scene.foundations.clear();
        std::ifstream in(std::filesystem::path("MapGenerator/Tests/Fixtures/ShoreDiversityFeedback")/name);
        int width=0,height=0;in>>width>>height>>scene.baseLevel;std::string line;std::getline(in,line);
        Check(width==expectedWidth && height==expectedHeight,"the immutable original shore crop retains its source map dimensions");
        scene.mapWidth=width;scene.mapHeight=height;
        while(std::getline(in,line)) {
            if(line.empty())continue;
            std::istringstream row(line);int x=0,y=0,locked=0,mark=0;Cell cell;
            Check(static_cast<bool>(row>>x>>y>>cell.tile>>cell.sub>>cell.level>>cell.ramp>>locked>>mark>>cell.overlay>>cell.overlayData),
                "the original crop retains exact terrain, level, lock and overlay bytes");
            cell.locked=locked!=0;MapCell art{};art.IsoTileTypeIndex=cell.tile;cell.sand=map.IsGreenGroundTile(&art);
            scene.cells.emplace(XY{x,y},cell);
        }
        Check(in.eof() && !scene.cells.empty(),"the original shore crop loads completely");
        return scene;
    }

    static bool SameShoreArtifactCells(const MapGenConnections::Snapshot& a,const MapGenConnections::Snapshot& b)
    {
        if(a.cells.size()!=b.cells.size())return false;
        for(const auto& e:a.cells) {
            const auto n=b.cells.find(e.first);if(n==b.cells.end())return false;
            const auto& x=e.second;const auto& y=n->second;
            if(std::tie(x.tile,x.sub,x.level,x.ramp,x.locked,x.sand,x.overlay,x.overlayData)
                !=std::tie(y.tile,y.sub,y.level,y.ramp,y.locked,y.sand,y.overlay,y.overlayData))return false;
        }
        return true;
    }

    void ShoreArtifactFeedback()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,100);
        cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"shore artifact feedback initializes native temperate metadata");LoadRampAttrs(*map);
        const auto metadata=map->CaptureTerrainConnections();
        for(int which=0;which<2;++which) {
            const auto original=LoadShoreArtifactFixture(*map,metadata,
                which?"265218171-backshore-original.state":"289898546-water-original.state",80,120);
            const auto before=MapGenConnections::Check(original);
            const char* code=which?"shore_inland_back_chain":"shore_lake_in_sea";
            Check(before.Count(code)==(which?9:22),"the checker independently rejects every native piece of each exact reported shoreline defect");
            const int exposedWaterSides = before.Count("shore_water_side");
            Check(exposedWaterSides==(which?9:4) && before.HardErrors()==before.Count(code)+exposedWaterSides,
                "the original crop contains the misplaced shore chain and its exposed water sides");
            const auto artifacts=MisplacedShoreComponents(original,before);
            Check(artifacts.size()==1,"the frozen local defect has one complete conservative repair component");
            if(artifacts.empty())continue;
            const auto topology = MisplacedShoreComponents(original);
            const auto pieceKeys = [](const auto& components) {
                std::set<std::tuple<bool,int,int,int,int>> keys;
                for (const auto& component : components)
                    for (const auto& p : component.pieces)
                        keys.emplace(component.water,p.x,p.y,p.tile,p.datum);
                return keys;
            };
            Check(pieceKeys(topology) == pieceKeys(artifacts),
                "the targeted topology scan finds the same native images as the full audit");
            auto repaired=original;
            Check(RepairMisplacedShoreComponents(repaired,&before)>0,"the unchanged original shore defect repairs before later objects reserve its cells");
            const auto after=MapGenConnections::Check(repaired);
            Check(after.HardErrors()==0,"all hard constraints pass over the complete frozen crop after repair");
            Check(PreservesHardConstraints(original,repaired,before,after) && PreservesLandAccess(original,repaired),
                "native cleanup preserves other constraints and existing land routes");
            for(const auto& e:original.cells) {
                const auto& n=repaired.cells.at(e.first);
                Check(e.second.level==n.level && e.second.overlay==n.overlay && e.second.overlayData==n.overlayData,
                    "shore cleanup never moves a ground plane or changes a bridge overlay byte");
            }
            const auto fixed=repaired;
            Check(RepairMisplacedShoreComponents(repaired)==0 && SameShoreArtifactCells(fixed,repaired),"the repaired native shore component is idempotent");
            auto locked=original;
            const auto& p=artifacts.front().pieces.front();const auto& f=locked.shapes.at(p.tile).frames.front();
            locked.cells.at({p.x+f.x,p.y+f.y}).locked=true;
            const auto protectedInput=locked;
            Check(RepairMisplacedShoreComponents(locked)==0 && SameShoreArtifactCells(protectedInput,locked),
                "an object on any original frame protects the whole shore transaction");
            std::printf("SHORE-ARTIFACT original=%s hard=%d -> %d pieces=%zu\n",code,before.HardErrors(),after.HardErrors(),artifacts.front().pieces.size());
        }
        // Four measured native corners form a real island in water, and
        // their opposite corners form a real pond in dry mainland.
        for(bool island:{true,false}) {
            auto base=metadata;base.cells.clear();base.foundations.clear();base.baseLevel=2;
            for(int x=40;x<=58;++x)for(int y=88;y<=106;++y)
                base.cells[{x,y}]={island?map->waterTileIndex_+8:base.beachTile,0,2,0,false,!island};
            const int shore=map->shorePieces_;
            const std::vector<Placement> native=island?std::vector<Placement>{{46,94,shore+22,2,true},{48,94,shore+14,2,true},
                {48,96,shore+6,2,true},{46,96,shore+30,2,true}}:
                std::vector<Placement>{{46,94,shore+32,2,true},{48,94,shore+38,2,true},{48,96,shore+36,2,true},{46,96,shore+34,2,true}};
            Snapshot positive;Check(StageReplacement(base,{},native,positive),"the independent real island/pond uses complete native TMP corners");
            Check(MapGenConnections::Check(positive).HardErrors()==0,"legal native islands and mainland ponds are positive controls");
            const auto original=positive;
            Check(MisplacedShoreComponents(positive).empty()
                && MisplacedShoreComponents(positive,MapGenConnections::Check(positive)).empty()
                && RepairMisplacedShoreComponents(positive)==0 && SameShoreArtifactCells(original,positive),
                "artifact detection and repair preserve real islands and real ponds exactly");
        }
    }

    void InlandCliffShoreFeedback()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();
        auto cfg=Config(123,0,100,100);
        cfg.overrideMapWidth=200;
        cfg.overrideMapHeight=200;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"inland cliff shore feedback initializes native temperate metadata");
        LoadRampAttrs(*map);
        const auto original=LoadShoreArtifactFixture(*map,map->CaptureTerrainConnections(),
            "747585375-cliff-strip-original.state",200,200);
        const auto before=MapGenConnections::Check(original);
        std::set<XY> inland;
        for (const auto& issue : before.issues)
            if (issue.hard && issue.code=="shore_inland_back_chain") inland.emplace(issue.x,issue.y);
        Check(inland==std::set<XY>{{224,111},{224,113}},
            "an enclosed second coast is reported even when one end joins a native water-cliff port");
        const auto artifacts=MisplacedShoreComponents(original);
        Check(artifacts.size()==1 && artifacts.front().cliffTransitions.size()==1
            && artifacts.front().cliffTransitions.front().tile==map->waterCliffsIndex_+22,
            "coast-only preflight finds the two inland shore images and the wet transition they connect to");

        auto repaired=original;
        Check(RepairMisplacedShoreComponents(repaired,&before)==13,
            "the exact saved layout can fill the inland shore and convert its isolated wet transition in one edit");
        const auto after=MapGenConnections::Check(repaired);
        Check(after.Count("shore_inland_back_chain")==0 && PreservesHardConstraints(original,repaired,before,after)
            && PreservesLandAccess(original,repaired), "a dry cliff replaces the wet transition with all neighboring interfaces intact");
        Check(repaired.cells.at({225,113}).tile==original.beachTile
            && repaired.cells.at({226,112}).tile==map->shoreTileIndex_,
            "the reported shore frame becomes dry ground and the original cliff retains its dry native counterpart");
        bool coastUnchanged=true;
        for (const auto& [at,c] : original.cells) {
            const auto& n=repaired.cells.at(at);
            const auto [x,y]=at;
            const bool inside=(x>=224 && x<=225 && y>=111 && y<=114)
                || (c.tile==map->waterCliffsIndex_+22 && x>=226 && x<=227 && y>=112 && y<=114);
            coastUnchanged&=c.level==n.level && c.ramp==n.ramp && c.overlay==n.overlay && c.overlayData==n.overlayData;
            if (!inside) coastUnchanged&=c.tile==n.tile && c.sub==n.sub;
        }
        Check(coastUnchanged && RepairMisplacedShoreComponents(repaired)==0,
            "the real coast, relief and neighbors retain their original cells, and replay makes no further edits");
        auto locked=original;
        locked.cells.at({226,114}).locked=true;
        const auto protectedInput=locked;
        Check(RepairMisplacedShoreComponents(locked)==0 && SameShoreArtifactCells(locked,protectedInput),
            "a protected wet-transition frame vetoes the complete fill");
    }
