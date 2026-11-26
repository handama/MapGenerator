    // A producer mark is provenance, not proof. Each coastal transaction
    // must contain an actual complete native cliff contour on the wet datum.
    std::map<MapGenConnections::XY,std::set<int>> CoastalTransactionDatums(
        RandomMapGenerator& map,const MapGenConnections::Snapshot& scene,
        const MapGenConnections::Audit& audit)
    {
        using namespace MapGenConnections;
        std::map<XY,std::set<int>> contour,result;
        if(audit.HardErrors())return result;
        for(const auto& p:audit.pieces) {
            const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff))continue;
            for(const auto& f:s.frames)contour[{p.x+f.x,p.y+f.y}].insert(p.datum);
        }
        const auto marked=[&](const XY& xy) {
            return map.GetCellAt(xy.first,xy.second) && !map.decorativeTerrain_.empty()
                && (map.decorativeTerrain_[xy.first+map.size_.workSide*xy.second]&(16|32));
        };
        std::set<XY> seen;
        for(const auto& cell:scene.cells) {
            if(!marked(cell.first) || !seen.insert(cell.first).second)continue;
            std::vector<XY> group{cell.first};std::set<int> datums;
            for(size_t q=0;q<group.size();++q) {
                const auto found=contour.find(group[q]);
                if(found!=contour.end())datums.insert(found->second.begin(),found->second.end());
                for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
                    const XY at{group[q].first+dx,group[q].second+dy};
                    if(marked(at) && seen.insert(at).second)group.push_back(at);
                }
            }
            if(!datums.empty())for(const auto& at:group)result.emplace(at,datums);
        }
        return result;
    }

    bool CompleteCoastImage(RandomMapGenerator& map,int x,int y)
    {
        const auto* c=map.GetCellAt(x,y);if(!c)return false;
        const auto* a=map.TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        if(!a || !a->hasFrame || a->cellsInX<=0 || a->cellsInY<=0)return false;
        const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX;
        const int datum=c->Level-a->heightOffset;
        for(int dy=0;dy<a->cellsInY;++dy)for(int dx=0;dx<a->cellsInX;++dx) {
            const int sub=dx+dy*a->cellsInX;
            const auto* f=map.TileCellAttrAt(c->IsoTileTypeIndex,sub);
            const auto* n=map.GetCellAt(ax+dx,ay+dy);
            if(f && f->hasFrame && n && (n->IsoTileTypeIndex!=c->IsoTileTypeIndex
                || n->Height!=sub || n->Level!=datum+f->heightOffset))return false;
        }
        return true;
    }

    template<class CoastCell>
    int CoastPreservationErrors(RandomMapGenerator& map,const std::vector<CoastCell>& coast,
                               int datumShift,const MapGenConnections::Snapshot* regions=nullptr,
                               bool report=true)
    {
        using namespace MapGenConnections;
        const auto scene=map.CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);
        const auto coastal=CoastalTransactionDatums(map,scene,audit);
        std::map<XY,const Placement*> owners;
        for(const auto& p:audit.pieces)if(p.complete)
            for(const auto& f:scene.shapes.at(p.tile).frames)owners[{p.x+f.x,p.y+f.y}]=&p;
        int errors=0;
        const auto require=[&](bool condition,const char* why,int x,int y) {
            if(condition)return;
            if(report && errors<20)std::printf("COAST-PRESERVATION (%d,%d) %s\n",x,y,why);
            ++errors;
        };
        require(audit.HardErrors()==0,"whole native surface and ownership audit",0,0);
        // The organic solver constrains every shared vertex to the original
        // region surface plus/minus this density-dependent relief budget.
        const int density=(std::max)(0,(std::min)(100,map.config_.slopeDensity));
        const int relief=2+(density*2+50)/100;
        for(const auto& saved:coast) {
            const int x=saved.cell->MapCoords&0xffff,y=static_cast<uint32_t>(saved.cell->MapCoords)>>16;
            const XY at{x,y};const auto* c=saved.cell;
            const auto* source=map.TileCellAttrAt(saved.tile,saved.height);
            require(source && source->hasFrame,"source has an actual TMP frame",x,y);
            if(!source || !source->hasFrame)continue;
            const int oldLevel=saved.level-datumShift,datum=oldLevel-source->heightOffset;
            const int mark=map.decorativeTerrain_.empty()?0:map.decorativeTerrain_[x+map.size_.workSide*y];
            const bool water=saved.tile>=map.waterTileIndex_ && saved.tile<map.waterTileIndex_+14;
            const bool reef=saved.tile==map.waterTileIndex_+6 || saved.tile==map.waterTileIndex_+7 || saved.tile==map.waterTileIndex_+13;
            const bool exact=c->IsoTileTypeIndex==saved.tile && c->Height==saved.height && c->Level==oldLevel;
            require(CompleteCoastImage(map,x,y),"current image is complete at its actual owner datum",x,y);
            if(reef) {require(exact,"original reef artwork and water plane remain exact",x,y);continue;}
            if(mark&(16|32)) {
                const auto transaction=coastal.find(at);
                require(transaction!=coastal.end() && transaction->second.count(datum),
                        "marked change has a native cliff contour on the original wet datum",x,y);
                const auto own=owners.find(at);
                if(own!=owners.end()) {
                    require(own->second->datum==datum,"native structural owner retains the original wet datum",x,y);
                    continue;
                }
                const auto baseline=regions?regions->cells.find(at):scene.cells.find(at);
                const auto& base=regions?regions->cells:scene.cells;
                require(baseline!=base.end(),"region surface exists before ordinary relief",x,y);
                if(baseline==base.end())continue;
                const auto& b=baseline->second;
                require(b.level==datum || b.level==datum+4,"region terrace is one native cliff storey",x,y);
                if(regions) {
                    MapCell before=*c;before.Level=b.level;before.SlopeIndex=b.ramp;
                    for(int corner=0;corner<4;++corner)
                        require(std::abs(CornerHeight(c,corner)-CornerHeight(&before,corner))<=relief,
                                "ordinary relief stays within the original region vertex budget",x,y);
                } else require(c->Level==datum || c->Level==datum+4,"region ground retains its native terrace",x,y);
                continue;
            }
            // High bridge heads can consume a complete old water image.
            // Their high traversable frames use TMP z=4; the owner stays at
            // the old water datum. Other cells of that exact old image may
            // be reset to complete single-water images in the same atomic edit.
            bool bridge=false;
            const auto own=owners.find(at);
            if(water && own!=owners.end()) {
                const auto& p=*own->second;
                bridge=scene.shapes.at(p.tile).kind==Kind::WoodBridge && p.datum==datum;
            }
            bool consumedWater=false;
            if(water && source->cellsInX>0 && source->cellsInY>0) {
                const int ax=x-saved.height%source->cellsInX,ay=y-saved.height/source->cellsInX;
                for(int dy=0;dy<source->cellsInY;++dy)for(int dx=0;dx<source->cellsInX;++dx) {
                    if(!map.TileCellHasFrame(saved.tile,dx+dy*source->cellsInX))continue;
                    const auto p=owners.find({ax+dx,ay+dy});
                    if(p!=owners.end() && scene.shapes.at(p->second->tile).kind==Kind::WoodBridge
                        && p->second->datum==datum)consumedWater=true;
                }
            }
            if(bridge)continue;
            if(consumedWater) {
                require(map.IsWaterTile(c) && c->Level==oldLevel,"bridge water-image remainder keeps the water plane",x,y);
                continue;
            }
            require(c->Level==oldLevel,"original relative water and shore plane remains exact",x,y);
            if((mark&3)==3) {
                require(water && (map.IsShoreTile(c) || map.IsGreenGroundTile(c) || map.IsWaterTile(c)),
                        "flat island replaces only open water with native surface artwork",x,y);
                const int ax=x-saved.height%source->cellsInX,ay=y-saved.height/source->cellsInX;
                for(int dy=0;dy<source->cellsInY;++dy)for(int dx=0;dx<source->cellsInX;++dx) {
                    if(!map.TileCellHasFrame(saved.tile,dx+dy*source->cellsInX))continue;
                    const auto* n=map.GetCellAt(ax+dx,ay+dy);
                    require(n && (map.decorativeTerrain_[ax+dx+map.size_.workSide*(ay+dy)]&3)==3,
                            "flat island consumes the entire original water image",x,y);
                }
            } else if(mark&4)require(map.IsShoreTile(c) || map.IsWaterTile(c) || map.IsGreenGroundTile(c),
                                     "shore retile contains native shore, water or green ground",x,y);
            else require(exact,"transaction bystanders retain original artwork and elevation",x,y);
        }
        return errors;
    }

    template<class CoastCell>
    void CheckCoastPreservation(RandomMapGenerator& map,const std::vector<CoastCell>& coast,
                                int datumShift,const MapGenConnections::Snapshot* regions=nullptr)
    {
        const int errors=CoastPreservationErrors(map,coast,datumShift,regions);
        std::printf("coast protected=%zu role-errors=%d\n",coast.size(),errors);
        Check(errors==0,"coast conservation follows native owners, wet datums, whole images and bounded ordinary relief");
    }

    void CoastPreservationRoles()
    {
        using namespace MapGenConnections;
        const auto directory=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Tests/Fixtures/CoastPreservation";
        for(uint32_t seed:{7u,2026u}) {
            auto cfg=Config(seed);cfg.roadDensity=0;cfg.global=RandomMapGenerator().RollGlobalOptions(seed);
            cfg.global.waterAmount=cfg.waterAmount=35;
            const auto load=[&](const char* stage) {
                const auto file=directory/(std::to_string(seed)+"-"+stage+".state");
                std::ifstream input(file);int width=0,height=0,datum=0;input>>width>>height>>datum;
                auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);
                auto settings=cfg;settings.overrideMapWidth=width;settings.overrideMapHeight=height;
                Check(map->GenerateMapBody(settings),"coast role frozen map initializes");LoadRampAttrs(*map);
                ReplayConnectionState(*map,file,true,true);return map;
            };
            auto source=load("before");
            struct Protected {MapCell* cell;int tile,height,level;};
            const auto protect=[&](RandomMapGenerator& target) {
                std::vector<Protected> saved;
                ForCells(*source,[&](MapCell* c,int x,int y) {
                    if(source->IsWaterTile(c) || source->IsShoreTile(c))
                        saved.push_back({target.GetCellAt(x,y),c->IsoTileTypeIndex,c->Height,c->Level});
                });
                return saved;
            };
            auto region=load("regions");auto saved=protect(*region);
            const int shift=source->baseLevel_-region->baseLevel_;
            Check(CoastPreservationErrors(*region,saved,shift)==0,"frozen native coast retiling and bridge transactions preserve the source wet datum");
            Check(CoastPreservationErrors(*region,saved,shift+1,nullptr,false)>0,"native-valid geometry cannot excuse a wrong global water datum");
            const auto originalRegion=region->CaptureTerrainConnections();
            if(seed==2026) {
                const auto islands=NativeIndependentWaterIslands(*region);
                Check(!islands.empty(),"a marked island exemption requires actual complete native water-cliff enclosure");
                if(!islands.empty()) {
                    const auto at=*islands.begin();auto& mark=region->decorativeTerrain_[at.first+region->size_.workSide*at.second];
                    const auto original=mark;mark|=32;
                    Check(MapGenConnections::Check(region->CaptureTerrainConnections()).HardErrors()==0,
                          "changing only coastal provenance leaves the native island geometry unchanged");
                    Check(!NativeIndependentWaterIslands(*region).count(at),
                          "a mainland coastal transaction cannot acquire an independent-island exemption from mark16 alone");
                    mark=original;
                }
                bool mainland=false;
                ForCells(*region,[&](MapCell* c,int x,int y) {
                    if(mainland || c->Level!=region->baseLevel_ || !region->IsGreenGroundTile(c))return;
                    auto& mark=region->decorativeTerrain_[x+region->size_.workSide*y];if(mark) return;
                    mark=16;
                    Check(!NativeIndependentWaterIslands(*region).count({x,y}),
                          "an isolated mark16 on mainland ground does not prove a complete water-cliff island");
                    mark=0;mainland=true;
                });
                Check(mainland,"native island negative control also covers original mainland ground");
            }
            bool retile=false;
            for(const auto& p:saved) {
                const int x=p.cell->MapCoords&0xffff,y=static_cast<uint32_t>(p.cell->MapCoords)>>16;
                auto& mark=region->decorativeTerrain_[x+region->size_.workSide*y];
                if(mark!=4 || (p.cell->IsoTileTypeIndex==p.tile && p.cell->Height==p.height))continue;
                mark=0;
                Check(MapGenConnections::Check(region->CaptureTerrainConnections()).HardErrors()==0,"removing provenance leaves native geometry unchanged");
                Check(CoastPreservationErrors(*region,saved,shift,nullptr,false)>0,"unproven water and shore retiling remains rejected");
                mark=4;retile=true;break;
            }
            Check(retile,"frozen positive includes an actual shoreline artwork replacement");
            auto hills=load("hills");saved=protect(*hills);
            Check(CoastPreservationErrors(*hills,saved,source->baseLevel_-hills->baseLevel_,&originalRegion)==0,
                  "frozen ordinary island relief uses its original native terrace as the baseline");
            if(seed==7) {
                auto wrongSource=saved;bool wrongOwner=false;
                for(auto& item:wrongSource)if((item.cell->MapCoords&0xffff)==107
                    && (static_cast<uint32_t>(item.cell->MapCoords)>>16)==47) {
                    item.level+=4;wrongOwner=true;break;
                }
                Check(wrongOwner && MapGenConnections::Check(hills->CaptureTerrainConnections()).HardErrors()==0
                    && CoastPreservationErrors(*hills,wrongSource,shift,&originalRegion,false)>0,
                      "an otherwise valid high bridge cannot consume water from a different original owner datum");
                auto* c=hills->GetCellAt(107,47);const int height=c->Height;c->Height=0;
                Check(CoastPreservationErrors(*hills,saved,shift,&originalRegion,false)>0,"broken bridge native frame cannot authorize water-image consumption");
                c->Height=height;
            } else {
                auto bad=originalRegion;bool changed=false;
                for(auto& entry:bad.cells) {
                    const auto* c=hills->GetCellAt(entry.first.first,entry.first.second);
                    if(!c || c->Level!=5 || entry.second.level!=4 || !(hills->decorativeTerrain_[entry.first.first+hills->size_.workSide*entry.first.second]&16))continue;
                    entry.second.level=0;changed=true;break;
                }
                Check(changed,"frozen positive includes real hill relief above the water island terrace");
                Check(CoastPreservationErrors(*hills,saved,shift,&bad,false)>0,"a fake relief baseline cannot waive excess height");
                auto* c=hills->GetCellAt(84,68);const int level=c->Level;c->Level=9;
                Check(CoastPreservationErrors(*hills,saved,shift,&originalRegion,false)>0,"a transaction marker cannot authorize a second cliff storey");c->Level=level;
            }
        }
    }
