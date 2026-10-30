    const MapGenConnections::Frame* CoastSnapshotFrame(
        const MapGenConnections::Snapshot& scene,const MapGenConnections::Cell& c)
    {
        const auto shape=scene.shapes.find(c.tile);if(shape==scene.shapes.end())return nullptr;
        const auto f=std::find_if(shape->second.frames.begin(),shape->second.frames.end(),
            [&](const MapGenConnections::Frame& value){return value.sub==c.sub;});
        return f==shape->second.frames.end()?nullptr:&*f;
    }

    bool CoastSnapshotImageComplete(const MapGenConnections::Snapshot& scene,
                                    const MapGenConnections::XY& at)
    {
        const auto c=scene.cells.find(at);if(c==scene.cells.end())return false;
        const auto shape=scene.shapes.find(c->second.tile);if(shape==scene.shapes.end())return true;
        const auto* f=CoastSnapshotFrame(scene,c->second);if(!f || shape->second.width<=0)return false;
        const int ax=at.first-f->x,ay=at.second-f->y,datum=c->second.level-f->z;
        for(const auto& frame:shape->second.frames) {
            const auto n=scene.cells.find({ax+frame.x,ay+frame.y});
            if(n!=scene.cells.end() && (n->second.tile!=c->second.tile || n->second.sub!=frame.sub
                || n->second.level!=datum+frame.z))return false;
        }
        return true;
    }

    bool CoastSnapshotDry(const MapGenConnections::Snapshot& scene,
                          const MapGenConnections::Cell& c,bool nativeIslands=false)
    {
        using namespace MapGenConnections;
        const auto shape=scene.shapes.find(c.tile);if(shape==scene.shapes.end())return true;
        const auto kind=shape->second.kind;const auto* f=CoastSnapshotFrame(scene,c);
        if(kind==Kind::Water)return false;
        if(kind==Kind::Shore)return f && f->terrain==14;
        if(kind==Kind::WaterCliff)return nativeIslands && f && (f->z!=0 || f->terrain==14);
        return kind==Kind::Ground || (nativeIslands && (kind==Kind::Cliff || kind==Kind::Ramp));
    }

    // Wet boundaries must belong to real water/shore frames on one plane,
    // and that boundary must actually connect to a native open-water image.
    bool CoastWetEnclosure(const MapGenConnections::Snapshot& scene,
                           const std::set<MapGenConnections::XY>& boundary,int datum,
                           bool nativeIslands=false)
    {
        using namespace MapGenConnections;
        const auto wet=[&](const XY& at) {
            const auto c=scene.cells.find(at);if(c==scene.cells.end() || c->second.level!=datum)return false;
            const auto s=scene.shapes.find(c->second.tile);if(s==scene.shapes.end())return false;
            const auto* f=CoastSnapshotFrame(scene,c->second);
            return CoastSnapshotImageComplete(scene,at) && f && (s->second.kind==Kind::Water
                || (s->second.kind==Kind::Shore && f->terrain!=14)
                || (nativeIslands && s->second.kind==Kind::WaterCliff && f->z==0 && f->terrain!=14));
        };
        if(boundary.empty() || !std::all_of(boundary.begin(),boundary.end(),wet))return false;
        std::set<XY> seen=boundary;std::vector<XY> pending(boundary.begin(),boundary.end());
        const int dx[4]={1,0,-1,0},dy[4]={0,1,0,-1};
        for(size_t q=0;q<pending.size();++q) {
            const auto& c=scene.cells.at(pending[q]);
            if(scene.shapes.at(c.tile).kind==Kind::Water)return true;
            for(int d=0;d<4;++d) {
                const XY at{pending[q].first+dx[d],pending[q].second+dy[d]};
                if(!seen.count(at) && wet(at)){seen.insert(at);pending.push_back(at);}
            }
        }
        return false;
    }

    std::set<MapGenConnections::XY> OriginalEnclosedCoastRoots(
        RandomMapGenerator& map,const MapGenConnections::Snapshot& source)
    {
        using namespace MapGenConnections;
        std::set<XY> seen,roots;const int shift=source.baseLevel-map.baseLevel_;
        const int dx[4]={1,0,-1,0},dy[4]={0,1,0,-1};
        for(const auto& entry:source.cells) {
            if(!CoastSnapshotDry(source,entry.second) || !seen.insert(entry.first).second)continue;
            std::vector<XY> group{entry.first};std::set<XY> boundary;
            const int originalDatum=entry.second.level;bool enclosed=true;
            for(size_t q=0;q<group.size();++q) {
                const auto& c=source.cells.at(group[q]);
                enclosed&=c.level==originalDatum && c.ramp==0 && CoastSnapshotImageComplete(source,group[q]);
                for(int d=0;d<4;++d) {
                    const XY at{group[q].first+dx[d],group[q].second+dy[d]};
                    const auto n=source.cells.find(at);
                    if(n==source.cells.end()){enclosed=false;continue;}
                    if(CoastSnapshotDry(source,n->second)) {
                        if(seen.insert(at).second)group.push_back(at);
                    } else boundary.insert(at);
                }
            }
            if(!enclosed || !CoastWetEnclosure(source,boundary,originalDatum))continue;
            // Only existing source land that still lies on the normalized
            // source water plane may seed reachability. New plateau tops
            // are never promoted to bases merely because they are marked.
            for(const auto& at:group) {
                const auto* c=map.GetCellAt(at.first,at.second);
                if(c && c->Level==originalDatum-shift && c->SlopeIndex==0
                    && map.IsGreenGroundTile(c))roots.insert(at);
            }
        }
        return roots;
    }

    std::set<MapGenConnections::XY> NativeIndependentWaterIslands(RandomMapGenerator& map)
    {
        using namespace MapGenConnections;
        std::set<XY> result;
        if(std::none_of(map.decorativeTerrain_.begin(),map.decorativeTerrain_.end(),[](uint8_t v){return (v&16)!=0;}))return result;
        const auto scene=map.CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);
        if(audit.HardErrors())return result;
        std::map<XY,int> native;
        for(const auto& p:audit.pieces)if(p.complete && scene.shapes.at(p.tile).kind==Kind::WaterCliff)
            for(const auto& f:scene.shapes.at(p.tile).frames)native[{p.x+f.x,p.y+f.y}]=p.datum;
        std::set<XY> seen;const int dx[4]={1,0,-1,0},dy[4]={0,1,0,-1};
        for(const auto& entry:scene.cells) {
            if(!CoastSnapshotDry(scene,entry.second,true) || !seen.insert(entry.first).second)continue;
            std::vector<XY> group{entry.first};std::set<XY> boundary;std::set<int> datums;bool enclosed=true;
            for(size_t q=0;q<group.size();++q) {
                const auto at=group[q];
                const int mark=map.decorativeTerrain_[at.first+map.size_.workSide*at.second];
                enclosed&=(mark&16)!=0 && (mark&32)==0;
                const auto nativeFrame=native.find(at);if(nativeFrame!=native.end())datums.insert(nativeFrame->second);
                for(int d=0;d<4;++d) {
                    const XY next{at.first+dx[d],at.second+dy[d]};const auto n=scene.cells.find(next);
                    if(n==scene.cells.end()){enclosed=false;continue;}
                    if(CoastSnapshotDry(scene,n->second,true)) {
                        if(seen.insert(next).second)group.push_back(next);
                    } else boundary.insert(next);
                }
            }
            if(enclosed && datums.size()==1 && CoastWetEnclosure(scene,boundary,*datums.begin(),true))
                result.insert(group.begin(),group.end());
        }
        return result;
    }

    void CoastReachabilityRoles()
    {
        using namespace MapGenConnections;
        const auto directory=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Tests/Fixtures/CoastReachability";
        auto cfg=Config(3477447095u,0,100,40);cfg.overrideMapWidth=cfg.overrideMapHeight=80;
        const auto load=[&](const char* name) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);
            Check(map->GenerateMapBody(cfg),"frozen local coast reachability map initializes");LoadRampAttrs(*map);
            const int hard=ReplayConnectionState(*map,directory/name,true,true);
            Check(hard==(std::string(name)=="original-island.state"?273:0),
                  "the immutable pre-cliff source retains its known unfinished edges and the complete native output remains error-free");
            return map;
        };
        auto before=load("original-island.state");const auto source=before->CaptureTerrainConnections();
        auto map=load("native-exit-island.state");
        Check(UnreachablePlateauCells(*map)==362,"the frozen global-datum checker exposes the exact historical local-plane mismatch");
        Check(!OriginalEnclosedCoastRoots(*map,source).empty(),"complete original water enclosure proves an independent land component on its own wet datum");
        Check(UnreachablePlateauCells(*map,&source)==0,"real native ramps reach the independent original island's normalized wet plane");
        const auto roots=OriginalEnclosedCoastRoots(*map,source);
        Check(!roots.count({36,63}) && !roots.count({36,64}),
              "mark32 high terrace cells never become local base seeds");
        auto falseWater=source;
        falseWater.cells.at({36,62}).level-=4;
        Check(UnreachablePlateauCells(*map,&falseWater)>0,
              "an inconsistent source shore or water plane invalidates the entire local enclosure proof");
        auto wrong=source;++wrong.baseLevel;
        Check(UnreachablePlateauCells(*map,&wrong)>0,"a false normalization shift cannot invent a reachable local coast base");
        int removed=0;
        ForCells(*map,[&](MapCell* c,int x,int y) {
            if(x<40 || x>60 || y<50 || y>75 || (c->IsoTileTypeIndex!=386 && c->IsoTileTypeIndex!=387))return;
            c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;++removed;
        });
        Check(removed==20,"negative mutation removes all actual frames of the island's single ramp pair");
        Check(!OriginalEnclosedCoastRoots(*map,source).empty(),"removing the ramp preserves the proven original local coast base");
        Check(UnreachablePlateauCells(*map,&source)>0,"a coastal transaction with no physical exit is rejected even beside a proven local water plane");
        NestedCliffExitCounterexample();
    }
