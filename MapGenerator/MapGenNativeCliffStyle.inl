namespace
{
    // Path search may select two one-cell strips after the earlier artwork
    // pass already compacted them. Re-encode only exact surface/port matches;
    // this final pass never moves a contour or changes any supporting cell.
    int CompactNativeCliffStrips(MapGenConnections::Snapshot& scene,
                                const MapGenConnections::Audit& before,unsigned seed)
    {
        using namespace MapGenConnections;
        using PortKey=std::tuple<int,int,int,int,int,int>;
        const auto exterior=[&](const std::vector<Placement>& images) {
            std::multiset<PortKey> result;
            for(const auto& image:images)for(const auto& p:scene.shapes.at(image.tile).ports) {
                const int x=image.x+p.x,y=image.y+p.y,z=image.datum+p.datum,domain=static_cast<int>(p.domain);
                const PortKey across{x+MapGenShorePath::DX[p.dir],y+MapGenShorePath::DY[p.dir],p.dir^2,p.side,z,domain};
                const auto found=result.find(across);
                if(found!=result.end())result.erase(found);
                else result.emplace(x,y,p.dir,p.side,z,domain);
            }
            return result;
        };
        std::map<std::tuple<int,int,int,int>,int> anchors;
        for(size_t i=0;i<before.pieces.size();++i) {
            const auto& p=before.pieces[i];if(p.complete)anchors[{p.x,p.y,p.tile,p.datum}]=static_cast<int>(i);
        }
        auto trial=scene;std::set<int> consumed;int merged=0;
        for(size_t i=0;i<before.pieces.size();++i) {
            const auto& p=before.pieces[i];const auto& shape=scene.shapes.at(p.tile);
            if(!p.complete || consumed.count(static_cast<int>(i))
                || (shape.kind!=Kind::Cliff && shape.kind!=Kind::WaterCliff))continue;
            int wide=0,sx=0,sy=0;
            if(shape.slot==8){wide=5;sx=1;}
            else if(shape.slot==18){wide=15;sy=1;}
            else if(shape.kind==Kind::Cliff && shape.slot==26){wide=23;sx=1;}
            else if(shape.kind==Kind::Cliff && shape.slot==38){wide=35;sy=1;}
            if(!wide)continue;
            const auto next=anchors.find({p.x+sx,p.y+sy,p.tile,p.datum});
            if(next==anchors.end() || consumed.count(next->second))continue;
            const auto& q=before.pieces[next->second];
            using Surface=std::tuple<int,int,int>;
            std::map<XY,Surface> surfaces;bool free=true;
            for(const auto& image:{p,q})for(const auto& f:scene.shapes.at(image.tile).frames) {
                const XY at{image.x+f.x,image.y+f.y};const auto cell=trial.cells.find(at);
                if(cell==trial.cells.end() || cell->second.locked || cell->second.overlay>=0
                    || cell->second.tile!=image.tile || cell->second.sub!=f.sub
                    || cell->second.level!=image.datum+f.z || cell->second.ramp!=f.ramp
                    || !surfaces.emplace(at,Surface{f.z,f.ramp,f.terrain}).second){free=false;break;}
            }
            if(!free)continue;
            const auto oldPorts=exterior({p,q});
            const unsigned variant=(seed^static_cast<unsigned>(p.x)*73856093u^static_cast<unsigned>(p.y)*19349663u)%3;
            for(unsigned attempt=0;attempt<3;++attempt) {
                const int tile=p.tile-shape.slot+wide+static_cast<int>((variant+attempt)%3);
                const auto found=scene.shapes.find(tile);if(found==scene.shapes.end())continue;
                const auto& wideShape=found->second;
                if(wideShape.kind!=shape.kind || wideShape.frames.size()!=surfaces.size()
                    || exterior({{p.x,p.y,tile,p.datum,true}})!=oldPorts)continue;
                bool equivalent=true;
                for(const auto& f:wideShape.frames) {
                    const auto surface=surfaces.find({p.x+f.x,p.y+f.y});
                    if(surface==surfaces.end() || surface->second!=Surface{f.z,f.ramp,f.terrain}){equivalent=false;break;}
                }
                if(!equivalent)continue;
                for(const auto& f:wideShape.frames) {
                    auto& cell=trial.cells.at({p.x+f.x,p.y+f.y});cell.tile=tile;cell.sub=f.sub;
                }
                consumed.insert(static_cast<int>(i));consumed.insert(next->second);++merged;break;
            }
        }
        if(!merged)return 0;
        const auto after=Check(trial);
        if(!PreservesHardConstraints(scene,trial,before,after) || !PreservesLandAccess(scene,trial))return 0;
        scene=std::move(trial);return merged;
    }
}

// Refine the final native port chain, including shared backs and wet faces.
int RandomMapGenerator::VaryNativeCliffPaths()
{
    using namespace MapGenConnections;
    if(!cellSlots_ || !globalOptions_.cliffDensity)return 0;
    auto scene=CaptureTerrainConnections();auto audit=Check(scene);
    struct NativeShape {MicroCliffLink link;std::vector<Frame> frames;int tile=0;};
    struct NativePiece {int x,y,slot,base;};
    std::vector<NativeShape> shapes(1);std::map<int,int> slots;
    MapGenShorePath::Controls control;control.cliffs=true;control.maxChanges=24;
    control.totalBudget=18000;control.arcBudget=600;control.maxDeviation=5.0;
    std::set<std::vector<int>> geometries;
    for(const auto& entry:scene.shapes) {
        const auto& s=entry.second;
        if((s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff) || s.ports.size()!=2
            || s.ports[0].domain!=Domain::Cliff || s.ports[1].domain!=Domain::Cliff)continue;
        const int slot=static_cast<int>(shapes.size());slots[entry.first]=slot;
        NativeShape shape;shape.tile=entry.first;shape.frames=s.frames;
        std::vector<int> signature{static_cast<int>(s.kind)};
        for(int e=0;e<2;++e) {
            const auto& p=s.ports[e];shape.link.ends[e]={p.x,p.y,p.dir,p.side};
            signature.insert(signature.end(),{p.x,p.y,p.dir,p.side});
        }
        for(const auto& f:s.frames)signature.insert(signature.end(),{f.x,f.y,f.z,f.terrain});
        shapes.push_back(std::move(shape));
        if(geometries.insert(signature).second)control.slots.push_back(slot);
    }
    control.maximumSlot=static_cast<int>(shapes.size())-1;
    std::vector<NativePiece> pieces;
    for(const auto& p:audit.pieces)if(p.complete && slots.count(p.tile))pieces.push_back({p.x,p.y,slots.at(p.tile),p.datum});
    using PortKey=std::tuple<int,int,int,int,int>;
    std::map<PortKey,std::pair<int,int>> ports;
    for(size_t id=0;id<pieces.size();++id)for(int e=0;e<2;++e) {
        const auto& p=pieces[id];const auto& end=shapes[p.slot].link.ends[e];
        ports[{p.x+end.x,p.y+end.y,end.dir,end.side,p.base}]={static_cast<int>(id),e};
    }
    const auto next=[&](int id,int e) {
        const auto& p=pieces[id];const auto& end=shapes[p.slot].link.ends[e];
        const auto found=ports.find({p.x+end.x+MapGenShorePath::DX[end.dir],p.y+end.y+MapGenShorePath::DY[end.dir],end.dir^2,end.side,p.base});
        return found==ports.end()?std::pair<int,int>{-1,-1}:found->second;
    };
    const auto freeCell=[&](XY at) {
        const auto cell=scene.cells.find(at);if(cell==scene.cells.end())return false;
        const auto& c=cell->second;
        if(c.locked || c.ramp || c.overlay>=0 || IsHighWoodBridgeClearance(at.first,at.second))return false;
        return true;
    };
    const auto holds=[&](const NativePiece& p) {
        for(const auto& f:shapes[p.slot].frames) {
            const XY at{p.x+f.x,p.y+f.y};if(!freeCell(at))return false;
            const auto& c=scene.cells.at(at);
            if(c.tile!=shapes[p.slot].tile || c.sub!=f.sub || c.level!=p.base+f.z)return false;
        }
        return true;
    };
    const auto wet=[&](const Cell& c) {
        const auto s=scene.shapes.find(c.tile);if(s==scene.shapes.end())return false;
        if(s->second.kind==Kind::Water)return true;
        for(const auto& f:s->second.frames)if(f.sub==c.sub)
            return (s->second.kind==Kind::WaterCliff && f.z==0)
                || (s->second.kind==Kind::Shore && (f.terrain==9 || f.terrain==10));
        return false;
    };
    const auto eligible=[&](XY at,const std::set<XY>& old) {
        if(!freeCell(at))return false;
        const auto& c=scene.cells.at(at);const auto s=scene.shapes.find(c.tile);
        return old.count(at) || (s==scene.shapes.end() && !scene.roadShapes.count(c.tile))
            || (s!=scene.shapes.end() && s->second.kind==Kind::Water && s->second.slot>=9 && s->second.slot<=13);
    };
    control.placementFits=[&](int slot,int x,int y,const std::set<XY>& old) {
        const auto& shape=scene.shapes.at(shapes[slot].tile);
        for(const auto& f:shape.frames) {
            const auto& c=scene.cells.at({x+f.x,y+f.y});
            // Retreat into land is available beside narrow rivers. Existing
            // open water cannot be converted into an elevated dry frame.
            if(wet(c) && (f.z>0 || shape.kind!=Kind::WaterCliff))return false;
        }
        return true;
    };
    int rejected[5]={};
    const auto commit=[&](const std::vector<int>& ids,const std::vector<NativePiece>& path,const std::set<XY>& swept) {
        const int base=path.front().base;std::set<XY> old,used,area=swept;
        for(int id:ids)for(const auto& f:shapes[pieces[id].slot].frames)old.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
        for(const auto at:swept)if(!eligible(at,old)){++rejected[0];return false;}
        for(const auto at:old)area.insert(at);
        for(const auto& p:path)for(const auto& f:shapes[p.slot].frames) {
            const XY at{p.x+f.x,p.y+f.y};used.insert(at);
            for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)area.emplace(at.first+xx,at.second+yy);
        }
        auto trial=scene;
        for(const auto at:area) {
            if(used.count(at) || !eligible(at,old))continue;
            const auto& original=scene.cells.at(at);
            if(original.level!=base && original.level!=base+4){++rejected[0];return false;}
            double best=1e20;int level=original.level;bool water=wet(original),ambiguous=false;
            for(const auto& p:path) {
                const auto& s=shapes[p.slot];const auto& a=s.link.ends[0];const auto& b=s.link.ends[1];
                const double ax=p.x+a.x+.5*MapGenShorePath::DX[a.dir],ay=p.y+a.y+.5*MapGenShorePath::DY[a.dir];
                const double vx=b.x+.5*MapGenShorePath::DX[b.dir]-a.x-.5*MapGenShorePath::DX[a.dir];
                const double vy=b.y+.5*MapGenShorePath::DY[b.dir]-a.y-.5*MapGenShorePath::DY[a.dir],length=vx*vx+vy*vy;
                if(!length)continue;
                const int hx=a.dir%2?0:(a.side==1?-1:1),hy=a.dir%2?(a.side==1?-1:1):0;
                const double cross=vx*(at.second-ay)-vy*(at.first-ax);
                const double t=(std::max)(0.0,(std::min)(1.0,((at.first-ax)*vx+(at.second-ay)*vy)/length));
                const double d=std::hypot(at.first-ax-t*vx,at.second-ay-t*vy);
                if(d>best+1e-6 || std::abs(cross)<1e-6)continue;
                const int expected=base+(cross*(vx*hy-vy*hx)>0?4:0);
                if(d<best-1e-6) {
                    best=d;level=expected;ambiguous=false;
                    water=expected==base && (wet(original) || scene.shapes.at(s.tile).kind==Kind::WaterCliff);
                } else if(level!=expected)ambiguous=true;
            }
            if(ambiguous || best>6)continue;
            if(wet(original) && !water){++rejected[1];return false;}
            auto& c=trial.cells.at(at);c.tile=water?waterTileIndex_+8:0;c.sub=0;c.ramp=0;c.sand=false;c.level=level;
        }
        for(const auto& p:path)for(const auto& f:shapes[p.slot].frames) {
            const XY at{p.x+f.x,p.y+f.y};const auto& before=scene.cells.at(at);
            if(before.level!=base && before.level!=base+4){++rejected[0];return false;}
            auto& c=trial.cells.at(at);c.tile=shapes[p.slot].tile;c.sub=f.sub;c.level=base+f.z;c.ramp=0;c.sand=false;
        }
        int left=size_.workSide,top=size_.workSide,right=0,bottom=0;
        for(const auto at:area){left=(std::min)(left,at.first);right=(std::max)(right,at.first);top=(std::min)(top,at.second);bottom=(std::max)(bottom,at.second);}
        const auto localBefore=ConnectionArea(scene,left,top,right,bottom),localAfter=ConnectionArea(trial,left,top,right,bottom);
        if(!PreservesHardConstraints(localBefore,localAfter,Check(localBefore),Check(localAfter))){++rejected[2];return false;}
        if(!PreservesLandAccess(scene,trial)){++rejected[3];return false;}
        const auto after=Check(trial);
        if(!PreservesHardConstraints(scene,trial,audit,after)){++rejected[4];return false;}
        for(const auto& entry:trial.cells) {
            const auto& before=scene.cells.at(entry.first);const auto& c=entry.second;
            if(std::tie(before.tile,before.sub,before.level,before.ramp)==std::tie(c.tile,c.sub,c.level,c.ramp))continue;
            auto* cell=GetCellAt(entry.first.first,entry.first.second);
            cell->IsoTileTypeIndex=c.tile;cell->Height=static_cast<uint8_t>(c.sub);cell->Level=c.level;cell->SlopeIndex=static_cast<uint8_t>(c.ramp);
        }
        scene=std::move(trial);audit=after;return true;
    };
    const auto started=GetTickCount64();MapGenShorePath::Stats stats;
    const int changed=MapGenShorePath::Refine(pieces,shapes,next,holds,eligible,commit,
        CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0xC11FFu),&stats,control);
    const int compacted=CompactNativeCliffStrips(scene,audit,config_.mapRngSeed);
    if(compacted)for(const auto& entry:scene.cells) {
        auto* cell=GetCellAt(entry.first.first,entry.first.second);
        cell->IsoTileTypeIndex=entry.second.tile;cell->Height=static_cast<uint8_t>(entry.second.sub);
    }
    if(changed || compacted)connectionRefineValid_[0]=connectionRefineValid_[1]=false;
    char profile[4]={};if(GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profile,sizeof(profile)))
        std::printf("NATIVE-CLIFF-STYLE arcs=%d goals=%d style-reject=%d submits=%d accepted=%d rejected=%d,%d,%d,%d,%d ms=%llu\n",stats.arcs,stats.goals,stats.runs,stats.commits,changed,rejected[0],rejected[1],rejected[2],rejected[3],rejected[4],GetTickCount64()-started);
    if(compacted)DiagLog("NATIVE-CLIFF-STRIPS compacted=%d",compacted);
    return changed+compacted;
}
