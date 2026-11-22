namespace
{
    // Path search may select two one-cell strips after the earlier artwork
    // pass already compacted them. Re-encode only exact surface/port matches;
    // this final pass never moves a contour or changes any supporting cell.
    // The coastal fusion proof follows those same physical wall frames.
    int CompactNativeCliffStrips(MapGenConnections::Snapshot& scene,
                                MapGenConnections::Audit& before,unsigned seed)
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
        const auto extendsRepeatedStrip = [&](const Placement& replacement, const Shape& shape, int sx, int sy) {
            const auto geometry = MapGenPathStyle::NativeGeometry(shape.ports, shape.frames);
            int count = 1;
            // All the supported replacements below are exactly two cells
            // long. Count matching native strips on both sides, including
            // replacements already accepted into this draft.
            for (int direction : {-1, 1}) {
                const int exit = sx ? (direction < 0 ? 3 : 1) : (direction < 0 ? 0 : 2);
                const auto ownPort = std::find_if(shape.ports.begin(), shape.ports.end(),
                    [&](const Port& port) { return port.dir == exit; });
                if (ownPort == shape.ports.end()) continue;
                for (int distance = 2; ; distance += 2) {
                    const XY at{replacement.x + direction * distance * sx, replacement.y + direction * distance * sy};
                    const auto cell = trial.cells.find(at);
                    if (cell == trial.cells.end()) break;
                    const auto art = scene.shapes.find(cell->second.tile);
                    if (art == scene.shapes.end()) break;
                    const auto& other = art->second;
                    if (MapGenPathStyle::NativeGeometry(other.ports, other.frames) != geometry) break;
                    const auto origin = std::find_if(other.frames.begin(), other.frames.end(),
                        [](const Frame& frame) { return !frame.x && !frame.y; });
                    if (origin == other.frames.end() || cell->second.sub != origin->sub
                        || cell->second.level != replacement.datum + origin->z) break;
                    const auto otherPort = std::find_if(other.ports.begin(), other.ports.end(),
                        [&](const Port& port) { return port.dir == (exit ^ 2); });
                    if (otherPort == other.ports.end() || !CompatibleCliffPorts(shape, *ownPort, other, *otherPort)) break;
                    if (++count > MapGenPathStyle::NativeCliffGeometryLimit) return true;
                }
            }
            return false;
        };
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
                if(!equivalent || extendsRepeatedStrip(p, wideShape, sx, sy))continue;
                for(const auto& f:wideShape.frames) {
                    auto& cell=trial.cells.at({p.x+f.x,p.y+f.y});cell.tile=tile;cell.sub=f.sub;
                }
                consumed.insert(static_cast<int>(i));consumed.insert(next->second);++merged;break;
            }
        }
        if(!merged)return 0;
        auto after=Check(trial);
        if(!PreservesHardConstraints(scene,trial,before,after) || !PreservesLandAccess(scene,trial))return 0;
        scene=std::move(trial);
        before=std::move(after);
        return merged;
    }
}

// Refine the final native port chain, including shared backs and wet faces.
int RandomMapGenerator::RefineCliffContours(bool repairOnly)
{
    using namespace MapGenConnections;
    if(!cellSlots_ || !globalOptions_.cliffDensity)return 0;
    auto scene=CaptureTerrainConnections();auto audit=Check(scene);
    // Exact compaction can remove repeats without changing the contour.
    // Run it even on short walls and again after edits that add new strips.
    const auto compact = [&] {
        const int count = CompactNativeCliffStrips(scene, audit, config_.mapRngSeed);
        if (count) {
            for (const auto& entry : scene.cells) {
                auto* cell = GetCellAt(entry.first.first, entry.first.second);
                cell->IsoTileTypeIndex = entry.second.tile;
                cell->Height = static_cast<uint8_t>(entry.second.sub);
            }
            connectionRefineValid_[0] = connectionRefineValid_[1] = false;
        }
        return count;
    };
    const int compactedBefore = compact();
    const auto measureExcess=[](const std::vector<CliffStyleRun>& runs) {
        double total=0;
        for (const auto& run : runs)
            total += run.length - run.limit;
        return total;
    };
    auto styleRuns = CliffStyleRuns(scene, audit);
    double remainingExcess = measureExcess(styleRuns);
    const bool repairStyleRuns = remainingExcess > 1e-7;
    if (repairOnly && !repairStyleRuns) return compactedBefore;
    const auto wet=[&](const Cell& c) {
        const auto s=scene.shapes.find(c.tile);if(s==scene.shapes.end())return false;
        if(s->second.kind==Kind::Water)return true;
        for(const auto& f:s->second.frames)if(f.sub==c.sub)
            return (s->second.kind==Kind::WaterCliff && f.z==0)
                || (s->second.kind==Kind::Shore && (f.terrain==9 || f.terrain==10));
        return false;
    };
    const bool dryInland = (config_.landType == RmLandType::Inland || config_.landType == RmLandType::Mountainous)
        && GetWaterAmount() == 0;
    // A dry cliff variation cannot introduce the first water surface.
    const bool allowWetCliffs = !dryInland || std::any_of(scene.cells.begin(), scene.cells.end(),
        [&](const auto& entry) { return wet(entry.second); });
    struct NativeShape {MicroCliffLink link;std::vector<Frame> frames;int tile=0,geometry=0;};
    struct NativePiece {int x,y,slot,base;};
    std::vector<NativeShape> shapes(1);std::map<int,int> slots;
    MapGenShorePath::Controls control;control.cliffs=true;control.maxChanges=24;
    control.totalBudget=18000;control.arcBudget=600;control.maxDeviation=5.0;
    control.maxDirectionRun=MapGenPathStyle::NativeCliffDirectionLimit;
    control.maxGeometryRun=MapGenPathStyle::NativeCliffGeometryLimit;
    std::map<std::vector<int>, int> geometryFamilies;
    control.repairStyleRuns=repairStyleRuns;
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
        shape.geometry = geometryFamilies.emplace(MapGenPathStyle::NativeGeometry(s.ports, s.frames),
            static_cast<int>(geometryFamilies.size())).first->second;
        shapes.push_back(std::move(shape));
        if ((allowWetCliffs || s.kind != Kind::WaterCliff) && geometries.insert(signature).second)
            control.slots.push_back(slot);
    }
    control.maximumSlot=static_cast<int>(shapes.size())-1;
    std::vector<NativePiece> pieces;
    using PortKey=std::tuple<int,int,int,int,int>;
    std::map<PortKey,std::pair<int,int>> ports;
    bool pathsCurrent = false;
    const auto rebuildPaths=[&]() {
        if (pathsCurrent) return;
        pieces.clear();
        ports.clear();
        for(const auto& p:audit.pieces) {
            const auto found=slots.find(p.tile);
            if(!p.complete || found==slots.end())continue;
            const int id=static_cast<int>(pieces.size());
            pieces.push_back({p.x,p.y,found->second,p.datum});
            for(int e=0;e<2;++e) {
                const auto& port=shapes[found->second].link.ends[e];
                ports[{p.x+port.x,p.y+port.y,port.dir,port.side,p.datum}]={id,e};
            }
        }
        pathsCurrent = true;
    };
    rebuildPaths();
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
            // A wet face and its neutral back caps may bow into water as one
            // contour. Even a shallow back detour needs a short visible face.
            // The complete footprint receives a separate water-route proof.
            if(wet(c) && f.z!=4 && (f.z>0 || shape.kind!=Kind::WaterCliff))return false;
        }
        return true;
    };
    int rejected[5]={};
    int coastClosures=8;
    enum class Edit { Search, Example, CornerSize };
    const auto areaSnapshot = [&](const Snapshot& source, const std::set<XY>& area, int shoreRoom = 0) {
        int left=size_.workSide,top=size_.workSide,right=0,bottom=0;
        for (const auto at : area) {
            left = (std::min)(left, at.first);
            right = (std::max)(right, at.first);
            top = (std::min)(top, at.second);
            bottom = (std::max)(bottom, at.second);
        }
        return ConnectionArea(source,left-shoreRoom,top-shoreRoom,right+shoreRoom,bottom+shoreRoom);
    };
    const auto validLocalEdit = [&](const Snapshot& before, const Snapshot& after, const NativePiece& start) {
        const auto check = Check(after);
        if (PreservesHardConstraints(before,after,Check(before),check)) return true;
        ++rejected[2];
        if (rejected[2] <= 3 && GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",nullptr,0)) {
            for (const auto& issue : check.issues) if (issue.hard)
                std::printf("NATIVE-CLIFF-REJECT arc=%d,%d code=%s at=%d,%d expected=%d actual=%d\n",
                    start.x,start.y,issue.code.c_str(),issue.x,issue.y,issue.expected,issue.actual);
        }
        return false;
    };
    const auto commit=[&](const std::vector<int>& ids,const std::vector<NativePiece>& path,const std::set<XY>& swept,Edit edit=Edit::Search) {
        const int base=path.front().base;std::set<XY> old,used,area=swept;
        for(int id:ids)for(const auto& f:shapes[pieces[id].slot].frames)old.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
        for(const auto at:swept)if(!eligible(at,old)){++rejected[0];return false;}
        for(const auto at:old)area.insert(at);
        for(const auto& p:path)for(const auto& f:shapes[p.slot].frames) {
            const XY at{p.x+f.x,p.y+f.y};
            if(!eligible(at,old) || !used.insert(at).second){++rejected[0];return false;}
            area.insert(at);
            if(edit==Edit::Search)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)area.emplace(at.first+xx,at.second+yy);
        }
        bool touchesWater = false;
        for (const auto at : old) for (int d=0;d<4 && !touchesWater;++d) {
            const auto cell=scene.cells.find({at.first+MapGenShorePath::DX[d],at.second+MapGenShorePath::DY[d]});
            touchesWater=cell!=scene.cells.end() && cell->second.level==base && wet(cell->second);
        }
        const bool closeCoast = touchesWater && edit == Edit::Search;
        // A coast edit can move its neighbouring shore owners as well as
        // the cliff. Include the neighbouring native frames in its window.
        // The whole map only sees candidates that finish this local repair.
        constexpr int ShoreRepairRoom = 8;
        const auto localBefore = areaSnapshot(scene, area, closeCoast ? ShoreRepairRoom : 0);
        auto draft = localBefore;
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
                    // The shared back set also borders water. When that
                    // contour retreats, its vacated upper frames become the
                    // same low water plane as their existing wet neighbours.
                    if(expected==base && !water)for(int direction=0;direction<4;++direction) {
                        const auto neighbor=scene.cells.find({at.first+MapGenShorePath::DX[direction],at.second+MapGenShorePath::DY[direction]});
                        if(neighbor!=scene.cells.end() && neighbor->second.level==base && wet(neighbor->second))water=true;
                    }
                } else if(level!=expected)ambiguous=true;
            }
            if(ambiguous || best>6)continue;
            if(wet(original) && !water && level!=base+4){++rejected[1];return false;}
            auto& c=draft.cells.at(at);c.tile=water?WaterFillTile():0;c.sub=0;c.ramp=0;c.sand=false;c.level=level;
        }
        for(const auto& p:path)for(const auto& f:shapes[p.slot].frames) {
            const XY at{p.x+f.x,p.y+f.y};const auto& before=scene.cells.at(at);
            if(before.level!=base && before.level!=base+4){++rejected[0];return false;}
            auto& c=draft.cells.at(at);c.tile=shapes[p.slot].tile;c.sub=f.sub;c.level=base+f.z;c.ramp=0;c.sand=false;
        }
        if (closeCoast) {
            if (!CloseNativeCoastStyle(localBefore, draft, coastClosures)) { ++rejected[2]; return false; }
            for (const auto& entry : draft.cells) {
                const auto& before=localBefore.cells.at(entry.first);const auto& after=entry.second;
                if(std::tie(before.tile,before.sub,before.level,before.ramp)!=std::tie(after.tile,after.sub,after.level,after.ramp))area.insert(entry.first);
            }
        }
        if (!validLocalEdit(localBefore, draft, path.front())) return false;

        auto trial = scene;
        for (const auto at : area) {
            const auto cell = draft.cells.find(at);
            if (cell != draft.cells.end()) trial.cells.at(at) = cell->second;
        }
        std::set<XY> consumed;
        for(const auto at:area) {
            const auto before=scene.cells.find(at),after=trial.cells.find(at);
            if(before!=scene.cells.end() && after!=trial.cells.end() && before->second.level==base
                && wet(before->second) && !wet(after->second))consumed.insert(at);
        }
        // Reclaiming a few water cells may not cut a river or split a lake.
        // Check every affected old component against its remaining wet cells.
        while(!consumed.empty()) {
            const auto flood=[&](const Snapshot& source,XY root) {
                std::set<XY> seen{root};std::vector<XY> queue{root};
                for(size_t i=0;i<queue.size();++i)for(int d=0;d<4;++d) {
                    const XY at{queue[i].first+MapGenShorePath::DX[d],queue[i].second+MapGenShorePath::DY[d]};
                    const auto c=source.cells.find(at);
                    if(c!=source.cells.end() && c->second.level==base && wet(c->second) && seen.insert(at).second)queue.push_back(at);
                }
                return seen;
            };
            const auto originalWater=flood(scene,*consumed.begin());
            std::vector<XY> remaining;int lost=0;
            for(const auto at:originalWater) {
                consumed.erase(at);
                if(wet(trial.cells.at(at)))remaining.push_back(at);else ++lost;
            }
            if(remaining.empty() || lost>(std::max)(4,static_cast<int>(originalWater.size()/20))){++rejected[1];return false;}
            const auto connected=flood(trial,remaining.front());
            if(std::any_of(remaining.begin(),remaining.end(),[&](XY at){return !connected.count(at);})){++rejected[1];return false;}
        }
        auto after=Check(trial);
        if(!PreservesHardConstraints(scene,trial,audit,after)){++rejected[4];return false;}
        auto nextRuns = CliffStyleRuns(trial, after);
        const double nextExcess = measureExcess(nextRuns);
        if (nextExcess > remainingExcess + 1e-7
            || (edit != Edit::CornerSize && repairStyleRuns && nextExcess >= remainingExcess - 1e-7)) return false;
        // Only a locally valid edit that improves the contour style
        // is worth the map-wide waterway and land-access checks.
        if(!PreservesLandAccess(scene,trial)){++rejected[3];return false;}
        if(!WaterLandformsIntact(trial)){++rejected[4];return false;}
        remainingExcess = nextExcess;
        styleRuns = std::move(nextRuns);
        for (const auto at : area) {
            const auto cell = trial.cells.find(at);
            if (cell == trial.cells.end()) continue;
            const auto& before=scene.cells.at(at);const auto& c=cell->second;
            if(std::tie(before.tile,before.sub,before.level,before.ramp)==std::tie(c.tile,c.sub,c.level,c.ramp))continue;
            auto* target=GetCellAt(at.first,at.second);
            target->IsoTileTypeIndex=c.tile;target->Height=static_cast<uint8_t>(c.sub);target->Level=c.level;target->SlopeIndex=static_cast<uint8_t>(c.ramp);
        }
        scene=std::move(trial);
        audit=std::move(after);
        // The corner passes refresh paths after a commit. The arc solver
        // keeps its original indices until it returns and rechecks holds().
        pathsCurrent = false;
        return true;
    };
    // Short turns recorded from the temperate example maps. Match both
    // ports and their datum before borrowing the footprint of an example.
    using MapGenShorePath::DX;
    using MapGenShorePath::DY;
    using OrientedPiece=std::pair<NativePiece,int>;
    using Arc=std::vector<OrientedPiece>;
    using EndSignature=std::tuple<int,int,int,int,int,int>;
    struct ExampleTurn {Arc arc;bool replacesWetCorner;};
    std::map<EndSignature,std::vector<ExampleTurn>> exampleTurns;
    const auto absolutePort=[&](const NativePiece& p,int end) {
        auto port=shapes[p.slot].link.ends[end];
        port.x+=p.x;port.y+=p.y;
        return port;
    };
    const auto signature=[](const MicroCliffEnd& from,const MicroCliffEnd& to) -> EndSignature {
        return {from.dir,from.side,to.dir,to.side,to.x-from.x,to.y-from.y};
    };
    const auto registerTurn=[&](std::initializer_list<std::pair<int,int>> frames,bool wetCorner=false) {
        const auto first=slots.find(shoreTileIndex_+frames.begin()->first-1);
        if(first==slots.end())return;
        auto port=shapes[first->second].link.ends[frames.begin()->second];
        const auto start=port;
        Arc arc;
        for(const auto& frame:frames) {
            const auto slot=slots.find(shoreTileIndex_+frame.first-1);
            if(slot==slots.end())return;
            const auto& end=shapes[slot->second].link.ends[frame.second];
            if(end.dir!=port.dir || end.side!=port.side)return;
            NativePiece piece{port.x-end.x,port.y-end.y,slot->second,0};
            arc.emplace_back(piece,frame.second);
            port=absolutePort(piece,frame.second^1);
            port.x+=DX[port.dir];port.y+=DY[port.dir];port.dir^=2;
        }
        const auto finish=absolutePort(arc.back().first,arc.back().second^1);
        exampleTurns[signature(start,finish)].push_back({arc,wetCorner});
        std::reverse(arc.begin(),arc.end());
        for(auto& piece:arc)piece.second^=1;
        exampleTurns[signature(finish,start)].push_back({std::move(arc),wetCorner});
    };
    // Varied cliff/ramp example: upper bank corner, front diagonal,
    // and two checked returns on dry ground.
    registerTurn({{28,1},{33,0},{25,1},{28,1}},true);
    registerTurn({{9,0},{34,1},{8,1}});
    registerTurn({{12,0},{34,0},{40,0},{22,1}});
    registerTurn({{25,0},{33,1},{37,1}});
    // Front water cliff/ramp example: the dry side of a short bank return.
    registerTurn({{28,0},{33,1},{29,1}});
    // Varied cliff and shore example: turns beside straight or diagonal runs.
    registerTurn({{30,1},{33,1},{28,0}});
    registerTurn({{34,1},{8,1},{10,0},{20,1}});
    registerTurn({{26,1},{22,1},{18,0}});
    registerTurn({{1,0},{39,1},{36,0},{33,0},{28,1}});
    registerTurn({{20,0},{18,0}});
    // River valley example: the offset front diagonal uses the same pieces
    // with the filler leading into the turn.
    registerTurn({{34,1},{10,0},{18,1}});
    // Port-equivalent bends for a straight front wall in either orientation.
    registerTurn({{3,0},{8,1},{12,1},{34,1},{5,0}});
    registerTurn({{3,0},{5,0},{12,1},{34,1},{8,1}});
    registerTurn({{8,1},{3,0},{5,0},{12,1},{34,1}});
    registerTurn({{8,1},{12,1},{34,1},{3,0},{5,0}});
    registerTurn({{5,0},{12,1},{34,1},{3,0},{8,1}});
    registerTurn({{5,0},{8,1},{12,1},{34,1},{3,0}});
    registerTurn({{19,0},{18,0},{12,0},{34,0},{15,0}});
    registerTurn({{19,0},{15,0},{12,0},{34,0},{18,0}});
    registerTurn({{18,0},{19,0},{15,0},{12,0},{34,0}});
    registerTurn({{18,0},{12,0},{34,0},{19,0},{15,0}});
    registerTurn({{15,0},{12,0},{34,0},{19,0},{18,0}});
    registerTurn({{15,0},{18,0},{12,0},{34,0},{19,0}});
    // A shallow jog interrupts the C12/C34 diagonal without widening the
    // entire terrace. Both orders are useful when a ramp occupies one side.
    registerTurn({{8,1},{12,1},{18,1},{34,1},{12,1}});
    registerTurn({{12,1},{18,1},{34,1},{8,1},{12,1}});
    registerTurn({{18,1},{34,1},{8,1},{12,1},{34,1}});
    registerTurn({{34,1},{8,1},{12,1},{18,1},{34,1}});
    // C9-C11 carry the same diagonal in a longer image. Use the long
    // diagonal inside the jog so it meets the existing outer ports.
    registerTurn({{8,1},{9,0},{18,1},{34,1},{12,1}});
    registerTurn({{12,1},{18,1},{34,1},{8,1},{9,0}});
    registerTurn({{18,1},{34,1},{8,1},{9,0},{34,1}});
    registerTurn({{34,1},{8,1},{9,0},{18,1},{34,1}});
    const auto points=[&](const Arc& arc) {
        const auto point=[](const MicroCliffEnd& end) {
            return MapGenShorePath::Point{end.x+.5*DX[end.dir],end.y+.5*DY[end.dir]};
        };
        std::vector<MapGenShorePath::Point> line{point(absolutePort(arc.front().first,arc.front().second))};
        for(const auto& step:arc)line.push_back(point(absolutePort(step.first,step.second^1)));
        return line;
    };
    const auto spliceExampleTurn=[&]() {
        // Use the limited splice passes on the worst measured runs first.
        // A long dry wall becomes harder to move once the adjacent slopes
        // and routes occupy its return, so keep the early pass focused.
        struct Start { int id; double excess; };
        std::vector<Start> starts;
        for (int id = 0; id < static_cast<int>(pieces.size()); ++id) {
            const auto& piece = pieces[id];
            double excess = 0;
            for (const auto& run : styleRuns)
                if (std::abs(run.at.first - piece.x) + std::abs(run.at.second - piece.y) <= 8)
                    excess = (std::max)(excess, run.length - run.limit);
            starts.push_back({id, excess});
        }
        std::stable_sort(starts.begin(), starts.end(), [](const Start& a, const Start& b) { return a.excess > b.excess; });
        for (const auto& candidate : starts) for (int entering = 0; entering < 2; ++entering) {
            const int root = candidate.id;
            const auto start=absolutePort(pieces[root],entering);
            const auto preceding=next(root,entering);
            if(preceding.first<0)continue;
            Arc removed;
            std::vector<int> ids;
            auto position=std::make_pair(root,entering);
            bool hasWetCorner=false;
            for(int n=0;n<13 && position.first>=0;++n) {
                const int id=position.first,in=position.second;
                const auto& piece=pieces[id];
                if(!holds(piece) || std::find(ids.begin(),ids.end(),id)!=ids.end())break;
                const auto& shape=scene.shapes.at(shapes[piece.slot].tile);
                if(shape.kind==Kind::WaterCliff) {
                    if(shape.slot!=2 || hasWetCorner)break;
                    hasWetCorner=true;
                }
                removed.emplace_back(piece,in);ids.push_back(id);
                position=next(id,in^1);
                if(position.first<0)break;
                const auto finish=absolutePort(piece,in^1);
                const auto matches=exampleTurns.find(signature(start,finish));
                if(matches==exampleTurns.end())continue;

                Arc prefix,suffix;
                auto visited=ids;
                const auto extend=[&](auto adjacent,bool before) {
                    auto& context=before?prefix:suffix;
                    for(int k=0;k<8 && adjacent.first>=0;++k) {
                        const int part=adjacent.first,end=adjacent.second;
                        if(std::find(visited.begin(),visited.end(),part)!=visited.end())break;
                        visited.push_back(part);
                        context.emplace_back(pieces[part],before?end^1:end);
                        adjacent=next(part,end^1);
                    }
                };
                extend(preceding,true);extend(position,false);
                std::reverse(prefix.begin(),prefix.end());
                const auto excess=[&](const Arc& arc) {
                    auto context=prefix;
                    context.insert(context.end(),arc.begin(),arc.end());
                    context.insert(context.end(),suffix.begin(),suffix.end());
                    std::vector<int> types;
                    for (const auto& step : context) types.push_back(shapes[step.first.slot].geometry);
                    return MapGenPathStyle::RunExcess(points(context), types, control.maxDirectionRun,
                        control.maxGeometryRun, prefix.size(), prefix.size() + arc.size());
                };
                const double beforeExcess=excess(removed);
                if(beforeExcess<=1e-7)continue;
                const auto oldLine=points(removed);
                for(const auto& example:matches->second) {
                    if(example.replacesWetCorner!=hasWetCorner)continue;
                    auto replacement=example.arc;
                    const auto origin=absolutePort(replacement.front().first,replacement.front().second);
                    for(auto& step:replacement) {
                        step.first.x+=start.x-origin.x;
                        step.first.y+=start.y-origin.y;
                        step.first.base=piece.base;
                    }
                    if(excess(replacement)>(repairStyleRuns?(std::max)(1e-7,beforeExcess-1e-7):1e-7))continue;
                    auto polygon=oldLine;
                    const auto newLine=points(replacement);
                    polygon.insert(polygon.end(),newLine.rbegin(),newLine.rend());
                    int left=start.x,right=start.x,top=start.y,bottom=start.y;
                    for(const auto& point:polygon) {
                        left=(std::min)(left,static_cast<int>(std::floor(point.first)));
                        right=(std::max)(right,static_cast<int>(std::ceil(point.first)));
                        top=(std::min)(top,static_cast<int>(std::floor(point.second)));
                        bottom=(std::max)(bottom,static_cast<int>(std::ceil(point.second)));
                    }
                    if(right-left>12 || bottom-top>12)continue;
                    std::set<XY> swept;
                    for(int y=top;y<=bottom;++y)for(int x=left;x<=right;++x)
                        if(MapGenShorePath::Inside(polygon,x,y))swept.emplace(x,y);
                    std::vector<NativePiece> path;
                    for(const auto& step:replacement)path.push_back(step.first);
                    if(commit(ids,path,swept,Edit::Example))return true;
                }
            }
        }
        return false;
    };
    const auto landSlot = [&](int id) {
        const auto& art = scene.shapes.at(shapes[pieces[id].slot].tile);
        return art.kind==Kind::Cliff ? art.slot : 0;
    };
    const auto mergeSmallCorners = [&](bool vertical) {
        const int smallSlot=vertical?22:2, largeSlot=vertical?21:1, straightSlot=vertical?18:8;
        const int cap=vertical?40:39, direction=vertical?0:1;
        const auto isStrip = [&](int slot) { return slot>=straightSlot-3 && slot<=straightSlot; };
        int smallCount=0, largeCount=0;
        for (size_t id=0;id<pieces.size();++id) {
            smallCount+=landSlot(static_cast<int>(id))==smallSlot;
            largeCount+=landSlot(static_cast<int>(id))==largeSlot;
        }
        if (largeCount>=smallCount) return false;
        for (int root=0;root<static_cast<int>(pieces.size());++root) {
            const auto& a=pieces[root];
            if (landSlot(root)!=smallSlot || !holds(a)) continue;
            std::vector<int> ids{root};
            auto following=next(root,direction);
            while (following.first>=0 && ids.size()<8) {
                const int id=following.first, slot=landSlot(id);
                if (!holds(pieces[id]) || (!isStrip(slot) && slot!=cap && slot!=smallSlot)) break;
                ids.push_back(id);
                if (slot==smallSlot) break;
                following=next(id,following.second^1);
            }
            if (ids.size()<3 || landSlot(ids.back())!=smallSlot) continue;
            const auto previous=next(root,direction^1);
            const auto successor=next(ids.back(),following.second^1);
            if ((previous.first>=0 && landSlot(previous.first)==largeSlot)
                || (successor.first>=0 && landSlot(successor.first)==largeSlot)) continue;
            const auto& b=pieces[ids.back()];
            const int along=vertical?b.y-a.y:b.x-a.x, normal=vertical?b.x-a.x:b.y-a.y;
            if (normal!=1 || along<1 || along>4) continue;
            std::vector<NativePiece> path{{a.x,a.y,slots.at(shoreTileIndex_+largeSlot-1),a.base}};
            for (int step=2;step<=along;++step)
                path.push_back({a.x+(vertical?1:step),a.y+(vertical?step:1),slots.at(shoreTileIndex_+straightSlot-1),a.base});
            if (commit(ids,path,{},Edit::CornerSize)) return true;
        }
        return false;
    };
    const auto started=GetTickCount64();MapGenShorePath::Stats stats;
    int largerCorners=0;
    for (;!repairOnly && largerCorners<24;++largerCorners) {
        rebuildPaths();
        if (!mergeSmallCorners(false) && !mergeSmallCorners(true)) break;
    }
    int cornerChanges=0;
    for(;cornerChanges<12 && remainingExcess>1e-7;++cornerChanges) {
        rebuildPaths();
        if(!spliceExampleTurn())break;
    }
    if(cornerChanges)DiagLog("NATIVE-CLIFF-CORNERS spliced=%d",cornerChanges);
    int changed=largerCorners+cornerChanges;
    if (!repairStyleRuns || remainingExcess>1e-7) {
        rebuildPaths();
        for (const auto& run : styleRuns)
            control.styleAnchors.push_back(run.at);
        changed+=MapGenShorePath::Refine(pieces,shapes,next,holds,eligible,commit,
            CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0xC11FFu),&stats,control);
    }
    const int compacted = compactedBefore + (changed ? compact() : 0);
    if (changed) connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    char profile[4]={};if(GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profile,sizeof(profile)))
        std::printf("NATIVE-CLIFF-STYLE arcs=%d goals=%d style-reject=%d submits=%d accepted=%d rejected=%d,%d,%d,%d,%d ms=%llu\n",stats.arcs,stats.goals,stats.runs,stats.commits,changed,rejected[0],rejected[1],rejected[2],rejected[3],rejected[4],GetTickCount64()-started);
    if(compacted)DiagLog("NATIVE-CLIFF-STRIPS compacted=%d",compacted);
    return changed+compacted;
}
