namespace
{
    using namespace MapGenConnections;

    struct NativeStrip
    {
        int narrow, wide, dx, dy;
    };

    NativeStrip StraightStrip(const Shape& shape, bool shore)
    {
        if (shore ? shape.kind != Kind::Shore : shape.kind != Kind::Cliff && shape.kind != Kind::WaterCliff) return {};
        constexpr NativeStrip shores[] = {{4,1,1,0},{12,9,0,1},{20,17,1,0},{28,25,0,1}};
        constexpr NativeStrip cliffs[] = {{8,5,1,0},{18,15,0,1},{26,23,1,0},{38,35,0,1}};
        for (const auto strip : (shore ? shores : cliffs)) {
            if (!shore && strip.wide > 22 && shape.kind != Kind::Cliff) continue;
            if (shape.slot == strip.narrow || (shape.slot >= strip.wide && shape.slot < strip.wide+3)) return strip;
        }
        return {};
    }

    bool ReframeNativeStrip(Snapshot& trial, std::initializer_list<Placement> from,
                            std::initializer_list<Placement> to, bool preservesReservation = false)
    {
        using PortKey = std::tuple<int,int,int,int,int,int>;
        const auto exterior = [&](std::initializer_list<Placement> images) {
            std::multiset<PortKey> result;
            for (const auto& image : images) for (const auto& p : trial.shapes.at(image.tile).ports) {
                const int x = image.x+p.x, y = image.y+p.y, z = image.datum+p.datum;
                const int domain = static_cast<int>(p.domain);
                const PortKey across{x+MapGenShorePath::DX[p.dir],y+MapGenShorePath::DY[p.dir],p.dir^2,p.side,z,domain};
                const auto found = result.find(across);
                if (found != result.end()) result.erase(found);
                else result.emplace(x,y,p.dir,p.side,z,domain);
            }
            return result;
        };
        using Surface = std::tuple<int,int,int>;
        std::map<XY,Surface> surfaces;
        for (const auto& image : from) for (const auto& f : trial.shapes.at(image.tile).frames) {
            const XY at{image.x+f.x,image.y+f.y};
            const auto cell = trial.cells.find(at);
            if (cell == trial.cells.end() || (cell->second.locked && !preservesReservation) || cell->second.overlay >= 0
                || cell->second.tile != image.tile || cell->second.sub != f.sub
                || cell->second.level != image.datum+f.z || cell->second.ramp != f.ramp
                || !surfaces.emplace(at,Surface{image.datum+f.z,f.ramp,f.terrain}).second) return false;
        }
        std::set<XY> placed;
        for (const auto& image : to) for (const auto& f : trial.shapes.at(image.tile).frames) {
            const XY at{image.x+f.x,image.y+f.y};
            const auto surface = surfaces.find(at);
            if (surface == surfaces.end() || surface->second != Surface{image.datum+f.z,f.ramp,f.terrain}
                || !placed.insert(at).second) return false;
        }
        if (placed.size() != surfaces.size() || exterior(from) != exterior(to)) return false;
        for (const auto& image : to) for (const auto& f : trial.shapes.at(image.tile).frames) {
            auto& cell = trial.cells.at({image.x+f.x,image.y+f.y});
            cell.tile = image.tile;
            cell.sub = f.sub;
        }
        return true;
    }

    // Path search can leave pairs of one-cell strips. Shift one join inside
    // a run of wide strips to break its repetition without creating a new
    // pair of short strips. Both edits keep the supporting surface and ports.
    int CompactNativeStrips(Snapshot& scene, Audit& before, unsigned seed, bool shore = false, bool preservesReservation = false)
    {
        std::map<std::tuple<int,int,int,int>,int> anchors;
        std::map<XY,int> strips;
        for(size_t i=0;i<before.pieces.size();++i) {
            const auto& p=before.pieces[i];
            if (!p.complete) continue;
            anchors[{p.x,p.y,p.tile,p.datum}]=static_cast<int>(i);
            if (StraightStrip(scene.shapes.at(p.tile),shore).wide) strips[{p.x,p.y}]=static_cast<int>(i);
        }
        if (strips.empty()) return 0;
        auto trial=scene;std::set<int> consumed;int changed=0;
        std::vector<XY> repeated;
        const auto gather = [&](const auto& runs) {
            for (const auto& run : runs) if (run.repeatedGeometry) repeated.push_back(run.at);
        };
        if (shore) gather(ShoreStyleRuns(scene,before));
        else gather(CliffStyleRuns(scene,before));
        for (const auto at : repeated) {
            const auto found = strips.find(at);
            if (found == strips.end()) continue;
            const auto& p = before.pieces[found->second];
            const auto& shape = scene.shapes.at(p.tile);
            const auto strip = StraightStrip(shape,shore);
            if (shape.slot == strip.narrow || consumed.count(found->second)) continue;
            const int tile = p.tile-shape.slot+strip.narrow;
            const auto narrow = scene.shapes.find(tile);
            if (narrow == scene.shapes.end() || narrow->second.frames.empty()) continue;
            const auto next = strips.find({p.x + 2 * strip.dx, p.y + 2 * strip.dy});
            if (next == strips.end() || consumed.count(next->second)) continue;
            const auto& q = before.pieces[next->second];
            const auto& nextShape = scene.shapes.at(q.tile);
            if (q.datum != p.datum || nextShape.kind != shape.kind
                || nextShape.slot < strip.wide || nextShape.slot >= strip.wide + 3) continue;
            const auto hasShortNeighbor = [&](int step) {
                const auto neighbor = trial.cells.find({p.x + step * strip.dx, p.y + step * strip.dy});
                return neighbor != trial.cells.end() && neighbor->second.tile == tile && !neighbor->second.sub
                    && neighbor->second.level == p.datum + narrow->second.frames.front().z;
            };
            if (hasShortNeighbor(-1) || hasShortNeighbor(4)) continue;
            if (!ReframeNativeStrip(trial, {p, q}, {{p.x, p.y, tile, p.datum, true},
                {p.x + strip.dx, p.y + strip.dy, p.tile, p.datum, true},
                {q.x + strip.dx, q.y + strip.dy, tile, p.datum, true}},preservesReservation)) continue;
            consumed.insert(found->second);
            consumed.insert(next->second);
            ++changed;
        }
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
                    if (otherPort == other.ports.end() || (shore ? ownPort->side != otherPort->side
                        : !CompatibleCliffPorts(shape,*ownPort,other,*otherPort))) break;
                    const int limit = shore ? MapGenPathStyle::NativeShoreGeometryLimit : MapGenPathStyle::NativeCliffGeometryLimit;
                    if (++count > limit) return true;
                }
            }
            return false;
        };
        for(size_t i=0;i<before.pieces.size();++i) {
            const auto& p=before.pieces[i];const auto& shape=scene.shapes.at(p.tile);
            const auto strip = StraightStrip(shape,shore);
            if(!strip.wide || shape.slot!=strip.narrow || !p.complete || consumed.count(static_cast<int>(i))) continue;
            const auto next=anchors.find({p.x+strip.dx,p.y+strip.dy,p.tile,p.datum});
            if(next==anchors.end() || consumed.count(next->second))continue;
            const auto& q=before.pieces[next->second];
            const unsigned variant=(seed^static_cast<unsigned>(p.x)*73856093u^static_cast<unsigned>(p.y)*19349663u)%3;
            for(unsigned attempt=0;attempt<3;++attempt) {
                const int tile=p.tile-shape.slot+strip.wide+static_cast<int>((variant+attempt)%3);
                const auto found=scene.shapes.find(tile);if(found==scene.shapes.end())continue;
                const auto& wideShape=found->second;
                if(wideShape.kind!=shape.kind || extendsRepeatedStrip(p,wideShape,strip.dx,strip.dy)
                    || !ReframeNativeStrip(trial,{p,q},{{p.x,p.y,tile,p.datum,true}},preservesReservation)) continue;
                consumed.insert(static_cast<int>(i));consumed.insert(next->second);++changed;break;
            }
        }
        if(!changed)return 0;
        auto after=Check(trial);
        if(!PreservesHardConstraints(scene,trial,before,after) || !PreservesLandAccess(scene,trial))return 0;
        scene=std::move(trial);
        before=std::move(after);
        return changed;
    }
}

// Refine the final native port chain, including shared backs and wet faces.
int RandomMapGenerator::RefineCliffContours(bool repairOnly)
{
    using namespace MapGenConnections;
    if(!cellSlots_ || !globalOptions_.cliffDensity)return 0;
    auto scene = CaptureTerrainConnections();
    auto audit = Check(scene);
    const int changed = RefineCliffContours(scene,audit,repairOnly ? CliffContourPass::Repair : CliffContourPass::Vary);
    if (!changed) return 0;
    for (const auto& entry : scene.cells) {
        auto* cell = GetCellAt(entry.first.first,entry.first.second);
        const auto& next = entry.second;
        cell->IsoTileTypeIndex = next.tile;
        cell->Height = static_cast<uint8_t>(next.sub);
        cell->Level = next.level;
        cell->SlopeIndex = static_cast<uint8_t>(next.ramp);
    }
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    return changed;
}

int RandomMapGenerator::RefineCliffContours(Snapshot& scene, Audit& audit, CliffContourPass pass,
    const std::function<bool(const Snapshot&)>& accepts) const
{
    const bool repairOnly = pass != CliffContourPass::Vary;
    const bool cornersOnly = pass == CliffContourPass::CornerRepeats;
    // Native island recipes use a self-contained canvas. The map-wide
    // river and valley witnesses only apply after that canvas is placed.
    const bool placedOnMap = scene.mapWidth > 0 && scene.mapHeight > 0;
    // Exact compaction can remove repeats without changing the contour.
    // Run it even on short walls and again after edits that add new strips.
    const auto compact = [&] { return CompactNativeStrips(scene,audit,config_.mapRngSeed); };
    const int compactedBefore = cornersOnly ? 0 : compact();
    const auto measureExcess=[](const std::vector<CliffStyleRun>& runs) {
        double total=0;
        for (const auto& run : runs)
            total += run.directionPenalty ? 1 : run.length - run.limit;
        return total;
    };
    const auto countCornerRepeats = [](const std::vector<CliffStyleRun>& runs) {
        return std::count_if(runs.begin(), runs.end(), [](const CliffStyleRun& run) { return run.repeatedCorners; });
    };
    auto styleRuns = CliffStyleRuns(scene, audit);
    auto remainingCorners = countCornerRepeats(styleRuns);
    double remainingExcess = measureExcess(styleRuns);
    const bool repairStyleRuns = remainingExcess > 1e-7;
    if ((cornersOnly && !remainingCorners) || (repairOnly && !repairStyleRuns)) return compactedBefore;
    const auto wet=[&](const Cell& c) {
        const auto s=scene.shapes.find(c.tile);if(s==scene.shapes.end())return false;
        if(s->second.kind==Kind::Water)return true;
        for(const auto& f:s->second.frames)if(f.sub==c.sub)
            return (s->second.kind==Kind::WaterCliff && f.z==0)
                || (s->second.kind==Kind::Shore && (f.terrain==9 || f.terrain==10));
        return false;
    };
    // A dry cliff variation cannot introduce the first water surface.
    const bool allowWetCliffs = (placedOnMap && !waterSourceCodes_.empty())
        || std::any_of(scene.cells.begin(), scene.cells.end(),
        [&](const auto& entry) { return wet(entry.second); });
    struct NativeShape {
        MicroCliffLink link;
        std::vector<Frame> frames;
        std::array<int,2> cliffPorts;
        int tile=0,geometry=0;
        bool editable=false;
    };
    struct NativePiece {int x,y,slot,base;};
    std::vector<NativeShape> shapes(1);std::map<int,int> slots;
    MapGenShorePath::Controls control;control.cliffs=true;control.maxChanges=24;
    control.totalBudget=18000;control.arcBudget=600;control.maxDeviation=5.0;
    control.maxDirectionRun=MapGenPathStyle::NativeCliffDirectionLimit;
    control.maxGeometryRun=MapGenPathStyle::NativeCliffGeometryLimit;
    control.maxPatternRun=MapGenPathStyle::NativeCliffPatternLimit;
    std::map<std::vector<int>, int> geometryFamilies;
    std::vector<uint8_t> cornerGeometry;
    control.repairStyleRuns=repairStyleRuns;
    std::set<std::vector<int>> geometries;
    for(const auto& entry:scene.shapes) {
        const auto& s=entry.second;
        if (s.kind!=Kind::Cliff && s.kind!=Kind::WaterCliff) continue;
        std::array<int,2> cliffPorts{};
        int count=0;
        for (int i=0; i<static_cast<int>(s.ports.size()); ++i) {
            if (s.ports[i].domain != Domain::Cliff) continue;
            if (count<2) cliffPorts[count]=i;
            ++count;
        }
        if (count!=2) continue;
        const int slot=static_cast<int>(shapes.size());slots[entry.first]=slot;
        NativeShape shape;shape.tile=entry.first;shape.frames=s.frames;
        shape.cliffPorts=cliffPorts;
        shape.editable=s.ports.size()==2;
        std::vector<int> signature{static_cast<int>(s.kind)};
        for(int e=0;e<2;++e) {
            const auto& p=s.ports[cliffPorts[e]];shape.link.ends[e]={p.x,p.y,p.dir,p.side};
            signature.insert(signature.end(),{p.x,p.y,p.dir,p.side});
        }
        for(const auto& f:s.frames)signature.insert(signature.end(),{f.x,f.y,f.z,f.terrain});
        const auto family = geometryFamilies.emplace(MapGenPathStyle::NativeGeometry(s.ports,s.frames),
            static_cast<int>(geometryFamilies.size()));
        shape.geometry = family.first->second;
        if (family.second) cornerGeometry.push_back(MapGenPathStyle::CliffCorner(s.ports[cliffPorts[0]],s.ports[cliffPorts[1]]));
        if (shape.editable && (allowWetCliffs || s.kind != Kind::WaterCliff) && geometries.insert(signature).second)
            control.slots.push_back(slot);
        shapes.push_back(std::move(shape));
    }
    control.maximumSlot=static_cast<int>(shapes.size())-1;
    std::vector<NativePiece> pieces;
    using PortKey=std::tuple<int,int,int,int,int>;
    std::map<PortKey,std::pair<int,int>> ports;
    std::map<PortKey,std::pair<const Shape*,const Port*>> fixedEnds;
    bool pathsCurrent = false;
    const auto rebuildPaths=[&]() {
        if (pathsCurrent) return;
        pieces.clear();
        ports.clear();
        fixedEnds.clear();
        for(const auto& p:audit.pieces) {
            if (!p.complete) continue;
            const auto found=slots.find(p.tile);
            if (found == slots.end()) {
                const auto& shape = scene.shapes.at(p.tile);
                if (shape.kind == Kind::HighBridge || shape.kind == Kind::Ramp || shape.kind == Kind::Waterfall)
                    for (const auto& port : shape.ports) if (port.domain == Domain::Cliff)
                        fixedEnds.emplace(PortKey{p.x+port.x,p.y+port.y,port.dir,port.side,p.datum+port.datum},
                            std::make_pair(&shape,&port));
                continue;
            }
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
    const auto mateKey = [&](const NativePiece& p, int endIndex) {
        const auto& end = shapes[p.slot].link.ends[endIndex];
        return PortKey{p.x+end.x+MapGenShorePath::DX[end.dir],p.y+end.y+MapGenShorePath::DY[end.dir],
            end.dir^2,end.side,p.base};
    };
    const auto hasFixedMate = [&](int id, int e) {
        const auto& p = pieces[id];
        const auto found = fixedEnds.find(mateKey(p,e));
        if (found == fixedEnds.end()) return false;
        const auto& shape = shapes[p.slot];
        const auto& art = scene.shapes.at(shape.tile);
        return CompatibleCliffPorts(art,art.ports[shape.cliffPorts[e]],*found->second.first,*found->second.second);
    };
    const auto next=[&](int id,int e) {
        const auto& shape=shapes[pieces[id].slot];
        const auto found=ports.find(mateKey(pieces[id],e));
        if (found==ports.end() || found->second.first==id) return std::pair<int,int>{-1,-1};
        const auto& peer=shapes[pieces[found->second.first].slot];
        const auto& a=scene.shapes.at(shape.tile);
        const auto& b=scene.shapes.at(peer.tile);
        return CompatibleCliffPorts(a,a.ports[shape.cliffPorts[e]],b,b.ports[peer.cliffPorts[found->second.second]])
            ? found->second : std::pair<int,int>{-1,-1};
    };
    const auto freeCell=[&](XY at) {
        const auto cell=scene.cells.find(at);if(cell==scene.cells.end())return false;
        const auto& c=cell->second;
        // The map snapshot already locks the full elevated deck footprint.
        return !c.locked && !c.ramp && c.overlay < 0;
    };
    const auto stillPlaced=[&](const NativePiece& p, bool requireFree) {
        for(const auto& f:shapes[p.slot].frames) {
            const XY at{p.x+f.x,p.y+f.y};
            const auto found=scene.cells.find(at);
            if (requireFree && !freeCell(at)) return false;
            if (found==scene.cells.end()) {
                if (!OutsideMap(scene,at)) return false;
                continue;
            }
            const auto& c=found->second;
            if(c.tile!=shapes[p.slot].tile || c.sub!=f.sub || c.level!=p.base+f.z)return false;
        }
        return true;
    };
    const auto holds=[&](const NativePiece& p) {
        return shapes[p.slot].editable && stillPlaced(p,true);
    };
    // A W23–W28 transition is pinned by its third port. Keep its
    // direction in the context used to measure a neighbouring edit.
    control.contextPiece=[&](int id) { return stillPlaced(pieces[id],false); };
    const auto eligible=[&](XY at,const std::set<XY>& old) {
        if(!freeCell(at))return false;
        const auto& c=scene.cells.at(at);const auto s=scene.shapes.find(c.tile);
        return old.count(at) || (s==scene.shapes.end() && !scene.roadShapes.count(c.tile))
            || (s!=scene.shapes.end() && s->second.kind==Kind::Water && s->second.slot>=9 && s->second.slot<=13);
    };
    control.placementFits=[&](int slot,int x,int y,const std::set<XY>&) {
        const auto& shape=scene.shapes.at(shapes[slot].tile);
        const bool wetFace=shape.kind==Kind::WaterCliff;
        bool reachesWater=false;
        for(const auto& f:shape.frames) {
            const auto& c=scene.cells.at({x+f.x,y+f.y});
            // A wet face and its neutral back caps may bow into water as one
            // contour. Even a shallow back detour needs a short visible face.
            // The complete footprint receives a separate water-route proof.
            if(wet(c) && f.z!=4 && (f.z>0 || shape.kind!=Kind::WaterCliff))return false;
            if (!wetFace || f.z || reachesWater) continue;
            reachesWater=wet(c);
            for (int d=0;d<4 && !reachesWater;++d) {
                const auto peer=scene.cells.find({x+f.x+MapGenShorePath::DX[d],y+f.y+MapGenShorePath::DY[d]});
                reachesWater=peer!=scene.cells.end() && wet(peer->second);
            }
        }
        // A wet face has a real water toe. Reject it in a dry contour
        // before searching for other pieces to close its invented pool.
        return !wetFace || reachesWater;
    };
    int rejected[5]={};
    int coastClosures=8;
    enum class Edit { Search, Example, CornerSize, WetShoulder };
    const auto areaSnapshot = [&](const Snapshot& source, const std::set<XY>& area, int shoreRoom = 0) {
        int left = area.begin()->first, top = area.begin()->second;
        int right = left, bottom = top;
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
#if RMG_DEV
        if (rejected[2] <= 3 && GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",nullptr,0)) {
            for (const auto& issue : check.issues) if (issue.hard)
                std::printf("NATIVE-CLIFF-REJECT arc=%d,%d code=%s at=%d,%d expected=%d actual=%d\n",
                    start.x,start.y,issue.code.c_str(),issue.x,issue.y,issue.expected,issue.actual);
        }
#endif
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
        // A dry bend can consume the last row of ground between its toe
        // and the beach even if the old cliff did not touch the water.
        const bool toeNearBeach = (edit == Edit::Search || edit == Edit::Example)
            && std::any_of(path.begin(),path.end(),[&](const NativePiece& p) {
                const int tile = shapes[p.slot].tile;
                bool meetsShore = false;
                ForEachDryCliffApronCell(scene.shapes.at(tile),{p.x,p.y,tile,p.base},[&](XY at,int level) {
                    if (meetsShore || used.count(at)) return;
                    const auto cell = scene.cells.find(at);
                    if (cell == scene.cells.end() || cell->second.level != level) return;
                    const auto art = scene.shapes.find(cell->second.tile);
                    meetsShore = art != scene.shapes.end() && art->second.kind == Kind::Shore;
                });
                return meetsShore;
            });
        const bool closeCoast = toeNearBeach || (touchesWater && edit == Edit::Search);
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
            if (edit==Edit::WetShoulder) {
                // These native splices still cover the full height edge.
                // Unused upper frames become plateau floor and the old
                // wet feet become open water. No surrounding terrain needs
                // to be reassigned from the direction of a sparse frame.
                auto& cell=draft.cells.at(at);
                cell.tile=cell.level==base && wet(original) ? WaterFillTile() : 0;
                cell.sub=cell.ramp=0;
                cell.sand=false;
                continue;
            }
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
        // Native ports alone cannot see a bare stretch of bank. A visual
        // cliff edit must close the ground-to-water edge before it lands.
        if (!PreservesShoreCoverage(scene,trial,area)) { ++rejected[2]; return false; }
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
        const auto nextCorners = countCornerRepeats(nextRuns);
        // A long straight can improve while introducing a fresh corner
        // repeat at its join. Judge both using the final audit's port chain.
        if (nextCorners > remainingCorners || (cornersOnly && nextCorners == remainingCorners)
            || nextExcess > remainingExcess + 1e-7
            || (repairStyleRuns && nextExcess >= remainingExcess - 1e-7)) return false;
        // A draft can allow some splices while requiring the floor or
        // footprint of the accepted plan to remain available after each.
        if (accepts && !accepts(trial)) return false;
        // Only a locally valid edit that improves the contour style
        // is worth the map-wide waterway and land-access checks.
        if(!PreservesLandAccess(scene,trial)){++rejected[3];return false;}
        if(placedOnMap && !WaterLandformsIntact(trial)){++rejected[4];return false;}
        remainingExcess = nextExcess;
        remainingCorners = nextCorners;
        styleRuns = std::move(nextRuns);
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
    enum class TurnSurface { Dry, WetCorner, Wet };
    struct ExampleTurn { Arc arc; TurnSurface surface; };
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
        // Positive slots use the dry catalogue. Negative slots use the
        // corresponding wet artwork, with shared corner caps kept dry.
        const auto tile=[&](int slot) {
            return slot>0 ? shoreTileIndex_+slot-1 : waterCliffsIndex_-slot-1;
        };
        const auto first=slots.find(tile(frames.begin()->first));
        if(first==slots.end())return;
        auto port=shapes[first->second].link.ends[frames.begin()->second];
        const auto start=port;
        Arc arc;
        auto surface=wetCorner ? TurnSurface::WetCorner : TurnSurface::Dry;
        for(const auto& frame:frames) {
            if (frame.first<0) {
                if (!allowWetCliffs || waterCliffsIndex_<0) return;
                surface=TurnSurface::Wet;
            }
            const auto slot=slots.find(tile(frame.first));
            if(slot==slots.end() || !shapes[slot->second].editable)return;
            const auto& end=shapes[slot->second].link.ends[frame.second];
            if(end.dir!=port.dir || end.side!=port.side)return;
            NativePiece piece{port.x-end.x,port.y-end.y,slot->second,0};
            arc.emplace_back(piece,frame.second);
            port=absolutePort(piece,frame.second^1);
            port.x+=DX[port.dir];port.y+=DY[port.dir];port.dir^=2;
        }
        const auto finish=absolutePort(arc.back().first,arc.back().second^1);
        exampleTurns[signature(start,finish)].push_back({arc,surface});
        std::reverse(arc.begin(),arc.end());
        for(auto& piece:arc)piece.second^=1;
        exampleTurns[signature(finish,start)].push_back({std::move(arc),surface});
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
    // A single large diagonal also spans two small front corners and
    // their shared C34. Offer the real footprints in both materials.
    for (const int slot : {9,10,11}) {
        registerTurn({{slot,0}});
        registerTurn({{-slot,0}});
    }
    // The back diagonal combines two C33 corners and their intervening
    // C29/C30 by keeping the same two external cliff ports.
    for (const int slot : {31,32}) registerTurn({{slot,0}});
    registerTurn({{8,1},{9,0},{18,1},{34,1},{12,1}});
    registerTurn({{12,1},{18,1},{34,1},{8,1},{9,0}});
    registerTurn({{18,1},{34,1},{8,1},{9,0},{34,1}});
    registerTurn({{34,1},{8,1},{9,0},{18,1},{34,1}});
    // Replace a large mixed-side corner with a small corner between two
    // orthogonal strips. It reaches the same ports but interrupts a
    // diagonal made of repeated small and large native corners.
    registerTurn({{26,1},{-22,1},{-18,0}});
    registerTurn({{38,0},{-2,0},{-8,1}});
    registerTurn({{26,1},{22,1},{18,0}});
    registerTurn({{38,0},{2,0},{8,1}});
    // A front diagonal can absorb the second small corner without making a third large one.
    registerTurn({{38,0},{2,0},{3,0}});
    // A wet return can place its turn before the short rise to a fixed
    // bridge head. Keep the head and its two end ports in place.
    registerTurn({{34,1},{-9,0},{34,1},{-8,1},{-14,1},{-17,1}});
    // The dry return can finish against a ramp after a single diagonal.
    registerTurn({{34,1},{9,0},{34,1},{8,1},{14,1},{18,1}});
    // A back straight can absorb the extra lateral step between two
    // small south shoulders before joining their large equivalent.
    registerTurn({{26,1},{21,0}});
    registerTurn({{26,1},{-21,0}});
    registerTurn({{21,0},{40,0},{23,0},{21,0}});
    // Turn two successive large corners into one corner and a straight
    // return on the other side. The same shore closure can move its toe.
    registerTurn({{21,0},{40,0},{26,1},{22,1},{18,0}});
    registerTurn({{1,0},{39,1},{38,0},{2,0},{8,1}});
    registerTurn({{-21,0},{40,0},{23,0},{-21,0}});
    registerTurn({{-19,0},{40,0},{23,0},{26,1},{-21,0}});
    registerTurn({{38,0},{1,0}});
    registerTurn({{38,0},{-1,0}});
    // A merged wet corner can leave two equal one-cell back strips.
    // Offer the native two-cell strip in the same splice, so a corner
    // improvement never depends on a later pass fixing a fresh repeat.
    for (const int slot : {23,24,25}) {
        registerTurn({{slot,0},{21,0}});
        registerTurn({{slot,0},{-21,0}});
    }
    for (const int slot : {35,36,37}) {
        registerTurn({{slot,0},{1,0}});
        registerTurn({{slot,0},{-1,0}});
    }
    registerTurn({{1,0},{39,1},{35,0},{1,0}});
    registerTurn({{-1,0},{39,1},{35,0},{-1,0}});
    registerTurn({{-3,0},{39,1},{35,0},{38,0},{-1,0}});
    // A one-cell shoulder interrupts a longer straight front or back.
    registerTurn({{-3,0},{-8,1},{-12,1},{34,1},{-5,0}});
    registerTurn({{-19,0},{-18,0},{-12,0},{34,0},{-15,0}});
    registerTurn({{-12,1},{34,1},{-3,0}});
    registerTurn({{-3,0},{-12,1},{34,1}});
    registerTurn({{-12,0},{34,0},{-19,0}});
    registerTurn({{-19,0},{-12,0},{34,0}});
    registerTurn({{39,1},{-2,0},{-8,1}});
    registerTurn({{-8,1},{39,1},{-2,0}});
    registerTurn({{40,0},{-22,1},{-18,0}});
    registerTurn({{-18,0},{40,0},{-22,1}});
    registerTurn({{22,1},{40,0},{33,1},{29,1}});
    registerTurn({{33,1},{29,1},{22,1},{40,0}});
    registerTurn({{2,0},{39,1},{33,0},{29,0}});
    registerTurn({{33,0},{29,0},{2,0},{39,1}});
    registerTurn({{40,0},{22,1},{18,0}});
    registerTurn({{18,0},{40,0},{22,1}});
    registerTurn({{39,1},{2,0},{8,1}});
    registerTurn({{8,1},{39,1},{2,0}});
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
        struct Start { int id; double excess; bool repeatedCorner; };
        std::vector<Start> starts;
        for (int id = 0; id < static_cast<int>(pieces.size()); ++id) {
            const auto& piece = pieces[id];
            double excess = 0;
            bool repeatedCorner = false;
            for (const auto& run : styleRuns) {
                if (std::abs(run.at.first - piece.x) + std::abs(run.at.second - piece.y) > 8) continue;
                excess = (std::max)(excess, run.length - run.limit);
                repeatedCorner |= repairOnly && run.repeatedCorners;
            }
            if (excess>1e-7 && (!cornersOnly || repeatedCorner)) starts.push_back({id,excess,repeatedCorner});
        }
        std::stable_sort(starts.begin(),starts.end(),[](const Start& a,const Start& b) {
            return std::tie(a.repeatedCorner,a.excess) > std::tie(b.repeatedCorner,b.excess);
        });
        for (const auto& candidate : starts) for (int entering = 0; entering < 2; ++entering) {
            const int root = candidate.id;
            const auto start=absolutePort(pieces[root],entering);
            const auto preceding=next(root,entering);
            if (preceding.first < 0 && !hasFixedMate(root,entering)) continue;
            Arc removed;
            std::vector<int> ids;
            auto position=std::make_pair(root,entering);
            int wetPieces=0;
            bool smallWetCorner=false;
            for(int n=0;n<13 && position.first>=0;++n) {
                const int id=position.first,in=position.second;
                const auto& piece=pieces[id];
                if(!holds(piece) || std::find(ids.begin(),ids.end(),id)!=ids.end())break;
                const auto& shape=scene.shapes.at(shapes[piece.slot].tile);
                if(shape.kind==Kind::WaterCliff) {
                    ++wetPieces;
                    smallWetCorner=shape.slot==2;
                }
                removed.emplace_back(piece,in);ids.push_back(id);
                position=next(id,in^1);
                // Keep real bridge and ramp ports as anchors even
                // though the contour walker cannot edit those pieces.
                if (position.first < 0 && !hasFixedMate(id,in^1)) break;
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
                    const auto line = points(context);
                    const size_t first = prefix.size(), last = first+arc.size();
                    return MapGenPathStyle::RunExcess(line,types,control.maxDirectionRun,control.maxGeometryRun,
                        first,last,control.maxPatternRun,true,&cornerGeometry)
                        + MapGenPathStyle::SustainedDirectionExcess(line,first,last);
                };
                const double beforeExcess=excess(removed);
                if(beforeExcess<=1e-7)continue;
                const auto oldLine=points(removed);
                for(const auto& example:matches->second) {
                    if (example.surface==TurnSurface::Dry && wetPieces) continue;
                    if (example.surface==TurnSurface::WetCorner && (wetPieces!=1 || !smallWetCorner)) continue;
                    if (example.surface==TurnSurface::Wet && !wetPieces) continue;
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
                    if (example.surface==TurnSurface::Wet) {
                        if (commit(ids,path,{},Edit::WetShoulder)) return true;
                        // If the low foot must move with the bend, use the
                        // same local shore closure as the native arc fitter.
                        if (candidate.repeatedCorner && commit(ids,path,swept,Edit::Search)) return true;
                    } else if (commit(ids,path,swept,Edit::Example)) return true;
                }
            }
        }
        return false;
    };
    const auto mergeSmallCorners = [&](bool vertical, bool wetWall) {
        const int smallSlot=vertical?22:2, largeSlot=vertical?21:1, straightSlot=vertical?18:8;
        const int cap=vertical?40:39, direction=vertical?0:1;
        const auto material = wetWall ? Kind::WaterCliff : Kind::Cliff;
        const int base = wetWall ? waterCliffsIndex_ : shoreTileIndex_;
        const auto large = slots.find(base+largeSlot-1);
        const auto straight = slots.find(base+straightSlot-1);
        if (base < 0 || large == slots.end() || straight == slots.end()) return false;
        const auto landSlot = [&](int id) {
            const auto& art = scene.shapes.at(shapes[pieces[id].slot].tile);
            return art.kind == material || (art.kind == Kind::Cliff && art.slot == cap) ? art.slot : 0;
        };
        const auto isStrip = [&](int slot) { return slot>=straightSlot-3 && slot<=straightSlot; };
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
            const auto& b=pieces[ids.back()];
            const int along=vertical?b.y-a.y:b.x-a.x, normal=vertical?b.x-a.x:b.y-a.y;
            if (normal!=1 || along<1 || along>4) continue;
            std::vector<NativePiece> path{{a.x,a.y,large->second,a.base}};
            for (int step=2;step<=along;++step)
                path.push_back({a.x+(vertical?1:step),a.y+(vertical?step:1),straight->second,a.base});
            if (commit(ids,path,{},wetWall ? Edit::WetShoulder : Edit::CornerSize)) return true;
        }
        return false;
    };
    const auto started=GetTickCount64();MapGenShorePath::Stats stats;
    const auto needsSplice = [&] { return remainingExcess>1e-7 && (!cornersOnly || remainingCorners); };
    int largerCorners=0;
    for (;largerCorners<24 && needsSplice();++largerCorners) {
        rebuildPaths();
        if (!mergeSmallCorners(false,false) && !mergeSmallCorners(true,false)
            && !mergeSmallCorners(false,true) && !mergeSmallCorners(true,true)) break;
    }
    if (largerCorners) DiagLog("NATIVE-CLIFF-CORNERS merged=%d",largerCorners);
    int cornerChanges=0;
    // On the finished map, budget for the repeated corners the real port
    // chains still report. Each successful splice must improve that style.
    const int extraTurns = repairOnly ? static_cast<int>(remainingCorners) : 0;
    for(;cornerChanges<12+extraTurns && needsSplice();++cornerChanges) {
        rebuildPaths();
        if(!spliceExampleTurn())break;
    }
    if(cornerChanges)DiagLog("NATIVE-CLIFF-CORNERS spliced=%d",cornerChanges);
    int changed=largerCorners+cornerChanges;
    if (!cornersOnly && (!repairStyleRuns || remainingExcess>1e-7)) {
        rebuildPaths();
        for (const auto& run : styleRuns)
            control.styleAnchors.push_back(run.at);
        changed+=MapGenShorePath::Refine(pieces,shapes,next,holds,eligible,commit,
            CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0xC11FFu),&stats,control);
    }
    const int compacted = compactedBefore + (changed && !cornersOnly ? compact() : 0);
#if RMG_DEV
    char profile[4]={};if(placedOnMap && GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profile,sizeof(profile)))
        std::printf("NATIVE-CLIFF-STYLE arcs=%d goals=%d style-reject=%d submits=%d accepted=%d rejected=%d,%d,%d,%d,%d ms=%llu\n",stats.arcs,stats.goals,stats.runs,stats.commits,changed,rejected[0],rejected[1],rejected[2],rejected[3],rejected[4],GetTickCount64()-started);
#endif
    if(compacted)DiagLog("NATIVE-CLIFF-STRIPS compacted=%d",compacted);
    return changed+compacted;
}
