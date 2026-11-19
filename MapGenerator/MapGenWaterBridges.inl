// Native WaterBridge01/02 are shallow ground crossings, independent of the
// wood/road bridge overlays. Install their two complete banks as one edit.
int RandomMapGenerator::PlaceWaterBridges()
{
    using namespace MapGenConnections;
    if (!cellSlots_ || waterBridgeIndex_ < 0 || !config_.connectivity) return 0;
    auto scene = CaptureTerrainConnections();
    auto audit = Check(scene);
    if (audit.HardErrors()) return 0;
    struct Site { Placement piece; int reclaimedOpen, narrowed; unsigned rank; };
    std::vector<Site> sites;
    std::vector<XY> existing;
    for (const auto& p : audit.pieces) if (scene.shapes.at(p.tile).kind == Kind::WaterBridge)
        existing.emplace_back(p.x,p.y);
    const int quota=(std::max)(0,2-static_cast<int>(existing.size()));
    if(!quota)return 0;
    const auto dry = [&](XY at, int datum) {
        const auto cell = scene.cells.find(at);
        if (cell == scene.cells.end() || cell->second.level != datum || cell->second.ramp) return false;
        const auto art = scene.shapes.find(cell->second.tile);
        if (art == scene.shapes.end()) return !scene.roadShapes.count(cell->second.tile);
        const auto* frame = FrameAt(art->second,cell->second.sub);
        return art->second.kind == Kind::Shore && frame && frame->terrain == 14;
    };
    const auto pureWater = [&](XY at, int datum) { return Surface(scene,at,datum) == 2; };
    for (const auto& entry : scene.cells) for (int axis = 0; axis < 2; ++axis) {
        const int datum = entry.second.level;
        if (!WetAt(scene,entry.first,datum)) continue;
        const bool acrossY = axis == 0;
        const int x = entry.first.first - (acrossY ? 0 : 1);
        const int y = entry.first.second - (acrossY ? 1 : 0);
        const auto at = [&](int lane,int depth) { return XY{x+(acrossY?lane:depth),y+(acrossY?depth:lane)}; };
        bool fits = true;
        int reclaimedOpen = 0, narrowed = 0;
        for (int lane = 0; lane < 2 && fits; ++lane) {
            // Count the original open channel before replacing either bank.
            // Only one- or two-cell water may be actively narrowed.
            int width = pureWater(at(lane,1),datum) ? 1 : 0;
            for (int sign : {-1,1}) for (int n = 1; n <= 3; ++n) {
                if (!pureWater(at(lane,1+sign*n),datum)) break;
                ++width;
            }
            if (width > 2 || !WetAt(scene,at(lane,1),datum) || !WetAt(scene,at(lane,2),datum)) { fits = false; break; }
            for (int depth = 0; depth < 4; ++depth) {
                const auto cell = scene.cells.find(at(lane,depth));
                if (cell == scene.cells.end() || cell->second.locked || cell->second.overlay >= 0
                    || cell->second.ramp || cell->second.level != datum) { fits = false; break; }
                const auto art = scene.shapes.find(cell->second.tile);
                if (art != scene.shapes.end() && art->second.kind != Kind::Shore && !OpenWater(art->second)) { fits = false; break; }
                // In a narrow bend the bridge's dry end can replace one of
                // the old wet cells. The two middle depths must remain wet.
                if (depth == 0 || depth == 3) {
                    reclaimedOpen += pureWater(at(lane,depth),datum);
                    narrowed += !dry(at(lane,depth),datum);
                }
            }
            for (int end : {-1,4}) {
                bool bank = false;
                for (int n = 0; n <= 2; ++n) bank |= dry(at(lane,end+(end<0?-n:n)),datum);
                if (!bank) { fits = false; break; }
            }
        }
        if (!fits) continue;
        // The visible wet band must enter and leave across both sides of the
        // crossing; a tiny dead-end puddle is not a bank-to-bank opportunity.
        for (int depth : {1,2}) for (int lane : {-1,2})
            fits &= WetAt(scene,at(lane,depth),datum);
        if (fits) sites.push_back({{x,y,waterBridgeIndex_+axis,datum,true},reclaimedOpen,narrowed,CoordHash(x,y,config_.mapRngSeed^0xF04Du)});
    }
    std::stable_sort(sites.begin(),sites.end(),[](const Site& a,const Site& b) {
        return std::tie(a.reclaimedOpen,a.narrowed,a.rank) < std::tie(b.reclaimedOpen,b.narrowed,b.rank);
    });
    int built = 0, attempts = 0;
    std::set<XY> tried;
    for (const auto& site : sites) {
        if (built >= quota || attempts >= 24) break;
        const auto& p = site.piece;
        if (std::any_of(existing.begin(),existing.end(),[&](XY at) {
            return std::abs(at.first-p.x)<40 && std::abs(at.second-p.y)<40;
        })) continue;
        if (std::any_of(tried.begin(),tried.end(),[&](XY at) {
            return std::abs(at.first-p.x)+std::abs(at.second-p.y)<3;
        })) continue;
        tried.emplace(p.x,p.y);++attempts;
        std::set<XY> footprint,fringe;
        for (const auto& f : scene.shapes.at(p.tile).frames) footprint.emplace(p.x+f.x,p.y+f.y);
        std::vector<Placement> removed;
        bool locked = false;
        for (const auto& old : audit.pieces) {
            const auto& shape = scene.shapes.at(old.tile);
            bool touches = false;
            for (const auto& f : shape.frames) touches |= footprint.count({old.x+f.x,old.y+f.y}) != 0;
            if (!touches) continue;
            if (!old.complete || (shape.kind != Kind::Shore && !OpenWater(shape))) { locked = true; break; }
            removed.push_back(old);
        }
        if (locked) continue;
        for (const auto& old : audit.pieces) if (scene.shapes.at(old.tile).kind == Kind::Shore)
            for (const auto& f : scene.shapes.at(old.tile).frames) for (int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx)
                fringe.emplace(old.x+f.x+xx,old.y+f.y+yy);
        Snapshot trial;
        if (!StageReplacement(scene,removed,{p},trial)) continue;
        if (!JoinCoast(scene,trial,p.datum,site.rank,fringe)) continue;
        const auto proof = Check(trial);
        if (proof.HardErrors() || !PreservesLandAccess(scene,trial)) continue;
        if (decorativeTerrain_.empty()) decorativeTerrain_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
        for (const auto& e : trial.cells) {
            const auto& old = scene.cells.at(e.first);
            const auto& next = e.second;
            if (std::tie(old.tile,old.sub,old.level,old.ramp)==std::tie(next.tile,next.sub,next.level,next.ramp)) continue;
            auto* cell = GetCellAt(e.first.first,e.first.second);
            cell->IsoTileTypeIndex=next.tile;cell->Height=static_cast<uint8_t>(next.sub);
            cell->Level=next.level;cell->SlopeIndex=static_cast<uint8_t>(next.ramp);
            WorkAt(e.first.first,e.first.second).Byte(69)=1;
            decorativeTerrain_[e.first.first+size_.workSide*e.first.second] |= 32;
        }
        scene=std::move(trial);audit=proof;existing.emplace_back(p.x,p.y);++built;
        placedBridges_.push_back({static_cast<int16_t>(p.x+1),static_cast<int16_t>(p.y+1)});
        connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        DiagLog("WATER-BRIDGE tile=%d at=%d,%d narrowed=%d",p.tile,p.x,p.y,site.narrowed);
    }
    DiagLog("WATER-BRIDGES sites=%zu tried=%d built=%d",sites.size(),attempts,built);
    return built;
}
