// Native WaterBridge01/02 are shallow ground crossings, independent of the
// wood/road bridge overlays. Install their two complete banks as one edit.
int RandomMapGenerator::PlaceWaterBridges(MapGenConnections::Snapshot& scene)
{
    using namespace MapGenConnections;
    constexpr int minimumSaving = 20;
    constexpr int shortestCrossing = 5;
    if (!cellSlots_ || waterBridgeIndex_ < 0 || !config_.connectivity) return 0;
    auto audit = Check(scene);
    if (audit.HardErrors()) return 0;
    auto occupied = OccupiedLandCells(scene);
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
        if (fits) for (int depth : {1, 2}) for (int lane : {0, 1})
            fits &= !MapGenConnections::BridgeViewBlocked(scene, at(lane, depth), datum);
        if (fits) sites.push_back({{x,y,waterBridgeIndex_+axis,datum,true},reclaimedOpen,narrowed,CoordHash(x,y,config_.mapRngSeed^0xF04Du)});
    }
    std::stable_sort(sites.begin(),sites.end(),[](const Site& a,const Site& b) {
        return std::tie(a.reclaimedOpen,a.narrowed,a.rank) < std::tie(b.reclaimedOpen,b.narrowed,b.rank);
    });
    if (sites.empty()) return 0;

    // The TMP below a deck can be water. Use the existing deck surface
    // in both route searches while preserving its underlying terrain.
    std::map<XY, Cell> bridgeDecks;
    for (const auto& entry : scene.cells) {
        const auto& at = entry.first;
        const auto& cell = entry.second;
        if (cell.overlay >= 74 && cell.overlay <= 101) {
            bridgeDecks[at] = cell;
        } else if (MapGenWoodBridges::Overlay(cell.overlay)) {
            const bool alongX = cell.overlay == MapGenWoodBridges::OverlayX;
            for (int lane = -1; lane <= 1; ++lane) {
                const XY laneAt{at.first + (alongX ? 0 : lane), at.second + (alongX ? lane : 0)};
                const auto foot = scene.cells.find(laneAt);
                if (foot == scene.cells.end()) continue;
                auto deck = foot->second;
                deck.level += 4;
                deck.ramp = 0;
                bridgeDecks[laneAt] = deck;
            }
        }
    }
    int built = 0, attempts = 0, noBenefit = 0;
    std::set<XY> tried;
    // A late bridge can extend a beach into vegetation that was generated
    // for the old banks. Only ordinary trees can yield to the new beach.
    std::map<XY, bool> vegetation;
    for (const auto& object : terrainObjects_) {
        const bool tree = object.typeName && std::strncmp(object.typeName, "TREE", 4) == 0;
        const auto entry = vegetation.emplace(XY{object.coords.X, object.coords.Y}, tree);
        if (!entry.second) entry.first->second &= tree;
    }
    for (const auto& site : sites) {
        if (built >= quota || attempts >= 24) break;
        const auto& p = site.piece;
        if (std::any_of(existing.begin(),existing.end(),[&](XY at) {
            return std::abs(at.first-p.x)<40 && std::abs(at.second-p.y)<40;
        })) continue;
        if (std::any_of(tried.begin(),tried.end(),[&](XY at) {
            return std::abs(at.first-p.x)+std::abs(at.second-p.y)<3;
        })) continue;
        tried.emplace(p.x,p.y);
        const bool acrossY = p.tile == waterBridgeIndex_;
        const auto at = [&](int lane, int depth) {
            return XY{p.x + (acrossY ? lane : depth), p.y + (acrossY ? depth : lane)};
        };
        std::vector<XY> from, to;
        for (int lane = 0; lane < 2; ++lane) {
            for (int offset = 0; offset <= 2; ++offset) {
                const auto landing = at(lane, -1 - offset);
                if (dry(landing, p.datum) && !occupied.count(landing)) { from.push_back(landing); break; }
            }
            for (int offset = 0; offset <= 2; ++offset) {
                const auto landing = at(lane, 4 + offset);
                if (dry(landing, p.datum) && !occupied.count(landing)) { to.push_back(landing); break; }
            }
        }
        const int nearby = LandTravelDistance(scene, from, to, occupied,
            shortestCrossing + minimumSaving - 1, bridgeDecks);
        if (nearby != -1) {
            ++noBenefit;
            DiagLog("WATER-BRIDGE skipped at=%d,%d before=%d shortest-crossing=%d minimum-saving=%d",
                    p.x, p.y, nearby, shortestCrossing, minimumSaving);
            continue;
        }
        ++attempts;
        std::set<XY> footprint;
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
        // Each flank has room for a short straight mate and an offset back
        // to the original bank. Give a narrowed crossing that taper up front.
        const int taper = site.narrowed ? 5 : 3;
        std::set<XY> fringe;
        for (int lane = -taper; lane < 2 + taper; ++lane)
            for (int depth = -2; depth <= 5; ++depth)
                fringe.insert(at(lane, depth));
        Snapshot trial;
        if (!StageReplacement(scene,removed,{p},trial)) continue;
        Audit proof;
        ShoreJoinOptions join;
        join.mode = ShoreJoinMode::NarrowBank;
        join.clearRadius = taper;
        join.keepDryBank = true;
        ShoreFitWork shoreWork;
        join.work = s_bDiagLogEnabled ? &shoreWork : nullptr;
        join.finalAudit = &proof;
        if (!JoinCoast(scene, trial, p.datum, site.rank, fringe, join) || proof.HardErrors()) {
            DiagLog("WATER-BRIDGE shore rejected at=%d,%d no-pair=%u exhausted=%u hard=%d",
                p.x, p.y, shoreWork.noPair, shoreWork.exhausted, proof.HardErrors());
            continue;
        }

        // Prove the green apron before committing the bridge. Recheck travel
        // with its cleared trees, including the bypass with the deck blocked.
        std::set<XY> displacedTrees;
        bool beachFits = true;
        for (const auto& issue : proof.issues) {
            if (issue.code != "beach_missing") continue;
            const XY shore{issue.x, issue.y};
            auto& cell = trial.cells.at(shore);
            const auto plant = vegetation.find(shore);
            const bool tree = plant != vegetation.end() && plant->second;
            const auto* live = GetCellAt(shore.first, shore.second);
            if (greenTileIndex_ < 0 || !live || cell.overlay >= 0
                || (live->AltFlags & AltCellFlags_ContainsBuilding)
                || IsStartClearArea(shore.first, shore.second) || protectedLandRouteCells_.count(shore)
                || IsHighWoodBridgeClearance(shore.first, shore.second) || IsWoodBridgeLanding(shore.first, shore.second)
                || (occupied.count(shore) && !tree) || (cell.locked && !tree)) {
                beachFits = false;
                break;
            }
            if (tree) {
                displacedTrees.insert(shore);
                cell.locked = false;
            }
            cell.tile = greenTileIndex_;
            cell.sub = 0;
            cell.sand = true;
        }
        if (!beachFits) continue;
        auto finishedOccupied = occupied;
        for (const auto& tree : displacedTrees) finishedOccupied.erase(tree);
        const int after = LandTravelDistance(trial, from, to, finishedOccupied, -1, bridgeDecks);
        if (after < 0) continue;
        // When the approach adds steps, check only the extra distance that
        // could still make the bridge fall below the saving threshold.
        const int insufficient = after > shortestCrossing
            ? LandTravelDistance(scene, from, to, occupied, after + minimumSaving - 1, bridgeDecks) : -1;
        if (insufficient != -1) {
            ++noBenefit;
            DiagLog("WATER-BRIDGE skipped at=%d,%d before=%d after=%d minimum-saving=%d",
                    p.x, p.y, insufficient, after, minimumSaving);
            continue;
        }
        // Joining the new shore ends may expose walkable beach beside the
        // span. Measure that layout again with only the crossing blocked,
        // leaving its finished approaches in place for the comparison.
        auto withoutCrossing = finishedOccupied;
        for (int depth : {1, 2}) for (int lane : {0, 1})
            withoutCrossing.insert(at(lane, depth));
        const int bypass = LandTravelDistance(trial, from, to, withoutCrossing,
            after + minimumSaving - 1, bridgeDecks);
        if (bypass != -1) {
            ++noBenefit;
            DiagLog("WATER-BRIDGE skipped at=%d,%d finished-detour=%d crossing=%d minimum-saving=%d",
                    p.x, p.y, bypass, after, minimumSaving);
            continue;
        }
        if (!WaterLandformsIntact(trial) || !PreservesLandAccess(scene,trial)) continue;
        proof.issues.erase(std::remove_if(proof.issues.begin(), proof.issues.end(),
            [](const Issue& issue) { return issue.code == "beach_missing"; }), proof.issues.end());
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
        if (s_bDiagLogEnabled) {
            const int before = LandTravelDistance(scene, from, to, occupied, -1, bridgeDecks);
            DiagLog("WATER-BRIDGE travel before=%d after=%d saved=%d new-route=%d",
                    before, after, before >= 0 ? before - after : 0, before == -1);
        }
        if (!displacedTrees.empty()) {
            terrainObjects_.erase(std::remove_if(terrainObjects_.begin(), terrainObjects_.end(),
                [&](const MapTerrainObject& object) {
                    return displacedTrees.count({object.coords.X, object.coords.Y}) != 0;
                }), terrainObjects_.end());
            for (const auto& tree : displacedTrees) vegetation.erase(tree);
            DiagLog("WATER-BRIDGE cleared new beach trees=%zu", displacedTrees.size());
        }
        occupied = std::move(finishedOccupied);
        scene=std::move(trial);audit=std::move(proof);existing.emplace_back(p.x,p.y);++built;
        placedBridges_.push_back({static_cast<int16_t>(p.x+1),static_cast<int16_t>(p.y+1)});
        connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        DiagLog("WATER-BRIDGE tile=%d at=%d,%d narrowed=%d",p.tile,p.x,p.y,site.narrowed);
    }
    DiagLog("WATER-BRIDGES sites=%zu tried=%d built=%d below-benefit=%d",sites.size(),attempts,built,noBenefit);
    return built;
}
