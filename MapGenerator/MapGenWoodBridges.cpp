#include "pch.h"
#include "MapGen.h"
#include "MapGenWoodBridges.h"
#include <algorithm>
#include <map>
#include <random>
#include <set>
#include <tuple>

namespace
{
    bool StraightenWetBridgeShoulder(MapGenConnections::Snapshot& scene, MapGenConnections::Audit& audit,
        const MapGenConnections::Placement& head, const MapGenWoodBridges::Head& facing, int wetBase, int waterTile)
    {
        using namespace MapGenConnections;
        if (wetBase < 0 || (facing.slot != 2 && facing.slot != 5)) return false;
        const XY origin{head.x - 2 * facing.dy, head.y - 2 * facing.dx};
        const XY shoulder{head.x - facing.dy, head.y - facing.dx};
        const auto prior = scene.cells.find(origin);
        const auto upper = scene.cells.find(shoulder);
        if (prior == scene.cells.end() || upper == scene.cells.end() || prior->second.sub != 0
            || upper->second.ramp || upper->second.overlay >= 0 || upper->second.waterfallPlane
            || scene.shapes.count(upper->second.tile) || scene.roadShapes.count(upper->second.tile)) return false;
        const int slot = prior->second.tile - wetBase + 1;
        const int diagonal = facing.dy ? 3 : 19;
        if (slot < diagonal || slot > diagonal + 1) return false;

        // When the head takes the higher line, the preceding diagonal ends
        // one cell too far into the river. Two single wet straights move its
        // high face back, using the abandoned low foot as ordinary water.
        const int straight = wetBase + (facing.dy ? 7 : 17);
        const Placement old{origin.first, origin.second, prior->second.tile, head.datum, true};
        Snapshot fitted;
        if (!StageReplacement(scene, {old}, {{origin.first, origin.second, straight, head.datum, true},
                {shoulder.first, shoulder.second, straight, head.datum, true}}, fitted)) return false;
        const XY toe{shoulder.first + 2 * facing.dx, shoulder.second + 2 * facing.dy};
        const auto formerFoot = fitted.cells.find(toe);
        if (formerFoot == fitted.cells.end() || formerFoot->second.tile != 0
            || formerFoot->second.level != head.datum || formerFoot->second.waterfallPlane) return false;
        formerFoot->second.tile = waterTile;
        auto proof = Check(fitted);
        if (proof.HardErrors() >= audit.HardErrors() || !PreservesHardConstraints(scene, fitted, audit, proof)) return false;
        scene = std::move(fitted);
        audit = std::move(proof);
        return true;
    }

    // A wet head can start two rows behind the preceding straight wet
    // wall. Use the native diagonal and inside corner to bring the wall
    // back to the head, then return its unused low footprint to the river.
    bool RefitWetBridgeShoulder(MapGenConnections::Snapshot& scene, MapGenConnections::Audit& audit,
        const MapGenConnections::Placement& head, const MapGenWoodBridges::Head& facing, int cliffBase, int wetBase, int waterTile)
    {
        using namespace MapGenConnections;
        if (facing.slot != 2 && facing.slot != 5) return false;
        const auto at = [&](int lane, int depth) -> XY {
            return {head.x + (facing.dy ? lane : depth), head.y + (facing.dy ? depth : lane)};
        };
        const auto origin = at(-2, 2);
        const auto old = scene.cells.find(origin);
        if (old == scene.cells.end() || old->second.sub != 0 || old->second.level != head.datum + 4) return false;
        const int slot = old->second.tile - wetBase + 1;
        const int straight = facing.dy ? 5 : 15;
        if (slot < straight || slot > straight + 2) return false;
        const auto turn = at(-2, 1);
        const auto corner = at(-1, 0);
        const auto wetFoot = at(-1, 1);
        const auto toe = scene.cells.find(wetFoot);
        if (toe == scene.cells.end() || toe->second.locked || toe->second.overlay >= 0
            || toe->second.ramp || toe->second.waterfallPlane || toe->second.level != head.datum + 4
            || scene.shapes.count(toe->second.tile)) return false;
        const Placement prior{origin.first, origin.second, old->second.tile, head.datum, true};
        const auto& oldFrames = scene.shapes.at(prior.tile).frames;
        for (const auto& frame : oldFrames) {
            const auto cell = scene.cells.find({prior.x + frame.x, prior.y + frame.y});
            if (cell == scene.cells.end() || cell->second.waterfallPlane) return false;
        }
        auto draft = scene;
        draft.cells.at(wetFoot).level = head.datum;
        Snapshot fitted;
        if (!StageReplacement(draft, {prior}, {{turn.first, turn.second, wetBase + 8, head.datum, true},
                {corner.first, corner.second, cliffBase + 33, head.datum, true}}, fitted)) return false;
        for (const auto& frame : oldFrames) {
            auto& cell = fitted.cells.at({prior.x + frame.x, prior.y + frame.y});
            if (fitted.shapes.count(cell.tile)) continue;
            cell.tile = waterTile;
            cell.level = head.datum;
        }
        auto closed = Check(fitted);
        if (closed.HardErrors()) return false;
        scene = std::move(fitted);
        audit = std::move(closed);
        return true;
    }

    bool RefitDryBridgeShoulder(MapGenConnections::Snapshot& scene, MapGenConnections::Audit& audit,
        const MapGenConnections::Placement& head, const MapGenWoodBridges::Head& facing, int cliffBase,
        const std::vector<MapGenConnections::Placement>& removed)
    {
        using namespace MapGenConnections;
        if (cliffBase < 0 || (facing.slot != 3 && facing.slot != 6)) return false;
        const XY corner{head.x + (facing.dx ? 1 : -1), head.y + (facing.dy ? 1 : -1)};
        if (std::none_of(removed.begin(), removed.end(), [&](const Placement& old) {
            return XY{old.x, old.y} == corner && old.tile == cliffBase + 27 && old.datum == head.datum;
        })) return false;
        const XY tail{corner.first - facing.dx, corner.second - facing.dy};
        const auto pocket = scene.cells.find(corner);
        const auto leftover = scene.cells.find(tail);
        if (pocket == scene.cells.end() || leftover == scene.cells.end() || pocket->second.locked
            || pocket->second.overlay >= 0 || pocket->second.ramp || pocket->second.waterfallPlane
            || pocket->second.level != head.datum || leftover->second.level != head.datum + 4) return false;
        const auto water = scene.shapes.find(pocket->second.tile);
        if (water != scene.shapes.end() && (water->second.kind != Kind::Water || water->second.frames.size() != 1
            || water->second.slot == 7 || water->second.slot == 8 || water->second.slot == 14)) return false;

        // C28's two high tabs are replaced by the bridge. C29 turns at
        // the empty corner of the old image and C26/C38 carries its other
        // port to the remaining upper-bank contour one cell inland.
        auto draft = scene;
        auto& cornerCell = draft.cells.at(corner);
        cornerCell.tile = 0;
        cornerCell.sub = 0;
        cornerCell.level = head.datum + 4;
        Snapshot fitted;
        if (!StageReplacement(draft, {}, {{corner.first, corner.second, cliffBase + 28, head.datum, true},
                {tail.first, tail.second, cliffBase + (facing.dx ? 25 : 37), head.datum, true}}, fitted)) return false;
        auto proof = Check(fitted);
        if (proof.HardErrors() >= audit.HardErrors() || !PreservesHardConstraints(scene, fitted, audit, proof)) return false;
        scene = std::move(fitted);
        audit = std::move(proof);
        return true;
    }
}

bool RandomMapGenerator::BridgeViewBlocked(int x, int y, int level) const
{
    return MapGenConnections::BridgeViewBlocked({x, y}, level, [&](MapGenConnections::XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell ? cell->Level : -1;
    });
}

bool RandomMapGenerator::BridgeSpanVisible(int x, int y, int dx, int dy, int length, int level) const
{
    for (int offset = 0; offset < length; ++offset)
        for (int lane = 0; lane < 3; ++lane)
            if (BridgeViewBlocked(x + dx * offset + dy * lane, y + dy * offset + dx * lane, level)) return false;
    return true;
}

int RandomMapGenerator::PlaceBridgeRepairHuts(const std::array<MapGenConnections::BridgeRepairEnd, 2>& ends,
    const std::set<MapGenConnections::XY>& reserved)
{
    using namespace MapGenConnections;
    const auto scene = CaptureTerrainConnections();
    const auto occupied = BridgeRepairObstacles(scene);
    const auto& firstEnd = ends[0];
    const auto& secondEnd = ends[1];
    std::mt19937 random(CoordHash(firstEnd.center.first, firstEnd.center.second,
        CoordHash(secondEnd.center.first, secondEnd.center.second, config_.mapRngSeed ^ 0xCAB417u)));
    std::array<std::vector<std::vector<XY>>, 2> paths;
    for (size_t i = 0; i < ends.size(); ++i) {
        std::vector<XY> sites;
        for (const auto at : BridgeRepairHutSites(ends[i])) {
            const CellStruct coords{static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)};
            if (occupied.count(at) || reserved.count(at) || protectedLandRouteCells_.count(at)
                || !BridgeRepairHutGround(scene, at)
                || MapGenConnections::BridgeViewBlocked(scene, at, scene.cells.at(at).level)
                || IsStartClearArea(at.first, at.second) || !IsWithinUsableArea(coords, true)) continue;
            sites.push_back(at);
        }
        paths[i] = BridgeRepairHutPaths(scene, ends[i], sites, occupied);
        std::shuffle(paths[i].begin(), paths[i].end(), random);
    }
    const auto place = [&](size_t end, const std::vector<XY>& route) {
        const auto hut = route.front();
        CreateNeutralBridgeRepairHut({static_cast<int16_t>(hut.first), static_cast<int16_t>(hut.second)});
        // Later roads, relief and vegetation can still fill the open shoulders.
        // Reserve the wheel approach itself along with the structure it serves.
        protectedLandRouteCells_.insert(route.begin() + 1, route.end() - 1);
        DiagLog("BRIDGE-HUT end=%d,%d hut=%d,%d path=%zu", ends[end].center.first,
            ends[end].center.second, hut.first, hut.second, route.size() - 1);
    };

    // Reflection is across the perpendicular bisector of the deck. Central
    // symmetry also flips the shoulder. Within each tier all pairs compete
    // equally, including positions reached by a longer wheel approach.
    std::array<std::vector<std::pair<size_t, size_t>>, 3> pairs;
    const bool alongX = firstEnd.center.first != secondEnd.center.first;
    for (size_t i = 0; i < paths[0].size(); ++i)
        for (size_t j = 0; j < paths[1].size(); ++j) {
            const XY a = paths[0][i].front(), b = paths[1][j].front();
            const int ax = a.first - firstEnd.center.first, ay = a.second - firstEnd.center.second;
            const int bx = b.first - secondEnd.center.first, by = b.second - secondEnd.center.second;
            const bool central = ax == -bx && ay == -by;
            const bool mirrored = alongX ? ax == -bx && ay == by : ax == bx && ay == -by;
            pairs[central ? 0 : mirrored ? 1 : 2].emplace_back(i, j);
        }
    const auto withoutOtherHut = [&](size_t end, const std::vector<XY>& route, XY other) {
        if (std::find(route.begin(), route.end(), other) == route.end()) return route;
        auto blocked = occupied;
        blocked.insert(other);
        return BridgeRepairHutPath(scene, ends[end], route.front(), blocked);
    };
    for (auto& tier : pairs) {
        std::shuffle(tier.begin(), tier.end(), random);
        for (const auto& pair : tier) {
            const auto& a = paths[0][pair.first];
            const auto& b = paths[1][pair.second];
            const auto first = withoutOtherHut(0, a, b.front());
            if (first.empty()) continue;
            const auto second = withoutOtherHut(1, b, a.front());
            if (second.empty()) continue;
            place(0, first);
            place(1, second);
            return 2;
        }
    }
    if (paths[0].empty() && paths[1].empty()) return 0;
    const size_t end = paths[0].empty() ? 1 : paths[1].empty() ? 0 : random() % 2;
    place(end, paths[end].front());
    return 1;
}

void RandomMapGenerator::CompleteBridgeRepairHuts(const std::set<MapGenConnections::XY>& reserved)
{
    using namespace MapGenConnections;
    if (placedBridges_.empty()) return;
    const auto spans = BridgeRepairSpans(CaptureTerrainConnections());
    // Relief and texture can change which shoulders are accessible. Replace
    // the provisional pair together so either end can use a new symmetric site.
    for (const auto& ends : spans) {
        const auto firstSites = BridgeRepairHutSites(ends[0]);
        const auto secondSites = BridgeRepairHutSites(ends[1]);
        structures_.erase(std::remove_if(structures_.begin(), structures_.end(), [&](const MapStructure& structure) {
            if (structure.purpose != MapStructurePurpose::BridgeRepair) return false;
            const XY at{structure.coords.X, structure.coords.Y};
            if (std::find(firstSites.begin(), firstSites.end(), at) == firstSites.end()
                && std::find(secondSites.begin(), secondSites.end(), at) == secondSites.end()) return false;
            GetCellAt(at.first, at.second)->AltFlags &= ~AltCellFlags_ContainsBuilding;
            return true;
        }), structures_.end());
        PlaceBridgeRepairHuts(ends, reserved);
    }
}

bool RandomMapGenerator::IsHighWoodBridgeClearance(int x,int y) const
{
    for(int p=-1;p<=1;++p) {
        const auto* a=GetCellAt(x,y+p);const auto* b=GetCellAt(x+p,y);
        if((a && a->OverlayTypeIndex==MapGenWoodBridges::OverlayX)
            || (b && b->OverlayTypeIndex==MapGenWoodBridges::OverlayY))return true;
    }
    return false;
}

bool RandomMapGenerator::IsWoodBridgeLanding(int x, int y) const
{
    if (woodBridgeLandings_.empty() || x < 0 || y < 0 || x >= size_.workSide || y >= size_.workSide) return false;
    return woodBridgeLandings_[x + size_.workSide * y] != 0;
}

void RandomMapGenerator::ProtectWoodBridgeLandings()
{
    if (!workCells_ || !cellSlots_ || woodBridgeSetIndex_ < 0 || placedBridges_.empty()) return;
    woodBridgeLandings_.assign(static_cast<size_t>(size_.workSide) * size_.workSide, 0);
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* c = it.Next()) {
        const int slot = c->IsoTileTypeIndex - woodBridgeSetIndex_ + 1;
        if (c->Height || slot < 1 || slot > 6) continue;
        for (const auto& head : MapGenWoodBridges::Heads) if (head.slot == slot) {
            for (int lane = -1; lane <= 1; ++lane) {
                const int x = (c->MapCoords & 0xffff) + head.entryX + head.dy * lane;
                const int y = (static_cast<uint32_t>(c->MapCoords) >> 16) + head.entryY + head.dx * lane;
                if (!GetCellAt(x, y)) continue;
                woodBridgeLandings_[x + size_.workSide * y] = 1;
                WorkAt(x, y).Byte(69) = 1;
            }
        }
    }
}

int RandomMapGenerator::BridgeWalkLevel(const MapCell* cell) const
{
    return cell->Level+(IsHighWoodBridgeClearance(cell->MapCoords&0xffff,static_cast<uint32_t>(cell->MapCoords)>>16)?4:0);
}

bool RandomMapGenerator::PlanWaterWoodBridgeBanks(bool withRoads)
{
    using namespace MapGenConnections;using namespace MapGenWoodBridges;
    static thread_local bool planning=false;
    char disabled[16]={};GetEnvironmentVariableA("RMG_NOBRIDGE",disabled,sizeof(disabled));
    if(planning || !withRoads || !workCells_ || config_.connectivity<=0 || !globalOptions_.cliffDensity
        || waterCliffsIndex_<0 || woodBridgeSetIndex_<0 || baseLevel_+4>kMaxTerrainLevel || (disabled[0] && disabled[0]!='0'))return false;
    const int bridgeLimit=(std::max)(1,(size_.mapWidth*size_.mapHeight*config_.connectivity+249999)/250000);
    if(placedBridges_.size()>=static_cast<size_t>(bridgeLimit))return false;
    char profileFlag[16]={};GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profileFlag,sizeof(profileFlag));
    struct Profile {
        bool enabled;ULONGLONG started=GetTickCount64(),scanFinished=0,banks=0,detours=0;
        int offered=0,attempts=0;
        ~Profile() {
            if(enabled)std::printf("WOOD-BANK-PROFILE scan-ms=%llu banks-ms=%llu detour-ms=%llu total-ms=%llu candidates=%d attempts=%d\n",
                (scanFinished?scanFinished:GetTickCount64())-started,banks,detours,GetTickCount64()-started,offered,attempts);
        }
    } profile{profileFlag[0] && profileFlag[0]!='0'};
    const auto source=CaptureTerrainConnections();
    const auto wet=[&](const Snapshot& scene,const Cell& c) {
        const auto shape=scene.shapes.find(c.tile);if(shape==scene.shapes.end())return false;
        if(shape->second.kind==Kind::Water)return true;
        const Frame* frame=nullptr;for(const auto& f:shape->second.frames)if(f.sub==c.sub){frame=&f;break;}
        return frame && ((shape->second.kind==Kind::Shore && (frame->terrain==9 || frame->terrain==10))
            || (shape->second.kind==Kind::WaterCliff && frame->z==0)
            || (shape->second.kind==Kind::WoodBridge && ((shape->second.slot==2 && frame->x>0) || (shape->second.slot==5 && frame->y>0))));
    };
    const auto waterLevel=[](const Snapshot& scene,const Cell& c) {
        const auto shape=scene.shapes.find(c.tile);
        if(shape!=scene.shapes.end() && shape->second.kind==Kind::WoodBridge)
            for(const auto& frame:shape->second.frames)if(frame.sub==c.sub)return c.level-frame.z;
        return c.level;
    };
    const auto preservesChannel=[&](const Snapshot& after,int& addedShore) {
        addedShore=0;
        for(const auto& entry:source.cells) {
            const auto& c=after.cells.at(entry.first);
            if(wet(source,entry.second)) {
                if(!wet(after,c) || waterLevel(after,c)!=waterLevel(source,entry.second))return false;
            } else if(wet(after,c)) {
                const auto shape=source.shapes.find(entry.second.tile);
                if(shape==source.shapes.end() || shape->second.kind!=Kind::Shore || ++addedShore>16)return false;
            }
        }
        return true;
    };
    const auto dry=[&](int x,int y) {
        const auto cell=source.cells.find({x,y});if(cell==source.cells.end())return false;
        const auto& c=cell->second;
        if(c.locked || c.ramp || c.level!=baseLevel_ || IsStartClearArea(x,y))return false;
        const auto shape=source.shapes.find(c.tile);
        if(shape==source.shapes.end())return true;
        if(shape->second.kind!=Kind::Shore)return false;
        for(const auto& f:shape->second.frames)if(f.sub==c.sub)return f.terrain==14;
        return false;
    };
    const auto plain=[&](int x,int y) {
        const auto c=source.cells.find({x,y});return c!=source.cells.end() && dry(x,y) && !source.shapes.count(c->second.tile);
    };
    struct Opportunity {Placement first,last;int direction,length,water,rank;};std::vector<Opportunity> opportunities;
    std::set<std::tuple<int,int,int,bool>> offered;
    for(int direction:{0,2}) {
        const auto& h=Heads[direction];const auto& farDirection=Heads[direction+1];
        for(const auto& entry:source.cells) {
            const int x=entry.first.first,y=entry.first.second;
            if(((h.dx?y:x)&1) || !dry(x+h.entryX,y+h.entryY))continue;
            const auto toe=source.cells.find({x+(h.dx?1:2),y+(h.dy?1:2)});
            const bool wetFront=toe!=source.cells.end() && wet(source,toe->second);
            bool bank=true;
            if(wetFront) {
                const auto precursor=source.shapes.find(waterCliffsIndex_+(h.dx?17:7));
                if(precursor==source.shapes.end())continue;
                for(int u=0;u<5 && bank;++u)for(const auto& f:precursor->second.frames) {
                    const int px=x+(h.dy?u:0)+f.x,py=y+(h.dx?u:0)+f.y;
                    const auto cell=source.cells.find({px,py});
                    if(cell==source.cells.end() || cell->second.locked || cell->second.ramp || cell->second.level!=baseLevel_
                        || IsStartClearArea(px,py) || (f.z==0?!wet(source,cell->second):!dry(px,py))){bank=false;break;}
                }
            }
            // A wet native front sits directly on the shore. Requiring the
            // forward clearance to be ordinary land makes that case impossible.
            // The ramp and the complete three-lane upper approach stay dry.
            if(!wetFront)for(int out=1;out<=3 && bank;++out)for(int lane=-3;lane<=3;++lane)
                if(!plain(x+h.entryX+h.dx*out+h.dy*lane,y+h.entryY+h.dy*out+h.dx*lane)){bank=false;break;}
            for(int depth=0;depth<7 && bank;++depth)for(int lane=-2;lane<=2;++lane)
                if(!dry(x+h.entryX-h.dx*depth+h.dy*lane,y+h.entryY-h.dy*depth+h.dx*lane)){bank=false;break;}
            if(!bank)continue;
            // Candidate heads sit beside the actual shore. Do not search
            // arbitrary inland gaps or alter the river to fit a bridge.
            bool shore=false;for(int u=0;u<4;++u) {
                const auto c=source.cells.find({x+2+h.dx*u,y+2+h.dy*u});
                shore|=c!=source.cells.end() && wet(source,c->second);
            }
            if(!shore)continue;
            for(int length=wetFront ? 1 : 4;length<=MaxOverlayCells;++length) {
                const int bx=x+h.dx*(length+2),by=y+h.dy*(length+2);
                bool other=true;
                for(int out=1;out<=3 && other;++out)for(int lane=-3;lane<=3;++lane)
                    if(!plain(bx+farDirection.entryX+farDirection.dx*out+farDirection.dy*lane,by+farDirection.entryY+farDirection.dy*out+farDirection.dx*lane)){other=false;break;}
                for(int depth=0;depth<7 && other;++depth)for(int lane=-2;lane<=2;++lane)
                    if(!dry(bx+farDirection.entryX-farDirection.dx*depth+farDirection.dy*lane,by+farDirection.entryY-farDirection.dy*depth+farDirection.dx*lane)){other=false;break;}
                if(!other)continue;
                int water=0;bool clear=true;
                for(int u=0;u<length && clear;++u)for(int lane=-1;lane<=1;++lane) {
                    const XY at{x+2+h.dx*u+h.dy*lane,y+2+h.dy*u+h.dx*lane};const auto c=source.cells.find(at);
                    if(c==source.cells.end() || c->second.locked || c->second.ramp || c->second.level!=baseLevel_ || IsStartClearArea(at.first,at.second)){clear=false;break;}
                    const auto shape=source.shapes.find(c->second.tile);
                    if(shape!=source.shapes.end() && shape->second.kind!=Kind::Water && shape->second.kind!=Kind::Shore){clear=false;break;}
                    if(!lane && shape!=source.shapes.end() && shape->second.kind==Kind::Water)++water;
                }
                if(!clear || water < (wetFront ? 1 : 2))continue;
                if(!offered.emplace(x/5,y/5,direction,wetFront).second)break;
                const int salt=static_cast<int>(CoordHash(x,y,config_.mapRngSeed^0x8A6B21Du)%100);
                // Native wet fronts are available only on the positive
                // axis; the opposite shared back uses the ordinary art.
                const int tile=woodBridgeSetIndex_+h.slot-1+(wetFront?1:0);
                opportunities.push_back({{x,y,tile,baseLevel_,true},{bx,by,woodBridgeSetIndex_+farDirection.slot-1,baseLevel_,true},direction,length,water,length*100+salt-(wetFront?4000:0)});
                break;
            }
        }
    }
    std::sort(opportunities.begin(),opportunities.end(),[](const Opportunity& a,const Opportunity& b){return std::tie(a.rank,a.first.x,a.first.y)<std::tie(b.rank,b.first.x,b.first.y);});
    profile.scanFinished=GetTickCount64();profile.offered=static_cast<int>(opportunities.size());
    if(opportunities.empty())return false;
    planning=true;struct Exit {bool& value;~Exit(){value=false;}} exit{planning};
    struct Saved {MapCell* cell;MapCell value;WorkCell work;};std::vector<Saved> cells;
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(auto* c=it.Next())cells.push_back({c,*c,WorkAt(c->MapCoords&0xffff,static_cast<uint32_t>(c->MapCoords)>>16)});
    const auto decoration=decorativeTerrain_;const auto objects=terrainObjects_;const auto structures=structures_;
    const auto bridges=placedBridges_;const auto ramps=placedRamps_;const auto transactions=rampTransactions_;const auto priorCliffs=beforeCliffs_;
    const auto priorCliffDecor=beforeCliffDecor_;const auto stamps=cliffStamps_;const auto ground=cliffGroundLevels_;const auto exits=plannedCliffExits_;
    const auto random=rng_;const bool priorRoads=dirtRoadsCreated_;const int plannedExits=plannedRiverbankExits_,placedExits=placedRiverbankExits_;
    const auto restore=[&]() {
        for(const auto& old:cells){*old.cell=old.value;WorkAt(old.value.MapCoords&0xffff,static_cast<uint32_t>(old.value.MapCoords)>>16)=old.work;}
        decorativeTerrain_=decoration;terrainObjects_=objects;structures_=structures;placedBridges_=bridges;placedRamps_=ramps;
        rampTransactions_=transactions;beforeCliffs_=priorCliffs;beforeCliffDecor_=priorCliffDecor;cliffStamps_=stamps;cliffGroundLevels_=ground;
        plannedCliffExits_=exits;plannedRiverbankExits_=plannedExits;placedRiverbankExits_=placedExits;rng_=random;dirtRoadsCreated_=priorRoads;
        connectionRefineValid_[0]=connectionRefineValid_[1]=false;
    };
    int attempts=0,wetAttempts=0,examined=0;
    for(const auto& opportunity:opportunities) {
        const bool wetHead=opportunity.first.tile==woodBridgeSetIndex_+1 || opportunity.first.tile==woodBridgeSetIndex_+4;
        if(wetHead && wetAttempts>=3)continue;
        if(++examined>16)break;
        const auto& h=Heads[opportunity.direction];const int crossing=opportunity.length+5;
        const auto detourStarted=GetTickCount64();
        const int detour=BridgeLandDistance(opportunity.first.x+h.entryX-h.dy,opportunity.first.y+h.entryY-h.dx,h.dx,h.dy,crossing);
        profile.detours+=GetTickCount64()-detourStarted;
        if(!SavesTravel(detour,crossing))continue;
        if(attempts>=4)break;++attempts;wetAttempts+=wetHead;
        profile.attempts=attempts;const auto bankStarted=GetTickCount64();
        const bool first=BuildCoastalCliffs(1,-1,-1,48,nullptr,&opportunity.first)>0;
        const bool last=first && BuildCoastalCliffs(1,-1,-1,48,nullptr,&opportunity.last)>0;
        profile.banks+=GetTickCount64()-bankStarted;
        DiagLog("WOOD-BRIDGE-BANK-TRY (%d,%d)-(%d,%d) first=%d last=%d wet=%d",opportunity.first.x,opportunity.first.y,opportunity.last.x,opportunity.last.y,first?1:0,last?1:0,opportunity.first.tile==woodBridgeSetIndex_+1 || opportunity.first.tile==woodBridgeSetIndex_+4);
        if(first && last) {
            const auto banks=CaptureTerrainConnections();int extraWetShore=0;
            if(preservesChannel(banks,extraWetShore)) {
                PlaceHighWoodBridges(withRoads);
                const int cx=opportunity.first.x+2+h.dx*opportunity.length/2,cy=opportunity.first.y+2+h.dy*opportunity.length/2;
                bool usedBanks=false;
                for(size_t id=bridges.size();id<placedBridges_.size();++id) {
                    const auto at=placedBridges_[id];const auto* deck=GetCellAt(at.X,at.Y);
                    if(!deck || deck->OverlayTypeIndex!=(h.dx?OverlayX:OverlayY) || std::abs(at.X-cx)>3 || std::abs(at.Y-cy)>3)continue;
                    int sx=at.X,sy=at.Y,ex=at.X,ey=at.Y;
                    while(const auto* p=GetCellAt(sx-h.dx,sy-h.dy)){if(p->OverlayTypeIndex!=deck->OverlayTypeIndex)break;sx-=h.dx;sy-=h.dy;}
                    while(const auto* p=GetCellAt(ex+h.dx,ey+h.dy)){if(p->OverlayTypeIndex!=deck->OverlayTypeIndex)break;ex+=h.dx;ey+=h.dy;}
                    const XY a{sx-3*h.dx,sy-3*h.dy},b{ex+3*h.dx,ey+3*h.dy};
                    const auto oldA=source.cells.find(a),oldB=source.cells.find(b);const auto* newA=GetCellAt(a.first,a.second);const auto* newB=GetCellAt(b.first,b.second);
                    usedBanks|=oldA!=source.cells.end() && oldB!=source.cells.end() && newA && newB
                        && oldA->second.level==baseLevel_ && oldB->second.level==baseLevel_
                        && newA->Level==baseLevel_+4 && newB->Level==baseLevel_+4;
                }
                const auto final=CaptureTerrainConnections();
                if(usedBanks && preservesChannel(final,extraWetShore) && !Check(final).HardErrors()) {
                    DiagLog("WOOD-BRIDGE-BANKS opportunities=%zu attempts=%d water=%d span=%d wet-head=%d extra-wet-shore=%d",opportunities.size(),attempts,opportunity.water,opportunity.length,wetHead,extraWetShore);
                    return true;
                }
            }
        }
        restore();
    }
    DiagLog("WOOD-BRIDGE-BANKS opportunities=%zu attempts=%d built=0",opportunities.size(),attempts);
    return false;
}

void RandomMapGenerator::PlaceHighWoodBridges(bool withRoads, bool planBanks)
{
    using namespace MapGenConnections;
    using namespace MapGenWoodBridges;
    char disabled[16]={};GetEnvironmentVariableA("RMG_NOBRIDGE",disabled,sizeof(disabled));
    if(!cellSlots_ || config_.connectivity==0 || woodBridgeSetIndex_<0 || (disabled[0] && disabled[0]!='0'))return;
    const int density=config_.connectivity;
    const int bridgeLimit=(std::max)(1,(size_.mapWidth*size_.mapHeight*density+249999)/250000);
    if(placedBridges_.size()>=static_cast<size_t>(bridgeLimit))return;
    withRoads=withRoads && config_.roadDensity>0;
    auto scene=CaptureTerrainConnections();const auto original=Check(scene);
    if(original.HardErrors())return;
    struct Site {Placement head;int direction;std::vector<Placement> removed,shoulders;};std::vector<Site> sites;
    std::map<XY,int> owners;
    for(size_t id=0;id<original.pieces.size();++id) {
        const auto& p=original.pieces[id];for(const auto& f:scene.shapes.at(p.tile).frames)owners[{p.x+f.x,p.y+f.y}]=static_cast<int>(id);
    }
    std::set<std::tuple<int,int,int,int>> offered;
    for(int direction=0;direction<static_cast<int>(std::size(Heads));++direction) {
        const auto& h=Heads[direction];const auto shape=scene.shapes.find(woodBridgeSetIndex_+h.slot-1);
        if(shape==scene.shapes.end() || shape->second.frames.empty())continue;
        for(const auto& cliff:original.pieces) {
            const auto& art=scene.shapes.at(cliff.tile);
            if(!cliff.complete || (art.kind!=Kind::Cliff && !(art.kind==Kind::WaterCliff && art.slot<=22)))continue;
            for(const auto& port:art.ports)for(const auto& input:shape->second.ports) {
                if(port.dir!=input.dir || port.side!=input.side || !CompatibleCliffPorts(art,port,shape->second,input))continue;
                Placement head{cliff.x+port.x-input.x,cliff.y+port.y-input.y,shape->first,cliff.datum,true};
                if(!offered.emplace(head.x,head.y,head.tile,head.datum).second)continue;
                std::set<XY> footprint;std::set<int> replaced;bool clear=true;
                for(const auto& f:shape->second.frames) {
                    const XY at{head.x+f.x,head.y+f.y};const auto c=scene.cells.find(at);
                    if(c==scene.cells.end() || c->second.locked || c->second.ramp || IsStartClearArea(at.first,at.second)){clear=false;break;}
                    footprint.insert(at);const auto owner=owners.find(at);
                    if(owner!=owners.end()) {
                        const auto& p=original.pieces[owner->second];
                        const auto& owned=scene.shapes.at(p.tile);
                        if(!p.complete || p.datum!=head.datum){clear=false;break;}
                        if(owned.kind==Kind::Cliff || (owned.kind==Kind::WaterCliff && owned.slot<=22))replaced.insert(owner->second);
                        else if(owned.kind!=Kind::Water || owned.slot==7 || owned.slot==8 || owned.slot==14){clear=false;break;}
                    }
                }
                if(!clear || replaced.empty())continue;
                bool wetFace=false,dryFace=false;
                for(int id:replaced) {
                    const auto& old=scene.shapes.at(original.pieces[id].tile);
                    wetFace|=old.kind==Kind::WaterCliff;
                    dryFace|=old.kind==Kind::Cliff && old.slot<=22;
                }
                const bool wetHead = h.slot == 2 || h.slot == 5;
                if(wetHead && (!wetFace || dryFace))continue;
                if((h.slot==1 || h.slot==4) && (wetFace || !dryFace))continue;
                std::vector<Placement> removed,shoulders;
                for(int id:replaced) {
                    const auto& p=original.pieces[id];removed.push_back(p);
                    const auto& old=scene.shapes.at(p.tile);std::set<XY> wetShoulder;
                    // A five-cell head can leave half of a two-cell water
                    // straight. Rebuild that entire native unit, including
                    // its low wet foot, in the same placement transaction.
                    if(old.kind==Kind::WaterCliff && ((h.dx && old.slot>=15 && old.slot<=17)
                        || (h.dy && old.slot>=5 && old.slot<=7)))for(int u=0;u<2;++u) {
                        const int tile=waterCliffsIndex_+(h.dx?17:7);
                        Placement q{p.x+(h.dy?u:0),p.y+(h.dx?u:0),tile,p.datum,true};bool outside=true;
                        for(const auto& f:scene.shapes.at(tile).frames)outside&=footprint.count({q.x+f.x,q.y+f.y})==0;
                        if(!outside)continue;

                        // A wet jog inside the head can leave the trailing straight one cell
                        // farther into the water than the head's port. C40/W22 (C39/W02 for
                        // the other axis) reconnect it on the same upper plane and wet foot.
                        if (wetHead && shoreTileIndex_ >= 0
                            && q.x == head.x + (h.dx ? 1 : 5) && q.y == head.y + (h.dx ? 5 : 1)) {
                            const XY corner{q.x-h.dx, q.y-h.dy};
                            const int cornerTile = shoreTileIndex_ + (h.dx ? 39 : 38);
                            const int turnTile = waterCliffsIndex_ + (h.dx ? 21 : 1);
                            const auto cell = scene.cells.find(corner);
                            const auto& cornerFrames = scene.shapes.at(cornerTile).frames;
                            const auto& turnFrames = scene.shapes.at(turnTile).frames;
                            if (cell != scene.cells.end() && !cell->second.locked && !cell->second.ramp
                                && !cell->second.waterfallPlane && !scene.shapes.count(cell->second.tile)
                                && cell->second.level == p.datum + 4 && !IsStartClearArea(corner.first, corner.second)
                                && cornerFrames.size() == 1 && cornerFrames.front().x == 0 && cornerFrames.front().y == 0
                                && cornerFrames.front().z == 4 && !cornerFrames.front().ramp && !turnFrames.empty()
                                && std::all_of(turnFrames.begin(), turnFrames.end(), [&](const Frame& f) {
                                    return std::any_of(old.frames.begin(), old.frames.end(), [&](const Frame& previous) {
                                        return p.x + previous.x == q.x + f.x && p.y + previous.y == q.y + f.y
                                            && previous.z == f.z && previous.ramp == f.ramp && previous.terrain == f.terrain
                                            && !footprint.count({q.x + f.x, q.y + f.y});
                                    });
                                })) {
                                shoulders.push_back({corner.first, corner.second, cornerTile, p.datum, true});
                                q.tile = turnTile;
                            }
                        }
                        shoulders.push_back(q);
                        for(const auto& f:scene.shapes.at(q.tile).frames)wetShoulder.emplace(q.x+f.x,q.y+f.y);
                    }
                    // A five-cell head can bisect a two-cell native cliff.
                    // Remove the complete image and let the shared cliff
                    // transaction retile its one-cell outside shoulder.
                    for(const auto& f:scene.shapes.at(p.tile).frames) {
                        const XY at{p.x+f.x,p.y+f.y};if(footprint.count(at))continue;
                        if(old.kind==Kind::WaterCliff && !wetShoulder.count(at))clear=false;
                        bool adjacent=false;for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)adjacent|=footprint.count({at.first+xx,at.second+yy})!=0;
                        if(!adjacent || IsStartClearArea(at.first,at.second))clear=false;
                    }
                }
                // Both bridge approaches must reach the existing upper plane
                // through all three walkable lanes, with no new earth ramps.
                for(int lane=-1;lane<=1;++lane) {
                    const int x=head.x+h.entryX+h.dy*lane,y=head.y+h.entryY+h.dx*lane;
                    const auto*c=GetCellAt(x,y);
                    if(!c || c->Level!=head.datum+4 || c->SlopeIndex || c->OverlayTypeIndex>=0
                        || IsCliffFamilyTile(c) || IsWaterTile(c) || IsRampArtCell(c) || (c->AltFlags&AltCellFlags_ContainsBuilding))clear=false;
                }
                for(const auto& f:shape->second.frames) {
                    const XY at{head.x+f.x,head.y+f.y};if(owners.count(at))continue;
                    const auto c=scene.cells.find(at);
                    if(c==scene.cells.end() || scene.shapes.count(c->second.tile)
                        || (c->second.level!=head.datum+f.z && !(f.terrain==11 && c->second.level==head.datum)))clear=false;
                }
                if(clear)sites.push_back({head,direction,std::move(removed),std::move(shoulders)});
            }
        }
    }
    using Banks = std::pair<const PlateauWaterContact*, const PlateauWaterContact*>;
    std::vector<Banks> valleys;
    for (const auto& a : plateauWaterContacts_) for (const auto& b : plateauWaterContacts_) {
        if (a.river >= 0 && a.river == b.river && a.bank == 0 && b.bank == 1 && a.datum == b.datum)
            valleys.emplace_back(&a, &b);
    }
    std::map<const PlateauWaterContact*, std::set<XY>> bankFaces;
    for (const auto& valley : valleys) for (const auto* bank : {valley.first, valley.second}) {
        auto faces = bankFaces.emplace(bank, std::set<XY>{});
        if (!faces.second) continue;
        for (const auto& wall : bank->wall) for (const auto& frame : scene.shapes.at(wall.tile).frames)
            faces.first->second.emplace(wall.x + frame.x, wall.y + frame.y);
    }
    const auto touchesBank = [&](const Site& site, const PlateauWaterContact& bank) {
        const auto& faces = bankFaces.at(&bank);
        return std::any_of(site.removed.begin(), site.removed.end(), [&](const Placement& old) {
            return std::any_of(scene.shapes.at(old.tile).frames.begin(), scene.shapes.at(old.tile).frames.end(), [&](const Frame& frame) {
                return faces.count({old.x + frame.x, old.y + frame.y}) != 0;
            });
        });
    };
    struct Plan {int a,b,length,rank,water;Banks banks;};std::vector<Plan> plans;
    for(size_t a=0;a<sites.size();++a)if(Heads[sites[a].direction].dx+Heads[sites[a].direction].dy==1)
    for(size_t b=0;b<sites.size();++b) {
        const auto& first=sites[a];const auto& last=sites[b];const auto& h=Heads[first.direction];const auto& farHead=Heads[last.direction];
        if(farHead.dx!=-h.dx || farHead.dy!=-h.dy || first.head.datum!=last.head.datum)continue;
        const int vx=last.head.x-first.head.x,vy=last.head.y-first.head.y;
        const int length=vx*h.dx+vy*h.dy-2;
        const bool wetHead = h.slot == 2 || h.slot == 5;
        if(vx*h.dy!=vy*h.dx || length<(wetHead ? 1 : 3) || length>MaxOverlayCells)continue;
        bool flat=true;int water=0;
        for(int u=0;u<length && flat;++u)for(int lane=-1;lane<=1;++lane) {
            const int x=first.head.x+2+h.dx*u+h.dy*lane,y=first.head.y+2+h.dy*u+h.dx*lane;
            const auto*c=GetCellAt(x,y);if(!c || c->Level!=first.head.datum || c->SlopeIndex || c->OverlayTypeIndex>=0
                || (c->AltFlags&AltCellFlags_ContainsBuilding) || IsDirtRoadTile(c) || IsStartClearArea(x,y)){flat=false;break;}
            const auto shape=scene.shapes.find(c->IsoTileTypeIndex);
            const auto* frame = TileCellAttrAt(c->IsoTileTypeIndex, c->Height);
            const bool wetShore = shape != scene.shapes.end() && shape->second.kind == Kind::Shore
                && frame && (frame->terrainType == 9 || frame->terrainType == 10);
            if(!lane && (IsWaterTile(c) || wetShore))++water;
            // The first overlay may sit on the lower frame of the near head.
            if(shape!=scene.shapes.end() && shape->second.kind!=Kind::Water && shape->second.kind!=Kind::Shore && u>0){flat=false;break;}
        }
        if (!flat || (length < 3 && !water)) continue;
        Banks banks{};
        if (water) for (const auto& pair : valleys) {
            if (touchesBank(first, *pair.first) && touchesBank(last, *pair.second)) { banks = pair; break; }
            if (touchesBank(first, *pair.second) && touchesBank(last, *pair.first)) {
                banks = {pair.second, pair.first};
                break;
            }
        }
        const int rank = length * 100 - (water ? 4000 : 0)
            + static_cast<int>(CoordHash(first.head.x, last.head.y, config_.mapRngSeed ^ 0xB21D6Eu) % 100);
        plans.push_back({static_cast<int>(a), static_cast<int>(b), length, rank, water, banks});
    }
    std::sort(plans.begin(), plans.end(), [](const Plan& a, const Plan& b) {
        if (bool(a.banks.first) != bool(b.banks.first)) return a.banks.first != nullptr;
        return std::tie(a.rank, a.a, a.b) < std::tie(b.rank, b.a, b.b);
    });
    const int quota=bridgeLimit-static_cast<int>(placedBridges_.size());
    int built=0,stageRejected=0,auditRejected=0,roadsRejected=0,wetPlans=0;bool plannedBanks=false,wetBuilt=false;
    int viewRejected = 0, detourRejected = 0, hutsRejected = 0;
    for(const auto& plan:plans) {
        if(!plan.water && !plannedBanks) {
            plannedBanks=true;
            if(planBanks && !wetBuilt && PlanWaterWoodBridgeBanks(withRoads))return;
        }
        if(built>=quota)break;const auto& a=sites[plan.a];const auto& b=sites[plan.b];const auto& h=Heads[a.direction];
        const int cx=a.head.x+2+h.dx*plan.length/2,cy=a.head.y+2+h.dy*plan.length/2;
        const uint32_t rank=CoordHash(cx/8,cy/8,config_.mapRngSeed^0xA16B21Du);
        // Actual water crossings already compete for a scarce legal bank
        // pair. Connectivity controls their quota and spacing, without a
        // second random rejection of an otherwise useful crossing.
        if(!plan.water && rank%100>=static_cast<unsigned>(density))continue;
        bool spaced=true;for(const auto& prior:placedBridges_)if(std::abs(prior.X-cx)<30+100-density && std::abs(prior.Y-cy)<30+100-density)spaced=false;
        if(!spaced)continue;
        if (!BridgeSpanVisible(a.head.x + 2 - h.dy, a.head.y + 2 - h.dx, h.dx, h.dy, plan.length, a.head.datum + 4)) {
            ++viewRejected;
            continue;
        }
        // Compare upper-bank walking routes before adding this bridge. The
        // length includes both native heads and their outside approach cells.
        const int crossing=plan.length+5;
        const int detour=BridgeLandDistance(a.head.x+h.entryX-h.dy,a.head.y+h.entryY-h.dx,h.dx,h.dy,crossing);
        if(!SavesTravel(detour,crossing)) { ++detourRejected; continue; }
        auto removed=a.removed;removed.insert(removed.end(),b.removed.begin(),b.removed.end());Snapshot trial;
        std::vector<Placement> added{a.head,b.head};added.insert(added.end(),a.shoulders.begin(),a.shoulders.end());added.insert(added.end(),b.shoulders.begin(),b.shoulders.end());
        if(!StageReplacement(scene,removed,added,trial)){++stageRejected;continue;}
        bool clear=true;
        for(int u=0;u<plan.length && clear;++u)for(int lane=-1;lane<=1;++lane) {
            const XY at{a.head.x+2+h.dx*u+h.dy*lane,a.head.y+2+h.dy*u+h.dx*lane};auto& c=trial.cells.at(at);
            if(c.locked || c.ramp || c.level!=a.head.datum){clear=false;break;}
            c.locked=true;
            if(!lane){c.overlay=h.dx?OverlayX:OverlayY;c.overlayData=h.dx?0:9;}
        }
        if(!clear)continue;
        auto audit=Check(trial);
        // The five-cell heads often cut across a two-cell native cliff run.
        // Close only their local cliff terminals through the shared native
        // repair transactions; the three bridge lanes are already locked.
        bool repairedShoulders = audit.HardErrors() && RefitDryBridgeShoulder(trial, audit, b.head,
            Heads[b.direction], shoreTileIndex_, removed);
        if (audit.Count("cliff_port")) {
            if (StraightenWetBridgeShoulder(trial, audit, a.head, h, waterCliffsIndex_, WaterFillTile())
                || RefitWetBridgeShoulder(trial, audit, a.head, h, shoreTileIndex_, waterCliffsIndex_, WaterFillTile())) {
                repairedShoulders = true;
                DiagLog("WOOD-BRIDGE refit wet shoulder at=%d,%d", a.head.x, a.head.y);
            }
        }
        if(audit.HardErrors() && std::all_of(audit.issues.begin(),audit.issues.end(),[](const Issue&i){return !i.hard || i.code=="cliff_port" || i.code=="unpainted_height_edge";})) {
            for (const auto& head : {a.head, b.head})
                for (const auto& frame : trial.shapes.at(head.tile).frames)
                    trial.cells.at({head.x + frame.x, head.y + frame.y}).locked = true;
            // Only the two head replacements opened cliff ports. Fit their
            // neighbours in small windows and check the joined map once.
            // The head frames and the three bridge lanes stay reserved.
            constexpr int ShoulderRoom = 9;
            for (const auto& head : {a.head, b.head}) {
                const auto& shape = trial.shapes.at(head.tile);
                auto local = Crop(trial, head.x - ShoulderRoom, head.y - ShoulderRoom,
                    head.x + shape.width + ShoulderRoom, head.y + shape.height + ShoulderRoom);
                const auto repair = Repair(local, 160, 8, RepairScope::Cliffs);
                if (!repair.accepted) continue;
                for (const auto& cell : local.cells) trial.cells.at(cell.first) = cell.second;
                repairedShoulders = true;
            }
            if (repairedShoulders) audit = Check(trial);
        }
        if (audit.HardErrors()) {
            ++auditRejected;
            const auto first = std::find_if(audit.issues.begin(), audit.issues.end(), [](const Issue& issue) { return issue.hard; });
            DiagLog("WOOD-BRIDGE rejected heads=(%d,%d)-(%d,%d) code=%s xy=%d,%d",
                a.head.x, a.head.y, b.head.x, b.head.y, first->code.c_str(), first->x, first->y);
            continue;
        }
        const bool keepsWater = WaterLandformsIntact(trial);
        const bool keepsLand = keepsWater && ((!repairedShoulders && !plateauWaterContactsAssembled_)
            || PreservesLandAccess(scene, trial));
        if (!keepsLand) {
            ++auditRejected;
            if (!keepsWater && plateauWaterContactsAssembled_) PlateauWaterContactsIntact(trial, "bridge-preview");
            DiagLog("WOOD-BRIDGE rejected heads=(%d,%d)-(%d,%d) code=%s",
                a.head.x, a.head.y, b.head.x, b.head.y, keepsWater ? "land-access" : "water-landform");
            continue;
        }
        std::set<XY> bankRouteCells;
        if (plan.banks.first) {
            // Each landing must reach its own original highland with every
            // bridge deck and bridgehead taken out of the walking graph.
            auto blocked = OccupiedLandCells(trial);
            for (const auto& entry : trial.cells) {
                const auto& at = entry.first;
                const auto shape = trial.shapes.find(entry.second.tile);
                if ((shape != trial.shapes.end() && (shape->second.kind == Kind::WoodBridge || shape->second.kind == Kind::WaterBridge))
                    || (entry.second.overlay >= 74 && entry.second.overlay <= 101)
                    || IsHighWoodBridgeClearance(at.first, at.second)) blocked.insert(at);
            }
            for (int u = 0; u < plan.length; ++u) for (int lane = -1; lane <= 1; ++lane)
                blocked.emplace(a.head.x + 2 + h.dx * u + h.dy * lane, a.head.y + 2 + h.dy * u + h.dx * lane);
            const auto connect = [&](const Site& site, const PlateauWaterContact& bank) {
                const auto& end = Heads[site.direction];
                const XY landing{site.head.x + end.entryX, site.head.y + end.entryY};
                const auto parents = LandRouteParents(trial, landing, blocked);
                // A fused contour can move cliff art across the planning center.
                // Use existing dry ground around that center as the approach witness.
                XY anchor = bank.core;
                int nearest = parents.count(anchor) ? 0 : 6;
                for (const auto& at : bank.dryCore) {
                    const int distance = std::abs(at.first - bank.core.first) + std::abs(at.second - bank.core.second);
                    if (distance >= nearest || !parents.count(at)) continue;
                    const auto& prior = scene.cells.at(at);
                    const auto& next = trial.cells.at(at);
                    if (prior.level != site.head.datum + 4 || prior.ramp || scene.shapes.count(prior.tile)
                        || prior.tile != next.tile || prior.sub != next.sub || prior.level != next.level || prior.ramp != next.ramp) continue;
                    anchor = at;
                    nearest = distance;
                }
                if (nearest == 6) {
                    DiagLog("WOOD-BRIDGE unconnected bank landing=%d,%d center=%d,%d", landing.first, landing.second,
                        bank.core.first, bank.core.second);
                    return false;
                }
                for (auto at = anchor; ; at = parents.at(at)) {
                    bankRouteCells.insert(at);
                    if (at == landing) return true;
                }
            };
            if (!connect(a, *plan.banks.first) || !connect(b, *plan.banks.second)) {
                ++auditRejected;
                DiagLog("WOOD-BRIDGE rejected heads=(%d,%d)-(%d,%d) code=valley-bank-access", a.head.x, a.head.y, b.head.x, b.head.y);
                continue;
            }
        }
        struct Saved {MapCell* cell;MapCell value;uint8_t mark;};std::vector<Saved> saved;
        if(withRoads) {
            CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
            while(auto*c=it.Next())saved.push_back({c,*c,workCells_?WorkAt(c->MapCoords&0xffff,static_cast<uint32_t>(c->MapCoords)>>16).Byte(69):uint8_t(0)});
        }
        const auto objects=terrainObjects_;
        for(const auto& e:trial.cells) {
            const auto& old=scene.cells.at(e.first);const auto& c=e.second;
            if(std::tie(c.tile,c.sub,c.level,c.ramp,c.overlay,c.overlayData)==std::tie(old.tile,old.sub,old.level,old.ramp,old.overlay,old.overlayData))continue;
            auto* cell=GetCellAt(e.first.first,e.first.second);cell->IsoTileTypeIndex=c.tile;cell->Height=static_cast<uint8_t>(c.sub);cell->Level=c.level;cell->SlopeIndex=c.ramp;
            cell->OverlayTypeIndex=c.overlay;cell->OverlayData=static_cast<uint8_t>(c.overlayData);
            if(workCells_)WorkAt(e.first.first,e.first.second).Byte(69)=1;
        }
        for(int u=0;u<plan.length;++u)for(int lane=-1;lane<=1;++lane)if(workCells_)
            WorkAt(a.head.x+2+h.dx*u+h.dy*lane,a.head.y+2+h.dy*u+h.dx*lane).Byte(69)=1;
        if(withRoads) {
            bool approaches=true;
            for(const auto* site:{&a,&b}) {
                const auto& end=Heads[site->direction];
                const CellStruct landing{static_cast<int16_t>(site->head.x+end.entryX),static_cast<int16_t>(site->head.y+end.entryY)};
                if(!BuildBridgeApproachRoad(landing,-end.dx,-end.dy)){approaches=false;break;}
            }
            if(!approaches || AuditTerrainConnections().HardErrors()) {
                ++roadsRejected;
                for(const auto& s:saved){*s.cell=s.value;if(workCells_)WorkAt(s.cell->MapCoords&0xffff,static_cast<uint32_t>(s.cell->MapCoords)>>16).Byte(69)=s.mark;}
                terrainObjects_=objects;continue;
            }
        }
        placedBridges_.push_back({static_cast<int16_t>(cx),static_cast<int16_t>(cy)});
        protectedLandRouteCells_.insert(bankRouteCells.begin(), bankRouteCells.end());
        hutsRejected += 2 - PlaceBridgeRepairHuts({WoodBridgeRepairEnd(a.head, Heads[a.direction]),
            WoodBridgeRepairEnd(b.head, Heads[b.direction])});
        scene=CaptureTerrainConnections();++built;wetBuilt|=plan.water>0;
        DiagLog("WOOD-BRIDGE (%d,%d)-(%d,%d) overlay-cells=%d level=%d",a.head.x,a.head.y,b.head.x,b.head.y,plan.length,a.head.datum);
        if (plan.banks.first) DiagLog("WOOD-BRIDGE-VALLEY center=%d,%d wet=%d dry-approaches=%zu", cx, cy, plan.water, bankRouteCells.size());
        DiagLog("WOOD-BRIDGE-BENEFIT before=%d crossing=%d saved=%d",detour,crossing,detour>=0?detour-crossing:-1);
    }
    if(planBanks && !wetBuilt && !plannedBanks && PlanWaterWoodBridgeBanks(withRoads))return;
    if (built) ProtectWoodBridgeLandings();
    for(const auto& plan:plans)wetPlans+=plan.water>0;
    DiagLog("WOOD-BRIDGES sites=%zu plans=%zu wet=%d built=%d quota=%d rejected-stage=%d audit=%d roads=%d view=%d detour=%d no-hut=%d",
        sites.size(), plans.size(), wetPlans, built, quota, stageRejected, auditRejected, roadsRejected,
        viewRejected, detourRejected, hutsRejected);
}
