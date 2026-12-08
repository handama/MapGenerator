#include "pch.h"
#include "MapGen.h"
#include "MapGenWoodBridges.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <tuple>

namespace
{
    bool ElevatedBridgesDisabled()
    {
#if RMG_DEV
        char disabled[16]{};
        GetEnvironmentVariableA("RMG_NOBRIDGE", disabled, sizeof(disabled));
        return disabled[0] && disabled[0] != '0';
#else
        return false;
#endif
    }

    bool DecorativeSpan(const MapGenConnections::Snapshot& scene,
        const std::array<MapGenConnections::BridgeRepairEnd,2>& ends)
    {
        const auto a = ends[0].center, b = ends[1].center;
        return std::any_of(scene.scenicHighwayDecks.begin(),scene.scenicHighwayDecks.end(),[&](const auto at) {
            return at.first >= a.first && at.first <= b.first && at.second >= a.second && at.second <= b.second;
        });
    }

    bool CanOverflySeaLane(const MapGenConnections::Snapshot& scene, const MapGenConnections::Cell& cell)
    {
        using namespace MapGenConnections;
        if (!cell.reservedSeaLane) return false;
        const auto art = scene.shapes.find(cell.tile);
        if (art == scene.shapes.end()) return false;
        if (art->second.kind == Kind::Water) return true;
        for (const auto& frame : art->second.frames) if (frame.sub == cell.sub) {
            if (art->second.kind == Kind::HighBridge)
                return MapGenBridgeTiles::WetHeadChannelFrame(art->second.slot,frame.x,frame.y,frame.z);
            return (art->second.kind == Kind::Shore || art->second.kind == Kind::WaterCliff)
                && (frame.terrain == 9 || frame.terrain == 10);
        }
        return false;
    }

    bool BridgeDeckCellAvailable(const MapGenConnections::Snapshot& scene,
        const MapGenConnections::Cell& cell, int datum)
    {
        return cell.level == datum && !cell.ramp && cell.overlay < 0 && !scene.roadShapes.count(cell.tile)
            && (!cell.locked || cell.reservedLandRoute || CanOverflySeaLane(scene,cell));
    }

    bool SurveyBridgeDeckRow(const MapGenConnections::Snapshot& scene,
        MapGenConnections::XY center, const MapGenWoodBridges::Head& head,
        int datum, bool underHead, int& waterRows)
    {
        using namespace MapGenConnections;
        bool centerWet = false;
        for (int lane = -MapGenWoodBridges::RoadHalfWidth; lane <= MapGenWoodBridges::RoadHalfWidth; ++lane) {
            const XY at{center.first+head.dy*lane,center.second+head.dx*lane};
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end() || !BridgeDeckCellAvailable(scene,cell->second,datum)) return false;

            const auto art = scene.shapes.find(cell->second.tile);
            if (art == scene.shapes.end()) continue;
            const auto kind = art->second.kind;
            if (kind == Kind::Water) {
                centerWet |= !lane;
                continue;
            }
            const auto& frames = art->second.frames;
            const auto frame = std::find_if(frames.begin(),frames.end(),[&](const Frame& f) {
                return f.sub == cell->second.sub;
            });
            const bool waterFrame = frame != frames.end() && (frame->terrain == 9 || frame->terrain == 10);
            const bool wetToe = kind == Kind::WaterCliff && art->second.slot <= 22 && waterFrame && !frame->z;
            if (!underHead && kind != Kind::Shore && !wetToe) return false;
            centerWet |= !lane && (wetToe || (kind == Kind::Shore && waterFrame));
        }
        // StageElevatedHeads checks the native owners beneath the first row.
        // The deck transaction uses the same footing test and checks view clearance.
        waterRows += centerWet;
        return true;
    }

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

bool RandomMapGenerator::TerrainViewBlocked(int x, int y, int level) const
{
    return MapGenConnections::TerrainViewBlocked({x, y}, level, [&](MapGenConnections::XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell ? cell->Level : -1;
    });
}

bool RandomMapGenerator::BridgeSpanVisible(int x, int y, int dx, int dy, int length, int level,
    const MapGenConnections::Snapshot* plannedTerrain) const
{
    for (int offset = 0; offset < length; ++offset) for (int lane = 0; lane < 3; ++lane) {
        const MapGenConnections::XY at{x + dx * offset + dy * lane, y + dy * offset + dx * lane};
        if (plannedTerrain ? MapGenConnections::TerrainViewBlocked(*plannedTerrain, at, level)
            : TerrainViewBlocked(at.first, at.second, level)) return false;
    }
    return true;
}

std::vector<std::vector<MapGenConnections::XY>> RandomMapGenerator::BridgeRepairHutRoutes(
    const MapGenConnections::Snapshot& scene, const MapGenConnections::BridgeRepairEnd& end,
    const std::set<MapGenConnections::XY>& occupied, const std::set<MapGenConnections::XY>& reserved)
{
    using namespace MapGenConnections;
    std::vector<XY> sites;
    for (const auto at : BridgeRepairHutSites(end)) {
        const CellStruct coords{static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)};
        const auto* ground = GetCellAt(at.first, at.second);
        if (occupied.count(at) || reserved.count(at) || protectedLandRouteCells_.count(at)
            || IsHighBridgeObjectClearance(at.first, at.second)
            || IsPavedRoadTile(ground) || IsPavedRoadEndTile(ground)
            || !BridgeRepairHutGround(scene, at)
            || MapGenConnections::TerrainViewBlocked(scene, at, scene.cells.at(at).level)
            || IsStartClearArea(at.first, at.second) || !IsWithinUsableArea(coords, true)) continue;
        sites.push_back(at);
    }
    return BridgeRepairHutPaths(scene, end, sites, occupied);
}

void RandomMapGenerator::CommitBridgeRepairHut([[maybe_unused]] const MapGenConnections::BridgeRepairEnd& end,
    const std::vector<MapGenConnections::XY>& route)
{
    const auto hut = route.front();
    CreateNeutralBridgeRepairHut({static_cast<int16_t>(hut.first), static_cast<int16_t>(hut.second)});
    // Later terrain and objects must preserve this hut's own wheel approach.
    protectedLandRouteCells_.insert(route.begin() + 1, route.end() - 1);
    DiagLog("BRIDGE-HUT end=%d,%d hut=%d,%d path=%zu", end.center.first, end.center.second,
        hut.first, hut.second, route.size() - 1);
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
        paths[i] = BridgeRepairHutRoutes(scene, ends[i], occupied, reserved);
        std::shuffle(paths[i].begin(), paths[i].end(), random);
    }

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
            CommitBridgeRepairHut(ends[0], first);
            CommitBridgeRepairHut(ends[1], second);
            return 2;
        }
    }
    if (paths[0].empty() && paths[1].empty()) return 0;
    const size_t end = paths[0].empty() ? 1 : paths[1].empty() ? 0 : random() % 2;
    CommitBridgeRepairHut(ends[end], paths[end].front());
    return 1;
}

namespace
{
    // Withdraw a dirt approach from the old bridge landing. Preserve its
    // inland connection with a real road end; use only complete, flat trail
    // pieces that already occupied the ground. Paved roads are immutable.
    bool CapRemovedWoodBridgeApproach(MapGenConnections::Snapshot& draft,
        const MapGenConnections::BridgeRepairEnd& end, int oldOverlay)
    {
        using namespace MapGenConnections;
        using MapGenRoads::DX;
        using MapGenRoads::DY;
        const auto bank = MapGenRoads::LowBridgeLanding(end.center.first,end.center.second,end.level,oldOverlay);
        struct Image { XY origin; const Shape* art = nullptr; };
        const auto imageAt = [&](XY at) -> Image {
            const auto cell = draft.cells.find(at);
            if (cell == draft.cells.end() || cell->second.level != end.level || cell->second.overlay >= 0) return {};
            const auto shape = draft.roadShapes.find(cell->second.tile);
            if (shape == draft.roadShapes.end() || shape->second.family >= 0) return {};
            for (const auto& f : shape->second.frames) if (f.sub == cell->second.sub)
                return {{at.first-f.x,at.second-f.y},&shape->second};
            return {};
        };
        std::set<XY> removed;
        const auto append = [&](const Image& image) {
            for (const auto& f : image.art->frames) {
                const XY at{image.origin.first+f.x,image.origin.second+f.y};
                const auto cell = draft.cells.find(at);
                if (cell == draft.cells.end() || cell->second.tile != image.art->tile || cell->second.sub != f.sub
                    || f.z || f.ramp || cell->second.level != end.level || cell->second.overlay >= 0) return false;
            }
            for (const auto& f : image.art->frames) removed.insert({image.origin.first+f.x,image.origin.second+f.y});
            return true;
        };
        XY origin{};
        Port shorePort{};
        Image image;
        for (int lane = 0; lane < 2 && !image.art; ++lane) {
            const auto landing = bank.RoadPort(lane);
            auto piece = imageAt({landing.x,landing.y});
            if (!piece.art) continue;
            for (const auto& port : piece.art->ports)
                if (bank.Matches(piece.origin.first+port.x,piece.origin.second+port.y,port.dir,end.level+port.datum)) {
                    image = piece;
                    shorePort = port;
                    break;
                }
        }
        if (!image.art) return true;
        const auto shoreClear = [&](XY at) {
            for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
                const auto next = draft.cells.find({at.first+x,at.second+y});
                if (next == draft.cells.end() || next->second.level != end.level) continue;
                const auto art = draft.shapes.find(next->second.tile);
                if (art != draft.shapes.end() && art->second.kind == Kind::Shore) return false;
            }
            return true;
        };
        const Shape* replacement = nullptr;
        for (int steps = 0; steps < 3; ++steps) {
            if (!append(image)) return false;
            if (image.art->ports.size() == 1) break;
            if (image.art->ports.size() != 2 || shorePort.datum) return false;
            const auto& in = image.art->ports[image.art->ports[0].dir == shorePort.dir ? 1 : 0];
            if (in.datum) return false;
            const XY port{image.origin.first+in.x,image.origin.second+in.y};
            for (const auto& [tile,cap] : draft.roadShapes) {
                if (cap.family >= 0 || cap.ports.size() != 1 || cap.ports[0].dir != in.dir || cap.ports[0].datum) continue;
                const XY root{port.first-cap.ports[0].x,port.second-cap.ports[0].y};
                if (!std::all_of(cap.frames.begin(),cap.frames.end(),[&](const Frame& frame) {
                    const XY at{root.first+frame.x,root.second+frame.y};
                    return !frame.z && !frame.ramp && removed.count(at) && shoreClear(at);
                })) continue;
                replacement = &cap;
                origin = root;
                break;
            }
            if (replacement) break;
            if (steps == 2) return false;
            const XY mate{port.first+DX[in.dir],port.second+DY[in.dir]};
            image = imageAt(mate);
            if (!image.art || removed.count(mate)) return false;
            const auto facing = std::find_if(image.art->ports.begin(),image.art->ports.end(),[&](const Port& p) {
                return image.origin.first+p.x == mate.first && image.origin.second+p.y == mate.second
                    && p.dir == (in.dir+4)%8 && !p.datum;
            });
            if (facing == image.art->ports.end()) return false;
            shorePort = *facing;
        }
        for (const auto at : removed) {
            auto& cell = draft.cells.at(at);
            cell.tile = cell.sub = 0;
            cell.locked = cell.reservedLandRoute;
        }
        if (replacement) for (const auto& f : replacement->frames) {
            auto& cell = draft.cells.at({origin.first+f.x,origin.second+f.y});
            cell.tile = replacement->tile;
            cell.sub = f.sub;
            cell.locked = true;
        }
        return true;
    }
}

void RandomMapGenerator::RecheckLowWoodBridgeBenefits()
{
    using namespace MapGenConnections;
    using namespace MapGenBridgeTiles;
    if (config_.editorSelection[0] || config_.highwayDensity <= 0 || placedBridges_.size() < 2) return;
    auto scene = CaptureTerrainConnections();
    const auto spans = BridgeRepairSpans(scene);
    using Span = std::array<BridgeRepairEnd,2>;
    std::vector<const Span*> paved;
    for (const auto& span : spans) {
        const auto& cell = scene.cells.at(span[0].center);
        const auto shape = scene.shapes.find(cell.tile);
        if (PavedLow(cell.overlay) || (shape != scene.shapes.end() && shape->second.pavedBridge))
            paved.push_back(&span);
    }
    if (paved.empty()) return;

    const auto distance = [](XY a, XY b) {
        return std::abs(a.first-b.first)+std::abs(a.second-b.second);
    };
    // Low bridges originally need to save more than 30 steps. Only resurvey
    // wood whose two banks are near a paved span. Separate crossings on a
    // long river retain the original density and detour tests.
    constexpr int extraTravel = 30;
    const auto occupied = OccupiedLandCells(scene);
    std::set<XY> usedByDetours, retiredEnds;
    std::map<XY,int> restoredBeach;
    std::optional<Audit> terrainAudit;
    for (const auto& span : spans) {
        const auto& first = span[0];
        const auto& last = span[1];
        const int endOverlay = scene.cells.at(first.center).overlay;
        if (LowEnd(endOverlay) < 0 || PavedLow(endOverlay) || usedByDetours.count(first.center)) continue;
        const auto banksAreClose = [&](const Span& other, int end) {
            return distance(first.center,other[end].center) <= extraTravel
                && distance(last.center,other[1-end].center) <= extraTravel;
        };
        if (std::none_of(paved.begin(),paved.end(),[&](const auto* other) {
                return banksAreClose(*other,0) || banksAreClose(*other,1);
            })) continue;

        const int length = distance(first.center,last.center);
        const bool alongX = first.outward == 6;
        std::vector<XY> deck;
        for (int row = 0; row <= length; ++row) for (int lane = -1; lane <= 1; ++lane) {
            const auto at = first.At(-row,lane);
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end() || cell->second.overlayData != lane+1) continue;
            const int overlay = cell->second.overlay;
            if (row == 0 ? overlay == endOverlay : row == length
                ? overlay == scene.cells.at(last.center).overlay : IntactLowDeck(overlay,alongX,false))
                deck.push_back(at);
        }
        if (deck.size() != 3u*(length+1)) continue;
        auto withoutWood = scene;
        for (const auto at : deck) {
            auto& cell = withoutWood.cells.at(at);
            cell.overlay = -1;
            cell.overlayData = 0;
        }
        if (!CapRemovedWoodBridgeApproach(withoutWood,first,endOverlay)
            || !CapRemovedWoodBridgeApproach(withoutWood,last,scene.cells.at(last.center).overlay)) continue;

        // The trail used to occupy the flat band behind the shoreline.
        // Exposing it also restores the sand before the final beach audit.
        std::map<XY,int> exposedBeach;
        if (greenTileIndex_ >= 0) for (const auto& [at,shore] : ShoreBeachCells(withoutWood)) {
            auto& cell = withoutWood.cells.at(at);
            const auto& prior = scene.cells.at(at);
            if (cell.sand || cell.tile != 0 || cell.overlay >= 0 || (prior.tile == 0 && prior.overlay < 0)) continue;
            cell.tile = greenTileIndex_;
            cell.sand = true;
            exposedBeach.emplace(at,shore);
        }

        // Prove the bridge has a usable substitute with the wood removed.
        // This graph honours LocalSize, the two levels beneath an overpass
        // and default bridge damage. Test all six bank lanes before changing
        // the live map so the retirement cannot strand a landing.
        const auto from = first.At(1,0), to = last.At(1,0);
        const WheelNetwork wheels(withoutWood,occupied,true,false);
        const auto routes = wheels.RoutesFrom(from);
        const int detour = wheels.DistanceAt(routes,to);
        const int crossing = distance(from,to);
        bool redundant = detour >= 0 && detour-crossing <= extraTravel;
        for (const auto& end : span) for (int lane = -1; lane <= 1; ++lane)
            redundant &= wheels.DistanceAt(routes,end.At(1,lane)) >= 0;
        if (!redundant) continue;
        std::vector<Issue> links;
        AuditIslandConnections(withoutWood,links);
        if (!links.empty()) continue;
        if (!terrainAudit) terrainAudit = Check(scene);
        auto remaining = Check(withoutWood);
        // Only the selected wood overlay and complete dirt trail pieces can
        // differ. Their former road locks are released by the end fit above.
        const auto hard = [](const Issue& issue) { return issue.hard || issue.code == "beach_missing"; };
        if (std::any_of(remaining.issues.begin(),remaining.issues.end(),[&](const Issue& issue) {
                return hard(issue) && std::none_of(terrainAudit->issues.begin(),terrainAudit->issues.end(),[&](const Issue& prior) {
                    return hard(prior) && std::tie(prior.code,prior.x,prior.y) == std::tie(issue.code,issue.x,issue.y);
                });
            })) continue;
        if (FixedTerrainConflict(withoutWood)) continue;
        terrainAudit = std::move(remaining);
        scene = std::move(withoutWood);
        restoredBeach.insert(exposedBeach.begin(),exposedBeach.end());

        // Keep any bridge on the new route so a later retirement cannot
        // invalidate an earlier proof.
        std::set<XY> alternative;
        wheels.ReserveRoute(routes,to,alternative);
        for (const auto& other : spans) {
            if (&other == &span) continue;
            const int middle = distance(other[0].center,other[1].center)/2;
            if (!alternative.count(other[0].At(-middle,-1)) && !alternative.count(other[0].At(-middle,0))
                && !alternative.count(other[0].At(-middle,1))) continue;
            usedByDetours.insert(other[0].center);
        }
        for (const auto at : deck) {
            auto* cell = GetCellAt(at.first,at.second);
            cell->OverlayTypeIndex = -1;
            cell->OverlayData = 0;
        }
        const auto center = first.At(-length/2,0);
        placedBridges_.erase(std::remove_if(placedBridges_.begin(),placedBridges_.end(),[&](const CellStruct& cell) {
            return XY{cell.X,cell.Y} == center;
        }),placedBridges_.end());
        for (const auto& end : span) retiredEnds.insert(end.center);
        DiagLog("WOOD-BRIDGE superseded ends=%d,%d-%d,%d crossing=%d alternative=%d saved=%d",
            first.center.first,first.center.second,last.center.first,last.center.second,crossing,detour,detour-crossing);
    }
    if (retiredEnds.empty()) return;
    if (!ApplyTerrainConnectionChanges(scene)) return;
    EnsureShoreBeach(restoredBeach);
    // A hut belongs to the nearest same-level end whose native shoulder
    // can host it. Keep huts shared with still-functioning crossings.
    structures_.erase(std::remove_if(structures_.begin(),structures_.end(),[&](const MapStructure& structure) {
        const XY at{structure.coords.X,structure.coords.Y};
        if (structure.purpose != MapStructurePurpose::BridgeRepair) return false;
        const auto* cell = GetCellAt(at.first,at.second);
        int nearest = (std::numeric_limits<int>::max)();
        bool retired = false;
        for (const auto& span : spans) for (const auto& end : span) {
            if (end.level != cell->Level) continue;
            const auto sites = BridgeRepairHutSites(end);
            if (std::find(sites.begin(),sites.end(),at) == sites.end()) continue;
            const int x = at.first-end.center.first, y = at.second-end.center.second;
            const int separation = x*x+y*y;
            const bool removed = retiredEnds.count(end.center) != 0;
            if (separation > nearest || (separation == nearest && removed)) continue;
            nearest = separation;
            retired = removed;
        }
        if (!retired) return false;
        GetCellAt(at.first,at.second)->AltFlags &= ~AltCellFlags_ContainsBuilding;
        return true;
    }),structures_.end());
    ProtectWoodBridgeLandings();
    RecalculateCellAttributes();
}

void RandomMapGenerator::PlanBridgeRepairHuts()
{
    using namespace MapGenConnections;
    if (placedBridges_.empty()) return;
    const auto sceneBeforeHuts = CaptureTerrainConnections();
    const auto spans = BridgeRepairSpans(sceneBeforeHuts);
    if (spans.empty()) return;
    std::vector<BridgeRepairEnd> ends;
    std::set<XY> sites;
    for (const auto& span : spans) {
        if (DecorativeSpan(sceneBeforeHuts,span)) continue;
        for (const auto& end : span) {
            ends.push_back(end);
            const auto shoulder = BridgeRepairHutSites(end);
            sites.insert(shoulder.begin(), shoulder.end());
        }
    }

    // Wood bridges may already have provisional huts. Release their sites
    // once for the whole plan. Adjacent relay spans can share a shoulder.
    structures_.erase(std::remove_if(structures_.begin(), structures_.end(), [&](const MapStructure& structure) {
        if (structure.purpose != MapStructurePurpose::BridgeRepair
            || !sites.count({structure.coords.X, structure.coords.Y})) return false;
        GetCellAt(structure.coords.X, structure.coords.Y)->AltFlags &= ~AltCellFlags_ContainsBuilding;
        return true;
    }), structures_.end());

    const auto scene = CaptureTerrainConnections();
    auto occupied = BridgeRepairObstacles(scene);
    const auto distance = [](XY a, XY b) {
        const int x = a.first - b.first, y = a.second - b.second;
        return x * x + y * y;
    };
    const auto distanceFromDeck = [&](const BridgeRepairEnd& end, XY at) {
        return (std::min)({distance(end.At(0, -1), at), distance(end.center, at), distance(end.At(0, 1), at)});
    };
    struct Site {
        std::vector<XY> path;
        double headMargin;
        int deckDistance;
        uint32_t tie;
    };
    struct Landing {
        BridgeRepairEnd end;
        std::vector<Site> sites;
        const Site* placed = nullptr;
        std::vector<XY> path;
    };
    std::vector<Landing> plan;
    for (const auto& end : ends) {
        Landing landing{end};
        const auto salt = CoordHash(end.center.first, end.center.second, config_.mapRngSeed ^ 0xCAB417u);
        for (auto& path : BridgeRepairHutRoutes(scene, end, occupied)) {
            const auto at = path.front();
            const int ownDistance = distance(end.center, at);
            int nextDistance = (std::numeric_limits<int>::max)();
            for (const auto& other : ends) {
                if (other.center == end.center || other.level != end.level) continue;
                nextDistance = (std::min)(nextDistance, distance(other.center, at));
            }
            if (nextDistance <= ownDistance) continue;
            // The geometric owner uses the bridgehead center. The path
            // still starts at the actual wheel-accessible deck lanes.
            const double margin = std::sqrt(nextDistance) - std::sqrt(ownDistance);
            landing.sites.push_back({std::move(path), margin, distanceFromDeck(end, at),
                CoordHash(at.first, at.second, salt)});
        }
        if (!landing.sites.empty()) plan.push_back(std::move(landing));
    }
    std::stable_sort(plan.begin(), plan.end(), [](const auto& a, const auto& b) { return a.sites.size() < b.sites.size(); });

    // Two adjoining shoulders can each reach six cells across. Give them
    // room when their decks share a small bank, and leave distant huts local.
    constexpr int minimumSpacingSquared = 5 * 5;
    constexpr int spacingSquared = 8 * 8;
    const auto improve = [&](Landing& landing) {
        const auto rank = [&](const Site& site) {
            int closePairs = 0;
            int crowding = 0;
            for (const auto& other : plan) {
                if (&other == &landing || !other.placed) continue;
                const int separation = distance(site.path.front(), other.path.front());
                closePairs += separation < minimumSpacingSquared;
                const int shortfall = (std::max)(0, spacingSquared - separation);
                crowding += shortfall * shortfall;
            }
            const double marginShortfall = (std::max)(0.0, 1.0 - site.headMargin);
            return std::tuple{marginShortfall, closePairs, crowding, site.deckDistance,
                site.path.size(), site.tie, site.path.front()};
        };
        std::vector<const Site*> choices;
        for (const auto& site : landing.sites)
            if (!landing.placed || rank(site) < rank(*landing.placed)) choices.push_back(&site);
        if (choices.empty()) return false;
        std::sort(choices.begin(), choices.end(), [&](const auto* a, const auto* b) { return rank(*a) < rank(*b); });

        if (landing.placed) occupied.erase(landing.path.front());
        for (const auto* site : choices) {
            const auto at = site->path.front();
            if (occupied.count(at)) continue;
            auto path = site->path;
            if (std::any_of(path.begin(), path.end(), [&](XY step) { return occupied.count(step) != 0; }))
                path = BridgeRepairHutPath(scene, landing.end, at, occupied);
            if (path.empty()) continue;

            occupied.insert(at);
            std::vector<std::pair<Landing*, std::vector<XY>>> movedPaths;
            bool keepsAccess = true;
            for (auto& other : plan) {
                if (&other == &landing || !other.placed
                    || std::find(other.path.begin(), other.path.end(), at) == other.path.end()) continue;
                const auto oldHut = other.path.front();
                occupied.erase(oldHut);
                auto otherPath = BridgeRepairHutPath(scene, other.end, oldHut, occupied);
                occupied.insert(oldHut);
                if (otherPath.empty()) { keepsAccess = false; break; }
                movedPaths.emplace_back(&other, std::move(otherPath));
            }
            if (!keepsAccess) {
                occupied.erase(at);
                continue;
            }
            for (auto& [other, newPath] : movedPaths) other->path = std::move(newPath);
            landing.placed = site;
            landing.path = std::move(path);
            return true;
        }
        if (landing.placed) occupied.insert(landing.path.front());
        return false;
    };
    bool changed;
    do {
        changed = false;
        for (auto& landing : plan) changed |= improve(landing);
    } while (changed);

    int huts = 0;
    for (const auto& landing : plan) if (landing.placed) {
        CommitBridgeRepairHut(landing.end, landing.path);
        ++huts;
    }
    DiagLog("BRIDGE-HUT PLAN ends=%zu placed=%d", ends.size(), huts);
}

void RandomMapGenerator::PlaceBridgeDamage(const MapGenConnections::Snapshot& scene)
{
    using namespace MapGenConnections;
    using namespace MapGenBridgeTiles;
    if (scene.bridgeRepairHuts.empty()) return;
    const auto requiredGroups = NeedsInlandConnections()
        ? IslandConnectionTargets(scene,WheelNetwork(scene,OccupiedLandCells(scene),false,false))
        : std::vector<std::vector<XY>>{};

    const auto& selection = config_.editorSelection;
    const auto inSelection = [&](XY at) {
        return !selection[0] || (at.first >= selection[0] && at.first <= selection[2]
            && at.second >= selection[1] && at.second <= selection[3]);
    };
    const std::set<XY> huts(scene.bridgeRepairHuts.begin(), scene.bridgeRepairHuts.end());
    auto occupied = BridgeRepairObstacles(scene);
    const auto hasHut = [&](const BridgeRepairEnd& end) {
        for (const auto at : BridgeRepairHutSites(end)) {
            if (!huts.count(at) || !inSelection(at) || !BridgeRepairHutGround(scene, at)) continue;
            occupied.erase(at);
            const bool reachable = !BridgeRepairHutPath(scene, end, at, occupied).empty();
            occupied.insert(at);
            if (reachable) return true;
        }
        return false;
    };

    for (const auto& ends : BridgeRepairSpans(scene)) {
        if (DecorativeSpan(scene,ends)) continue;
        const auto& firstEnd = ends[0];
        const auto& lastEnd = ends[1];
        const auto& head = scene.cells.at(firstEnd.center);
        const bool elevated = LowEnd(head.overlay) < 0;
        const bool paved = elevated ? scene.shapes.at(head.tile).pavedBridge : PavedLow(head.overlay);
        // A reserved through route needs both decks intact. The relay
        // platform has no ground exit if either attached span is broken.
        if (protectedLandRouteCells_.count(firstEnd.center)
            && protectedLandRouteCells_.count(lastEnd.center)) continue;
        const bool alongX = firstEnd.center.first != lastEnd.center.first;
        const int distance = alongX ? lastEnd.center.first - firstEnd.center.first : lastEnd.center.second - firstEnd.center.second;
        // A selected region must contain the entire three-lane span and a
        // repair hut so the patch cannot cut off a transition or its repair.
        if (!inSelection(firstEnd.At(0, -1)) || !inSelection(firstEnd.At(0, 1))
            || !inSelection(lastEnd.At(0, -1)) || !inSelection(lastEnd.At(0, 1))) continue;

        std::mt19937 random(CoordHash(firstEnd.center.first, firstEnd.center.second,
            CoordHash(lastEnd.center.first, lastEnd.center.second, config_.mapRngSeed ^ 0xB41D6Eu)));
        unsigned roll = random() % 4;
        if (roll < 2 || !(hasHut(firstEnd) || hasHut(lastEnd))) continue;

        const int highOverlay = HighOverlay(alongX, paved);
        const auto intactRow = [&](int row) {
            const auto& center = scene.cells.at(firstEnd.At(-row, 0));
            if (elevated) return center.overlay == highOverlay && center.overlayData == IntactHighFrame(alongX);
            if (!IntactLowDeck(center.overlay, alongX, paved)) return false;
            for (int lane = -1; lane <= 1; ++lane) {
                const auto cell = scene.cells.find(firstEnd.At(-row, lane));
                if (cell == scene.cells.end() || cell->second.overlay != center.overlay
                    || cell->second.overlayData != lane + 1 || cell->second.level != firstEnd.level) return false;
            }
            return true;
        };

        struct Run { int first, length; };
        std::vector<Run> runs;
        const auto keepRun = [&](int first, int pastLast) {
            if (pastLast - first >= 2) runs.push_back({first, pastLast - first});
        };
        // Stay between the native heads and within one overlay run. A paved
        // high bridge can have a TMP pier between two such runs.
        int start = elevated ? 2 : 1;
        const int stop = distance - (elevated ? 1 : 0);
        for (int row = start; row <= stop; ++row) {
            if (row < stop && intactRow(row)) continue;
            keepRun(start, row);
            start = row + 1;
        }
        constexpr int MaxWornRows = 6; // Includes both transitions.
        bool placedBreak = false;
        for (; roll >= 2 && !runs.empty(); roll = random() % 4) {
            // An ordinary paved crossing was accepted as part of the road
            // network. Wear can change its appearance without erasing lanes.
            const auto breakableEnd = !paved && roll == 3 && !placedBreak ? std::partition(runs.begin(), runs.end(), [](const Run& run) {
                return run.length >= 3;
            }) : runs.begin();
            const bool broken = breakableEnd != runs.begin();
            const auto availableEnd = broken ? breakableEnd : runs.end();
            const auto selected = runs.begin() + random() % (availableEnd - runs.begin());
            const auto run = *selected;
            runs.erase(selected);

            const int minimum = broken ? 3 : 2;
            const int maximum = broken ? run.length : (std::min)(run.length, MaxWornRows);
            const int length = minimum + static_cast<int>(random() % (maximum - minimum + 1));
            const int first = run.first + static_cast<int>(random() % (run.length - length + 1));
            const int last = first + length - 1;
            const auto art = elevated ? HighDamage(alongX, broken) : LowDamage(alongX, paved, broken);
            struct SavedOverlay { MapCell* cell; int tile, frame; };
            std::vector<SavedOverlay> saved;
            const auto remember = [&](MapCell* cell) {
                if (broken && !requiredGroups.empty())
                    saved.push_back({cell,cell->OverlayTypeIndex,cell->OverlayData});
            };
            for (int row = first; row <= last; ++row) {
                const int piece = row == first ? art.nearEnd : row == last ? art.farEnd : art.middle;
                if (elevated) {
                    const auto at = firstEnd.At(-row, 0);
                    auto* cell = GetCellAt(at.first, at.second);
                    remember(cell);
                    cell->OverlayTypeIndex = piece < 0 ? -1 : highOverlay;
                    cell->OverlayData = static_cast<uint8_t>((std::max)(0, piece));
                } else {
                    for (int lane = -1; lane <= 1; ++lane) {
                        const auto at = firstEnd.At(-row, lane);
                        auto* cell = GetCellAt(at.first, at.second);
                        remember(cell);
                        cell->OverlayTypeIndex = piece;
                        cell->OverlayData = static_cast<uint8_t>(LowDamageFrame(piece, lane));
                    }
                }
            }
            if (!saved.empty()) {
                const auto trial = CaptureTerrainConnections();
                const WheelNetwork travel(trial,OccupiedLandCells(trial),false,false);
                const bool disconnected = std::any_of(requiredGroups.begin(),requiredGroups.end(),[&](const auto& group) {
                    if (group.size() < 2) return false;
                    const int firstComponent = travel.Component(group.front());
                    return firstComponent < 0 || std::any_of(group.begin()+1,group.end(),[&](XY at) {
                        return travel.Component(at) != firstComponent;
                    });
                });
                if (disconnected) {
                    for (const auto& old : saved) {
                        old.cell->OverlayTypeIndex = old.tile;
                        old.cell->OverlayData = old.frame;
                    }
                    continue;
                }
            }
            const auto at = firstEnd.At(-first, 0);
            DiagLog("BRIDGE-DAMAGE at=%d,%d axis=%c elevated=%d paved=%d broken=%d rows=%d",
                at.first, at.second, alongX ? 'X' : 'Y', elevated, paved, broken, length);
            placedBreak |= broken;

            // Leave an intact row between consecutive damage segments.
            keepRun(run.first, first - 1);
            keepRun(last + 2, run.first + run.length);
        }
    }
}

bool RandomMapGenerator::IsHighWoodBridgeClearance(int x,int y) const
{
    return MapGenBridgeTiles::UnderHighDeck(x,y,[&](int px,int py) {
        const auto* cell = GetCellAt(px,py);
        return cell ? cell->OverlayTypeIndex : -1;
    });
}

bool RandomMapGenerator::IsHighBridgeObjectClearance(int x, int y) const
{
    return MapGenBridgeTiles::HighDeckObjectClearance(x, y, [&](int px, int py) {
        const auto* cell = GetCellAt(px, py);
        return cell ? cell->OverlayTypeIndex : -1;
    });
}

bool RandomMapGenerator::IsWoodBridgeLanding(int x, int y) const
{
    if (woodBridgeLandings_.empty() || x < 0 || y < 0 || x >= size_.workSide || y >= size_.workSide) return false;
    return woodBridgeLandings_[x + size_.workSide * y] != 0;
}

void RandomMapGenerator::ProtectWoodBridgeLandings()
{
    if (!workCells_ || !cellSlots_ || placedBridges_.empty()) return;
    woodBridgeLandings_.assign(static_cast<size_t>(size_.workSide) * size_.workSide, 0);
    // Keep the real apron outside the deck flat for later hills and
    // decoration. A wheel-passable shore frame can be part of that apron.
    for (const auto& landing : RoadBridgeLandings(true)) {
        for (int lane = -1; lane <= 1; ++lane) {
            const auto at = landing.ApronCell(lane);
            const int x = at.first, y = at.second;
            if (!GetCellAt(x,y)) continue;
            woodBridgeLandings_[x+size_.workSide*y] = 1;
            WorkAt(x,y).Byte(69) = 1;
        }
    }
}

int RandomMapGenerator::BridgeWalkLevel(const MapCell* cell) const
{
    return cell->Level+(IsHighWoodBridgeClearance(cell->MapCoords&0xffff,static_cast<uint32_t>(cell->MapCoords)>>16)?4:0);
}

int RandomMapGenerator::ElevatedBridgeBankRows() const
{
    if (!config_.connectivity || !globalOptions_.cliffDensity || waterCliffsIndex_ < 0 || ElevatedBridgesDisabled())
        return 0;
    if (config_.highwayDensity > 50 && !config_.editorSelection[0]
        && bridgeSetIndex_ >= 0 && pavedRoadsIndex_ >= 0 && pavedRoadEndsIndex_ >= 0)
        return MapGenBridgeTiles::ApproachRows(true);
    return woodBridgeSetIndex_ >= 0 ? MapGenBridgeTiles::ApproachRows(false) : 0;
}

bool RandomMapGenerator::PlanWaterBridgeBanks(bool withRoads, BridgeBankMode mode)
{
    using namespace MapGenConnections;using namespace MapGenWoodBridges;
    const bool paved = mode == BridgeBankMode::Highway;
    const int headBase = paved ? bridgeSetIndex_ : woodBridgeSetIndex_;
    if (!workCells_ || config_.connectivity <= 0 || !globalOptions_.cliffDensity || waterCliffsIndex_ < 0
        || headBase < 0 || baseLevel_ + 4 > kMaxTerrainLevel || ElevatedBridgesDisabled()) return false;
    const int bridgeLimit=(std::max)(1,(size_.mapWidth*size_.mapHeight*config_.connectivity+249999)/250000);
    if(placedBridges_.size()>=static_cast<size_t>(bridgeLimit))return false;
#if RMG_DEV
    char profileFlag[16]={};GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profileFlag,sizeof(profileFlag));
#else
    const char profileFlag[16]={};
#endif
    struct Profile {
        bool enabled;ULONGLONG started=GetTickCount64(),scanFinished=0,banks=0,detours=0;
        int offered=0,attempts=0;
        ~Profile() {
#if RMG_DEV
            if(enabled)std::printf("WOOD-BANK-PROFILE scan-ms=%llu banks-ms=%llu detour-ms=%llu total-ms=%llu candidates=%d attempts=%d\n",
                (scanFinished?scanFinished:GetTickCount64())-started,banks,detours,GetTickCount64()-started,offered,attempts);
#endif
        }
    } profile{profileFlag[0] && profileFlag[0]!='0'};
    const auto source=CaptureTerrainConnections();
    const bool reuseIslandWall = UsesIslandWaterLayout(config_.landType);
    if (reuseIslandWall && primaryIslandRelief_.empty()) return false;
    const auto wet=[&](const Snapshot& scene,const Cell& c) {
        const auto shape=scene.shapes.find(c.tile);if(shape==scene.shapes.end())return false;
        if(shape->second.kind==Kind::Water)return true;
        const Frame* frame=nullptr;for(const auto& f:shape->second.frames)if(f.sub==c.sub){frame=&f;break;}
        return frame && ((shape->second.kind==Kind::Shore && (frame->terrain==9 || frame->terrain==10))
            || (shape->second.kind==Kind::WaterCliff && frame->z==0)
            || (shape->second.kind==Kind::HighBridge
                && (MapGenBridgeTiles::WetHeadChannelFrame(shape->second.slot,frame->x,frame->y,frame->z)
                    || (shape->second.pavedBridge && MapGenBridgeTiles::PavedPier(shape->second.slot-1)))));
    };
    const auto waterLevel=[](const Snapshot& scene,const Cell& c) {
        const auto shape=scene.shapes.find(c.tile);
        if(shape!=scene.shapes.end() && shape->second.kind==Kind::HighBridge)
            for(const auto& frame:shape->second.frames)if(frame.sub==c.sub)return c.level-frame.z;
        return c.level;
    };
    const auto preservesChannel=[&](const Snapshot& after,int& addedShore) {
        addedShore=0;
        for(const auto& entry:source.cells) {
            const auto& c=after.cells.at(entry.first);
            if(wet(source,entry.second)) {
                const auto art = after.shapes.find(c.tile);
                // The head's deck may overhang an old low cliff foot. Its
                // subframe sits on the upper plane, with the water still at
                // the head's datum. Wheel and river proofs use real lanes.
                const bool underWetHead = art != after.shapes.end() && art->second.kind == Kind::HighBridge
                    && (art->second.slot == 2 || art->second.slot == 5);
                if((!wet(after,c) && !underWetHead) || waterLevel(after,c)!=waterLevel(source,entry.second)) {
                    DiagLog("BRIDGE-BANK water plane changed at=%d,%d tiles=%d/%d to %d/%d levels=%d to %d",
                        entry.first.first,entry.first.second,entry.second.tile,entry.second.sub,c.tile,c.sub,
                        waterLevel(source,entry.second),waterLevel(after,c));
                    return false;
                }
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
    struct Opportunity {Placement first,last;int direction,length,water,rank;bool existingFirst;};
    std::vector<Opportunity> opportunities;
    std::set<std::tuple<int,int,int,bool>> offered;
    const auto farBankFits = [&](const Head& direction, int x, int y) {
        const XY landing = ApproachCell(direction,x,y,0,0);
        for (int out=1;out<=3;++out) for (int lane=-3;lane<=3;++lane)
            if (!plain(landing.first+direction.dx*out+direction.dy*lane,
                       landing.second+direction.dy*out+direction.dx*lane)) return false;
        for (int depth=0;depth<7;++depth) for (int lane=-2;lane<=2;++lane) {
            const auto at = ApproachCell(direction,x,y,depth,lane);
            if (!dry(at.first,at.second)) return false;
        }
        return true;
    };
    if (reuseIslandWall) {
        const auto before = Check(source);
        if (before.HardErrors()) return false;
        const auto survey = SurveyElevatedBridges(source,before.pieces,paved,false);
        for (const auto& site : survey.sites) {
            const auto& h = Heads[site.direction];
            if ((h.slot != 2 && h.slot != 5) || site.head.datum != baseLevel_) continue;
            const int x = site.head.x, y = site.head.y;
            const auto landing = ApproachCell(h,x,y,0,0);
            const int island = SourceIslandAt(landing,0);
            if (!island || primaryIslandRelief_[island] != IslandRelief::WaterCliffs) continue;
            const auto& opposite = Heads[h.dx ? 1 : 3];
            int water = 0;
            for (int length=1;length<=MaxOverlayCells;++length) {
                const XY station{x+2+h.dx*(length-1),y+2+h.dy*(length-1)};
                if (!SurveyBridgeDeckRow(source,station,h,baseLevel_,length == 1,water)) break;
                if (length < 5 || water < 4) continue;
                const XY bankOrigin{x+h.dx*(length+2),y+h.dy*(length+2)};
                const auto entry = ApproachCell(opposite,bankOrigin.first,bankOrigin.second,0,0);
                const int farIsland = SourceIslandAt(entry,0);
                if (!farIsland || farIsland == island || !AllowsIslandCrossing(landing,entry)
                    || !farBankFits(opposite,bankOrigin.first,bankOrigin.second)) continue;
                const auto salt = static_cast<int>(CoordHash(x,y,config_.mapRngSeed)%70);
                opportunities.push_back({site.head,{bankOrigin.first,bankOrigin.second,headBase+opposite.slot-1,baseLevel_,true},
                    site.direction,length,water,length*100+salt,true});
                // The first flat row can be too close to a diagonal
                // section of beach for the native ramp's two flanks.
                // Offer the farther rows to the actual support fitter.
            }
        }
        DiagLog("ISLAND-ELEVATED-BANKS paved=%d sites=%zu opportunities=%zu",paved,survey.sites.size(),opportunities.size());
    }
    if (!reuseIslandWall)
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
                if(!farBankFits(farDirection,bx,by))continue;
                int water=0, river=0;bool clear=true;
                for(int u=0;u<length && clear;++u)for(int lane=-1;lane<=1;++lane) {
                    const XY at{x+2+h.dx*u+h.dy*lane,y+2+h.dy*u+h.dx*lane};const auto c=source.cells.find(at);
                    if(c==source.cells.end() || c->second.locked || c->second.ramp || c->second.level!=baseLevel_ || IsStartClearArea(at.first,at.second)){clear=false;break;}
                    const auto shape=source.shapes.find(c->second.tile);
                    if(shape!=source.shapes.end() && shape->second.kind!=Kind::Water && shape->second.kind!=Kind::Shore){clear=false;break;}
                    if (!lane && shape != source.shapes.end() && shape->second.kind == Kind::Water) {
                        ++water;
                        const size_t index = at.first + size_.workSide * at.second;
                        if (index < riverChannelMask_.size() && riverChannelMask_[index]) ++river;
                    }
                }
                if(!clear || water < (wetFront ? 1 : 2))continue;
                if (paved && 2 * river < water) continue;
                if(!offered.emplace(x/5,y/5,direction,wetFront).second)break;
                const int salt=static_cast<int>(CoordHash(x,y,config_.mapRngSeed^0x8A6B21Du)%100);
                // Native wet fronts are available only on the positive
                // axis; the opposite shared back uses the ordinary art.
                const int tile=headBase+h.slot-1+(wetFront?1:0);
                opportunities.push_back({{x,y,tile,baseLevel_,true},{bx,by,headBase+farDirection.slot-1,baseLevel_,true},
                    direction,length,water,length*100+salt-(wetFront?4000:0),false});
                break;
            }
        }
    }
    std::sort(opportunities.begin(),opportunities.end(),[](const Opportunity& a,const Opportunity& b){return std::tie(a.rank,a.first.x,a.first.y)<std::tie(b.rank,b.first.x,b.first.y);});
    profile.scanFinished=GetTickCount64();profile.offered=static_cast<int>(opportunities.size());
    if(opportunities.empty())return false;
    const auto bankAreas = MeasureBridgeBanks(source);
    const auto originalBridgeCount = placedBridges_.size();
    // Wooden bridges can also create repair huts and dirt trails. Those
    // older callers still publish through the live terrain functions.
    const auto saveWoodTerrain = [&]() {
        struct Saved { MapCell* cell; MapCell value; WorkCell work; };
        std::vector<Saved> cells;
        CellIterator it;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while (auto* cell = it.Next())
            cells.push_back({cell,*cell,WorkAt(cell->MapCoords&0xffff,static_cast<uint32_t>(cell->MapCoords)>>16)});
        return [this,cells=std::move(cells),decoration=decorativeTerrain_,objects=terrainObjects_,
            structures=structures_,bridges=placedBridges_,ramps=placedRamps_,transactions=rampTransactions_,
            fixedTerrain=frozenTerrainReservations_,
            priorCliffs=beforeCliffs_,priorCliffDecor=beforeCliffDecor_,stamps=cliffStamps_,ground=cliffGroundLevels_,
            exits=plannedCliffExits_,landings=woodBridgeLandings_,landRoutes=protectedLandRouteCells_,
            elevatedRoutes=elevatedHighwayGuides_,random=rng_,priorRoads=dirtRoadsCreated_]() {
            for (const auto& old : cells) {
                *old.cell = old.value;
                WorkAt(old.value.MapCoords&0xffff,static_cast<uint32_t>(old.value.MapCoords)>>16) = old.work;
            }
            decorativeTerrain_=decoration;terrainObjects_=objects;structures_=structures;placedBridges_=bridges;placedRamps_=ramps;
            rampTransactions_=transactions;beforeCliffs_=priorCliffs;beforeCliffDecor_=priorCliffDecor;cliffStamps_=stamps;cliffGroundLevels_=ground;
            frozenTerrainReservations_=fixedTerrain;
            plannedCliffExits_=exits;rng_=random;dirtRoadsCreated_=priorRoads;
            woodBridgeLandings_=landings;protectedLandRouteCells_=landRoutes;elevatedHighwayGuides_=elevatedRoutes;
            connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        };
    };
    const auto restoreWood = paved ? std::nullopt : std::optional{saveWoodTerrain()};
    int attempts=0,wetAttempts=0,examined=0;
    for(const auto& opportunity:opportunities) {
        const bool wetHead=opportunity.first.tile==headBase+1 || opportunity.first.tile==headBase+4;
        if(wetHead && wetAttempts>=3)continue;
        if(++examined>16)break;
        const auto& h=Heads[opportunity.direction];const int crossing=opportunity.length+5;
        const auto& farHead = Heads[h.dx ? 1 : 3];
        const XY nearBank{opportunity.first.x+h.entryX, opportunity.first.y+h.entryY};
        const XY farBank{opportunity.last.x+farHead.entryX, opportunity.last.y+farHead.entryY};
        if (paved ? (!bankAreas.Supports(nearBank) || !bankAreas.Supports(farBank))
                  : (!bankAreas.SupportsWoodBridge(nearBank) || !bankAreas.SupportsWoodBridge(farBank))) {
            DiagLog("BRIDGE-BANK skipped small or artificial support at=%d,%d to=%d,%d",
                nearBank.first,nearBank.second,farBank.first,farBank.second);
            continue;
        }
        const auto detourStarted=GetTickCount64();
        const int detour=BridgeLandDistance(opportunity.first.x+h.entryX-h.dy,opportunity.first.y+h.entryY-h.dx,h.dx,h.dy,crossing);
        profile.detours+=GetTickCount64()-detourStarted;
        if (paved ? (detour >= 0 && detour < crossing + MapGenControls::ElevatedHighwayMinimumSaving)
                  : !SavesTravel(detour,crossing)) {
            DiagLog("BRIDGE-BANK skipped detour at=%d,%d to=%d,%d before=%d crossing=%d",
                nearBank.first,nearBank.second,farBank.first,farBank.second,detour,crossing);
            continue;
        }
        if(attempts >= (opportunity.existingFirst ? 2 : paved ? 1 : 4))break;
        const auto bankStarted = GetTickCount64();
        const ElevatedBridgeHeads heads{{{opportunity.first.x,opportunity.first.y},
            {opportunity.last.x,opportunity.last.y}}};
        const auto fitIslandBank = [&](Snapshot& supported) {
            for (int length : {3,5,8})
                if (StageBridgeSupport(supported,opportunity.last,length)) return true;
            return false;
        };
        if (paved) {
            auto supported = source;
            const bool fits = opportunity.existingFirst ? fitIslandBank(supported)
                : BuildCoastalCliffs(1,-1,-1,48,nullptr,&opportunity.first,nullptr,&supported)
                    && BuildCoastalCliffs(1,-1,-1,48,nullptr,&opportunity.last,nullptr,&supported);
            profile.banks += GetTickCount64()-bankStarted;
            if (!fits) continue;
            profile.attempts = ++attempts;
            if (wetHead) ++wetAttempts;
            HighwayConstruction route;
            const HighwayBridgeDraft banks{supported,heads,route};
            int extraWetShore = 0;
            if (!PlacePreferredElevatedHighway(nullptr,false,nullptr,nullptr,&banks)
                || !preservesChannel(route.terrain,extraWetShore)) continue;
            for (const auto& [at,cell] : supported.cells) {
                const auto& old = source.cells.at(at);
                if (std::tie(cell.tile,cell.sub,cell.level,cell.ramp) != std::tie(old.tile,old.sub,old.level,old.ramp))
                    route.workMarks.insert(at);
            }
            if (!PublishHighwayConstruction(std::move(route))) continue;
            DiagLog("HIGHWAY-%s-BANKS center=%d,%d span=%d wet=%d",opportunity.existingFirst ? "ISLAND" : "RIVER",
                opportunity.first.x+2+h.dx*opportunity.length/2,opportunity.first.y+2+h.dy*opportunity.length/2,
                opportunity.length,opportunity.water);
            return true;
        }
        if (opportunity.existingFirst) {
            auto supported = source;
            const bool fits = fitIslandBank(supported);
            profile.banks += GetTickCount64()-bankStarted;
            if (!fits || !ApplyTerrainConnectionChanges(supported)) continue;
            for (const auto& [at,cell] : supported.cells) {
                const auto& old = source.cells.at(at);
                if (std::tie(old.tile,old.sub,old.level,old.ramp) != std::tie(cell.tile,cell.sub,cell.level,cell.ramp))
                    WorkAt(at.first,at.second).Byte(69) = 1;
            }
        }
        // Only proved island supports reach the live stage. Inland banks
        // still use the existing coastal terrain compiler at both ends.
        ++attempts;wetAttempts+=wetHead;
        profile.attempts=attempts;
        const bool first=opportunity.existingFirst || BuildCoastalCliffs(1,-1,-1,48,nullptr,&opportunity.first)>0;
        const bool last=opportunity.existingFirst || (first && BuildCoastalCliffs(1,-1,-1,48,nullptr,&opportunity.last)>0);
        if (!opportunity.existingFirst) profile.banks+=GetTickCount64()-bankStarted;
        DiagLog("BRIDGE-BANK-TRY paved=0 (%d,%d)-(%d,%d) first=%d last=%d wet=%d",
            opportunity.first.x, opportunity.first.y, opportunity.last.x, opportunity.last.y, first, last, wetHead);
        if(first && last) {
            const auto banks=CaptureTerrainConnections();int extraWetShore=0;
            if(preservesChannel(banks,extraWetShore)) {
                // Build the heads that this support transaction fitted.
                // Nearby spans are still candidates in the ordinary pass.
                PlaceHighWoodBridges(withRoads,false,&heads);
                const bool usedBanks = placedBridges_.size() > originalBridgeCount;
                const auto final=CaptureTerrainConnections();
                if(usedBanks && preservesChannel(final,extraWetShore) && !Check(final).HardErrors()) {
                    DiagLog("WOOD-BRIDGE-BANKS opportunities=%zu attempts=%d water=%d span=%d wet-head=%d extra-wet-shore=%d",opportunities.size(),attempts,opportunity.water,opportunity.length,wetHead,extraWetShore);
                    return true;
                }
            }
        }
        (*restoreWood)();
    }
    DiagLog("WOOD-BRIDGE-BANKS opportunities=%zu attempts=%d built=0",opportunities.size(),attempts);
    return false;
}

RandomMapGenerator::ElevatedBridgeSurvey RandomMapGenerator::SurveyElevatedBridges(
    const MapGenConnections::Snapshot& scene, const std::vector<MapGenConnections::Placement>& images, bool pave, bool pairSites,
    const StartingAreaPlan* plannedStarts, bool decorative) const
{
    using namespace MapGenConnections;
    using namespace MapGenWoodBridges;
    // An outside deck needs a head on this island only.
    const bool islandExitHeads = pave && !pairSites && UsesIslandWaterLayout(config_.landType);
    const bool surveyPonds = pave && !decorative && !plateauPondWater_.empty();
    const bool pondsOnly = !config_.connectivity && !islandExitHeads && !decorative;
    // When only exit heads were requested on an isolated island, keep
    // those heads available and pair just the spans over verified ponds.
    const bool pairOnlyPonds = !config_.connectivity && surveyPonds && !pairSites;
    if ((pondsOnly && !surveyPonds) || (pave ? bridgeSetIndex_ : woodBridgeSetIndex_) < 0
        || ElevatedBridgesDisabled()) return {};
    ElevatedBridgeSurvey survey;
    auto& sites = survey.sites;
    const int headBase = pave ? bridgeSetIndex_ : woodBridgeSetIndex_;
    // Bridgeheads can only use present cells. Index their native image
    // owners in terrain order, keeping the last owner on a shared frame.
    std::vector<int> owners(scene.cells.size(),-1);
    const auto ownerAt = [&](MapGenConnections::TerrainCells::const_iterator cell) {
        return cell == scene.cells.end() ? -1 : owners[cell-scene.cells.begin()];
    };
    std::vector<std::pair<const Placement*,const Shape*>> eligibleWalls;
    for(size_t id=0;id<images.size();++id) {
        const auto& p = images[id];
        const auto& art = scene.shapes.at(p.tile);
        if (p.complete && (art.kind == Kind::Cliff || (art.kind == Kind::WaterCliff && art.slot <= 22)))
            eligibleWalls.emplace_back(&p,&art);
        for (const auto& f : art.frames) {
            const auto cell = scene.cells.find({p.x+f.x,p.y+f.y});
            if (cell != scene.cells.end()) owners[cell-scene.cells.begin()] = static_cast<int>(id);
        }
    }
    std::set<std::tuple<int,int,int,int>> offered;
    for(int direction=0;direction<static_cast<int>(std::size(Heads));++direction) {
        const auto& h=Heads[direction];const auto shape=scene.shapes.find(headBase+h.slot-1);
        if(shape==scene.shapes.end() || shape->second.frames.empty())continue;
        // Every orientation reads the same list of possible bank faces.
        // Water and unrelated images still own their actual footprint.
        for(const auto& [bank,wall] : eligibleWalls) {
            const auto& cliff = *bank;
            const auto& art = *wall;
            for(const auto& port:art.ports)for(const auto& input:shape->second.ports) {
                if(port.dir!=input.dir || port.side!=input.side || !CompatibleCliffPorts(art,port,shape->second,input))continue;
                Placement head{cliff.x+port.x-input.x,cliff.y+port.y-input.y,shape->first,cliff.datum,true};
                if(!offered.emplace(head.x,head.y,head.tile,head.datum).second)continue;
                std::set<XY> footprint;std::set<int> replaced;bool clear=true;
                for(const auto& f:shape->second.frames) {
                    const XY at{head.x+f.x,head.y+f.y};const auto c=scene.cells.find(at);
                    if (c == scene.cells.end() || c->second.ramp || IsStartClearArea(at.first,at.second,plannedStarts)) {
                        clear = false;
                        break;
                    }
                    if (c->second.locked && (!MapGenBridgeTiles::WetHeadChannelFrame(h.slot,f.x,f.y,f.z)
                        || !CanOverflySeaLane(scene,c->second))) {
                        clear = false;
                        break;
                    }
                    footprint.insert(at);
                    const int owner = ownerAt(c);
                    if (owner >= 0) {
                        const auto& p=images[owner];
                        const auto& owned=scene.shapes.at(p.tile);
                        if(!p.complete || p.datum!=head.datum){clear=false;break;}
                        if (owned.kind == Kind::Cliff || (owned.kind == Kind::WaterCliff && owned.slot <= 22)
                            || (pave && owned.kind == Kind::Shore)) replaced.insert(owner);
                        else if (owned.kind != Kind::Water || owned.slot == 7 || owned.slot == 8 || owned.slot == 14) { clear = false; break; }
                    }
                }
                if(!clear || replaced.empty())continue;
                bool wetFace=false,dryFace=false;
                for(int id:replaced) {
                    const auto& old=scene.shapes.at(images[id].tile);
                    wetFace|=old.kind==Kind::WaterCliff;
                    dryFace|=old.kind==Kind::Cliff && old.slot<=22;
                }
                const bool wetHead = h.slot == 2 || h.slot == 5;
                if(wetHead && (!wetFace || dryFace))continue;
                if((h.slot==1 || h.slot==4) && (wetFace || !dryFace))continue;
                std::vector<Placement> removed,shoulders;
                for(int id:replaced) {
                    const auto& p=images[id];removed.push_back(p);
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
                                && cell->second.level == p.datum + 4 && !IsStartClearArea(corner.first,corner.second,plannedStarts)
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
                        // An approach can replace a complete beach image
                        // within the head. An exposed fragment would leave
                        // a missing shore port, so discard it before staging.
                        if (old.kind == Kind::Shore || (old.kind == Kind::WaterCliff && !wetShoulder.count(at))) clear = false;
                        bool adjacent=false;for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)adjacent|=footprint.count({at.first+xx,at.second+yy})!=0;
                        if (!adjacent || IsStartClearArea(at.first,at.second,plannedStarts)) clear = false;
                    }
                }
                // Both approaches need all three walkable lanes on the
                // upper plane. Only paving edits the outside approach row.
                // A required wood bridge can reuse a reserved wheel route.
                for(int lane=-RoadHalfWidth;lane<=RoadHalfWidth;++lane) {
                    const auto c=scene.cells.find(ApproachCell(h,head.x,head.y,0,lane));
                    if (c == scene.cells.end() || c->second.level != head.datum+4 || c->second.ramp
                        || c->second.overlay >= 0 || scene.shapes.count(c->second.tile)
                        || (pave && c->second.locked && !scene.roadShapes.count(c->second.tile))) clear = false;
                }
                for(const auto& f:shape->second.frames) {
                    const XY at{head.x+f.x,head.y+f.y};
                    const auto c=scene.cells.find(at);
                    if (ownerAt(c) >= 0) continue;
                    if(c==scene.cells.end() || scene.shapes.count(c->second.tile)
                        || (c->second.level!=head.datum+f.z && !(f.terrain==11 && c->second.level==head.datum)))clear=false;
                }
                if (clear && pondsOnly) {
                    // At zero inter-island connectivity, only mouths opening
                    // into a confirmed pond are new crossing candidates.
                    clear = false;
                    const int x = head.x+2, y = head.y+2;
                    for (int step = -2; step <= 4 && !clear; ++step) {
                        const XY at{x+step*h.dx,y+step*h.dy};
                        const auto cell = scene.cells.find(at);
                        clear = cell != scene.cells.end() && cell->second.level == head.datum
                            && IsWetSurface(scene,cell->second) && plateauPondWater_.count(at);
                    }
                }
                if(clear)sites.push_back({head,direction,std::move(removed),std::move(shoulders)});
            }
        }
    }
    if (!pairSites && !pairOnlyPonds) return survey;
    using Banks = std::pair<const PlateauWaterContact*, const PlateauWaterContact*>;
    std::vector<Banks> valleys;
    if (!decorative) for (const auto& a : plateauWaterContacts_) for (const auto& b : plateauWaterContacts_) {
        if (a.bank == 0 && b.bank == 1 && a.Opposes(b))
            valleys.emplace_back(&a, &b);
    }
    std::map<const PlateauWaterContact*, std::set<XY>> bankFaces;
    for (const auto& valley : valleys) for (const auto* bank : {valley.first, valley.second}) {
        auto faces = bankFaces.emplace(bank, std::set<XY>{});
        if (!faces.second) continue;
        for (const auto& wall : bank->wall) for (const auto& frame : scene.shapes.at(wall.tile).frames)
            faces.first->second.emplace(wall.x + frame.x, wall.y + frame.y);
    }
    const auto touchesBank = [&](const ElevatedBridgeSite& site, const PlateauWaterContact& bank) {
        const auto& faces = bankFaces.at(&bank);
        return std::any_of(site.removed.begin(), site.removed.end(), [&](const Placement& old) {
            return std::any_of(scene.shapes.at(old.tile).frames.begin(), scene.shapes.at(old.tile).frames.end(), [&](const Frame& frame) {
                return faces.count({old.x + frame.x, old.y + frame.y}) != 0;
            });
        });
    };
    // A native deck has one axis and a fixed height. Index the reverse
    // heads by that line, then inspect only those within overlay reach.
    using Line = std::tuple<bool,int,int>;
    using Station = std::pair<int,size_t>;
    std::map<Line,std::vector<Station>> reverseHeads;
    for (size_t id = 0; id < sites.size(); ++id) {
        const auto& site = sites[id];
        const auto& head = Heads[site.direction];
        if (head.dx + head.dy >= 0) continue;
        const bool alongX = head.dx != 0;
        reverseHeads[{alongX, site.head.datum, alongX ? site.head.y : site.head.x}].emplace_back(
            alongX ? site.head.x : site.head.y, id);
    }
    for (auto& entry : reverseHeads) std::sort(entry.second.begin(),entry.second.end());
    auto& plans = survey.layouts;
    for (size_t a = 0; a < sites.size(); ++a) {
        const auto& first = sites[a];
        const auto& h = Heads[first.direction];
        if (h.dx + h.dy != 1) continue;
        const bool alongX = h.dx != 0;
        const int firstStation = alongX ? first.head.x : first.head.y;
        const auto line = reverseHeads.find({alongX,first.head.datum,alongX ? first.head.y : first.head.x});
        if (line == reverseHeads.end()) continue;
        const bool wetHead = h.slot == 2 || h.slot == 5;
        const auto& peers = line->second;
        const int minDistance = decorative ? 2+2*DecorativeStubMinimum+DecorativeGapMinimum : wetHead ? 3 : 5;
        const int maxDistance = 2 + (decorative ? DecorativeSpanMaximum : MaxOverlayCells);
        for (auto peer = std::lower_bound(peers.begin(),peers.end(),Station{firstStation + minDistance, 0});
            peer != peers.end() && peer->first <= firstStation + maxDistance; ++peer) {
            const size_t b = peer->second;
            const auto& last = sites[b];
            const auto& farHead = Heads[last.direction];
            const XY nearEntry{first.head.x+h.entryX,first.head.y+h.entryY};
            const XY farEntry{last.head.x+farHead.entryX,last.head.y+farHead.entryY};
            const bool permitted = AllowsIslandCrossing(nearEntry,farEntry);
            if (decorative) {
                const int nearIsland = SourceIslandAt(nearEntry), farIsland = SourceIslandAt(farEntry);
                if (permitted || !nearIsland || !farIsland || nearIsland == farIsland) continue;
            } else if (!permitted) continue;
            const int length = peer->first - firstStation - 2;
            bool flat = true;
            bool pond = false;
            int water = 0;
            for (int u = 0; u < length && flat; ++u) {
                const XY center{first.head.x+2+h.dx*u,first.head.y+2+h.dy*u};
                const int wetRows = water;
                flat = SurveyBridgeDeckRow(scene,center,h,first.head.datum,u == 0,water);
                if (flat && surveyPonds && !pond && water > wetRows) pond = plateauPondWater_.count(center) != 0;
            }
            // A one-cell span can lie entirely on the low frame of a wet head.
            // Its two side shoulders and the final river proof validate the bed.
            if (!flat || ((pondsOnly || pairOnlyPonds) && !pond)) continue;
            if (!water && wetHead) water = 1;
            if (length < 3 && !water) continue;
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
            plans.push_back({static_cast<int>(a), static_cast<int>(b), length, rank, water, banks, pond});
        }
    }
    std::sort(plans.begin(), plans.end(), [](const ElevatedBridgeLayout& a, const ElevatedBridgeLayout& b) {
        if (bool(a.banks.first) != bool(b.banks.first)) return a.banks.first != nullptr;
        return std::tie(a.rank, a.a, a.b) < std::tie(b.rank, b.a, b.b);
    });
    return survey;
}

namespace
{
    struct ScenicBridgeArm {
        MapGenConnections::XY bank;
        int length, outward;
    };

    void AddScenicBridgePiers(MapGenConnections::Snapshot& scene, bool alongX, int datum,
        const ScenicBridgeArm first, int gap, const ScenicBridgeArm* opposite = nullptr)
    {
        using namespace MapGenConnections;
        using namespace MapGenBridgeTiles;
        std::array<const Shape*,5> variants{};
        const int base = PavedPierOffset(alongX)+1;
        for (const auto& [tile,shape] : scene.shapes)
            if (shape.pavedBridge && shape.slot >= base && shape.slot < base+static_cast<int>(variants.size()))
                variants[shape.slot-base] = &shape;
        const auto step = [&](XY at,int offset) -> XY {
            return {at.first+alongX*offset,at.second+!alongX*offset};
        };
        const auto station = [&](XY at) { return alongX ? at.first : at.second; };
        const uint32_t seed = scene.pierSeed ^ static_cast<uint32_t>(first.bank.first)*0x9e3779b9u
            ^ static_cast<uint32_t>(first.bank.second)*0x85ebca6bu ^ (alongX ? 0x41u : 0x93u);
        constexpr int MinimumSpacing = 12, MaximumSpacing = 20;
        const int spacing = MinimumSpacing+static_cast<int>((seed^(seed>>16))%(MaximumSpacing-MinimumSpacing+1));
        const int minimumSpacing = (std::max)(MinimumSpacing,spacing-2);
        std::set<int> placed;
        const auto fit = [&](XY at,int variant) {
            if (!variants[variant]) return false;
            const int row = station(at);
            const auto nearest = placed.lower_bound(row);
            if ((nearest != placed.end() && *nearest-row < minimumSpacing)
                || (nearest != placed.begin() && row-*std::prev(nearest) < minimumSpacing)) return false;
            const auto edits = FitPavedPierAt(scene,*variants[variant],at,alongX,datum,true);
            if (edits.empty()) return false;
            for (const auto& [xy,cell] : edits) scene.cells.at(xy) = cell;
            placed.insert(row);
            return true;
        };
        const auto fitNear = [&](XY origin,int outward,int target,int lastRow,int variant,
            std::optional<int> previous) -> std::optional<int> {
            const int upper = previous && target <= *previous+MaximumSpacing
                ? (std::min)(lastRow,*previous+MaximumSpacing) : lastRow;
            for (const int offset : {0,1,-1,2,-2,3,-3}) {
                const int row = target+offset;
                if (row >= 3 && row <= upper && fit(step(origin,row*outward),variant)) return row;
            }
            return {};
        };
        for (const auto* arm : {&first,opposite}) {
            if (!arm) continue;
            const auto terminal = step(arm->bank,(arm->length-1)*arm->outward);
            const uint32_t sideSeed = seed^static_cast<uint32_t>(station(terminal))*0xc2b2ae35u;
            // A single-sided pier is itself the native break. Its high
            // frames take the old break overlay's place and face the bank.
            const bool offersBreakPier = arm->length >= 4 && ((sideSeed^(sideSeed>>16))&1);
            const int breakVariant = arm->outward > 0 ? 2 : 1;
            const bool roomForBoth = arm->length >= 2*minimumSpacing;
            const bool brokenPier = offersBreakPier && roomForBoth && fit(terminal,breakVariant);
            // Start at the actual broken pier when it exists. An interval
            // measured from the bank can leave a long unsupported tail.
            const XY origin = brokenPier ? terminal : arm->bank;
            const int outward = brokenPier ? -arm->outward : arm->outward;
            const int lastIntact = arm->length-(brokenPier ? 4 : 3);
            std::optional<int> previous;
            if (brokenPier) previous = 0;
            for (int target = (std::min)(spacing-!brokenPier,lastIntact); lastIntact >= 3 && target <= lastIntact;) {
                const auto installed = fitNear(origin,outward,target,lastIntact,0,previous);
                if (installed) previous = installed;
                target = installed.value_or(target)+spacing;
            }
            // A short deck still has a native break overlay. Give a useful
            // intact support priority when both kinds cannot stay spaced.
            if (offersBreakPier && !roomForBoth) fit(terminal,breakVariant);
        }
        const auto terminal = step(first.bank,(first.length-1)*first.outward);
        // Continue from the last fitted support, including when the break
        // is an overlay several cells beyond it. Carry each fitted station
        // forward so a native footprint shifted for clearance does not
        // make the next interval visibly longer or shorter.
        const int lastRow = gap-2;
        if (lastRow < 3) return;
        std::optional<int> previous;
        for (const int support : placed) {
            const int row = (support-station(terminal))*first.outward;
            if (row <= 0 && (!previous || row > *previous)) previous = row;
        }
        for (int target = std::clamp(previous.value_or(0)+spacing,3,lastRow); target <= lastRow;) {
            const uint32_t key = seed ^ static_cast<uint32_t>(station(terminal)+target*first.outward)*0x7feb352du;
            const int variant = 3+static_cast<int>((key^(key>>15)^(key>>26))&1);
            auto installed = fitNear(terminal,first.outward,target,lastRow,variant,previous);
            if (!installed) installed = fitNear(terminal,first.outward,target,lastRow,7-variant,previous);
            if (installed) previous = installed;
            target = installed.value_or(target)+spacing;
        }
    }
}

bool MapGenConnections::StageDecorativeElevatedDeck(Snapshot& trial, XY first, bool alongX, int length, int datum)
{
    using namespace MapGenWoodBridges;
    if (length < 2*DecorativeStubMinimum+DecorativeGapMinimum || length > DecorativeSpanMaximum) return false;
    // Find continuous open water between the two stubs. The middle of
    // the geometric span can lie on a sandbar, so place the native break
    // transitions around a verified stretch of water.
    const int minimum = (std::max)(DecorativeGapMinimum,length-2*MaxOverlayCells);
    const int maximum = (std::min)(DecorativeGapMaximum,length-2*DecorativeStubMinimum);
    if (minimum > maximum) return false;
    const int preferred = std::clamp(length/4,minimum,maximum);
    const auto at = [&](int station,int lane = 0) -> XY {
        return {first.first+(alongX ? station : lane),first.second+(alongX ? lane : station)};
    };
    std::vector<int> dry(length+1);
    for (int station = 0; station < length; ++station) {
        bool wet = true;
        for (int lane = -1; lane <= 1; ++lane) {
            const auto cell = trial.cells.find(at(station,lane));
            if (cell == trial.cells.end() || cell->second.level != datum || cell->second.ramp || cell->second.overlay >= 0
                || !IsWetSurface(trial,cell->second) || HighBridgeObjectAt(trial,cell->first)) wet = false;
        }
        dry[station+1] = dry[station]+!wet;
    }
    std::vector<int> gaps;
    for (int gap = minimum; gap <= maximum; ++gap) gaps.push_back(gap);
    std::stable_sort(gaps.begin(),gaps.end(),[&](int a,int b) {
        return std::abs(a-preferred) < std::abs(b-preferred);
    });
    for (const int gap : gaps) {
        const int lower = (std::max)(DecorativeStubMinimum,length-gap-MaxOverlayCells);
        const int upper = (std::min)(MaxOverlayCells,length-gap-DecorativeStubMinimum);
        int start = -1;
        for (int station = lower; station <= upper; ++station)
            if (dry[station] == dry[station+gap] && (start < 0
                || std::abs(2*station+gap-length) < std::abs(2*start+gap-length))) start = station;
        if (start < 0) continue;
        auto staged = trial;
        if (!StageElevatedDeck(staged,first,alongX,start,datum,true)
            || !StageElevatedDeck(staged,at(start+gap),alongX,length-start-gap,datum,true)) continue;
        const auto damage = MapGenBridgeTiles::HighDamage(alongX,true);
        staged.cells.at(at(start-1)).overlayData = damage.nearEnd;
        staged.cells.at(at(start+gap)).overlayData = damage.farEnd;
        staged.scenicHighwayDecks.insert(at(start-1));
        staged.scenicHighwayDecks.insert(at(start+gap));
        const ScenicBridgeArm opposite{at(length-1),length-start-gap,-1};
        AddScenicBridgePiers(staged,alongX,datum,{first,start,1},gap,&opposite);
        trial = std::move(staged);
        return true;
    }
    return false;
}

bool RandomMapGenerator::StageElevatedHeads(const MapGenConnections::Snapshot& scene,
    const std::vector<const ElevatedBridgeSite*>& sites,
    MapGenConnections::Snapshot& trial) const
{
    using namespace MapGenConnections;
    std::vector<Placement> removed, added;
    std::vector<XY> wetFeet;
    for (const auto* site : sites) {
        removed.insert(removed.end(),site->removed.begin(),site->removed.end());
        added.push_back(site->head);
        added.insert(added.end(),site->shoulders.begin(),site->shoulders.end());
        const auto& head = scene.shapes.at(site->head.tile);
        for (const auto& frame : head.frames) {
            if (!MapGenBridgeTiles::WetHeadChannelFrame(head.slot,frame.x,frame.y,frame.z)) continue;
            const XY at{site->head.x+frame.x,site->head.y+frame.y};
            const auto found = scene.cells.find(at);
            if (found != scene.cells.end() && CanOverflySeaLane(scene,found->second)) wetFeet.push_back(at);
        }
    }
    if (wetFeet.empty()) return StageReplacement(scene,removed,added,trial);

    // Only the wet row of the head can replace the sea-lane surface.
    // Leave ramp, road and starting-area reservations untouched.
    auto editable = scene;
    for (const auto at : wetFeet) editable.cells.at(at).locked = false;
    if (!StageReplacement(editable,removed,added,trial)) return false;
    for (const auto at : wetFeet) trial.cells.at(at).locked = true;
    return true;
}

bool RandomMapGenerator::StageElevatedBridge(const MapGenConnections::Snapshot& scene,
    const ElevatedBridgeSite& a, const ElevatedBridgeSite& b, int length, bool pave,
    MapGenConnections::Snapshot& trial) const
{
    const auto& direction = MapGenWoodBridges::Heads[a.direction];
    if (!StageElevatedHeads(scene,{&a,&b},trial)) return false;
    return StageElevatedDeck(trial, {a.head.x+2, a.head.y+2}, direction.dx != 0, length, a.head.datum, pave);
}

std::map<MapGenConnections::XY, MapGenConnections::Cell> MapGenConnections::FitPavedPierAt(
    const Snapshot& scene, const Shape& pier, XY center, bool alongX, int datum, bool allowSeaLaneBypass)
{
    const int variant = pier.slot-1-MapGenBridgeTiles::PavedPierOffset(alongX);
    if (!pier.pavedBridge || variant < 0 || variant > 4) return {};
    const auto at = [&](int row, int lane) -> XY {
        return {center.first+(alongX ? row : lane),center.second+(alongX ? lane : row)};
    };
    const auto clearWater = [&](XY xy) {
        const auto found = scene.cells.find(xy);
        if (found == scene.cells.end()) return false;
        const auto& c = found->second;
        const auto shape = scene.shapes.find(c.tile);
        return c.level == datum && !c.ramp && shape != scene.shapes.end() && shape->second.kind == Kind::Water
            && shape->second.slot != 7 && shape->second.slot != 8 && shape->second.slot != 14;
    };
    const auto overlay = MapGenBridgeTiles::HighOverlay(alongX,true);
    const int intact = MapGenBridgeTiles::PavedPierIntactSide(pier.slot-1,alongX);
    const bool wreck = MapGenBridgeTiles::BrokenPavedPier(pier.slot-1,alongX);
    const auto fitsDeck = [&](int row) {
        const auto cell = scene.cells.find(at(row,0));
        return cell != scene.cells.end() && cell->second.level == datum && cell->second.overlay == overlay
            && cell->second.overlayData == MapGenBridgeTiles::IntactHighFrame(alongX);
    };
    if (!wreck && !fitsDeck(intact ? intact : 1)) return {};
    if (intact) {
        const auto broken = scene.cells.find(at(-intact,0));
        if (broken == scene.cells.end() || broken->second.overlay >= 0) return {};
    }
    // The pier occupies two stations and five lanes. Keep a continuous band
    // of water beside it so it cannot dam a narrow channel.
    bool bypass[2]{true,true};
    for (int lane = -3; lane <= 3; ++lane) {
        bypass[0] &= clearWater(at(-1,lane));
        bypass[1] &= clearWater(at(2,lane));
    }
    if (!bypass[0] && !bypass[1]) return {};
    // An open-sea exit can cross the wide buffer used to separate islands.
    // Where a reserved cell is touched, prove a two-cell passage around the
    // whole footing. A river or narrow passage keeps its original locks.
    bool wideBypass = allowSeaLaneBypass && bypass[0] && bypass[1];
    if (wideBypass) {
        for (int lane : {-4,-3,3,4}) for (int row = -1; row <= 2; ++row)
            wideBypass &= clearWater(at(row,lane));
    }
    const auto origin = at(0,-2);
    const auto breakArt = MapGenBridgeTiles::HighDamage(alongX,true);
    const int openWater = WaterFillTile(scene);
    std::set<std::tuple<int,int,int>> waterImages;
    std::map<XY,Cell> edits;
    for (const auto& frame : pier.frames) {
        const XY xy{origin.first+frame.x,origin.second+frame.y};
        if (!clearWater(xy) || HighBridgeObjectAt(scene,xy)) return {};
        auto cell = scene.cells.at(xy);
        if ((cell.reservedSeaLane && !wideBypass) || cell.waterfallPlane) return {};
        const int breakFrame = intact < 0 ? breakArt.nearEnd : breakArt.farEnd;
        const bool replacesBreak = intact && xy == center && cell.overlayData == breakFrame;
        const bool supportedOverlay = cell.overlay == overlay
            && (cell.overlayData == MapGenBridgeTiles::IntactHighFrame(alongX) || replacesBreak);
        if (cell.overlay >= 0 && (wreck || !supportedOverlay)) return {};
        const auto& water = scene.shapes.at(cell.tile);
        if (water.frames.size() > 1) {
            const auto native = std::find_if(water.frames.begin(),water.frames.end(),
                [&](const Frame& part) { return part.sub == cell.sub; });
            if (native == water.frames.end() || openWater < 0) return {};
            const XY anchor{xy.first-native->x,xy.second-native->y};
            if (waterImages.emplace(anchor.first,anchor.second,cell.tile).second) {
                // Replacing one frame must leave the rest of its original
                // water image complete. Restore the other parts to native
                // single-cell water and retain their deck overlays.
                for (const auto& part : water.frames) {
                    const XY at{anchor.first+part.x,anchor.second+part.y};
                    const auto found = scene.cells.find(at);
                    if (found == scene.cells.end()) {
                        if (OutsideMap(scene,at)) continue;
                        return {};
                    }
                    auto surface = found->second;
                    if (surface.tile != cell.tile || surface.sub != part.sub || surface.level != datum
                        || surface.ramp || surface.waterfallPlane) return {};
                    surface.tile = openWater;
                    surface.sub = 0;
                    edits.emplace(at,surface);
                }
            }
        }
        cell.tile = pier.tile;
        cell.sub = frame.sub;
        cell.level = datum+frame.z;
        cell.ramp = frame.ramp;
        cell.locked = true;
        // Keep an overlay on the native lower row only when that row
        // already carries the adjoining intact deck.
        if (frame.z) { cell.overlay = -1; cell.overlayData = 0; }
        edits.insert_or_assign(xy,cell);
    }
    return edits;
}

bool MapGenConnections::StageElevatedDeck(Snapshot& trial, XY first, bool alongX, int length, int datum, bool paved,
                                           bool openFirst, bool openLast, int* paintedLength)
{
    if (length <= 0 || (openFirst && openLast) || (!openFirst && !openLast && length > MapGenWoodBridges::MaxOverlayCells)) return false;
    const int dx = alongX, dy = !alongX;
    int seaGap = 0;
    const XY last{first.first+dx*(length-1), first.second+dy*(length-1)};
    if (openFirst && (!paved || !PavedScenicBridgeLeavesMap(trial,first,alongX,-1,datum))) return false;
    if (openLast && (!paved || !PavedScenicBridgeLeavesMap(trial,last,alongX,1,datum))) return false;
    if (openFirst || openLast) {
        const auto outside = openFirst ? first : last;
        const auto bank = openFirst ? last : first;
        const int inward = openFirst ? 1 : -1;
        int clear = 0;
        for (; clear < length; ++clear) {
            const XY row{outside.first+dx*inward*clear,outside.second+dy*inward*clear};
            if (!OpenScenicBridgeWater(trial,row,alongX,datum,true)) break;
        }
        // Leave at least two open rows beyond the native break. On a wide
        // sea, the intact approach and break remain visible from the bank.
        if (clear < 3 || length < 5) return false;
        const int reach = 16+(7*bank.first+11*bank.second)%9;
        const int minimumGap = length >= 12 && clear >= 6 ? 5 : 2;
        const int gap = (std::min)(clear-1,(std::max)(minimumGap,length-reach));
        seaGap = gap;
        if (openFirst) {
            first.first += dx*gap;
            first.second += dy*gap;
        }
        length -= gap;
    }
    const int wooden = alongX ? MapGenBridgeTiles::WoodHighX : MapGenBridgeTiles::WoodHighY;
    struct DeckCell { Cell* cell; bool center, submerged, broken; };
    std::vector<DeckCell> deck;
    deck.reserve(3*length);
    for (int station = 0; station < length; ++station) {
        const XY center{first.first + dx * station, first.second + dy * station};
        if (HighBridgeObjectAt(trial, {center.first - MapGenBridgeTiles::HighDeckObjectOffset,
                                      center.second - MapGenBridgeTiles::HighDeckObjectOffset})) return false;
        for (int lane = -1; lane <= 1; ++lane) {
            const XY at{center.first + dy * lane, center.second + dx * lane};
            const auto found = trial.cells.find(at);
            if (found == trial.cells.end()) {
                if ((openFirst || openLast) && OutsideMap(trial, at)) continue;
                return false;
            }
            auto& cell = found->second;
            if (!BridgeDeckCellAvailable(trial,cell,datum) || HighBridgeObjectAt(trial, at)
                || MapGenConnections::TerrainViewBlocked(trial,at,datum+4)) return false;
            // Cliff filler exposed by a deck needs its true water surface.
            const bool submerged = !trial.shapes.count(cell.tile) && IsCliffBackCovered(trial,at)
                && TouchesOrdinaryWater(trial,at,datum);
            if (submerged && (cell.locked || cell.waterfallPlane)) return false;
            deck.push_back({&cell,lane == 0,submerged,(openFirst && station == 0) || (openLast && station == length-1)});
        }
    }
    const int water = WaterFillTile(trial);
    if (water < 0 && std::any_of(deck.begin(),deck.end(),[](const DeckCell& part) { return part.submerged; })) return false;
    if (openFirst || openLast) {
        const XY broken = openFirst ? first : XY{first.first+dx*(length-1),first.second+dy*(length-1)};
        trial.scenicHighwayDecks.insert(broken);
    }
    for (const auto& part : deck) {
        auto& cell = *part.cell;
        if (part.submerged) {
            cell.tile = water;
            cell.sub = 0;
            cell.sand = false;
        }
        cell.locked = true;
        cell.reservedSeaLane = cell.reservedLandRoute = false;
        if (part.center) {
            cell.overlay = paved ? MapGenBridgeTiles::ToPaved(wooden) : wooden;
            const auto breakArt = MapGenBridgeTiles::HighDamage(alongX,true);
            cell.overlayData = part.broken ? (openFirst ? breakArt.farEnd : breakArt.nearEnd)
                : MapGenBridgeTiles::IntactHighFrame(alongX);
        }
    }
    if (openFirst || openLast) {
        const XY bank = openFirst ? last : first;
        AddScenicBridgePiers(trial,alongX,datum,{bank,length,openFirst ? -1 : 1},seaGap);
    }
    if (paintedLength) *paintedLength = length;
    return true;
}

bool RandomMapGenerator::RepairElevatedBridgeShoulders(MapGenConnections::Snapshot& trial,
    MapGenConnections::Audit& audit, const std::vector<const ElevatedBridgeSite*>& sites) const
{
    using namespace MapGenConnections;
    using namespace MapGenWoodBridges;
    // The five-cell heads often cut across a two-cell native cliff run.
    // Close only their local cliff terminals through the shared native
    // repair transactions; the three bridge lanes are already locked.
    bool repairedShoulders = false;
    for (const auto* site : sites) {
        const auto& h = Heads[site->direction];
        if (audit.HardErrors()) repairedShoulders |= RefitDryBridgeShoulder(trial, audit, site->head, h,
            shoreTileIndex_, site->removed);
        if (audit.Count("cliff_port") && (StraightenWetBridgeShoulder(trial, audit, site->head, h, waterCliffsIndex_, WaterFillTile())
            || RefitWetBridgeShoulder(trial, audit, site->head, h, shoreTileIndex_, waterCliffsIndex_, WaterFillTile()))) {
            repairedShoulders = true;
            DiagLog("ELEVATED-BRIDGE refit wet shoulder at=%d,%d", site->head.x, site->head.y);
        }
    }
    if (audit.Count("cliff_port") || audit.Count("unpainted_height_edge")) {
        for (const auto* site : sites)
            for (const auto& frame : trial.shapes.at(site->head.tile).frames)
                trial.cells.at({site->head.x + frame.x, site->head.y + frame.y}).locked = true;
        // Only the two head replacements opened cliff ports. Fit their
        // neighbours in small windows and check the joined map once.
        // The head frames and the three bridge lanes stay reserved.
        for (const auto* site : sites) {
            const auto& head = site->head;
            const auto& shape = trial.shapes.at(head.tile);
            const int left = head.x - ShoulderRepairMargin, top = head.y - ShoulderRepairMargin;
            const int right = head.x + shape.width + ShoulderRepairMargin, bottom = head.y + shape.height + ShoulderRepairMargin;
            const bool needsRepair = std::any_of(audit.issues.begin(),audit.issues.end(),[&](const Issue& issue) {
                return issue.hard && (issue.code == "cliff_port" || issue.code == "unpainted_height_edge")
                    && issue.x >= left && issue.x <= right && issue.y >= top && issue.y <= bottom;
            });
            if (!needsRepair) continue;
            auto local = Crop(trial,left,top,right,bottom);
            const auto repair = Repair(local, 160, 8, RepairScope::Cliffs);
            if (!repair.accepted) continue;
            for (const auto& cell : local.cells) trial.cells.at(cell.first) = cell.second;
            repairedShoulders = true;
        }
        if (repairedShoulders) audit = Check(trial);
    }
    return repairedShoulders;
}

RandomMapGenerator::WoodBridgeFit RandomMapGenerator::ProveElevatedWoodBridge(
    const MapGenConnections::Snapshot& scene, const ElevatedBridgeSurvey& survey,
    const ElevatedBridgeLayout& plan, MapGenConnections::Snapshot& trial, std::set<MapGenConnections::XY>& bankRouteCells) const
{
    using namespace MapGenConnections;
    using namespace MapGenWoodBridges;
    const auto& a = survey.sites[plan.a];
    const auto& b = survey.sites[plan.b];
    const auto& h = Heads[a.direction];
    const auto visible = [&](const Snapshot& terrain) {
        return BridgeSpanVisible(a.head.x+2-h.dy,a.head.y+2-h.dx,h.dx,h.dy,plan.length,a.head.datum+4,&terrain);
    };
    if (!visible(scene)) return WoodBridgeFit::Visibility;
    if (!StageElevatedBridge(scene,a,b,plan.length,false,trial)) return WoodBridgeFit::Footprint;
    auto audit = Check(trial);
    const bool repaired = audit.HardErrors() && RepairElevatedBridgeShoulders(trial,audit,{&a,&b});
    if (audit.HardErrors()) {
        const auto first = std::find_if(audit.issues.begin(),audit.issues.end(),[](const Issue& i) { return i.hard; });
        DiagLog("WOOD-BRIDGE rejected heads=(%d,%d)-(%d,%d) code=%s xy=%d,%d",
            a.head.x,a.head.y,b.head.x,b.head.y,first->code.c_str(),first->x,first->y);
        return WoodBridgeFit::Connections;
    }
    const bool keepsWater = WaterLandformsIntact(trial);
    if (!keepsWater || !PreservesLandAccess(scene,trial)) {
        if (!keepsWater && plateauWaterContactsAssembled_) PlateauWaterContactsIntact(trial,"bridge-preview");
        DiagLog("WOOD-BRIDGE rejected heads=(%d,%d)-(%d,%d) code=%s",
            a.head.x,a.head.y,b.head.x,b.head.y,keepsWater ? "land-access" : "water-landform");
        return WoodBridgeFit::Connections;
    }
    if (repaired && !visible(trial)) return WoodBridgeFit::Visibility;
    if (plan.banks.first) {
        // Each landing must reach its own original highland with every
        // bridge deck and bridgehead taken out of the walking graph.
        auto blocked = OccupiedLandCells(trial);
        for (const auto& entry : trial.cells) {
            const auto& at = entry.first;
            const auto shape = trial.shapes.find(entry.second.tile);
            if ((shape != trial.shapes.end() && (shape->second.kind == Kind::HighBridge || shape->second.kind == Kind::WaterBridge))
                || MapGenBridgeTiles::Low(entry.second.overlay)
                || IsHighWoodBridgeClearance(at.first, at.second)) blocked.insert(at);
        }
        for (int u = 0; u < plan.length; ++u) for (int lane = -1; lane <= 1; ++lane)
            blocked.emplace(a.head.x + 2 + h.dx * u + h.dy * lane, a.head.y + 2 + h.dy * u + h.dx * lane);
        const auto connect = [&](const ElevatedBridgeSite& site, const PlateauWaterContact& bank) {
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
            DiagLog("WOOD-BRIDGE rejected heads=(%d,%d)-(%d,%d) code=valley-bank-access",a.head.x,a.head.y,b.head.x,b.head.y);
            return WoodBridgeFit::Connections;
        }
    }
    return WoodBridgeFit::Accepted;
}

void RandomMapGenerator::PlaceHighWoodBridges(bool withRoads, bool planBanks,
    const ElevatedBridgeHeads* selectedHeads, bool required)
{
    using namespace MapGenConnections;
    using namespace MapGenWoodBridges;
    if (!cellSlots_ || !config_.connectivity || woodBridgeSetIndex_ < 0 || ElevatedBridgesDisabled()) return;
    const int density=config_.connectivity;
    const int bridgeLimit=(std::max)(1,(size_.mapWidth*size_.mapHeight*density+249999)/250000);
    if (!required && placedBridges_.size() >= static_cast<size_t>(bridgeLimit)) return;
    withRoads=withRoads && config_.roadDensity>0;
    auto scene=CaptureTerrainConnections();const auto original=Check(scene);
    if(original.HardErrors())return;
    const auto survey = SurveyElevatedBridges(scene, original.pieces, false);
    const auto& sites = survey.sites;
    const auto& plans = survey.layouts;
    const auto banks = plans.empty() ? BridgeBankAreas(Snapshot{}) : MeasureBridgeBanks(scene);
    if (selectedHeads) {
        const auto available = [&](XY at) {
            return std::any_of(sites.begin(),sites.end(),[&](const ElevatedBridgeSite& site) {
                return at == XY{site.head.x,site.head.y};
            });
        };
        DiagLog("ISLAND-ELEVATED-BUILD from=%d,%d to=%d,%d available=%d,%d",
            (*selectedHeads)[0].first,(*selectedHeads)[0].second,(*selectedHeads)[1].first,(*selectedHeads)[1].second,
            available((*selectedHeads)[0]),available((*selectedHeads)[1]));
    }
    const int quota = selectedHeads ? 1 : bridgeLimit-static_cast<int>(placedBridges_.size());
    int built=0,stageRejected=0,auditRejected=0,roadsRejected=0,wetPlans=0;bool plannedBanks=false,wetBuilt=false;
    int viewRejected = 0, detourRejected = 0, hutsRejected = 0;
    for(const auto& plan:plans) {
        if(!plan.water && !plannedBanks) {
            plannedBanks=true;
            if(planBanks && !wetBuilt && PlanWaterBridgeBanks(withRoads))return;
        }
        if(built>=quota)break;const auto& a=sites[plan.a];const auto& b=sites[plan.b];const auto& h=Heads[a.direction];
        const auto& farHead = Heads[b.direction];
        if (selectedHeads && *selectedHeads != ElevatedBridgeHeads{{{a.head.x,a.head.y},{b.head.x,b.head.y}}}) continue;
        if (!banks.SupportsWoodBridge({a.head.x+h.entryX, a.head.y+h.entryY})
            || !banks.SupportsWoodBridge({b.head.x+farHead.entryX, b.head.y+farHead.entryY})) continue;
        const int cx=a.head.x+2+h.dx*plan.length/2,cy=a.head.y+2+h.dy*plan.length/2;
        if (selectedHeads && !required && !plan.water) continue;
        const uint32_t rank=CoordHash(cx/8,cy/8,config_.mapRngSeed^0xA16B21Du);
        // Actual water crossings already compete for a scarce legal bank
        // pair. Connectivity controls their quota and spacing, without a
        // second random rejection of an otherwise useful crossing.
        if (!required && !plan.water && rank%100 >= static_cast<unsigned>(density)) continue;
        bool spaced=true;for(const auto& prior:placedBridges_)if(std::abs(prior.X-cx)<30+100-density && std::abs(prior.Y-cy)<30+100-density)spaced=false;
        if (!required && !spaced) continue;
        const int crossing = plan.length+5;
        // The island planner already checked that these two approaches
        // belong to different live wheel components. Optional crossings
        // still need to demonstrate a useful shortcut.
        const int detour = required ? -1
            : BridgeLandDistance(a.head.x+h.entryX-h.dy,a.head.y+h.entryY-h.dx,h.dx,h.dy,crossing);
        if (!SavesTravel(detour,crossing)) { ++detourRejected; continue; }
        Snapshot trial;
        std::set<XY> bankRouteCells;
        const auto fit = ProveElevatedWoodBridge(scene,survey,plan,trial,bankRouteCells);
        if (fit == WoodBridgeFit::Visibility) { ++viewRejected; continue; }
        if (fit == WoodBridgeFit::Footprint) { ++stageRejected; continue; }
        if (fit == WoodBridgeFit::Connections) { ++auditRejected; continue; }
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
        const auto firstEnd = WoodBridgeRepairEnd(a.head, Heads[a.direction]);
        const auto lastEnd = WoodBridgeRepairEnd(b.head, Heads[b.direction]);
        hutsRejected += 2 - PlaceBridgeRepairHuts({firstEnd,lastEnd});
        if (required) {
            protectedLandRouteCells_.insert(firstEnd.center);
            protectedLandRouteCells_.insert(lastEnd.center);
        }
        scene=CaptureTerrainConnections();++built;wetBuilt|=plan.water>0;
        DiagLog("WOOD-BRIDGE (%d,%d)-(%d,%d) overlay-cells=%d level=%d",a.head.x,a.head.y,b.head.x,b.head.y,plan.length,a.head.datum);
        if (plan.banks.first) DiagLog("WOOD-BRIDGE-VALLEY center=%d,%d wet=%d dry-approaches=%zu", cx, cy, plan.water, bankRouteCells.size());
        DiagLog("WOOD-BRIDGE-BENEFIT before=%d crossing=%d saved=%d",detour,crossing,detour>=0?detour-crossing:-1);
    }
    if(planBanks && !wetBuilt && !plannedBanks && PlanWaterBridgeBanks(withRoads))return;
    if (built) ProtectWoodBridgeLandings();
    for(const auto& plan:plans)wetPlans+=plan.water>0;
    DiagLog("WOOD-BRIDGES sites=%zu plans=%zu wet=%d built=%d quota=%d rejected-stage=%d audit=%d roads=%d view=%d detour=%d no-hut=%d",
        sites.size(), plans.size(), wetPlans, built, quota, stageRejected, auditRejected, roadsRejected,
        viewRejected, detourRejected, hutsRejected);
}
