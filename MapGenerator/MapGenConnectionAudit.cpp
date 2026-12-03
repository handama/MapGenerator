#include "pch.h"
#include "MapGen.h"
#include "MapGenOre.h"
#include "MapGenConnectionAudit.h"
#include "MapGenDryCliffPath.h"
#include "MapGenHillSurface.h"
#include "MapGenPathStyle.h"
#include "MapGenMacroContour.h"
#include "MapGenRoadConnections.h"
#include "MapGenWoodBridges.h"
#include "MapGenHighwayGeometry.h"
#include <algorithm>
#include <cmath>
#include <deque>
#include <iomanip>
#include <numeric>
#include <optional>
#include <queue>
#include <set>
#include <sstream>
#include <string_view>
#include <tuple>
#include <functional>
#include <unordered_map>
#include <unordered_set>

namespace MapGenConnections
{
    namespace {
        constexpr int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        using Anchor=std::tuple<int,int,int>;
        using Key=std::tuple<int,int,int,int,int,Domain>;
        struct PortKeyHash {
            size_t operator()(const Key& key) const {
                const auto [x,y,dir,side,datum,domain] = key;
                const uint32_t face = (static_cast<uint32_t>(datum)*4u + dir)*4u + side;
                return static_cast<uint32_t>(x)*0x9E3779B1u ^ static_cast<uint32_t>(y)*0x85EBCA77u
                    ^ (face*4u + static_cast<uint32_t>(domain))*0xC2B2AE3Du;
            }
        };
        const Frame* FindFrame(const Shape& s,int sub) {
            for(const auto& f:s.frames)if(f.sub==sub)return &f;
            return nullptr;
        }
        Kind CellKind(const Snapshot& s,const Cell& c) {
            const auto i=s.shapes.find(c.tile);return i==s.shapes.end()?Kind::Ground:i->second.kind;
        }
        int TerrainType(const Snapshot& scene, const Cell& cell)
        {
            const auto shape = scene.shapes.find(cell.tile);
            if (shape != scene.shapes.end()) {
                const auto* frame = FindFrame(shape->second, cell.sub);
                return frame ? frame->terrain : -1;
            }
            if (!scene.surfaceTerrains) return 0;
            return scene.surfaceTerrains->Read(cell.tile,cell.sub);
        }
        bool WheelTerrain(const Snapshot& scene, const Cell& cell)
        {
            const int terrain = TerrainType(scene, cell);
            if (terrain < 0 && cell.tile != 0 && cell.tile != -1 && cell.tile != 65535) return false;
            const int land = RandomMapGenerator::LandTypeFromTerrainType(terrain);
            return (scene.wheelLandMask & (1u << land)) != 0;
        }
        const Cell* BridgeRepairWheelSurface(const Snapshot& scene, XY at)
        {
            const auto found = scene.cells.find(at);
            if (found == scene.cells.end()) return nullptr;
            const auto& cell = found->second;
            if (!InsideLocalSize(scene, at, cell) || cell.ramp < 0 || cell.ramp >= 19
                || !WheelTerrain(scene, cell) || IsCliffBackCovered(scene, at))
                return nullptr;
            const int overlay = cell.overlay;
            if (MapGenBridgeTiles::Low(overlay) || MapGenBridgeTiles::High(overlay)) return nullptr;
            if (overlay >= 0 && static_cast<size_t>(overlay) < scene.wheelBlockedOverlays.size()
                && scene.wheelBlockedOverlays[overlay]) return nullptr;
            return &cell;
        }
        bool OrdinaryWater(const Snapshot& s,const Cell& c) {
            const auto shape=s.shapes.find(c.tile);
            return shape!=s.shapes.end() && shape->second.kind==Kind::Water && !shape->second.frames.empty()
                && shape->second.slot!=7 && shape->second.slot!=8 && shape->second.slot!=14;
        }
        bool IslandWater(const Snapshot& scene, const Cell& cell, Kind kind)
        {
            if (kind == Kind::Water) return true;
            if (kind != Kind::Shore) return false;
            const int terrain = TerrainType(scene,cell);
            return terrain == 9 || terrain == 10 || terrain < 0;
        }
        template<class Shapes>
        bool WalkableSurface(const Shapes& shapes, const Cell& c, bool includeWoodBridge = true) {
            if(c.ramp<0 || c.ramp>=19)return false;
            const auto shape=shapes.find(c.tile);
            const auto kind=shape==shapes.end()?Kind::Ground:shape->second.kind;
            if(kind==Kind::Ground)return true;
            if(!includeWoodBridge && kind==Kind::HighBridge)return false;
            if(kind!=Kind::Ramp && kind!=Kind::Shore && kind!=Kind::HighBridge && kind!=Kind::WaterBridge)return false;
            const auto* frame=FindFrame(shape->second,c.sub);if(!frame)return false;
            // Ramp TMPs include both walkable ground and impassable rock.
            // The shore's dry sand cells are also real walkable surfaces.
            return kind==Kind::Shore?frame->terrain==14:frame->terrain!=15;
        }
        bool Walkable(const Snapshot& scene,const Cell& cell) {
            return WalkableSurface(scene.shapes, cell);
        }
        template<class Shapes>
        bool UnpaintedFlatEdge(const Shapes& shapes, const Cell& a, const Cell& b) {
            return !a.ramp && !b.ramp && std::abs(a.level - b.level) >= 4
                && WalkableSurface(shapes, a, false) && WalkableSurface(shapes, b, false);
        }
        template<class Shapes>
        int SurfaceRamp(const Snapshot& s, const Shapes& shapes, const Cell& c) {
            const auto shape = shapes.find(c.tile);
            const auto kind = shape == shapes.end() ? Kind::Ground : shape->second.kind;
            if(kind==Kind::Ground) {
                if(!s.surfaceRamps)return -1;
                return s.surfaceRamps->Read(c.tile,c.sub);
            }
            if((kind==Kind::Ramp || kind==Kind::Shore || kind==Kind::HighBridge || kind==Kind::WaterBridge)
                && WalkableSurface(shapes, c)) {
                const auto* frame=FindFrame(shape->second,c.sub);
                return frame?frame->ramp:-1;
            }
            return -1;
        }

        int SurfaceRamp(const Snapshot& scene, const Cell& cell) {
            return SurfaceRamp(scene, scene.shapes, cell);
        }

        template<class Shapes>
        int BuildingSlope(const Snapshot& scene, const Shapes& shapes, const Cell& cell) {
            return cell.ramp ? cell.ramp : (std::max)(0, SurfaceRamp(scene, shapes, cell));
        }

        std::vector<XY> UnbankedWaterPocket(const Snapshot& scene, TerrainCells::const_iterator first, bool clippedOnly)
        {
            constexpr size_t maxWaterImageCells = 4;
            if (first == scene.cells.end()) return {};
            const auto start = first->first;
            const int level = first->second.level;
            const auto isFlatLand = [&](const Cell& cell) {
                return cell.level == level && !cell.ramp && CellKind(scene, cell) == Kind::Ground
                    && SurfaceRamp(scene, cell) <= 0;
            };
            // Only the first cell of a component can report it. The left
            // edge there must be land for a fully enclosed pocket.
            const XY west{start.first-1,start.second};
            const auto left = scene.cells.find(west);
            if (left == scene.cells.end() ? !(clippedOnly && OutsideMap(scene,west)) : !isFlatLand(left->second)) return {};
            if (!OrdinaryWater(scene, first->second)) return {};
            std::array<XY, maxWaterImageCells> pocket{start};
            size_t count = 1;
            bool clipped = false;
            for (size_t i = 0; i < count; ++i) {
                for (int dir = 0; dir < 4; ++dir) {
                    const XY at{pocket[i].first + dx[dir], pocket[i].second + dy[dir]};
                    const auto next = scene.cells.find(at);
                    if (next == scene.cells.end()) {
                        if (!clippedOnly || !OutsideMap(scene,at)) return {};
                        clipped = true;
                        continue;
                    }
                    if (next->second.level != level) return {};
                    if (isFlatLand(next->second)) continue;
                    // Real shore (including Beach), waterfall mouths and
                    // native cliff feet all rule out an unbanked remnant.
                    if (!OrdinaryWater(scene, next->second) || at < start) return {};
                    if (std::find(pocket.begin(), pocket.begin() + count, at) != pocket.begin() + count) continue;
                    if (count == pocket.size()) return {};
                    pocket[count++] = at;
                }
            }
            if (clippedOnly && !clipped) return {};
            return {pocket.begin(), pocket.begin() + count};
        }

        std::vector<XY> UnbankedWaterPocket(const Snapshot& scene, XY start, bool clippedOnly = false)
        {
            return UnbankedWaterPocket(scene, scene.cells.find(start), clippedOnly);
        }

        template<typename Visit>
        void ForEachOverlayDeck(XY at, const Cell& cell, const Visit& visit)
        {
            if (MapGenBridgeTiles::Low(cell.overlay)) {
                visit(at, cell.level);
            } else if (MapGenBridgeTiles::High(cell.overlay)) {
                const bool alongX = MapGenBridgeTiles::HighX(cell.overlay);
                for (int lane = -1; lane <= 1; ++lane)
                    visit({at.first + (alongX ? 0 : lane), at.second + (alongX ? lane : 0)}, cell.level + 4);
            }
        }

        bool NativeBridgeDeckFrame(const Shape& shape, const Frame& frame)
        {
            if (shape.kind == Kind::HighBridge) return frame.z == 4 && frame.terrain != 15;
            if (shape.kind != Kind::WaterBridge) return false;
            const int depth = shape.slot == 1 ? frame.y : frame.x;
            return depth == 1 || depth == 2;
        }
    }

    bool TerrainViewBlocked(const Snapshot& scene, XY at, int level, XY* obstruction)
    {
        return TerrainViewBlocked(at, level, [&](XY next) {
            const auto cell = scene.cells.find(next);
            return cell != scene.cells.end() ? cell->second.level : -1;
        }, obstruction);
    }

    bool StartingViewBlocked(const Snapshot& scene, XY center, XY* hidden)
    {
        bool blocked = false;
        ForEachStartingViewCell(center, [&](XY at) {
            if (blocked) return;
            const auto cell = scene.cells.find(at);
            if (cell != scene.cells.end() && TerrainViewBlocked(scene, at, cell->second.level)) {
                blocked = true;
                if (hidden) *hidden = at;
            }
        });
        return blocked;
    }

    bool HighBridgeObjectAt(const Snapshot& scene, XY at)
    {
        const auto cell = scene.cells.find(at);
        if (cell == scene.cells.end()) return false;
        const int overlay = cell->second.overlay;
        if (overlay >= 0 && !MapGenBridgeTiles::High(overlay) && !MapGenBridgeTiles::Low(overlay)
            && static_cast<size_t>(overlay) < scene.wheelBlockedOverlays.size()
            && scene.wheelBlockedOverlays[overlay]) return true;
        if ((scene.terrainObjects && scene.terrainObjects->count(at))
            || std::find(scene.bridgeRepairHuts.begin(), scene.bridgeRepairHuts.end(), at) != scene.bridgeRepairHuts.end())
            return true;
        return std::any_of(scene.foundations.begin(), scene.foundations.end(), [&](const auto& foundation) {
            return std::find(foundation.begin(), foundation.end(), at) != foundation.end();
        });
    }

    std::map<XY, int> TerrainViewHeightLimits(const Snapshot& scene)
    {
        std::map<XY, int> limits;
        const auto reserve = [&](XY at, int level) {
            if (!scene.cells.count(at)) return;
            for (int n = 1; n <= TerrainViewDistance && level + 2 * n <= RandomMapGenerator::kMaxTerrainLevel; ++n) {
                const XY next{at.first + n, at.second + n};
                if (!scene.cells.count(next)) continue;
                const int maxHeight = level + 2 * n - 1;
                const auto limit = limits.emplace(next, maxHeight).first;
                limit->second = (std::min)(maxHeight, limit->second);
            }
        };
        for (const auto& entry : scene.cells) {
            const auto& cell = entry.second;
            if (MapGenOre::OverlayKind(cell.overlay) != MapGenOre::Kind::None) reserve(entry.first, cell.level);
            ForEachOverlayDeck(entry.first, cell, reserve);
            const auto art = scene.shapes.find(cell.tile);
            if (art == scene.shapes.end() || (art->second.kind != Kind::HighBridge && art->second.kind != Kind::WaterBridge)) continue;
            const auto* frame = FindFrame(art->second, cell.sub);
            if (frame && NativeBridgeDeckFrame(art->second, *frame)) reserve(entry.first, cell.level);
        }
        const auto protect = [&](XY at) {
            const auto cell = scene.cells.find(at);
            if (cell != scene.cells.end()) reserve(at, cell->second.level);
        };
        for (const auto at : scene.bridgeRepairHuts) protect(at);
        for (const auto& foundation : scene.foundations)
            for (const auto at : foundation) protect(at);
        for (const auto start : scene.startingPoints) ForEachStartingViewCell(start, protect);
        return limits;
    }

    // Shared edges use the same world order on both cells (west to east or
    // north to south). Preserve it when comparing the direction of a slope.
    static std::pair<int,int> OrderedRampEdge(int ramp, int direction)
    {
        if (ramp <= 0 || ramp >= 19) return {0, 0};
        constexpr int edges[4][2] = {{0,1}, {1,2}, {3,2}, {0,3}};
        const auto& corners = MapGenHills::Corners[ramp];
        return {corners[edges[direction][0]], corners[edges[direction][1]]};
    }

    std::pair<int, int> RampEdgeLevels(int level, int ramp, int direction)
    {
        const auto [a,b] = OrderedRampEdge(ramp,direction);
        return {level+(std::min)(a,b), level+(std::max)(a,b)};
    }

    bool IsUnpaintedHeightEdge(const Snapshot& scene, const Cell& first, const Cell& second)
    {
        return UnpaintedFlatEdge(scene.shapes,first,second);
    }

    bool HasUnpaintedHeightEdge(const Snapshot& scene, XY at)
    {
        const auto a = scene.cells.find(at);
        if (a == scene.cells.end() || a->second.ramp) return false;
        for (int dir : {1, 2}) {
            const auto b = scene.cells.find({at.first + dx[dir], at.second + dy[dir]});
            if (b != scene.cells.end() && IsUnpaintedHeightEdge(scene,a->second,b->second)) return true;
        }
        return false;
    }

    // A native back can cover the low diamond in this screen column.
    // Under a deck the valley floor remains visible and needs real terrain.
    static bool BackWallCoversDatum(const Snapshot& scene, XY at, int level)
    {
        const bool covered = MapGenHills::HasCliffBackAbove(at.first,at.second,level,[&](int x,int y,int minimumLevel) {
            const auto high = scene.cells.find({x,y});
            if (high == scene.cells.end() || high->second.level < minimumLevel) return -1;
            return TerrainType(scene,high->second);
        });
        return covered && !MapGenBridgeTiles::UnderHighDeck(at.first,at.second,[&](int x,int y) {
            const auto cell = scene.cells.find({x,y});
            return cell == scene.cells.end() ? -1 : cell->second.overlay;
        });
    }

    bool IsCliffBackCovered(const Snapshot& scene,XY at)
    {
        const auto own=scene.cells.find(at);
        if(own==scene.cells.end() || own->second.ramp)return false;
        const auto& c = own->second;
        if (!MapGenHills::CanBeCoveredByCliff(TerrainType(scene,c)) || MapGenBridgeTiles::Low(c.overlay)) return false;
        const auto shape=scene.shapes.find(c.tile);
        if(shape!=scene.shapes.end()) {
            const auto* f=FindFrame(shape->second,c.sub);if(!f || f->ramp)return false;
        } else if(scene.surfaceRamps) {
            if(scene.surfaceRamps->Read(c.tile,c.sub,0))return false;
        }
        return BackWallCoversDatum(scene,at,c.level);
    }

    static bool TouchesWater(const Snapshot& scene, XY at, int level, bool includeReefs)
    {
        for (int dir = 0; dir < 4; ++dir) {
            const auto next = scene.cells.find({at.first + dx[dir], at.second + dy[dir]});
            if (next == scene.cells.end() || next->second.level != level) continue;
            if (includeReefs ? CellKind(scene, next->second) == Kind::Water : OrdinaryWater(scene, next->second)) return true;
        }
        return false;
    }

    static bool ShoreWaterFaces(const Shape& shape, const Frame& frame, int direction)
    {
        if (shape.kind != Kind::Shore || shape.ports.size() != 2) return false;
        const auto wet = [](const Frame& part) { return part.terrain == 9 || part.terrain == 10; };
        if (!wet(frame)) return false;
        const int x = frame.x + dx[direction], y = frame.y + dy[direction];
        if (x >= 0 && x < shape.width && y >= 0 && y < shape.height) return false;
        if (frame.terrain == 9) return true;

        const auto& first = shape.ports[0];
        const auto& last = shape.ports[1];
        const auto waterSide = [](const Port& port) {
            if (port.dir % 2) return port.side == 1 ? 2 : 0;
            return port.side == 1 ? 1 : 3;
        };
        if (direction != waterSide(first) && direction != waterSide(last)) return false;
        const bool straight = first.dir == (last.dir ^ 2)
            && first.side == last.side && (first.dir % 2 ? first.y == last.y : first.x == last.x);
        // A mixed corner needs a second same-level wet frame along the edge.
        return straight || std::any_of(shape.frames.begin(), shape.frames.end(), [&](const Frame& other) {
            return wet(other) && other.z == frame.z && (direction % 2
                ? other.x == frame.x && std::abs(other.y - frame.y) == 1
                : other.y == frame.y && std::abs(other.x - frame.x) == 1);
        });
    }

    static bool TouchesNativeShoreWaterSide(const Snapshot& scene, XY at, int level)
    {
        for (int dir = 0; dir < 4; ++dir) {
            const XY next{at.first + dx[dir], at.second + dy[dir]};
            const auto cell = scene.cells.find(next);
            if (cell == scene.cells.end() || cell->second.level != level) continue;
            const auto art = scene.shapes.find(cell->second.tile);
            if (art == scene.shapes.end() || art->second.kind != Kind::Shore) continue;
            const auto* frame = FindFrame(art->second, cell->second.sub);
            if (!frame || !ShoreWaterFaces(art->second, *frame, dir ^ 2)) continue;
            const XY anchor{next.first - frame->x, next.second - frame->y};
            const int datum = level - frame->z;
            if (std::all_of(art->second.frames.begin(), art->second.frames.end(), [&](const Frame& part) {
                const auto peer = scene.cells.find({anchor.first + part.x, anchor.second + part.y});
                return peer != scene.cells.end() && peer->second.tile == cell->second.tile
                    && peer->second.sub == part.sub && peer->second.level == datum + part.z;
            })) return true;
        }
        return false;
    }

    bool TouchesOrdinaryWater(const Snapshot& scene, XY at, int level)
    {
        return TouchesWater(scene, at, level, false);
    }

    static bool PlainBankGround(const Snapshot& scene, const Cell& ground)
    {
        return !ground.ramp && ground.overlay < 0 && !scene.shapes.count(ground.tile)
            && !scene.roadShapes.count(ground.tile);
    }

    static bool UnpaintedWaterCliffEdge(const Snapshot& scene, XY at, const Cell& ground,
        XY low, const Cell& water)
    {
        return ground.level >= water.level+4 && OrdinaryWater(scene,water) && PlainBankGround(scene,ground)
            && !IsCliffBackCovered(scene,at) && !BackWallCoversDatum(scene,low,water.level);
    }

    bool ExposedGroundTouchesWater(const Snapshot& scene, XY at, const Cell& ground)
    {
        if (!PlainBankGround(scene,ground)) return false;
        for (int dir = 0; dir < 4; ++dir) {
            const XY low{at.first+dx[dir],at.second+dy[dir]};
            const auto next = scene.cells.find(low);
            if (next == scene.cells.end()) continue;
            const int level = next->second.level;
            if ((ground.level != level && ground.level < level+4) || !OrdinaryWater(scene,next->second)) continue;
            if (ground.level == level || !BackWallCoversDatum(scene,low,level)) return !IsCliffBackCovered(scene,at);
        }
        return false;
    }

    bool IsWetSurface(const Snapshot& scene, const Cell& cell)
    {
        const auto art = scene.shapes.find(cell.tile);
        if (art == scene.shapes.end()) return false;
        const auto& shape = art->second;
        if (shape.kind == Kind::Water) return true;
        const auto* frame = FindFrame(shape,cell.sub);
        if (!frame) return false;
        if (shape.kind == Kind::WaterBridge)
            return shape.slot == 1 ? frame->y == 1 || frame->y == 2 : frame->x == 1 || frame->x == 2;
        return (frame->terrain == 9 || frame->terrain == 10)
            && (shape.kind == Kind::Shore || shape.kind == Kind::WaterCliff
                || (shape.kind == Kind::HighBridge && frame->z == 0));
    }

    std::vector<int> LabelWaterSurface(const Snapshot& scene, int datum)
    {
        const auto& cells = scene.cells;
        std::vector<int> labels(cells.size());
        size_t index = 0;
        for (const auto& entry : cells)
            labels[index++] = entry.second.level == datum && IsWetSurface(scene,entry.second) ? -1 : 0;
        constexpr XY neighbors[]{{0,-1},{1,0},{0,1},{-1,0}};
        std::vector<size_t> queue;
        int component = 0;
        for (size_t i = 0; i < labels.size(); ++i) {
            if (labels[i] != -1) continue;
            labels[i] = ++component;
            queue.assign(1,i);
            for (size_t next = 0; next < queue.size(); ++next) {
                const auto at = (cells.begin()+queue[next])->first;
                for (const auto delta : neighbors) {
                    const auto found = cells.find({at.first+delta.first,at.second+delta.second});
                    if (found == cells.end()) continue;
                    const size_t j = found-cells.begin();
                    if (labels[j] != -1) continue;
                    labels[j] = component;
                    queue.push_back(j);
                }
            }
        }
        return labels;
    }

    bool IsDryIslandCell(const Snapshot& scene, const Cell& cell)
    {
        const Kind kind = CellKind(scene,cell);
        return kind == Kind::WaterCliff ? cell.level > scene.baseLevel : !IslandWater(scene,cell,kind);
    }

    namespace
    {
        struct TracedIsland {
            IslandCoast coast;
            std::vector<XY> land;
            bool touchesBoundary = false;
        };

        TracedIsland TraceIslandCoast(const Snapshot& scene, XY crest)
        {
            TracedIsland island;
            const auto start = scene.cells.find(crest);
            if (start == scene.cells.end() || !IsDryIslandCell(scene,start->second)) return island;

            // Include wet cliff feet in the visible rim, but not in the
            // dry area. Ordinary cliff caps and ramp beaches share the rim.
            island.land.push_back(crest);
            std::vector<uint8_t> visited(scene.cells.size());
            visited[start-scene.cells.begin()] = 1;
            for (size_t i = 0; i < island.land.size(); ++i) {
                const auto at = island.land[i];
                const auto& cell = scene.cells.at(at);
                const auto kind = CellKind(scene,cell);
                island.coast.dryCells += kind != Kind::WaterCliff || cell.level > scene.baseLevel;
                island.coast.dryCliffFeet += kind == Kind::Cliff && cell.level == scene.baseLevel;
                for (int dir = 0; dir < 4; ++dir) {
                    const XY next{at.first+dx[dir],at.second+dy[dir]};
                    const auto peer = scene.cells.find(next);
                    if (peer == scene.cells.end() || IslandWater(scene,peer->second,CellKind(scene,peer->second))) {
                        ++island.coast.edges;
                        island.coast.cliffEdges += kind == Kind::WaterCliff || kind == Kind::Cliff;
                        island.touchesBoundary |= peer == scene.cells.end();
                        island.coast.wetCliffEdges += peer != scene.cells.end() && kind == Kind::WaterCliff;
                        continue;
                    }
                    auto& seen = visited[peer-scene.cells.begin()];
                    if (!seen) {
                        seen = 1;
                        island.land.push_back(next);
                    }
                }
            }
            return island;
        }
    }

    IslandCoast MeasureIslandCoast(const Snapshot& scene, XY crest)
    {
        return TraceIslandCoast(scene,crest).coast;
    }

    bool PreservesShoreCoverage(const Snapshot& before, const Snapshot& after, const std::set<XY>& edited)
    {
        constexpr XY adjacent[] = {{0,0},{0,-1},{1,0},{0,1},{-1,0}};
        const auto preservesContact = [&](XY at) {
            for (const auto offset : adjacent) {
                const XY ground{at.first+offset.first,at.second+offset.second};
                const auto next = after.cells.find(ground);
                if (next == after.cells.end() || !ExposedGroundTouchesWater(after,ground,next->second)) continue;
                const auto prior = before.cells.find(ground);
                if (prior == before.cells.end() || !ExposedGroundTouchesWater(before,ground,prior->second)) return false;
            }
            return true;
        };
        for (const auto at : edited) {
            const auto old = before.cells.find(at), next = after.cells.find(at);
            if (old != before.cells.end() && next != after.cells.end()) {
                const auto& a = old->second;
                const auto& b = next->second;
                if (std::tie(a.tile,a.sub,a.level,a.ramp,a.overlay) == std::tie(b.tile,b.sub,b.level,b.ramp,b.overlay))
                    continue;
            }
            if (!preservesContact(at)) return false;
            // Only a removed back or a new deck changes which diamonds
            // are visible beyond the immediate shore neighbors.
            if (old != before.cells.end()) {
                const int terrain = TerrainType(before,old->second);
                if ((terrain == 7 || terrain == 8 || terrain == 15)
                    && (!preservesContact({at.first-1,at.second-1})
                        || !preservesContact({at.first-2,at.second-2}))) return false;
            }
            if (next != after.cells.end() && MapGenBridgeTiles::High(next->second.overlay)) {
                const XY lane = MapGenBridgeTiles::HighX(next->second.overlay) ? XY{0,1} : XY{1,0};
                if (!preservesContact({at.first-lane.first,at.second-lane.second})
                    || !preservesContact({at.first+lane.first,at.second+lane.second})) return false;
            }
        }
        return true;
    }

    bool OutsideMap(const Snapshot& scene, XY at)
    {
        if (!scene.mapWidth || !scene.mapHeight) return false;
        const int sum = at.first + at.second;
        return sum <= scene.mapWidth || sum > scene.mapWidth + 2 * scene.mapHeight
            || std::abs(at.first - at.second) >= scene.mapWidth;
    }

    bool PavedBridgeLeavesMap(const Snapshot& scene, XY end, bool alongX, int outward, int datum)
    {
        const XY beyond{end.first + (alongX ? outward : 0), end.second + (alongX ? 0 : outward)};
        if (!OutsideMap(scene, beyond) || scene.cells.count(beyond)) return false;
        for (int lane = -1; lane <= 1; ++lane) {
            const XY at{end.first + (alongX ? 0 : lane), end.second + (alongX ? lane : 0)};
            if (OutsideMap(scene, at)) continue;
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end() || cell->second.level != datum || cell->second.ramp
                || !OrdinaryWater(scene, cell->second)) return false;
        }
        return true;
    }

    void AuditShoreCoverage(const Snapshot& scene, Audit& audit)
    {
        // A missing stretch has no TMP port to report. Check the terrain
        // itself, including packed maps which have no generation marks.
        for (const auto& entry : scene.cells) {
            const auto& at = entry.first;
            const auto& cell = entry.second;
            if (PlainBankGround(scene,cell) && TouchesOrdinaryWater(scene,at,cell.level)
                && !IsCliffBackCovered(scene,at))
                audit.issues.push_back({"unbanked_land_edge", at.first, at.second, cell.tile});
        }
    }

    void AuditIslandShoreCell(const Snapshot& scene, XY at, const Cell& ground, Audit& audit)
    {
        if (ExposedGroundTouchesWater(scene, at, ground))
            audit.issues.push_back({"island_shore_gap", at.first, at.second, ground.tile});
    }

    std::vector<MapGenRoads::BridgeLanding> RoadBridgeLandings(const Snapshot& scene)
    {
        std::vector<MapGenRoads::BridgeLanding> result;
        for(const auto& e:scene.cells) {
            const auto& c=e.second;const int x=e.first.first,y=e.first.second,o=c.overlay;
            if(c.overlayData==1 && MapGenBridgeTiles::LowEnd(o) >= 0)result.push_back(MapGenRoads::LowBridgeLanding(x,y,c.level,o));
            if(c.sub)continue;const auto found=scene.shapes.find(c.tile);
            if(found==scene.shapes.end() || found->second.kind!=Kind::HighBridge)continue;
            const auto* f=FindFrame(found->second,0);if(!f)continue;
            for (const auto& h : MapGenWoodBridges::Heads) if (h.slot == found->second.slot)
                result.push_back(MapGenRoads::HighBridgeLanding(x,y,c.level-f->z,h,found->second.pavedBridge));
        }
        for(auto& bank:result)for(int lane=-1;lane<=1;++lane) {
            const auto c = scene.cells.find(bank.ApronCell(lane));
            if(c==scene.cells.end() || c->second.level!=bank.z || c->second.ramp
                || CellKind(scene,c->second)==Kind::Shore || CellKind(scene,c->second)==Kind::Water
                || CellKind(scene,c->second)==Kind::Cliff || CellKind(scene,c->second)==Kind::WaterCliff
                || IsCliffBackCovered(scene,c->first))bank.direct=false;
        }
        return result;
    }

    XY BridgeRepairEnd::At(int row, int lane) const
    {
        const int x = MapGenRoads::DX[outward], y = MapGenRoads::DY[outward];
        return {center.first + x * row + std::abs(y) * lane, center.second + y * row + std::abs(x) * lane};
    }

    BridgeRepairEnd LowBridgeRepairEnd(XY center, int level, int overlay)
    {
        return {center, level, MapGenRoads::LowBridgeLanding(center.first, center.second, level, overlay).dir};
    }

    BridgeRepairEnd WoodBridgeRepairEnd(const Placement& head, const MapGenWoodBridges::Head& facing)
    {
        const auto landing = MapGenRoads::HighBridgeLanding(head.x,head.y,head.datum,facing);
        return {{landing.x+facing.dx,landing.y+facing.dy},landing.z,landing.dir};
    }

    std::vector<BridgeRepairEnd> BridgeRepairEnds(const Snapshot& scene)
    {
        std::vector<BridgeRepairEnd> ends;
        for (const auto& entry : scene.cells) {
            const auto& at = entry.first;
            const auto& cell = entry.second;
            if (cell.overlayData == 1 && MapGenBridgeTiles::LowEnd(cell.overlay) >= 0)
                ends.push_back(LowBridgeRepairEnd(at, cell.level, cell.overlay));
            if (cell.sub) continue;
            const auto shape = scene.shapes.find(cell.tile);
            if (shape == scene.shapes.end() || shape->second.kind != Kind::HighBridge) continue;
            const auto* frame = FindFrame(shape->second, 0);
            if (!frame) continue;
            for (const auto& head : MapGenWoodBridges::Heads) if (head.slot == shape->second.slot) {
                const auto end = WoodBridgeRepairEnd({at.first, at.second, cell.tile, cell.level - frame->z}, head);
                // A local cliff audit can include the anchor without the
                // landing row. Only whole endpoints belong to the span.
                if (scene.cells.count(end.center)) ends.push_back(end);
            }
        }
        return ends;
    }

    namespace
    {
        bool PavedPierAt(const Snapshot& scene, XY at, bool alongX, int level)
        {
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end() || cell->second.level != level || cell->second.overlay >= 0)
                return false;
            const auto shape = scene.shapes.find(cell->second.tile);
            if (shape == scene.shapes.end() || !shape->second.pavedBridge
                || shape->second.slot != MapGenBridgeTiles::PavedPierOffset(alongX) + 1) return false;
            const auto* frame = FindFrame(shape->second, cell->second.sub);
            return frame && frame->x == (alongX ? 0 : 2) && frame->y == (alongX ? 2 : 0)
                && NativeBridgeDeckFrame(shape->second, *frame);
        }

        struct BridgeDamageSegment {
            int rows = 0;
            int gapFirst = 0;
            int gapLength = 0;
        };

        BridgeDamageSegment BridgeDamageAt(const Snapshot& scene, XY start, bool alongX, bool elevated, bool paved, int level)
        {
            using namespace MapGenBridgeTiles;
            const auto matches = [&](int row, int art) {
                const int x = start.first + (alongX ? row : 0);
                const int y = start.second + (alongX ? 0 : row);
                if (elevated) {
                    const auto cell = scene.cells.find({x, y});
                    if (cell == scene.cells.end() || cell->second.level != level) return false;
                    return art < 0 ? cell->second.overlay == -1
                        : cell->second.overlay == HighOverlay(alongX, paved) && cell->second.overlayData == art;
                }
                for (int lane = -1; lane <= 1; ++lane) {
                    const auto cell = scene.cells.find({x + (alongX ? 0 : lane), y + (alongX ? lane : 0)});
                    if (cell == scene.cells.end() || cell->second.level != level || cell->second.overlay != art
                        || cell->second.overlayData != LowDamageFrame(art, lane)) return false;
                }
                return true;
            };
            const auto worn = HighDamage(alongX, false);
            for (const bool broken : {false, true}) {
                const auto art = elevated ? HighDamage(alongX, broken) : LowDamage(alongX, paved, broken);
                // Some native high spans also have worn art leading into a broken edge.
                const int first = broken && elevated && matches(0, worn.nearEnd) ? 1 : 0;
                if (!matches(first, art.nearEnd)) continue;
                int row = first + 1;
                while (matches(row, art.middle)) ++row;
                if ((broken && row == first + 1) || !matches(row, art.farEnd)) continue;
                const int gapLength = broken ? row - first - 1 : 0;
                ++row;
                if (broken && elevated && matches(row, worn.farEnd)) ++row;
                return {row, first + 1, gapLength};
            }
            return {};
        }

        template<typename Visit>
        void ForEachBridgeTravelDeck(const Snapshot& scene, XY at, const Cell& cell, const Visit& visit)
        {
            using namespace MapGenBridgeTiles;
            ForEachOverlayDeck(at, cell, [&](XY lane, int level) { visit(lane, level, false); });
            if (!High(cell.overlay)) return;
            const bool alongX = HighX(cell.overlay);
            if (cell.overlayData != HighDamage(alongX, true).nearEnd) return;

            // Restore only the missing rows bounded by a matching pair of
            // break transitions. Use the same three lanes as the intact deck.
            const auto damage = BridgeDamageAt(scene, at, alongX, true, PavedHigh(cell.overlay), cell.level);
            for (int row = damage.gapFirst; row < damage.gapFirst + damage.gapLength; ++row) {
                const XY center{at.first + (alongX ? row : 0), at.second + (alongX ? 0 : row)};
                ForEachOverlayDeck(center, cell, [&](XY lane, int level) { visit(lane, level, true); });
            }
        }
    }

    std::vector<std::array<BridgeRepairEnd, 2>> BridgeRepairSpans(const Snapshot& scene)
    {
        std::map<XY, BridgeRepairEnd> ends;
        for (const auto& end : BridgeRepairEnds(scene)) ends.emplace(end.center, end);
        std::vector<std::array<BridgeRepairEnd, 2>> spans;
        for (const auto& entry : ends) {
            const auto& firstEnd = entry.second;
            if (firstEnd.outward != 0 && firstEnd.outward != 6) continue;
            const bool alongX = firstEnd.outward == 6;
            const auto& firstCell = scene.cells.at(firstEnd.center);
            const bool elevated = CellKind(scene, firstCell) == Kind::HighBridge;
            const bool paved = elevated ? scene.shapes.at(firstCell.tile).pavedBridge
                                        : MapGenBridgeTiles::PavedLow(firstCell.overlay);
            const int firstRow = elevated ? 2 : 1;
            const int deckLevel = firstEnd.level - (elevated ? 4 : 0);
            int row = firstRow;
            for (;; ++row) {
                const auto at = scene.cells.find(firstEnd.At(-row, 0));
                if (at == scene.cells.end()) break;
                const auto& cell = at->second;
                if (elevated && paved && PavedPierAt(scene, at->first, alongX, firstEnd.level)) continue;
                if (cell.level != deckLevel) break;
                const bool intact = elevated
                    ? cell.overlay == MapGenBridgeTiles::HighOverlay(alongX, paved)
                        && cell.overlayData == MapGenBridgeTiles::IntactHighFrame(alongX)
                    : MapGenBridgeTiles::IntactLowDeck(cell.overlay, alongX, paved) && cell.overlayData == 1;
                if (intact) continue;
                // Keep the two endpoints associated across valid damage so
                // the audit can still verify the repairable road and banks.
                const int damage = BridgeDamageAt(scene, at->first, alongX, elevated, paved, deckLevel).rows;
                if (!damage) break;
                row += damage - 1;
            }
            // An elevated deck starts two rows inside its near head. Its far
            // overlay stops one row before the far head's terminal row.
            if (elevated && row == firstRow) continue;
            const auto secondEnd = ends.find(firstEnd.At(-row - (elevated ? 1 : 0), 0));
            if (secondEnd == ends.end() || secondEnd->second.level != firstEnd.level || secondEnd->second.outward != (firstEnd.outward + 4) % 8)
                continue;
            const auto& lastCell = scene.cells.at(secondEnd->first);
            const int farEnd = (alongX ? 92 : 98) + (paved ? MapGenBridgeTiles::PavedLowShift : 0);
            if (elevated ? CellKind(scene, lastCell) != Kind::HighBridge
                    || scene.shapes.at(lastCell.tile).pavedBridge != paved : lastCell.overlay != farEnd)
                continue;
            spans.push_back({firstEnd, secondEnd->second});
        }
        return spans;
    }

    std::set<XY> ElevatedBridgeRelayFloors(const Snapshot& scene)
    {
        const auto pavedHead = [&](const Cell& cell) {
            const auto art = scene.shapes.find(cell.tile);
            return cell.builtIsland && art != scene.shapes.end()
                && art->second.kind == Kind::HighBridge && art->second.pavedBridge;
        };
        if (std::none_of(scene.cells.begin(), scene.cells.end(), [&](const auto& entry) {
                return !entry.second.sub && pavedHead(entry.second);
            })) return {};

        std::map<XY, size_t> heads;
        const auto spans = BridgeRepairSpans(scene);
        for (size_t i = 0; i < spans.size(); ++i)
            for (const auto& end : spans[i])
                if (pavedHead(scene.cells.at(end.center))) heads.emplace(end.center, i);

        std::set<XY> visited, floors;
        for (const auto& [start, span] : heads) {
            if (!visited.insert(start).second) continue;
            const int level = scene.cells.at(start).level;
            bool linksSpans = false;
            std::vector<XY> roof{start};
            for (size_t i = 0; i < roof.size(); ++i) {
                const auto at = roof[i];
                const auto head = heads.find(at);
                if (head != heads.end() && head->second != span) linksSpans = true;
                for (int dir = 0; dir < 4; ++dir) {
                    const XY next{at.first + dx[dir], at.second + dy[dir]};
                    const auto cell = scene.cells.find(next);
                    if (cell == scene.cells.end() || !cell->second.builtIsland || cell->second.level != level
                        || cell->second.ramp || !BridgeRepairWheelSurface(scene, next)
                        || !visited.insert(next).second) continue;
                    roof.push_back(next);
                }
            }
            if (!linksSpans) continue;
            for (const auto at : roof)
                if (PlainBankGround(scene, scene.cells.at(at))) floors.insert(at);
        }
        return floors;
    }

    namespace
    {
        void AuditHighwayGrades(const Snapshot& scene, const std::vector<Placement>& images, Audit& audit)
        {
            using namespace MapGenHighways;
            for (const auto& image : images) {
                const auto& piece = Pieces[scene.roadShapes.at(image.tile).slot];
                if (piece.family != Family::Slope) continue;
                const auto& entry = piece.road[0];
                const auto& exit = piece.road[1];
                // Check each seam once, in the catalogue's forward
                // direction. Image completeness and the lane ports have
                // already been verified.
                const XY at{image.x + exit.x, image.y + exit.y};
                const auto next = scene.cells.find({at.first + MapGenRoads::DX[exit.direction],
                    at.second + MapGenRoads::DY[exit.direction]});
                if (next == scene.cells.end()) continue;
                const auto shape = scene.roadShapes.find(next->second.tile);
                if (shape == scene.roadShapes.end() || shape->second.family != static_cast<int>(Family::Slope)) continue;
                const auto& other = Pieces[shape->second.slot];
                const auto* frame = FindFrame(shape->second, next->second.sub);
                const auto& join = other.road[0];
                if (!frame || frame->x != join.x || frame->y != join.y || join.direction != (exit.direction + 4) % 8) continue;

                const int seam = image.datum + exit.rise;
                const int nextDatum = next->second.level - frame->z;
                const int before = image.datum + entry.rise;
                const int after = nextDatum + other.road[1].rise;
                if (seam == nextDatum + join.rise && HasSharpGradeReversal(before, seam, after)) {
                    const char* code = seam > before ? "highway_sharp_crest" : "highway_sharp_dip";
                    audit.issues.push_back({code, at.first, at.second, image.tile, next->second.tile, 1, 0});
                }
            }
        }

        bool IsShortHighwayOffset(const Snapshot& scene, XY a, XY b)
        {
            using namespace MapGenHighways;
            const bool alongX = a.second == b.second;
            if (a == b || (!alongX && a.first != b.first)
                || std::abs(a.first-b.first)+std::abs(a.second-b.second) > NearHighwayJoinSteps) return false;
            const auto otherPort = [&](XY at,int inward) {
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end()) return -1;
                const auto art = scene.roadShapes.find(cell->second.tile);
                if (art == scene.roadShapes.end() || art->second.family < 0) return -1;
                const auto& piece = Pieces[art->second.slot];
                if (!IsBend(piece)) return -1;
                for (int port : {0,1}) if (piece.road[port].direction == inward) return piece.road[1-port].direction;
                return -1;
            };
            const int toward = alongX ? (a.first < b.first ? East : West) : (a.second < b.second ? South : North);
            const int side = otherPort(a,toward);
            return side >= 0 && otherPort(b,toward^4) == (side^4);
        }

        // Each component follows the centerline of a single road. At a T or
        // cross, opposite ports continue the same road and each other arm is
        // a branch. Corners join perpendicular ports and count as one bend.
        void AuditHighwayBends(const Snapshot& scene, const std::vector<Placement>& images, Audit& audit)
        {
            using MapGenHighways::IsBend;
            using MapGenHighways::Pieces;
            if (std::none_of(images.begin(), images.end(), [&](const Placement& p) {
                return IsBend(Pieces[scene.roadShapes.at(p.tile).slot]);
            })) return;

            struct Run { int parent, length, bends; XY corner, otherCorner; std::optional<XY> junction; };
            using CenterPort = std::tuple<int,int,int,int>;
            std::vector<Run> runs;
            std::map<CenterPort,int> ports;
            const auto distance = [](XY a, XY b) { return std::abs(a.first-b.first)+std::abs(a.second-b.second); };
            const auto root = [&](int id) {
                while (id != runs[id].parent) id = runs[id].parent;
                return id;
            };
            const auto join = [&](int a, int b) {
                a = root(a); b = root(b);
                if (a == b) return;
                runs[b].parent = a;
                runs[a].length += runs[b].length;
                if (runs[b].bends) {
                    runs[a].otherCorner = runs[a].bends ? runs[a].corner : runs[b].otherCorner;
                    runs[a].corner = runs[b].corner;
                }
                runs[a].bends += runs[b].bends;
                if (runs[b].junction) runs[a].junction = runs[b].junction;
            };
            for (const auto& p : images) {
                const auto& piece = Pieces[scene.roadShapes.at(p.tile).slot];
                const XY center{p.x+piece.centerX, p.y+piece.centerY};
                std::array<bool,4> used{};
                const auto at = [&](int index) -> XY { return {p.x+piece.road[index].x, p.y+piece.road[index].y}; };
                const auto addPort = [&](int index, int id) {
                    const auto& port = piece.road[index];
                    const auto pos = at(index);
                    if (scene.cells.count(pos)) ports.emplace(CenterPort{pos.first,pos.second,port.direction,p.datum+port.rise}, id);
                    used[index] = true;
                };
                const bool bend = IsBend(piece);
                for (int i = 0; i < piece.roadCount; ++i) {
                    if (used[i]) continue;
                    int mate = -1;
                    for (int j = i+1; j < piece.roadCount; ++j) if (!used[j] && (bend
                        || (piece.road[i].direction+4)%8 == piece.road[j].direction)) { mate = j; break; }
                    const int id = static_cast<int>(runs.size());
                    runs.push_back({id,1+distance(at(i),mate < 0 ? center : at(mate)),bend ? 1 : 0,center,{},{}});
                    if (piece.roadCount >= 3 && mate < 0) runs.back().junction = center;
                    addPort(i, id);
                    if (mate >= 0) addPort(mate, id);
                }
            }
            for (const auto& port : ports) {
                const int x = std::get<0>(port.first), y = std::get<1>(port.first);
                const int d = std::get<2>(port.first), z = std::get<3>(port.first);
                const auto mate = ports.find({x+MapGenRoads::DX[d],y+MapGenRoads::DY[d],(d+4)%8,z});
                if (mate != ports.end()) join(port.second, mate->second);
            }
            for (const auto& ends : BridgeRepairSpans(scene)) {
                const auto& cell = scene.cells.at(ends.front().center);
                const auto art = scene.shapes.find(cell.tile);
                if (!MapGenBridgeTiles::PavedLow(cell.overlay)
                    && (art == scene.shapes.end() || !art->second.pavedBridge)) continue;
                const auto roadPort = [&](const BridgeRepairEnd& end) {
                    const auto at = end.At(1,0);
                    return ports.find({at.first,at.second,(end.outward+4)%8,end.level});
                };
                const auto a = roadPort(ends[0]), b = roadPort(ends[1]);
                if (a == ports.end() || b == ports.end()) continue;
                join(a->second, b->second);
                runs[root(a->second)].length += distance(ends[0].At(1,0),ends[1].At(1,0))-1;
            }
            for (size_t i = 0; i < runs.size(); ++i) {
                const auto& run = runs[i];
                if (run.parent != static_cast<int>(i) || !run.bends || run.length >= run.bends*MapGenHighways::CellsPerBend) continue;
                // A short elbow or lateral offset can feed the side of a
                // junction even on a branch too short for through-road spacing.
                if (run.junction && (distance(run.corner,*run.junction) <= MapGenHighways::NearHighwayJoinSteps
                    || (run.bends == 2 && distance(run.otherCorner,*run.junction) <= MapGenHighways::NearHighwayJoinSteps))
                    && (run.bends == 1 || (run.bends == 2 && IsShortHighwayOffset(scene,run.corner,run.otherCorner)))) continue;
                audit.issues.push_back({"highway_bend_spacing",run.corner.first,run.corner.second,-1,-1,
                    MapGenHighways::CellsPerBend,run.length/run.bends,-1});
            }
        }
    }

    HighwayDivision MeasureHighwayDivision(const Snapshot& scene, const std::vector<XY>& centerline, int bends)
    {
        if (!scene.mapWidth || !scene.mapHeight || centerline.size() < 2 || bends > 4) return {};
        const int side = scene.mapWidth + scene.mapHeight + 1;
        const auto index = [side](XY at) { return at.first + side * at.second; };
        std::vector<uint8_t> unassigned(static_cast<size_t>(side) * side);
        for (int y = 1; y < side-1; ++y) {
            const int first = (std::max)(scene.mapWidth + 1 - y, y + 1 - scene.mapWidth);
            const int last = (std::min)(scene.mapWidth + 2 * scene.mapHeight - y, y + scene.mapWidth - 1);
            for (int x = first; x <= last; ++x) unassigned[index({x,y})] = 1;
        }
        for (const auto at : centerline) {
            if (OutsideMap(scene, at) || !unassigned[index(at)]) return {};
            unassigned[index(at)] = 0;
        }
        std::array<int, 2> area{};
        size_t sections = 0;
        std::vector<XY> pending;
        for (int y = 1; y < side-1; ++y) for (int x = 1; x < side-1; ++x) {
            const XY start{x,y};
            if (!unassigned[index(start)]) continue;
            if (sections == area.size()) return {};
            pending.clear();
            pending.push_back(start);
            unassigned[index(start)] = 0;
            for (size_t i = 0; i < pending.size(); ++i) for (int d = 0; d < 4; ++d) {
                const XY next{pending[i].first + dx[d], pending[i].second + dy[d]};
                auto& available = unassigned[index(next)];
                if (!available) continue;
                available = 0;
                pending.push_back(next);
            }
            area[sections++] = static_cast<int>(pending.size());
        }
        if (sections != 2) return {};
        return {(std::min)(area[0], area[1]), (std::max)(area[0], area[1]), bends, centerline};
    }

    namespace
    {
        int HighwayCliffRise(const Snapshot& scene, const std::vector<XY>& centerline)
        {
            int rise = 0, accumulated = 0, previous = 0;
            bool nativeShoulder = false;
            for (size_t i = 1; i + 1 < centerline.size(); ++i) {
                const auto at = centerline[i];
                const XY direction{centerline[i+1].first-at.first, centerline[i+1].second-at.second};
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end()) break;
                const auto art = scene.roadShapes.find(cell->second.tile);
                if (XY{at.first-centerline[i-1].first, at.second-centerline[i-1].second} != direction
                    || art == scene.roadShapes.end()) {
                    accumulated = previous = 0;
                    nativeShoulder = false;
                    continue;
                }
                const auto& piece = MapGenHighways::Pieces[art->second.slot];
                if (piece.family != MapGenHighways::Family::Slope) continue;
                const int dir = direction.first ? (direction.first > 0 ? 2 : 6) : (direction.second > 0 ? 4 : 0);
                const int grade = piece.road[piece.road[0].direction == dir ? 0 : 1].rise ? 1 : -1;
                if (grade != previous) {
                    previous = grade;
                    accumulated = 0;
                    nativeShoulder = false;
                }
                ++accumulated;
                // A road may have minor hill grades too. A cliff crossing
                // has native cliff or ramp shoulders beside its paved tread.
                for (int across = -7; across <= 7 && !nativeShoulder; ++across) {
                    if (std::abs(across) < 2) continue;
                    const auto side = scene.cells.find({at.first-direction.second*across,at.second+direction.first*across});
                    if (side == scene.cells.end()) continue;
                    const auto shoulder = scene.shapes.find(side->second.tile);
                    nativeShoulder = shoulder != scene.shapes.end() && (shoulder->second.kind == Kind::Cliff
                        || shoulder->second.kind == Kind::WaterCliff || shoulder->second.kind == Kind::Ramp);
                }
                if (nativeShoulder) rise = (std::max)(rise, accumulated);
            }
            return rise;
        }

        bool HighwayBridgesDryValley(const Snapshot& scene, const std::vector<XY>& centerline)
        {
            for (const auto& ends : BridgeRepairSpans(scene)) {
                const auto& first = ends[0];
                const auto& last = ends[1];
                const auto firstArt = scene.shapes.find(scene.cells.at(first.center).tile);
                const auto lastArt = scene.shapes.find(scene.cells.at(last.center).tile);
                const auto dryHead = [&](const auto& art) {
                    return art != scene.shapes.end() && art->second.kind == Kind::HighBridge && art->second.pavedBridge
                        && art->second.slot != 2 && art->second.slot != 5;
                };
                if (!dryHead(firstArt) || !dryHead(lastArt)) continue;
                if (std::find(centerline.begin(),centerline.end(),first.At(1,0)) == centerline.end()
                    || std::find(centerline.begin(),centerline.end(),last.At(1,0)) == centerline.end()) continue;
                const int length = std::abs(last.center.first-first.center.first)+std::abs(last.center.second-first.center.second);
                if (length < 6) continue;
                bool dry = true;
                for (int row = 3; row < length-2 && dry; ++row) for (int lane = -1; lane <= 1; ++lane) {
                    const auto cell = scene.cells.find(first.At(-row,lane));
                    if (cell == scene.cells.end() || cell->second.level != first.level-4
                        || CellKind(scene,cell->second) != Kind::Ground) { dry = false; break; }
                }
                if (dry) return true;
            }
            return false;
        }
    }

    static std::map<XY, uint8_t> HighwayDirections(const Snapshot& scene)
    {
        if (!scene.mapWidth || !scene.mapHeight || scene.roadShapes.empty()) return {};
        using namespace MapGenHighways;
        const auto step = [](XY at, int d) { return XY{at.first + dx[d], at.second + dy[d]}; };
        std::map<XY, uint8_t> directions;
        const auto line = [&](XY from, XY to, int dir) {
            for (; from != to; from = step(from, dir)) {
                directions[from] |= 1 << dir;
                const auto next = step(from, dir);
                if (!OutsideMap(scene, next)) directions[next] |= 1 << ((dir + 2) % 4);
            }
        };
        std::set<std::tuple<int, XY, int>> images;
        for (const auto& entry : scene.cells) {
            const auto art = scene.roadShapes.find(entry.second.tile);
            if (art == scene.roadShapes.end() || art->second.family < 0) continue;
            const auto* frame = FindFrame(art->second, entry.second.sub);
            if (!frame) continue;
            const XY origin{entry.first.first - frame->x, entry.first.second - frame->y};
            const int datum = entry.second.level-frame->z;
            if (!images.emplace(entry.second.tile, origin, datum).second) continue;
            if (!std::all_of(art->second.frames.begin(),art->second.frames.end(),[&](const Frame& f) {
                const XY at{origin.first+f.x,origin.second+f.y};
                const auto cell = scene.cells.find(at);
                return cell == scene.cells.end() ? OutsideMap(scene,at)
                    : cell->second.tile == entry.second.tile && cell->second.sub == f.sub
                        && cell->second.level == datum+f.z;
            })) continue;
            const auto& piece = Pieces[art->second.slot];
            const XY center{origin.first + piece.centerX, origin.second + piece.centerY};
            if (OutsideMap(scene, center)) continue;
            for (int i = 0; i < piece.roadCount; ++i) {
                const auto& port = piece.road[i];
                const int dir = port.direction / 2;
                const XY end{origin.first + port.x, origin.second + port.y};
                line(center, end, dir);
                if (!OutsideMap(scene, end)) directions[end] |= 1 << dir;
            }
        }
        for (const auto& ends : BridgeRepairSpans(scene)) {
            const auto& first = ends[0];
            const auto& cell = scene.cells.at(first.center);
            const auto art = scene.shapes.find(cell.tile);
            if (!MapGenBridgeTiles::PavedLow(cell.overlay)
                && (art == scene.shapes.end() || !art->second.pavedBridge)) continue;
            line(first.At(1,0), ends[1].At(1,0), (first.outward / 2 + 2) % 4);
        }
        // The far end of a paved elevated span may lie beyond the map.
        for (const auto& end : BridgeRepairEnds(scene)) {
            const auto art = scene.shapes.find(scene.cells.at(end.center).tile);
            if (art == scene.shapes.end() || !art->second.pavedBridge
                || art->second.kind != Kind::HighBridge) continue;
            const int dir = (end.outward / 2 + 2) % 4;
            const bool alongX = dx[dir] != 0;
            const int overlay = alongX ? MapGenBridgeTiles::PavedHighX : MapGenBridgeTiles::PavedHighY;
            for (int row = 2; ; ++row) {
                const auto at = end.At(-row,0);
                if (OutsideMap(scene, at)) {
                    if (row > 2) line(end.At(1,0), at, dir);
                    break;
                }
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end()
                    || ((cell->second.overlay != overlay || cell->second.level + 4 != end.level)
                        && !PavedPierAt(scene, at, alongX, end.level))) break;
            }
        }
        return directions;
    }

    std::vector<std::vector<XY>> HighwayNetworks(const Snapshot& scene)
    {
        // Follow reciprocal native road ports, including the three-lane
        // decks, inside the same visible bounds used by land access.
        auto remaining = HighwayDirections(scene);
        for (auto it = remaining.begin(); it != remaining.end();) {
            const auto cell = scene.cells.find(it->first);
            if (cell == scene.cells.end() || !InsideLocalSize(scene,it->first,cell->second)) it = remaining.erase(it);
            else ++it;
        }
        std::vector<std::vector<XY>> networks;
        std::vector<std::pair<XY,uint8_t>> pending;
        while (!remaining.empty()) {
            auto& network = networks.emplace_back();
            pending.assign(1,*remaining.begin());
            remaining.erase(remaining.begin());
            for (size_t i = 0; i < pending.size(); ++i) {
                const auto [at,ports] = pending[i];
                network.push_back(at);
                for (int d = 0; d < 4; ++d) {
                    if (!(ports & (1 << d))) continue;
                    const auto next = remaining.find({at.first+dx[d],at.second+dy[d]});
                    if (next == remaining.end() || !(next->second & (1 << (d^2)))) continue;
                    pending.push_back(*next);
                    remaining.erase(next);
                }
            }
        }
        std::stable_sort(networks.begin(),networks.end(),[](const auto& first,const auto& last) {
            return first.size() > last.size();
        });
        return networks;
    }

    std::vector<MapGenHighways::HighwayRun> HighwayCenterlineRuns(const Snapshot& scene)
    {
        using namespace MapGenHighways;
        const auto directions = HighwayDirections(scene);
        std::map<std::pair<bool,int>,std::vector<int>> stations;
        for (const auto& entry : directions) {
            constexpr int alongX = (1 << (East/2)) | (1 << (West/2));
            constexpr int alongY = (1 << (North/2)) | (1 << (South/2));
            if (entry.second & alongX) stations[{true,entry.first.second}].push_back(entry.first.first);
            if (entry.second & alongY) stations[{false,entry.first.first}].push_back(entry.first.second);
        }
        std::vector<HighwayRun> runs;
        for (auto& entry : stations) {
            auto& row = entry.second;
            std::sort(row.begin(),row.end());
            int first = row.front(), last = first;
            for (int station : row) {
                if (station > last+1) {
                    runs.push_back({entry.first.first,entry.first.second,first,last});
                    first = station;
                }
                last = station;
            }
            runs.push_back({entry.first.first,entry.first.second,first,last});
        }
        return runs;
    }

    Issue HighwaySpacingIssue(const Snapshot& scene, std::array<MapGenHighways::HighwayRun,2>* conflict)
    {
        using namespace MapGenHighways;
        const auto runs = HighwayCenterlineRuns(scene);
        const auto isShortOffset = [&](const HighwayRun& run) {
            const auto at = [&](int end) { return run.alongX ? XY{end,run.line} : XY{run.line,end}; };
            return IsShortHighwayOffset(scene,at(run.first),at(run.last));
        };
        for (auto a = runs.begin(); a != runs.end(); ++a) for (auto b = a+1; b != runs.end(); ++b) {
            if (b->alongX != a->alongX || b->line-a->line >= HighwayWidth+ParallelClearCells) break;
            if (!CrowdsParallelHighway(*a,*b)) continue;
            if (isShortOffset(*a) || isShortOffset(*b)) continue;
            const int station = (std::max)(a->first,b->first);
            // A short cross-leg between opposing bends joins one road at
            // this station. The two parallel legs have no shared travel.
            const bool opposingEnds = (a->last == station && b->first == station)
                || (b->last == station && a->first == station);
            const int overlapEnd = (std::min)(a->last,b->last);
            const int shorter = (std::min)(a->last-a->first+1,b->last-b->first+1);
            const bool shortJoin = b->line-a->line <= NearHighwayJoinSteps
                && (shorter <= NearHighwayJoinSteps || station == overlapEnd);
            if ((opposingEnds || shortJoin) && std::any_of(runs.begin(),runs.end(),[&](const HighwayRun& across) {
                return across.alongX != a->alongX && across.first <= a->line && across.last >= b->line
                    && (across.line == station || (shortJoin && across.line > station && across.line <= overlapEnd));
            })) continue;
            if (conflict) *conflict = {*a,*b};
            return {"highway_parallel_spacing",a->alongX ? station : a->line,a->alongX ? a->line : station,
                -1,-1,ParallelClearCells,(std::max)(0,b->line-a->line-HighwayWidth)};
        }
        return {};
    }

    HighwayDivision FindBalancedHighway(const Snapshot& scene, bool requireCliff)
    {
        using namespace MapGenHighways;
        const auto directions = HighwayDirections(scene);
        const auto step = [](XY at, int d) { return XY{at.first+dx[d],at.second+dy[d]}; };
        struct Visit { XY at; int heading, bends, option = 0; };
        constexpr int turns[] = {0, 1, 3}; // Continue, then either turn. Never reverse.
        const int maximumBends = (std::max)(4,(scene.mapWidth+scene.mapHeight)/CellsPerBend);
        for (const auto& entry : directions) for (int axis = 0; axis < 4; ++axis) {
            const auto start = entry.first;
            if (OutsideMap(scene, start) || !(entry.second & (1 << axis)) || !OutsideMap(scene, step(start, axis))) continue;
            std::vector<Visit> route{{start, (axis + 2) % 4, 0}};
            std::set<XY> traveled{start};
            while (!route.empty()) {
                auto& current = route.back();
                if (current.option == 3) {
                    traveled.erase(current.at);
                    route.pop_back();
                    continue;
                }
                const int dir = (current.heading + turns[current.option++]) % 4;
                const int bends = current.bends + (dir != current.heading);
                if (bends > maximumBends || !(directions.at(current.at) & (1 << dir))) continue;
                const auto next = step(current.at, dir);
                if (OutsideMap(scene, next)) {
                    if (route.size() < static_cast<size_t>((std::max)(3, bends * CellsPerBend))) continue;
                    std::vector<XY> centerline;
                    for (const auto& cell : route) centerline.push_back(cell.at);
                    auto division = MeasureHighwayDivision(scene, centerline, bends);
                    if (!division.Balanced()) continue;
                    division.cliffRise = HighwayCliffRise(scene, centerline);
                    if (!requireCliff || division.cliffRise >= 4 || HighwayBridgesDryValley(scene,centerline)) return division;
                    continue;
                }
                const auto adjacent = directions.find(next);
                if (adjacent == directions.end() || !(adjacent->second & (1 << ((dir + 2) % 4)))
                    || !traveled.insert(next).second) continue;
                route.push_back({next, dir, bends});
            }
        }
        return {};
    }

    std::array<XY, 12> BridgeRepairHutSites(const BridgeRepairEnd& end)
    {
        // The reference marks three terminal rows and two lanes on each shoulder.
        std::array<XY, 12> sites;
        size_t next = 0;
        for (int row = 0; row <= 2; ++row)
            for (int lane : {-3, -2, 2, 3}) sites[next++] = end.At(row, lane);
        return sites;
    }

    std::set<XY> BridgeRepairObstacles(const Snapshot& scene)
    {
        auto blocked = scene.terrainObjects ? *scene.terrainObjects : std::set<XY>{};
        blocked.insert(scene.bridgeRepairHuts.begin(), scene.bridgeRepairHuts.end());
        for (const auto& foundation : scene.foundations) blocked.insert(foundation.begin(), foundation.end());
        return blocked;
    }

    bool BridgeRepairHutGround(const Snapshot& scene, XY at)
    {
        const auto* cell = BridgeRepairWheelSurface(scene, at);
        // Wheels can cross a slope on the way to the hut. Its foundation
        // still needs the same flat surface as any other building.
        if (!cell || BuildingSlope(scene, scene.shapes, *cell)) return false;
        const auto kind = CellKind(scene, *cell);
        return kind != Kind::HighBridge && kind != Kind::WaterBridge;
    }

    std::map<XY, int> ShoreBeachCells(const Snapshot& scene, const std::vector<Placement>* pieces,
                                   std::map<XY, int>* rampObstructions, ShoreApronUse use)
    {
        std::map<XY, int> beach;
        const auto add = [&](XY at, int level, int shore) {
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const XY neighbor{at.first + dx, at.second + dy};
                    const auto land = scene.cells.find(neighbor);
                    if (land == scene.cells.end()) continue;
                    const auto& cell = land->second;
                    if (cell.level > level || cell.level + 2 < level) continue;
                    // A native bridge approach may occupy the beach. Road
                    // clearance is checked separately against the bridge ends.
                    // The same beach plan is used by the late GreenTile pass.
                    if (scene.roadShapes.count(cell.tile)) continue;
                    const auto kind = CellKind(scene, cell);
                    if (cell.level == level && kind == Kind::Ground) beach.emplace(neighbor, shore);
                    if (std::abs(dx) + std::abs(dy) != 1 || (!cell.ramp && kind != Kind::Ramp)) continue;
                    // This edge faces the shore. A lower slope can still be
                    // flush with the beach at one or both of its high corners.
                    const int facing = dx == 1 ? 3 : dx == -1 ? 1 : dy == 1 ? 0 : 2;
                    const auto edge = RampEdgeLevels(cell.level, cell.ramp, facing);
                    if (edge.first > level || edge.second < level) continue;
                    if (kind == Kind::Ground) beach.emplace(neighbor, shore);
                    else if (kind == Kind::Ramp && rampObstructions) rampObstructions->emplace(at, cell.tile);
                }
        };
        if (pieces) {
            for (const auto& p : *pieces) {
                const auto& shape = scene.shapes.at(p.tile);
                if (shape.kind != Kind::Shore) continue;
                for (const auto& f : shape.frames) {
                    const XY at{p.x+f.x,p.y+f.y};
                    if (!p.complete) {
                        const auto cell = scene.cells.find(at);
                        if (cell == scene.cells.end() || cell->second.tile != p.tile || cell->second.sub != f.sub
                            || cell->second.level != p.datum+f.z) continue;
                    }
                    add(at,p.datum+f.z,p.tile);
                }
            }
        } else for (const auto& entry : scene.cells) {
            const auto& cell = entry.second;
            const auto shore = scene.shapes.find(cell.tile);
            if (shore != scene.shapes.end() && shore->second.kind == Kind::Shore && FindFrame(shore->second,cell.sub))
                add(entry.first,cell.level,cell.tile);
        }
        // Covered filler at open water belongs to the native wall. On a
        // closed wet-cliff island, the rest of that filler also stays clear.
        // Recover the island from its tiles so the exported map has the
        // same apron as the generator's in-memory scene.
        std::map<XY, bool> closedWetCoast;
        for (auto entry = beach.begin(); entry != beach.end();) {
            const auto at = entry->first;
            const auto& cell = scene.cells.at(at);
            if (!IsCliffBackCovered(scene,at)) { ++entry; continue; }
            // Reef art is placed after beach painting. It changes naval
            // passability but the adjoining ground is still under the cliff.
            bool keepClear = TouchesWater(scene, at, cell.level, true)
                || (use == ShoreApronUse::Paint && TouchesNativeShoreWaterSide(scene, at, cell.level));
            if (!keepClear && use == ShoreApronUse::Paint) {
                auto known = closedWetCoast.find(at);
                if (known == closedWetCoast.end()) {
                    const auto island = TraceIslandCoast(scene,at);
                    const bool closed = !island.touchesBoundary && island.coast.wetCliffEdges != 0;
                    for (const auto member : island.land)
                        if (beach.count(member)) closedWetCoast.emplace(member,closed);
                    known = closedWetCoast.find(at);
                }
                keepClear = known != closedWetCoast.end() && known->second;
            }
            if (keepClear) entry = beach.erase(entry);
            else ++entry;
        }
        return beach;
    }

    std::vector<Port> PortsFor(Kind kind,int slot,int family)
    {
        std::vector<Port> ports;
        const auto add=[&](MicroCliffEnd e,Domain domain,int datum=0) {
            if(e.dir>=0)ports.push_back({e.x,e.y,e.dir,e.side,datum,domain});
        };
        if(kind==Kind::Cliff && slot>=1 && slot<=40)
            for(const auto& e:MicroCliffLinks(slot).ends)add(e,Domain::Cliff);
        if(kind==Kind::WaterCliff) {
            if(slot>=1 && slot<=22)for(const auto& e:MicroCliffLinks(slot).ends)add(e,Domain::Cliff);
            // Measured from the six native transitions in the teaching map.
            // The first two ports carry the cliff datum; the third is shore.
            if(slot==23) {add({0,0,0,2},Domain::Cliff);add({1,1,1,1},Domain::Cliff);add({0,1,3,1},Domain::Shore);}
            if(slot==24 || slot==26) {
                add({0,0,0,1},Domain::Cliff);add({0,0,3,1},Domain::Cliff);
                add({slot==24?0:1,slot==24?1:0,1,1},Domain::Shore);
            }
            if(slot==25 || slot==27) {
                add({0,0,3,1},Domain::Cliff);add({0,0,0,1},Domain::Cliff);
                add({slot==25?1:0,slot==25?0:1,2,1},Domain::Shore);
            }
            if(slot==28) {add({0,0,3,2},Domain::Cliff);add({1,1,2,1},Domain::Cliff);add({1,0,0,1},Domain::Shore);}
        }
        if(kind==Kind::Shore && slot>=1 && slot<=42)
            for(const auto& e:MicroShoreLinks(slot).ends)add(e,Domain::Shore);
        if(kind==Kind::WaterBridge) {
            // Like the ordinary shore set, these ports are indexed on the
            // dry reference frame. The mixed water edge is one frame in.
            // CompatibleShorePorts checks that the neighbouring artwork
            // actually continues that edge in the same direction.
            if(slot==1) {
                add({0,0,3,1},Domain::Shore);add({1,0,1,1},Domain::Shore);
                add({0,3,3,2},Domain::Shore);add({1,3,1,2},Domain::Shore);
            } else if(slot==2) {
                add({0,0,0,1},Domain::Shore);add({0,1,2,1},Domain::Shore);
                add({3,0,0,2},Domain::Shore);add({3,1,2,2},Domain::Shore);
            }
        }
        if(kind==Kind::Ramp)add(MicroRampEnd(slot),Domain::Cliff);
        if(kind==Kind::HighBridge) {
            if(slot==1 || slot==2) {add({0,0,0,1},Domain::Cliff);add({0,4,2,1},Domain::Cliff);}
            if(slot==3) {add({1,0,0,2},Domain::Cliff);add({1,4,2,2},Domain::Cliff);}
            if(slot==4 || slot==5) {add({0,0,3,1},Domain::Cliff);add({4,0,1,1},Domain::Cliff);}
            if(slot==6) {add({0,1,3,2},Domain::Cliff);add({4,1,1,2},Domain::Cliff);}
        }
        if(kind!=Kind::Waterfall || family<0 || family>3 || slot<1 || slot>4)return ports;
        const bool horizontal=family>=2,front=family==0 || family==2;
        const bool cap=slot==1 || slot==4,start=horizontal?slot==1:slot==4;
        const int span=slot==2?1:2;
        const auto body=[&](int u,int dir) {
            ports.push_back({horizontal?u:0,horizontal?0:u,dir,family+1,0,Domain::WaterfallBody});
        };
        if(!cap || !start)body(0,horizontal?3:0);
        if(!cap || start)body(span-1,horizontal?1:2);
        if(!cap)return ports;
        add(WaterfallCliffEnd(family,slot),Domain::Cliff);
        const int ordinary=start?(horizontal?9:1):(horizontal?25:17);
        for(bool before:{true,false}) {
            const int v=before?-2:(front?4:2),z=before?(front?4:0):(front?0:4);
            for(const auto& e:MicroShoreLinks(ordinary).ends) {
                const int x=(horizontal?0:v)+e.x+dx[e.dir],y=(horizontal?v:0)+e.y+dy[e.dir];
                const int u=horizontal?x:y,n=horizontal?y:x;
                if(u>=0 && u<2 && n>=0 && n<(front?4:2))add({x,y,e.dir^2,e.side},Domain::Shore,z);
            }
        }
        return ports;
    }

    int CliffMaterial(const Shape& shape,const Port& port)
    {
        if(port.domain!=Domain::Cliff || port.side==2)return 0;
        if(shape.kind==Kind::Cliff && shape.slot>=23)return 0;
        if(shape.kind==Kind::WaterCliff) {
            if(shape.slot<=22)return 2;
            if(shape.slot==23 || shape.slot==28)return 2;
            const bool wetLeft=shape.slot==24 || shape.slot==26;
            return (port.dir==3)==wetLeft?2:1;
        }
        if(shape.kind==Kind::HighBridge && (shape.slot==2 || shape.slot==5))return 2;
        return 1;
    }

    bool ShoreCanEndAtBack(const Shape& shape, const Placement& wall, const Port& shore)
    {
        if (!wall.complete || wall.datum != shore.datum || (shape.kind != Kind::Cliff && shape.kind != Kind::WaterCliff))
            return false;
        const int x = shore.x + dx[shore.dir], y = shore.y + dy[shore.dir];
        if (std::none_of(shape.frames.begin(), shape.frames.end(), [&](const Frame& frame) {
            return frame.z == 4 && wall.x + frame.x == x && wall.y + frame.y == y;
        })) return false;
        return std::all_of(shape.ports.begin(), shape.ports.end(), [](const Port& port) {
            return port.domain == Domain::Cliff && port.side == 2;
        }) || std::any_of(shape.ports.begin(), shape.ports.end(), [&](const Port& port) {
            return port.domain == Domain::Cliff && port.side == 2
                && ((port.dir % 2 == 0 && shore.dir == 1 && x == wall.x + port.x)
                    || (port.dir % 2 == 1 && shore.dir == 2 && y == wall.y + port.y));
        });
    }

    bool CompatibleCliffPorts(const Shape& a,const Port& pa,const Shape& b,const Port& pb)
    {
        if((a.kind==Kind::WaterCliff && a.slot<=22 && b.kind==Kind::Ramp)
            || (b.kind==Kind::WaterCliff && b.slot<=22 && a.kind==Kind::Ramp))return false;
        const int ma=CliffMaterial(a,pa),mb=CliffMaterial(b,pb);
        return !ma || !mb || ma==mb;
    }

    bool CompatibleShorePorts(const Shape& a, const Port& pa, const Shape& b, const Port& pb)
    {
        if (a.kind != Kind::WaterBridge && b.kind != Kind::WaterBridge) return true;
        const bool firstIsBridge = a.kind == Kind::WaterBridge;
        const auto& bridge = firstIsBridge ? a : b;
        const auto& shore = firstIsBridge ? b : a;
        const auto& bank = firstIsBridge ? pa : pb;
        if (shore.kind != Kind::Shore) return false;
        // WBRDGE01/02 continue the two parallel shore bands at their
        // flanks. A corner may match the dry reference port while turning
        // its mixed edge back into the crossing or the opposite bank.
        const int straight = (bridge.slot == 1 ? 4 : 12) + (bank.side == 2 ? 16 : 0);
        return shore.slot >= straight - 3 && shore.slot <= straight;
    }

    NativeStraightStrip StraightStrip(Kind kind, int slot)
    {
        constexpr NativeStraightStrip shores[] = {{4,1,1,0},{12,9,0,1},{20,17,1,0},{28,25,0,1}};
        constexpr NativeStraightStrip cliffs[] = {{8,5,1,0},{18,15,0,1},{26,23,1,0},{38,35,0,1}};
        if (kind != Kind::Shore && kind != Kind::Cliff && kind != Kind::WaterCliff) return {};
        for (const auto strip : (kind == Kind::Shore ? shores : cliffs)) {
            if (kind == Kind::WaterCliff && strip.wide > 22) continue;
            if (slot == strip.narrow || (slot >= strip.wide && slot < strip.wide+3)) return strip;
        }
        return {};
    }

    bool ReframeNativeStrip(Snapshot& trial, std::initializer_list<Placement> from,
                            std::initializer_list<Placement> to, bool preservesReservation)
    {
        using PortKey = std::tuple<int,int,int,int,int,int>;
        const auto exterior = [&](std::initializer_list<Placement> images) {
            std::multiset<PortKey> result;
            for (const auto& image : images) for (const auto& p : trial.shapes.at(image.tile).ports) {
                const int x = image.x+p.x, y = image.y+p.y, z = image.datum+p.datum;
                const int domain = static_cast<int>(p.domain);
                const PortKey across{x+dx[p.dir],y+dy[p.dir],p.dir^2,p.side,z,domain};
                const auto found = result.find(across);
                if (found != result.end()) result.erase(found);
                else result.emplace(x,y,p.dir,p.side,z,domain);
            }
            return result;
        };
        using Surface = std::tuple<int,int,int>;
        std::map<XY,Surface> surfaces;
        for (const auto& image : from) {
            const auto& shape = trial.shapes.at(image.tile);
            // Bridge deck overlays keep their grade and wet/dry support
            // when the shore underneath is reframed. The finished map
            // rechecks the whole deck with its original overlay.
            const bool bridgeBank = preservesReservation && shape.kind == Kind::Shore;
            for (const auto& f : shape.frames) {
                const XY at{image.x+f.x,image.y+f.y};
                const auto cell = trial.cells.find(at);
                if (cell == trial.cells.end() || (cell->second.locked && !preservesReservation)
                    || (cell->second.overlay >= 0 && !(bridgeBank && (MapGenBridgeTiles::Low(cell->second.overlay)
                        || MapGenBridgeTiles::High(cell->second.overlay))))
                    || cell->second.tile != image.tile || cell->second.sub != f.sub
                    || cell->second.level != image.datum+f.z || cell->second.ramp != f.ramp
                    || !surfaces.emplace(at,Surface{image.datum+f.z,f.ramp,f.terrain}).second) return false;
            }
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

    bool RepeatsWideStripArt(const Snapshot& scene, const Placement& piece)
    {
        const auto found = scene.shapes.find(piece.tile);
        if (found == scene.shapes.end() || found->second.frames.empty()) return false;
        const auto& art = found->second;
        const auto strip = StraightStrip(art.kind,art.slot);
        if (!strip.wide || art.slot == strip.narrow) return false;
        for (int direction : {-2,2}) {
            const int x = piece.x+direction*strip.dx, y = piece.y+direction*strip.dy;
            if (std::all_of(art.frames.begin(),art.frames.end(),[&](const Frame& f) {
                const auto cell = scene.cells.find({x+f.x,y+f.y});
                return cell != scene.cells.end() && cell->second.tile == piece.tile && cell->second.sub == f.sub
                    && cell->second.level == piece.datum+f.z && cell->second.ramp == f.ramp;
            })) return true;
        }
        return false;
    }

    struct RampContour {
        std::array<const Placement*,2> flanks;
        std::array<Port,2> ends; // World-space cliff ports. A corner can change the visible cliff side.
        std::vector<XY> centers; // First/last belong to the flanks; all others are actual +2 tread cells.
    };

    // The audit keeps placements sorted by anchor and tile. Both hard
    // validation and contour tracing use the same split-flank pairing rule.
    static const Placement* CompleteRampMate(const std::vector<Placement>& pieces, const Placement& p,
                                             int slot, RampMateOffset mate)
    {
        const Anchor anchor{p.x+mate.x,p.y+mate.y,p.tile+mate.slot-slot};
        const auto found = std::lower_bound(pieces.begin(),pieces.end(),anchor,
            [](const Placement& part,const Anchor& key) { return std::tie(part.x,part.y,part.tile)<key; });
        if (found == pieces.end() || std::tie(found->x,found->y,found->tile) != anchor
            || found->datum != p.datum || !found->complete) return nullptr;
        return &*found;
    }

    static std::vector<RampContour> CollectRampContours(const Snapshot& scene,
        const std::vector<Placement>& images, int datum = -1, std::set<XY>* treads = nullptr)
    {
        struct Flank { const Placement* piece; Port port; XY center; int slope, hand; };
        std::vector<Flank> flanks;
        std::map<XY,int> byCenter;
        for (const auto& piece : images) {
            const auto& shape = scene.shapes.at(piece.tile);
            if (!piece.complete || shape.kind != Kind::Ramp || (datum>=0 && datum!=piece.datum)) continue;
            const auto port = std::find_if(shape.ports.begin(),shape.ports.end(),
                [](const Port& p) { return p.domain == Domain::Cliff; });
            if (port == shape.ports.end()) continue;
            const auto* inner = &piece;
            const auto mate = RampMate(shape.slot);
            if (mate.slot) {
                // On R7/R10 the external cliff port and the +2 frame are on
                // different TMPs. Both halves must belong to this assembly.
                inner = CompleteRampMate(images,piece,shape.slot,mate);
                if (!inner) continue;
            }
            for (const auto& f : scene.shapes.at(inner->tile).frames) {
                if (f.z != 2 || f.ramp < 1 || f.ramp > 4) continue;
                const XY at{inner->x+f.x,inner->y+f.y};
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end() || cell->second.tile != inner->tile || cell->second.sub != f.sub
                    || cell->second.level != piece.datum+2 || BuildingSlope(scene,scene.shapes,cell->second) != f.ramp) continue;
                Port outer = *port;
                outer.x += piece.x; outer.y += piece.y; outer.datum += piece.datum;
                const auto& z = MapGenHills::Corners[f.ramp];
                const int inward = outer.dir^2;
                const int hand = dx[inward]*(z[3]-z[0])-dy[inward]*(z[1]-z[0]);
                if (!hand) continue;
                const auto [it,unique] = byCenter.emplace(at,static_cast<int>(flanks.size()));
                if (!unique) it->second = -1;
                flanks.push_back({&piece,outer,at,f.ramp,hand});
            }
        }

        std::vector<RampContour> result;
        for (int id = 0; id < static_cast<int>(flanks.size()); ++id) {
            const auto& first = flanks[id];
            if (byCenter.at(first.center) != id) continue;
            const int target = first.piece->datum+2;
            const auto profile = [](int level, int slope, int side) -> XY {
                const auto [a,b] = OrderedRampEdge(slope,side);
                return {level+a,level+b};
            };
            // Use the surface at target+1/2 to identify the two edges of
            // the same grade. The exported vertices are *cell centers* at
            // target, never these auxiliary edge crossings.
            const auto crosses = [target](XY edge) {
                return (edge.first <= target) != (edge.second <= target);
            };
            int dir = first.port.dir^2, slope = first.slope, level = target;
            XY at = first.center;
            std::vector<XY> centers{at};
            std::set<XY> visited{at};
            std::vector<XY> tread;
            for (;;) {
                const auto edge = profile(level,slope,dir);
                if (!crosses(edge)) break;
                at = {at.first+dx[dir],at.second+dy[dir]};
                if (!visited.insert(at).second) break;
                const auto end = byCenter.find(at);
                if (end != byCenter.end()) {
                    // Canonical endpoint order emits each reversible crossing once.
                    if (end->second <= id) break;
                    const auto& other = flanks[end->second];
                    if (other.port.dir == dir && first.hand == -other.hand && first.piece->datum == other.piece->datum
                        && profile(target,other.slope,dir^2) == edge) {
                        if (treads) treads->insert(tread.begin(),tread.end());
                        centers.push_back(at);
                        result.push_back({{first.piece,other.piece},{first.port,other.port},std::move(centers)});
                    }
                    break;
                }
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end() || CellKind(scene,cell->second) != Kind::Ground) break;
                level = cell->second.level;
                slope = BuildingSlope(scene,scene.shapes,cell->second);
                const int entry = dir^2;
                if (profile(level,slope,entry) != edge) break;
                if (treads) tread.push_back(at);
                // A two-level TMP based at target-1 can carry the surface
                // between diagonally adjacent target cells. Traverse it to
                // prove continuity but leave it out of the centerline.
                if (level == target) centers.push_back(at);
                int exit = -1;
                for (int side = 0; side < 4; ++side) if (side != entry) {
                    if (crosses(profile(level,slope,side))) {
                        if (exit >= 0) { exit = -1; break; }
                        exit = side;
                    }
                }
                if (exit < 0) break;
                dir = exit;
            }
        }
        return result;
    }

    std::vector<std::pair<size_t,size_t>> NativeRampPairs(const Snapshot& scene,
        const std::vector<Placement>& images, int datum)
    {
        std::vector<std::pair<size_t,size_t>> pairs;
        for (const auto& ramp : CollectRampContours(scene,images,datum))
            pairs.emplace_back(ramp.flanks[0]-images.data(),ramp.flanks[1]-images.data());
        return pairs;
    }

    std::vector<std::vector<XY>> NativeRampTreadPaths(const Snapshot& scene, const std::vector<Placement>& images)
    {
        const auto portAt = [](const Port& p) -> XY { return {2*p.x+dx[p.dir],2*p.y+dy[p.dir]}; };
        std::vector<std::vector<XY>> paths;
        for (const auto& ramp : CollectRampContours(scene,images)) {
            auto& line=paths.emplace_back();
            line.reserve(ramp.centers.size()+2);
            line.push_back(portAt(ramp.ends.front()));
            for (const auto [x,y] : ramp.centers) line.emplace_back(2*x,2*y);
            line.push_back(portAt(ramp.ends.back()));
        }
        return paths;
    }

    std::set<XY> NativeRampTreadCells(const Snapshot& scene)
    {
        // Only the actual ramp TMPs are needed here. One native frame
        // identifies each candidate, and the remaining frames prove it.
        std::vector<Placement> images;
        for (const auto& [at,cell] : scene.cells) {
            const auto shape = scene.shapes.find(cell.tile);
            if (shape == scene.shapes.end() || shape->second.kind != Kind::Ramp || shape->second.frames.empty()) continue;
            const auto& first = shape->second.frames.front();
            if (cell.sub != first.sub) continue;
            const Placement image{at.first-first.x,at.second-first.y,cell.tile,cell.level-first.z};
            const auto matches = [&](const Frame& frame) {
                const auto part = scene.cells.find({image.x+frame.x,image.y+frame.y});
                return part != scene.cells.end() && part->second.tile == image.tile && part->second.sub == frame.sub
                    && part->second.level == image.datum+frame.z && part->second.ramp == frame.ramp;
            };
            if (std::all_of(shape->second.frames.begin(),shape->second.frames.end(),matches))
                images.push_back(image);
        }
        std::sort(images.begin(),images.end(),[](const Placement& a,const Placement& b) {
            return std::tie(a.x,a.y,a.tile)<std::tie(b.x,b.y,b.tile);
        });
        std::set<XY> treads;
        CollectRampContours(scene,images,-1,&treads);
        return treads;
    }

    bool NativeCliffRampsSpaced(const Snapshot& scene, const Audit& audit, int datum,
        int minimumSpacing, const std::vector<Placement>& changed)
    {
        const auto ramps = CollectRampContours(scene, audit.pieces, datum);
        if (ramps.size() < 2) return true;

        std::vector<size_t> roots(audit.pieces.size());
        for (size_t i = 0; i < roots.size(); ++i) roots[i] = i;
        const auto root = [&](size_t i) {
            while (roots[i] != i) {
                roots[i] = roots[roots[i]];
                i = roots[i];
            }
            return i;
        };
        const auto join = [&](size_t a, size_t b) { roots[root(a)] = root(b); };
        const auto id = [&](const Placement* p) { return static_cast<size_t>(p - audit.pieces.data()); };
        for (const auto& ramp : ramps) join(id(ramp.flanks[0]), id(ramp.flanks[1]));

        using End = std::pair<const Placement*, Port>;
        std::multimap<Key, End> ports;
        const auto key = [](const Port& p) { return Key{p.x,p.y,p.dir,p.side,p.datum,p.domain}; };
        for (const auto& p : audit.pieces) {
            if (!p.complete || p.datum != datum) continue;
            const auto& shape = scene.shapes.at(p.tile);
            for (auto end : shape.ports) {
                if (end.domain != Domain::Cliff) continue;
                end.x += p.x;
                end.y += p.y;
                end.datum += p.datum;
                Port peer = end;
                peer.x += dx[end.dir];
                peer.y += dy[end.dir];
                peer.dir ^= 2;
                const auto mates = ports.equal_range(key(peer));
                for (auto it = mates.first; it != mates.second; ++it) {
                    const auto& [other, port] = it->second;
                    if (CompatibleCliffPorts(shape, end, scene.shapes.at(other->tile), port))
                        join(id(&p), id(other));
                }
                ports.emplace(key(end), End{&p,end});
            }
        }

        const auto wasChanged = [&](const RampContour& ramp) {
            return changed.empty() || std::any_of(changed.begin(), changed.end(), [&](const Placement& p) {
                return std::any_of(ramp.flanks.begin(), ramp.flanks.end(), [&](const Placement* flank) {
                    return std::tie(p.x,p.y,p.tile,p.datum) == std::tie(flank->x,flank->y,flank->tile,flank->datum);
                });
            });
        };
        for (size_t i = 0; i < ramps.size(); ++i) for (size_t j = 0; j < i; ++j) {
            const auto& a = ramps[i];
            const auto& b = ramps[j];
            if (root(id(a.flanks[0])) != root(id(b.flanks[0])) || (!wasChanged(a) && !wasChanged(b))) continue;
            for (const auto p : a.centers) for (const auto q : b.centers)
                if (std::abs(p.first-q.first)+std::abs(p.second-q.second) < minimumSpacing) return false;
        }
        return true;
    }

    bool NewNativeCliffRampsSpaced(const Snapshot& original, const Snapshot& draft, const Audit& audit,
        int minimumSpacing)
    {
        std::map<int,std::vector<Placement>> additions;
        for (const auto& p : audit.pieces) {
            if (!p.complete) continue;
            const auto& shape = draft.shapes.at(p.tile);
            if (shape.kind != Kind::Ramp) continue;
            if (std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& f) {
                const auto old = original.cells.find({p.x+f.x,p.y+f.y});
                return old == original.cells.end() || old->second.tile != p.tile
                    || old->second.sub != f.sub || old->second.level != p.datum+f.z;
            })) additions[p.datum].push_back(p);
        }
        return std::all_of(additions.begin(),additions.end(),[&](const auto& entry) {
            return NativeCliffRampsSpaced(draft,audit,entry.first,minimumSpacing,entry.second);
        });
    }

    #include "MapGenShoreLandmarkSamples.inl"

    struct ShoreLandmarkTrace {
        const XY* points = nullptr; // Doubled local X/Y, including both native port centers.
        size_t count = 0;
        size_t InteriorCount() const { return count ? count-2 : 0; }
    };

    static ShoreLandmarkTrace LandmarkTrace(const Shape& shape)
    {
        if (shape.kind != Kind::Shore || shape.slot < 41 || shape.ports.size() != 2) return {};
        ShoreLandmarkTrace trace;
        if (shape.slot == 41 && shape.width == 6 && shape.height == 4)
            trace = shape.snowShoreArt ? ShoreLandmarkTrace{snowShore41,std::size(snowShore41)}
                                      : ShoreLandmarkTrace{temperateShore41,std::size(temperateShore41)};
        if (shape.slot == 42 && shape.width == 9 && shape.height == 5)
            trace = shape.snowShoreArt ? ShoreLandmarkTrace{snowShore42,std::size(snowShore42)}
                                      : ShoreLandmarkTrace{temperateShore42,std::size(temperateShore42)};
        if (!trace.count) return {};
        const auto center=[](const Port& p) { return XY{2*p.x+dx[p.dir],2*p.y+dy[p.dir]}; };
        const XY a=center(shape.ports[0]), b=center(shape.ports[1]);
        const XY first=trace.points[0], last=trace.points[trace.count-1];
        return ((a==first && b==last) || (a==last && b==first)) ? trace : ShoreLandmarkTrace{};
    }

    template<class Visit>
    static void WalkNativeContours(const Snapshot& scene, const Audit& audit, Domain domain, Visit visit,
                                   const std::vector<RampContour>* ramps = nullptr, bool waterCoast = false,
                                   bool traceLandmarks = false)
    {
        using End = std::pair<int, int>;
        struct Node {
            const Shape* shape;
            const Placement* piece;
            std::array<Port, 2> ends;
            int geometry; // Ramp crossings carry measured points, not a repeated native-art family.
            std::array<End, 2> mates{End{-1, -1}, End{-1, -1}};
            const RampContour* ramp = nullptr;
        };
        struct ContourArt {
            const Shape* shape = nullptr;
            std::array<Port, 2> ends{};
            int geometry = -1;
            uint8_t corner = 0;
        };
        std::vector<Node> nodes;
        nodes.reserve(audit.pieces.size());
        std::map<std::vector<int>, int> families;
        std::unordered_map<int, ContourArt> artByTile;
        std::vector<uint8_t> corners;
        const auto key = [](const Port& p) { return Key{p.x,p.y,p.dir,p.side,p.datum,p.domain}; };
        for (const auto& piece : audit.pieces)
        {
            if (!piece.complete) continue;
            const auto& original = scene.shapes.at(piece.tile);
            if (waterCoast && original.kind == Kind::WaterBridge) {
                // A shallow native bridge carries two independent banks.
                for (int side : {1,2}) {
                    std::array<Port,2> ends{};
                    int count = 0;
                    for (auto p : original.ports) {
                        if (p.domain != domain || p.side != side) continue;
                        p.x += piece.x;
                        p.y += piece.y;
                        p.datum += piece.datum;
                        if (count < 2) ends[count] = p;
                        ++count;
                    }
                    if (count == 2) nodes.push_back({&original,&piece,ends,-1});
                }
                continue;
            }
            if (waterCoast && original.kind == Kind::WaterCliff) {
                // A mixed end image joins an ordinary beach to the wet
                // side of the cliff. Its dry cliff port is a different path.
                std::array<Port,2> ends{};
                int count = 0;
                for (auto p : original.ports) {
                    if (p.domain != Domain::Shore && CliffMaterial(original,p) != 2) continue;
                    p.x += piece.x;
                    p.y += piece.y;
                    p.datum += piece.datum;
                    if (count < 2) ends[count] = p;
                    ++count;
                }
                if (count == 2) nodes.push_back({&original,&piece,ends,-1});
                continue;
            }
            const auto [found, inserted] = artByTile.try_emplace(piece.tile);
            auto& art = found->second;
            if (inserted) {
                const auto& shape = scene.shapes.at(piece.tile);
                if (domain == Domain::Shore ? shape.kind != Kind::Shore
                    : (shape.kind != Kind::Cliff && shape.kind != Kind::WaterCliff)) continue;
                size_t ends = 0;
                for (const auto& port : shape.ports) if (port.domain == domain) {
                    if (ends < art.ends.size()) art.ends[ends] = port;
                    ++ends;
                }
                if (ends != art.ends.size()) continue;
                const auto [family, newFamily] = families.emplace(
                    MapGenPathStyle::NativeGeometry(shape.ports, shape.frames), static_cast<int>(families.size()));
                art.shape = &shape;
                art.geometry = family->second;
                art.corner = domain == Domain::Cliff
                    ? MapGenPathStyle::CliffCorner(art.ends[0],art.ends[1])
                    : MapGenPathStyle::ChangesCourse(art.ends[0],art.ends[1]);
                if (newFamily) corners.push_back(0);
            }
            if (!art.shape) continue;
            corners[art.geometry] = art.corner;
            Node node{art.shape, &piece, art.ends, art.geometry};
            for (auto& port : node.ends) {
                port.x += piece.x;
                port.y += piece.y;
                port.datum += piece.datum;
            }
            // Shore ports mark the dry reference edge of the image. If
            // both ports are clipped by the map, its surviving water
            // frames cannot form a visible shoreline run.
            if (domain == Domain::Shore && std::all_of(node.ends.begin(),node.ends.end(),[&](const Port& port) {
                const XY at{port.x,port.y};
                return !scene.cells.count(at) && OutsideMap(scene,at);
            })) continue;
            nodes.push_back(std::move(node));
        }
        if (ramps) for (const auto& ramp : *ramps) {
            Node node{&scene.shapes.at(ramp.flanks[0]->tile),ramp.flanks[0],ramp.ends,-1};
            node.ramp = &ramp;
            nodes.push_back(node);
        }
        const auto endShape = [&](const Node& node, int end) -> const Shape& {
            return node.ramp ? scene.shapes.at(node.ramp->flanks[end]->tile) : *node.shape;
        };
        // Contour scoring rebuilds this short-lived index for each draft.
        // Keep the ports in a single allocation and compare the full key
        // on collisions so the same walk applies to cropped layouts.
        struct PortSlot { int node = -1, end = -1; bool unique = true; };
        size_t slots = 1;
        while (slots < nodes.size()*4) slots *= 2;
        std::vector<PortSlot> ports(slots);
        const auto locate = [&](const Key& wanted) -> PortSlot& {
            const size_t mask = ports.size()-1;
            size_t index = PortKeyHash{}(wanted) & mask;
            for (;;) {
                auto& slot = ports[index];
                if (slot.node < 0 || key(nodes[slot.node].ends[slot.end]) == wanted) return slot;
                index = (index+1) & mask;
            }
        };
        // The walker only accepts a unique opposite port.
        for (int id = 0; id < static_cast<int>(nodes.size()); ++id) {
            for (int end = 0; end < 2; ++end) {
                auto& slot = locate(key(nodes[id].ends[end]));
                if (slot.node < 0) slot = {id,end,true};
                else slot.unique = false;
            }
        }
        for (int id = 0; id < static_cast<int>(nodes.size()); ++id) {
            auto& node = nodes[id];
            for (int end = 0; end < 2; ++end) {
                const auto& p = node.ends[end];
                if (ramps && !locate(key(p)).unique) continue;
                const auto& next = locate({p.x+dx[p.dir],p.y+dy[p.dir],p.dir^2,p.side,p.datum,p.domain});
                if (next.node < 0 || !next.unique || next.node == id) continue;
                const End peer{next.node,next.end};
                if (p.domain == Domain::Cliff && !CompatibleCliffPorts(
                    endShape(node,end), p, endShape(nodes[peer.first],peer.second), nodes[peer.first].ends[peer.second])) continue;
                if (waterCoast && p.domain == Domain::Shore && !CompatibleShorePorts(
                    endShape(node,end), p, endShape(nodes[peer.first],peer.second), nodes[peer.first].ends[peer.second])) continue;
                node.mates[end] = peer;
            }
        }
        const auto point = [](const Port& p) {
            return std::make_pair(p.x + .5*dx[p.dir], p.y + .5*dy[p.dir]);
        };
        std::vector<bool> visited(nodes.size());
        const auto walk = [&](int start, int incoming) {
            std::vector<std::pair<double,double>> line{point(nodes[start].ends[incoming])};
            std::vector<const Placement*> run;
            std::vector<int> types;
            int id = start, entry = incoming;
            while (id >= 0 && !visited[id])
            {
                visited[id] = true;
                const auto& node = nodes[id];
                run.push_back(node.piece);
                types.push_back(node.geometry);
                if (node.ramp) {
                    const auto& centers = node.ramp->centers;
                    if (entry == 0) line.insert(line.end(),centers.begin(),centers.end());
                    else line.insert(line.end(),centers.rbegin(),centers.rend());
                } else if (domain == Domain::Shore && (waterCoast || traceLandmarks)) {
                    const auto trace = LandmarkTrace(*node.shape);
                    if (trace.count) {
                        const auto& p = *node.piece;
                        const auto& port = node.ends[entry];
                        const XY first{2*(port.x-p.x)+dx[port.dir],2*(port.y-p.y)+dy[port.dir]};
                        const bool forward = first == trace.points[0];
                        for (size_t i=1; i+1<trace.count; ++i) {
                            const auto [x,y] = trace.points[forward ? i : trace.count-1-i];
                            line.emplace_back(p.x+.5*x,p.y+.5*y);
                        }
                    }
                }
                line.push_back(point(node.ends[entry^1]));
                std::tie(id, entry) = node.mates[entry^1];
            }
            visit(line, run, types, corners, id == start);
        };
        for (int id = 0; id < static_cast<int>(nodes.size()); ++id)
            for (int end = 0; end < 2 && !visited[id]; ++end)
                if (nodes[id].mates[end].first < 0) walk(id, end);
        for (int id = 0; id < static_cast<int>(nodes.size()); ++id)
            if (!visited[id]) walk(id, 0);
    }

    std::vector<MapGenMacroContour::NativeSite> MacroContourSites(const Snapshot& scene,const Audit& audit,Domain domain,
        double waveDetail)
    {
        using namespace MapGenMacroContour;
        const FitLimits limits(waveDetail);
        const auto ramps=domain==Domain::Cliff ? CollectRampContours(scene,audit.pieces) : std::vector<RampContour>{};
        std::map<const Placement*,size_t> extraPoints;
        for(const auto& ramp:ramps) extraPoints.emplace(ramp.flanks[0],ramp.centers.size());
        std::vector<NativeSite> sites;
        WalkNativeContours(scene,audit,domain,[&](const auto& line,const auto& run,const auto& types,const auto&,bool closed) {
            if(line.size()<2 || run.empty()) return;
            std::vector<double> ends;
            size_t vertex=0;
            double length=0;
            for(const auto* piece:run) {
                const auto ramp=extraPoints.find(piece);
                const size_t last=vertex+1+(domain==Domain::Shore ? LandmarkTrace(scene.shapes.at(piece->tile)).InteriorCount()
                                      : ramp==extraPoints.end() ? 0 : ramp->second);
                while(vertex<last) {
                    length+=std::hypot(line[vertex+1].first-line[vertex].first,line[vertex+1].second-line[vertex].second);
                    ++vertex;
                }
                ends.push_back(length);
            }
            if(length<10) return;
            struct Peak { double severity=0,station=0; XY center{}; int span=0; };
            const int count=static_cast<int>(std::ceil(length));
            std::vector<Peak> peaks(count);
            SurveyStations(line,closed,[&](double x,double y,int span,double severity,double station) {
                if(!PlausibleFit(severity,span)) return;
                if(closed && station>=length) station-=length;
                auto& peak=peaks[std::clamp(static_cast<int>(station),0,count-1)];
                if(severity>peak.severity)
                    peak={severity,station,{static_cast<int>(std::lround(x)),static_cast<int>(std::lround(y))},span};
            },limits);
            std::sort(peaks.begin(),peaks.end(),[](const Peak& a,const Peak& b) {
                return a.severity!=b.severity ? a.severity>b.severity : a.station<b.station;
            });
            if(!peaks.front().severity) return;
            auto chain=std::make_shared<NativeChain>();
            chain->points=line;chain->closed=closed;
            if(closed && chain->points.front()==chain->points.back()) chain->points.pop_back();
            for(size_t k=0;k<run.size();++k) if(types[k]>=0) {
                const auto& p=*run[k];
                chain->nativePieces.push_back({p.x,p.y,p.tile,p.datum});
            }
            std::vector<bool> occupied(count);
            for(const auto& peak:peaks) {
                if(!peak.severity) break;
                const int at=std::clamp(static_cast<int>(peak.station),0,count-1);
                if(occupied[at]) continue;
                NativeSite site{peak.center,peak.severity,{},chain};
                const int parts=static_cast<int>(run.size());
                const auto add=[&](int id) {
                    if(closed) id=(id+parts)%parts;
                    if(id<0 || id>=parts || types[id]<0) return;
                    const auto& p=*run[id];
                    const PieceKey key{p.x,p.y,p.tile,p.datum};
                    if(std::find(site.pieces.begin(),site.pieces.end(),key)==site.pieces.end()) site.pieces.push_back(key);
                };
                for(double delta:{-4.,-2.,0.,2.,4.}) {
                    double s=peak.station+delta;
                    if(closed) { if(s<0) s+=length; if(s>=length) s-=length; }
                    const int id=(std::min)(parts-1,static_cast<int>(std::lower_bound(ends.begin(),ends.end(),s)-ends.begin()));
                    add(id);
                    if(types[id]<0) {add(id-1);add(id+1);}
                }
                if(site.pieces.empty()) continue;
                sites.push_back(std::move(site));
                // Only neighbouring stations of this chain compete. Opposite
                // banks of a narrow channel, and superposed grades, each own
                // their actual native pieces and can be fitted independently.
                // Two ten-cell fits whose centres are five cells apart
                // already have half their support on different ground.
                // A fixed exclusion radius of eight hid the second one.
                // Long fits retain precedence over their immediate shoulders.
                const int radius=(std::min)(8,static_cast<int>(peak.span*.45));
                for(int offset=-radius;offset<=radius;++offset) {
                    const int index=at+offset;
                    if(closed) occupied[(index+count)%count]=true;
                    else if(index>=0 && index<count) occupied[index]=true;
                }
            }
        // A quiet beach may arrive from a much longer wet cliff or through
        // a bridge. Keep those fixed shoulders in the measured line while
        // retaining only editable native pieces as splice candidates above.
        },domain==Domain::Cliff ? &ramps : nullptr,domain==Domain::Shore,true);
        std::stable_sort(sites.begin(),sites.end(),[](const NativeSite& a,const NativeSite& b) {
            return a.severity!=b.severity ? a.severity>b.severity : a.center<b.center;
        });
        return sites;
    }

    void RecordContourPatches(const Snapshot& before,const Snapshot& after,Domain domain,std::vector<ContourPatch>& patches)
    {
        using Side=ContourPatch::Side;
        std::map<XY,std::pair<Side,int>> moved;
        for(const auto& [at,a]:before.cells) {
            const auto found=after.cells.find(at);
            if(found==after.cells.end()) continue;
            const auto& b=found->second;
            if(a.tile==b.tile && a.sub==b.sub && a.level==b.level) continue;
            if(domain==Domain::Shore) {
                const bool wet=IsWetSurface(after,b);
                if(wet!=IsWetSurface(before,a)) moved.emplace(at,std::make_pair(wet?Side::Wet:Side::Dry,0));
            } else {
                const int oldLevel=a.level-before.baseLevel, newLevel=b.level-after.baseLevel;
                if(std::abs(newLevel-oldLevel)>=4)
                    moved.emplace(at,std::make_pair(newLevel>oldLevel?Side::Upper:Side::Lower,(newLevel+oldLevel)/2));
            }
        }
        // Opposite shoulders cannot compensate for each other. Separate
        // connected changes by side and elevation. Isolated alignment edits
        // do not establish a macro landform.
        while(!moved.empty()) {
            const auto [at,key]=*moved.begin();
            ContourPatch patch{key.first,key.second,{at}};
            moved.erase(moved.begin());
            for(size_t i=0;i<patch.cells.size();++i) {
                const auto [x,y]=patch.cells[i];
                for(int dir=0;dir<4;++dir) {
                    const auto other=moved.find({x+dx[dir],y+dy[dir]});
                    if(other!=moved.end() && other->second==key) {
                        patch.cells.push_back(other->first);
                        moved.erase(other);
                    }
                }
            }
            if(patch.cells.size()>=3) patches.push_back(std::move(patch));
        }
    }

    template<class Lookup>
    static Issue CheckContourSupport(const Snapshot& scene,const std::vector<ContourPatch>& patches,Lookup lookup)
    {
        using Side=ContourPatch::Side;
        for(const auto& patch:patches) {
            int kept=0;
            XY changed=patch.cells.front();
            for(auto at:patch.cells) {
                const auto found=lookup(at);
                bool fits=false;
                if(found) {
                    const auto& cell=*found;
                    const int level=cell.level-scene.baseLevel;
                    switch(patch.side) {
                    case Side::Wet: fits=IsWetSurface(scene,cell); break;
                    case Side::Dry: fits=!IsWetSurface(scene,cell); break;
                    case Side::Upper: case Side::Lower:
                        fits=level==patch.middleLevel ? BuildingSlope(scene,scene.shapes,cell)>0
                             : patch.side==Side::Upper ? level>patch.middleLevel : level<patch.middleLevel;
                        break;
                    }
                }
                if(fits) ++kept;
                else changed=at;
            }
            const int required=(2*static_cast<int>(patch.cells.size())+2)/3;
            if(kept<required) return {"contour_patch_lost",changed.first,changed.second,-1,-1,required,kept};
        }
        return {};
    }

    Issue ContourPatchRegression(const Snapshot& scene,const std::vector<ContourPatch>& patches)
    {
        return CheckContourSupport(scene,patches,[&](XY at) -> const Cell* {
            const auto found=scene.cells.find(at);
            return found==scene.cells.end() ? nullptr : &found->second;
        });
    }

    // Offline fits follow the native half-cell ports and the validated +2
    // ramp centers. The original per-image style checks use only native art.
    void WriteNativeContourPaths(std::ostream& out, const Snapshot& scene, const Audit& audit)
    {
        const auto ramps = CollectRampContours(scene,audit.pieces);
        std::map<const Placement*,size_t> rampCenters;
        for (const auto& ramp : ramps) rampCenters.emplace(ramp.flanks[0],ramp.centers.size());
        out << '[';
        bool first = true;
        for (const auto domain : {Domain::Shore,Domain::Cliff}) {
            WalkNativeContours(scene,audit,domain,[&](const auto& line,const auto& pieces,const auto&,const auto&,bool closed) {
                if (!first) out << ',';
                first = false;
                out << "{\"kind\":\"" << (domain == Domain::Shore ? "shore" : "cliff")
                    << "\",\"datum\":" << pieces.front()->datum << ",\"closed\":" << (closed ? "true" : "false")
                    << ",\"points\":[";
                for (size_t i = 0; i < line.size(); ++i) {
                    if (i) out << ',';
                    out << '[' << line[i].first << ',' << line[i].second << ']';
                }
                out << ']';
                if (domain == Domain::Cliff) {
                    out << ",\"ramp_spans\":[";
                    size_t index = 0;
                    bool firstSpan = true;
                    for (const auto* piece : pieces) {
                        const auto ramp = rampCenters.find(piece);
                        if (ramp != rampCenters.end()) {
                            const auto count = ramp->second;
                            if (!firstSpan) out << ',';
                            out << "{\"first\":" << index << ",\"last\":" << index+count+1
                                << ",\"middle_cells\":" << count-2 << '}';
                            firstSpan = false;
                            index += count;
                        }
                        ++index;
                    }
                    out << ']';
                }
                out << '}';
            }, domain == Domain::Cliff ? &ramps : nullptr,false,true);
        }
        out << ']';
    }

    #include "MapGenCorpusContours.inl"

    static bool WholeNativeFootprint(const Snapshot& scene, const Placement& piece)
    {
        const auto& frames = scene.shapes.at(piece.tile).frames;
        return std::all_of(frames.begin(),frames.end(),[&](const Frame& f) {
            return scene.cells.count({piece.x+f.x,piece.y+f.y}) != 0;
        });
    }

    static void AuditStripArt(const Snapshot& scene, Audit& audit, Domain domain, const char* code)
    {
        WalkNativeContours(scene,audit,domain,[&](const auto&,const auto& pieces,const auto&,const auto&,bool closed) {
            for (size_t i = 0; i < pieces.size(); ++i) {
                if (i+1 == pieces.size() && (!closed || i == 0)) break;
                const auto& a = *pieces[i];
                const auto& b = *pieces[(i+1)%pieces.size()];
                if (a.tile != b.tile) continue;
                const auto& art = scene.shapes.at(a.tile);
                if (StraightStrip(art.kind,art.slot).wide && WholeNativeFootprint(scene,a) && WholeNativeFootprint(scene,b))
                    audit.issues.push_back({code,b.x,b.y,b.tile,a.tile,1,2,-1,false});
            }
        });
    }

    template<class Visit>
    static void VisitDistinctPatterns(const std::vector<std::pair<double,double>>& line, bool closed,
                                      double limit, bool cliffs, Visit visit)
    {
        std::vector<MapGenPathStyle::PatternRun> patterns;
        MapGenPathStyle::ForEachPatternRun(line,closed,[&](const auto& run) {
            if (run.reach > limit) patterns.push_back(run);
        },cliffs);
        // Several periods can describe the same stretch. Keep the longest
        // witness for each stretch so both shore and cliff scores count it once.
        const size_t count = line.size()-1;
        std::stable_sort(patterns.begin(),patterns.end(),[](const auto& a, const auto& b) { return a.reach > b.reach; });
        std::vector<bool> reported(count);
        for (const auto& run : patterns) {
            const auto mid = (run.first+run.count/2)%count;
            if (reported[mid]) continue;
            visit(mid,run.reach);
            for (size_t i = 0; i < run.count; ++i) reported[(run.first+i)%count] = true;
        }
    }

    template<class VisitStraight, class VisitSustained>
    static void VisitNativeDirectionStyle(const std::vector<std::pair<double,double>>& line,bool closed,
                                          const MapGenPathStyle::ContourStyleLimits& limits,
                                          VisitStraight visitStraight,VisitSustained visitSustained)
    {
        const size_t count = line.size()-1;
        std::vector<bool> straight(count);
        MapGenPathStyle::ForEachContourDirectionRun(line,closed,[&](size_t first,size_t last,double length) {
            if (length <= limits.straightLength+1e-7) return;
            visitStraight((first+(last-first)/2)%count,length);
            for (size_t i = first; i < last; ++i) straight[i%count] = true;
        });
        // An exact straight already has a length warning. Report the style
        // score when the window also covers a different local heading.
        MapGenPathStyle::ForEachSustainedDirection(line,closed,[&](size_t first,size_t last,const auto& window) {
            while (first < last && straight[first%count]) ++first;
            if (first < last) visitSustained((first+(last-first)/2)%count,window.penalty);
        }, limits.directionWindow, limits.directionScore, limits.lateralRange);
    }

    static void ScoreCliffContour(const Snapshot& scene, const MapGenPathStyle::ContourStyleLimits& limits,
        const std::vector<std::pair<double,double>>& line, const std::vector<const Placement*>& pieces,
        const std::vector<int>& types, const std::vector<uint8_t>& corners, bool closed,
        std::vector<CliffStyleRun>& runs, bool published)
    {
        const auto at = [&](size_t i) { return XY{pieces[i]->x,pieces[i]->y}; };
        std::vector<MapGenPathStyle::HorizontalCliffPart> parts;
        parts.reserve(pieces.size());
        const auto scoreHorizontal = [&](bool wet) {
            parts.clear();
            for (const auto* piece : pieces) {
                const auto& art = scene.shapes.at(piece->tile);
                parts.push_back(wet ? MapGenPathStyle::WetCliffPart(art.kind == Kind::WaterCliff, art.slot)
                    : MapGenPathStyle::DryCliffPart(art.kind == Kind::Cliff, art.slot));
            }
            MapGenPathStyle::ForEachHorizontalCliffRepeat(parts,closed,[&](size_t first,size_t,size_t faces,size_t limit) {
                runs.push_back({at(first),static_cast<double>(faces),static_cast<double>(limit),false,false,false,0,wet,!wet});
            });
        };
        scoreHorizontal(true);
        if (published) scoreHorizontal(false);
        MapGenPathStyle::ForEachGeometryRun(types, closed, [&](size_t first, size_t count) {
            const int limit = (std::max)(limits.minimumGeometryLimit,
                MapGenPathStyle::CliffGeometryLimit(line[first], line[first + 1]));
            if (count > static_cast<size_t>(limit))
                runs.push_back({at((first + count / 2) % pieces.size()), static_cast<double>(count),
                    static_cast<double>(limit), true});
        });
        MapGenPathStyle::ForEachCornerRepeat(types,corners,closed,[&](size_t first, size_t count) {
            runs.push_back({at((first + count / 2) % pieces.size()), static_cast<double>(count / 2),
                static_cast<double>(limits.cornerPairs), false, true});
        },limits.cornerPairs);
        MapGenPathStyle::ForEachCliffShoulderRepeat(line,types,corners,closed,[&](size_t first, size_t count) {
            const auto from = at(first), to = at((first + count - 1) % pieces.size());
            CliffStyleRun run{at((first + count / 2) % pieces.size()),2,1,false,true};
            const auto [a,b] = std::minmax(from,to);
            run.adjacentShoulders.emplace(a,b,corners[types[first]]);
            runs.push_back(std::move(run));
        });
        VisitDistinctPatterns(line,closed,limits.patternReach,true,[&](size_t mid, double reach) {
            runs.push_back({at(mid),reach,limits.patternReach,false,false,true});
        });
        VisitNativeDirectionStyle(line,closed,limits,[&](size_t mid,double length) {
            runs.push_back({at(mid),length,limits.straightLength,false});
        },[&](size_t mid,double penalty) {
            runs.push_back({at(mid),limits.directionWindow,limits.directionWindow,false,false,false,penalty});
        });
    }

    // Score genuinely straight runs across already connected ramps. A
    // curved or staggered grade belongs to the general contour chain.
    static void JoinCliffDirectionsAcrossRamps(const Snapshot& scene, const Audit& audit,
        std::vector<CliffStyleRun>& runs)
    {
        struct Span {
            // Direction first, followed by the perpendicular coordinate,
            // cliff side and datum. The interval includes both port cells.
            std::tuple<bool,int,int,int> line;
            int first, last;
            XY at;
            bool ramp;
        };
        std::vector<Span> spans;
        const auto absolute = [](const Placement& p, Port port) {
            port.x += p.x;
            port.y += p.y;
            port.datum += p.datum;
            return port;
        };
        for (const auto& ramp : CollectRampContours(scene,audit.pieces)) {
            auto [a,b] = ramp.ends;
            if ((a.dir^2)!=b.dir || a.side!=b.side || a.datum!=b.datum) continue;
            const bool alongX = a.dir%2!=0;
            if (a.dir==1 || a.dir==2) std::swap(a,b);
            const int fixed = alongX ? a.y : a.x;
            const int first = alongX ? a.x : a.y, last = alongX ? b.x : b.y;
            if (fixed!=(alongX ? b.y : b.x) || first>=last || !std::all_of(ramp.centers.begin(),ramp.centers.end(),[&](XY at) {
                return (alongX ? at.second : at.first)==fixed;
            })) continue;
            spans.push_back({{alongX,fixed,a.side,a.datum},first,last,{a.x,a.y},true});
        }
        if (spans.empty()) return;
        for (const auto& piece : audit.pieces) {
            if (!piece.complete) continue;
            const auto& art = scene.shapes.at(piece.tile);
            if (art.kind != Kind::Cliff && art.kind != Kind::WaterCliff) continue;
            std::array<Port,2> ends{};
            int count = 0;
            for (const auto& p : art.ports)
                if (p.domain == Domain::Cliff && count < 2) ends[count++] = absolute(piece,p);
            if (count != 2 || ends[0].datum != ends[1].datum || ends[0].side != ends[1].side
                || (ends[0].dir^2) != ends[1].dir) continue;
            if (ends[0].dir == 1 || ends[0].dir == 2) std::swap(ends[0],ends[1]);
            const auto& a = ends[0];
            const auto& b = ends[1];
            const bool alongX = a.dir == 3;
            const int fixed = alongX ? a.y : a.x;
            const int first = alongX ? a.x : a.y;
            const int last = alongX ? b.x : b.y;
            if (fixed == (alongX ? b.y : b.x) && last >= first)
                spans.push_back({{alongX,fixed,a.side,a.datum},first,last,{piece.x,piece.y},false});
        }
        std::sort(spans.begin(),spans.end(),[](const Span& a, const Span& b) {
            return std::tie(a.line,a.first,a.last) < std::tie(b.line,b.first,b.last);
        });
        std::set<XY> represented;
        std::vector<CliffStyleRun> joined;
        constexpr auto limit = MapGenPathStyle::NativeCliffDirectionLimit;
        for (size_t i = 0; i < spans.size();) {
            size_t end = i+1;
            while (end < spans.size() && spans[end].line == spans[i].line
                && spans[end].first == spans[end-1].last+1) ++end;
            size_t first = i, last = end;
            i = end;
            while (first < last && spans[first].ramp) ++first;
            while (first < last && spans[last-1].ramp) --last;
            if (last-first < 3) continue;
            const double length = spans[last-1].last - spans[first].first + 1;
            if (length <= limit || std::none_of(spans.begin()+first,spans.begin()+last,
                [](const Span& span) { return span.ramp; })) continue;
            const int midpoint = (spans[first].first + spans[last-1].last)/2;
            const Span* witness = &spans[first];
            std::vector<XY> rampFlanks;
            for (size_t j = first; j < last; ++j) {
                const auto& span = spans[j];
                if (span.ramp) continue;
                represented.insert(span.at);
                rampFlanks.push_back(span.at);
                if (std::abs((span.first+span.last)/2-midpoint)
                    < std::abs((witness->first+witness->last)/2-midpoint)) witness = &span;
            }
            joined.push_back({witness->at,length,limit,false,false,false,0,false,false,true,std::move(rampFlanks)});
        }
        // A ramp-spanning line replaces any shorter direction warning
        // along the same wall. Geometry and pattern warnings stay separate.
        runs.erase(std::remove_if(runs.begin(),runs.end(),[&](const CliffStyleRun& run) {
            return !run.repeatedGeometry && !run.repeatedCorners && !run.repeatedPattern && !run.directionPenalty
                && !run.horizontalDryRepeat && !run.horizontalWetRepeat && !run.broadHeading && !run.mediumHeading
                && represented.count(run.at);
        }),runs.end());
        runs.insert(runs.end(),joined.begin(),joined.end());
    }

    static std::vector<CliffStyleRun> TraceCliffStyle(const Snapshot& scene, const Audit& audit, bool published)
    {
        const auto& limits = published ? MapGenPathStyle::CliffReview : MapGenPathStyle::CliffFit;
        std::vector<CliffStyleRun> runs;
        WalkNativeContours(scene, audit, Domain::Cliff, [&](const auto& line, const auto& pieces,
            const auto& types, const auto& corners, bool closed) {
            ScoreCliffContour(scene, limits, line, pieces, types, corners, closed, runs,published);
            if (!published) return;
            // Report large-scale silhouette separately. The local native
            // splice search only has enough room to fit individual joins.
            for (const auto& reach : MapGenPathStyle::CliffHeadingReaches(line,closed,true)) {
                const auto* piece = pieces[(reach.first + (reach.last - reach.first) / 2) % pieces.size()];
                CliffStyleRun run{{piece->x,piece->y},reach.length,
                    reach.medium ? MapGenPathStyle::MediumCliffHeadingMinimum : MapGenPathStyle::CliffHeadingMinimum,false};
                run.broadHeading = !reach.medium;
                run.mediumHeading = reach.medium;
                runs.push_back(std::move(run));
            }
        });
        if (published) JoinCliffDirectionsAcrossRamps(scene,audit,runs);
        return runs;
    }

    std::vector<CliffStyleRun> CliffStyleRuns(const Snapshot& scene, const Audit& audit)
    {
        return TraceCliffStyle(scene,audit,false);
    }

    std::vector<CliffStyleRun> CliffStyleScorer::Score(const Snapshot& scene, const Audit& audit)
    {
        ++revision_;
        const auto& limits = publishedLimits_ ? MapGenPathStyle::CliffReview : MapGenPathStyle::CliffFit;
        std::vector<CliffStyleRun> runs;
        const auto identity = [](const Placement& piece) { return PieceKey{piece.x, piece.y, piece.tile, piece.datum}; };
        WalkNativeContours(scene, audit, Domain::Cliff, [&](const auto& line, const auto& pieces,
            const auto& types, const auto& corners, bool closed) {
            auto& chain = chains_[identity(*pieces.front())];
            const auto part = [&](size_t i) { return std::make_pair(identity(*pieces[i]), corners[types[i]]); };
            bool same = chain.closed == closed && chain.pieces.size() == pieces.size() && chain.line == line;
            for (size_t i = 0; same && i < pieces.size(); ++i)
                same = chain.pieces[i] == part(i);
            if (!same) {
                chain.line = line;
                chain.closed = closed;
                chain.pieces.resize(pieces.size());
                for (size_t i = 0; i < pieces.size(); ++i) chain.pieces[i] = part(i);
                chain.runs.clear();
                ScoreCliffContour(scene, limits, line, pieces, types, corners, closed, chain.runs,publishedLimits_);
            }
            chain.lastSeen = revision_;
            runs.insert(runs.end(), chain.runs.begin(), chain.runs.end());
        });
        for (auto chain = chains_.begin(); chain != chains_.end();) {
            if (chain->second.lastSeen != revision_) chain = chains_.erase(chain);
            else ++chain;
        }
        if (publishedLimits_) JoinCliffDirectionsAcrossRamps(scene,audit,runs);
        return runs;
    }

    std::optional<CliffFloorPocket> TinyEnclosedCliffFloor(const Snapshot& scene, XY at)
    {
        const auto flatGround = [&](const Cell& cell) {
            return !cell.ramp && cell.overlay < 0 && CellKind(scene, cell) == Kind::Ground
                && !scene.roadShapes.count(cell.tile);
        };
        const auto floor = scene.cells.find(at);
        if (floor == scene.cells.end() || !flatGround(floor->second)) return {};
        const int datum = floor->second.level;
        // Intended depressions leave at least four bare floor cells. A
        // tiny low-side pocket can result when a native turn pinches off
        // the last lowland entrance, even though all of its ports match.
        std::array<XY, 3> cells;
        cells[0] = at;
        size_t count = 1;
        for (size_t i = 0; i < count; ++i) for (int d = 0; d < 4; ++d) {
            const XY next{cells[i].first + dx[d], cells[i].second + dy[d]};
            const auto found = scene.cells.find(next);
            if (found == scene.cells.end()) return {};
            const auto& cell = found->second;
            if (flatGround(cell) && cell.level == datum) {
                if (std::find(cells.begin(), cells.begin() + count, next) != cells.begin() + count) continue;
                if (count == cells.size()) return {};
                cells[count++] = next;
                continue;
            }
            const auto art = scene.shapes.find(cell.tile);
            if (art == scene.shapes.end() || (art->second.kind != Kind::Cliff && art->second.kind != Kind::WaterCliff))
                return {};
            const auto* frame = FindFrame(art->second, cell.sub);
            if (!frame || frame->ramp || cell.level - frame->z != datum) return {};
        }
        return CliffFloorPocket{*std::min_element(cells.begin(), cells.begin() + count), static_cast<int>(count)};
    }

    void AuditCliffStyle(const Snapshot& scene, Audit& audit)
    {
        constexpr auto limits = MapGenPathStyle::CliffReview;
        for (const auto& run : TraceCliffStyle(scene,audit,true)) {
            const auto cell = scene.cells.find(run.at);
            const char* code = run.broadHeading ? "cliff_broad_heading"
                : run.mediumHeading ? "cliff_medium_heading"
                : run.horizontalWetRepeat ? "cliff_water_horizontal_repeat"
                : run.horizontalDryRepeat ? "cliff_horizontal_repeat"
                : run.directionPenalty ? "cliff_sustained_direction"
                : run.adjacentShoulders ? "cliff_adjacent_corner_repeat"
                : run.repeatedGeometry ? "cliff_geometry_run" : run.repeatedCorners ? "cliff_corner_repeat"
                : run.repeatedPattern ? "cliff_pattern_run" : "cliff_direction_run";
            audit.issues.push_back({code,
                run.at.first, run.at.second, cell == scene.cells.end() ? -1 : cell->second.tile, -1,
                static_cast<int>(run.directionPenalty ? std::round(100*limits.directionScore) : run.limit),
                static_cast<int>(std::ceil(run.directionPenalty ? 100*run.directionPenalty : run.length)), -1, false});
        }
        AuditStripArt(scene,audit,Domain::Cliff,"cliff_strip_repeat");
        std::map<XY,int> pockets;
        for (const auto& piece : audit.pieces) {
            const auto& art = scene.shapes.at(piece.tile);
            if (!piece.complete || (art.kind != Kind::Cliff && art.kind != Kind::WaterCliff)) continue;
            for (const auto& frame : art.frames) for (int d = 0; d < 4; ++d) {
                const XY at{piece.x + frame.x + dx[d], piece.y + frame.y + dy[d]};
                if (const auto pocket = TinyEnclosedCliffFloor(scene, at))
                    pockets.emplace(pocket->anchor, pocket->area);
            }
        }
        for (const auto& [at, area] : pockets) audit.issues.push_back({"cliff_tiny_enclosed_floor", at.first, at.second,
            scene.cells.at(at).tile, -1, 4, area, -1, false});
    }

    static std::vector<ShoreStyleRun> TraceShoreStyle(const Snapshot& scene, const Audit& audit,
        const MapGenPathStyle::ContourStyleLimits& limits)
    {
        std::vector<ShoreStyleRun> runs;
        WalkNativeContours(scene,audit,Domain::Shore,[&](const auto& line, const auto& pieces, const auto& types, const auto& corners, bool closed) {
            const auto at = [&](size_t i) { return XY{pieces[i]->x,pieces[i]->y}; };
            const auto count = pieces.size();
            MapGenPathStyle::ForEachGeometryRun(types,closed,[&](size_t first, size_t length) {
                const int slot = scene.shapes.at(pieces[first]->tile).slot;
                const bool fullOffsetPair = length == 2 && MapGenPathStyle::IsShoreOffset(slot)
                    && WholeNativeFootprint(scene,*pieces[first]) && WholeNativeFootprint(scene,*pieces[(first+1)%count]);
                const int limit = fullOffsetPair ? 1 : (std::max)(limits.minimumGeometryLimit,
                    MapGenPathStyle::ShoreGeometryLimit(line[first],line[first+1]));
                if (length > static_cast<size_t>(limit))
                    runs.push_back({at((first+length/2)%count),static_cast<double>(length),static_cast<double>(limit),true});
            });
            MapGenPathStyle::ForEachCornerRepeat(types,corners,closed,[&](size_t first, size_t length) {
                runs.push_back({at((first+length/2)%count),static_cast<double>(length/2),
                    static_cast<double>(limits.cornerPairs),false,true});
            },limits.cornerPairs);
            VisitDistinctPatterns(line,closed,limits.patternReach,false,[&](size_t mid, double reach) {
                runs.push_back({at(mid),reach,limits.patternReach,false});
            });
            VisitNativeDirectionStyle(line,closed,limits,[&](size_t mid,double length) {
                runs.push_back({at(mid),length,limits.straightLength,false,false,true});
            },[&](size_t mid,double penalty) {
                runs.push_back({at(mid),limits.directionWindow,limits.directionWindow,false,false,false,penalty});
            });

            // Use the native port geometry across the seam of a closed ring
            // and report just the deepest of the overlapping mouth sections.
            if (count < 6) return;
            auto joined = line;
            const size_t longest = (std::min)(count - 2, MapGenPathStyle::ShoreReturnMaxPieces);
            if (closed) joined.insert(joined.end(), line.begin() + 1, line.begin() + longest);
            struct Return { size_t first, end; double depth; };
            std::vector<Return> returns;
            for (size_t i = 0; i < count; ++i)
                for (size_t end = i + 4; end <= i + longest && end < joined.size(); ++end) {
                    const double depth = MapGenPathStyle::ShoreReturnDepth(joined, i, end);
                    if (depth > 0 && (!closed || !MapGenPathStyle::ShoreReturnClosesOutline(joined,i,end,count)))
                        returns.push_back({i, end, depth});
                }
            std::stable_sort(returns.begin(), returns.end(), [](const Return& a, const Return& b) { return a.depth > b.depth; });
            std::vector<bool> reported(count);
            for (const auto& bend : returns) {
                bool overlaps = false;
                for (size_t i = bend.first; i < bend.end; ++i) overlaps |= reported[i % count];
                if (overlaps) continue;
                runs.push_back({at(((bend.first + bend.end) / 2) % count), bend.depth,
                    MapGenPathStyle::ShoreReturnMinDepth, false, false, false, 0, true});
                for (size_t i = bend.first; i < bend.end; ++i) reported[i % count] = true;
            }
        });
        return runs;
    }

    std::vector<ShoreStyleRun> ShoreStyleRuns(const Snapshot& scene, const Audit& audit, bool published)
    {
        return TraceShoreStyle(scene,audit,published ? MapGenPathStyle::ShoreReview : MapGenPathStyle::ShoreFit);
    }

    std::vector<NativeDirectionRun> WaterShoreDirectionRuns(const Snapshot& scene, const Audit& audit,
        bool includeExposedEdges)
    {
        std::vector<NativeDirectionRun> result;
        const auto record = [&](NativeDirectionRun run) {
            const int x = run.end.first-run.start.first, y = run.end.second-run.start.second;
            constexpr int diameter = 2*WaterShoreDirectionLimit;
            if (x*x+y*y <= diameter*diameter) return;
            run.length = .5*std::hypot(x,y);
            result.push_back(std::move(run));
        };
        WalkNativeContours(scene,audit,Domain::Shore,[&](const auto& line, const auto& pieces, const auto&, const auto&, bool closed) {
                const size_t count = line.size()-1;
                if (!count) return;
                // Most native pictures supply one edge. A landmark keeps
                // one owner for all of its measured legs, even at the seam
                // between a landmark and the next ordinary water bank.
                std::vector<const Placement*> expanded;
                if (count != pieces.size()) {
                    expanded.reserve(count);
                    for (const auto* p : pieces)
                        expanded.insert(expanded.end(),1+LandmarkTrace(scene.shapes.at(p->tile)).InteriorCount(),p);
                }
                const auto& owners = expanded.empty() ? pieces : expanded;
                std::vector<XY> points;
                points.reserve(line.size());
                for (const auto& [x,y] : line)
                    points.emplace_back(static_cast<int>(std::lround(2*x)),static_cast<int>(std::lround(2*y)));
                const auto portAt = [&](const Placement& piece, XY at) {
                    const auto& ports = scene.shapes.at(piece.tile).ports;
                    for (int i = 0; i < static_cast<int>(ports.size()); ++i) {
                        const auto& p = ports[i];
                        if ((p.domain == Domain::Shore || CliffMaterial(scene.shapes.at(piece.tile),p) == 2)
                            && at == XY{2*(piece.x+p.x)+dx[p.dir],2*(piece.y+p.y)+dy[p.dir]})
                            return i;
                    }
                    return -1;
                };
                std::vector<XY> directions(count);
                for (size_t i = 0; i < count; ++i) {
                    const auto* p = owners[i];
                    const auto& shape = scene.shapes.at(p->tile);
                    if (OutsideMap(scene,{p->x,p->y}) && std::none_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& f) {
                        const XY at{p->x+f.x,p->y+f.y};
                        return !OutsideMap(scene,at) && scene.cells.count(at);
                    })) continue;
                    const int x = points[i+1].first-points[i].first, y = points[i+1].second-points[i].second;
                    if (const int unit = std::gcd(x,y)) directions[i] = {x/unit,y/unit};
                }
                size_t first = 0;
                if (closed) while (first < count && directions[first] == directions[(first+count-1)%count]) ++first;
                first %= count;
                for (size_t done = 0; done < count;) {
                    const size_t from = (first+done)%count;
                    if (directions[from] == XY{}) { ++done; continue; }
                    size_t length = 1;
                    while (done+length < count && directions[(from+length)%count] == directions[from]) ++length;
                    const size_t last = (from+length-1)%count;
                    const XY begin = points[from], end = points[last+1];
                    const int x = end.first-begin.first, y = end.second-begin.second;
                    constexpr int diameter = 2*WaterShoreDirectionLimit;
                    if (x*x+y*y > diameter*diameter) {
                        const auto& center = *owners[(from+length/2)%count];
                        NativeDirectionRun run{begin,end,{center.x,center.y},center.datum,0,NativeDirectionKind::NativeWetCliff,{}};
                        run.steps.reserve(length);
                        size_t anchorDistance = length;
                        for (size_t j = 0; j < length; ++j) {
                            const size_t k = (from+j)%count;
                            const auto& piece = *owners[k];
                            const Kind kind = scene.shapes.at(piece.tile).kind;
                            const int enter=portAt(piece,points[k]), exit=portAt(piece,points[k+1]);
                            // Interior bends are geometry, never editable native ports.
                            const bool replaceable = kind == Kind::Shore && enter >= 0 && exit >= 0;
                            if (kind != Kind::WaterCliff) run.kind = NativeDirectionKind::NativeShore;
                            run.steps.push_back({piece,enter,exit,replaceable});
                            run.steps.back().from=points[k];
                            run.steps.back().to=points[k+1];
                            const auto distance = j > length/2 ? j-length/2 : length/2-j;
                            if (replaceable && distance < anchorDistance) {
                                run.at = {piece.x,piece.y};
                                anchorDistance = distance;
                            }
                        }
                        record(std::move(run));
                    }
                    done += length;
                }
        },nullptr,true);

        if (!includeExposedEdges) return result;
        struct Edge { XY from, to, land; int station; };
        std::map<std::tuple<int,int,int>,std::vector<Edge>> rows;
        for (const auto& [at,land] : scene.cells) {
            // Overlays can cross a real bank without becoming its surface.
            if (land.ramp || scene.shapes.count(land.tile) || OutsideMap(scene,at)) continue;
            for (int dir = 0; dir < 4; ++dir) {
                const XY low{at.first+dx[dir],at.second+dy[dir]};
                const auto water = scene.cells.find(low);
                if (water == scene.cells.end() || OutsideMap(scene,low) || !OrdinaryWater(scene,water->second)) continue;
                const int datum = water->second.level;
                if ((land.level != datum && land.level < datum+4) || IsCliffBackCovered(scene,at)
                    || BackWallCoversDatum(scene,low,datum)) continue;
                const int tx = -dy[dir], ty = dx[dir];
                const int x = 2*at.first+dx[dir], y = 2*at.second+dy[dir];
                rows[{datum,dir,x*dx[dir]+y*dy[dir]}].push_back({{x-tx,y-ty},{x+tx,y+ty},at,x*tx+y*ty});
            }
        }
        for (auto& [key,edges] : rows) {
            std::sort(edges.begin(),edges.end(),[](const Edge& a, const Edge& b) { return a.station < b.station; });
            for (size_t first = 0; first < edges.size();) {
                size_t end = first+1;
                while (end < edges.size() && edges[end-1].to == edges[end].from) ++end;
                record({edges[first].from,edges[end-1].to,edges[(first+end)/2].land,std::get<0>(key),0,
                    NativeDirectionKind::ExposedEdge,{}});
                first = end;
            }
        }
        return result;
    }

    // Reconstruct the physical cliff used by the final checker, including the
    // two flanks of a ramp and its actual bottom+2 tread. These synthetic edges
    // can witness an excessive run. Only genuine wall pictures have two
    // editable native ports. Count a closed seam once, in half-cell coordinates.
    std::vector<NativeDirectionRun> CliffDirectionRuns(const Snapshot& scene,const Audit& audit,RampFlankPairs* crossings)
    {
        std::vector<NativeDirectionRun> results;
        const auto ramps=CollectRampContours(scene,audit.pieces);
        std::map<const Placement*,size_t> centers;
        for(const auto& ramp:ramps) {
            centers.emplace(ramp.flanks[0],ramp.centers.size());
            if(crossings) {
                const auto& a=*ramp.flanks[0];const auto& b=*ramp.flanks[1];
                crossings->insert({a.x,a.y,a.datum,b.x,b.y,b.datum});
            }
        }
        WalkNativeContours(scene,audit,Domain::Cliff,[&](const auto& line,const auto& pieces,
                                                         const auto&,const auto&,bool closed) {
            const size_t edges=line.size()-1;
            std::vector<NativeDirectionStep> owners;
            const auto doubled=[](const auto& p) {
                return XY{static_cast<int>(std::lround(2*p.first)),static_cast<int>(std::lround(2*p.second))};
            };
            MapGenPathStyle::ForEachContourDirectionRun(line,closed,[&](size_t first,size_t end,double length) {
                if(length<=MapGenPathStyle::NativeCliffDirectionLimit+1e-7) return;
                if(owners.empty()) {
                    owners.reserve(edges);
                    for(const auto* p:pieces) {
                        if(const auto ramp=centers.find(p);ramp!=centers.end()) {
                            owners.insert(owners.end(),ramp->second+1,NativeDirectionStep{*p,-1,-1,false});
                            continue;
                        }
                        const size_t edge=owners.size();
                        const auto a=doubled(line[edge]),b=doubled(line[edge+1]);
                        const auto& ports=scene.shapes.at(p->tile).ports;
                        int in=-1,out=-1;
                        for(int i=0;i<static_cast<int>(ports.size());++i) {
                            const auto& port=ports[i];
                            if(port.domain!=Domain::Cliff) continue;
                            const XY at{2*(p->x+port.x)+dx[port.dir],2*(p->y+port.y)+dy[port.dir]};
                            if(at==a) in=i;
                            if(at==b) out=i;
                        }
                        owners.push_back({*p,in,out,in>=0 && out>=0});
                    }
                }
                const auto start=doubled(line[first%edges]);
                const auto finish=doubled(line[(end-1)%edges+1]);
                const auto mid=(first+(end-first)/2)%edges;
                const auto& owner=owners[mid].piece;
                NativeDirectionRun run{start,finish,{owner.x,owner.y},owner.datum,length,NativeDirectionKind::Cliff,{}};
                for(size_t i=first;i<end;++i) {
                    auto& step=run.steps.emplace_back(owners[i%edges]);
                    step.from=doubled(line[i%edges]);step.to=doubled(line[i%edges+1]);
                }
                results.push_back(std::move(run));
            });
        },&ramps);
        return results;
    }

    void AuditCliffDirection(const Snapshot& scene,Audit& audit)
    {
        for(const auto& run:CliffDirectionRuns(scene,audit)) {
            const auto& p=run.steps[run.steps.size()/2].piece;
            audit.issues.push_back({"cliff_direction_length",p.x,p.y,p.tile,-1,
                static_cast<int>(MapGenPathStyle::NativeCliffDirectionLimit),
                static_cast<int>(std::ceil(run.length-1e-8)),-1,true,run.length});
        }
    }

    void AuditWaterShoreDirection(const Snapshot& scene, Audit& audit)
    {
        for (const auto& run : WaterShoreDirectionRuns(scene,audit)) {
            const auto anchor = std::find_if(run.steps.begin(),run.steps.end(),[&](const auto& step) {
                return XY{step.piece.x,step.piece.y} == run.at;
            });
            const int tile = anchor == run.steps.end() ? scene.cells.at(run.at).tile : anchor->piece.tile;
            audit.issues.push_back({"shore_direction_length",run.at.first,run.at.second,tile,-1,
                WaterShoreDirectionLimit,static_cast<int>(std::ceil(run.length)),-1,true,run.length});
        }
    }

    std::vector<std::vector<Placement>> ClosedNativeShoreRings(const Snapshot& scene, const Audit& audit)
    {
        std::vector<std::vector<Placement>> rings;
        WalkNativeContours(scene,audit,Domain::Shore,[&](const auto&, const auto& pieces, const auto&, const auto&, bool closed) {
            if (!closed) return;
            rings.emplace_back();
            auto& ring = rings.back();
            ring.reserve(pieces.size());
            for (const auto* piece : pieces) ring.push_back(*piece);
        });
        return rings;
    }

    void AuditShoreStyle(const Snapshot& scene, Audit& audit)
    {
        constexpr auto limits = MapGenPathStyle::ShoreReview;
        for (const auto& run : TraceShoreStyle(scene,audit,limits)) {
            const auto cell = scene.cells.find(run.at);
            const char* code = run.narrowReturn ? "shore_narrow_return" : run.directionPenalty ? "shore_sustained_direction"
                : run.repeatedGeometry ? "shore_geometry_run" : run.repeatedCorners ? "shore_corner_repeat"
                : run.repeatedDirection ? "shore_direction_run" : "shore_pattern_run";
            audit.issues.push_back({code,
                run.at.first,run.at.second,cell == scene.cells.end() ? -1 : cell->second.tile,-1,
                static_cast<int>(run.directionPenalty ? std::round(100*limits.directionScore) : std::ceil(run.limit)),
                static_cast<int>(std::ceil(run.directionPenalty ? 100*run.directionPenalty : run.length)),-1,false});
        }
        AuditStripArt(scene,audit,Domain::Shore,"shore_strip_repeat");
    }

    // The caller may remember failed floods for this immutable snapshot.
    // Every recorded cell is on the same flat, connected ground plane.
    static int TraceEnclosedCliffGroundPlane(const Snapshot& scene, XY at, std::vector<XY>& group,
        const std::vector<uint8_t>* rejected = nullptr)
    {
        group.clear();
        const auto ground=scene.cells.find(at);
        if(ground==scene.cells.end() || ground->second.ramp || CellKind(scene,ground->second)!=Kind::Ground
            || ground->second.level<4)return -1;
        const int top=ground->second.level,datum=top-4;
        group.push_back(at);
        std::set<XY> visited{at};
        std::vector<std::pair<XY,XY>> rim;
        int left=at.first,right=at.first,north=at.second,south=at.second;
        for(size_t n=0;n<group.size();++n)for(int d=0;d<4;++d) {
            const XY xy{group[n].first+dx[d],group[n].second+dy[d]};
            const auto c=scene.cells.find(xy);if(c==scene.cells.end())return -1;
            if(CellKind(scene,c->second)==Kind::Ground) {
                if(c->second.ramp || c->second.level!=top)return -1;
                if (rejected && (*rejected)[c - scene.cells.begin()]) return -1;
                if(!visited.insert(xy).second)continue;
                left=(std::min)(left,xy.first);right=(std::max)(right,xy.first);
                north=(std::min)(north,xy.second);south=(std::max)(south,xy.second);
                if(group.size()>=49 || right-left>=7 || south-north>=7)return -1;
                group.push_back(xy);
            } else rim.emplace_back(group[n],xy);
        }
        std::set<Anchor> seen;int backs=0;
        for(const auto& edge:rim) {
            const auto c=scene.cells.find(edge.second);
            const auto art=scene.shapes.find(c->second.tile);
            if(art==scene.shapes.end())return -1;
            const auto& shape=art->second;const auto* frame=FindFrame(shape,c->second.sub);
            // A coastline can bound the same low pocket. It must expose an
            // actual lower water/sand frame, never an elevated walkable exit.
            if(shape.kind==Kind::Water || shape.kind==Kind::Shore) {
                if(!frame || c->second.ramp || c->second.level!=datum)return -1;
                continue;
            }
            if(shape.kind!=Kind::Cliff && shape.kind!=Kind::WaterCliff)return -1;
            if(!frame || shape.ports.size()!=2)return -1;
            const int x=c->first.first-frame->x,y=c->first.second-frame->y,z=c->second.level-frame->z;
            if(z!=datum)return -1;
            const bool first=seen.emplace(x,y,shape.tile).second;
            if(first)for(const auto& f:shape.frames) {
                const auto other=scene.cells.find({x+f.x,y+f.y});
                if(other==scene.cells.end() || other->second.tile!=shape.tile || other->second.sub!=f.sub
                    || other->second.level!=z+f.z || other->second.ramp!=f.ramp)return -1;
            }
            const auto& a=shape.ports[0];const auto& b=shape.ports[1];
            if(a.domain!=Domain::Cliff || b.domain!=Domain::Cliff)return -1;
            const double ax=x+a.x+.5*dx[a.dir],ay=y+a.y+.5*dy[a.dir];
            const double vx=x+b.x+.5*dx[b.dir]-ax,vy=y+b.y+.5*dy[b.dir]-ay;
            const int hx=a.dir%2?0:(a.side==1?-1:1),hy=a.dir%2?(a.side==1?-1:1):0;
            const double high=vx*hy-vy*hx,cross=vx*(edge.first.second-ay)-vy*(edge.first.first-ax);
            if(std::abs(high)<1e-6 || cross*high>=-1e-6)return -1;
            if(first)backs+=a.side==2 && b.side==2;
        }
        if(backs<2 || seen.size()<3)return -1;
        return datum;
    }

    int EnclosedCliffGroundPlane(const Snapshot& scene, XY at, std::vector<XY>* enclosed)
    {
        std::vector<XY> group;
        const int low = TraceEnclosedCliffGroundPlane(scene, at, group);
        if (enclosed) {
            if (low < 0) enclosed->clear();
            else *enclosed = std::move(group);
        }
        return low;
    }

    std::vector<WaterGroundResidue> UnsupportedWaterGround(const Snapshot& scene, bool clippedOnly)
    {
        enum Surface : uint8_t { Other, FlatGround, WetBoundary, RaisedBack };
        const auto surface = [&](const Cell& cell) {
            const auto shape = scene.shapes.find(cell.tile);
            if (shape == scene.shapes.end() || shape->second.kind == Kind::Ground)
                return !scene.roadShapes.count(cell.tile) && SurfaceRamp(scene, cell) <= 0 ? FlatGround : Other;
            const auto& art = shape->second;
            if (art.kind == Kind::Water) return OrdinaryWater(scene, cell) ? WetBoundary : Other;
            const auto* frame = FindFrame(art, cell.sub);
            if (!frame) return Other;
            if (art.kind == Kind::WaterCliff && art.slot <= 22 && frame->z == 0) return WetBoundary;
            // Mixed shore tiles have both wet frames and real dry sand.
            if (!frame->ramp && (frame->terrain == 9 || frame->terrain == 10)
                && (art.kind == Kind::Shore || (art.kind == Kind::WaterCliff && frame->z == 0)))
                return WetBoundary;
            if (art.kind == Kind::Cliff && art.ports.size() == 2 && frame->z == 4
                && std::all_of(art.ports.begin(), art.ports.end(), [](const Port& port) {
                    return port.domain == Domain::Cliff && port.side == 2;
                })) return RaisedBack;
            return Other;
        };
        const auto& cells = scene.cells;
        const auto index = [&](TerrainCells::const_iterator cell) { return cell - cells.begin(); };
        // Once ramp cells are excluded, surface kind depends only on tile and
        // subframe. Keep comparisons between actual elevations in the flood.
        struct Memo { int tile, sub; Surface kind; bool valid; };
        std::array<Memo, 256> memo{};
        std::vector<Surface> kinds(cells.size());
        size_t groundCount = 0, wetCount = 0;
        for (auto cell = cells.begin(); cell != cells.end(); ++cell) {
            const auto& c = cell->second;
            if (c.ramp) continue;
            const uint32_t hash = static_cast<uint32_t>(c.tile) * 0x9E3779B1u
                ^ static_cast<uint32_t>(c.sub) * 0x85EBCA77u;
            auto& entry = memo[hash % memo.size()];
            if (!entry.valid || entry.tile != c.tile || entry.sub != c.sub)
                entry = {c.tile, c.sub, surface(c), true};
            kinds[index(cell)] = entry.kind;
            groundCount += entry.kind == FlatGround;
            wetCount += entry.kind == WetBoundary;
        }
        if (!groundCount || wetCount < (clippedOnly ? 1u : 2u)) return {};

        // An unclipped seed always needs two adjacent wet frames. In a mostly
        // dry scene, mark those possible seeds from the smaller wet frontier.
        // This deliberately overestimates candidates. The flood checks that
        // both frames meet the same water plane and that the pocket is closed.
        std::vector<uint8_t> wetNeighbors;
        if (!clippedOnly && 3 * wetCount <= groundCount) {
            wetNeighbors.resize(cells.size());
            for (auto cell = cells.begin(); cell != cells.end(); ++cell) {
                if (kinds[index(cell)] != WetBoundary) continue;
                for (int d = 0; d < 4; ++d) {
                    const auto next = cells.find({cell->first.first + dx[d], cell->first.second + dy[d]});
                    if (next == cells.end() || kinds[index(next)] != FlatGround) continue;
                    const auto drop = next->second.level - cell->second.level;
                    if (!drop || drop == 4) ++wetNeighbors[index(next)];
                }
            }
        }
        const auto backWall = [&](TerrainCells::const_iterator cell, int low) {
            return cell->second.level == low + 4 && kinds[index(cell)] == RaisedBack;
        };
        std::set<XY> visited;
        std::vector<WaterGroundResidue> result;
        for (auto cell = cells.begin(); cell != cells.end(); ++cell) {
            const auto& e = *cell;
            if (kinds[index(cell)] != FlatGround || (!wetNeighbors.empty() && wetNeighbors[index(cell)] < 2)
                || visited.count(e.first)) continue;
            int wet=0, waterLevel=-1;
            bool possible=true;
            for(int d=0;d<4;++d) {
                const XY at{e.first.first+dx[d],e.first.second+dy[d]};
                const auto n=scene.cells.find(at);
                if (n == scene.cells.end()) {
                    if (clippedOnly && OutsideMap(scene, at)) continue;
                    possible = false; break;
                }
                if(backWall(n,e.second.level))continue;
                const int drop = e.second.level-n->second.level;
                // A retired cliff face can leave part of its former crest
                // surrounded by the lower water plane. Both levels still
                // require a single, enclosed native water boundary.
                if ((drop == 0 || (!clippedOnly && drop == 4)) && kinds[index(n)] == WetBoundary
                    && (waterLevel < 0 || waterLevel == n->second.level)) {
                    waterLevel = n->second.level;
                    ++wet;
                } else if (drop || kinds[index(n)] != FlatGround) {
                    possible = false;
                    break;
                }
            }
            if(!possible || wet < (clippedOnly ? 1 : 2))continue;
            std::vector<XY> group{e.first};std::set<XY> local{e.first};visited.insert(e.first);bool enclosed=true;
            int wetEdges=0,wallEdges=0,openEdges=0;
            // A raised native back wall can close a small pocket on one side.
            // Require the water to form most of the pocket's outside edge.
            for(size_t q=0;q<group.size() && enclosed;++q)for(int d=0;d<4;++d) {
                const XY at{group[q].first+dx[d],group[q].second+dy[d]};const auto n=scene.cells.find(at);
                if (n == scene.cells.end()) {
                    if (clippedOnly && OutsideMap(scene, at)) { ++openEdges; continue; }
                    enclosed = false; break;
                }
                if(backWall(n,e.second.level)){++wallEdges;continue;}
                if(n->second.level==waterLevel && kinds[index(n)] == WetBoundary){++wetEdges;continue;}
                if(n->second.level!=e.second.level || kinds[index(n)] != FlatGround){enclosed=false;break;}
                if(local.insert(at).second) {
                    if(!visited.insert(at).second){enclosed=false;break;}
                    group.push_back(at);
                    if(group.size()>128){enclosed=false;break;}
                }
            }
            // A short fragment can be clipped by the map border. It still
            // needs native shore or cliff support, just like a complete island.
            if (!enclosed) continue;
            if (clippedOnly ? (openEdges && wetEdges > openEdges / 2 && !wallEdges)
                            : (!wallEdges || (group.size() <= 2 && wetEdges > wallEdges)))
                result.push_back({waterLevel,std::move(group)});
        }
        return result;
    }

    int WaterFillTile(const Snapshot& scene)
    {
        for (const auto& art : scene.shapes)
            if (art.second.kind == Kind::Water && art.second.slot == 9 && art.second.frames.size() == 1)
                return art.first;
        return -1;
    }

    int FillUnbankedWaterPockets(Snapshot& scene, const Audit& known)
    {
        int filled = 0;
        for (const auto& issue : known.issues) {
            if (issue.code != "unbanked_water_pocket") continue;
            const auto pocket = UnbankedWaterPocket(scene, {issue.x, issue.y});
            const bool occupied = std::any_of(pocket.begin(), pocket.end(), [&](XY at) {
                const auto& cell = scene.cells.at(at);
                return cell.locked || cell.overlay >= 0;
            });
            if (occupied) continue;
            for (const auto at : pocket) {
                auto& cell = scene.cells.at(at);
                cell.tile = scene.beachTile;
                cell.sub = cell.ramp = 0;
                cell.sand = true;
                ++filled;
            }
        }
        return filled;
    }

    static int FloodUnsupportedGround(Snapshot& scene, bool clippedOnly)
    {
        const int fillTile = WaterFillTile(scene);
        if(fillTile < 0)return 0;
        int changed=0;
        for(const auto& residue:UnsupportedWaterGround(scene, clippedOnly)) {
            bool locked=false;
            for(const auto at:residue.cells) {const auto& c=scene.cells.at(at);locked|=c.locked || c.overlay>=0;}
            if(locked)continue;
            for(const auto at:residue.cells) {
                auto& c=scene.cells.at(at);c.tile=fillTile;
                c.sub=c.ramp=0;c.level=residue.waterLevel;c.sand=false;++changed;
            }
        }
        return changed;
    }

    int ClearUnsupportedWaterGround(Snapshot& scene,const Audit* known)
    {
        return known && !known->Count("water_ground_residue") ? 0 : FloodUnsupportedGround(scene, false);
    }

    int RepairUnbankedMapEdge(Snapshot& scene)
    {
        int changed = FloodUnsupportedGround(scene, true);
        // The inverse defect leaves a few wet cells between a continuous
        // mainland and the physical edge. A native shore or an open water
        // connection rules this repair out, even at the border.
        for (const auto& entry : scene.cells) {
            const auto pocket = UnbankedWaterPocket(scene,entry.first,true);
            if (std::any_of(pocket.begin(),pocket.end(),[&](XY at) {
                const auto& cell = scene.cells.at(at);
                return cell.locked || cell.overlay >= 0;
            })) continue;
            for (const auto at : pocket) {
                auto& cell = scene.cells.at(at);
                cell.tile = scene.beachTile;
                cell.sub = cell.ramp = 0;
                cell.sand = true;
                ++changed;
            }
        }
        return changed;
    }

    namespace {
        struct UnseamedCliffPocket {
            XY at;
            std::vector<XY> water;
            std::vector<Placement> cliffs;
        };

        // A small low-side pocket needs a shoreline connection even when
        // all its visible water lies inside the cliff's low frames.
        std::vector<UnseamedCliffPocket> FindUnseamedCliffPockets(const Snapshot& scene, const Audit& audit)
        {
            constexpr size_t maxPocketCells = 16;
            const auto& cells = scene.cells;
            std::set<XY> visited;
            std::vector<uint8_t> rejected;
            std::vector<UnseamedCliffPocket> pockets;
            for (const auto& piece : audit.pieces) {
                const auto& art = scene.shapes.at(piece.tile);
                if (!piece.complete || art.kind != Kind::WaterCliff || art.slot > 22) continue;
                for (const auto& frame : art.frames) {
                    const XY start{piece.x + frame.x, piece.y + frame.y};
                    if (frame.z) continue;
                    const auto seed = cells.find(start);
                    if (seed == cells.end() || visited.count(start)) continue;
                    if (rejected.empty()) rejected.resize(cells.size());
                    if (rejected[seed - cells.begin()]) continue;
                    const int datum = piece.datum;
                    std::vector<XY> wet{start};
                    std::set<XY> found{start};
                    std::set<Anchor> cliffs;
                    UnseamedCliffPocket pocket;
                    bool enclosed = true, bareEdge = false;
                    for (size_t i = 0; i < wet.size() && enclosed; ++i) {
                        const auto at = wet[i];
                        const auto& cell = scene.cells.at(at);
                        const auto& shape = scene.shapes.at(cell.tile);
                        const auto* part = FindFrame(shape, cell.sub);
                        if (!part) { enclosed = false; break; }
                        if (shape.kind == Kind::Water) pocket.water.push_back(at);
                        else {
                            const int x = at.first - part->x, y = at.second - part->y;
                            if (cliffs.emplace(x, y, cell.tile).second)
                                pocket.cliffs.push_back({x, y, cell.tile, datum});
                        }
                        for (int dir = 0; dir < 4; ++dir) {
                            const XY next{at.first + dx[dir], at.second + dy[dir]};
                            const auto n = scene.cells.find(next);
                            if (n == scene.cells.end()) { enclosed = false; break; }
                            const auto kind = CellKind(scene, n->second);
                            if (kind == Kind::Shore || kind == Kind::Waterfall || kind == Kind::WaterBridge || kind == Kind::HighBridge) {
                                enclosed = false; break;
                            }
                            const auto artIt = scene.shapes.find(n->second.tile);
                            if (kind == Kind::WaterCliff && artIt->second.slot > 22) { enclosed = false; break; }
                            if (kind == Kind::Water && (!OrdinaryWater(scene, n->second) || n->second.level != datum)) {
                                enclosed = false; break;
                            }
                            // An ordinary slope can meet this water plane at
                            // its high vertices while its cell datum is lower.
                            if ((kind == Kind::Ground || kind == Kind::Ramp) && n->second.level <= datum)
                                bareEdge = true;
                            if (n->second.level != datum) continue;
                            if ((kind == Kind::Water || kind == Kind::WaterCliff) && found.insert(next).second) {
                                if (rejected[n - cells.begin()]) { enclosed = false; break; }
                                wet.push_back(next);
                                if (wet.size() > maxPocketCells) { enclosed = false; break; }
                            }
                        }
                    }
                    const auto rememberRejection = [&] {
                        // A complete cliff seed and all discovered wet cells
                        // lie on the same plane. An open or invalid component
                        // cannot become a pocket when reached from another seed.
                        for (const auto at : wet) rejected[cells.find(at) - cells.begin()] = 1;
                    };
                    if (!enclosed || !bareEdge) { rememberRejection(); continue; }
                    // Retire only whole images. A face or water image shared
                    // with another plane/component cannot be repaired here.
                    for (const auto& at : wet) {
                        const auto& cell = scene.cells.at(at);
                        const auto& shape = scene.shapes.at(cell.tile);
                        const auto* part = FindFrame(shape, cell.sub);
                        const int x = at.first - part->x, y = at.second - part->y;
                        for (const auto& f : shape.frames) {
                            const XY xy{x + f.x, y + f.y};
                            const auto c = scene.cells.find(xy);
                            if (c == scene.cells.end() || c->second.tile != cell.tile || c->second.sub != f.sub
                                || c->second.level != datum + f.z || (f.z == 0 && !found.count(xy))) {
                                enclosed = false; break;
                            }
                        }
                        if (!enclosed) break;
                    }
                    if (enclosed) {
                        pocket.at = pocket.water.empty() ? start : pocket.water.front();
                        visited.insert(found.begin(), found.end());
                        pockets.push_back(std::move(pocket));
                    } else rememberRejection();
                }
            }
            return pockets;
        }

        bool StageDryCliffPocket(Snapshot& scene, const Audit& audit, const UnseamedCliffPocket& pocket)
        {
            // Wet faces can share material across C34 even when their low
            // frames are not physically adjacent. Dry the complete front.
            std::map<Key, int> fronts;
            for (size_t i = 0; i < audit.pieces.size(); ++i) {
                const auto& p = audit.pieces[i];
                if (!p.complete) continue;
                const auto& art = scene.shapes.at(p.tile);
                for (const auto& e : art.ports) if (e.domain == Domain::Cliff && e.side == 1)
                    fronts[{p.x + e.x, p.y + e.y, e.dir, e.side, p.datum + e.datum, e.domain}] = static_cast<int>(i);
            }
            auto chain = pocket.cliffs;
            std::set<Anchor> visited;
            for (const auto& p : chain) visited.emplace(p.x, p.y, p.tile);
            const std::set<XY> water(pocket.water.begin(), pocket.water.end());
            std::map<XY, int> tiles;
            for (const auto at : water) tiles[at] = 0;
            for (size_t i = 0; i < chain.size(); ++i) {
                if (i == 16) return false;
                const auto piece = chain[i];
                const auto& wet = scene.shapes.at(piece.tile);
                for (const auto& e : wet.ports) if (e.domain == Domain::Cliff && e.side == 1) {
                    const auto next = fronts.find({piece.x + e.x + dx[e.dir], piece.y + e.y + dy[e.dir],
                        e.dir ^ 2, e.side, piece.datum + e.datum, e.domain});
                    if (next == fronts.end()) continue;
                    const auto& p = audit.pieces[next->second];
                    const auto& art = scene.shapes.at(p.tile);
                    if (art.kind != Kind::WaterCliff && !(art.kind == Kind::Cliff && art.slot == 34)) continue;
                    if (visited.emplace(p.x, p.y, p.tile).second) chain.push_back(p);
                }
                if (wet.kind == Kind::Cliff) continue;
                if (wet.slot > 22) return false;
                for (const auto& f : wet.frames) if (!f.z) for (int d = 0; d < 4; ++d) {
                    const XY at{piece.x + f.x + dx[d], piece.y + f.y + dy[d]};
                    const auto n = scene.cells.find(at);
                    if (n == scene.cells.end()) return false;
                    const auto kind = CellKind(scene, n->second);
                    if ((kind == Kind::Water && !water.count(at)) || kind == Kind::Shore || kind == Kind::Waterfall
                        || kind == Kind::WaterBridge || kind == Kind::HighBridge) return false;
                }
                const auto sameGeometry = [&](const auto& entry) {
                    const auto& dry = entry.second;
                    if (dry.kind != Kind::Cliff || dry.slot != wet.slot || dry.frames.size() != wet.frames.size()
                        || dry.ports.size() != wet.ports.size()) return false;
                    return std::equal(wet.frames.begin(), wet.frames.end(), dry.frames.begin(), [](const Frame& a, const Frame& b) {
                        return std::tie(a.x, a.y, a.sub, a.z, a.ramp) == std::tie(b.x, b.y, b.sub, b.z, b.ramp);
                    }) && std::equal(wet.ports.begin(), wet.ports.end(), dry.ports.begin(), [](const Port& a, const Port& b) {
                        return std::tie(a.x, a.y, a.dir, a.side, a.datum, a.domain) == std::tie(b.x, b.y, b.dir, b.side, b.datum, b.domain);
                    });
                };
                const auto dry = std::find_if(scene.shapes.begin(), scene.shapes.end(), sameGeometry);
                if (dry == scene.shapes.end()) return false;
                for (const auto& f : wet.frames) tiles[{piece.x + f.x, piece.y + f.y}] = dry->first;
            }
            for (const auto& entry : tiles) {
                const auto& cell = scene.cells.at(entry.first);
                if (cell.locked || cell.overlay >= 0 || cell.ramp || cell.waterfallPlane) return false;
            }
            for (const auto& entry : tiles) {
                auto& cell = scene.cells.at(entry.first);
                cell.tile = entry.second;
                if (!cell.tile) { cell.sub = 0; cell.sand = false; }
            }
            return true;
        }
    }

    std::vector<std::vector<Placement>> UnsupportedShoreIslands(const Snapshot& scene,const Audit& audit)
    {
        std::map<Key,std::vector<std::pair<int,int>>> ports;
        for(size_t n=0;n<audit.pieces.size();++n) {
            const auto& p=audit.pieces[n];const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || s.kind!=Kind::Shore || s.ports.size()!=2)continue;
            for(int e=0;e<2;++e){auto at=s.ports[e];at.x+=p.x;at.y+=p.y;at.datum+=p.datum;ports[{at.x,at.y,at.dir,at.side,at.datum,at.domain}].emplace_back(static_cast<int>(n),e);}
        }
        std::set<int> seen;std::vector<std::vector<Placement>> result;
        for(size_t root=0;root<audit.pieces.size();++root) {
            const auto& start=audit.pieces[root];const auto& first=scene.shapes.at(start.tile);
            if(seen.count(static_cast<int>(root)) || !start.complete || first.kind!=Kind::Shore || first.ports.size()!=2)continue;
            std::vector<Placement> group;std::vector<XY> polygon;std::set<XY> footprint;
            int id=static_cast<int>(root),incoming=0;double drySign=0;bool closed=false,consistent=true;
            while(!seen.count(id)) {
                seen.insert(id);const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);group.push_back(p);
                const auto& a=s.ports[incoming];const auto& b=s.ports[incoming^1];
                const int ax=2*(p.x+a.x)+dx[a.dir],ay=2*(p.y+a.y)+dy[a.dir];
                const int bx=2*(p.x+b.x)+dx[b.dir],by=2*(p.y+b.y)+dy[b.dir];
                polygon.emplace_back(ax,ay);polygon.emplace_back(bx,by);
                const int nx=a.dir%2?0:(a.side==1?-1:1),ny=a.dir%2?(a.side==1?-1:1):0;
                const int cross=(bx-ax)*ny-(by-ay)*nx;
                if(!cross || (drySign && drySign*cross<0))consistent=false;else drySign=cross;
                for(const auto& f:s.frames)footprint.emplace(p.x+f.x,p.y+f.y);
                const auto n=ports.find({p.x+b.x+dx[b.dir],p.y+b.y+dy[b.dir],b.dir^2,b.side,p.datum+b.datum,b.domain});
                if(n==ports.end() || n->second.size()!=1)break;
                id=n->second.front().first;incoming=n->second.front().second;
                if(id==static_cast<int>(root)){closed=incoming==0;break;}
            }
            if(!closed || !consistent || group.size()<4)continue;
            // Native images can be valid when clipped at the map or a
            // local draft boundary. Filling an unsupported loop requires
            // every frame so the replacement can own the entire footprint.
            if (std::any_of(footprint.begin(),footprint.end(),[&](XY at) {
                return !scene.cells.count(at);
            })) continue;
            int64_t area=0;for(size_t n=0;n<polygon.size();++n) {
                const auto a=polygon[n],b=polygon[(n+1)%polygon.size()];area+=int64_t(a.first)*b.second-int64_t(b.first)*a.second;
            }
            // A pond has its dry side outside; an island has it inside.
            if(area*drySign<=0)continue;
            bool wetSupport=false,uncertain=false;std::set<XY> dryWitnesses;
            int dryRuns=0;std::set<std::tuple<int,int,int>> dryPieces;
            for(const auto& p:group) {
                const auto& s=scene.shapes.at(p.tile);
                const auto wetFrame=[&](int x,int y) {
                    for(const auto& f:s.frames)if(f.x==x && f.y==y)return f.terrain==9 || f.terrain==10;
                    return false;
                };
                const auto inspect=[&](int x,int y) {
                    const XY at{p.x+x,p.y+y};if(footprint.count(at))return false;
                    const auto c=scene.cells.find(at);if(c==scene.cells.end() || c->second.level!=p.datum || c->second.ramp){uncertain=true;return false;}
                    const auto art=scene.shapes.find(c->second.tile);
                    if(art==scene.shapes.end()){dryWitnesses.insert(at);return true;}
                    const auto* f=FindFrame(art->second,c->second.sub);
                    if(art->second.kind==Kind::Water || (art->second.kind==Kind::Shore && f && (f->terrain==9 || f->terrain==10)))wetSupport=true;
                    else if(art->second.kind==Kind::Shore && f && f->terrain==14){dryWitnesses.insert(at);return true;}
                    else uncertain=true;
                    return false;
                };
                const auto dryEdge=[&](bool a,bool b) {if(a && b){++dryRuns;dryPieces.emplace(p.x,p.y,p.tile);}};
                for(int x=0;x+1<s.width;++x)for(int y:{0,s.height-1})if(wetFrame(x,y) && wetFrame(x+1,y)) {
                    const bool a=inspect(x,y?s.height:-1),b=inspect(x+1,y?s.height:-1);dryEdge(a,b);
                }
                for(int y=0;y+1<s.height;++y)for(int x:{0,s.width-1})if(wetFrame(x,y) && wetFrame(x,y+1)) {
                    const bool a=inspect(x?s.width:-1,y),b=inspect(x?s.width:-1,y+1);dryEdge(a,b);
                }
            }
            // A nearby real coast or ramp cannot justify an island ring whose
            // other complete wet edges are already buried in dry mainland.
            // Require independent two-cell edges from at least two native
            // pieces; a genuine island has water outside all these wet runs.
            const bool provenDryContact=dryRuns>=2 && dryPieces.size()>=2;
            if(dryWitnesses.size()>=4 && ((!wetSupport && !uncertain) || provenDryContact))result.push_back(std::move(group));
        }
        return result;
    }

    int FillUnsupportedShoreIslands(Snapshot& scene,const Audit* known)
    {
        const auto computed=known?Audit{}:Check(scene);const auto& audit=known?*known:computed;int changed=0;
        for(const auto& group:UnsupportedShoreIslands(scene,audit)) {
            Snapshot trial;if(!StageReplacement(scene,group,{},trial))continue;
            for(const auto& p:group)for(const auto& f:scene.shapes.at(p.tile).frames) {
                auto& c=trial.cells.at({p.x+f.x,p.y+f.y});c.tile=scene.beachTile;c.sub=c.ramp=0;c.sand=true;
            }
            const auto after=Check(trial);
            if(!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial))continue;
            scene=std::move(trial);changed+=static_cast<int>(group.size());
        }
        return changed;
    }

    static bool EnclosedShoreWater(const Snapshot& scene, const ShoreArtifact& artifact)
    {
        auto parts = artifact.pieces;
        parts.insert(parts.end(), artifact.cliffTransitions.begin(), artifact.cliffTransitions.end());
        std::set<XY> footprint;
        for (const auto& p : parts) for (const auto& f : scene.shapes.at(p.tile).frames)
            footprint.emplace(p.x + f.x, p.y + f.y);

        // A dry shore frame separates two bands of artwork just like dry
        // ground. Check for physical water beyond the complete pocket,
        // including diagonal contacts, before calling either band stray.
        for (const auto& p : parts) {
            const auto& art = scene.shapes.at(p.tile);
            for (const auto& f : art.frames) {
                const bool wet = art.kind == Kind::Shore ? f.terrain == 9 || f.terrain == 10
                    : f.z == 0 && f.terrain != 14;
                if (!wet) continue;
                for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
                    const XY at{p.x + f.x + x, p.y + f.y + y};
                    if (footprint.count(at)) continue;
                    const auto n = scene.cells.find(at);
                    // A cropped or map-edge contact leaves the outside unknown.
                    if (n == scene.cells.end()) return false;
                    const auto kind = CellKind(scene, n->second);
                    if (kind == Kind::Waterfall || MapGenBridgeTiles::Low(n->second.overlay)) return false;
                    if (n->second.level != p.datum + f.z) continue;
                    if (kind == Kind::Water || kind == Kind::WaterCliff || kind == Kind::WaterBridge
                        || kind == Kind::HighBridge || (kind == Kind::Shore && TerrainType(scene, n->second) != 14))
                        return false;
                }
            }
        }
        return true;
    }

    std::vector<ShoreArtifact> MisplacedShoreComponents(const Snapshot& scene,const Audit& audit)
    {
        std::map<Key,std::pair<int,int>> ports;
        std::optional<std::map<XY, int>> owners;
        const auto ownerAt = [&](XY at) {
            // Most scenes have no suspect component that needs a frame owner.
            if (!owners) {
                owners.emplace();
                for (size_t n = 0; n < audit.pieces.size(); ++n) {
                    const auto& p = audit.pieces[n];
                    if (!p.complete) continue;
                    const auto& art = scene.shapes.at(p.tile);
                    if (art.kind == Kind::Shore || art.kind == Kind::Cliff || art.kind == Kind::WaterCliff)
                        for (const auto& f : art.frames) (*owners)[{p.x + f.x, p.y + f.y}] = static_cast<int>(n);
                }
            }
            const auto found = owners->find(at);
            return found == owners->end() ? -1 : found->second;
        };
        for(size_t n=0;n<audit.pieces.size();++n) {
            const auto& p=audit.pieces[n];const auto& s=scene.shapes.at(p.tile);if(!p.complete)continue;
            if(s.kind!=Kind::Shore || s.slot>40 || s.ports.size()!=2)continue;
            for(int e=0;e<2;++e) {
                const auto& at=s.ports[e];ports[{p.x+at.x,p.y+at.y,at.dir,at.side,p.datum+at.datum,at.domain}]={static_cast<int>(n),e};
            }
        }
        const auto next=[&](int id,int e) {
            const auto& p=audit.pieces[id];const auto& end=scene.shapes.at(p.tile).ports[e];
            const auto found=ports.find({p.x+end.x+dx[end.dir],p.y+end.y+dy[end.dir],end.dir^2,end.side,p.datum+end.datum,end.domain});
            return found==ports.end()?-1:found->second.first;
        };
        const auto ground=[&](const Cell& c) {
            return !c.ramp && CellKind(scene,c)==Kind::Ground && !scene.roadShapes.count(c.tile) && SurfaceRamp(scene,c)<=0;
        };
        const auto dry=[&](XY at,int z) {
            const auto cell=scene.cells.find(at);if(cell==scene.cells.end() || cell->second.level!=z)return false;
            if(ground(cell->second))return true;
            const auto art=scene.shapes.find(cell->second.tile);
            if(art==scene.shapes.end() || art->second.kind!=Kind::Shore || art->second.slot>40)return false;
            const auto* frame=FindFrame(art->second,cell->second.sub);return frame && frame->terrain==14 && !frame->ramp;
        };
        std::vector<ShoreArtifact> result;std::set<XY> seenGround;
        // A correct island has a native shore between every dry cell and
        // the sea. An old pond ring left inside a later lake has the opposite
        // orientation, with an exposed sand apron on its outside.
        for(const auto& entry:scene.cells) {
            const auto& c=entry.second;if(!c.sand || !ground(c) || seenGround.count(entry.first))continue;
            bool naked=false;for(int d=0;d<4;++d) {
                const auto n=scene.cells.find({entry.first.first+dx[d],entry.first.second+dy[d]});
                naked|=n!=scene.cells.end() && n->second.level==c.level && OrdinaryWater(scene,n->second);
            }
            if(!naked)continue;
            std::vector<XY> queue{entry.first};seenGround.insert(entry.first);std::set<int> pieces;
            ShoreArtifact artifact;artifact.water=true;bool certain=true;
            for(size_t q=0;q<queue.size() && certain;++q) {
                const auto at=queue[q];const auto& own=scene.cells.at(at);
                if(ground(own))artifact.ground.push_back(at);
                else {
                    const int id=ownerAt(at);if(id<0){certain=false;break;}
                    pieces.insert(id);
                }
                for(int d=0;d<4;++d) {
                    const XY xy{at.first+dx[d],at.second+dy[d]};const auto n=scene.cells.find(xy);
                    if(n==scene.cells.end() || n->second.level!=c.level){certain=false;break;}
                    if(dry(xy,c.level)) {
                        if(seenGround.insert(xy).second)queue.push_back(xy);
                        if(queue.size()>256){certain=false;break;}
                        continue;
                    }
                    const auto art=scene.shapes.find(n->second.tile);
                    const auto* frame=art==scene.shapes.end()?nullptr:FindFrame(art->second,n->second.sub);
                    if(!OrdinaryWater(scene,n->second) && !(art!=scene.shapes.end() && art->second.kind==Kind::Shore
                        && art->second.slot<=40 && frame && (frame->terrain==9 || frame->terrain==10))) {certain=false;break;}
                }
            }
            if(!certain || pieces.size()<4)continue;
            for(int id:pieces) {
                const auto& p=audit.pieces[id];const auto& art=scene.shapes.at(p.tile);
                // Only whole closed native rings can be retired. A mainland
                // coast, clipped edge, ramp or actual outer island is retained.
                for(int e=0;e<2;++e)if(!pieces.count(next(id,e)))certain=false;
                for(const auto& f:art.frames)if(f.terrain==14 && !seenGround.count({p.x+f.x,p.y+f.y}))certain=false;
                artifact.pieces.push_back(p);
            }
            // A genuine island's dry side points into its loop. Prove the
            // opposite winding for every ring before removing an old pond;
            // an unrelated bare-sand defect must not retire a real island.
            std::set<int> traced;
            for(int root:pieces)if(certain && !traced.count(root)) {
                int id=root,in=0,drySign=0;int64_t area=0;bool closed=false;
                while(traced.insert(id).second) {
                    const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
                    const auto& a=s.ports[in];const auto& b=s.ports[in^1];
                    const int ax=2*(p.x+a.x)+dx[a.dir],ay=2*(p.y+a.y)+dy[a.dir];
                    const int bx=2*(p.x+b.x)+dx[b.dir],by=2*(p.y+b.y)+dy[b.dir];
                    area+=int64_t(ax)*by-int64_t(ay)*bx;
                    const int nx=a.dir%2?0:(a.side==1?-1:1),ny=a.dir%2?(a.side==1?-1:1):0;
                    const int sign=(bx-ax)*ny-(by-ay)*nx;
                    if(!sign || (drySign && drySign*sign<0)){certain=false;break;}drySign=sign;
                    const auto mate=ports.find({p.x+b.x+dx[b.dir],p.y+b.y+dy[b.dir],b.dir^2,b.side,p.datum+b.datum,b.domain});
                    if(mate==ports.end()){certain=false;break;}
                    id=mate->second.first;in=mate->second.second;
                    if(id==root){closed=in==0;break;}
                }
                if(!closed || area*drySign>=0)certain=false;
            }
            if(certain)result.push_back(std::move(artifact));
        }
        // Two consecutive wet border frames establish a real water edge;
        // one mixed corner frame alone cannot establish its visible side.
        std::set<int> badWetEdges, bareGroundEdges;
        for(size_t id=0;id<audit.pieces.size();++id) {
            const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
            if(!p.complete || s.kind!=Kind::Shore || s.slot>40)continue;
            const auto wet=[&](int x,int y) {
                for(const auto& f:s.frames)if(f.x==x && f.y==y)return f.terrain==9 || f.terrain==10;
                return false;
            };
            const auto dryEdge=[&](XY a, XY b) {
                if (!dry(a, p.datum) || !dry(b, p.datum)) return;
                badWetEdges.insert(static_cast<int>(id));
                if (ground(scene.cells.at(a)) && ground(scene.cells.at(b))) bareGroundEdges.insert(static_cast<int>(id));
            };
            for(int x=0;x+1<s.width;++x)for(int y:{0,s.height-1})if(wet(x,y) && wet(x+1,y)) {
                const int outside=p.y+(y?s.height:-1);
                dryEdge({p.x+x,outside},{p.x+x+1,outside});
            }
            for(int y=0;y+1<s.height;++y)for(int x:{0,s.width-1})if(wet(x,y) && wet(x,y+1)) {
                const int outside=p.x+(x?s.width:-1);
                dryEdge({outside,p.y+y},{outside,p.y+y+1});
            }
        }
        std::set<int> visited;
        for(int root:badWetEdges) {
            if(visited.count(root))continue;
            std::vector<int> queue{root};visited.insert(root);bool certain=true,openWater=false;int terminals=0;
            std::set<int> transitions;
            ShoreArtifact artifact;
            for(size_t q=0;q<queue.size() && certain;++q) {
                const int id=queue[q];const auto& p=audit.pieces[id];const auto& s=scene.shapes.at(p.tile);
                artifact.pieces.push_back(p);
                for(int e=0;e<2;++e) {
                    const int other=next(id,e);
                    if(other>=0) {if(visited.insert(other).second)queue.push_back(other);if(queue.size()>32)certain=false;continue;}
                    ++terminals;auto end=s.ports[e];end.x+=p.x;end.y+=p.y;end.datum+=p.datum;
                    const XY at{end.x+dx[end.dir],end.y+dy[end.dir]};
                    const int owner=ownerAt(at);
                    if(owner<0){certain=false;continue;}
                    const auto& back=audit.pieces[owner];const auto& art=scene.shapes.at(back.tile);
                    // A native shore-to-water-cliff join can end at the
                    // water plane while the other end passes behind the cliff.
                    if (art.kind == Kind::WaterCliff && std::any_of(art.ports.begin(), art.ports.end(), [&](const Port& port) {
                        return port.domain == Domain::Shore && back.x + port.x == at.first && back.y + port.y == at.second
                            && port.dir == (end.dir ^ 2) && port.side == end.side && back.datum + port.datum == end.datum;
                    })) {
                        if (transitions.insert(owner).second) artifact.cliffTransitions.push_back(back);
                    } else if (!ShoreCanEndAtBack(art, back, end)) certain=false;
                }
                for(const auto& f:s.frames)if(f.terrain==9 || f.terrain==10)for(int d=0;d<4;++d) {
                    const auto n=scene.cells.find({p.x+f.x+dx[d],p.y+f.y+dy[d]});
                    openWater|=n!=scene.cells.end() && n->second.level==p.datum && OrdinaryWater(scene,n->second);
                }
            }
            if (!certain || terminals != 2 || openWater) continue;
            const bool bareGround = std::any_of(queue.begin(), queue.end(), [&](int id) { return bareGroundEdges.count(id); });
            if ((transitions.empty() && bareGround) || EnclosedShoreWater(scene, artifact))
                result.push_back(std::move(artifact));
        }
        return result;
    }

    static int DryCliffForShoreTransition(const Snapshot& scene, const Shape& wet)
    {
        std::vector<Key> wetCliffPorts;
        for (const auto& p : wet.ports) if (p.domain == Domain::Cliff)
            wetCliffPorts.emplace_back(p.x, p.y, p.dir, p.side, p.datum, p.domain);
        for (const auto& entry : scene.shapes) {
            const auto& dry = entry.second;
            if (dry.kind != Kind::Cliff || dry.ports.size() != wetCliffPorts.size()) continue;
            if (!std::all_of(dry.ports.begin(), dry.ports.end(), [&](const Port& p) {
                const Key key{p.x, p.y, p.dir, p.side, p.datum, p.domain};
                return std::find(wetCliffPorts.begin(), wetCliffPorts.end(), key) != wetCliffPorts.end();
            })) continue;
            if (!std::all_of(dry.frames.begin(), dry.frames.end(), [&](const Frame& f) {
                return std::any_of(wet.frames.begin(), wet.frames.end(), [&](const Frame& old) {
                    return std::tie(f.x, f.y, f.z, f.ramp) == std::tie(old.x, old.y, old.z, old.ramp);
                });
            })) continue;
            if (!std::all_of(wet.frames.begin(), wet.frames.end(), [&](const Frame& f) {
                return f.z == 0 || std::any_of(dry.frames.begin(), dry.frames.end(), [&](const Frame& wall) {
                    return std::tie(f.x, f.y, f.z, f.ramp) == std::tie(wall.x, wall.y, wall.z, wall.ramp);
                });
            })) continue;
            return entry.first;
        }
        return -1;
    }

    int RepairMisplacedShoreComponents(Snapshot& scene,const Audit* known)
    {
        const auto computed=known?Audit{}:Check(scene);const auto& audit=known?*known:computed;int changed=0;
        const int fillTile = WaterFillTile(scene);
        for(const auto& artifact:MisplacedShoreComponents(scene,audit)) {
            if(artifact.water && fillTile < 0)continue;
            std::set<XY> cells(artifact.ground.begin(),artifact.ground.end());
            auto removed = artifact.pieces;
            removed.insert(removed.end(), artifact.cliffTransitions.begin(), artifact.cliffTransitions.end());
            for(const auto& p:removed)for(const auto& f:scene.shapes.at(p.tile).frames)cells.emplace(p.x+f.x,p.y+f.y);
            bool protectedCell=false;
            for(const auto at:cells) {const auto c=scene.cells.find(at);protectedCell|=c==scene.cells.end() || c->second.locked || c->second.overlay>=0 || c->second.ramp;}
            if(protectedCell)continue;
            std::vector<Placement> dryCliffs;
            for (auto p : artifact.cliffTransitions) {
                p.tile = DryCliffForShoreTransition(scene, scene.shapes.at(p.tile));
                if (p.tile < 0) break;
                dryCliffs.push_back(p);
            }
            if (dryCliffs.size() != artifact.cliffTransitions.size()) continue;
            Snapshot trial;if(!StageReplacement(scene,removed,dryCliffs,trial))continue;
            for(const auto at:cells) {
                auto& c=trial.cells.at(at);
                if (CellKind(trial, c) == Kind::Cliff) continue;
                c.tile=artifact.water?fillTile:scene.beachTile;c.sub=c.ramp=0;c.sand=!artifact.water;
            }
            auto after=Check(trial);
            if(after.Count("shore_land_side") && FillShoreLandSides(trial,&after))after=Check(trial);
            if(!PreservesHardConstraints(scene,trial,audit,after) || !PreservesLandAccess(scene,trial))continue;
            scene=std::move(trial);changed+=static_cast<int>(cells.size());
        }
        return changed;
    }

    void TerrainCells::Assign(Entries entries)
    {
        const auto byCoordinates = [](const Entry& left, const Entry& right) { return left.first < right.first; };
        if (!std::is_sorted(entries.begin(), entries.end(), byCoordinates))
            std::sort(entries.begin(), entries.end(), byCoordinates);
        entries_ = std::move(entries);
        BuildIndex();
    }

    void TerrainCells::BuildIndex()
    {
        index_.reset();
        if (empty()) return;
        const int left = begin()->first.first, right = rbegin()->first.first;
        int top = begin()->first.second, bottom = top;
        for (const auto& entry : *this) {
            top = (std::min)(top, entry.first.second);
            bottom = (std::max)(bottom, entry.first.second);
        }
        const auto width = int64_t(right) - left + 1, height = int64_t(bottom) - top + 1;
        if (width > 2048 || height > 2048 || width * height > static_cast<int64_t>(size()) * 16) return;
        auto index = std::make_shared<CoordinateIndex>();
        index->left = left;
        index->top = top;
        index->width = static_cast<unsigned>(width);
        index->height = static_cast<unsigned>(height);
        index->slots.assign(static_cast<size_t>(width * height), -1);
        for (size_t i = 0; i < size(); ++i) {
            const auto& at = entries_[i].first;
            // Coordinate lookups follow the same column order as entries_.
            const auto slot = (at.second - top) + (at.first - left) * index->height;
            index->slots[slot] = static_cast<int>(i);
        }
        index_ = std::move(index);
    }

    Snapshot Crop(const Snapshot& scene, int left, int top, int right, int bottom)
    {
        Snapshot area;
        area.shapes = scene.shapes;
        area.roadShapes = scene.roadShapes;
        area.surfaceRamps = scene.surfaceRamps;
        area.surfaceTerrains = scene.surfaceTerrains;
        area.terrainObjects = scene.terrainObjects;
        area.wheelLandMask = scene.wheelLandMask;
        area.wheelBlockedOverlays = scene.wheelBlockedOverlays;
        area.beachTile = scene.beachTile;
        area.baseLevel = scene.baseLevel;
        area.mapWidth = scene.mapWidth;
        area.mapHeight = scene.mapHeight;
        area.localSize = scene.localSize;
        TerrainCells::Entries cells;
        for (int x = left; x <= right; ++x) {
            auto cell = scene.cells.lower_bound({x, top});
            while (cell != scene.cells.end() && cell->first.first == x && cell->first.second <= bottom)
                cells.push_back(*cell++);
        }
        area.cells.Assign(std::move(cells));
        for (const auto& foundation : scene.foundations) {
            std::vector<XY> group;
            for (const auto& at : foundation) if (area.cells.count(at)) group.push_back(at);
            if (!group.empty()) area.foundations.push_back(std::move(group));
        }
        for (const auto& at : scene.bridgeRepairHuts)
            if (area.cells.count(at)) area.bridgeRepairHuts.push_back(at);
        for (const auto at : scene.startingPoints)
            if (left - StartingViewRadius <= at.first && at.first <= right + StartingViewRadius
                && top - StartingViewRadius <= at.second && at.second <= bottom + StartingViewRadius)
                area.startingPoints.push_back(at);
        return area;
    }

    int Audit::HardErrors() const {
        return static_cast<int>(std::count_if(issues.begin(),issues.end(),[](const Issue& i){return i.hard;}));
    }
    int Audit::Count(const char* code) const {
        return static_cast<int>(std::count_if(issues.begin(),issues.end(),[&](const Issue& i){return i.code==code;}));
    }
    std::string Audit::Json() const {
        std::ostringstream o;
        o<<"{\n  \"schema\":1,\"rules\":\"editor-plus-approved-20261026\",\n  \"pieces\":"<<pieces.size()
         <<",\"ports\":"<<ports<<",\"matched_ports\":"<<matchedPorts<<",\"border_ports\":"<<borderPorts
         <<",\"hard_errors\":"<<HardErrors()<<",\"issues\":[";
        for(size_t n=0;n<issues.size();++n) {
            const auto& i=issues[n];
            o<<(n?",\n":"\n")<<"    {\"code\":\""<<i.code<<"\",\"hard\":"<<(i.hard?"true":"false")
             <<",\"x\":"<<i.x<<",\"y\":"<<i.y<<",\"tile\":"<<i.tile<<",\"other_tile\":"<<i.otherTile
             <<",\"expected\":"<<i.expected<<",\"actual\":"<<i.actual<<",\"piece\":"<<i.piece;
            if (i.length > 0) o<<",\"length\":"<<std::setprecision(12)<<i.length;
            o<<'}';
        }
        o<<"\n  ]\n}\n";return o.str();
    }

    namespace {
    class AuditCellOwners {
        const TerrainCells& cells_;
        std::vector<int> owners_;
    public:
        explicit AuditCellOwners(const TerrainCells& cells):cells_(cells),owners_(cells.size(),-1){}
        int find(XY at) const {
            const auto cell = cells_.find(at);
            return cell == cells_.end() ? -1 : owners_[cell - cells_.begin()];
        }
        std::pair<int,bool> emplace(TerrainCells::const_iterator cell, int owner) {
            int& current = owners_[cell - cells_.begin()];
            if (current >= 0) return {current, false};
            current = owner;
            return {current, true};
        }
    };
    class AuditShapeLookup {
        using Shapes=ShapeCatalogue;
        using ShapeEntry=std::pair<const int,Shape>;
        const Shapes& shapes_;
        std::vector<const ShapeEntry*> grid_;
        int first_=0;
    public:
        explicit AuditShapeLookup(const Shapes& shapes):shapes_(shapes) {
            if(shapes.empty())return;
            const int64_t span=int64_t(shapes.rbegin()->first)-shapes.begin()->first+1;
            if(span>65536 || span>int64_t(shapes.size())*16)return;
            first_=shapes.begin()->first;
            grid_.resize(static_cast<size_t>(span),nullptr);
            for (const auto& shape : shapes) grid_[static_cast<unsigned>(shape.first)-first_]=&shape;
        }
        const ShapeEntry* find(int tile)const {
            if (grid_.empty()) {
                const auto found=shapes_.find(tile);
                return found!=shapes_.end() ? &*found : nullptr;
            }
            const auto index=static_cast<unsigned>(tile)-first_;
            return index<grid_.size() ? grid_[index] : nullptr;
        }
        const ShapeEntry* end()const{return nullptr;}
        const Shape& at(int tile)const{const auto shape=find(tile);return shape==end()?shapes_.at(tile):shape->second;}
    };
    }

    enum class CheckScope { All, CoastImages, CliffImages, CliffPortImages };

    struct NativePortIndex
    {
        struct Endpoint { Port p; int owner,next=-1; };
        struct Bucket { int first,last; };
        std::vector<Endpoint> endpoints;
        std::unordered_map<Key,Bucket,PortKeyHash> ports;

        NativePortIndex(const AuditShapeLookup& shapes, const TerrainCells& cells,
                        const std::vector<Placement>& pieces, bool cliffsOnly = false)
        {
            for (size_t id = 0; id < pieces.size(); ++id) {
                const auto& piece = pieces[id];
                for (auto port : shapes.at(piece.tile).ports) {
                    if (cliffsOnly && port.domain != Domain::Cliff) continue;
                    port.x += piece.x; port.y += piece.y; port.datum += piece.datum;
                    if (!cells.count({port.x,port.y})) continue;
                    // Include the expected ends of a fragment in the report,
                    // but never use it to close another piece's connection.
                    // Most ports are unique, so keep the bucket in the index
                    // and store duplicates in endpoint order in the same array.
                    if (piece.complete) {
                        const int next=static_cast<int>(endpoints.size());
                        const Key key{port.x,port.y,port.dir,port.side,port.datum,port.domain};
                        const auto [bucket,inserted]=ports.try_emplace(key,Bucket{next,next});
                        if (!inserted) {
                            endpoints[bucket->second.last].next=next;
                            bucket->second.last=next;
                        }
                    }
                    endpoints.push_back({port,static_cast<int>(id)});
                }
            }
        }

        std::pair<int,int> Match(const Endpoint& endpoint, const AuditShapeLookup& shapes,
                                const std::vector<Placement>& pieces, XY across) const
        {
            const auto& port = endpoint.p;
            const auto& piece = pieces[endpoint.owner];
            if (!piece.complete) return {0,-1};
            const auto found = ports.find({across.first,across.second,port.dir^2,port.side,port.datum,port.domain});
            if (found == ports.end()) return {0,-1};
            int matches = 0, neighbor = -1;
            for (int index=found->second.first;index>=0;index=endpoints[index].next) {
                const auto& other = endpoints[index];
                if (other.owner == endpoint.owner) continue;
                const auto& first = shapes.at(piece.tile);
                const auto& second = shapes.at(pieces[other.owner].tile);
                if (port.domain == Domain::Cliff && !CompatibleCliffPorts(first,port,second,other.p)) continue;
                if (port.domain == Domain::Shore && !CompatibleShorePorts(first,port,second,other.p)) continue;
                ++matches;
                neighbor = other.owner;
            }
            return {matches,neighbor};
        }
    };

    static std::optional<Audit> CheckScene(const Snapshot& scene, const Audit* prior, bool closeCliff,
        CheckScope scope = CheckScope::All)
    {
        const auto& cells = scene.cells;
        const AuditShapeLookup shapes(scene.shapes);
        const bool cliffPortsOnly = scope == CheckScope::CliffPortImages;
        std::array<bool,4096> cliffPortTiles;
        std::set<int> otherCliffPortTiles;
        if (cliffPortsOnly) {
            cliffPortTiles.fill(false);
            for (const auto& [tile,shape] : scene.shapes) {
                if (std::none_of(shape.ports.begin(),shape.ports.end(),[](const Port& port) {return port.domain == Domain::Cliff;})) continue;
                if (static_cast<unsigned>(tile) < cliffPortTiles.size()) cliffPortTiles[tile] = true;
                else otherCliffPortTiles.insert(tile);
            }
        }
        const auto cellKind=[&](const Cell& c) {
            const auto shape=shapes.find(c.tile);return shape==shapes.end()?Kind::Ground:shape->second.kind;
        };
        const auto walkable=[&](const Cell& c) {
            return WalkableSurface(shapes, c);
        };
        struct RampEntry { int tile = 0, sub = 0, ramp = 0; bool valid = false; };
        std::array<RampEntry,256> ramps{};
        const auto surfaceRamp=[&](const Cell& c) {
            if (c.ramp < 0 || c.ramp >= 19) return SurfaceRamp(scene, shapes, c);
            const uint32_t key = static_cast<uint32_t>(c.tile)*0x9E3779B1u ^ static_cast<uint32_t>(c.sub)*0x85EBCA77u;
            auto& entry = ramps[key % ramps.size()];
            if (!entry.valid || entry.tile != c.tile || entry.sub != c.sub)
                entry = {c.tile,c.sub,SurfaceRamp(scene,shapes,c),true};
            return entry.ramp;
        };
        Audit out;
        std::vector<std::pair<Anchor,int>> votes, offsetVotes;
        std::vector<size_t> nonWaterPieces;
        std::vector<TerrainCells::const_iterator> roadCells, bridgeCells;
        bool hasWater = false, hasShore = false, hasWetCliff = false, hasBridgeLanding = false;
        votes.reserve(cells.size());
        const auto issue=[&](const char* code,int x,int y,int tile,int other,int expected,int actual,int piece,bool hard=true) {
            out.issues.push_back({code,x,y,tile,other,expected,actual,piece,hard});
        };
        size_t checkedIssues = 0;
        const auto hasNewHardIssue = [&] {
            if (!prior) return false;
            for (; checkedIssues < out.issues.size(); ++checkedIssues) {
                const auto& found = out.issues[checkedIssues];
                if (!found.hard) continue;
                const auto sameIssue = [&](const Issue& old) {
                    return old.hard && std::tie(old.code, old.x, old.y) == std::tie(found.code, found.x, found.y);
                };
                if (std::none_of(prior->issues.begin(), prior->issues.end(), sameIssue)) return true;
            }
            return false;
        };
        const auto checkView = [&](XY at, int level, const char* code = "bridge_deck_occluded") {
            const auto cell = cells.find(at);
            XY obstruction;
            if (cell == cells.end() || !TerrainViewBlocked(scene, at, level, &obstruction)) return;
            const auto& covering = cells.at(obstruction);
            issue(code, at.first, at.second, cell->second.tile, covering.tile,
                level + 2 * (obstruction.first - at.first) - 1, covering.level, -1);
        };
        for (auto item = cells.begin(); item != cells.end(); ++item) {
            const auto& entry = *item;
            const auto& c=entry.second;
            if (cliffPortsOnly && !(static_cast<unsigned>(c.tile) < cliffPortTiles.size()
                ? cliffPortTiles[c.tile] : otherCliffPortTiles.count(c.tile) != 0)) continue;
            const auto s=shapes.find(c.tile);
            if (scope == CheckScope::All) {
                if (scene.roadShapes.count(c.tile)) roadCells.push_back(item);
                if (c.overlay >= 0 && (MapGenBridgeTiles::Low(c.overlay) || MapGenBridgeTiles::High(c.overlay))) {
                    // Reuse the initial ordered scan for bridge overlays.
                    // Native heads are still read from the reconstructed images.
                    bridgeCells.push_back(item);
                    hasBridgeLanding |= c.overlayData == 1 && MapGenBridgeTiles::LowEnd(c.overlay) >= 0;
                }
                if (MapGenOre::OverlayKind(c.overlay) != MapGenOre::Kind::None)
                    checkView(entry.first, c.level, "ore_occluded");
                if (s != shapes.end()) {
                    hasWater |= s->second.kind == Kind::Water;
                    hasShore |= s->second.kind == Kind::Shore;
                    hasWetCliff |= s->second.kind == Kind::WaterCliff;
                    hasBridgeLanding |= s->second.kind == Kind::HighBridge && c.sub == 0;
                }
            }
            if(s==shapes.end())continue;
            if (!cliffPortsOnly && scope != CheckScope::All && s->second.kind != Kind::Cliff && s->second.kind != Kind::WaterCliff
                && (scope == CheckScope::CliffImages || s->second.kind != Kind::Shore)) continue;
            const auto* f=FindFrame(s->second,c.sub);
            if(!f || s->second.width<1) {
                issue(s->second.frames.empty()?"metadata_missing":"invalid_subframe",entry.first.first,entry.first.second,c.tile,-1,0,c.sub,-1);continue;
            }
            // A frame at the image origin already follows the sorted cell
            // order. Only displaced subframes need to be sorted again.
            auto& ordered = !f->x && !f->y ? votes : offsetVotes;
            ordered.emplace_back(Anchor{entry.first.first-f->x,entry.first.second-f->y,c.tile},c.level-f->z);
        }
        AuditCellOwners owners(cells);
        // Sort both the anchor and datum. Counting equal datums in ascending
        // order preserves the original smallest-datum tie break and piece IDs.
        if (!offsetVotes.empty()) {
            std::sort(offsetVotes.begin(),offsetVotes.end());
            const auto split = votes.size();
            votes.insert(votes.end(),offsetVotes.begin(),offsetVotes.end());
            std::inplace_merge(votes.begin(),votes.begin()+split,votes.end());
        }
        for(size_t vote=0;vote<votes.size();) {
            const Anchor anchor=votes[vote].first;
            int datum=0,most=0;
            do {
                const int level=votes[vote].second;int count=0;
                do {++count;++vote;}while(vote<votes.size() && votes[vote].first==anchor && votes[vote].second==level);
                if(count>most){datum=level;most=count;}
            }while(vote<votes.size() && votes[vote].first==anchor);
            const int id=static_cast<int>(out.pieces.size());
            Placement p{std::get<0>(anchor),std::get<1>(anchor),std::get<2>(anchor),datum,true};
            const auto& s=shapes.at(p.tile);
            for(const auto& f:s.frames) {
                const XY at{p.x+f.x,p.y+f.y};const auto c=cells.find(at);if(c==cells.end())continue;
                if (!cliffPortsOnly) {
                    const auto owned=owners.emplace(c,id);
                    if(!owned.second && owned.first!=id)
                        issue("effective_cell_overlap",at.first,at.second,p.tile,out.pieces[owned.first].tile,0,0,id);
                }
                const bool image=c->second.tile==p.tile && c->second.sub==f.sub;
                if(!image)issue("incomplete_image",at.first,at.second,p.tile,c->second.tile,f.sub,c->second.sub,id);
                else if(c->second.level!=datum+f.z)issue("frame_height",at.first,at.second,p.tile,-1,datum+f.z,c->second.level,id);
                else if(c->second.ramp!=f.ramp)issue("frame_slope",at.first,at.second,p.tile,-1,f.ramp,c->second.ramp,id);
                p.complete&=image && c->second.level==datum+f.z && c->second.ramp==f.ramp;
            }
            out.pieces.push_back(p);
            if (scope==CheckScope::All && s.kind!=Kind::Water)
                nonWaterPieces.push_back(static_cast<size_t>(id));
        }
        if (scope != CheckScope::All) return out;
        if (hasNewHardIssue()) return std::nullopt;
        // Rebuild elevated spans from actual overlays and complete heads,
        // independently of the generator's candidate/bridge bookkeeping.
        for (const auto& at : scene.bridgeRepairHuts) {
            const auto cell = cells.find(at);
            if (cell != cells.end()) checkView(at, cell->second.level, "bridge_hut_occluded");
        }
        const auto checkGroundView = [&](XY at, const char* code) {
            const auto cell = cells.find(at);
            if (cell != cells.end()) checkView(at, cell->second.level, code);
        };
        for (const auto& foundation : scene.foundations)
            for (const auto at : foundation)
                if (std::find(scene.bridgeRepairHuts.begin(), scene.bridgeRepairHuts.end(), at) == scene.bridgeRepairHuts.end())
                    checkGroundView(at, "building_occluded");
        for (const auto start : scene.startingPoints)
            ForEachStartingViewCell(start, [&](XY at) { checkGroundView(at, "starting_area_occluded"); });
        if (hasNewHardIssue()) return std::nullopt;
        std::set<XY> blockedBridgeCells;
        std::set<XY> checkedHighRows;
        const auto checkDeckObjects = [&](XY at, int deckTile) {
            if (HighBridgeObjectAt(scene, at) && blockedBridgeCells.insert(at).second)
                issue("high_bridge_object_clearance", at.first, at.second, cells.at(at).tile, deckTile, 0, 1, -1);
        };
        for (const auto item : bridgeCells) {
            const auto& entry = *item;
            const int overlay = entry.second.overlay;
            const bool elevated = MapGenBridgeTiles::High(overlay);
            ForEachOverlayDeck(entry.first, entry.second, [&](XY at, int level) {
                checkView(at, level);
                if (elevated) checkDeckObjects(at, entry.second.tile);
            });
            if (!elevated) continue;
            checkDeckObjects({entry.first.first - MapGenBridgeTiles::HighDeckObjectOffset,
                              entry.first.second - MapGenBridgeTiles::HighDeckObjectOffset}, entry.second.tile);
            if (checkedHighRows.count(entry.first)) continue;
            const int type=entry.second.overlay,ax=MapGenBridgeTiles::HighX(type),ay=1-ax;
            const bool paved = MapGenBridgeTiles::PavedHigh(type);
            const int x=entry.first.first,y=entry.first.second;
            const int frame = MapGenBridgeTiles::IntactHighFrame(ax);
            int length=0, piers=0;
            while(true) {
                const auto c=cells.find({x+ax*length,y+ay*length});
                if (c==cells.end()) break;
                if (c->second.overlay != type) {
                    if (!paved || !PavedPierAt(scene,c->first,ax,entry.second.level+4)) break;
                    const auto beyond = cells.find({c->first.first+ax,c->first.second+ay});
                    if (beyond == cells.end() || beyond->second.overlay != type) break;
                    ++piers;
                } else if (c->second.overlayData != frame) {
                    const int damage = BridgeDamageAt(scene, c->first, ax, true, paved, entry.second.level).rows;
                    if (damage) {
                        length += damage;
                        continue;
                    }
                    issue("wood_bridge_overlay",c->first.first,c->first.second,c->second.tile,-1,frame,c->second.overlayData,-1);
                }
                ++length;
            }
            if (piers > 1) issue("highway_bridge_piers",x,y,entry.second.tile,-1,1,piers,-1);
            if(length>MapGenWoodBridges::MaxOverlayCells)
                issue("wood_bridge_span",x,y,entry.second.tile,-1,MapGenWoodBridges::MaxOverlayCells,length,-1);
            const int datum = entry.second.level;
            const bool openFirst = paved && PavedBridgeLeavesMap(scene, {x,y}, ax, -1, datum);
            const bool openLast = paved && PavedBridgeLeavesMap(scene, {x+ax*(length-1),y+ay*(length-1)}, ax, 1, datum);
            for(int u=0;u<length;++u)for(int lane=-1;lane<=1;++lane) {
                if (paved && PavedPierAt(scene,{x+ax*u,y+ay*u},ax,entry.second.level+4)) continue;
                const int xx=x+ax*u+ay*lane,yy=y+ay*u+ax*lane;const auto cell=cells.find({xx,yy});
                if (cell == cells.end() && (openFirst || openLast) && OutsideMap(scene, {xx,yy})) continue;
                if(cell==cells.end() || cell->second.ramp || cell->second.level!=entry.second.level
                    || cellKind(cell->second)==Kind::Cliff || cellKind(cell->second)==Kind::WaterCliff || cellKind(cell->second)==Kind::Ramp)
                    issue("wood_bridge_clearance",xx,yy,cell==cells.end()?-1:cell->second.tile,-1,entry.second.level,cell==cells.end()?-1:cell->second.level,-1);
                if (!lane && cell != cells.end() && cell->second.overlay == type) checkedHighRows.insert(cell->first);
            }
            const auto hasHead = [&](XY row,bool atLast,bool requirePaving) {
                const int hx = row.first+(atLast ? 1 : -2)*ax-2*ay;
                const int hy = row.second+(atLast ? 1 : -2)*ay-2*ax;
                const int slot = ax ? (atLast ? 3 : 1) : (atLast ? 6 : 4);
                if (requirePaving) {
                    const int offset = atLast ? 3 : -3;
                    const auto approach = cells.find({row.first+ax*offset,row.second+ay*offset});
                    if (approach == cells.end() || approach->second.level != datum+4) return false;
                    const auto road = scene.roadShapes.find(approach->second.tile);
                    if (road == scene.roadShapes.end() || !road->second.straightPavement) return false;
                }
                const auto first=std::lower_bound(out.pieces.begin(),out.pieces.end(),XY{hx,hy},
                    [](const Placement& p,XY at){return XY{p.x,p.y}<at;});
                for (auto tile=first;tile!=out.pieces.end() && tile->x==hx && tile->y==hy;++tile) {
                    const auto& p=*tile;
                    if (p.datum != datum || !p.complete) continue;
                    const auto& shape=shapes.at(p.tile);
                    if (shape.kind==Kind::HighBridge && shape.pavedBridge==paved
                        && MapGenWoodBridges::CanonicalSlot(shape.slot)==slot) return true;
                }
                return false;
            };
            const XY firstRow{x,y}, lastRow{x+ax*(length-1),y+ay*(length-1)};
            const auto hasDecorativePeer = [&](bool atLast) {
                using namespace MapGenWoodBridges;
                // Accept an internal end only when both intact stubs have
                // a matching paved bank and a wide, clear water gap. A
                // missing row or the native repairable damage art still
                // follows the regular bridge checks above.
                if (!paved || length < DecorativeStubMinimum || !hasHead(atLast ? firstRow : lastRow,!atLast,true)) return false;
                const XY inner = atLast ? lastRow : firstRow;
                const int sign = atLast ? 1 : -1;
                const auto row = [&](int station,int lane = 0) -> XY {
                    return {inner.first+ax*station*sign+ay*lane,inner.second+ay*station*sign+ax*lane};
                };
                const auto intact = [&](XY at) {
                    const auto found = cells.find(at);
                    return found != cells.end() && found->second.level == datum && found->second.overlay == type
                        && found->second.overlayData == frame;
                };
                for (int i = 0; i < length; ++i)
                    if (!intact(row(-i)) && !(piers && PavedPierAt(scene,row(-i),ax,datum+4))) return false;
                int gap = 0;
                while (gap <= DecorativeGapMaximum && !intact(row(gap+1))) {
                    for (int lane = -1; lane <= 1; ++lane) {
                        const auto c = cells.find(row(gap+1,lane));
                        if (c == cells.end() || c->second.level != datum || c->second.overlay >= 0
                            || c->second.ramp || !IsWetSurface(scene,c->second)) return false;
                    }
                    ++gap;
                }
                if (gap < DecorativeGapMinimum || gap > DecorativeGapMaximum) return false;
                int peer = 0;
                while (peer <= MaxOverlayCells && intact(row(gap+1+peer))) ++peer;
                return peer >= DecorativeStubMinimum && peer <= MaxOverlayCells && hasHead(row(gap+peer),atLast,true);
            };
            for (bool atLast : {false,true}) {
                if (atLast ? openLast && !openFirst : openFirst && !openLast) continue;
                const auto row = atLast ? lastRow : firstRow;
                if (hasHead(row,atLast,false) || hasDecorativePeer(atLast)) continue;
                const int hx = row.first+(atLast ? 1 : -2)*ax-2*ay;
                const int hy = row.second+(atLast ? 1 : -2)*ay-2*ax;
                const int slot = ax ? (atLast ? 3 : 1) : (atLast ? 6 : 4);
                issue("wood_bridge_head",hx,hy,-1,-1,slot,0,-1);
            }
        }
        // Frame checks above still include every water image. The remaining
        // image-specific passes only need the ordered non-water anchors.
        for (const auto id : nonWaterPieces) {
            const auto& p=out.pieces[id];
            const auto& shape=shapes.at(p.tile);
            if (shape.kind!=Kind::WaterBridge || !p.complete) continue;
            for (const auto& frame : shape.frames) if (NativeBridgeDeckFrame(shape, frame))
                checkView({p.x + frame.x, p.y + frame.y}, p.datum + frame.z);
            const bool acrossY=shape.slot==1;
            for(int end:{-1,4})for(int lane=0;lane<2;++lane) {
                const XY at{p.x+(acrossY?lane:end),p.y+(acrossY?end:lane)};
                const auto cell=cells.find(at);
                if(cell==cells.end() || cell->second.level!=p.datum || cell->second.ramp || !walkable(cell->second))
                    issue("water_bridge_landing",at.first,at.second,p.tile,
                        cell==cells.end()?-1:cell->second.tile,p.datum,cell==cells.end()?-1:cell->second.level,-1);
            }
        }
        for (const auto id : nonWaterPieces) {
            const auto& p=out.pieces[id];
            if (shapes.at(p.tile).kind!=Kind::HighBridge) continue;
            const auto& shape=shapes.at(p.tile);
            if (p.complete) for (const auto& frame : shape.frames) if (NativeBridgeDeckFrame(shape, frame))
                checkView({p.x + frame.x, p.y + frame.y}, p.datum + frame.z);
            if (shape.pavedBridge && MapGenBridgeTiles::PavedPier(shape.slot - 1)) {
                const int ax = shape.slot == 7, ay = 1-ax;
                const XY deck{p.x+2*ay, p.y+2*ax};
                const int overlay = ax ? MapGenBridgeTiles::PavedHighX : MapGenBridgeTiles::PavedHighY;
                for (int side : {-1, 1}) {
                    const auto next = cells.find({deck.first+side*ax, deck.second+side*ay});
                    if (next == cells.end() || next->second.overlay != overlay || next->second.level != p.datum)
                        issue("highway_bridge_pier_seam", deck.first, deck.second, p.tile, -1, overlay,
                            next == cells.end() ? -1 : next->second.overlay, -1);
                }
            }
            for(const auto& h:MapGenWoodBridges::Heads)if(h.slot==shape.slot) {
                const int x=p.x+(h.dx>0?2:h.dx<0?-1:2),y=p.y+(h.dy>0?2:h.dy<0?-1:2);
                const auto c=cells.find({x,y});
                const int wooden = h.dx ? MapGenWoodBridges::OverlayX : MapGenWoodBridges::OverlayY;
                const int expected = shape.pavedBridge ? MapGenBridgeTiles::ToPaved(wooden) : wooden;
                if(c==cells.end() || c->second.overlay!=expected)
                    issue("wood_bridge_deck",x,y,p.tile,-1,expected,c==cells.end()?-1:c->second.overlay,-1);
            }
        }
        // Low bridge end art extends to the next row, beyond the overlay's
        // own cells. All three landing lanes must meet the bridge level.
        for(const auto& entry:cells) {
            const auto& c=entry.second;const int overlay=c.overlay;
            if(c.overlayData!=1 || MapGenBridgeTiles::LowEnd(overlay) < 0)continue;
            const auto landing=MapGenRoads::LowBridgeLanding(entry.first.first,entry.first.second,c.level,overlay);
            for(int lane=-1;lane<=1;++lane) {
                const auto at = landing.ApronCell(lane);
                const auto found=cells.find(at);
                if(found==cells.end()) {
                    issue("low_bridge_landing",at.first,at.second,-1,-1,c.level,-1,-1);continue;
                }
                const auto& target=found->second;const auto kind=cellKind(target);
                if(target.level!=c.level || target.ramp || (kind!=Kind::Ground && kind!=Kind::Shore)
                    || !walkable(target) || IsCliffBackCovered(scene,at))
                    issue("low_bridge_landing",at.first,at.second,target.tile,-1,c.level,target.level,-1);
            }
        }
        // A cliff-free cardinal edge between flat cells four levels apart
        // is an exposed wall even when all surviving image ports match.
        // Ordinary hills are handled separately through their slope corners.
        std::map<XY,int> groundPlanes;
        std::vector<XY> groundGroup;
        std::vector<uint8_t> rejectedGround(cells.size());
        for (auto cell = cells.begin(); cell != cells.end(); ++cell) {
            const auto& entry = *cell;
            const auto& c = entry.second;
            if (c.ramp || c.level < 4 || rejectedGround[cell - cells.begin()]
                || cellKind(c) != Kind::Ground || groundPlanes.count(entry.first)) continue;
            // Every bounded grid component has a corner. Start only there,
            // rather than flooding ordinary plateau interiors on each audit.
            int boundary=0;
            for(int d=0;d<4;++d) {
                const auto n=cells.find({entry.first.first+dx[d],entry.first.second+dy[d]});
                boundary+=n!=cells.end() && cellKind(n->second)!=Kind::Ground;
            }
            if(boundary<2)continue;
            const int low = TraceEnclosedCliffGroundPlane(scene, entry.first, groundGroup, &rejectedGround);
            if (low >= 0) {
                for (const auto at : groundGroup) groundPlanes[at] = low;
            } else {
                for (const auto at : groundGroup) rejectedGround[cells.find(at) - cells.begin()] = 1;
            }
        }
        for(const auto& entry:groundPlanes)
            issue("cliff_ground_plane",entry.first.first,entry.first.second,cells.at(entry.first).tile,-1,entry.second,cells.at(entry.first).level,-1);
        for(const auto& entry:cells) {
            const auto& a=entry.second;if(a.ramp || !walkable(a))continue;
            const bool possibleWaterEdge = a.level >= 4 && a.overlay < 0;
            bool reportedWaterEdge = false;
            for (int d = 0; d < 4; ++d) {
                const bool dryEdge = d == 1 || d == 2; // Visit each land pair once.
                if (!dryEdge && (!possibleWaterEdge || reportedWaterEdge)) continue;
                const XY xy{entry.first.first+dx[d],entry.first.second+dy[d]};
                const auto n = cells.find(xy);
                if (n == cells.end() || std::abs(a.level-n->second.level) < 4) continue;
                const auto& b = n->second;
                if (dryEdge && UnpaintedFlatEdge(shapes,a,b))
                    issue("unpainted_height_edge",entry.first.first,entry.first.second,a.tile,b.tile,a.level,b.level,-1);
                // An upper cell connected to a sound water cliff elsewhere
                // can still have an unpainted wall along its own shore.
                if (possibleWaterEdge && !reportedWaterEdge && UnpaintedWaterCliffEdge(scene,entry.first,a,xy,b)) {
                    issue("unpainted_water_cliff_edge",entry.first.first,entry.first.second,a.tile,b.tile,a.level,b.level,-1);
                    reportedWaterEdge = true;
                }
            }
        }
        if (hasNewHardIssue()) return std::nullopt;
        const NativePortIndex nativePorts(shapes,cells,out.pieces);
        const auto& endpoints = nativePorts.endpoints;
        const auto& ports = nativePorts.ports;
        for (const auto n : nonWaterPieces) {
            const auto& p=out.pieces[n];const auto& s=shapes.at(p.tile);
            if(s.kind==Kind::Ramp) {
                const auto mate=RampMate(s.slot);
                if(mate.slot && !CompleteRampMate(out.pieces,p,s.slot,mate))
                    issue("ramp_assembly",p.x,p.y,p.tile,-1,mate.slot,0,static_cast<int>(n));
            }
            if(s.kind==Kind::Cliff && (s.slot==27 || s.slot==28 || s.slot==31 || s.slot==32)) {
                const int off=s.slot==27 || s.slot==31?1:0;const auto c=cells.find({p.x+off,p.y+off});
                if(c!=cells.end() && cellKind(c->second)==Kind::Ground && c->second.ramp==0 && c->second.level!=p.datum+(off?4:0))
                    issue("sparse_corner_plane",c->first.first,c->first.second,p.tile,c->second.tile,p.datum+(off?4:0),c->second.level,static_cast<int>(n));
                bool crowded=false;
                for(const auto& f:s.frames)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                    const XY at{p.x+f.x+xx,p.y+f.y+yy};const auto neighbor=cells.find(at);
                    if(neighbor==cells.end() || neighbor->second.level!=p.datum)continue;
                    const auto shape=shapes.find(neighbor->second.tile);
                    if(shape==shapes.end() || shape->second.kind!=Kind::Cliff)continue;
                    const auto* frame=FindFrame(shape->second,neighbor->second.sub);
                    if(frame && frame->z==0)crowded=true;
                }
                // Nearby low feet can be hidden by a shared back corner.
                // Exact frame ownership, the hole's plane and ports remain
                // hard constraints; proximity alone is a visual diagnostic.
                if(crowded)issue("sparse_corner_clearance",p.x,p.y,p.tile,-1,0,1,static_cast<int>(n),false);
            }
        }
        std::vector<std::vector<int>> graph(out.pieces.size());out.ports=static_cast<int>(endpoints.size());
        for(const auto& endpoint:endpoints) {
            const auto& e=endpoint.p;const int x=e.x+dx[e.dir],y=e.y+dy[e.dir];
            auto [matches,neighbor] = nativePorts.Match(endpoint,shapes,out.pieces,{x,y});
            const auto& piece=out.pieces[endpoint.owner];
            // A shoreline may disappear behind a back face at the lower
            // datum. This is a terminal, not a cliff-to-shore port match.
            if(!matches && e.domain==Domain::Shore && shapes.at(piece.tile).kind!=Kind::WaterBridge) {
                const auto own=owners.find({x,y});
                if(own>=0) {
                    const auto& back=out.pieces[own];const auto& art=shapes.at(back.tile);
                    const auto cell=cells.find({x,y});
                    if (cell != cells.end() && cell->second.level == back.datum + 4
                        && ShoreCanEndAtBack(art, back, e)) matches = 1;
                }
            }
            if(matches==1){++out.matchedPorts;if(neighbor>=0)graph[endpoint.owner].push_back(neighbor);}
            else if(matches>1)issue("ambiguous_port",e.x,e.y,piece.tile,-1,1,matches,endpoint.owner);
            else if(!cells.count({x,y}))++out.borderPorts;
            else issue(e.domain==Domain::Cliff?"cliff_port":e.domain==Domain::Shore?"shore_port":"waterfall_body",
                       e.x,e.y,piece.tile,cells.at({x,y}).tile,e.datum,cells.at({x,y}).level,endpoint.owner);
        }
        // An issue already found cannot be removed by the later checks.
        if (hasNewHardIssue() || (closeCliff && out.Count("cliff_port") >= prior->Count("cliff_port")))
            return std::nullopt;
        std::vector<bool> visited(out.pieces.size(),false);
        // The shared front filler C34 carries its visible material through
        // to the next face. Sharing that art does not replace a wet/dry
        // transition or provide an ordinary ramp terminal in the water.
        std::set<int> checkedFillers;
        for (const auto root : nonWaterPieces) {
            const auto& first=shapes.at(out.pieces[root].tile);
            if(first.kind!=Kind::Cliff || first.slot!=34 || checkedFillers.count(static_cast<int>(root)))continue;
            std::vector<int> group{static_cast<int>(root)};checkedFillers.insert(static_cast<int>(root));std::set<int> materials;
            for(size_t q=0;q<group.size();++q) {
                const auto& p=out.pieces[group[q]];if(!p.complete)continue;
                for(const auto& port:shapes.at(p.tile).ports) {
                    auto e=port;e.x+=p.x;e.y+=p.y;e.datum+=p.datum;
                    const auto found=ports.find({e.x+dx[e.dir],e.y+dy[e.dir],e.dir^2,e.side,e.datum,e.domain});
                    if(found==ports.end())continue;
                    for(int end=found->second.first;end>=0;end=endpoints[end].next) {
                        const auto& neighbor=endpoints[end];const auto& shape=shapes.at(out.pieces[neighbor.owner].tile);
                        if(shape.kind==Kind::Cliff && shape.slot==34) {
                            if(checkedFillers.insert(neighbor.owner).second)group.push_back(neighbor.owner);
                        } else {const int material=CliffMaterial(shape,neighbor.p);if(material)materials.insert(material);}
                    }
                }
            }
            if(materials.size()>1)for(int id:group) {
                const auto& p=out.pieces[id];issue("cliff_material",p.x,p.y,p.tile,-1,1,2,id);
            }
        }
        for (const auto root : nonWaterPieces) {
            if(visited[root] || shapes.at(out.pieces[root].tile).kind!=Kind::Cliff)continue;
            std::vector<int> group{static_cast<int>(root)};visited[root]=true;bool closed=true,upper=true;
            for(size_t j=0;j<group.size();++j) {
                const int id=group[j];const auto& s=shapes.at(out.pieces[id].tile);
                closed&=graph[id].size()==2 && out.pieces[id].complete;
                for(const auto& f:s.frames)upper&=f.z==4;
                for(int k:graph[id]) {
                    if(shapes.at(out.pieces[k].tile).kind!=Kind::Cliff){closed=false;continue;}
                    if(!visited[k]){visited[k]=true;group.push_back(k);}
                }
            }
            if(closed && upper)for(int id:group) {
                const auto& p=out.pieces[id];issue("filler_only_loop",p.x,p.y,p.tile,-1,0,4,id);
            }
            // A complete port loop can enclose a depression while its outer
            // high side is actually still on the low plane.  At a sparse
            // upper corner the two port normals identify that high side.
            // Three exposed low surface cells on both sides and diagonally
            // beyond the top frame prove the unsupported corner; an actual
            // upper plane, slope, cliff or missing cell is not such proof.
            if (closed && !upper) for (int id:group) {
                const auto& p=out.pieces[id];const auto& art=shapes.at(p.tile);
                if ((art.slot!=27 && art.slot!=28 && art.slot!=31 && art.slot!=32) || art.ports.size()!=2) continue;
                const auto normal=[](const Port& e) -> XY {
                    return e.dir%2 ? XY{0,e.side==1?-1:1} : XY{e.side==1?-1:1,0};
                };
                const auto a=normal(art.ports[0]),b=normal(art.ports[1]);
                if (a.first*b.first+a.second*b.second!=0) continue;
                const Frame* corner=nullptr;
                for (const auto& f:art.frames) if (f.z==4 && (!corner
                    || f.x*(a.first+b.first)+f.y*(a.second+b.second)
                       > corner->x*(a.first+b.first)+corner->y*(a.second+b.second))) corner=&f;
                if (!corner) continue;
                const XY at{p.x+corner->x,p.y+corner->y};
                bool exposed=true;
                for (const auto step:{a,b,XY{a.first+b.first,a.second+b.second}}) {
                    const XY next{at.first+step.first,at.second+step.second};const auto c=cells.find(next);
                    if(c==cells.end()) { exposed=false; break; }
                    const auto kind=cellKind(c->second);
                    if ((kind!=Kind::Ground && kind!=Kind::Shore) || c->second.ramp
                        || c->second.level!=p.datum || IsCliffBackCovered(scene,next)) { exposed=false; break; }
                }
                if (exposed) issue("cliff_ring_high_plane",at.first,at.second,p.tile,-1,p.datum+4,p.datum,id);
            }
        }
        // The visible feet of water cliffs belong to the lower water plane.
        // This also prevents a repair from substituting wet art on dry land.
        std::set<XY> waterFootErrors;
        for (const auto n : nonWaterPieces) {
            const auto& p=out.pieces[n];const auto& s=shapes.at(p.tile);
            if(p.complete && s.kind==Kind::Cliff && s.slot<=22) {
                bool wet=false;int lowSides=0;
                for(const auto& port:s.ports)if(port.domain==Domain::Cliff && port.side==1)lowSides|=1<<(port.dir%2?2:1);
                for(const auto& f:s.frames)if(f.z==0)for(int d=0;d<4;++d) {
                    if(!(lowSides&(1<<d)))continue;
                    const auto c=cells.find({p.x+f.x+dx[d],p.y+f.y+dy[d]});
                    if(c==cells.end() || c->second.level!=p.datum)continue;
                    const auto art=shapes.find(c->second.tile);if(art==shapes.end())continue;
                    const auto* frame=FindFrame(art->second,c->second.sub);
                    wet|=art->second.kind==Kind::Water || (art->second.kind==Kind::Shore && frame && (frame->terrain==9 || frame->terrain==10));
                }
                if(wet)issue("land_cliff_water_side",p.x,p.y,p.tile,-1,2,1,static_cast<int>(n));
            }
            if(!p.complete || s.kind!=Kind::WaterCliff || s.slot>22)continue;
            for(const auto& f:s.frames)if(f.z==0)for(int d=0;d<4;++d) {
                const XY at{p.x+f.x+dx[d],p.y+f.y+dy[d]};const auto c=cells.find(at);if(c==cells.end())continue;
                const auto kind=cellKind(c->second);
                const auto shore=shapes.find(c->second.tile);
                const auto* shoreFrame=kind==Kind::Shore?FindFrame(shore->second,c->second.sub):nullptr;
                const bool dryShore=shoreFrame && shoreFrame->terrain==14;
                if((kind==Kind::Ground || dryShore) && c->second.level==p.datum && waterFootErrors.insert(at).second)
                    issue("water_cliff_water_side",at.first,at.second,p.tile,c->second.tile,0,1,static_cast<int>(n));
                if((kind==Kind::Water || (shoreFrame && !dryShore)) && c->second.level!=p.datum && waterFootErrors.insert(at).second)
                    issue("water_cliff_water_plane",at.first,at.second,p.tile,c->second.tile,p.datum,c->second.level,static_cast<int>(n));
            }
        }
        // Ordinary land faces need a green ground strip before the fully
        // dry part of a shore. Shared upper back faces may still hide a
        // lower shoreline; the six WaterCliff transition images own their
        // native mixed shoreline footprint instead.
        std::set<XY> cliffShoreErrors;
        for (const auto n : nonWaterPieces) {
            const auto& p=out.pieces[n];const auto& s=shapes.at(p.tile);
            ForEachDryCliffApronCell(s, p, [&](XY at, int level) {
                const auto c=cells.find(at);
                if(c==cells.end() || c->second.level!=level || cellKind(c->second)!=Kind::Shore)return;
                const auto& shore=shapes.at(c->second.tile);const auto* frame=FindFrame(shore,c->second.sub);
                if(frame && frame->terrain==14 && cliffShoreErrors.insert(at).second)
                    issue("cliff_shore_clearance",at.first,at.second,p.tile,c->second.tile,1,0,static_cast<int>(n));
            });
        }
        // A fully dry TMP frame cannot share an edge with pure open water.
        // Ports alone do not describe sparse-image holes or the land behind
        // an ordinary corner; both sides must agree on the surface too.
        std::set<XY> drySideErrors;
        for (const auto n : nonWaterPieces) {
            const auto& p=out.pieces[n];const auto& s=shapes.at(p.tile);
            ForEachDryShoreNeighbor(s, p, [&](XY at, int level) {
                const auto c=cells.find(at);
                if(c!=cells.end() && c->second.level==level
                    && cellKind(c->second)==Kind::Water && drySideErrors.insert(at).second)
                    issue("shore_land_side",at.first,at.second,p.tile,c->second.tile,1,0,static_cast<int>(n));
            });
            if (!p.complete || s.kind != Kind::Shore || s.ports.size() != 2) continue;
            for (const auto& f : s.frames) {
                for (int dir = 0; dir < 4; ++dir) {
                    if (!ShoreWaterFaces(s, f, dir)) continue;
                    const XY at{p.x + f.x + dx[dir], p.y + f.y + dy[dir]};
                    const auto land = cells.find(at);
                    if (land == cells.end() || land->second.level != p.datum + f.z
                        || cellKind(land->second) != Kind::Ground || IsCliffBackCovered(scene, at)) continue;
                    issue("shore_water_side", p.x + f.x, p.y + f.y, p.tile, land->second.tile, 0, 1, static_cast<int>(n));
                    break;
                }
            }
        }
        // A bare sand diamond surrounded by water/wet shore frames is not an
        // island: a real island has shoreline art between its land and sea.
        // Require a complete wet neighbourhood and some ordinary open water;
        // do not infer a side from a mixed beach frame's coarse terrain byte.
        if (hasWater) for(auto item = cells.begin(); item != cells.end(); ++item) {
            const auto& entry = *item;
            const auto& c=entry.second;
            if (cellKind(c) == Kind::Water) {
                const auto pocket = UnbankedWaterPocket(scene, item, false);
                if (!pocket.empty())
                    issue("unbanked_water_pocket", entry.first.first, entry.first.second, c.tile,
                        -1, 0, static_cast<int>(pocket.size()), -1);
                continue;
            }
            if(!c.sand || c.ramp || cellKind(c)!=Kind::Ground)continue;
            bool wet=true,openWater=false;
            for(int d=0;d<4 && wet;++d) {
                const auto n=cells.find({entry.first.first+dx[d],entry.first.second+dy[d]});
                if(n==cells.end() || n->second.level!=c.level){wet=false;break;}
                const auto kind=cellKind(n->second);
                if(kind==Kind::Water){openWater=true;continue;}
                if(kind!=Kind::Shore){wet=false;break;}
                const auto* f=FindFrame(shapes.at(n->second.tile),n->second.sub);
                wet=f && (f->terrain==9 || f->terrain==10);
            }
            if(wet && openWater)issue("shore_sand_in_water",entry.first.first,entry.first.second,c.tile,-1,0,1,-1);
        }
        std::map<XY, int> rampShore;
        const auto shoreBeach = hasShore ? ShoreBeachCells(scene, &out.pieces, &rampShore) : std::map<XY,int>{};
        for (const auto& entry : rampShore)
            issue("ramp_shore_clearance", entry.first.first, entry.first.second, entry.second,
                cells.at(entry.first).tile, 1, 0, -1);
        for (const auto& beach : shoreBeach)
        {
            const auto& at = beach.first;
            const auto& land = cells.at(at);
            if (land.ramp)
                issue("beach_blocked",at.first,at.second,beach.second,land.tile,0,land.ramp,-1);
            else if (!land.sand && MapGenOre::OverlayKind(land.overlay) != MapGenOre::Kind::None)
                issue("beach_blocked",at.first,at.second,beach.second,land.tile,-1,land.overlay,-1);
            else if (!land.sand)
                issue("beach_missing",at.first,at.second,beach.second,land.tile,1,0,-1,false);
        }
        std::set<XY> waterPlanes;
        for (const auto id : nonWaterPieces) {
            const auto& p=out.pieces[id];const auto& s=shapes.at(p.tile);
            if(s.kind!=Kind::Waterfall)continue;
            const bool horizontal=s.family>=2,front=s.family==0 || s.family==2;
            const int depth=front?4:2;
            for(const auto& f:s.frames)for(int d=0;d<4;++d) {
                const XY at{p.x+f.x+dx[d],p.y+f.y+dy[d]};const auto c=cells.find(at);
                if(c==cells.end() || cellKind(c->second)!=Kind::Water)continue;
                const int normal=horizontal?at.second-p.y:at.first-p.x;
                if(normal>=0 && normal<depth)continue;
                const int expected=p.datum+((normal<0?front:!front)?4:0);
                if(c->second.level!=expected && waterPlanes.insert(at).second)
                    issue("waterfall_water_plane",at.first,at.second,p.tile,c->second.tile,expected,c->second.level,static_cast<int>(id));
            }
        }
        // Ordinary surfaces use the real TMP slope, including diagonal and
        // saddle patterns. A cliff wall is a discontinuity, not a shared edge.
        constexpr int ea[2][2]={{1,2},{3,2}},eb[2][2]={{0,3},{0,1}};
        for(const auto& entry:cells) {
            const auto& c=entry.second;const int slope=surfaceRamp(c);
            if(slope<0 || slope>=19)continue;
            if(c.ramp!=slope)issue("ordinary_slope_art",entry.first.first,entry.first.second,c.tile,-1,slope,c.ramp,-1);
            for(int k=0;k<4;++k)if(c.level<0 || c.level+MapGenHills::Corners[slope][k]>RandomMapGenerator::kMaxTerrainLevel) {
                issue("ordinary_slope_height",entry.first.first,entry.first.second,c.tile,-1,RandomMapGenerator::kMaxTerrainLevel,c.level+MapGenHills::Corners[slope][k],-1);break;
            }
            // Water and wet shore frames have no walkable SurfaceRamp. They
            // must still constrain a raised ordinary-ground edge; otherwise
            // a free hill vertex can overhang a lower sea behind valid cliffs.
            if(slope && cellKind(c)==Kind::Ground) {
                constexpr int wetEdge[4][2]={{0,1},{1,2},{3,2},{0,3}};
                for(int d=0;d<4;++d) {
                    const XY at{entry.first.first+dx[d],entry.first.second+dy[d]};
                    const auto other=cells.find(at);if(other==cells.end())continue;
                    const auto& n=other->second;const auto kind=cellKind(n);
                    const auto shore=shapes.find(n.tile);
                    const auto* f=kind==Kind::Shore?FindFrame(shore->second,n.sub):nullptr;
                    if(kind!=Kind::Water && !(f && f->terrain!=14))continue;
                    const int a=MapGenHills::Corners[slope][wetEdge[d][0]],b=MapGenHills::Corners[slope][wetEdge[d][1]];
                    if((a || b) && (c.level+a!=n.level || c.level+b!=n.level)) {
                        issue("ordinary_slope_water_edge",entry.first.first,entry.first.second,c.tile,n.tile,n.level,c.level+(std::max)(a,b),-1);break;
                    }
                }
            }
            for(int d=0;d<2;++d) {
                const XY at{entry.first.first+(d==0),entry.first.second+(d==1)};const auto other=cells.find(at);
                if(other==cells.end())continue;const auto& n=other->second;const int next=surfaceRamp(n);
                // A prefabricated cliff ramp owns its internal rock faces;
                // those are validated by complete TMP frames and assemblies.
                if(next<0 || next>=19
                    || (!slope && !next && (c.level==n.level || std::abs(c.level-n.level)>=4))
                    || (cellKind(c)==Kind::Ramp && cellKind(n)==Kind::Ramp))continue;
                bool matches=true;
                for(int k=0;k<2;++k)matches&=c.level+MapGenHills::Corners[slope][ea[d][k]]==n.level+MapGenHills::Corners[next][eb[d][k]];
                if(!matches)issue("ordinary_slope_edge",entry.first.first,entry.first.second,c.tile,n.tile,c.level,n.level,-1);
            }
        }
        // Reconstruct complete road images independently of generation ledgers.
        // Ordinary road relief may touch the rock face, but cannot rise above
        // the upper surface of an incident cliff. This also covers back caps
        // whose cells are excluded from the ordinary ground vertex graph.
        constexpr int roadEdge[4][2]={{0,1},{1,2},{3,2},{0,3}};
        for (const auto item : roadCells) {
            const auto& entry = *item;
            const auto& c=entry.second;
            const int slope=surfaceRamp(c);if(slope<0 || slope>=19)continue;
            for(int d=0;d<4;++d) {
                const XY at{entry.first.first+dx[d],entry.first.second+dy[d]};const auto owned=owners.find(at);
                if(owned<0)continue;const auto& p=out.pieces[owned];
                if(shapes.at(p.tile).kind!=Kind::Cliff)continue;
                const int top=p.datum+4;
                const int actual=(std::max)(c.level+MapGenHills::Corners[slope][roadEdge[d][0]],c.level+MapGenHills::Corners[slope][roadEdge[d][1]]);
                if(actual>top)issue("road_cliff_plane",entry.first.first,entry.first.second,c.tile,p.tile,top,actual,owned);
            }
        }
        // Reconstruct complete road images independently of generation ledgers.
        // A cap exposes one port; every other road port needs an exact mate.
        const auto bridgeLandings = hasBridgeLanding ? RoadBridgeLandings(scene) : std::vector<MapGenRoads::BridgeLanding>{};
        std::set<Anchor> roads;
        std::vector<Placement> highwayImages;
        using RoadKey=std::tuple<int,int,int,int,bool>;
        std::map<RoadKey,int> roadPorts;
        for (const auto item : roadCells) {
            const auto& entry = *item;
            const auto shape=scene.roadShapes.find(entry.second.tile);
            const auto& s=shape->second;const auto* frame=FindFrame(s,entry.second.sub);
            if(!frame){issue("road_subframe",entry.first.first,entry.first.second,s.tile,-1,0,entry.second.sub,-1);continue;}
            const int x=entry.first.first-frame->x,y=entry.first.second-frame->y,z=entry.second.level-frame->z;
            if(!roads.emplace(x,y,s.tile).second)continue;
            if (s.family >= 0) highwayImages.push_back({x,y,s.tile,z,true});
            for(const auto& f:s.frames) {
                const auto at=cells.find({x+f.x,y+f.y});
                // Native straight highway lanes may be clipped at the outer
                // diamond. Every lane that still has a cell must match.
                if (at == cells.end() && s.straightPavement) continue;
                if(at==cells.end() || at->second.tile!=s.tile || at->second.sub!=f.sub || at->second.level!=z+f.z)
                    issue("road_incomplete",x+f.x,y+f.y,s.tile,at==cells.end()?-1:at->second.tile,f.sub,at==cells.end()?-1:at->second.sub,-1);
            }
            for (const auto& p : s.ports) {
                if (p.highway) {
                    const auto lane = cells.find({x+p.x, y+p.y});
                    // An overwritten lane cannot supply a bridge approach or
                    // a mate merely because the other TMP frames still exist.
                    if (lane == cells.end() || lane->second.tile != s.tile) continue;
                }
                ++roadPorts[{x+p.x,y+p.y,p.dir,z+p.datum,p.highway}];
            }
        }
        for(const auto& entry:roadPorts) {
            const int x=std::get<0>(entry.first),y=std::get<1>(entry.first),d=std::get<2>(entry.first),z=std::get<3>(entry.first);
            const XY outside{x+MapGenRoads::DX[d],y+MapGenRoads::DY[d]};
            if(entry.second==1 && cells.count({x,y}) && !cells.count(outside))continue;
            const bool highway=std::get<4>(entry.first);
            const auto mate=roadPorts.find({outside.first,outside.second,(d+4)%8,z,highway});
            bool bridge=false;
            for(const auto& bank:bridgeLandings) if (bank.paved == highway)
                bridge |= highway ? bank.Contains(x,y,z) && d == (bank.dir+4)%8 : bank.Matches(x,y,d,z);
            if(entry.second==1 && bridge)continue;
            if(entry.second!=1 || mate==roadPorts.end() || mate->second!=1)
                issue("road_port",x,y,-1,-1,1,mate==roadPorts.end()?0:mate->second,-1);
        }
        for (const auto& bank : bridgeLandings) if (bank.paved) {
            const int direction = (bank.dir+4)%8;
            for (int lane=-1; lane<=1; ++lane) {
                const int x=bank.x+std::abs(MapGenRoads::DY[bank.dir])*lane;
                const int y=bank.y+std::abs(MapGenRoads::DX[bank.dir])*lane;
                const auto port=roadPorts.find({x,y,direction,bank.z,true});
                if (!bank.direct || port==roadPorts.end() || port->second!=1)
                    issue("highway_bridge_approach",x,y,-1,-1,1,0,-1);
            }
        }
        if (!highwayImages.empty() && !out.Count("road_incomplete") && !out.Count("road_port")
            && !out.Count("highway_bridge_approach")) {
            AuditHighwayGrades(scene, highwayImages, out);
            AuditHighwayBends(scene, highwayImages, out);
        }
        if (hasShore) for (const auto item : roadCells) {
            const auto& e = *item;
            const auto road = scene.roadShapes.find(e.second.tile);
            bool apron=false;for(const auto& bank:bridgeLandings)apron|=bank.Contains(e.first.first,e.first.second,e.second.level);
            if(apron)continue;
            bool reserved=false;
            for(int yy=-1;yy<=1 && !reserved;++yy)for(int xx=-1;xx<=1;++xx) {
                const auto n=cells.find({e.first.first+xx,e.first.second+yy});
                if(n!=cells.end() && cellKind(n->second)==Kind::Shore
                    && RoadNeedsShoreSetback(e.second.level, n->second.level, road->second.family >= 0)) {
                    reserved=true;break;
                }
            }
            if(reserved)issue("road_shore_reservation",e.first.first,e.first.second,e.second.tile,-1,0,1,-1);
        }
        for(const auto& group:scene.foundations) {
            int level=-1;
            for(const auto& at:group) {
                const auto cell=cells.find(at);if(cell==cells.end())continue;const auto& c=cell->second;
                if(level<0)level=c.level;
                // A repair hut can use the flat, wheel-passable shore apron.
                if (shoreBeach.count(at) && std::find(scene.bridgeRepairHuts.begin(), scene.bridgeRepairHuts.end(), at)
                    == scene.bridgeRepairHuts.end())
                    issue("building_shore_apron",at.first,at.second,c.tile,-1,0,1,-1);
                if (const int slope = BuildingSlope(scene, shapes, c))
                    issue("building_surface",at.first,at.second,c.tile,-1,0,slope,-1);
                if(c.level!=level)issue("building_height",at.first,at.second,c.tile,-1,level,c.level,-1);
            }
        }
        if (hasShore) for(const auto& group:UnsupportedShoreIslands(scene,out))for(const auto& p:group)
            issue("shore_island_on_land",p.x,p.y,p.tile,-1,1,0,-1);
        if (hasWetCliff) for (const auto& pocket : FindUnseamedCliffPockets(scene, out)) {
            const auto at = pocket.at;
            const int wetCells = (std::max)(1, static_cast<int>(pocket.water.size()));
            issue("unseamed_water_cliff_pocket", at.first, at.second, cells.at(at).tile, -1, 0, wetCells, -1);
        }
        if (hasWater || hasWetCliff || hasShore) for(const auto& residue:UnsupportedWaterGround(scene))for(const auto at:residue.cells)
            issue("water_ground_residue",at.first,at.second,cells.at(at).tile,-1,residue.waterLevel,cells.at(at).level,-1);
        if (hasShore) for(const auto& artifact:MisplacedShoreComponents(scene,out))for(const auto& p:artifact.pieces)
            issue(artifact.water?"shore_lake_in_sea":"shore_inland_back_chain",p.x,p.y,p.tile,-1,0,1,-1);
        return out;
    }

    Audit Check(const Snapshot& scene)
    {
        return *CheckScene(scene, nullptr, false);
    }

    std::set<std::tuple<int,int,int>> UnmatchedCliffPorts(const Snapshot& scene)
    {
        // The contour solver only needs the open cliff ends to choose its
        // next local repair. Reconstruct every native owner that can meet
        // an end, using the full audit's matching and border rules.
        const auto images = CheckScene(scene,nullptr,false,CheckScope::CliffPortImages);
        const AuditShapeLookup shapes(scene.shapes);
        const NativePortIndex index(shapes,scene.cells,images->pieces,true);
        std::set<std::tuple<int,int,int>> missing;
        for (const auto& endpoint : index.endpoints) {
            const auto& port = endpoint.p;
            const XY across{port.x + dx[port.dir],port.y + dy[port.dir]};
            if (scene.cells.count(across) && !index.Match(endpoint,shapes,images->pieces,across).first)
                missing.emplace(port.x,port.y,port.datum);
        }
        return missing;
    }

    std::vector<CliffStyleRun> CliffStyleRuns(const Snapshot& scene)
    {
        // Styles depend on complete cliff images and their mutual ports.
        // A candidate that improves those runs still needs the full audit.
        return CliffStyleRuns(scene, *CheckScene(scene, nullptr, false, CheckScope::CliffImages));
    }

    bool HasHardTerrainIssues(const Snapshot& scene)
    {
        const Audit clean;
        const auto proof = CheckScene(scene, &clean, false);
        return !proof || proof->HardErrors() > 0;
    }

    std::vector<ShoreArtifact> MisplacedShoreComponents(const Snapshot& scene)
    {
        // The topology check needs complete shore pieces and the cliffs that
        // can cap them. Reuse the full audit's image reconstruction for those.
        return MisplacedShoreComponents(scene,*CheckScene(scene,nullptr,false,CheckScope::CoastImages));
    }

    bool PreservesCliffDraft(const Snapshot& before, const Snapshot& after, const Audit& prior, bool closeCliff)
    {
        const auto next = CheckScene(after, &prior, closeCliff);
        return next && PreservesHardConstraints(before, after, prior, *next)
            && (!closeCliff || next->Count("cliff_port") < prior.Count("cliff_port"));
    }

    int FillShoreLandSides(Snapshot& scene,const Audit* known)
    {
        const auto computed=known?Audit{}:Check(scene);const auto& audit=known?*known:computed;std::set<XY> targets;
        for(const auto& issue:audit.issues)if(issue.hard && issue.code=="shore_land_side")targets.emplace(issue.x,issue.y);
        if(targets.empty())return 0;
        const int fillTile = WaterFillTile(scene);
        if(fillTile < 0)return 0;
        std::set<Anchor> handled;int changes=0;
        for(const auto& at:targets) {
            const auto found=scene.cells.find(at);if(found==scene.cells.end())continue;
            const auto source=found->second;const auto shape=scene.shapes.find(source.tile);
            if(shape==scene.shapes.end() || shape->second.kind!=Kind::Water)continue;
            const auto& water=shape->second;
            if(water.slot==7 || water.slot==8 || water.slot==14)continue;
            const auto* frame=FindFrame(water,source.sub);if(!frame)continue;
            const int ax=at.first-frame->x,ay=at.second-frame->y,datum=source.level-frame->z;
            if(!handled.emplace(ax,ay,source.tile).second)continue;
            bool valid=true;
            for(const auto& f:water.frames) {
                const auto c=scene.cells.find({ax+f.x,ay+f.y});if(c==scene.cells.end())continue;
                const auto& v=c->second;
                if(v.locked || v.tile!=source.tile || v.sub!=f.sub || v.level!=datum+f.z)valid=false;
            }
            if(!valid)continue;
            // Split an intersected 2x2 water image in full, preserving every
            // unaffected wet cell as a complete ordinary single-cell image.
            for(const auto& f:water.frames) {
                const XY xy{ax+f.x,ay+f.y};const auto c=scene.cells.find(xy);if(c==scene.cells.end())continue;
                auto& v=c->second;const bool land=targets.count(xy)!=0;
                v.tile=land?scene.beachTile:fillTile;v.sub=0;v.ramp=0;v.sand=land;++changes;
            }
        }
        return changes;
    }

    int ClearShoreWaterSides(Snapshot& scene,const Audit* known)
    {
        const auto computed=known?Audit{}:Check(scene);const auto& audit=known?*known:computed;
        const int fillTile = WaterFillTile(scene);
        if(fillTile < 0)return 0;
        int changed=0;
        for(const auto& issue:audit.issues)if(issue.hard && issue.code=="shore_sand_in_water") {
            const auto found=scene.cells.find({issue.x,issue.y});if(found==scene.cells.end())continue;
            auto& c=found->second;if(c.locked || !c.sand || c.ramp || CellKind(scene,c)!=Kind::Ground)continue;
            c.tile=fillTile;c.sub=0;c.ramp=0;c.sand=false;++changed;
        }
        return changed;
    }

    static bool StageReplacementImpl(const Snapshot& scene,const std::vector<Placement>& removed,
                          const std::vector<Placement>& added,Snapshot& staged,bool repairHeights)
    {
        std::set<XY> reusable,occupied,waterReset;
        std::set<Anchor> waterImages;
        for(const auto& p:removed) {
            const auto shape=scene.shapes.find(p.tile);if(shape==scene.shapes.end())return false;
            const bool fragment=repairHeights && shape->second.kind==Kind::Shore && !p.complete;
            if(!p.complete && !fragment)return false;
            for(const auto& f:shape->second.frames) {
                const XY at{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(at);if(c==scene.cells.end())continue;
                if(fragment && (c->second.tile!=p.tile || c->second.sub!=f.sub))continue;
                if(c->second.locked || c->second.tile!=p.tile || c->second.sub!=f.sub || c->second.level!=p.datum+f.z || c->second.ramp!=f.ramp)return false;
                reusable.insert(at);
            }
        }
        for(const auto& p:added) {
            const auto shape=scene.shapes.find(p.tile);if(shape==scene.shapes.end() || shape->second.frames.empty())return false;
            bool inside=false;
            for(const auto& f:shape->second.frames) {
                const XY at{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(at);
                if(c==scene.cells.end())continue; // TMP art is clipped by the actual map diamond.
                inside=true;
                if(c->second.locked || p.datum+f.z<0 || p.datum+f.z>12 || !occupied.insert(at).second)return false;
                const bool wet=(((shape->second.kind==Kind::Shore || shape->second.kind==Kind::WaterCliff) && c->second.level==p.datum)
                    || ((shape->second.kind==Kind::HighBridge || shape->second.kind==Kind::WaterBridge) && c->second.level==p.datum)) && OrdinaryWater(scene,c->second);
                const bool deck=shape->second.kind==Kind::HighBridge && f.terrain==11 && c->second.level==p.datum;
                if(!reusable.count(at) && ((CellKind(scene,c->second)!=Kind::Ground && !wet) || c->second.ramp
                    || (repairHeights?std::abs(c->second.level-p.datum-f.z)>4:(!deck && c->second.level!=p.datum+f.z))))return false;
                if(wet) {
                    const auto& water=scene.shapes.at(c->second.tile);const auto* own=FindFrame(water,c->second.sub);if(!own)return false;
                    const int ax=at.first-own->x,ay=at.second-own->y,datum=c->second.level-own->z;
                    if(waterImages.emplace(ax,ay,c->second.tile).second)for(const auto& part:water.frames) {
                        const XY xy{ax+part.x,ay+part.y};const auto other=scene.cells.find(xy);if(other==scene.cells.end())continue;
                        const auto& cell=other->second;
                        if(cell.locked || cell.tile!=c->second.tile || cell.sub!=part.sub || cell.level!=datum+part.z || cell.ramp!=part.ramp)return false;
                        waterReset.insert(xy);
                    }
                }
            }
            if(!inside)return false;
        }
        const int fillTile = WaterFillTile(scene);
        if(!waterReset.empty() && fillTile < 0)return false;
        staged=scene;
        for(const auto& xy:waterReset) {
            auto& c=staged.cells.at(xy);
            c.tile=fillTile;c.sub=0;c.ramp=0;c.sand=false;
        }
        for(const auto& at:reusable){auto& c=staged.cells[at];c.tile=0;c.sub=0;c.ramp=0;c.sand=false;}
        for(const auto& p:removed)if(scene.shapes.at(p.tile).kind==Kind::Shore)for(const auto& f:scene.shapes.at(p.tile).frames) {
            const XY xy{p.x+f.x,p.y+f.y};const auto found=staged.cells.find(xy);if(found==staged.cells.end())continue;
            const auto& original=scene.cells.at(xy);if(original.tile!=p.tile || original.sub!=f.sub)continue;
            auto& c=found->second;const bool wet=f.terrain==9 || f.terrain==10;
            if(wet && fillTile < 0)return false;
            c.tile=wet?fillTile:scene.beachTile;c.sub=0;c.ramp=0;c.sand=!wet;
        }
        for(const auto& p:added)for(const auto& f:scene.shapes.at(p.tile).frames) {
            const auto at=staged.cells.find({p.x+f.x,p.y+f.y});if(at==staged.cells.end())continue;
            auto& c=at->second;c.tile=p.tile;c.sub=f.sub;c.level=p.datum+f.z;c.ramp=f.ramp;c.sand=false;
        }
        return true;
    }

    bool StageReplacement(const Snapshot& scene,const std::vector<Placement>& removed,
                          const std::vector<Placement>& added,Snapshot& staged)
    {
        return StageReplacementImpl(scene,removed,added,staged,false);
    }
    bool CloseDryCliffSeam(Snapshot& scene, Audit& audit, int datum, bool allowMapExit)
    {
        std::vector<MicroCliffEnd> ends;
        for (const auto& issue : audit.issues) {
            if (!issue.hard || issue.code != "cliff_port" || issue.piece < 0) continue;
            const auto& piece = audit.pieces[issue.piece];
            if (!piece.complete || piece.datum != datum) continue;
            for (const auto& port : scene.shapes.at(piece.tile).ports)
                if (port.domain == Domain::Cliff && piece.x+port.x == issue.x && piece.y+port.y == issue.y)
                    ends.push_back({issue.x,issue.y,port.dir,port.side});
        }
        if (ends.empty()) return false;
        std::vector<MicroCliffEnd> exits;
        if (allowMapExit) {
            std::set<decltype(DryCliffPortKey({}))> offered;
            for (const auto& issue : audit.issues) if (issue.hard && issue.code == "unpainted_height_edge") {
                for (int sy = -1; sy <= 1; ++sy) for (int sx = -1; sx <= 1; ++sx) {
                    const XY crest{issue.x+sx,issue.y+sy};
                    const auto cell = scene.cells.find(crest);
                    if (cell == scene.cells.end() || cell->second.level != datum+4 || cell->second.locked
                        || CellKind(scene,cell->second) != Kind::Ground) continue;
                    for (int dir = 0; dir < 4; ++dir) {
                        const XY outside{crest.first+dx[dir],crest.second+dy[dir]};
                        if (!OutsideMap(scene,outside)) continue;
                        for (int side : {1,2}) {
                            const int low = side == 1 ? 1 : -1;
                            const XY toe{crest.first+(dir%2 ? 0 : low),crest.second+(dir%2 ? low : 0)};
                            const auto base = scene.cells.find(toe);
                            if (base == scene.cells.end() || base->second.level != datum || CellKind(scene,base->second) != Kind::Ground) continue;
                            const MicroCliffEnd exit{outside.first,outside.second,dir^2,side};
                            if (offered.insert(DryCliffPortKey(exit)).second) exits.push_back(exit);
                        }
                    }
                }
            }
        }
        if (ends.size() < 2 && exits.empty()) return false;

        std::vector<int> palette;
        std::set<std::vector<int>> geometry;
        for (const auto& entry : scene.shapes) {
            const auto& shape = entry.second;
            if (shape.kind != Kind::Cliff || shape.ports.size() != 2 || shape.slot < 1 || shape.slot > 40) continue;
            std::vector<int> signature;
            for (const auto& port : shape.ports) signature.insert(signature.end(),{port.x,port.y,port.dir,port.side});
            for (const auto& frame : shape.frames) signature.insert(signature.end(),{frame.x,frame.y,frame.z});
            if (geometry.insert(signature).second) palette.push_back(entry.first);
        }
        const auto join = [&](MicroCliffEnd a, MicroCliffEnd b, bool mapExit) {
            const int distance = std::abs(a.x-b.x)+std::abs(a.y-b.y);
            if (distance > (mapExit ? 18 : 8)) return false;
            const int left = (std::min)(a.x,b.x)-3, right = (std::max)(a.x,b.x)+3;
            const int top = (std::min)(a.y,b.y)-3, bottom = (std::max)(a.y,b.y)+3;
            const auto fits = [&](int tile, int x, int y) {
                bool visible = false;
                for (const auto& frame : scene.shapes.at(tile).frames) {
                    const XY at{x+frame.x,y+frame.y};
                    if (at.first < left || at.first > right || at.second < top || at.second > bottom) return false;
                    const auto cell = scene.cells.find(at);
                    if (cell == scene.cells.end()) {
                        if (mapExit && OutsideMap(scene,at)) continue;
                        return false;
                    }
                    if (cell->second.locked || cell->second.ramp || cell->second.overlay >= 0
                        || scene.shapes.count(cell->second.tile) || scene.roadShapes.count(cell->second.tile)
                        || std::abs(cell->second.level-datum-frame.z) > 4) return false;
                    visible = true;
                }
                return visible;
            };
            int budget = 512;
            const MicroCliffEnd start{a.x+dx[a.dir],a.y+dy[a.dir],a.dir^2,a.side};
            return FindDryCliffPath(start,b,palette,mapExit ? 14 : 8,budget,
                [&](int tile) { return MicroCliffLinks(scene.shapes.at(tile).slot); },
                [&](int tile) -> const std::vector<Frame>& { return scene.shapes.at(tile).frames; }, fits,
                [&](const std::vector<DryCliffStep>& steps) {
                    std::vector<Placement> path;
                    auto floor = scene;
                    for (const auto& step : steps) {
                        path.push_back({step.x,step.y,step.slot,datum,true});
                        for (const auto& frame : scene.shapes.at(step.slot).frames) {
                            const auto cell = floor.cells.find({step.x+frame.x,step.y+frame.y});
                            if (cell != floor.cells.end()) cell->second.level = datum+frame.z;
                        }
                    }
                    Snapshot joined;
                    if (!StageReplacement(floor,{},path,joined)) return false;
                    auto proof = Check(joined);
                    if (proof.HardErrors() >= audit.HardErrors() || !PreservesHardConstraints(scene,joined,audit,proof)) return false;
                    scene = std::move(joined);
                    audit = std::move(proof);
                    return true;
                });
        };
        // Fixed native ends come first. The border is also a real exit if
        // the ending crest has a dry foot on the correct lower plane.
        for (size_t i = 0; i < ends.size(); ++i) {
            for (size_t j = i+1; j < ends.size(); ++j) if (join(ends[i],ends[j],false)) return true;
            for (const auto exit : exits) if (join(ends[i],exit,true)) return true;
        }
        return false;
    }

    bool ClosesChangedImages(const Snapshot& before,const Snapshot& after,const Audit& audit)
    {
        // Only an image with a hard issue can invalidate this proof.
        for (const auto& issue : audit.issues) {
            if (!issue.hard || issue.piece < 0 || static_cast<size_t>(issue.piece) >= audit.pieces.size()) continue;
            const auto& p = audit.pieces[issue.piece];
            const auto& shape = after.shapes.at(p.tile);
            for(const auto& f:shape.frames) {
                const XY xy{p.x+f.x,p.y+f.y};const auto a=before.cells.find(xy),b=after.cells.find(xy);
                if(a==before.cells.end() || b==after.cells.end())continue;
                if (a->second.tile != b->second.tile || a->second.sub != b->second.sub
                    || a->second.level != b->second.level || a->second.ramp != b->second.ramp) return false;
            }
        }
        return true;
    }

    bool PreservesHardConstraints(const Snapshot& before,const Snapshot& after,const Audit& prior,const Audit& next)
    {
        for(const auto& entry:before.cells)if(entry.second.locked) {
            const auto found=after.cells.find(entry.first);if(found==after.cells.end())return false;
            const auto& a=entry.second;const auto& b=found->second;
            if(!b.locked || std::tie(a.tile,a.sub,a.level,a.ramp)!=std::tie(b.tile,b.sub,b.level,b.ramp))return false;
        }
        if(!ClosesChangedImages(before,after,next))return false;
        std::map<std::string,int> counts;std::set<std::tuple<std::string,int,int>> existing;
        for(const auto& i:prior.issues)if(i.hard){++counts[i.code];existing.emplace(i.code,i.x,i.y);}
        for(const auto& i:next.issues)if(i.hard && (--counts[i.code]<0 || !existing.count({i.code,i.x,i.y})))return false;
        return true;
    }

    bool ValidateSelectionTerrain(const Snapshot& before, const Snapshot& after, Issue& failure)
    {
        failure = {};
        constexpr XY neighbors[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
        for (const auto& entry : after.cells)
        {
            const auto& at = entry.first;
            const auto& cell = entry.second;
            const auto original = before.cells.find(at);
            if (original == before.cells.end() || original->second.locked || cell.ramp
                || after.shapes.count(cell.tile) || cell.level == original->second.level)
                continue;

            // Large flat steps can sit below native cliffs. A clipped edit
            // must still supply that cover where it creates a new step.
            for (const auto& direction : neighbors)
            {
                const XY next{at.first + direction.first, at.second + direction.second};
                const auto neighbor = after.cells.find(next);
                if (neighbor == after.cells.end() || !neighbor->second.locked)
                    continue;
                const auto& edge = neighbor->second;
                if (!edge.ramp && !after.shapes.count(edge.tile) && std::abs(cell.level - edge.level) >= 4
                    && !IsCliffBackCovered(after, at) && !IsCliffBackCovered(after, next))
                {
                    failure = {"selection_height_step", at.first, at.second, cell.tile, edge.tile,
                               edge.level, cell.level};
                    return false;
                }
            }
        }

        const auto prior = Check(before);
        const auto result = Check(after);
        if (PreservesHardConstraints(before, after, prior, result))
            return true;

        const auto diagnostic = std::find_if(result.issues.begin(), result.issues.end(),
            [&](const Issue& issue) {
                return issue.hard && std::none_of(prior.issues.begin(), prior.issues.end(),
                    [&](const Issue& old) {
                        return old.hard && std::tie(old.code, old.x, old.y)
                            == std::tie(issue.code, issue.x, issue.y);
                    });
            });
        if (diagnostic != result.issues.end())
            failure = *diagnostic;
        return false;
    }

    bool OnlyAddsLand(const Snapshot& before,const Snapshot& after)
    {
        const auto retained=[&](XY at,const Cell& a,const Cell* b) {
            if(!Walkable(before,a) || IsCliffBackCovered(before,at))return true;
            return b && a.level==b->level && a.ramp==b->ramp
                && Walkable(after,*b) && !IsCliffBackCovered(after,at);
        };
        // TMP catalogues are immutable during ordinary placement transactions.
        // Compare their movement-relevant fields as well as shared ground
        // metadata before restricting the check to changed cells' influences.
        bool sameMetadata=before.surfaceRamps==after.surfaceRamps && before.surfaceTerrains==after.surfaceTerrains
            && before.shapes.size()==after.shapes.size();
        if (sameMetadata && !before.shapes.SharesStorageWith(after.shapes)) {
            auto other=after.shapes.begin();
            for(const auto& shape:before.shapes) {
                if(shape.first!=other->first || shape.second.kind!=other->second.kind
                    || shape.second.frames.size()!=other->second.frames.size()){sameMetadata=false;break;}
                for(size_t i=0;i<shape.second.frames.size();++i) {
                    const auto& a=shape.second.frames[i];const auto& b=other->second.frames[i];
                    if(a.sub!=b.sub || a.ramp!=b.ramp || a.terrain!=b.terrain){sameMetadata=false;break;}
                }
                if(!sameMetadata)break;++other;
            }
        }
        if(!sameMetadata) {
            auto next=after.cells.begin();
            for(const auto& entry:before.cells) {
                while(next!=after.cells.end() && next->first<entry.first)++next;
                if(!retained(entry.first,entry.second,next!=after.cells.end() && next->first==entry.first?&next->second:nullptr))return false;
            }
            return true;
        }
        std::vector<XY> affected;
        const auto include=[&](XY at) {
            affected.push_back(at);
            // A rock's shadow reaches only these two diagonal clear cells.
            affected.emplace_back(at.first-1,at.second-1);affected.emplace_back(at.first-2,at.second-2);
            // A bridge overlay changes coverage exemptions in its three lanes.
            affected.emplace_back(at.first-1,at.second);affected.emplace_back(at.first+1,at.second);
            affected.emplace_back(at.first,at.second-1);affected.emplace_back(at.first,at.second+1);
        };
        auto old=before.cells.begin(),next=after.cells.begin();
        while(old!=before.cells.end() || next!=after.cells.end()) {
            if(next==after.cells.end() || (old!=before.cells.end() && old->first<next->first)) {
                if(!retained(old->first,old->second,nullptr))return false;
                include(old->first);++old;
            } else if(old==before.cells.end() || next->first<old->first) {
                include(next->first);++next;
            } else {
                const auto& a=old->second;const auto& b=next->second;
                if(a.tile!=b.tile || a.sub!=b.sub || a.level!=b.level || a.ramp!=b.ramp || a.overlay!=b.overlay) {
                    if(!retained(old->first,a,&b))return false;
                    include(old->first);
                }
                ++old;++next;
            }
        }
        std::sort(affected.begin(),affected.end());affected.erase(std::unique(affected.begin(),affected.end()),affected.end());
        for(const auto at:affected) {
            const auto a=before.cells.find(at);if(a==before.cells.end())continue;
            const auto b=after.cells.find(at);
            if(!retained(at,a->second,b==after.cells.end()?nullptr:&b->second))return false;
        }
        return true;
    }


    namespace
    {
        const Cell* LandRouteCell(const Snapshot& scene, const TerrainCells::Entry& entry,
            const std::set<XY>& occupied, bool beneathBridgeGap = false)
        {
            const auto& [at,cell] = entry;
            if (!InsideLocalSize(scene, at, cell) || occupied.count(at) || !Walkable(scene,cell)
                || (!beneathBridgeGap && IsCliffBackCovered(scene, at))) return nullptr;
            if (CellKind(scene, cell) != Kind::Ground || !scene.surfaceTerrains)
                return &cell;
            constexpr int missing = (std::numeric_limits<int>::min)();
            const int terrain = scene.surfaceTerrains->Read(cell.tile,cell.sub,missing);
            if (terrain == missing) return &cell;
            const int land = RandomMapGenerator::LandTypeFromTerrainType(terrain);
            return land == 0 || land == 1 || land == 7 ? &cell : nullptr;
        }

        const Cell* LandRouteCell(const Snapshot& scene, XY at, const std::set<XY>& occupied, bool beneathBridgeGap = false)
        {
            const auto found = scene.cells.find(at);
            return found == scene.cells.end() ? nullptr : LandRouteCell(scene,*found,occupied,beneathBridgeGap);
        }

        bool LandEdgesMeet(const Cell& a, const Cell& b, int dir)
        {
            constexpr int edge[4][2] = {{0, 1}, {1, 2}, {3, 2}, {0, 3}};
            const auto& za = MapGenHills::Corners[a.ramp];
            const auto& zb = MapGenHills::Corners[b.ramp];
            return a.level + za[edge[dir][0]] == b.level + zb[edge[dir ^ 2][0]]
                && a.level + za[edge[dir][1]] == b.level + zb[edge[dir ^ 2][1]];
        }

        std::set<XY> ReachableLand(const Snapshot& scene, const LandAccessWindow* window = nullptr)
        {
            const auto passable = [&](XY at, const Cell& cell) {
                return InsideLocalSize(scene, at, cell) && Walkable(scene, cell) && !IsCliffBackCovered(scene, at);
            };
            std::set<XY> seen;
            std::vector<XY> queue;
            auto entry = window ? scene.cells.lower_bound({window->left, window->top}) : scene.cells.begin();
            for (; entry != scene.cells.end(); ++entry) {
                const auto& at = entry->first;
                const auto& cell = entry->second;
                if (window && at.first > window->right) break;
                if (window && !window->Contains(at)) continue;
                if ((cell.level == scene.baseLevel && !cell.ramp) || (window && window->Edge(at))) {
                    if (passable(at, cell) && seen.insert(at).second) queue.push_back(at);
                }
            }
            for (size_t i = 0; i < queue.size(); ++i) {
                const XY at = queue[i];
                const auto& cell = scene.cells.at(at);
                for (int d = 0; d < 4; ++d) {
                    const XY next{at.first + dx[d], at.second + dy[d]};
                    if ((window && !window->Contains(next)) || seen.count(next)) continue;
                    const auto neighbor = scene.cells.find(next);
                    if (neighbor == scene.cells.end() || !passable(next, neighbor->second)
                        || !LandEdgesMeet(cell, neighbor->second, d)) continue;
                    seen.insert(next);
                    queue.push_back(next);
                }
            }
            return seen;
        }

        bool ProtectedUpperGround(const Snapshot& scene, const Cell& cell)
        {
            // A directed waterfall-side repair may reclassify its own plane.
            return cell.level > scene.baseLevel && !cell.ramp && !cell.waterfallPlane
                && CellKind(scene, cell) == Kind::Ground;
        }

        bool SameLandSurface(const Cell& a, const Cell& b)
        {
            return std::tie(a.tile, a.sub, a.level, a.ramp) == std::tie(b.tile, b.sub, b.level, b.ramp);
        }

        struct LandAccessArt {
            bool pass, flatClear, rock;
        };

        LandAccessArt DescribeLandAccessArt(const Snapshot& scene, const Cell& cell)
        {
            const auto art = scene.shapes.find(cell.tile);
            if (art == scene.shapes.end()) {
                const int terrain = scene.surfaceTerrains ? scene.surfaceTerrains->Read(cell.tile,cell.sub) : 0;
                const int ramp = scene.surfaceRamps ? scene.surfaceRamps->Read(cell.tile,cell.sub,0) : 0;
                return {true, !ramp && MapGenHills::CanBeCoveredByCliff(terrain), terrain == 7 || terrain == 8 || terrain == 15};
            }
            const auto& shape = art->second;
            const auto* frame = FindFrame(shape,cell.sub);
            const int terrain = frame ? frame->terrain : -1;
            const auto kind = shape.kind;
            const bool pass = kind == Kind::Ground || (frame
                && (kind == Kind::Ramp || kind == Kind::Shore || kind == Kind::HighBridge || kind == Kind::WaterBridge)
                && (kind == Kind::Shore ? terrain == 14 : terrain != 15));
            return {pass, frame && !frame->ramp && MapGenHills::CanBeCoveredByCliff(terrain),
                terrain == 7 || terrain == 8 || terrain == 15};
        }

        class LandAccessArtCache {
        public:
            explicit LandAccessArtCache(const Snapshot& scene) : scene_(scene) {}

            const LandAccessArt& Get(const Cell& cell)
            {
                auto& entry=entries_[(static_cast<uint32_t>(cell.tile)*2654435761u
                    ^ static_cast<uint32_t>(cell.sub)*2246822519u)&511u];
                if (!entry.valid || entry.tile!=cell.tile || entry.sub!=cell.sub)
                    entry={cell.tile,cell.sub,DescribeLandAccessArt(scene_,cell),true};
                return entry.art;
            }

        private:
            struct Entry { int tile=0,sub=0; LandAccessArt art{}; bool valid=false; };
            const Snapshot& scene_;
            std::array<Entry,512> entries_{};
        };

        // This models the same passability as the dense whole-map flood.
        // A changed rock frame can cover two diagonal cells and a changed
        // bridge overlay can expose part of a neighbouring lane.
        class LocalLandAccessGraph {
        public:
            explicit LocalLandAccessGraph(const Snapshot& scene)
                : cells(scene.cells), scene_(scene), art_(scene), walkable_(cells.size()) {}

            TerrainCells::const_iterator Passable(XY at)
            {
                const auto cell=cells.find(at);
                if (cell==cells.end()) return cell;
                auto& cached=walkable_[cell-cells.begin()];
                if (!cached) cached=CanWalk(cell->first,cell->second) ? 1 : 2;
                return cached==1 ? cell : cells.end();
            }

            const TerrainCells& cells;

        private:
            bool CanWalk(XY at,const Cell& cell)
            {
                const auto image=art_.Get(cell);
                if (!InsideLocalSize(scene_, at, cell) || !image.pass || cell.ramp<0 || cell.ramp>=19) return false;
                if (!image.flatClear || cell.ramp || MapGenBridgeTiles::Low(cell.overlay)) return true;
                bool covered=false;
                for (int reach : {1,2}) {
                    const auto rock=cells.find({at.first+reach,at.second+reach});
                    if (rock!=cells.end() && rock->second.level>=cell.level+4 && art_.Get(rock->second).rock) {
                        covered=true;
                        break;
                    }
                }
                return !covered || MapGenBridgeTiles::UnderHighDeck(at.first,at.second,[&](int x,int y) {
                    const auto deck=cells.find({x,y});
                    return deck==cells.end() ? -1 : deck->second.overlay;
                });
            }

            const Snapshot& scene_;
            LandAccessArtCache art_;
            std::vector<uint8_t> walkable_;
        };

        // A retained upper cell can lose access only if it becomes blocked,
        // or its new component contains an endpoint of a removed edge or an
        // old base seed. Inspect these components first. A larger component,
        // sparse layout or unresolved loss still uses the existing proof.
        LocalLandAccess ProveSmallLandEdit(const Snapshot& before,const Snapshot& after,
            const std::set<XY>* reachableBefore=nullptr,std::optional<XY>* witness=nullptr)
        {
            using Result=LocalLandAccess;
            if (before.baseLevel!=after.baseLevel || !before.shapes.SharesStorageWith(after.shapes)
                || before.surfaceTerrains!=after.surfaceTerrains || before.surfaceRamps!=after.surfaceRamps
                || before.cells.size()!=after.cells.size()) return Result::NeedsWholeMap;

            // A candidate normally changes just a handful of native images.
            // Scan actual changes instead of trusting the caller's edit crop.
            constexpr size_t MaxChanged=96;
            std::vector<XY> changed;
            if (before.cells.empty()) return Result::Preserved;
            const int left=before.cells.begin()->first.first,right=before.cells.rbegin()->first.first;
            if (int64_t(right)-left>=2048 || left<(std::numeric_limits<int>::min)()+3
                || right>(std::numeric_limits<int>::max)()-3) return Result::NeedsWholeMap;
            int top=before.cells.begin()->first.second,bottom=top;
            auto next=after.cells.begin();
            for (const auto& [at,a] : before.cells) {
                const auto& b=next->second;
                if (next->first!=at) return Result::NeedsWholeMap;
                ++next;
                top=(std::min)(top,at.second);
                bottom=(std::max)(bottom,at.second);
                if (SameLandSurface(a,b) && a.overlay==b.overlay) continue;
                if (changed.size()==MaxChanged) return Result::NeedsWholeMap;
                changed.push_back(at);
            }
            if (changed.empty()) return Result::Preserved;
            const int64_t width=int64_t(right)-left+1,height=int64_t(bottom)-top+1;
            if (height>2048 || (width+2)*(height+2)>4194304
                || top<(std::numeric_limits<int>::min)()+3 || bottom>(std::numeric_limits<int>::max)()-3)
                return Result::NeedsWholeMap;

            std::vector<XY> affected;
            affected.reserve(changed.size()*7);
            for (const auto [x,y] : changed) {
                affected.emplace_back(x,y);
                affected.emplace_back(x-1,y-1);
                affected.emplace_back(x-2,y-2);
                for (int side : {-1,1}) {
                    affected.emplace_back(x+side,y);
                    affected.emplace_back(x,y+side);
                }
            }
            std::sort(affected.begin(),affected.end());
            affected.erase(std::unique(affected.begin(),affected.end()),affected.end());

            LocalLandAccessGraph old(before), revised(after);
            const auto seed=[&](const Cell& cell) { return cell.level==after.baseLevel && !cell.ramp; };
            const auto retained=[&](XY at,const Cell& cell) {
                const auto b=after.cells.find(at);
                return b!=after.cells.end() && SameLandSurface(cell,b->second)
                    && (reachableBefore ? reachableBefore->count(at)!=0 : ProtectedUpperGround(before,cell));
            };
            const auto inaccessible=[&](XY at) {
                if (!reachableBefore) return Result::NeedsWholeMap;
                if (witness) *witness=at;
                return Result::Broken;
            };
            std::vector<XY> ends;
            for (const auto at : affected) {
                const auto a=old.Passable(at);
                if (a==old.cells.end()) continue;
                const auto b=revised.Passable(at);
                if (b==revised.cells.end() && retained(at,a->second)) return inaccessible(at);
                const bool needsAccess=b!=revised.cells.end() && !seed(b->second);
                if (needsAccess && seed(a->second)) ends.push_back(at);
                for (int dir=0;dir<4;++dir) {
                    const XY neighbor{at.first+dx[dir],at.second+dy[dir]};
                    const auto oldSide=old.Passable(neighbor);
                    if (oldSide==old.cells.end() || !LandEdgesMeet(a->second,oldSide->second,dir)) continue;
                    const auto newSide=revised.Passable(neighbor);
                    if (b!=revised.cells.end() && newSide!=revised.cells.end()
                        && LandEdgesMeet(b->second,newSide->second,dir)) continue;
                    if (needsAccess) ends.push_back(at);
                    if (newSide!=revised.cells.end() && !seed(newSide->second)) ends.push_back(neighbor);
                }
            }
            if (ends.empty()) return Result::Preserved;

            constexpr size_t MaxVisited=2048;
            enum : uint8_t { Pending=1, Proven=2 };
            std::vector<uint8_t> visited(after.cells.size());
            std::vector<size_t> queue;
            size_t total=0;
            for (const auto at : ends) {
                const auto start=revised.cells.find(at)-revised.cells.begin();
                if (visited[start]) continue;
                queue.assign(1,start);
                visited[start]=Pending;
                bool reachesSeed=false;
                std::optional<XY> protectedUpper;
                for (size_t i=0;i<queue.size() && !reachesSeed;++i) {
                    if (++total>MaxVisited) return Result::NeedsWholeMap;
                    const auto& [here,cell]=*(revised.cells.begin()+queue[i]);
                    if (!protectedUpper && cell.level>before.baseLevel && !cell.ramp) {
                        const auto original=old.cells.find(here);
                        if (original!=old.cells.end() && SameLandSurface(original->second,cell)
                            && (reachableBefore ? reachableBefore->count(here)!=0 : ProtectedUpperGround(before,original->second)))
                            protectedUpper=here;
                    }
                    for (int dir=0;dir<4;++dir) {
                        const auto other=revised.Passable({here.first+dx[dir],here.second+dy[dir]});
                        if (other==revised.cells.end() || !LandEdgesMeet(cell,other->second,dir)) continue;
                        const size_t id=other-revised.cells.begin();
                        if (seed(other->second) || visited[id]==Proven) {
                            reachesSeed=true;
                            break;
                        }
                        if (!visited[id]) {
                            visited[id]=Pending;
                            queue.push_back(id);
                        }
                    }
                }
                if (!reachesSeed && protectedUpper) return inaccessible(*protectedUpper);
                // Either a source was reached, or we exhausted this whole
                // component without finding protected terrain. The latter has
                // no unvisited neighbour through which another search can enter.
                for (size_t id : queue) visited[id]=Proven;
            }
            return Result::Preserved;
        }

        struct LandAccessBounds {
            int left,top,stride,size;
            int Index(XY at) const { return at.first-left+2+(at.second-top+2)*stride; }
        };

        std::optional<LandAccessBounds> DenseLandBounds(const Snapshot& first,const Snapshot* other=nullptr)
        {
            int left=0,right=0,top=0,bottom=0;
            bool empty=true;
            for (const auto* scene : {&first,other}) {
                if (!scene) continue;
                for (const auto& entry : scene->cells) {
                    const auto [x,y]=entry.first;
                    if (empty) {
                        left=right=x;
                        top=bottom=y;
                        empty=false;
                    } else {
                        left=(std::min)(left,x);
                        right=(std::max)(right,x);
                        top=(std::min)(top,y);
                        bottom=(std::max)(bottom,y);
                    }
                }
            }
            const int64_t width=int64_t(right)-left+1,height=int64_t(bottom)-top+1;
            if (empty || width>2048 || height>2048 || (width+2)*(height+2)>4194304) return {};
            const int stride=static_cast<int>(width)+4;
            return LandAccessBounds{left,top,stride,stride*(static_cast<int>(height)+4)};
        }

        std::vector<uint8_t> ReachableDenseLand(const Snapshot& scene,const LandAccessBounds& bounds)
        {
            const int stride=bounds.stride,count=bounds.size;
            const auto& z = MapGenHills::Corners;
            const int offset[4]={1,stride,-1,-stride};
            const int ea[4][2]={{1,2},{3,2},{0,3},{0,1}},eb[4][2]={{0,3},{0,1},{1,2},{3,2}};
            enum : uint8_t {Pass=1,FlatClear=2,Rock=4,Bridge=8,Seed=16};
            struct Surface {int level=0;uint8_t ramp=0,flags=0;};
            LandAccessArtCache art(scene);
            std::vector<Surface> grid(count);std::vector<uint8_t> seen(count,0);std::vector<int> queue;queue.reserve(scene.cells.size());
            for(const auto& entry:scene.cells) {
                const auto& cell=entry.second;const auto& image=art.Get(cell);const int at=bounds.Index(entry.first);
                auto& surface=grid[at];surface.level=cell.level;surface.ramp=static_cast<uint8_t>(cell.ramp);
                surface.flags|=(image.pass && cell.ramp>=0 && cell.ramp<19 && InsideLocalSize(scene,entry.first,cell)?Pass:0)
                    |(image.flatClear && !cell.ramp?FlatClear:0)|(image.rock?Rock:0);
                if(MapGenBridgeTiles::Low(cell.overlay))surface.flags|=Bridge;
                if(MapGenBridgeTiles::HighX(cell.overlay))for(int lane=-1;lane<=1;++lane)grid[at+stride*lane].flags|=Bridge;
                if(MapGenBridgeTiles::HighY(cell.overlay))for(int lane=-1;lane<=1;++lane)grid[at+lane].flags|=Bridge;
            }
            const int diagonal=stride+1;
            for(int at=0;at<count;++at) {
                auto& surface=grid[at];if(!(surface.flags&Pass))continue;
                if((surface.flags&(FlatClear|Bridge))==FlatClear) {
                    const auto& first=grid[at+diagonal];const auto& second=grid[at+2*diagonal];
                    if(((first.flags&Rock) && first.level>=surface.level+4)
                        || ((second.flags&Rock) && second.level>=surface.level+4)){surface.flags&=static_cast<uint8_t>(~Pass);continue;}
                }
                if(surface.level==scene.baseLevel && !surface.ramp) {
                    surface.flags|=Seed;
                    seen[at]=1;
                }
            }
            const auto meet=[&](const Surface& a,const Surface& b,int dir) {
                return a.level+z[a.ramp][ea[dir][0]]==b.level+z[b.ramp][eb[dir][0]]
                    && a.level+z[a.ramp][ea[dir][1]]==b.level+z[b.ramp][eb[dir][1]];
            };
            // Base cells are independent sources. Seed only the first
            // non-base surface at their boundary, so a large flat plain
            // does not enter the queue or visit its four interior edges.
            for(int at=0;at<count;++at) {
                const auto a=grid[at];
                if((a.flags&(Pass|Seed))!=Pass)continue;
                for(int d=0;d<4;++d) {
                    const auto b=grid[at+offset[d]];
                    if(!(b.flags&Seed) || !meet(a,b,d)) continue;
                    seen[at]=1;
                    queue.push_back(at);
                    break;
                }
            }
            for(size_t q=0;q<queue.size();++q) {
                const int at=queue[q];const auto a=grid[at];
                for(int d=0;d<4;++d) {
                    const int to=at+offset[d];const auto b=grid[to];if(seen[to] || !(b.flags&Pass))continue;
                    if(meet(a,b,d)){seen[to]=1;queue.push_back(to);}
                }
            }
            return seen;
        }

    }

    bool LandAccessWindow::Contains(XY at) const
    {
        return at.first >= left && at.first <= right && at.second >= top && at.second <= bottom;
    }

    bool LandAccessWindow::Edge(XY at) const
    {
        return at.first == left || at.first == right || at.second == top || at.second == bottom;
    }

    LocalLandAccess CheckLocalLandAccess(const Snapshot& before, const Snapshot& after, LandAccessWindow edited)
    {
        // Include the two-cell rock shadow and the adjoining unchanged
        // perimeter. Outside this window the original routes still exist.
        const LandAccessWindow window{edited.left-3,edited.top-3,edited.right+3,edited.bottom+3};
        const int width = window.right-window.left+1, height = window.bottom-window.top+1;
        if (width > 64 || height > 64 || before.baseLevel != after.baseLevel
            || !before.shapes.SharesStorageWith(after.shapes) || before.surfaceTerrains != after.surfaceTerrains
            || before.surfaceRamps != after.surfaceRamps) return LocalLandAccess::NeedsWholeMap;
        const int stride = width+2, size = stride*(height+2);
        const int offsets[] = {-stride,1,stride,-1};
        const auto index = [&](int x,int y) { return (x-window.left+1)+(y-window.top+1)*stride; };
        struct Patch {
            std::vector<const Cell*> surface;
            std::vector<int> component;
            int count = 1;
        };
        const auto label = [&](const Snapshot& scene) {
            Patch patch{std::vector<const Cell*>(size),std::vector<int>(size)};
            std::vector<int> queue;
            for (int y = window.top; y <= window.bottom; ++y) for (int x = window.left; x <= window.right; ++x) {
                const XY at{x,y};
                const auto cell = scene.cells.find(at);
                if (cell == scene.cells.end() || cell->second.ramp < 0 || cell->second.ramp >= 19
                    || !Walkable(scene,cell->second) || IsCliffBackCovered(scene,at)) continue;
                const int n = index(x,y);
                patch.surface[n] = &cell->second;
                if (cell->second.level == scene.baseLevel && !cell->second.ramp) {
                    queue.push_back(n);
                    patch.component[n] = 1;
                }
            }
            const auto flood = [&](int id) {
                for (size_t entry = 0; entry < queue.size(); ++entry) {
                    const int n = queue[entry];
                    for (int direction = 0; direction < 4; ++direction) {
                        const int next = n+offsets[direction];
                        if (!patch.surface[next] || patch.component[next]
                            || !LandEdgesMeet(*patch.surface[n],*patch.surface[next],direction)) continue;
                        patch.component[next] = id;
                        queue.push_back(next);
                    }
                }
                queue.clear();
            };
            flood(1);
            for (int n = 0; n < size; ++n) if (patch.surface[n] && !patch.component[n]) {
                patch.component[n] = ++patch.count;
                queue.push_back(n);
                flood(patch.count);
            }
            return patch;
        };
        const auto old = label(before), revised = label(after);
        std::vector<int> matches(old.count+1);
        matches[1] = 1;
        // Each existing path through the patch can use the revised local
        // connection between the same exits. A route that needs a detour
        // outside this window gets the ordinary whole-map proof instead.
        for (int y = window.top; y <= window.bottom; ++y) for (int x = window.left; x <= window.right; ++x) {
            const int n = index(x,y), group = old.component[n];
            if (!group) continue;
            const auto peer = after.cells.find({x,y});
            const bool retainedUpper = ProtectedUpperGround(before,*old.surface[n])
                && peer != after.cells.end() && SameLandSurface(*old.surface[n],peer->second);
            if (!window.Edge({x,y}) && !retainedUpper) continue;
            const int next = revised.component[n];
            // Group one already reaches base terrain inside this window.
            // If rock now covers a retained cell, no exterior detour can
            // make that cell passable.
            if (retainedUpper && group == 1 && !next) return LocalLandAccess::Broken;
            if (!next || (matches[group] && matches[group] != next)) return LocalLandAccess::NeedsWholeMap;
            matches[group] = next;
        }
        return LocalLandAccess::Preserved;
    }

    bool PreservesLandAccess(const Snapshot& before, const Snapshot& after, LandAccessWindow edited)
    {
        const auto local = CheckLocalLandAccess(before, after, edited);
        return local == LocalLandAccess::Preserved
            || (local == LocalLandAccess::NeedsWholeMap && PreservesLandAccess(before, after));
    }

    std::set<XY> ReachableUpperGround(const Snapshot& scene)
    {
        if (std::none_of(scene.cells.begin(), scene.cells.end(), [&](const auto& entry) {
            return ProtectedUpperGround(scene, entry.second);
        })) return {};
        if (const auto bounds=DenseLandBounds(scene)) {
            const auto reachable=ReachableDenseLand(scene,*bounds);
            std::set<XY> upper;
            for (const auto& [at,cell] : scene.cells)
                if (reachable[bounds->Index(at)] && ProtectedUpperGround(scene,cell))
                    upper.emplace_hint(upper.end(),at);
            return upper;
        }
        auto reachable = ReachableLand(scene);
        for (auto at = reachable.begin(); at != reachable.end(); ) {
            if (ProtectedUpperGround(scene, scene.cells.at(*at))) ++at;
            else at = reachable.erase(at);
        }
        return reachable;
    }

    bool PreservesLocalLandAccess(const Snapshot& before, const Snapshot& after,
                                  const std::set<XY>& reachableUpperGround, LandAccessWindow window)
    {
        if (reachableUpperGround.empty()) return true;
        std::vector<XY> required;
        auto atIt = reachableUpperGround.lower_bound({window.left, window.top});
        for (; atIt != reachableUpperGround.end() && atIt->first <= window.right; ++atIt) {
            const auto& at = *atIt;
            if (!window.Contains(at)) continue;
            const auto old = before.cells.find(at);
            const auto next = after.cells.find(at);
            if (old == before.cells.end() || next == after.cells.end() || !SameLandSurface(old->second, next->second)) continue;
            if (IsCliffBackCovered(after, at)) return false;
            required.push_back(at);
        }
        if (required.empty()) return true;
        // Any route through the rest of the map must cross this edge. The
        // surrounding halo provides its actual image and bridge coverage.
        const auto reachable = ReachableLand(after, &window);
        return std::all_of(required.begin(), required.end(), [&](XY at) { return reachable.count(at) != 0; });
    }

    std::vector<std::vector<XY>> BridgeRepairHutPaths(const Snapshot& scene, const BridgeRepairEnd& end,
        const std::vector<XY>& sites, const std::set<XY>& occupied)
    {
        std::set<XY> pending;
        for (const auto at : sites) {
            const auto cell = scene.cells.find(at);
            if (cell != scene.cells.end() && cell->second.level == end.level) pending.insert(at);
        }
        if (pending.empty()) return {};
        std::map<XY, XY> parents;
        std::vector<XY> queue;
        for (int lane : {-1, 0, 1}) {
            const auto at = end.At(0, lane);
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end() || !InsideLocalSize(scene, at, cell->second) || occupied.count(at)
                || cell->second.level != end.level || cell->second.ramp) continue;
            const int overlay = cell->second.overlay;
            if (MapGenBridgeTiles::Low(overlay) ||
                (CellKind(scene, cell->second) == Kind::HighBridge && WheelTerrain(scene, cell->second))) {
                parents.emplace(at, at);
                queue.push_back(at);
            }
        }
        // Diagonal wheel moves may use two joined cardinal steps. Search
        // from the end once, even when several shoulders are legal.
        std::vector<std::vector<XY>> paths;
        for (size_t first = 0; first < queue.size() && !pending.empty(); ++first) {
            const auto at = queue[first];
            if (pending.erase(at)) {
                std::vector<XY> path{at};
                while (parents.at(path.back()) != path.back()) path.push_back(parents.at(path.back()));
                paths.push_back(std::move(path));
                if (pending.empty()) break;
            }
            const auto& cell = scene.cells.at(at);
            for (int dir = 0; dir < 4; ++dir) {
                const XY next{at.first + dx[dir], at.second + dy[dir]};
                if (parents.count(next) || occupied.count(next)) continue;
                const auto* neighbor = BridgeRepairWheelSurface(scene, next);
                if (!neighbor || !LandEdgesMeet(cell, *neighbor, dir)) continue;
                parents.emplace(next, at);
                queue.push_back(next);
            }
        }
        return paths;
    }

    std::vector<XY> BridgeRepairHutPath(const Snapshot& scene, const BridgeRepairEnd& end,
        XY site, const std::set<XY>& occupied)
    {
        auto paths = BridgeRepairHutPaths(scene, end, {site}, occupied);
        return paths.empty() ? std::vector<XY>{} : std::move(paths.front());
    }

    void AuditBridgeRepairHuts(const Snapshot& scene, Audit& audit)
    {
        if (scene.bridgeRepairHuts.empty()) return;
        const auto ends = BridgeRepairEnds(scene);
        auto occupied = BridgeRepairObstacles(scene);
        for (const auto at : scene.bridgeRepairHuts) {
            bool nearEnd = false, suitableGround = false, sameLevel = false, reachable = false;
            occupied.erase(at);
            for (const auto& end : ends) {
                const auto sites = BridgeRepairHutSites(end);
                if (std::find(sites.begin(), sites.end(), at) == sites.end()) continue;
                nearEnd = true;
                if (!BridgeRepairHutGround(scene, at)) continue;
                suitableGround = true;
                if (scene.cells.at(at).level != end.level) continue;
                sameLevel = true;
                if (!BridgeRepairHutPath(scene, end, at, occupied).empty()) { reachable = true; break; }
            }
            occupied.insert(at);
            if (!reachable) {
                const char* code = !nearEnd ? "bridge_hut_offset" : !suitableGround ? "bridge_hut_ground"
                    : !sameLevel ? "bridge_hut_level" : "bridge_hut_access";
                const auto cell = scene.cells.find(at);
                audit.issues.push_back({code, at.first, at.second, cell == scene.cells.end() ? -1 : cell->second.tile});
            }
        }
    }

    std::map<XY, XY> LandRouteParents(const Snapshot& scene, XY origin,
                                     const std::set<XY>& occupied)
    {
        const auto start = scene.cells.find(origin);
        if (start == scene.cells.end() || !LandRouteCell(scene,*start,occupied)) return {};
        const auto first = scene.cells.begin();
        const auto seed = static_cast<int>(start-first);
        // Reuse the snapshot's dense coordinate index during the walk.
        // Publish the same sorted parents and cardinal tie order only once.
        std::vector<int> indices(scene.cells.size(),-1);
        indices[seed] = seed;
        std::vector<int> queue{seed};
        for (size_t i = 0; i < queue.size(); ++i)
        {
            const int parent = queue[i];
            const auto& [at,cell] = first[parent];
            for (int dir = 0; dir < 4; ++dir)
            {
                const XY next{at.first + dx[dir], at.second + dy[dir]};
                const auto found = scene.cells.find(next);
                if (found == scene.cells.end()) continue;
                const auto index = static_cast<int>(found-first);
                if (indices[index] >= 0) continue;
                const auto* neighbor = LandRouteCell(scene,*found,occupied);
                if (!neighbor || !LandEdgesMeet(cell, *neighbor, dir)) continue;
                indices[index] = parent;
                queue.push_back(index);
            }
        }
        std::map<XY,XY> parents;
        for (size_t i = 0; i < indices.size(); ++i)
            if (indices[i] >= 0) parents.emplace_hint(parents.end(),first[i].first,first[indices[i]].first);
        return parents;
    }

    std::map<XY, Cell> OverlayBridgeTravelSurfaces(const Snapshot& scene)
    {
        std::map<XY, Cell> decks;
        for (const auto& entry : scene.cells) {
            ForEachBridgeTravelDeck(scene, entry.first, entry.second, [&](XY at, int level, bool) {
                if (scene.cells.count(at)) decks[at] = Cell{0, 0, level};
            });
        }
        return decks;
    }

    template<class Surface, class Visitor>
    static int VisitLandTravel(const std::vector<XY>& from, int maxSteps, Surface surface, Visitor visit)
    {
        const auto coordinateHash = [](XY at) {
            return static_cast<uint32_t>(at.first)*0x9E3779B1u ^ static_cast<uint32_t>(at.second)*0x85EBCA77u;
        };
        std::unordered_set<XY,decltype(coordinateHash)> seen(0,coordinateHash);
        struct Arrival { XY at; int distance; const Cell* floor; };
        std::vector<Arrival> queue;
        for (const auto at : from)
            if (const auto* cell = surface(at); cell && seen.insert(at).second) queue.push_back({at,0,cell});
        if (queue.empty()) return -2;
        for (size_t i = 0; i < queue.size(); ++i) {
            const auto [at,distance,floor] = queue[i];
            if (visit(at,distance)) return distance;
            if (maxSteps >= 0 && distance >= maxSteps) continue;
            const auto offer = [&](XY next,const Cell* cell) {
                if (seen.insert(next).second) queue.push_back({next,distance+1,cell});
            };
            const Cell* sides[4]{};
            for (int dir = 0; dir < 4; ++dir) {
                const XY next{at.first + dx[dir], at.second + dy[dir]};
                const auto* neighbor = surface(next);
                if (neighbor && LandEdgesMeet(*floor, *neighbor, dir)) {
                    sides[dir] = neighbor;
                    offer(next,neighbor);
                }
            }
            for (int dir = 0; dir < 4; ++dir) {
                const int other = (dir + 1) % 4;
                if (!sides[dir] || !sides[other]) continue;
                const XY next{at.first + dx[dir] + dx[other], at.second + dy[dir] + dy[other]};
                if (seen.count(next)) continue;
                const auto* diagonal = surface(next);
                if (diagonal && LandEdgesMeet(*sides[dir], *diagonal, other)
                    && LandEdgesMeet(*sides[other], *diagonal, dir)) offer(next,diagonal);
            }
        }
        return -1;
    }

    static const Cell* LandTravelSurface(const Snapshot& scene, XY at, const std::set<XY>& occupied,
        const std::map<XY, Cell>& bridgeDecks)
    {
        const auto deck = bridgeDecks.find(at);
        if (deck != bridgeDecks.end() && InsideLocalSize(scene, at, deck->second) && !occupied.count(at)) return &deck->second;
        return LandRouteCell(scene, at, occupied);
    }

    int LandTravelDistance(const Snapshot& scene, const std::vector<XY>& from,
                           const std::vector<XY>& to, const std::set<XY>& occupied, int maxSteps,
                           const std::map<XY, Cell>& bridgeDecks)
    {
        const auto surface = [&](XY at) { return LandTravelSurface(scene,at,occupied,bridgeDecks); };
        std::set<XY> goals;
        for (const auto at : to) if (surface(at)) goals.insert(at);
        if (goals.empty()) return -2;
        return VisitLandTravel(from,maxSteps,surface,[&](XY at,int) { return goals.count(at) != 0; });
    }

    std::map<XY, int> LandTravelDistances(const Snapshot& scene, XY from,
        const std::set<XY>& occupied, int maxSteps, const std::map<XY, Cell>& bridgeDecks)
    {
        std::map<XY, int> distances;
        VisitLandTravel({from},maxSteps,
            [&](XY at) { return LandTravelSurface(scene,at,occupied,bridgeDecks); },
            [&](XY at,int distance) { distances.emplace(at,distance); return false; });
        return distances;
    }

    WheelNetwork::WheelNetwork(const Snapshot& scene, const std::set<XY>& occupied, bool keepTravelEdges,
                               bool includeRepairableBridges)
    {
        struct Layer {
            int id = -1;
            Cell surface{};
            int deckAxis = -1;
        };
        // The snapshot already indexes coordinates in map order. Store both
        // travel layers alongside those cells instead of building a second
        // coordinate tree for the bank, land and deck surveys.
        std::vector<std::array<Layer, 2>> layers(scene.cells.size());
        std::vector<int> parents;
        const auto add = [&](XY at, Layer& layer, const Cell& surface, int deckAxis) {
            if (layer.id >= 0) return;
            layer = {static_cast<int>(parents.size()), surface, deckAxis};
            parents.push_back(layer.id);
            if (keepTravelEdges) nodePositions_.push_back(at);
        };
        const auto root = [&](int id) {
            while (parents[id] != id) {
                parents[id] = parents[parents[id]];
                id = parents[id];
            }
            return id;
        };
        for (size_t i = 0; i < layers.size(); ++i) {
            const auto& entry = *(scene.cells.begin() + i);
            const XY at = entry.first;
            const auto& cell = entry.second;
            if (const auto* ground = LandRouteCell(scene, at, occupied))
                add(at, layers[i][0], *ground, -1);
            const int overlay = cell.overlay;
            const bool lowBridge = MapGenBridgeTiles::Low(overlay);
            if ((!lowBridge && !MapGenBridgeTiles::High(overlay))
                || (!includeRepairableBridges && MapGenBridgeTiles::LowGap(overlay))) continue;
            const bool alongX = MapGenBridgeTiles::HighX(overlay)
                || (lowBridge && MapGenBridgeTiles::LowAlongX(overlay));
            ForEachBridgeTravelDeck(scene, at, cell, [&](XY lane, int level, bool gap) {
                if (gap && !includeRepairableBridges) return;
                const auto deck = scene.cells.find(lane);
                const Cell surface{0, 0, level};
                if (deck == scene.cells.end() || !InsideLocalSize(scene, lane, surface) || (lowBridge && occupied.count(lane))) return;
                auto& surfaces = layers[deck - scene.cells.begin()];
                // A virtual deck retains the same underlying travel layer.
                if (gap)
                    if (const auto* ground = LandRouteCell(scene, lane, occupied, true))
                        add(lane, surfaces[0], *ground, -1);
                add(lane, surfaces[1], surface, alongX ? 1 : 0);
            });
        }
        if (keepTravelEdges) neighbors_.resize(parents.size());
        const auto join = [&](int a, int b) {
            parents[root(b)] = root(a);
            if (keepTravelEdges) {
                neighbors_[a].push_back(b);
                neighbors_[b].push_back(a);
            }
        };
        for (size_t i = 0; i < layers.size(); ++i) {
            const auto& here = layers[i];
            if (here[0].id < 0 && here[1].id < 0) continue;
            const auto& at = (scene.cells.begin() + i)->first;
            if (here[0].id >= 0 && here[1].id >= 0 && !here[0].surface.ramp
                && here[0].surface.level == here[1].surface.level)
                join(here[0].id, here[1].id);
            for (const int direction : {1, 2}) {
                const auto next = scene.cells.find({at.first + dx[direction], at.second + dy[direction]});
                if (next == scene.cells.end()) continue;
                for (const auto& a : here) for (const auto& b : layers[next - scene.cells.begin()]) {
                    if (a.id < 0 || b.id < 0) continue;
                    if ((a.deckAxis < 0) != (b.deckAxis < 0) && (std::max)(a.deckAxis, b.deckAxis) != (direction & 1))
                        continue;
                    if (LandEdgesMeet(a.surface, b.surface, direction)) join(a.id, b.id);
                }
            }
        }
        for (size_t i = 0; i < layers.size(); ++i) {
            const auto& surfaces = layers[i];
            const int ground = surfaces[0].id >= 0 ? surfaces[0].id : surfaces[1].id;
            if (ground < 0) continue;
            const auto& at = (scene.cells.begin() + i)->first;
            components_.emplace_hint(components_.end(), at, root(ground));
            if (keepTravelEdges) nodesAt_.emplace_hint(nodesAt_.end(), at, ground);
        }
    }

    int WheelNetwork::Component(XY at) const
    {
        const auto found = components_.find(at);
        return found == components_.end() ? -1 : found->second;
    }

    WheelNetwork::RouteTree WheelNetwork::RoutesFrom(XY origin, const std::set<XY>& preferAvoid) const
    {
        RouteTree routes;
        const auto seed = nodesAt_.find(origin);
        if (seed == nodesAt_.end()) return routes;
        routes.distance.assign(neighbors_.size(), -1);
        routes.parent.assign(neighbors_.size(), -1);
        routes.distance[seed->second] = 0;
        if (!preferAvoid.empty()) {
            // Relief reservations can follow a slightly longer wheel route
            // to give a native wall its toe. Index the preferred avoidance
            // cells once, so the search reads one byte per edge.
            std::vector<uint8_t> nearLedge(neighbors_.size());
            for (const auto at : preferAvoid) {
                const auto node = nodesAt_.find(at);
                if (node != nodesAt_.end()) nearLedge[node->second] = 1;
            }
            constexpr int ledgePenalty = 8;
            // Keep ordinary neighbour order when two pending steps cost
            // the same, as in the unweighted wheel search below.
            using Step = std::tuple<int, uint32_t, int>;
            std::priority_queue<Step, std::vector<Step>, std::greater<Step>> pending;
            uint32_t order = 0;
            pending.emplace(0, order++, seed->second);
            while (!pending.empty()) {
                const auto [distance, queuedAt, node] = pending.top();
                pending.pop();
                if (distance != routes.distance[node]) continue;
                for (const int next : neighbors_[node]) {
                    const int cost = distance + 1 + ledgePenalty * nearLedge[next];
                    if (routes.distance[next] >= 0 && routes.distance[next] <= cost) continue;
                    routes.distance[next] = cost;
                    routes.parent[next] = node;
                    pending.emplace(cost, order++, next);
                }
            }
            return routes;
        }
        std::vector<int> queue{seed->second};
        for (size_t i = 0; i < queue.size(); ++i) {
            const int node = queue[i];
            for (const int next : neighbors_[node]) {
                if (routes.distance[next] >= 0) continue;
                routes.distance[next] = routes.distance[node] + 1;
                routes.parent[next] = node;
                queue.push_back(next);
            }
        }
        return routes;
    }

    int WheelNetwork::DistanceAt(const RouteTree& routes, XY at) const
    {
        const auto node = nodesAt_.find(at);
        return node == nodesAt_.end() || routes.distance.empty() ? -1 : routes.distance[node->second];
    }

    void WheelNetwork::ReserveRoute(const RouteTree& routes, XY target, std::set<XY>& reserved) const
    {
        const auto node = nodesAt_.find(target);
        if (node == nodesAt_.end() || routes.distance.empty() || routes.distance[node->second] < 0) return;
        for (int at = node->second; at >= 0; at = routes.parent[at])
            reserved.insert(nodePositions_[at]);
    }

    BridgeBankAreas::BridgeBankAreas(const Snapshot& scene, const std::function<bool(XY)>& usable)
    {
        for (const auto& entry : scene.cells) {
            const auto& at = entry.first;
            const auto& cell = entry.second;
            if (InsideLocalSize(scene, at, cell) && (!usable || usable(at)) && WalkableSurface(scene.shapes, cell, false)
                && CellKind(scene, cell) != Kind::WaterBridge && WheelTerrain(scene, cell)
                && !IsCliffBackCovered(scene, at))
                components_.emplace(at, -1);
        }
        std::vector<XY> open;
        for (auto& entry : components_) {
            const auto& origin = entry.first;
            auto& component = entry.second;
            if (component >= 0) continue;
            const int id = static_cast<int>(sizes_.size());
            component = id;
            bool builtIsland = false;
            open.assign(1, origin);
            for (size_t i = 0; i < open.size(); ++i) {
                const XY at = open[i];
                const auto& cell = scene.cells.at(at);
                builtIsland |= cell.builtIsland;
                for (int dir = 0; dir < 4; ++dir) {
                    const XY next{at.first + dx[dir], at.second + dy[dir]};
                    const auto neighbor = components_.find(next);
                    if (neighbor == components_.end() || neighbor->second >= 0
                        || !LandEdgesMeet(cell, scene.cells.at(next), dir)) continue;
                    neighbor->second = id;
                    open.push_back(next);
                }
            }
            sizes_.push_back(static_cast<int>(open.size()));
            builtIslands_.push_back(builtIsland);
        }
    }

    int BridgeBankAreas::Component(XY at) const
    {
        const auto cell = components_.find(at);
        return cell == components_.end() ? -1 : cell->second;
    }

    void BridgeBankAreas::ReserveRoutes(const Snapshot& scene, const std::vector<XY>& origins,
        const std::vector<XY>& destinations, std::set<XY>& reserved) const
    {
        // Use the same terrain and shared edges as the bank survey. A route
        // outside this surface could descend and climb back to the same crest.
        std::set<XY> remaining(destinations.begin(), destinations.end());
        std::map<XY, XY> parent;
        std::vector<XY> queue;
        for (const auto origin : origins) {
            if (Component(origin) < 0 || !parent.emplace(origin, origin).second) continue;
            remaining.erase(origin);
            queue.push_back(origin);
        }
        for (size_t i = 0; i < queue.size() && !remaining.empty(); ++i) {
            const auto at = queue[i];
            const auto& cell = scene.cells.at(at);
            const int component = Component(at);
            for (int dir = 0; dir < 4; ++dir) {
                const XY next{at.first + dx[dir], at.second + dy[dir]};
                if (Component(next) != component || !LandEdgesMeet(cell, scene.cells.at(next), dir)
                    || !parent.emplace(next, at).second) continue;
                remaining.erase(next);
                queue.push_back(next);
            }
        }
        for (const auto target : destinations) {
            if (!parent.count(target)) continue;
            for (auto at = target;;) {
                reserved.insert(at);
                const auto previous = parent.at(at);
                if (previous == at) break;
                at = previous;
            }
        }
    }

    int BridgeBankAreas::Area(XY at) const
    {
        const int id = Component(at);
        return id < 0 ? 0 : sizes_[id];
    }

    bool BridgeBankAreas::SupportsWoodBridge(XY at) const
    {
        const int id = Component(at);
        // Water can isolate part of the original mainland. Only an island
        // explicitly added to the lake is excluded from wooden bridges.
        return id >= 0 && sizes_[id] >= Minimum && !builtIslands_[id];
    }

    bool StillLosesUpperGround(const Snapshot& before, const Snapshot& draft, XY witness)
    {
        const auto cellAt = [&](XY at) -> const Cell* {
            const auto revised = draft.cells.find(at);
            if (revised != draft.cells.end()) return &revised->second;
            const auto original = before.cells.find(at);
            return original == before.cells.end() ? nullptr : &original->second;
        };
        const auto old = before.cells.find(witness);
        const auto* start = cellAt(witness);
        if (old == before.cells.end() || !start || !SameLandSurface(old->second,*start)) return false;

        const auto walkable = [&](XY at, const Cell& cell) {
            const auto art = DescribeLandAccessArt(draft,cell);
            if (!art.pass || cell.ramp < 0 || cell.ramp >= 19) return false;
            if (!art.flatClear || cell.ramp || MapGenBridgeTiles::Low(cell.overlay)) return true;
            const bool covered = MapGenHills::HasCliffBackAbove(at.first,at.second,cell.level,[&](int x, int y, int level) {
                const auto* rock = cellAt({x,y});
                return rock && rock->level >= level ? TerrainType(draft,*rock) : -1;
            });
            return !covered || MapGenBridgeTiles::UnderHighDeck(at.first,at.second,[&](int x, int y) {
                const auto* deck = cellAt({x,y});
                return deck ? deck->overlay : -1;
            });
        };
        if (!walkable(witness,*start)) return true;

        // Height-matched edges are bidirectional. Reverse the search from the
        // lost cell and stop at any base-level seed. Only an exhausted component
        // proves a loss. Large components fall through to the whole-map proof.
        const auto hash = [](XY at) {
            return static_cast<uint32_t>(at.first)*0x9E3779B1u ^ static_cast<uint32_t>(at.second)*0x85EBCA77u;
        };
        std::unordered_set<XY, decltype(hash)> seen(0,hash);
        std::vector<std::pair<XY,const Cell*>> queue{{witness,start}};
        seen.insert(witness);
        constexpr size_t MaximumWitnessCells = 4096;
        for (size_t i = 0; i < queue.size(); ++i) {
            if (queue.size() > MaximumWitnessCells) return false;
            const auto [at,cell] = queue[i];
            if (cell->level == draft.baseLevel && !cell->ramp) return false;
            for (int dir = 0; dir < 4; ++dir) {
                const XY next{at.first+dx[dir],at.second+dy[dir]};
                if (seen.count(next)) continue;
                const auto* neighbor = cellAt(next);
                if (!neighbor || neighbor->ramp < 0 || neighbor->ramp >= 19
                    || !LandEdgesMeet(*cell,*neighbor,dir) || !walkable(next,*neighbor)) continue;
                seen.insert(next);
                queue.emplace_back(next,neighbor);
            }
        }
        return true;
    }

    bool PreservesLandAccess(const Snapshot& before, const Snapshot& after, std::optional<XY>* lostUpperGround)
    {
        if (lostUpperGround) lostUpperGround->reset();
        if (ProveSmallLandEdit(before,after)==LocalLandAccess::Preserved || OnlyAddsLand(before,after)) return true;
        if (const auto bounds=DenseLandBounds(before,&after)) {
            const auto was=ReachableDenseLand(before,*bounds),now=ReachableDenseLand(after,*bounds);
            auto next=after.cells.begin();
            for (const auto& [at,a] : before.cells) {
                const int index=bounds->Index(at);
                if (!was[index] || now[index] || !ProtectedUpperGround(before,a)) continue;
                while (next!=after.cells.end() && next->first<at) ++next;
                if (next==after.cells.end() || next->first!=at || !SameLandSurface(a,next->second)) continue;
                if (lostUpperGround) *lostUpperGround=at;
                DiagLog("ACCESS lost (%d,%d) level=%d",at.first,at.second,a.level);
                return false;
            }
            return true;
        }
        // Sparse or unusually distant coordinates use the unbounded model.
        const auto wasReachable=ReachableUpperGround(before), nowReachable=ReachableLand(after);
        for(const auto& at:wasReachable) {
            const auto& a=before.cells.at(at);
            const auto next=after.cells.find(at);if(next==after.cells.end())continue;
            const auto& b=next->second;
            if(SameLandSurface(a,b) && !nowReachable.count(at)){DiagLog("ACCESS lost (%d,%d) level=%d",at.first,at.second,a.level);return false;}
        }
        return true;
    }

    bool PreservesPreparedLandAccess(const Snapshot& before,const Snapshot& after,
        const std::set<XY>& reachableBefore,std::optional<XY>* lostUpperGround)
    {
        if (lostUpperGround) lostUpperGround->reset();
        if (reachableBefore.empty()) return true;
        const auto local=ProveSmallLandEdit(before,after,&reachableBefore,lostUpperGround);
        if (local!=LocalLandAccess::NeedsWholeMap) return local==LocalLandAccess::Preserved;

        // The caller's reference stays fixed through rejected candidates.
        // At most the revised surface must be flooded on a fallback.
        const auto bounds=DenseLandBounds(before,&after);
        const auto dense=bounds ? ReachableDenseLand(after,*bounds) : std::vector<uint8_t>{};
        const auto sparse=bounds ? std::set<XY>{} : ReachableLand(after);
        for (const auto at : reachableBefore) {
            const auto next=after.cells.find(at);
            if (next==after.cells.end() || !SameLandSurface(before.cells.at(at),next->second)) continue;
            if (bounds ? dense[bounds->Index(at)] : sparse.count(at)) continue;
            if (lostUpperGround) *lostUpperGround=at;
            return false;
        }
        return true;
    }

    RepairResult Repair(Snapshot& scene,int candidateBudget,int commitBudget,RepairScope scope,bool proveWaterfallApron)
    {
        RepairResult result;result.before=Check(scene);result.after=result.before;
        candidateBudget=(std::max)(0,candidateBudget);commitBudget=(std::max)(0,commitBudget);
        // Every accepted transaction must strictly reduce hard errors. A
        // legal scene cannot accept a repair, even if it contains harmless
        // clipped shore images at the map boundary.
        if(result.after.HardErrors()==0)return result;
        const auto accept=[&](Snapshot& staged,bool waterfallJoin=false) {
            auto audit=Check(staged);
            // Shore fragments can become complete during any repair. Commit
            // their newly required dry land in the same audited transaction.
            if(audit.Count("shore_land_side") && FillShoreLandSides(staged,&audit))audit=Check(staged);
            if(audit.Count("shore_sand_in_water") && ClearShoreWaterSides(staged,&audit))audit=Check(staged);
            if(audit.Count("unbanked_water_pocket") && FillUnbankedWaterPockets(staged,audit))audit=Check(staged);
            if(!PreservesHardConstraints(scene,staged,result.after,audit) || audit.HardErrors()>=result.after.HardErrors()){++result.rejected;return false;}
            if(!waterfallJoin && !PreservesLandAccess(scene,staged)){++result.rejected;return false;}
            scene=std::move(staged);result.after=std::move(audit);++result.accepted;return true;
        };
        // Committing replaces both the snapshot and its audit. Keep the
        // catalogue and each pass's findings alive while nested searches
        // unwind after acceptance; their range iterators must stay valid.
        const auto shapes=scene.shapes;
        while(result.after.HardErrors()>0 && result.accepted<commitBudget && result.candidates<candidateBudget) {
            const auto current=result.after;
            bool changed=false;std::vector<Placement> loop;
            for(const auto& i:current.issues)if(scope!=RepairScope::Shores && i.code=="filler_only_loop" && i.piece>=0)loop.push_back(current.pieces[i.piece]);
            Snapshot staged;
            if(scope!=RepairScope::Cliffs && current.Count("shore_island_on_land")) {
                ++result.candidates;staged=scene;
                if(FillUnsupportedShoreIslands(staged,&current) && accept(staged))continue;
            }
            if (scope == RepairScope::All && current.Count("unseamed_water_cliff_pocket")) {
                for (const auto& pocket : FindUnseamedCliffPockets(scene, current)) {
                    ++result.candidates;
                    staged = scene;
                    if (StageDryCliffPocket(staged, current, pocket) && accept(staged)) { changed = true; break; }
                }
                if (changed) continue;
            }
            if(scope!=RepairScope::Cliffs && current.Count("water_ground_residue")) {
                ++result.candidates;staged=scene;
                if(ClearUnsupportedWaterGround(staged,&current) && accept(staged))continue;
            }
            if (scope != RepairScope::Cliffs && current.Count("unbanked_water_pocket")) {
                ++result.candidates;
                staged = scene;
                if (FillUnbankedWaterPockets(staged, current) && accept(staged)) continue;
            }
            if(scope!=RepairScope::Shores && current.Count("cliff_ground_plane")) {
                ++result.candidates;staged=scene;
                for(const auto& i:current.issues)if(i.code=="cliff_ground_plane") {
                    auto& c=staged.cells.at({i.x,i.y});if(!c.locked && c.overlay<0)c.level=i.expected;
                }
                if(accept(staged))continue;
            }
            if (scope != RepairScope::Shores && current.Count("unpainted_height_edge")) {
                // A wall and the old beach can enclose a thin tongue of
                // raised ground with no walkable crest behind it. Regrade
                // the whole tongue at once so its height edge cannot just
                // move to the next cell. Leave starts, roads and native
                // images in their existing locations and on their grades.
                std::set<XY> inspected;
                constexpr size_t MaximumDryTongue = 24;
                const auto lowerTongue = [&](XY high, const Cell& toe) {
                    const auto& start = scene.cells.at(high);
                    if (std::abs(start.level-toe.level) != 4 || start.level < toe.level
                        || (CellKind(scene,toe) != Kind::Shore && !toe.sand) || toe.ramp) return false;
                    const auto flat = [&](const Cell& cell) {
                        return cell.level == start.level && !cell.ramp
                            && !shapes.count(cell.tile) && !scene.roadShapes.count(cell.tile);
                    };
                    if (!flat(start) || !inspected.insert(high).second) return false;
                    std::vector<XY> tongue{high};
                    for (size_t i = 0; i < tongue.size(); ++i) {
                        const auto at = tongue[i];
                        const auto& cell = scene.cells.at(at);
                        if (cell.locked || cell.overlay >= 0 || tongue.size() > MaximumDryTongue
                            || (cell.waterfallPlane && !proveWaterfallApron)) return false;
                        for (int dir = 0; dir < 4; ++dir) {
                            const XY neighbor{at.first+dx[dir],at.second+dy[dir]};
                            const auto next = scene.cells.find(neighbor);
                            // A clipped repair window cannot prove the end
                            // of the flat patch. The map rim itself can.
                            if (next == scene.cells.end() && !OutsideMap(scene,neighbor)) return false;
                            if (next == scene.cells.end() || !flat(next->second)
                                || std::find(tongue.begin(),tongue.end(),neighbor) != tongue.end()) continue;
                            if (!inspected.insert(neighbor).second) return false;
                            tongue.push_back(neighbor);
                        }
                    }
                    const int target = toe.level;
                    staged = scene;
                    for (const auto at : tongue) staged.cells.at(at).level = target;
                    ++result.candidates;
                    if (!accept(staged)) return false;
                    DiagLog("DRY-HEIGHT-TONGUE cells=%zu at=%d,%d plane=%d",tongue.size(),high.first,high.second,target);
                    return true;
                };
                for (const auto& issue : current.issues) {
                    if (issue.code != "unpainted_height_edge" || result.candidates >= candidateBudget) continue;
                    const XY at{issue.x,issue.y};
                    const auto& cell = scene.cells.at(at);
                    for (int dir : {1,2}) {
                        const XY peer{at.first+dx[dir],at.second+dy[dir]};
                        const auto next = scene.cells.find(peer);
                        if (next == scene.cells.end() || !UnpaintedFlatEdge(shapes,cell,next->second)) continue;
                        changed = cell.level > next->second.level ? lowerTongue(at,next->second) : lowerTongue(peer,cell);
                        if (changed || result.candidates >= candidateBudget) break;
                    }
                    if (changed) break;
                }
                if (changed) continue;
                // A single low ground cell can survive cliff painting
                // inside a crest, including beside the lip of a native ramp.
                // Check the shared edge of the ramp, not its base level.
                const auto fillPocket = [&](XY at) {
                    const auto& cell = scene.cells.at(at);
                    if (cell.locked || cell.overlay >= 0 || cell.ramp || CellKind(scene, cell) != Kind::Ground
                        || (cell.waterfallPlane && !proveWaterfallApron)) return;
                    const int plane = cell.level + 4;
                    bool rampLip = false;
                    int rockNeighbors = 0;
                    for (int dir = 0; dir < 4; ++dir) {
                        const auto next = scene.cells.find({at.first + dx[dir], at.second + dy[dir]});
                        if (next == scene.cells.end()) return;
                        const auto& bank = next->second;
                        const auto kind = CellKind(scene, bank);
                        if (kind == Kind::Cliff || kind == Kind::Ramp) {
                            const auto* frame = FindFrame(shapes.at(bank.tile), bank.sub);
                            if (!frame) return;
                            // Native ramps include solid rock frames at
                            // their shoulder. Like an adjacent wall, such
                            // a frame can back a cap but is no walking exit.
                            if (kind == Kind::Cliff || frame->terrain == 15) {
                                if (frame->z != 4 || frame->ramp || bank.level != plane || ++rockNeighbors > 2) return;
                                continue;
                            }
                        }
                        if (kind != Kind::Ground && kind != Kind::Shore && kind != Kind::Ramp) return;
                        if (!Walkable(scene, bank)) return;
                        const int ramp = kind == Kind::Ramp ? SurfaceRamp(scene, bank) : bank.ramp;
                        if (ramp < 0 || ramp >= 19 || (kind != Kind::Ramp && ramp)
                            || RampEdgeLevels(bank.level, ramp, dir ^ 2) != std::pair{plane, plane}) return;
                        rampLip |= kind == Kind::Ramp;
                    }
                    if (rockNeighbors && !rampLip) return;
                    if (staged.cells.empty()) staged = scene;
                    staged.cells.at(at).level = plane;
                };
                staged = {};
                for (const auto& issue : current.issues) if (issue.code == "unpainted_height_edge") {
                    const XY at{issue.x, issue.y};
                    if (issue.expected < issue.actual) fillPocket(at);
                    else for (int dir : {1, 2}) {
                        const XY next{at.first + dx[dir], at.second + dy[dir]};
                        if (scene.cells.count(next)) fillPocket(next);
                    }
                }
                if (!staged.cells.empty()) {
                    ++result.candidates;
                    if (accept(staged)) continue;
                }
            }
            if(scope!=RepairScope::Cliffs && (current.Count("shore_lake_in_sea") || current.Count("shore_inland_back_chain"))) {
                ++result.candidates;staged=scene;
                if(RepairMisplacedShoreComponents(staged,&current) && accept(staged))continue;
            }
            if(scope!=RepairScope::Cliffs && current.Count("shore_sand_in_water")) {
                ++result.candidates;staged=scene;
                if(ClearShoreWaterSides(staged,&current) && accept(staged))continue;
            }
            if(scope!=RepairScope::Cliffs && current.Count("shore_land_side")) {
                ++result.candidates;staged=scene;
                if(FillShoreLandSides(staged,&current) && accept(staged))continue;
            }
            if(!loop.empty()) {
                ++result.candidates;
                if(StageReplacementImpl(scene,loop,{},staged,true))changed=accept(staged);
            }
            if(changed)continue;
            // If a coast/fall has replaced part of an ordinary 2x2 water
            // image, its surviving cells must become complete single-cell
            // water images. Reef variants are never discarded this way.
            const int fillTile = WaterFillTile(scene);
            // Compact a surviving shore strip without changing its wet/dry
            // cells. A fully overwritten beach side may leave only water;
            // that remnant is ordinary water, not a partial coastline image.
            for(const auto& p:current.pieces) {
                if(result.candidates>=candidateBudget)break;
                const auto& s=shapes.at(p.tile);
                if(p.complete || s.kind!=Kind::Shore)continue;
                std::map<XY,Frame> surviving;bool locked=false,allWet=true,allDry=true;
                for(const auto& f:s.frames) {
                    const XY at{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(at);
                    if(c==scene.cells.end() || c->second.tile!=p.tile || c->second.sub!=f.sub)continue;
                    surviving[at]=f;locked|=c->second.locked;allWet&=f.terrain==9 || f.terrain==10;allDry&=f.terrain==14;
                }
                if(locked || surviving.empty())continue;
                if((allWet && fillTile >= 0) || allDry) {
                    staged=scene;
                    for(const auto& f:surviving) {
                        auto& c=staged.cells[f.first];
                        c.tile=allDry?scene.beachTile:fillTile;c.sub=0;c.ramp=0;c.sand=allDry;
                    }
                    ++result.candidates;if(accept(staged)){changed=true;break;}
                }
                for(const auto& entry:shapes) {
                    if(result.candidates>=candidateBudget || changed)break;
                    const auto& shape=entry.second;if(shape.kind!=Kind::Shore || shape.frames.empty() || shape.slot>=41)continue;
                    std::set<XY> anchors;
                    for(const auto& own:surviving)for(const auto& f:shape.frames)
                        if(f.terrain==own.second.terrain)anchors.emplace(own.first.first-f.x,own.first.second-f.y);
                    for(const auto& at:anchors) {
                        int covered=0;bool fits=true;
                        for(const auto& f:shape.frames) {
                            const XY xy{at.first+f.x,at.second+f.y};const auto c=scene.cells.find(xy);if(c==scene.cells.end())continue;
                            const auto old=surviving.find(xy);
                            if(old==surviving.end() || old->second.terrain!=f.terrain || c->second.level!=p.datum+f.z){fits=false;break;}
                            ++covered;
                        }
                        if(!fits || covered!=static_cast<int>(surviving.size()))continue;
                        ++result.candidates;staged=scene;
                        for(const auto& f:shape.frames) {
                            auto c=staged.cells.find({at.first+f.x,at.second+f.y});if(c==staged.cells.end())continue;
                            c->second.tile=shape.tile;c->second.sub=f.sub;c->second.ramp=f.ramp;
                        }
                        if(accept(staged)){changed=true;break;}
                        if(result.candidates>=candidateBudget)break;
                    }
                    if(changed)break;
                }
                if(changed)break;
            }
            if(changed)continue;
            // Repack an unlocked fragment with the complete shores that
            // overwrite it, preserving its original wet/dry and height mask.
            // Existing object cells remain immutable transaction boundaries.
            if(scope!=RepairScope::Cliffs && fillTile >= 0)for(const auto& fragment:current.pieces) {
                if(fragment.complete || shapes.at(fragment.tile).kind!=Kind::Shore)continue;
                std::set<XY> broken;
                for(const auto& f:shapes.at(fragment.tile).frames)broken.emplace(fragment.x+f.x,fragment.y+f.y);
                std::vector<Placement> removed{fragment};std::map<XY,bool> region;bool locked=false;
                for(const auto& p:current.pieces) {
                    if(p.x==fragment.x && p.y==fragment.y && p.tile==fragment.tile)continue;
                    const auto& s=shapes.at(p.tile);if(s.kind!=Kind::Shore || p.datum!=fragment.datum)continue;
                    bool touches=false;for(const auto& f:s.frames)touches|=broken.count({p.x+f.x,p.y+f.y})!=0;
                    if(touches)removed.push_back(p);
                }
                if(removed.size()<2 || removed.size()>4)continue;
                for(const auto& p:removed)for(const auto& f:shapes.at(p.tile).frames) {
                    const XY xy{p.x+f.x,p.y+f.y};const auto c=scene.cells.find(xy);
                    if(c==scene.cells.end() || c->second.tile!=p.tile || c->second.sub!=f.sub)continue;
                    locked|=c->second.locked || c->second.ramp || c->second.level!=fragment.datum;
                    region[xy]=f.terrain==14;
                }
                if(locked || region.empty() || region.size()>32)continue;
                struct Cover {Placement piece;std::set<XY> cells;int rank;};std::vector<Cover> covers;
                std::set<std::tuple<int,int,int>> seen;
                for(const auto& entry:shapes) {
                    const auto& s=entry.second;if(s.kind!=Kind::Shore || s.slot>=41 || s.frames.empty())continue;
                    for(const auto& xy:region)for(const auto& pin:s.frames) {
                        const int ax=xy.first.first-pin.x,ay=xy.first.second-pin.y;
                        if(!seen.emplace(ax,ay,s.tile).second)continue;
                        Cover cover{{ax,ay,s.tile,fragment.datum,true},{},-static_cast<int>(s.frames.size())};bool fits=true;
                        for(const auto& f:s.frames) {
                            const XY at{ax+f.x,ay+f.y};const auto own=region.find(at);
                            if(own==region.end() || f.z || f.ramp || (f.terrain==14)!=own->second){fits=false;break;}
                            cover.cells.insert(at);
                        }
                        if(fits){if(ax==fragment.x && ay==fragment.y && s.tile==fragment.tile)cover.rank-=100;covers.push_back(std::move(cover));}
                    }
                }
                std::stable_sort(covers.begin(),covers.end(),[](const Cover&a,const Cover&b){return a.rank<b.rank;});
                std::set<XY> covered;std::vector<Placement> path;int budget=4096;bool repaired=false;
                const auto pack=[&](const auto& self)->void {
                    if(repaired || --budget<0 || result.candidates>=candidateBudget)return;
                    auto next=region.begin();while(next!=region.end() && covered.count(next->first))++next;
                    if(next==region.end()) {
                        ++result.candidates;
                        if(StageReplacementImpl(scene,removed,path,staged,true) && accept(staged))repaired=true;
                        return;
                    }
                    const auto at=next->first;
                    for(const auto& cover:covers) {
                        if(!cover.cells.count(at) || std::any_of(cover.cells.begin(),cover.cells.end(),[&](XY xy){return covered.count(xy)!=0;}))continue;
                        path.push_back(cover.piece);covered.insert(cover.cells.begin(),cover.cells.end());self(self);
                        if(repaired)return;
                        for(const auto& xy:cover.cells)covered.erase(xy);path.pop_back();
                        if(budget<0 || result.candidates>=candidateBudget)return;
                    }
                    covered.insert(at);self(self);covered.erase(at);
                };
                pack(pack);if(repaired){changed=true;break;}
            }
            if(changed)continue;
            bool partialWater=false;
            if(fillTile >= 0) {
                staged=scene;
                for(const auto& p:current.pieces) {
                    const auto& s=shapes.at(p.tile);
                    if(p.complete || s.kind!=Kind::Water || s.slot==7 || s.slot==8 || s.slot==14)continue;
                    for(const auto& f:s.frames) {
                        const XY at{p.x+f.x,p.y+f.y};const auto cell=scene.cells.find(at);
                        if(cell==scene.cells.end() || cell->second.locked || cell->second.tile!=p.tile || cell->second.sub!=f.sub)continue;
                        auto& target=staged.cells[at];
                        target.tile=fillTile;target.sub=0;target.ramp=0;partialWater=true;
                    }
                }
            }
            if(partialWater && result.candidates<candidateBudget) {
                ++result.candidates;changed=accept(staged);
            }
            if(changed)continue;
            std::map<Key,std::vector<int>> existingPorts;
            for(size_t id=0;id<current.pieces.size();++id) {
                const auto& p=current.pieces[id];if(!p.complete)continue;
                for(const auto& e:shapes.at(p.tile).ports)
                    existingPorts[{p.x+e.x,p.y+e.y,e.dir,e.side,p.datum+e.datum,e.domain}].push_back(static_cast<int>(id));
            }
            // A contour cut can be flattened while joining nearby ramps.
            // Remove its now unsupported cliff chain as complete images, only
            // when the real terrain heights and every other constraint still
            // validate. A genuine height boundary cannot pass this transaction.
            if(scope!=RepairScope::Shores && scene.surfaceRamps) {
                std::set<int> visited;
                for(const auto& issue:current.issues) {
                    if(result.candidates>=candidateBudget || changed)break;
                    if(issue.code!="cliff_port" || issue.piece<0 || visited.count(issue.piece))continue;
                    const auto& first=current.pieces[issue.piece];
                    if(shapes.at(first.tile).kind!=Kind::Cliff)continue;
                    std::vector<int> pending{issue.piece};visited.insert(issue.piece);
                    bool attached=false,complete=true;
                    for(size_t q=0;q<pending.size();++q) {
                        const auto& p=current.pieces[pending[q]];complete&=p.complete;
                        for(const auto& port:shapes.at(p.tile).ports) {
                            const auto linked=existingPorts.find({p.x+port.x+dx[port.dir],p.y+port.y+dy[port.dir],port.dir^2,port.side,p.datum+port.datum,port.domain});
                            if(linked==existingPorts.end())continue;
                            for(int id:linked->second) {
                                if(id==pending[q])continue;
                                if(shapes.at(current.pieces[id].tile).kind!=Kind::Cliff){attached=true;continue;}
                                if(visited.insert(id).second)pending.push_back(id);
                            }
                        }
                    }
                    if(attached || !complete || pending.size()>128)continue;
                    std::vector<Placement> removed;for(int id:pending)removed.push_back(current.pieces[id]);
                    ++result.candidates;
                    Snapshot cleared;
                    if(!StageReplacementImpl(scene,removed,{},cleared,false))continue;
                    staged=cleared;
                    if(accept(staged)){changed=true;break;}
                    std::set<XY> footprint;std::map<int,int> planes;
                    for(const auto& p:removed)for(const auto& f:shapes.at(p.tile).frames)footprint.emplace(p.x+f.x,p.y+f.y);
                    for(const auto& at:footprint)for(int direction=0;direction<4;++direction) {
                        const XY next{at.first+dx[direction],at.second+dy[direction]};
                        if(footprint.count(next))continue;
                        const auto n=scene.cells.find(next);if(n==scene.cells.end())continue;
                        const int ramp=SurfaceRamp(scene,n->second);if(ramp<0 || ramp>=19)continue;
                        for(int corner=0;corner<4;++corner)++planes[n->second.level+MapGenHills::Corners[ramp][corner]];
                    }
                    std::vector<std::pair<int,int>> ranked;
                    for(const auto& plane:planes)ranked.emplace_back(-plane.second,plane.first);
                    std::sort(ranked.begin(),ranked.end());
                    for(const auto& rank:ranked) {
                        if(result.candidates>=candidateBudget || changed)break;
                        const int level=rank.second;if(level<0 || level>12)continue;
                        bool valid=true;staged=cleared;
                        for(const auto& at:footprint) {
                            auto c=staged.cells.find(at);if(c==staged.cells.end())continue;
                            if(std::abs(c->second.level-level)>4){valid=false;break;}
                            c->second.level=level;
                        }
                        if(!valid)continue;
                        ++result.candidates;if(accept(staged)){changed=true;break;}
                    }
                    if(changed)break;
                }
            }
            if(changed)continue;
            const auto openCount=[&](const Placement& p,int excluded) {
                int count=0;
                for(const auto& e:shapes.at(p.tile).ports) {
                    const auto found=existingPorts.find({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.datum+e.datum,e.domain});
                    bool match=false;
                    if(found!=existingPorts.end())for(int id:found->second)match|=id!=excluded;
                    if(!match && scene.cells.count({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir]}))++count;
                }
                return count;
            };
            // Close a genuinely missing image before replacing good ones.
            // Every new port must match an existing terminal or leave the
            // actual map diamond; the shared transaction gate still applies.
            for(const auto& issue:current.issues) {
                if(result.candidates>=candidateBudget || changed)break;
                if((issue.code!="cliff_port" && issue.code!="shore_port") || issue.piece<0 || (scope==RepairScope::Cliffs && issue.code!="cliff_port") || (scope==RepairScope::Shores && issue.code!="shore_port"))continue;
                const auto& source=current.pieces[issue.piece];
                for(const auto& port:shapes.at(source.tile).ports) {
                    if(changed || result.candidates>=candidateBudget)break;
                    const auto domain=issue.code=="cliff_port"?Domain::Cliff:Domain::Shore;if(port.domain!=domain)continue;
                    const XY at{source.x+port.x+dx[port.dir],source.y+port.y+dy[port.dir]};
                    const auto match=existingPorts.find({at.first,at.second,port.dir^2,port.side,source.datum+port.datum,port.domain});
                    if(match!=existingPorts.end() || !scene.cells.count(at))continue;
                    for(const auto& entry:shapes) {
                        if(changed || result.candidates>=candidateBudget)break;
                        const auto& shape=entry.second;const auto kind=domain==Domain::Cliff?Kind::Cliff:Kind::Shore;
                        if(shape.kind!=kind || (kind==Kind::Shore && shape.slot>=41))continue;
                        for(const auto& e:shape.ports) {
                            if(changed || result.candidates>=candidateBudget)break;
                            if(e.domain!=domain || e.dir!=(port.dir^2) || e.side!=port.side)continue;
                            const Placement candidate{at.first-e.x,at.second-e.y,shape.tile,source.datum+port.datum-e.datum,true};
                            if(openCount(candidate,-1))continue;
                            ++result.candidates;
                            if(StageReplacementImpl(scene,{}, {candidate},staged,true) && accept(staged)){changed=true;break;}
                        }
                    }
                }
            }
            if(changed)continue;            std::map<XY,int> owner;
            for(size_t id=0;id<current.pieces.size();++id) {
                const auto& p=current.pieces[id];if(!p.complete)continue;
                for(const auto& f:shapes.at(p.tile).frames)if(scene.cells.count({p.x+f.x,p.y+f.y}))owner[{p.x+f.x,p.y+f.y}]=static_cast<int>(id);
            }
            const auto coupledRewrite=[&]() {
                // A shore-only rewrite cannot close a native cliff port.
                // Ignore unmatched shore edges tolerated by the audit when
                // all remaining hard failures are cliff ports.
                const bool onlyCliffPorts = std::all_of(current.issues.begin(), current.issues.end(), [](const Issue& issue) {
                    return !issue.hard || issue.code == "cliff_port";
                });
                const auto isLocked=[&](int id) {
                    const auto& p=current.pieces[id];
                    for(const auto& f:shapes.at(p.tile).frames){const auto c=scene.cells.find({p.x+f.x,p.y+f.y});if(c!=scene.cells.end() && c->second.locked)return true;}
                    return false;
                };
                int coupledWork=16000;struct End {int owner;Port port;};std::vector<End> pending;
                for(size_t id=0;id<current.pieces.size();++id) {
                    const auto& p=current.pieces[id];if(!p.complete)continue;
                    for(auto port:shapes.at(p.tile).ports) {
                        if(port.domain==Domain::WaterfallBody || ((scope==RepairScope::Cliffs || onlyCliffPorts) && port.domain!=Domain::Cliff) || (scope==RepairScope::Shores && port.domain!=Domain::Shore))continue;
                        port.x+=p.x;port.y+=p.y;port.datum+=p.datum;
                        if(!scene.cells.count({port.x+dx[port.dir],port.y+dy[port.dir]}))continue;
                        const auto found=existingPorts.find({port.x+dx[port.dir],port.y+dy[port.dir],port.dir^2,port.side,port.datum,port.domain});
                        if(found==existingPorts.end())pending.push_back({static_cast<int>(id),port});
                    }
                }
                for(size_t a=0;a<pending.size();++a)for(size_t b=a;b<pending.size();++b) {
                    if(coupledWork<=0)return false;const auto one=pending[a],two=pending[b];if(one.port.domain!=two.port.domain || one.port.datum!=two.port.datum
                        || std::abs(one.port.x-two.port.x)+std::abs(one.port.y-two.port.y)>10)continue;
                    const Kind kind=one.port.domain==Domain::Cliff?Kind::Cliff:Kind::Shore;
                    if(a==b && kind==Kind::Cliff)continue;
                    std::vector<int> blockers;
                    for(size_t id=0;id<current.pieces.size();++id) {
                        const auto& p=current.pieces[id];const auto& s=shapes.at(p.tile);
                        if(!p.complete || s.kind!=kind || p.datum!=one.port.datum || isLocked(static_cast<int>(id)) || (kind==Kind::Shore && s.slot>=41))continue;
                        if(std::abs(p.x-one.port.x)+std::abs(p.y-one.port.y)<=5 || std::abs(p.x-two.port.x)+std::abs(p.y-two.port.y)<=5)blockers.push_back(static_cast<int>(id));
                    }
                    std::stable_sort(blockers.begin(),blockers.end(),[&](int x,int y){
                        const auto distance=[&](int id){const auto& p=current.pieces[id];return (std::min)(std::abs(p.x-one.port.x)+std::abs(p.y-one.port.y),std::abs(p.x-two.port.x)+std::abs(p.y-two.port.y));};return distance(x)<distance(y);
                    });
                    if(blockers.size()>4)blockers.resize(4);
                    for(int blocker:blockers)for(int extent=0;extent<3;++extent) {
                        if(result.candidates>=candidateBudget)return false;
                        std::set<int> removedIds{blocker};
                        for(const auto& end:{one,two})if(shapes.at(current.pieces[end.owner].tile).kind==kind && !isLocked(end.owner))removedIds.insert(end.owner);
                        for(int round=0;round<extent;++round) {
                            const auto previous=removedIds;
                            for(int id:previous) {
                                const auto& p=current.pieces[id];for(const auto& e:shapes.at(p.tile).ports) {
                                    const auto found=existingPorts.find({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.datum+e.datum,e.domain});
                                    if(found!=existingPorts.end())for(int next:found->second)if(current.pieces[next].complete && shapes.at(current.pieces[next].tile).kind==kind && !isLocked(next))removedIds.insert(next);
                                }
                            }
                        }
                        std::vector<Placement> removed;std::set<XY> reusable;std::map<Key,Port> fixed;std::vector<Port> border;bool locked=false;
                        const auto addFixed=[&](Port e){fixed[{e.x,e.y,e.dir,e.side,e.datum,e.domain}]=e;};
                        for(const auto& end:{one,two})if(!removedIds.count(end.owner))addFixed(end.port);
                        for(int id:removedIds) {
                            const auto& p=current.pieces[id];const auto& s=shapes.at(p.tile);removed.push_back(p);
                            for(const auto& f:s.frames){const auto c=scene.cells.find({p.x+f.x,p.y+f.y});if(c!=scene.cells.end()){reusable.insert(c->first);locked|=c->second.locked;}}
                            for(auto e:s.ports) {
                                e.x+=p.x;e.y+=p.y;e.datum+=p.datum;
                                const auto found=existingPorts.find({e.x+dx[e.dir],e.y+dy[e.dir],e.dir^2,e.side,e.datum,e.domain});
                                if(found!=existingPorts.end())for(int next:found->second)if(!removedIds.count(next)) {e.x+=dx[e.dir];e.y+=dy[e.dir];e.dir^=2;addFixed(e);break;}
                                if(found==existingPorts.end() && scene.cells.count({e.x,e.y}) && !scene.cells.count({e.x+dx[e.dir],e.y+dy[e.dir]})){e.x+=dx[e.dir];e.y+=dy[e.dir];e.dir^=2;border.push_back(e);}
                            }
                        }
                        if((fixed.size()==1 || fixed.size()==3) && !border.empty())addFixed(border.front());
                        if(locked || (fixed.size()!=2 && fixed.size()!=4))continue;
                        std::vector<Port> ends;for(const auto& entry:fixed)ends.push_back(entry.second);
                        std::vector<int> palette;std::set<std::vector<int>> geometries;
                        for(const auto& entry:shapes) {
                            const auto& s=entry.second;if(s.kind!=kind || s.ports.size()!=2 || s.frames.empty() || (kind==Kind::Shore && s.slot>=41))continue;
                            std::vector<int> key;for(const auto& p:s.ports){key.push_back(p.x);key.push_back(p.y);key.push_back(p.dir);key.push_back(p.side);}
                            for(const auto& f:s.frames){key.push_back(f.x);key.push_back(f.y);key.push_back(f.z);if(kind==Kind::Shore)key.push_back(f.terrain);}
                            if(geometries.insert(key).second)palette.push_back(entry.first);
                        }
                        int left=ends.front().x,right=left,top=ends.front().y,bottom=top;
                        for(const auto& e:ends){left=(std::min)(left,e.x);right=(std::max)(right,e.x);top=(std::min)(top,e.y);bottom=(std::max)(bottom,e.y);}
                        for(const auto& xy:reusable){left=(std::min)(left,xy.first);right=(std::max)(right,xy.first);top=(std::min)(top,xy.second);bottom=(std::max)(bottom,xy.second);}
                        left-=2;right+=2;top-=2;bottom+=2;int total=1000;std::set<XY> occupied;std::vector<Placement> combined;
                        const auto trace=[&](Port start,Port goal,const std::function<bool(const std::vector<Placement>&)>& complete) {
                            using PKey=std::tuple<int,int,int,int>;const auto key=[](const Port& p){return PKey{p.x,p.y,p.dir,p.side};};
                            const auto fits=[&](int tile,int ax,int ay) {
                                bool inside=false;for(const auto& f:shapes.at(tile).frames) {
                                    const XY xy{ax+f.x,ay+f.y};const auto c=scene.cells.find(xy);if(c==scene.cells.end())continue;inside=true;
                                    if(xy.first<left || xy.first>right || xy.second<top || xy.second>bottom || occupied.count(xy) || c->second.locked || c->second.ramp
                                        || (!reusable.count(xy) && ((CellKind(scene,c->second)!=Kind::Ground && !(kind==Kind::Shore && OrdinaryWater(scene,c->second))) || std::abs(c->second.level-one.port.datum-f.z)>4)))return false;
                                }return inside;
                            };
                            const auto advance=[&](const Shape& s,int incoming,int ax,int ay){auto p=s.ports[incoming^1];p.x+=ax+dx[p.dir];p.y+=ay+dy[p.dir];p.dir^=2;return p;};
                            std::map<PKey,int> distance;std::vector<Port> queue{goal};distance[key(goal)]=0;
                            for(size_t q=0;q<queue.size();++q) {
                                if(--coupledWork<=0)return false;const auto at=queue[q];const int cost=distance.at(key(at));if(cost>=10)continue;
                                for(int tile:palette)for(int in=0;in<2;++in){const auto& s=shapes.at(tile);const auto& out=s.ports[in^1];if(out.dir!=(at.dir^2) || out.side!=at.side)continue;
                                    const int ax=at.x+dx[at.dir]-out.x,ay=at.y+dy[at.dir]-out.y;if(!fits(tile,ax,ay))continue;auto before=s.ports[in];before.x+=ax;before.y+=ay;if(distance.emplace(key(before),cost+1).second)queue.push_back(before);}
                            }
                            const auto first=distance.find(key(start));if(first==distance.end())return false;
                            std::vector<Placement> path;std::set<PKey> visited;int local=180;bool joined=false;
                            const auto walk=[&](const auto& self,Port at,int depth,int limit)->void {
                                if(joined || --coupledWork<0 || --local<0 || --total<0 || result.candidates>=candidateBudget)return;
                                if(key(at)==key(goal)){joined=complete(path);return;}
                                const auto d=distance.find(key(at));if(d==distance.end() || depth+d->second>limit || !visited.insert(key(at)).second)return;
                                struct Choice {int cost,tile,in,x,y;};std::vector<Choice> choices;
                                for(int tile:palette)for(int in=0;in<2;++in){const auto& s=shapes.at(tile);const auto& e=s.ports[in];if(e.dir!=at.dir || e.side!=at.side)continue;
                                    const int ax=at.x-e.x,ay=at.y-e.y;if(!fits(tile,ax,ay))continue;const auto next=advance(s,in,ax,ay);const auto cost=distance.find(key(next));if(cost!=distance.end() && depth+1+cost->second<=limit)choices.push_back({cost->second,tile,in,ax,ay});}
                                std::stable_sort(choices.begin(),choices.end(),[](const Choice& x,const Choice& y){return x.cost<y.cost;});
                                for(const auto& choice:choices){const auto& s=shapes.at(choice.tile);path.push_back({choice.x,choice.y,choice.tile,one.port.datum,true});std::vector<XY> used;
                                    for(const auto& f:s.frames){const XY xy{choice.x+f.x,choice.y+f.y};if(scene.cells.count(xy)){occupied.insert(xy);used.push_back(xy);}}
                                    self(self,advance(s,choice.in,choice.x,choice.y),depth+1,limit);if(joined)return;path.pop_back();for(const auto& xy:used)occupied.erase(xy);if(total<0 || local<0)break;}
                                visited.erase(key(at));
                            };
                            for(int limit=first->second;limit<=10 && local>0 && total>0 && !joined;++limit)walk(walk,start,0,limit);
                            return joined;
                        };
                        const auto incoming=[](Port p){p.x+=dx[p.dir];p.y+=dy[p.dir];p.dir^=2;return p;};
                        const auto commit=[&](const std::vector<Placement>& tail) {
                            auto added=combined;added.insert(added.end(),tail.begin(),tail.end());++result.candidates;
                            if(!StageReplacementImpl(scene,removed,added,staged,true))return false;
                            if(kind==Kind::Cliff) {
                                struct Segment {double ax,ay,vx,vy,sign;int low;};std::vector<Segment> segments;
                                const auto segment=[&](const Placement& p) {
                                    const auto& s=shapes.at(p.tile);if(s.kind!=Kind::Cliff || s.ports.size()!=2)return;
                                    const auto& a=s.ports[0];const auto& b=s.ports[1];
                                    const double ax=p.x+a.x+0.5*dx[a.dir],ay=p.y+a.y+0.5*dy[a.dir],vx=p.x+b.x+0.5*dx[b.dir]-ax,vy=p.y+b.y+0.5*dy[b.dir]-ay;
                                    const int hx=a.dir%2?0:(a.side==1?-1:1),hy=a.dir%2?(a.side==1?-1:1):0;
                                    if(vx*vx+vy*vy>0)segments.push_back({ax,ay,vx,vy,vx*hy-vy*hx,p.datum});
                                };
                                for(const auto& p:added)segment(p);
                                for(size_t id=0;id<current.pieces.size();++id)if(!removedIds.count(static_cast<int>(id))) {
                                    const auto& p=current.pieces[id];if(p.complete && p.x>=left-3 && p.x<=right+3 && p.y>=top-3 && p.y<=bottom+3)segment(p);
                                }
                                std::set<XY> ground=reusable;
                                for(const auto& p:added)for(const auto& f:shapes.at(p.tile).frames)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx)ground.emplace(p.x+f.x+xx,p.y+f.y+yy);
                                for(const auto& xy:ground) {
                                    const auto found=staged.cells.find(xy);if(found==staged.cells.end())continue;auto& c=found->second;
                                    if(c.locked || c.ramp || CellKind(staged,c)!=Kind::Ground)continue;
                                    double best=4.01;int level=c.level;bool ambiguous=false;
                                    for(const auto& s:segments) {
                                        if(c.level!=s.low && c.level!=s.low+4)continue;const double len=s.vx*s.vx+s.vy*s.vy;
                                        const double t=(std::max)(0.0,(std::min)(1.0,((xy.first-s.ax)*s.vx+(xy.second-s.ay)*s.vy)/len));
                                        const double qx=xy.first-s.ax-t*s.vx,qy=xy.second-s.ay-t*s.vy,distance=qx*qx+qy*qy,cross=s.vx*(xy.second-s.ay)-s.vy*(xy.first-s.ax);
                                        if(std::abs(cross)<1e-6 || distance>best+1e-6)continue;const int expected=s.low+(cross*s.sign>0?4:0);
                                        if(distance<best-1e-6){best=distance;level=expected;ambiguous=false;}else if(level!=expected)ambiguous=true;
                                    }
                                    if(best<=4 && !ambiguous)c.level=level;
                                }
                            }
                            return accept(staged);
                        };
                        for(size_t partner=1;partner<ends.size();++partner) {
                            std::vector<Port> rest;for(size_t k=1;k<ends.size();++k)if(k!=partner)rest.push_back(ends[k]);
                            if(trace(incoming(ends[0]),ends[partner],[&](const std::vector<Placement>& path){combined=path;if(rest.empty())return commit({});return trace(incoming(rest[0]),rest[1],commit);}))return true;
                            if(total<=0 || result.candidates>=candidateBudget)break;
                        }
                    }
                }
                return false;
            };            const auto splitImage=[&](const Placement& old,int excluded) {
                const auto& oldShape=shapes.at(old.tile);std::set<XY> reusable,occupied;std::vector<Placement> removed{old};std::set<int> excludedIds{excluded};
                // Two independent clipped border images can compete for the
                // same narrow continuation. Move them in one transaction.
                if(oldShape.kind==Kind::Shore)for(size_t id=0;id<current.pieces.size();++id) {
                    const auto& p=current.pieces[id];const auto& s=shapes.at(p.tile);
                    if(static_cast<int>(id)==excluded || !p.complete || s.kind!=oldShape.kind || s.slot>=41 || std::abs(p.x-old.x)>4 || std::abs(p.y-old.y)>4)continue;
                    bool border=false,locked=false;
                    for(const auto& e:s.ports)border|=!scene.cells.count({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir]});
                    for(const auto& f:s.frames){const auto c=scene.cells.find({p.x+f.x,p.y+f.y});if(c!=scene.cells.end())locked|=c->second.locked;}
                    if(border && !locked){removed.push_back(p);excludedIds.insert(static_cast<int>(id));}
                }
                for(const auto& p:removed)for(const auto& f:shapes.at(p.tile).frames)if(scene.cells.count({p.x+f.x,p.y+f.y}))reusable.emplace(p.x+f.x,p.y+f.y);
                std::vector<int> palette;std::set<std::vector<int>> geometries;
                for(const auto& entry:shapes) {
                    const auto& s=entry.second;if(s.kind!=oldShape.kind || s.ports.size()!=2 || s.frames.empty() || (s.kind==Kind::Shore && s.slot>=41))continue;
                    std::vector<int> key;for(const auto& p:s.ports){key.push_back(p.x);key.push_back(p.y);key.push_back(p.dir);key.push_back(p.side);}
                    for(const auto& f:s.frames){key.push_back(f.x);key.push_back(f.y);key.push_back(f.z);if(s.kind==Kind::Shore)key.push_back(f.terrain);}
                    if(geometries.insert(key).second)palette.push_back(entry.first);
                }
                std::vector<Placement> path;const int depthLimit=oldShape.kind==Kind::Shore?5:3,margin=oldShape.kind==Kind::Shore?4:2;int nodes=oldShape.kind==Kind::Shore?1600:500;bool joined=false;
                const auto walk=[&](const auto& self,Port input)->void {
                    if(joined || --nodes<0 || result.candidates>=candidateBudget || path.size()>=static_cast<size_t>(depthLimit))return;
                    for(int tile:palette)for(size_t incoming=0;incoming<2;++incoming) {
                        const auto& s=shapes.at(tile);const auto& e=s.ports[incoming];
                        if(e.dir!=input.dir || e.side!=input.side || e.domain!=input.domain)continue;
                        Placement candidate{input.x-e.x,input.y-e.y,tile,input.datum-e.datum,true};
                        bool fits=true,inside=false;std::vector<XY> cells;
                        for(const auto& f:s.frames) {
                            const XY xy{candidate.x+f.x,candidate.y+f.y};const auto c=scene.cells.find(xy);if(c==scene.cells.end())continue;
                            inside=true;
                            if(c->second.locked || occupied.count(xy) || std::abs(xy.first-old.x)>oldShape.width+margin || std::abs(xy.second-old.y)>oldShape.height+margin
                                || (!reusable.count(xy) && ((CellKind(scene,c->second)!=Kind::Ground && !(s.kind==Kind::Shore && OrdinaryWater(scene,c->second))) || c->second.ramp || std::abs(c->second.level-candidate.datum-f.z)>4))){fits=false;break;}
                            cells.push_back(xy);
                        }
                        if(!fits || !inside)continue;
                        path.push_back(candidate);for(const auto& xy:cells)occupied.insert(xy);
                        const auto& out=s.ports[incoming^1];Port next=out;next.x+=candidate.x+dx[out.dir];next.y+=candidate.y+dy[out.dir];next.dir^=2;next.datum+=candidate.datum;
                        const auto match=existingPorts.find({next.x,next.y,next.dir,next.side,next.datum,next.domain});bool closes=!scene.cells.count({next.x,next.y});
                        if(match!=existingPorts.end())for(int id:match->second)closes|=!excludedIds.count(id);
                        if(closes) {
                            ++result.candidates;
                            if(StageReplacementImpl(scene,removed,path,staged,true) && accept(staged)){joined=true;return;}
                        } else self(self,next);
                        if(joined)return;path.pop_back();for(const auto& xy:cells)occupied.erase(xy);
                        if(nodes<0 || result.candidates>=candidateBudget)return;
                    }
                };
                for(const auto& end:oldShape.ports) {
                    Port input=end;input.x+=old.x;input.y+=old.y;input.datum+=old.datum;walk(walk,input);if(joined)break;
                }
                return joined;
            };            const int simpleLimit=(std::min)(candidateBudget,result.candidates+(candidateBudget-result.candidates)/2+1);
            std::vector<std::pair<Placement,int>> splitCandidates;
            std::set<int> tried;
            for(const auto& i:current.issues) {
                if(result.candidates>=simpleLimit)break;
                if((i.code!="cliff_port" && i.code!="shore_port") || i.piece<0 || (scope==RepairScope::Cliffs && i.code!="cliff_port") || (scope==RepairScope::Shores && i.code!="shore_port"))continue;
                // An image can have no open ports of its own yet occupy the
                // neighbour's required terminal, especially at the map edge.
                std::vector<int> related{i.piece};const auto& broken=current.pieces[i.piece];
                for(const auto& e:shapes.at(broken.tile).ports) {
                    const auto found=owner.find({broken.x+e.x+dx[e.dir],broken.y+e.y+dy[e.dir]});
                    if(found!=owner.end() && found->second!=i.piece)related.push_back(found->second);
                }
                for(int source:related) {
                if(!tried.insert(source).second)continue;
                const auto old=current.pieces[source];const auto oldKind=shapes.at(old.tile).kind;
                if(!old.complete || (oldKind!=Kind::Cliff && oldKind!=Kind::Shore) || (scope==RepairScope::Cliffs && oldKind!=Kind::Cliff) || (scope==RepairScope::Shores && oldKind!=Kind::Shore))continue;
                const int previousOpen=openCount(old,source);
                bool waterfallJoin=false;
                if(oldKind==Kind::Cliff)for(const auto& p:current.pieces) {
                    const auto& s=shapes.at(p.tile);
                    if(s.kind==Kind::Waterfall && (s.slot==1 || s.slot==4) && p.datum==old.datum
                        && std::abs(p.x-i.x)+std::abs(p.y-i.y)<=12)waterfallJoin=true;
                }
                for(const auto& s:shapes) {
                    if(result.candidates>=simpleLimit)break;
                    if(s.second.kind!=oldKind || s.first==old.tile)continue;
                    // Landmark shores belong to the planner with its 45-cell
                    // spacing quota, not to a local defect substitution.
                    if(oldKind==Kind::Shore && s.second.slot>=41)continue;
                    std::set<XY> anchors{{old.x,old.y}};
                    // Align either old endpoint as well as the anchor. This
                    // can replace a narrow straight with a wide diagonal
                    // without moving its already-correct neighbour.
                    for(const auto& a:shapes.at(old.tile).ports)for(const auto& b:s.second.ports)
                        if(a.dir==b.dir && a.side==b.side && a.domain==b.domain && a.datum==b.datum)
                            anchors.emplace(old.x+a.x-b.x,old.y+a.y-b.y);
                    for(const auto& at:anchors) {
                        if(result.candidates>=simpleLimit)break;
                        const Placement candidate{at.first,at.second,s.first,old.datum,true};
                        const int nextOpen=openCount(candidate,source);
                        if(nextOpen>previousOpen || (nextOpen==previousOpen && source==i.piece))continue;
                        ++result.candidates;
                        if(StageReplacementImpl(scene,{old},{candidate},staged,true) && accept(staged,waterfallJoin)){changed=true;break;}
                    }
                    if(changed)break;
                }
                splitCandidates.emplace_back(old,source);
                if(changed)break;
                }
                if(changed)break;
            }
            if(!changed && result.candidates<candidateBudget)changed=coupledRewrite();
            if(!changed)for(const auto& candidate:splitCandidates){if(result.candidates>=candidateBudget)break;if(splitImage(candidate.first,candidate.second)){changed=true;break;}}
            if(!changed)break;
        }
        result.budgetExhausted=result.candidates>=candidateBudget || (result.accepted>=commitBudget && result.after.HardErrors()>0);
        return result;
    }
}

MapGenConnections::Snapshot RandomMapGenerator::CaptureTerrainCatalogue() const
{
    using namespace MapGenConnections;
    Snapshot scene;
    if (activeTerrainCatalogue_) {
        scene = *activeTerrainCatalogue_;
        scene.baseLevel = baseLevel_;
        scene.mapWidth = size_.mapWidth;
        scene.mapHeight = size_.mapHeight;
        scene.localSize = size_.LocalBounds();
        return scene;
    }
    scene.beachTile = greenTileIndex_ >= 0 ? greenTileIndex_ : 0;
    scene.baseLevel = baseLevel_;
    scene.mapWidth = size_.mapWidth;
    scene.mapHeight = size_.mapHeight;
    scene.localSize = size_.LocalBounds();
    if (!cellSlots_) return scene;
    const auto add=[&](int tile,Kind kind,int slot,int family=-1) {
        if(tile<0)return;
        Shape s;s.tile=tile;s.kind=kind;s.slot=slot;s.family=family;s.ports=PortsFor(kind,slot,family);
        s.snowShoreArt = kind==Kind::Shore && slot>=41 && config_.theater!=0;
        const auto* a=TileCellAttrAt(tile,0);
        if(a && a->cellsInX>0 && a->cellsInY>0) {
            s.width=a->cellsInX;s.height=a->cellsInY;
            for(int sub=0;sub<s.width*s.height;++sub) {
                const auto* f=TileCellAttrAt(tile,sub);if(f && f->hasFrame)
                    s.frames.push_back({sub%s.width,sub/s.width,sub,f->heightOffset,f->rampType,f->terrainType});
            }
        }
        scene.shapes[tile]=std::move(s);
    };
    for(int slot=1;slot<=40;++slot)if(shoreTileIndex_>=0)add(shoreTileIndex_+slot-1,Kind::Cliff,slot);
    for(int slot=1;slot<=28;++slot)if(waterCliffsIndex_>=0)add(waterCliffsIndex_+slot-1,Kind::WaterCliff,slot);
    for(int slot=1;slot<=42;++slot)if(shorePieces_>=0)add(shorePieces_+slot-1,Kind::Shore,slot);
    for(int slot=1;slot<=2;++slot)if(waterBridgeIndex_>=0)add(waterBridgeIndex_+slot-1,Kind::WaterBridge,slot);
    for(int slot=1;slot<=10;++slot)if(slopeSetPiecesIndex_>=0)add(slopeSetPiecesIndex_+slot-1,Kind::Ramp,slot);
    for(int family=0;family<4;++family)if(waterFamily4Base_[family]>=0)
        for(int slot=1;slot<=4;++slot)add(waterFamily4Base_[family]+slot-1,Kind::Waterfall,slot,family);
    for(int slot=1;slot<=14;++slot)if(waterTileIndex_>=0)add(waterTileIndex_+slot-1,Kind::Water,slot);
    for(const auto& h:MapGenWoodBridges::Heads)if(woodBridgeSetIndex_>=0)add(woodBridgeSetIndex_+h.slot-1,Kind::HighBridge,h.slot);
    if (bridgeSetIndex_ >= 0) for (const int slot : {1,2,3,4,5,6,7,12}) {
        const int tile = bridgeSetIndex_ + slot - 1;
        if (!TileCellHasFrame(tile,0)) continue;
        add(tile,Kind::HighBridge,slot);
        scene.shapes[tile].pavedBridge = true;
    }
    const auto roadShape = [&](int tile) {
        Shape s;s.tile=tile;
        const auto* a=TileCellAttrAt(tile,0);
        if (!a) return s;
        s.width=a->cellsInX;s.height=a->cellsInY;
        for(int sub=0;sub<s.width*s.height;++sub) {
            const auto* f=TileCellAttrAt(tile,sub);
            if(f && f->hasFrame)s.frames.push_back({sub%s.width,sub/s.width,sub,f->heightOffset,f->rampType,f->terrainType});
        }
        return s;
    };
    for(const auto& art:MapGenRoads::Catalogue(dirtRoadCurveIndex_,dirtRoadStraightIndex_,dirtRoadSlopesIndex_,dirtRoadJunctionIndex_)) {
        auto s = roadShape(art.tile);
        for(const auto& p:art.ports)s.ports.push_back({p.x,p.y,p.dir,1,p.z});
        if(!s.frames.empty())scene.roadShapes[art.tile]=std::move(s);
    }
    for (const auto& piece : MapGenHighways::Pieces) {
        const int tile = MapGenHighways::TileFor(piece,pavedRoadsIndex_,pavedRoadEndsIndex_,pavedRoadSlopesIndex_);
        auto s = roadShape(tile);
        if (s.frames.empty()) continue;
        // Road shapes keep the paved catalogue entry for the centerline audit.
        s.family = static_cast<int>(piece.family);
        s.slot = static_cast<int>(&piece - MapGenHighways::Pieces);
        s.straightPavement = piece.family == MapGenHighways::Family::Road && piece.slot < 2;
        for (int i=0;i<piece.roadCount;++i) {
            const auto& p = piece.road[i];
            for (int lane=-1;lane<=1;++lane)
                s.ports.push_back({p.x+std::abs(MapGenRoads::DY[p.direction])*lane,
                    p.y+std::abs(MapGenRoads::DX[p.direction])*lane,p.direction,1,p.rise,Domain::Cliff,true});
        }
        for (int i=0;i<piece.trailCount;++i) {
            const auto& p = piece.trail[i];
            s.ports.push_back({p.x,p.y,p.direction,1,p.rise});
        }
        scene.roadShapes[tile] = std::move(s);
    }
    uint64_t surfaceHash=14695981039346656037ULL;
    for(const auto& shape:scene.shapes){surfaceHash^=shape.first;surfaceHash*=1099511628211ULL;}
    for(const auto& tile:tileCellAttrs_) {
        surfaceHash^=tile.size();surfaceHash*=1099511628211ULL;
        for(const auto& f:tile){surfaceHash^=f.hasFrame+(f.rampType<<8)+(f.terrainType<<16);surfaceHash*=1099511628211ULL;}
    }
    if(!hillSurfaceMetadata_ || !surfaceTerrainMetadata_ || hillSurfaceMetadataHash_!=surfaceHash) {
        auto ramps=std::make_shared<SurfaceRamps>();
        auto terrains=std::make_shared<SurfaceTerrains>();
        for(size_t tile=0;tile<tileCellAttrs_.size();++tile) {
            if(scene.shapes.count(static_cast<int>(tile)))continue;
            const auto& frames=tileCellAttrs_[tile];
            for(size_t sub=0;sub<frames.size();++sub)if(frames[sub].hasFrame) {
                const auto key=std::make_pair(static_cast<int>(tile),static_cast<int>(sub));
                (*terrains)[key]=frames[sub].terrainType;
                if(frames[sub].terrainType!=15 && frames[sub].rampType<19)(*ramps)[key]=frames[sub].rampType;
            }
        }
        (*ramps)[{65535,0}]=(*ramps)[{-1,0}]=0;
        ramps->IndexCommonFrames();
        terrains->IndexCommonFrames();
        hillSurfaceMetadata_=std::move(ramps);surfaceTerrainMetadata_=std::move(terrains);hillSurfaceMetadataHash_=surfaceHash;
    }
    scene.surfaceRamps=hillSurfaceMetadata_;scene.surfaceTerrains=surfaceTerrainMetadata_;
    if (!groundTypes_.empty()) {
        scene.wheelLandMask = 0;
        for (size_t land = 0; land < groundTypes_.size(); ++land)
            if (groundTypes_[land].cost[2] > 0.01f) scene.wheelLandMask |= 1u << land;
    }
    scene.wheelBlockedOverlays.reserve(overlayTypes_.size());
    for (const auto& overlay : overlayTypes_)
        scene.wheelBlockedOverlays.push_back(overlay.wall || overlay.isARock || GroundTypeFor(overlay.landType).cost[2] == 0.0f);
    return scene;
}

MapGenConnections::Snapshot RandomMapGenerator::CaptureTerrainConnections(bool reservePrimaryIslandCliffs, bool reserveStarts) const
{
    using namespace MapGenConnections;
    auto scene = CaptureTerrainCatalogue();
    if (!cellSlots_) return scene;
    std::set<XY> objects;for(const auto& o:terrainObjects_)objects.emplace(o.coords.X,o.coords.Y);
    std::set<XY> foundations;
    TerrainCells::Entries cells;
    const auto coordinates = [](const MapCell* cell) -> XY {
        return {static_cast<int16_t>(cell->MapCoords&0xffff),
            static_cast<int16_t>(static_cast<uint32_t>(cell->MapCoords)>>16)};
    };
    const bool needLayout = terrainCaptureOrder_.empty();
    if (needLayout) {
        terrainCaptureOrder_.reserve(cellCount_);
        CellIterator it;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while (const auto* cell = it.Next()) terrainCaptureOrder_.push_back(cell);
        std::sort(terrainCaptureOrder_.begin(),terrainCaptureOrder_.end(),[&](const MapCell* first, const MapCell* last) {
            return coordinates(first) < coordinates(last);
        });
    }
    cells.reserve(terrainCaptureOrder_.size());
    // The cell order and these reservations all use (x,y) order. Advance
    // each cursor at most once per reserved position while taking a scene.
    const auto membership = [](const std::set<XY>& positions) {
        return [next=positions.begin(),end=positions.end()](XY at) mutable {
            while (next!=end && *next<at) ++next;
            return next!=end && *next==at;
        };
    };
    auto hasObject = membership(objects);
    auto hasHighway = membership(highwayTerrainReservation_);
    auto hasIslandApproach = membership(islandBridgeReservations_);
    auto hasTravelRoute = membership(protectedLandRouteCells_);
    for (const auto* c : terrainCaptureOrder_) {
        const XY at = coordinates(c);
        const size_t mark=static_cast<size_t>(at.first+size_.workSide*at.second);
        const int decoration = mark < decorativeTerrain_.size() ? decorativeTerrain_[mark] : 0;
        const bool road = IsDirtRoadTile(c) || IsPavedRoadTile(c) || IsPavedRoadEndTile(c);
        const bool reservedForTerrain = c->OverlayTypeIndex >= 0
            || IsHighWoodBridgeClearance(at.first,at.second) || IsWoodBridgeLanding(at.first,at.second)
            || (c->AltFlags & AltCellFlags_ContainsBuilding) || hasObject(at) || road
            || (reserveStarts && IsStartClearArea(at.first,at.second)) || hasHighway(at)
            || (protectInlandShoreApproaches_ && hasIslandApproach(at))
            || (reservePrimaryIslandCliffs && IsPrimaryIslandReliefReserved(at.first,at.second));
        const bool reservedForSea = mark < islandSeaLanes_.size() && islandSeaLanes_[mark];
        const bool reservedForTravel = hasTravelRoute(at);
        const bool builtIsland = IsBuiltIslandMark(decoration)
            || (!playableLakeIslands_.empty() && offshoreIslandFloors_.count(at));
        cells.push_back({at, {c->IsoTileTypeIndex,c->Height,c->Level,c->SlopeIndex,
            reservedForTerrain || reservedForSea || reservedForTravel, IsGreenGroundTile(c),
            (decoration & 8) != 0, c->OverlayTypeIndex, c->OverlayData, builtIsland,
            reservedForSea && !reservedForTerrain && !reservedForTravel,
            reservedForTravel && !reservedForTerrain && !reservedForSea}});
        if(c->AltFlags&AltCellFlags_ContainsBuilding)foundations.insert(at);
    }
    if (needLayout) {
        scene.cells.Assign(std::move(cells));
        terrainCaptureLayout_ = scene.cells.Layout();
    } else {
        scene.cells.AssignInLayout(std::move(cells),terrainCaptureLayout_);
    }
    if (!objects.empty()) scene.terrainObjects = std::make_shared<const std::set<XY>>(std::move(objects));
    if (reserveStarts) for (const auto& start : startingPoints_)
        scene.startingPoints.emplace_back(start.coords.X, start.coords.Y);
    if (reserveStarts && startAreaMask_.empty()) for (const auto& start : startingPoints_)
        for (int dy = -kStartClearOuter; dy <= kStartClearOuter + 1; ++dy)
            for (int dx = -kStartClearOuter; dx <= kStartClearOuter + 1; ++dx)
            {
                const auto at = scene.cells.find({start.coords.X + dx, start.coords.Y + dy});
                if (at != scene.cells.end()) at->second.locked = true;
            }
    while(!foundations.empty()) {
        std::vector<XY> group{*foundations.begin()};foundations.erase(foundations.begin());
        for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
            constexpr int ox[4]={0,1,0,-1},oy[4]={-1,0,1,0};
            const XY at{group[q].first+ox[d],group[q].second+oy[d]};if(foundations.erase(at))group.push_back(at);
        }
        scene.foundations.push_back(std::move(group));
    }
    for (const auto& structure : structures_)
        if (structure.purpose == MapStructurePurpose::BridgeRepair)
            scene.bridgeRepairHuts.emplace_back(structure.coords.X, structure.coords.Y);
    return scene;
}

MapGenConnections::Audit RandomMapGenerator::AuditTerrainConnections(const char* phase) const
{
    return AuditTerrainConnections(CaptureTerrainConnections(), phase);
}

// Check just the cells that define an accepted bank. The catalogue shares the
// loaded TMP shapes. A named boundary costs O(protected cells) and can point
// to the first writer before the next subsystem builds on its result.
MapGenConnections::Issue RandomMapGenerator::CheckPlannedContours(const char* stage,const MapGenConnections::Snapshot* draft) const
{
    using namespace MapGenConnections;
#if RMG_DEV
    // Also capture stages without recorded patches: a later writer can
    // create an entirely new bank on what used to be open water or land.
    // Only capture committed live geometry, never speculative road drafts.
    if (stage && !draft) {
        char requested[96]{};
        const auto length=GetEnvironmentVariableA("RMG_CAPTURE_CONTOUR_STAGE",requested,sizeof(requested));
        if (length && length<sizeof(requested) && (std::string_view(requested)==stage || std::string_view(requested)=="all")) {
            const std::string name(stage);
            const std::wstring prefix=L"contour-"+std::wstring(name.begin(),name.end())+L"-r"+std::to_wstring(regionStageAttempt_)+L"-";
            SaveContourStage(prefix);
        }
    }
#endif
    if(earlyContourPatches_.empty()) return {};
    // A local road draft contains only its construction window. Read the
    // rest from the live map so two successive edits cannot each consume
    // the last support on the assumption that the other side is intact.
    std::optional<Snapshot> catalogue;
    if(!draft) catalogue.emplace(CaptureTerrainCatalogue());
    const auto& scene=draft ? *draft : *catalogue;
    auto issue=CheckContourSupport(scene,earlyContourPatches_,[&](XY at)->std::optional<Cell> {
        if(draft) {
            const auto edited=draft->cells.find(at);
            if(edited!=draft->cells.end()) return edited->second;
        }
        const auto* cell=GetCellAt(at.first,at.second);
        if(!cell) return {};
        return Cell{cell->IsoTileTypeIndex,cell->Height,cell->Level+scene.baseLevel-baseLevel_,cell->SlopeIndex};
    });
    if(stage && !issue.code.empty()) DiagLog("CONTOUR-PLAN lost stage=%s at=%d,%d retained=%d required=%d",
        stage,issue.x,issue.y,issue.actual,issue.expected);
    return issue;
}

MapGenConnections::Audit RandomMapGenerator::AuditTerrainConnections(
    const MapGenConnections::Snapshot& scene, const char* phase) const
{
    std::optional<MapGenConnections::Audit> proof{MapGenConnections::Check(scene)};
    auto& audit = *proof;
    const auto contour=MapGenConnections::ContourPatchRegression(scene,earlyContourPatches_);
    if(!contour.code.empty()) audit.issues.push_back(contour);
    MapGenConnections::XY brokenContact{};
    if (plateauWaterContactsAssembled_
        && !CheckPlateauWaterContacts(scene, plateauWaterContacts_, phase, &brokenContact, &proof))
        audit.issues.push_back({"plateau_water_contact", brokenContact.first, brokenContact.second});
    if (!RiverFallChainIntact(scene, phase)) {
        const auto& head = riverFallWitness_.upper;
        audit.issues.push_back({"river_fall_chain", head.x, head.y});
    }
    return std::move(audit);
}

namespace MapGenConnections
{
    class RegionRepairMemo
    {
    public:
        using Key = std::tuple<int,int,int,int,int,int,RepairScope,bool>;

        struct Attempt {
            TerrainCells::Entries edits;
            int candidates = 0, accepted = 0, rejected = 0, closed = 0;
        };

        const Attempt* Find(const Key& key, const Snapshot& input) const
        {
            for (const auto& proof : proofs_) {
                const auto& prior = proof.input;
                if (key != proof.key || !input.shapes.SharesStorageWith(prior.shapes)
                    || !input.roadShapes.SharesStorageWith(prior.roadShapes)
                    || std::tie(input.surfaceRamps,input.surfaceTerrains,input.terrainObjects,
                        input.mapWidth,input.mapHeight,input.baseLevel,input.beachTile,input.wheelLandMask,
                        input.wheelBlockedOverlays,input.foundations,input.bridgeRepairHuts,input.startingPoints)
                    != std::tie(prior.surfaceRamps,prior.surfaceTerrains,prior.terrainObjects,
                        prior.mapWidth,prior.mapHeight,prior.baseLevel,prior.beachTile,prior.wheelLandMask,
                        prior.wheelBlockedOverlays,prior.foundations,prior.bridgeRepairHuts,prior.startingPoints)) continue;
                if (input.cells.size() == prior.cells.size()
                    && std::equal(input.cells.begin(),input.cells.end(),prior.cells.begin(), SameCell)) return &proof.attempt;
            }
            return nullptr;
        }

        void Remember(const Key& key, Snapshot input, Attempt attempt)
        {
            // A repair can read across its editable window into the fixed
            // rim. Store that exact input once, plus the sparse edits.
            // Bound storage across ramp and full-region replays.
            const size_t count = input.cells.size() + attempt.edits.size();
            if (count > CellLimit) return;
            while (!proofs_.empty() && (storedCells_ + count > CellLimit || proofs_.size() == 96)) {
                storedCells_ -= proofs_.front().input.cells.size() + proofs_.front().attempt.edits.size();
                proofs_.pop_front();
            }
            storedCells_ += count;
            proofs_.push_back({key,std::move(input),std::move(attempt)});
        }

    private:
        static bool SameCell(const TerrainCells::Entry& a, const TerrainCells::Entry& b)
        {
            const auto fields = [](const Cell& c) {
                return std::tie(c.tile,c.sub,c.level,c.ramp,c.locked,c.sand,c.waterfallPlane,c.overlay,
                    c.overlayData,c.builtIsland,c.reservedSeaLane,c.reservedLandRoute);
            };
            return a.first == b.first && fields(a.second) == fields(b.second);
        }

        struct Proof { Key key; Snapshot input; Attempt attempt; };
        static constexpr size_t CellLimit = 60000;
        size_t storedCells_ = 0;
        std::deque<Proof> proofs_;
    };

    std::shared_ptr<RegionRepairMemo> MakeRegionRepairMemo()
    {
        return std::make_shared<RegionRepairMemo>();
    }

    RepairResult RepairRegionWindows(Snapshot& scene, int candidateBudget, int commitBudget, RepairScope scope,
        bool proveWaterfallApron, RegionRepairMemo* memo)
    {
        RepairResult result;
        result.before = Check(scene);
        result.after = result.before;
        if (!result.after.HardErrors()) return result;

        // Group neighboring faults by the cells that a repair can actually
        // touch. Include a read-only rim so complete owners and their ports
        // are visible without rechecking every distant cliff on each trial.
        struct Window {
            int left, top, right, bottom;
            bool Contains(XY at) const {
                return left <= at.first && at.first <= right && top <= at.second && at.second <= bottom;
            }
        };
        constexpr int EditRadius = 6;
        int context = 4;
        for (const auto& entry : scene.shapes)
            context = (std::max)({context, entry.second.width+2, entry.second.height+2});
        std::vector<Window> windows;
        for (const auto& issue : result.before.issues) {
            if (!issue.hard) continue;
            Window window{issue.x-EditRadius,issue.y-EditRadius,issue.x+EditRadius,issue.y+EditRadius};
            for (size_t i = 0; i < windows.size();) {
                const auto& old = windows[i];
                if (old.right < window.left || window.right < old.left || old.bottom < window.top || window.bottom < old.top) {
                    ++i;
                    continue;
                }
                window = {(std::min)(window.left,old.left),(std::min)(window.top,old.top),
                          (std::max)(window.right,old.right),(std::max)(window.bottom,old.bottom)};
                windows.erase(windows.begin()+i);
                i = 0;
            }
            windows.push_back(window);
        }
        int reused = 0;
        const bool shareBudget = memo && scope != RepairScope::Shores;
        const auto repairWindow = [&](const Window& window, int candidates) {
            auto local = Crop(scene,window.left-context,window.top-context,window.right+context,window.bottom+context);
            for (auto& entry : local.cells) if (!window.Contains(entry.first)) entry.second.locked = true;
            const int commits = commitBudget - result.accepted;
            const RegionRepairMemo::Key key{window.left,window.top,window.right,window.bottom,
                candidates,commits,scope,proveWaterfallApron};
            const auto* cached = memo ? memo->Find(key, local) : nullptr;
            RegionRepairMemo::Attempt attempt;
            if (cached) {
                ++reused;
                // The failed search has already paid for these candidates.
                // Spending the new budget here would starve later windows.
                if (shareBudget && !cached->accepted && !cached->closed)
                    return cached->candidates >= candidates;
            } else {
                std::optional<Snapshot> memoInput;
                if (memo) memoInput = local;
                auto localAudit = Check(local);
                // First try the exposed native ends. The general repair
                // can still replace a wall when its fixed ports need room.
                if (scope == RepairScope::Cliffs
                    || (scope == RepairScope::All && localAudit.Count("unpainted_height_edge"))) {
                    std::set<int> datums;
                    for (const auto& issue : localAudit.issues)
                        if (issue.hard && issue.code == "cliff_port" && issue.piece >= 0 && window.Contains({issue.x,issue.y}))
                            datums.insert(localAudit.pieces[issue.piece].datum);
                    for (int datum : datums) {
                        while (attempt.candidates < candidates && attempt.closed < commits) {
                            ++attempt.candidates;
                            if (!CloseDryCliffSeam(local,localAudit,datum,true)) break;
                            ++attempt.closed;
                        }
                    }
                }
                const auto repair = Repair(local,candidates-attempt.candidates,commits-attempt.closed,scope,proveWaterfallApron);
                attempt.candidates += repair.candidates;
                attempt.rejected = repair.rejected;
                attempt.accepted = repair.accepted;
                if (attempt.accepted || attempt.closed) for (const auto& entry : local.cells) {
                    const auto& [at, cell] = entry;
                    if (!window.Contains(at)) continue;
                    const auto& old = scene.cells.at(at);
                    if (std::tie(old.tile,old.sub,old.level,old.ramp,old.sand)
                        != std::tie(cell.tile,cell.sub,cell.level,cell.ramp,cell.sand)) attempt.edits.push_back(entry);
                }
                if (memoInput) memo->Remember(key,std::move(*memoInput),attempt);
                cached = &attempt;
            }
            result.candidates += cached->candidates;
            result.rejected += cached->rejected;
            if (!cached->accepted && !cached->closed) return cached->candidates >= candidates;

            // Neighboring windows and land routes can change during the
            // replay. Recheck the whole-map constraints for every commit.
            auto draft = scene;
            std::set<XY> changed;
            for (const auto& [at, cell] : cached->edits) {
                draft.cells.at(at) = cell;
                changed.insert(at);
            }
            auto proof = Check(draft);
            if (proof.HardErrors() >= result.after.HardErrors()
                || !PreservesHardConstraints(scene,draft,result.after,proof)
                || !PreservesShoreCoverage(scene,draft,changed) || !PreservesLandAccess(scene,draft)) {
                ++result.rejected;
                return cached->candidates >= candidates;
            }
            scene = std::move(draft);
            result.after = std::move(proof);
            result.accepted += cached->accepted+cached->closed;
            if (cached->closed) DiagLog("REGION-CLIFF-SEAM closed=%d window=(%d,%d)-(%d,%d)",
                cached->closed,window.left,window.top,window.right,window.bottom);
            return cached->candidates >= candidates;
        };
        std::vector<std::pair<size_t,int>> deferred;
        for (size_t i = 0; i < windows.size() && result.after.HardErrors()
            && result.candidates < candidateBudget && result.accepted < commitBudget; ++i) {
            // Let each independent seam try its short closure before a
            // single stubborn corner spends the entire region's budget.
            const int remaining = candidateBudget - result.candidates;
            const int quota = shareBudget
                ? (std::min)(remaining, (std::max)(16, remaining / static_cast<int>(windows.size() - i)))
                : remaining;
            if (repairWindow(windows[i],quota) && quota < remaining) deferred.emplace_back(i,quota);
        }
        for (const auto& [i, quota] : deferred) {
            if (!result.after.HardErrors() || result.accepted >= commitBudget) break;
            const int remaining = candidateBudget - result.candidates;
            if (remaining > quota) repairWindow(windows[i],remaining);
        }
        if (reused) DiagLog("REGION-JOINT reused-windows=%d",reused);
        result.budgetExhausted = result.after.HardErrors()
            && (result.candidates >= candidateBudget || result.accepted >= commitBudget);
        return result;
    }
}

MapGenConnections::RepairResult RandomMapGenerator::RepairTerrainConnections(int candidateBudget,int commitBudget,
    MapGenConnections::RepairScope scope, bool regionWindows)
{
    const auto started=GetTickCount64();
    const auto original = CaptureTerrainConnections();
    auto scene = original;
    // Only the live generator has the complete waterfall witness. Let its
    // window repair adjust a dry apron, then prove mouths and wet reaches
    // with WaterLandformsIntact before publishing edits.
    auto result = regionWindows ? MapGenConnections::RepairRegionWindows(scene,candidateBudget,commitBudget,scope,true,regionRepairMemo_.get())
                                : MapGenConnections::Repair(scene,candidateBudget,commitBudget,scope);
    const auto keepsBank = [&] {
        std::set<MapGenConnections::XY> edited;
        for (const auto& entry : scene.cells) {
            const auto& now = entry.second;
            const auto& old = original.cells.at(entry.first);
            if (std::tie(now.tile,now.sub,now.level,now.ramp) != std::tie(old.tile,old.sub,old.level,old.ramp))
                edited.insert(entry.first);
        }
        return MapGenConnections::PreservesShoreCoverage(original,scene,edited);
    };
    if (result.accepted && (!keepsBank() || !WaterLandformsIntact(scene))) {
        DiagLog("CONNECTION-REPAIR rollback reason=shore-or-water-landform");
        result.rejected += result.accepted;
        result.accepted = 0;
        result.after = result.before;
    }
    if (result.accepted) ApplyTerrainConnectionChanges(scene);
#if RMG_DEV
    char profile[4]={};if(GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profile,sizeof(profile)))
        std::printf("GENERIC-PROFILE ms=%llu before=%d after=%d accepted=%d candidates=%d\n",GetTickCount64()-started,result.before.HardErrors(),result.after.HardErrors(),result.accepted,result.candidates);
#endif
    DiagLog("CONNECTION-REPAIR before=%d after=%d accepted=%d candidates=%d exhausted=%d",
        result.before.HardErrors(),result.after.HardErrors(),result.accepted,result.candidates,result.budgetExhausted?1:0);
    return result;
}

void RandomMapGenerator::ApplyTerrainConnectionChanges(const MapGenConnections::Snapshot& scene)
{
    for(const auto& entry:scene.cells) {
        auto* c=GetCellAt(entry.first.first,entry.first.second);const auto& v=entry.second;
        if(c && (c->IsoTileTypeIndex!=v.tile || c->Height!=v.sub || c->Level!=v.level || c->SlopeIndex!=v.ramp)) {
            if(IsWaterTile(c) || IsShoreTile(c)) {
                if(decorativeTerrain_.empty())decorativeTerrain_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
                decorativeTerrain_[entry.first.first+size_.workSide*entry.first.second]|=4;
            }
            c->IsoTileTypeIndex=v.tile;c->Height=static_cast<uint8_t>(v.sub);c->Level=v.level;c->SlopeIndex=static_cast<uint8_t>(v.ramp);
        }
    }
}
