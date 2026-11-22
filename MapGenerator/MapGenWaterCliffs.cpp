#include "pch.h"
#include "MapGen.h"
#include "MapGenTiming.h"
#include <algorithm>
#include <array>
#include <cstring>
#include <fstream>
#include <initializer_list>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace
{
    using namespace MapGenConnections;

    enum class IslandSide { East, South, West, North, None };
    constexpr Kind C = Kind::Cliff, W = Kind::WaterCliff, S = Kind::Shore, R = Kind::Ramp;

    struct IslandPiece { int x, y; Kind kind; int slot; };
    struct IslandRecipe {
        IslandSide rampSide;
        std::initializer_list<IslandPiece> pieces;
        std::initializer_list<const char*> floor;
    };

#include "MapGenIslandPlans.inl"

    struct IslandPlan {
        IslandSide shelfSide = IslandSide::None;
        XY center{};
        TerrainCells::Entries edits;
        std::vector<XY> waterRoom;
        int land = 0;
        bool narrowShore = false;
    };

    struct IslandArt {
        int cliff, waterCliff, shore, ramp, water;

        int Tile(Kind kind, int slot) const {
            const int base = kind == C ? cliff : kind == W ? waterCliff : kind == S ? shore : ramp;
            return base < 0 ? -1 : base + slot - 1;
        }
    };

    Snapshot OpenIslandCanvas(const Snapshot& catalogue, int water, int width, int height)
    {
        Snapshot scene = catalogue;
        TerrainCells::Entries cells;
        constexpr int margin = 3;
        cells.reserve(static_cast<size_t>(width + 2 * margin) * (height + 2 * margin));
        for (int x = -margin; x < width + margin; ++x)
            for (int y = -margin; y < height + margin; ++y)
                cells.push_back({{x, y}, {water}});
        scene.cells.Assign(std::move(cells));
        scene.baseLevel = 0;
        return scene;
    }

    bool LayIslandPiece(Snapshot& scene, const IslandArt& art, const IslandPiece& piece)
    {
        const int tile = art.Tile(piece.kind, piece.slot);
        const auto shape = scene.shapes.find(tile);
        if (shape == scene.shapes.end() || shape->second.frames.empty()) return false;
        for (const auto& frame : shape->second.frames) {
            const auto cell = scene.cells.find({piece.x + frame.x, piece.y + frame.y});
            if (cell == scene.cells.end() || cell->second.tile != art.water || cell->second.level || frame.z > 4)
                return false;
            cell->second = {tile, frame.sub, frame.z, frame.ramp};
        }
        return true;
    }

    bool HasIslandRampAccess(const Snapshot& scene)
    {
        std::set<XY> examined;
        for (const auto& entry : scene.cells) {
            const auto& cell = entry.second;
            if (cell.level != 4 || scene.shapes.count(cell.tile) || examined.count(entry.first)) continue;
            const auto route = LandRouteParents(scene, entry.first);
            int upper = 0;
            bool beach = false, ramp = false;
            for (const auto& at : route) {
                examined.insert(at.first);
                const auto& ground = scene.cells.at(at.first);
                const auto shape = scene.shapes.find(ground.tile);
                upper += ground.level == 4 && shape == scene.shapes.end();
                if (shape == scene.shapes.end()) continue;
                ramp |= shape->second.kind == R;
                // The route finder excludes the wet frames of shore art.
                beach |= shape->second.kind == S && !ground.level;
            }
            if (upper >= 80 && ramp && beach) return true;
        }
        return false;
    }

    IslandPlan FinishIslandPlan(const Snapshot& scene, const IslandArt& art, IslandSide rampSide, const Audit& proof)
    {
        IslandPlan plan;
        if (proof.HardErrors() || (rampSide != IslandSide::None && !HasIslandRampAccess(scene))) return plan;
        int left = 100, top = 100, right = -100, bottom = -100;
        std::set<XY> waterRoom;
        for (const auto& entry : scene.cells) {
            const auto& cell = entry.second;
            if (cell.tile == art.water && !cell.level) continue;
            const auto& at = entry.first;
            if (ExposedGroundTouchesWater(scene, at, cell)) return {};
            const auto shape = scene.shapes.find(cell.tile);
            if (shape == scene.shapes.end()) ++plan.land;
            else if (shape->second.kind == S) {
                const auto& shore = shape->second;
                plan.narrowShore |= shore.width == 1 || shore.height == 1;
                plan.land += std::any_of(shore.frames.begin(), shore.frames.end(),
                    [&](const Frame& f) { return f.sub == cell.sub && f.terrain == 14; });
            }
            plan.edits.push_back(entry);
            left = (std::min)(left, at.first);
            right = (std::max)(right, at.first);
            top = (std::min)(top, at.second);
            bottom = (std::max)(bottom, at.second);
            // The eight-neighbour collar keeps the native island separate
            // from other shores and leaves a four-connected way around it.
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                    waterRoom.emplace(at.first + dx, at.second + dy);
        }
        plan.center = {(left + right) / 2, (top + bottom) / 2};
        plan.waterRoom.assign(waterRoom.begin(), waterRoom.end());
        const auto radius = [&](XY at) {
            return (std::max)(std::abs(at.first - plan.center.first), std::abs(at.second - plan.center.second));
        };
        std::stable_sort(plan.waterRoom.begin(), plan.waterRoom.end(), [&](XY a, XY b) { return radius(a) > radius(b); });
        return plan;
    }

    Snapshot LayRaisedIsland(const Snapshot& catalogue, const IslandArt& art, const IslandRecipe& recipe)
    {
        const int width = static_cast<int>(std::strlen(*recipe.floor.begin()));
        const int height = static_cast<int>(recipe.floor.size());
        auto scene = OpenIslandCanvas(catalogue, art.water, width, height);
        for (const auto& piece : recipe.pieces)
            if (!LayIslandPiece(scene, art, piece)) return {};
        int y = 0;
        for (const char* row : recipe.floor) {
            for (int x = 0; row[x]; ++x) {
                if (row[x] == '.') continue;
                auto& cell = scene.cells.at({x, y});
                if (cell.tile != art.water) return {};
                cell = {row[x] == 'b' ? scene.beachTile : 0, 0, row[x] == 'H' ? 4 : 0, 0, false, row[x] == 'b'};
            }
            ++y;
        }
        return scene;
    }

    Snapshot LayShoreIsland(const Snapshot& catalogue, const IslandArt& art, int width, int height)
    {
        auto scene = OpenIslandCanvas(catalogue, art.water, width, height);
        const IslandPiece corners[] = {{0, 0, S, 23}, {width - 2, 0, S, 15},
            {0, height - 2, S, 31}, {width - 2, height - 2, S, 7}};
        for (const auto& piece : corners)
            if (!LayIslandPiece(scene, art, piece)) return {};
        for (int x = 2; x < width - 2;) {
            const bool narrow = width - 2 - x == 1;
            if (!LayIslandPiece(scene, art, {x, 0, S, narrow ? 20 : 17})
                || !LayIslandPiece(scene, art, {x, height - 2, S, narrow ? 4 : 1})) return {};
            x += narrow ? 1 : 2;
        }
        for (int y = 2; y < height - 2;) {
            const bool narrow = height - 2 - y == 1;
            if (!LayIslandPiece(scene, art, {0, y, S, narrow ? 28 : 25})
                || !LayIslandPiece(scene, art, {width - 2, y, S, narrow ? 12 : 9})) return {};
            y += narrow ? 1 : 2;
        }
        for (int y = 2; y < height - 2; ++y)
            for (int x = 2; x < width - 2; ++x)
                scene.cells.at({x, y}) = {scene.beachTile, 0, 0, 0, false, true};
        return scene;
    }

    struct ShoreSide {
        int straight, narrow, out, in;
        XY tangent;
    };

    // A pair of offset shores can replace a straight run of the same length.
    // The original end ports stay in place while the middle beach moves out
    // by one cell. None of the upper cliff or ramp tiles take part in this edit.
    Snapshot ExtendIslandShelf(const Snapshot& scene, const IslandArt& art, const Audit& proof, unsigned direction)
    {
        static constexpr ShoreSide sides[] = {
            {9, 12, 14, 13, {0, 1}}, {1, 4, 5, 6, {1, 0}},
            {25, 28, 30, 29, {0, 1}}, {17, 20, 21, 22, {1, 0}}
        };
        const auto& side = sides[direction];
        const auto isStraight = [&](const Placement& p) {
            const auto& shape = scene.shapes.at(p.tile);
            return p.complete && shape.kind == S && shape.slot >= side.straight && shape.slot <= side.narrow;
        };
        const auto end = [&](const Placement& p, int index) {
            const auto& port = scene.shapes.at(p.tile).ports[index];
            return XY{p.x + port.x, p.y + port.y};
        };
        const auto after = [&](const Placement& p) {
            const auto last = end(p, 1);
            return XY{last.first + side.tangent.first, last.second + side.tangent.second};
        };
        for (const auto& first : proof.pieces) {
            if (!isStraight(first)) continue;
            std::vector<Placement> remove{first};
            const XY start = end(first, 0);
            XY finish = after(first);
            int length = 0;
            while (remove.size() <= 4) {
                length = finish.first - start.first + finish.second - start.second;
                if (length >= 4) break;
                const auto next = std::find_if(proof.pieces.begin(), proof.pieces.end(), [&](const Placement& p) {
                    return isStraight(p) && end(p, 0) == finish;
                });
                if (next == proof.pieces.end()) break;
                remove.push_back(*next);
                finish = after(*next);
            }
            if (length < 4) continue;
            std::vector<Placement> add;
            XY port = start;
            const auto addSlot = [&](int slot) {
                const int tile = art.Tile(S, slot);
                const auto s = scene.shapes.find(tile);
                if (s == scene.shapes.end() || s->second.ports.size() != 2 || s->second.frames.empty()) return false;
                const auto& input = s->second.ports[0];
                const Placement p{port.first - input.x, port.second - input.y, tile, 0, true};
                add.push_back(p);
                port = after(p);
                return true;
            };
            if (!addSlot(side.out)) continue;
            if (length > 4 && !addSlot(length == 5 ? side.narrow : side.straight)) continue;
            if (!addSlot(side.in) || port != finish) continue;
            Snapshot changed;
            if (!StageReplacement(scene, remove, add, changed)) continue;
            auto checked = Check(changed);
            if (checked.Count("shore_land_side") && FillShoreLandSides(changed, &checked)) checked = Check(changed);
            if (!checked.HardErrors()) return changed;
        }
        return {};
    }

    // Distance to the nearest blocked cell at this water level. The two
    // raster passes replace rescanning each square around every candidate.
    std::vector<uint8_t> WaterClearance(const std::vector<uint8_t>& water, int side)
    {
        std::vector<uint8_t> distance(water.size());
        for (size_t i = 0; i < water.size(); ++i)
            if (water[i]) distance[i] = 64;
        const auto relax = [&](int x, int y, int direction) {
            const int at = x + side * y;
            if (!water[at]) return;
            for (const auto delta : {XY{-direction, -direction}, XY{0, -direction},
                                     XY{direction, -direction}, XY{-direction, 0}}) {
                const int px = x + delta.first, py = y + delta.second;
                const int next = px + side * py;
                const int clearance = px >= 0 && py >= 0 && px < side && py < side && water[next] == water[at]
                    ? 1 + distance[next] : 1;
                distance[at] = static_cast<uint8_t>((std::min)(static_cast<int>(distance[at]), clearance));
            }
        };
        for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) relax(x, y, 1);
        for (int y = side - 1; y >= 0; --y) for (int x = side - 1; x >= 0; --x) relax(x, y, -1);
        return distance;
    }
}

void RandomMapGenerator::PlaceWaterCliffs(bool islandsOnly)
{
    using MapGenConnections::XY;
    if(!cellSlots_ || !workCells_ || !globalOptions_.cliffDensity || waterCliffsIndex_<0 || waterTileIndex_<0)return;
    const auto* art=TileCellAttrAt(waterCliffsIndex_,0);if(!art || !art->hasFrame)return;
    wchar_t capturePath[32768]={};
    if(GetEnvironmentVariableW(L"RMG_CAPTURE_PRE_WATER",capturePath,static_cast<DWORD>(std::size(capturePath)))>0) {
        std::ofstream out(capturePath,std::ios::binary);
        const auto write=[&](const auto& value){out.write(reinterpret_cast<const char*>(&value),sizeof(value));};
        write(uint32_t(0x57434631));write(uint32_t(sizeof(R250Random)));write(baseLevel_);write(genCode_);write(size_.workSide);write(random25Flag_);write(rng_);
        out.write(reinterpret_cast<const char*>(workCells_),size_.workSide*size_.workSide*sizeof(WorkCell));
        std::vector<MapCell> cells;CellIterator capture;capture.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto* cell=capture.Next())cells.push_back(*cell);
        write(uint32_t(cells.size()));out.write(reinterpret_cast<const char*>(cells.data()),cells.size()*sizeof(MapCell));
        write(uint32_t(decorativeTerrain_.size()));out.write(reinterpret_cast<const char*>(decorativeTerrain_.data()),decorativeTerrain_.size());
        write(uint32_t(riverChannelMask_.size()));out.write(reinterpret_cast<const char*>(riverChannelMask_.data()),riverChannelMask_.size());
        write(uint32_t(terrainObjects_.size()));write(uint32_t(startingPoints_.size()));write(uint32_t(placedBridges_.size()));
        const auto scene=CaptureTerrainConnections();const std::wstring statePath=std::wstring(capturePath)+L".state";std::ofstream state(statePath.c_str());
        state<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
        for(const auto& entry:scene.cells) {
            const auto& c=entry.second;const auto xy=entry.first;const int mark=xy.first+size_.workSide*xy.second;
            state<<xy.first<<' '<<xy.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<' '
                <<(decorativeTerrain_.empty()?0:int(decorativeTerrain_[mark]))<<' '<<c.overlay<<' '<<c.overlayData<<'\n';
        }
        std::printf("WATER-CAPTURE cells=%zu objects=%zu starts=%zu bridges=%zu binary=%d state=%d\n",cells.size(),terrainObjects_.size(),startingPoints_.size(),placedBridges_.size(),out.good()?1:0,state.good()?1:0);
    }
    CellIterator scan;
    scan.Reset(cellSlots_, size_.mapWidth, slotStride_);
    bool hasWater = false;
    while (const auto* cell = scan.Next()) {
        if (IsWaterTile(cell)) { hasWater = true; break; }
    }
    if (!hasWater) return;

    const int quota = (std::min)(4, 1 + size_.mapWidth * size_.mapHeight * globalOptions_.cliffDensity / 500000);
    // Mainland contacts reserve their bridge approaches before islands use
    // open water. Region assembly has already done that when it calls us.
    int contacts = 0;
    if (!islandsOnly) {
        PlanWaterWoodBridgeBanks(true);
        contacts = BuildCoastalCliffs(quota);
    }
    const int islands = PlaceNativeIslands(quota, true, islandsOnly);
    DiagLog("WATER-CLIFF contacts=%d islands=%d", contacts, islands);
}

int RandomMapGenerator::PlaceNativeIslands(int quota, bool raised, bool standingWaterOnly)
{
    using namespace MapGenConnections;
    if (quota <= 0 || shorePieces_ < 0 || waterTileIndex_ < 0) return 0;
    if (standingWaterOnly && (waterSourceCodes_.empty() || (seaWaterCode_ < 0 && lakeSourceCodes_.empty()))) return 0;
    MapGenTiming::Steps timing(raised ? "raised-islands" : "shore-islands");
    const int side = size_.workSide;
    const size_t area = static_cast<size_t>(side) * side;
    const IslandArt art{shoreTileIndex_, waterCliffsIndex_, shorePieces_, slopeSetPiecesIndex_, WaterFillTile()};
    std::vector<uint8_t> objects(area), water(area), collar(area);
    for (const auto& object : terrainObjects_) {
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const int x = object.coords.X + dx, y = object.coords.Y + dy;
            if (x >= 0 && y >= 0 && x < side && y < side) objects[x + side * y] = 1;
        }
    }
    // Production normally supplies single-cell filler before smoothing.
    // A previously textured map can also use complete ordinary water images.
    bool hasWaterImages = false;
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const int slot = cell->IsoTileTypeIndex - waterTileIndex_ + 1;
        if (slot < 1 || slot > 13 || slot == 7 || slot == 8 || cell->SlopeIndex
            || cell->OverlayTypeIndex >= 0 || cell->Level > kMaxTerrainLevel - (raised ? 4 : 0)
            || (cell->AltFlags & AltCellFlags_ContainsBuilding)) continue;
        const int x = cell->MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        const int at = x + side * y;
        // Only edited cells need to be paintable. The existing water in
        // the collar can border the playable area or carry a protection bit.
        const auto level = static_cast<uint8_t>(cell->Level + 1);
        collar[at] = level;
        if (objects[at] || WorkAt(x, y).Byte(71)
            || (!decorativeTerrain_.empty() && decorativeTerrain_[at])
            || (at < static_cast<int>(riverChannelMask_.size()) && riverChannelMask_[at])
            || IsHighWoodBridgeClearance(x, y) || IsWoodBridgeLanding(x, y)
            || IsStartClearArea(x, y) || !IsWithinUsableArea({static_cast<int16_t>(x), static_cast<int16_t>(y)}, true)) continue;
        water[at] = level;
        hasWaterImages |= cell->IsoTileTypeIndex != art.water || cell->Height != 0;
    }
    const auto clearance = WaterClearance(water, side);
    struct Site { XY center; int datum, room; uint32_t rank; };
    std::vector<Site> sites;
    const uint32_t salt = CoordHash(config_.mapRngSeed, globalOptions_.seed04C, raised ? 0x57A7E2u : 0xDEC07u);
    for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
        const int at = x + side * y;
        if (clearance[at] < (raised ? 5 : 4)) continue;
        if (standingWaterOnly) {
            const int source = waterSourceCodes_[at];
            if ((seaWaterCode_ < 0 || source != seaWaterCode_)
                && std::find(lakeSourceCodes_.begin(), lakeSourceCodes_.end(), source) == lakeSourceCodes_.end()) continue;
        }
        sites.push_back({{x, y}, water[at] - 1, clearance[at], CoordHash(x, y, salt)});
    }
    timing.Mark("index-water");
    if (sites.empty()) return 0;
    std::sort(sites.begin(), sites.end(), [&](const Site& a, const Site& b) {
        // Rank broad water first for cliffs, keeping seeded positions on
        // the plain islands. Every plan has its own exact water footprint.
        return raised && a.room != b.room ? a.room > b.room : a.rank < b.rank;
    });

    auto catalogue = CaptureTerrainConnections();
    catalogue.cells.clear();
    std::array<std::vector<IslandPlan>, 5> plans;
    const auto compile = [&](Snapshot scene, IslandSide rampSide, unsigned variant) {
        if (scene.cells.empty()) return;
        auto proof = Check(scene);
        if (rampSide != IslandSide::None && proof.Count("ramp_shore_clearance")) {
            auto widened = ExtendIslandShelf(scene, art, proof, static_cast<unsigned>(rampSide));
            if (!widened.cells.empty()) scene = std::move(widened);
            else if (!RefitIslandRampShore(scene, proof, variant)) return;
            proof = Check(scene);
        }
        auto plan = FinishIslandPlan(scene, art, rampSide, proof);
        if (plan.edits.empty()) return;
        auto& choices = plans[static_cast<int>(rampSide)];
        choices.push_back(std::move(plan));
        // Choose a low shelf independently from the ramp direction. A<br>
        // ring only offers edges with matching native straight end ports.
        for (unsigned shift = 0; shift < 4; ++shift) {
            const unsigned direction = (variant + shift) % 4;
            if (direction == static_cast<unsigned>(rampSide)) continue;
            const auto extended = ExtendIslandShelf(scene, art, proof, direction);
            if (extended.cells.empty()) continue;
            auto shaped = FinishIslandPlan(extended, art, rampSide, Check(extended));
            if (shaped.edits.empty()) continue;
            shaped.shelfSide = static_cast<IslandSide>(direction);
            choices.push_back(std::move(shaped));
            break;
        }
    };
    if (raised) {
        unsigned recipeIndex = 0;
        for (const auto& recipe : raisedIslandRecipes)
            if (waterAmount_ >= 55 || recipe.rampSide == IslandSide::None)
                compile(LayRaisedIsland(catalogue, art, recipe), recipe.rampSide, salt + recipeIndex++);
    } else {
        // Vary the side lengths independently. One-cell strips are native
        // pieces and allow odd dimensions and base floors of 4 to 16 cells.
        const XY sizes[] = {{7, 5}, {5, 7}, {6, 6}, {6, 5}, {5, 6}, {8, 4}, {4, 8}, {5, 4}, {4, 5}, {4, 4}};
        for (const auto extent : sizes)
            compile(LayShoreIsland(catalogue, art, extent.first, extent.second), IslandSide::None,
                CoordHash(extent.first, extent.second, salt));
    }
    timing.Mark("prepare-layouts");
    DiagLog("NATIVE-ISLAND choices east=%zu south=%zu west=%zu north=%zu flat=%zu sites=%zu",
        plans[0].size(), plans[1].size(), plans[2].size(), plans[3].size(), plans[4].size(), sites.size());

    if (decorativeTerrain_.empty()) decorativeTerrain_.resize(area);
    std::vector<std::pair<XY, IslandSide>> placed;
    const auto completeWaterImage = [&](int x, int y, int level, std::vector<MapCell*>& reset) {
        const auto* cell = GetCellAt(x, y);
        if (cell->IsoTileTypeIndex == art.water && !cell->Height) return true;
        const int tile = cell->IsoTileTypeIndex;
        const auto* attr = TileCellAttrAt(tile, cell->Height);
        if (!attr || !attr->hasFrame || attr->cellsInX < 1 || attr->cellsInY < 1) return false;
        const int ax = x - cell->Height % attr->cellsInX, ay = y - cell->Height / attr->cellsInX;
        for (int dy = 0; dy < attr->cellsInY; ++dy) for (int dx = 0; dx < attr->cellsInX; ++dx) {
            const int sub = dx + attr->cellsInX * dy;
            if (!TileCellHasFrame(tile, sub)) continue;
            const int px = ax + dx, py = ay + dy;
            auto* member = GetCellAt(px, py);
            if (!member || member->IsoTileTypeIndex != tile || member->Height != sub
                || water[px + side * py] != level + 1) return false;
            reset.push_back(member);
        }
        return true;
    };
    const auto fits = [&](const Site& site, const IslandPlan& plan, std::vector<MapCell*>& resetWater) {
        const int x = site.center.first - plan.center.first, y = site.center.second - plan.center.second;
        resetWater.clear();
        for (const auto at : plan.waterRoom) {
            const int px = x + at.first, py = y + at.second;
            if (px < 0 || py < 0 || px >= side || py >= side || collar[px + side * py] != site.datum + 1)
                return false;
        }
        for (const auto& edit : plan.edits) {
            const int px = x + edit.first.first, py = y + edit.first.second;
            if (water[px + side * py] != site.datum + 1
                || (hasWaterImages && !completeWaterImage(px, py, site.datum, resetWater))) return false;
        }
        return true;
    };
    const auto place = [&](IslandSide rampSide, int minimumLand, bool narrow, int spacing) {
        const auto& alternatives = plans[static_cast<int>(rampSide)];
        if (alternatives.empty()) return false;
        std::vector<MapCell*> resetWater;
        for (const auto& site : sites) {
            if (std::any_of(placed.begin(), placed.end(), [&](const auto& previous) {
                const int dx = std::abs(site.center.first - previous.first.first);
                const int dy = std::abs(site.center.second - previous.first.second);
                return raised ? (std::max)(dx, dy) < spacing : dx * dx + dy * dy <= spacing * spacing;
            })) continue;
            for (size_t i = 0; i < alternatives.size(); ++i) {
                const auto& plan = alternatives[(site.rank + i) % alternatives.size()];
                if (plan.land < minimumLand || (narrow && !plan.narrowShore) || !fits(site, plan, resetWater)) continue;
                const int x = site.center.first - plan.center.first, y = site.center.second - plan.center.second;
                // The native plan was proved in the same open-water
                // neighbourhood admitted by fits(). Commit once, without a
                // whole-map snapshot, rerouting, or shoreline repair.
                // Convert any replaced water image as a whole so its tails
                // outside the island remain valid single-cell water.
                for (auto* cell : resetWater) {
                    cell->IsoTileTypeIndex = art.water;
                    cell->Height = 0;
                }
                for (const auto& edit : plan.edits) {
                    const int px = x + edit.first.first, py = y + edit.first.second;
                    auto* cell = GetCellAt(px, py);
                    const auto& terrain = edit.second;
                    cell->IsoTileTypeIndex = terrain.tile;
                    cell->Height = static_cast<uint8_t>(terrain.sub);
                    cell->Level = site.datum + terrain.level;
                    cell->SlopeIndex = static_cast<uint8_t>(terrain.ramp);
                    const int at = px + side * py;
                    decorativeTerrain_[at] |= raised ? WaterCliffIslandMark : 3;
                    WorkAt(px, py).Byte(69) = 1;
                    WorkAt(px, py).data[16] = -1;
                    water[at] = collar[at] = 0;
                }
                placed.emplace_back(site.center, rampSide);
                DiagLog("NATIVE-ISLAND center=%d,%d ramp-side=%d shelf-side=%d land=%d cells=%zu", site.center.first,
                    site.center.second, static_cast<int>(rampSide), static_cast<int>(plan.shelfSide), plan.land, plan.edits.size());
                return true;
            }
        }
        return false;
    };
    if (raised) {
        const unsigned firstSide = (salt >> 16) % 4;
        const int rampQuota = (std::min)(quota, 2);
        for (int index = 0; index < rampQuota; ++index) {
            std::array<unsigned, 4> order{firstSide, (firstSide + 1) % 4, (firstSide + 2) % 4, (firstSide + 3) % 4};
            if (!placed.empty()) {
                const auto previous = static_cast<unsigned>(placed.back().second);
                // Prefer a different axis as well as a different cliff face on
                // the companion. Only the room in the basin can overrule it.
                const unsigned across = 3 - previous;
                order = {across, (previous + 2) % 4, (across + 2) % 4, previous};
            }
            bool found = false;
            for (const unsigned direction : order) {
                found = place(static_cast<IslandSide>(direction), 0, false, 45);
                if (found) break;
            }
            if (!found) break;
        }
        const int fallbackQuota = placed.empty() ? quota : rampQuota;
        const int spacing = placed.empty() ? 24 : 45;
        while (static_cast<int>(placed.size()) < fallbackQuota && place(IslandSide::None, 0, false, spacing)) {}
    } else {
        place(IslandSide::None, 6, true, 38);
        for (const int minimum : {12, 8, 4})
            while (static_cast<int>(placed.size()) < quota && place(IslandSide::None, minimum, false, 38)) {}
        decorativeIslands_ += static_cast<int>(placed.size());
    }
    if (!placed.empty()) connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    timing.Mark("place-layouts");
    return static_cast<int>(placed.size());
}
