// ============================================================================
// MapGenLAT.cpp - the "RMG: Creating LATs, rocks etc" stage
// (sub_598960 @ 0x599215 - 0x599353).
//
// The stage slice is four calls and one inline loop, with no land-type gate and
// no RNG of its own:
//
//     0x599215  push "RMG: Creating LATs, rocks etc\n", nullsub_1    debug
//     0x59922B  sub_5A38C0(this)          // 1. the per-cell density fields
//     0x599232  sub_5A3AE0(this)          // 2. LAT blobs + SetupLAT + tree
//                                         //    patches + the overlay tail
//     0x59923E  the inline per-cell loop  // 3. the uniform density overwrite
//     0x5992AB  sub_5A4280(this)          // 4. rocks + tree patches
//     0x5992B9  ... UI / session tail (NOT ported): psub_48D1D0, sub_69AE90,
//               sub_643C50, sub_641140, SendMessageA(WM_PAINT), sub_5E7EB0
//     0x599354  "RMG: Recalculating cell attributes"            next stage
//
// Full annotated walkthrough: 599215_CreatingLATs.c, 5A38C0.c, 5A3AE0.c,
// 5A4280.c and 5A4B60_5A45E0.c in the decompile folder.
//
// ----------------------------------------------------------------------------
// THE STAGE BODY IS A FOUR-STEP SEQUENCE PLUS AN INLINE LOOP
// ----------------------------------------------------------------------------
//   PaintSurfacePatterns uses the four terrain calls in this order:
//
//     1. PrepareLATDensities()  sub_5A38C0 - writes the three density doubles
//        (work +0x18 / +0x20 / +0x28) from this[23] * 0.01, but only for shore
//        cells: its `else if (work.double(+0x28) != 0)` branch requires a
//        non-zero field which nothing has written yet at this point (WorkCell's
//        constructor zeroes it), so for the RMG every non-shore cell keeps
//        0 / 0 / 0. See 5A38C0.c.
//
//     2. ScatterLATBlobs()      sub_5A3AE0 - dresses the cells that carry no
//        own tile with LAT tiles (the three-way branch on the densities:
//        GreenTile / SandTile / RoughTile), then refreshes SetupLAT on every
//        cell, then plants tree patches, then writes overlay 168..177 on a
//        random subset and recalculates each.
//
//     3. ResetLATDensityFields() the inline loop at 0x59923E - writes the SAME
//        two doubles into EVERY work cell:
//            work + 0x20 = 0.001        (dword pair 0x7ED7F8 / 0x7ED7FC)
//            work + 0x28 = 0.005        (dword pair 0x7ED7F0 / 0x7ED7F4)
//        This overwrites whatever step 1 left and arms step 4, which tests
//        work.double(+0x28) as the rock probability.
//
//     4. ScatterRocks()         sub_5A4280 - places a rock blob on every flat,
//        unprotected placeholder cell with probability work.double(+0x28)
//        (= 0.005 after step 3), refreshes SetupLAT again, then runs the same
//        tree-patch loop as step 2.
//
//   Both patch loops share the same budget:
//       F2I64( (this[25] * 0.1 + 0.7) * (this[23] * 0.01) * this[191] )
//   with this[25] = MapGenConfig::sizeSlider (0..3), this[23] =
//   GlobalMapOptions::vegetation (60..100 with the shipped rmgmd.ini) and
//   this[191] = RMGSettings::MaxTrees (600) - so the budget is 252..600 and the
//   loop's own 100-patch cap always wins.
//
// ----------------------------------------------------------------------------
// THE WORK-CELL FIELDS THIS STAGE USES
// ----------------------------------------------------------------------------
//   work + 0x18  double  0.02 * half (shore) - written by step 1, read by the
//                        LAT branch as "the GreenTile probability"
//   work + 0x20  double  0.0 (shore) / 0.001 (step 3) - the SandTile test
//   work + 0x28  double  0.005 - the RoughTile test and the rock probability
//   work dword +0x3C (60) the access/occupancy mark: cleared for every cell at
//                        the head of steps 2 and 4, then set to the blob's seed
//                        slot index by PlaceBlob
//   work dword +0x44 (68) data[17] - not touched here
//   work byte +0x45 (69) the hill-protection mark (read only)
//   work byte +0x47 (71) "a tree has been planted here" - NEW in this stage,
//                        set by ScatterTrees and tested by it
//
// ----------------------------------------------------------------------------
// SUBORDINATE STATUS
// ----------------------------------------------------------------------------
//   implemented : every step -
//                 PrepareLATDensities   sub_5A38C0
//                 ScatterLATBlobs       sub_5A3AE0
//                 ResetLATDensityFields the inline 0x59923E loop
//                 ScatterRocks          sub_5A4280
//                 PlaceBlob             sub_5A4B60
//                 ScatterTrees          sub_5A45E0
//                 PlaceGreenPatches     the loop both scatterers inline
//   stub        : none
//
//   Everything they need already exists in the port:
//     IsPlaceholderTile (sub_486380), SetupLAT (sub_47CA80),
//     IsPaveTile / IsMiscPaveTile (sub_486670 / sub_486650),
//     the green-ground predicate (sub_4867B0) and the ClearToSandLat family
//     test (sub_486790 = [clearToSandLatIndex_, +16)),
//     the tile bases greenTileIndex_ / sandTileIndex_ / roughTileIndex_,
//     the RNG (rng_ = dword_ABE890 for Random / Gaussian, globalRng_ for the
//     options), RandomRanged (sub_598030), the attribute recalc
//     (RecalcAttributes = sub_47D2B0), and MapTerrainObject + terrainObjects_
//     for the tree objects (route B - the vanilla creates real ObjectClass
//     instances, which the port does not have).
// ============================================================================

#include "pch.h"
#include "MapGen.h"
#include "MapGenLandformOutline.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iterator>
#include <set>

namespace
{
    bool IsGroundDecorationTile(int tile, int plain, int transition)
    {
        return (plain >= 0 && tile == plain)
            || (transition >= 0 && tile >= transition && tile < transition + 16);
    }
}

// ---------------------------------------------------------------------------
// Decorative ground on the settled terrain.
// ---------------------------------------------------------------------------
void RandomMapGenerator::PaintSurfacePatterns(const std::set<MapGenConnections::XY>& reserved,
                                               const std::set<MapGenConnections::XY>& groundRoutes)
{
    const int density = MapGenControls::Percent(config_.surfaceDensity);
    if (!cellSlots_ || !workCells_ || density == 0) return;

    const uint32_t salt = CoordHash(config_.mapRngSeed, globalOptions_.seed04C, 0x5A2FA9u);
    constexpr double unit = 1.0 / 4294967296.0;
    const double seedChance = .00060 * density + .000004 * std::pow((std::max)(0, density - 50), 2);
    struct PatchSeed {
        MapCell* cell;
        uint32_t order;
    };
    std::vector<PatchSeed> seeds;
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (auto* cell = cells.Next()) {
        const int x = cell->MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        auto& work = WorkAt(x, y);
        work.data[15] = 0;
        const uint32_t order = CoordHash(x, y, salt);
        if (order * unit >= seedChance || !IsPlaceholderTile(cell) || cell->Height || cell->SlopeIndex
            || cell->OverlayTypeIndex >= 0 || (cell->AltFlags & AltCellFlags_ContainsBuilding)) continue;
        if (!groundRoutes.count({x, y})
            && (reserved.count({x, y}) || (work.Byte(69) && !CanDecorateCoastalFloor(x, y)))) continue;
        seeds.push_back({cell, order});
    }

    const bool rough = clearToRoughLatIndex_ >= 0 && CanUseGroundDecoration(roughTileIndex_, clearToRoughLatIndex_);
    const bool sand = clearToSandLatIndex_ >= 0 && CanUseGroundDecoration(sandTileIndex_, clearToSandLatIndex_);
    const bool green = clearToGreenLatIndex_ >= 0 && CanUseGroundDecoration(greenTileIndex_, clearToGreenLatIndex_);
    // Independent draws set the map's mean patch area, each patch's area and
    // its outline. A scarce material gets both fewer seeds and smaller patches.
    // Keep the shared terrain RNG out of all three draws.
    const double mapScale = .70 + .60 * (CoordHash(0, 0, salt ^ 0xA1835u) * unit);
    const double densityScale = .45 + .011 * density;
    std::sort(seeds.begin(), seeds.end(), [](const PatchSeed& a, const PatchSeed& b) {
        return a.order == b.order ? a.cell->MapCoords < b.cell->MapCoords : a.order < b.order;
    });
    for (const auto& seed : seeds) {
        if (!IsPlaceholderTile(seed.cell)) continue;
        const int x = seed.cell->MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(seed.cell->MapCoords) >> 16;
        int materialPercent;
        const int tile = GroundDecorationTile(CoordHash(x, y, salt ^ 0xA7109u), &materialPercent);
        if (!((rough && tile == roughTileIndex_) || (sand && tile == sandTileIndex_)
            || (green && tile == greenTileIndex_))) continue;
        const double areaRoll = CoordHash(x, y, salt ^ 0xB106u) * unit;
        const double materialScale = .55 + .012 * materialPercent;
        const double target = mapScale * densityScale * materialScale * 9.0 * std::pow(10.0, areaRoll);
        const int count = (std::max)(1, static_cast<int>(std::lround(target)));
        PlaceBlob(seed.cell, tile, count, x + y * slotStride_, false, reserved, false, groundRoutes,
                  CoordHash(x, y, salt ^ 0x0A7111u));
    }

    PaintConcreteDecoration(reserved, groundRoutes);
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (auto* cell = cells.Next())
        SetupLAT(cell);
}

int RandomMapGenerator::GroundDecorationTile(uint32_t choice, int* materialPercent) const
{
    const int wetness = MapGenControls::Percent(config_.wetness);
    const int dark = wetness <= 50 ? 12 + 46 * wetness / 50 : 58 + 30 * (wetness - 50) / 50;
    const int roll = static_cast<int>(choice % 100);
    const int rocky = 2 * (100 - dark) / 5;
    const int material = roll < dark ? 0 : roll < dark + rocky ? 1 : 2;
    const int shares[] = {dark, rocky, 100 - dark - rocky};
    const int tiles[] = {roughTileIndex_, sandTileIndex_, greenTileIndex_};
    if (materialPercent) *materialPercent = shares[material];
    return tiles[material];
}

void RandomMapGenerator::PaintConcreteDecoration(const std::set<MapGenConnections::XY>& reserved,
                                                 const std::set<MapGenConnections::XY>& groundRoutes)
{
    const double chance = MapGenControls::PavementChance(config_.surfaceDensity);
    if (chance == 0 || clearToPaveLatIndex_ < 0) return;
    const auto& clear = GroundTypeFor(TileCellLandType(0, 0));
    bool canCoverRoutes = clear.buildable && !groundRoutes.empty();
    const auto buildable = [&](int tile) {
        if (!TileCellHasFrame(tile, 0) || TileCellRampType(tile, 0)) return false;
        const auto& ground = GroundTypeFor(TileCellLandType(tile, 0));
        canCoverRoutes = canCoverRoutes && std::equal(std::begin(clear.cost), std::end(clear.cost),
            std::begin(ground.cost), [](float before, float after) {
                return after >= before && (after > .01f) == (before > .01f);
            });
        return ground.buildable && ground.cost[2] > .01f;
    };
    if (!buildable(paveTileIndex_)) return;
    for (int mask = 1; mask <= 15; ++mask)
        if (!buildable(clearToPaveLatIndex_ + mask)) return;

    constexpr double unit = 1.0 / 4294967296.0;
    const uint32_t salt = config_.mapRngSeed ^ 0xC04CE7Eu;
    const auto scatter = [&](CellStruct anchor, int width, int height, bool tech) {
        // Roll once per site. Its shape uses separate seed bits, so changing
        // the slider cannot resize a patch that is present at both settings.
        const auto* center = GetCellAt(anchor.X, anchor.Y);
        if (!center || CoordHash(anchor.X, anchor.Y, salt ^ 0x652D1u) * unit >= chance) return;
        const int right = anchor.X + width - 1;
        const int bottom = anchor.Y + height - 1;
        const uint32_t profile = CoordHash(anchor.X, anchor.Y, salt ^ 0x6C351u);
        const double scale = (tech ? .56 : .68) + .68 * CoordHash(width, height, profile) * unit;
        const double angle = 6.283185307179586 * CoordHash(anchor.Y, anchor.X, profile ^ 0x7716u) * unit;
        const double alongX = std::cos(angle), alongY = std::sin(angle);
        const double length = (tech ? 2.33 : 2.60) * scale;
        const double breadth = (tech ? 1.15 : 1.82) * scale;
        const double reachBias = (tech ? .95 : 1.25) * (2 * CoordHash(width, anchor.X, profile ^ 0x36D1u) * unit - 1);
        const double sideBias = .38 * (2 * CoordHash(height, anchor.Y, profile ^ 0x431Bu) * unit - 1);
        const int padding = static_cast<int>(std::ceil(1.43 * length + std::hypot(reachBias, sideBias)));
        for (int y = anchor.Y - padding; y <= bottom + padding; ++y) {
            for (int x = anchor.X - padding; x <= right + padding; ++x) {
                const int dx = x - std::clamp(x, static_cast<int>(anchor.X), right);
                const int dy = y - std::clamp(y, static_cast<int>(anchor.Y), bottom);
                const bool footprint = dx == 0 && dy == 0;
                if (!footprint) {
                    const double u = (dx * alongX + dy * alongY - reachBias) / length;
                    const double v = (dy * alongX - dx * alongY - sideBias) / breadth;
                    const double edge = .70 * ShapeNoise(x, y, 3, profile) / 128.0
                        + .32 * (2 * CoordHash(x, y, profile ^ 0x416u) * unit - 1);
                    if (u * u + v * v > 1 + edge) continue;
                }
                auto* cell = GetCellAt(x, y);
                if (!cell || cell->Level != center->Level || cell->Height || cell->SlopeIndex
                    || cell->OverlayTypeIndex >= 0 || IsFixedTerrainCell(x,y)) continue;
                const bool foundation = tech && footprint;
                if (!foundation && ((cell->AltFlags & AltCellFlags_ContainsBuilding)
                    || (reserved.count({x, y}) && !(canCoverRoutes && groundRoutes.count({x, y}))))) continue;
                if (IsCliffBackCovered(cell) || IsWoodBridgeLanding(x, y) || IsHighWoodBridgeClearance(x, y))
                    continue;
                const int tile = cell->IsoTileTypeIndex;
                if (!IsPlaceholderTile(cell)
                    && !IsGroundDecorationTile(tile, roughTileIndex_, clearToRoughLatIndex_)
                    && !IsGroundDecorationTile(tile, sandTileIndex_, clearToSandLatIndex_)
                    && !IsGroundDecorationTile(tile, greenTileIndex_, clearToGreenLatIndex_)) continue;
                cell->IsoTileTypeIndex = paveTileIndex_;
            }
        }
    };
    for (const auto& start : startingPoints_)
        scatter(start.coords, 2, 2, false);
    for (const auto& structure : structures_) {
        if (structure.purpose != MapStructurePurpose::NeutralTech || !structure.typeName) continue;
        const auto type = std::find_if(neutralTechBuildings_.begin(), neutralTechBuildings_.end(),
            [&](const auto& tech) { return !_stricmp(tech.name, structure.typeName); });
        if (type != neutralTechBuildings_.end())
            scatter(structure.coords, type->width, type->height, true);
    }
}

std::array<std::array<int, 5>, 2> RandomMapGenerator::GroundRockOverlays() const
{
    static constexpr const char* names[2][5] = {
        {"TROCK01", "TROCK02", "TROCK03", "TROCK04", "TROCK05"},
        {"SROCK01", "SROCK02", "SROCK03", "SROCK04", "SROCK05"}
    };
    std::array<std::array<int, 5>, 2> rocks;
    for (size_t group = 0; group < rocks.size(); ++group) {
        for (size_t variant = 0; variant < rocks[group].size(); ++variant) {
            const auto found = std::find_if(overlayTypes_.begin(), overlayTypes_.end(), [&](const auto& type) {
                return type.isARock && !_stricmp(type.name.c_str(), names[group][variant]);
            });
            const auto index = found - overlayTypes_.begin();
            rocks[group][variant] = found != overlayTypes_.end() && index < 255 ? static_cast<int>(index) : -1;
        }
    }
    return rocks;
}

int RandomMapGenerator::SurfaceRockWeight(const MapCell* cell) const
{
    if (cell->SlopeIndex) return 0;
    const int tile = cell->IsoTileTypeIndex;
    if (ShoreSlot(tile)) {
        const auto* frame = TileCellAttrAt(tile, cell->Height);
        return frame && frame->hasFrame && frame->terrainType == 14 ? 13 : 0;
    }
    if (cell->Height) return 0;
    if (IsGroundDecorationTile(tile, sandTileIndex_, clearToSandLatIndex_))
        return config_.theater == 0 ? 20 : 10;
    return IsPlaceholderTile(cell) || IsGroundDecorationTile(tile, roughTileIndex_, clearToRoughLatIndex_)
        || IsGroundDecorationTile(tile, greenTileIndex_, clearToGreenLatIndex_) ? 10 : 0;
}

void RandomMapGenerator::ScatterSurfaceRocks(const std::set<MapGenConnections::XY>& reserved)
{
    std::vector<int> rocks;
    for (const auto& group : GroundRockOverlays())
        for (int rock : group)
            if (rock >= 0) rocks.push_back(rock);
    if (rocks.empty()) return;

    const uint32_t salt = config_.mapRngSeed ^ 0x20C75u;
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (auto* cell = cells.Next()) {
        const int x = cell->MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        // A clear cell has 10 chances in 4000. Shore rough and Temperate
        // gravel use 13 and 20 chances respectively.
        const int roll = CoordHash(x, y, salt) % 4000;
        if (roll >= 20 || roll >= SurfaceRockWeight(cell) || cell->OverlayTypeIndex >= 0
            || (cell->AltFlags & AltCellFlags_ContainsBuilding) || reserved.count({x, y})
            || IsStartClearArea(x, y) || IsWoodBridgeLanding(x, y) || IsHighBridgeObjectClearance(x, y)
            || std::any_of(terrainObjects_.begin(), terrainObjects_.end(), [&](const auto& object) {
                return object.coords.X == x && object.coords.Y == y;
            })) continue;
        cell->OverlayTypeIndex = rocks[CoordHash(x, y, salt ^ 0x2AC7u) % rocks.size()];
        cell->OverlayData = 0;
    }
}

void RandomMapGenerator::EnsureShoreBeach()
{
    EnsureShoreBeach(MapGenConnections::ShoreBeachCells(CaptureTerrainConnections()));
}

void RandomMapGenerator::EnsureShoreBeach(const std::map<MapGenConnections::XY, int>& beach, MapGenConnections::Snapshot* scene)
{
    if (!cellSlots_ || greenTileIndex_ < 0 || beach.empty()) return;
    std::set<MapGenConnections::XY> objects;
    for (const auto& object : terrainObjects_)
        objects.emplace(object.coords.X, object.coords.Y);
    std::set<MapGenConnections::XY> repairHuts;
    for (const auto& structure : structures_)
        if (structure.purpose == MapStructurePurpose::BridgeRepair)
            repairHuts.emplace(structure.coords.X, structure.coords.Y);
    std::vector<MapCell*> painted;
    painted.reserve(beach.size());
    for (const auto& entry : beach)
    {
        const auto& at = entry.first;
        auto* cell = GetCellAt(at.first, at.second);
        // Native bridge decks are overlays. ShoreBeachCells already
        // excludes wet frames and pavement, so paint the dry TMP beneath
        // every deck without changing its overlay or three-lane alignment.
        if (!cell) continue;
        const bool deck = MapGenBridgeTiles::High(cell->OverlayTypeIndex) || MapGenBridgeTiles::Low(cell->OverlayTypeIndex);
        const bool fixedNative = frozenTerrainReservations_ && frozenTerrainReservations_->Contains(at);
        const bool deckFloor = fixedNative && frozenTerrainReservations_->AllowsDeckFloorArt(at);
        if ((fixedNative && !deckFloor) || (!deck && cell->OverlayTypeIndex >= 0)
            || (!deck && !deckFloor && IsFixedTerrainCell(at.first,at.second))
            || cell->SlopeIndex
            || ((cell->AltFlags & AltCellFlags_ContainsBuilding) && !repairHuts.count(at)) || objects.count(at)
            || IsDirtRoadTile(cell) || IsPavedRoadTile(cell) || IsPavedRoadEndTile(cell)) continue;
        cell->IsoTileTypeIndex = greenTileIndex_;
        cell->Height = 0;
        painted.push_back(cell);
    }
    for (auto* cell : painted) {
        SetupLAT(cell);
        if (scene) {
            const int x = cell->MapCoords & 0xffff, y = static_cast<unsigned>(cell->MapCoords) >> 16;
            auto& frame = scene->cells.at({x,y});
            frame.tile = cell->IsoTileTypeIndex;
            frame.sub = cell->Height;
            frame.sand = IsGreenGroundTile(cell);
        }
    }
}

// ---------------------------------------------------------------------------
// Step 1 - PrepareLATDensities (sub_5A38C0, 0x5A38C0 - 0x5A3A50).
//
//     half = this[23] * 0.01;                    // the vegetation density
//     for every diamond cell:
//         if (IsShoreTile(cell))                 // sub_4865B0
//             // the vanilla walks the 5x5 block around the cell but stores
//             // through the SAME work pointer, so it is one write:
//             work.double(+0x28) = 0.005;
//             work.double(+0x20) = 0.0;
//             work.double(+0x18) = 0.02 * half * 10.0;
//         else if (work.double(+0x28) == 0.0)
//             work.double(+0x28) = 0.005;
//             work.double(+0x18) = 0.02 * half;
//             work.double(+0x20) = 0.005;
//
// The else condition is `== 0.0`, read straight off the disassembly: 0x5A39F8
// compares +0x28 against dbl_7E2800 (measured 0.0), 0x5A3A00 tests AH bit 6
// (C3) and 0x5A3A03 `jz`es past the body when C3 is clear - so the body runs
// when the two are EQUAL. Nothing has written +0x28 before this stage and
// WorkCell's constructor zeroes it, so on a fresh map EVERY non-shore cell
// takes the branch; that is what gives the LAT scatter its probabilities.
//
// No RNG.
// ---------------------------------------------------------------------------
void RandomMapGenerator::PrepareLATDensities()
{
    if (cellSlots_ == nullptr || workCells_ == nullptr)
        return;

    // this[23] - the vegetation density rolled by sub_597260 into
    // GlobalMapOptions::vegetation (60..100 with the shipped rmgmd.ini).
    const double half = VegetationPercent() * 0.01;
    const int side = size_.workSide;

    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);                  // 0x5a38d4
    while (MapCell* cell = it.Next())
    {
        const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
        const int16_t y = static_cast<int16_t>(
                              static_cast<uint32_t>(cell->MapCoords) >> 16);
        WorkCell& w = workCells_[x + side * y];            // 0x5a3920

        // The three density doubles are at +0x18, +0x20 and +0x28 (pinned by
        // the disassembly - Hex-Rays renders them through mixed dword and qword
        // accesses, which reads like +0x0C / +0x10 / +0x14).
        double* const density18 = reinterpret_cast<double*>(w.data + 6);
        double* const density20 = reinterpret_cast<double*>(w.data + 8);
        double* const density28 = reinterpret_cast<double*>(w.data + 10);

        if (IsShoreTile(cell))                             // 0x5a3922 sub_4865B0
        {
            // The vanilla walks the 5x5 block around the cell
            // (0x5a3938 - 0x5a39e0) but stores through the SAME `work` pointer
            // every iteration - the base never changes - and the block always
            // contains the cell itself, which is inside the diamond. So the
            // walk collapses to these three writes.
            *density28 = 0.005;                            // 0x7ED7D8 / 0x7ED7DC
            *density20 = 0.0;                              // 0x5a39b6 / 0x5a39b9
            *density18 = 0.02 * half * 10.0;               // 0x7ED7E0, x 10.0
        }
        else if (*density28 == 0.0)                        // 0x5a39f5 - 0x5a3a03
        {
            // Taken by every non-shore cell on a fresh map: nothing writes
            // +0x28 before this stage and WorkCell's constructor zeroes it.
            // With the condition inverted the three densities stayed 0 and
            // ScatterLATBlobs produced nothing at all.
            *density28 = 0.005;
            *density18 = 0.02 * half;
            *density20 = 0.005;
        }
    }
}

// ---------------------------------------------------------------------------
// Step 2 - ScatterLATBlobs (sub_5A3AE0, 0x5A3AE0 - 0x5A4279).
//
//   1. clear work dword +0x3C on every cell;
//   2. draw three "blob count" uniforms n = F2I64(Random() * 4.889443517869674e-9
//      + 20.0) clipped to <= 40 (so 20..40 each); in draw order they are the
//      Rough, Sand and Green blob counts (var_4C / var_54 / var_3C);
//   3. for every cell that is a placeholder tile, flat (SlopeIndex == 0), with
//      no overlay, no object and work.byte(+0x45) == 0, take the FIRST branch
//      that fires:
//          u <  work.double(+0x18)                    -> RoughTile
//          u >= +0x18 and u <  +0x28                  -> SandTile
//          u >= +0x18 and u >= +0x28 and u <  +0x20   -> GreenTile
//          (all three thresholds cleared -> no blob at all)
//      and place a blob: PlaceBlob(cell, type, F2I64(clip(Gaussian() * span +
//      centre, [4, 80])), slot = x + (y * slotStride_), false) with span/centre taken
//      from the matching n (20 / n, or the 38 / 42 fallback);
//   4. SetupLAT for every cell;
//   5. the tree-patch loop (see ScatterTrees);
//   6. the overlay tail: m = sub_42B1F0() / 200 = 2 * W * (H + 4) / 200,
//      n uniform in [0, m], then up to 5 * n iterations that pick a random work
//      slot, require the cell to have no overlay, write OverlayTypeIndex =
//      168 + (0..4) when the tile is in the ClearToSandLat family or
//      173 + (0..4) when it is a placeholder / green ground, then zero
//      cell[+0x11E] and call RecalcAttributes(cell, -1).
//
// RNG: three uniforms, then 1..3 per candidate cell, one Gaussian or more per
// blob, the patch loop's draws, and the overlay loop's two per iteration.
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// IsClearToSandLatTile - sub_486790 (0x486790 - 0x4867B4).
//
//     return tile >= clearToSandLatIndex_ && tile < clearToSandLatIndex_ + 16;
//
// Note the vanilla does NOT guard against the family index being unset (-1),
// and neither does this: with an unset index the comparison would accept
// tiles 0..14, exactly as the engine's would.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::IsClearToSandLatTile(const MapCell* cell) const
{
    if (cell == nullptr)
        return false;
    const int tile = cell->IsoTileTypeIndex;
    return tile >= clearToSandLatIndex_ && tile < clearToSandLatIndex_ + 16;
}

bool RandomMapGenerator::CanDecorateCoastalFloor(int x,int y) const
{
    const auto* c=GetCellAt(x,y);
    if(!c || decorativeTerrain_.empty() || IsWoodBridgeLanding(x,y))return false;
    const int index=x+size_.workSide*y;
    const uint8_t mark=decorativeTerrain_[index];
    // These features pin their shape with the hill-protection byte. Their
    // ordinary upper floor is still entitled to the usual ground decoration.
    if(!(mark&(16|32)) || (mark&3) || c->Level<=baseLevel_ || c->SlopeIndex || c->OverlayTypeIndex>=0
        || !IsMorphableTile(c->IsoTileTypeIndex) || IsWaterTile(c) || IsShoreTile(c) || IsCliffFamilyTile(c) || IsRampArtCell(c)
        || (c->AltFlags&AltCellFlags_ContainsBuilding) || IsStartClearArea(x,y) || IsHighWoodBridgeClearance(x,y)
        || (!hillFlatLevels_.empty() && hillFlatLevels_[index]>=0) || (!startHillFlats_.empty() && startHillFlats_[index]))return false;
    for(const auto& object:terrainObjects_)if(object.coords.X==x && object.coords.Y==y)return false;
    return true;
}

bool RandomMapGenerator::CanUseGroundDecoration(int plain, int transition) const
{
    const auto& clear = GroundTypeFor(TileCellLandType(0, 0));
    const auto matchesClear = [&](int tile) {
        if (!TileCellHasFrame(tile, 0) || TileCellRampType(tile, 0)) return false;
        const auto& painted = GroundTypeFor(TileCellLandType(tile, 0));
        return painted.buildable == clear.buildable
            && std::equal(std::begin(clear.cost), std::end(clear.cost), std::begin(painted.cost));
    };
    if (!matchesClear(plain)) return false;
    for (int mask = 1; transition >= 0 && mask <= 15; ++mask)
        if (!matchesClear(transition + mask)) return false;
    return true;
}

void RandomMapGenerator::ScatterLATBlobs(const std::set<MapGenConnections::XY>& reserved,
                                         const std::set<MapGenConnections::XY>& groundRoutes)
{
    if (cellSlots_ == nullptr || workCells_ == nullptr)
        return;

    const int side = size_.workSide;

    const std::set<MapGenConnections::XY> noRoutes;
    const auto routesFor = [&](int tile, int transition) -> const std::set<MapGenConnections::XY>& {
        return !groundRoutes.empty() && CanUseGroundDecoration(tile, transition) ? groundRoutes : noRoutes;
    };
    const auto& roughRoutes = routesFor(roughTileIndex_, clearToRoughLatIndex_);
    const auto& sandRoutes = routesFor(sandTileIndex_, clearToSandLatIndex_);
    const auto& greenRoutes = routesFor(greenTileIndex_, clearToGreenLatIndex_);
    const bool paintRoutes = !roughRoutes.empty() || !sandRoutes.empty() || !greenRoutes.empty();

    // One raw-uniform draw in [0, 1): the vanilla's
    // `Randomizer::Random * 2.328306437080797e-10`.
    const auto uniform = [&]() -> double
    {
        return static_cast<double>(static_cast<uint32_t>(rng_.Next()))
             * kUnitScale;
    };

    // ---- 1. clear the access mark (work dword +0x3C) on every cell ---------
    // 0x5a3af8 - 0x5a3b35.
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
            const int16_t y = static_cast<int16_t>(
                                  static_cast<uint32_t>(cell->MapCoords) >> 16);
            workCells_[x + side * y].data[15] = 0;
        }
    }

    // ---- 2. the three blob counts (0x5a3b47 - 0x5a3be6) --------------------
    // Each is F2I64(Random() * 21 * kUnitScale + 20.0), rejected while > 40,
    // i.e. uniform in 20..40. The draw order is Rough, Sand, Green - the three
    // stack slots the vanilla keeps them in are var_4C (0x5a3b82), var_54
    // (0x5a3bb2) and var_3C (0x5a3be2) and the rough branch loads var_4C
    // (0x5a3c8e), the sand branch var_54 (0x5a3d69) and the green branch var_3C
    // (0x5a3e45).
    const auto drawBlobCount = [&]() -> int
    {
        int n;
        do
        {
            n = F2I64(uniform() * 21.0 + 20.0);
        }
        while (n > 40);
        return n;
    };
    const int countRough = drawBlobCount();               // 0x5a3b62 var_4C
    const int countSand = drawBlobCount();                // 0x5a3b92 var_54
    const int countGreen = drawBlobCount();               // 0x5a3bc2 var_3C

    // The clipped Gaussian + PlaceBlob every branch ends with (0x5a3c92 -
    // 0x5a3d3a, 0x5a3d6d - 0x5a3e16, 0x5a3e49 - 0x5a3ef7): span 20 / centre n,
    // replaced by 38 / 42 when the window would not fit, clipped to [4, 80].
    const auto placeBlob = [&](MapCell* cell, int tileIndex, int centre, int slot,
                               const std::set<MapGenConnections::XY>& routes)
    {
        double span = 20.0;
        double mean = static_cast<double>(centre);
        if (mean - 20.0 > 80.0 || mean + 20.0 < 4.0)
        {
            span = 38.0;
            mean = 42.0;
        }
        double size;
        do
        {
            size = rng_.Gaussian() * span + mean;
        }
        while (size < 4.0 || size > 80.0);
        PlaceBlob(cell, tileIndex, F2I64(size), slot, false, reserved, false, routes);
    };

    // ---- 3. the LAT pass (0x5a3bea - 0x5a3f0a) ----------------------------
    // The comparison directions are the vanilla's. Each pair compares the raw
    // uniform draw against the density and then tests AH bit 0 (C0), which the
    // x87 sets only when the draw is BELOW the density:
    //     0x5a3c85 test ah,1 / 0x5a3c88 jz  -> uniform >= +0x18 -> nested levels
    //     0x5a3d60 test ah,1 / 0x5a3d63 jz  -> uniform >= +0x28 -> SandTile
    //     0x5a3e3c test ah,1 / 0x5a3e3f jz  -> uniform >= +0x20 -> no blob
    // The fall-through of the FIRST test runs into 0x5a3d34 `mov eax,
    // IsoTileTypeIndex_3` = roughTileIndex_, so the low-vegetation branch is the
    // ROUGH tile. The fall-through of the third runs into 0x5a3eea `mov edx,
    // IsoTileTypeIndex_1` = greenTileIndex_, so the third is the GREEN tile.
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
            const int16_t y = static_cast<int16_t>(
                                  static_cast<uint32_t>(cell->MapCoords) >> 16);
            WorkCell& w = workCells_[x + side * y];

            const double density18 =
                *reinterpret_cast<const double*>(w.data + 6);
            const double density20 =
                *reinterpret_cast<const double*>(w.data + 8);
            const double density28 =
                *reinterpret_cast<const double*>(w.data + 10);

            // 0x5a3c47: placeholder tile, flat, no overlay, no object and not
            // hill-protected.
            const bool route = paintRoutes && groundRoutes.count({x,y});
            if (!IsPlaceholderTile(cell)
                || cell->SlopeIndex != 0
                || cell->OverlayTypeIndex != -1
                || (cell->AltFlags & AltCellFlags_ContainsBuilding) != 0
                || (!route && (reserved.count({x,y})
                    || (w.Byte(69) != 0 && !CanDecorateCoastalFloor(x,y)))))
                continue;

            const int slot = x + (y * slotStride_);                // 0x5a3c67

            if (uniform() >= density18)                   // 0x5a3c88
            {
                if (uniform() >= density28)               // 0x5a3d63
                {
                    if (uniform() < density20)            // 0x5a3e3f
                        placeBlob(cell, greenTileIndex_, countGreen, slot, greenRoutes);
                }
                else
                {
                    placeBlob(cell, sandTileIndex_, countSand, slot, sandRoutes);
                }
            }
            else
            {
                placeBlob(cell, roughTileIndex_, countRough, slot, roughRoutes);
            }
        }
    }

    // A compact cliff island can miss every low-probability seed. Give an
    // otherwise undressed coastal feature one bounded connected patch, using
    // the same actual flat-floor and protection checks as the ordinary pass.
    if(!decorativeTerrain_.empty()) {
        std::vector<uint8_t> seen(decorativeTerrain_.size(),0);
        CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto* c=it.Next()) {
            const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16,index=x+side*y;
            if(seen[index] || !(decorativeTerrain_[index]&(16|32)))continue;
            std::vector<int> group{index},floor;seen[index]=1;bool dressed=false;
            for(size_t q=0;q<group.size();++q) {
                const int xx=group[q]%side,yy=group[q]/side;const auto* ground=GetCellAt(xx,yy);
                if (!reserved.count({xx,yy}) && CanDecorateCoastalFloor(xx,yy)) {
                    floor.push_back(group[q]);dressed|=!IsPlaceholderTile(ground);
                }
                for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
                    const int nx=xx+dx,ny=yy+dy;
                    if(!GetCellAt(nx,ny))continue;
                    const int ni=nx+side*ny;
                    if(!seen[ni] && (decorativeTerrain_[ni]&(16|32))){seen[ni]=1;group.push_back(ni);}
                }
            }
            if(dressed || floor.size()<8)continue;
            const auto seed=*std::min_element(floor.begin(),floor.end(),[&](int a,int b) {
                return CoordHash(a%side,a/side,config_.mapRngSeed^0xC0A57u)<CoordHash(b%side,b/side,config_.mapRngSeed^0xC0A57u);
            });
            const int tile=(CoordHash(seed%side,seed/side,config_.mapRngSeed)&1u)?roughTileIndex_:sandTileIndex_;
            if (TileCellHasFrame(tile,0)) {
                const int count = (std::min)(24,(std::max)(4,static_cast<int>(floor.size())/5));
                const auto& routes = tile == roughTileIndex_ ? roughRoutes : sandRoutes;
                PlaceBlob(GetCellAt(seed%side,seed/side),tile,count,seed,false,reserved,false,routes);
            }
        }
    }

    // ---- 4. SetupLAT refresh (0x5a3f19 - 0x5a3f2e) ------------------------
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
            SetupLAT(cell);
    }

    // ---- 5. the green patch loop ------------------------------------------
    PlaceGreenPatches();                                  // 0x5a3f6c - 0x5a40bd

    ScatterSurfaceOverlays(reserved);
}

void RandomMapGenerator::ScatterSurfaceOverlays(const std::set<MapGenConnections::XY>& reserved)
{
    const int slotCount = size_.workSide * size_.workSide;
    const auto uniform = [&]() {
        return static_cast<double>(static_cast<uint32_t>(rng_.Next())) * kUnitScale;
    };
    // ---- 6. the overlay tail (0x5a40df - 0x5a4271) ------------------------
    // m = sub_42B1F0() / 200 = 2 * W * (H + 4) / 200, then at most n successful
    // plantings (n uniform in [0, m]) out of at most 5 * n attempts.
    const int overlayRange = (2 * size_.mapWidth * (size_.mapHeight + 4)) / 200;

    int overlayCount;
    do
    {
        overlayCount = F2I64(uniform() * static_cast<double>(overlayRange + 1));
    }
    while (overlayCount > overlayRange);                  // 0x5a4119

    int successes = 0;                                    // v37
    int attempts = 0;                                     // v35
    for (;;)
    {
        if (successes >= overlayCount)                    // 0x5a4133
            return;

        // A random work slot whose packed coords are not (0,0) - no attempt cap
        // here, unlike the patch loop above (0x5a4141 - 0x5a419c). The index
        // draw keeps the vanilla's `while (index > slotCount - 1)` rejection:
        // kUnitScale carries a (1 + 2^-32) factor, so a raw 0xFFFFFFFF really
        // can scale to exactly 1.0.
        int packed;
        do
        {
            int slot;
            do
            {
                slot = F2I64(uniform() * static_cast<double>(slotCount));
            }
            while (slot > slotCount - 1);
            packed = workCells_[slot].MapCoords();
        }
        while (packed == 0);

        const int16_t ovX = static_cast<int16_t>(packed & 0xFFFF);
        const int16_t ovY = static_cast<int16_t>(
                                   static_cast<uint32_t>(packed) >> 16);
        MapCell* cell = CellAt(ovX, ovY);

        // [port side] This kind of random ground overlay (168..177 - what FA2 shows as
        // rubble / mounds on sand, the "rocks" the user saw at (109,111)) is not placed
        // inside the 6x6 start-point clearing. Skipping the cell and re-rolling leaves
        // the overlay count targets elsewhere untouched. Tech-building foundation cells
        if (IsStartClearArea(ovX, ovY) || reserved.count({ovX, ovY})
            || (cell->AltFlags & AltCellFlags_ContainsBuilding) != 0)
            continue;

        if (cell->OverlayTypeIndex == -1)                 // 0x5a41cd
        {
            int type = -1;
            if (IsClearToSandLatTile(cell))               // 0x5a41d5
            {
                int pick;
                do
                {
                    pick = F2I64(uniform() * 5.0);
                }
                while (pick > 4);
                type = pick + 168;
            }
            else if (IsPlaceholderTile(cell)
                     || IsGreenGroundTile(cell))          // 0x5a421f
            {
                int pick;
                do
                {
                    pick = F2I64(uniform() * 5.0);
                }
                while (pick > 4);
                type = pick + 173;
            }

            // The legacy decoration range overlaps ore in some rules sets.
            // A zero ore budget must cover this tail as well as AddTiberium.
            if (type >= 0 && !((settings_.MinTiberium <= 0 && settings_.MaxTiberium <= 0)
                              && ToTiberiumIdx(type) >= 0))
                cell->OverlayTypeIndex = type;            // 0x5a424c

            // 0x5a424f zeroes the cell byte at +0x11E, which the port does not
            // model and never writes - a no-op here.
            RecalcAttributes(cell, -1);                   // 0x5a4259
            ++successes;                                  // 0x5a425e
        }

        ++attempts;
        if (attempts >= 5 * overlayCount)                 // 0x5a4271
            return;
    }
}

// ---------------------------------------------------------------------------
// Step 3 - ResetLATDensityFields (the inline loop at 0x59923E - 0x5992A9).
//
//     sub_578350();                           // iterator reset
//     while (cell = CellIteratorNext())
//     {
//         work = &workArray[80 * (x + workSide * y)];
//         work[+0x28] = dword_7ED7F0;         // the double at +0x28 = 0.005
//         work[+0x2C] = dword_7ED7F4;
//         work[+0x20] = dword_7ED7F8;         // the double at +0x20 = 0.001
//         work[+0x24] = dword_7ED7FC;
//     }
//
// The two doubles are 0x3F747AE147AE147B (0.005) and 0x3F50624DD2F1A9FC
// (0.001), read from the image (0x7ED7F0..0x7ED7FC). No RNG.
// ---------------------------------------------------------------------------
void RandomMapGenerator::ResetLATDensityFields()
{
    if (cellSlots_ == nullptr || workCells_ == nullptr)
        return;

    const int side = size_.workSide;

    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);                  // 0x59923e sub_578350
    while (MapCell* cell = it.Next())                      // 0x599248
    {
        const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
        const int16_t y = static_cast<int16_t>(
                              static_cast<uint32_t>(cell->MapCoords) >> 16);
        WorkCell& w = workCells_[x + side * y];            // 0x599251 - 0x59927b

        // The vanilla stores four dwords (0x599283 - 0x599298):
        //   +0x28 / +0x2C = 0x7ED7F0 / 0x7ED7F4  ->  the double 0.005
        //   +0x20 / +0x24 = 0x7ED7F8 / 0x7ED7FC  ->  the double 0.001
        // Note it does NOT touch +0x18, so a shore cell keeps the value
        // PrepareLATDensities gave it.
        *reinterpret_cast<double*>(w.data + 10) = 0.005;
        *reinterpret_cast<double*>(w.data + 8) = 0.001;
    }
}

// ---------------------------------------------------------------------------
// Step 4 - ScatterRocks (sub_5A4280, 0x5A4280 - 0x5A45DD).
//
//   1. clear work dword +0x3C on every cell;
//   2. for every cell that is a placeholder tile, flat and unprotected
//      (work.byte(+0x45) == 0), draw once and on
//          Random() * 2^-32 < work.double(+0x28)      // 0.005
//      place a rock blob:
//          PlaceBlob(cell, roughTileIndex_ /* dword_ABC2B8 */,
//                    F2I64(clip(Gaussian() * 15.0 + 20.0, [4, 60])),
//                    x + (y * slotStride_), false);
//   3. SetupLAT for every cell;
//   4. the same tree-patch loop as step 2.
//
// RNG: one uniform per candidate cell, one clipped Gaussian per rock, then the
// patch loop's draws.
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// PlaceGreenPatches - the loop the vanilla INLINES TWICE: at the end of
// sub_5A3AE0 (0x5a3f6c - 0x5a40bd) and at the end of sub_5A4280 (0x5a4433 -
// 0x5a45cf), with identical code.
//
//     target = F2I64( (this[25] * 0.1 + 0.7) * (this[23] * 0.01) * this[191] )
//     while (target > 0)
//     {
//         if (patches >= 100) break;
//         for (attempts = 0; ; )                 // up to 200 attempts
//         {
//             do { slot = sub_598030(0, side*side - 1); }
//             while (work[slot].coords == (0,0));
//             ++attempts;
//             if (attempts > 200) { coords = (0,0); break; }
//             if (IsPlaceholderTile(GetCellAt(coords))) break;
//         }
//         size  = clip(Gaussian() * 0.1 + 0.2, [0.05, 0.4]);
//         count = F2I64(clip(Gaussian() * 10 + 25, [10, 35]));
//         target -= ScatterTrees(GetCellAt(coords), count, size);
//         ++patches;
//     }
//
// this[25] = config_.sizeSlider, this[23] = GlobalMapOptions::vegetation
// (60..100) and this[191] = RMGSettings::MaxTrees (600) - so the budget is
// 252..600 and the 100-patch cap always wins.
//
// Note the slot pick uses sub_598030, i.e. the port's RandomFloatRange (float
// scaling + upper rejection), NOT Randomizer::RandomRanged.
// ---------------------------------------------------------------------------
void RandomMapGenerator::PlaceGreenPatches()
{
    const int slotCount = size_.workSide * size_.workSide;

    int remaining = F2I64(
        (static_cast<double>(config_.sizeSlider) * 0.1 + 0.7)
        * (VegetationPercent() * 0.01)
        * static_cast<double>(settings_.MaxTrees));

    int patches = 0;
    while (remaining > 0)
    {
        if (patches >= 100)
            break;

        int16_t chosenX = 0;
        int16_t chosenY = 0;
        int attempts = 0;
        for (;;)
        {
            int packed;
            do
            {
                const int slot = rng_.RandomFloatRange(0, slotCount - 1);
                packed = workCells_[slot].MapCoords();
            }
            while (packed == 0);

            ++attempts;
            if (attempts > 200)
            {
                chosenX = 0;
                chosenY = 0;
                break;
            }

            chosenX = static_cast<int16_t>(packed & 0xFFFF);
            chosenY = static_cast<int16_t>(
                          static_cast<uint32_t>(packed) >> 16);
            if (IsPlaceholderTile(CellAt(chosenX, chosenY)))
                break;
        }

        double size;
        do
        {
            size = rng_.Gaussian() * 0.1 + 0.2;
        }
        while (size < 0.05 || size > 0.4);

        double count;
        do
        {
            count = rng_.Gaussian() * 10.0 + 25.0;
        }
        while (count < 10.0 || count > 35.0);

        remaining -= ScatterTrees(CellAt(chosenX, chosenY), F2I64(count), size);
        ++patches;
    }
}

void RandomMapGenerator::ScatterRocks(const std::set<MapGenConnections::XY>& reserved,
                                      const std::set<MapGenConnections::XY>& groundRoutes)
{
    if (cellSlots_ == nullptr || workCells_ == nullptr)
        return;

    const int side = size_.workSide;
    const std::set<MapGenConnections::XY> noRoutes;
    const auto& routes = !groundRoutes.empty() && CanUseGroundDecoration(roughTileIndex_, clearToRoughLatIndex_)
        ? groundRoutes : noRoutes;

    const auto uniform = [&]() -> double
    {
        return static_cast<double>(static_cast<uint32_t>(rng_.Next()))
             * kUnitScale;
    };

    // ---- 1. clear the access mark (work dword +0x3C) on every cell ---------
    // 0x5a4298 - 0x5a42d5.
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
            const int16_t y = static_cast<int16_t>(
                                  static_cast<uint32_t>(cell->MapCoords) >> 16);
            workCells_[x + side * y].data[15] = 0;
        }
    }

    // ---- 2. the rock pass (0x5a42e7 - 0x5a43e6) ---------------------------
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
            const int16_t y = static_cast<int16_t>(
                                  static_cast<uint32_t>(cell->MapCoords) >> 16);
            WorkCell& w = workCells_[x + side * y];

            if (!IsPlaceholderTile(cell))                   // 0x5a4328
                continue;
            const bool route = routes.count({x,y}) != 0;
            if (cell->SlopeIndex != 0 || (!route && (reserved.count({x,y})
                || (w.Byte(69) != 0 && !CanDecorateCoastalFloor(x,y)))))
                continue;
            // [port side] A rock seed is never picked inside the 6x6 start-point clearing.
            if (IsStartClearArea(x, y))
                continue;
            // [port side] A rock seed is never picked on a tech-building foundation. The
            // spread loop blocks foundation cells in PlaceBlob, but the seed itself is
            // chosen outside that loop, so it has to be blocked here - otherwise the rock
            if ((cell->AltFlags & AltCellFlags_ContainsBuilding) != 0)
                continue;

            // 0x5a4382: the probability is work.double(+0x28), which the stage's
            // inline reset has just set to 0.005 on every cell.
            const double density28 =
                *reinterpret_cast<const double*>(w.data + 10);
            if (uniform() >= density28)
                continue;

            double size;
            do                                              // 0x5a439a - 0x5a43ba
            {
                size = rng_.Gaussian() * 15.0 + 20.0;
            }
            while (size < 4.0 || size > 60.0);

            // The rocks use RoughTile (dword_ABC2B8). The slot argument is the
            // vanilla's own expression, which carries the y << 16 term too
            // (sub_5A3AE0's equivalent is the clean x + (y * slotStride_)); harmless,
            // since +0x3C is cleared per call and only compared for equality.
            PlaceBlob(cell, roughTileIndex_, F2I64(size),
                      cell->MapCoords + (static_cast<int>(y) << 9), false, reserved,
                      /*avoidStartClear=*/true, routes);
        }
    }

    // ---- 3. SetupLAT refresh (0x5a43f5 - 0x5a440a) ------------------------
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
            SetupLAT(cell);
    }

    // ---- 4. the same green patch loop -------------------------------------
    PlaceGreenPatches();                                    // 0x5a4433 - 0x5a45cf
}

// ---------------------------------------------------------------------------
// PlaceBlob - sub_5A4B60 (0x5A4B60 - 0x5A4FB0).
//
// Best-first growth of at most `count` cells from
// `cell`. Each accepted cell gets
//     cell->IsoTileTypeIndex = tileIndex;
//     work.dword(+0x3C)      = slotIndex;
// The seed itself is stamped with slotIndex first, which is what keeps the blob
// from re-entering itself; a neighbour is accepted when its work dword differs
// from slotIndex, it has no object, no overlay, no cell[+0x11C], and it is a
// placeholder tile - or, when `allowLatToLat` is set, a Pave / MiscPave tile.
// The original heap key used radial distance plus independent jitter. The
// current key ranks cells by stretched distance and patch-scale contour noise.
//
// See 5A4B60_5A45E0.c for the full pseudocode (including the 20-byte heap
// control block and its sift-up/sift-down).
// ---------------------------------------------------------------------------
void RandomMapGenerator::PlaceBlob(MapCell* cell, int tileIndex, int count,
                                   int slotIndex, bool allowLatToLat,
                                   const std::set<MapGenConnections::XY>& reserved, bool avoidStartClear,
                                   const std::set<MapGenConnections::XY>& groundRoutes,
                                   std::optional<uint32_t> patchSeed)
{
    if (cell == nullptr || count <= 0)
        return;

    // The eight Neighbours offsets (0x89F688): N NE E SE S SW W NW.
    static const int16_t kDirX[8] = { 0,  1,  1,  1,  0, -1, -1, -1 };
    static const int16_t kDirY[8] = { -1, -1,  0,  1,  1,  1,  0, -1 };

    // One 8-byte pool node: the packed coords and the float priority.
    // 0x5a4b72: 10 * count nodes; 0x5a4bcc: room for 10 * count + 1 pointers
    // (the heap is 1-based, so slot 0 stays unused).
    struct BlobNode
    {
        int   packed;
        float priority;
    };

    const int capacity = 10 * count;
    std::vector<BlobNode> pool(static_cast<size_t>(capacity));
    std::vector<int> heap;
    heap.push_back(-1);

    // sift-up insert (0x5a4c58 - 0x5a4cab). The vanilla refuses the node while
    // the heap already holds `capacity` entries.
    const auto push = [&](int node)
    {
        if (static_cast<int>(heap.size()) >= capacity)
            return;
        heap.push_back(node);
        int i = static_cast<int>(heap.size()) - 1;
        while (i > 1 && pool[heap[i / 2]].priority > pool[heap[i]].priority)
        {
            const int t = heap[i / 2];
            heap[i / 2] = heap[i];
            heap[i] = t;
            i /= 2;
        }
    };

    // Pop the root and sift down (sub_5AD870(1), 0x5a4cbc - 0x5a4cdd).
    const auto pop = [&]() -> int
    {
        if (heap.size() <= 1)
            return -1;
        const int root = heap[1];
        heap[1] = heap.back();
        heap.pop_back();
        const int last = static_cast<int>(heap.size()) - 1;
        int i = 1;
        for (;;)
        {
            int m = i;
            const int l = 2 * i;
            const int r = 2 * i + 1;
            if (l <= last && pool[heap[l]].priority < pool[heap[m]].priority)
                m = l;
            if (r <= last && pool[heap[r]].priority < pool[heap[m]].priority)
                m = r;
            if (m == i)
                break;
            const int t = heap[i];
            heap[i] = heap[m];
            heap[m] = t;
            i = m;
        }
        return root;
    };

    const int16_t seedX = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
    const int16_t seedY = static_cast<int16_t>(
                              static_cast<uint32_t>(cell->MapCoords) >> 16);
    if (reserved.count({seedX,seedY}) && !groundRoutes.count({seedX,seedY})) return;
    const bool coastalFloor=CanDecorateCoastalFloor(seedX,seedY);
    // Stretch the frontier along a seeded direction and displace it in
    // units of the patch radius. The small per-cell jitter breaks ties;
    // connectivity, protected floors and the requested paint count still
    // come from the original flood. Sampling the field consumes no RNG.
    const uint32_t contourSeed = patchSeed.value_or(CoordHash(seedX,seedY,config_.mapRngSeed));
    const double scale = (std::max)(2.0,std::sqrt(count/3.141592653589793));
    const double angle = (contourSeed%1024)*.006135923151543;
    const double axisX = std::cos(angle), axisY = std::sin(angle);
    // Surface paint keeps the full patch profile on every terrain setting.
    constexpr double gain = 1.0;
    const double stretch = 1.0 + gain*.6*((contourSeed>>10)%256)/255.0;

    int nextNode = 0;
    pool[nextNode].packed = cell->MapCoords;            // 0x5a4c23
    pool[nextNode].priority = 0.0f;                     // 0x5a4c25
    WorkAt(seedX, seedY).data[15] = slotIndex;          // 0x5a4c4f (+0x3C)
    push(nextNode);
    ++nextNode;

    int processed = 0;                                  // v45
    int current = pop();                                // 0x5a4cae - 0x5a4ce6
    while (current >= 0)
    {
        const int packed = pool[current].packed;
        const int16_t cx = static_cast<int16_t>(packed & 0xFFFF);
        const int16_t cy = static_cast<int16_t>(
                               static_cast<uint32_t>(packed) >> 16);

        // [port side] A rock blob covers neither start-clearing cells nor tech-building
        // foundation cells. The spread candidates below already exclude foundation
        // cells, but the seed cell is not part of that loop, so it is blocked here as
        const bool stampBlocked
            = (avoidStartClear && IsStartClearArea(cx, cy))
           || IsFixedTerrainCell(cx,cy)
           || ((CellAt(cx, cy)->AltFlags & AltCellFlags_ContainsBuilding) != 0);
        if (!stampBlocked)
            CellAt(cx, cy)->IsoTileTypeIndex = tileIndex;   // 0x5a4d13

        for (int k = 0; k < 8; ++k)                     // 0x5a4d44 - 0x5a4f42
        {
            const int16_t nx = static_cast<int16_t>(cx + kDirX[k]);
            const int16_t ny = static_cast<int16_t>(cy + kDirY[k]);
            if (!CellExists(nx, ny) || IsFixedTerrainCell(nx,ny))
                continue;
            // [port side] Clearing cells never enter the candidate set, so rocks cannot creep into the start area.
            if (avoidStartClear && IsStartClearArea(nx, ny))
                continue;

            MapCell* nb = CellAt(nx, ny);
            if (!(IsPlaceholderTile(nb)
                  || (allowLatToLat && (IsMiscPaveTile(nb) || IsPaveTile(nb)))))
                continue;                               // 0x5a4dbf

            // The three acceptance clauses are the work dword +0x3C, the cell's
            // +0x11C and the cell's OverlayTypeIndex / FirstObject. The port
            // does not model cell +0x11C and never writes it, so a fresh cell
            // reads 0 and that clause always passes.
            if (WorkAt(nx, ny).data[15] == slotIndex)   // 0x5a4e1a
                continue;
            if (nb->OverlayTypeIndex != -1)
                continue;
            if ((nb->AltFlags & AltCellFlags_ContainsBuilding) != 0)
                continue;                               // FirstObject (+0xE4)
            const bool route = groundRoutes.count({nx,ny}) != 0;
            if (reserved.count({nx,ny}) && !route) continue;
            if ((coastalFloor || patchSeed) && (nb->Level != cell->Level || nb->SlopeIndex
                || (patchSeed && nb->Height)
                || (WorkAt(nx, ny).Byte(69) && !route && !CanDecorateCoastalFloor(nx, ny)))) continue;

            const double dx = static_cast<double>(seedX - nx);
            const double dy = static_cast<double>(seedY - ny);
            const double along = (dx*axisX + dy*axisY)/stretch;
            const double across = (dy*axisX - dx*axisY)*stretch;
            const double distance = std::hypot(along,across) + scale*1.45*
                MapGenLandformOutline::BankNoise(dx/scale+.63,dy/scale+.27,contourSeed,gain);
            const uint32_t jitter = patchSeed ? CoordHash(nx, ny, *patchSeed) : static_cast<uint32_t>(rng_.Next());
            const float key = static_cast<float>(distance + jitter * 1.5 * gain * kUnitScale);

            pool[nextNode].packed = nb->MapCoords;      // 0x5a4e2f
            pool[nextNode].priority = key;
            WorkAt(nx, ny).data[15] = slotIndex;        // 0x5a4eba
            push(nextNode);                             // 0x5a4ec3 - 0x5a4f33
            ++nextNode;
        }

        ++processed;                                    // 0x5a4f4e
        if (processed >= count)                         // 0x5a4f63
            break;
        current = pop();                                // sub_5AC960
    }
}

// ---------------------------------------------------------------------------
// ScatterTrees - sub_5A45E0 (0x5A45E0 - 0x5A4ACD).
//
// Plants up to `count` TREE objects around `cell` and returns how many were
// planted (the caller subtracts that from its patch budget). Per popped cell:
//     if (!cell->FirstObject && cell->OverlayTypeIndex == -1
//         && cell->LandType != 3)
//         if (Random() * 2^-32 < probability)
//         {
//             do { n = F2I64(Random() * 5.820766092701993e-9 + 1.0); }
//             while (n > 25);                          // n uniform in 1..25
//             sprintf(name, "TREE%d%d", n / 10, n % 10);   // TREE01 .. TREE25
//             ... create the object (engine side) ...
//         }
// and pushes the 8 neighbours while
//     work.byte(+0x47) == 0 && work.byte(+0x45) == 0 && planted < 25 * count,
// marking each pushed cell work.byte(+0x47) = 1.
//
// The vanilla creates real ObjectClass instances (operator new(0xE0) +
// sub_71BB90 with the type from sub_71DD80). The port has no object system, so
// the route-B equivalent records one MapTerrainObject per tree (type name +
// cell), as the tiberium stage does for its TIBTRE decorations.
// ---------------------------------------------------------------------------

// Placement policy shared by ordinary forests and micro terrain dressing.
// Distances originate from actual shore TMP frames, including sparse shapes.
int RandomMapGenerator::TreeShoreDistance(const MapCell* cell) const
{
    if(!cell)return 3;
    const int x=static_cast<int16_t>(cell->MapCoords&0xffff),y=static_cast<uint32_t>(cell->MapCoords)>>16;
    if(treeShoreDistance_.size()==static_cast<size_t>(size_.workSide)*size_.workSide)
        return treeShoreDistance_[x+size_.workSide*y];
    int distance=3;
    for(int dy=-2;dy<=2;++dy)for(int dx=-2;dx<=2;++dx) {
        const auto* n=GetCellAt(x+dx,y+dy);
        if(n && IsShoreTile(n) && TileCellHasFrame(n->IsoTileTypeIndex,n->Height))
            distance=(std::min)(distance,(std::max)(std::abs(dx),std::abs(dy)));
    }
    return distance;
}

double RandomMapGenerator::TreeDensityMultiplier(const MapCell* cell,uint32_t) const
{
    if(!cell || IsWaterTile(cell) || IsCliffFamilyTile(cell) || IsDirtRoadTile(cell)
        || IsPavedRoadTile(cell) || IsPavedRoadEndTile(cell)
        || IsHighBridgeObjectClearance(cell->MapCoords&0xffff,static_cast<uint32_t>(cell->MapCoords)>>16))return 0;
    const int x = cell->MapCoords & 0xffff, y = static_cast<uint32_t>(cell->MapCoords) >> 16;
    if (IsWoodBridgeLanding(x,y)) return 0;
    const int tile=cell->IsoTileTypeIndex;
    if (tile == paveTileIndex_ || (clearToPaveLatIndex_ >= 0
        && tile >= clearToPaveLatIndex_ && tile < clearToPaveLatIndex_ + 16)) return 0;
    const bool ordinarySlope=(rampBaseIndex_>=0 && tile>=rampBaseIndex_ && tile<rampBaseIndex_+18)
        || (rampSmoothIndex_>=0 && tile>=rampSmoothIndex_ && tile<rampSmoothIndex_+12);
    if(ordinarySlope) {
        const auto* a=TileCellAttrAt(tile,cell->Height);
        return a && a->hasFrame && a->rampType>0 && a->rampType<19?1.0:0.0;
    }
    if(IsRampArtCell(cell))return 0;
    if(IsShoreTile(cell)) {
        const auto* a=TileCellAttrAt(cell->IsoTileTypeIndex,cell->Height);
        return a && a->hasFrame && a->terrainType==14?0.3:0.0;
    }
    if(IsGreenGroundTile(cell))return TreeShoreDistance(cell)<=1?0.3:(config_.theater==0?0.1:0.0);
    if(tile==roughTileIndex_ || (clearToRoughLatIndex_>=0 && tile>=clearToRoughLatIndex_ && tile<clearToRoughLatIndex_+16))
        return 1.6;
    if(tile==sandTileIndex_ || IsClearToSandLatTile(cell))return 0.3;
    const auto* a=TileCellAttrAt(tile,cell->Height);
    if(a && a->hasFrame && (LandTypeFromTerrainType(a->terrainType)==2 || LandTypeFromTerrainType(a->terrainType)==3))return 0;
    return 1.0;
}

const char* RandomMapGenerator::TreeTypeForCell(const MapCell* cell,uint32_t choice) const
{
    static const char* const names[28]={
        "TREE01","TREE02","TREE03","TREE04","TREE05","TREE06","TREE07",
        "TREE08","TREE09","TREE10","TREE11","TREE12","TREE13","TREE14",
        "TREE15","TREE16","TREE17","TREE18","TREE19","TREE20","TREE21",
        "TREE22","TREE23","TREE24","TREE25","TREE26","TREE27","TREE28"};
    if(!cell || TreeDensityMultiplier(cell,choice)<=0)return nullptr;
    const int tile=cell->IsoTileTypeIndex;
    const bool green=IsGreenGroundTile(cell),dryShore=IsShoreTile(cell);
    const bool rough=tile==roughTileIndex_ || (clearToRoughLatIndex_>=0 && tile>=clearToRoughLatIndex_ && tile<clearToRoughLatIndex_+16);
    const int distance=TreeShoreDistance(cell);
    if(green && distance>1)return config_.theater==0?names[(choice&1u)?27:18]:nullptr;
    const bool coastal=(green || dryShore)?distance<=1:rough && distance<=2;
    const bool beach=green || dryShore;
    int weights[28]={},total=0;
    for(int type=1;type<=28;++type) {
        if(type==9 || (type>=16 && type<=18) || (config_.theater==0 && type==28))continue;
        const bool wet=type==13 || type==14 || (config_.theater==0 && type>=20 && type<=24);
        if(wet && !coastal)continue;
        if(beach && !wet)continue;
        int weight=wet?4:1;
        if(cell->Level>=8 && (config_.theater==0?(type>=25 && type<=27):type>=20))weight*=5;
        weights[type-1]=weight;total+=weight;
    }
    if(!total)return nullptr;
    int selected=static_cast<int>(choice%static_cast<uint32_t>(total));
    for(int i=0;i<28;++i){selected-=weights[i];if(selected<0)return names[i];}
    return nullptr;
}

void RandomMapGenerator::RebuildVegetation(const std::set<MapGenConnections::XY>& reserved)
{
    if(!cellSlots_ || !workCells_)return;
    const int side=size_.workSide;
    const uint32_t salt=CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0xF02E57u);
    double groveSum=0;
    treeShoreDistance_.assign(static_cast<size_t>(side)*side,3);
    std::vector<uint8_t> occupied(treeShoreDistance_.size(),0);
    constexpr int maxFeather = 10;
    std::vector<uint8_t> startDistance(occupied.size(), maxFeather);
    std::vector<int> fringe;
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);int cellCount=0;
    while(const auto* c=it.Next()) {
        ++cellCount;
        const int cx=static_cast<int16_t>(c->MapCoords&0xffff),cy=static_cast<uint32_t>(c->MapCoords)>>16;
        groveSum+=1.0+ShapeNoise(cx,cy,10,salt^0x71EEu)/256.0;
        if (IsStartClearArea(cx, cy)) {
            const int index = cx + side * cy;
            startDistance[index] = 0;
            fringe.push_back(index);
        }
        if(!IsShoreTile(c) || !TileCellHasFrame(c->IsoTileTypeIndex,c->Height))continue;
        const int x=static_cast<int16_t>(c->MapCoords&0xffff),y=static_cast<uint32_t>(c->MapCoords)>>16;
        for(int dy=-2;dy<=2;++dy)for(int dx=-2;dx<=2;++dx) {
            const int nx=x+dx,ny=y+dy;if(nx<0 || ny<0 || nx>=side || ny>=side)continue;
            auto& d=treeShoreDistance_[nx+side*ny];d=static_cast<uint8_t>((std::min)(int(d),(std::max)(std::abs(dx),std::abs(dy))));
        }
    }
    // Reclassify after LATs and shore sand have reached their final surface.
    // Keep ore pillars; all generated trees use the same policy.
    terrainObjects_.erase(std::remove_if(terrainObjects_.begin(),terrainObjects_.end(),[&](const MapTerrainObject& o){
        if(o.typeName && std::strncmp(o.typeName,"TREE",4)==0)return true;
        if(o.coords.X<0 || o.coords.Y<0 || o.coords.X>=side || o.coords.Y>=side)return false;
        auto& used=occupied[o.coords.X+side*o.coords.Y];
        if(used)return true;used=1;return false;
    }),terrainObjects_.end());
    if(VegetationPercent()<=0 || !cellCount)return;
    for (size_t i = 0; i < fringe.size(); ++i) {
        const int index = fringe[i];
        const int next = startDistance[index] + 1;
        if (next >= maxFeather) continue;
        const int x = index % side, y = index / side;
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                const int nx = x + dx, ny = y + dy;
                if (nx < 0 || ny < 0 || nx >= side || ny >= side) continue;
                const int neighbor = nx + side * ny;
                if (startDistance[neighbor] <= next) continue;
                startDistance[neighbor] = static_cast<uint8_t>(next);
                fringe.push_back(neighbor);
            }
        }
    }
    // The old budget ran twice. The new maximum offers 7.5 times that budget
    // on default ground, without multiplying the LAT ground-cover densities.
    const double fullBudget=15.0*(config_.sizeSlider*0.1+0.7)*settings_.MaxTrees;
    const double base=(std::min)(0.8,fullBudget/cellCount*VegetationPercent()*0.01);
    const double groveScale=cellCount/groveSum;
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);int planted=0;
    while(auto* c=it.Next()) {
        const int x=static_cast<int16_t>(c->MapCoords&0xffff),y=static_cast<uint32_t>(c->MapCoords)>>16,index=x+side*y;
        if(occupied[index] || c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding)
            || startDistance[index] == 0 || reserved.count({x,y}))continue;
        const uint32_t hash=CoordHash(x,y,salt);
        const double multiplier=TreeDensityMultiplier(c,hash);
        // Smooth variation makes groves while keeping the same surface ratios.
        const double grove=(1.0+ShapeNoise(x,y,10,salt^0x71EEu)/256.0)*groveScale;
        double chance=(std::min)(0.6,base*grove)*multiplier;
        if (startDistance[index] < maxFeather) {
            const double feather = 7.0 + ShapeNoise(x, y, 9, salt ^ 0x57A27u) / 48.0;
            const double t = (std::min)(1.0, startDistance[index] / feather);
            chance *= t * t * (3.0 - 2.0 * t);
        }
        if(hash/4294967296.0>=chance)continue;
        const char* type=TreeTypeForCell(c,CoordHash(x,y,salt^0x7A9Eu));if(!type)continue;
        terrainObjects_.emplace_back(CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)},type);
        WorkAt(x,y).Byte(71)=1;++planted;
    }
    DiagLog("VEGETATION density=%.3f planted=%d base=%.4f",VegetationPercent(),planted,base);
}

int RandomMapGenerator::ScatterTrees(MapCell* cell, int count,
                                     double probability)
{
    if (cell == nullptr || count <= 0)
        return 0;

    static const int16_t kDirX[8] = { 0,  1,  1,  1,  0, -1, -1, -1 };
    static const int16_t kDirY[8] = { -1, -1,  0,  1,  1,  1,  0, -1 };

    struct TreeNode
    {
        int   packed;
        float priority;
    };

    // 0x5a45f2: 25 * count nodes; 0x5a4657: room for 25 * count + 1 pointers.
    const int capacity = 25 * count;
    std::vector<TreeNode> pool(static_cast<size_t>(capacity));
    std::vector<int> heap;
    heap.push_back(-1);

    const auto push = [&](int node)                     // 0x5a46e6 - 0x5a473d
    {
        if (static_cast<int>(heap.size()) >= capacity)
            return;
        heap.push_back(node);
        int i = static_cast<int>(heap.size()) - 1;
        while (i > 1 && pool[heap[i / 2]].priority > pool[heap[i]].priority)
        {
            const int t = heap[i / 2];
            heap[i / 2] = heap[i];
            heap[i] = t;
            i /= 2;
        }
    };

    const auto pop = [&]() -> int                       // 0x5a4740 - 0x5a477c
    {
        if (heap.size() <= 1)
            return -1;
        const int root = heap[1];
        heap[1] = heap.back();
        heap.pop_back();
        const int last = static_cast<int>(heap.size()) - 1;
        int i = 1;
        for (;;)
        {
            int m = i;
            const int l = 2 * i;
            const int r = 2 * i + 1;
            if (l <= last && pool[heap[l]].priority < pool[heap[m]].priority)
                m = l;
            if (r <= last && pool[heap[r]].priority < pool[heap[m]].priority)
                m = r;
            if (m == i)
                break;
            const int t = heap[i];
            heap[i] = heap[m];
            heap[m] = t;
            i = m;
        }
        return root;
    };

    const int16_t seedX = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
    const int16_t seedY = static_cast<int16_t>(
                              static_cast<uint32_t>(cell->MapCoords) >> 16);

    int nextNode = 1;                                   // v41 starts at 1
    pool[0].packed = cell->MapCoords;                   // 0x5a46b0
    pool[0].priority = 0.0f;                            // 0x5a46b2
    WorkAt(seedX, seedY).Byte(71) = 1;                  // 0x5a46dc
    push(0);

    int planted = 0;                                    // v42
    int current = pop();                                // 0x5a4740 - 0x5a4783
    while (current >= 0 && nextNode < capacity)         // 0x5a479f
    {
        const int packed = pool[current].packed;
        const int16_t cx = static_cast<int16_t>(packed & 0xFFFF);
        const int16_t cy = static_cast<int16_t>(
                               static_cast<uint32_t>(packed) >> 16);

        MapCell* c = CellAt(cx, cy);
        if (IsPlaceholderTile(c))                       // 0x5a47be
        {
            // 0x5a47ec: no object, no overlay, and the floor class is not the
            // third one (LandType != 3, cell +0xEC).
            const bool eligible
                = (c->AltFlags & AltCellFlags_ContainsBuilding) == 0
               && c->OverlayTypeIndex == -1
               && c->LandType != 3;

            if (eligible
                && static_cast<double>(static_cast<uint32_t>(rng_.Next()))
                       * kUnitScale < probability)          // 0x5a4816
            {
                int type;
                do                                          // 0x5a4826 - 0x5a4848
                {
                    type = F2I64(
                        static_cast<double>(static_cast<uint32_t>(rng_.Next()))
                        * 25.0 * kUnitScale + 1.0);
                }
                while (type > 25);

                // Route B: the vanilla creates an ObjectClass here
                // (operator new(0xE0) + sub_71BB90 with the type sub_71DD80
                // resolves). The port records one terrain object instead.
                terrainObjects_.push_back(
                    MapTerrainObject(CellStruct{ cx, cy }, TreeTypeForCell(c,CoordHash(cx,cy,static_cast<uint32_t>(type)^0x71EEu))));
                ++planted;                                  // 0x5a48af
            }
        }

        for (int k = 0; k < 8; ++k)                     // 0x5a48cc - 0x5a4a61
        {
            const int16_t nx = static_cast<int16_t>(cx + kDirX[k]);
            const int16_t ny = static_cast<int16_t>(cy + kDirY[k]);
            if (!CellExists(nx, ny))
                continue;

            WorkCell& w = WorkAt(nx, ny);
            // 0x5a496c: not already planted, not hill-protected, and the pool
            // still has room.
            if (w.Byte(71) != 0 || w.Byte(69) != 0)
                continue;
            if (nextNode >= capacity)
                continue;

            const double dx = static_cast<double>(seedX - nx);
            const double dy = static_cast<double>(seedY - ny);
            const double distance = std::sqrt(dx * dx + dy * dy);   // 0x5a49b1
            const float key = static_cast<float>(
                distance
                + static_cast<double>(static_cast<uint32_t>(rng_.Next()))
                      * 5.0 * kUnitScale);                  // 0x5a49eb

            // The vanilla stores the coords it computed, not the cell's own.
            pool[nextNode].packed = (static_cast<int>(nx) & 0xFFFF)
                                  | (static_cast<int>(ny) << 16);
            pool[nextNode].priority = key;
            w.Byte(71) = 1;                                 // 0x5a49ee
            push(nextNode);
            ++nextNode;                                     // 0x5a49dd
        }

        current = pop();
        if (planted >= count)                           // 0x5a4aaa
            break;
    }
    return planted;                                     // 0x5a4aca
}

// ---------------------------------------------------------------------------
// PruneTerrainTrees - [port side]: drop misplaced trees once the final tiles
//
// Why after the fourth RecalculateCellAttributes: ScatterTrees runs in the
// CreateLATs stage, when the covered cells inside multi-cell cliff / water
// footprints are still 0xFFFF ("taken by a multi-cell piece") and cannot be
// told apart from a genuine empty tile 0, so trees are planted on cells that
// later turn out to be water or a cliff wall. Only once every tile is final
//
// Pruning rules (TREE01..25 only - TIBTRE ore trees are left alone):
//   1. the cell does not exist, or tile == 0xFFFF (multi-cell piece, not standable ground);
//   2. a water cell (IsWaterTile);
//   3. a genuine cliff wall: CliffSet (40 wide from shoreTileIndex_) or
//      WaterCliffs (28 wide from waterCliffsIndex_). Slopes are always kept -
//      RampBase / CliffRamps / RampSmooth are walkable surfaces and lie outside
//   4. thin them out around the start points: every cell within a Chebyshev
//      distance <= kTreeClearRadius (2) goes, leaving room for the opening
//      buildings; kTreeClearRadius < d <= kTreeSparseRadius (5) keeps every
// ---------------------------------------------------------------------------
void RandomMapGenerator::PruneTerrainTrees()
{
    static const int kTreeClearRadius  = 2;   // no trees within this distance of a start point
    static const int kTreeSparseRadius = 5;   // checkerboard thinning up to this distance

    const auto isTreeObject = [](const char* name) -> bool
    {
        // TREE01..TREE25 only; the TIBTRE01..03 prefix is "TIBT", so they never match.
        return name != nullptr
            && std::strncmp(name, "TREE", 4) == 0
            && name[4] >= '0' && name[4] <= '9';
    };

    const auto onBlockingTerrain = [&](MapCell* c) -> bool
    {
        if (c == nullptr)
            return true;                       // the cell does not exist
        const int tile = c->IsoTileTypeIndex;
        if (tile == 0xFFFF)
            return true;                       // covered by a multi-cell piece
        if (IsWaterTile(c))
            return true;                       // water
        if (shoreTileIndex_ != -1
            && tile >= shoreTileIndex_ && tile < shoreTileIndex_ + 40)
            return true;                       // a CliffSet wall (40 wide)
        if (waterCliffsIndex_ != -1
            && tile >= waterCliffsIndex_ && tile < waterCliffsIndex_ + 28)
            return true;                       // a WaterCliffs tile (28 wide)
        return false;                          // a slope: RampBase / CliffRamps / ...
    };

    const auto nearStartTooClose = [&](int x, int y) -> int
    {
        // Returns 0 = keep, 1 = clear, 2 = checkerboard thinning (the caller looks at the x+y parity).
        int best = kTreeSparseRadius + 1;
        for (const StartingPointRecord& sp : startingPoints_)
        {
            const int d = (std::max)(std::abs(x - sp.coords.X),
                                     std::abs(y - sp.coords.Y));
            best = (std::min)(best, d);
        }
        return best;
    };

    size_t removedTerrain = 0;
    size_t removedStart   = 0;
    size_t removedBuilding = 0;   // [port side] terrain objects sitting on a tech-building foundation

    DiagLog("TREE-PRUNE-BASE water=%d shore=%d waterCliffs=%d",
            waterTileIndex_, shoreTileIndex_, waterCliffsIndex_);

    terrainObjects_.erase(
        std::remove_if(terrainObjects_.begin(), terrainObjects_.end(),
            [&](MapTerrainObject& obj) -> bool
            {
                const int x = obj.coords.X;
                const int y = obj.coords.Y;
                MapCell* c = CellExists(x, y) ? CellAt(x, y) : nullptr;

                // [port side] Highest priority: no terrain object of any kind (trees, TIBTRE
                // ore columns) may sit on a tech-building foundation. Every generation stage
                // avoids them already; this is the last safety net before the file is written.
                if (c != nullptr
                    && (c->AltFlags & AltCellFlags_ContainsBuilding) != 0)
                {
                    ++removedBuilding;
                    DiagLog("TREE-PRUNE-BUILDING (%d,%d) %s tile=%d",
                            x, y, obj.typeName ? obj.typeName : "(null)",
                            c->IsoTileTypeIndex);
                    return true;
                }

                if (!isTreeObject(obj.typeName))
                    return false;               // not a tree (ore tree etc.): always keep

                const int tileNow = c ? c->IsoTileTypeIndex : -1;

                if (onBlockingTerrain(c))
                {
                    ++removedTerrain;
                    DiagLog("TREE-PRUNE-DEL (%d,%d) %s tile=%d",
                            x, y, obj.typeName, tileNow);
                    return true;
                }

                // [TEMP DIAG] Printed when the hardcoded visual water/cliff ranges disagree
                if ((tileNow >= 314 && tileNow <= 327)
                    || (tileNow >= 49 && tileNow <= 88))
                {
                    DiagLog("TREE-PRUNE-MISMATCH (%d,%d) %s tile=%d water=%d..%d "
                            "shore=%d..%d wc=%d..%d",
                            x, y, obj.typeName, tileNow,
                            waterTileIndex_, waterTileIndex_ + 13,
                            shoreTileIndex_, shoreTileIndex_ + 39,
                            waterCliffsIndex_, waterCliffsIndex_ + 27);
                }

                const int d = nearStartTooClose(x, y);
                if (d <= kTreeClearRadius)
                {
                    ++removedStart;
                    return true;                // right next to a start point: clear
                }
                if (d <= kTreeSparseRadius && (((x + y) & 1) == 0))
                {
                    ++removedStart;
                    return true;                // near ring: keep every other cell
                }
                return false;
            }),
        terrainObjects_.end());

    DiagLog("TREE-PRUNE terrain=%zu start=%zu building=%zu kept=%zu",
            removedTerrain, removedStart, removedBuilding,
            terrainObjects_.size());

    // [port side] Final safety net: no overlay (ore, rubble LAT, ...) may be left
    // on a tech-building foundation cell. The generation stages avoid them already;
    // this pass clears the leftovers and logs one line, so a path whose avoidance
    if (cellSlots_ != nullptr)
    {
        int clearedOverlay = 0;
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            if ((cell->AltFlags & AltCellFlags_ContainsBuilding) != 0
                && cell->OverlayTypeIndex != -1)
            {
                DiagLog("TREE-PRUNE-BUILDING-OVERLAY (%d,%d) overlay=%d",
                        static_cast<int>(cell->MapCoords & 0xFFFF),
                        static_cast<int>(
                            static_cast<uint32_t>(cell->MapCoords) >> 16),
                        cell->OverlayTypeIndex);
                cell->OverlayTypeIndex = -1;
                cell->OverlayData = 0;
                ++clearedOverlay;
            }
        }
        DiagLog("TREE-PRUNE building overlays swept=%d", clearedOverlay);
    }
}

// ---------------------------------------------------------------------------
// The start mask stores player IDs for the configured plots. Values past
// the grading shoulder identify that player's free expansion land. All
// three reservations keep ground works away from the protected floor.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::IsStartTerrainReserved(int x, int y) const
{
    return !startAreaMask_.empty() && x >= 0 && y >= 0 && x < size_.workSide && y < size_.workSide
        && startAreaMask_[x+size_.workSide*y] != 0;
}

bool RandomMapGenerator::IsStartBuildingApron(int x, int y, const StartingAreaPlan* starts) const
{
    const auto inApron = [&](int sx, int sy) {
        return x >= sx-kStartClearOuter && x <= sx+kStartClearOuter+1
            && y >= sy-kStartClearOuter && y <= sy+kStartClearOuter+1;
    };
    if (starts) return std::any_of(starts->anchors.begin(),starts->anchors.end(),
        [&](MapGenConnections::XY at) { return inApron(at.first,at.second); });
    return std::any_of(startingPoints_.begin(),startingPoints_.end(),
        [&](const auto& start) { return inApron(start.coords.X,start.coords.Y); });
}

bool RandomMapGenerator::IsStartClearArea(int x, int y, const StartingAreaPlan* starts) const
{
    const auto& mask = starts ? starts->mask : startAreaMask_;
    if (mask.empty()) return IsStartBuildingApron(x,y,starts);
    if (x < 0 || y < 0 || x >= size_.workSide || y >= size_.workSide) return false;
    const auto owner = mask[x+size_.workSide*y];
    return owner != 0 && owner != kStartTerrainShoulder;
}

bool RandomMapGenerator::IsStartExpansionArea(int x, int y) const
{
    return IsStartTerrainReserved(x,y) && startAreaMask_[x+size_.workSide*y] > kStartTerrainShoulder;
}
