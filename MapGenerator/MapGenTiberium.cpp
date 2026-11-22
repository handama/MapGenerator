// ============================================================================
// MapGenTiberium.cpp - the "RMG: Creating tiberium" stage
// (sub_598960 @ 0x598EE5 - 0x598FB7), its body sub_5A23A0 and the field grower
// sub_5A28C0.
//
// Stage slice:
//
//   0x598EE5  push "RMG: Creating tiberium\n", nullsub_1    debug
//   0x598EF2  ecx = this
//   0x598EF4  sub_5A23A0(this)                  // place the ore / gem fields
//   0x598EF9  if (psub_48D1D0) psub_48D1D0()    // UI callback, not ported
//   0x598F04  -- region-system teardown (now owned by the generation flow) --
//             for (every work cell) { data[14] = -1; data[15] = -1; }
//             for (every region, reverse order) ReleaseRegionObject(r, true)
//   0x598FBD  dword_ABED14 = 0                  // region-id counter
//
// Full annotated walkthrough: 598EE5_CreatingTiberium.c, 5A23A0.c and 5A28C0.c
// in the decompile folder.
//
// ----------------------------------------------------------------------------
// sub_5A23A0 - per-region ore / gem field placement
// ----------------------------------------------------------------------------
//   Ore or gem (0x5a23b4):
//     landType 0          -> gems = (this[16] == 3)
//     landType 1 / 3 / 4  -> gems = (this[16] != 3)
//     landType 2          -> gems = 1
//     other               -> gems = 0
//
//   this[16] is the RMG dialog's ore-amount combo (combo 0x408), so it maps
//   straight onto MapGenConfig::oreDensity. The related values, both verified in
//   the exe:
//     this[21] = 20 * this[16]                       (0x59730b, sub_597260)
//     this[175] = [General] RMGMinimumTiberium       (0x5982bb, ctor 2500)
//     this[176] = [General] RMGMaximumTiberium       (0x5982d5, ctor 5500)
//   and the per-starting-point cell budget is
//     base = F2I64(this[21] * 0.01 * (this[176] - this[175]) + this[175])
//     n    = F2I64(base * max(startingPoints, 0.5))
//
//   `offset` (vanilla v45) walks the waypoint list: it advances only for the
//   regions that actually grow a field.
//
// ----------------------------------------------------------------------------
// sub_5A28C0 - one field
// ----------------------------------------------------------------------------
//   sub_5A28C0(seed, target, mark, variant) grows a best-first flood over
//   placeholder cells until `target` cells carry ore:
//     pool   = 10 * target 8-byte nodes (coords + float priority)
//     heap   = min-heap over pool indices, capacity 10 * target (sub_5AD870's
//              shape: 1-based, sift-up inline, sift-down on pop)
//     at most 10 seed rounds; a round re-seeds when the heap runs dry
//     priority = |cell - anchor| + Random() * 5 * kUnitScale
//     work byte +0x3C (data[15]) is stamped with `mark` for every covered cell
//
//   `variant` picks the overlay family - true -> 27 (the gem floor), false ->
//   102 (the ore floor), each 12 variants - AND gates the ore decoration tree.
//
//   NOTE the quirk that the two call sites give the 4th argument DIFFERENT
//   meanings (verified in the disassembly at 0x5a262d and 0x5a2827):
//     pass 1 (pick-list cells)  passes `c == chosen`
//     pass 2 (starting points)  passes the gem flag
//   `chosen` is only computed when gems is set, so pass 1 passes 0 for every
//   cell on an ore map. This is vanilla behaviour, reproduced as-is.
//
//   Route B: the ore decoration tree is an engine object vanilla creates with
//   a sub_71DD80 name lookup plus the sub_71BB90 constructor; the port records
//   a MapTerrainObject instead (the .map [Terrain] source).
// ============================================================================

#include "pch.h"
#include "MapGen.h"

namespace {
    int CellX(const MapCell* c) { return static_cast<int16_t>(c->MapCoords & 0xffff); }
    int CellY(const MapCell* c) { return static_cast<int16_t>(static_cast<uint32_t>(c->MapCoords) >> 16); }
}

#include <cmath>
#include <cstdint>
#include <algorithm>
#include <functional>
#include <queue>
#include <vector>
#include <string>

namespace
{
    // One 8-byte pool node: the packed cell coords and the float priority.
    struct TiberiumNode
    {
        CellStruct coords;
        float      priority;
    };

    const int16_t kDirX[8] = { 0,  1,  1,  1,  0, -1, -1, -1 };
    const int16_t kDirY[8] = { -1, -1,  0,  1,  1,  1,  0, -1 };
}

// Wait for the completed fields: the first flood seed may become an edge.
void RandomMapGenerator::PlaceOrePillars()
{
    if (settings_.MinTiberium <= 0 && settings_.MaxTiberium <= 0) return;
    const int side = size_.workSide;
    const uint32_t salt = CoordHash(config_.mapRngSeed, globalOptions_.seed04C, 0x07E711u);
    struct Candidate { CellStruct at; int depth; uint32_t rank; };
    std::vector<int> resource(static_cast<size_t>(side) * side, -1), depth(resource.size(), 0);
    std::vector<uint8_t> blocked(resource.size(), 0), seen(resource.size(), 0);
    std::vector<int> queue;
    CellIterator it; it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* c = it.Next()) {
        const int x = CellX(c), y = CellY(c), id = x + side * y;
        resource[id] = c->SlopeIndex==0 ? ToTiberiumIdx(c->OverlayTypeIndex) : -1;
        blocked[id] = (c->AltFlags & AltCellFlags_ContainsBuilding) != 0 || IsOreClearArea(x, y)
            || IsWaterTile(c) || IsShoreTile(c) || IsCliffFamilyTile(c) || IsRampArtCell(c);
    }
    for (const auto& obj : terrainObjects_) {
        const int x = obj.coords.X, y = obj.coords.Y;
        if (x < 0 || y < 0 || x >= side || y >= side) continue;
        blocked[x + side * y] = 1;
        if (obj.typeName && std::string(obj.typeName).find("TIBTRE") == 0)
            for (int yy = (std::max)(0, y - 3); yy <= (std::min)(side - 1, y + 3); ++yy)
            for (int xx = (std::max)(0, x - 3); xx <= (std::min)(side - 1, x + 3); ++xx)
                blocked[xx + side * yy] = 1;
    }
    for (int y = 1; y < side - 1; ++y) for (int x = 1; x < side - 1; ++x) {
        const int id = x + side * y; if (resource[id] < 0) continue;
        bool edge = false;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx)
            edge |= resource[x + dx + side * (y + dy)] != resource[id];
        if (edge) { depth[id] = 1; queue.push_back(id); }
    }
    for (size_t k = 0; k < queue.size(); ++k) {
        const int id = queue[k], x = id % side, y = id / side;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const int xx = x + dx, yy = y + dy;
            if (xx < 1 || yy < 1 || xx >= side - 1 || yy >= side - 1) continue;
            const int n = xx + side * yy;
            if (resource[n] == resource[id] && !depth[n]) {
                depth[n] = depth[id] + 1; queue.push_back(n);
            }
        }
    }
    // The UI scales this budget continuously; the legacy 0..3 ore combo
    // would quantise pillar counts. More ore also supplies more interior cells.
    const double density = (std::min)(1.0,
        (std::max)(settings_.MinTiberium, settings_.MaxTiberium) / 2750.0);
    int total = 0, fields = 0;
    for (int id = 0; id < side * side; ++id) {
        if (resource[id] < 0 || seen[id]) continue;
        std::vector<int> component{id}; seen[id] = 1;
        std::vector<Candidate> candidates;
        for (size_t k = 0; k < component.size(); ++k) {
            const int at = component[k], x = at % side, y = at / side;
            if (depth[at] >= 2 && !blocked[at])
                candidates.push_back({{static_cast<int16_t>(x), static_cast<int16_t>(y)},
                                      depth[at], CoordHash(x, y, salt)});
            for (int d = 0; d < 8; d += 2) {
                const int xx = x + kDirX[d], yy = y + kDirY[d];
                if (xx < 0 || yy < 0 || xx >= side || yy >= side) continue;
                const int n = xx + side * yy;
                if (!seen[n] && resource[n] == resource[id]) { seen[n] = 1; component.push_back(n); }
            }
        }
        if (candidates.empty()) continue;
        ++fields;
        std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
            return a.depth != b.depth ? a.depth > b.depth : a.rank < b.rank;
        });
        const int target = (std::max)(1,
            static_cast<int>(std::ceil(component.size() * (0.002 + 0.008 * density))));
        int placed = 0;
        for (const auto& c : candidates) {
            if (placed >= target) break;
            const int x = c.at.X, y = c.at.Y; if (blocked[x + side * y]) continue;
            static const char* const names[] = {"TIBTRE01", "TIBTRE02", "TIBTRE03"};
            terrainObjects_.emplace_back(c.at, names[c.rank % 3]); ++placed; ++total;
            // Three complete cells separate any two pillar locations.
            for (int yy = (std::max)(0, y - 3); yy <= (std::min)(side - 1, y + 3); ++yy)
            for (int xx = (std::max)(0, x - 3); xx <= (std::min)(side - 1, x + 3); ++xx)
                blocked[xx + side * yy] = 1;
        }
    }
    DiagLog("ORE-PILLARS fields=%d placed=%d density=%.3f", fields, total, density);
}

// ---------------------------------------------------------------------------
// sub_5A23A0 (0x5A23A0 - 0x5A289D)
// ---------------------------------------------------------------------------
void RandomMapGenerator::AddTiberium(const std::set<MapGenConnections::XY>* settledReservations)
{
    if (workCells_ == nullptr || (settings_.MinTiberium <= 0 && settings_.MaxTiberium <= 0))
        return;

    std::set<MapGenConnections::XY> oreReservations;
    if (settledReservations)
    {
        oreReservations = *settledReservations;
        for (const auto& object : terrainObjects_)
            oreReservations.emplace(object.coords.X, object.coords.Y);
        settledReservations = &oreReservations;
    }
    const int landType = static_cast<int>(config_.landType);   // this[15]
    const int control = config_.oreDensity;                    // this[16]

    // 0x5a23b4 - 0x5a23e9
    bool gems;
    switch (landType)
    {
    case 0: gems = (control == 3); break;
    case 1: case 3: case 4: gems = (control != 3); break;
    case 2: gems = true; break;
    default: gems = false; break;
    }

    // 0x5a254c - 0x5a259e
    const int this21 = 20 * control;                           // 0x59730b
    const int base = F2I64(static_cast<double>(this21) * 0.01
                           * static_cast<double>(settings_.MaxTiberium
                                                 - settings_.MinTiberium)
                           + static_cast<double>(settings_.MinTiberium));

    int offset = 0;                                            // v45

    for (size_t i = 0; i < regions_.size(); ++i)
    {
        MapRegion* region = regions_[i];
        if (region == nullptr || region->startPointPicks.empty())   // 0x5a240f
            continue;

        int chosen = -1;                                       // v50

        if (gems)
        {
            // Anchor (0x5a242e - 0x5a24cc). startingPoints > 0: the average of
            // the region's waypoints. Otherwise a random cell of the region's
            // own cell list - a path that cannot produce a field (n becomes 0).
            CellStruct anchor{ 0, 0 };
            if (region->startingPoints <= 0)
            {
                const int cnt = static_cast<int>(region->cells.size());
                if (cnt <= 0)
                    continue;                                  // port guard
                int idx;
                do
                {
                    idx = F2I64(static_cast<double>(rng_.Next())
                                * static_cast<double>(cnt) * kUnitScale);
                }
                while (idx > cnt - 1);
                anchor = region->cells[static_cast<size_t>(idx)];
            }
            else
            {
                long sx = 0;
                long sy = 0;
                for (int w = 0; w < region->startingPoints; ++w)
                {
                    const CellStruct wc =
                        waypoints_[static_cast<size_t>(offset + w)];
                    sx += wc.X;
                    sy += wc.Y;
                }
                anchor.X = static_cast<int16_t>(sx / region->startingPoints);
                anchor.Y = static_cast<int16_t>(sy / region->startingPoints);
            }

            // Nearest pick-list entry to the anchor (0x5a24cf - 0x5a2546).
            int best = 500000;
            for (size_t c = 0; c < region->startPointPicks.size(); ++c)
            {
                const CellStruct p = region->startPointPicks[c];
                const double dx = static_cast<double>(p.X - anchor.X);
                const double dy = static_cast<double>(p.Y - anchor.Y);
                const double d = std::sqrt(dx * dx + dy * dy);
                if (d < best)
                {
                    best = F2I64(d);
                    chosen = static_cast<int>(c);
                }
            }
        }

        // Amount (0x5a2575 - 0x5a259e)
        const double sp = static_cast<double>(region->startingPoints);
        const int n = F2I64(static_cast<double>(base) * ((sp < 0.5) ? 0.5 : sp));
        const int count = static_cast<int>(region->startPointPicks.size());
        if (count == 0 || n == 0)                              // 0x5a25b4
            continue;

        // Pass 1 (0x5a25bd - 0x5a2638): one field per pick-list cell.
        const int per = n / count;
        for (int c = 0; c < count; ++c)
        {
            double jitter;
            do
            {
                jitter = rng_.Gaussian() * 50.0;
            }
            while (jitter < -100.0 || jitter > 100.0);          // 0x5a25e8/0x5a25f9

            const int amount = F2I64(static_cast<double>(per) + jitter);
            if (amount >= 0)                                   // 0x5a260a
                GrowTiberiumField(region->startPointPicks[static_cast<size_t>(c)],
                                  amount, offset + c + 1, c == chosen, settledReservations);
        }

        // Pass 2 (0x5a2643 - 0x5a2846): one field per starting point, its size
        // scaled by how far that waypoint sits from the field cluster.
        std::vector<double> avg;
        avg.reserve(static_cast<size_t>(region->startingPoints));
        for (int w = 0; w < region->startingPoints; ++w)
        {
            const CellStruct wc = waypoints_[static_cast<size_t>(offset + w)];
            double sum = 0.0;
            for (int c = 0; c < count; ++c)
            {
                const CellStruct p =
                    region->startPointPicks[static_cast<size_t>(c)];
                const double dx = static_cast<double>(p.X - wc.X);
                const double dy = static_cast<double>(p.Y - wc.Y);
                sum += std::sqrt(dx * dx + dy * dy);
            }
            avg.push_back(sum / static_cast<double>(count));    // 0x5a2719
        }

        double minAvg = 9999999.0;                             // 0x5a2788
        for (size_t k = 0; k < avg.size(); ++k)
        {
            if (avg[k] < minAvg)
                minAvg = avg[k];
        }

        // 0x5a27c6 - 0x5a27da
        const bool variant = (control == 3 && (landType == 1 || landType == 3
                                               || landType == 4));

        for (int w = 0; w < region->startingPoints; ++w)
        {
            const int amount =
                F2I64((avg[static_cast<size_t>(w)] - minAvg) * 15.0) + 500;
            GrowTiberiumField(waypoints_[static_cast<size_t>(offset + w)],
                              amount, offset + w + 1, variant, settledReservations);  // 0x5a2816
        }

        offset += region->startingPoints;                      // 0x5a2846
    }

    // Select pillars only after every field has finished growing.
    PlaceOrePillars();
}

// ---------------------------------------------------------------------------
// sub_5A28C0 (0x5A28C0 - 0x5A2ECB)
// ---------------------------------------------------------------------------
void RandomMapGenerator::GrowTiberiumField(CellStruct seed, int target, int mark, bool variant,
                                           const std::set<MapGenConnections::XY>* settledReservations)
{
    if (workCells_ == nullptr || target <= 0)
        return;

    const bool dryField = settledReservations && GetWaterAmount() == 0;
    const auto fieldGround = [&](const MapCell* cell) {
        if (!settledReservations) return IsPlaceholderTile(cell);
        return cell->SlopeIndex == 0 && (IsPlaceholderTile(cell) || IsGreenGroundTile(cell));
    };
    const auto canReceiveOre = [&](const MapCell* cell) {
        return cell->OverlayTypeIndex == -1 || (cell->OverlayData < 11 && ToTiberiumIdx(cell->OverlayTypeIndex) >= 0);
    };
    const auto canPlace = [&](const MapCell* cell, CellStruct at) {
        if (IsOreClearArea(at.X, at.Y) || (cell->AltFlags & AltCellFlags_ContainsBuilding)) return false;
        if (!settledReservations) return WorkAt(at.X, at.Y).Byte(69) == 0;
        return fieldGround(cell) && canReceiveOre(cell) && !settledReservations->count({at.X, at.Y})
            && !IsWoodBridgeLanding(at.X, at.Y) && !IsHighWoodBridgeClearance(at.X, at.Y);
    };
    const int overlayBase = variant ? 27 : 102;                 // 0x5a296e
    if (settledReservations)
    {
        using MapGenConnections::XY;
        const auto* source = GetCellAt(seed.X, seed.Y);
        if (!source) return;
        const int level = source->Level;
        const CellStruct origin = seed;
        const auto canVisit = [&](const MapCell* cell, CellStruct at) {
            return cell && fieldGround(cell) && canReceiveOre(cell)
                && !(cell->AltFlags & AltCellFlags_ContainsBuilding) && IsWithinUsableArea(at, true);
        };
        std::set<XY> exhausted;
        const auto capacityFrom = [&](CellStruct anchor) {
            if (exhausted.count({anchor.X, anchor.Y})) return 0;
            const int floorLevel = GetCellAt(anchor.X, anchor.Y)->Level;
            std::set<XY> seen{{anchor.X, anchor.Y}};
            std::vector<CellStruct> pending{anchor};
            int available = 0;
            for (size_t i = 0; i < pending.size(); ++i)
            {
                const auto at = pending[i];
                const auto* cell = GetCellAt(at.X, at.Y);
                if (canPlace(cell, at))
                    available += cell->OverlayTypeIndex < 0 ? 12 : 11 - cell->OverlayData;
                if (available >= target) return available;
                for (int d = 0; d < 8; ++d)
                {
                    const CellStruct next{static_cast<int16_t>(at.X + kDirX[d]), static_cast<int16_t>(at.Y + kDirY[d])};
                    const auto* neighbor = GetCellAt(next.X, next.Y);
                    if (neighbor && neighbor->Level == floorLevel && !seen.count({next.X, next.Y}) && canVisit(neighbor, next))
                    {
                        seen.emplace(next.X, next.Y);
                        pending.push_back(next);
                    }
                }
            }
            exhausted.insert(seen.begin(), seen.end());
            return available;
        };
        int capacity = canVisit(source, origin) && canPlace(source, origin) ? capacityFrom(origin) : 0;
        if (capacity < target)
        {
            using Candidate = std::pair<int, XY>;
            std::vector<Candidate> candidates;
            const auto addCandidate = [&](XY point, bool sameFloor) {
                const CellStruct at{static_cast<int16_t>(point.first), static_cast<int16_t>(point.second)};
                const auto* cell = GetCellAt(at.X, at.Y);
                if (!canVisit(cell, at) || (sameFloor && cell->Level != level) || !canPlace(cell, at)
                    || exhausted.count(point)) return;
                const int dx = at.X - origin.X, dy = at.Y - origin.Y;
                candidates.push_back({dx * dx + dy * dy, point});
            };
            const auto chooseFloor = [&]() {
                std::sort(candidates.begin(), candidates.end());
                for (const auto& candidate : candidates)
                {
                    const auto& point = candidate.second;
                    const CellStruct at{static_cast<int16_t>(point.first), static_cast<int16_t>(point.second)};
                    const int available = capacityFrom(at);
                    if (available <= capacity) continue;
                    seed = at;
                    capacity = available;
                    if (capacity >= target) break;
                }
            };
            // Prefer a close replacement on the original plane.
            constexpr int searchRadius = 16;
            for (int dy = -searchRadius; dy <= searchRadius; ++dy)
                for (int dx = -searchRadius; dx <= searchRadius; ++dx)
                    if ((dx || dy) && dx * dx + dy * dy <= searchRadius * searchRadius)
                        addCandidate({origin.X + dx, origin.Y + dy}, true);
            chooseFloor();

            // Dry hills can consume most of a flat field. Follow actual land
            // links to find more room before accepting a partial deposit.
            if (capacity < target && dryField)
            {
                const auto terrain = CaptureTerrainConnections();
                const auto occupied = OccupiedLandCells(terrain);
                auto reachable = MapGenConnections::LandRouteParents(terrain, {origin.X, origin.Y}, occupied);
                if (reachable.empty() && (seed.X != origin.X || seed.Y != origin.Y))
                    reachable = MapGenConnections::LandRouteParents(terrain, {seed.X, seed.Y}, occupied);
                candidates.clear();
                for (const auto& entry : reachable) addCandidate(entry.first, false);
                chooseFloor();
            }
            if (!capacity)
            {
                DiagLog("ORE-FIELD no-settled-floor anchor=%d,%d level=%d target=%d", origin.X, origin.Y, level, target);
                return;
            }
            DiagLog("ORE-FIELD adjusted anchor=%d,%d to=%d,%d level=%d->%d target=%d capacity=%d",
                    origin.X, origin.Y, seed.X, seed.Y, level, GetCellAt(seed.X, seed.Y)->Level, target, capacity);
        }

        std::vector<int> oreImages;
        for (int tile = overlayBase; tile < overlayBase + 12; ++tile)
            if (ToTiberiumIdx(tile) >= 0) oreImages.push_back(tile);
        if (oreImages.empty()) return;

        // Pick a compact footprint before enriching it. The field keeps its
        // ore budget and can still use the full depth on constrained floors.
        using Node = std::pair<double, XY>;
        std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pending;
        std::set<XY> seen{{seed.X, seed.Y}};
        pending.push({0.0, {seed.X, seed.Y}});
        std::vector<MapCell*> field;
        const int floorLevel = GetCellAt(seed.X, seed.Y)->Level;
        constexpr int preferredUnitsPerCell = 7;
        const int preferredCells = (target + preferredUnitsPerCell - 1) / preferredUnitsPerCell;
        int available = 0;
        while (!pending.empty() && (static_cast<int>(field.size()) < preferredCells || available < target))
        {
            const auto point = pending.top().second;
            pending.pop();
            auto* cell = GetCellAt(point.first, point.second);
            const CellStruct at{static_cast<int16_t>(point.first), static_cast<int16_t>(point.second)};
            if (canPlace(cell, at))
            {
                field.push_back(cell);
                available += cell->OverlayTypeIndex < 0 ? 12 : 11 - cell->OverlayData;
            }
            for (int dir = 0; dir < 8; ++dir)
            {
                const CellStruct next{static_cast<int16_t>(at.X + kDirX[dir]), static_cast<int16_t>(at.Y + kDirY[dir])};
                const auto* neighbor = GetCellAt(next.X, next.Y);
                if (!neighbor || neighbor->Level != floorLevel || !canVisit(neighbor, next)
                    || !seen.emplace(next.X, next.Y).second) continue;
                const double d = std::hypot(seed.X - next.X, seed.Y - next.Y);
                pending.push({d + rng_.Next() * (5.0 * kUnitScale), {next.X, next.Y}});
            }
        }
        int remaining = target;
        for (auto* cell : field)
        {
            if (cell->OverlayTypeIndex >= 0) continue;
            const int index = (std::min)(static_cast<int>(oreImages.size()) - 1,
                F2I64(rng_.Next() * (oreImages.size() * kUnitScale)));
            cell->OverlayTypeIndex = oreImages[index];
            cell->OverlayData = 0;
            --remaining;
        }
        for (auto* cell : field)
        {
            if (remaining == 0) break;
            const int added = (std::min)(remaining, 11 - cell->OverlayData);
            cell->OverlayData += added;
            remaining -= added;
        }
        if (remaining)
            DiagLog("ORE-FIELD shortage anchor=%d,%d placed=%d target=%d", seed.X, seed.Y, target - remaining, target);
        return;
    }

    const int capacity = 10 * target;
    std::vector<TiberiumNode> pool(static_cast<size_t>(capacity));

    std::vector<int> heap;                                      // 1-based
    heap.push_back(-1);

    const int side = size_.workSide;

    // sift-up insert (0x5a2a6d - 0x5a2ab2); the vanilla refuses a node that
    // would push count+1 onto the capacity.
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

    // pop the root, then sift down (sub_5AD870(1))
    const auto pop = [&]() -> int
    {
        if (heap.size() <= 1)
            return -1;
        const int root = heap[1];
        heap[1] = heap.back();
        heap.pop_back();
        int i = 1;
        const int last = static_cast<int>(heap.size()) - 1;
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

    int nextNode = 0;               // v53: next free pool slot
    int placed = 0;                 // v54: cells that took ore
    int round = 0;                  // n10
    int cur = -1;                   // current pool slot, -1 = none
    bool first = false;             // v48
    CellStruct anchor{ 0, 0 };      // v52

    while (round < 10)                                          // 0x5a29a6
    {
        if (cur < 0)
        {
            // Re-seed (0x5a29bc - 0x5a2b02): clear the marks over the whole
            // diamond, push the seed with priority 0, stamp it and take it back.
            heap.clear();
            heap.push_back(-1);

            CellIterator it;
            it.Reset(cellSlots_, size_.mapWidth, slotStride_);
            while (MapCell* c = it.Next())                      // 0x5a29e4
            {
                const int x = c->MapCoords & 0xFFFF;
                const int y = static_cast<uint32_t>(c->MapCoords) >> 16;
                workCells_[x + side * y].data[15] = 0;          // 0x5a2a0a
            }

            nextNode = 1;
            pool[0].coords = seed;                              // 0x5a2a2f
            pool[0].priority = 0.0f;                            // 0x5a2a31
            workCells_[seed.X + side * seed.Y].data[15] = mark; // 0x5a2a56
            push(0);
            cur = pop();                                        // 0x5a2ae2
            first = false;
            ++round;
            anchor = seed;                                      // 0x5a2b02
        }

        const CellStruct cc = pool[cur].coords;
        MapCell* cell = CellAt(cc.X, cc.Y);

        // 0x5a2b39: the +69 protection mark skips the overlay / decoration work
        // for this node but still lets it feed its neighbours.
        // [移植侧] 出生点净场 10x10 跳过矿石覆盖与 TIBTRE 矿柱（但仍喂邻
        // 居，矿田会绕过净场继续生长），出生点在本阶段之前已确定。
        // [移植侧] 科技建筑的地基格同样跳过：科技建筑在本阶段之前已经放好，
        // 矿石覆盖或矿柱压到地基上会让建筑在游戏里无法使用/显示异常。
        if (canPlace(cell, cc))
        {
            if (!first)                                         // 0x5a2b4a
            {
                first = true;
                anchor = cc;                                    // 0x5a2b57
                heap.clear();
                heap.push_back(-1);
                nextNode = 0;


            }

            // The cell itself (0x5a2c16 - 0x5a2c63)
            if (cell->OverlayTypeIndex == -1)
            {
                int n0xB;
                do
                {
                    n0xB = F2I64(static_cast<double>(rng_.Next())
                                 * (12.0 * kUnitScale));        // 0x5a2c38
                }
                while (n0xB > 11);
                cell->OverlayTypeIndex = overlayBase + n0xB;    // 0x5a2c4c
                ++placed;
            }
            else if (cell->OverlayData < 11)                    // 0x5a2c59
            {
                ++cell->OverlayData;
                ++placed;
            }
        }

        // Neighbours (0x5a2c67 - 0x5a2e54)
        for (int d = 0; d < 8; ++d)
        {
            const CellStruct nb{ static_cast<int16_t>(cc.X + kDirX[d]),
                                 static_cast<int16_t>(cc.Y + kDirY[d]) };
            if (!IsWithinUsableArea(nb, true))                  // 0x5a2cbc
                continue;
            MapCell* ncell = CellAt(nb.X, nb.Y);
            if (!IsPlaceholderTile(ncell))                      // 0x5a2cd9
                continue;
            // [移植侧] 矿田不把科技建筑地基格纳入扩散候选，矿石不会盖到建筑
            // 底下；地基外侧的格仍可由其他节点喂到，矿田绕着地基长。
            if ((ncell->AltFlags & AltCellFlags_ContainsBuilding) != 0)
                continue;

            bool accept = false;
            if (ncell->OverlayTypeIndex == -1)
                accept = (workCells_[nb.X + side * nb.Y].data[15] != mark);
            if (!accept && ncell->OverlayData < 11
                && ToTiberiumIdx(ncell->OverlayTypeIndex) != -1) // 0x5a2d31
                accept = true;
            if (!accept)
                continue;

            if (nextNode >= capacity)                           // pool guard
                continue;

            const double dx = static_cast<double>(anchor.X - nb.X);
            const double dy = static_cast<double>(anchor.Y - nb.Y);
            const double dist = std::sqrt(dx * dx + dy * dy);
            pool[nextNode].coords = nb;
            pool[nextNode].priority = static_cast<float>(
                static_cast<double>(rng_.Next()) * 5.0 * kUnitScale + dist);
            workCells_[nb.X + side * nb.Y].data[15] = mark;     // 0x5a2dd1
            push(nextNode);
            ++nextNode;
        }

        const int popped = pop();                               // 0x5a2e87
        if (placed < target)                                    // 0x5a2e99
        {
            cur = popped;
            continue;
        }
        break;
    }
}
