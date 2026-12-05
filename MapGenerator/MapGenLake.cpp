// ============================================================================
// MapGenLake.cpp - lake subsystem of the random map generator
//
//   GenerateLake            sub_59C920   standalone lake generation
//
// Standalone lakes reserve room for native shores and grow inside a free
// patch of land. Rivers and edge basins can supply a seed to the same heap
// growth routine and tile their shoreline after the water bodies join.
//
// ============================================================================

#include "pch.h"
#include "MapGen.h"
#include "MapGenFastSqrt.h"
#include "MapGenLakeShape.h"

namespace {
    int CellX(const MapCell* c) { return static_cast<int16_t>(c->MapCoords & 0xffff); }
    int CellY(const MapCell* c) { return static_cast<int16_t>(static_cast<uint32_t>(c->MapCoords) >> 16); }
}

#include <algorithm>
#include <cmath>
#include <queue>
#include <set>
#include <vector>

// ---------------------------------------------------------------------------
// Direction offsets, Neighbours table order (0x89F688) - the same order as
// CellClass::GetNeighbourCell. GenerateLake walks only the four orthogonal
// steps 0 / 2 / 4 / 6 (0x59cef4: the direction index steps by 2).
// ---------------------------------------------------------------------------
static const int16_t kLakeDirX[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
static const int16_t kLakeDirY[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };

namespace
{
// Priority-queue node (vanilla Block, allocated at 0x59c98e): 8 bytes - the
// packed cell coordinates plus the float priority at +4 (0x59cfd0 / 0x59d053).
// Nodes are allocated in order and never recycled; the heap stores pointers
// into the node vector, which is therefore reserved once up front and never
// allowed to outgrow that reservation.
struct LakeNode
{
    CellStruct coords;     // +0  (low16 X, high16 Y)
    float      priority;   // +4
};

// 1-based min-heap over LakeNode* (vanilla heap object, 0x14 bytes:
// { count, capacity, slots, maxSeen, minSeen }; the two "seen" pointers are
// dead stores in the vanilla code and are dropped here).
struct LakeHeap
{
    std::vector<LakeNode*> slots;    // slots[0] unused; slots[1..count] live
    size_t count = 0;

    // Sift-down (sub_5AD870): restore the heap order at `a2` after the root
    // was overwritten by the last slot. The children of node i are 2i / 2i+1;
    // the smaller-priority child bubbles up until both children are larger
    // (or absent). Index 0 is unused, so 1-based slots line up directly.
    void SiftDown(size_t a2)
    {
        size_t v2 = a2;
        size_t v3 = 2 * a2;
        const size_t v4 = 2 * a2 + 1;
        // No left child, or the parent already wins -> stay at a2.
        if (!(2 * a2 <= count) ||
            slots[a2]->priority <= slots[2 * a2]->priority)
            v3 = a2;
        // The right child is smaller still -> pick it.
        if (v4 <= count && slots[v3]->priority > slots[v4]->priority)
            v3 = 2 * a2 + 1;
        if (v3 == a2)
            return;
        do
        {
            const size_t v6 = 2 * v3 + 1;
            LakeNode* v7 = slots[v2];
            slots[v2] = slots[v3];
            v2 = v3;
            slots[v3] = v7;
            if (2 * v3 <= count &&
                slots[v3]->priority > slots[2 * v3]->priority)
                v3 *= 2;
            if (v6 <= count && slots[v3]->priority > slots[v6]->priority)
                v3 = v6;
        }
        while (v3 != v2);
    }

    // Sift-up insert (vanilla inline: seed push 0x59cdf0, neighbour push
    // 0x59d082). Silently dropped once count + 1 would reach the capacity.
    void Push(LakeNode* node)
    {
        size_t v = count + 1;
        size_t parent = v >> 1;
        if (v >= slots.size())
            return;
        while (v > 1 && slots[parent]->priority > node->priority)
        {
            slots[v] = slots[parent];
            v = parent;
            parent >>= 1;
        }
        slots[v] = node;
        ++count;
    }

    // Pop the minimum-priority node (vanilla inline: swap root with the last
    // slot, shrink, then sub_5AD870).
    LakeNode* Pop()
    {
        if (count == 0)
            return nullptr;
        LakeNode* root = slots[1];
        slots[1]     = slots[count];
        slots[count] = nullptr;
        --count;
        SiftDown(1);
        return root;
    }
};
}  // namespace

bool RandomMapGenerator::GenerateSmallLake()
{
    using MapGenConnections::XY;
    struct Site { int x, y; uint32_t rank; };
    std::vector<Site> sites;
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = it.Next()) {
        const int x = CellX(cell), y = CellY(cell);
        if (x % 3 || y % 3 || !IsPlaceholderTile(cell)) continue;
        sites.push_back({x, y, CoordHash(x, y, config_.mapRngSeed ^ (genCode_ * 0xB17u))});
    }
    std::sort(sites.begin(), sites.end(), [](const Site& a, const Site& b) { return a.rank < b.rank; });

    // A dry apron gives the native shore kit room to close all four corners.
    const auto hasRoom = [&](const Site& site) {
        constexpr int clearance = 7;
        for (int dy = -clearance; dy <= clearance; ++dy) for (int dx = -clearance; dx <= clearance; ++dx) {
            const int x = site.x + dx, y = site.y + dy;
            const auto* cell = GetCellAt(x, y);
            if (!cell || !IsPlaceholderTile(cell) || cell->Level != baseLevel_
                || cell->SlopeIndex || cell->OverlayTypeIndex >= 0 || WorkAt(x, y).data[14] != 0)
                return false;
        }
        return IsWithinUsableArea({static_cast<int16_t>(site.x), static_cast<int16_t>(site.y)}, true);
    };
    sites.erase(std::remove_if(sites.begin(), sites.end(), [&](const Site& site) { return !hasRoom(site); }), sites.end());
    if (sites.empty()) return false;

    const std::vector<MapCell> cells(cellPool_, cellPool_ + cellCount_);
    const std::vector<WorkCell> work(workCells_, workCells_ + GetWorkCellCount());
    const auto rngBefore = rng_;
    const int shoreFailures = shorePieceFails_;
    const auto original = CaptureTerrainConnections();
    const auto prior = MapGenConnections::Check(original);
    const auto countWet = [&](XY root) {
        if (!IsRiverFallWater(GetCellAt(root.first, root.second))) return size_t{0};
        std::set<XY> reached{root};
        std::vector<XY> pending{root};
        for (size_t i = 0; i < pending.size(); ++i) {
            for (int dir = 0; dir < 8; dir += 2) {
                const XY at{pending[i].first + kLakeDirX[dir], pending[i].second + kLakeDirY[dir]};
                if (IsRiverFallWater(GetCellAt(at.first, at.second)) && reached.insert(at).second)
                    pending.push_back(at);
            }
        }
        return reached.size();
    };
    for (size_t i = 0; i < (std::min)(sites.size(), size_t{3}); ++i) {
        const auto site = sites[i];
        const uint32_t seed = CoordHash(site.x,site.y,config_.mapRngSeed ^ (genCode_ * 0xCE87u));
        constexpr int size[] = {11,13,17,19,23};
        const int target = size[seed%std::size(size)];
        const double radius = std::sqrt(target/3.141592653589793)+.65;
        const MapGenLandformOutline::OutlineField field(radius,radius,((seed>>7)&255)*.02454369,seed%7,seed);
        // Grow one compact, irregular water body. A rank is relative to
        // the actual shape field, while the frontier keeps it connected.
        using Candidate = std::tuple<double,int,int>;
        std::priority_queue<Candidate,std::vector<Candidate>,std::greater<Candidate>> frontier;
        std::set<XY> searched;
        const auto offer = [&](int x,int y) {
            if (std::abs(x) <= 5 && std::abs(y) <= 5 && searched.emplace(x,y).second)
                frontier.emplace(field.Score(x,y,0.),x,y);
        };
        offer(0,0);
        for (int chosen = 0; chosen < target && !frontier.empty(); ++chosen) {
            const auto [score,dx,dy] = frontier.top();
            frontier.pop();
            const int x = site.x + dx, y = site.y + dy;
            auto* cell = GetCellAt(x, y);
            cell->IsoTileTypeIndex = WaterFillTile();
            cell->Height = 0;
            WorkAt(x, y).data[14] = genCode_;
            for (int d = 0; d < 8; d += 2) offer(dx+kLakeDirX[d],dy+kLakeDirY[d]);
        }
        const bool tiled = BuildWaterShore(genCode_, 0, true);
        const size_t wet = tiled ? countWet({site.x, site.y}) : 0;
        const auto trial = tiled ? CaptureTerrainConnections() : MapGenConnections::Snapshot{};
        const auto audit = tiled ? MapGenConnections::Check(trial) : MapGenConnections::Audit{};
        // Other water bodies may still have unfinished joints. Prove that
        // this pond introduces no hard issues before the shared shore pass.
        int core = 0, left = site.x, right = site.x, top = site.y, bottom = site.y;
        for (int y = site.y-6; y <= site.y+6; ++y) for (int x = site.x-6; x <= site.x+6; ++x) {
            if (WorkAt(x,y).data[14] != genCode_ || !IsWaterTile(GetCellAt(x,y))) continue;
            ++core;
            left = (std::min)(left,x); right = (std::max)(right,x);
            top = (std::min)(top,y); bottom = (std::max)(bottom,y);
        }
        if (wet > 0 && wet < 64 && core >= 7 && core < (right-left+1)*(bottom-top+1)
            && MapGenConnections::PreservesHardConstraints(original, trial, prior, audit)) {
            usedWaterCells_ += static_cast<int>(wet);
            // Native shore tiles carry their own clearance. A pocket with
            // no road or ramp has no protected land route around it.
            DiagLog("SMALL-LAKE g=%d center=%d,%d wet=%zu core=%d bounds=%d,%d..%d,%d",
                genCode_,site.x,site.y,wet,core,left,top,right,bottom);
            return true;
        }
        const auto issue = std::find_if(audit.issues.begin(), audit.issues.end(), [](const auto& entry) { return entry.hard; });
        DiagLog("SMALL-LAKE rejected g=%d center=%d,%d tiled=%d wet=%zu hard=%d first=%s",
            genCode_, site.x, site.y, tiled, wet, audit.HardErrors(),
            issue == audit.issues.end() ? "" : issue->code.c_str());
        std::copy(cells.begin(), cells.end(), cellPool_);
        std::copy(work.begin(), work.end(), workCells_);
        rng_ = rngBefore;
        shorePieceFails_ = shoreFailures;
    }
    return false;
}

int RandomMapGenerator::SelectLegacyLakeSeed()
{
    // Clear the two free-land rings beside earlier bodies, then keep those
    // cells out of this lake's growth. The old high-water fallback used the
    // random sample and its RNG consumption even when a lake did not fit.
    constexpr int margin = -2;
    const auto first = BuildWaterRing(0);
    auto clear = [&](CellStruct at) {
        auto* cell = CellAt(at.X, at.Y);
        WorkAt(at.X, at.Y).data[14] = margin;
        cell->IsoTileTypeIndex = 0;
        cell->Height = 0;
        cell->Level = baseLevel_;
    };
    for (const auto at : first) clear(at);
    for (const auto at : first) for (int dir = 0; dir < 8; ++dir) {
        const CellStruct next{static_cast<int16_t>(at.X + kLakeDirX[dir]), static_cast<int16_t>(at.Y + kLakeDirY[dir])};
        if (CellExists(next.X, next.Y) && WorkAt(next.X, next.Y).data[14] == 0) clear(next);
    }
    const int count = size_.workSide * size_.workSide;
    for (int i = 0; i < count; ++i) {
        auto& work = WorkAtLinear(i);
        const int owner = work.data[14];
        work.data[17] = owner == 0 || owner == genCode_;
        if (owner == margin) work.data[14] = 0;
    }

    const int width = size_.mapWidth, height = size_.mapHeight;
    for (int tries = 1; tries <= 200; ++tries) {
        int x, y;
        do { x = F2I64(static_cast<double>(static_cast<uint32_t>(rng_.Next())) * width * kUnitScale); } while (x >= width);
        do { y = F2I64(static_cast<double>(static_cast<uint32_t>(rng_.Next())) * height * kUnitScale); } while (y >= height);
        if (tries == 200) break;
        const int sx = x + y + 1, sy = width - x + y;
        if (WorkAt(sx, sy).data[14] == 0 && WorkAt(sx, sy).data[17] && IsPlaceholderTile(CellAt(sx, sy)))
            return sx | (sy << 16);
    }
    return 0;
}

// ---------------------------------------------------------------------------
// GenerateLake - sub_59C920 - one lake attempt.
//
// Phases (doc §6.1 - §6.7), with the vanilla addresses they mirror:
//   1  budget gate         0x59c92e - 0x59c970
//   2  node block + heap   0x59c976 - 0x59ca07
//   3  reserve room and select the seed for a standalone lake
//   4  area sampling       0x59cca7 - 0x59cd76
//   5  seed push + growth  0x59cd95 - 0x59d147
//   6  heap drain + gates  0x59d14d - 0x59d259
//   7  finish / rollback   0x59d25e - 0x59d418
//
// A zero seed requests a standalone lake with an explicit core area.
// A supplied seed grows a river mouth or edge lobe before shore placement.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::GenerateLake(int seedPacked, int targetArea,
    std::vector<MapGenConnections::XY>* basin, unsigned siteSalt, InlandWaterLayout layout)
{
    const int genCode = genCode_;
    const bool standalone = seedPacked == 0;
    const bool budgeted = standalone && layout == InlandWaterLayout::RiverBudget;
    if (budgeted && targetArea <= 0) return false;

    // ---- 1. Budget gate (0x59c92e - 0x59c970) ----------------------------
    // budget = F2I64(H * W * waterAmount * 0.008 + 100). With waterAmount 0 the
    // integer product stays 0 and the gate always fails (no water -> no lake).
    // remaining = budget - usedWaterCells_; 75 or less gives up.
    int budget = waterAmount_;
    if (waterAmount_ != 0)
        budget = F2I64((double)(size_.height * size_.width * waterAmount_)
                       * 0.008 + 100.0);
    // Explicit seeded areas also serve edge seas. They share the lake
    // growth engine, with a caller-owned total area budget.
    const int remaining = targetArea > 0 && (budgeted || !standalone)
        ? targetArea + 100 : budget - usedWaterCells_;
    if (remaining <= 75)                                  // 0x59c970
        return false;

    bool ok = true;                                       // v75

    // [TEMP DIAG] lake attempt that passed the budget gate.
    DiagLog("LAKE g=%d auto=%d remaining=%d",
            genCode, static_cast<int>(standalone), remaining);

    // ---- 2. Node block + min-heap (0x59c976 - 0x59ca07) ------------------
    int cap = 2 * remaining + 2;                          // 0x59c976
    if (cap <= 100)
        cap = 100;                                        // 0x59c981

    std::vector<LakeNode> nodes;
    nodes.reserve(static_cast<size_t>(cap));              // vanilla Block
    LakeHeap heap;
    heap.slots.assign(static_cast<size_t>(cap) + 1, nullptr);

    // ---- 3a. Clear the enqueue mark over the diamond (0x59ca21) ----------
    // Iterator order; byte 60 = WorkCell data[15].
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int x = cell->MapCoords & 0xFFFF;
            const int y = (uint32_t)cell->MapCoords >> 16;
            WorkAt(x, y).data[15] = 0;
        }
    }

    // ---- 3b. Qualification (0x59ca7b - 0x59cadc) -------------------------
    // Linear sweep of the whole work square (side * side cells). Byte 68 =
    // WorkCell data[17] is the "may host lake water" flag.
    const int side = size_.workSide;
    const int workCount = side * side;                    // 0x59ca61

    if (budgeted)
    {
        // Grow on an eroded land mask. Reserve space for native shore frames
        // and their dry apron before the heap can claim any cells.
        constexpr int apron = 4;
        constexpr uint8_t open = 255;
        std::vector<uint8_t> clearance(workCount, 0);
        CellIterator cells;
        cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (const auto* cell = cells.Next()) {
            const int x = CellX(cell), y = CellY(cell);
            if (x > 0 && y > 0 && x < side - 1 && y < side - 1
                && WorkAt(x, y).data[14] == 0 && IsPlaceholderTile(cell) && cell->Level == baseLevel_)
                clearance[x + side * y] = open;
        }
        // Two grid sweeps compute the distance to the nearest occupied cell
        // or map edge, including diagonal neighbours used by shore frames.
        for (int y = 1; y < side - 1; ++y) for (int x = 1; x < side - 1; ++x) {
            const int at = x + side * y;
            clearance[at] = static_cast<uint8_t>((std::min<int>)(clearance[at],
                1 + (std::min)({clearance[at - 1], clearance[at - side - 1],
                    clearance[at - side], clearance[at - side + 1]})));
        }
        for (int y = side - 2; y > 0; --y) for (int x = side - 2; x > 0; --x) {
            const int at = x + side * y;
            clearance[at] = static_cast<uint8_t>((std::min<int>)(clearance[at],
                1 + (std::min)({clearance[at + 1], clearance[at + side - 1],
                    clearance[at + side], clearance[at + side + 1]})));
        }
        const int desiredClearance = apron + static_cast<int>(std::sqrt(targetArea) * .72);
        int best = apron;
        uint32_t bestRank = 0;
        for (int at = 0; at < workCount; ++at) {
            WorkAtLinear(at).data[17] = clearance[at] > apron;
            const int score = (std::min)(desiredClearance, static_cast<int>(clearance[at]));
            if (score < best || score <= apron) continue;
            const int x = at % side, y = at / side;
            const uint32_t rank = CoordHash(x, y, config_.mapRngSeed ^ (genCode * 0x4A5D1u) ^ siteSalt);
            if (score == best && rank <= bestRank) continue;
            best = score;
            bestRank = rank;
            seedPacked = x | (y << 16);
        }
        if (!seedPacked) return false;
    }
    else if (standalone)
    {
        seedPacked = SelectLegacyLakeSeed();
        if (!seedPacked) return false;
    }
    else
    {
        // The caller plans the connected mouth or edge. Growth still stops
        // at the map boundary and avoids occupied cells.
        for (int i = 0; i < workCount; ++i)
            WorkAtLinear(i).data[17] = 1;
    }

    // [TEMP DIAG] resolved lake seed cell.
    DiagLog("LAKE-SEED g=%d (%d,%d)",
            genCode, seedPacked & 0xFFFF,
            static_cast<uint32_t>(seedPacked) >> 16);

    // ---- 4. Area sampling (0x59cca7 - 0x59cd76) --------------------------
    // lower = max(76, remaining); sigma = remaining / 6 (integer division),
    // mu = remaining / 3. If the mu +/- sigma window leaves [75, lower],
    // recentre sigma on the 75 floor. Gaussian rejection keeps the drawn area
    // inside [75, lower]; target = F2I64(area).
    constexpr int minimumStandaloneArea = 40;
    int target = (std::min)(remaining, (std::max)(budgeted ? minimumStandaloneArea : 76, targetArea));
    if (!budgeted) {
        const int upper = (std::max)(76, remaining);
        double sigma = static_cast<double>(remaining / 6);
        double mu = static_cast<double>(remaining / 3);
        if (mu - sigma > upper || mu + sigma < 75.0) {
            sigma = (upper - 75.0) * 0.5;
            mu = sigma + 75.0;
        }
        double area;
        do {
            area = rng_.Gaussian() * sigma + mu;
        } while (area < 75.0 || area > upper);
        if (targetArea <= 0) target = F2I64(area);
    }

    // ---- 5. Seed push + growth (0x59cd95 - 0x59d147) ---------------------
    // Reset the heap, plant the seed as node 0, push it and pop it straight
    // back (0x59cd9f - 0x59ce64): the seed becomes the first current cell.
    heap.count = 0;
    int expanded = 0;                                     // n76_4
    int seedX = seedPacked & 0xFFFF;                      // sign-agnostic low16
    int seedY = (uint32_t)seedPacked >> 16;
    if (seedX >= 0x8000) seedX -= 0x10000;
    if (seedY >= 0x8000) seedY -= 0x10000;

    const bool broadSeaLobe = !standalone && targetArea > 0 && target >= 1200 && waterAmount_ >= 80;
    const auto shapeSeed = CoordHash(seedX, seedY, config_.mapRngSeed ^ genCode);
    const auto wave = config_.WaterWaveProfile();
    std::optional<MapGenLakes::Shape> lake;
    std::optional<MapGenLakes::SeaLobe> sea;
    if (standalone) lake.emplace(target,shapeSeed,budgeted,wave);
    if (broadSeaLobe) sea.emplace(target,shapeSeed,wave);
    const double seaLobeWeight = .36 + ((shapeSeed >> 4) % 23) * .01;

    nodes.emplace_back();                                 // vanilla Block[0]
    LakeNode* seedNode = &nodes.back();
    seedNode->coords.X = static_cast<int16_t>(seedX);
    seedNode->coords.Y = static_cast<int16_t>(seedY);
    seedNode->priority = 0.0f;                            // 0x59cda9
    WorkAt(seedX, seedY).data[15] = genCode;              // 0x59cdd4 (occupies)

    heap.Push(seedNode);                                  // 0x59cddd - 0x59ce18
    LakeNode* current = heap.Pop();                       // 0x59ce32 - 0x59ce64

    if (target > 0)                                       // 0x59ce6a
    {
        while (current != nullptr && ok)                  // 0x59ce84
        {
            const int cx = current->coords.X;
            const int cy = current->coords.Y;

            // (1) Stamp the current cell as water of this generation.
            WorkAt(cx, cy).data[14] = genCode;            // 0x59ceba
            MapCell* cell = CellAt(cx, cy);
            cell->IsoTileTypeIndex = WaterFillTile();     // 0x59ced3 (nIdx)
            cell->Height = 0;                             // 0x59ced6
            if (basin) basin->emplace_back(cx, cy);

            // (2) Look at the four orthogonal neighbours.
            for (int step = 0; step < 8; step += 2)       // 0x59cef4 - 0x59d0f8
            {
                const int dir = step & 7;
                const int16_t nx = static_cast<int16_t>(cx + kLakeDirX[dir]);
                const int16_t ny = static_cast<int16_t>(cy + kLakeDirY[dir]);

                if (!CellExists(nx, ny))                  // 0x59cf60 (diamond)
                    continue;

                WorkCell& nw = WorkAt(nx, ny);
                MapCell*  nCell = CellAt(nx, ny);

                if (nw.data[14] != 0 ||                   // taken tile
                    nw.data[15] == genCode ||             // already enqueued
                    !IsPlaceholderTile(nCell) ||          // not a free tile
                    nw.data[17] == 0)                     // not qualified
                {
                    // Foreign generation code is fatal; anything else is just
                    // skipped (0x59d0d2 - 0x59d0e5).
                    const int mark = nw.data[14];
                    if (targetArea <= 0 && mark != 0 && mark != genCode)
                        ok = false;
                    continue;
                }

                // (3) Accept: allocate a node and push it. Priority draws one
                // RNG value either way (the draw happens before the capacity
                // test, 0x59d010 - 0x59d053):
                //   priority = 10 * rand * kUnitScale
                //            + 0.5 * dist(neighbour, seed)
                //            - 0.02 * expanded
                const int dx = nx - seedX;
                const int dy = ny - seedY;
                const double randUnit = static_cast<uint32_t>(rng_.Next()) * kUnitScale;

                // The basin field ranks the whole connected lake. A small
                // random offset varies individual frontier rows.
                // A broad sea grows from several edge lobes. Let each use
                // its own seeded profile before they meet, so the joint
                // coast keeps bays of different shapes and lengths.
                double distance = lake ? lake->Distance(dx, dy)
                    : MapGenFastSqrt::Sqrt(static_cast<double>(dx * dx + dy * dy));
                if (sea) distance = distance * (1-seaLobeWeight)
                    + sea->ProfileDistance(dx,dy) * seaLobeWeight;
                const float priority = static_cast<float>(budgeted ? distance + 1.25 * randUnit
                    : 10.0 * randUnit + 0.5 * distance - static_cast<double>(0.02f) * expanded);

                nw.data[15] = genCode;                    // 0x59d05c (occupies)
                if (nodes.size() < (size_t)cap)
                {
                    nodes.emplace_back();
                    LakeNode* node = &nodes.back();
                    node->coords.X = nx;
                    node->coords.Y = ny;
                    node->priority = priority;
                    heap.Push(node);                      // 0x59d082 sift-up
                }
                // else: vanilla overruns its fixed block; the node is dropped.
            }

            // (4) Advance: count the cell and pop the next candidate.
            ++expanded;                                   // 0x59d103
            current = heap.Pop();
            if (expanded >= target)                       // 0x59d147
                break;
        }
    }

    // ---- 6. Heap drain (0x59d14d - 0x59d23f) -----------------------------
    // Leftover candidates are stamped if still free + qualified; an
    // unacceptable cell only clears the success flag (no neighbours added).
    {
        LakeNode* node = heap.Pop();
        while (node != nullptr && ok && (!budgeted || expanded < target))
        {
            const int nx = node->coords.X;
            const int ny = node->coords.Y;
            WorkCell& w = WorkAt(nx, ny);
            MapCell*  c = CellAt(nx, ny);
            if (w.data[14] == 0 && IsPlaceholderTile(c) && w.data[17] != 0)
            {
                c->IsoTileTypeIndex = WaterFillTile();    // 0x59d1de
                c->Height = 0;                            // 0x59d1e1
                w.data[14] = genCode;                     // 0x59d1ee
                if (basin) basin->emplace_back(nx, ny);
            }
            else
            {
                ok = false;                               // 0x59d1f3
            }
            ++expanded;                                   // 0x59d22f
            node = heap.Pop();
        }
    }

    // ---- 6b. Size gate (0x59d23f - 0x59d259) -----------------------------
    const int minimumArea = budgeted ? minimumStandaloneArea : 76;
    if (expanded < (std::max)(minimumArea, target / 4 + 1))
        ok = false;

    // ---- 7a. Finish (0x59d25e - 0x59d3ac) --------------------------------
    // Auto mode only: smooth, then lakeshore-expand, then stamp the green
    // ground tile over the cells the expansion left as placeholders. A
    // specified-seed lake (river exit) skips all of it - the river caller
    // post-processes.
    if (ok && standalone)
    {
        const auto finish = [&]() {
            if (!BuildWaterShore(genCode, 0, true)) return false;
            if (!ExpandWaterBody(genCode, 1, 0, 0, 512, 512, 0, 0)) return false;
            CellIterator it; it.Reset(cellSlots_, size_.mapWidth, slotStride_);
            while (auto* c = it.Next())
                if (WorkAt(CellX(c), CellY(c)).data[14] == genCode && IsPlaceholderTile(c))
                    c->IsoTileTypeIndex = greenTileIndex_;
            return true;
        };
        ok = finish();
        if(ok)naturalShoreCodes_.push_back(genCode);
    }

    // ---- 7b. Result (0x59d2c3 - 0x59d2e3) --------------------------------
    if (ok)
    {
        usedWaterCells_ += expanded;                      // 0x59d2d5
        DiagLog("LAKE-OK g=%d expanded=%d", genCode, expanded);
        return true;                                      // 0x59d2e3
    }

    // ---- 7c. Rollback (0x59d3b6 - 0x59d418) ------------------------------
    // Undo every cell this attempt stamped, back to plain land.
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* c = it.Next())
        {
            WorkCell& w = WorkAt(c->MapCoords & 0xFFFF,
                                 (uint32_t)c->MapCoords >> 16);
            if (w.data[14] != genCode)                    // 0x59d3fc
                continue;
            w.data[14] = 0;                               // 0x59d401
            w.Byte(75) = 0;                               // 0x59d404
            c->IsoTileTypeIndex = 0;                      // 0x59d408
            c->Height = 0;                                // 0x59d40b
            c->Level = baseLevel_;                        // 0x59d418
        }
    }
    return false;
}
