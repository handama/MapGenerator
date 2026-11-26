// ============================================================================
    // MapGenTerrainShape.cpp - the port-side "terrain shaping" pass container (not vanilla)
//
    // Why a separate translation unit: MapGenRiver.cpp (200KB+) and MapGenMakingSub.cpp
    // (210KB+) are already overloaded, and this batch of passes shares one set of decisions
    // (coordinate-hash variant picking, placement pre-check, seam arbitration, final audit).
    // Keeping them here avoids growing the existing files further and makes "which part is
    // new" obvious at a glance. The existing files keep only the call sites.
//
    // What this file contains (in the order it is wired in):
    //   CoordHash / PickVariant     deterministic variant selection, replacing roll % 3 / roll & 1
    //   CliffFootprintFits          placement pre-check: the footprint must not cover water / shore / another family
    //   ResolveTerrainSeams         seam arbitration: roll back broken cliff pieces, green the bare cells
    //   BuildCliffPlateaus          multi-block, multi-level plateaus
    //   TrimUnwallableCliffRim      trim rims where no wall can be built (one ring only)
    //   EnforceMaxLevelStep         collapse height differences to one level (4)
    //   RoughenCliffEdges           roughen the cliff line (insert corners into long straight runs)
    //   MeanderCoastline            meander the coastline (small bays / headlands)
    //   FinalTerrainAudit           final terrain audit: turns the look into comparable numbers
//
    // Hard rule: no decision consumes rng_ (the same seed must reproduce exactly).
// Coastal cliffs use native WaterCliffs and shared CliffSet back/filler art.
// ============================================================================

#include "pch.h"
#include "MapGen.h"
#include "MapGenControls.h"
#include "MapGenTiming.h"
#include "MapGenDryCliffPath.h"
#include "MapGenContourPath.h"
#include "MapGenShorePath.h"
#include "MapGenConnections.h"
#include "MapGenHillSurface.h"

using namespace MapGenConnections;

#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <cstdlib>
#include <map>
#include <set>
#include <tuple>
#include <vector>
#include <functional>

namespace
{
    // Family range test: base < 0 means the family is not loaded (theater INI missing), never a hit.
    inline bool InRange(int value, int base, int width)
    {
        return base >= 0 && value >= base && value < base + width;
    }

    inline int CellX(const MapCell* cell)
    {
        return static_cast<int16_t>(cell->MapCoords & 0xFFFF);
    }
    inline int CellY(const MapCell* cell)
    {
        return static_cast<int>(static_cast<uint32_t>(cell->MapCoords) >> 16);
    }

    // Direction table: 0=N, 1=NE, 2=E, 3=SE, 4=S, 5=SW, 6=W, 7=NW
    const int kDirX[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    const int kDirY[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };

    // Single-cell fallback pieces: all 1x1, the z=4 wall-top piece first. When a multi-cell piece
    // does not fit, try them in this order.
    const int kCliffFallbackSlots[8] = { 38, 34, 33, 39, 40, 26, 29, 30 };

    // ---- troubleshooting switches (no rebuild needed) -------------------------
    //   RMG_NOMEANDER=1        skip the coastline meander
    //   RMG_NOPLATEAU=1        skip multi-block plateaus / wallable-rim trim / level collapse / cliff roughening
    //   RMG_NOSEAMROLLBACK=1   skip the "roll back broken pieces" half of seam arbitration
    // All three passes are cosmetic rework; when something looks wrong, use them to shrink the
    // search space first.
    bool EnvFlagSet(const char* name)
    {
#if RMG_DEV
        char buf[16] = {};
        const DWORD n = ::GetEnvironmentVariableA(name, buf, sizeof(buf));
        return n > 0 && buf[0] != '0';
#else
        (void)name;
        return false;
#endif
    }

    // The inverse of EnvFlagSet: an explicit 0 turns it off (on by default).
    bool EnvFlagOff(const char* name)
    {
#if RMG_DEV
        char buf[16] = {};
        const DWORD n = ::GetEnvironmentVariableA(name, buf, sizeof(buf));
        return n > 0 && buf[0] == '0';
#else
        (void)name;
        return false;
#endif
    }
}

// ---------------------------------------------------------------------------
    // CoordHash - stateless coordinate hash
//
    // Why not rng_: variant selection used to use roll % 3 / roll & 1, pure white noise - two
    // neighbouring cells roll independently, so the same corner is picked over and over (the
    // "corners repeat a lot" the user reported). Switching to "use rng_ as a deterministic
    // rotation" instead shifts every later stage's random sequence as soon as the draw count
    // changes, with an uncontrollable regression surface. A coordinate hash satisfies all three
    // requirements at once: constant per cell, reproducible, and no rng_ traffic.
//
    // salt separates the uses (shore piece / cliff piece / correction / coastline meander ...) so they never interfere.
// ---------------------------------------------------------------------------
uint32_t RandomMapGenerator::CoordHash(int x, int y, uint32_t salt)
{
    uint32_t h = static_cast<uint32_t>(x) * 0x9E3779B1u;
    h ^= static_cast<uint32_t>(y) * 0x85EBCA77u;
    h ^= (salt + 0x165667B1u) * 0xC2B2AE3Du;
    h ^= h >> 15;
    h *= 0x2C1B3C6Du;
    h ^= h >> 12;
    h *= 0x297A2D39u;
    h ^= h >> 15;
    return h;
}

// ---------------------------------------------------------------------------
    // PickVariant - pick one variant from [base, base + count) while avoiding avoid1 / avoid2
//
    // Hitting an avoided value steps forward (a deterministic retry), so neighbouring placed
    // pieces never get the same variant and the result for one cell never changes.
// ---------------------------------------------------------------------------
int RandomMapGenerator::PickVariant(int base, int count, int avoid1, int avoid2,
                                    uint32_t hash)
{
    if (count <= 0)
        return base;

    const int first = static_cast<int>(hash % static_cast<uint32_t>(count));
    int pick = first;
    for (int attempt = 0; attempt < count; ++attempt)
    {
        const int value = base + pick;
        if (value != avoid1 && value != avoid2)
            return value;
        pick = (pick + 1) % count;
    }
    return base + first;
}

// ============================================================================
    // CliffFootprintFits - the placement pre-check (the only hard constraint)
//
    // Only three tests, no adjacency or distance limit at all:
    //   1. every footprint cell must exist inside the diamond;
    //   2. it must not cover a water cell (PlaceIsoTile tolerates no water - forcing it only
    //      abandons the whole piece halfway);
    //   3. it must not cover a shore-family cell or any other non-placeholder cell (already
    //      taken by another family).
    // Cells that already belong to a cliff family are "skipped" per PlaceIsoTile's semantics
    // and do not count as a conflict.
//
    // This is exactly how "a cliff wall can sit just outside the shoreline" works: only the placed cell set must not overlap.
// ============================================================================
bool RandomMapGenerator::CliffFootprintFits(const MapCell* anchor, int slot, int baseLevel) const
{
    if (anchor == nullptr || slot < 1 || slot > 40)
        return false;

    const IsoFootprint* fp = FootprintForTile(shoreTileIndex_ + slot - 1);
    if (fp == nullptr || fp->w <= 0 || fp->h <= 0)
        return false;

    const int ax = CellX(anchor);
    const int ay = CellY(anchor);
    const int datum=baseLevel<0?anchor->Level:baseLevel;
    // A cliff port touching ramp art must meet the approved ramp terminal.
    // Lower rock frames are not terminals, even when their level happens to
    // equal the cliff datum. Reject before a stamp can raise correct low land.
    int frontLowerDirections=0;
    for(const auto& port:MapGenConnections::MicroCliffLinks(slot).ends) {
        if(port.side==1)frontLowerDirections|=1<<(port.dir%2?2:1);
        const int x=ax+port.x+kDirX[port.dir*2],y=ay+port.y+kDirY[port.dir*2];
        const auto* n=GetCellAt(x,y);if(!n || !IsBigRampPiece(n))continue;
        const auto* attr=TileCellAttrAt(n->IsoTileTypeIndex,n->Height);
        if(!attr || !attr->hasFrame || attr->cellsInX<=0)return false;
        const int rx=x-n->Height%attr->cellsInX,ry=y-n->Height/attr->cellsInX;
        const auto end=MapGenConnections::MicroRampEnd(n->IsoTileTypeIndex-slopeSetPiecesIndex_+1);
        if(end.dir!=(port.dir^2) || end.side!=port.side || rx+end.x!=x || ry+end.y!=y
            || n->Level-attr->heightOffset!=datum)return false;
    }

    int zIndex = 0;
    for (int row = 0; row < fp->h; ++row)
    {
        for (int col = 0; col < fp->w; ++col)
        {
            const int bit = row * fp->w + col;
            if (((fp->mask >> bit) & 1ULL) == 0)
                continue;
            const int z = fp->z[zIndex++];
            const int level = (baseLevel < 0 ? anchor->Level : baseLevel) + z;
            if (level < 0 || level > kMaxTerrainLevel)
                return false;

            const int x = ax + col;
            const int y = ay + row;
            if (IsPendingPlateauWaterFootprint(x, y) || IsStartClearArea(x,y) || IsPrimaryIslandReliefReserved(x,y)) return false;
            if (!CellExists(x, y))
    return false;               // out of bounds: half the piece would stick out

            const MapCell* c = GetCellAt(x, y);
            if (c == nullptr)
                return false;
            if (IsWaterTile(c))
                return false;

            if (!cliffGroundLevels_.empty())
            {
                const int ground = CliffGroundLevel(c);
                const int base = baseLevel < 0 ? CliffGroundLevel(anchor) : baseLevel;
                if (ground != base && !(z >= 4 && ground == level)) return false;
            }
            // Compare actual native frame planes, not the cliff datum. A
            // hidden upper back may border a lower beach; a same-plane dry
            // shore frame needs a free green-ground cell before ordinary rock.
            for (int d = 0; d < 8; d += 2)
            {
                const int nx = x + kDirX[d], ny = y + kDirY[d];
                const int fx = nx - ax, fy = ny - ay;
                if (fx >= 0 && fy >= 0 && fx < fp->w && fy < fp->h
                    && ((fp->mask >> (fx + fy * fp->w)) & 1ULL)) continue;
                const auto* n = GetCellAt(nx, ny);
                if (!IsShoreTile(n)) continue;
                // Some front walls (C17/C18) have upper TMP frames only.
                // Their east/south low-side edge still meets the cliff datum.
                const bool frontLower = (frontLowerDirections & (1 << (d / 2))) && n->Level == datum;
                if (n->Level != level && !frontLower) continue;
                const auto* frame = TileCellAttrAt(n->IsoTileTypeIndex, n->Height);
                if (frame && frame->hasFrame && frame->terrainType == 14) return false;
            }
            // Native road ridges already own their flat shoulders and wall.
            // In particular, a clipped ordinary face cannot use their foot
            // cells as a second cliff or add a port to the finished contour.
            if (protectPavedHighwayShoulders_
                && !decorativeTerrain_.empty() && (decorativeTerrain_[x + size_.workSide*y] & 32)
                && highwayTerrainReservation_.count({x,y})) return false;

            const int t = c->IsoTileTypeIndex;
            if (InRange(t, shorePieces_, 42))
                return false;
            if (!IsPlaceholderTile(c) && !InRange(t, shoreTileIndex_, 40))
                return false;
            if (InRange(t, shoreTileIndex_, 40))
            {
                // Foot subtiles contain the tall facade too. Sharing a level
                // and z role does not make two different images compatible.
                if (t != shoreTileIndex_ + slot - 1 || c->Height != bit || c->Level != level)
                    return false;
            }
        }
    }
    return true;
}

// ============================================================================
    // ResolveTerrainSeams - seam arbitration
//
    // PlaceIsoTile means "write cell by cell and abandon the whole piece at the first cell that
    // does not fit". Multi-cell cliff pieces therefore often land only halfway: the wall cells
    // already written stay, the rest stay empty - the "missing wall / wrong tile / bare cell"
    // the user sees. CliffFootprintFits already catches most of it beforehand; this pass
    // cleans up:
//
    //   R1 a broken piece (some cells of one piece succeeded, others failed) is rolled back
    //      completely: the placed cells go back to bare ground and Level is pressed down to the
    //      piece's lowest level, so it becomes a gentle slope with no cliff face instead of half
    //      a wall.
    //   R2 bare-cell fill: a placeholder cell with >= 6 non-placeholder cells among its 8
    //      neighbours that does not touch water -> green ground.
    //      (A bare cell touching water is left to FillGreenPlaceholders / the shoreline, so no
    //      grass is laid onto the waterline.)
//
    // There is deliberately no "keep the cliff piece, move the shore piece" path: the shoreline has to stay continuous with the water-land boundary.
// ============================================================================
void RandomMapGenerator::ResolveTerrainSeams()
{
    if (cellSlots_ == nullptr)
        return;

    // ---- R1: roll a broken cliff piece back completely ---------------------
    // RMG_NOSEAMROLLBACK=1 turns this step off wholesale (rolling back modifies tiles that were
    // already placed - the riskiest step, so rule it out first when troubleshooting).
    const bool rollbackEnabled = !EnvFlagSet("RMG_NOSEAMROLLBACK");

    struct PieceKey { int16_t ox, oy; uint8_t slot; };
    size_t i = 0;
    while (rollbackEnabled && i < cliffStamps_.size())
    {
        const size_t begin = i;
        const PieceKey key{ cliffStamps_[i].ox, cliffStamps_[i].oy, cliffStamps_[i].slot };
        bool anyOk = false;
        bool anyBlocked = false;
        while (i < cliffStamps_.size()
               && cliffStamps_[i].ox == key.ox
               && cliffStamps_[i].oy == key.oy
               && cliffStamps_[i].slot == key.slot)
        {
            if (cliffStamps_[i].ok) anyOk = true;
            else                    anyBlocked = true;
            ++i;
        }

        if (!(anyOk && anyBlocked))
    continue;                       // placed completely / not at all: nothing to do

    // What the rejected cell looks like now decides whether the piece is really broken or just
    // "normally overlapped".
    //   * already a cliff-family cell (another piece / RepairCliffPieces rewrote it) -> normal
    //     overlap, leave it alone;
    //   * still a placeholder, or it became a shore piece / water -> the piece really is missing
    //     a part here, and only then is it rolled back.
        bool genuineHole = false;
        for (size_t k = begin; k < i && !genuineHole; ++k)
        {
            if (cliffStamps_[k].ok)
                continue;
            const MapCell* c = GetCellAt(cliffStamps_[k].x, cliffStamps_[k].y);
            if (c == nullptr)
                continue;
            if (!InRange(c->IsoTileTypeIndex, shoreTileIndex_, 40))
                genuineHole = true;
        }
        if (!genuineHole)
            continue;

    // The lowest Level among the piece's placed cells: after the rollback the whole piece returns to that height, leaving no step.
        int lowest = 0x7FFFFFFF;
        for (size_t k = begin; k < i; ++k)
        {
            if (!cliffStamps_[k].ok)
                continue;
            const MapCell* c = GetCellAt(cliffStamps_[k].x, cliffStamps_[k].y);
            if (c != nullptr && c->Level < lowest)
                lowest = c->Level;
        }
        if (lowest == 0x7FFFFFFF)
            lowest = 0;

        for (size_t k = begin; k < i; ++k)
        {
            if (!cliffStamps_[k].ok)
                continue;
            MapCell* c = GetCellAt(cliffStamps_[k].x, cliffStamps_[k].y);
            if (c == nullptr)
                continue;
    // Only clear cells that still carry this piece's own tile: later pieces / RepairCliffPieces may
    // already have rewritten a cell into another cliff piece, and such a cell must not be touched
    // or another wall would be punched through.
            if (c->IsoTileTypeIndex != shoreTileIndex_ + static_cast<int>(key.slot) - 1)
                continue;
            c->IsoTileTypeIndex = (greenTileIndex_ >= 0) ? greenTileIndex_ : 0;
            c->Height = 0;
            c->Level = lowest;
            ++seamFixes_;
        }
        DiagLog("SEAM-ROLLBACK slot=%d origin=(%d,%d) L%d",
                static_cast<int>(key.slot), key.ox, key.oy, lowest);
    }

    // ---- R2: bare-cell fill -------------------------------------------------
    std::vector<MapCell*> fill;
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            if (!IsPlaceholderTile(cell))
                continue;

            const int x = CellX(cell);
            const int y = CellY(cell);
            int nonPlaceholder = 0;
            bool nearWater = false;
            for (int d = 0; d < 8; ++d)
            {
                const MapCell* n = GetCellAt(x + kDirX[d], y + kDirY[d]);
                if (n == nullptr)
                    continue;
                if (IsWaterTile(n))
                    nearWater = true;
                if (!IsPlaceholderTile(n))
                    ++nonPlaceholder;
            }
            if (nearWater || nonPlaceholder < 6)
    continue;                   // the waterline is left to the shoreline
            fill.push_back(cell);
        }
    }

    if (greenTileIndex_ < 0)
        return;
    for (MapCell* cell : fill)
    {
        cell->IsoTileTypeIndex = greenTileIndex_;
        cell->Height = 0;
        ++seamFixes_;
    }
    if (!fill.empty())
        DiagLog("SEAM-BARE-FILL %d", static_cast<int>(fill.size()));
}

// ============================================================================
// RampCorridorFits / RampBuilderBlockRect - shared ramp geometry predicates
//
// StraightRampAt's clear test and BuildCliffPlateaus' exit precheck must agree
// on the exact corridor profile and builder write-block rectangles, otherwise
// the precheck can approve an exit the real ramp later rejects (or vice
// versa). Both predicates live here so the call sites cannot drift apart.
//
// requireRegionMarks: StraightRampAt demands every corridor cell's work mark
// to belong to {owner, target} at the matching level; the plateau exit
// precheck runs before regions exist, so it only validates levels.
// ============================================================================
bool RandomMapGenerator::RampCorridorFits(int hx, int hy, int nx, int ny,
                                          int half, int highLevel,
                                          int ownerId, int targetId,
                                          bool requireRegionMarks,
                                          const std::vector<int>* projectedLevels) const
{
    if (workCells_ == nullptr)
        return false;
    const int side = size_.workSide;
    for (int t = -half; t <= half; ++t)
    for (int n = -2; n <= 6; ++n)
    {
        const int x = hx + nx * n - ny * t;
        const int y = hy + ny * n + nx * t;
        const MapCell* c = GetCellAt(x, y);
        const int mark = c != nullptr ? workCells_[x + side * y].data[14] : -1;
        const int level = c ? (projectedLevels ? (*projectedLevels)[x + side * y] : c->Level) : -1;
        const bool high = c != nullptr && level == highLevel
            && (!requireRegionMarks || mark == ownerId);
        const bool low = c != nullptr && level == highLevel - 4
            && (!requireRegionMarks || mark == targetId);
        if (c == nullptr || IsPendingPlateauWaterFootprint(x, y) || IsStartClearArea(x,y)
            || (!decorativeTerrain_.empty() && (decorativeTerrain_[x+side*y]&8))
            || !IsPlaceholderTile(c) || IsWaterTile(c)
            || c->SlopeIndex != 0
            || (!high && !low)
            || (t == 0 && (n <= 0 ? !high : !low))
            || (n == -2 && !high) || (n == 6 && !low))
            return false;
    }
    return true;
}

void RandomMapGenerator::RampBuilderBlockRect(int hx, int hy, int nx, int ny,
                                              int half, int& bx, int& by,
                                              int& bw, int& bh) const
{
    // The exact blocks RampBuilder4..7 write (builder5/7 include the port-side
    // expanded edges - see the builders' own comments in MapGenMakingSub.cpp).
    const int span = half * 2;
    if (ny < 0)      { bx = hx - half - 4; by = hy - 8;        bw = span + 9;  bh = 11; }
    else if (ny > 0) { bx = hx - half - 5; by = hy - 2;        bw = span + 10; bh = 13; }
    else if (nx < 0) { bx = hx - 8;        by = hy - half - 4; bw = 11;        bh = span + 9; }
    else             { bx = hx - 2;        by = hy - half - 4; bw = 11;        bh = span + 9; }
}

bool RandomMapGenerator::RampBuilderBorderFits(int x, int y, int w, int h, int high, int low,
    const std::vector<int>* projectedLevels) const
{
    // The tile builders also stamp the interior just outside the surveyed
    // ramp corridor. Keep their full footprint clear of the starting apron.
    if (!startAreaMask_.empty())
        for (int row = y; row < y+h; ++row)
            for (int col = x; col < x+w; ++col)
                if (IsStartClearArea(col,row)) return false;
    // Later ramps must leave the reserved road and its cliff clearance intact.
    for (const auto* reserved : {&highwayTerrainReservation_, &dryHighwayBridgeBanks_}) {
        if (reserved->empty()) continue;
        for (int col = x; col < x+w; ++col) {
            const auto cell = reserved->lower_bound({col,y});
            if (cell != reserved->end() && cell->first == col && cell->second < y+h) return false;
        }
    }
    for (int row = y - 1; row < y + h + 1; ++row)
    for (int col = x - 1; col < x + w + 1; ++col)
    {
        if (col >= x && col < x + w && row >= y && row < y + h) continue;
        const MapCell* c = GetCellAt(col, row);
        if (!c || IsWaterTile(c) || IsShoreTile(c) || IsRampArtCell(c) || c->SlopeIndex) continue;
        const int projected = projectedLevels ? (*projectedLevels)[col + size_.workSide * row] : -1;
        const int level = projected < 0 ? c->Level : projected;
        if (level >= low + 8 || level <= high - 8) return false;
    }
    return true;
}

// Check the terrain actually left by a builder, including routes through its
// footprint. Treating the entire rectangle as deleted rejects valid ramps.
bool RandomMapGenerator::RampHighlandConnected(const std::vector<MapCell*>& required) const
{
    if (required.size() < 2) return true;
    static const int corners[19][4] = {
        {0,0,0,0}, {0,1,1,0}, {0,0,1,1}, {1,0,0,1}, {1,1,0,0},
        {0,0,1,0}, {0,0,0,1}, {1,0,0,0}, {0,1,0,0},
        {0,1,1,1}, {1,0,1,1}, {1,1,0,1}, {1,1,1,0},
        {0,1,2,1}, {1,0,1,2}, {2,1,0,1}, {1,2,1,0}, {0,1,0,1}, {1,0,1,0}
    };
    static const int dx[4]={1,0,-1,0},dy[4]={0,1,0,-1};
    static const int edgeA[4][2]={{1,2},{3,2},{0,3},{0,1}};
    static const int edgeB[4][2]={{0,3},{0,1},{1,2},{3,2}};
    const int side=size_.workSide;
    const auto passable=[&](const MapCell* c) {
        if (!c || IsWaterTile(c) || IsShoreTile(c) || IsCliffFamilyTile(c)
            || IsCliffBackCovered(c) || c->SlopeIndex>=19) return false;
        if (c->SlopeIndex || IsRampArtCell(c)) return true;
        // Low flat placeholders adjacent to a high bank become cliff faces.
        for (int d=0;d<4;++d) {
            const auto*n=GetCellAt(CellX(c)+dx[d],CellY(c)+dy[d]);
            if(n && n->Level==c->Level+4) return false;
        }
        return true;
    };
    std::vector<uint8_t> seen(static_cast<size_t>(side)*side,0);
    int remaining=0;
    for(const auto* c:required) {
        const int at=CellX(c)+side*CellY(c);
        if(!seen[at]){seen[at]=2;++remaining;}
    }
    std::vector<const MapCell*> queue{required.front()};
    if(!passable(queue.front()))return false;
    seen[CellX(queue.front())+side*CellY(queue.front())]=3;
    --remaining;
    if(!remaining)return true;
    for(size_t i=0;i<queue.size();++i) {
        const auto*c=queue[i];const int x=CellX(c),y=CellY(c);
        for(int d=0;d<4;++d) {
            const auto*n=GetCellAt(x+dx[d],y+dy[d]);
            if(!n)continue;
            const int id=CellX(n)+side*CellY(n);
            if((seen[id]&1) || !passable(n))continue;
            bool linked=true;
            for(int k=0;k<2;++k)
                if(c->Level+corners[c->SlopeIndex][edgeA[d][k]]
                    !=n->Level+corners[n->SlopeIndex][edgeB[d][k]])linked=false;
            if(linked) {
                if(seen[id]==2 && --remaining==0)return true;
                seen[id]|=1;queue.push_back(n);
            }
        }
    }
    return remaining==0;
}

// ============================================================================
    // BuildCliffPlateaus - multi-block, multi-level plateaus
//
    // Eligibility snapshot, whole-footprint isolation, per-level commit; the flat ground the
    // vanilla slope pieces need is kept between the levels. Seed ordering and outlines come from
    // a hash of configuration-derived coordinates and never consume rng_.
// ============================================================================
void RandomMapGenerator::NormalizeTerrainDatum()
{
    if (cellSlots_ == nullptr)
        return;
    int shift = baseLevel_;
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const MapCell* cell = it.Next())
        shift = (std::min)(shift, cell->Level);
    if (shift <= 0)
        return;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* cell = it.Next())
        cell->Level -= shift;
    baseLevel_ -= shift;
    ShiftWaterLandformDatums(-shift);
    for (MapRegion* region : regions_)
        if (region != nullptr) region->level -= shift;
    DiagLog("TERRAIN-DATUM shift=%d base=%d", shift, baseLevel_);
}

int RandomMapGenerator::ShapeNoise(int x, int y, int scale, uint32_t seed)
{
    const auto div = [scale](int v) { return v >= 0 ? v / scale : (v + 1) / scale - 1; };
    const int qx = div(x), qy = div(y);
    const int fx = (x - qx * scale) * 256 / scale;
    const int fy = (y - qy * scale) * 256 / scale;
    const auto smooth = [](int t) { return t * t * (768 - 2 * t) / 65536; };
    const int sx = smooth(fx), sy = smooth(fy);
    const auto sample = [seed](int a, int b) { return static_cast<int>(CoordHash(a, b, seed) % 257) - 128; };
    const int a = sample(qx, qy) * (256 - sx) + sample(qx + 1, qy) * sx;
    const int b = sample(qx, qy + 1) * (256 - sx) + sample(qx + 1, qy + 1) * sx;
    return (a * (256 - sy) + b * sy) / 65536;
}

// Both islands and plateaus grow from these bent and branching spines.
// Island budgets can follow a different score contour while the plateau
// continues to use the unit-width outline it was designed against.
std::vector<float> RandomMapGenerator::MassifShapeScores(
    int rx, int ry, int layers, uint32_t seed, MassifProfile profile, int shapeFamily, double spineScale) const
{
    const bool fitAspect = profile != MassifProfile::Plateau;
    const bool coast = profile == MassifProfile::IslandShore;
    struct Node { double x,y,radius;int parent; };
    const int mode = shapeFamily >= 0 ? shapeFamily : static_cast<int>((seed>>6)%8);
    const double span=(std::min)(rx,ry),reach=span-3.0;
    const double thick=(std::min)(reach,layers>1
        ? (std::max)(12.0,span*0.43+layers*1.5) : 6.0+(seed%4));
    const double angle=(seed>>12)%6283/1000.0,cs=std::cos(angle),sn=std::sin(angle);
    const double arm=(std::max)(2.0,reach-thick);
    std::vector<Node> nodes;
    const auto add=[&](double x,double y,double radius,int parent) {
        // On a cramped coast, pull the spine in before growing its fixed
        // land area. The extra land can fill the inside of the bend.
        nodes.push_back({spineScale*(x*cs-y*sn),spineScale*(x*sn+y*cs),radius,parent});
        return static_cast<int>(nodes.size())-1;
    };
    // Shape families only set the broad spine. Every family and terrace
    // receives the same cell-scale displacement below.
    if(mode==0) {
        const double radius=reach*(0.72+(seed>>24)%20/100.0);
        const int root=add(-reach*0.08,0,radius,-1);
        add(reach*0.08,reach*0.06,radius*0.94,root);
    } else if(mode==1) {
        // Keep the flattened family broad, but bend its long spine over
        // several cells instead of offering only a straight capsule.
        const double bend=(seed&1?1.0:-1.0)*arm*(0.20+(seed>>19)%24/100.0);
        const int root=add(-arm,0,thick,-1);
        const int middle=add(-arm*0.12,bend,thick,root);
        add(arm,-bend*0.25,thick*(0.82+(seed>>22)%19/100.0),middle);
    } else if(mode==2) {
        const double sweep=3.6+(seed>>23)%70/100.0;
        const int count=6;int parent=-1;
        for(int i=0;i<count;++i) {
            const double t=-sweep*0.5+sweep*i/(count-1);
            parent=add(arm*std::cos(t),arm*std::sin(t),thick,parent);
        }
    } else if(mode==3 || mode==4 || mode==5) {
        const int root=add(0,0,thick,-1);
        add(-arm,0,thick*0.9,root);add(arm,0,thick*0.9,root);
        const double sign=seed&1?1.0:-1.0;
        add((mode==5?0.45:0.0)*arm,sign*arm,thick*0.9,root);
        if(mode==4)add(0,-sign*arm,thick*0.86,root);
    } else if(mode==6) {
        const double bend=arm*(0.2+(seed>>20)%25/100.0);
        int parent=-1;
        for(int i=0;i<5;++i) {
            const double t=i/4.0,u=(2*t-1)*arm;
            const double v=bend*std::sin(t*4.2+((seed>>25)%7));
            parent=add(u,v,thick*(0.88+0.12*(CoordHash(i,mode,seed)%101)/100.0),parent);
        }
    } else {
        const double width=(std::max)(thick,reach*0.58);
        const int root=add(-reach*0.23,-reach*0.12,width,-1);
        add(reach*0.28,reach*0.18,width*0.85,root);
    }
    double extentX=1,extentY=1;
    for(const auto&n:nodes){extentX=(std::max)(extentX,std::abs(n.x)+n.radius);extentY=(std::max)(extentY,std::abs(n.y)+n.radius);}
    const double axisX = fitAspect ? span/rx : 1.0, axisY = fitAspect ? span/ry : 1.0;
    const double scale = (std::min)(1.0,(std::min)((rx-3.0)*axisX/extentX,(ry-3.0)*axisY/extentY));
    for (auto& node : nodes) { node.x *= scale; node.y *= scale; node.radius *= scale; }
    const int w = 2 * rx + 3, rows = 2 * ry + 3;
    std::vector<float> scores(static_cast<size_t>(w) * rows, 1e6f);
    const int wave = fitAspect ? (std::max)(14,static_cast<int>(span/2)) : 9;
    const int amp = fitAspect ? (std::max)(3,static_cast<int>(span/(coast ? 4 : 5))) : 3;
    for (int dy = -ry; dy <= ry; ++dy)
    for (int dx = -rx; dx <= rx; ++dx)
    {
        const auto warp = [&](uint32_t broadSeed, uint32_t fineSeed) -> double {
            const int broad = amp*ShapeNoise(dx,dy,wave,broadSeed);
            const int grain = ShapeNoise(dx,dy,4,fineSeed);
            // The shore keeps two thirds of the old fine displacement.
            // Keep the broad displacement continuous across the contour.
            return coast ? (3*broad+4*grain)/384.0 : (broad+2*grain)/128;
        };
        const double u = axisX*(dx+warp(seed,seed ^ 0x35A1u));
        const double v = axisY*(dy+warp(seed ^ 0x51C7u,seed ^ 0x9E37u));
        float score = 1e6f;
        for (const auto& node : nodes) {
            const auto& from = node.parent < 0 ? node : nodes[node.parent];
            const double ax = node.x-from.x, ay = node.y-from.y, length2 = ax*ax+ay*ay;
            const double t = length2 ? (std::max)(0.0,(std::min)(1.0,((u-from.x)*ax+(v-from.y)*ay)/length2)) : 0;
            const double px = u-from.x-ax*t, py = v-from.y-ay*t;
            const double radius = from.radius*(1-t)+node.radius*t;
            const double distance = px*px+py*py;
            // Preserve the ordinary cliff height mask's exact cutoff.
            if (!fitAspect) {
                if (distance <= radius*radius) { score = 0; break; }
                continue;
            }
            score = (std::min)(score,static_cast<float>(distance/(radius*radius)));
        }
        scores[dx + rx + 1 + (dy + ry + 1) * w] = score;
    }
    return scores;
}

std::vector<int> RandomMapGenerator::PlateauContour(int rx, int ry, int layers, uint32_t seed) const
{
    const auto scores = MassifShapeScores(rx,ry,layers,seed,MassifProfile::Plateau);
    const int w = 2 * rx + 3, rows = 2 * ry + 3;
    std::vector<int> distance(scores.size());
    std::transform(scores.begin(),scores.end(),distance.begin(),[&](float score) {
        return score == 0 ? w+rows : 0;
    });
    for (int y = 1; y < rows - 1; ++y)
    for (int x = 1; x < w - 1; ++x)
    {
        int& d = distance[x + y * w];
        if (d) d = (std::min)(d, (std::min)(3 + (std::min)(distance[x - 1 + y * w],
            distance[x + (y - 1) * w]), 4 + (std::min)(distance[x - 1 + (y - 1) * w],
            distance[x + 1 + (y - 1) * w])));
    }
    for (int y = rows - 2; y > 0; --y)
    for (int x = w - 2; x > 0; --x)
    {
        int& d = distance[x + y * w];
        if (d) d = (std::min)(d, (std::min)(3 + (std::min)(distance[x + 1 + y * w],
            distance[x + (y + 1) * w]), 4 + (std::min)(distance[x + 1 + (y + 1) * w],
            distance[x - 1 + (y + 1) * w])));
    }
    return distance;
}

std::vector<int> RandomMapGenerator::PlateauElevations(const std::vector<int>& distance,
    int rx, int ry, int layers, int base, uint32_t seed, bool basin, std::vector<CellStruct>* frontOpenings) const
{
    const int w = 2 * rx + 3;
    std::vector<int> levels(distance.size(), -1);
    const int rows = 2 * ry + 3;
    for (size_t i = 0; i < distance.size(); ++i)
        if (distance[i]) levels[i] = base + 4;
    if (basin)
    {
        const double angle=(seed>>12)%6283/1000.0;
        const double shift=(std::min)(rx,ry)*(0.12+(seed>>20)%28/100.0);
        const int ox=static_cast<int>(std::round(std::cos(angle)*shift));
        const int oy=static_cast<int>(std::round(std::sin(angle)*shift));
        const int rim=seed&2?6:12;
        int maximumDepth=0;
        for(int y=1;y<rows-1;++y)for(int x=1;x<w-1;++x) {
            if(distance[x+y*w]<rim)continue;
            const int px=(std::max)(0,(std::min)(w-1,x+ox));
            const int py=(std::max)(0,(std::min)(rows-1,y+oy));
            maximumDepth=(std::max)(maximumDepth,distance[px+py*w]);
        }
        const int descending=(std::min)(layers,1+base/4);
        const int spacing=(std::max)(12,(std::min)(27,(maximumDepth-12)/(descending+1)));
        for (int dy = -ry; dy <= ry; ++dy)
        for (int dx = -rx; dx <= rx; ++dx)
        {
            const int i = dx + rx + 1 + (dy + ry + 1) * w;
            if (!distance[i]) continue;
            const int px = (std::max)(0, (std::min)(w - 1, dx + rx + 1 + ox));
            const int py = (std::max)(0, (std::min)(rows - 1, dy + ry + 1 + oy));
            const int depth = distance[i] < rim ? 0 : distance[px + py * w]
                + 3 * ShapeNoise(dx, dy, 9, seed ^ 0x9E37u) / 128;
            levels[i] = (std::max)(0, base + 4
                - 4 * (std::min)(layers, (std::max)(0, (depth - 12) / spacing)));
        }
        return levels;
    }
    std::vector<int> support = distance;
    for (int layer = 1; layer < layers && base + 4 * (layer + 1) <= kMaxTerrainLevel; ++layer)
    {
        struct Summit { int x, y, depth; uint32_t rank; };
        std::vector<Summit> centers;
        const uint32_t salt = CoordHash(layer, layers, seed ^ 0x314Du);
        int maximumDepth=0;
        for(int depth:support)maximumDepth=(std::max)(maximumDepth,depth);
        const double angle=(salt>>12)%6283/1000.0;
        const double directionX=std::cos(angle),directionY=std::sin(angle);
        const bool eccentric=(salt&3)!=0;
        for (int y = 3; y < rows - 3; y += 3)
        for (int x = 3; x < w - 3; x += 3)
            if (support[x + y * w] >= 21)
                centers.push_back({x, y, support[x + y * w], CoordHash(x, y, salt)});
        std::sort(centers.begin(), centers.end(), [&](const Summit& a, const Summit& b) {
            // A random direction biases the main summit toward one shoulder.
            // Its footprint is clipped by native support, so a large summit
            // can approach an outer wall without forcing its centre inward.
            const double da=(a.x-w*0.5)*directionX+(a.y-rows*0.5)*directionY;
            const double db=(b.x-w*0.5)*directionX+(b.y-rows*0.5)*directionY;
            const double ar=a.rank%101/100.0+(eccentric?-da:0.0)*0.10;
            const double br=b.rank%101/100.0+(eccentric?-db:0.0)*0.10;
            return ar!=br?ar<br:a.rank<b.rank;
        });
        // A front face can use two cells on the shelf below it. The shelf's
        // own crest uses another cell. Keep one plain cell between these
        // native footprints, including at diagonal corners of the parent.
        constexpr int shelfWidth = 4;
        std::vector<uint8_t> clearRow(support.size(), 0), clearShelf(support.size(), 0);
        for (int y = 0; y < rows; ++y)
        {
            int run = 0;
            for (int x = 0; x < w; ++x)
            {
                run = support[x + y * w] ? run + 1 : 0;
                if (run >= 2 * shelfWidth + 1)
                    clearRow[x - shelfWidth + y * w] = 1;
            }
        }
        for (int x = shelfWidth; x < w - shelfWidth; ++x)
        {
            int run = 0;
            for (int y = 0; y < rows; ++y)
            {
                run = clearRow[x + y * w] ? run + 1 : 0;
                if (run >= 2 * shelfWidth + 1)
                    clearShelf[x + (y - shelfWidth) * w] = 1;
            }
        }
        std::vector<int> next(distance.size(), 0);
        // Sample an area share, not a fixed summit radius. Large upper planes
        // may approach the outer wall; one broad open bay reserves the lower
        // shelf for both native ramp kits and their connecting walkable land.
        const int share=25+static_cast<int>((salt>>16)%56);
        if(share>=40) {
            struct UpperCell {int index;double score;};std::vector<UpperCell> available;
            int parentArea=0;for(int depth:support)parentArea+=depth>0;
            const bool alongX = std::abs(directionX) >= std::abs(directionY);
            const int nx = alongX ? (directionX > 0 ? 1 : -1) : 0;
            const int ny = alongX ? 0 : (directionY > 0 ? 1 : -1);
            const auto indexAt = [&](int along, int across) {
                const int x = w / 2 + along * nx - across * ny;
                const int y = rows / 2 + along * ny + across * nx;
                return x > 0 && x < w - 1 && y > 0 && y < rows - 1 ? x + y * w : -1;
            };
            // Measure one full low apron on the parent terrace. The ramp
            // builders with an eight-cell span use up to ten cells across
            // either shoulder and nine (eleven for +Y) in front with the rim.
            constexpr int mouthHalfWidth = 10;
            int front = -1;
            if ((salt >> 6) & 1) {
                for (int n = 0; n <= (std::max)(rx, ry); ++n) {
                    bool clear = true;
                    for (int t = -mouthHalfWidth; t <= mouthHalfWidth && clear; ++t) {
                        const int index = indexAt(n, t);
                        clear = index >= 0 && support[index] > 0;
                    }
                    if (!clear) break;
                    front = n;
                }
            }
            const int lip = front - (ny > 0 ? 11 : 9);
            bool shallow = lip >= 5;
            for (int n = lip - 3; n <= lip && shallow; ++n)
                for (int t = -5; t <= 5 && shallow; ++t) {
                    const int index = indexAt(n, t);
                    shallow = index >= 0 && clearShelf[index];
                }
            int crestCells = 0;
            double extent=1;
            for(int y=1;y<rows-1;++y)for(int x=1;x<w-1;++x)if(support[x+y*w])
                extent=(std::max)(extent,(x-w*.5)*directionX+(y-rows*.5)*directionY);
            for(int y=1;y<rows-1;++y)for(int x=1;x<w-1;++x) {
                const int index = x + y * w;
                if (!clearShelf[index]) continue;
                const double along=(x-w*.5)*directionX+(y-rows*.5)*directionY;
                const double across=-(x-w*.5)*directionY+(y-rows*.5)*directionX;
                if (shallow) {
                    const int forward = (x - w / 2) * nx + (y - rows / 2) * ny;
                    const int lateral = std::abs((y - rows / 2) * nx - (x - w / 2) * ny);
                    if (forward > lip && lateral <= mouthHalfWidth) continue;
                    if (forward >= lip - 3 && forward <= lip && lateral <= 5) {
                        next[index] = w + rows;
                        ++crestCells;
                        continue;
                    }
                } else if (along>extent*.12 && std::abs(across)<6.0) continue;
                const double score=support[index]+along*.50+ShapeNoise(x,y,9,salt)/48.0;
                available.push_back({index,score});
            }
            std::sort(available.begin(),available.end(),[](const UpperCell&a,const UpperCell&b){
                return a.score!=b.score?a.score>b.score:a.index<b.index;
            });
            const size_t count=(std::min)(available.size(),static_cast<size_t>((std::max)(0,parentArea*share/100-crestCells)));
            for(size_t i=0;i<count;++i)next[available[i].index]=w+rows;
            // Keep a single connected upper plane; peripheral noise must not
            // produce isolated raised pixels or consume a separate ramp.
            std::vector<int> largest;std::vector<uint8_t> visited(next.size(),0);
            for(size_t i=0;i<next.size();++i)if(next[i] && !visited[i]) {
                std::vector<int> group{static_cast<int>(i)};visited[i]=1;
                for(size_t q=0;q<group.size();++q)for(int delta:{1,-1,w,-w}) {
                    const int at=group[q]+delta;
                    if(at>=0 && at<static_cast<int>(next.size()) && next[at] && !visited[at]){visited[at]=1;group.push_back(at);}
                }
                if(group.size()>largest.size())largest=std::move(group);
            }
            std::fill(next.begin(),next.end(),0);
            for(int index:largest)next[index]=w+rows;
            if (shallow && frontOpenings && next[indexAt(lip, 0)])
                frontOpenings->push_back({static_cast<int16_t>(lip * nx), static_cast<int16_t>(lip * ny)});
        }
        const int target = share>=40?0:1 + static_cast<int>((salt >> 16) % 3);
        int made = std::any_of(next.begin(),next.end(),[](int d){return d>0;})?1:0;
        for (const Summit& center : centers)
        {
            if (made >= target) break;
            const int cap = made == 0 && layer + 1 < layers ? 30
                : 7 + static_cast<int>((center.rank >> 8) % 6);
            const int radius = (std::min)(cap, maximumDepth / 3 - 2);
            if (radius < 6 || next[center.x + center.y * w]) continue;
            const auto ridge=PlateauContour(radius,radius,layers-layer,center.rank);
            const int ridgeWidth=2*radius+3;
            const int minimumGap=eccentric && made==0?6:9+static_cast<int>((salt>>20)%10);
            std::vector<int> footprint;
            bool safe = true;
            for (int y = -radius - 1; y <= radius + 1 && safe; ++y)
            for (int x = -radius - 1; x <= radius + 1; ++x)
            {
                if(!ridge[x+radius+1+(y+radius+1)*ridgeWidth])continue;
                const int px = center.x + x, py = center.y + y;
                if (px <= 0 || px >= w - 1 || py <= 0 || py >= rows - 1) { safe = false; break; }
                const int index = px + py * w;
                if (!clearShelf[index] || support[index] < minimumGap) continue;
                for (int by = -4; by <= 4 && safe; ++by)
                for (int bx = -4; bx <= 4; ++bx)
                {
                    const int xx = px + bx, yy = py + by;
                    if (xx > 0 && xx < w - 1 && yy > 0 && yy < rows - 1
                        && next[xx + yy * w]) { safe = false; break; }
                }
                if (!safe) break;
                footprint.push_back(index);
            }
            if (!safe || footprint.empty()) continue;
            const bool pit = layer == 1 && made > 0 && (center.rank % 5 == 0);
            for (int index : footprint)
            {
                if (pit) {
                    levels[index] = base;
                    const int px = index % w, py = index / w;
                    for (int y = py - shelfWidth; y <= py + shelfWidth; ++y)
                        for (int x = px - shelfWidth; x <= px + shelfWidth; ++x)
                            clearShelf[x + y * w] = 0;
                } else {
                    next[index] = w + rows;
                }
            }
            ++made;
        }
        if (!made) break;
        for (size_t i = 0; i < next.size(); ++i)
            if (next[i]) levels[i] = base + 4 * (layer + 1);
        for (int y = 1; y < rows - 1; ++y)
        for (int x = 1; x < w - 1; ++x)
        {
            int& d = next[x + y * w];
            if (d) d = (std::min)(d, 3 + (std::min)(next[x - 1 + y * w], next[x + (y - 1) * w]));
        }
        for (int y = rows - 2; y > 0; --y)
        for (int x = w - 2; x > 0; --x)
        {
            int& d = next[x + y * w];
            if (d) d = (std::min)(d, 3 + (std::min)(next[x + 1 + y * w], next[x + (y + 1) * w]));
        }
        support.swap(next);
    }
    return levels;
}

bool RandomMapGenerator::BuildCliffPlateaus(bool allowBentBanks, bool reuseWaterContacts)
{
    MapGenTiming::Steps timing("plateaus", regionStageAttempt_);
    generatedBasins_ = 0;
    generatedNetworks_ = 0;
    ordinaryPlateauCells_.clear();
    plannedCliffExits_.clear();
    plannedRiverbankExits_ = 0;
    placedRiverbankExits_ = 0;
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return false;

    const int terraces = (std::max)(1, (std::min)(globalOptions_.cliffTerraces, 3));
    // Cliff density (0..100, default 50) plus area scaling: with a 90x90 visible area and
    // cliffDensity=50 the base count of cliffMassifs is kept; larger maps get proportionally
    // more (180x180 about 4x), maps no bigger than 90x90 never drop below the base count.
    // 0 = no plateau at all (MakeRegions also skips the whole cliff chain).
    int density = globalOptions_.cliffDensity;
    if (density < 0) density = 0;
    if (density > 100) density = 100;
    const int64_t area = static_cast<int64_t>(size_.width) * size_.height;
    const int areaScale = static_cast<int>(
        (std::max)(int64_t{ 1 }, area / 8100));
    const int baseline = (std::max)(1, (std::min)(globalOptions_.cliffMassifs, 6));
    int want = density <= 0 ? 0
        : baseline * areaScale * density / 50;
    if (density > 0)
    {
        if (want < 1) want = 1;
        if (want > 24) want = 24;
    }
    if (want <= 0)
    {
        DiagLog("PLATEAU disabled (cliffDensity=0)");
        return false;
    }
    const uint32_t salt = CoordHash(static_cast<int>(config_.mapRngSeed),
                                   globalOptions_.seed04C, 0x9A3Du);
    const int side = size_.workSide;
    std::vector<uint8_t> usable(static_cast<size_t>(side) * side, 0);
    std::vector<int> coastLimits(usable.size(), kMaxTerrainLevel + 1);
    struct ScopedCoastCache
    {
        std::vector<int>*& target;
        std::vector<int>* previous;
        ~ScopedCoastCache() { target = previous; }
    } coastCache{coastalCliffLimitCache_, coastalCliffLimitCache_};
    coastalCliffLimitCache_ = &coastLimits;
    const int prefixSide = slotStride_ + 1;
    const auto makePrefix = [&](int base, bool requireUsable, bool allowGreen = false) {
        std::vector<int> prefix(static_cast<size_t>(prefixSide) * (slotRows_ + 1), 0);
        for (int y = 0; y < slotRows_; ++y)
        {
            int row = 0;
            for (int x = 0; x < slotStride_; ++x)
            {
                const MapCell* cell = GetCellAt(x, y);
                row += !cell || cell->Level != base
                    || (requireUsable && ((!IsPlaceholderTile(cell) && !(allowGreen && IsGreenGroundTile(cell)))
                        || IsWaterTile(cell) || cell->SlopeIndex != 0 || cell->OverlayTypeIndex >= 0
                        || IsReservedTerrainCorridor(x,y) || highwayTerrainReservation_.count({x,y}) || dryHighwayBridgeBanks_.count({x,y})));
                prefix[x + 1 + (y + 1) * prefixSide] = row + prefix[x + 1 + y * prefixSide];
            }
        }
        return prefix;
    };
    const auto windowClear = [&](const std::vector<int>& prefix, int x, int y, int radius) {
        const int x0 = x - radius, y0 = y - radius;
        const int x1 = x + radius + 1, y1 = y + radius + 1;
        return x0 >= 0 && y0 >= 0 && x1 <= slotStride_ && y1 <= slotRows_
            && prefix[x1 + y1 * prefixSide] - prefix[x0 + y1 * prefixSide]
                - prefix[x1 + y0 * prefixSide] + prefix[x0 + y0 * prefixSide] == 0;
    };
    std::map<int, std::vector<int>> qualificationPrefixes;
    std::map<int, std::vector<int>> levelPrefixes, greenPrefixes;
    std::vector<PlateauCandidate> candidates, coastCandidates;
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* c = it.Next())
    {
        if ((!IsPlaceholderTile(c) && !IsGreenGroundTile(c)) || IsWaterTile(c)
            || c->SlopeIndex != 0 || c->OverlayTypeIndex >= 0) continue;
        const int x = CellX(c), y = CellY(c);
        const PlateauCandidate candidate{x, y, c->Level, CoordHash(x, y, salt)};
        auto prefix = qualificationPrefixes.find(c->Level);
        if (prefix == qualificationPrefixes.end())
            prefix = qualificationPrefixes.emplace(c->Level, makePrefix(c->Level, true)).first;
        if (windowClear(prefix->second, x, y, 3)) {
            usable[x + side * y] = 1;
            candidates.push_back(candidate);
            coastCandidates.push_back(candidate);
        } else if (waterAmount_ && !regionStageAttempt_) {
            // Water shaping may already have filled some otherwise dry cells
            // with green art. The coast transaction can own those cells too.
            auto green = greenPrefixes.find(c->Level);
            if (green == greenPrefixes.end())
                green = greenPrefixes.emplace(c->Level, makePrefix(c->Level, true, true)).first;
            if (windowClear(green->second, x, y, 3)) coastCandidates.push_back(candidate);
        }
    }
    // Fit the shoreline variants of the same qualified dry candidates before
    // choosing the disjoint, entirely inland contours.
    timing.Mark("qualify-sites");
    if (reuseWaterContacts && !ReuseRegionWaterContacts()) return false;
    const int waterContacts = reuseWaterContacts ? static_cast<int>(plateauWaterContacts_.size())
        : BuildPlateauWaterContacts(want, salt, coastCandidates, allowBentBanks);
    timing.Mark(reuseWaterContacts ? "reuse-water-contacts" : "fit-water-contacts");
    // At high water the shoreline allowance can grow without using up
    // the dry massifs that will connect to the backs of those cliffs.
    const bool highWater = waterAmount_ >= 70;
    const int dryQuota = (std::max)(want - waterContacts, highWater && waterContacts ? (want + 1) / 2 : 0);
    if (waterContacts) ordinaryPlateauCells_.resize(usable.size(), 0);
    ordinaryFusionShoulders_.clear();
    for (const auto& contact : plateauWaterContacts_) {
        int depth = 0;
        for (const auto& edit : contact.edits) {
            if (edit.result.tile != clearTileIndex_ || edit.result.level != contact.datum + 4) continue;
            depth = (std::max)(depth, (contact.shore.first - edit.at.first) * contact.intoX
                          + (contact.shore.second - edit.at.second) * contact.intoY);
        }
        if (depth < 8) continue;
        // Leave room for the ordinary land wall to approach the dry return.
        // Required ramps can still cross this shoulder if other exits fail.
        ordinaryFusionShoulders_.push_back({contact.shore.first - depth * contact.intoX,
            contact.shore.second - depth * contact.intoY, contact.intoX, contact.intoY,
            contact.datum + 4, (std::max)(9, contact.bankSpan / 2 + 3), contact.river < 0});
    }
    // If only one bank fits, the normal inland massifs still need a chance
    // to occupy its dry return before the ordinary candidate budget is used.
    const auto bankApproach = [&](const PlateauCandidate& c, const OrdinaryFusionShoulder& shoulder) {
        if (c.base + 4 != shoulder.level) return 1000;
        const int dx = c.x - shoulder.x, dy = c.y - shoulder.y;
        const int depth = -dx * shoulder.intoX - dy * shoulder.intoY;
        const int tangent = std::abs(shoulder.intoX ? dy : dx);
        if (depth < 8 || depth > 24 || tangent > shoulder.halfWidth + 6) return 1000;
        return 2 * tangent + std::abs(depth - 14);
    };
    // On a paired reach, an ordinary massif can meet the end of a bank
    // along the river when there is insufficient width behind that bank.
    const auto flankApproach = [&](const PlateauCandidate& c, const OrdinaryFusionShoulder& shoulder) {
        if (shoulder.lake || c.base + 4 != shoulder.level) return 1000;
        const int dx = c.x - shoulder.x, dy = c.y - shoulder.y;
        const int depth = -dx * shoulder.intoX - dy * shoulder.intoY;
        const int tangent = std::abs(shoulder.intoX ? dy : dx);
        if (depth < -9 || depth > 15 || tangent < shoulder.halfWidth + 8 || tangent > shoulder.halfWidth + 25)
            return 1000;
        return std::abs(depth + 1) + std::abs(tangent - shoulder.halfWidth - 14);
    };
    const auto fusionApproach = [&](const PlateauCandidate& c) {
        int score = ordinaryFusionShoulders_.empty() ? 1000 : bankApproach(c, ordinaryFusionShoulders_.front());
        for (const auto& shoulder : ordinaryFusionShoulders_) {
            if (highWater && !shoulder.lake)
                score = (std::min)(score, bankApproach(c, shoulder));
            if (!shoulder.lake || c.base + 4 != shoulder.level) continue;
            const int dx = c.x - shoulder.x, dy = c.y - shoulder.y;
            const int depth = -dx * shoulder.intoX - dy * shoulder.intoY;
            const int tangent = std::abs(shoulder.intoX ? dy : dx);
            if (depth >= 11 && depth <= 29 && tangent <= shoulder.halfWidth)
                score = (std::min)(score, std::abs(depth - 17) + 2 * tangent);
        }
        return score;
    };
    std::sort(candidates.begin(), candidates.end(), [&](const PlateauCandidate& a, const PlateauCandidate& b) {
        const int approachA = fusionApproach(a), approachB = fusionApproach(b);
        if (approachA != approachB) return approachA < approachB;
        if (a.rank != b.rank) return a.rank < b.rank;
        if (a.y != b.y) return a.y < b.y;
        return a.x < b.x;
    });
    std::vector<PlateauCandidate> flankCandidates;
    if (plateauWaterContacts_.size() >= 2) {
        const auto bestFlank = [&](const PlateauCandidate& c) {
            int score = 1000;
            for (const auto& shoulder : ordinaryFusionShoulders_)
                score = (std::min)(score, flankApproach(c, shoulder));
            return score;
        };
        for (const auto& c : candidates) if (bestFlank(c) < 1000) flankCandidates.push_back(c);
        std::stable_sort(flankCandidates.begin(), flankCandidates.end(), [&](const auto& a, const auto& b) {
            return bestFlank(a) < bestFlank(b);
        });
    }
    const int bucketSide = (side + 3) / 4;
    std::vector<uint8_t> bucketCounts(static_cast<size_t>(bucketSide) * bucketSide, 0);
    size_t candidateCount = 0;
    for (const PlateauCandidate& candidate : candidates)
    {
        if (IsPlateauWaterContactCell(candidate.x, candidate.y)) {
            usable[candidate.x + side * candidate.y] = 0;
            continue;
        }
        auto& count = bucketCounts[candidate.x / 4 + bucketSide * (candidate.y / 4)];
        if (count >= 1) continue;
        ++count;
        candidates[candidateCount++] = candidate;
    }
    candidates.resize(candidateCount);

    struct Massif { int x, y, rx, ry; };
    std::vector<Massif> placed;
    int raised = 0;
    int basinWidth = 0, basinLayout = 0, basinExit = 0;
    // Level-staircase generalisation: the all-level block takes about 1/4, each middle level
    // about 1/6, and single-level blocks fill the rest. With a small want it degrades to the old
    // behaviour (1 all-level + 1 mid-level + single-level fill).
    std::vector<int> tierQuota(terraces + 1, 0);
    std::vector<int> tierPlaced(terraces + 1, 0);
    tierQuota[terraces] = (std::max)(1, want / 4);
    for (int tier = 2; tier < terraces; ++tier)
        tierQuota[tier] = (std::max)(1, want / 6);
    tierQuota[1] = dryQuota;
    std::vector<int> contourAttempts(terraces + 2, 0);
    constexpr int kContourBudgetPerPass = 256;
    int refits = 0;
    for (int pass = terraces + 1; pass >= 0
         && static_cast<int>(placed.size()) < dryQuota; --pass)
    for (const PlateauCandidate& c : pass == 0 ? flankCandidates : candidates)
    {
        const bool flank = pass == 0;
        const bool basin = pass > terraces;
        if (flank && std::none_of(ordinaryFusionShoulders_.begin(), ordinaryFusionShoulders_.end(),
            [&](const OrdinaryFusionShoulder& shoulder) {
                if (flankApproach(c, shoulder) >= 1000) return false;
                return std::none_of(placed.begin(), placed.end(), [&](const Massif& massif) {
                    const int dx = massif.x - shoulder.x, dy = massif.y - shoulder.y;
                    return -dx * shoulder.intoX - dy * shoulder.intoY >= -2 && std::abs(dx) + std::abs(dy) <= 36;
                });
            })) continue;
        if (static_cast<int>(placed.size()) >= dryQuota
            || (basin ? generatedBasins_ >= (salt % 3 == 0 ? 1 : 0)
                      : !flank && tierPlaced[pass] >= tierQuota[pass]))
            break;
        const uint32_t h = CoordHash(c.x, c.y, salt ^ 0x51C7u);
        const int layers = basin ? (std::min)(terraces, 1 + c.base / 4) : (std::max)(1, pass);
        if (c.base < 0 || c.base + 4 * layers > kMaxTerrainLevel)
            continue;
        const bool broad = !basin && (layers > 1 || ((h >> 20) % 4 == 0));
        const int radius = basin ? 26 + (layers - 1) * 8 + static_cast<int>(h % 5)
            : broad ? 30 + (layers - 1) * 7 + static_cast<int>(h % 12)
            : 12 + static_cast<int>(h % 12);
        const bool bankShoulder = !basin && layers == 1 && (flank || fusionApproach(c) < 1000);
        const int minRadius = bankShoulder ? 11 : 12;
        for (int fit = 0; fit < (bankShoulder ? 4 : 3); ++fit)
        {
        const int rx = (std::max)(minRadius, (radius + (broad ? static_cast<int>((h >> 8) % 18) : 0)) * (4 - fit) / 4);
        const int ry = (std::max)(minRadius, (radius + static_cast<int>((h >> 16) % 4)) * (4 - fit) / 4);
        bool clear = true;
        if (!usable[c.x + side * c.y] || GetCellAt(c.x, c.y)->Level != c.base)
            continue;
        const int w = 2 * rx + 3, rows = 2 * ry + 3;
        const uint32_t shapeSeed = basin ? (h & ~(3u << 6)) : h;
        if (contourAttempts[pass] >= kContourBudgetPerPass) break;
        ++contourAttempts[pass];
        std::vector<int> distance = PlateauContour(rx, ry, layers, shapeSeed);
        auto levelPrefix = levelPrefixes.find(c.base);
        if (levelPrefix == levelPrefixes.end())
            levelPrefix = levelPrefixes.emplace(c.base, makePrefix(c.base, false)).first;
        for (int dy = -ry; dy <= ry && clear; ++dy)
        for (int dx = -rx; dx <= rx && clear; ++dx)
        {
            auto& depth = distance[dx + rx + 1 + (dy + ry + 1) * w];
            if (!depth) continue;
            const int x = c.x + dx, y = c.y + dy;
            const auto* cell = GetCellAt(x, y);
            const bool dryShoulder = cell && bankShoulder && IsPlaceholderTile(cell) && cell->Level == c.base
                && !IsPlateauWaterContactCell(x, y) && cell->SlopeIndex == 0 && cell->OverlayTypeIndex < 0;
            // A base has its own flat shoulder. Reject an overlapping
            // contour before trying to fit it around a large protected hole.
            if (IsReservedTerrainCorridor(x,y)) { clear = false; break; }
            // A successful coastal refit can claim new cells after the
            // ordinary plateau candidates were qualified.
            if (cell && !IsPendingPlateauWaterFootprint(x, y) && !dryHighwayBridgeBanks_.count({x,y})
                && (usable[x + side * y] || dryShoulder) && windowClear(levelPrefix->second, x, y, 2)
                && CoastalCliffLevelLimit(x, y) >= c.base + 4) continue;
            // Retain the dry part of a massif beside a river instead of
            // discarding its entire broad contour at the first coastal cell.
            // The coast limit still leaves the native shore/joint clearance.
            bool coastal = cell && cell->Level == c.base
                && (IsWaterTile(cell) || IsShoreTile(cell) || IsPlateauWaterContactCell(x, y)
                    || CoastalCliffLevelLimit(x, y) < c.base + 4);
            if (!coastal && cell && cell->Level == c.base) {
                for (int yy = -3; yy <= 3 && !coastal; ++yy) for (int xx = -3; xx <= 3; ++xx) {
                    const auto* nearbyCell = GetCellAt(x + xx, y + yy);
                    if (nearbyCell && (IsWaterTile(nearbyCell) || IsShoreTile(nearbyCell))) { coastal = true; break; }
                }
            }
            if (bankShoulder || (layers == 1 && coastal)) depth = 0;
            else { clear = false; break; }
        }
        if (!clear) continue;
        int highestLayer = 0;
        std::vector<std::pair<MapCell*, int>> original;
        std::vector<std::pair<MapCell*, int>> proposed;
        std::vector<CellStruct> frontOpenings;
        const auto elevations = PlateauElevations(distance, rx, ry, layers, c.base, h, basin, &frontOpenings);
        for (int dy = -ry; dy <= ry; ++dy)
        for (int dx = -rx; dx <= rx; ++dx)
        {
            const int level = elevations[dx + rx + 1 + (dy + ry + 1) * w];
            if (level < 0) continue;
            MapCell* cell = GetCellAt(c.x + dx, c.y + dy);
            original.emplace_back(cell, cell->Level);
            proposed.emplace_back(cell, level);
            highestLayer = (std::max)(highestLayer, (level - c.base) / 4);
        }
        if (!RepairCliffLayout(proposed)) { if (basin) ++basinLayout; continue; }
        if (proposed.size() < 75) continue; // ReseedRegions would erase the shoulder.
        if (!PlateauWidthFits(proposed)) { if (basin) ++basinWidth; continue; }
        // A recovery retains the original native coast. The later fusion
        // pass may still connect it to a dry contour after both are assembled.
        if (bankShoulder && !reuseWaterContacts && refits < 2) {
            size_t target = 0;
            int best = 1000;
            for (size_t i = 0; i < plateauWaterContacts_.size(); ++i) {
                const auto& contact = plateauWaterContacts_[i];
                if (!contact.ordinaryWall.empty() || contact.waterwardArc.empty()) continue;
                const int offset = (contact.core.first - c.x) * contact.intoX + (contact.core.second - c.y) * contact.intoY;
                if (offset < -2) continue;
                const int rank = std::abs(contact.core.first - c.x) + std::abs(contact.core.second - c.y);
                if (rank < best) { best = rank; target = i; }
            }
            if (best < 1000) {
                ++refits;
                if (RefitPlateauWaterContact(c, proposed, target)) {
                    placed.push_back({c.x, c.y, rx, ry});
                    break;
                }
            }
        }
        original.clear();
        for (const auto& item : proposed)
        {
            original.emplace_back(item.first, item.first->Level);
            item.first->Level = item.second;
        }
        const auto plannedFront = [&](const MapCell* cell) {
            return std::any_of(frontOpenings.begin(), frontOpenings.end(), [&](CellStruct at) {
                return CellX(cell) == c.x + at.X && CellY(cell) == c.y + at.Y && cell->Level > c.base + 4;
            });
        };
        if (!frontOpenings.empty())
            std::stable_partition(original.begin(), original.end(), [&](const auto& item) { return plannedFront(item.first); });
        std::vector<uint8_t> seen(static_cast<size_t>(w) * rows, 0);
        std::vector<CellStruct> exits;
        bool hasExits = true;
        for (const auto& saved : original)
        {
            if (!hasExits) break;
            MapCell* start = saved.first;
            const int startIndex = CellX(start)-c.x+rx+1 + (CellY(start)-c.y+ry+1)*w;
            if (seen[startIndex]) continue;
            std::vector<MapCell*> component{start};
            seen[startIndex] = 1;
            bool exit = false;
            bool foundFallback = false;
            CellStruct fallback{};
            for (size_t i=0; i<component.size(); ++i)
            {
                MapCell* cell=component[i];
                const int x=CellX(cell), y=CellY(cell), high=cell->Level;
                for (int dir=0; dir<8; dir+=2)
                {
                    const int nx=kDirX[dir], ny=kDirY[dir];
                    MapCell* neighbor=GetCellAt(x+nx,y+ny);
                    if (neighbor && neighbor->Level==high && std::abs(x+nx-c.x)<=rx && std::abs(y+ny-c.y)<=ry)
                    {
                        const int index=x+nx-c.x+rx+1 + (y+ny-c.y+ry+1)*w;
                        if (!seen[index]) { seen[index]=1; component.push_back(neighbor); }
                    }
                    if (exit || !neighbor || std::abs(neighbor->Level - high) != 4) continue;
                    const bool descending = neighbor->Level < high;
                    if (!descending && !basin && high > c.base) continue;
                    const int hx = descending ? x : x + nx;
                    const int hy = descending ? y : y + ny;
                    const int ex = descending ? nx : -nx;
                    const int ey = descending ? ny : -ny;
                    const int top = (std::max)(high, neighbor->Level);
                    const bool nearFusion = IsOrdinaryFusionShoulder(hx, hy, top);
                    if (nearFusion && foundFallback) continue;
                    bool valid = false;
                    for (int half = 4; half >= (bankShoulder ? 2 : 4) && !valid; --half)
                    {
                        if (!RampCorridorFits(hx, hy, ex, ey, half, top, -1, -1, false)) continue;
                        int bx=0, by=0, bw=0, bh=0;
                        RampBuilderBlockRect(hx, hy, ex, ey, half, bx, by, bw, bh);
                        valid = RampBuilderBorderFits(bx, by, bw, bh, top, top - 4);
                        for (int yy=by; yy<by+bh && valid; ++yy)
                        for (int xx=bx; xx<bx+bw; ++xx)
                        {
                            const MapCell* p=GetCellAt(xx,yy);
                            if (!p || !IsPlaceholderTile(p) || IsWaterTile(p)
                                || !IsWithinUsableArea(CellStruct{static_cast<int16_t>(xx), static_cast<int16_t>(yy)}, true)
                                || (p->Level!=top && p->Level!=top-4)) { valid=false; break; }
                        }
                    }
                    if (!valid) continue;
                    const CellStruct anchor{static_cast<int16_t>(hx), static_cast<int16_t>(hy)};
                    if (nearFusion) { fallback = anchor; foundFallback = true; }
                    else {
                        exit = true;
                        exits.push_back(anchor);
                        if (plannedFront(GetCellAt(hx, hy)))
                            DiagLog("PLATEAU-RAMP-OPENING crest=(%d,%d) facing=%d,%d top=%d", hx, hy, ex, ey, top);
                    }
                }
            }
            if (!exit && foundFallback) { exits.push_back(fallback); exit = true; }
            if (!exit) hasExits=false;
        }
        if (!hasExits)
        {
            if (bankShoulder) DiagLog("PLATEAU dry return rejected for lack of exit center=%d,%d cells=%zu", c.x, c.y, proposed.size());
            if (basin) ++basinExit;
            for (const auto& saved : original) saved.first->Level=saved.second;
            continue;
        }
        plannedCliffExits_.insert(plannedCliffExits_.end(), exits.begin(), exits.end());
        levelPrefixes.clear();
        for (const auto& saved : original)
        {
            raised += (saved.first->Level - saved.second) / 4;
            if (!ordinaryPlateauCells_.empty() && saved.first->Level == saved.second + 4)
                ordinaryPlateauCells_[CellX(saved.first) + side * CellY(saved.first)] = 1;
            if (saved.first->Level != saved.second
                && (IsWaterTile(saved.first) || IsShoreTile(saved.first)))
                std::fill(coastLimits.begin(), coastLimits.end(), kMaxTerrainLevel + 1);
        }
        DiagLog("PLATEAU shape=(%d,%d) layers=%d bounds=%dx%d", c.x, c.y,
                highestLayer, 2 * rx + 1, 2 * ry + 1);
        bool hasPit = basin;
        for (const auto& saved : original) if (saved.first->Level <= c.base) hasPit = true;
        if (hasPit) ++generatedBasins_;
        if (!basin && ((shapeSeed >> 6) % 4) != 0) ++generatedNetworks_;
        ++tierPlaced[layers];
        placed.push_back(Massif{ c.x, c.y, rx, ry });
        break;
        }
    }
    DiagLog("PLATEAU blocks=%d target=%d terraces=%d raised=%d",
            static_cast<int>(placed.size()), want, terraces, raised);
    DiagLog("PLATEAU variety networks=%d basins=%d rejects=%d/%d/%d",
            generatedNetworks_, generatedBasins_, basinWidth, basinLayout, basinExit);
    timing.Mark("inland-contours-and-refits");
    return !placed.empty() || waterContacts > 0;
}

// ============================================================================
    // TrimUnwallableCliffRim - trim the rims where no wall can be built
//
    // A cliff face is only ever placed on the "lower cell" (CliffMask triggers on the lower
    // cell), and PlaceCliffs only works on placeholder cells. So if the outside of a high
    // ground's rim is a shore piece / water (non-placeholder), that drop can never grow a cliff
    // face - which looks like "a floating plateau with a missing wall at the edge".
//
    // Placeholder high ground within three cells of a water shore is pushed back to the shore
    // height, leaving room for the low-side cells a cliff footprint reaching two cells out
    // needs; other non-placeholder boundaries keep using the neighbouring high cell's retreat.
    // The water-shore art is untouched. Must run before the regions are built; the later
    // depression fill and corner raising share the same shore-band ceiling.
// ============================================================================
int RandomMapGenerator::CoastalCliffClearance(int x, int y) const
{
    const auto* water=TileCellAttrAt(waterCliffsIndex_,0);
    if(!water || !water->hasFrame || !globalOptions_.cliffDensity)return 3;
    // The primary island owns a surveyed low shelf with enough room for
    // native walls and shoulders. The ordinary inland setback would
    // erase most of that island's planned high plane.
    if (draftingPrimaryIsland_ || !primaryIslandRelief_.empty()) {
        const int island = SourceIslandAt({x,y},0);
        if (island && (island == draftingPrimaryIsland_
            || (!primaryIslandRelief_.empty() && primaryIslandRelief_[island] != IslandRelief::Flat))) return 2;
    }
    // Reserve a low coastal plane before inland massifs are built. The
    // coastal height field later grows here against the original shoreline.
    // The complete waterfall shelf already reserved its banks. Applying
    // the flat coast setback here would remove the dry shelf from under
    // raised shore frames, well beyond the decorated mouth itself.
    if (!waterfallApron_.empty() && x >= 0 && y >= 0 && x < size_.workSide && y < size_.workSide
        && waterfallApron_[x + size_.workSide * y]) return MapGenControls::WaterfallBankClearance;
    if(!decorativeTerrain_.empty())for(int dy=-12;dy<=12;++dy)for(int dx=-12;dx<=12;++dx) {
        const int xx=x+dx,yy=y+dy;
        if(xx<0 || yy<0 || xx>=size_.workSide || yy>=size_.workSide)continue;
        if(decorativeTerrain_[xx+size_.workSide*yy]&8)return 3;
    }
    for (const auto& shoulder : ordinaryFusionShoulders_) {
        if (shoulder.lake) continue;
        const int dx = x - shoulder.x, dy = y - shoulder.y;
        const int depth = -dx * shoulder.intoX - dy * shoulder.intoY;
        const int tangent = std::abs(shoulder.intoX ? dy : dx);
        if (plateauWaterContacts_.size() == 1) {
            if (depth >= 0 && depth <= 32 && tangent <= shoulder.halfWidth + 10) return 5;
        } else if (depth >= -12 && depth <= 19 && tangent >= shoulder.halfWidth + 2
            && tangent <= shoulder.halfWidth + 30) {
            return 5;
        }
    }
    return 12;
}

bool RandomMapGenerator::IsReservedWaterfallApron(int x, int y) const
{
    return !waterfallApron_.empty() && x >= 0 && x < size_.workSide && y >= 0 && y < size_.workSide
        && waterfallApron_[x+size_.workSide*y];
}

int RandomMapGenerator::CoastalCliffLevelLimit(int x, int y) const
{
    // The raised shore and its apron were planned together. A lower reach
    // nearby cannot set the datum of this shelf, even in a narrow bend.
    if (IsReservedWaterfallApron(x,y) || IsReservedTerrainCorridor(x,y)) return GetCellAt(x,y)->Level;
    // The inland height-field and cliff repair share this limit. A later
    // depression fill must leave the planned road shoulders at grade.
    if (protectPavedHighwayShoulders_ && highwayTerrainReservation_.count({x,y}))
        return GetCellAt(x,y)->Level;
    // The long shore plan owns its rise and its ramp landings. Keep the
    // ordinary height field low here until its complete images are placed.
    const int reservedDatum = PlateauWaterContactDatumLimit(x, y);
    if (reservedDatum < kMaxTerrainLevel) return reservedDatum;
    const bool cacheable = coastalCliffLimitCache_ != nullptr
        && x >= 0 && y >= 0 && x < size_.workSide && y < size_.workSide;
    const size_t index = cacheable ? static_cast<size_t>(x) + static_cast<size_t>(size_.workSide) * y : 0;
    if (cacheable && (*coastalCliffLimitCache_)[index] != kMaxTerrainLevel + 1)
        return (*coastalCliffLimitCache_)[index];
    const int radius = CoastalCliffClearance(x, y);
    int limit = kMaxTerrainLevel;
    for (int dy = -radius; dy <= radius; ++dy)
    for (int dx = -radius; dx <= radius; ++dx)
    {
        const MapCell* n = GetCellAt(x + dx, y + dy);
        if (n && (IsWaterTile(n) || IsShoreTile(n)))
            limit = (std::min)(limit, n->Level);
    }
    if (cacheable) (*coastalCliffLimitCache_)[index] = limit;
    return limit;
}

void RandomMapGenerator::TrimUnwallableCliffRim(const std::vector<MapCell*>* window)
{
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return;

    const int cliffBase = shoreTileIndex_;
    const int rampBase = cliffRampsIndex_;

    int trimmed = 0;
    for (int round = 0; round < 8; ++round)
    {
        // Match the low cell's datum so a raised river bank keeps its height.
        // Descending to zero would cut a trench around an elevated reach.
        std::vector<std::pair<MapCell*, int>> lower;
        const auto consider = [&](MapCell* cell) {
            if (!IsPlaceholderTile(cell) || IsRampArtCell(cell))
                return;

            const int x = CellX(cell);
            const int y = CellY(cell);
            // An engineered road ridge already includes complete native
            // ramp flanks and their upper and lower ground planes.
            const bool reservedApron = IsReservedWaterfallApron(x,y) || IsReservedTerrainCorridor(x,y);
            if (reservedApron || (protectPavedHighwayShoulders_ && highwayTerrainReservation_.count({x,y}))) return;
            const int coastLimit = CoastalCliffLevelLimit(x, y);
            if (cell->Level > coastLimit)
            {
                lower.emplace_back(cell, coastLimit);
                return;
            }
            // Leave a ledge between two cliff tiers before they enter
            // the same narrow rim. Their native feet and end pieces
            // need room at different datums. Move the upper contour
            // away from its cramped end while heights are still editable.
            constexpr int rimRoom = 3;
            if (cell->Level >= 8
                && (!CellExists(x-rimRoom,y) || !CellExists(x+rimRoom,y)
                    || !CellExists(x,y-rimRoom) || !CellExists(x,y+rimRoom)))
            {
                bool stackedFoot = false;
                for (int dy = -rimRoom; dy <= rimRoom && !stackedFoot; ++dy)
                for (int dx = -rimRoom; dx <= rimRoom; ++dx)
                {
                    const auto* foot = GetCellAt(x+dx,y+dy);
                    if (foot && IsPlaceholderTile(foot) && foot->Level <= cell->Level - 8)
                    {
                        stackedFoot = true;
                        break;
                    }
                }
                if (stackedFoot)
                {
                    lower.emplace_back(cell, cell->Level - 4);
                    return;
                }
            }
            for (int d = 0; d < 8; d += 2) // Cardinal neighbors only.
            {
                const MapCell* n = GetCellAt(x + kDirX[d], y + kDirY[d]);
                if (n == nullptr || n->Level >= cell->Level)
                    continue;
                const int t = n->IsoTileTypeIndex;
                // A native wall or ramp already closes this edge.
                if (n->SlopeIndex || InRange(t, cliffBase, 40) || InRange(t, rampBase, 20))
                    continue;
                if (IsPlaceholderTile(n))
                    continue; // Editable ground can carry a future wall.
                lower.emplace_back(cell, n->Level);
                break;
            }
        };
        if (window) {
            for (auto* cell : *window) consider(cell);
        } else {
            CellIterator it;
            it.Reset(cellSlots_,size_.mapWidth,slotStride_);
            while (auto* cell = it.Next()) consider(cell);
        }
        if (lower.empty())
            break;
        for (const auto& item : lower)
            item.first->Level = item.second;
        trimmed += static_cast<int>(lower.size());
    }

    if (trimmed > 0)
        DiagLog("PLATEAU rim-trim %d", trimmed);
}

// ============================================================================
    // EnforceMaxLevelStep - collapse height differences
//
    // CliffMask only recognises "the neighbour is exactly 4 higher". A difference of 8 produces
    // neither a cliff face nor a ramp - on the map it is a plateau with no transition at all.
    // Anything beyond one level is pressed back to "lower side + 4", preferring to lower
    // placeholder cells (cells with art are left alone).
// ============================================================================
void RandomMapGenerator::EnforceMaxLevelStep()
{
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return;

    int fixed = 0;
    for (int round = 0; round < 6; ++round)
    {
        bool changed = false;
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int x = CellX(cell);
            const int y = CellY(cell);
            static const int kEx[2] = { 1, 0 };
            static const int kEy[2] = { 0, 1 };
            for (int e = 0; e < 2; ++e)
            {
                MapCell* n = GetCellAt(x + kEx[e], y + kEy[e]);
                if (n == nullptr)
                    continue;
                int a = cell->Level;
                int b = n->Level;
                int diff = a - b;
                if (diff < 0) diff = -diff;
                if (diff <= 4)
                    continue;

                MapCell* hi = (a > b) ? cell : n;
                const MapCell* lo = (a > b) ? n : cell;
                if (!IsPlaceholderTile(hi) || IsReservedTerrainCorridor(CellX(hi),CellY(hi)))
    continue;                   // cells with art are left alone
                hi->Level = lo->Level + 4;
                ++fixed;
                changed = true;
            }
        }
        if (!changed)
            break;
    }

    if (fixed > 0)
        DiagLog("LEVEL-STEP fix %d", fixed);
}

// ============================================================================
    // SmoothCliffShape - shape the cliff line (fewer corner pieces)
//
    // Problem: the user sees "cliffs keep repeating the same styles, especially lots of corners".
//
    // The root cause is not variant selection (measured, the longest identical run on one slot is
    // only 2, so the variants already rotate) but the **shape of the cliff line**: in an isometric
    // tile set a cliff wall needs a corner piece whenever it turns, and the boundary of an
    // elliptical plateau is jagged on the tile grid, so "corner-corner-straight-corner" comes out
    // packed together.
//
    // Each round only changes cells surrounded by three same-height sides, by one level; a normal corner where two sides meet is left alone.
//
    // Placement guard: only placeholder cells are moved (cells with art are never touched), and
    // cells within the 8-neighbourhood of water / shore pieces / cliff pieces / ramps are skipped
    // too, so no edge is created where the low side cannot hold a wall (TrimUnwallableCliffRim
    // would trim it again anyway).
// ============================================================================
void RandomMapGenerator::SmoothCliffShape(const std::vector<MapCell*>* window)
{
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return;

    int changed = 0;
    for (int round = 0; round < 4; ++round)
    {
        std::vector<std::pair<MapCell*, int>> edits;
        const auto consider = [&](MapCell* cell) {
            if (!IsPlaceholderTile(cell) || IsWaterTile(cell) || cell->SlopeIndex != 0)
                return;
            const int x = CellX(cell), y = CellY(cell);
            if (IsPendingPlateauWaterFootprint(x, y) || IsReservedWaterfallApron(x,y) || IsReservedTerrainCorridor(x,y)
                || dryHighwayBridgeBanks_.count({x,y})
                || (protectPavedHighwayShoulders_ && highwayTerrainReservation_.count({x,y}))) return;
            bool clear = true;
            int levels[4] = {};
            for (int d = 0; d < 8; ++d)
            {
                const MapCell* n = GetCellAt(x + kDirX[d], y + kDirY[d]);
                if (n == nullptr || !IsPlaceholderTile(n) || IsWaterTile(n)
                    || n->SlopeIndex != 0 || n->OverlayTypeIndex >= 0)
                {
                    clear = false;
                    break;
                }
                if ((d & 1) == 0)
                    levels[d / 2] = n->Level;
            }
            if (!clear)
                return;
            for (int candidate : levels)
            {
                if (std::abs(candidate - cell->Level) != 4)
                    continue;
                int votes = 0;
                bool valid = true;
                for (int level : levels)
                {
                    if (level == candidate) ++votes;
                    if (std::abs(level - candidate) > 4) valid = false;
                }
                if (votes >= 3 && valid && (!window || candidate < cell->Level
                    || candidate <= CoastalCliffLevelLimit(x,y)))
                {
                    edits.emplace_back(cell, candidate);
                    break;
                }
            }
        };
        if (window) {
            for (auto* cell : *window) consider(cell);
        } else {
            CellIterator it;
            it.Reset(cellSlots_, size_.mapWidth, slotStride_);
            while (auto* cell = it.Next()) consider(cell);
        }
        if (edits.empty())
            break;
        for (const auto& edit : edits)
            edit.first->Level = edit.second;
        changed += static_cast<int>(edits.size());
    }
    DiagLog("CLIFF-SHAPE changed=%d", changed);
}

void RandomMapGenerator::VaryCliffRuns()
{
    if(!cellSlots_ || !workCells_ || !globalOptions_.cliffDensity)return;
    const int side=size_.workSide,vertices=side+1;
    const uint32_t salt=CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0xB3AD5u);
    std::vector<uint8_t> protectedCells(static_cast<size_t>(side)*side,0),shapedContours(protectedCells.size(),0);
    for(const auto exit:plannedCliffExits_) {
        const auto* c=GetCellAt(exit.X,exit.Y);if(!c)continue;
        for(int d=0;d<8;d+=2) {
            const int nx=kDirX[d],ny=kDirY[d];const auto* n=GetCellAt(exit.X+nx,exit.Y+ny);
            if(!n || n->Level!=c->Level-4 || !RampCorridorFits(exit.X,exit.Y,nx,ny,4,c->Level,-1,-1,false))continue;
            int x,y,w,h;RampBuilderBlockRect(exit.X,exit.Y,nx,ny,4,x,y,w,h);
            for(int yy=(std::max)(0,y-2);yy<(std::min)(side,y+h+2);++yy)
            for(int xx=(std::max)(0,x-2);xx<(std::min)(side,x+w+2);++xx)protectedCells[xx+side*yy]=1;
        }
    }
    // Freeze each original high-ground component for the macro area budget.
    std::vector<int> originalPart(static_cast<size_t>(side)*side,-1),originalLevel(originalPart.size(),-1),originalArea;
    CellIterator originalIt;originalIt.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=originalIt.Next()) {
        const int x=CellX(c),y=CellY(c),at=x+side*y;
        originalLevel[at]=c->Level;
        if (IsPendingPlateauWaterFootprint(x,y) || IsReservedTerrainCorridor(x,y) || dryHighwayBridgeBanks_.count({x,y})
            || (protectPavedHighwayShoulders_ && highwayTerrainReservation_.count({x,y}))) protectedCells[at]=1;
        if(c->Level<4 || !IsPlaceholderTile(c) || originalPart[at]>=0)continue;
        const int owner=static_cast<int>(originalArea.size());std::vector<const MapCell*> pending{c};originalPart[at]=owner;
        for(size_t q=0;q<pending.size();++q)for(int d=0;d<8;d+=2) {
            const auto* n=GetCellAt(CellX(pending[q])+kDirX[d],CellY(pending[q])+kDirY[d]);
            if(!n || n->Level!=c->Level || !IsPlaceholderTile(n))continue;
            const int id=CellX(n)+side*CellY(n);if(originalPart[id]<0){originalPart[id]=owner;pending.push_back(n);}
        }
        originalArea.push_back(static_cast<int>(pending.size()));
    }
    struct Edge {int x,y,ex,ey,cx,cy,high;};
    const int dx[]={0,1,0,-1},dy[]={-1,0,1,0};
    const auto trace=[&](const std::vector<int8_t>* staged=nullptr,int left=0,int top=0,int right=0,int bottom=0) {
        std::vector<Edge> edges;
        std::map<std::pair<int,int>,std::vector<int>> starts;
        const auto level=[&](const MapCell* c){const int id=CellX(c)+side*CellY(c);return staged && (*staged)[id]>=0?int((*staged)[id]):int(c->Level);};
        const auto collect=[&](const MapCell* c) {
            if(!c || level(c)<4 || !IsPlaceholderTile(c) || c->SlopeIndex || IsWaterTile(c))return;
            const int x=CellX(c),y=CellY(c),high=level(c);
            for(int d=0;d<4;++d) {
                const auto* n=GetCellAt(x+dx[d],y+dy[d]);
                if(!n || level(n)!=high-4 || IsWaterTile(n) || !IsPlaceholderTile(n))continue;
                const int vx[]={x,x+1,x+1,x},vy[]={y,y,y+1,y+1};
                Edge e{vx[d],vy[d],vx[(d+1)%4],vy[(d+1)%4],x,y,high};
                starts[{e.x+vertices*e.y,e.high}].push_back(static_cast<int>(edges.size()));edges.push_back(e);
            }
        };
        if(right>left && bottom>top) {
            for(int y=top;y<=bottom;++y)for(int x=left;x<=right;++x)collect(GetCellAt(x,y));
        } else {
            CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);while(const auto* c=it.Next())collect(c);
        }
        std::vector<std::vector<Edge>> chains;std::vector<uint8_t> visited(edges.size(),0);
        for(size_t root=0;root<edges.size();++root) {
            if(visited[root])continue;
            std::vector<Edge> chain;int current=static_cast<int>(root);
            while(!visited[current]) {
                visited[current]=1;const auto e=edges[current];chain.push_back(e);
                const auto next=starts.find({e.ex+vertices*e.ey,e.high});if(next==starts.end())break;
                int found=-1;for(int i:next->second)if(!visited[i]){found=i;break;}
                if(found<0)break;current=found;
            }
            chains.push_back(std::move(chain));
        }
        return chains;
    };
    const auto repeated=[](const std::vector<std::vector<Edge>>& chains) {
        int result=0;
        for(const auto& chain:chains)for(size_t i=0;i+12<=chain.size();++i) {
            unsigned directions=0;int longest=1,run=1,turns=0,last=-1;
            for(size_t k=i;k<i+12;++k) {
                const auto& e=chain[k];const int direction=e.ex>e.x?0:e.ey>e.y?1:e.ex<e.x?2:3;
                directions|=1u<<direction;if(last<0)last=direction;
                else if(last==direction)++run;else{run=1;++turns;last=direction;}
                longest=(std::max)(longest,run);
            }
            result+=longest<=3 && turns>=5 && (directions==3 || directions==6 || directions==12 || directions==9);
        }
        return result;
    };
    struct CoreGraph {std::vector<uint8_t> mask;std::vector<int> owner;int count=0;};
    std::map<std::pair<int,int>,CoreGraph> coreGraphs;
    const auto coreGraph=[&](int plane,int radius)->const CoreGraph& {
        const auto key=std::make_pair(plane,radius);const auto found=coreGraphs.find(key);
        if(found!=coreGraphs.end())return found->second;
        CoreGraph g;g.mask.assign(static_cast<size_t>(side)*side,0);g.owner.assign(g.mask.size(),-1);
        CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto*c=it.Next()) {
            if(c->Level!=plane)continue;const int x=CellX(c),y=CellY(c);bool inside=true;
            for(int yy=-radius;yy<=radius && inside;++yy)for(int xx=-radius;xx<=radius;++xx) {
                if(radius==1 && std::abs(xx)+std::abs(yy)>1)continue;
                const auto*n=GetCellAt(x+xx,y+yy);if(!n || n->Level!=plane){inside=false;break;}
            }
            if(inside)g.mask[x+side*y]=1;
        }
        for(size_t seed=0;seed<g.mask.size();++seed)if(g.mask[seed] && g.owner[seed]<0) {
            std::vector<int> queue{static_cast<int>(seed)};g.owner[seed]=g.count;
            for(size_t q=0;q<queue.size();++q)for(int delta:{1,-1,side,-side}) {
                const int n=queue[q]+delta;if(n<0 || n>=side*side || !g.mask[n] || g.owner[n]>=0)continue;
                g.owner[n]=g.count;queue.push_back(n);
            }
            ++g.count;
        }
        return coreGraphs.emplace(key,std::move(g)).first->second;
    };
#if RMG_DEV
    char profileContour[4]={};const bool profile=GetEnvironmentVariableA("RMG_PROFILE_CONTOURS",profileContour,sizeof(profileContour))!=0;
#else
    const bool profile=false;
#endif
    uint64_t contourTimes[6]={};int contourCalls[6]={};
    struct ContourTimer {uint64_t* times;int* calls;bool enabled;int stage=0;uint64_t tick=0;
        ContourTimer(uint64_t*t,int*c,bool on):times(t),calls(c),enabled(on){if(enabled){tick=GetTickCount64();++calls[0];}}
        void next(int n){if(enabled){const auto now=GetTickCount64();times[stage]+=now-tick;tick=now;stage=n;++calls[n];}}
        ~ContourTimer(){if(enabled)times[stage]+=GetTickCount64()-tick;}
    };
    int contourPhase=0,phaseAttempts[3]={};
    const int effortScale=(std::max)(1,(std::min)(2,size_.mapWidth*size_.mapHeight/15000));
    const int phaseBudget[3]={900*effortScale,700*effortScale,1800*effortScale};
    std::set<uint64_t> triedRaw,triedRepaired;
    const auto proposalKey=[&](const std::vector<std::pair<MapCell*,int>>& proposal) {
        uint64_t sum=0,xorHash=0;int count=0;
        for(const auto&p:proposal)if(p.first->Level!=p.second) {
            const uint64_t h=static_cast<uint64_t>(CoordHash(p.first->MapCoords,p.second,0xC07A0u))<<32
                | CoordHash(p.second,p.first->MapCoords,0x5A9Eu);
            sum+=h;xorHash^=h;++count;
        }
        return (sum^(xorHash<<17)^(xorHash>>47))^static_cast<uint64_t>(count);
    };
    // Every contour edit goes through the same art, topology and width checks.
    const auto apply=[&](std::vector<std::pair<MapCell*,int>>& proposed,int high,int style=2,const std::vector<MapGenContours::Point>* boundary=nullptr) {
        ContourTimer timer(contourTimes,contourCalls,profile);
        if(proposed.empty() || !triedRaw.insert(proposalKey(proposed)).second)return false;
        // Reject fixed/occupied raw cells before invoking the art solver.
        for(const auto&p:proposed)if(p.first->Level!=p.second) {
            const int x=CellX(p.first),y=CellY(p.first);
            if(protectedCells[x+side*y] || shapedContours[x+side*y] || CoastalCliffLevelLimit(x,y)<p.second)return false;
            for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx) {
                const auto*n=GetCellAt(x+xx,y+yy);
                if(!n || !IsPlaceholderTile(n) || IsWaterTile(n) || IsRampArtCell(n) || n->SlopeIndex
                    || n->OverlayTypeIndex>=0 || (n->AltFlags&AltCellFlags_ContainsBuilding)
                    || (n->Level!=high && n->Level!=high-4))return false;
            }
        }
        if(++phaseAttempts[contourPhase]>phaseBudget[contourPhase])return false;
        if(!RepairCliffLayout(proposed) || !triedRepaired.insert(proposalKey(proposed)).second)return false;
        timer.next(2);
        std::vector<int8_t> levels(static_cast<size_t>(side)*side,-1);
        int edits=0;
        for(const auto&p:proposed) {
            const int x=CellX(p.first),y=CellY(p.first);
            if((p.second!=high && p.second!=high-4) || protectedCells[x+side*y] || shapedContours[x+side*y])return false;
            if(p.second==p.first->Level)continue;
            if(CoastalCliffLevelLimit(x,y)<p.second)return false;
            for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx) {
                const auto*n=GetCellAt(x+xx,y+yy);
                if(!n || !IsPlaceholderTile(n) || IsWaterTile(n) || IsRampArtCell(n) || n->SlopeIndex
                    || n->OverlayTypeIndex>=0 || (n->AltFlags&AltCellFlags_ContainsBuilding)
                    || (n->Level!=high && n->Level!=high-4))return false;
            }
            levels[x+side*y]=static_cast<int8_t>(p.second);++edits;
        }
        if(edits<3)return false;
        int left=side,top=side,right=0,bottom=0;
        for(const auto& p:proposed){left=(std::min)(left,CellX(p.first));top=(std::min)(top,CellY(p.first));right=(std::max)(right,CellX(p.first));bottom=(std::max)(bottom,CellY(p.first));}
        left=(std::max)(0,left-12);top=(std::max)(0,top-12);right=(std::min)(side-1,right+12);bottom=(std::min)(side-1,bottom+12);
        const auto priorChains=trace(nullptr,left,top,right,bottom),nextChains=trace(&levels,left,top,right,bottom);
        const int before=repeated(priorChains),after=repeated(nextChains);
        if(after>before || (style==1 && after>=before))return false;
        if(style==3) {
            const auto directionStyle=[](const auto& chains) {
                MapGenPathStyle::Stats total;
                for(const auto& chain:chains) {
                    std::vector<MapGenContours::Point> line;
                    for(const auto& edge:chain)line.emplace_back(edge.x,edge.y);
                    if(!chain.empty())line.emplace_back(chain.back().ex,chain.back().ey);
                    const auto measure=MapGenPathStyle::Analyze(line);
                    total.monotonous+=measure.monotonous;total.penalty+=measure.penalty;
                }
                return total;
            };
            const auto priorStyle=directionStyle(priorChains),nextStyle=directionStyle(nextChains);
            if(nextStyle.monotonous>priorStyle.monotonous || (nextStyle.monotonous==priorStyle.monotonous
                && nextStyle.penalty>priorStyle.penalty*.85-.05))return false;
        }

        const auto updated=[&](const MapCell*c) {
            const int level=levels[CellX(c)+side*CellY(c)];return level<0?static_cast<int>(c->Level):level;
        };
        // Layout repair must preserve the requested return, including its
        // high and low sides, rather than smoothing it back into the old arc.
        if(boundary)for(size_t k=1;k<boundary->size();++k) {
            const auto a=(*boundary)[k-1],b=(*boundary)[k];const int ex=b.first-a.first,ey=b.second-a.second;
            const int hx=a.first-(ex<0 || ey>0),hy=a.second-(ex<0 || ey<0);
            const auto* hi=GetCellAt(hx,hy);const auto* lo=GetCellAt(hx+ey,hy-ex);
            if(!hi || !lo || updated(hi)!=high || updated(lo)!=high-4)return false;
        }
        std::vector<MapCell*> highNeighbors,lowNeighbors;
        for(const auto&p:proposed) {
            (updated(p.first)==high?highNeighbors:lowNeighbors).push_back(p.first);
            for(int d=0;d<4;++d) {
                auto*n=GetCellAt(CellX(p.first)+dx[d],CellY(p.first)+dy[d]);
                if(!n)continue;
                if(updated(n)==high)highNeighbors.push_back(n);
                else if(updated(n)==high-4 && !IsWaterTile(n) && !IsShoreTile(n))lowNeighbors.push_back(n);
            }
        }
        if(highNeighbors.empty())return false;
        for(const auto*n:highNeighbors) {
            int support=0;
            for(int d=0;d<4;++d) {
                const auto*p=GetCellAt(CellX(n)+dx[d],CellY(n)+dy[d]);support+=p && updated(p)==high;
            }
            if(support<2)return false;
        }
        const auto component=[&](const std::vector<MapCell*>& seeds,int level) {
            std::vector<MapCell*> queue;if(seeds.empty())return queue;
            std::vector<uint8_t> seen(static_cast<size_t>(side)*side,0);
            queue.push_back(seeds.front());seen[CellX(queue.front())+side*CellY(queue.front())]=1;
            for(size_t i=0;i<queue.size();++i)for(int d=0;d<4;++d) {
                auto*n=GetCellAt(CellX(queue[i])+dx[d],CellY(queue[i])+dy[d]);
                if(!n || updated(n)!=level || IsWaterTile(n) || IsShoreTile(n))continue;
                const int id=CellX(n)+side*CellY(n);
                if(!seen[id]){seen[id]=1;queue.push_back(n);}
            }
            for(const auto*n:seeds)if(!seen[CellX(n)+side*CellY(n)]){queue.clear();break;}
            return queue;
        };
        const auto highCells=component(highNeighbors,high);if(highCells.empty())return false;
        int owner=-1;
        for(const auto* c:highCells) {
            const int id=CellX(c)+side*CellY(c);if(originalLevel[id]!=high || originalPart[id]<0)continue;
            if(owner>=0 && owner!=originalPart[id])return false;owner=originalPart[id];
        }
        if(owner<0 || std::abs(static_cast<int>(highCells.size())-originalArea[owner])*100>originalArea[owner]*15)return false;
        const auto lowCells=component(lowNeighbors,high-4);
        if(!lowNeighbors.empty() && lowCells.empty())return false;
        timer.next(4);
        std::vector<std::pair<MapCell*,int>> remainder;
        for(auto*c:highCells)remainder.emplace_back(c,high);
        if(!PlateauWidthFits(remainder))return false;
        timer.next(3);
        // The cliff art consumes both low aprons and diagonal corner cells.
        // Cache the unchanged core graph and update only vertices near edits.
        // Tracking original component identities catches a split even when a
        // different component disappears and the component count stays equal.
        for(int plane:{high,high-4})for(int radius:{1,2}) {
            const auto& original=coreGraph(plane,radius);auto mask=original.mask;
            std::set<int> changed;
            for(const auto&p:proposed)if(p.first->Level!=p.second) {
                const int x=CellX(p.first),y=CellY(p.first);
                for(int yy=-radius;yy<=radius;++yy)for(int xx=-radius;xx<=radius;++xx)
                    if(GetCellAt(x+xx,y+yy))changed.insert(x+xx+side*(y+yy));
            }
            for(int id:changed) {
                const int x=id%side,y=id/side;bool inside=true;
                for(int yy=-radius;yy<=radius && inside;++yy)for(int xx=-radius;xx<=radius;++xx) {
                    if(radius==1 && std::abs(xx)+std::abs(yy)>1)continue;
                    const auto*n=GetCellAt(x+xx,y+yy);if(!n || updated(n)!=plane){inside=false;break;}
                }
                mask[id]=inside;
            }
            std::vector<int> surviving(original.count,-1);int componentId=0;
            for(size_t seed=0;seed<mask.size();++seed)if(mask[seed]) {
                std::vector<int> queue{static_cast<int>(seed)};mask[seed]=0;bool anchored=false;
                for(size_t q=0;q<queue.size();++q) {
                    const int before=original.owner[queue[q]];
                    if(before>=0) {
                        if(surviving[before]>=0 && surviving[before]!=componentId)return false;
                        surviving[before]=componentId;anchored=true;
                    }
                    for(int delta:{1,-1,side,-side}) {
                        const int n=queue[q]+delta;if(n<0 || n>=side*side || !mask[n])continue;
                        mask[n]=0;queue.push_back(n);
                    }
                }
                if(!anchored)return false;++componentId;
            }
        }
        timer.next(1);
        if(config_.connectivity>=50) {
            auto access=proposed;std::set<MapCell*> included;
            for(const auto& p:proposed)included.insert(p.first);
            // Editing a lower rim can remove the only ramp-sized exit from
            // an unchanged nested terrace. Include those upper components
            // in the same exit check, even when none of their cells moves.
            for(const auto& p:proposed)for(int yy=-8;yy<=8;++yy)for(int xx=-8;xx<=8;++xx) {
                auto* c=GetCellAt(CellX(p.first)+xx,CellY(p.first)+yy);
                if(c && c->Level>high && IsPlaceholderTile(c) && included.insert(c).second)access.emplace_back(c,c->Level);
            }
            if(!CliffLayoutFits(access,true))return false;
        }
        timer.next(5);
        for(const auto&p:proposed)p.first->Level=p.second;
        coreGraphs.clear();triedRaw.clear();triedRepaired.clear();return true;
    };
    struct Candidate {std::vector<Edge> arc;uint32_t rank;};std::vector<Candidate> candidates;
    for(const auto&chain:trace()) {
        for(size_t begin=0;begin+8<=chain.size();begin+=2)for(int window:{8,10,12}) {
            const int count=(std::min)(window,static_cast<int>(chain.size()-begin));
            const auto&a=chain[begin];const auto&b=chain[begin+count-1];
            const double tx=b.ex-a.x,ty=b.ey-a.y,length=std::sqrt(tx*tx+ty*ty);
            if(length<count*0.69)continue;
            double bend=0;
            for(int j=0;j<count;++j) {
                const auto&e=chain[begin+j];
                bend=(std::max)(bend,std::abs((e.x-a.x)*ty-(e.y-a.y)*tx)/length);
            }
            int turns=0;for(int j=1;j<count;++j) {
                const auto& p=chain[begin+j-1];const auto& q=chain[begin+j];
                turns+=(p.ex-p.x!=q.ex-q.x || p.ey-p.y!=q.ey-q.y);
            }
            // Settle fine digital stairs first; broad straight edges keep
            // their area allowance for the short, deep path excursions.
            if(bend>1.6 || turns<3)continue;
            candidates.push_back({{chain.begin()+begin,chain.begin()+begin+count},CoordHash(a.cx,a.cy,salt)});
        }
    }
    std::sort(candidates.begin(),candidates.end(),[](const Candidate&a,const Candidate&b){return a.rank<b.rank;});
    std::vector<CellStruct> changed;int edits=0;
    for(const auto& candidate:candidates) {
        if(changed.size()>=48 || edits>size_.mapWidth*size_.mapHeight/12)break;
        const auto&a=candidate.arc.front();const auto&b=candidate.arc.back();
        const double length=std::hypot(static_cast<double>(b.ex-a.x),static_cast<double>(b.ey-a.y));
        const double tx=(b.ex-a.x)/length,ty=(b.ey-a.y)/length;
        const int cx=(a.x+b.ex)/2,cy=(a.y+b.ey)/2;
        bool close=false;for(const auto p:changed)if(std::abs(p.X-cx)+std::abs(p.Y-cy)<13)close=true;
        if(close)continue;
        std::vector<std::pair<double,double>> boundary;
        for(const auto&e:candidate.arc)boundary.emplace_back((e.x-a.x)*tx+(e.y-a.y)*ty,-(e.x-a.x)*ty+(e.y-a.y)*tx);
        boundary.emplace_back(length,0);
        const double depth=(std::min)(length*0.30,1.5+((candidate.rank>>8)%3)*0.5);
        const bool extend=(candidate.rank&8u)!=0;
        const int target=extend?a.high:a.high-4;
        const double knotX[]={0,0.17+((candidate.rank>>14)%9)/100.0,0.45+((candidate.rank>>20)%11)/100.0,0.76,1};
        double knotY[5]={0,0,0,0,0};
        for(int k=1;k<4;++k)knotY[k]=0.25+(CoordHash(k,cx,candidate.rank)%76)/100.0;
        knotY[1+(candidate.rank>>4)%3]=1.0;
        const int radius=static_cast<int>(length)+9;
        std::vector<std::pair<MapCell*,int>> proposed;bool safe=true;
        for(int y=cy-radius;y<=cy+radius && safe;++y)for(int x=cx-radius;x<=cx+radius;++x) {
            const double along=(x+0.5-a.x)*tx+(y+0.5-a.y)*ty;
            if(along<=0 || along>=length)continue;
            const double t=along/length;
            int knot=1;while(knot<4 && knotX[knot]<t)++knot;
            const double u=(t-knotX[knot-1])/(knotX[knot]-knotX[knot-1]),blend=u*u*(3-2*u);
            const double retreat=depth*(knotY[knot-1]*(1-blend)+knotY[knot]*blend);
            size_t k=1;while(k+1<boundary.size() && boundary[k].first<along)++k;
            const auto&lo=boundary[k-1];const auto&hi=boundary[k];
            const double f=(along-lo.first)/(hi.first-lo.first);
            const double inward=-(x+0.5-a.x)*ty+(y+0.5-a.y)*tx-lo.second*(1-f)-hi.second*f;
            if(extend?(inward< -retreat || inward>0.6):(inward< -0.6 || inward>retreat))continue;
            auto*c=GetCellAt(x,y);if(!c || c->Level!=(extend?a.high-4:a.high))continue;
            for(int yy=-2;yy<=2 && safe;++yy)for(int xx=-2;xx<=2;++xx) {
                const auto*n=GetCellAt(x+xx,y+yy);
                if(!n || !IsPlaceholderTile(n) || IsWaterTile(n) || IsRampArtCell(n) || n->SlopeIndex
                    || n->OverlayTypeIndex>=0 || (n->AltFlags&AltCellFlags_ContainsBuilding)
                    || protectedCells[x+xx+side*(y+yy)] || (n->Level!=a.high && n->Level!=a.high-4)){safe=false;break;}
            }
            proposed.emplace_back(c,target);
        }
        if(!safe || !apply(proposed,a.high))continue;
        edits+=static_cast<int>(proposed.size());changed.push_back({static_cast<int16_t>(cx),static_cast<int16_t>(cy)});
    }
    // Establish broad bays before compact details reserve their footprints.
    contourPhase=0;
    // The rasterizer can leave an eight/ten-cell straight edge even when the
    // original skeleton was curved. Repair that elevation contour before art
    // selection, trying both sides rather than splitting a two-cell tile.
    int straightChanges=0;
    for(int sweep=0;sweep<2;++sweep) {
        for(const auto&chain:trace())for(size_t begin=0;begin<chain.size();) {
            const auto&a=chain[begin];const int ux=a.ex-a.x,uy=a.ey-a.y;
            size_t end=begin+1;
            while(end<chain.size() && chain[end].ex-chain[end].x==ux && chain[end].ey-chain[end].y==uy)++end;
            const int length=static_cast<int>(end-begin);begin=end;
            if(length<6 || straightChanges>=32)continue;
            for(int attempt=0;attempt<16;++attempt) {
                const auto rank=CoordHash(a.x+attempt,a.y,salt+0x173u+sweep);
                const bool expand=(attempt&1)!=0;
                // Broad shoulders survive native cliff footprint packing;
                // one-cell dents otherwise collapse back into the same wall.
                const int width=(std::min)(length-2,8+static_cast<int>(rank%6));
                const int offset=1+static_cast<int>((rank>>8)%(length-width-1));
                const int depth=3+static_cast<int>((rank>>16)%3);
                std::vector<std::pair<MapCell*,int>> proposed;bool safe=true;
                for(int u=0;u<width && safe;++u) {
                    const int shoulder=(std::min)(u,width-1-u);
                    const int reach=(std::min)(depth,1+(shoulder+1)/2);
                    for(int v=0;v<reach;++v) {
                        const double normal=expand?-v-0.5:v+0.5;
                        const int x=static_cast<int>(std::floor(a.x+(offset+u+0.5)*ux-normal*uy));
                        const int y=static_cast<int>(std::floor(a.y+(offset+u+0.5)*uy+normal*ux));
                        auto*c=GetCellAt(x,y);
                        if(!c || c->Level!=(expand?a.high-4:a.high)){safe=false;break;}
                        proposed.emplace_back(c,expand?a.high:a.high-4);
                    }
                }
                if(safe && apply(proposed,a.high)) {
                    for(const auto& edit:proposed) {
                        const int x=CellX(edit.first),y=CellY(edit.first);
                        for(int yy=(std::max)(0,y-2);yy<=(std::min)(side-1,y+2);++yy)
                        for(int xx=(std::max)(0,x-2);xx<=(std::min)(side-1,x+2);++xx)shapedContours[xx+side*yy]=1;
                    }
                    ++straightChanges;edits+=static_cast<int>(proposed.size());break;
                }
            }
        }
    }
    DiagLog("CLIFF-STRAIGHT reroutes=%d",straightChanges);
    // Rebuild bounded paths rather than representing every arc as a
    // single-valued forward height function. Use compact native cliff
    // structures instead of scaling a large excursion down onto the grid.
    contourPhase=2;
    int directionChanges=0;
    for(int pass=0;pass<2 && directionChanges<32;++pass) {
        bool changedDirection=false;
        for(const auto& chain:trace()) {
            std::set<MapGenContours::Point> occupied;
            for(const auto& edge:chain)occupied.emplace(edge.x,edge.y);
            for(size_t begin=0;begin+10<=chain.size() && directionChanges<32;begin+=3) {
                const auto& first=chain[begin];const auto rank=CoordHash(first.x,first.y,salt^0x10C311u^pass);
                const int count=(std::min)(10+int(rank%3)*2,static_cast<int>(chain.size()-begin));
                const auto& last=chain[begin+count-1];
                std::vector<MapGenContours::Point> old;bool current=true;
                for(int k=0;k<count;++k) {
                    const auto& edge=chain[begin+k];old.emplace_back(edge.x,edge.y);
                    const auto* hi=GetCellAt(edge.cx,edge.cy);
                    const auto* lo=GetCellAt(edge.cx+edge.ey-edge.y,edge.cy-edge.ex+edge.x);
                    current&=hi && lo && hi->Level==first.high && lo->Level==first.high-4
                        && !shapedContours[edge.x+side*edge.y];
                }
                old.emplace_back(last.ex,last.ey);
                if(!current || !MapGenPathStyle::Analyze(old).monotonous)continue;
                const std::set<MapGenContours::Point> reusable(old.begin(),old.end());
                const auto oldStyle=MapGenPathStyle::Analyze(old);
                for(int attempt=0;attempt<16;++attempt) {
                    const auto choice=CoordHash(attempt,pass,rank);
                    const auto path=MapGenContours::Reroute(old,choice,choice%5==0,3+int((choice>>4)&1));
                    if(path.empty())continue;
                    const auto nextStyle=MapGenPathStyle::Analyze(path);
                    if(nextStyle.monotonous>=oldStyle.monotonous && nextStyle.penalty>=oldStyle.penalty*.75)continue;
                    bool clear=true;
                    for(size_t k=1;k+1<path.size();++k)if(occupied.count(path[k]) && !reusable.count(path[k])){clear=false;break;}
                    if(!clear)continue;
                    auto polygon=old;polygon.insert(polygon.end(),path.rbegin(),path.rend());
                    int left=side,top=side,right=0,bottom=0;
                    for(const auto at:polygon){left=(std::min)(left,at.first);right=(std::max)(right,at.first);top=(std::min)(top,at.second);bottom=(std::max)(bottom,at.second);}
                    std::vector<std::pair<MapCell*,int>> proposed;
                    for(int y=top;y<bottom && clear;++y)for(int x=left;x<right;++x) {
                        if(!MapGenContours::Inside(polygon,x+.5,y+.5))continue;
                        auto* c=GetCellAt(x,y);if(!c || (c->Level!=first.high && c->Level!=first.high-4)){clear=false;break;}
                        proposed.emplace_back(c,c->Level==first.high?first.high-4:first.high);
                    }
                    // Let the native solver settle the requested curve, then
                    // measure its actual repaired boundary with ten-cell context.
                    if(!clear || !apply(proposed,first.high,3))continue;
                    for(const auto& edit:proposed)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx) {
                        const int x=CellX(edit.first)+xx,y=CellY(edit.first)+yy;
                        if(x>=0 && y>=0 && x<side && y<side)shapedContours[x+side*y]=1;
                    }
                    edits+=static_cast<int>(proposed.size());++directionChanges;changedDirection=true;break;
                }
            }
        }
        if(!changedDirection)break;
    }
    DiagLog("CLIFF-DIRECTION window=10 changed=%d",directionChanges);
    int pathChanges=0,backChanges=0;
    for(int pass=0;pass<3 && pathChanges<64;++pass) {
        bool changedPath=false;
        for(const auto& chain:trace()) {
            std::set<MapGenContours::Point> occupied;
            for(const auto& e:chain)occupied.emplace(e.x,e.y);
            for(size_t begin=0;begin+6<=chain.size() && pathChanges<64;begin+=3) {
                const auto& first=chain[begin];const uint32_t rank=CoordHash(first.x,first.y,salt^0xBA7u^pass);
                int straight=1;while(begin+straight<chain.size() && chain[begin+straight].ex-chain[begin+straight].x==first.ex-first.x
                    && chain[begin+straight].ey-chain[begin+straight].y==first.ey-first.y)++straight;
                std::vector<MapGenContours::Point> preview;
                for(size_t k=begin;k<chain.size() && k<begin+18;++k)preview.emplace_back(chain[k].x,chain[k].y);
                if(straight<6 && MapGenContours::StraightReach(preview)<6 && rank%100>=80)continue;
                const int count=rank&1u?6:8;
                if(begin+count>chain.size())continue;
                std::vector<MapGenContours::Point> old;
                bool current=true;
                for(int k=0;k<count;++k) {
                    const auto& e=chain[begin+k];old.emplace_back(e.x,e.y);
                    const auto* hi=GetCellAt(e.cx,e.cy);const auto* lo=GetCellAt(e.cx+e.ey-e.y,e.cy-e.ex+e.x);
                    current&=hi && lo && hi->Level==first.high && lo->Level==first.high-4;
                }
                for(const auto& point:old)if(shapedContours[point.first+side*point.second])current=false;
                if(!current)continue;
                const auto& last=chain[begin+count-1];old.emplace_back(last.ex,last.ey);
                std::set<MapGenContours::Point> reusable(old.begin(),old.end());
                for(int attempt=0;attempt<24;++attempt) {
                    const uint32_t rawChoice=CoordHash(attempt,pass,rank);
                    const uint32_t choice=rawChoice;
                    const auto path=MapGenContours::LocalDetailPath(old,choice);if(path.empty())continue;
                    const int tx=last.ex-first.x,ty=last.ey-first.y;bool back=false;
                    for(size_t k=1;k<path.size();++k)back|=(path[k].first-path[k-1].first)*tx+(path[k].second-path[k-1].second)*ty<0;
                    bool clear=true;
                    for(size_t k=1;k+1<path.size();++k)if(occupied.count(path[k]) && !reusable.count(path[k])){clear=false;break;}
                    if(!clear)continue;
                    auto polygon=old;for(auto it=path.rbegin();it!=path.rend();++it)polygon.push_back(*it);
                    int left=side,top=side,right=0,bottom=0;
                    for(const auto pt:polygon){left=(std::min)(left,pt.first);right=(std::max)(right,pt.first);top=(std::min)(top,pt.second);bottom=(std::max)(bottom,pt.second);}
                    std::vector<std::pair<MapCell*,int>> proposed;
                    for(int y=top;y<bottom && clear;++y)for(int x=left;x<right;++x) {
                        if(!MapGenContours::Inside(polygon,x+.5,y+.5))continue;
                        auto* c=GetCellAt(x,y);if(!c || (c->Level!=first.high && c->Level!=first.high-4)){clear=false;break;}
                        proposed.emplace_back(c,c->Level==first.high?first.high-4:first.high);
                    }
                    if(!clear || !apply(proposed,first.high,2,&path))continue;
                    for(const auto& edit:proposed) {
                        const int x=CellX(edit.first),y=CellY(edit.first);
                        for(int yy=(std::max)(0,y-2);yy<=(std::min)(side-1,y+2);++yy)
                        for(int xx=(std::max)(0,x-2);xx<=(std::min)(side-1,x+2);++xx)shapedContours[xx+side*yy]=1;
                    }
                    ++pathChanges;backChanges+=back;changedPath=true;break;
                }
            }
        }
        if(!changedPath)break;
    }
    // Curved raster outlines can still contain long alternating one-cell
    // turns. Re-route those monotone arcs with uneven runs of at least two
    // cells, retaining their endpoints and the cliff's high side.
    contourPhase=1;
    int stairChanges=0;
    for(int sweep=0;sweep<2;++sweep) {
        struct Stair {std::vector<Edge> arc;uint32_t rank;};std::vector<Stair> stairs;
        for(const auto&chain:trace())for(size_t begin=0;begin+12<=chain.size();++begin) {
            const auto&first=chain[begin];const int ux=first.ex-first.x,uy=first.ey-first.y;
            int vx=0,vy=0,turns=0,run=0,maxRun=0,lastX=ux,lastY=uy,count=0;
            const int wanted=14+CoordHash(first.x,first.y,salt+sweep)%9;
            for(size_t j=begin;j<chain.size() && count<wanted;++j) {
                const auto&e=chain[j];const int ex=e.ex-e.x,ey=e.ey-e.y;
                if(ex!=ux || ey!=uy) {
                    if(!vx && !vy){if(ex*ux+ey*uy)break;vx=ex;vy=ey;}
                    else if(ex!=vx || ey!=vy)break;
                }
                if(ex==lastX && ey==lastY)++run;else{maxRun=(std::max)(maxRun,run);run=1;++turns;}
                lastX=ex;lastY=ey;++count;
            }
            maxRun=(std::max)(maxRun,run);
            if(count<12 || turns<5 || maxRun>3)continue;
            const auto&last=chain[begin+count-1];
            const int u=(last.ex-first.x)*ux+(last.ey-first.y)*uy;
            const int v=(last.ex-first.x)*vx+(last.ey-first.y)*vy;
            if(u<3 || v<3)continue;
            stairs.push_back({{chain.begin()+begin,chain.begin()+begin+count},CoordHash(first.x,first.y,salt^0x71AFu)});
        }
        std::sort(stairs.begin(),stairs.end(),[](const Stair&a,const Stair&b){return a.rank<b.rank;});
        for(const auto&stair:stairs) {
            if(stairChanges>=64)break;
            const auto&a=stair.arc.front();const auto&b=stair.arc.back();
            const int ux=a.ex-a.x,uy=a.ey-a.y;int vx=0,vy=0;
            for(const auto&e:stair.arc)if(e.ex-e.x!=ux || e.ey-e.y!=uy){vx=e.ex-e.x;vy=e.ey-e.y;break;}
            const int uCount=(b.ex-a.x)*ux+(b.ey-a.y)*uy,vCount=(b.ex-a.x)*vx+(b.ey-a.y)*vy;
            std::vector<int> oldHeight(uCount,-1);
            for(const auto&e:stair.arc)if(e.ex-e.x==ux && e.ey-e.y==uy) {
                const int u=(e.x-a.x)*ux+(e.y-a.y)*uy,v=(e.x-a.x)*vx+(e.y-a.y)*vy;
                oldHeight[u]=v;
            }
            // Try both sides of the old arc. A single biased staircase can
            // collide with a neighbouring terrace even when its mirror fits.
            for(int attempt=0;attempt<16;++attempt) {
                const uint32_t rank=CoordHash(attempt,sweep,stair.rank);
                const bool verticalFirst=(attempt&1)!=0;
                const int blocks=(std::min)(2+static_cast<int>(rank%2),(std::min)(uCount/2,vCount/2));
                if(blocks<1)continue;
                std::vector<int> uRuns(blocks,2),vRuns(blocks,2);
                for(int i=2*blocks;i<uCount;++i)++uRuns[CoordHash(i,0,rank)%blocks];
                for(int i=2*blocks;i<vCount;++i)++vRuns[CoordHash(i,1,rank)%blocks];
                std::vector<int> newHeight(uCount,-1);
                int u=0,v=0;for(int k=0;k<blocks;++k) {
                    if(verticalFirst)v+=vRuns[k];
                    for(int i=0;i<uRuns[k];++i)newHeight[u++]=v;
                    if(!verticalFirst)v+=vRuns[k];
                }
                bool safe=true;std::vector<std::pair<MapCell*,int>> proposed;
                const int handedness=ux*vy-uy*vx;
                for(int uu=0;uu<uCount && safe;++uu)for(int vv=0;vv<vCount;++vv) {
                    if(oldHeight[uu]<0 || std::abs(newHeight[uu]-oldHeight[uu])>4){safe=false;break;}
                    const double px=a.x+(uu+0.5)*ux+(vv+0.5)*vx,py=a.y+(uu+0.5)*uy+(vv+0.5)*vy;
                    auto*c=GetCellAt(static_cast<int>(std::floor(px)),static_cast<int>(std::floor(py)));
                    const bool oldHigh=((vv+0.5)>oldHeight[uu])==(handedness>0);
                    const bool newHigh=((vv+0.5)>newHeight[uu])==(handedness>0);
                    if(oldHigh==newHigh)continue;
                    if(!c || c->Level!=(oldHigh?a.high:a.high-4)){safe=false;break;}
                    proposed.emplace_back(c,newHigh?a.high:a.high-4);
                }
                if(safe && apply(proposed,a.high,1)) {
                    edits+=static_cast<int>(proposed.size());++stairChanges;break;
                }
            }
        }
    }
    int residual=0;
    for(const auto& chain:trace())for(size_t i=0;i<chain.size();) {
        const auto& e=chain[i];size_t j=i+1;
        while(j<chain.size() && chain[j].ex-chain[j].x==e.ex-e.x && chain[j].ey-chain[j].y==e.ey-e.y)++j;
        if(j-i>6){++residual;DiagLog("CLIFF-LONG (%d,%d) length=%zu bounded-search-or-fixed",e.x,e.y,j-i);}i=j;
    }
    DiagLog("CLIFF-PATH changed=%d back=%d residual=%d",pathChanges,backChanges,residual);
    DiagLog("CLIFF-STAIRS reroutes=%d",stairChanges);
    DiagLog("CLIFF-RUNS arcs=%zu breaks=%zu cells=%d",candidates.size(),changed.size(),edits);
    if(profile)std::printf("CONTOUR-EFFORT phases=%d/%d/%d\n",phaseAttempts[0],phaseAttempts[1],phaseAttempts[2]);
    if(profile)std::printf("CONTOUR-PROFILE art=%llu/%d exit=%llu/%d topology=%llu/%d cores=%llu/%d width=%llu/%d accepted=%d\n",
        contourTimes[0],contourCalls[0],contourTimes[1],contourCalls[1],contourTimes[2],contourCalls[2],contourTimes[3],contourCalls[3],contourTimes[4],contourCalls[4],contourCalls[5]);
}

bool RandomMapGenerator::PlateauWidthFits(
    const std::vector<std::pair<MapCell*, int>>& proposed) const
{
    if (proposed.empty()) return false;
    int minX = size_.workSide, minY = size_.workSide, maxX = 0, maxY = 0;
    std::vector<int> tiers;
    for (const auto& item : proposed)
    {
        minX = (std::min)(minX, CellX(item.first));
        minY = (std::min)(minY, CellY(item.first));
        maxX = (std::max)(maxX, CellX(item.first));
        maxY = (std::max)(maxY, CellY(item.first));
        tiers.push_back(item.second);
    }
    std::sort(tiers.begin(), tiers.end());
    tiers.erase(std::unique(tiers.begin(), tiers.end()), tiers.end());
    const int w = maxX - minX + 5, rows = maxY - minY + 5;
    std::vector<int> levels(static_cast<size_t>(w) * rows, -1);
    for (const auto& item : proposed)
        levels[CellX(item.first) - minX + 2 + (CellY(item.first) - minY + 2) * w] = item.second;
    for (int tier : tiers)
    {
        std::vector<uint8_t> core(levels.size(), 0), seen(levels.size(), 0);
        int first = -1;
        for (int y = 2; y < rows - 2; ++y)
        for (int x = 2; x < w - 2; ++x)
        {
            if (levels[x + y * w] != tier) continue;
            bool clear = true;
            for (int dy = -2; dy <= 2 && clear; ++dy)
            for (int dx = -2; dx <= 2; ++dx)
            {
                if (std::abs(dx) + std::abs(dy) > 2) continue;
                if (levels[x + dx + (y + dy) * w] != tier) { clear = false; break; }
            }
            if (clear)
            {
                core[x + y * w] = 1;
                first = x + y * w;
            }
        }
        if (first < 0) return false;
        std::vector<int> componentId(levels.size(), -1);
        std::vector<std::vector<int>> components;
        for (size_t seed = 0; seed < levels.size(); ++seed)
        {
            if (levels[seed] != tier || componentId[seed] >= 0) continue;
            const int id = static_cast<int>(components.size());
            std::vector<int> cells{static_cast<int>(seed)};
            componentId[seed] = id;
            for (size_t i = 0; i < cells.size(); ++i)
                for (int delta : {1, -1, w, -w})
                {
                    const int n = cells[i] + delta;
                    if (levels[n] == tier && componentId[n] < 0)
                    {
                        componentId[n] = id;
                        cells.push_back(n);
                    }
                }
            components.push_back(std::move(cells));
        }
        std::vector<std::vector<int>> largest(components.size());
        for (size_t seed = 0; seed < core.size(); ++seed)
        {
            if (!core[seed] || seen[seed]) continue;
            std::vector<int> pending{static_cast<int>(seed)};
            seen[seed] = 1;
            for (size_t i = 0; i < pending.size(); ++i)
                for (int delta : {1, -1, w, -w})
                {
                    const int n = pending[i] + delta;
                    if (core[n] && !seen[n]) { seen[n] = 1; pending.push_back(n); }
                }
            auto& best = largest[componentId[seed]];
            if (pending.size() > best.size()) best.swap(pending);
        }
        std::vector<uint8_t> covered(levels.size(), 0);
        for (size_t id = 0; id < components.size(); ++id)
        {
            if (largest[id].empty()) return false;
            for (int index : largest[id])
            for (int dy = -2; dy <= 2; ++dy)
            for (int dx = -2; dx <= 2; ++dx)
                covered[index + dx + dy * w] = 1;
            int unsupported = 0;
            for (int index : components[id]) if (!covered[index]) ++unsupported;
            const bool lowerShelf=tier<tiers.back();
            if (!lowerShelf && unsupported * 100 > static_cast<int>(components[id].size()) * 12) return false;
        }
    }
    return true;
}

bool RandomMapGenerator::RepairCliffLayout(
    std::vector<std::pair<MapCell*, int>>& proposed) const
{
    if (proposed.empty()) return true;
    const int side = size_.workSide;
    std::vector<int> levels(static_cast<size_t>(side) * side, -1);
    std::vector<int> indices(levels.size(), -1);
    int x0 = side, y0 = side, x1 = 0, y1 = 0;
    for (size_t i = 0; i < proposed.size(); ++i)
    {
        const int x = CellX(proposed[i].first), y = CellY(proposed[i].first);
        levels[x + side * y] = proposed[i].second;
        indices[x + side * y] = static_cast<int>(i);
        x0 = (std::min)(x0, x); y0 = (std::min)(y0, y);
        x1 = (std::max)(x1, x); y1 = (std::max)(y1, y);
    }
    const auto at = [&](int x, int y) {
        const MapCell* c = GetCellAt(x, y);
        if (!c || x < 0 || y < 0 || x >= side || y >= side) return -1;
        const int level = levels[x + side * y];
        return level < 0 ? c->Level : level;
    };
    for (int round = 0; round < 16; ++round)
    {
        bool changed = false;
        for (int y = (std::max)(1, y0); y <= (std::min)(side - 3, y1); ++y)
        for (int x = (std::max)(1, x0); x <= (std::min)(side - 3, x1); ++x)
        {
            const int low = at(x, y), high = low + 4;
            if (low < 0 || high > kMaxTerrainLevel
                || at(x - 1, y - 1) != high
                || at(x, y - 1) != high || at(x - 1, y) != high
                || at(x + 1, y - 1) != high || at(x + 1, y) != low
                || at(x - 1, y + 1) != high || at(x, y + 1) != low) continue;
            const int index = x + side * y;
            MapCell* c = GetCellAt(x, y);
            if (!IsPlaceholderTile(c) || IsRampArtCell(c) || IsPendingPlateauWaterFootprint(x, y)
                || c->SlopeIndex || c->OverlayTypeIndex >= 0
                || CoastalCliffLevelLimit(x, y) < high) continue;
            bool safe = true;
            for (int d = 0; d < 8; ++d)
            {
                const MapCell* n = GetCellAt(x + kDirX[d], y + kDirY[d]);
                const int level = at(x + kDirX[d], y + kDirY[d]);
                if (!n || !IsPlaceholderTile(n) || IsRampArtCell(n) || n->SlopeIndex
                    || std::abs(level - high) > 4) { safe = false; break; }
            }
            if (!safe) continue;
            levels[index] = high;
            if (indices[index] < 0)
            {
                indices[index] = static_cast<int>(proposed.size());
                proposed.emplace_back(c, high);
            }
            else proposed[indices[index]].second = high;
            changed = true;
        }
        if (!changed) break;
    }
    return CliffLayoutFits(proposed);
}

void RandomMapGenerator::RepairCliffHeightfield(const std::vector<MapCell*>* window)
{
    std::vector<std::pair<MapCell*, int>> proposed;
    if (window) {
        proposed.reserve(window->size());
        for (auto* c : *window) proposed.emplace_back(c,c->Level);
    } else {
        CellIterator it;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while (auto* c = it.Next()) proposed.emplace_back(c,c->Level);
    }
    // Consecutive NW-facing corners compete for the same facade subtiles.
    // Fill alternating notches once, before taking the immutable stamp field.
    // This changes the contour by one cell and preserves both cliff levels.
    std::vector<MapCell*> notches;
    for (const auto& item : proposed)
    {
        MapCell* c = item.first;
        const int x = CellX(c), y = CellY(c), low = c->Level;
        if (!IsPlaceholderTile(c) || IsRampArtCell(c) || IsPendingPlateauWaterFootprint(x, y)
            || c->SlopeIndex || low + 4 > kMaxTerrainLevel
            || ((x - y) & 3) >= 2 || (CliffMask(c) & 0xA0) != 0xA0) continue;
        bool collision = false;
        for (int sign : {-1, 1})
        {
            const auto* n = GetCellAt(x + sign, y - sign);
            if (n && n->Level == low && IsPlaceholderTile(n) && (CliffMask(n) & 0xA0) == 0xA0) collision = true;
        }
        if (!collision || CoastalCliffLevelLimit(x, y) < low + 4) continue;
        bool safe = true;
        for (int d = 0; d < 8; ++d)
        {
            const auto* n = GetCellAt(x + kDirX[d], y + kDirY[d]);
            if (!n || !IsPlaceholderTile(n) || IsRampArtCell(n) || n->SlopeIndex || n->OverlayTypeIndex >= 0
                || (n->AltFlags & AltCellFlags_ContainsBuilding) || std::abs(n->Level - (low + 4)) > 4)
                safe = false;
        }
        if (safe) notches.push_back(c);
    }
    for (auto& item : proposed)
        if (std::find(notches.begin(), notches.end(), item.first) != notches.end()) item.second += 4;
    RepairCliffLayout(proposed);
    int repaired = 0;
    for (const auto& item : proposed)
        if (item.first->Level != item.second)
        {
            item.first->Level = item.second;
            ++repaired;
        }
    DiagLog("CLIFF-LAYOUT filled=%d", repaired);
}

bool RandomMapGenerator::CliffLayoutFits(
    const std::vector<std::pair<MapCell*, int>>& proposed, bool requireExit) const
{
    if (proposed.empty()) return true;
    const int side = size_.workSide;
    std::vector<int> levels(static_cast<size_t>(side) * side, -1);
    std::vector<uint8_t> changed(levels.size(), 0);
    int minX = side, minY = side, maxX = 0, maxY = 0;
    for (const auto& item : proposed)
    {
        const int x = CellX(item.first), y = CellY(item.first);
        const bool moved = item.second != item.first->Level;
        if (moved && (IsPendingPlateauWaterFootprint(x, y) || IsReservedWaterfallApron(x,y) || IsReservedTerrainCorridor(x,y)
            || (protectPavedHighwayShoulders_ && highwayTerrainReservation_.count({x,y}))))
            return false;
        levels[x + side * y] = item.second;
        changed[x + side * y] = moved ? 1 : 0;
        minX = (std::min)(minX, x); minY = (std::min)(minY, y);
        maxX = (std::max)(maxX, x); maxY = (std::max)(maxY, y);
    }
    const int x0 = (std::max)(0, minX - 12), y0 = (std::max)(0, minY - 12);
    const int x1 = (std::min)(side - 1, maxX + 12);
    const int y1 = (std::min)(side - 1, maxY + 12);
    for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x)
    {
        const auto* c = GetCellAt(x, y);
        if (!c) continue;
        int& level = levels[x + side * y];
        if (level < 0) level = c->Level;
        if (IsPlaceholderTile(c))
            level = (std::min)(level, CoastalCliffLevelLimit(x, y));
    }
    const auto at = [&](int x, int y) {
        if (x < x0 || x > x1 || y < y0 || y > y1) return -1;
        return levels[x + side * y];
    };
    for (int y = y0 + 1; y + 2 <= y1; ++y)
    for (int x = x0 + 1; x + 2 <= x1; ++x)
    {
        const int low = at(x, y), high = low + 4;
        if (low < 0 || at(x - 1, y - 1) != high) continue;
        int horizontal = 0, vertical = 0;
        for (int step = 0; step < 3; ++step)
        {
            if (horizontal == step && at(x + step, y - 1) == high
                && at(x + step, y) == low) ++horizontal;
            if (vertical == step && at(x - 1, y + step) == high
                && at(x, y + step) == low) ++vertical;
        }
        if (horizontal < 2 || vertical < 2) continue;
        bool affected = false;
        for (int dy = -1; dy <= 2; ++dy)
        for (int dx = -1; dx <= 2; ++dx)
            if (changed[x + dx + side * (y + dy)]) affected = true;
        if (affected) return false;
    }
    if (!requireExit) return true;
    int floor = kMaxTerrainLevel;
    for (int level : levels) if (level >= 0) floor = (std::min)(floor, level);
    std::vector<uint8_t> seen(levels.size(), 0);
    for (const auto& item : proposed)
    {
        const int sx = CellX(item.first), sy = CellY(item.first);
        const int high = at(sx, sy);
        if (high <= floor || seen[sx + side * sy]) continue;
        std::vector<CellStruct> component{{static_cast<int16_t>(sx), static_cast<int16_t>(sy)}};
        seen[sx + side * sy] = 1;
        bool exit = false;
        for (size_t i = 0; i < component.size(); ++i)
        {
            const int x = component[i].X, y = component[i].Y;
            for (int dir = 0; dir < 8; dir += 2)
            {
                const int nx = kDirX[dir], ny = kDirY[dir];
                const int level = at(x + nx, y + ny);
                if (level == high && !seen[x + nx + side * (y + ny)])
                {
                    seen[x + nx + side * (y + ny)] = 1;
                    component.push_back({static_cast<int16_t>(x + nx), static_cast<int16_t>(y + ny)});
                }
                if (exit || level != high - 4
                    || !RampCorridorFits(x, y, nx, ny, 4, high, -1, -1, false, &levels)) continue;
                int bx = 0, by = 0, bw = 0, bh = 0;
                RampBuilderBlockRect(x, y, nx, ny, 4, bx, by, bw, bh);
                bool clear = RampBuilderBorderFits(bx, by, bw, bh, high, high - 4, &levels);
                for (int yy = by; yy < by + bh && clear; ++yy)
                for (int xx = bx; xx < bx + bw; ++xx)
                {
                    const auto* c = GetCellAt(xx, yy);
                    const int l = at(xx, yy);
                    if (!c || !IsPlaceholderTile(c) || IsRampArtCell(c)
                        || xx + yy <= l + size_.mapWidth + 12
                        || xx + yy > l + size_.mapWidth + 2 * (6 + size_.height) + 2
                        || xx - yy >= 2 * (4 + size_.width) - size_.mapWidth
                        || yy - xx >= size_.mapWidth - 8
                        || (l != high && l != high - 4)) { clear = false; break; }
                }
                exit = clear;
            }
        }
        if (!exit) return false;
    }
    return true;
}

// ============================================================================
    // PlaceLowBridges - low bridges (overlays 74..101)
//
    // User's rule: what is wanted is a "pure overlay bridge that needs no terrain at either end",
    // not the BridgeSet high bridges. Vanilla has this code in `LinkSameLevelRegions`
    // (74+col%4 / 92 / 94 / 96 / 98 + OverlayData), but its trigger is far too narrow: one body
    // of water must touch two reasonably large land regions at the same elevation at once. A
    // river is a long thin body of water and both ends usually belong to the same land region,
    // so a bridge is almost never seen.
//
    // So scan by geometry instead: find narrow channels 1..3 cells wide with flat land of equal
    // elevation at both ends and lay a 3-cell-wide overlay bridge across the water.
//
    // Overlay encoding (identical to LinkSameLevelRegions, see around 0x58fb95):
    //   horizontal bridge (crossing a vertical channel): first column 94, last 92, middle 74 + col % 4, OverlayData = row offset
    //   vertical bridge (crossing a horizontal channel):  first row 96,    last 98, middle 83 + row % 4, OverlayData = column offset
// ============================================================================
// Shortest land route between the three usable lanes at both bridge ends.
// Diagonal movement costs one cell and cannot cut an impassable corner.
// Existing bridges participate in every later candidate's search.
bool RandomMapGenerator::BridgeGroundWalkable(const MapCell* c)
{
    if(!c || c->SlopeIndex>=19 || (c->AltFlags&AltCellFlags_ContainsBuilding)
        || !IsWithinUsableArea({static_cast<int16_t>(CellX(c)),static_cast<int16_t>(CellY(c))},true))return false;
    if(MapGenBridgeTiles::Low(c->OverlayTypeIndex) || IsHighWoodBridgeClearance(CellX(c),CellY(c)))return true;
    if(IsCliffBackCovered(c) || IsWaterTile(c) || InRange(c->IsoTileTypeIndex,shoreTileIndex_,40))return false;
    if(const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height)) {
        const int land=LandTypeFromTerrainType(a->terrainType);if(land==2 || land==3)return false;
    }
    if(IsPlaceholderTile(c) && !c->SlopeIndex)for(int d=0;d<8;d+=2) {
        const auto* n=GetCellAt(CellX(c)+kDirX[d],CellY(c)+kDirY[d]);if(n && n->Level==c->Level+4)return false;
    }
    return true;
}

bool RandomMapGenerator::BridgeGroundLinked(const MapCell* a,const MapCell* b)
{
    if(!BridgeGroundWalkable(a) || !BridgeGroundWalkable(b))return false;
    int a0,a1,b0,b1;const int sx=CellX(b)-CellX(a),sy=CellY(b)-CellY(a);
    if(sx==1){a0=1;a1=2;b0=0;b1=3;}else if(sx==-1){a0=0;a1=3;b0=1;b1=2;}
    else if(sy==1){a0=3;a1=2;b0=0;b1=1;}else{a0=0;a1=1;b0=3;b1=2;}
    const auto& az=MapGenHills::Corners[a->SlopeIndex];const auto& bz=MapGenHills::Corners[b->SlopeIndex];
    return BridgeWalkLevel(a)+az[a0]==BridgeWalkLevel(b)+bz[b0] && BridgeWalkLevel(a)+az[a1]==BridgeWalkLevel(b)+bz[b1];
}

int RandomMapGenerator::BridgeLandDistance(int x,int y,int dx,int dy,int length,int distanceLimit)
{
    if(!cellSlots_ || length<1 || (dx!=0)==(dy!=0))return -2;
    const int side=size_.workSide,px=dy,py=dx;
    std::vector<int> distance(static_cast<size_t>(side)*side,-1);
    std::vector<uint8_t> targets(distance.size(),0);
    std::vector<MapCell*> queue;
    for (int p=0;p<3;++p)
    {
        auto* a=GetCellAt(x+px*p,y+py*p);
        auto* b=GetCellAt(x+dx*length+px*p,y+dy*length+py*p);
        if (!BridgeGroundWalkable(a) || !BridgeGroundWalkable(b)) return -2;
        distance[CellX(a)+side*CellY(a)]=0;queue.push_back(a);
        targets[CellX(b)+side*CellY(b)]=1;
    }
    for (size_t i=0;i<queue.size();++i)
    {
        auto* a=queue[i];const int ax=CellX(a),ay=CellY(a),index=ax+side*ay;
        if (targets[index]) return distance[index];
        if (distance[index] == distanceLimit) continue;
        for (int d=0;d<8;++d)
        {
            auto* b=GetCellAt(ax+kDirX[d],ay+kDirY[d]);
            if (!BridgeGroundWalkable(b)) continue;
            const int bi=CellX(b)+side*CellY(b);
            if (distance[bi]>=0) continue;
            if (d&1)
            {
                auto* h=GetCellAt(ax+kDirX[d],ay);
                auto* v=GetCellAt(ax,ay+kDirY[d]);
                if (!BridgeGroundLinked(a,h) || !BridgeGroundLinked(a,v) || !BridgeGroundLinked(h,b) || !BridgeGroundLinked(v,b)) continue;
            }
            else if (!BridgeGroundLinked(a,b)) continue;
            distance[bi]=distance[index]+1;queue.push_back(b);
        }
    }
    return -1;
}

bool RandomMapGenerator::BridgeSavesTravel(int x, int y, int dx, int dy, int length)
{
    const int before=BridgeLandDistance(x,y,dx,dy,length);
    bool useful=before==-1 || (before>=0 && before-length>30);
    const int density=config_.connectivity;
    if(density==0)useful=false;
    else if(useful) {
        const int cx=x+dx*length/2+dy,cy=y+dy*length/2+dx;
        const int spacing=30+(100-density);
        // Nearby candidates for the same crossing share the density decision.
        if(density<100 && !(density>=50 && before==-1)
            && CoordHash(cx/8,cy/8,config_.mapRngSeed^0xB21Du)%100u>=unsigned(40*density/100))useful=false;
        for(const auto& other:placedBridges_)
            if(std::abs(other.X-cx)<spacing && std::abs(other.Y-cy)<spacing)useful=false;
    }
    DiagLog("BRIDGE-BENEFIT (%d,%d) dir=(%d,%d) before=%d after=%d accepted=%d",x,y,dx,dy,before,length,useful?1:0);
    return useful;
}

// Match the editor Lua probe against current TMP metadata rather than stale
// RecalcAttributes flags. Placement and pathfinding also call this before the
// final attribute pass, while trial transactions are still being evaluated.
template<typename SurfaceLookup>
bool RandomMapGenerator::IsCliffBackCovered(const MapCell* cell, const SurfaceLookup& cellAt) const
{
    if(!cell || cell->SlopeIndex)return false;
    const auto* frame=TileCellAttrAt(cell->IsoTileTypeIndex,cell->Height);
    if (!frame || !frame->hasFrame || frame->rampType || !MapGenHills::CanBeCoveredByCliff(frame->terrainType)) return false;
    const int x=static_cast<int16_t>(cell->MapCoords&0xffff);
    const int y=static_cast<int16_t>(static_cast<uint32_t>(cell->MapCoords)>>16);
    if (MapGenBridgeTiles::Low(cell->OverlayTypeIndex)) return false;
    return MapGenHills::HasCliffBackAbove(x,y,cell->Level,[&](int nx,int ny,int minimumLevel) {
        const auto* higher = cellAt(nx,ny);
        if (!higher || higher->Level < minimumLevel) return -1;
        const auto* rock = TileCellAttrAt(higher->IsoTileTypeIndex,higher->Height);
        return rock && rock->hasFrame ? static_cast<int>(rock->terrainType) : -1;
    }) && !MapGenBridgeTiles::UnderHighDeck(x,y,[&](int nx,int ny) {
        const auto* neighbor = cellAt(nx,ny);
        return neighbor ? neighbor->OverlayTypeIndex : -1;
    });
}

bool RandomMapGenerator::IsCliffBackCovered(const MapCell* cell) const
{
    return IsCliffBackCovered(cell,[&](int x,int y) { return GetCellAt(x,y); });
}

// Endpoint terrain must come from the TMP frame, before cached LandType
// attributes have been refreshed. Dry sand is allowed; water-heavy beach is not.
template<typename SurfaceLookup>
bool RandomMapGenerator::BridgeEndsOnLand(int x,int y,int dx,int dy,int length,const SurfaceLookup& cellAt,
    const StartingAreaPlan* starts)
{
    const auto* origin=cellAt(x,y);
    if(!origin)return false;
    const auto dryRow=[&](int end) {
        for(int lane=0;lane<3;++lane) {
            const auto*c=cellAt(x+dx*end+dy*lane,y+dy*end+dx*lane);
            if(!c || c->Level!=origin->Level || IsWaterTile(c) || IsRampArtCell(c)
                || c->SlopeIndex || IsCliffFamilyTile(c) || IsStartClearArea(CellX(c),CellY(c),starts)
                || IsCliffBackCovered(c,cellAt)) return false;
            const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            const int land=a?LandTypeFromTerrainType(a->terrainType):c->LandType;
            if(land==2 || land==6)return false;
        }
        return true;
    };
    // End images reach one row beyond their overlays. The visible apron
    // must stay on the same dry level as all three bridge lanes.
    return dryRow(0) && dryRow(length)
        && (length==0 || (dryRow(-1) && dryRow(length+1)));
}

bool RandomMapGenerator::BridgeEndsOnLand(int x,int y,int dx,int dy,int length)
{
    return BridgeEndsOnLand(x,y,dx,dy,length,[&](int px,int py) { return GetCellAt(px,py); });
}

bool RandomMapGenerator::CanHostLowBridgeDeck(const MapCell* cell, int level, bool reserveStart,
    const StartingAreaPlan* starts) const
{
    return cell && cell->Level == level && !cell->SlopeIndex && cell->OverlayTypeIndex == -1
        && !(cell->AltFlags & AltCellFlags_ContainsBuilding)
        && !IsCliffFamilyTile(cell) && !IsPavedRoadTile(cell) && !IsPavedRoadEndTile(cell)
        && (!reserveStart || !IsStartClearArea(CellX(cell),CellY(cell),starts));
}

std::vector<RandomMapGenerator::LowBridgeSite> RandomMapGenerator::SurveyLowBridges(
    bool enforceIslandPolicy, LowBridgeApproach approach, const MapGenConnections::Snapshot* plannedTerrain,
    const StartingAreaPlan* starts)
{
    if (!config_.connectivity || !cellSlots_ || waterTileIndex_ < 0 || EnvFlagSet("RMG_NOBRIDGE")) return {};
    // The relief planner can test candidate grades before commit. Use the
    // same TMP, visibility and landing checks as the live bridge survey.
    std::map<MapGenConnections::XY,MapCell> changed;
    if (plannedTerrain) for (const auto& entry : plannedTerrain->cells) {
        const auto* live = GetCellAt(entry.first.first,entry.first.second);
        if (!live) continue;
        const auto& p = entry.second;
        if (std::tie(live->IsoTileTypeIndex,live->Height,live->Level,live->SlopeIndex,live->OverlayTypeIndex,live->OverlayData)
            == std::tie(p.tile,p.sub,p.level,p.ramp,p.overlay,p.overlayData)) continue;
        auto& cell = changed.emplace(entry.first,*live).first->second;
        cell.IsoTileTypeIndex = p.tile;
        cell.Height = static_cast<uint8_t>(p.sub);
        cell.Level = p.level;
        cell.SlopeIndex = static_cast<uint8_t>(p.ramp);
        cell.OverlayTypeIndex = p.overlay;
        cell.OverlayData = static_cast<uint8_t>(p.overlayData);
    }
    const auto cellAt = [&](int x,int y) -> const MapCell* {
        if (!changed.empty()) {
            const auto found = changed.find({x,y});
            if (found != changed.end()) return &found->second;
        }
        return GetCellAt(x,y);
    };
    const int maxSpan=MapGenBridgeTiles::LowMaximumWater;
    const bool paved = approach == LowBridgeApproach::Paved;
    const auto cleanLand=[&](const MapCell* c, bool deck = true) {
        if(!c || !CanHostLowBridgeDeck(c,c->Level,deck,starts) || IsWaterTile(c) || IsRampArtCell(c)) return false;
        if(const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height))
            if(LandTypeFromTerrainType(a->terrainType)==2)return false;
        return !InRange(c->IsoTileTypeIndex,cliffRampsIndex_,20);
    };
    const auto channel=[&](const MapCell* c) {
        if(!c)return false;
        if(IsWaterTile(c))return true;
        const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        return IsShoreTile(c) && a && a->terrainType!=14;
    };
    const auto pavedLandingFits = [&](int x, int y, int dx, int dy, int level) {
        // The end overlay can sit on dry beach. The adjoining paved image
        // needs plain ground, and only its first row may touch the shore.
        for (int step = 1; step <= MapGenBridgeTiles::ApproachRows(true); ++step)
            for (int lane = 0; lane < 3; ++lane) {
                const int px = x+dx*step+std::abs(dy)*lane;
                const int py = y+dy*step+std::abs(dx)*lane;
                const auto* cell = cellAt(px,py);
                // Flat pavement is allowed in an outer starting-area
                // shoulder. The deck and building apron stay separate.
                if (!cleanLand(cell,false) || cell->Level != level || IsShoreTile(cell)
                    || IsCliffFamilyTile(cell) || IsStartBuildingApron(px,py,starts)
                    || IsCliffBackCovered(cell,cellAt)) return false;
                if (step == 1) continue;
                for (int oy = -1; oy <= 1; ++oy) for (int ox = -1; ox <= 1; ++ox) {
                    const auto* neighbor = cellAt(px+ox,py+oy);
                    if (IsShoreTile(neighbor) && RoadNeedsShoreSetback(level,neighbor->Level,true)) return false;
                }
            }
        return true;
    };
    std::vector<LowBridgeSite> candidates;
    std::set<std::tuple<int,int,int,int,int>> offered;
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* live=it.Next()) {
        const int x=CellX(live),y=CellY(live);
        const auto* cell=changed.empty() ? live : cellAt(x,y);
        if(!cleanLand(cell))continue;
        const int level=cell->Level;
        for(int dir=0;dir<2;++dir) {
            const int dx=dir==0,dy=1-dx;
            bool ok=true;
            for(int p=0;p<3;++p) {
                const auto* c=cellAt(x+dy*p,y+dx*p);
                if(!cleanLand(c) || c->Level!=level){ok=false;break;}
            }
            if(!ok)continue;
            int span=0;
            while(span<=maxSpan) {
                const auto* water=cellAt(x+dx*(span+1),y+dy*(span+1));
                if(!channel(water))break;
                ++span;
            }
            if(span<1 || span>maxSpan)continue;
            for(int p=0;p<3 && ok;++p)for(int k=1;k<=span;++k) {
                const auto* c=cellAt(x+dx*k+dy*p,y+dy*k+dx*p);
                if(!CanHostLowBridgeDeck(c,level,true,starts) || (!channel(c) && !cleanLand(c))){ok=false;break;}
            }
            if(!ok)continue;
            const int fx=x+dx*(span+1),fy=y+dy*(span+1);
            // Find the nearest complete dry three-lane endpoint independently
            // on each bank. Extra land deck is only allowed for a real shore.
            const auto findEnd = [&](int startX, int startY, int outward) {
                for (int offset = 0; offset <= 5; ++offset) {
                    const int px = startX+dx*outward*offset, py = startY+dy*outward*offset;
                    if (!BridgeEndsOnLand(px,py,dx,dy,0,cellAt,starts)) continue;
                    const bool apronFits = paved ? pavedLandingFits(px,py,dx*outward,dy*outward,level)
                        : BridgeEndsOnLand(px+dx*outward,py+dy*outward,dx,dy,0,cellAt,starts);
                    if (apronFits) return offset;
                }
                return -1;
            };
            const int nearOffset = findEnd(x,y,-1), farOffset = findEnd(fx,fy,1);
            if (nearOffset < 0 || farOffset < 0) continue;
            const int nx=x-dx*nearOffset,ny=y-dy*nearOffset,length=span+1+nearOffset+farOffset;
            // Separate water scans can extend to the same two dry rows.
            // Offer a confirmed span only once to the bridge planner.
            const auto key = std::make_tuple(nx,ny,dir,length,level);
            if (offered.count(key)) continue;
            for(int p=0;p<3 && ok;++p)for(int k=-nearOffset;k<=span+1+farOffset;++k) {
                if(k>=1 && k<=span)continue;
                const auto* c=cellAt(x+dx*k+dy*p,y+dy*k+dx*p);
                if(!CanHostLowBridgeDeck(c,level,true,starts) || (!channel(c) && !cleanLand(c))){ok=false;break;}
            }
            if (!ok || !BridgeSpanVisible(nx, ny, dx, dy, length + 1, level, plannedTerrain)) continue;
            const MapGenConnections::XY first{nx+dy-dx,ny+dx-dy};
            const MapGenConnections::XY last{nx+dy+dx*(length+1),ny+dx+dy*(length+1)};
            if (enforceIslandPolicy && !AllowsIslandCrossing(first,last)) continue;
            offered.insert(key);
            candidates.push_back({nx,ny,dx,dy,length,level,CoordHash(nx,ny,config_.mapRngSeed^0xB21Du)});
        }
    }
    return candidates;
}

MapGenConnections::BridgeBankAreas RandomMapGenerator::MeasureBridgeBanks(const MapGenConnections::Snapshot& scene)
{
    return MapGenConnections::BridgeBankAreas(scene, [this](MapGenConnections::XY at) {
        return IsWithinUsableArea({static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)}, true);
    });
}

void RandomMapGenerator::PlaceLowBridges()
{
    auto candidates = SurveyLowBridges();
    if (candidates.empty()) return;
    const auto banks = MeasureBridgeBanks(CaptureTerrainConnections());
    candidates.erase(std::remove_if(candidates.begin(), candidates.end(), [&](LowBridgeSite& c) {
        const MapGenConnections::XY first{c.x+c.dy, c.y+c.dx};
        const MapGenConnections::XY last{first.first+c.dx*c.length, first.second+c.dy*c.length};
        c.regionA = banks.Component(first);
        c.regionB = banks.Component(last);
        const int areaA = banks.Area(first), areaB = banks.Area(last);
        if (banks.SupportsWoodBridge(first) && banks.SupportsWoodBridge(last)) return false;
        DiagLog("LOWBRIDGE rejected bank ends=%d,%d-%d,%d area=%d,%d",first.first,first.second,last.first,last.second,areaA,areaB);
        return true;
    }), candidates.end());
    // Geometry is collected before placement, so scanning order cannot choose
    // a long crossing ahead of a nearby shorter one. Equal lengths use the
    // map seed, while every acceptance still sees bridges already placed.
    std::sort(candidates.begin(),candidates.end(),[](const LowBridgeSite& a,const LowBridgeSite& b) {
        if(a.length!=b.length)return a.length<b.length;
        if(a.rank!=b.rank)return a.rank<b.rank;
        return std::tie(a.x,a.y,a.dx)<std::tie(b.x,b.y,b.dx);
    });
    std::vector<int> visitOrder;
    if(sourceIslandLabels_.empty() && config_.connectivity>=50 && !candidates.empty()) {
        std::set<int> mainRegions;std::vector<int> edges;
        for(size_t i=0;i<candidates.size();++i) {
            const auto& c=candidates[i];
            if(c.regionA==c.regionB)continue;
            mainRegions.insert(c.regionA);mainRegions.insert(c.regionB);edges.push_back(static_cast<int>(i));
        }
        if(mainRegions.size()>1 && mainRegions.size()<=16) {
            std::vector<int> parent(banks.ComponentCount());for(size_t i=0;i<parent.size();++i)parent[i]=static_cast<int>(i);
            const auto root=[](const std::vector<int>& p,int v){while(p[v]!=v)v=p[v];return v;};
            auto graph=parent;
            for(int edge:edges)graph[root(graph,candidates[edge].regionA)]=root(graph,candidates[edge].regionB);
            const int spacing=30+(100-config_.connectivity);
            const auto separated=[&](const LowBridgeSite& a,const LowBridgeSite& b) {
                const int ax=a.x+a.dx*a.length/2+a.dy,ay=a.y+a.dy*a.length/2+a.dx;
                const int bx=b.x+b.dx*b.length/2+b.dy,by=b.y+b.dy*b.length/2+b.dx;
                return std::abs(ax-bx)>=spacing || std::abs(ay-by)>=spacing;
            };
            std::vector<int> chosen,best;int nodes=0,bestCost=0x7fffffff;
            const auto search=[&](const auto& self,const std::vector<int>& state,int cost)->void {
                if(++nodes>4096 || cost>=bestCost)return;
                std::map<int,std::set<int>> forests;
                for(int id:mainRegions)forests[root(graph,id)].insert(root(state,id));
                std::set<int> groups;
                for(const auto& forest:forests)if(forest.second.size()>1)groups.insert(forest.second.begin(),forest.second.end());
                if(groups.empty()){best=chosen;bestCost=cost;return;}
                std::vector<int> feasible;
                for(int edge:edges) {
                    const auto& c=candidates[edge];if(root(state,c.regionA)==root(state,c.regionB))continue;
                    bool clear=true;for(int old:chosen)if(!separated(c,candidates[old])){clear=false;break;}
                    if(clear)for(const auto& old:placedBridges_) {
                        const int cx=c.x+c.dx*c.length/2+c.dy,cy=c.y+c.dy*c.length/2+c.dx;
                        if(std::abs(old.X-cx)<spacing && std::abs(old.Y-cy)<spacing){clear=false;break;}
                    }
                    if(clear)feasible.push_back(edge);
                }
                // A cheap central crossing must not consume the spacing of
                // another main bank's only viable bridge. Search that bank first.
                std::vector<int> choices;
                for(int group:groups) {
                    std::vector<int> crossing;
                    for(int edge:feasible)if(root(state,candidates[edge].regionA)==group || root(state,candidates[edge].regionB)==group)crossing.push_back(edge);
                    if(crossing.empty())return;
                    if(choices.empty() || crossing.size()<choices.size())choices=std::move(crossing);
                }
                for(int edge:choices) {
                    const auto& c=candidates[edge];auto next=state;next[root(next,c.regionA)]=root(next,c.regionB);
                    chosen.push_back(edge);self(self,next,cost+c.length);chosen.pop_back();if(nodes>4096)break;
                }
            };
            search(search,parent,0);visitOrder=best;
            DiagLog("BRIDGE-PLAN main=%zu candidates=%zu nodes=%d selected=%zu length=%d",mainRegions.size(),edges.size(),nodes,best.size(),best.empty()?0:bestCost);
        }
    }
    std::vector<uint8_t> priority(candidates.size(),0);for(int i:visitOrder)priority[i]=1;
    for(size_t i=0;i<candidates.size();++i)if(!priority[i])visitOrder.push_back(static_cast<int>(i));
    int built=0;
    for(int choice:visitOrder) {
        const auto& c=candidates[choice];
        const int cx=c.x+c.dx*c.length/2+c.dy,cy=c.y+c.dy*c.length/2+c.dx;
        if(config_.connectivity==100 && std::any_of(placedBridges_.begin(),placedBridges_.end(),[&](const CellStruct& other) {
            return std::abs(other.X-cx)<30 && std::abs(other.Y-cy)<30;
        }))continue;
        if (TryPlaceLowBridge(c)) ++built;
    }
    if(built)DiagLog("LOWBRIDGE candidates=%zu built=%d",candidates.size(),built);
}

bool RandomMapGenerator::TryPlaceLowBridge(const LowBridgeSite& bridge, bool required)
{
    using namespace MapGenConnections;
    const auto& c = bridge;
    const XY first{c.x+c.dy,c.y+c.dx};
    const XY last{first.first+c.dx*c.length,first.second+c.dy*c.length};
    if (!AllowsIslandCrossing({first.first-c.dx,first.second-c.dy},{last.first+c.dx,last.second+c.dy})
        || !BridgeEndsOnLand(c.x,c.y,c.dx,c.dy,c.length)
        || !BridgeSpanVisible(c.x,c.y,c.dx,c.dy,c.length+1,c.level)) return false;
    for (int lane = 0; lane < 3; ++lane) for (int station = 0; station <= c.length; ++station) {
        const int x = c.x+c.dx*station+c.dy*lane, y = c.y+c.dy*station+c.dx*lane;
        const auto* cell = GetCellAt(x,y);
        if (!CanHostLowBridgeDeck(cell,c.level)) return false;
    }
    if (!required && !BridgeSavesTravel(c.x,c.y,c.dx,c.dy,c.length)) return false;
    for (int lane = 0; lane < 3; ++lane) for (int station = 0; station <= c.length; ++station) {
        auto* tile = GetCellAt(c.x+c.dx*station+c.dy*lane,c.y+c.dy*station+c.dx*lane);
        tile->OverlayTypeIndex = MapGenBridgeTiles::LowOverlay(c.dx != 0,c.dx ? c.x : c.y,station,c.length);
        tile->OverlayData = static_cast<uint8_t>(lane);
    }
    PlaceBridgeRepairHuts({LowBridgeRepairEnd(first,c.level,c.dx ? 94 : 96),LowBridgeRepairEnd(last,c.level,c.dx ? 92 : 98)});
    RecordBridge(c.x,c.y,c.dx,c.dy,c.length);
    return true;
}

// ============================================================================
    // StraightRampAt - vanilla Builder4..7's isometric straight bands with complete end pieces
// ============================================================================
int RandomMapGenerator::RampSpacing() const
{
    const int density=config_.connectivity;
    return density>=50 ? 16+(100-density)*48/50 : 64+(50-density)*2;
}

bool RandomMapGenerator::IsOrdinaryFusionShoulder(int x, int y, int level) const
{
    for (const auto& shoulder : ordinaryFusionShoulders_) {
        if (level != shoulder.level) continue;
        const int dx = x - shoulder.x, dy = y - shoulder.y;
        const int depth = -dx * shoulder.intoX - dy * shoulder.intoY;
        const int tangent = shoulder.intoX ? dy : dx;
        if (depth >= 0 && depth <= 18 && std::abs(tangent) <= shoulder.halfWidth + 4) return true;
    }
    return false;
}

bool RandomMapGenerator::RampPlacementAllowed(int x,int y,int region,int level) const
{
    if (!requiredRamp_ && IsOrdinaryFusionShoulder(x, y, level)) return false;
    const int density=config_.connectivity;
    if(density==100)return true;
    if(density==0)return false;
    if(requiredRamp_ && density>=50)return true;
    // Thin whole plateau boundaries, rather than retrying nearby anchors until
    // a low-density random rejection is inevitably bypassed.
    if(density<50 && CoordHash(region,level,config_.mapRngSeed^0xC011EC7u)%100u>=unsigned(2*density))return false;
    const int spacing=RampSpacing();
    for(const auto& ramp:placedRamps_)
        if(ramp.region==region && ramp.level==level
            && std::abs(ramp.x-x)+std::abs(ramp.y-y)<spacing)return false;
    return true;
}

void RandomMapGenerator::RecordBridge(int x,int y,int dx,int dy,int length)
{
    placedBridges_.push_back({static_cast<int16_t>(x+dx*length/2+dy),
                              static_cast<int16_t>(y+dy*length/2+dx)});
}

bool RandomMapGenerator::StraightRampAt(MapRegion* owner, MapCell* highCell, int lowId, bool preview,
                                         int span, CellStruct downhill)
{
    if (config_.connectivity == 0 || span < 8 || span > 12 || (span & 1) != 0)
        return false;
    const int half = span / 2;
    if (owner == nullptr || highCell == nullptr || workCells_ == nullptr
        || rampBaseIndex_ < 0 || slopeSetPiecesIndex_ < 0
        || !IsPlaceholderTile(highCell) || highCell->Level != owner->level
        || EnvFlagSet("RMG_NOSTRAIGHTRAMP"))
        return false;

    const int hx = CellX(highCell);
    const int hy = CellY(highCell);
    const int side = size_.workSide;
    if (!RampPlacementAllowed(hx,hy,owner->id,owner->level))return false;
    if (workCells_[hx + side * hy].data[14] != owner->id)
        return false;

    for (int d = 0; d < 8; d += 2)
    {
        const int nx = kDirX[d];
        const int ny = kDirY[d];
        if ((downhill.X || downhill.Y) && (nx != downhill.X || ny != downhill.Y)) continue;
        const MapCell* low = GetCellAt(hx + nx, hy + ny);
        if (low == nullptr || low->Level != owner->level - 4 || IsWaterTile(low))
            continue;
        const int targetId = workCells_[(hx + nx) + side * (hy + ny)].data[14];
        const MapRegion* target = FindRegionById(targetId);
        if (targetId < 0 || (lowId >= 0 && targetId != lowId)
            || target == nullptr || target->level != low->Level || target->waterFamily)
            continue;

        bool clear = RampCorridorFits(hx, hy, nx, ny, half, owner->level,
                                      owner->id, targetId, true);
        if (!clear)
            continue;

        CellStruct from{};
        CellStruct to{};
        int made = 0;
        int bx = 0, by = 0, bw = 0, bh = 0;
        RampBuilderBlockRect(hx, hy, nx, ny, half, bx, by, bw, bh);
        // Builders may carve across two separate high shoulders. Verify their
        // actual landing edges, then commit the complete block transaction.
        struct RampSaved { MapCell* c; MapCell value; WorkCell work; };
        std::vector<RampSaved> saved;
        const auto oldRng=rng_;
        const auto oldPreview=foundationPreview_;const int oldSelection=currentBuildingType_;
        for(int y=by-1;y<=by+bh;++y)for(int x=bx-1;x<=bx+bw;++x)
            if(auto*c=GetCellAt(x,y))saved.push_back({c,*c,WorkAt(x,y)});
        // Preserve each previously connected high shoulder independently.
        // Separate plateaus in the border are allowed to remain separate.
        std::vector<std::vector<MapCell*>> highGroups;
        int remainingHigh=0;
        for(const auto& old:saved)if(old.c->Level==owner->level && !old.c->SlopeIndex
            && IsPlaceholderTile(old.c))++remainingHigh;
        std::vector<uint8_t> beforeSeen(static_cast<size_t>(side)*side,0);
        for(const auto&old:saved) {
            auto*start=old.c;const int root=CellX(start)+side*CellY(start);
            if(beforeSeen[root] || start->Level!=owner->level || start->SlopeIndex
                || !IsPlaceholderTile(start))continue;
            std::vector<MapCell*> group,queue{start};beforeSeen[root]=1;
            for(size_t i=0;i<queue.size();++i) {
                auto*c=queue[i];const int x=CellX(c),y=CellY(c);
                if(x>=bx-1 && x<=bx+bw && y>=by-1 && y<=by+bh) {
                    group.push_back(c);
                    if(--remainingHigh==0)break;
                }
                for(int d=0;d<8;d+=2) {
                    auto*n=GetCellAt(x+kDirX[d],y+kDirY[d]);
                    if(!n || n->Level!=owner->level || n->SlopeIndex || !IsPlaceholderTile(n))continue;
                    const int id=CellX(n)+side*CellY(n);
                    if(!beforeSeen[id]){beforeSeen[id]=1;queue.push_back(n);}
                }
            }
            highGroups.push_back(std::move(group));
        }
        if (ny < 0)
        {
            from = CellStruct{ static_cast<int16_t>(hx + half), static_cast<int16_t>(hy - 1) };
            to = CellStruct{ static_cast<int16_t>(hx - half), static_cast<int16_t>(hy - 1) };
            made = RampBuilder5(owner, from, to, targetId);
        }
        else if (ny > 0)
        {
            from = CellStruct{ static_cast<int16_t>(hx - half), static_cast<int16_t>(hy + 1) };
            to = CellStruct{ static_cast<int16_t>(hx + half), static_cast<int16_t>(hy + 1) };
            made = RampBuilder7(owner, from, to, targetId);
        }
        else if (nx < 0)
        {
            from = CellStruct{ static_cast<int16_t>(hx - 1), static_cast<int16_t>(hy - half) };
            to = CellStruct{ static_cast<int16_t>(hx - 1), static_cast<int16_t>(hy + half) };
            made = RampBuilder4(owner, from, to, targetId);
        }
        else
        {
            from = CellStruct{ static_cast<int16_t>(hx + 1), static_cast<int16_t>(hy + half) };
            to = CellStruct{ static_cast<int16_t>(hx + 1), static_cast<int16_t>(hy - half) };
            made = RampBuilder6(owner, from, to, targetId);
        }
        if (made) {
            static const int sx[]={0,1,0,-1,0},sy[]={0,0,1,0,-1};
            for(const auto& old:saved) {
                const auto*c=old.c;const int slope=c->SlopeIndex;
                if(slope<1 || slope>4)continue;
                // A straight slope's high edge must reach the plateau; its
                // low edge must reach the lower ground. Intermediate rows
                // meet the next slope row and are checked by the same rule.
                for(int sign:{-1,1}) {
                    const auto*n=GetCellAt(CellX(c)+sign*sx[slope],CellY(c)+sign*sy[slope]);
                    const int edge=c->Level+(sign>0?1:0);
                    if(!n || (!IsRampArtCell(n) && (n->SlopeIndex || n->Level!=edge))
                        || (n->SlopeIndex==slope && n->Level!=c->Level+sign))made=0;
                }
            }
            if(made) {
                for(const auto&group:highGroups) {
                    std::vector<MapCell*> required;
                    for(auto*c:group)if(c->Level==owner->level && c->SlopeIndex==0
                        && IsPlaceholderTile(c))required.push_back(c);
                    if(!RampHighlandConnected(required)){made=0;break;}
                }
            }
        }
        if(preview || !made) {
            for(const auto& old:saved){*old.c=old.value;WorkAt(CellX(old.c),CellY(old.c))=old.work;}
            rng_=oldRng;foundationPreview_=oldPreview;currentBuildingType_=oldSelection;
        }
        if (made != 0) {
            if(!preview) {
                placedRamps_.push_back({hx,hy,owner->id,owner->level});
                RampTransaction transaction{hx,hy,owner->level,{}};
                for(const auto& old:saved)if(std::memcmp(old.c,&old.value,sizeof(MapCell))
                    || std::memcmp(&WorkAt(CellX(old.c),CellY(old.c)),&old.work,sizeof(WorkCell)))
                    transaction.before.push_back({old.value,old.work});
                rampTransactions_.push_back(std::move(transaction));
            }
            return true;
        }
    }
    return false;
}

bool RandomMapGenerator::PlanRampApproach(int hx, int hy, int nx, int ny, int high,
                                         std::vector<int>* levels) const
{
    int bx, by, bw, bh;
    RampBuilderBlockRect(hx, hy, nx, ny, 4, bx, by, bw, bh);
    const auto along = [&](int x,int y) { return (x-hx)*nx+(y-hy)*ny; };
    const auto inApproach = [&](int x,int y) {
        const int across = (y-hy)*nx-(x-hx)*ny;
        return x >= bx && x < bx+bw && y >= by && y < by+bh
            && std::abs(across) <= 4 && along(x,y) >= -2 && along(x,y) <= 6;
    };
    const auto project = [&](int x,int y,int level) {
        if (!inApproach(x,y)) return level;
        return along(x,y) <= 0 ? high : high-4;
    };
    int changed = 0;
    if (levels) { levels->clear(); levels->reserve(bw*bh); }
    for (int y = by; y < by+bh; ++y) for (int x = bx; x < bx+bw; ++x) {
        const auto* cell = GetCellAt(x,y);
        if (!cell || !IsPlaceholderTile(cell) || IsWaterTile(cell) || IsRampArtCell(cell) || cell->SlopeIndex
            || cell->OverlayTypeIndex >= 0 || IsPendingPlateauWaterFootprint(x,y)
            || (cell->Level != high && cell->Level != high-4)) return false;
        for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) {
            const auto* neighbor = GetCellAt(x+dx,y+dy);
            if (neighbor && IsRampArtCell(neighbor)) return false;
        }
        const int level = project(x,y,cell->Level);
        if (level != cell->Level && ++changed > 36) return false;
        if (inApproach(x,y) && level > CoastalCliffLevelLimit(x,y)) return false;
        for (int dir = 0; dir < 8; ++dir) {
            const int xx = x+kDirX[dir], yy = y+kDirY[dir];
            const auto* neighbor = GetCellAt(xx,yy);
            if (neighbor && std::abs(project(xx,yy,neighbor->Level)-level) > 4) return false;
        }
        if (levels) levels->push_back(level);
    }
    return true;
}

bool RandomMapGenerator::RepairRampApproach(MapRegion* owner, MapCell* highCell, int lowId, CellStruct downhill)
{
    if (config_.connectivity == 0 || !owner || !highCell || highCell->Level != owner->level
        || !IsPlaceholderTile(highCell) || EnvFlagSet("RMG_NOSTRAIGHTRAMP")) return false;
    const int hx = CellX(highCell), hy = CellY(highCell), side = size_.workSide;
    if(!RampPlacementAllowed(hx,hy,owner->id,owner->level))return false;
    struct Saved { MapCell* cell; RampCellBackup before; };
    for (int d = 0; d < 8; d += 2)
    {
        const int nx = kDirX[d], ny = kDirY[d];
        if ((downhill.X || downhill.Y) && (nx != downhill.X || ny != downhill.Y)) continue;
        const MapCell* low = GetCellAt(hx + nx, hy + ny);
        if (!low || low->Level != owner->level - 4) continue;
        const int targetId = workCells_[hx + nx + side * (hy + ny)].data[14];
        const MapRegion* target = FindRegionById(targetId);
        if (!target || target->waterFamily || target->level != low->Level
            || (lowId >= 0 && targetId != lowId)) continue;
        int bx = 0, by = 0, bw = 0, bh = 0;
        RampBuilderBlockRect(hx, hy, nx, ny, 4, bx, by, bw, bh);
        if (!RampBuilderBorderFits(bx,by,bw,bh,owner->level,target->level)) continue;
        std::vector<int> levels;
        if (!PlanRampApproach(hx,hy,nx,ny,owner->level,&levels)) continue;
        std::vector<Saved> saved;
        saved.reserve(levels.size());
        int changed = 0;
        for (int y = by; y < by+bh; ++y) for (int x = bx; x < bx+bw; ++x) {
            auto* cell = GetCellAt(x,y);
            const int level = levels[saved.size()];
            saved.push_back({cell,{*cell,WorkAt(x,y)}});
            changed += cell->Level != level;
            cell->Level = level;
            WorkAt(x,y).data[14] = level == owner->level ? owner->id : targetId;
        }
        const bool made = StraightRampAt(owner, highCell, targetId, false, 8,
            {static_cast<int16_t>(nx), static_cast<int16_t>(ny)});
        if (made)
        {
            // The seam recovery pass can roll back this ramp after cliffs
            // have been drawn. Restore the original approach with its tread.
            auto& transaction = rampTransactions_.back().before;
            auto rebuilt = std::move(transaction);
            transaction.clear();
            for (const Saved& s : saved) {
                if (std::memcmp(s.cell, &s.before.cell, sizeof(MapCell))
                    || std::memcmp(&WorkAt(CellX(s.cell), CellY(s.cell)), &s.before.work, sizeof(WorkCell)))
                    transaction.push_back(s.before);
            }
            for (const auto& old : rebuilt) {
                const int x = old.cell.MapCoords & 0xffff, y = static_cast<uint32_t>(old.cell.MapCoords) >> 16;
                if (x < bx || x >= bx+bw || y < by || y >= by+bh) transaction.push_back(old);
            }
            DiagLog("RAMP-APPROACH repaired=(%d,%d) cells=%d", hx, hy, changed);
            return true;
        }
        for (const Saved& s : saved)
        {
            *s.cell = s.before.cell;
            WorkAt(CellX(s.cell), CellY(s.cell)) = s.before.work;
        }
    }
    return false;
}


namespace
{
    using MicroCells = std::set<std::pair<int, int>>;
    uint32_t MicroRandom(uint32_t& state)
    {
        state ^= state << 13; state ^= state >> 17; state ^= state << 5;
        return state;
    }
    bool MicroConnected(const MicroCells& cells)
    {
        if (cells.empty()) return false;
        MicroCells seen{*cells.begin()};
        std::vector<std::pair<int,int>> queue{*cells.begin()};
        for (size_t i=0;i<queue.size();++i)
            for (int d=0;d<8;d+=2) {
                const auto n=std::make_pair(queue[i].first+kDirX[d],queue[i].second+kDirY[d]);
                if (cells.count(n) && seen.insert(n).second) queue.push_back(n);
            }
        if (seen.size()!=cells.size()) return false;
        // A simple closed boundary: no diagonal pinch and no enclosed hole.
        int turns=0;
        MicroCells vertices;
        for (const auto& p:cells) for(int dy=0;dy<2;++dy)for(int dx=0;dx<2;++dx)
            vertices.emplace(p.first+dx,p.second+dy);
        for(const auto& v:vertices) {
            const int x=v.first,y=v.second;
            const int mask=(cells.count({x-1,y-1})?1:0)|(cells.count({x,y-1})?2:0)
                |(cells.count({x,y})?4:0)|(cells.count({x-1,y})?8:0);
            if(mask==5 || mask==10) return false;
            const int n=(mask&1)+((mask>>1)&1)+((mask>>2)&1)+((mask>>3)&1);
            turns+=n==1?1:n==3?-1:0;
        }
        return turns==4;
    }
    MicroCells GrowMicroContour(uint32_t salt,int minimum,int maximum,int span)
    {
        uint32_t state=salt?salt:1;
        const int target=minimum+MicroRandom(state)%static_cast<unsigned>(maximum-minimum+1);
        MicroCells best;
        int bestScore=-100000;
        for(int attempt=0;attempt<12;++attempt) {
            const int w=2+MicroRandom(state)%4,h=2+MicroRandom(state)%4;
            MicroCells cells;
            for(int y=0;y<h;++y)for(int x=0;x<w;++x)cells.emplace(x,y);
            for(int step=0;step<28;++step) {
                if(cells.size()>=static_cast<size_t>(minimum) && cells.size()<=static_cast<size_t>(maximum)
                    && MicroConnected(cells)) {
                    int l=100,t=100,r=-100,b=-100;
                    for(const auto& p:cells) {l=(std::min)(l,p.first);t=(std::min)(t,p.second);r=(std::max)(r,p.first);b=(std::max)(b,p.second);}
                    if(r-l<span && b-t<span) {
                        const bool irregular=cells.size()!=static_cast<size_t>((r-l+1)*(b-t+1));
                        const int score=(irregular?4:0)-6*std::abs(static_cast<int>(cells.size())-target)+static_cast<int>(MicroRandom(state)%15);
                        if(score>bestScore) {bestScore=score;best=cells;}
                    }
                }
                auto anchor=cells.begin();std::advance(anchor,MicroRandom(state)%cells.size());
                const int pw=(maximum<=16?2+MicroRandom(state)%3:1+MicroRandom(state)%4);
                const int ph=(maximum<=16?2+MicroRandom(state)%3:1+MicroRandom(state)%4);
                const int px=anchor->first-static_cast<int>(MicroRandom(state)%pw),py=anchor->second-static_cast<int>(MicroRandom(state)%ph);
                auto next=cells;const bool remove=(MicroRandom(state)&3u)==0;
                for(int dy=0;dy<ph;++dy)for(int dx=0;dx<pw;++dx)
                    if(remove)next.erase({px+dx,py+dy});else next.emplace(px+dx,py+dy);
                if(next.size()>=4 && next.size()<=static_cast<size_t>(maximum) && MicroConnected(next))cells=std::move(next);
            }
        }
        if(best.empty()) return best;
        int l=100,t=100,r=-100,b=-100;
        for(const auto& p:best) {l=(std::min)(l,p.first);t=(std::min)(t,p.second);r=(std::max)(r,p.first);b=(std::max)(b,p.second);}
        MicroCells centered;
        for(const auto& p:best)centered.emplace(p.first-(l+r)/2,p.second-(t+b)/2);
        return centered;
    }
}

bool RandomMapGenerator::ReconnectMicroCliffs(int left,int top,int width,int height,int low,bool pit,size_t firstStamp)
{
    // Keep complete multi-cell images; solve their joins as a closed network
    // of the drawer's front/back connection points. A height mask alone can
    // put C26 beside C39 or leave C34 a cell behind the actual front turn.
    const int n=width*height;
    const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
    struct Piece {int x,y,slot;};
    struct Option {int slot,cost;int edge[4];};
    std::vector<Piece> fixed;
    std::vector<int> owner(n,-1),original(n,0),assigned(n,-1),best;
    std::vector<std::vector<Option>> domains(n);
    std::set<std::pair<int,int>> anchors;
    for(int yy=0;yy<height;++yy)for(int xx=0;xx<width;++xx) {
        const int i=xx+width*yy;const auto*c=GetCellAt(left+xx,top+yy);
        if(!InRange(c->IsoTileTypeIndex,shoreTileIndex_,40))continue;
        const int slot=c->IsoTileTypeIndex-shoreTileIndex_+1;original[i]=slot;
        const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);
        if(!a || a->cellsInX<1 || a->cellsInY<1)return false;
        if(a->cellsInX*a->cellsInY==1)continue;
        const int ax=xx-c->Height%a->cellsInX,ay=yy-c->Height/a->cellsInX;
        if(!anchors.emplace(ax,ay).second)continue;
        const int id=static_cast<int>(fixed.size());fixed.push_back({ax,ay,slot});
        for(int sy=0;sy<a->cellsInY;++sy)for(int sx=0;sx<a->cellsInX;++sx) {
            if(CliffSubCellZ(slot,sx+sy*a->cellsInX)<0)continue;
            if(ax+sx<0 || ay+sy<0 || ax+sx>=width || ay+sy>=height)return false;
            owner[ax+sx+width*(ay+sy)]=id;
        }
    }
    for(int i=0;i<n;++i)if(owner[i]>=0)domains[i].push_back({-1,0,{0,0,0,0}});
    for(const auto& p:fixed)for(const auto& e:MicroCliffLinks(p.slot).ends) {
        const int x=p.x+e.x,y=p.y+e.y;
        if(x<0 || y<0 || x>=width || y>=height || domains[x+width*y].empty())return false;
        domains[x+width*y][0].edge[e.dir]=e.side;
    }
    const int singles[]={12,26,29,33,34,38,39,40};
    for(int yy=0;yy<height;++yy)for(int xx=0;xx<width;++xx) {
        const int i=xx+width*yy;if(owner[i]>=0)continue;
        domains[i].push_back({0,original[i]?3:0,{0,0,0,0}});
        bool nearCliff=false;
        for(int sy=-1;sy<=1;++sy)for(int sx=-1;sx<=1;++sx)
            if(xx+sx>=0 && yy+sy>=0 && xx+sx<width && yy+sy<height && original[xx+sx+width*(yy+sy)])nearCliff=true;
        if(!nearCliff)continue;
        for(int slot:singles) {
            if(!TileCellHasFrame(shoreTileIndex_+slot-1,0))continue;
            Option o{slot,slot==original[i] || (slot==12 && original[i]>=12 && original[i]<=14)
                || (slot==29 && original[i]==30)?0:original[i]?2:4,{0,0,0,0}};
            for(const auto& e:MicroCliffLinks(slot).ends)o.edge[e.dir]=e.side;
            domains[i].push_back(o);
        }
        std::stable_sort(domains[i].begin(),domains[i].end(),[](const Option&a,const Option&b){return a.cost<b.cost;});
    }
    const auto fits=[&](int i,const Option&o) {
        const int x=i%width,y=i/width;
        for(int d=0;d<4;++d) {
            const int nx=x+dx[d],ny=y+dy[d];
            if(nx<0 || ny<0 || nx>=width || ny>=height) {if(o.edge[d])return false;continue;}
            const int ni=nx+width*ny;
            if(assigned[ni]>=0) {if(o.edge[d]!=domains[ni][assigned[ni]].edge[d^2])return false;}
            else {bool match=false;for(const auto& q:domains[ni])if(q.edge[d^2]==o.edge[d]){match=true;break;}if(!match)return false;}
        }
        return true;
    };
    const auto ring=[&](std::vector<Piece>& pieces,std::vector<std::pair<double,double>>& polygon)->bool {
        pieces=fixed;auto owners=owner;
        for(int i=0;i<n;++i)if(domains[i][assigned[i]].slot>0) {owners[i]=static_cast<int>(pieces.size());pieces.push_back({i%width,i/width,domains[i][assigned[i]].slot});}
        if(pieces.size()<4)return false;
        int current=0,entered=0;std::vector<uint8_t> seen(pieces.size(),0);
        for(size_t count=0;count<pieces.size();++count) {
            if(current<0 || seen[current])return false;
            seen[current]=1;const auto& p=pieces[current];const auto link=MicroCliffLinks(p.slot);
            const auto& e=link.ends[entered^1];
            polygon.emplace_back(p.x+e.x+0.5*dx[e.dir],p.y+e.y+0.5*dy[e.dir]);
            const int nx=p.x+e.x+dx[e.dir],ny=p.y+e.y+dy[e.dir];
            if(nx<0 || ny<0 || nx>=width || ny>=height)return false;
            const int next=owners[nx+width*ny];if(next<0)return false;
            const auto& q=pieces[next];const auto ql=MicroCliffLinks(q.slot);int incoming=-1;
            for(int k=0;k<2;++k) {const auto& qe=ql.ends[k];if(q.x+qe.x==nx && q.y+qe.y==ny && qe.dir==(e.dir^2) && qe.side==e.side)incoming=k;}
            if(incoming<0)return false;
            current=next;entered=incoming;
        }
        return current==0 && entered==0;
    };
    int budget=16000,bestCost=100000;
    const auto solve=[&](auto&& self,int cost)->void {
        if(--budget<0 || cost>=bestCost)return;
        int selected=-1,least=100000,lower=cost;
        for(int i=0;i<n;++i)if(assigned[i]<0) {
            int count=0,minimum=100000;for(const auto&o:domains[i])if(fits(i,o)){++count;minimum=(std::min)(minimum,o.cost);}
            if(!count)return;
            lower+=minimum;if(lower>=bestCost)return;
            if(count<least){selected=i;least=count;}
        }
        if(selected<0) {std::vector<Piece> pieces;std::vector<std::pair<double,double>> polygon;
            if(ring(pieces,polygon)){bestCost=cost;best=assigned;}return;}
        for(size_t k=0;k<domains[selected].size();++k)if(fits(selected,domains[selected][k])) {
            assigned[selected]=static_cast<int>(k);self(self,cost+domains[selected][k].cost);assigned[selected]=-1;
        }
    };
    solve(solve,0);if(best.empty())return false;
    assigned=best;std::vector<Piece> pieces;std::vector<std::pair<double,double>> polygon;
    if(!ring(pieces,polygon))return false;
    // Restore the two flat sides from the solved closed boundary. This also
    // removes stale corner fragments, instead of hiding them under new art.
    for(int yy=0;yy<height;++yy)for(int xx=0;xx<width;++xx) {
        const int i=xx+width*yy;auto*c=GetCellAt(left+xx,top+yy);
        if(owner[i]>=0)continue;
        const auto&o=domains[i][assigned[i]];
        if(o.slot>0) {
            int slot=o.slot;if(slot==12)slot=original[i]>=12 && original[i]<=14?original[i]:12+CoordHash(left+xx,top+yy,0xC11Fu)%3;
            if(slot==29)slot=original[i]==30?30:29;
            c->IsoTileTypeIndex=shoreTileIndex_+slot-1;c->Height=0;c->Level=low+CliffSubCellZ(slot,0);
        } else {
            bool inside=false;
            for(size_t a=0,b=polygon.size()-1;a<polygon.size();b=a++) {
                const auto& u=polygon[a];const auto& v=polygon[b];
                if((u.second>yy)!=(v.second>yy) && xx<(v.first-u.first)*(yy-u.second)/(v.second-u.second)+u.first)inside=!inside;
            }
            c->IsoTileTypeIndex=0;c->Height=0;c->Level=low+((inside!=pit)?4:0);
        }
    }
    cliffStamps_.resize(firstStamp);
    for(const auto& p:pieces) {
        const int slot=GetCellAt(left+p.x,top+p.y)->IsoTileTypeIndex-shoreTileIndex_+1;
        // Only the single-cell texture groups can change variant here. A
        // sparse multi-cell image need not own its anchor cell.
        const int actual=p.slot==12 || p.slot==29?slot:p.slot;
        const auto*a=TileCellAttrAt(shoreTileIndex_+actual-1,0);
        for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
            const int sub=xx+yy*a->cellsInX,z=CliffSubCellZ(actual,sub);if(z<0)continue;
            const auto*c=GetCellAt(left+p.x+xx,top+p.y+yy);
            if(!c || c->IsoTileTypeIndex!=shoreTileIndex_+actual-1 || c->Height!=sub || c->Level!=low+z
                || !TileCellHasFrame(c->IsoTileTypeIndex,sub))return false;
            cliffStamps_.push_back({static_cast<int16_t>(left+p.x),static_cast<int16_t>(top+p.y),
                static_cast<int16_t>(left+p.x+xx),static_cast<int16_t>(top+p.y+yy),static_cast<uint8_t>(actual),
                static_cast<uint8_t>(sub),static_cast<int8_t>(z),1});
        }
    }
    return true;
}

// Fill the flat sides of sparse cliff images from their oriented connection
// line. Their rectangular holes are ordinary ground, not owned TMP frames.
void RandomMapGenerator::RepairWaterfallCliffSides()
{
    if (std::none_of(decorativeTerrain_.begin(), decorativeTerrain_.end(), [](uint8_t mark) { return (mark & 8) != 0; }))
        return;
    struct Segment {double ax,ay,bx,by,highSign;int low;};
    std::vector<Segment> segments;std::set<std::tuple<int,int,int>> seen;
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto*c=it.Next()) {
        if(!IsCliffFamilyTile(c))continue;
        const int slot=c->IsoTileTypeIndex-shoreTileIndex_+1;
        if(slot<1 || slot>40)continue;
        const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);if(!a || a->cellsInX<1)continue;
        const int x=CellX(c)-c->Height%a->cellsInX,y=CellY(c)-c->Height/a->cellsInX;
        if(!seen.emplace(x,y,slot).second)continue;
        const auto link=MicroCliffLinks(slot);const auto&e=link.ends[0];const auto&f=link.ends[1];
        const int dx[]={0,1,0,-1},dy[]={-1,0,1,0};
        const double ax=x+e.x+0.5*dx[e.dir],ay=y+e.y+0.5*dy[e.dir],bx=x+f.x+0.5*dx[f.dir],by=y+f.y+0.5*dy[f.dir];
        const int hx=e.dir%2?0:(e.side==1?-1:1),hy=e.dir%2?(e.side==1?-1:1):0;
        segments.push_back({ax,ay,bx,by,(bx-ax)*hy-(by-ay)*hx,c->Level-CliffSubCellZ(slot,c->Height)});
    }
    std::set<std::pair<int,int>> objects;for(const auto&o:terrainObjects_)objects.emplace(o.coords.X,o.coords.Y);
    std::map<std::pair<int,int>,int> proposed;
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(auto*c=it.Next()) {
        const int x=CellX(c),y=CellY(c);
        if(!(decorativeTerrain_[x+size_.workSide*y]&8) || c->SlopeIndex || IsRampArtCell(c) || IsCliffFamilyTile(c) || IsWaterTile(c) || IsShoreTile(c)
            || c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding) || objects.count({x,y})
            || (!IsPlaceholderTile(c) && !IsGreenGroundTile(c) && !IsClearToSandLatTile(c)))continue;
        double best=4.01;int level=c->Level;bool ambiguous=false;
        for(const auto&s:segments) {
            if(c->Level!=s.low && c->Level!=s.low+4)continue;
            const double vx=s.bx-s.ax,vy=s.by-s.ay,len=vx*vx+vy*vy;if(!len)continue;
            const double t=(std::max)(0.0,(std::min)(1.0,((x-s.ax)*vx+(y-s.ay)*vy)/len));
            const double qx=x-s.ax-t*vx,qy=y-s.ay-t*vy,distance=qx*qx+qy*qy;
            const double cross=vx*(y-s.ay)-vy*(x-s.ax);if(std::abs(cross)<1e-6 || distance>best+1e-6)continue;
            const int expected=s.low+(cross*s.highSign>0?4:0);
            if(distance<best-1e-6){best=distance;level=expected;ambiguous=false;}else if(expected!=level)ambiguous=true;
        }
        if(best<=4.0 && !ambiguous && c->Level!=level)proposed[{x,y}]=level;
    }
    // A connected flat surface has one height plane. Ground outside the
    // waterfall apron supplies fixed anchors; nearest-segment projections at
    // a re-entrant corner cannot override those shared surface constraints.
    const auto ordinary=[&](const MapCell*c) {
        return c && !c->SlopeIndex && !IsWaterTile(c) && !IsShoreTile(c) && !IsCliffFamilyTile(c) && !IsRampArtCell(c)
            && (IsPlaceholderTile(c) || IsGreenGroundTile(c) || IsClearToSandLatTile(c)
                || c->IsoTileTypeIndex==roughTileIndex_ || c->IsoTileTypeIndex==sandTileIndex_);
    };
    const auto editable=[&](const MapCell*c) {
        const int x=CellX(c),y=CellY(c);
        return (decorativeTerrain_[x+size_.workSide*y]&8) && c->OverlayTypeIndex<0
            && !(c->AltFlags&AltCellFlags_ContainsBuilding) && !objects.count({x,y});
    };
    std::set<std::pair<int,int>> seenGround;
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    constexpr int ox[4]={0,1,0,-1},oy[4]={-1,0,1,0};
    while(auto*root=it.Next()) {
        if(!ordinary(root) || !editable(root) || seenGround.count({CellX(root),CellY(root)}))continue;
        std::vector<MapCell*> queue{root};seenGround.emplace(CellX(root),CellY(root));std::set<int> anchors;
        for(size_t q=0;q<queue.size();++q) {
            const auto*c=queue[q];const int x=CellX(c),y=CellY(c);
            if(!editable(c))anchors.insert(c->Level);
            for(int d=0;d<4;++d) {
                auto*n=GetCellAt(x+ox[d],y+oy[d]);
                if(ordinary(n) && seenGround.emplace(x+ox[d],y+oy[d]).second)queue.push_back(n);
            }
        }
        if(anchors.size()!=1)continue;
        const int plane=*anchors.begin();int changed=0;
        for(const auto*c:queue)if(editable(c) && c->Level!=plane)++changed;
        if(changed>32)continue;
        for(const auto*c:queue)if(editable(c)) {
            const auto key=std::make_pair(CellX(c),CellY(c));
            if(c->Level==plane)proposed.erase(key);else proposed[key]=plane;
        }
    }
    if(proposed.empty())return;
    auto scene=CaptureTerrainConnections();auto before=MapGenConnections::Check(scene);
    while(!proposed.empty()) {
        std::vector<std::pair<int,int>> group{proposed.begin()->first};std::map<std::pair<int,int>,int> patch;
        patch[group.front()]=proposed.begin()->second;proposed.erase(proposed.begin());
        for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
            const auto n=proposed.find({group[q].first+ox[d],group[q].second+oy[d]});if(n==proposed.end())continue;
            patch.insert(*n);group.push_back(n->first);proposed.erase(n);
        }
        auto staged=scene;for(const auto&e:patch)staged.cells[e.first].level=e.second;
        const auto after=MapGenConnections::Check(staged);
        bool valid=MapGenConnections::PreservesHardConstraints(scene,staged,before,after)
            && MapGenConnections::PreservesLandAccess(scene,staged);
        std::set<std::tuple<std::string,int,int>> prior;
        for(const auto&i:before.issues)if(i.hard)prior.emplace(i.code,i.x,i.y);
        for(const auto&i:after.issues)if(i.hard && !prior.count({i.code,i.x,i.y}))valid=false;
        if(!valid)continue;
        for(const auto&e:patch)GetCellAt(e.first.first,e.first.second)->Level=e.second;
        scene=std::move(staged);before=after;
    }

}

// Opposing banks separated by only one or two low cells cannot accommodate
// two independent cliff faces. Close that gap while the height field is bare.
void RandomMapGenerator::MergeNarrowCliffGaps()
{
    std::set<MapCell*> raise;
    // Wider raw gaps still lose two rows to each facing cliff footprint.
    // Only fuse separate high-ground components for these wider cases, so
    // a small enclosed pit or an inlet in one plateau is not filled away.
    std::vector<int> component(static_cast<size_t>(size_.workSide)*size_.workSide,-1);
    int nextComponent=0;
    CellIterator groups;groups.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto*c=groups.Next()) {
        const int x=CellX(c),y=CellY(c),index=x+size_.workSide*y;
        if(component[index]>=0 || (!IsPlaceholderTile(c) && !IsGreenGroundTile(c)))continue;
        std::vector<std::pair<int,int>> queue{{x,y}};component[index]=nextComponent++;
        for(size_t i=0;i<queue.size();++i)for(const auto d:{CellStruct{1,0},CellStruct{0,1},CellStruct{-1,0},CellStruct{0,-1}}) {
            const int nx=queue[i].first+d.X,ny=queue[i].second+d.Y;const auto*n=GetCellAt(nx,ny);
            if(!n || (!IsPlaceholderTile(n) && !IsGreenGroundTile(n)) || n->Level!=c->Level)continue;
            const int at=nx+size_.workSide*ny;if(component[at]>=0)continue;
            component[at]=component[index];queue.emplace_back(nx,ny);
        }
    }
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    const auto free=[&](const MapCell*c) {return c && (IsPlaceholderTile(c) || IsGreenGroundTile(c)) && !c->SlopeIndex && !IsRampArtCell(c)
        && c->OverlayTypeIndex<0 && !(c->AltFlags&AltCellFlags_ContainsBuilding);};
    while(auto*c=it.Next()) {
        if(!free(c) || c->Level+4>kMaxTerrainLevel)continue;
        const int x=CellX(c),y=CellY(c),high=c->Level+4;
        if (IsPendingPlateauWaterFootprint(x,y)) continue;
        bool safe=true;
        for(int yy=-1;yy<=1 && safe;++yy)for(int xx=-1;xx<=1;++xx) {
            const auto*n=GetCellAt(x+xx,y+yy);
            if(!free(n) || std::abs(n->Level-high)>4){safe=false;break;}
        }
        const bool mouth=!decorativeTerrain_.empty() && (decorativeTerrain_[x+size_.workSide*y]&8);
        if(!safe || (!mouth && CoastalCliffLevelLimit(x,y)<high))continue;
        for(const auto d:{CellStruct{1,0},CellStruct{0,1},CellStruct{1,1},CellStruct{1,-1}})for(int before=1;before<=4;++before)for(int after=1;after<=4;++after) {
            if(before+after>5)continue;
            const auto*a=GetCellAt(x-d.X*before,y-d.Y*before);const auto*b=GetCellAt(x+d.X*after,y+d.Y*after);
            // A ramp crest has no flat-ground component. Using it as a bank
            // can raise a diagonal ridge across the ramp apron.
            if (!free(a) || !free(b) || a->Level != high || b->Level != high)
                continue;
            if(component[CellX(a)+size_.workSide*CellY(a)]==component[CellX(b)+size_.workSide*CellY(b)]
                && (decorativeTerrain_.empty() || !(decorativeTerrain_[x+size_.workSide*y]&8)))continue;
            bool gap=true;for(int k=1-before;k<after;++k){const auto*n=GetCellAt(x+d.X*k,y+d.Y*k);if(!free(n) || n->Level!=c->Level)gap=false;}
            if(gap) {
                raise.insert(c);
                if(d.X && d.Y)for(int k=-before;k<after;++k) {
                    for(const auto p:{CellStruct{static_cast<int16_t>(x+d.X*(k+1)),static_cast<int16_t>(y+d.Y*k)},CellStruct{static_cast<int16_t>(x+d.X*(k+1)),static_cast<int16_t>(y+d.Y*(k+1))}}) {
                        auto*n=GetCellAt(p.X,p.Y);
                        if(!free(n) || n->Level!=c->Level || IsPendingPlateauWaterFootprint(p.X,p.Y))continue;
                        bool nearMouth=mouth;
                        if(CoastalCliffLevelLimit(p.X,p.Y)<high)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)
                            if(!free(GetCellAt(p.X+xx,p.Y+yy)))nearMouth=false;
                        if(CoastalCliffLevelLimit(p.X,p.Y)>=high || nearMouth)raise.insert(n);
                    }
                }
            }
        }
    }
    for(auto*c:raise)c->Level+=4;
}

// Refine complete pieces through their editor ports, after ramp placement has
// settled. This pass does not consume the terrain RNG.
static MapGenConnections::Snapshot ConnectionArea(const MapGenConnections::Snapshot& world,int left,int top,int right,int bottom)
{
    int margin=2;for(const auto& shape:world.shapes)margin=(std::max)(margin,(std::max)(shape.second.width,shape.second.height)+2);
    left-=margin;top-=margin;right+=margin;bottom+=margin;
    return MapGenConnections::Crop(world, left, top, right, bottom);
}

#include "MapGenNativeCliffStyle.inl"

namespace {
constexpr unsigned ShoreContourRoadBit = 1u << 13;

// Road cells and the grades of existing ramps stay fixed during a contour
// pass. Reserve the adjacent native shore frames before routing new bends.
std::vector<uint32_t> ShoreContourClearance(const MapGenConnections::Snapshot& scene,
    const MapGenConnections::Audit& audit, int side)
{
    // The upper half holds dry-only restrictions. Mixed water frames
    // still fit beside the toe where the native dry beach cannot.
    std::vector<uint32_t> blocked(static_cast<size_t>(side) * side);
    for (const auto& p : audit.pieces) {
        const auto& shape = scene.shapes.at(p.tile);
        MapGenConnections::ForEachDryCliffApronCell(shape,p,[&](MapGenConnections::XY at,int level) {
            if (at.first>=0 && at.second>=0 && at.first<side && at.second<side && level>=0 && level<=12)
                blocked[at.first+side*at.second] |= 1u << (16+level);
        });
    }
    std::vector<MapGenRoads::BridgeLanding> bridgeLandings;
    bool readBridgeLandings = false;
    for (const auto& entry : scene.cells) {
        const auto& at = entry.first;
        const auto& cell = entry.second;
        const bool road = scene.roadShapes.count(cell.tile) != 0;
        if (road) {
            if (!readBridgeLandings) {
                bridgeLandings = MapGenConnections::RoadBridgeLandings(scene);
                readBridgeLandings = true;
            }
            if (std::any_of(bridgeLandings.begin(), bridgeLandings.end(), [&](const auto& bank) {
                return bank.Contains(at.first, at.second, cell.level);
            })) continue;
        } else {
            const auto art = scene.shapes.find(cell.tile);
            const bool nativeRamp = art != scene.shapes.end() && art->second.kind == Kind::Ramp;
            if (!nativeRamp && (!cell.ramp || art != scene.shapes.end())) continue;
            constexpr int dx[]{0, 1, 0, -1}, dy[]{-1, 0, 1, 0};
            for (int dir = 0; dir < 4; ++dir) {
                const int x = at.first + dx[dir], y = at.second + dy[dir];
                if (x < 0 || y < 0 || x >= side || y >= side) continue;
                const auto edge = MapGenConnections::RampEdgeLevels(cell.level, cell.ramp, dir);
                for (int z = (std::max)(0, edge.first); z <= (std::min)(12, edge.second); ++z)
                    blocked[x + side * y] |= static_cast<uint16_t>(1u << z);
            }
            continue;
        }
        // A road already touching the old shore remains available as an
        // anchor. Further shore tiles cannot occupy its approaches.
        bool alreadyBordersShore = false;
        for (int dy = -1; dy <= 1 && !alreadyBordersShore; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const auto neighbor = scene.cells.find({at.first + dx, at.second + dy});
            if (neighbor == scene.cells.end()) continue;
            const auto shape = scene.shapes.find(neighbor->second.tile);
            if (shape == scene.shapes.end() || shape->second.kind != Kind::Shore) continue;
            alreadyBordersShore = true;
            if (alreadyBordersShore) break;
        }
        if (alreadyBordersShore) continue;
        const unsigned mask = ShoreContourRoadBit;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const int x = at.first + dx, y = at.second + dy;
            if (x >= 0 && y >= 0 && x < side && y < side) blocked[x + side * y] |= mask;
        }
    }
    return blocked;
}
}

void RandomMapGenerator::PrepareRiverShoreStyle()
{
    riverShoreStyle_.clear();
    if (riverCourses_.empty() || riverChannelMask_.empty()) return;

    const int side = size_.workSide;
    constexpr uint8_t narrowDepth = 6, wideDepth = 5;
    constexpr uint8_t maxDepth = (std::max)(narrowDepth, wideDepth);
    constexpr uint8_t outsideBed = maxDepth + 1;
    enum class Owner : uint8_t { None, StandingWater, River };
    std::vector<Owner> owners(riverChannelMask_.size(), Owner::None);
    // Keep width classification separate from the permitted extension of
    // decorative water and Beach frames into the surrounding land.
    struct BankReach { uint8_t distance; bool wide; };
    std::vector<BankReach> bankReach(owners.size(), {outsideBed, false});
    std::vector<XY> river, standingWater, bed;
    const auto index = [side](XY at) { return at.first + at.second * side; };
    const auto addBed = [&](XY at) {
        auto& distance = bankReach[index(at)].distance;
        if (distance == 0) return;
        distance = 0;
        bed.push_back(at);
    };
    const auto neighbors = [&](XY at, const auto& visit) {
        for (int dir = 0; dir < 4; ++dir) {
            const XY next{at.first + MapGenShorePath::DX[dir], at.second + MapGenShorePath::DY[dir]};
            if (CellExists(next.first, next.second)) visit(next);
        }
    };

    // A reservoir at a river mouth shares the river's generation code.
    // Keep its actual lake footprint as a standing-water source.
    for (const auto& course : riverCourses_)
        for (const auto at : course.outlet.lakeCells)
            if (IsRiverFallWater(GetCellAt(at.first, at.second))) owners[index(at)] = Owner::StandingWater;
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        if (!IsRiverFallWater(cell)) continue;
        const XY at{CellX(cell), CellY(cell)};
        auto& owner = owners[index(at)];
        if (owner == Owner::StandingWater || !riverChannelMask_[index(at)]
            || (seaWaterCode_ > 0 && WorkAt(at.first, at.second).data[14] == seaWaterCode_)) {
            owner = Owner::StandingWater;
            standingWater.push_back(at);
            continue;
        }
        owner = Owner::River;
        river.push_back(at);
        if (IsWaterTile(cell)) addBed(at);
    }
    if (river.empty()) return;

    // A narrow reach can consist entirely of Beach and mixed shore frames.
    // Retain its surveyed wet centerline as a bed in those sections.
    const auto addCourse = [&](const std::vector<XY>& stations) {
        for (size_t i = 0; i < stations.size(); ++i) {
            const auto at = stations[i];
            if (!CellExists(at.first, at.second) || owners[index(at)] != Owner::River) continue;
            addBed(at);

            // Measure the original wet cross-section. Cap shore and Beach
            // frames count, and a different water plane ends the section.
            constexpr size_t look = 3;
            const auto a = stations[i > look ? i - look : 0];
            const auto b = stations[(std::min)(stations.size() - 1, i + look)];
            const int dx = b.first - a.first, dy = b.second - a.second;
            const int ax = std::abs(dx), ay = std::abs(dy);
            if (ax == 0 && ay == 0) continue;
            const bool diagonal = 2 * (std::min)(ax, ay) >= (std::max)(ax, ay);
            const XY normal = diagonal ? XY{dy > 0 ? -1 : 1, dx > 0 ? 1 : -1}
                : ax >= ay ? XY{0, 1} : XY{1, 0};
            const int level = GetCellAt(at.first, at.second)->Level;
            const auto across = [&](int step) {
                return XY{at.first + step * normal.first, at.second + step * normal.second};
            };
            const auto extent = [&](int sign) {
                int length = 0;
                for (;;) {
                    const XY next = across(sign * (length + 1));
                    const auto* cell = GetCellAt(next.first, next.second);
                    if (!cell || cell->Level != level || owners[index(next)] != Owner::River) return length;
                    ++length;
                }
            };
            const int left = extent(-1), right = extent(1);
            if (MapGenControls::WideRiver(left + 1 + right))
                for (int step = -left; step <= right; ++step) bankReach[index(across(step))].wide = true;
        }
    };
    for (const auto& course : riverCourses_) addCourse(course.stations);
    for (const auto& course : tributaryCourses_) addCourse(course);

    for (size_t i = 0; i < bed.size(); ++i) {
        const auto at = bed[i];
        const auto reach = bankReach[index(at)];
        if (reach.distance >= maxDepth) continue;
        neighbors(at, [&](XY next) {
            auto& target = bankReach[index(next)];
            if (target.distance != outsideBed) return;
            target.distance = reach.distance + 1;
            target.wide |= reach.wide;
            bed.push_back(next);
        });
    }

    // Use the nearer original wet body at a confluence or an adjacent lake.
    // Both shore-style passes read this same field and cannot ratchet an
    // inlet outward by measuring from a bank that was already restyled.
    riverShoreStyle_.assign(owners.size(), RiverShoreCell::Other);
    const auto riverStyle = [&](int cell) {
        return bankReach[cell].wide ? RiverShoreCell::WideRiver : RiverShoreCell::River;
    };
    for (const auto at : river) riverShoreStyle_[index(at)] = riverStyle(index(at));
    standingWater.insert(standingWater.end(), river.begin(), river.end());
    for (size_t i = 0; i < standingWater.size(); ++i) {
        const auto at = standingWater[i];
        const auto source = owners[index(at)];
        neighbors(at, [&](XY next) {
            const int cell = index(next);
            if (owners[cell] != Owner::None) return;
            owners[cell] = source;
            standingWater.push_back(next);
            if (source == Owner::River) {
                const auto reach = bankReach[cell];
                const uint8_t limit = reach.wide ? wideDepth : narrowDepth;
                riverShoreStyle_[cell] = reach.distance <= limit ? riverStyle(cell) : RiverShoreCell::BeyondWetLimit;
            }
        });
    }

    // Reserve the dry crest and its apron before region placement builds
    // the cliff. Shore styling also runs before those native pieces exist.
    if (waterfallApron_.empty()) return;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const int x = CellX(cell), y = CellY(cell), at = x + side * y;
        if (!waterfallApron_[at] || (!IsPlaceholderTile(cell) && !IsGreenGroundTile(cell))) continue;
        constexpr int crestAndApron = MapGenControls::WaterfallBankClearance;
        bool nearDrop = false;
        for (int dy = -crestAndApron; dy <= crestAndApron && !nearDrop; ++dy) {
            for (int dx = -crestAndApron; dx <= crestAndApron; ++dx) {
                const auto* lower = GetCellAt(x + dx, y + dy);
                if (lower && lower->Level <= cell->Level - 4) {
                    nearDrop = true;
                    break;
                }
            }
        }
        if (nearDrop) riverShoreStyle_[at] = RiverShoreCell::DryCliffRim;
    }
}

bool RandomMapGenerator::VaryNaturalShore(int genCode)
{
    if(!workCells_)return false;
    struct Saved {MapCell* cell;MapCell value;int code;};std::vector<Saved> saved;
    const auto oldDecor=decorativeTerrain_;
    const auto oldShoreStyle=shoreStyleCells_;
    shoreContourBand_.assign(static_cast<size_t>(size_.workSide)*size_.workSide,0);
    int originalWater=0;
    const auto wet=[&](const MapCell*c) {
        if(IsWaterTile(c))return true;
        const auto*f=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        return IsShoreTile(c) && f && f->hasFrame && f->terrainType!=14;
    };
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(auto*c=it.Next()) {
        const int x=CellX(c),y=CellY(c),code=WorkAt(x,y).data[14];
        saved.push_back({c,*c,code});
        if(code!=genCode)continue;
        originalWater+=wet(c);
        if(!IsShoreTile(c))continue;
        const int padding = !riverShoreStyle_.empty() && riverShoreStyle_[x + size_.workSide * y] == RiverShoreCell::WideRiver ? 6 : 4;
        for(int yy=(std::max)(0,y-padding);yy<=(std::min)(size_.workSide-1,y+padding);++yy)
        for(int xx=(std::max)(0,x-padding);xx<=(std::min)(size_.workSide-1,x+padding);++xx)shoreContourBand_[xx+size_.workSide*yy]=1;
    }
    const auto fingerprint=[&]() {
        uint64_t hash=14695981039346656037ULL;
        for(const auto& entry:saved){const auto*c=entry.cell;hash^=static_cast<uint32_t>(c->IsoTileTypeIndex)|(c->Height<<16);hash*=1099511628211ULL;}
        return hash;
    };
    const auto before=fingerprint();
    RefineConnectedTiles(true,false,genCode);
    int finalWater=0;for(const auto& entry:saved)if(WorkAt(CellX(entry.cell),CellY(entry.cell)).data[14]==genCode)finalWater+=wet(entry.cell);
    if(std::abs(finalWater-originalWater)*100>(std::max)(80,originalWater)*15) {
        for(const auto& entry:saved){*entry.cell=entry.value;WorkAt(CellX(entry.cell),CellY(entry.cell)).data[14]=entry.code;}
        decorativeTerrain_=oldDecor;shoreStyleCells_=oldShoreStyle;connectionRefineValid_[1]=false;
    }
    shoreContourBand_.clear();return before!=fingerprint();
}

void RandomMapGenerator::RefineConnectedTiles(bool shore,bool placeLandmarks,int naturalShoreCode,bool varyShoreline,
    bool regionWindows)
{
    if (!cellSlots_ || !workCells_) return;
    // Bound all recursive restarts and searches of this invocation. A repeated
    // terrain state cannot make further progress; leave it for the audit.
    struct RepairState { int depth=0,restarts=0,artRestarts=0,shoreStylePasses=0,search=0,joinSearch=0,clearanceSearch=0,candidates=0,reverseVisits=0,localRejected=0,localCacheHits=0,unpaintedEdges=0; bool profile=false,proof=false,styleShoreline=false,shoreContoursSettled=false,sceneValid=false,artPhase=false,artChanged=false,artPrepared=false; uint64_t sceneHash=0; MapGenConnections::Snapshot scene; uint64_t started=0,auditMs=0,accessMs=0,copyMs=0,reverseMs=0,localMs=0; std::set<uint64_t> seen; std::set<std::tuple<std::string,int,int>> shoreTopologyIssues; std::map<std::tuple<int,int,int,uint64_t>,int> terminalBudgets; };
    static thread_local RepairState repairState;
    static thread_local bool finalRetry=false;
    if(!repairState.depth) {
        repairState.restarts=64;repairState.artRestarts=16;repairState.shoreStylePasses=0;repairState.styleShoreline=varyShoreline;repairState.shoreContoursSettled=false;repairState.artPhase=false;repairState.artChanged=false;repairState.artPrepared=false;repairState.search=36000;repairState.joinSearch=12000;repairState.clearanceSearch=6000;repairState.seen.clear();repairState.shoreTopologyIssues.clear();repairState.terminalBudgets.clear();
#if RMG_DEV
        char flag[4]={};repairState.profile=GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",flag,sizeof(flag))!=0;
        repairState.proof=GetEnvironmentVariableA("RMG_QA_VERIFY_CONNECTIONS",flag,sizeof(flag))!=0;repairState.sceneValid=false;
#else
        repairState.profile=false;
        repairState.proof=false;repairState.sceneValid=false;
#endif
        repairState.started=GetTickCount64();repairState.auditMs=repairState.accessMs=repairState.copyMs=repairState.reverseMs=0;repairState.candidates=repairState.reverseVisits=repairState.localRejected=repairState.localCacheHits=repairState.unpaintedEdges=0;repairState.localMs=0;
    }
    const auto fingerprint=[&]() {
        uint64_t hash=14695981039346656037ULL;
        CellIterator hashIt;hashIt.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto*c=hashIt.Next()) {
            const size_t mark=static_cast<size_t>(CellX(c)+size_.workSide*CellY(c));
            const int plane=mark<decorativeTerrain_.size()?(decorativeTerrain_[mark]&8):0;
            const int values[]={c->MapCoords,c->IsoTileTypeIndex,c->Height,c->Level,c->SlopeIndex,c->OverlayTypeIndex,c->AltFlags,plane};
            for(int value:values){hash^=static_cast<uint32_t>(value);hash*=1099511628211ULL;}
        }
        for(const auto& o:terrainObjects_){hash^=static_cast<uint32_t>(o.coords.X)|(static_cast<uint32_t>(o.coords.Y)<<16);hash*=1099511628211ULL;}
        return hash^(placeLandmarks?0x9E3779B97F4A7C15ULL:0)^(static_cast<uint64_t>(naturalShoreCode)<<17)^(repairState.styleShoreline?0x5348594C45ULL:0);
    };
    const uint64_t stateHash=fingerprint();uint64_t expectedStateHash=stateHash;
    if(!repairState.depth && connectionRefineValid_[shore?1:0] && connectionRefineHash_[shore?1:0]==stateHash)return;
    if(!repairState.seen.insert(stateHash).second)return;
    if(repairState.artPhase && repairState.artRestarts<=0 && !repairState.artPrepared){repairState.artPrepared=true;repairState.artPhase=false;}
    if(repairState.restarts<=0)repairState.artPhase=true;
    if(repairState.artPhase){if(repairState.artRestarts<=0)return;--repairState.artRestarts;}
    else --repairState.restarts;
    const bool root=repairState.depth==0;
    MapGenConnections::Snapshot original;
    MapGenConnections::Audit originalAudit;
    std::vector<uint8_t> originalDecorative;
    std::vector<uint8_t> originalShoreStyle;
    if(root){originalShoreStyle=shoreStyleCells_;original=CaptureTerrainConnections();originalAudit=MapGenConnections::Check(original);originalDecorative=decorativeTerrain_;repairState.scene=original;repairState.sceneHash=stateHash;repairState.sceneValid=true;
        if (shore) MapGenConnections::AuditShoreCoverage(original, originalAudit);
        for(const auto& issue:originalAudit.issues)if(issue.code=="shore_lake_in_sea" || issue.code=="shore_inland_back_chain")
            repairState.shoreTopologyIssues.emplace(issue.code,issue.x,issue.y);
    }
    ++repairState.depth;
    const auto finish=[&]() {
        if(!root)return;
        if(!shore)RefineWaterCliffTiles();
        const auto finalScene = CaptureTerrainConnections();
        auto after = MapGenConnections::Check(finalScene);
        // The complete shoreline can also be changed by native strip edits
        // outside the local splice solver. Apply the same bank proof here.
        if (shore) MapGenConnections::AuditShoreCoverage(finalScene, after);
        std::map<std::string,int> counts;
        std::set<std::tuple<std::string,int,int>> existing;
        for(const auto&i:originalAudit.issues)if(i.hard){++counts[i.code];existing.emplace(i.code,i.x,i.y);}
        bool valid=MapGenConnections::PreservesHardConstraints(original,finalScene,originalAudit,after);
        for(const auto&i:after.issues)if(i.hard && (--counts[i.code]<0 || !existing.count({i.code,i.x,i.y}))) {
            DiagLog("CONNECTED rejected %s (%d,%d) tile=%d",i.code.c_str(),i.x,i.y,i.tile);valid=false;break;
        }
        const bool keepsWater = WaterLandformsIntact(finalScene);
        if(!valid || !keepsWater) {
            for(const auto&entry:original.cells) {
                auto*c=GetCellAt(entry.first.first,entry.first.second);const auto&v=entry.second;
                c->IsoTileTypeIndex=v.tile;c->Height=static_cast<uint8_t>(v.sub);c->Level=v.level;c->SlopeIndex=static_cast<uint8_t>(v.ramp);
            }
            decorativeTerrain_=originalDecorative;shoreStyleCells_=originalShoreStyle;
            DiagLog("CONNECTED rollback reason=%s", keepsWater ? "hard-constraint" : "water-landform");
        }
        // Lake-by-lake styling owns only its water body. PrepareWaterShores
        // closes the map's initial shore joins after all of these edits.
        const auto current = naturalShoreCode > 0 ? (valid && keepsWater ? after : originalAudit)
            : RepairTerrainConnections(256,8,shore?MapGenConnections::RepairScope::Shores:MapGenConnections::RepairScope::Cliffs,
                regionWindows).after;
        connectionRefineHash_[shore?1:0]=fingerprint();
        connectionRefineValid_[shore?1:0]=true;
        if(repairState.profile)std::printf("CONNECTION-PROFILE shore=%d ms=%llu candidates=%d audit=%llu access=%llu copy=%llu reverse=%llu nodes=%d restarts=%d local=%llu rejected-local=%d cache-hits=%d early-height-edges=%d hard=%d/%d\n",
            shore?1:0,GetTickCount64()-repairState.started,repairState.candidates,repairState.auditMs,repairState.accessMs,repairState.copyMs,repairState.reverseMs,repairState.reverseVisits,64-repairState.restarts,repairState.localMs,repairState.localRejected,repairState.localCacheHits,repairState.unpaintedEdges,originalAudit.HardErrors(),after.HardErrors());
        const bool pending=shore?current.Count("shore_port")>0:(current.Count("cliff_port")>0 || current.Count("unpainted_height_edge")>0);
        const bool layoutChanged = connectionRefineHash_[shore ? 1 : 0] != stateHash;
        // An unchanged input would repeat the same deterministic searches.
        // A subsequent edit changes the fingerprint and makes it eligible again.
        connectionRefineValid_[shore ? 1 : 0] = !pending || !layoutChanged;
        // Corner/strip geometry can free space after a bounded structural
        // pass has already spent its searches. Give that new layout one
        // fresh structural pass before any objects occupy the repaired land.
        if(naturalShoreCode <= 0 && pending && layoutChanged && repairState.artChanged && !finalRetry) {
            finalRetry=true;RefineConnectedTiles(shore,placeLandmarks,0,false,regionWindows);finalRetry=false;
        }
    };
    struct Exit { RepairState& state; std::function<void()> finish; ~Exit(){--state.depth;finish();} } exit{repairState,finish};
    const int first=shore?shorePieces_:shoreTileIndex_,count=shore?42:40;
    if(first<0)return;
    const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
    struct Frame {int x,y,sub,z;};
    struct Shape {int w=0,h=0;MicroCliffLink link;std::vector<Frame> frames;};
    std::vector<Shape> shapes(count+1);
    for(int slot=1;slot<=count;++slot) {
        const auto*a=TileCellAttrAt(first+slot-1,0);if(!a || a->cellsInX<1 || a->cellsInY<1)continue;
        auto&s=shapes[slot];s.w=a->cellsInX;s.h=a->cellsInY;
        s.link=shore?MicroShoreLinks(slot):MicroCliffLinks(slot);
        for(int y=0;y<s.h;++y)for(int x=0;x<s.w;++x) {
            const int sub=x+y*s.w,z=shore?0:CliffSubCellZ(slot,sub);
            if(z<0 || !TileCellHasFrame(first+slot-1,sub))continue;
            s.frames.push_back({x,y,sub,z});
        }
    }
    struct Piece {int x,y,slot,base;};
    std::vector<Piece> pieces,fragments;
    std::set<std::tuple<int,int,int>> anchors;
    const auto holds=[&](const Piece&p) {
        const auto&s=shapes[p.slot];if(s.frames.empty())return false;
        for(const auto&f:s.frames) {
            const auto*c=GetCellAt(p.x+f.x,p.y+f.y);
            if(!c || c->IsoTileTypeIndex!=first+p.slot-1 || c->Height!=f.sub
                || c->Level!=p.base+f.z || c->SlopeIndex)return false;
        }
        return true;
    };
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto*c=it.Next()) {
        const int slot=c->IsoTileTypeIndex-first+1;if(slot<1 || slot>count || shapes[slot].frames.empty())continue;
        const auto&s=shapes[slot];const int z=shore?0:CliffSubCellZ(slot,c->Height);if(z<0)continue;
        Piece p{CellX(c)-c->Height%s.w,CellY(c)-c->Height/s.w,slot,c->Level-z};
        if(anchors.emplace(p.x,p.y,slot).second)(holds(p)?pieces:fragments).push_back(p);
    }
    if(pieces.empty())return;
    using Key=std::tuple<int,int,int,int,int>;
    std::map<Key,std::pair<int,int>> ports;
    for(size_t i=0;i<pieces.size();++i)for(int e=0;e<2;++e) {
        const auto&p=pieces[i];const auto&end=shapes[p.slot].link.ends[e];
        ports[{p.x+end.x,p.y+end.y,end.dir,end.side,p.base}]={static_cast<int>(i),e};
    }
    const auto next=[&](int id,int end)->std::pair<int,int> {
        const auto&p=pieces[id];const auto&e=shapes[p.slot].link.ends[end];
        const auto n=ports.find({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.base});
        return n==ports.end()?std::pair<int,int>{-1,-1}:n->second;
    };
    const auto exterior=[&](const std::vector<Piece>& path) {
        std::multiset<Key> ends;
        for(const auto&p:path)for(const auto&e:shapes[p.slot].link.ends) {
            const Key opposite{p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.base};
            const auto n=ends.find(opposite);
            if(n==ends.end())ends.emplace(p.x+e.x,p.y+e.y,e.dir,e.side,p.base);else ends.erase(n);
        }
        return ends;
    };
    struct WaterfallCap {MicroCliffEnd end;int base;};
    std::vector<WaterfallCap> waterfallCaps;
    {
        std::set<std::tuple<int,int,int>> seenCaps;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto*c=it.Next())for(int family=0;family<4;++family) {
            if(waterFamily4Base_[family]<0)continue;
            const int slot=c->IsoTileTypeIndex-waterFamily4Base_[family]+1;if(slot!=1 && slot!=4)continue;
            const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);const auto*f=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            if(!a || !f || a->cellsInX<1)continue;
            const int ax=CellX(c)-c->Height%a->cellsInX,ay=CellY(c)-c->Height/a->cellsInX;
            if(!seenCaps.emplace(ax,ay,family).second)continue;
            for(const auto&p:MapGenConnections::PortsFor(MapGenConnections::Kind::Waterfall,slot,family)) {
                if(p.domain!=(shore?MapGenConnections::Domain::Shore:MapGenConnections::Domain::Cliff))continue;
                waterfallCaps.push_back({{ax+p.x,ay+p.y,p.dir,p.side},c->Level-f->heightOffset+p.datum});
            }
        }
    }
    auto terminalCaps=waterfallCaps;
    if(!shore) {
        std::set<std::tuple<int,int,int>> seenRamps;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto*c=it.Next()) {
            if(!IsBigRampPiece(c))continue;
            const int slot=c->IsoTileTypeIndex-slopeSetPiecesIndex_+1;
            const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);const auto*f=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            if(slot<1 || slot>10 || !a || !f || a->cellsInX<1)continue;
            const int ax=CellX(c)-c->Height%a->cellsInX,ay=CellY(c)-c->Height/a->cellsInX;
            if(!seenRamps.emplace(ax,ay,slot).second)continue;
            auto end=MapGenConnections::MicroRampEnd(slot);if(end.dir<0)continue;end.x+=ax;end.y+=ay;
            const int base=c->Level-f->heightOffset;
            terminalCaps.push_back({end,base});
        }
    }
    const auto capConnection=[&](const Piece&p,int end) {
        const auto&e=shapes[p.slot].link.ends[end];
        for(const auto&cap:terminalCaps)if(cap.base==p.base && cap.end.x==p.x+e.x+dx[e.dir] && cap.end.y==p.y+e.y+dy[e.dir]
            && cap.end.dir==(e.dir^2) && cap.end.side==e.side)return true;
        return false;
    };
    const auto unsupportedLoops=[&](const std::vector<Piece>&path) {
        using Port=std::tuple<int,int,int,int,int>;std::map<Port,int> graph;
        for(size_t i=0;i<path.size();++i)for(const auto&e:shapes[path[i].slot].link.ends)graph[{path[i].x+e.x,path[i].y+e.y,e.dir,e.side,path[i].base}]=static_cast<int>(i);
        std::vector<uint8_t> visited(path.size(),0);std::vector<std::vector<int>> loops;
        for(size_t root=0;root<path.size();++root) {
            if(visited[root])continue;
            std::vector<int> group{static_cast<int>(root)};visited[root]=1;bool closed=true,allUpper=true;
            for(size_t j=0;j<group.size();++j) {
                const auto&p=path[group[j]];
                for(const auto&f:shapes[p.slot].frames)allUpper&=f.z==4;
                for(const auto&e:shapes[p.slot].link.ends) {
                    const auto n=graph.find({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.base});
                    if(n==graph.end()){closed=false;continue;}
                    if(!visited[n->second]){visited[n->second]=1;group.push_back(n->second);}
                }
            }
            // A loop of upper-only filler images contains no lower facade.
            // It cannot enclose a real four-level pit or plateau boundary.
            if(closed && allUpper)loops.push_back(std::move(group));
        }
        return loops;
    };

    const auto plain=[&](const MapCell*c) {
        return c && !c->SlopeIndex && !IsWaterTile(c) && !IsShoreTile(c) && !IsRampArtCell(c)
            && !IsCliffFamilyTile(c) && (IsPlaceholderTile(c) || IsGreenGroundTile(c));
    };
    // A local path replacement keeps exactly the same external ports. Whole
    // source pieces are removed, and every new frame is checked before writes.
    std::set<std::pair<int,int>> cliffObjects;
    for(const auto&o:terrainObjects_)cliffObjects.emplace(o.coords.X,o.coords.Y);
    auto& patchBase=repairState.scene;
    struct LocalAudit {MapGenConnections::Snapshot scene;MapGenConnections::Audit audit;};
    std::map<std::tuple<int,int,int,int>,LocalAudit> localAudits;
    const auto safeConnectionPatch=[&](std::map<std::pair<int,int>,MapGenConnections::Cell>& input,bool waterfallJoin=false,bool closeCliff=false,const std::function<bool()>& topology={}) {
        if(!repairState.sceneValid || repairState.sceneHash!=expectedStateHash) {
            patchBase=CaptureTerrainConnections();repairState.sceneHash=expectedStateHash;repairState.sceneValid=true;
            localAudits.clear();
        }
        ++repairState.candidates;if(input.empty())return false;
        auto patch=input;
        for(auto& entry:patch) {
            const auto prior=patchBase.cells.find(entry.first);
            if(prior!=patchBase.cells.end()) {
                const size_t mark=static_cast<size_t>(entry.first.first+size_.workSide*entry.first.second);
                const auto art=patchBase.shapes.find(entry.second.tile);
                // Existing island tops already have a proven native ramp
                // route. Cosmetic cliff joins must not consume their ground.
                if(mark<decorativeTerrain_.size() && (decorativeTerrain_[mark]&16) && prior->second.level>baseLevel_
                    && !patchBase.shapes.count(prior->second.tile) && art!=patchBase.shapes.end()
                    && (art->second.kind==MapGenConnections::Kind::Cliff || art->second.kind==MapGenConnections::Kind::WaterCliff))return false;
                entry.second.locked=prior->second.locked;entry.second.waterfallPlane=prior->second.waterfallPlane;
            }
        }
        const auto localStarted=repairState.profile?GetTickCount64():0;
        int left=size_.workSide,top=size_.workSide,right=-1,bottom=-1;
        for(const auto& entry:patch){left=(std::min)(left,entry.first.first);right=(std::max)(right,entry.first.first);top=(std::min)(top,entry.first.second);bottom=(std::max)(bottom,entry.first.second);}
        const auto bounds=std::make_tuple(left,top,right,bottom);
        auto cached=localAudits.find(bounds);
        if(cached==localAudits.end()) {
            if(localAudits.size()>=32)localAudits.clear();
            auto local=ConnectionArea(patchBase,left,top,right,bottom);
            auto audit=MapGenConnections::Check(local);
            cached=localAudits.emplace(bounds,LocalAudit{std::move(local),std::move(audit)}).first;
        } else ++repairState.localCacheHits;
        const auto& localBefore=cached->second.scene;const auto& priorLocal=cached->second.audit;
        auto localAfter=localBefore;
        for(const auto& entry:patch)localAfter.cells[entry.first]=entry.second;
        // Sparse back art can leave several connected upper frames on its
        // lower side. Settle the whole proven pocket in this transaction.
        std::map<std::pair<int,int>,int> lowGround;
        for(const auto& e:patch)if(!e.second.locked && e.second.overlay<0) {
            std::vector<MapGenConnections::XY> group;
            const int low=MapGenConnections::EnclosedCliffGroundPlane(localAfter,e.first,&group);
            if(low<0)continue;
            const bool clear=std::all_of(group.begin(),group.end(),[&](const auto xy) {
                const auto& c=localAfter.cells.at(xy);return !c.locked && c.overlay<0;
            });
            if(clear)for(const auto xy:group)lowGround[xy]=low;
        }
        for(const auto& e:lowGround) {
            auto& c=localAfter.cells.at(e.first);c.level=e.second;patch[e.first]=c;
        }
        // Only edges touching an edit can newly expose a four-level step.
        // The audit records the north or west endpoint, regardless of which
        // endpoint was edited. Reject these drafts before auditing every TMP.
        for (const auto& entry : patch) {
            const auto at = entry.first;
            const MapGenConnections::XY origins[] = {at, {at.first - 1, at.second}, {at.first, at.second - 1}};
            for (const auto origin : origins) {
                if (MapGenConnections::HasUnpaintedHeightEdge(localAfter, origin)
                    && !MapGenConnections::HasUnpaintedHeightEdge(localBefore, origin)) {
                    ++repairState.unpaintedEdges;
                    ++repairState.localRejected;
                    if (repairState.profile) repairState.localMs += GetTickCount64() - localStarted;
                    return false;
                }
            }
        }
        if (shore) {
            // A clipped native port can legally terminate at the map edge.
            // The cells left by a shoreline edit still need a complete bank.
            std::set<MapGenConnections::XY> edited;
            for (const auto& entry : patch) edited.insert(entry.first);
            if (!MapGenConnections::PreservesShoreCoverage(localBefore, localAfter, edited)) {
                ++repairState.localRejected;
                if (repairState.profile) repairState.localMs += GetTickCount64() - localStarted;
                return false;
            }
        }
        const auto nextLocal=MapGenConnections::Check(localAfter);
        const bool localValid=MapGenConnections::PreservesHardConstraints(localBefore,localAfter,priorLocal,nextLocal)
            && (!closeCliff || nextLocal.Count("cliff_port")<priorLocal.Count("cliff_port"));
        if(repairState.profile)repairState.localMs+=GetTickCount64()-localStarted;
        if(!localValid){
            ++repairState.localRejected;
            if(s_bDiagLogEnabled)for(const auto& issue:nextLocal.issues)if(issue.hard) {
                bool existing=false;for(const auto& old:priorLocal.issues)if(old.hard && old.code==issue.code && old.x==issue.x && old.y==issue.y){existing=true;break;}
                if(!existing)DiagLog("CONNECTED-PATCH rejected %s (%d,%d) tile=%d expected=%d actual=%d",issue.code.c_str(),issue.x,issue.y,issue.tile,issue.expected,issue.actual);
            }
            return false;
        }
        // Image ownership, ports, bank planes and height edges are local to
        // complete TMP extents. The non-local cliff-cycle condition is checked
        // separately against the full cliff graph before any commit.
        if(topology && !topology())return false;
        const bool addsOnly=MapGenConnections::OnlyAddsLand(localBefore,localAfter);
        // A complete shore component may extend beyond the local TMP halo.
        // Check its topology on the full scene whenever this patch touches
        // a coast (including a dry cliff edit next to a shore endpoint).
        bool shoreTopology=shore;
        for(const auto& entry:patch) {
            if(shoreTopology)break;
            const auto art=patchBase.shapes.find(entry.second.tile);
            shoreTopology=art!=patchBase.shapes.end() && (art->second.kind==MapGenConnections::Kind::Shore || art->second.kind==MapGenConnections::Kind::WaterCliff);
            for(int yy=-2;yy<=2 && !shoreTopology;++yy)for(int xx=-2;xx<=2 && !shoreTopology;++xx) {
                const auto cell=patchBase.cells.find({entry.first.first+xx,entry.first.second+yy});
                if(cell==patchBase.cells.end())continue;
                const auto shape=patchBase.shapes.find(cell->second.tile);
                shoreTopology=shape!=patchBase.shapes.end() && shape->second.kind==MapGenConnections::Kind::Shore;
            }
        }
        MapGenConnections::Snapshot staged;const bool needWorld=repairState.proof || shoreTopology || (!addsOnly && !waterfallJoin);
        if(needWorld) {
            const auto copied=repairState.profile?GetTickCount64():0;staged=patchBase;
            for(const auto& entry:patch)staged.cells[entry.first]=entry.second;
            if(repairState.profile)repairState.copyMs+=GetTickCount64()-copied;
        }
        std::set<std::tuple<std::string,int,int>> shoreIssues;
        MapGenConnections::Audit shoreTopologyAudit;
        if(shoreTopology) {
            shoreTopologyAudit=MapGenConnections::Check(staged);
            for(const auto& issue:shoreTopologyAudit.issues)if(issue.code=="shore_lake_in_sea" || issue.code=="shore_inland_back_chain") {
                const auto key=std::make_tuple(issue.code,issue.x,issue.y);
                if(!repairState.shoreTopologyIssues.count(key))return false;
                shoreIssues.insert(key);
            }
        }
        const auto access=repairState.profile?GetTickCount64():0;
        const bool reachable=addsOnly || waterfallJoin || MapGenConnections::PreservesLandAccess(patchBase,staged);
        if(repairState.profile)repairState.accessMs+=GetTickCount64()-access;
        if(!reachable)return false;
        if(repairState.proof) {
            const auto audited=repairState.profile?GetTickCount64():0;
            const auto actual=CaptureTerrainConnections();
            bool exactCache=actual.cells.size()==patchBase.cells.size();
            for(const auto& entry:actual.cells) {
                const auto cached=patchBase.cells.find(entry.first);
                if(cached==patchBase.cells.end()){exactCache=false;break;}
                const auto& a=entry.second;const auto& b=cached->second;
                if(std::tie(a.tile,a.sub,a.level,a.ramp,a.locked,a.sand,a.waterfallPlane)
                    !=std::tie(b.tile,b.sub,b.level,b.ramp,b.locked,b.sand,b.waterfallPlane)){exactCache=false;break;}
            }
            if(!exactCache) {
                ++RandomMapGenerator::s_connectionCheckFailures;
                std::printf("FAIL: incremental connection snapshot differs from actual terrain\n");return false;
            }
            const auto prior=MapGenConnections::Check(actual),after=shoreTopology?shoreTopologyAudit:MapGenConnections::Check(staged);
            const bool exact=MapGenConnections::PreservesHardConstraints(patchBase,staged,prior,after)
                && (!closeCliff || after.Count("cliff_port")<prior.Count("cliff_port"));
            if(repairState.profile)repairState.auditMs+=GetTickCount64()-audited;
            if(!exact) {
                ++RandomMapGenerator::s_connectionCheckFailures;
                std::printf("FAIL: local connection preflight disagrees with full-map audit\n");return false;
            }
        }
        localAudits.clear();
        if(shoreTopology) {
            repairState.shoreTopologyIssues=std::move(shoreIssues);
            repairState.shoreContoursSettled=false;
        }
        if(needWorld)patchBase=std::move(staged);
        else for(const auto& entry:patch)patchBase.cells[entry.first]=entry.second;
        input=std::move(patch);
        return true;
    };
    const auto retireCliffCells=[&](const std::set<std::pair<int,int>>& cells,int tile,int level=-1) {
        std::map<std::pair<int,int>,MapGenConnections::Cell> patch;
        for(const auto& xy:cells) {
            const auto* c=GetCellAt(xy.first,xy.second);MapCell ground=*c;ground.IsoTileTypeIndex=tile;
            patch[xy]={tile,0,level<0?c->Level:level,0,false,IsGreenGroundTile(&ground)};
        }
        // A removed upper cap can expose a tiny pre-existing height pocket
        // in a waterfall bank. Merge only bounded flat pockets whose entire
        // flat boundary agrees with the cap plane; cliffs and objects stay.
        std::set<std::pair<int,int>> seeds,visited;
        for(const auto& xy:cells)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx)seeds.emplace(xy.first+xx,xy.second+yy);
        for(const auto& seed:seeds) {
            const auto* c=GetCellAt(seed.first,seed.second);
            if(!c || cells.count(seed) || visited.count(seed) || !plain(c) || c->SlopeIndex || c->OverlayTypeIndex>=0
                || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(seed) || decorativeTerrain_.empty()
                || !(decorativeTerrain_[seed.first+size_.workSide*seed.second]&8))continue;
            const int plane=level<0?patch.begin()->second.level:level;if(c->Level==plane)continue;
            std::vector<std::pair<int,int>> pocket{seed};visited.insert(seed);bool bounded=true,edge=false;
            for(size_t i=0;i<pocket.size() && bounded;++i)for(int d=0;d<4;++d) {
                const std::pair<int,int> at{pocket[i].first+dx[d],pocket[i].second+dy[d]};
                const auto staged=patch.find(at);if(staged!=patch.end()){bounded&=staged->second.level==plane;edge=true;continue;}
                const auto* n=GetCellAt(at.first,at.second);if(!n){bounded=false;break;}
                if(!plain(n) || n->SlopeIndex)continue;
                if(n->Level!=c->Level){bounded&=n->Level==plane;edge=true;continue;}
                if(visited.count(at))continue;
                if(n->OverlayTypeIndex>=0 || (n->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(at)
                    || !(decorativeTerrain_[at.first+size_.workSide*at.second]&8) || pocket.size()>=8){bounded=false;break;}
                visited.insert(at);pocket.push_back(at);
            }
            if(bounded && edge)for(const auto& xy:pocket) {
                const auto* n=GetCellAt(xy.first,xy.second);patch[xy]={n->IsoTileTypeIndex,n->Height,plane,n->SlopeIndex,false,IsGreenGroundTile(n)};
            }
        }
        if(!safeConnectionPatch(patch))return false;
        for(const auto& entry:patch) {
            auto* c=GetCellAt(entry.first.first,entry.first.second);c->IsoTileTypeIndex=entry.second.tile;c->Height=static_cast<uint8_t>(entry.second.sub);c->Level=entry.second.level;
        }
        repairState.sceneHash=expectedStateHash=fingerprint();repairState.sceneValid=true;
        return true;
    };
    const auto replaceCliff=[&](const std::vector<int>& ids,const std::vector<Piece>& replacement,bool join=false) {
        std::vector<Piece> old;
        std::set<std::pair<int,int>> oldCells;
        for(int id:ids) {
            const auto&p=pieces[id];if(!holds(p))return false;old.push_back(p);
            for(const auto&f:shapes[p.slot].frames)oldCells.emplace(p.x+f.x,p.y+f.y);
        }
        if(!join && exterior(old)!=exterior(replacement))return false;

        struct Write {MapCell*c;int tile,sub,level;};
        std::map<std::pair<int,int>,Write> writes;
        for(const auto&p:replacement) {
            if(shapes[p.slot].frames.empty())return false;
            for(const auto&f:shapes[p.slot].frames) {
                const int x=p.x+f.x,y=p.y+f.y;auto*c=GetCellAt(x,y);
                if(!c || c->SlopeIndex || c->OverlayTypeIndex>=0 || cliffObjects.count({x,y}) || (c->AltFlags&AltCellFlags_ContainsBuilding)
                    || (!oldCells.count({x,y}) && !plain(c)))return false;
                if(!join && !oldCells.count({x,y}))for(const auto& cap:terminalCaps) {
                    const auto& e=cap.end;
                    if(ports.count({e.x+dx[e.dir],e.y+dy[e.dir],e.dir^2,e.side,cap.base}))continue;
                    if(p.base==cap.base && std::abs(x-e.x-dx[e.dir])<=1 && std::abs(y-e.y-dy[e.dir])<=1)return false;
                }
                const int level=p.base+f.z;
                if(level>c->Level && !oldCells.count({x,y}) && (p.slot==27 || p.slot==28 || p.slot==31 || p.slot==32))
                    for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                        const auto*n=GetCellAt(x+xx,y+yy);
                        if(IsCliffFamilyTile(n) && n->Level==p.base && CliffSubCellZ(n->IsoTileTypeIndex-first+1,n->Height)==0)return false;
                    }
                if(level<0 || level>kMaxTerrainLevel || std::abs(level-c->Level)>4 || (level<c->Level && !oldCells.count({x,y}) && !join))return false;
                // Cliff TMP frames are impassable rock, not flat walkable
                // surfaces. Actual ramp ownership and approved port datums
                // constrain them; a shared-ground vertex test does not.
                if(level!=c->Level || !oldCells.count({x,y}))for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                    const auto*n=GetCellAt(x+xx,y+yy);
                    if(!n || ((!join || decorativeTerrain_.empty() || !(decorativeTerrain_[x+size_.workSide*y]&8)) && (IsWaterTile(n) || IsShoreTile(n)))
                        || (!join && IsCliffFamilyTile(n) && !oldCells.count({x+xx,y+yy})))return false;
                }
                if(!writes.emplace(std::make_pair(x,y),Write{c,first+p.slot-1,f.sub,level}).second)return false;
            }
        }
        // Waterfall/ramp terminal permission cannot waive the dry shoreline
        // apron. Inspect the final footprint so neighbouring new frames do not
        // get mistaken for an external shore during a coupled replacement.
        for(const auto& entry:writes) {
            const int slot=entry.second.tile-first+1;
            const int datum=entry.second.level-CliffSubCellZ(slot,entry.second.sub);
            int frontLowerDirections=0;
            for(const auto& port:shapes[slot].link.ends)
                if(port.side==1)frontLowerDirections|=1<<(port.dir%2?2:1);
            for(int d=0;d<4;++d) {
                const std::pair<int,int> at{entry.first.first+dx[d],entry.first.second+dy[d]};
                if(writes.count(at))continue;
                const auto* n=GetCellAt(at.first,at.second);
                if(!IsShoreTile(n))continue;
                const bool frontLower=(frontLowerDirections&(1<<d)) && n->Level==datum;
                if(n->Level!=entry.second.level && !frontLower)continue;
                const auto* frame=TileCellAttrAt(n->IsoTileTypeIndex,n->Height);
                if(frame && frame->hasFrame && frame->terrainType==14)return false;
            }
        }
        for(const auto&xy:oldCells) {
            auto*c=GetCellAt(xy.first,xy.second);
            if(c->OverlayTypeIndex>=0 || cliffObjects.count(xy) || (c->AltFlags&AltCellFlags_ContainsBuilding))return false;
        }
        std::map<std::pair<int,int>,int> ground;
        if(join) {
            std::set<std::pair<int,int>> remaining;
            for(const auto&xy:oldCells)if(!writes.count(xy))remaining.insert(xy);
            while(!remaining.empty()) {
                std::vector<std::pair<int,int>> patch{*remaining.begin()};remaining.erase(remaining.begin());std::set<int> levels;
                for(size_t i=0;i<patch.size();++i)for(int d=0;d<4;++d) {
                    const std::pair<int,int> xy{patch[i].first+dx[d],patch[i].second+dy[d]};
                    if(remaining.erase(xy)){patch.push_back(xy);continue;}
                    if(oldCells.count(xy) || writes.count(xy))continue;
                    const auto*c=GetCellAt(xy.first,xy.second);if(c && !IsCliffFamilyTile(c) && !IsRampArtCell(c) && !c->SlopeIndex)levels.insert(c->Level);
                }
                if(levels.size()<=1) {
                    if(!levels.empty())for(const auto&xy:patch)ground[xy]=*levels.begin();
                } else for(const auto&xy:patch) {
                    // A moved cliff separates old high and low cells in this
                    // same patch. Classify them against the new oriented line
                    // instead of rejecting every path that moves a facade.
                    double best=4.01;int expected=GetCellAt(xy.first,xy.second)->Level;bool ambiguous=false;
                    for(const auto&p:replacement) {
                        const auto&e=shapes[p.slot].link.ends[0];const auto&f=shapes[p.slot].link.ends[1];
                        const double ax=p.x+e.x+0.5*dx[e.dir],ay=p.y+e.y+0.5*dy[e.dir];
                        const double vx=p.x+f.x+0.5*dx[f.dir]-ax,vy=p.y+f.y+0.5*dy[f.dir]-ay,len=vx*vx+vy*vy;
                        if(!len)continue;
                        const int hx=e.dir%2?0:(e.side==1?-1:1),hy=e.dir%2?(e.side==1?-1:1):0;
                        const double high=vx*hy-vy*hx,cross=vx*(xy.second-ay)-vy*(xy.first-ax);
                        const double t=(std::max)(0.0,(std::min)(1.0,((xy.first-ax)*vx+(xy.second-ay)*vy)/len));
                        const double qx=xy.first-ax-t*vx,qy=xy.second-ay-t*vy,distance=qx*qx+qy*qy;
                        if(std::abs(cross)<1e-6 || distance>best+1e-6)continue;
                        const int level=p.base+(cross*high>0?4:0);
                        if(distance<best-1e-6){best=distance;expected=level;ambiguous=false;}else if(level!=expected)ambiguous=true;
                    }
                    if(best<=4 && !ambiguous)ground[xy]=expected;
                }
            }
        }
        if(join) {
            // The contour can move across previously plain ground as well as
            // across erased cliff cells. Reclassify its free one-cell apron;
            // otherwise a connected wall leaves a raised square in its foot.
            std::set<std::pair<int,int>> apron;
            for(const auto&p:replacement)for(const auto&f:shapes[p.slot].frames)
                for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)apron.emplace(p.x+f.x+xx,p.y+f.y+yy);
            for(const auto&xy:apron) {
                if(writes.count(xy))continue;const auto*c=GetCellAt(xy.first,xy.second);
                if(!c || (!oldCells.count(xy) && !plain(c)) || c->SlopeIndex || c->OverlayTypeIndex>=0
                    || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(xy))continue;
                double best=4.01;int expected=c->Level;bool ambiguous=false;
                for(const auto&p:replacement) {
                    const auto&e=shapes[p.slot].link.ends[0];const auto&f=shapes[p.slot].link.ends[1];
                    const double ax=p.x+e.x+0.5*dx[e.dir],ay=p.y+e.y+0.5*dy[e.dir];
                    const double vx=p.x+f.x+0.5*dx[f.dir]-ax,vy=p.y+f.y+0.5*dy[f.dir]-ay,len=vx*vx+vy*vy;
                    if(!len)continue;
                    const int hx=e.dir%2?0:(e.side==1?-1:1),hy=e.dir%2?(e.side==1?-1:1):0;
                    const double cross=vx*(xy.second-ay)-vy*(xy.first-ax),high=vx*hy-vy*hx;
                    const double t=(std::max)(0.0,(std::min)(1.0,((xy.first-ax)*vx+(xy.second-ay)*vy)/len));
                    const double qx=xy.first-ax-t*vx,qy=xy.second-ay-t*vy,distance=qx*qx+qy*qy;
                    if(std::abs(cross)<1e-6 || distance>best+1e-6)continue;
                    const int level=p.base+(cross*high>0?4:0);
                    if(distance<best-1e-6){best=distance;expected=level;ambiguous=false;}else if(level!=expected)ambiguous=true;
                }
                if(best<=4 && !ambiguous && std::abs(expected-c->Level)<=4)ground[xy]=expected;
            }
        }
        for(const auto&p:replacement)if(p.slot==27 || p.slot==28 || p.slot==31 || p.slot==32) {
            // A sparse back corner owns no front facade. A nearby lower foot
            // from another front cliff would expose an unpainted side wall.
            for(const auto&f:shapes[p.slot].frames)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                const std::pair<int,int> at{p.x+f.x+xx,p.y+f.y+yy};
                const auto w=writes.find(at);const auto*n=GetCellAt(at.first,at.second);
                if(!(capConnection(p,0) || capConnection(p,1)) && IsShoreTile(n) && n->Level==p.base+f.z)return false;
                if(w!=writes.end()) {
                    const int slot=w->second.tile-first+1;
                    if(slot>=1 && slot<=40 && CliffSubCellZ(slot,w->second.sub)==0)return false;
                } else if(!oldCells.count(at) && IsCliffFamilyTile(n)
                    && CliffSubCellZ(n->IsoTileTypeIndex-first+1,n->Height)==0 && n->Level==p.base)return false;
            }
            if(p.slot!=27 && p.slot!=28 && p.slot!=31 && p.slot!=32)continue;
            const int offset=(p.slot==27 || p.slot==31)?1:0;const std::pair<int,int> xy{p.x+offset,p.y+offset};
            if(offset)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                const std::pair<int,int> at{xy.first+xx,xy.second+yy};const auto w=writes.find(at);const auto*n=GetCellAt(at.first,at.second);
                if(w!=writes.end()) {
                    const int slot=w->second.tile-first+1;
                    if(slot>=1 && slot<=40 && CliffSubCellZ(slot,w->second.sub)==0 && w->second.level==p.base)return false;
                } else if(!oldCells.count(at) && IsCliffFamilyTile(n) && n->Level==p.base
                    && CliffSubCellZ(n->IsoTileTypeIndex-first+1,n->Height)==0)return false;
            }
            if(writes.count(xy))continue;const int expected=p.base+(offset?4:0);const auto*c=GetCellAt(xy.first,xy.second);
            if(!c || c->SlopeIndex || c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(xy)
                || (!oldCells.count(xy) && (!plain(c) || c->Level!=expected)) || std::abs(c->Level-expected)>4)return false;
            ground[xy]=expected;
        }
        std::map<std::pair<int,int>,MapGenConnections::Cell> patch;
        for(const auto&xy:oldCells)if(!writes.count(xy)) {
            const auto*c=GetCellAt(xy.first,xy.second);
            patch[xy]={0,0,ground.count(xy)?ground[xy]:c->Level,0,false,false};
        }
        for(const auto&entry:writes){const auto&w=entry.second;patch[entry.first]={w.tile,w.sub,w.level,0,false,false};}
        for(const auto&entry:ground) {
            const auto at=entry.first;
            if(!patch.count(at)){const auto*c=GetCellAt(at.first,at.second);patch[at]={c->IsoTileTypeIndex,c->Height,c->Level,c->SlopeIndex,false,IsGreenGroundTile(c)};}
            patch[at].level=entry.second;
        }
        bool waterfallJoin=false;
        if(join)for(const auto&cap:waterfallCaps)for(const auto&p:replacement)
            if(cap.base==p.base && std::abs(p.x-cap.end.x)+std::abs(p.y-cap.end.y)<=12)waterfallJoin=true;
        // A broken waterfall wall is not a legitimate pre-existing route.
        // Its surrounding planes are reclassified by the side pass after the
        // joined facade; ordinary contour edits must preserve current access.
        const auto topology=[&]() {
            std::vector<Piece> updated;
            for(size_t i=0;i<pieces.size();++i)if(holds(pieces[i]) && std::find(ids.begin(),ids.end(),static_cast<int>(i))==ids.end())updated.push_back(pieces[i]);
            updated.insert(updated.end(),replacement.begin(),replacement.end());
            return unsupportedLoops(updated).empty();
        };
        // Classify ground along a moved contour as part of the same transaction.
        // If that inference fails the shared constraints, a wall that already
        // has correct supporting planes may need only its missing art.
        auto minimal=patch;
        for(const auto& entry:ground)if(!writes.count(entry.first)) {
            if(oldCells.count(entry.first))minimal[entry.first].level=GetCellAt(entry.first.first,entry.first.second)->Level;
            else minimal.erase(entry.first);
        }
        const bool closeCliff=join && exterior(old)!=exterior(replacement);
        if(!safeConnectionPatch(patch,waterfallJoin,closeCliff,topology)) {
            if(!safeConnectionPatch(minimal,waterfallJoin,closeCliff,topology))return false;
            patch=std::move(minimal);
        }
        for(const auto& entry:patch) {
            auto* c=GetCellAt(entry.first.first,entry.first.second);const auto& value=entry.second;
            c->IsoTileTypeIndex=value.tile;c->Height=static_cast<uint8_t>(value.sub);c->Level=value.level;c->SlopeIndex=static_cast<uint8_t>(value.ramp);
        }
        repairState.sceneHash=expectedStateHash=fingerprint();repairState.sceneValid=true;
        return true;
    };
    int naturalWaterArea=0,naturalWaterDelta=0;
    const auto wetShoreCell=[&](int tile,int sub) {
        const auto*f=TileCellAttrAt(tile,sub);
        return (tile>=waterTileIndex_ && tile<waterTileIndex_+14)
            || (tile>=shorePieces_ && tile<shorePieces_+42 && f && (f->terrainType==9 || f->terrainType==10));
    };
    const auto riverShoreCell = [&](XY at) {
        return riverShoreStyle_.empty() ? RiverShoreCell::Other
            : riverShoreStyle_[at.first + at.second * size_.workSide];
    };
    const auto fitsShoreContour = [&](XY at, int tile, int sub) {
        const auto reach = riverShoreCell(at);
        if (reach == RiverShoreCell::DryCliffRim)
            return !InRange(tile, shorePieces_, 42) && !InRange(tile, waterTileIndex_, 14);
        if (reach != RiverShoreCell::BeyondWetLimit || !wetShoreCell(tile, sub)) return true;
        const auto* old = GetCellAt(at.first, at.second);
        return old && wetShoreCell(old->IsoTileTypeIndex, old->Height);
    };
    if(shore && naturalShoreCode>0) {
        CellIterator cells;cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto*c=cells.Next())if(WorkAt(CellX(c),CellY(c)).data[14]==naturalShoreCode
            && wetShoreCell(c->IsoTileTypeIndex,c->Height))++naturalWaterArea;
    }
    enum class ShoreEdit { Repair, JoinPorts, VaryContour };
    const auto replaceShore=[&](const std::vector<int>&ids,const std::vector<Piece>&replacement,
                                  const std::set<XY>&looseCells, ShoreEdit edit=ShoreEdit::Repair)->bool {
        if(replacement.empty())return false;
        const bool join = edit == ShoreEdit::JoinPorts;
        const int base=replacement.front().base;
        std::vector<Piece> old;std::set<std::pair<int,int>> oldCells=looseCells;
        bool valid=true;
        for(int id:ids) {
            const auto&q=pieces[id];if(!holds(q)){valid=false;break;}old.push_back(q);
            for(const auto&f:shapes[q.slot].frames)oldCells.emplace(q.x+f.x,q.y+f.y);
        }
        if(!valid || (!join && !old.empty() && looseCells.empty() && exterior(old)!=exterior(replacement)))return false;
        if(join) {
            std::vector<Piece> all,updated;
            for(size_t i=0;i<pieces.size();++i)if(holds(pieces[i])) {
                all.push_back(pieces[i]);if(std::find(ids.begin(),ids.end(),static_cast<int>(i))==ids.end())updated.push_back(pieces[i]);
            }
            updated.insert(updated.end(),replacement.begin(),replacement.end());
            if(exterior(updated).size()>=exterior(all).size())return false;
        }
        struct Ground {int tile,sub;};
        std::map<std::pair<int,int>,Ground> writes;
        for(const auto&xy:oldCells) {
            const auto*c=GetCellAt(xy.first,xy.second);
            const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            writes[xy]={a && a->terrainType==14?greenTileIndex_:WaterFillTile(),0};
        }
        const auto eligible=[&](int x,int y) {
            const auto*c=GetCellAt(x,y);
            return c && c->Level==base && !c->SlopeIndex && !IsRampArtCell(c) && !IsCliffFamilyTile(c)
                && c->OverlayTypeIndex<0 && !(c->AltFlags&AltCellFlags_ContainsBuilding) && !cliffObjects.count({x,y})
                && (oldCells.count({x,y}) || IsWaterTile(c) || plain(c))
                && c->IsoTileTypeIndex!=waterTileIndex_+6 && c->IsoTileTypeIndex!=waterTileIndex_+7 && c->IsoTileTypeIndex!=waterTileIndex_+13;
        };
        // Consume any intersected sea image in full, including all 2x2 frames.
        std::set<std::pair<int,int>> waterReset;
        if(naturalShoreCode>0)for(const auto&xy:oldCells) {
            const auto*c=GetCellAt(xy.first,xy.second);if(!IsWaterTile(c))continue;
            const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);
            if(!a || a->cellsInX<1 || a->cellsInY<1){valid=false;break;}
            const int ax=xy.first-c->Height%a->cellsInX,ay=xy.second-c->Height/a->cellsInX;
            for(int yy=0;yy<a->cellsInY && valid;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                const int sub=xx+yy*a->cellsInX;if(!TileCellHasFrame(c->IsoTileTypeIndex,sub))continue;
                const auto*n=GetCellAt(ax+xx,ay+yy);
                if(!eligible(ax+xx,ay+yy) || n->IsoTileTypeIndex!=c->IsoTileTypeIndex || n->Height!=sub){valid=false;break;}
                waterReset.emplace(ax+xx,ay+yy);
            }
        }
        for(const auto&part:replacement)for(const auto&f:shapes[part.slot].frames) {
            const int x=part.x+f.x,y=part.y+f.y;
            if(!eligible(x,y)){valid=false;break;}
            const auto*c=GetCellAt(x,y);
            if(!IsWaterTile(c))continue;
            const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);
            if(!a || a->cellsInX<1 || a->cellsInY<1){valid=false;break;}
            const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX;
            for(int yy=0;yy<a->cellsInY && valid;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                const int sub=xx+yy*a->cellsInX;if(!TileCellHasFrame(c->IsoTileTypeIndex,sub))continue;
                const auto*n=GetCellAt(ax+xx,ay+yy);
                if(!eligible(ax+xx,ay+yy) || n->IsoTileTypeIndex!=c->IsoTileTypeIndex || n->Height!=sub){valid=false;break;}
                waterReset.emplace(ax+xx,ay+yy);
            }
        }
        for(const auto&xy:oldCells)if(!eligible(xy.first,xy.second)){valid=false;break;}
        if(!valid)return false;
        for(const auto&xy:waterReset)writes[xy]={WaterFillTile(),0};
        for(const auto&part:replacement)for(const auto&f:shapes[part.slot].frames)writes[{part.x+f.x,part.y+f.y}]={first+part.slot-1,f.sub};
        // Resolve the cells left by removed rectangles as connected patches.
        // New coastline art separates dry ground from open sea. Its mixed
        // frames are not used as ground seeds; dry/sea surfaces on either side
        // determine the fill, independently of a theater's walkability tags.
        std::set<std::pair<int,int>> remaining;
        for(const auto&w:writes)if(w.second.tile<first || w.second.tile>=first+42)remaining.insert(w.first);
        while(!remaining.empty() && valid) {
            std::vector<std::pair<int,int>> patch{*remaining.begin()};remaining.erase(remaining.begin());
            bool drySeed=false,wetSeed=false;
            for(size_t q=0;q<patch.size();++q)for(int d=0;d<4;++d) {
                const std::pair<int,int> xy{patch[q].first+dx[d],patch[q].second+dy[d]};
                if(remaining.erase(xy)){patch.push_back(xy);continue;}
                if(std::find(patch.begin(),patch.end(),xy)!=patch.end())continue;
                const auto w=writes.find(xy);const auto*c=GetCellAt(xy.first,xy.second);
                if(!c){valid=false;break;}
                const int tile=w==writes.end()?c->IsoTileTypeIndex:w->second.tile;
                const int sub=w==writes.end()?c->Height:w->second.sub;
                const auto*attr=TileCellAttrAt(tile,sub);
                if(tile>=waterTileIndex_ && tile<waterTileIndex_+14)wetSeed=true;
                else if(tile>=first && tile<first+42) {
                    if(attr && attr->terrainType==14)drySeed=true;
                    else if(attr && attr->terrainType==9)wetSeed=true;
                } else if(plain(c) || tile==greenTileIndex_)drySeed=true;
            }
            if(drySeed && wetSeed){valid=false;break;}
            for(const auto&xy:patch)writes[xy]={drySeed?greenTileIndex_:WaterFillTile(),0};
        }
        if(!valid)return false;
        std::map<std::pair<int,int>,MapGenConnections::Cell> patch;
        for(const auto&w:writes) {
            const auto*c=GetCellAt(w.first.first,w.first.second);
            patch[w.first]={w.second.tile,w.second.sub,c->Level,c->SlopeIndex,false,w.second.tile==greenTileIndex_};
        }
        // Sparse shore frames can leave old sea cells on the new land side.
        // Include those cells in the same strict transaction as the artwork.
        if(!repairState.sceneValid || repairState.sceneHash!=expectedStateHash) {
            patchBase=CaptureTerrainConnections();repairState.sceneHash=expectedStateHash;repairState.sceneValid=true;
            localAudits.clear();
        }
        int left=size_.workSide,top=size_.workSide,right=-1,bottom=-1;
        for(const auto& entry:patch){left=(std::min)(left,entry.first.first);right=(std::max)(right,entry.first.first);top=(std::min)(top,entry.first.second);bottom=(std::max)(bottom,entry.first.second);}
        auto local=ConnectionArea(patchBase,left,top,right,bottom);
        for(const auto& entry:patch) {
            const auto original=local.cells.find(entry.first);auto value=entry.second;
            if(original!=local.cells.end()){value.locked=original->second.locked;value.waterfallPlane=original->second.waterfallPlane;}
            local.cells[entry.first]=value;
        }
        const int filledLand=MapGenConnections::FillShoreLandSides(local);
        const int clearedSea=MapGenConnections::ClearShoreWaterSides(local);
        if(filledLand || clearedSea)for(const auto& entry:local.cells) {
            const auto old=patchBase.cells.find(entry.first);if(old==patchBase.cells.end())continue;
            const auto& a=old->second;const auto& b=entry.second;
            if(std::tie(a.tile,a.sub,a.level,a.ramp,a.sand)!=std::tie(b.tile,b.sub,b.level,b.ramp,b.sand))patch[entry.first]=b;
        }
        int waterDelta=0;
        if(naturalShoreCode>0)for(const auto& e:patch) {
            const auto*c=GetCellAt(e.first.first,e.first.second);
            waterDelta+=static_cast<int>(wetShoreCell(e.second.tile,e.second.sub))-wetShoreCell(c->IsoTileTypeIndex,c->Height);
        }
        if(naturalShoreCode>0 && std::abs(naturalWaterDelta+waterDelta)*100>(std::max)(80,naturalWaterArea)*15)return false;
        // The fill around multi-cell shore art can also make a wet cell.
        // Check the finished draft against the same bound as piece selection.
        if (edit == ShoreEdit::VaryContour && std::any_of(patch.begin(), patch.end(), [&](const auto& entry) {
            return !fitsShoreContour(entry.first, entry.second.tile, entry.second.sub);
        })) return false;
        if(!safeConnectionPatch(patch))return false;
        naturalWaterDelta+=waterDelta;
        for(const auto& entry:patch)writes[entry.first]={entry.second.tile,entry.second.sub};
        if(decorativeTerrain_.empty())decorativeTerrain_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
        for(const auto&w:writes) {
            auto*c=GetCellAt(w.first.first,w.first.second);c->IsoTileTypeIndex=w.second.tile;c->Height=static_cast<uint8_t>(w.second.sub);
            decorativeTerrain_[w.first.first+size_.workSide*w.first.second]|=4;
            if(naturalShoreCode>0)WorkAt(w.first.first,w.first.second).data[14]=naturalShoreCode;
        }
        repairState.sceneHash=expectedStateHash=fingerprint();repairState.sceneValid=true;
        return true;
    };
    const auto styleShore=[&]() {
        if(!repairState.sceneValid || repairState.sceneHash!=expectedStateHash) {
            patchBase=CaptureTerrainConnections();repairState.sceneHash=expectedStateHash;repairState.sceneValid=true;
            localAudits.clear();
        }
        const int side = size_.workSide;
        auto audit = naturalShoreCode ? MapGenConnections::Audit{} : MapGenConnections::Check(patchBase);
        const auto clearance = ShoreContourClearance(patchBase, audit, side);
        unsigned blockedPlacements = 0;
        MapGenShorePath::Controls controls;
        if (!naturalShoreCode) {
            const bool islandCoast = UsesIslandWaterLayout(config_.landType);
            // Island silhouettes already have broad bays. Spend less of the
            // free contour pass weaving or doubling back along those bays.
            if (islandCoast) {
                controls.maxChanges = 7;
                controls.maxDeviation = 3.0;
                controls.returnChance = 0;
            }
            // The early design pass already varies unobstructed shorelines.
            // Revisit measured repeats even where that pass placed artwork.
            // These edits still have to preserve roads, cliffs and water.
            // A complete reframe preserves each cell's surface and outer
            // ports, so a whole-map run can also fix a reserved shore strip.
            if (CompactNativeStrips(patchBase,audit,config_.mapRngSeed,true,!config_.editorSelection[0])) {
                ApplyTerrainConnectionChanges(patchBase);
                repairState.sceneHash=expectedStateHash=fingerprint();
                localAudits.clear();
                return 1;
            }
            const auto runs = MapGenConnections::ShoreStyleRuns(patchBase,audit);
            if (repairState.shoreStylePasses && runs.empty()) return 0;
            for (const auto& run : runs) controls.styleAnchors.push_back(run.at);
            if (!controls.styleAnchors.empty()) {
                controls.repairStyleRuns = true;
                if (islandCoast) {
                    // Preserve the shared native run limits and room to
                    // make a real turn when the measured run requires it.
                    controls.maxDeviation = 4.5;
                    controls.maxChanges = 10;
                }
                controls.maxGeometryRun = MapGenPathStyle::NativeShoreGeometryLimit;
                controls.maxDirectionRun = MapGenPathStyle::NativeShoreDirectionLimit;
                controls.maxPatternRun = MapGenPathStyle::NativeShorePatternLimit;
                controls.contextPiece = [&](int id) { return holds(pieces[id]); };
            }
        }
        const auto alreadyStyled = [&](int x, int y) {
            return !controls.repairStyleRuns && !shoreStyleCells_.empty() && shoreStyleCells_[x+side*y];
        };
        controls.deviationLimit = [&](const std::set<XY>& old) {
            bool river = false;
            for (const auto at : old) {
                if (!IsRiverFallWater(GetCellAt(at.first, at.second))) continue;
                const auto reach = riverShoreCell(at);
                if (reach == RiverShoreCell::WideRiver)
                    return controls.maxDeviation;
                river |= reach != RiverShoreCell::Other;
            }
            return river ? 2.5 : controls.maxDeviation;
        };
        controls.placementFits = [&](int slot, int x, int y, const auto&) {
            // Only the actual shore frames create a beach collar. The
            // swept ground can still pass along roads and shaped terrain.
            const int tile = first + slot - 1;
            for (const auto& frame : patchBase.shapes.at(tile).frames) {
                const int xx = x + frame.x, yy = y + frame.y;
                const auto* cell = GetCellAt(xx, yy);
                if (!cell || !fitsShoreContour({xx, yy}, tile, frame.sub)) return false;
                const unsigned beach = cell->Level <= 12 ? 1u << cell->Level : 0;
                const unsigned dry = frame.terrain == 14 ? beach << 16 : 0;
                if (clearance[xx + side * yy] & (ShoreContourRoadBit | beach | dry)) {
                    ++blockedPlacements;
                    return false;
                }
            }
            return true;
        };
        const auto owned=[&](const Piece&p) {
            if(!holds(p))return false;
            for (const auto& f : shapes[p.slot].frames) {
                const int x = p.x+f.x, y = p.y+f.y;
                const auto at = patchBase.cells.find({x,y});
                if (at == patchBase.cells.end() || at->second.locked
                    || (naturalShoreCode > 0 && WorkAt(x,y).data[14] != naturalShoreCode)
                    || alreadyStyled(x,y)) return false;
            }
            return true;
        };
        const auto eligible=[&](const std::pair<int,int>&at,const std::set<std::pair<int,int>>&old) {
            const auto*c=GetCellAt(at.first,at.second);if(!c)return false;
            const auto surface = patchBase.cells.find(at);
            if (surface == patchBase.cells.end() || surface->second.locked) return false;
            if(!shoreContourBand_.empty() && !shoreContourBand_[at.first+size_.workSide*at.second])return false;
            if(alreadyStyled(at.first,at.second))return false;
            const auto*origin=GetCellAt(old.begin()->first,old.begin()->second);
            if(c->Level!=origin->Level || c->SlopeIndex || IsRampArtCell(c) || IsCliffFamilyTile(c)
                || c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(at))return false;
            if(IsShoreTile(c))return old.count(at)!=0;
            if(IsWaterTile(c))return c->IsoTileTypeIndex!=waterTileIndex_+6 && c->IsoTileTypeIndex!=waterTileIndex_+7
                && c->IsoTileTypeIndex!=waterTileIndex_+13
                && (naturalShoreCode<=0 || WorkAt(at.first,at.second).data[14]==naturalShoreCode);
            return plain(c);
        };
        const auto commit=[&](const std::vector<int>&ids,const std::vector<Piece>&path,const std::set<std::pair<int,int>>&swept) {
            std::set<std::pair<int,int>> old;
            for(int id:ids)for(const auto&f:shapes[pieces[id].slot].frames)old.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
            for(const auto&at:swept)if(!eligible(at,old))return false;
            if (!replaceShore(ids, path, swept, ShoreEdit::VaryContour)) return false;
            if(shoreStyleCells_.empty())shoreStyleCells_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
            for(const auto& at:old)shoreStyleCells_[at.first+size_.workSide*at.second]=1;
            for(const auto& p:path)for(const auto& f:shapes[p.slot].frames)shoreStyleCells_[p.x+f.x+size_.workSide*(p.y+f.y)]=1;
            return true;
        };
        const auto styleStarted=GetTickCount64();MapGenShorePath::Stats stats;
        const int changed=MapGenShorePath::Refine(pieces,shapes,next,owned,eligible,commit,
            CoordHash(naturalShoreCode,config_.mapRngSeed,0x5A0AEu),&stats,controls);
#if RMG_DEV
        char debug[4]={};if(GetEnvironmentVariableA("RMG_DEBUG_SHORE",debug,sizeof(debug)))
            std::printf("SHORE-STYLE g=%d arcs=%d goals=%d offsets=%d corners=%d runs=%d commits=%d accepted=%d lateral=%d reverse=%d ms=%llu clearance=%u\n",naturalShoreCode,stats.arcs,stats.goals,stats.offsets,stats.corners,stats.runs,stats.commits,stats.accepted,stats.lateral,stats.returns,GetTickCount64()-styleStarted,blockedPlacements);
#endif
        DiagLog("LAKE-CONNECTED code=%d changes=%d delta=%d",naturalShoreCode,changed,naturalWaterDelta);
        return changed;
    };
    if(shore && naturalShoreCode>0) {styleShore();return;}
    // Run texture and contour variety after structural joins have settled.
    const auto refineArt=[&]() {
    int stripMerges=0;
    for(size_t i=0;!shore && i<pieces.size();++i) {
        const auto&p=pieces[i];int wide=0,sx=0,sy=0;
        if(p.slot==8){wide=5;sx=1;}else if(p.slot==18){wide=15;sy=1;}
        else if(p.slot==26){wide=23;sx=1;}else if(p.slot==38){wide=35;sy=1;}
        if(!wide || !holds(p))continue;
        for(int e=0;e<2;++e) {
            const auto n=next(static_cast<int>(i),e);if(n.first<0)continue;
            const auto&q=pieces[n.first];
            if(q.slot!=p.slot || q.x!=p.x+sx || q.y!=p.y+sy || !holds(q))continue;
            const int slot=wide+CoordHash(p.x,p.y,0xD021u)%3;
            const std::vector<int> ids{static_cast<int>(i),n.first};const std::vector<Piece> replacement{{p.x,p.y,slot,p.base}};
            if(replaceCliff(ids,replacement))++stripMerges;
        }
    }
    if(stripMerges){RefineConnectedTiles(shore,placeLandmarks);return;}
    const auto varyArt=[&]() {
        if (!repairState.sceneValid || repairState.sceneHash!=expectedStateHash) {
            patchBase=CaptureTerrainConnections();
            repairState.sceneHash=expectedStateHash;
            repairState.sceneValid=true;
            localAudits.clear();
        }
        const auto family=[&](int slot)->std::pair<int,int> {
            if(shore) {
                for(int base:{1,9,17,25})if(slot>=base && slot<base+3)return {base,3};
                for(int base:{7,15,23,31,33,35,37,39})if(slot==base || slot==base+1)return {base,2};
            } else {
                if(slot==3 || slot==4)return {3,2};
                for(int base:{5,9,12,15,23,35})if(slot>=base && slot<base+3)return {base,3};
                if(slot==19 || slot==20)return {19,2};if(slot==29 || slot==30)return {29,2};
            }
            return {slot,1};
        };
        const auto cap=[&](int slot){return !shore && (slot==26 || slot==29 || slot==30 || slot==33 || slot==34 || slot==38 || slot==39 || slot==40);};
        std::vector<uint8_t> visited(pieces.size(),0);
        std::vector<std::pair<int,int>> roots;
        for(size_t i=0;i<pieces.size();++i)for(int e=0;e<2;++e)if(next(static_cast<int>(i),e).first<0)roots.emplace_back(static_cast<int>(i),e);
        for(size_t i=0;i<pieces.size();++i)roots.emplace_back(static_cast<int>(i),0);
        for(const auto root:roots) {
            std::vector<int> history;int id=root.first,in=root.second;
            while(id>=0 && !visited[id]) {
                visited[id]=1;auto&p=pieces[id];const auto fam=family(p.slot);int chosen=p.slot;
                const bool closed=(next(id,0).first>=0 || capConnection(p,0)) && (next(id,1).first>=0 || capConnection(p,1));
                bool unlocked=true;
                for (const auto& f : shapes[p.slot].frames) {
                    const auto cell=patchBase.cells.find({p.x+f.x,p.y+f.y});
                    if (cell!=patchBase.cells.end() && cell->second.locked) {
                        unlocked=false;
                        break;
                    }
                }
                if(!cap(p.slot) && holds(p) && closed && unlocked) {
                    const int begin=static_cast<int>(CoordHash(p.x,p.y,0xA47u)%fam.second);int best=100000;
                    for(int j=0;j<fam.second;++j) {
                        const int candidate=fam.first+(begin+j)%fam.second;
                        if(shapes[candidate].frames.size()!=shapes[p.slot].frames.size())continue;
                        bool equivalent=true;
                        for(size_t k=0;k<shapes[p.slot].frames.size();++k) {
                            const auto&one=shapes[p.slot].frames[k];const auto&two=shapes[candidate].frames[k];
                            if(one.x!=two.x || one.y!=two.y || one.z!=two.z)equivalent=false;
                            if(shore) {
                                const auto* oldFrame=TileCellAttrAt(first+p.slot-1,one.sub);
                                const auto* newFrame=TileCellAttrAt(first+candidate-1,two.sub);
                                if(!oldFrame || !newFrame || oldFrame->terrainType!=newFrame->terrainType
                                    || oldFrame->rampType!=newFrame->rampType)equivalent=false;
                            }
                        }
                        if(shore)for(int e=0;e<2;++e) {
                            const auto& one=shapes[p.slot].link.ends[e];
                            const auto& two=shapes[candidate].link.ends[e];
                            if(std::tie(one.x,one.y,one.dir,one.side)!=std::tie(two.x,two.y,two.dir,two.side))equivalent=false;
                        }
                        if(!equivalent)continue;
                        int score=j;const int n=static_cast<int>(history.size());
                        if(n && candidate==history.back())score+=1000;
                        // Score repeated words of length two and three, across caps.
                        for(int period:{2,3})if(n>=2*period-1) {
                            bool repeat=candidate==history[n-period];
                            for(int k=1;k<period;++k)repeat&=history[n-k]==history[n-period-k];
                            if(repeat)score+=250;
                        }
                        if(score<best){best=score;chosen=candidate;}
                    }
                    if(shore && chosen!=p.slot && decorativeTerrain_.empty())decorativeTerrain_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
                    for(const auto&frame:shapes[p.slot].frames) {
                        GetCellAt(p.x+frame.x,p.y+frame.y)->IsoTileTypeIndex=first+chosen-1;
                        if(shore && chosen!=p.slot)decorativeTerrain_[p.x+frame.x+size_.workSide*(p.y+frame.y)]|=4;
                    }
                    p.slot=chosen;history.push_back(chosen);
                }
                const auto n=next(id,in^1);id=n.first;in=n.second;
            }
        }
    };
    if(!shore) {varyArt();return;}
    if (repairState.styleShoreline && !repairState.shoreContoursSettled) {
        // Rebuild the native shape graph from the new coast before choosing
        // texture variants. A palette-only restart cannot open new room.
        if (styleShore()) {
            if (++repairState.shoreStylePasses < 3) RefineConnectedTiles(shore,placeLandmarks);
            return;
        }
        repairState.shoreContoursSettled = true;
    }
    if(!placeLandmarks){varyArt();return;}
    // Match both ports to a complete old shoreline chain before considering
    // the sparse footprint of either landmark. No global RNG is consumed.
    std::set<std::pair<int,int>> objects;
    for(const auto&o:terrainObjects_)objects.emplace(o.coords.X,o.coords.Y);
    std::vector<std::pair<int,int>> placed[2];
    for(const auto&p:pieces)if(p.slot>=41)placed[p.slot-41].emplace_back(p.x,p.y);
    struct Candidate {uint32_t rank;Piece piece;std::vector<int> ids;std::vector<Piece> path;};
    std::vector<Candidate> candidates;
    for(size_t i=0;i<pieces.size();++i)for(int e=0;e<2;++e)for(int slot:{41,42}) {
        if(pieces[i].slot>=41 || shapes[slot].frames.empty())continue;
        const auto&p=pieces[i];const auto&start=shapes[p.slot].link.ends[e];
        const auto&largeStart=shapes[slot].link.ends[0];
        if(start.dir!=largeStart.dir || start.side!=largeStart.side)continue;
        Piece landmark{p.x+start.x-largeStart.x,p.y+start.y-largeStart.y,slot,p.base};
        std::map<Key,std::vector<int>> targets;
        std::vector<int> ids;int id=static_cast<int>(i),in=e;
        for(int steps=0;steps<16;++steps) {
            if(id<0 || pieces[id].slot>=41 || std::find(ids.begin(),ids.end(),id)!=ids.end())break;
            const auto&q=pieces[id];if(std::abs(q.x-landmark.x)>15 || std::abs(q.y-landmark.y)>12)break;
            ids.push_back(id);const auto&end=shapes[q.slot].link.ends[in^1];
            targets[{q.x+end.x,q.y+end.y,end.dir,end.side,q.base}]=ids;
            const auto n=next(id,in^1);id=n.first;in=n.second;
        }
        std::vector<Piece> path{landmark};std::set<std::pair<int,int>> occupied;
        for(const auto&f:shapes[slot].frames)occupied.emplace(landmark.x+f.x,landmark.y+f.y);
        int budget=640,solutions=0;bool found=false;
        const auto extend=[&](const auto&self,const Piece&last,int out,int depth)->void {
            if(found || (--repairState.search<0 || --budget<0))return;
            const auto&end=shapes[last.slot].link.ends[out];
            const Key key{last.x+end.x,last.y+end.y,end.dir,end.side,last.base};
            const auto t=targets.find(key);
            if(t!=targets.end()) {
                candidates.push_back({CoordHash(landmark.x,landmark.y,0x51A2u+slot),landmark,t->second,path});
                if(++solutions>=8)found=true;
                return;
            }
            if(depth==4)return;
            const int wx=last.x+end.x+dx[end.dir],wy=last.y+end.y+dy[end.dir];
            for(int k:{12,9,13,14,4,1,5,6,7,15,17,20,21,22,23,25,28,29,30,31,33,35,37,39})for(int inc=0;inc<2;++inc) {
                const auto&other=shapes[k].link.ends[inc];
                if(other.dir!=(end.dir^2) || other.side!=end.side || shapes[k].frames.empty())continue;
                Piece q{wx-other.x,wy-other.y,k,last.base};
                if(std::abs(q.x-landmark.x)>12 || std::abs(q.y-landmark.y)>9)continue;
                bool fits=true;
                for(const auto&f:shapes[k].frames) {
                    const int x=q.x+f.x,y=q.y+f.y;const auto*c=GetCellAt(x,y);
                    if(occupied.count({x,y}) || !c || c->Level!=p.base || c->SlopeIndex || IsCliffFamilyTile(c)
                        || IsRampArtCell(c) || (!IsShoreTile(c) && !IsWaterTile(c) && !plain(c))){fits=false;break;}
                }
                if(!fits)continue;
                for(const auto&f:shapes[k].frames)occupied.emplace(q.x+f.x,q.y+f.y);
                path.push_back(q);self(self,q,inc^1,depth+1);path.pop_back();
                for(const auto&f:shapes[k].frames)occupied.erase({q.x+f.x,q.y+f.y});
            }
        };
        extend(extend,landmark,1,0);
    }
    std::sort(candidates.begin(),candidates.end(),[](const Candidate&a,const Candidate&b){return a.rank<b.rank;});
    int landmarks=0;
    for(const auto&candidate:candidates) {
        const auto&p=candidate.piece;
        bool nearbyLandmark=false;for(const auto&xy:placed[p.slot-41])
            if(std::abs(xy.first-p.x)<45 && std::abs(xy.second-p.y)<45){nearbyLandmark=true;break;}
        // A stable probability gate also makes repeated calls idempotent.
        if(nearbyLandmark || candidate.rank%100>=60)continue;
        if (!replaceShore(candidate.ids, candidate.path, {}, ShoreEdit::VaryContour)) continue;
        placed[p.slot-41].emplace_back(p.x,p.y);++landmarks;
    }
    DiagLog("CONNECTED-SHORE candidates=%zu landmarks=%d",candidates.size(),landmarks);
    if(landmarks){RefineConnectedTiles(true,placeLandmarks);return;}
    varyArt();
    };
    // Reverse reachability eliminates dead ends before exploring full paths.
    // Equivalent art variants share a geometry; they must not consume separate
    // search branches. Actual TMP cells remain exclusive throughout the path.
    const auto joinCliffPath=[&](MicroCliffEnd start,MicroCliffEnd goal,int base,
                                const std::vector<int>& ids,int depthLimit,int& totalBudget,const std::set<std::pair<int,int>>* vacate=nullptr) {
        if(totalBudget<=0)return false;
        std::set<std::pair<int,int>> allowed;
        for(int id:ids)for(const auto& f:shapes[pieces[id].slot].frames)allowed.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
        std::vector<int> slots;
        std::set<std::vector<int>> geometries;
        for(int slot=1;slot<=40;++slot) {
            if(shapes[slot].frames.empty())continue;
            std::vector<int> signature;
            for(const auto& e:shapes[slot].link.ends){signature.push_back(e.x);signature.push_back(e.y);signature.push_back(e.dir);signature.push_back(e.side);}
            for(const auto& f:shapes[slot].frames){signature.push_back(f.x);signature.push_back(f.y);signature.push_back(f.z);}
            if(geometries.insert(signature).second)slots.push_back(slot);
        }
        int left=(std::min)(start.x,goal.x)-2,right=(std::max)(start.x,goal.x)+2;
        int top=(std::min)(start.y,goal.y)-2,bottom=(std::max)(start.y,goal.y)+2;
        for(const auto& xy:allowed){left=(std::min)(left,xy.first-1);right=(std::max)(right,xy.first+1);top=(std::min)(top,xy.second-1);bottom=(std::max)(bottom,xy.second+1);}
        const auto fits=[&](int slot,int ax,int ay) {
            for(const auto& f:shapes[slot].frames) {
                const int x=ax+f.x,y=ay+f.y;const auto*c=GetCellAt(x,y);
                if(!c || (vacate && vacate->count({x,y})) || c->SlopeIndex || c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding)
                    || cliffObjects.count({x,y}) || (!allowed.count({x,y}) && !plain(c))
                    || x<left || x>right || y<top || y>bottom || std::abs(base+f.z-c->Level)>4)return false;

            }
            return true;
        };
        const int allowance=(std::min)(totalBudget,vacate?256:192);
        int budget=allowance;
        const bool joined=MapGenConnections::FindDryCliffPath(start,goal,slots,depthLimit,budget,
            [&](int slot){return shapes[slot].link;},
            [&](int slot)->const std::vector<Frame>&{return shapes[slot].frames;}, fits,
            [&](const std::vector<MapGenConnections::DryCliffStep>& steps) {
                std::vector<Piece> path;
                for(const auto& step:steps)path.push_back({step.x,step.y,step.slot,base});
                return replaceCliff(ids,path,true);
            });
        totalBudget-=allowance-budget;
        return joined;
    };
    const auto clearApron=[&](MicroCliffEnd start,int base,int excluded,int& budget) {
        for(int margin:{1,2}) {
        std::set<std::pair<int,int>> apron;
        for(int yy=-margin;yy<=margin;++yy)for(int xx=-margin;xx<=margin;++xx)apron.emplace(start.x+xx,start.y+yy);
        std::vector<int> blockers;
        for(size_t id=0;id<pieces.size();++id)if(static_cast<int>(id)!=excluded && pieces[id].base==base
            && !capConnection(pieces[id],0) && !capConnection(pieces[id],1)
            && next(static_cast<int>(id),0).first>=0 && next(static_cast<int>(id),1).first>=0) {
            bool blocks=false;for(const auto& f:shapes[pieces[id].slot].frames)if(apron.count({pieces[id].x+f.x,pieces[id].y+f.y})){blocks=true;break;}
            if(blocks)blockers.push_back(static_cast<int>(id));
        }
        for(int phase=0;phase<2;++phase)for(int blocker:blockers)for(int left=0;left<=4;++left)for(int right=0;right<=4;++right) {
            if(budget<=0)return false;
            std::vector<int> ids{blocker};bool valid=true;
            for(int direction=0;direction<2;++direction) {
                auto at=next(blocker,direction);
                for(int k=0;k<(direction?right:left);++k) {
                    if(at.first<0 || at.first==excluded || std::find(ids.begin(),ids.end(),at.first)!=ids.end()){valid=false;break;}
                    ids.push_back(at.first);at=next(at.first,at.second^1);
                }
            }
            if(!valid)continue;
            std::vector<Piece> old;for(int id:ids)old.push_back(pieces[id]);const auto ends=exterior(old);if(ends.size()!=2)continue;
            const auto from=*ends.begin(),to=*ends.rbegin();
            MicroCliffEnd begin{std::get<0>(from),std::get<1>(from),std::get<2>(from),std::get<3>(from)};
            MicroCliffEnd goal{std::get<0>(to),std::get<1>(to),std::get<2>(to),std::get<3>(to)};
            goal.x+=dx[goal.dir];goal.y+=dy[goal.dir];goal.dir^=2;
            if(joinCliffPath(begin,goal,base,ids,phase?12:5,budget,&apron))return true;
        }
        }
        return false;
    };
    // Reconnect the complete neighbours of overlapping legacy shore pieces.
    // Repair these before cosmetic passes or general open-port searches can
    // spend the shared budget. Only surviving fragment cells are removed;
    // the local path may include two complete neighbours at either end.
    if(shore && !fragments.empty()) {
        std::vector<uint8_t> grouped(fragments.size(),0);
        for(size_t root=0;root<fragments.size();++root) {
            if(grouped[root])continue;
            std::vector<int> group{static_cast<int>(root)};grouped[root]=1;
            for(size_t j=0;j<group.size();++j)for(size_t k=0;k<fragments.size();++k) {
                if(grouped[k] || fragments[k].base!=fragments[root].base)continue;
                const auto&p=fragments[group[j]];const auto&q=fragments[k];
                if(p.x<q.x+shapes[q.slot].w && q.x<p.x+shapes[p.slot].w
                    && p.y<q.y+shapes[q.slot].h && q.y<p.y+shapes[p.slot].h){grouped[k]=1;group.push_back(static_cast<int>(k));}
            }
            std::set<std::pair<int,int>> loose;
            int left=size_.workSide,top=size_.workSide,right=0,bottom=0;
            for(int id:group) {
                const auto&p=fragments[id];
                for(const auto&f:shapes[p.slot].frames) {
                    const int x=p.x+f.x,y=p.y+f.y;const auto*c=GetCellAt(x,y);
                    if(c && c->IsoTileTypeIndex==first+p.slot-1 && c->Height==f.sub) {
                        loose.emplace(x,y);left=(std::min)(left,x);right=(std::max)(right,x);top=(std::min)(top,y);bottom=(std::max)(bottom,y);
                    }
                }
            }
            std::vector<std::pair<int,int>> ends;
            for(size_t i=0;i<pieces.size();++i)for(int e=0;e<2;++e) {
                if(pieces[i].base!=fragments[root].base || next(static_cast<int>(i),e).first>=0)continue;
                const auto&p=pieces[i];const auto&port=shapes[p.slot].link.ends[e];int distance=10000;
                for(const auto&xy:loose)distance=(std::min)(distance,std::abs(xy.first-p.x-port.x)+std::abs(xy.second-p.y-port.y));
                if(distance<=2)ends.emplace_back(static_cast<int>(i),e);
            }
            if(ends.size()!=2)continue;
            for(int takeA=0;takeA<=2;++takeA)for(int takeB=0;takeB<=2;++takeB) {
                std::vector<int> ids;bool available=true;
                const auto expand=[&](std::pair<int,int> end,int steps) {
                    for(int j=0;j<steps;++j) {
                        if(end.first<0 || std::find(ids.begin(),ids.end(),end.first)!=ids.end()){available=false;break;}
                        ids.push_back(end.first);end=next(end.first,end.second^1);
                    }
                    if(end.first<0)available=false;return end;
                };
                const auto one=expand(ends[0],takeA),two=expand(ends[1],takeB);if(!available)continue;
                const auto incoming=[&](std::pair<int,int> at) {
                    const auto&p=pieces[at.first];auto e=shapes[p.slot].link.ends[at.second];
                    e.x+=p.x+dx[e.dir];e.y+=p.y+dy[e.dir];e.dir^=2;return e;
                };
                const auto start=incoming(one),goal=incoming(two);
                std::set<std::pair<int,int>> allowed=loose;
                for(int id:ids)for(const auto&f:shapes[pieces[id].slot].frames)allowed.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
                std::vector<int> palette;std::set<std::vector<int>> geometries;
                for(int slot=1;slot<=40;++slot) {
                    const auto& shape=shapes[slot];if(shape.frames.empty())continue;
                    std::vector<int> key;
                    for(const auto& e:shape.link.ends){key.push_back(e.x);key.push_back(e.y);key.push_back(e.dir);key.push_back(e.side);}
                    for(const auto& f:shape.frames){key.push_back(f.x);key.push_back(f.y);key.push_back(TileCellAttrAt(first+slot-1,f.sub)->terrainType);}
                    if(geometries.insert(key).second)palette.push_back(slot);
                }
                const auto fits=[&](int slot,int ax,int ay) {
                    for(const auto& f:shapes[slot].frames) {
                        const int x=ax+f.x,y=ay+f.y;const auto*c=GetCellAt(x,y);
                        if(x<left-4 || x>right+4 || y<top-4 || y>bottom+4 || !c || c->Level!=fragments[root].base
                            || c->SlopeIndex || IsRampArtCell(c) || IsCliffFamilyTile(c) || c->OverlayTypeIndex>=0
                            || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count({x,y})
                            || (!allowed.count({x,y}) && !IsWaterTile(c) && !plain(c))
                            || c->IsoTileTypeIndex==waterTileIndex_+6 || c->IsoTileTypeIndex==waterTileIndex_+7 || c->IsoTileTypeIndex==waterTileIndex_+13)return false;
                    }
                    return true;
                };
                using PortKey=std::tuple<int,int,int,int>;
                const auto key=[](MicroCliffEnd e){return PortKey{e.x,e.y,e.dir,e.side};};
                const auto advance=[&](int slot,int incoming,int ax,int ay) {
                    auto e=shapes[slot].link.ends[incoming^1];e.x+=ax+dx[e.dir];e.y+=ay+dy[e.dir];e.dir^=2;return e;
                };
                auto finish=goal;finish.x+=dx[finish.dir];finish.y+=dy[finish.dir];finish.dir^=2;
                std::map<PortKey,int> distance;std::vector<MicroCliffEnd> queue{finish};distance[key(finish)]=0;
                int reverseBudget=4096;
                for(size_t q=0;q<queue.size() && --reverseBudget>=0;++q) {
                    const auto at=queue[q];const int cost=distance.at(key(at));if(cost==10)continue;
                    for(int slot:palette)for(int in=0;in<2;++in) {
                        const auto& out=shapes[slot].link.ends[in^1];
                        if(out.dir!=(at.dir^2) || out.side!=at.side)continue;
                        const int ax=at.x+dx[at.dir]-out.x,ay=at.y+dy[at.dir]-out.y;
                        if(!fits(slot,ax,ay))continue;
                        auto before=shapes[slot].link.ends[in];before.x+=ax;before.y+=ay;
                        if(distance.emplace(key(before),cost+1).second)queue.push_back(before);
                    }
                }
                const auto reachable=distance.find(key(start));
                if(reachable==distance.end())continue;
                std::vector<Piece> path;std::set<std::pair<int,int>> occupied;std::set<PortKey> visited;int budget=2400;bool repaired=false;
                const auto solve=[&](const auto& self,MicroCliffEnd port,int depth,int limit)->void {
                    if(repaired || --repairState.search<0 || --budget<0)return;
                    if(key(port)==key(finish)){repaired=replaceShore(ids,path,loose);return;}
                    const auto remaining=distance.find(key(port));
                    if(remaining==distance.end() || depth+remaining->second>limit || !visited.insert(key(port)).second)return;
                    struct Choice {int score,slot,in,x,y;};std::vector<Choice> choices;
                    for(int slot:palette)for(int in=0;in<2;++in) {
                        const auto& e=shapes[slot].link.ends[in];if(e.dir!=port.dir || e.side!=port.side)continue;
                        const int ax=port.x-e.x,ay=port.y-e.y;if(!fits(slot,ax,ay))continue;
                        bool collision=false;for(const auto& f:shapes[slot].frames)if(occupied.count({ax+f.x,ay+f.y})){collision=true;break;}
                        if(collision)continue;
                        const auto next=advance(slot,in,ax,ay);const auto cost=distance.find(key(next));
                        if(cost==distance.end() || depth+1+cost->second>limit)continue;
                        choices.push_back({cost->second*10+(!path.empty() && path.back().slot==slot?3:0),slot,in,ax,ay});
                    }
                    std::stable_sort(choices.begin(),choices.end(),[](const Choice&a,const Choice&b){return a.score<b.score;});
                    for(const auto& c:choices) {
                        Piece p{c.x,c.y,c.slot,fragments[root].base};path.push_back(p);
                        for(const auto& f:shapes[p.slot].frames)occupied.emplace(p.x+f.x,p.y+f.y);
                        self(self,advance(p.slot,c.in,p.x,p.y),depth+1,limit);
                        for(const auto& f:shapes[p.slot].frames)occupied.erase({p.x+f.x,p.y+f.y});path.pop_back();
                        if(repaired)break;
                    }
                    visited.erase(key(port));
                };
                for(int limit=reachable->second;limit<=10 && !repaired && budget>0;++limit)solve(solve,start,0,limit);
                if(repaired){DiagLog("SHORE-SEAM repaired=(%d,%d) fragments=%zu",left,top,group.size());RefineConnectedTiles(true,placeLandmarks);return;}
            }
        }
    }
    if(!repairState.artPrepared) {
        // Compact equivalent connected geometry before searching terminals.
        // This frees real footprint space without spending structural retries.
        repairState.artPhase=true;const auto before=fingerprint();
        refineArt();
        if(repairState.artPrepared)return;
        if(fingerprint()!=before){repairState.artChanged=true;RefineConnectedTiles(shore,placeLandmarks);return;}
        repairState.artPrepared=true;repairState.artPhase=false;
    }
    // Structural searches start at a defect in the native audit. The dry
    // piece graph alone can't see closed joins to wet cliffs or shared backs.
    std::set<std::tuple<int,int,int>> brokenCliffPorts;
    if (!shore && !repairState.artPhase) {
        using namespace MapGenConnections;
        const auto audit = repairState.sceneValid && repairState.sceneHash == expectedStateHash
            ? Check(patchBase) : Check(CaptureTerrainConnections());
        for (const auto& issue : audit.issues)
            if (issue.hard && issue.code == "cliff_port")
                brokenCliffPorts.emplace(issue.x, issue.y, issue.expected);
    }
    const auto brokenEnd = [&](const Piece& piece, int end) {
        const auto& port = shapes[piece.slot].link.ends[end];
        return brokenCliffPorts.count({piece.x + port.x, piece.y + port.y, piece.base}) != 0;
    };
    // Structural joins and cosmetic variation have separate bounded passes.
    // A map with many repairs must still receive its appearance pass.
    if(!repairState.artPhase) {
    // A complete cliff image may still expose the wrong port beside a fall.
    // Close those joins by the same front/back graph as the connected drawer.
    if(!shore) {
        const auto fall=[&](const MapCell*c) {
            if(!c)return false;
            for(int f=0;f<4;++f)if(c->IsoTileTypeIndex>=waterFamily4Base_[f] && c->IsoTileTypeIndex<waterFamily4Base_[f]+4)return true;
            return false;
        };
        std::vector<uint8_t> upperSeen(pieces.size(),0);
        const auto upper=[&](int id){for(const auto&f:shapes[pieces[id].slot].frames)if(f.z!=4)return false;return true;};
        for(size_t root=0;root<pieces.size();++root) {
            if(upperSeen[root] || !holds(pieces[root]) || !upper(static_cast<int>(root)))continue;
            std::vector<int> group{static_cast<int>(root)};upperSeen[root]=1;
            std::set<std::pair<int,int>> owned;bool terminal=false;
            for(size_t j=0;j<group.size();++j) {
                const auto&p=pieces[group[j]];
                for(const auto&f:shapes[p.slot].frames)owned.emplace(p.x+f.x,p.y+f.y);
                for(int e=0;e<2;++e) {
                    terminal|=capConnection(p,e);const auto n=next(group[j],e);
                    if(n.first>=0 && !upperSeen[n.first] && holds(pieces[n.first]) && upper(n.first)) {upperSeen[n.first]=1;group.push_back(n.first);}
                }
            }
            bool onlyFillers=true;
            for(int id:group) {
                const int slot=pieces[id].slot;
                if(slot!=29 && slot!=30 && slot!=33 && slot!=34 && slot!=39 && slot!=40)onlyFillers=false;
            }
            // Retain back walls that separate real height bands. A detached
            // strip on a single plane can instead be an invalid ramp cap.
            bool separatesHeights=false;
            for(const auto& xy:owned)for(int d=0;d<4;++d) {
                const std::pair<int,int> at{xy.first+dx[d],xy.second+dy[d]};if(owned.count(at))continue;
                const auto* c=GetCellAt(xy.first,xy.second);const auto* n=GetCellAt(at.first,at.second);
                if(n && std::abs(c->Level-n->Level)>=4)separatesHeights=true;
            }
            if(terminal || (!onlyFillers && separatesHeights))continue;
            bool external=false;
            for(int id:group)for(int e=0;e<2;++e) {
                const auto n=next(id,e);if(n.first>=0 && std::find(group.begin(),group.end(),n.first)==group.end())external=true;
            }
            bool blocksTerminal=false;
            if(!external)for(const auto& cap:terminalCaps) {
                const auto& e=cap.end;
                if(!ports.count({e.x+dx[e.dir],e.y+dy[e.dir],e.dir^2,e.side,cap.base})
                    && owned.count({e.x+dx[e.dir],e.y+dy[e.dir]}))blocksTerminal=true;
            }
            bool dangling=false,locked=false;
            for(int id:group)for(int e=0;e<2;++e)if(next(id,e).first<0) {
                const auto&p=pieces[id];const auto&port=shapes[p.slot].link.ends[e];
                if(GetCellAt(p.x+port.x+dx[port.dir],p.y+port.y+dy[port.dir]))dangling=true;
            }
            for(const auto&xy:owned){const auto*c=GetCellAt(xy.first,xy.second);locked|=c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(xy);}
            if(locked)continue;
            if(blocksTerminal || (!external && dangling)) {
                if(retireCliffCells(owned,0)){RefineConnectedTiles(false,placeLandmarks);return;}
            }
            bool isolated=true;std::set<int> planes;
            for(const auto&xy:owned)for(int d=0;d<4;++d) {
                const std::pair<int,int> at{xy.first+dx[d],xy.second+dy[d]};if(owned.count(at))continue;
                const auto*c=GetCellAt(at.first,at.second);const auto*a=c?TileCellAttrAt(c->IsoTileTypeIndex,c->Height):nullptr;
                if(!c || IsCliffFamilyTile(c) || c->SlopeIndex || (IsRampArtCell(c) && (!a || a->rampType)) || IsShoreTile(c) || IsWaterTile(c)
                    || c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(at)){isolated=false;break;}
                planes.insert(c->Level);
            }
            if(!isolated || planes.size()!=1)continue;
            if(retireCliffCells(owned,0,*planes.begin())){RefineConnectedTiles(false,placeLandmarks);return;}
        }
        const auto loops=unsupportedLoops(pieces);
        for(const auto& group:loops) {
            std::set<std::pair<int,int>> owned;
            for(int id:group)for(const auto& f:shapes[pieces[id].slot].frames)owned.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
            if(retireCliffCells(owned,greenTileIndex_,pieces[group.front()].base+4)){RefineConnectedTiles(false);return;}
        }
        for(const auto&cap:terminalCaps) {
            const auto&e=cap.end;
            if(!brokenCliffPorts.count({e.x,e.y,cap.base})
                || ports.count({e.x+dx[e.dir],e.y+dy[e.dir],e.dir^2,e.side,cap.base}))continue;
            uint64_t localHash=14695981039346656037ULL;
            for(int yy=-7;yy<=7;++yy)for(int xx=-7;xx<=7;++xx)if(const auto*c=GetCellAt(e.x+xx,e.y+yy)) {
                localHash^=static_cast<uint64_t>(c->IsoTileTypeIndex+4096*c->Height+65536*c->Level);localHash*=1099511628211ULL;
            }
            auto quota=repairState.terminalBudgets.emplace(std::make_tuple(e.x,e.y,cap.base,localHash),1200);
            auto clearance=repairState.terminalBudgets.emplace(std::make_tuple(e.x,e.y,cap.base,localHash^0xD8C19F734A62B5E0ULL),1200);
            int& terminalBudget=quota.first->second;int& clearanceBudget=clearance.first->second;if(terminalBudget<=0 && clearanceBudget<=0)continue;
            MicroCliffEnd start=e;start.x+=dx[e.dir];start.y+=dy[e.dir];start.dir^=2;
            // A valid neighbouring chain can occupy the wrong terminal's
            // landing. Move that chain with identical exterior ports first;
            // its own joins remain closed while the ramp gains clear space.

            std::vector<std::pair<int,int>> targets;
            for(size_t id=0;id<pieces.size();++id)for(int end=0;end<2;++end) {
                if(pieces[id].base!=cap.base || next(static_cast<int>(id),end).first>=0
                    || capConnection(pieces[id],end) || !brokenEnd(pieces[id],end))continue;
                const auto&t=shapes[pieces[id].slot].link.ends[end];
                if(std::abs(pieces[id].x+t.x-start.x)+std::abs(pieces[id].y+t.y-start.y)<=12)targets.emplace_back(static_cast<int>(id),end);
            }
            std::stable_sort(targets.begin(),targets.end(),[&](auto a,auto b) {
                const auto distance=[&](auto at){const auto&p=pieces[at.first];const auto&t=shapes[p.slot].link.ends[at.second];return std::abs(p.x+t.x-start.x)+std::abs(p.y+t.y-start.y)+(t.side!=start.side?3:0)+(t.dir!=start.dir?2:0);};return distance(a)<distance(b);
            });
            if(!targets.empty()) {
                const auto distance=[&](std::pair<int,int> at){const auto&p=pieces[at.first];const auto&t=shapes[p.slot].link.ends[at.second];return std::abs(p.x+t.x-start.x)+std::abs(p.y+t.y-start.y);};
                int nearest=1000;for(const auto& at:targets)nearest=(std::min)(nearest,distance(at));
                targets.erase(std::remove_if(targets.begin(),targets.end(),[&](auto at){return distance(at)>nearest+2;}),targets.end());
            }
            for(int searchPhase=0;searchPhase<2;++searchPhase)for(auto target:targets)for(int take=0;take<=6;++take) {
                std::vector<int> ids;auto at=target;bool available=true;MicroCliffEnd goal{-1,-1,-1,0};
                for(int k=0;k<take;++k) {
                    if(at.first<0){available=false;break;}
                    const auto& p=pieces[at.first];ids.push_back(at.first);
                    if(capConnection(p,at.second^1)) {
                        if(k+1!=take){available=false;break;}
                        const auto& port=shapes[p.slot].link.ends[at.second^1];
                        for(const auto& terminal:terminalCaps)if(terminal.base==p.base && terminal.end.x==p.x+port.x+dx[port.dir] && terminal.end.y==p.y+port.y+dy[port.dir]
                            && terminal.end.dir==(port.dir^2) && terminal.end.side==port.side)goal=terminal.end;
                        break;
                    }
                    at=next(at.first,at.second^1);
                }
                if(!available)continue;
                if(goal.dir<0) {
                    if(at.first<0)continue;
                    goal=shapes[pieces[at.first].slot].link.ends[at.second];goal.x+=pieces[at.first].x;goal.y+=pieces[at.first].y;
                }
                const bool joined=joinCliffPath(start,goal,cap.base,ids,searchPhase==0?4:10,terminalBudget);
                if(joined){RefineConnectedTiles(false);return;}
            }
            // A direct replacement often needs only one correct corner.
            // Moving a neighbouring wall is a separate fallback and must not
            // consume the quota needed to try those simpler connections.
            if(clearApron(start,cap.base,-1,clearanceBudget)){RefineConnectedTiles(false,placeLandmarks);return;}
        }
        std::vector<std::pair<int,int>> open;
        for(size_t id=0;id<pieces.size();++id)for(int e=0;e<2;++e) {
            if(next(static_cast<int>(id),e).first>=0)continue;
            const auto&p=pieces[id];const auto&port=shapes[p.slot].link.ends[e];
            const int px=p.x+port.x,py=p.y+port.y;
            if(capConnection(p,e) || !brokenEnd(p,e))continue;
            const auto* terminal=GetCellAt(px+dx[port.dir],py+dy[port.dir]);
            if(!terminal)continue;
            if(IsRampArtCell(terminal) && !IsBigRampPiece(terminal)
                && HasRampTopSeam(px,py,p.base+4,dx[port.dir],dy[port.dir]))continue;
            open.emplace_back(static_cast<int>(id),e);
        }
        // A remote unrepairable ramp end must not starve nearby waterfall
        // joins. Terminal and ordinary searches have separate finite budgets.
        const auto fallDistance=[&](const std::pair<int,int>& at) {
            const auto&p=pieces[at.first];const auto&e=shapes[p.slot].link.ends[at.second];int distance=1000000;
            for(const auto&cap:terminalCaps)distance=(std::min)(distance,std::abs(p.x+e.x-cap.end.x)+std::abs(p.y+e.y-cap.end.y));
            return distance;
        };
        std::stable_sort(open.begin(),open.end(),[&](const auto&a,const auto&b){return fallDistance(a)<fallDistance(b);});
        for(size_t a=0;a<open.size();++a)for(size_t b=a+1;b<open.size();++b)if(open[a].first==open[b].first) {
            const auto&p=pieces[open[a].first];bool uniform=true;int level=-1;
            std::set<std::pair<int,int>> owned;for(const auto&f:shapes[p.slot].frames)owned.emplace(p.x+f.x,p.y+f.y);
            std::set<int> planes;bool clear=true;
            for(const auto&xy:owned)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                const std::pair<int,int> at{xy.first+xx,xy.second+yy};if(owned.count(at))continue;
                const auto*c=GetCellAt(at.first,at.second);
                if(!c || c->SlopeIndex || IsWaterTile(c) || IsShoreTile(c) || c->OverlayTypeIndex>=0
                    || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(at)){clear=false;continue;}
                planes.insert(c->Level);
            }
            bool locked=false;
            for(const auto&xy:owned){const auto*c=GetCellAt(xy.first,xy.second);if(c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(xy))locked=true;}
            if(locked)continue;
            if(clear && planes.size()==1) {
                if(retireCliffCells(owned,0,*planes.begin())){RefineConnectedTiles(false,placeLandmarks);return;}
            }
            for(const auto&f:shapes[p.slot].frames) {
                const int cx=p.x+f.x,cy=p.y+f.y;int expected=-1,best=10000;
                for(int yy=-10;yy<=10;++yy)for(int xx=-10;xx<=10;++xx) {
                    const auto*c=GetCellAt(cx+xx,cy+yy);if(!fall(c) || std::abs(xx)+std::abs(yy)>=best)continue;
                    int family=-1;for(int k=0;k<4;++k)if(c->IsoTileTypeIndex>=waterFamily4Base_[k] && c->IsoTileTypeIndex<waterFamily4Base_[k]+4)family=k;
                    const auto*attr=TileCellAttrAt(c->IsoTileTypeIndex,0);const auto*frame=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                    const int ax=CellX(c)-c->Height%attr->cellsInX,ay=CellY(c)-c->Height/attr->cellsInX;
                    const int low=c->Level-frame->heightOffset,normal=family>=2?cy-ay:cx-ax;
                    expected=low+((family==0 || family==2)?(normal<2?4:0):(normal>=0?4:0));best=std::abs(xx)+std::abs(yy);
                }
                if(expected<0 || (level>=0 && expected!=level))uniform=false;level=expected;
            }
            if(!uniform)continue;
            if(retireCliffCells(owned,greenTileIndex_,level)){RefineConnectedTiles(false);return;}
        }
        std::vector<std::tuple<int,size_t,size_t>> pairs;
        for(size_t a=0;a<open.size();++a)for(size_t b=a+1;b<open.size();++b) {
            const auto& p=pieces[open[a].first];const auto& q=pieces[open[b].first];
            const auto& e=shapes[p.slot].link.ends[open[a].second];const auto& f=shapes[q.slot].link.ends[open[b].second];
            pairs.emplace_back(std::abs(p.x+e.x-q.x-f.x)+std::abs(p.y+e.y-q.y-f.y),a,b);
        }
        std::stable_sort(pairs.begin(),pairs.end());
        for(const auto& pair:pairs) {
            const auto one=open[std::get<1>(pair)],two=open[std::get<2>(pair)];if(pieces[one.first].base!=pieces[two.first].base)continue;
            const auto&p=pieces[one.first];const auto&q=pieces[two.first];
            const auto&pa=shapes[p.slot].link.ends[one.second];const auto&pb=shapes[q.slot].link.ends[two.second];
            const int gap=std::abs(p.x+pa.x-q.x-pb.x)+std::abs(p.y+pa.y-q.y-pb.y);
            bool nearFall=false;for(const auto&cap:waterfallCaps)if(std::abs(cap.end.x-p.x)+std::abs(cap.end.y-p.y)<=8)nearFall=true;
            if(gap>(nearFall?14:6))continue;
            for(int phase=0;phase<2;++phase)for(int takeA=0;takeA<=6;++takeA)for(int takeB=0;takeB<=6;++takeB) {
                std::vector<int> ids;bool valid=true;
                // A short dangling chain may end directly at a ramp. Its
                // terminal is a fixed external port, not a failed traversal.
                const auto expand=[&](std::pair<int,int> end,int steps) {
                    MicroCliffEnd external{-1,-1,-1,0};
                    for(int k=0;k<steps;++k) {
                        if(end.first<0 || std::find(ids.begin(),ids.end(),end.first)!=ids.end()){valid=false;return external;}
                        const auto& piece=pieces[end.first];ids.push_back(end.first);
                        const auto& port=shapes[piece.slot].link.ends[end.second^1];
                        if(capConnection(piece,end.second^1)) {
                            if(k+1!=steps){valid=false;return external;}
                            for(const auto&cap:terminalCaps)if(cap.base==piece.base && cap.end.x==piece.x+port.x+dx[port.dir]
                                && cap.end.y==piece.y+port.y+dy[port.dir] && cap.end.dir==(port.dir^2) && cap.end.side==port.side)return cap.end;
                        }
                        end=next(end.first,end.second^1);
                    }
                    if(end.first<0){valid=false;return external;}
                    external=shapes[pieces[end.first].slot].link.ends[end.second];external.x+=pieces[end.first].x;external.y+=pieces[end.first].y;return external;
                };
                auto start=expand(one,takeA);const auto goal=expand(two,takeB);if(!valid)continue;
                start.x+=dx[start.dir];start.y+=dy[start.dir];start.dir^=2;
                const bool joined=joinCliffPath(start,goal,p.base,ids,phase?12:4,repairState.joinSearch);
                if(joined){RefineConnectedTiles(false);return;}
            }
        }
    }

    if(!shore && repairState.clearanceSearch>0) {
        // Ordinary broken frontiers can be boxed in by another valid wall
        // just like a ramp. Move that neighbouring chain with fixed external
        // ports before retrying the missing contour connection.
        for(size_t id=0;id<pieces.size();++id)for(int end=0;end<2;++end) {
            if(next(static_cast<int>(id),end).first>=0 || capConnection(pieces[id],end)
                || !brokenEnd(pieces[id],end))continue;
            const auto& p=pieces[id];auto start=shapes[p.slot].link.ends[end];start.x+=p.x+dx[start.dir];start.y+=p.y+dy[start.dir];start.dir^=2;
            if(!GetCellAt(start.x,start.y))continue;
            bool nearby=false;
            for(size_t other=0;other<pieces.size() && !nearby;++other)if(other!=id && pieces[other].base==p.base)for(int e=0;e<2;++e) {
                if(next(static_cast<int>(other),e).first>=0 || capConnection(pieces[other],e)
                    || !brokenEnd(pieces[other],e))continue;
                const auto& port=shapes[pieces[other].slot].link.ends[e];nearby|=std::abs(pieces[other].x+port.x-start.x)+std::abs(pieces[other].y+port.y-start.y)<=10;
            }
            if(!nearby)continue;
            int budget=(std::min)(1200,repairState.clearanceSearch);const int before=budget;
            const bool moved=clearApron(start,p.base,static_cast<int>(id),budget);repairState.clearanceSearch-=before-budget;
            if(moved){RefineConnectedTiles(false,placeLandmarks);return;}
        }
    }
    if(shore) {
        std::vector<std::pair<int,int>> open;
        for(size_t id=0;id<pieces.size();++id)for(int e=0;e<2;++e) {
            if(next(static_cast<int>(id),e).first>=0)continue;
            const auto&p=pieces[id];const auto&port=shapes[p.slot].link.ends[e];
            const auto*n=GetCellAt(p.x+port.x+dx[port.dir],p.y+port.y+dy[port.dir]);if(!n)continue;
            if(!capConnection(p,e))open.emplace_back(static_cast<int>(id),e);
        }
        for(size_t one=0;one<open.size();++one)for(size_t two=one+1;two<open.size();++two) {
            if(pieces[open[one].first].base!=pieces[open[two].first].base)continue;
            const auto&p=pieces[open[one].first];const auto&q=pieces[open[two].first];if(std::abs(p.x-q.x)+std::abs(p.y-q.y)>8)continue;
            for(int left=0;left<=3;++left)for(int right=0;right<=3;++right) {
                std::vector<int> ids;bool valid=true;
                const auto expand=[&](std::pair<int,int> at,int steps) {
                    for(int k=0;k<steps;++k) {
                        if(at.first<0 || std::find(ids.begin(),ids.end(),at.first)!=ids.end()){valid=false;break;}
                        ids.push_back(at.first);at=next(at.first,at.second^1);
                    }
                    if(at.first<0)valid=false;return at;
                };
                const auto a=expand(open[one],left),b=expand(open[two],right);if(!valid)continue;
                const auto entering=[&](std::pair<int,int> at){auto e=shapes[pieces[at.first].slot].link.ends[at.second];e.x+=pieces[at.first].x+dx[e.dir];e.y+=pieces[at.first].y+dy[e.dir];e.dir^=2;return e;};
                const auto start=entering(a);auto goal=entering(b);goal.x+=dx[goal.dir];goal.y+=dy[goal.dir];goal.dir^=2;
                std::set<std::pair<int,int>> allowed,occupied;
                for(int id:ids)for(const auto&f:shapes[pieces[id].slot].frames)allowed.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
                std::vector<Piece> path;int budget=1800;bool repaired=false;
                const auto solve=[&](const auto&self,MicroCliffEnd port,int depth)->void {
                    if(repaired || (--repairState.search<0 || --budget<0) || depth>9)return;
                    if(port.x==goal.x && port.y==goal.y && port.dir==goal.dir && port.side==goal.side){repaired=replaceShore(ids,path,{},ShoreEdit::JoinPorts);return;}
                    struct Choice{int score,slot,in,x,y;};std::vector<Choice> choices;
                    for(int slot=1;slot<=40;++slot)for(int in=0;in<2;++in) {
                        if(shapes[slot].frames.empty())continue;const auto&e=shapes[slot].link.ends[in];if(e.dir!=port.dir || e.side!=port.side)continue;
                        const int ax=port.x-e.x,ay=port.y-e.y;bool fits=true;
                        for(const auto&f:shapes[slot].frames) {
                            const int x=ax+f.x,y=ay+f.y;const auto*c=GetCellAt(x,y);
                            if(!c || c->Level!=p.base || c->SlopeIndex || IsRampArtCell(c) || IsCliffFamilyTile(c) || occupied.count({x,y})
                                || c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count({x,y})
                                || (!allowed.count({x,y}) && !IsWaterTile(c) && !plain(c)) || std::abs(x-start.x)>10 || std::abs(y-start.y)>10
                                || c->IsoTileTypeIndex==waterTileIndex_+6 || c->IsoTileTypeIndex==waterTileIndex_+7 || c->IsoTileTypeIndex==waterTileIndex_+13){fits=false;break;}
                        }
                        if(!fits)continue;const auto&o=shapes[slot].link.ends[in^1];
                        choices.push_back({10*(std::abs(ax+o.x+dx[o.dir]-goal.x)+std::abs(ay+o.y+dy[o.dir]-goal.y))+(o.side!=goal.side?5:0),slot,in,ax,ay});
                    }
                    std::stable_sort(choices.begin(),choices.end(),[](const Choice&a,const Choice&b){return a.score<b.score;});
                    for(const auto&c:choices) {
                        Piece p{c.x,c.y,c.slot,pieces[open[one].first].base};path.push_back(p);for(const auto&f:shapes[p.slot].frames)occupied.emplace(p.x+f.x,p.y+f.y);
                        auto out=shapes[p.slot].link.ends[c.in^1];out.x+=p.x+dx[out.dir];out.y+=p.y+dy[out.dir];out.dir^=2;self(self,out,depth+1);
                        if(repaired)return;for(const auto&f:shapes[p.slot].frames)occupied.erase({p.x+f.x,p.y+f.y});path.pop_back();
                    }
                };
                solve(solve,start,0);if(repaired){RefineConnectedTiles(true,placeLandmarks);return;}
            }
        }
    }

    if(!shore) {
        const auto crowded=[&](const Piece&p,const std::set<std::pair<int,int>>&removed) {
            const bool sparse=p.slot==27 || p.slot==28 || p.slot==31 || p.slot==32;
            const bool cap=capConnection(p,0) || capConnection(p,1);
            int frontLowerDirections=0;
            for(const auto& port:shapes[p.slot].link.ends)
                if(port.side==1)frontLowerDirections|=1<<(port.dir%2?2:1);
            for(const auto&f:shapes[p.slot].frames)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                const int x=p.x+f.x+xx,y=p.y+f.y+yy;const auto*n=GetCellAt(x,y);
                if(IsShoreTile(n)) {
                    if(!cap && n->Level==p.base+f.z)return true;
                    const auto* frame=TileCellAttrAt(n->IsoTileTypeIndex,n->Height);
                    const bool frontLower=((xx==1 && yy==0 && (frontLowerDirections&2))
                        || (xx==0 && yy==1 && (frontLowerDirections&4))) && n->Level==p.base;
                    if(std::abs(xx)+std::abs(yy)==1 && frame && frame->hasFrame && frame->terrainType==14
                        && (n->Level==p.base+f.z || frontLower))return true;
                }
                if(sparse && !removed.count({x,y}) && IsCliffFamilyTile(n)
                    && CliffSubCellZ(n->IsoTileTypeIndex-first+1,n->Height)==0 && n->Level==p.base)return true;
            }
            return false;
        };
        for(size_t root=0;root<pieces.size();++root) {
            if(!holds(pieces[root]) || !crowded(pieces[root],{}))continue;
            for(int back=0;back<=3;++back)for(int ahead=0;ahead<=3;++ahead) {
                std::vector<int> ids{static_cast<int>(root)};bool valid=true;
                const auto expand=[&](int end,int steps) {
                    auto at=std::pair<int,int>{static_cast<int>(root),end};
                    for(int k=0;k<steps;++k) {
                        at=next(at.first,at.second);
                        if(at.first<0 || std::find(ids.begin(),ids.end(),at.first)!=ids.end()){valid=false;break;}
                        ids.push_back(at.first);at.second^=1;
                    }
                    return at;
                };
                const auto left=expand(0,back),right=expand(1,ahead);if(!valid)continue;
                const auto endpoint=[&](std::pair<int,int> at) {
                    auto e=shapes[pieces[at.first].slot].link.ends[at.second];e.x+=pieces[at.first].x;e.y+=pieces[at.first].y;return e;
                };
                const auto start=endpoint(left),last=endpoint(right);auto goal=last;goal.x+=dx[goal.dir];goal.y+=dy[goal.dir];goal.dir^=2;
                std::set<std::pair<int,int>> allowed,occupied;
                for(int id:ids)for(const auto&f:shapes[pieces[id].slot].frames)allowed.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
                std::vector<Piece> path;bool repaired=false;int budget=2000;
                const auto solve=[&](const auto&self,MicroCliffEnd port,int depth)->void {
                    if(repaired || (--repairState.search<0 || --budget<0) || depth>9)return;
                    if(port.x==goal.x && port.y==goal.y && port.dir==goal.dir && port.side==goal.side) {
                        if(path.empty())return;
                        auto allIds=ids;auto replacement=path;
                        for(auto end:{left,right}) {
                            const auto n=next(end.first,end.second);
                            if(n.first>=0 && std::find(allIds.begin(),allIds.end(),n.first)==allIds.end()) {allIds.push_back(n.first);replacement.push_back(pieces[n.first]);}
                        }
                        repaired=replaceCliff(allIds,replacement);return;
                    }
                    struct Choice {int score,slot,in,x,y;};std::vector<Choice> choices;
                    for(int slot=1;slot<=40;++slot)for(int in=0;in<2;++in) {
                        if(shapes[slot].frames.empty())continue;
                        const auto&e=shapes[slot].link.ends[in];if(e.dir!=port.dir || e.side!=port.side)continue;
                        Piece p{port.x-e.x,port.y-e.y,slot,pieces[root].base};if(crowded(p,allowed))continue;
                        bool fits=true;
                        for(const auto&f:shapes[slot].frames) {
                            const int x=p.x+f.x,y=p.y+f.y;const auto*c=GetCellAt(x,y);
                            if(!c || c->SlopeIndex || c->OverlayTypeIndex>=0 || cliffObjects.count({x,y}) || (c->AltFlags&AltCellFlags_ContainsBuilding)
                                || occupied.count({x,y}) || (!allowed.count({x,y}) && !plain(c))
                                || std::abs(x-start.x)>10 || std::abs(y-start.y)>10
                                || std::abs(p.base+f.z-c->Level)>4 || p.base+f.z>c->Level || (p.base+f.z!=c->Level && !allowed.count({x,y}))){fits=false;break;}
                        }
                        if(!fits)continue;const auto&o=shapes[slot].link.ends[in^1];
                        choices.push_back({10*(std::abs(p.x+o.x+dx[o.dir]-goal.x)+std::abs(p.y+o.y+dy[o.dir]-goal.y))+(o.side!=goal.side?5:0),slot,in,p.x,p.y});
                    }
                    std::stable_sort(choices.begin(),choices.end(),[](const Choice&a,const Choice&b){return a.score<b.score;});
                    for(const auto&c:choices) {
                        Piece p{c.x,c.y,c.slot,pieces[root].base};path.push_back(p);for(const auto&f:shapes[p.slot].frames)occupied.emplace(p.x+f.x,p.y+f.y);
                        auto out=shapes[p.slot].link.ends[c.in^1];out.x+=p.x+dx[out.dir];out.y+=p.y+dy[out.dir];out.dir^=2;
                        self(self,out,depth+1);if(repaired)return;
                        for(const auto&f:shapes[p.slot].frames)occupied.erase({p.x+f.x,p.y+f.y});path.pop_back();
                    }
                };
                solve(solve,start,0);
                if(repaired){RefineConnectedTiles(false,placeLandmarks);return;}
            }
        }
    }
    if(!shore) {
        // Replace short stair combinations by either sparse diagonal back
        // corner. These pairs share ports but own different three-cell masks.
        for(size_t root=0;root<pieces.size();++root)for(int in=0;in<2;++in) {
            std::vector<int> ids;int id=static_cast<int>(root),incoming=in;
            for(int length=0;length<5 && id>=0;++length) {
                const auto&p=pieces[id];
                if(!holds(p) || std::find(ids.begin(),ids.end(),id)!=ids.end()
                    || !(p.slot==26 || p.slot==29 || p.slot==30 || p.slot==33 || (p.slot>=35 && p.slot<=38)))break;
                ids.push_back(id);
                if(ids.size()>=2) {
                    auto start=shapes[pieces[root].slot].link.ends[in];start.x+=pieces[root].x;start.y+=pieces[root].y;
                    for(int family:{27,31})for(int port=0;port<2;++port) {
                        const auto&e=shapes[family].link.ends[port];if(e.dir!=start.dir || e.side!=start.side)continue;
                        const int ax=start.x-e.x,ay=start.y-e.y;
                        const int preferred=family+static_cast<int>(CoordHash(ax,ay,0xBACC0u)&1u);
                        for(int slot:{preferred,family+(preferred==family?1:0)}) {
                            std::vector<int> allIds=ids;std::vector<Piece> replacement{{ax,ay,slot,p.base}};
                            for(auto endpoint:{std::pair<int,int>{static_cast<int>(root),in},std::pair<int,int>{id,incoming^1}}) {
                                const auto n=next(endpoint.first,endpoint.second);
                                if(n.first>=0 && std::find(allIds.begin(),allIds.end(),n.first)==allIds.end()) {allIds.push_back(n.first);replacement.push_back(pieces[n.first]);}
                            }
                            if(replaceCliff(allIds,replacement)){RefineConnectedTiles(false,placeLandmarks);return;}
                        }
                    }
                }
                const auto n=next(id,incoming^1);id=n.first;incoming=n.second;
            }
        }
    }

    }
    repairState.artPhase=true;
    const auto beforeArt=fingerprint();
    refineArt();
    if(fingerprint()!=beforeArt){repairState.artChanged=true;RefineConnectedTiles(shore,placeLandmarks);return;}

}

namespace
{
    struct MicroContour
    {
        struct Piece { int x, y, art, incoming; };
        std::vector<Piece> pieces;
        MicroCells floor, artCells, changes, waterMargin;
        int left = 0, top = 0, right = 0, bottom = 0;
    };
}

struct RandomMapGenerator::DecorativeTerrainSearch
{
    std::map<std::tuple<int, uint32_t, int, bool>, MicroContour> shapes;
    Snapshot terrain;
    Snapshot draft;
    std::set<XY> reachableUpperGround;
    bool reachabilityKnown = false;
    int localAudits = 0;
    int localAccessRejects = 0;
    int landProofs = 0;
    int landRejects = 0;

    ~DecorativeTerrainSearch()
    {
        if (MapGenTiming::Enabled())
            std::printf("DECOR-WORK local_audits=%d local_access_rejects=%d land_proofs=%d land_rejects=%d\n",
                localAudits, localAccessRejects, landProofs, landRejects);
    }
};

bool RandomMapGenerator::GrowConnectedMicro(int x, int y, int kind, uint32_t seed, int minimumLand, bool requireNarrow,
                                             DecorativeTerrainSearch* cache)
{
    const bool island=kind==2,pit=kind==1,waterCliff=kind==3,waterBody=island || waterCliff;
    const bool largeIsland=island && minimumLand>=100;
    const int base=GetCellAt(x,y)->Level,side=size_.workSide,low=pit?base-4:base;
    if(!island && (low<0 || low+4>kMaxTerrainLevel))return false;
    const auto tileFor=[&](int slot){return (island?shorePieces_:waterCliff && slot<=22?waterCliffsIndex_:shoreTileIndex_)+slot-1;};
    struct Cell {int x,y,sub,z;};
    struct Art {int slot,w,h;MicroCliffLink link;std::vector<Cell> cells;int geometry=0,repeatLimit=2;};
    std::vector<Art> arts;
    std::map<std::vector<int>, int> geometries;
    std::vector<uint8_t> cornerStyles;
    // Variants with different sparse footprints remain separate candidates.
    const int cliffSlots[]={1,2,3,5,8,9,12,15,18,19,21,22,23,26,27,28,29,31,32,33,34,35,38,39,40};
    const int shoreSlots[]={1,4,5,6,7,9,12,13,14,15,17,20,21,22,23,25,28,29,30,31,33,35,37,39};
    const auto addArt=[&](int slot) {
        const int tile=tileFor(slot);
        const auto*a=TileCellAttrAt(tile,0);if(!a || a->cellsInX<1 || a->cellsInY<1)return;
        Art art{slot,a->cellsInX,a->cellsInY,island?MicroShoreLinks(slot):MicroCliffLinks(slot),{}};
        for(int yy=0;yy<art.h;++yy)for(int xx=0;xx<art.w;++xx) {
            const int sub=xx+yy*art.w;
            const auto* frame=TileCellAttrAt(tile,sub);
            const int z=island?0:waterCliff?(frame && frame->hasFrame?frame->heightOffset:-1):CliffSubCellZ(slot,sub);
            if(z<0)continue;
            if(!TileCellHasFrame(tile,sub))return;
            art.cells.push_back({xx,yy,sub,z});
        }
        if (art.cells.empty()) return;
        const auto point = [](const MicroCliffEnd& port) -> std::pair<double,double> {
            constexpr int dx[]{0,1,0,-1}, dy[]{-1,0,1,0};
            return {port.x + 0.5 * dx[port.dir], port.y + 0.5 * dy[port.dir]};
        };
        art.repeatLimit = MapGenPathStyle::CliffGeometryLimit(point(art.link.ends[0]), point(art.link.ends[1]));
        const auto family = geometries.emplace(MapGenPathStyle::NativeGeometry(art.link.ends, art.cells),
            static_cast<int>(geometries.size()));
        art.geometry = family.first->second;
        if (family.second) cornerStyles.push_back(MapGenPathStyle::CliffCorner(art.link.ends[0],art.link.ends[1]));
        arts.push_back(std::move(art));
    };
    if(island)for(int slot:shoreSlots)addArt(slot);else for(int slot:cliffSlots)addArt(slot);
    if(arts.empty())return false;
    const auto findContour = [&]() -> MicroContour {
        using Piece = MicroContour::Piece;
        std::vector<Piece> path,solution;
        std::map<std::pair<int,int>,std::pair<int,int>> occupied;
        constexpr int occupiedSide=129,occupiedOrigin=64;
        std::vector<uint8_t> occupiedGrid(occupiedSide*occupiedSide,0);
        const auto occupiedIndex=[](int px,int py) {return px>=-occupiedOrigin && px<=occupiedOrigin && py>=-occupiedOrigin && py<=occupiedOrigin
            ?px+occupiedOrigin+occupiedSide*(py+occupiedOrigin):-1;};
        MicroCells floor,solutionFloor;
        const int dx[]={0,1,0,-1},dy[]={-1,0,1,0};
        uint32_t random=seed?seed:1;
        const bool tiny=island && minimumLand<=4 && (seed%8)==0;
        const int target=largeIsland?45+MicroRandom(random)%15:island?8+MicroRandom(random)%8:waterCliff?24+MicroRandom(random)%20:12+MicroRandom(random)%19;
        double guideX=0,guideY=0,radius=0;int winding=1;
        struct GuideNode {double x,y,width;};std::vector<GuideNode> guide;
        const auto guideDistance = [&](double x, double y) {
            double best=1e9;
            for(size_t i=0;i<guide.size();++i) {
                const auto&a=guide[i?i-1:i];const auto&b=guide[i];
                const double vx=b.x-a.x,vy=b.y-a.y,len=vx*vx+vy*vy;
                const double t=len?(std::max)(0.0,(std::min)(1.0,((x-a.x)*vx+(y-a.y)*vy)/len)):0.0;
                const double px=x-a.x-t*vx,py=y-a.y-t*vy;
                best=(std::min)(best,std::sqrt(px*px+py*py)-a.width*(1-t)-b.width*t);
            }
            return best;
        };
        // The guide is fixed during a search. All pieces leaving through
        // the same terminal use the same deviation and tangent penalty.
        std::vector<std::array<int, 4>> guideCosts(occupiedGrid.size());
        const auto scoreGuide = [&](int x, int y, int dir) {
            const double px = x + 0.5 * dx[dir], py = y + 0.5 * dy[dir];
            const double qx = px - guideX, qy = py - guideY;
            const double islandRadius = largeIsland
                ? radius * (1.0 + 0.18 * std::sin(3 * std::atan2(qy, qx) + (seed % 628) / 100.0)) : radius;
            const double deviation = island ? std::sqrt(qx * qx + qy * qy) - islandRadius : guideDistance(px, py);
            double gx = qx, gy = qy;
            if (!island) {
                gx = (guideDistance(px + 0.2, py) - guideDistance(px - 0.2, py)) * 3;
                gy = (guideDistance(px, py + 0.2) - guideDistance(px, py - 0.2)) * 3;
            }
            const double tangent = winding * (-gy * dx[dir] + gx * dy[dir]);
            return static_cast<int>(40 * std::abs(deviation)) + (tangent < 0 ? static_cast<int>(150 - 30 * tangent) : 0);
        };
        const auto guideCost = [&](int x, int y, int dir) {
            const int index = occupiedIndex(x, y);
            if (index < 0) return scoreGuide(x, y, dir);
            auto& cost = guideCosts[index][dir];
            if (cost < 0) cost = scoreGuide(x, y, dir);
            return cost;
        };
        using Entry = std::pair<int, int>;
        std::array<std::array<std::vector<Entry>, 3>, 4> entries;
        for (size_t i = 0; i < arts.size(); ++i) for (int in = 0; in < 2; ++in) {
            const auto& port = arts[i].link.ends[in];
            entries[port.dir][port.side].emplace_back(static_cast<int>(i), in);
        }
        int budget=0;
        const auto inside=[](const std::vector<std::pair<double,double>>& polygon,double x,double y) {
            bool hit=false;
            for(size_t i=0,j=polygon.size()-1;i<polygon.size();j=i++) {
                const auto&a=polygon[i];const auto&b=polygon[j];
                if((a.second>y)!=(b.second>y) && x<(b.first-a.first)*(y-a.second)/(b.second-a.second)+a.first)hit=!hit;
            }
            return hit;
        };
        const auto validate=[&]() {
            if(path.size()<static_cast<size_t>(island?4:6))return false;
            if (!waterBody) {
                // The final two edges of a loop can repeat across its root.
                // Apply the same geometry count used by the whole-map audit.
                std::vector<int> types;
                for (const auto& piece : path) types.push_back(arts[piece.art].geometry);
                bool repeats = false;
                MapGenPathStyle::ForEachGeometryRun(types, true, [&](size_t first, size_t count) {
                    repeats |= count > static_cast<size_t>(arts[path[first].art].repeatLimit);
                });
                if (repeats) return false;
            }
            int l=100,t=100,r=-100,b=-100;bool narrow=false;
            std::vector<std::pair<double,double>> polygon;
            for(const auto&p:path) {
                const auto&a=arts[p.art];const auto&e=a.link.ends[p.incoming^1];
                polygon.emplace_back(p.x+e.x+0.5*dx[e.dir],p.y+e.y+0.5*dy[e.dir]);
                narrow|=a.w==1 || a.h==1;
                for(const auto&c:a.cells){l=(std::min)(l,p.x+c.x);t=(std::min)(t,p.y+c.y);r=(std::max)(r,p.x+c.x);b=(std::max)(b,p.y+c.y);}
            }
            if (!island) {
                // Closed decorative rims use the same corner rules as the
                // final native audit. Test the contour before it takes the
                // flat cells later needed by the surrounding slopes.
                std::vector<int> types;
                for (const auto& piece : path) types.push_back(arts[piece.art].geometry);
                std::vector<std::pair<double,double>> line{polygon.back()};
                line.insert(line.end(),polygon.begin(),polygon.end());
                bool repeating = false;
                const auto rejectRepeat = [&](size_t, size_t) { repeating = true; };
                MapGenPathStyle::ForEachCliffShoulderRepeat(line,types,cornerStyles,true,rejectRepeat);
                MapGenPathStyle::ForEachCornerRepeat(types,cornerStyles,true,rejectRepeat,
                    MapGenPathStyle::NativeCliffCornerPairLimit);
                if (repeating) return false;
            }
            // A connection-valid chain can still cross through sparse pieces.
            // Reject crossings and non-adjacent touches before filling its sides.
            const auto cross=[](const auto&a,const auto&b,const auto&c){return (b.first-a.first)*(c.second-a.second)-(b.second-a.second)*(c.first-a.first);};
            const auto on=[](const auto&a,const auto&b,const auto&c){return c.first>=(std::min)(a.first,b.first) && c.first<=(std::max)(a.first,b.first) && c.second>=(std::min)(a.second,b.second) && c.second<=(std::max)(a.second,b.second);};
            for(size_t i=0;i<polygon.size();++i)for(size_t j=i+2;j<polygon.size();++j) {
                if(i==0 && j+1==polygon.size())continue;
                const auto&one=polygon[i];const auto&two=polygon[(i+1)%polygon.size()];const auto&three=polygon[j];const auto&four=polygon[(j+1)%polygon.size()];
                const double abC=cross(one,two,three),abD=cross(one,two,four),cdA=cross(three,four,one),cdB=cross(three,four,two);
                if((abC*abD<0 && cdA*cdB<0) || (!abC && on(one,two,three)) || (!abD && on(one,two,four)) || (!cdA && on(three,four,one)) || (!cdB && on(three,four,two)))return false;
            }
            if(r-l>(largeIsland?32:waterCliff?22:14) || b-t>(largeIsland?32:waterCliff?22:14) || (requireNarrow && !narrow))return false;
            if(!island)for(const auto&p:path)for(const auto&e:arts[p.art].link.ends) {
                // A front vertical wall has high ground to its west; a front
                // horizontal wall has high ground to its north. Back reverses it.
                const double px=p.x+e.x+0.5*dx[e.dir],py=p.y+e.y+0.5*dy[e.dir];
                const double offset=e.side==1?-0.2:0.2;
                if(inside(polygon,px+(e.dir%2?0:offset),py+(e.dir%2?offset:0))==pit)return false;
            }
            floor.clear();
            for(int yy=t-1;yy<=b+1;++yy)for(int xx=l-1;xx<=r+1;++xx) {
                const auto it=occupied.find({xx,yy});
                if(it!=occupied.end()) {
                    if(island) {
                        const auto&a=arts[path[it->second.first].art];
                        const auto*attr=TileCellAttrAt(shorePieces_+a.slot-1,it->second.second);
                        if(attr && attr->terrainType==14)floor.emplace(xx,yy);
                    }
                } else if(inside(polygon,xx,yy))floor.emplace(xx,yy);
            }
            const size_t min=island?(std::max)(4,minimumLand):waterCliff?(std::max)(24,minimumLand):pit?4:2,max=largeIsland?700:island?16:waterCliff?180:pit?30:80;
            if(floor.size()<min || floor.size()>max || (tiny && floor.size()!=4) || !MicroConnected(floor))return false;
            if(island) {
                std::map<std::pair<int,int>,int> vertices;
                const auto put=[&](int vx,int vy,int value){auto q=vertices.emplace(std::make_pair(vx,vy),value);return q.second || q.first->second==value;};
                for(const auto&p:path) {
                    const auto&a=arts[p.art];
                    const auto dry=[&](int xx,int yy){const auto*c=TileCellAttrAt(shorePieces_+a.slot-1,xx+yy*a.w);return c && c->terrainType==14?1:-1;};
                    const auto join=[&](int vx,int vy,int one,int two){return put(vx,vy,one==two?one:0);};
                    for(int xx=0;xx<=a.w;++xx) {
                        const int one=(std::max)(0,xx-1),two=(std::min)(a.w-1,xx);
                        if(!join(p.x+xx,p.y,dry(one,0),dry(two,0)) || !join(p.x+xx,p.y+a.h,dry(one,a.h-1),dry(two,a.h-1)))return false;
                    }
                    for(int yy=1;yy<a.h;++yy)
                        if(!join(p.x,p.y+yy,dry(0,yy-1),dry(0,yy)) || !join(p.x+a.w,p.y+yy,dry(a.w-1,yy-1),dry(a.w-1,yy)))return false;
                }
                for(const auto&v:vertices)for(int yy=-1;yy<=0;++yy)for(int xx=-1;xx<=0;++xx) {
                    const auto c=std::make_pair(v.first.first+xx,v.first.second+yy);
                    if(!occupied.count(c) && v.second!=(floor.count(c)?1:-1))return false;
                }
            }
            if(!island)for(size_t id=0;id<path.size();++id) {
                const auto& p=path[id];const auto& art=arts[p.art];
                if(art.slot!=27 && art.slot!=28 && art.slot!=31 && art.slot!=32)continue;
                for(const auto& f:art.cells)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                    const auto other=occupied.find({p.x+f.x+xx,p.y+f.y+yy});if(other==occupied.end() || other->second.first==static_cast<int>(id))continue;
                    const auto& neighbour=arts[path[other->second.first].art];
                    for(const auto& cell:neighbour.cells)if(cell.sub==other->second.second && cell.z==0)return false;
                }
            }        solution=path;solutionFloor=floor;return true;
        };
        const auto grow=[&](auto&&self)->bool {
            if(--budget<0)return false;
            const auto&p=path.back();const auto&end=arts[p.art].link.ends[p.incoming^1];
            const int nx=p.x+end.x+dx[end.dir],ny=p.y+end.y+dy[end.dir];
            const auto&root=path.front();const auto&start=arts[root.art].link.ends[root.incoming];
            if(nx==root.x+start.x && ny==root.y+start.y && (end.dir^2)==start.dir && end.side==start.side)return validate();
            if(path.size()>=static_cast<size_t>(largeIsland?96:waterCliff?64:40) || std::abs(nx)>(largeIsland?25:waterCliff?19:13) || std::abs(ny)>(largeIsland?25:waterCliff?19:13))return false;
            struct Next {Piece p;int rank;};std::vector<Next> options;
            for (const auto& entry : entries[end.dir ^ 2][end.side]) {
                const int i = entry.first, incoming = entry.second;
                const auto&a=arts[i];const auto&e=a.link.ends[incoming];
                if (!waterBody && path.size() >= static_cast<size_t>(a.repeatLimit)
                    && std::all_of(path.rbegin(), path.rbegin() + a.repeatLimit,
                        [&](const Piece& prior) { return arts[prior.art].geometry == a.geometry; })) continue;
                Piece next{nx-e.x,ny-e.y,i,incoming};bool fits=true;
                for(const auto&c:a.cells) {const int at=occupiedIndex(next.x+c.x,next.y+c.y);if(at>=0?occupiedGrid[at]!=0:occupied.count({next.x+c.x,next.y+c.y})!=0){fits=false;break;}}
                if(!fits)continue;
                const auto&out=a.link.ends[incoming^1];
                const int ex=next.x+out.x,ey=next.y+out.y;
                int rank=static_cast<int>(MicroRandom(random)%80);
                rank += guideCost(ex, ey, out.dir);
                if(largeIsland) {
                    int straight=0;for(auto prior=path.rbegin();prior!=path.rend();++prior) {
                        if(arts[prior->art].link.ends[prior->incoming^1].dir!=out.dir)break;
                        ++straight;
                    }
                    if(straight>=2)rank+=70*straight*straight;
                }
                const int hx=out.dir%2?0:(out.side==1?-1:1),hy=out.dir%2?(out.side==1?-1:1):0;
                if(!island && dx[out.dir]*hy-dy[out.dir]*hx!=(pit?-winding:winding))continue;
                if(path.size()>static_cast<size_t>(target))rank+=3*(std::abs(ex-root.x-start.x)+std::abs(ey-root.y-start.y));
                // Vary segment lengths without filling the loop with tiny turns.
                if(path.size()>2 && a.slot==arts[p.art].slot && a.slot==arts[path[path.size()-2].art].slot)rank+=100;
                if (!island && path.size() > 3
                    && a.geometry == arts[path[path.size()-2].art].geometry
                    && arts[p.art].geometry == arts[path[path.size()-3].art].geometry) rank += 180;
                options.push_back({next,rank});
            }
            std::sort(options.begin(),options.end(),[](const Next&a,const Next&b){return a.rank<b.rank;});
            for(const auto&option:options) {
                const auto next=option.p;const auto&a=arts[next.art];const int id=static_cast<int>(path.size());
                for(const auto&c:a.cells){occupied[{next.x+c.x,next.y+c.y}]={id,c.sub};const int at=occupiedIndex(next.x+c.x,next.y+c.y);if(at>=0)occupiedGrid[at]=1;}
                path.push_back(next);
                if(self(self))return true;
                path.pop_back();for(const auto&c:a.cells){occupied.erase({next.x+c.x,next.y+c.y});const int at=occupiedIndex(next.x+c.x,next.y+c.y);if(at>=0)occupiedGrid[at]=0;}
                if(budget<0)break;
            }
            return false;
        };
        for(int attempt=0;attempt<8 && solution.empty();++attempt) {
            path.clear();occupied.clear();std::fill(occupiedGrid.begin(),occupiedGrid.end(),0);
            int art=static_cast<int>(MicroRandom(random)%arts.size());
            if(tiny) {
                std::vector<int> corners;
                for(size_t i=0;i<arts.size();++i) {
                    int dry=0;for(const auto&c:arts[i].cells)dry+=TileCellAttrAt(shorePieces_+arts[i].slot-1,c.sub)->terrainType==14;
                    if(dry==1 && arts[i].w==2 && arts[i].h==2)corners.push_back(static_cast<int>(i));
                }
                if(!corners.empty())art=corners[MicroRandom(random)%corners.size()];
            }
            path.push_back({0,0,art,static_cast<int>(MicroRandom(random)%2)});
            for(const auto&c:arts[art].cells){occupied[{c.x,c.y}]={0,c.sub};const int at=occupiedIndex(c.x,c.y);if(at>=0)occupiedGrid[at]=1;}
            const auto&e=arts[art].link.ends[path.front().incoming^1];
            const int hx=e.dir%2?0:(e.side==1?-1:1),hy=e.dir%2?(e.side==1?-1:1):0;
            winding=(dx[e.dir]*hy-dy[e.dir]*hx)*(pit?-1:1);
            radius=largeIsland?(minimumLand<=170?7.5:minimumLand<=200?8.0:9.5)+0.5*(MicroRandom(random)%5):tiny?0.5:(island?1.0:pit?1.5:2.5)+0.5*(MicroRandom(random)%5);
            guideX=e.x+0.5*dx[e.dir]-winding*dy[e.dir]*radius;
            guideY=e.y+0.5*dy[e.dir]+winding*dx[e.dir]*radius;
            guide.clear();
            std::fill(guideCosts.begin(), guideCosts.end(), std::array<int, 4>{{-1, -1, -1, -1}});
            if(!island) {
                // Independent samples vary length, curvature, width and taper.
                const double width=pit?1.2+0.25*(MicroRandom(random)%4):waterCliff?2.6+0.35*(MicroRandom(random)%5):1.4+0.3*(MicroRandom(random)%5);
                guideX=e.x+0.5*dx[e.dir]-winding*dy[e.dir]*width;
                guideY=e.y+0.5*dy[e.dir]+winding*dx[e.dir]*width;
                guide.push_back({guideX,guideY,width});
                const int steps=2+MicroRandom(random)%(waterCliff?2:3);
                double heading=std::atan2(static_cast<double>(dy[e.dir]),static_cast<double>(dx[e.dir]));
                const double curvature=(static_cast<int>(MicroRandom(random)%201)-100)/135.0;
                for(int i=0;i<steps;++i) {
                    const double length=waterCliff?2.0+0.35*(MicroRandom(random)%6):1.1+0.3*(MicroRandom(random)%6);
                    heading+=curvature+(static_cast<int>(MicroRandom(random)%101)-50)/160.0;
                    const auto from=guide.back();
                    const double nextWidth=(std::max)(1.0,width*(0.65+0.1*(MicroRandom(random)%6)));
                    guide.push_back({from.x+std::cos(heading)*length,from.y+std::sin(heading)*length,nextWidth});
                }
            }
            budget=largeIsland?12000:island?1000:waterCliff?2000:1400;grow(grow);
        }
        MicroContour contour;
        contour.pieces = std::move(solution);
        contour.floor = std::move(solutionFloor);
        if (contour.pieces.empty()) return contour;
        for (const auto& piece : contour.pieces) for (const auto& frame : arts[piece.art].cells)
            contour.artCells.emplace(piece.x + frame.x, piece.y + frame.y);
        contour.left = contour.artCells.begin()->first;
        contour.right = contour.artCells.rbegin()->first;
        contour.top = contour.bottom = contour.artCells.begin()->second;
        for (const auto& at : contour.artCells) {
            contour.top = (std::min)(contour.top, at.second);
            contour.bottom = (std::max)(contour.bottom, at.second);
        }
        contour.changes = contour.artCells;
        contour.changes.insert(contour.floor.begin(), contour.floor.end());
        if (largeIsland) {
            for (const auto& at : contour.changes)
                for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx)
                    contour.waterMargin.emplace(at.first + dx, at.second + dy);
        }
        return contour;
    };

    // The contour solver uses relative coordinates and never reads the
    // destination. Reuse its successful shapes and its failed searches.
    MicroContour local;
    const MicroContour* contour = &local;
    if (cache) {
        const auto key = std::make_tuple(kind, seed, minimumLand, requireNarrow);
        auto found = cache->shapes.find(key);
        if (found == cache->shapes.end()) found = cache->shapes.emplace(key, findContour()).first;
        contour = &found->second;
    } else {
        local = findContour();
    }
    const auto& solution = contour->pieces;
    const auto& solutionFloor = contour->floor;
    if (solution.empty()) return false;
    const int ox = x - (contour->left + contour->right) / 2;
    const int oy = y - (contour->top + contour->bottom) / 2;
    const int l = contour->left + ox - 2, r = contour->right + ox + 2;
    const int t = contour->top + oy - 2, b = contour->bottom + oy + 2;
    // Native cells that change must fit the original flat surface. For a
    // dry contour, the surrounding cells are only read by the later audit.
    const auto eligible = [&](int xx, int yy) {
        const auto* c = GetCellAt(xx, yy);
        if (!c || c->Level != base || c->SlopeIndex || IsRampArtCell(c)
            || c->OverlayTypeIndex >= 0 || (c->AltFlags & AltCellFlags_ContainsBuilding) || IsStartClearArea(xx, yy)
            || protectedLandRouteCells_.count({xx, yy})
            || !IsWithinUsableArea({static_cast<int16_t>(xx), static_cast<int16_t>(yy)}, true)
            || (!decorativeTerrain_.empty() && decorativeTerrain_[xx + side * yy]) || WorkAt(xx, yy).Byte(71)) return false;
        const int tile = c->IsoTileTypeIndex;
        if (waterBody) return IsWaterTile(c) && tile != waterTileIndex_ + 6 && tile != waterTileIndex_ + 7 && tile != waterTileIndex_ + 13;
        return IsPlaceholderTile(c) || IsGreenGroundTile(c) || tile == sandTileIndex_ || tile == roughTileIndex_ || IsClearToSandLatTile(c);
    };
    if (largeIsland || !waterBody) {
        const auto& cells = largeIsland ? contour->waterMargin : contour->changes;
        for (const auto& at : cells) if (!eligible(ox + at.first, oy + at.second)) return false;
    }
    if (!waterBody && !decorativeTerrain_.empty()) {
        // Two same-kind decorations need a seam of ordinary ground between
        // them so each committed contour still reads as its own landform.
        for (const auto& at : contour->changes) for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const int xx = ox + at.first + dx, yy = oy + at.second + dy;
            if (GetCellAt(xx, yy) && (decorativeTerrain_[xx + side * yy] & 3) == kind + 1) return false;
        }
    }
    if (!largeIsland) {
        for (int yy = t; yy <= b; ++yy) for (int xx = l; xx <= r; ++xx)
            if (waterBody ? !eligible(xx, yy) : !GetCellAt(xx, yy)) return false;
    }
    for(const auto&obj:terrainObjects_) {
        if(largeIsland) {
            for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)if (contour->waterMargin.count({obj.coords.X + xx - ox, obj.coords.Y + yy - oy})) return false;
        } else if(obj.coords.X>=l-1 && obj.coords.X<=r+1 && obj.coords.Y>=t-1 && obj.coords.Y<=b+1)return false;
    }
    MicroCells touched;
    if (largeIsland) {
        for (const auto& at : contour->waterMargin) touched.emplace(ox + at.first, oy + at.second);
    } else {
        for (int yy = t; yy <= b; ++yy) for (int xx = l; xx <= r; ++xx) touched.emplace(xx, yy);
    }
    if(waterBody) {
        for(const auto& p : contour->changes) {
            const int xx = ox + p.first, yy = oy + p.second;
            const auto*c=GetCellAt(xx,yy);const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);
            if(!a || a->cellsInX<1 || a->cellsInY<1)return false;
            const int ax=xx-c->Height%a->cellsInX,ay=yy-c->Height/a->cellsInX;
            for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                if(!eligible(ax+xx,ay+yy))return false;
                const auto*n=GetCellAt(ax+xx,ay+yy);
                if(n->IsoTileTypeIndex!=c->IsoTileTypeIndex || n->Height!=xx+yy*a->cellsInX)return false;
                touched.emplace(ax+xx,ay+yy);
            }
        }
    }
    if(island && !decorativeTerrain_.empty())for(int yy=t-30;yy<=b+30;++yy)for(int xx=l-30;xx<=r+30;++xx) {
        if(!GetCellAt(xx,yy) || (decorativeTerrain_[xx+side*yy]&3)!=3)continue;
        const int dx=xx<l?l-xx:xx>r?xx-r:0,dy=yy<t?t-yy:yy>b?yy-b:0;
        if(dx*dx+dy*dy<=900)return false;
    }
    struct Saved {MapCell* cell;MapCell value;WorkCell work;uint8_t decoration;};
    std::vector<Saved> saved;const bool hadDecoration=!decorativeTerrain_.empty();const size_t stamps=cliffStamps_.size();
    for(const auto& xy:touched) {
        auto* c=GetCellAt(xy.first,xy.second);const int index=xy.first+side*xy.second;
        saved.push_back({c,*c,WorkAt(xy.first,xy.second),hadDecoration?decorativeTerrain_[index]:uint8_t(0)});
    }
    Snapshot localTerrain;
    auto& terrain = cache ? cache->terrain : localTerrain;
    if (terrain.cells.empty()) terrain = CaptureTerrainConnections();
    if(decorativeTerrain_.empty())decorativeTerrain_.resize(static_cast<size_t>(side)*side,0);
    const auto mark=[&](int xx,int yy){decorativeTerrain_[xx+side*yy]=static_cast<uint8_t>(waterCliff?16:kind+1);WorkAt(xx,yy).Byte(69)=1;WorkAt(xx,yy).data[16]=-1;};
    if(waterBody) {
        MicroCells waterReset;
        for(const auto& p : contour->changes) {
            const int xx = ox + p.first, yy = oy + p.second;
            const auto* c = GetCellAt(xx, yy);
            const auto* a = TileCellAttrAt(c->IsoTileTypeIndex, 0);
            const int ax = xx - c->Height % a->cellsInX, ay = yy - c->Height / a->cellsInX;
            for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx)waterReset.emplace(ax+xx,ay+yy);}
        for(const auto&p:waterReset){auto*c=GetCellAt(p.first,p.second);c->IsoTileTypeIndex=WaterFillTile();c->Height=0;mark(p.first,p.second);}
    }
    for (const auto& p : solutionFloor) if (!contour->artCells.count(p)) {
        auto*c=GetCellAt(ox+p.first,oy+p.second);c->IsoTileTypeIndex=island?greenTileIndex_:waterCliff?0:c->IsoTileTypeIndex;c->Height=0;
        c->Level=base+(island?0:pit?-4:4);mark(ox+p.first,oy+p.second);
    }
    int previousShore=-1,secondPreviousShore=-1;
    for(const auto&p:solution) {
        const auto&a=arts[p.art];int slot=a.slot;
        const uint32_t variant=CoordHash(p.x,p.y,seed);
        if(!island) {
            if(slot==3)slot=3+(variant&1);else if(slot==5 || slot==9 || slot==12 || slot==15 || slot==23 || slot==35)slot+=variant%3;
            else if(slot==19 || slot==29)slot+=variant&1;
        } else if(slot==1 || slot==9 || slot==17 || slot==25)slot+=variant%3;
        else if(slot==7 || slot==15 || slot==23 || slot==31 || slot==33 || slot==35 || slot==37 || slot==39)slot+=variant&1;
        for(const auto&v:a.cells)if(!TileCellHasFrame(tileFor(slot),v.sub))slot=a.slot;
        if(largeIsland) {
            const int first=a.slot;
            const int variants=(first==1 || first==9 || first==17 || first==25)?3:
                (first==7 || first==15 || first==23 || first==31 || first==33 || first==35 || first==37 || first==39)?2:1;
            for(int offset=0;offset<variants;++offset) {
                const int candidate=first+(slot-first+offset)%variants;
                if(candidate==previousShore || (variants>=3 && candidate==secondPreviousShore))continue;
                const auto* attr=TileCellAttrAt(tileFor(candidate),0);
                if(!attr || attr->cellsInX!=a.w || attr->cellsInY!=a.h)continue;
                bool same=true;
                for(int sub=0;sub<a.w*a.h;++sub) {
                    const auto* before=TileCellAttrAt(tileFor(first),sub);const auto* after=TileCellAttrAt(tileFor(candidate),sub);
                    if(!before || !after || before->hasFrame!=after->hasFrame || (before->hasFrame && before->terrainType!=after->terrainType)){same=false;break;}
                }
                if(same){slot=candidate;break;}
            }
            secondPreviousShore=previousShore;previousShore=slot;
        }
        if(waterCliff) {
            // WC10 owns an extra frame. Variants must retain the searched mask.
            int frames=0;const auto* attr=TileCellAttrAt(tileFor(slot),0);
            if(attr)for(int sub=0;sub<attr->cellsInX*attr->cellsInY;++sub)frames+=TileCellHasFrame(tileFor(slot),sub);
            if(frames!=static_cast<int>(a.cells.size()))slot=a.slot;
        }
        for(const auto&v:a.cells) {
            const int xx=ox+p.x+v.x,yy=oy+p.y+v.y;auto*c=GetCellAt(xx,yy);
            c->IsoTileTypeIndex=tileFor(slot);c->Height=static_cast<uint8_t>(v.sub);c->Level=island?base:low+v.z;mark(xx,yy);
            if(!island && !waterCliff)cliffStamps_.push_back({static_cast<int16_t>(ox+p.x),static_cast<int16_t>(oy+p.y),static_cast<int16_t>(xx),static_cast<int16_t>(yy),static_cast<uint8_t>(slot),static_cast<uint8_t>(v.sub),static_cast<int8_t>(v.z),1});
        }
    }
    // Port closure alone does not cover sparse-corner low feet or actual
    // height edges. Validate the completed contour before committing it.
    const auto changedSurface = [](const Saved& entry) {
        const auto& a = entry.value;
        const auto& b = *entry.cell;
        return a.IsoTileTypeIndex != b.IsoTileTypeIndex || a.Height != b.Height
            || a.Level != b.Level || a.SlopeIndex != b.SlopeIndex;
    };
    const auto applyTerrain = [&](Snapshot& draft) {
        for (const auto& entry : saved) {
            if (!changedSurface(entry)) continue;
            const auto* cell = entry.cell;
            const auto at = draft.cells.find({CellX(cell), CellY(cell)});
            if (at == draft.cells.end()) continue;
            auto& preview = at->second;
            preview.tile = cell->IsoTileTypeIndex;
            preview.sub = cell->Height;
            preview.level = cell->Level;
            preview.ramp = cell->SlopeIndex;
            preview.sand = IsGreenGroundTile(cell);
        }
    };
#if RMG_DEV
    const bool prove = GetEnvironmentVariableA("RMG_QA_VERIFY_CONNECTIONS", nullptr, 0) != 0;
#else
    const bool prove = false;
#endif
    const bool hasWaterWitness = plateauWaterContactsAssembled_ || riverFallWitness_.low >= 0;
    // Keep one whole draft for this search. Each trial writes only its
    // changed cells, and a rejection restores exactly those cells.
    Snapshot localDraft;
    auto& world = cache && !prove ? cache->draft : localDraft;
    bool staged = false;
    const auto stageWorld = [&]() {
        if (staged) return;
        if (prove) world = CaptureTerrainConnections();
        else {
            if (world.cells.empty()) world = terrain;
            applyTerrain(world);
        }
        staged = true;
    };
    bool valid = true;
    if (cache && !waterBody) {
        if (!cache->reachabilityKnown) {
            cache->reachableUpperGround = ReachableUpperGround(terrain);
            cache->reachabilityKnown = true;
        }
        stageWorld();
        valid = PreservesLocalLandAccess(terrain, world, cache->reachableUpperGround, {l, t, r, b});
        if (!valid) {
            ++cache->localAccessRejects;
            if (prove && PreservesLandAccess(terrain, world)) {
                ++s_connectionCheckFailures;
                std::printf("FAIL: local land access rejection disagrees with whole-map proof\n");
                valid = true;
            }
        }
    }
    if (valid) {
        const auto before = ConnectionArea(terrain, l, t, r, b);
        auto after = before;
        applyTerrain(after);
        if (cache) ++cache->localAudits;
        valid = PreservesHardConstraints(before, after, Check(before), Check(after));
    }
    if (valid && (!waterBody || prove || hasWaterWitness)) {
        stageWorld();
        if (!waterBody) {
            valid = PreservesLandAccess(terrain, world);
            if (cache) {
                ++cache->landProofs;
                cache->landRejects += !valid;
            }
        }
        if (valid && hasWaterWitness) valid = WaterLandformsIntact(world);
        if (valid && prove && !PreservesHardConstraints(terrain, world, Check(terrain), Check(world))) {
            ++RandomMapGenerator::s_connectionCheckFailures;
            std::printf("FAIL: connected micro-contour preflight disagrees with full-map audit\n");
            valid = false;
        }
    }
    if(!valid) {
        for(const auto& entry:saved) {
            const int xx=CellX(entry.cell),yy=CellY(entry.cell);
            if (cache && staged && !prove && changedSurface(entry)) {
                const auto original = terrain.cells.find({xx, yy});
                if (original != terrain.cells.end()) world.cells.at({xx, yy}) = original->second;
            }
            *entry.cell=entry.value;
            WorkAt(xx,yy)=entry.work;decorativeTerrain_[xx+side*yy]=entry.decoration;
        }
        if(!hadDecoration)decorativeTerrain_.clear();cliffStamps_.resize(stamps);return false;
    }
    if (cache) {
        applyTerrain(cache->terrain);
        if ((!staged || prove) && !cache->draft.cells.empty()) applyTerrain(cache->draft);
        cache->reachabilityKnown = false;
    }
    if(island)++decorativeIslands_;else if(pit)++decorativePits_;else if(!waterCliff)++decorativeHighlands_;
    return true;
}

bool RandomMapGenerator::PlaceDecorativeTerrain(int x, int y, int kind, uint32_t seed, int minimumLand, bool requireNarrow,
                                                 DecorativeTerrainSearch* cache)
{
    // Count only committed small highlands. Both decoration passes share
    // this allowance, so a late retry cannot exceed the map-wide ratio.
    if (kind == 1 && decorativePits_ >= decorativeHighlands_ / 3) return false;
    const auto* center=GetCellAt(x,y);
    if(!center || kind<0 || kind>2 || (kind==2?!IsWaterTile(center):IsWaterTile(center)))return false;
    // Reject occupied centers before trying different connected contours.
    if(IsRampArtCell(center) || center->SlopeIndex || center->OverlayTypeIndex>=0
        || IsStartClearArea(x,y) || (center->AltFlags&AltCellFlags_ContainsBuilding))return false;
    if(!decorativeTerrain_.empty() && decorativeTerrain_[x+size_.workSide*y])return false;
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
        const auto* c=GetCellAt(x+dx,y+dy);
        if(!c || c->Level!=center->Level || c->SlopeIndex || IsRampArtCell(c) || IsCliffFamilyTile(c)
            || IsShoreTile(c) || (kind==2?!IsWaterTile(c):IsWaterTile(c)))return false;
        if(kind==2 && (c->IsoTileTypeIndex==waterTileIndex_+6 || c->IsoTileTypeIndex==waterTileIndex_+7
            || c->IsoTileTypeIndex==waterTileIndex_+13))return false;
    }
    if(kind==2 && !decorativeTerrain_.empty())for(int yy=-34;yy<=34;++yy)for(int xx=-34;xx<=34;++xx) {
        if(xx*xx+yy*yy>1156 || !GetCellAt(x+xx,y+yy))continue;
        if((decorativeTerrain_[x+xx+size_.workSide*(y+yy)]&3)==3)return false;
    }
    const int radius=2;
    for(int dy=-radius;dy<=radius;++dy)for(int dx=-radius;dx<=radius;++dx) {
        const auto*c=GetCellAt(x+dx,y+dy);
        if(!c || c->Level!=center->Level || c->SlopeIndex || c->OverlayTypeIndex>=0
            || IsRampArtCell(c) || IsCliffFamilyTile(c) || IsShoreTile(c)
            || (kind==2?!IsWaterTile(c):IsWaterTile(c)))return false;
    }
    for(const auto&obj:terrainObjects_)
        if(std::abs(obj.coords.X-x)<=radius+1 && std::abs(obj.coords.Y-y)<=radius+1)return false;
    // Candidate position selects the order of a varied, map-local pool.
    // Each shape still has to fit the live terrain and pass its audit.
    constexpr unsigned contourVariants = 32;
    for (int attempt = 0; attempt < 8; ++attempt) {
        const unsigned variant = (seed + 13u * attempt) % contourVariants;
        const auto contourSeed = cache ? CoordHash(variant, kind, config_.mapRngSeed ^ 0xDEC07u)
                                       : CoordHash(attempt, kind, seed);
        if (GrowConnectedMicro(x, y, kind, contourSeed, minimumLand, requireNarrow, cache)) return true;
    }
    return false;
}

bool RandomMapGenerator::TryDecorativeTerrain(int x, int y, int kind, uint32_t seed,
                                                int minimumLand, bool requireNarrow)
{
    if (!cellSlots_ || !workCells_ || kind < 0 || kind > 2) return false;
    MapCell* center = GetCellAt(x, y);
    if (!center) return false;
    const bool island = kind == 2, pit = kind == 1;
    if (island && (!IsWaterTile(center) || center->IsoTileTypeIndex==waterTileIndex_+6
        || center->IsoTileTypeIndex==waterTileIndex_+7 || center->IsoTileTypeIndex==waterTileIndex_+13)) return false;
    const int base = center->Level, side = size_.workSide;
    if (!island && (pit ? base < 4 : base + 4 > kMaxTerrainLevel)) return false;
    struct IslandPiece { int x, y, slot, w = 2, h = 2; };
    std::vector<IslandPiece> islandPieces;
    std::set<std::pair<int,int>> islandCells;
    int left = x - 4, top = y - 4, width = 10, height = 10;
    int sandCells = 0, islandLand = 0;
    // Legacy GreenTile is beach sand (ice in snow); SandTile is grassy rough.
    const int beachTile = greenTileIndex_;
    MicroCells contour=GrowMicroContour(seed,island?(std::max)(4,minimumLand):4,island?16:pit?18:60,island?10:pit?8:11);
    if(contour.empty())return false;
    if(pit) {
        MicroCells expanded;
        for(const auto& p:contour)for(int dy=-2;dy<=2;++dy)for(int dx=-2;dx<=2;++dx)expanded.emplace(p.first+dx,p.second+dy);
        contour=std::move(expanded);
    }
    if(!island) {
        MapGenContours::VaryCells(contour,seed^0xBA7u);
        // Two front-facing walls cannot occupy the same NW inner turn.
        // Bevel that height-field vertex before choosing the cliff pieces.
        for(int pass=0;pass<12;++pass) {
            bool changed=false;
            for(int yy=-10;yy<=10 && !changed;++yy)for(int xx=-10;xx<=10;++xx) {
                const auto high=[&](int a,int b){const bool core=contour.count({a,b})!=0;return pit?!core:core;};
                if(high(xx,yy) || !high(xx-1,yy-1) || !high(xx-1,yy) || !high(xx,yy-1))continue;
                if(!high(xx+1,yy-1) || high(xx+1,yy) || !high(xx-1,yy+1) || high(xx,yy+1))continue;
                if(pit)contour.erase({xx,yy});else contour.emplace(xx,yy);
                changed=true;break;
            }
            if(!changed)break;
        }
        if(!MicroConnected(contour))return false;
    }
    if (island)
    {
        int l=100,t=100,r=-100,b=-100;
        for(const auto& p:contour) {l=(std::min)(l,p.first);t=(std::min)(t,p.second);r=(std::max)(r,p.first);b=(std::max)(b,p.second);}
        const int w=r-l+3,h=b-t+3,ox=x+l-1,oy=y+t-1,n=w*h;
        struct Choice { IslandPiece piece; std::vector<int> cells; std::vector<std::pair<int,int>> vertices; };
        std::vector<Choice> choices;
        std::vector<std::vector<int>> domains(n);
        const int slots[]={0,-1,1,4,5,6,7,9,12,13,14,15,17,20,21,22,23,25,28,29,30,31,33,35,37,39};
        for(int ay=0;ay<h;++ay)for(int ax=0;ax<w;++ax)for(int slot:slots)
        {
            int tile=slot>0?shorePieces_+slot-1:slot==0?beachTile:WaterFillTile();
            const auto* attr=TileCellAttrAt(tile,0);
            if(!attr || !attr->hasFrame)continue;
            const int cw=slot>0?attr->cellsInX:1,ch=slot>0?attr->cellsInY:1;
            if(ax+cw>w || ay+ch>h)continue;
            Choice c;c.piece={ox+ax,oy+ay,slot,cw,ch};bool fits=true;
            std::vector<int> dry(cw*ch);
            for(int dy=0;dy<ch && fits;++dy)for(int dx=0;dx<cw;++dx) {
                const auto* a=TileCellAttrAt(tile,slot>0?dx+dy*cw:0);
                if(!a || !a->hasFrame) {fits=false;break;}
                const bool land=slot==0 || (slot>0 && a->terrainType==14);
                if(land!=static_cast<bool>(contour.count({ox+ax+dx-x,oy+ay+dy-y}))) {fits=false;break;}
                dry[dx+dy*cw]=land?1:-1;c.cells.push_back(ax+dx+w*(ay+dy));
            }
            if(!fits)continue;
            const auto vertex=[&](int vx,int vy,int value) {c.vertices.emplace_back(vx+(w+1)*vy,value);};
            // Exact edge signatures also cover the offset shores SH5/6,
            // SH13/14, SH21/22 and SH29/30. T-junctions must agree at every
            // unit vertex, not merely at the four corners of a 2x2 block.
            for(int dx=0;dx<=cw;++dx) {
                const int a=dry[(std::max)(0,dx-1)],bb=dry[(std::min)(cw-1,dx)];
                vertex(ax+dx,ay,a==bb?a:0);
                const int aa=dry[(std::max)(0,dx-1)+cw*(ch-1)],bbb=dry[(std::min)(cw-1,dx)+cw*(ch-1)];
                vertex(ax+dx,ay+ch,aa==bbb?aa:0);
            }
            for(int dy=1;dy<ch;++dy) {
                const int a=dry[cw*(dy-1)],bb=dry[cw*dy];vertex(ax,ay+dy,a==bb?a:0);
                const int aa=dry[cw*(dy-1)+cw-1],bbb=dry[cw*dy+cw-1];vertex(ax+cw,ay+dy,aa==bbb?aa:0);
            }
            const int id=static_cast<int>(choices.size());
            for(int cell:c.cells)domains[cell].push_back(id);
            choices.push_back(std::move(c));
        }
        std::vector<int> occupied(n,-1),values((w+1)*(h+1),-2),refs(values.size(),0),solution;
        for(int vy=0;vy<=h;++vy)for(int vx=0;vx<=w;++vx)if(!vx || !vy || vx==w || vy==h) {
            values[vx+(w+1)*vy]=-1;refs[vx+(w+1)*vy]=1;
        }
        const auto fits=[&](const Choice& c) {
            for(int i:c.cells)if(occupied[i]>=0)return false;
            for(const auto& v:c.vertices)if(refs[v.first] && values[v.first]!=v.second)return false;
            return true;
        };
        int budget=6000;
        const auto solve=[&](auto&& self)->bool {
            if(--budget<0)return false;
            int selected=-1,least=100000;
            for(int i=0;i<n;++i)if(occupied[i]<0) {
                int count=0;for(int id:domains[i])count+=fits(choices[id]);
                if(!count)return false;
                if(count<least){least=count;selected=i;if(count==1)break;}
            }
            if(selected<0)return true;
            auto options=domains[selected];
            std::sort(options.begin(),options.end(),[&](int a,int bb){
                return CoordHash(choices[a].piece.x,choices[a].piece.y,seed+choices[a].piece.slot*73u)
                    <CoordHash(choices[bb].piece.x,choices[bb].piece.y,seed+choices[bb].piece.slot*73u);
            });
            for(int id:options) {
                const auto& c=choices[id];if(!fits(c))continue;
                for(int i:c.cells)occupied[i]=id;
                for(const auto& v:c.vertices){values[v.first]=v.second;++refs[v.first];}
                solution.push_back(id);
                if(self(self))return true;
                solution.pop_back();
                for(const auto& v:c.vertices)if(!--refs[v.first])values[v.first]=-2;
                for(int i:c.cells)occupied[i]=-1;
            }
            return false;
        };
        if(!solve(solve))return false;
        bool narrow=false;
        for(int id:solution) {
            auto p=choices[id].piece;if(p.slot<0)continue;
            if(p.slot==1 || p.slot==9 || p.slot==17 || p.slot==25)p.slot+=CoordHash(p.x,p.y,seed)%3;
            else if(p.slot==7 || p.slot==15 || p.slot==23 || p.slot==31 || p.slot==33 || p.slot==35 || p.slot==37 || p.slot==39)
                p.slot+=CoordHash(p.x,p.y,seed)&1u;
            narrow|=p.slot>0 && (p.w==1 || p.h==1);
            islandPieces.push_back(p);
            for(int dy=0;dy<p.h;++dy)for(int dx=0;dx<p.w;++dx)islandCells.emplace(p.x+dx,p.y+dy);
            if(!p.slot)sandCells+=p.w*p.h;
        }
        islandLand=static_cast<int>(contour.size());
        if(requireNarrow && !narrow)return false;
        // Consume an intersected source image as a whole. Its uncovered sea
        // cells become complete single-cell water, never orphaned 2x2 pieces.
        const auto artCells=islandCells;
        for(const auto& p:artCells) {
            const auto* c=GetCellAt(p.first,p.second);
            const auto* a=c?TileCellAttrAt(c->IsoTileTypeIndex,0):nullptr;
            if(!c || !IsWaterTile(c) || !a || a->cellsInX<1 || a->cellsInY<1)return false;
            const int ax=p.first-c->Height%a->cellsInX,ay=p.second-c->Height/a->cellsInX;
            for(int dy=0;dy<a->cellsInY;++dy)for(int dx=0;dx<a->cellsInX;++dx) {
                const int sub=dx+dy*a->cellsInX;if(!TileCellHasFrame(c->IsoTileTypeIndex,sub))continue;
                const auto* q=GetCellAt(ax+dx,ay+dy);
                if(!q || q->IsoTileTypeIndex!=c->IsoTileTypeIndex || q->Height!=sub || q->Level!=base)return false;
                islandCells.emplace(ax+dx,ay+dy);
            }
        }
        left=side;top=side;int right=0,bottom=0;
        for(const auto& p:islandCells){left=(std::min)(left,p.first);top=(std::min)(top,p.second);right=(std::max)(right,p.first+1);bottom=(std::max)(bottom,p.second+1);}
        width=right-left;height=bottom-top;
    }
    else {
        left=side;top=side;int right=0,bottom=0;
        for(const auto& p:contour){left=(std::min)(left,x+p.first-2);top=(std::min)(top,y+p.second-2);right=(std::max)(right,x+p.first+4);bottom=(std::max)(bottom,y+p.second+4);}
        width=right-left;height=bottom-top;
    }
    const int margin = island ? 1 : 0;
    struct Saved { MapCell* cell; MapCell value; WorkCell work; };
    std::vector<Saved> saved;
    for (int yy = top - margin; yy < top + height + margin; ++yy)
    for (int xx = left - margin; xx < left + width + margin; ++xx)
    {
        MapCell* c = GetCellAt(xx, yy);
        if (!c || c->Level != base || c->SlopeIndex || c->OverlayTypeIndex >= 0
            || (c->AltFlags & AltCellFlags_ContainsBuilding) || IsStartClearArea(xx, yy)
            || protectedLandRouteCells_.count({xx, yy})
            || !IsWithinUsableArea({static_cast<int16_t>(xx), static_cast<int16_t>(yy)}, true)) return false;
        // LAT ground is already dressed here. Only ordinary, morphable flat
        // ground is eligible; roads, rocks, ramps, shores and objects survive.
        const int tile = c->IsoTileTypeIndex;
        // Water 7/8/14 are reefs, including their large extra image. Never
        // consume them, even when they are in a bay or next to the new shore.
        if (island && (tile == waterTileIndex_+6 || tile == waterTileIndex_+7 || tile == waterTileIndex_+13)) return false;
        const bool flatGround = IsPlaceholderTile(c) || IsGreenGroundTile(c)
            || tile == sandTileIndex_ || tile == roughTileIndex_ || IsClearToSandLatTile(c);
        if (island ? !IsWaterTile(c) : (!flatGround || IsWaterTile(c) || IsRampArtCell(c))) return false;
        const int index = xx + side * yy;
        if ((!decorativeTerrain_.empty() && decorativeTerrain_[index]) || WorkAt(xx, yy).Byte(71)) return false;
        for (const auto& obj : terrainObjects_)
            if (std::abs(obj.coords.X - xx) <= 1 && std::abs(obj.coords.Y - yy) <= 1) return false;
        saved.push_back({c, *c, workCells_[index]});
    }
    const size_t stamps = cliffStamps_.size();
    const int failures = cliffPieceFail_, fallbacks = cliffFallbackUsed_;
    const R250Random rng = rng_;
    const auto preview = foundationPreview_;
    const int selection = currentBuildingType_;
    auto ground = std::move(cliffGroundLevels_);
    bool ok = true;
    int pieces = 0;
    if (island)
    {
        for (const auto& p : islandCells)
        {
            auto* c = GetCellAt(p.first,p.second);
            c->IsoTileTypeIndex = WaterFillTile(); c->Height = 0;
            WorkAt(p.first,p.second).data[14] = -1;
        }
        for(const auto& p:islandPieces)
            for(int dy=0;dy<p.h;++dy)for(int dx=0;dx<p.w;++dx)
                GetCellAt(p.x+dx,p.y+dy)->IsoTileTypeIndex=0;
        for (const auto& p : islandPieces)
        {
            if (!ok) break;
            if (!p.slot)
            {
                for (int dy=0;dy<p.h;++dy) for(int dx=0;dx<p.w;++dx)
                    GetCellAt(p.x+dx,p.y+dy)->IsoTileTypeIndex = beachTile;
                continue;
            }
            currentBuildingType_ = shorePieces_ + p.slot - 1;
            SetFoundationCenter({static_cast<int16_t>(p.x),static_cast<int16_t>(p.y)});
            bool placed = false;
            ok = PlaceIsoTile(0,0,base,-1,&placed,0) && placed;
        }
    }
    else
    {
        // An independently grown connected height field; the ordinary
        // cliff connection rules choose every straight, turn and inner edge.
        for (const auto& s : saved)
        {
            const bool core=contour.count({CellX(s.cell)-x,CellY(s.cell)-y})!=0;
            s.cell->IsoTileTypeIndex=0;s.cell->Height=0;
            if(core)s.cell->Level=base+(pit?-4:4);
            WorkAt(CellX(s.cell),CellY(s.cell)).Byte(74)=1;
        }
        CaptureCliffGround();
        for (int sum = left+top; sum < left+width+top+height && ok; ++sum)
        for (int cx = left; cx < left+width; ++cx)
        {
            const int cy = sum - cx;
            if (cy < top || cy >= top+height) continue;
            MapCell* c = GetCellAt(cx, cy);
            if (!IsPlaceholderTile(c) || !CliffMask(c)) continue;
            ok = PlaceCliffPiece(c, -1);
        }
        int lastX = -1, lastY = -1;
        for (size_t i = stamps; i < cliffStamps_.size() && ok; ++i)
        {
            const auto& stamp = cliffStamps_[i];
            const auto* c = GetCellAt(stamp.x, stamp.y);
            if (!c || !InRange(c->IsoTileTypeIndex, shoreTileIndex_, 40)) { ok = false; break; }
            if (stamp.ox != lastX || stamp.oy != lastY) { ++pieces; lastX = stamp.ox; lastY = stamp.oy; }
        }
        ok = ok && pieces >= 4 && pieces <= 80;
        // Every edge of the original core must have cliff art, including the
        // low-side cells hidden from the mutable post-stamp height field.
        for (int cy = top; cy < top+height && ok; ++cy)
        for (int cx = left; cx < left+width; ++cx)
        {
            const auto* c = GetCellAt(cx, cy);
            if (CliffMask(c) && !InRange(c->IsoTileTypeIndex, shoreTileIndex_, 40)) ok = false;
        }
    }
    if(!island && ok)ok=ReconnectMicroCliffs(left,top,width,height,pit?base-4:base,pit,stamps);
    if(!island) {
        MicroCells floor;
        for(const auto& s:saved)if(s.cell->Level==base+(pit?-4:4) && IsPlaceholderTile(s.cell))floor.emplace(CellX(s.cell),CellY(s.cell));
        ok=ok && floor.size()>=(pit?4u:2u) && MicroConnected(floor);
    }
    // Raised dry ground needs the same two-cell coastal apron as the main
    // cliffs. A complete local footprint can still put its inner top too
    // close to a shore immediately outside this transaction.
    if (!island && !pit)
        for (const auto& s : saved)
        {
            const auto* c = s.cell;
            if (c->Level <= base || InRange(c->IsoTileTypeIndex, shoreTileIndex_, 40)) continue;
            for (int dy = -2; dy <= 2 && ok; ++dy)
            for (int dx = -2; dx <= 2; ++dx)
            {
                const auto* n = GetCellAt(CellX(c) + dx, CellY(c) + dy);
                if (n && (IsWaterTile(n) || IsShoreTile(n))) { ok = false; break; }
            }
        }
    for (const auto& s : saved)
        if (s.cell->IsoTileTypeIndex != s.value.IsoTileTypeIndex && !IsPlaceholderTile(s.cell)
            && !TileCellHasFrame(s.cell->IsoTileTypeIndex,s.cell->Height)) ok=false;
    if(ok) {
        const auto world=CaptureTerrainConnections();auto after=ConnectionArea(world,left,top,left+width-1,top+height-1),before=after;
        for(const auto& entry:saved) {
            auto& c=before.cells[{CellX(entry.cell),CellY(entry.cell)}];
            c.tile=entry.value.IsoTileTypeIndex;c.sub=entry.value.Height;c.level=entry.value.Level;c.ramp=entry.value.SlopeIndex;c.sand=IsGreenGroundTile(&entry.value);
        }
        ok=MapGenConnections::PreservesHardConstraints(before,after,MapGenConnections::Check(before),MapGenConnections::Check(after));
#if RMG_DEV
        char verify[4]={};if(ok && GetEnvironmentVariableA("RMG_QA_VERIFY_CONNECTIONS",verify,sizeof(verify))) {
            auto prior=world;
            for(const auto& entry:saved) {
                auto& c=prior.cells[{CellX(entry.cell),CellY(entry.cell)}];c.tile=entry.value.IsoTileTypeIndex;c.sub=entry.value.Height;c.level=entry.value.Level;c.ramp=entry.value.SlopeIndex;c.sand=IsGreenGroundTile(&entry.value);
            }
            if(!MapGenConnections::PreservesHardConstraints(prior,world,MapGenConnections::Check(prior),MapGenConnections::Check(world))) {
                ++RandomMapGenerator::s_connectionCheckFailures;std::printf("FAIL: local micro-contour preflight disagrees with full-map audit\n");ok=false;
            }
        }
#endif
    }
    cliffGroundLevels_ = std::move(ground);
    rng_ = rng;
    foundationPreview_ = preview;
    currentBuildingType_ = selection;
    if (!ok)
    {
        for (const auto& s : saved) { *s.cell = s.value; WorkAt(CellX(s.cell), CellY(s.cell)) = s.work; }
        cliffStamps_.resize(stamps);
        cliffPieceFail_ = failures; cliffFallbackUsed_ = fallbacks;
        return false;
    }
    if (decorativeTerrain_.empty()) decorativeTerrain_.resize(static_cast<size_t>(side) * side, 0);
    for (const auto& s : saved)
    {
        if (!island && IsPlaceholderTile(s.cell))
        {
            s.cell->IsoTileTypeIndex = s.value.IsoTileTypeIndex;
            s.cell->Height = s.value.Height;
        }
        const bool changed = s.cell->IsoTileTypeIndex != s.value.IsoTileTypeIndex
            || s.cell->Level != s.value.Level || s.cell->Height != s.value.Height;
        WorkAt(CellX(s.cell), CellY(s.cell)) = s.work;
        if (changed)
        {
            decorativeTerrain_[CellX(s.cell) + side * CellY(s.cell)] = static_cast<uint8_t>(kind + 1);
            WorkAt(CellX(s.cell), CellY(s.cell)).Byte(69) = 1;
            WorkAt(CellX(s.cell), CellY(s.cell)).data[16] = -1;
        }
        else *s.cell = s.value;
    }
    if (island) ++decorativeIslands_;
    else if (pit) ++decorativePits_;
    else ++decorativeHighlands_;
    DiagLog("DECOR kind=%d center=(%d,%d) pieces=%d land=%d sand=%d", kind, x, y, pieces, islandLand, sandCells);
    return true;
}

void RandomMapGenerator::AddDecorativeTerrain()
{
    if (!cellSlots_ || !workCells_ || std::any_of(decorativeTerrain_.begin(),decorativeTerrain_.end(),[](uint8_t v){return (v&3)!=0;})) return;
    // Without real family frames every candidate must eventually roll back.
    // Skip that exhaustive search when running with absent theater artwork.
    const auto hasArt = [&](int first, int count) {
        if (first < 0) return false;
        for (int i = 0; i < count; ++i) {
            const size_t tile = static_cast<size_t>(first + i);
            if (tile >= tileCellAttrs_.size()) continue;
            for (const auto& attr : tileCellAttrs_[tile]) if (attr.hasFrame) return true;
        }
        return false;
    };
    const bool islandArt = hasArt(shorePieces_, 40);
    const bool cliffArt = hasArt(shoreTileIndex_, 40);
    if (!islandArt && (!globalOptions_.cliffDensity || !cliffArt)) return;
    MapGenTiming::Steps timing("decorations");
    DecorativeTerrainSearch contours;
    struct Candidate { int x, y; uint32_t rank; int clearance=0; };
    std::vector<Candidate> candidates;
    const uint32_t salt = CoordHash(static_cast<int>(config_.mapRngSeed), globalOptions_.seed04C, 0xDEC07u);
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* c = it.Next())
    {
        const int x = CellX(c), y = CellY(c);
        const auto* a=IsWaterTile(c)?TileCellAttrAt(c->IsoTileTypeIndex,0):nullptr;
        if (((x % 2) == 0 && (y % 2) == 0) || (a && a->cellsInX==1 && a->cellsInY==1))
            candidates.push_back({x, y, CoordHash(x, y, salt)});
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) { return a.rank < b.rank; });
    const int target = (std::max)(2, size_.mapWidth * size_.mapHeight / 2400);
    timing.Mark("rank-sites");
    if (islandArt) PlaceNativeIslands(target - decorativeIslands_, false);
    timing.Mark("island-tries");
    if (!globalOptions_.cliffDensity || !cliffArt) return;
    // Existing plateau shoulders receive the reserved nested quota first.
    // Complete native footprints still decide whether a small rim can fit;
    // the broad centre remains a fallback rather than the default target.
    std::set<std::pair<int,int>> objects;
    for(const auto& object:terrainObjects_)objects.emplace(object.coords.X,object.coords.Y);
    const auto interiorCandidates=[&](bool plateauOnly) {
        std::vector<Candidate> result;
        for(auto c:candidates) {
            const auto* center=GetCellAt(c.x,c.y);if((plateauOnly && center->Level<=baseLevel_) || IsWaterTile(center))continue;
            const auto flat=[&](int x,int y) {
                const auto* cell=GetCellAt(x,y);
                return cell && cell->Level==center->Level && !cell->SlopeIndex && cell->OverlayTypeIndex<0
                    && !(cell->AltFlags&AltCellFlags_ContainsBuilding) && !IsRampArtCell(cell) && !IsCliffFamilyTile(cell)
                    && !IsShoreTile(cell) && !IsWaterTile(cell) && !IsStartClearArea(x,y) && !objects.count({x,y})
                    && (decorativeTerrain_.empty() || !decorativeTerrain_[x+size_.workSide*y]) && !WorkAt(x,y).Byte(71);
            };
            if(!flat(c.x,c.y))continue;
            for(int radius=1;radius<=9;++radius) {
                bool fits=true;
                for(int offset=-radius;offset<=radius && fits;++offset)
                    fits=flat(c.x+offset,c.y-radius) && flat(c.x+offset,c.y+radius)
                        && flat(c.x-radius,c.y+offset) && flat(c.x+radius,c.y+offset);
                if(!fits)break;c.clearance=radius;
            }
            if(c.clearance>=2)result.push_back(c);
        }
        std::sort(result.begin(),result.end(),[plateauOnly](const Candidate& a,const Candidate& b) {
            const int ar=plateauOnly && a.clearance<=5?0:1;
            const int br=plateauOnly && b.clearance<=5?0:1;
            if(ar!=br)return ar<br;
            return a.rank<b.rank;
        });
        return result;
    };
    // Give existing plateaus the first choice of raised decorations. The
    // second pass can also use the lowland. Failed sites are retried only
    // after a placement has changed the surrounding terrain.
    std::set<std::pair<int, int>> rejectedSites;
    for (bool plateauOnly : {true, false}) {
        const int limit = plateauOnly ? (target + 1) / 2 : target;
        if (decorativeHighlands_ >= limit) continue;
        for (const auto& c : interiorCandidates(plateauOnly)) {
            const auto* cell = GetCellAt(c.x, c.y);
            if (cell->Level + 4 > kMaxTerrainLevel || rejectedSites.count({c.x, c.y})) continue;
            if (PlaceDecorativeTerrain(c.x, c.y, 0, c.rank, 4, false, &contours))
                rejectedSites.clear();
            else
                rejectedSites.emplace(c.x, c.y);
            if (decorativeHighlands_ >= limit) break;
        }
    }
    const int pitLimit = decorativeHighlands_ / 3;
    if (decorativePits_ < pitLimit) {
        // Use a fresh list so pits are ranked against the committed upland.
        for (const auto& c : interiorCandidates(true)) {
            if (GetCellAt(c.x, c.y)->Level < 4) continue;
            PlaceDecorativeTerrain(c.x, c.y, 1, c.rank, 4, false, &contours);
            if (decorativePits_ >= pitLimit) break;
        }
    }
    timing.Mark("cliff-and-pit-tries");
}


void RandomMapGenerator::DressDecorativeTerrain(const std::set<MapGenConnections::XY>& reserved)
{
    if (decorativeTerrain_.empty())
        return;

    static const char* const rockNames[2][5] = {
        {"TROCK01", "TROCK02", "TROCK03", "TROCK04", "TROCK05"},
        {"SROCK01", "SROCK02", "SROCK03", "SROCK04", "SROCK05"}};
    int rockOverlays[2][5];
    for (int family = 0; family < 2; ++family)
        for (int variant = 0; variant < 5; ++variant)
        {
            const auto found = std::find_if(overlayTypes_.begin(), overlayTypes_.end(), [&](const auto& type) {
                return type.isARock && _stricmp(type.name.c_str(), rockNames[family][variant]) == 0;
            });
            // Stock map files use a byte for the overlay type. 255 is empty.
            const auto index = found - overlayTypes_.begin();
            rockOverlays[family][variant] = found != overlayTypes_.end() && index < 255
                ? static_cast<int>(index) : -1;
        }
    const int side=size_.workSide;
    std::vector<uint8_t> seen(decorativeTerrain_.size(),0);
    const auto eligible=[&](int x,int y)->bool {
        const auto* c=GetCellAt(x,y);
        if(!c || c->SlopeIndex || c->OverlayTypeIndex>=0 || IsWaterTile(c) || IsCliffFamilyTile(c)
            || IsStartClearArea(x,y) || (c->AltFlags&AltCellFlags_ContainsBuilding))return false;
        const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        if(a && a->hasFrame && (LandTypeFromTerrainType(a->terrainType)==2
            || (IsShoreTile(c) && a->terrainType!=14)))return false;
        for(const auto& obj:terrainObjects_)if(obj.coords.X==x && obj.coords.Y==y)return false;
        return true;
    };
    for(size_t index=0;index<decorativeTerrain_.size();++index)
    {
        const int kind=decorativeTerrain_[index]&3;
        if(!kind || seen[index])continue;
        std::vector<int> queue{static_cast<int>(index)},floor;
        seen[index]=1;bool dressed=false;
        for(size_t i=0;i<queue.size();++i) {
            const int xx=queue[i]%side,yy=queue[i]/side;
            dressed|=(decorativeTerrain_[queue[i]]&0x80)!=0;
            if(eligible(xx,yy))floor.push_back(queue[i]);
            for(int d=0;d<8;++d) {
                const int nx=xx+kDirX[d],ny=yy+kDirY[d];
                if(nx<0 || ny<0 || nx>=side || ny>=side)continue;
                const int ni=nx+ny*side;
                if(!seen[ni] && (decorativeTerrain_[ni]&3)==kind) {seen[ni]=1;queue.push_back(ni);}
            }
        }
        if(dressed || floor.empty())continue;
        const uint32_t salt=CoordHash(static_cast<int>(index),kind,config_.mapRngSeed ^ 0xD3C0A7u);
        std::sort(floor.begin(),floor.end(),[&](int a,int b){return CoordHash(a%side,a/side,salt)<CoordHash(b%side,b/side,salt);});
        // A few connected ground patches, restricted to flat interior cells.
        // Shores keep their original sand/ice art.
        if(kind!=3) {
            const int ground=(salt&1u)?sandTileIndex_:roughTileIndex_;
            if(TileCellHasFrame(ground,0)) {
                int dressedCells=0;
                for(int i:floor) {
                    auto* c=GetCellAt(i%side,i/side);
                    if(!eligible(i%side,i/side) || IsShoreTile(c))continue;
                    if(CoordHash(i%side,i/side,salt^0x6A4Du)%5>1)continue;
                    c->IsoTileTypeIndex=ground;c->Height=0;
                    if(++dressedCells>=(std::max)(2,static_cast<int>(floor.size())/3))break;
                }
            }
        }
        const int wanted=(std::min)(4,(std::max)(1,static_cast<int>(floor.size())/5));
        int placed=0;
        for(int i:floor) {
            const int xx=i%side,yy=i/side;
            if(!eligible(xx,yy) || reserved.count({xx,yy}))continue;
            if (placed)
            {
                bool crowded = std::any_of(terrainObjects_.begin(), terrainObjects_.end(), [&](const auto& obj) {
                    return std::abs(obj.coords.X - xx) <= 1 && std::abs(obj.coords.Y - yy) <= 1;
                });
                for (int y = yy - 1; y <= yy + 1 && !crowded; ++y)
                    for (int x = xx - 1; x <= xx + 1 && !crowded; ++x)
                        if (const auto* neighbor = GetCellAt(x, y))
                            crowded = IsRockOverlay(neighbor->OverlayTypeIndex);
                if (crowded)
                    continue;
            }

            const uint32_t hash = CoordHash(xx, yy, salt);
            auto* cell = CellAt(xx, yy);
            if ((hash & 3u) == 0)
            {
                const int overlay = rockOverlays[kind == 3 ? 1 : 0][(hash >> 4) % 5u];
                if (overlay < 0)
                    continue;
                cell->OverlayTypeIndex = overlay;
                cell->OverlayData = 0;
            }
            else
            {
                if (VegetationPercent() <= 0)
                    continue;
                const double factor = TreeDensityMultiplier(cell, hash);
                if ((hash >> 16) / 65536.0 > (std::min)(1.0, factor))
                    continue;
                const char* name = TreeTypeForCell(cell, hash);
                if (!name)
                    continue;
                terrainObjects_.emplace_back(CellStruct{static_cast<int16_t>(xx), static_cast<int16_t>(yy)}, name);
            }
            WorkAt(xx,yy).Byte(71)=1;
            if(++placed>=wanted)break;
        }
        for(int i:queue)decorativeTerrain_[i]|=0x80;
    }
}

int RandomMapGenerator::VaryRiverbankCliffs()
{
    if (!cellSlots_ || !workCells_ || globalOptions_.cliffDensity == 0
        || EnvFlagSet("RMG_NOPLATEAU")) return 0;
    const int side = size_.workSide;
    std::vector<int> distance(static_cast<size_t>(side) * side, side * 2);
    std::vector<CellStruct> queue;
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* c = it.Next())
        if (IsWaterTile(c) || IsShoreTile(c))
        {
            const int x = CellX(c), y = CellY(c);
            distance[x + side * y] = 0;
            queue.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
        }
    if (queue.empty()) return 0;
    for (size_t i = 0; i < queue.size(); ++i)
        for (int d = 0; d < 8; ++d)
        {
            const int x = queue[i].X + kDirX[d], y = queue[i].Y + kDirY[d];
            if (!GetCellAt(x, y)) continue;
            const int value = distance[queue[i].X + side * queue[i].Y] + 1;
            if (value >= distance[x + side * y]) continue;
            distance[x + side * y] = value;
            queue.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
        }
    const uint32_t salt = CoordHash(static_cast<int>(config_.mapRngSeed), globalOptions_.seed04C, 0xA17Eu);
    std::vector<uint8_t> seen(distance.size(), 0);
    int changed = 0;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* start = it.Next())
    {
        const int index = CellX(start) + side * CellY(start), high = start->Level;
        if (seen[index] || high <= baseLevel_ || !IsPlaceholderTile(start) || IsRampArtCell(start)) continue;
        std::vector<MapCell*> component{start};
        seen[index] = 1;
        for (size_t i = 0; i < component.size(); ++i)
            for (int d = 0; d < 8; d += 2)
            {
                MapCell* n = GetCellAt(CellX(component[i]) + kDirX[d], CellY(component[i]) + kDirY[d]);
                if (!n || n->Level != high || !IsPlaceholderTile(n) || IsRampArtCell(n)) continue;
                const int ni = CellX(n) + side * CellY(n);
                if (!seen[ni]) { seen[ni] = 1; component.push_back(n); }
            }
        for (int fit = 0; fit < 3; ++fit)
        {
            std::vector<std::pair<MapCell*, int>> proposed, original;
            for (MapCell* c : component)
            {
                const int x = CellX(c), y = CellY(c);
                const int noise = ShapeNoise(x, y, 18, salt) + ShapeNoise(x, y, 37, salt ^ 0x72Bu) / 2;
                const int setback = (std::max)(4, 4 + (noise + 192) * (10 - fit * 3) / 384);
                if (distance[x + side * y] > setback || c->OverlayTypeIndex >= 0 || c->SlopeIndex) continue;
                bool safe = true;
                for (int dy = -2; dy <= 2 && safe; ++dy)
                for (int dx = -2; dx <= 2; ++dx)
                {
                    const auto* n = GetCellAt(x + dx, y + dy);
                    if (n && (n->Level > high || IsRampArtCell(n) || n->SlopeIndex)) { safe = false; break; }
                }
                for (const auto p : plannedCliffExits_)
                    if (std::abs(x - p.X) <= 11 && std::abs(y - p.Y) <= 11) safe = false;
                if (safe) proposed.emplace_back(c, high - 4);
            }
            if (proposed.empty() || proposed.size() * 5 > component.size() * 2) continue;
            if(!waterfallApron_.empty() && std::any_of(proposed.begin(),proposed.end(),[&](const std::pair<MapCell*,int>& p){return waterfallApron_[CellX(p.first)+side*CellY(p.first)]!=0;}))continue;
            if (!RepairCliffLayout(proposed)) continue;
            for (const auto& p : proposed) { original.emplace_back(p.first, p.first->Level); p.first->Level = p.second; }
            MapCell* root = nullptr;
            for (MapCell* c : component) if (c->Level == high) { root = c; break; }
            std::vector<uint8_t> connected(distance.size(), 0);
            std::vector<MapCell*> pending;
            if (root) { pending.push_back(root); connected[CellX(root) + side * CellY(root)] = 1; }
            for (size_t i = 0; i < pending.size(); ++i)
                for (int d = 0; d < 8; d += 2)
                {
                    MapCell* n = GetCellAt(CellX(pending[i]) + kDirX[d], CellY(pending[i]) + kDirY[d]);
                    if (!n || n->Level != high || !IsPlaceholderTile(n)) continue;
                    const int ni = CellX(n) + side * CellY(n);
                    if (!connected[ni]) { connected[ni] = 1; pending.push_back(n); }
                }
            bool valid = root != nullptr;
            for (MapCell* c : component)
                if (c->Level == high && !connected[CellX(c) + side * CellY(c)]) valid = false;
            if (!valid) { for (const auto& p : original) p.first->Level = p.second; continue; }
            changed += static_cast<int>(proposed.size());
            break;
        }
    }
    DiagLog("BANK-VARY changed=%d", changed);
    return changed;
}

int RandomMapGenerator::ShapeRiverbankCliffs()
{
    if (plannedRiverbankExits_ > 0) return 0;
    placedRiverbankExits_ = 0;
    if (!cellSlots_ || !workCells_ || globalOptions_.cliffDensity == 0
        || EnvFlagSet("RMG_NOPLATEAU")) return 0;
    const int side = size_.workSide;
    std::vector<int> distance(static_cast<size_t>(side) * side, side * 2);
    std::vector<CellStruct> queue;
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    int highCells = 0;
    while (const MapCell* c = it.Next())
    {
        const int x = CellX(c), y = CellY(c);
        if (IsWaterTile(c) || IsShoreTile(c))
        {
            distance[x + side * y] = 0;
            queue.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
        }
        else if (c->Level > baseLevel_) ++highCells;
    }
    if (queue.empty()) return 0;
    for (size_t i = 0; i < queue.size(); ++i)
    {
        const auto p = queue[i];
        for (int d = 0; d < 8; ++d)
        {
            const int x = p.X + kDirX[d], y = p.Y + kDirY[d];
            if (!GetCellAt(x, y)) continue;
            const int value = distance[p.X + side * p.Y] + 1;
            if (value >= distance[x + side * y]) continue;
            distance[x + side * y] = value;
            queue.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
        }
    }
    struct Candidate { int x, y, nx, ny; uint32_t rank; };
    std::vector<Candidate> candidates;
    const uint32_t salt = CoordHash(static_cast<int>(config_.mapRngSeed), globalOptions_.seed04C, 0xB4C8u);
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const MapCell* c = it.Next())
    {
        const int x = CellX(c), y = CellY(c), dist = distance[x + side * y];
        if (!IsPlaceholderTile(c) || c->SlopeIndex || dist < 4 || dist > 10) continue;
        for (int d = 0; d < 8; d += 2)
        {
            const int nx = kDirX[d], ny = kDirY[d];
            const auto* n = GetCellAt(x + nx, y + ny);
            if (n && IsPlaceholderTile(n) && n->Level + 4 == c->Level
                && distance[x + nx + side * (y + ny)] < dist)
                candidates.push_back({x, y, nx, ny, CoordHash(x, y, salt)});
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
        return a.rank != b.rank ? a.rank < b.rank : a.y != b.y ? a.y < b.y : a.x < b.x;
    });
    std::vector<CellStruct> placed;
    int lowered = 0, attempts = 0;
    for (const auto a : candidates)
    {
        if (placed.size() >= 6 || ++attempts > 192) break;
        bool close = false;
        for (const auto p : placed)
            if (std::abs(p.X - a.x) + std::abs(p.Y - a.y) < 28) close = true;
        if (close) continue;
        MapCell* start = GetCellAt(a.x, a.y);
        const int high = start->Level, low = high - 4;
        if (GetCellAt(a.x + a.nx, a.y + a.ny)->Level != low) continue;
        for (int fit = 0; fit < 3; ++fit)
        {
            const int depth = (std::max)(4, 6 + static_cast<int>((a.rank >> 8) % 7) - 2 * fit);
            const int width = 10 + static_cast<int>((a.rank >> 16) % 5);
            const int hx = a.x - a.nx * depth, hy = a.y - a.ny * depth;
            std::vector<std::pair<MapCell*, int>> proposed;
            bool safe = true;
            for (int t = -width; t <= width && safe; ++t)
            for (int n = -depth; n <= 0; ++n)
            {
                const int inset = depth * (width - std::abs(t)) / (width - 5);
                if (n <= -(std::min)(depth, inset)) continue;
                const int x = a.x + a.nx * n - a.ny * t;
                const int y = a.y + a.ny * n + a.nx * t;
                MapCell* c = GetCellAt(x, y);
                if (!c || !IsPlaceholderTile(c) || IsWaterTile(c) || IsRampArtCell(c)
                    || c->SlopeIndex || c->OverlayTypeIndex >= 0
                    || (c->Level != high && c->Level != low)) { safe = false; break; }
                if (c->Level == high) proposed.emplace_back(c, low);
            }
            for (const auto& p : proposed)
                for (const auto exit : plannedCliffExits_)
                    if (std::abs(CellX(p.first) - exit.X) <= 12
                        && std::abs(CellY(p.first) - exit.Y) <= 12) safe = false;
            if (!safe || proposed.empty() || lowered + static_cast<int>(proposed.size()) > highCells / 3) continue;
            if(!waterfallApron_.empty() && std::any_of(proposed.begin(),proposed.end(),[&](const std::pair<MapCell*,int>& p){return waterfallApron_[CellX(p.first)+side*CellY(p.first)]!=0;}))continue;
            std::vector<uint8_t> removed(distance.size(), 0), visited(distance.size(), 0);
            for (const auto& p : proposed) removed[CellX(p.first) + side * CellY(p.first)] = 1;
            std::vector<MapCell*> neighbors;
            for (const auto& p : proposed)
                for (int d = 0; d < 8; d += 2)
                {
                    MapCell* n = GetCellAt(CellX(p.first) + kDirX[d], CellY(p.first) + kDirY[d]);
                    if (n && n->Level == high && !removed[CellX(n) + side * CellY(n)]) neighbors.push_back(n);
                }
            if (neighbors.empty()) continue;
            std::vector<MapCell*> connected{neighbors.front()};
            visited[CellX(neighbors.front()) + side * CellY(neighbors.front())] = 1;
            for (size_t i = 0; i < connected.size(); ++i)
                for (int d = 0; d < 8; d += 2)
                {
                    MapCell* n = GetCellAt(CellX(connected[i]) + kDirX[d], CellY(connected[i]) + kDirY[d]);
                    if (!n || n->Level != high || IsWaterTile(n) || IsShoreTile(n)) continue;
                    const int index = CellX(n) + side * CellY(n);
                    if (!removed[index] && !visited[index]) { visited[index] = 1; connected.push_back(n); }
                }
            for (const auto* n : neighbors)
                if (!visited[CellX(n) + side * CellY(n)]) safe = false;
            if (!safe) continue;
            std::vector<std::pair<MapCell*, int>> original;
            for (const auto& p : proposed) { original.emplace_back(p.first, p.first->Level); p.first->Level = p.second; }
            safe = RampCorridorFits(hx, hy, a.nx, a.ny, 4, high, -1, -1, false);
            int bx = 0, by = 0, bw = 0, bh = 0;
            RampBuilderBlockRect(hx, hy, a.nx, a.ny, 4, bx, by, bw, bh);
            for (int y = by; y < by + bh && safe; ++y)
            for (int x = bx; x < bx + bw; ++x)
            {
                const auto* c = GetCellAt(x, y);
                if (!c || !IsPlaceholderTile(c) || IsWaterTile(c) || IsRampArtCell(c)
                    || c->SlopeIndex || c->OverlayTypeIndex >= 0
                    || !IsWithinUsableArea({static_cast<int16_t>(x), static_cast<int16_t>(y)}, true)
                    || (c->Level != high && c->Level != low)) { safe = false; break; }
            }
            for (const auto& p : proposed)
                for (int d = 0; d < 8 && safe; ++d)
                {
                    const auto* n = GetCellAt(CellX(p.first) + kDirX[d], CellY(p.first) + kDirY[d]);
                    if (n && std::abs(n->Level - p.second) > 4) safe = false;
                }
            if (safe) safe = RampBuilderBorderFits(bx, by, bw, bh, high, low);
            if (safe)
            {
                for (const auto& p : original) p.first->Level = p.second;
                safe = CliffLayoutFits(proposed);
                if (safe) for (const auto& p : proposed) p.first->Level = p.second;
            }
            if (!safe)
            {
                for (const auto& p : original) p.first->Level = p.second;
                continue;
            }
            plannedCliffExits_.insert(plannedCliffExits_.begin(), {static_cast<int16_t>(hx), static_cast<int16_t>(hy)});
            placed.push_back({static_cast<int16_t>(a.x), static_cast<int16_t>(a.y)});
            lowered += static_cast<int>(proposed.size());
            DiagLog("BANK-SHAPE origin=(%d,%d) exit=(%d,%d) depth=%d changed=%zu", a.x, a.y, hx, hy, depth, proposed.size());
            break;
        }
    }
    plannedRiverbankExits_ = static_cast<int>(placed.size());
    DiagLog("BANK-SHAPE pockets=%zu changed=%d candidates=%zu", placed.size(), lowered, candidates.size());
    return static_cast<int>(placed.size());
}

int RandomMapGenerator::PlaceRiverbankRamps()
{
    if (config_.connectivity == 0 || !cellSlots_ || !workCells_ || EnvFlagSet("RMG_NOSTRAIGHTRAMP")) return 0;
    const int side = size_.workSide;
    std::vector<int> distance(static_cast<size_t>(side) * side, side * 2);
    std::vector<CellStruct> pending;
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const MapCell* c = it.Next())
        if (IsWaterTile(c) || IsShoreTile(c))
        {
            const int x = CellX(c), y = CellY(c);
            distance[x + side * y] = 0;
            pending.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
        }
    if (pending.empty()) return 0;
    for (size_t i = 0; i < pending.size(); ++i)
    {
        const auto p = pending[i];
        for (int d = 0; d < 8; ++d)
        {
            const int x = p.X + kDirX[d], y = p.Y + kDirY[d];
            if (!GetCellAt(x, y)) continue;
            const int value = distance[p.X + side * p.Y] + 1;
            if (value >= distance[x + side * y]) continue;
            distance[x + side * y] = value;
            pending.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
        }
    }
    struct Anchor { MapCell* c; int target; uint32_t rank; };
    std::vector<Anchor> anchors;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* c = it.Next())
    {
        if (!IsPlaceholderTile(c) || c->SlopeIndex) continue;
        const int x = CellX(c), y = CellY(c), index = x + side * y;
        if (distance[index] <= CoastalCliffClearance(x, y) || distance[index] > 32) continue;
        for (int d = 0; d < 8; d += 2)
        {
            const int nx = x + kDirX[d], ny = y + kDirY[d];
            const auto* n = GetCellAt(nx, ny);
            if (!n || n->Level + 4 != c->Level || distance[nx + side * ny] >= distance[index]) continue;
            anchors.push_back({c, workCells_[nx + side * ny].data[14],
                CoordHash(x, y, static_cast<uint32_t>(globalOptions_.seed04C) ^ 0xB4A7u)});
        }
    }
    std::sort(anchors.begin(), anchors.end(), [](const Anchor& a, const Anchor& b) { return a.rank < b.rank; });
    std::vector<CellStruct> placed;
    for (const auto& a : anchors)
    {
        const int x = CellX(a.c), y = CellY(a.c);
        bool close = false;
        for (const auto p : placed)
            if (std::abs(x - p.X) + std::abs(y - p.Y) < 16) { close = true; break; }
        if (close) continue;
        const int id = workCells_[x + side * y].data[14];
        MapRegion* owner = id < 0 ? nullptr : FindRegionById(id);
        if (StraightRampAt(owner, a.c, a.target, false, 8)
            || RepairRampApproach(owner, a.c, a.target))
            placed.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
    }
    DiagLog("RIVERBANK ramps=%zu candidates=%zu", placed.size(), anchors.size());
    return static_cast<int>(placed.size());
}

#if 0
    // ---- build one straight ramp the way vanilla's builder does it, in two stages ----------
        //
    // Vanilla's builder ramp = 1) repaint a large patch of terrain to the low region's height
    //                           (making a platform)
    //                         + 2) lay slope bands on the platform (one grade per column, one
    //                           level down per column)
    //                         + 3) put slopeSetPieces end pieces at both ends
    // What makes it look "twisted" in vanilla is that steps 1 and 2 follow two edges (an L
    // shape). The same steps are kept here but follow **one** normal direction only, so the
    // cross-section is straight.
        //
    // Every constant here comes from vanilla (not invented):
        //   band C（sub_593AF0）：SlopeIndex 4, tile = rampBase + 3,
        //                         Level = ownerLevel - n - 1
        //   band B（sub_593AF0）：SlopeIndex 1, tile = rampBase + 0
    //   slope-to-tile relation: tile = rampBase + (slope - 1)   (1/2/3/4 = west/east/north/south)
        const int slope = (nx < 0) ? 1 : (nx > 0) ? 2 : (ny < 0) ? 3 : 4;
        const int bandTile = rampBaseIndex_ + (slope - 1);

    const int tx = -ny;                        // cliff-wall tangent
        const int ty = nx;

    // kShelfLong cells out along the normal and +-2 along the tangent: the whole patch is first
    // flattened to the low region's platform. That leaves a one-level drop between the platform
    // and the plateau on both sides, and PlaceCliffs' CliffMask builds the cliff faces there -
    // the "cliffs either side of the ramp".
        const int kShelfLong = 5;
        const int kShelfHalf = 2;
        const int kBandLong = 4;

        bool ok = true;
        for (int n = 1; n <= kShelfLong && ok; ++n)
        {
            for (int t = -kShelfHalf; t <= kShelfHalf; ++t)
            {
                const int px = hx + nx * n + tx * t;
                const int py = hy + ny * n + ty * t;
                if (!CellExists(px, py))
                {
                    ok = false;
                    break;
                }
                const MapCell* c = GetCellAt(px, py);
                if (c == nullptr || IsWaterTile(c) || !IsPlaceholderTile(c))
                {
    ok = false;                       // the platform must be writable as a whole
                    break;
                }
            }
        }
        if (!ok)
            continue;

    // 1) the platform
        for (int n = 1; n <= kShelfLong; ++n)
        {
            for (int t = -kShelfHalf; t <= kShelfHalf; ++t)
            {
                const int px = hx + nx * n + tx * t;
                const int py = hy + ny * n + ty * t;
                MapCell* c = GetCellAt(px, py);
                c->IsoTileTypeIndex = 0;
                c->SlopeIndex = 0;
                c->Level = ownerLevel - 4;
                c->Height = 0;
                workCells_[px + side * py].data[14] = lowId;
                workCells_[px + side * py].data[15] = 0;
            }
        }

    // 2) the slope band: 3 cells wide x 4 levels, one level down per column
        for (int n = 1; n <= kBandLong; ++n)
        {
            for (int t = -1; t <= 1; ++t)
            {
                const int px = hx + nx * n + tx * t;
                const int py = hy + ny * n + ty * t;
                MapCell* c = GetCellAt(px, py);
                c->IsoTileTypeIndex = bandTile;
                c->SlopeIndex = slope;
                c->Level = ownerLevel - n;
                c->Height = 0;
                workCells_[px + side * py].data[14] = lowId;
            }
        }
        return true;
    }
    return false;
}
    #endif   // the old "platform + self-laid bands" implementation (abandoned: wrong direction mapping)

// ============================================================================
    // PlaceStraightRamps - lay straight ramps across the whole map
//
    // Geometry only: wherever a high flat cell has a neighbour exactly one level (4) lower, lay a
    // 3-level, 3-cell-wide straight band along the normal. It does not depend on region
    // connectivity, so it covers every cliff line instead of only the isolated plateaus.
    // Spacing: at most one ramp per ~8 cells along the same cliff line, so they never smear
    // together.
// ============================================================================
void RandomMapGenerator::PlaceStraightRamps()
{
    if (config_.connectivity == 0 || cellSlots_ == nullptr || workCells_ == nullptr || rampBaseIndex_ < 0
        || EnvFlagSet("RMG_NOFLATRAMP"))
        return;

    const int side = size_.workSide;
    const uint32_t salt = CoordHash(static_cast<int>(config_.mapRngSeed),
                                   globalOptions_.seed04C, 0x51ABu);
    struct Candidate { MapCell* cell; int region; uint32_t rank; };
    std::vector<Candidate> candidates;
    std::vector<int> choices(static_cast<size_t>(regionIdCounter_), 0);
    std::vector<int> boundaryOwner(static_cast<size_t>(side) * side, -1);
    std::vector<int> boundaryTarget(boundaryOwner.size(), -1);
    std::vector<int> segmentOf(boundaryOwner.size(), -1);
    std::vector<int> distanceToRamp(boundaryOwner.size(), side * side);
    std::vector<int> segmentLength;
    std::vector<CellStruct> placed;
    int made = 0;
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* cell = it.Next())
    {
        if (!IsPlaceholderTile(cell) || IsWaterTile(cell))
            continue;
        const int x = CellX(cell), y = CellY(cell);
        for (int d = 0; d < 8; d += 2)
        {
            const MapCell* n = GetCellAt(x + kDirX[d], y + kDirY[d]);
            if (n != nullptr && n->Level == cell->Level - 4)
            {
                const int mark = workCells_[x + side * y].data[14];
                MapRegion* owner = mark >= 0 ? FindRegionById(mark) : nullptr;
                if (owner != nullptr)
                {
                    boundaryOwner[x + side * y] = mark;
                    boundaryTarget[x + side * y] = workCells_[CellX(n) + side * CellY(n)].data[14];
                }
                if (owner != nullptr && StraightRampAt(owner, cell, -1, true))
                {
                    candidates.push_back(Candidate{ cell, mark, CoordHash(x, y, salt) });
                    ++choices[mark];
                }
                break;
            }
        }
    }
    for (int start = 0; start < side * side; ++start)
    {
        if (boundaryOwner[start] < 0 || segmentOf[start] >= 0) continue;
        const int segment = static_cast<int>(segmentLength.size());
        std::vector<int> queue{start};
        segmentOf[start] = segment;
        for (size_t i = 0; i < queue.size(); ++i)
        {
            const int index = queue[i], x = index % side, y = index / side;
            for (int d = 0; d < 8; ++d)
            {
                const int nx = x + kDirX[d], ny = y + kDirY[d];
                if (nx < 0 || ny < 0 || nx >= side || ny >= side) continue;
                const int next = nx + side * ny;
                if (segmentOf[next] >= 0 || boundaryOwner[next] != boundaryOwner[start]
                    || boundaryTarget[next] != boundaryTarget[start]) continue;
                segmentOf[next] = segment;
                queue.push_back(next);
            }
        }
        segmentLength.push_back(static_cast<int>(queue.size()));
    }
    std::vector<int> madeBySegment(segmentLength.size(), 0);
    std::sort(candidates.begin(), candidates.end(), [&](const Candidate& a, const Candidate& b) {
        if (choices[a.region] != choices[b.region]) return choices[a.region] < choices[b.region];
        if (a.rank != b.rank) return a.rank < b.rank;
        return a.cell->MapCoords < b.cell->MapCoords;
    });
    for (int pass = 0; pass < 2; ++pass)
    for (const Candidate& candidate : candidates)
    {
        const MapRegion* region = FindRegionById(candidate.region);
        if (region == nullptr) continue;
        MapCell* cell = candidate.cell;
        const int x = CellX(cell), y = CellY(cell);
        const int index = x + side * y, segment = segmentOf[index];
        if (segment < 0) continue;
        const int interval=config_.connectivity==100?50:50+(100-config_.connectivity)*2;
        const int quota = (segmentLength[segment] + interval-1) / interval
            + (config_.connectivity==100?static_cast<int>(CoordHash(segment, region->level, salt) % 2):0);
        if (pass == 0 ? madeBySegment[segment] != 0
            : madeBySegment[segment] >= quota && distanceToRamp[index] <= (config_.connectivity==100?25:interval/2))
            continue;
        const int mark = workCells_[x + side * y].data[14];
        MapRegion* owner = mark >= 0 ? FindRegionById(mark) : nullptr;
        if (owner == nullptr || owner->level != cell->Level)
            continue;
        bool tooClose = false;
        for (const CellStruct& p : placed)
        {
            if (std::abs(p.X - x) + std::abs(p.Y - y) < 16)
            {
                tooClose = true;
                break;
            }
        }
        if (tooClose) continue;
        const int preferred = 8 + 2 * static_cast<int>((candidate.rank >> 12) % 3);
        for (int span = preferred; span >= 8; span -= 2)
        {
            if (!StraightRampAt(owner, cell, -1, false, span)) continue;
            placed.push_back(CellStruct{ static_cast<int16_t>(x), static_cast<int16_t>(y) });
            ++madeBySegment[segment];
            distanceToRamp[index] = 0;
            std::vector<int> queue{index};
            for (size_t i = 0; i < queue.size(); ++i)
            {
                const int current = queue[i], cx = current % side, cy = current / side;
                for (int d = 0; d < 8; ++d)
                {
                    const int nx = cx + kDirX[d], ny = cy + kDirY[d];
                    if (nx < 0 || ny < 0 || nx >= side || ny >= side) continue;
                    const int next = nx + side * ny;
                    if (segmentOf[next] != segment || distanceToRamp[next] <= distanceToRamp[current] + 1) continue;
                    distanceToRamp[next] = distanceToRamp[current] + 1;
                    queue.push_back(next);
                }
            }
            ++made;
            DiagLog("RAMP-PLACED region=%d anchor=(%d,%d) width=%d", candidate.region, x, y, span - 5);
            break;
        }
    }

    if (made > 0)
        DiagLog("STRAIGHT-RAMP made=%d", made);
}

// ============================================================================
    // ConnectRegions - region connectivity (inland / mountainous only)
//
    // Background: vanilla has many ramps because the "start points must reach each other
    // overland" gameplay constraint kept forcing the generator to connect the regions. This
    // project removed the start-point logic, so nothing pushes connectivity any more and ramps
    // rely on `CarveRegionRamps` happening to find a spot (it also needs a 13x13 clear area).
//
    // That missing pressure is applied here, by **deliberately forcing ramps out**:
    //   1. split into connected blocks by the height of the shared edge/corner points, as
    //      vanilla's slope type does;
    //   2. the largest connected block becomes the trunk;
    //   3. collect anchors on the "trunk vs isolated block" boundary: only where the levels
    //      differ by exactly one and the higher cell belongs to the isolated block (CarveRampAt's
    //      anchor semantics are exactly a high-region boundary cell);
    //   4. try vanilla's straight bands against the complete ramp footprint and only charge the
    //      block's quota once one succeeds.
//
    // Why not "flatten the high cells into a passage": PlaceCliffs' pass1 runs CliffPass to fill
    // depressions, and a cell with `(mask & 0x88) == 0x88` (high on both sides) is pushed back up
    // with `Level += 4`, so a carved passage never survives. A ramp is the only connection that
    // gets through CliffPass - it writes ramp art + SlopeIndex, not a "depression".
//
    // At most three rounds, each block gaining at most one successful ramp per round.
// ============================================================================
void RandomMapGenerator::ConnectRegions()
{
    if(config_.connectivity<50)return;
    struct Scope {bool& flag;bool old;~Scope(){flag=old;}} scope{requiredRamp_,requiredRamp_};
    requiredRamp_=true;
    if (cellSlots_ == nullptr || waterTileIndex_ < 0
        || EnvFlagSet("RMG_NOCONNECT"))
        return;

    const int stride = slotStride_;
    const size_t total = static_cast<size_t>(slotRows_)
                       * static_cast<size_t>(stride);

    static const int kDX[4] = { 0, 1, 0, -1 };
    static const int kDY[4] = { -1, 0, 1, 0 };

    auto walkable = [this](const MapCell* c) -> bool
    {
        // Use the planned cliff and its covered cells when routing ramps.
        return c != nullptr && !IsWaterTile(c) && !IsCliffBackCovered(c)
            && !IsPendingPlateauWaterPathBlocked(CellX(c), CellY(c));
    };
    auto linked = [](const MapCell* a, const MapCell* b) -> bool
    {
        static const int corners[5][4] = {
            { 0, 0, 0, 0 }, { 0, 1, 1, 0 }, { 0, 0, 1, 1 },
            { 1, 0, 0, 1 }, { 1, 1, 0, 0 }
        };
        if (a->SlopeIndex > 4 || b->SlopeIndex > 4)
            return false;
        const int* ac = corners[a->SlopeIndex];
        const int* bc = corners[b->SlopeIndex];
        const int dx = CellX(b) - CellX(a), dy = CellY(b) - CellY(a);
        int a0 = 0, a1 = 0, b0 = 0, b1 = 0;
        if (dx == 1) { a0 = 1; a1 = 2; b0 = 0; b1 = 3; }
        else if (dx == -1) { a0 = 0; a1 = 3; b0 = 1; b1 = 2; }
        else if (dy == 1) { a0 = 3; a1 = 2; b0 = 0; b1 = 1; }
        else if (dy == -1) { a0 = 0; a1 = 1; b0 = 3; b1 = 2; }
        else return false;
        return a->Level + ac[a0] == b->Level + bc[b0]
            && a->Level + ac[a1] == b->Level + bc[b1];
    };

    int cuts = 0;

    for (int round = 0; round < 3; ++round)
    {
    // ---- 1. connected blocks ------------------------------------------
        std::vector<int> compOf(total, -1);
        std::vector<int> compSize;
        std::vector<MapCell*> stack;

        {
            CellIterator it;
            it.Reset(cellSlots_, size_.mapWidth, stride);
            while (MapCell* cell = it.Next())
            {
                if (!walkable(cell))
                    continue;
                const size_t idx = static_cast<size_t>(CellY(cell)) * stride
                                 + static_cast<size_t>(CellX(cell));
                if (compOf[idx] >= 0)
                    continue;

                const int id = static_cast<int>(compSize.size());
                int size = 0;
                compOf[idx] = id;
                stack.clear();
                stack.push_back(cell);
                while (!stack.empty())
                {
                    MapCell* cur = stack.back();
                    stack.pop_back();
                    ++size;
                    const int cx = CellX(cur);
                    const int cy = CellY(cur);
                    for (int d = 0; d < 4; ++d)
                    {
                        MapCell* n = GetCellAt(cx + kDX[d], cy + kDY[d]);
                        if (!walkable(n) || !linked(cur, n))
                            continue;
                        const size_t nidx = static_cast<size_t>(CellY(n)) * stride
                                          + static_cast<size_t>(CellX(n));
                        if (compOf[nidx] >= 0)
                            continue;
                        compOf[nidx] = id;
                        stack.push_back(n);
                    }
                }
                compSize.push_back(size);
            }
        }

        if (compSize.size() <= 1)
    break;                                // everything is connected already

        int mainId = 0;
        for (size_t i = 1; i < compSize.size(); ++i)
            if (compSize[i] > compSize[mainId])
                mainId = static_cast<int>(i);

        struct Anchor { MapCell* high; int lowId; int component; };
        std::vector<Anchor> anchors;
        std::vector<int> taken(compSize.size(), 0);

        const int kAnchorsPerComp = 1;
        int seenEdges = 0;
        int matchedAnchors = 0;

        {
            CellIterator it;
            it.Reset(cellSlots_, size_.mapWidth, stride);
            while (MapCell* cell = it.Next())
            {
                const int cx = CellX(cell);
                const int cy = CellY(cell);
                const size_t idx = static_cast<size_t>(cy) * stride
                                 + static_cast<size_t>(cx);
                const int cid = compOf[idx];
                if (cid < 0)
                    continue;

                for (int d = 0; d < 4; ++d)
                {
                    MapCell* n = GetCellAt(cx + kDX[d], cy + kDY[d]);
                    if (!walkable(n))
                        continue;
                    const size_t nidx = static_cast<size_t>(CellY(n)) * stride
                                      + static_cast<size_t>(CellX(n));
                    const int oid = compOf[nidx];
                    if (oid < 0 || oid == cid)
                        continue;

                    const int other = (cid == mainId) ? oid : cid;
                    if (other == mainId || compSize[other] < 200)
                        continue;
                    if (taken[other] >= kAnchorsPerComp)
                        continue;

                    MapCell* hi = cell;
                    MapCell* lo = n;
                    if (hi->Level < lo->Level)
                    {
                        MapCell* t = hi; hi = lo; lo = t;
                    }
                    if (hi->Level != lo->Level + 4)
                        continue;
                    if (compOf[static_cast<size_t>(CellY(hi)) * stride
                               + static_cast<size_t>(CellX(hi))] != other)
                        continue;

                    const int lowMark =
                        workCells_[CellX(lo) + size_.workSide * CellY(lo)].data[14];
                    if (lowMark < 0)
                        continue;

                    ++seenEdges;
                    ++matchedAnchors;
                    anchors.push_back(Anchor{ hi, lowMark, other });
                }
            }
        }

        if (anchors.empty())
        {
            DiagLog("CONNECT no-anchor edges=%d", seenEdges);
            break;
        }

        int made = 0;
        for (const Anchor& a : anchors)
        {
            if (taken[a.component] >= kAnchorsPerComp)
                continue;
            MapRegion* owner = FindRegionById(
                workCells_[CellX(a.high) + size_.workSide * CellY(a.high)].data[14]);
            if (owner != nullptr && StraightRampAt(owner, a.high, a.lowId))
            {
                ++taken[a.component];
                ++made;
            }
        }

        DiagLog("CONNECT edges=%d anchors=%d made=%d round=%d",
                seenEdges, matchedAnchors, made, round);

        if (made == 0)
    break;                                // nothing was carved this round - do not spin
        cuts += made;
    }

    if (cuts > 0)
        DiagLog("CONNECT ramps=%d", cuts);
}

// ============================================================================
    // EnsurePlateauReachability - guarantee the plateaus are reachable
//
    // ConnectRegions only carves passages for connected blocks of >= 200 cells, and
    // PlaceStraightRamps is a quota system driven by a coverage target; neither guarantees that
    // every flat pocket on a high area has a route out to the lower ground - small pockets (e.g.
    // seed 2026's 82-cell level-4 pocket) end up walled in by cliffs.
//
    // Here a flood from the base plane uses exactly the same corner-height criterion as the final
    // audit's UnreachablePlateauCells; for every same-height flat block still unreachable (largest
    // first) StraightRampAt is tried along its edge (span 8 -> 12), and after a successful
    // carving everything is recomputed until all are reachable or no legal site is left (the
    // latter is marked as given up so it cannot loop forever). Must run before PlaceCliffs: at
    // this point there are no cliff pieces yet, so a freshly carved ramp goes through the
    // downstream cliff/cleanup guards as usual.
// ============================================================================
void RandomMapGenerator::EnsurePlateauReachability()
{
    if(config_.connectivity<50)return;
    struct Scope {bool& flag;bool old;~Scope(){flag=old;}} scope{requiredRamp_,requiredRamp_};
    requiredRamp_=true;
    if (cellSlots_ == nullptr || workCells_ == nullptr
        || EnvFlagSet("RMG_NOREACH"))
        return;
    static const int kDX[4] = { 1, 0, -1, 0 };
    static const int kDY[4] = { 0, 1, 0, -1 };
    static const int kCorners[19][4] = {
        {0,0,0,0}, {0,1,1,0}, {0,0,1,1}, {1,0,0,1}, {1,1,0,0},
        {0,0,1,0}, {0,0,0,1}, {1,0,0,0}, {0,1,0,0},
        {0,1,1,1}, {1,0,1,1}, {1,1,0,1}, {1,1,1,0},
        {0,1,2,1}, {1,0,1,2}, {2,1,0,1}, {1,2,1,0}, {0,1,0,1}, {1,0,1,0}
    };
    const int stride = slotStride_;
    const size_t total = static_cast<size_t>(slotRows_)
                       * static_cast<size_t>(stride);
    const int side = size_.workSide;

    auto traversable = [this](const MapCell* c) -> bool
    {
        return c != nullptr && !IsWaterTile(c) && !IsShoreTile(c)
            && !IsPendingPlateauWaterPathBlocked(CellX(c), CellY(c))
            && !IsCliffBackCovered(c) && c->SlopeIndex < 19
            && !(c->IsoTileTypeIndex >= shoreTileIndex_
                 && c->IsoTileTypeIndex < shoreTileIndex_ + 40);
    };
    // Predict the cells PlaceCliffs will wall: a flat placeholder cell with any of its 4
    // neighbours exactly 4 higher becomes a cliff face (CliffMask) afterwards and cannot serve
    // as a passage. Ramp cells (SlopeIndex 1..4) are never walled and stay walkable - which is
    // exactly how the final test judges them.
    auto passable = [&](const MapCell* c) -> bool
    {
        if (!traversable(c))
            return false;
        if (c->SlopeIndex != 0)
            return true;
        const int x = CellX(c), y = CellY(c);
        for (int d = 0; d < 4; ++d)
        {
            const MapCell* n = GetCellAt(x + kDX[d], y + kDY[d]);
            if (n != nullptr && n->Level == c->Level + 4)
                return false;
        }
        return true;
    };
    auto cornerLinked = [](const MapCell* a, int ax, int ay,
                           const MapCell* b, int bx, int by) -> bool
    {
        int a0 = 0, a1 = 0, b0 = 0, b1 = 0;
        if (bx == ax + 1)      { a0 = 1; a1 = 2; b0 = 0; b1 = 3; }
        else if (bx == ax - 1) { a0 = 0; a1 = 3; b0 = 1; b1 = 2; }
        else if (by == ay + 1) { a0 = 3; a1 = 2; b0 = 0; b1 = 1; }
        else if (by == ay - 1) { a0 = 0; a1 = 1; b0 = 3; b1 = 2; }
        else return false;
        return a->Level + kCorners[a->SlopeIndex][a0]
                == b->Level + kCorners[b->SlopeIndex][b0]
            && a->Level + kCorners[a->SlopeIndex][a1]
                == b->Level + kCorners[b->SlopeIndex][b1];
    };

    std::vector<uint8_t> reachable(total, 0);
    std::vector<uint8_t> givenUp(total, 0);
    std::vector<MapCell*> pending;
    int carved = 0;
    std::vector<uint8_t> exterior(total, 0);
    std::vector<MapCell*> largestBase;
    {
        std::vector<uint8_t> seen(total, 0);
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, stride);
        while (MapCell* start = it.Next())
        {
            const size_t index = static_cast<size_t>(CellY(start)) * stride + CellX(start);
            if (seen[index] || !passable(start) || start->Level != baseLevel_
                || start->SlopeIndex != 0) continue;
            std::vector<MapCell*> component{start};
            seen[index] = 1;
            for (size_t i = 0; i < component.size(); ++i)
                for (int d = 0; d < 4; ++d)
                {
                    MapCell* n = GetCellAt(CellX(component[i]) + kDX[d], CellY(component[i]) + kDY[d]);
                    if (!passable(n) || n->Level != baseLevel_ || n->SlopeIndex != 0) continue;
                    const size_t next = static_cast<size_t>(CellY(n)) * stride + CellX(n);
                    if (!seen[next]) { seen[next] = 1; component.push_back(n); }
                }
            if (generatedBasins_ == 0)
                for (const MapCell* c : component)
                    exterior[static_cast<size_t>(CellY(c)) * stride + CellX(c)] = 1;
            if (component.size() > largestBase.size()) largestBase.swap(component);
        }
        for (const MapCell* c : largestBase)
            exterior[static_cast<size_t>(CellY(c)) * stride + CellX(c)] = 1;
    }

    auto reflow = [&]()
    {
        std::fill(reachable.begin(), reachable.end(), uint8_t{0});
        pending.clear();
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, stride);
        while (MapCell* cell = it.Next())
        {
            if (!passable(cell) || !exterior[static_cast<size_t>(CellY(cell)) * stride + CellX(cell)])
                continue;
            reachable[static_cast<size_t>(CellY(cell)) * stride
                      + static_cast<size_t>(CellX(cell))] = 1;
            pending.push_back(cell);
        }
        while (!pending.empty())
        {
            MapCell* cell = pending.back();
            pending.pop_back();
            const int cx = CellX(cell), cy = CellY(cell);
            for (int d = 0; d < 4; ++d)
            {
                MapCell* n = GetCellAt(cx + kDX[d], cy + kDY[d]);
                if (!passable(n)) continue;
                const size_t nidx = static_cast<size_t>(CellY(n)) * stride
                                  + static_cast<size_t>(CellX(n));
                if (reachable[nidx]) continue;
                if (!cornerLinked(cell, cx, cy, n,
                                  cx + kDX[d], cy + kDY[d]))
                    continue;
                reachable[nidx] = 1;
                pending.push_back(n);
            }
        }
    };

    for (int round = 0; round < 32; ++round)
    {
        reflow();

    // Collect the unreachable high-ground flat blocks (same criterion as the final test: inside
    // the usable area, not a ramp end decoration) and handle them by descending area.
        std::vector<std::vector<MapCell*>> pockets;
        std::vector<uint8_t> seen(total, 0);
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, stride);
        while (MapCell* cell = it.Next())
        {
            const int x = CellX(cell), y = CellY(cell);
            const size_t idx = static_cast<size_t>(y) * stride
                             + static_cast<size_t>(x);
            if (reachable[idx] || givenUp[idx] || seen[idx]) continue;
            if (!passable(cell) || cell->SlopeIndex != 0
                || !IsWithinUsableArea(
                       CellStruct{ static_cast<int16_t>(x),
                                   static_cast<int16_t>(y) }, true))
                continue;
            if (slopeSetPiecesIndex_ >= 0
                && cell->IsoTileTypeIndex >= slopeSetPiecesIndex_
                && cell->IsoTileTypeIndex < slopeSetPiecesIndex_ + 10)
                continue;

            std::vector<MapCell*> component{ cell };
            seen[idx] = 1;
            for (size_t i = 0; i < component.size(); ++i)
            {
                const int cx = CellX(component[i]);
                const int cy = CellY(component[i]);
                for (int d = 0; d < 4; ++d)
                {
                    MapCell* n = GetCellAt(cx + kDX[d], cy + kDY[d]);
                    if (n == nullptr || n->Level != cell->Level
                        || n->SlopeIndex != 0 || !traversable(n))
                        continue;
                    const size_t nidx = static_cast<size_t>(CellY(n)) * stride
                                      + static_cast<size_t>(CellX(n));
                    if (seen[nidx] || reachable[nidx]) continue;
                    seen[nidx] = 1;
                    component.push_back(n);
                }
            }
            if(config_.connectivity<100 && component.size()<64)continue;
            pockets.push_back(std::move(component));
        }
        if (pockets.empty())
            break;

        std::stable_sort(pockets.begin(), pockets.end(),
                         [](const std::vector<MapCell*>& a,
                            const std::vector<MapCell*>& b)
                         { return a.size() > b.size(); });

        bool made = false;
        for (const auto& component : pockets)
        {
            for (MapCell* cell : component)
            {
                const int x = CellX(cell), y = CellY(cell);
                const int mark = workCells_[x + side * y].data[14];
                MapRegion* owner = mark >= 0 ? FindRegionById(mark) : nullptr;
                if (owner == nullptr || owner->level != cell->Level)
                    continue;
                for (int span = 8; span <= 12 && !made; span += 2)
                {
                    if (!StraightRampAt(owner, cell, -1, false, span))
                        continue;
                    ++carved;
                    made = true;
                    DiagLog("REACH ramp=(%d,%d) width=%d pocket=%d", x, y,
                            span - 5, static_cast<int>(component.size()));
                }
                if (made) break;
                for (int d = 0; d < 4 && !made; ++d)
                {
                    MapCell* high = GetCellAt(x + kDX[d], y + kDY[d]);
                    if (!high || high->Level != cell->Level + 4) continue;
                    const int highMark = workCells_[CellX(high) + side * CellY(high)].data[14];
                    MapRegion* highOwner = highMark >= 0 ? FindRegionById(highMark) : nullptr;
                    if (!highOwner || highOwner->level != high->Level) continue;
                    for (int span = 8; span <= 12 && !made; span += 2)
                        if (StraightRampAt(highOwner, high, mark, false, span))
                        {
                            ++carved;
                            made = true;
                        }
                }
                if (made) break;
            }
            if (made) break;
        }
        if (made)
    continue;               // carved through: recompute reachability next round

        for (const auto& component : pockets)
        {
            for (MapCell* cell : component)
            {
                const int mark = workCells_[CellX(cell) + side * CellY(cell)].data[14];
                MapRegion* owner = mark >= 0 ? FindRegionById(mark) : nullptr;
                if (RepairRampApproach(owner, cell, -1)) { made = true; ++carved; break; }
            }
            if (made) break;
        }
        if (made) continue;

    // No pocket has a legal site left: mark it as given up and stop, so this cannot loop forever.
        int strandedCells = 0;
        for (const auto& component : pockets)
        {
            strandedCells += static_cast<int>(component.size());
            for (MapCell* cell : component)
                givenUp[static_cast<size_t>(CellY(cell)) * stride
                        + static_cast<size_t>(CellX(cell))] = 1;
        }
        for (const auto& component : pockets)
        {
            int x0 = side, y0 = side, x1 = 0, y1 = 0;
            for (const MapCell* c : component)
            {
                x0 = (std::min)(x0, CellX(c)); y0 = (std::min)(y0, CellY(c));
                x1 = (std::max)(x1, CellX(c)); y1 = (std::max)(y1, CellY(c));
            }
            DiagLog("REACH pocket L%d bounds=(%d,%d)-(%d,%d)", component.front()->Level, x0, y0, x1, y1);
        }
        DiagLog("REACH give-up pockets=%d cells=%d",
                static_cast<int>(pockets.size()), strandedCells);
        break;
    }

    if (carved > 0)
        DiagLog("REACH ramps=%d", carved);
}

// ============================================================================
    // RoughenCliffEdges - roughen the cliff line
//
    // The cliff line used to be a direct outline of the "height boundary", so long runs came out
    // very straight. Here every low cell outside a long straight boundary is raised one level (+4)
    // to make a protruding cliff corner; cells are only raised, never lowered (PlaceCliffs' pass1
    // runs CliffPass again, and raising is what survives it).
//
    // The extra condition on a candidate is not distance to water but "a wall can still be built
    // afterwards": the new cell must not touch water / a shore piece, and after raising the 4-
    // neighbour difference must not exceed 4.
// ============================================================================
void RandomMapGenerator::RoughenCliffEdges()
{
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return;

    int rugged = globalOptions_.ruggedness;
    if (rugged <= 0) return;
    if (rugged > 100) rugged = 100;

    std::vector<std::pair<MapCell*, int>> raise;   // (cell, Level before raising)
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            if (!IsPlaceholderTile(cell))
                continue;

            const int x = CellX(cell);
            const int y = CellY(cell);
            const int lv = cell->Level;

    // Only plateau edge cells exactly one level above the outside are handled. The test uses a
    // relative height and never hardcodes 4: on a map whose river water sits at Level 4, 4 does
    // not mean "plateau".
            const MapCell* ne = GetCellAt(x + 1, y);
            const MapCell* nw = GetCellAt(x - 1, y);
            const MapCell* nn = GetCellAt(x, y - 1);
            const MapCell* ns = GetCellAt(x, y + 1);
            const bool e  = (ne != nullptr && ne->Level == lv);
            const bool w  = (nw != nullptr && nw->Level == lv);
            const bool n4 = (nn != nullptr && nn->Level == lv);
            const bool s4 = (ns != nullptr && ns->Level == lv);
            const bool hasLower =
                (ne != nullptr && ne->Level == lv - 4) ||
                (nw != nullptr && nw->Level == lv - 4) ||
                (nn != nullptr && nn->Level == lv - 4) ||
                (ns != nullptr && ns->Level == lv - 4);
            if (!hasLower)
                continue;

            const bool straightEW = (e && w && !n4 && !s4);
            const bool straightNS = (n4 && s4 && !e && !w);
            if (!straightEW && !straightNS)
                continue;

    // The low cell to the outside along the perpendicular
    const int cand[2] = { straightEW ? 0 : 2, straightEW ? 4 : 6 };  // N/S or E/W
            for (int k = 0; k < 2; ++k)
            {
                const int d = cand[k];
                MapCell* c = GetCellAt(x + kDirX[d], y + kDirY[d]);
                if (c == nullptr || c->Level != lv - 4 || !IsPlaceholderTile(c)
                    || IsWaterTile(c))
                    continue;

    // A wall must still be buildable after raising: no water / shore piece among the 8 neighbours
                bool blocked = false;
                for (int dd = 0; dd < 8 && !blocked; ++dd)
                {
                    const MapCell* m = GetCellAt(CellX(c) + kDirX[dd], CellY(c) + kDirY[dd]);
                    if (m == nullptr) continue;
                    if (IsWaterTile(m) || InRange(m->IsoTileTypeIndex, shorePieces_, 42))
                        blocked = true;
                }
                if (blocked)
                    continue;

                const uint32_t h = CoordHash(CellX(c), CellY(c), 0x7C1Du);
                if ((h % 1000u) >= static_cast<uint32_t>(rugged * 3))
                    continue;
                raise.emplace_back(c, c->Level);
                break;
            }
        }
    }

    int raised = 0;
    for (const auto& item : raise)
    {
        MapCell* c = item.first;
        if (c->Level != item.second)
    continue;                            // already changed by another perturbation
    c->Level += 4;                           // a relative raise, never an absolute height
        ++raised;
    }
    if (raised > 0)
        DiagLog("CLIFF-ROUGH raise %d", raised);
}

// ============================================================================
    // [withdrawn - not compiled] the three-piece coastline reshaping
//
    // MeanderCoastline / FillSmallWaterPockets / SmoothCoastShape all change water/land ownership
    // directly. The shore pieces are fixed 2x2 / 2x3 geometry (their anchors can only grow toward
    // +X/+Y), so as soon as the boundary moves the shore pieces cannot cover it, the seams get
    // worse and the measured look degrades clearly. That path is a dead end; the code stays here
    // as documentation only, switched off with #if 0 and outside every flow.
//
    // Conclusion: the coastline keeps vanilla's flow; this round only changes cliffs (height field /
    // cliff placement).
// ============================================================================
#if 0

// ============================================================================
    // MeanderCoastline - meander the coastline
//
    // Only called "before the shore is laid": at that point the water/land boundary is still just
    // a set of water/land tiles, so reshaping it cannot conflict with shore pieces already placed
    // (which is exactly what causes the current seam bugs).
//
    // Two rules, all based on the coordinate hash, the probability controlled by coastMeander:
    //   nibble:  a land cell on the shore (exactly one orthogonal water neighbour, land on both
    //            sides) -> water, forming a small bay;
    //   protrude: a water cell in the water (exactly one orthogonal land neighbour) -> land,
    //            forming a small headland.
    // Both only touch bare (placeholder) cells - never a shore piece / cliff piece / ramp / tree.
// ============================================================================
void RandomMapGenerator::MeanderCoastline(int genCode, int amplitude)
{
    (void)genCode;                     // unrelated to the water body's generation code, only for interface symmetry
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOMEANDER"))
        return;

    // [off by default] The coastline meander creates 1-cell-wide bays / headlands, and the shore
    // pieces are fixed 2x2 / 2x3 geometry, so such shapes always leave a piece that does not fit.
    // Laying the shore is fault-tolerant per cell now (the whole map no longer aborts), but the
    // failing cell still leaves a gap - visually a "hole in the coast".
    // So it is off by default; once the base terrain is stable, RMG_MEANDER=1 turns it on for
    // evaluation.
    if (!EnvFlagSet("RMG_MEANDER"))
        return;

    int strength = globalOptions_.coastMeander;
    if (strength < 0) strength = 0;
    else if (strength > 100) strength = 100;
    strength *= (amplitude > 0) ? amplitude : 1;
    if (strength <= 0)
        return;

    if (waterTileIndex_ < 0)
        return;

    // Target cell + target Level. Level must never be hardcoded to 0: on mountain / inland maps a
    // river valley lifts the whole water surface to Level 4, and forcing 0 would dig a ring of deep
    // holes along the water. The neighbouring cell's Level is always reused here.
    std::vector<std::pair<MapCell*, int>> toWater;
    std::vector<std::pair<MapCell*, int>> toLand;

    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
    // Cells that already carry art are never touched; pure water cells may change (headlands), but
    // shore and cliff pieces are not water cells.
            const bool isWater = IsWaterTile(cell);
            if (!isWater && !IsPlaceholderTile(cell))
                continue;

            const int x = CellX(cell);
            const int y = CellY(cell);
            if (!CellExists(x - 2, y - 2) || !CellExists(x + 2, y + 2))
    continue;                   // leave the edge alone so no out-of-bounds sliver is cut

            int water4 = 0;
            int land4 = 0;
            int waterLevel = 0;
            int landLevel = 0;
            for (int d = 0; d < 8; d += 2)
            {
                const MapCell* n = GetCellAt(x + kDirX[d], y + kDirY[d]);
                if (n == nullptr)
                    continue;
                if (IsWaterTile(n))
                {
                    ++water4;
                    waterLevel = n->Level;
                }
                else
                {
                    ++land4;
                    landLevel = n->Level;
                }
            }

            if (!isWater)
            {
    // A land cell on the shore: exactly one orthogonal water neighbour and land on both sides of the
    // perpendicular -> the middle of a straight bank
                if (water4 != 1 || land4 != 3)
                    continue;
                const uint32_t h = CoordHash(x, y, 0x2B71u);
                if ((h % 1000u) >= static_cast<uint32_t>(strength))
                    continue;
                toWater.emplace_back(cell, waterLevel);
            }
            else
            {
    // A water cell in the water: exactly one orthogonal land neighbour -> the tip of a headland that
    // can be filled to land
                if (land4 != 1)
                    continue;
                const uint32_t h = CoordHash(x, y, 0x2B71u);
                if ((h % 1000u) >= static_cast<uint32_t>(strength / 2))
                    continue;
                toLand.emplace_back(cell, landLevel);
            }
        }
    }

    // Changing water/land ownership must also clear the work markers (data[14] = generation code,
    // data[15] = occupancy flag). Otherwise a freshly made water cell still carries the old land's
    // genCode, and BuildWaterShore's FloodFill judges it "foreign water pollution" and returns
    // false, so the whole shore pass is skipped by `if (!ok) break` - which looks like "the whole
    // coastline disappeared".
    const int workSide = size_.workSide;
    auto clearMarks = [&](const MapCell* cell)
    {
        if (workCells_ == nullptr)
            return;
        WorkCell& w = workCells_[CellX(cell) + workSide * CellY(cell)];
        w.data[14] = -1;
        w.data[15] = -1;
    };

    for (const auto& item : toWater)
    {
        item.first->IsoTileTypeIndex = WaterFillTile();
        item.first->Height = 0;
        item.first->Level = item.second;
        clearMarks(item.first);
    }
    for (const auto& item : toLand)
    {
        item.first->IsoTileTypeIndex = 0;
        item.first->Height = 0;
        item.first->Level = item.second;
        clearMarks(item.first);
    }

    if (!toWater.empty() || !toLand.empty())
        DiagLog("COAST-MEANDER bite=%d spur=%d strength=%d",
                static_cast<int>(toWater.size()), static_cast<int>(toLand.size()),
                strength);
}

// ============================================================================
    // FillSmallWaterPockets - fill in closed small ponds
//
    // Water flow / land growth leaves small ponds of a few dozen cells inside the continent. Their
    // shore lies very close to the main water body, and the shore pieces are fixed 2x2 / 2x3
    // geometry whose anchors can only grow toward +X/+Y - so two sets of shore pieces inevitably
    // fight over the same narrow band and the cell the loser needed stays empty (the "two pieces
    // of water sitting together" seam the user sees).
//
    // No stitching magic here; the conflict is removed geometrically: 4-connected water groups that
    // do **not touch the diamond boundary** (i.e. are closed) and have <= maxCells cells are
    // filled with land as a whole. On a large map, the main water body and any lake that is big
    // enough are kept.
// ============================================================================
void RandomMapGenerator::FillSmallWaterPockets(int maxCells)
{
    if (cellSlots_ == nullptr || maxCells <= 0 || waterTileIndex_ < 0
        || EnvFlagSet("RMG_NOSHAPE"))
        return;

    std::vector<uint8_t> seen(static_cast<size_t>(slotRows_)
                              * static_cast<size_t>(slotStride_), 0);
    std::vector<MapCell*> stack;
    std::vector<MapCell*> body;
    int filled = 0;

    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* start = it.Next())
    {
        if (!IsWaterTile(start))
            continue;
        const size_t s0 = static_cast<size_t>(CellY(start))
                        * static_cast<size_t>(slotStride_)
                        + static_cast<size_t>(CellX(start));
        if (seen[s0])
            continue;

        body.clear();
        stack.clear();
        stack.push_back(start);
        seen[s0] = 1;
        bool touchesEdge = false;

        while (!stack.empty())
        {
            MapCell* cur = stack.back();
            stack.pop_back();
            body.push_back(cur);
            const int cx = CellX(cur);
            const int cy = CellY(cur);
            for (int d = 0; d < 8; d += 2)
            {
                const int nx = cx + kDirX[d];
                const int ny = cy + kDirY[d];
                if (!CellExists(nx, ny))
                {
    touchesEdge = true;          // touching the diamond boundary = the main water body
                    continue;
                }
                MapCell* n = GetCellAt(nx, ny);
                if (n == nullptr || !IsWaterTile(n))
                    continue;
                const size_t idx = static_cast<size_t>(ny)
                                 * static_cast<size_t>(slotStride_)
                                 + static_cast<size_t>(nx);
                if (seen[idx])
                    continue;
                seen[idx] = 1;
                stack.push_back(n);
            }
        }

        if (touchesEdge || static_cast<int>(body.size()) > maxCells)
            continue;

        for (MapCell* c : body)
        {
            c->IsoTileTypeIndex = 0;
            c->Height = 0;
            c->Level = baseLevel_;
            if (workCells_ != nullptr)
            {
                WorkCell& w = workCells_[CellX(c) + size_.workSide * CellY(c)];
                w.data[14] = -1;
                w.data[15] = -1;
            }
            ++filled;
        }
    }

    if (filled > 0)
        DiagLog("COAST-POCKET-FILL cells=%d", filled);
}

// ============================================================================
    // SmoothCoastShape - shape the coastline (fewer corner pieces)
//
    // The user's core look problem: "a lot of corners with one or two straight pieces in between".
    // This is not variant repetition but the **boundary shape itself**: in an isometric tile set a
    // diagonal coast can only be built from a run of corner pieces. Changing variant selection
    // cannot fix that; the boundary has to be pushed toward "long straight runs + a few clean
    // corners".
//
    // Three rules, two rounds, all based on the coordinate hash (no rng_):
    //   1. fill inlets: a 2x2 window with 3 land and 1 water -> turn that water cell into land
    //      (removes small inward notches)
    //   2. shave teeth: a 2x2 window with 1 land and 3 water -> turn that land cell into water
    //      (removes small outward spikes); skipped when the land cell has only 1 land among its
    //      8 neighbours, so no island is created
    //   3. one-cell isthmus: a land cell with water to both north and south, or to both east and
    //      west -> water, merging the two bodies
//
    // Probability p = coastMeander/100, so this parameter now controls "how much the coast is
    // flattened out".
// ============================================================================
void RandomMapGenerator::SmoothCoastShape()
{
    if (cellSlots_ == nullptr || waterTileIndex_ < 0
        || EnvFlagSet("RMG_NOSHAPE"))
        return;

    int p = globalOptions_.coastMeander;
    if (p < 0) p = 0;
    else if (p > 100) p = 100;
    if (p <= 0)
        return;

    const int rounds = 2;
    int toWaterCount = 0;
    int toLandCount = 0;

    auto clearMarks = [&](const MapCell* cell)
    {
        if (workCells_ == nullptr)
            return;
        WorkCell& w = workCells_[CellX(cell) + size_.workSide * CellY(cell)];
        w.data[14] = -1;
        w.data[15] = -1;
    };

    for (int round = 0; round < rounds; ++round)
    {
        std::vector<MapCell*> toWater;
        std::vector<MapCell*> toLand;

    // ---- rules 1 / 2: the 2x2 window --------------------------------------
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int x = CellX(cell);
            const int y = CellY(cell);
            MapCell* c00 = cell;
            MapCell* c10 = GetCellAt(x + 1, y);
            MapCell* c01 = GetCellAt(x, y + 1);
            MapCell* c11 = GetCellAt(x + 1, y + 1);
            if (c10 == nullptr || c01 == nullptr || c11 == nullptr)
                continue;

            const MapCell* win[4] = { c00, c10, c01, c11 };
            int waterCount = 0;
            int waterIdx = -1;
            int landIdx = -1;
            for (int k = 0; k < 4; ++k)
            {
                if (IsWaterTile(win[k])) { ++waterCount; waterIdx = k; }
                else                     { landIdx = k; }
            }

            const uint32_t h = CoordHash(x, y, 0xC0A57u + round);
            if ((h % 100u) >= static_cast<uint32_t>(p))
                continue;

            if (waterCount == 1 && waterIdx >= 0)
            {
    // Inlet: fill it to land. Only pure water cells are touched.
                MapCell* w = const_cast<MapCell*>(win[waterIdx]);
                if (IsWaterTile(w))
                    toLand.push_back(w);
            }
            else if (waterCount == 3 && landIdx >= 0)
            {
    // Tooth: cut it to water. First make sure it does not become an island.
                MapCell* l = const_cast<MapCell*>(win[landIdx]);
                if (!IsPlaceholderTile(l) || IsWaterTile(l))
                    continue;
                int landN = 0;
                for (int d = 0; d < 8; ++d)
                {
                    const MapCell* m = GetCellAt(CellX(l) + kDirX[d],
                                                 CellY(l) + kDirY[d]);
                    if (m != nullptr && !IsWaterTile(m))
                        ++landN;
                }
                if (landN <= 1)
    continue;                   // would create an island - give up
                toWater.push_back(l);
            }
        }

    // ---- rule 3: a one-cell isthmus -> merge the two bodies -----------------
        {
            CellIterator it2;
            it2.Reset(cellSlots_, size_.mapWidth, slotStride_);
            while (MapCell* cell = it2.Next())
            {
                if (IsWaterTile(cell) || !IsPlaceholderTile(cell))
                    continue;
                const int x = CellX(cell);
                const int y = CellY(cell);
                const MapCell* n = GetCellAt(x, y - 1);
                const MapCell* s = GetCellAt(x, y + 1);
                const MapCell* w = GetCellAt(x - 1, y);
                const MapCell* e = GetCellAt(x + 1, y);
                const bool nsGap = (n != nullptr && s != nullptr
                                    && IsWaterTile(n) && IsWaterTile(s));
                const bool ewGap = (w != nullptr && e != nullptr
                                    && IsWaterTile(w) && IsWaterTile(e));
                if (!nsGap && !ewGap)
                    continue;
                const uint32_t h = CoordHash(x, y, 0xC0A57u + round);
                if ((h % 100u) >= static_cast<uint32_t>(p))
                    continue;
                toWater.push_back(cell);
            }
        }

    // ---- apply (water first, then land, so they cannot interfere) -----------
        for (MapCell* c : toWater)
        {
            if (c->IsoTileTypeIndex != 0 && !IsPlaceholderTile(c))
    continue;                       // changed by another rule meanwhile
            if (IsWaterTile(c))
                continue;
            c->IsoTileTypeIndex = WaterFillTile();
            c->Height = 0;
            c->Level = baseLevel_;
            clearMarks(c);
            ++toWaterCount;
        }
        for (MapCell* c : toLand)
        {
            if (!IsWaterTile(c))
                continue;
            c->IsoTileTypeIndex = 0;
            c->Height = 0;
            c->Level = baseLevel_;
            clearMarks(c);
            ++toLandCount;
        }
    }

    if (toWaterCount > 0 || toLandCount > 0)
        DiagLog("COAST-SHAPE cut=%d fill=%d p=%d", toWaterCount, toLandCount, p);
}

    #endif   // [withdrawn] coastline reshaping

// ============================================================================
    // [withdrawn - not compiled] cliff piece rebuild (the greedy cover of vanilla's cliff_pieces.cpp)
//
    // Vanilla's cliff faces repeat corners too - it just replaces 1x1 corners with big templates,
    // which does not solve the repetition the user cares about; measured on this project it also
    // disrupted the existing cliff faces, so the whole section is off.
    // What is really worth borrowing from vanilla is the **ramps** (placeCliffCornerComplexType1/2),
    // not the cliff pieces.
// ============================================================================
#if 0

// ============================================================================
    // RebuildCliffTiles - cliff piece rebuild (aligned with Topo-RA2 / vanilla's cliff_pieces.cpp)
//
    // Why it is needed: A used to place cliffs as "CliffMask -> if chain -> pick a slot immediately",
    // one cell at a time along a cliff line, which produces lots of 1x1 corner pieces (the "repeating
    // corners" the user sees). Vanilla treats the whole cliff area as one covering problem:
    // **prefer the largest template**, with small pieces only as a fallback where nothing bigger fits.
//
    // The algorithm (identical to rebuildCliffPieceTiles in cliff_pieces.cpp):
    //   1. collect every CliffSet cell (= terrain == Cliff in vanilla's semantics);
    //   2. for every Cliff cell, every template and every valid slot in that template, back out the
    //      anchor and build a candidate;
    //   3. score = slots*240 + adjacent match*36 - adjacent miss*18 + jitter(0..12);
    //      hard validity: every slot is inside the map, is a Cliff cell, is free, and its Level is
    //      exactly "anchor base plane + that slot's z";
    //   4. sort by score desc -> anchor.y -> anchor.x -> tile (fully deterministic) and place greedily;
    //   5. cover the rest with 1x1 pieces (low side 12/13/14, high side 26/29/30/33/34/38/39/40).
//
    // Key point: the anchor base plane is "the lowest Level among this cell and its 4 neighbours".
    // A cliff piece writes Level = anchor Level + z, so a z=4 cell ends up one level above the low
    // side - exactly what the back-out reconstructs, so terrain heights are never changed.
    // A coverage below 80% counts as failure and the whole table is rolled back.
// ============================================================================
void RandomMapGenerator::RebuildCliffTiles()
{
    if (cellSlots_ == nullptr || shoreTileIndex_ < 0
        || EnvFlagSet("RMG_NOREBUILD"))
        return;

    const int stride = slotStride_;
    const size_t total = static_cast<size_t>(slotRows_)
                       * static_cast<size_t>(stride);

    std::vector<uint8_t> isCliff(total, 0);
    std::vector<uint8_t> placed(total, 0);

    struct OldTile { int16_t x, y; int tile; int height; int level; };
    std::vector<OldTile> oldArt;

    // ---- 1. collect the Cliff cells ----------------------------------------
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, stride);
        while (MapCell* cell = it.Next())
        {
            const int t = cell->IsoTileTypeIndex;
            if (t < shoreTileIndex_ || t >= shoreTileIndex_ + 40)
                continue;
            const int x = CellX(cell);
            const int y = CellY(cell);
            isCliff[static_cast<size_t>(y) * stride + x] = 1;
            oldArt.push_back(OldTile{ static_cast<int16_t>(x),
                                      static_cast<int16_t>(y),
                                      t, cell->Height, cell->Level });
        }
    }
    if (oldArt.empty())
        return;

    // Base plane: the lowest Level among this cell and its 4 neighbours. A cliff anchor always sits on that plane.
    auto baseOf = [this](const MapCell* cell) -> int
    {
        int b = cell->Level;
        const int x = CellX(cell);
        const int y = CellY(cell);
        for (int d = 0; d < 8; d += 2)
        {
            const MapCell* n = GetCellAt(x + kDirX[d], y + kDirY[d]);
            if (n != nullptr && n->Level < b)
                b = n->Level;
        }
        return b;
    };

    // Whether the slot is covered by that template (for the adjacency-match count)
    auto coveredBy = [](const IsoFootprint* fp, int col, int row) -> bool
    {
        if (col < 0 || row < 0 || col >= fp->w || row >= fp->h)
            return false;
        return ((fp->mask >> (row * fp->w + col)) & 1ULL) != 0;
    };

    // ---- 2. candidate generation -------------------------------------------
    struct Cand
    {
        int score;
        int16_t ax, ay;
        uint8_t tile;          // 1..40
    };
    std::vector<Cand> cands;
    cands.reserve(oldArt.size() * 24);

    for (const OldTile& art : oldArt)
    {
        for (int tile = 1; tile <= 40; ++tile)
        {
            const IsoFootprint* fp = FootprintForTile(shoreTileIndex_ + tile - 1);
            if (fp == nullptr || fp->w <= 0 || fp->h <= 0)
                continue;

    // The template's valid slots (relative to the anchor)
            struct Slot { int col, row; int z; };
            Slot slots[24];
            int slotCount = 0;
            int zi = 0;
            for (int row = 0; row < fp->h; ++row)
            {
                for (int col = 0; col < fp->w; ++col)
                {
                    if (((fp->mask >> (row * fp->w + col)) & 1ULL) == 0)
                        continue;
                    slots[slotCount++] = Slot{ col, row, fp->z[zi++] };
                }
            }

    // Back out the anchor from "which slot of the template this cell is", once per slot
            for (int k = 0; k < slotCount; ++k)
            {
                const int ax = art.x - slots[k].col;
                const int ay = art.y - slots[k].row;
                const MapCell* anchor = GetCellAt(ax, ay);
                if (anchor == nullptr)
                    continue;
                const int base = baseOf(anchor);

    // Hard condition: every slot is a Cliff cell, free, with an exactly matching height
                int used = 0;
                bool ok = true;
                for (int s = 0; s < slotCount && ok; ++s)
                {
                    const int x = ax + slots[s].col;
                    const int y = ay + slots[s].row;
                    if (!CellExists(x, y)) { ok = false; break; }
                    const MapCell* c = GetCellAt(x, y);
                    if (c == nullptr) { ok = false; break; }
                    const size_t idx = static_cast<size_t>(y) * stride + x;
                    if (!isCliff[idx] || placed[idx]) { ok = false; break; }
                    if (c->Level != base + slots[s].z) { ok = false; break; }
                    ++used;
                }
                if (!ok)
                    continue;

    // Adjacency match: a slot's 4-neighbour is Cliff and covered by this template -> points; is Cliff
    // but not covered -> penalty (it leaves a fragment behind).
                int contacts = 0;
                int misses = 0;
                for (int s = 0; s < slotCount; ++s)
                {
                    const int x = ax + slots[s].col;
                    const int y = ay + slots[s].row;
                    for (int d = 0; d < 8; d += 2)
                    {
                        const int nx = x + kDirX[d];
                        const int ny = y + kDirY[d];
                        if (!CellExists(nx, ny))
                            continue;
                        const size_t nidx = static_cast<size_t>(ny) * stride + nx;
                        if (!isCliff[nidx])
                            continue;
                        if (coveredBy(fp, nx - ax, ny - ay))
                            ++contacts;
                        else
                            ++misses;
                    }
                }

                const int score = used * 240 + contacts * 36 - misses * 18
                    + static_cast<int>(CoordHash(ax, ay,
                          static_cast<uint32_t>(tile) * 97u + 11u) % 13u);
                cands.push_back(Cand{ score, static_cast<int16_t>(ax),
                                      static_cast<int16_t>(ay),
                                      static_cast<uint8_t>(tile) });
            }
        }
    }

    if (cands.empty())
        return;

    // ---- 3. sort: score desc -> y -> x -> tile (fully deterministic) --------
    std::stable_sort(cands.begin(), cands.end(),
                     [](const Cand& a, const Cand& b)
                     {
                         if (a.score != b.score) return a.score > b.score;
                         if (a.ay != b.ay)       return a.ay < b.ay;
                         if (a.ax != b.ax)       return a.ax < b.ax;
                         return a.tile < b.tile;
                     });

    // ---- 4. greedy placement ----------------------------------------------
    int covered = 0;
    for (const Cand& cand : cands)
    {
        const IsoFootprint* fp = FootprintForTile(shoreTileIndex_ + cand.tile - 1);
        if (fp == nullptr)
            continue;
        const MapCell* anchor = GetCellAt(cand.ax, cand.ay);
        if (anchor == nullptr)
            continue;
        const int base = baseOf(anchor);

        int slotCount = 0;
        struct Slot { int col, row; int z; } slots[24];
        int zi = 0;
        for (int row = 0; row < fp->h; ++row)
        {
            for (int col = 0; col < fp->w; ++col)
            {
                if (((fp->mask >> (row * fp->w + col)) & 1ULL) == 0)
                    continue;
                slots[slotCount++] = Slot{ col, row, fp->z[zi++] };
            }
        }

        bool ok = true;
        for (int s = 0; s < slotCount && ok; ++s)
        {
            const int x = cand.ax + slots[s].col;
            const int y = cand.ay + slots[s].row;
            if (!CellExists(x, y)) { ok = false; break; }
            const MapCell* c = GetCellAt(x, y);
            if (c == nullptr) { ok = false; break; }
            const size_t idx = static_cast<size_t>(y) * stride + x;
            if (!isCliff[idx] || placed[idx]) { ok = false; break; }
            if (c->Level != base + slots[s].z) { ok = false; break; }
        }
        if (!ok)
            continue;

        for (int s = 0; s < slotCount; ++s)
        {
            const int x = cand.ax + slots[s].col;
            const int y = cand.ay + slots[s].row;
            MapCell* c = GetCellAt(x, y);
            c->IsoTileTypeIndex = shoreTileIndex_ + cand.tile - 1;
    // Cliff / ramp art has a single TMP frame per piece, so Height must be 0 (see the subCell
    // handling in PlaceIsoTile).
            c->Height = 0;
            c->Level = base + slots[s].z;
            placed[static_cast<size_t>(y) * stride + x] = 1;
            ++covered;
        }
    }

    // ---- 5. fallback: cover the remaining Cliff cells with 1x1 pieces -------
    static const int kLowSingles[3]  = { 12, 13, 14 };
    static const int kHighSingles[8] = { 26, 29, 30, 33, 34, 38, 39, 40 };
    int fallback = 0;
    for (const OldTile& art : oldArt)
    {
        const size_t idx = static_cast<size_t>(art.y) * stride + art.x;
        if (placed[idx])
            continue;
        MapCell* c = GetCellAt(art.x, art.y);
        if (c == nullptr)
            continue;
        const int base = baseOf(c);
        const bool high = (c->Level > base);
        const uint32_t h = CoordHash(art.x, art.y, 0xBEE5u);
        const int tile = high ? kHighSingles[h % 8] : kLowSingles[h % 3];
        c->IsoTileTypeIndex = shoreTileIndex_ + tile - 1;
        c->Height = 0;
        c->Level = base + (high ? 4 : 0);
        placed[idx] = 1;
        ++covered;
        ++fallback;
    }

    // ---- 6. coverage guard: below 80% the rebuild counts as failed, roll back -
    const int wanted = static_cast<int>(oldArt.size());
    if (covered * 5 < wanted * 4)
    {
        for (const OldTile& art : oldArt)
        {
            MapCell* c = GetCellAt(art.x, art.y);
            if (c == nullptr)
                continue;
            c->IsoTileTypeIndex = art.tile;
            c->Height = art.height;
            c->Level = art.level;
        }
        DiagLog("CLIFF-REBUILD aborted covered=%d/%d", covered, wanted);
        return;
    }

    DiagLog("CLIFF-REBUILD pieces covered=%d/%d fallback=%d",
            covered, wanted, fallback);
}

    #endif   // [withdrawn] cliff piece rebuild

// ============================================================================
    // FinalTerrainAudit - final terrain audit
//
    // Every metric is a linear scan (O(N)) over the final tile grid and depends on no intermediate
    // state. The first round only measures, it never repairs: take the defect baseline first, so
    // every later change can be compared against the same numbers.
//
    // Criterion notes:
    //   * cliffAdjWater / cliffAdjShore are "8-neighbour" proxy criteria, slightly wider than the real
    //     footprint overlap (they count neighbouring but legal layouts as defects). They are there for
    //     trend comparison, not as hard gates - the hard (footprint level) ones are counted once seam
    //     arbitration is wired in.
    //   * levelStepOver4 counts the edges whose 4-neighbour |dLevel| > 4: CliffMask only recognises
    //     "exactly 4 higher", so a difference of 8 produces no cliff face at all, and only this count
    //     can find it.
    //   * longestCliffRun / longestShoreRun is the longest run of one tile along X / Y and maps
    //     directly to the "same corner over and over" look.
// ============================================================================
MapGenConnections::Audit RandomMapGenerator::FinalTerrainAudit()
{
    terrainAudit_ = TerrainAuditStats{};

    if (cellSlots_ == nullptr)
    {
        DiagLog("TERRAIN-AUDIT failed: no cell array");
        MapGenConnections::Audit audit;
        audit.issues.push_back({"empty_map"});
        terrainAudit_.connectionHardErrors = 1;
        return audit;
    }

    TerrainAuditStats& st = terrainAudit_;
    const auto scene = CaptureTerrainConnections();
    auto connections = AuditTerrainConnections(scene, "final");
    MapGenConnections::AuditBridgeRepairHuts(scene, connections);
    MapGenConnections::AuditShoreCoverage(scene, connections);
    const bool wholeHighways = config_.highwayDensity > 0 && !config_.editorSelection[0];
    if (wholeHighways) {
        auto spacing = MapGenConnections::HighwaySpacingIssue(scene);
        if (!spacing.code.empty()) connections.issues.push_back(std::move(spacing));
    }
    const bool requiredCore = RequiresCoreHighway();
    if (requiredCore || PrefersIslandHighwaySplit()) {
        const auto division = MapGenConnections::FindBalancedHighway(scene,NeedsHighwayCliffCrossing());
        if (requiredCore && !division.Balanced())
            connections.issues.push_back({"highway_core_missing",0,0,-1,-1,30,0});
        DiagLog("HIGHWAY-CORE final=%d area=%d,%d bends=%d cells=%zu", division.Balanced(),
            division.smaller, division.larger, division.bends, division.centerline.size());
        DiagLog("HIGHWAY-CORE cliff-rise=%d",division.cliffRise);
        for (size_t i = 0; i < division.centerline.size(); ++i) {
            const auto at = division.centerline[i];
            if (i == 0 || i+1 == division.centerline.size()
                || (division.centerline[i-1].first != division.centerline[i+1].first
                    && division.centerline[i-1].second != division.centerline[i+1].second))
                DiagLog("HIGHWAY-CORE vertex=%d,%d",at.first,at.second);
        }
    }
    for (auto& issue : connections.issues)
        if (issue.code == "beach_missing") issue.hard = true;
    MapGenConnections::AuditCliffStyle(scene, connections);
    MapGenConnections::AuditShoreStyle(scene, connections);
    st.connectionHardErrors=connections.HardErrors();
    st.cliffOpenPorts=connections.Count("cliff_port");
    st.shoreOpenPorts=connections.Count("shore_port");
    st.structuralOverlaps=connections.Count("effective_cell_overlap");
    st.fillerOnlyLoops=connections.Count("filler_only_loop");
    DiagLog("CONNECTION-AUDIT hard=%d cliff-open=%d shore-open=%d overlaps=%d filler-loops=%d",
        st.connectionHardErrors,st.cliffOpenPorts,st.shoreOpenPorts,st.structuralOverlaps,st.fillerOnlyLoops);
    for(size_t i=0;i<connections.issues.size() && i<32;++i) {
        const auto&v=connections.issues[i];
        DiagLog("CONNECTION-ISSUE %s (%d,%d) tile=%d other=%d expected=%d actual=%d hard=%d",
            v.code.c_str(),v.x,v.y,v.tile,v.otherTile,v.expected,v.actual,v.hard?1:0);
    }

    // ---- family test (same base addresses + widths as IsCliffFamilyTile) ----
    const int shoreBase = shorePieces_;
    const int cliffBase = shoreTileIndex_;
    const int rampBase  = cliffRampsIndex_;
    const int wcliffBase = waterCliffsIndex_;

    auto isShore = [shoreBase](int tile) {
        return shoreBase >= 0 && tile >= shoreBase && tile < shoreBase + 42;
    };
    auto isCliff = [cliffBase](int tile) {
        return cliffBase >= 0 && tile >= cliffBase && tile < cliffBase + 40;
    };
    auto isRamp = [rampBase](int tile) {
        return rampBase >= 0 && tile >= rampBase && tile < rampBase + 20;
    };
    auto isWaterCliff = [wcliffBase](int tile) {
        return wcliffBase >= 0 && tile >= wcliffBase && tile < wcliffBase + 28;
    };

    static const int kDx[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    static const int kDy[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };

    // Staircase-chain metric: same-level turn windows appear back to back along the diagonal, i.e. the
    // quantified form of "corner cliff pieces packed together". An axis-aligned cliff line is mask
    // 5/10 (never part of a chain), and a rounded outline leaves the diagonal direction quickly, so
    // the chain breaks naturally; only a genuine 45-degree staircase boundary forms a long chain.
    auto windowMaskAt = [&](int wx, int wy, int level) -> int
    {
        const MapCell* w0 = GetCellAt(wx, wy);
        const MapCell* w1 = GetCellAt(wx + 1, wy);
        const MapCell* w2 = GetCellAt(wx + 1, wy + 1);
        const MapCell* w3 = GetCellAt(wx, wy + 1);
        if (w0 == nullptr || w1 == nullptr || w2 == nullptr || w3 == nullptr)
            return 0;
        int mask = 0;
        if (w0->Level >= level) mask |= 1;
        if (w1->Level >= level) mask |= 2;
        if (w2->Level >= level) mask |= 4;
        if (w3->Level >= level) mask |= 8;
        return (mask == 0 || mask == 15) ? 0 : mask;
    };
    auto isTurnMask = [](int mask) -> bool
    {
        return mask == 1 || mask == 2 || mask == 4 || mask == 8
            || mask == 7 || mask == 11 || mask == 13 || mask == 14;
    };

    {
        std::map<int, int> stairPrevRow;   // key = x*4 + levelStep -> run length
        std::map<int, int> stairCurRow;
        int stairLastY = INT_MIN;
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int x = CellX(cell), y = CellY(cell);
            if (y != stairLastY)
            {
                stairPrevRow.swap(stairCurRow);
                stairCurRow.clear();
                stairLastY = y;
            }
            const MapCell* window[4] = { cell, GetCellAt(x + 1, y),
                                        GetCellAt(x + 1, y + 1), GetCellAt(x, y + 1) };
            if (window[1] == nullptr || window[2] == nullptr || window[3] == nullptr)
                continue;
            int lo = cell->Level, hi = cell->Level;
            for (const MapCell* c : window)
            {
                lo = (std::min)(lo, c->Level);
                hi = (std::max)(hi, c->Level);
            }
            for (int level = lo + 4; level <= hi; level += 4)
            {
                int mask = 0;
                for (int k = 0; k < 4; ++k)
                    if (window[k]->Level >= level) mask |= 1 << k;
                if (isTurnMask(mask))
                {
                    ++st.cliffContourTurns;
                    bool diagonalRun = false;
                    for (int dx : { -1, 1 })
                    {
                        int previous = 0;
                        const int ox[4] = {0,1,1,0}, oy[4] = {0,0,1,1};
                        for (int k = 0; k < 4; ++k)
                        {
                            const MapCell* p = GetCellAt(x + dx + ox[k], y - 1 + oy[k]);
                            if (p != nullptr && p->Level >= level) previous |= 1 << k;
                        }
                        if (previous == mask) diagonalRun = true;
                    }
                    if (!diagonalRun) ++st.cliffContourBends;

                    const int step = (level - baseLevel_) / 4;
                    const int key = x * 4 + (step & 3);
                    int run = 1;
                    for (int d = 0; d < 2; ++d)
                    {
                        const int px = x + (d == 0 ? -1 : 1);
                        const int pm = windowMaskAt(px, y - 1, level);
                        if (!isTurnMask(pm))
                            continue;
                        const auto prev = stairPrevRow.find(px * 4 + (step & 3));
                        run = (std::max)(run, 1 + (prev != stairPrevRow.end()
                                                       ? prev->second : 1));
                    }
                    stairCurRow[key] = run;
                    st.longestStairRun = (std::max)(st.longestStairRun, run);
                }
                else if (mask == 5 || mask == 10)
                {
                    st.cliffContourTurns += 2;
                    st.cliffContourBends += 2;
                }
            }
            for (int k : { 1, 3 })
                st.cliffContourEdges += std::abs(cell->Level - window[k]->Level) / 4;
        }
    }

    // Whether the 8 neighbours contain water / a shore piece / a cliff piece. Out-of-bounds cells are skipped (not treated as water).
    auto anyNeighbour = [&](const MapCell* cell, int mode) -> bool
    {
        const int cx = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
        const int cy = static_cast<int>(static_cast<uint32_t>(cell->MapCoords) >> 16);
        for (int d = 0; d < 8; ++d)
        {
            const int nx = cx + kDx[d];
            const int ny = cy + kDy[d];
            if (!CellExists(nx, ny))
                continue;
            const MapCell* n = CellAt(nx, ny);
            if (n == nullptr)
                continue;
            const int tile = n->IsoTileTypeIndex;
            if (mode == 0 && IsWaterTile(n)) return true;
            if (mode == 1 && isShore(tile)) return true;
            if (mode == 2 && isCliff(tile)) return true;
        }
        return false;
    };

    int cliffSlotUsed[40] = {};
    int shoreVariantUsed[42] = {};

    // ---- first pass: per-cell counting ------------------------------------
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            ++st.cells;
            const int tile = cell->IsoTileTypeIndex;

            if (IsWaterTile(cell))                       ++st.waterCells;
            if (isShore(tile))                           ++st.shoreCells;
            if (isCliff(tile))                           ++st.cliffCells;
            if (isRamp(tile))                            ++st.rampCells;
            if (isWaterCliff(tile))                      ++st.waterCliffCells;
            if (IsPlaceholderTile(cell))                 ++st.bareCells;
    // Mind the base plane: MapCell starts with Level = baseLevel_ (4), so "ground" is not 0. Plateau
    // area must be counted as "above the base plane", otherwise the whole map counts as plateau.
            if (cell->Level > baseLevel_)                ++st.highCells;

            if (isShore(tile))       ++shoreVariantUsed[tile - shoreBase];
            else if (isCliff(tile))  ++cliffSlotUsed[tile - cliffBase];

            if (isCliff(tile))
            {
                if (anyNeighbour(cell, 0)) ++st.cliffAdjWater;
                if (anyNeighbour(cell, 1)) ++st.cliffAdjShore;
            }
            if (isRamp(tile) && anyNeighbour(cell, 0))
                ++st.rampAdjWater;
            if (isShore(tile) && anyNeighbour(cell, 2))
                ++st.shoreAdjCliff;

    // 4-neighbour height difference (only E / S, so no edge is counted twice)
            const int cx = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
            const int cy = static_cast<int>(static_cast<uint32_t>(cell->MapCoords) >> 16);
            static const int kEdgeX[2] = { 1, 0 };
            static const int kEdgeY[2] = { 0, 1 };
            for (int e = 0; e < 2; ++e)
            {
                const int nx = cx + kEdgeX[e];
                const int ny = cy + kEdgeY[e];
                if (!CellExists(nx, ny))
                    continue;
                const MapCell* n = CellAt(nx, ny);
                if (n == nullptr)
                    continue;
                int diff = cell->Level - n->Level;
                if (diff < 0) diff = -diff;
                if (diff > 4)
                    ++st.levelStepOver4;
            }
        }
    }

    for (int i = 0; i < 40; ++i)
        if (cliffSlotUsed[i] > 0) ++st.cliffSlotKinds;
    for (int i = 0; i < 42; ++i)
        if (shoreVariantUsed[i] > 0) ++st.shoreVariantKinds;

    // ---- second pass: longest run of one tile (along +X and +Y) ------------
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int tile = cell->IsoTileTypeIndex;
            const bool cliff = isCliff(tile);
            const bool shore = isShore(tile);
            if (!cliff && !shore)
                continue;

            const int cx = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
            const int cy = static_cast<int>(static_cast<uint32_t>(cell->MapCoords) >> 16);

            for (int axis = 0; axis < 2; ++axis)
            {
                const int nx = cx - (axis ? 0 : 1);
                const int ny = cy - (axis ? 1 : 0);
                if (CellExists(nx, ny))
                {
                    const MapCell* prev = CellAt(nx, ny);
                    if (prev != nullptr && prev->IsoTileTypeIndex == tile)
    continue;   // not the start of a run
                }

                int run = 0;
                int px = cx;
                int py = cy;
                while (CellExists(px, py))
                {
                    const MapCell* c = CellAt(px, py);
                    if (c == nullptr || c->IsoTileTypeIndex != tile)
                        break;
                    ++run;
                    px += axis ? 0 : 1;
                    py += axis ? 1 : 0;
                }

                if (cliff && run > st.longestCliffRun) st.longestCliffRun = run;
                if (shore && run > st.longestShoreRun) st.longestShoreRun = run;
            }
        }
    }

    // ---- third pass: plateau connected blocks (4-connected, Level > 0) -----
    {
    // The slot array is [y * slotStride_ + x], so the whole extent is slotRows_ * slotStride_ and
    // must not be sized by mapWidth alone (large maps would run out of bounds).
        std::vector<uint8_t> seen(static_cast<size_t>(slotRows_)
                                  * static_cast<size_t>(slotStride_), 0);
        std::vector<MapCell*> stack;

        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            if (cell->Level <= baseLevel_)
                continue;
            const int cx = static_cast<int16_t>(cell->MapCoords & 0xFFFF);
            const int cy = static_cast<int>(static_cast<uint32_t>(cell->MapCoords) >> 16);
            const size_t idx = static_cast<size_t>(cy) * static_cast<size_t>(slotStride_)
                               + static_cast<size_t>(cx);
            if (seen[idx])
                continue;

            ++st.plateauBlocks;
            stack.clear();
            stack.push_back(cell);
            seen[idx] = 1;
            while (!stack.empty())
            {
                MapCell* cur = stack.back();
                stack.pop_back();
                const int ux = static_cast<int16_t>(cur->MapCoords & 0xFFFF);
                const int uy = static_cast<int>(static_cast<uint32_t>(cur->MapCoords) >> 16);
                for (int d = 0; d < 4; ++d)
                {
                    const int nx = ux + ((d == 0) ? 1 : (d == 1) ? -1 : 0);
                    const int ny = uy + ((d == 2) ? 1 : (d == 3) ? -1 : 0);
                    if (!CellExists(nx, ny))
                        continue;
                    MapCell* n = CellAt(nx, ny);
                    if (n == nullptr || n->Level <= baseLevel_)
                        continue;
                    const size_t nidx = static_cast<size_t>(ny) * static_cast<size_t>(slotStride_)
                                        + static_cast<size_t>(nx);
                    if (seen[nidx])
                        continue;
                    seen[nidx] = 1;
                    stack.push_back(n);
                }
            }
        }
    }

    {
        std::set<std::tuple<int, int, int>> checked;
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            const int tile = cell->IsoTileTypeIndex;
            if (!isCliff(tile)) continue;
            const IsoFootprint* fp = FootprintForTile(tile);
            if (!fp || fp->w <= 0) continue;
            const int ax = CellX(cell) - cell->Height % fp->w;
            const int ay = CellY(cell) - cell->Height / fp->w;
            if (!checked.emplace(ax, ay, tile).second) continue;
            const int base = cell->Level - CliffSubCellZ(tile - cliffBase + 1, cell->Height);
            bool missing = false;
            int zi = 0;
            for (int row = 0; row < fp->h && !missing; ++row)
            for (int col = 0; col < fp->w; ++col)
            {
                const int h = row * fp->w + col;
                if ((fp->mask & (1ULL << h)) == 0) continue;
                const int z = fp->z[zi++];
                const MapCell* c = GetCellAt(ax + col, ay + row);
                if (!c) continue; // Frames outside the actual map diamond are clipped.
                if (!isCliff(c->IsoTileTypeIndex) || c->Level != base + z)
                    missing = true;
                else
                    missing = c->IsoTileTypeIndex != tile || c->Height != h;
                if (missing) break;
            }
            if (missing) ++st.cliffPartial;
        }
    }
    st.fallbackPieces = cliffFallbackUsed_;
    st.seamFixes = seamFixes_;

    // ---- output ------------------------------------------------------------
    // DiagLog is off by default (the header says why: it slows generation down and drops a log into
    // the game folder). The audit is only 5 lines per map and is the acceptance reference for every
    // later change, so it is switched on for this one call and restored right after, leaving the
    // other passes and logs untouched.
#if RMG_DEV
    const bool diagWasEnabled = s_bDiagLogEnabled;
    s_bDiagLogEnabled = true;

    DiagLog("TERRAIN-AUDIT params landType=%d water=%d rugged=%d access=%d "
            "cliffMassifs=%d cliffTerraces=%d coastMeander=%d",
            static_cast<int>(config_.landType), globalOptions_.waterAmount,
            globalOptions_.ruggedness, globalOptions_.accessibility,
            globalOptions_.cliffMassifs, globalOptions_.cliffTerraces,
            globalOptions_.coastMeander);

    DiagLog("TERRAIN-AUDIT cells=%d water=%d shore=%d cliff=%d ramp=%d "
            "watercliff=%d bare=%d high=%d",
            st.cells, st.waterCells, st.shoreCells, st.cliffCells, st.rampCells,
            st.waterCliffCells, st.bareCells, st.highCells);

    DiagLog("TERRAIN-AUDIT seams cliff-adj-water=%d cliff-adj-shore=%d "
            "shore-adj-cliff=%d ramp-adj-water=%d",
            st.cliffAdjWater, st.cliffAdjShore, st.shoreAdjCliff, st.rampAdjWater);

    DiagLog("TERRAIN-AUDIT height level-step>4=%d plateau-cells=%d plateau-blocks=%d",
            st.levelStepOver4, st.highCells, st.plateauBlocks);
    DiagLog("TERRAIN-AUDIT contour edges=%d turns=%d turns-per-100=%d stair-run=%d",
            st.cliffContourEdges, st.cliffContourTurns,
            st.cliffContourEdges > 0 ? 100 * st.cliffContourTurns / st.cliffContourEdges : 0,
            st.longestStairRun);

    DiagLog("TERRAIN-AUDIT variety cliff-slot-kinds=%d shore-variant-kinds=%d "
            "longest-cliff-run=%d longest-shore-run=%d",
            st.cliffSlotKinds, st.shoreVariantKinds, st.longestCliffRun,
            st.longestShoreRun);

    // Hard gates: cliff-partial and watercliff must be 0; the rest are look metrics.
    DiagLog("TERRAIN-AUDIT gate cliff-partial=%d watercliff=%d fallback=%d "
            "seam-fixes=%d fail=%d",
            st.cliffPartial, st.waterCliffCells, st.fallbackPieces,
            st.seamFixes, cliffPieceFail_);

    s_bDiagLogEnabled = diagWasEnabled;
#endif
    return connections;
}
