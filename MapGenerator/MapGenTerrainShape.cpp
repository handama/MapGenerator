// ============================================================================
// MapGenTerrainShape.cpp - 移植侧「地形整形」pass 容器（非原版）
//
// 为什么单独开一个翻译单元：MapGenRiver.cpp（200KB+）与 MapGenMakingSub.cpp
// （210KB+）已经过载，而这一批 pass 之间共享同一套判定（坐标哈希变体选择、
// 落格预检、接缝裁决、终态审计）。集中在这里既避免继续膨胀既有文件，也让
// 「哪一段是新加的」一目了然。既有文件只保留调用点。
//
// 本文件包含（按接入顺序）：
//   CoordHash / PickVariant     确定性变体选择，替代 roll % 3 / roll & 1
//   CliffFootprintFits          落格预检：footprint 不得覆盖水 / 岸片 / 他族格
//   ResolveTerrainSeams         接缝裁决：残缺崖片整片回退 + 裸格补绿地
//   BuildCliffPlateaus          多块多级台地
//   TrimUnwallableCliffRim      可砌墙边界修剪（只削一圈）
//   EnforceMaxLevelStep         高度差收敛到一级（4）
//   RoughenCliffEdges           崖线曲折（长直段插凸角）
//   MeanderCoastline            岸线曲折（小海湾 / 岬角）
//   FinalTerrainAudit           终态地形审计：把观感问题量化成可比数字
//
// 硬约束：任何判定都不消耗 rng_（同种子必须可复现）；崖片与水面的关系只按
// 「落格集合是否重叠」判定，不设邻接距离阈值；全程不使用 WaterCliffs 族。
// ============================================================================

#include "pch.h"
#include "MapGen.h"

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace
{
    // 家族区间判定：base < 0 表示该族未加载（缺 theater INI），一律不算命中。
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

    // 方向表：0=N, 1=NE, 2=E, 3=SE, 4=S, 5=SW, 6=W, 7=NW
    const int kDirX[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    const int kDirY[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };

    // 单格降级片：全是 1×1，z=4 的墙头片优先。多格片放不下时按这个顺序试。
    const int kCliffFallbackSlots[8] = { 38, 34, 33, 39, 40, 26, 29, 30 };

    // ---- 排障开关（不需要重新编译）------------------------------------------
    //   RMG_NOMEANDER=1        跳过岸线曲折
    //   RMG_NOPLATEAU=1        跳过 多块台地 / 可砌墙修剪 / 落差收敛 / 崖线曲折
    //   RMG_NOSEAMROLLBACK=1   跳过接缝裁决里的「残缺片整片回退」
    // 这三个 pass 都属于观感改造，出错时用它们把范围缩到最小再定位。
    bool EnvFlagSet(const char* name)
    {
        char buf[16] = {};
        const DWORD n = ::GetEnvironmentVariableA(name, buf, sizeof(buf));
        return n > 0 && buf[0] != '0';
    }

    // EnvFlagSet 的反义：显式置 0 关闭（默认开启）。
    bool EnvFlagOff(const char* name)
    {
        char buf[16] = {};
        const DWORD n = ::GetEnvironmentVariableA(name, buf, sizeof(buf));
        return n > 0 && buf[0] == '0';
    }
}

// ---------------------------------------------------------------------------
// CoordHash - 无状态坐标哈希
//
// 为什么不用 rng_：变体选择原来用 roll % 3 / roll & 1，是纯白噪声 —— 相邻两
// 格各自独立掷点，于是同一处转角会被反复选中同一个变体（用户报的「转角大量
// 重复」）。而如果改成「用 rng_ 做确定性轮转」，代价是抽取次数一变，后面所有
// 阶段的随机序列全部错位，回归面不可控。坐标哈希同时满足「同格恒定」「可复现」
// 「不动 rng_」三个要求。
//
// salt 用来区分用途（岸片 / 崖片 / 纠正 / 岸线曲折…），互不干扰。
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
// PickVariant - 在 [base, base + count) 里选一个变体，避开 avoid1 / avoid2
//
// 命中避让值时顺序前移（确定性重试），因此相邻已铺片不会拿到同一个变体，
// 而同一格的结果永远一致。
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
// CliffFootprintFits - 落格预检（唯一硬约束）
//
// 判据只有三条，不做任何邻接距离限制：
//   1. footprint 每一格都必须存在于菱形内；
//   2. 不得盖住水格（PlaceIsoTile 对水零容忍，硬闯只会让整片半途放弃）；
//   3. 不得盖住岸片族格，也不得盖住其它非占位格（他族已占用）。
// 已经是崖族格的格按 PlaceIsoTile 的语义「跳过」，不算冲突。
//
// 这正是「崖壁可以贴着岸线外侧落」的实现：只要落格集合不重叠就行。
// ============================================================================
bool RandomMapGenerator::CliffFootprintFits(const MapCell* anchor, int slot) const
{
    if (anchor == nullptr || slot < 1 || slot > 40)
        return false;

    const IsoFootprint* fp = FootprintForTile(shoreTileIndex_ + slot - 1);
    if (fp == nullptr || fp->w <= 0 || fp->h <= 0)
        return false;

    const int ax = CellX(anchor);
    const int ay = CellY(anchor);

    int zIndex = 0;
    for (int row = 0; row < fp->h; ++row)
    {
        for (int col = 0; col < fp->w; ++col)
        {
            const int bit = row * fp->w + col;
            if (((fp->mask >> bit) & 1ULL) == 0)
                continue;
            const int level = anchor->Level + fp->z[zIndex++];
            if (level < 0 || level > kMaxTerrainLevel)
                return false;

            const int x = ax + col;
            const int y = ay + row;
            if (!CellExists(x, y))
                return false;               // 出界：半片会露在外面

            const MapCell* c = GetCellAt(x, y);
            if (c == nullptr)
                return false;
            if (IsWaterTile(c))
                return false;

            const int t = c->IsoTileTypeIndex;
            if (InRange(t, shorePieces_, 42))
                return false;
            if (!IsPlaceholderTile(c) && !InRange(t, shoreTileIndex_, 40))
                return false;
        }
    }
    return true;
}

// ============================================================================
// ResolveTerrainSeams - 接缝裁决
//
// PlaceIsoTile 的语义是「逐格写，遇到第一格写不进去就整片放弃」。多格崖片
// 因此经常只落了一半：已经写进去的墙体留着，剩下的格子空着 —— 这就是用户看到的
// 「缺墙 / 错砖 / 裸格」。事前的 CliffFootprintFits 已经把大部分情况拦住，
// 这个 pass 负责收尾：
//
//   R1 残缺片（同一片的落格有的成功有的失败）整片回退：把已落格恢复成裸地，
//      Level 压回该片的最低级，让它变成一段没有崖面的缓坡，而不是半截墙。
//   R2 裸格填补：占位格且 8 邻已有 ≥6 格非占位、且自身不挨水 → 补绿地。
//      （挨水的裸格留给 FillGreenPlaceholders / 岸线，避免把绿地铺到水线。）
//
// 不做「保留崖片、改岸片」的路径：岸线必须与水陆边界连续。
// ============================================================================
void RandomMapGenerator::ResolveTerrainSeams()
{
    if (cellSlots_ == nullptr)
        return;

    // ---- R1：残缺崖片整片回退 ---------------------------------------------
    // RMG_NOSEAMROLLBACK=1 可以整体关掉这一步（回退会改动已落成的瓦片，
    // 属于风险最高的一步，排障时优先排除它）。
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
            continue;                       // 完整落成 / 完全没落：不处理

        // 被拒的格现在长什么样，决定这片是真残缺还是「正常的重叠」。
        //   * 已经是崖族格（别的片/RepairCliffPieces 改写过）→ 正常重叠，不动；
        //   * 仍是占位格或落成了岸片/水 → 这片在这里确实缺了一块，才回退。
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

        // 该片已落格的最低 Level：回退后整片回到这个高度，不留台阶。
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
            // 只清理「仍然是这一片自己的 tile」的格：后续片 / RepairCliffPieces
            // 可能已经把某格改写成别的崖片，那种格不能动，否则会打穿别人的墙。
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

    // ---- R2：裸格填补 -----------------------------------------------------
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
                continue;                   // 水线留给岸线处理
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
        if (c == nullptr || !IsPlaceholderTile(c) || IsWaterTile(c)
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

// ============================================================================
// BuildCliffPlateaus - 多块多级台地
//
// 资格快照、完整占地隔离、整层提交；层间保留原版坡件所需的平地。
// 种子排序与轮廓来自配置派生的坐标哈希，不消耗 rng_。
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
    for (MapRegion* region : regions_)
        if (region != nullptr) region->level -= shift;
    DiagLog("TERRAIN-DATUM shift=%d base=%d", shift, baseLevel_);
}

bool RandomMapGenerator::BuildCliffPlateaus()
{
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return false;

    const int terraces = (std::max)(1, (std::min)(globalOptions_.cliffTerraces, 3));
    // 悬崖密度（0..100，默认 50）+ 面积缩放：以 90x90 可见面积为基准，
    // cliffDensity=50 时维持 cliffMassifs 的基准数量；更大的地图按面积比例
    // 增加数量（180x180 约 4 倍），不超过 90x90 的地图保持基准数量不缩水。
    // 0 = 不生成任何台地（MakeRegions 侧还会跳过整条悬崖链）。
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
    struct Candidate { int x, y, base; uint32_t rank; };
    std::vector<Candidate> candidates;
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* c = it.Next())
    {
        if (!IsPlaceholderTile(c) || IsWaterTile(c) || c->SlopeIndex != 0
            || c->OverlayTypeIndex >= 0)
            continue;
        const int x = CellX(c), y = CellY(c);
        bool clear = true;
        for (int dy = -3; dy <= 3 && clear; ++dy)
        for (int dx = -3; dx <= 3; ++dx)
        {
            const MapCell* n = GetCellAt(x + dx, y + dy);
            if (n == nullptr || !IsPlaceholderTile(n) || IsWaterTile(n)
                || n->Level != c->Level || n->SlopeIndex != 0
                || n->OverlayTypeIndex >= 0)
            {
                clear = false;
                break;
            }
        }
        if (!clear)
            continue;
        usable[x + side * y] = 1;
        candidates.push_back(Candidate{ x, y, c->Level, CoordHash(x, y, salt) });
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
        if (a.rank != b.rank) return a.rank < b.rank;
        if (a.y != b.y) return a.y < b.y;
        return a.x < b.x;
    });

    struct Massif { int x, y, rx, ry; };
    std::vector<Massif> placed;
    int raised = 0;
    // 层级阶梯泛化：全层块约占 1/4，中间层各占约 1/6，其余单层块补足。
    // want 较小时退化为旧行为（1 全层 + 1 次层 + 单层补足）。
    std::vector<int> tierQuota(terraces + 1, 0);
    std::vector<int> tierPlaced(terraces + 1, 0);
    tierQuota[terraces] = (std::max)(1, want / 4);
    for (int tier = 2; tier < terraces; ++tier)
        tierQuota[tier] = (std::max)(1, want / 6);
    tierQuota[1] = want;
    for (int pass = terraces; pass >= 1
         && static_cast<int>(placed.size()) < want; --pass)
    for (const Candidate& c : candidates)
    {
        if (static_cast<int>(placed.size()) >= want
            || tierPlaced[pass] >= tierQuota[pass])
            break;
        const uint32_t h = CoordHash(c.x, c.y, salt ^ 0x51C7u);
        const int layers = pass;
        if (c.base < 0 || c.base + 4 * layers > kMaxTerrainLevel)
            continue;
        const int form = layers == 3 ? 0
            : 1 + (tierPlaced[pass] + static_cast<int>(salt % 3)) % 3;
        const int radius = layers == 1 ? 12 + static_cast<int>(h % 12)
            : 7 + (layers - 1) * 11 + static_cast<int>(h % 4);
        const int rx = radius;
        const int ry = radius + static_cast<int>((h >> 8) % 4);
        bool clear = true;
        if (!usable[c.x + side * c.y] || GetCellAt(c.x, c.y)->Level != c.base)
            continue;
        for (int dy = -ry; dy <= ry && clear; ++dy)
        for (int dx = -rx; dx <= rx; ++dx)
        {
            const int x = c.x + dx, y = c.y + dy;
            const MapCell* cell = GetCellAt(x, y);
            if (cell == nullptr)
            {
                clear = false;
                break;
            }
        }
        if (!clear)
            continue;

        const auto noise = [&](int x, int y, int scale, uint32_t seed) {
            const int qx = (x + 128 * scale) / scale - 128;
            const int qy = (y + 128 * scale) / scale - 128;
            const int fx = x - qx * scale, fy = y - qy * scale;
            const int a = static_cast<int>(CoordHash(qx, qy, seed) % 257) - 128;
            const int b = static_cast<int>(CoordHash(qx + 1, qy, seed) % 257) - 128;
            const int d = static_cast<int>(CoordHash(qx, qy + 1, seed) % 257) - 128;
            const int e = static_cast<int>(CoordHash(qx + 1, qy + 1, seed) % 257) - 128;
            return (a * (scale-fx) * (scale-fy) + b * fx * (scale-fy)
                + d * (scale-fx) * fy + e * fx * fy) / (scale * scale);
        };
        // 轮廓多样性：2..4 片哈希旋转的椭圆叶（打破轴向长直段），卫星叶
        // 叶心限制在中央叶内（±min(rx,ry)/3），保证并集轮廓不会裂成两块。
        // 参数组合由 Tests/ContourStudy.py 扫参验证：最长轴向直段 14..23、
        // 无断块、锚点充足。
        // 排障开关（不需要重新编译）：RMG_SHAPE_ROT / RMG_SHAPE_OCT2 /
        // RMG_SHAPE_WARP 置 0 分别关闭叶旋转 / 第二噪声八度 / 距离场扭曲。
        const bool shapeRot = !EnvFlagOff("RMG_SHAPE_ROT");
        const bool shapeOct2 = !EnvFlagOff("RMG_SHAPE_OCT2");
        const bool shapeWarp = !EnvFlagOff("RMG_SHAPE_WARP");
        static const int kCosQ8[24] = { 256, 247, 222, 181, 128, 66, 0, -66, -128,
            -181, -222, -247, -256, -247, -222, -181, -128, -66, 0, 66, 128, 181, 222, 247 };
        static const int kSinQ8[24] = { 0, 66, 128, 181, 222, 247, 256, 247, 222,
            181, 128, 66, 0, -66, -128, -181, -222, -247, -256, -247, -222, -181, -128, -66 };
        struct Lobe { int x, y, rx, ry, ang; };
        // 偏移与半径的经验值（Tests 二分验证）：卫星偏移 ±min/5、半径比中央
        // 叶小 8..15，并集是「带凸角的近圆」而不是长花生——花生状平直侧翼
        // 会把轴向直段拉到 24+；旋转角取 6 的倍数（0/90/180/270 度）时侧翼
        // 恰好轴对齐，同样会出超长直段，一律偏转 45 度。
        const auto ShapeAngle = [](uint32_t bits) -> int
        {
            int ang = static_cast<int>(bits % 24);
            if (ang % 6 == 0) ang = (ang + 3) % 24;
            return ang;
        };
        const int lobeCount = 2 + static_cast<int>((h >> 4) % 3);
        const int lobeOff = (std::max)(3, (std::min)(rx, ry) / 5);
        std::vector<Lobe> lobes;
        lobes.push_back(Lobe{ 0, 0, rx - 2, ry - 3,
                              shapeRot ? ShapeAngle(h >> 6) : 0 });
        for (int lobe = 0; lobe < lobeCount - 1; ++lobe)
        {
            const uint32_t hl = CoordHash(lobe, c.y, h);
            lobes.push_back(Lobe{
                static_cast<int>(hl % (2 * lobeOff + 1)) - lobeOff,
                static_cast<int>((hl >> 8) % (2 * lobeOff + 1)) - lobeOff,
                (std::max)(4, rx - 10 + static_cast<int>((hl >> 16) % 5)),
                (std::max)(4, ry - 11 + static_cast<int>((hl >> 20) % 5)),
                shapeRot ? ShapeAngle(hl >> 24) : 0 });
        }
        const int macroAngle = shapeRot ? ShapeAngle(h >> 12) : 0;
        const int w = 2 * rx + 3, rows = 2 * ry + 3;
        std::vector<int> distance(static_cast<size_t>(w) * rows, 0);
        for (int dy = -ry; dy <= ry; ++dy)
        for (int dx = -rx; dx <= rx; ++dx)
        {
            // 双八度坐标扰动：6 格尺度小抖动 + 14 格尺度中波（破平行）。
            const int amplitude = form == 0 ? 3 : 2;
            const int oct2 = shapeOct2 ? 3 : 0;
            const int u = dx + (amplitude * noise(dx, dy, 6, h)
                              + oct2 * noise(dx, dy, 14, h ^ 0x2AE1u)) / 128;
            const int v = dy + (amplitude * noise(dx, dy, 6, h ^ 0x51C7u)
                              + oct2 * noise(dx, dy, 14, (h ^ 0x2AE1u) ^ 0x51C7u)) / 128;
            bool inside = false;
            for (const Lobe& lobe : lobes)
            {
                const int64_t ex = u - lobe.x, ey = v - lobe.y;
                const int64_t xx = lobe.rx * lobe.rx, yy = lobe.ry * lobe.ry;
                const int64_t xr = (ex * kCosQ8[lobe.ang] + ey * kSinQ8[lobe.ang]) / 256;
                const int64_t yr = (-ex * kSinQ8[lobe.ang] + ey * kCosQ8[lobe.ang]) / 256;
                if (xr * xr * yy + yr * yr * xx <= xx * yy) inside = true;
            }
            if (form != 0)
            {
                const int a = (u * kCosQ8[macroAngle] + v * kSinQ8[macroAngle]) / 256;
                const int b = (-u * kSinQ8[macroAngle] + v * kCosQ8[macroAngle]) / 256;
                const int length = rx - 3;
                const int width = (std::max)(7, ry * (layers == 1 ? 48 : 65) / 100);
                const auto ellipse = [](int x, int y, int ex, int ey) {
                    return int64_t{x} * x * ey * ey + int64_t{y} * y * ex * ex
                        <= int64_t{ex} * ex * ey * ey;
                };
                if (form == 1)
                    inside = ellipse(a, b, length, width);
                else if (form == 2)
                {
                    const int bend = (a * a - length * length / 2) / (2 * length);
                    inside = ellipse(a, b - bend, length, width);
                }
                else
                {
                    const int outer = rx - 2;
                    const int cutX = rx / 2 + static_cast<int>((h >> 20) % 3);
                    const int cutR = (std::max)(5, rx * 68 / 100);
                    inside = ellipse(a, b, outer, ry - 3)
                        && !ellipse(a - cutX, b, cutR, ry * 63 / 100);
                }
            }
            if (!inside) continue;
            distance[dx + rx + 1 + (dy + ry + 1) * w] = w + rows;
        }
        for (int y = 1; y < rows - 1; ++y)
        for (int x = 1; x < w - 1; ++x)
        {
            int& d = distance[x + y * w];
            if (d == 0) continue;
            d = (std::min)(d, (std::min)(3 + (std::min)(distance[x - 1 + y * w],
                distance[x + (y - 1) * w]), 4 + (std::min)(distance[x - 1 + (y - 1) * w],
                distance[x + 1 + (y - 1) * w])));
        }
        for (int y = rows - 2; y > 0; --y)
        for (int x = w - 2; x > 0; --x)
        {
            int& d = distance[x + y * w];
            if (d == 0) continue;
            d = (std::min)(d, (std::min)(3 + (std::min)(distance[x + 1 + y * w],
                distance[x + (y + 1) * w]), 4 + (std::min)(distance[x + 1 + (y + 1) * w],
                distance[x - 1 + (y + 1) * w])));
        }
        for (int dy = -ry; dy <= ry && clear; ++dy)
        for (int dx = -rx; dx <= rx && clear; ++dx)
        {
            if (distance[dx + rx + 1 + (dy + ry + 1) * w] == 0) continue;
            const int x = c.x + dx, y = c.y + dy;
            if (!usable[x + side * y]) { clear = false; break; }
            for (int by = -5; by <= 5 && clear; ++by)
            for (int bx = -5; bx <= 5; ++bx)
            {
                const MapCell* n = GetCellAt(x + bx, y + by);
                if (!n || n->Level != c.base) { clear = false; break; }
            }
        }
        if (!clear) continue;
        int highestLayer = 0;
        std::vector<std::pair<MapCell*, int>> original;
        std::vector<std::pair<MapCell*, int>> proposed;
        // 破同心圆：距离场整体加一个低频域扭曲（幅度 6..12，尺度 ~半径/2），
        // 层线不再与外轮廓平行等距；单一标量场保证层间仍嵌套不交叉。
        const int warpAmp = shapeWarp ? 6 + static_cast<int>((h >> 28) % 7) : 0;
        const int warpScale = (std::max)(10, (rx + ry) / 4);
        for (int dy = -ry; dy <= ry; ++dy)
        for (int dx = -rx; dx <= rx; ++dx)
        {
            const int d = distance[dx + rx + 1 + (dy + ry + 1) * w];
            if (d == 0) continue;
            const int dv = d + warpAmp * noise(dx, dy, warpScale, h ^ 0x9E37u) / 128;
            int levelCount = 1, threshold = 0;
            for (int layer = 1; layer < layers; ++layer)
            {
                const uint32_t hl = CoordHash(layer, c.y, h ^ 0x314Du);
                const int axis = (hl & 1u) != 0 ? dx : dy;
                const int extent = (hl & 1u) != 0 ? rx : ry;
                const int tilt = (hl & 2u) != 0 ? axis : -axis;
                // 层距方差 ±5（chamfer）：配合 tilt 形成宽窄不一的台地面，
                // 下限仍保证 9 格坡道走廊放得下。
                const int spread = 10 * static_cast<int>((hl >> 24) % 6) / 6 - 5;
                threshold += 27 + spread + 12 * tilt / extent;
                if (dv <= threshold) break;
                ++levelCount;
            }
            MapCell* cell = GetCellAt(c.x + dx, c.y + dy);
            original.emplace_back(cell, cell->Level);
            proposed.emplace_back(cell, c.base + 4 * levelCount);
            highestLayer = (std::max)(highestLayer, levelCount);
        }
        if (!PlateauWidthFits(proposed) || !CliffLayoutFits(proposed)) continue;
        for (const auto& item : proposed) item.first->Level = item.second;
        std::vector<uint8_t> seen(static_cast<size_t>(w) * rows, 0);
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
                    if (exit || !neighbor || neighbor->Level!=high-4) continue;
                    // Shared predicate, level-only mode: region marks do not
                    // exist yet at plateau-build time. StraightRampAt later
                    // re-validates the same corridor with marks required.
                    bool valid = RampCorridorFits(x, y, nx, ny, 4, high,
                                                  -1, -1, false);
                    if (valid)
                    {
                        int bx=0, by=0, bw=0, bh=0;
                        RampBuilderBlockRect(x, y, nx, ny, 4, bx, by, bw, bh);
                        for (int yy=by; yy<by+bh && valid; ++yy)
                        for (int xx=bx; xx<bx+bw; ++xx)
                        {
                            const MapCell* p=GetCellAt(xx,yy);
                            if (!p || !IsPlaceholderTile(p) || IsWaterTile(p)
                                || (p->Level!=high && p->Level!=high-4)) { valid=false; break; }
                        }
                    }
                    exit=valid;
                }
            }
            if (!exit) hasExits=false;
        }
        if (!hasExits)
        {
            for (const auto& saved : original) saved.first->Level=saved.second;
            continue;
        }
        for (const auto& saved : original) raised+=(saved.first->Level-saved.second)/4;
        DiagLog("PLATEAU shape=(%d,%d) layers=%d bounds=%dx%d", c.x, c.y,
                highestLayer, 2 * rx + 1, 2 * ry + 1);
        ++tierPlaced[layers];
        placed.push_back(Massif{ c.x, c.y, rx, ry });
    }
    DiagLog("PLATEAU blocks=%d target=%d terraces=%d raised=%d",
            static_cast<int>(placed.size()), want, terraces, raised);
    return !placed.empty();
}

// ============================================================================
// TrimUnwallableCliffRim - 可砌墙边界修剪
//
// 崖壁只会被放在「低格」上（CliffMask 在低格触发），而 PlaceCliffs 只处理
// 占位格。因此若一块高地的边缘外侧是岸片 / 水（非占位），那道落差就永远
// 长不出崖面 —— 表现为「高台悬空、边缘缺墙」。
//
// 水岸周围三格的占位高地退回岸高，为最远伸出两格的悬崖 footprint
// 留出低侧落格空间；其它非占位边界沿用相邻高格退让。水岸美术不动。
// 必须在建 region 之前执行；后续填洼与拐角抬高共用同一岸带上限。
// ============================================================================
int RandomMapGenerator::CoastalCliffLevelLimit(int x, int y) const
{
    int limit = kMaxTerrainLevel;
    for (int dy = -3; dy <= 3; ++dy)
    for (int dx = -3; dx <= 3; ++dx)
    {
        const MapCell* n = GetCellAt(x + dx, y + dy);
        if (n && (IsWaterTile(n) || IsShoreTile(n)))
            limit = (std::min)(limit, n->Level);
    }
    return limit;
}

void RandomMapGenerator::TrimUnwallableCliffRim()
{
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return;

    const int cliffBase = shoreTileIndex_;
    const int rampBase = cliffRampsIndex_;

    int trimmed = 0;
    for (int round = 0; round < 8; ++round)
    {
        // 目标高度取「那个砌不了墙的低邻格」自己的 Level，而不是写死 0：
        // 山地河谷的水面是 Level 4，削到 0 会在水边砸出一圈低于水面的坑。
        std::vector<std::pair<MapCell*, int>> lower;
        {
            CellIterator it;
            it.Reset(cellSlots_, size_.mapWidth, slotStride_);
            while (MapCell* cell = it.Next())
            {
                if (!IsPlaceholderTile(cell) || IsRampArtCell(cell))
                    continue;

                const int x = CellX(cell);
                const int y = CellY(cell);
                const int coastLimit = CoastalCliffLevelLimit(x, y);
                if (cell->Level > coastLimit)
                {
                    lower.emplace_back(cell, coastLimit);
                    continue;
                }
                for (int d = 0; d < 8; d += 2)      // 只看 4 邻
                {
                    const MapCell* n = GetCellAt(x + kDirX[d], y + kDirY[d]);
                    if (n == nullptr || n->Level >= cell->Level)
                        continue;
                    const int t = n->IsoTileTypeIndex;
                    // 坡道 / 崖片本身是可砌墙的边界，不算「砌不了」
                    if (InRange(t, cliffBase, 40) || InRange(t, rampBase, 20))
                        continue;
                    if (IsPlaceholderTile(n))
                        continue;                   // 可写低格，能砌墙
                    lower.emplace_back(cell, n->Level);
                    break;
                }
            }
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
// EnforceMaxLevelStep - 高度差收敛
//
// CliffMask 只认「邻格恰好高 4」。差 8 的边界既不出崖面也不出坡道，在地图上
// 就是一块没有任何过渡的高台。这里把超过一级的落差压回「低侧 + 4」，优先
// 下调占位格（有美术的格不动）。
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
                if (!IsPlaceholderTile(hi))
                    continue;                   // 有美术的格不动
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
// SmoothCliffShape - 崖线整形（减少拐角片）
//
// 问题：用户看到「悬崖频繁出现重复样式，尤其大量拐角」。
//
// 根因不是变体选择（实测同 slot 最长连续段只有 2，说明变体已经在轮换），而是
// **崖线形状**：等距砖里崖壁只要转向就必须用转角片，而椭圆台地的边界在瓦片
// 网格上是锯齿状，于是「转角-转角-直-转角」密集成片。
//
// 每轮只改三面同高包围的格，升降一级；两面相接的正常转角不动。
//
// 落点守卫：只动占位格（不碰已有美术的格），且不碰水/岸片/崖片/坡道 8 邻的格，
// 免得造出「低侧写不了墙」的边缘（那种边缘 TrimUnwallableCliffRim 还会再削一次）。
// ============================================================================
void RandomMapGenerator::SmoothCliffShape()
{
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return;

    int changed = 0;
    for (int round = 0; round < 4; ++round)
    {
        std::vector<std::pair<MapCell*, int>> edits;
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            if (!IsPlaceholderTile(cell) || IsWaterTile(cell) || cell->SlopeIndex != 0)
                continue;
            const int x = CellX(cell), y = CellY(cell);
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
                continue;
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
                if (votes >= 3 && valid)
                {
                    edits.emplace_back(cell, candidate);
                    break;
                }
            }
        }
        if (edits.empty())
            break;
        for (const auto& edit : edits)
            edit.first->Level = edit.second;
        changed += static_cast<int>(edits.size());
    }
    DiagLog("CLIFF-SHAPE changed=%d", changed);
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
        std::vector<int> largest;
        for (size_t seed = 0; seed < core.size(); ++seed)
        {
            if (!core[seed] || seen[seed]) continue;
            std::vector<int> pending{static_cast<int>(seed)};
            seen[seed] = 1;
            for (size_t i = 0; i < pending.size(); ++i)
            {
                const int index = pending[i];
                for (int delta : {1, -1, w, -w})
                {
                    const int next = index + delta;
                    if (core[next] && !seen[next])
                    {
                        seen[next] = 1;
                        pending.push_back(next);
                    }
                }
            }
            if (pending.size() > largest.size()) largest.swap(pending);
        }
        std::vector<uint8_t> covered(levels.size(), 0);
        for (int index : largest)
        for (int dy = -2; dy <= 2; ++dy)
        for (int dx = -2; dx <= 2; ++dx)
            covered[index + dx + dy * w] = 1;
        int unsupported = 0, count = 0;
        for (size_t index = 0; index < levels.size(); ++index)
            if (levels[index] == tier)
            {
                ++count;
                if (!covered[index]) ++unsupported;
            }
        if (unsupported * 100 > count * 12) return false;
    }
    return true;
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
        levels[x + side * y] = item.second;
        changed[x + side * y] = item.second != item.first->Level ? 1 : 0;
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
        if (horizontal < 2 || vertical < 2
            || (horizontal < 3 && vertical < 3)) continue;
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
                bool clear = true;
                for (int yy = by; yy < by + bh && clear; ++yy)
                for (int xx = bx; xx < bx + bw; ++xx)
                {
                    const auto* c = GetCellAt(xx, yy);
                    const int l = at(xx, yy);
                    if (!c || !IsPlaceholderTile(c) || IsRampArtCell(c)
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
// PlaceLowBridges - 低桥（覆盖物 74..101）
//
// 用户口径：要的是「两端不需要地形的纯覆盖物桥」，不是 BridgeSet 高架桥。
// 原版这套码在 `LinkSameLevelRegions` 里（74+col%4 / 92 / 94 / 96 / 98 +
// OverlayData），但它的触发条件太窄：必须同一片水域同时挨着两个够大的同高程
// 陆区。河流是细长水域，两端常常属于同一个陆区，于是几乎见不到桥。
//
// 这里直接按几何扫：找宽度 1..3 的窄水道，两端是同高程的平坦陆格，就在水面
// 上铺一段 3 格宽的覆盖物桥。
//
// 覆盖物编码（与 LinkSameLevelRegions 完全一致，见 0x58fb95 一带）：
//   横向桥（跨竖直水道）：首列 94、末列 92、中间 74 + col % 4，OverlayData = 行偏移
//   纵向桥（跨水平水道）：首行 96、末行 98、中间 83 + row % 4，OverlayData = 列偏移
// ============================================================================
void RandomMapGenerator::PlaceLowBridges()
{
    if (cellSlots_ == nullptr || waterTileIndex_ < 0
        || EnvFlagSet("RMG_NOBRIDGE"))
        return;

    const int stride = slotStride_;
    const size_t total = static_cast<size_t>(slotRows_)
                       * static_cast<size_t>(stride);
    std::vector<uint8_t> used(total, 0);
    std::vector<CellStruct> bridgeCentres;        // 已架好的桥心，用于间距控制

    auto idxOf = [stride](const MapCell* c) -> size_t
    {
        return static_cast<size_t>(CellY(c)) * stride
             + static_cast<size_t>(CellX(c));
    };
    // 可作桥头的格：非水、无覆盖物、且不是崖/坡道美术。
    //
    // 注意必须**允许岸片格**：河岸 2~3 格内全是岸片（SmoothWaterBody 铺的），
    // 如果要求「必须是裸格或绿地」，那么任何一条河的两岸都永远凑不出 3 格宽
    // 的干净桥头 —— 这就是之前一条桥都看不到的原因。
    auto cleanLand = [this](const MapCell* c) -> bool
    {
        if (c == nullptr || IsWaterTile(c) || c->OverlayTypeIndex != -1)
            return false;
        const int t = c->IsoTileTypeIndex;
        if (InRange(t, shoreTileIndex_, 40) || InRange(t, cliffRampsIndex_, 20))
            return false;
        return true;
    };

    int built = 0;

    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, stride);
    while (MapCell* cell = it.Next())
    {
        if (!cleanLand(cell))
            continue;

        const int x = CellX(cell);
        const int y = CellY(cell);
        if (used[idxOf(cell)])
            continue;

        // 数量控制：40% 的候选 + 与已架好的桥至少相隔 30 格（切比雪夫距离，
        // 即“30 格以内不许有第二座桥”）。之前用曼哈顿距离 10，等于几乎不限制。
        if ((CoordHash(x, y, 0xB21Du) % 100u) >= 40u)
            continue;
        bool tooClose = false;
        for (const CellStruct& bc : bridgeCentres)
        {
            const int dx = std::abs(bc.X - x);
            const int dy = std::abs(bc.Y - y);
            if (dx < 30 && dy < 30)
            {
                tooClose = true;
                break;
            }
        }
        if (tooClose)
            continue;

        // ---- 横向桥：向东跨竖直水道 ---------------------------------------
        // 3 格宽（y..y+2）一起判定，保证桥面不会压到别的格。
        for (int dir = 0; dir < 2; ++dir)
        {
            const bool horizontal = (dir == 0);
            const int dxW = horizontal ? 1 : 0;
            const int dyW = horizontal ? 0 : 1;   // 前进方向（跨水）
            const int dxP = horizontal ? 0 : 1;
            const int dyP = horizontal ? 1 : 0;   // 桥宽方向

            // 桥宽 3 格必须都是干净的陆格（首格）+ 后续跨水
            bool ok = true;
            for (int p = 0; p < 3 && ok; ++p)
            {
                const MapCell* s = GetCellAt(x + dxP * p, y + dyP * p);
                if (!cleanLand(s) || used[idxOf(s)])
                    ok = false;
            }
            if (!ok)
                continue;

            // 沿前进方向跨水：宽度 1..3
            int span = 0;
            while (span < 4)
            {
                const MapCell* w = GetCellAt(x + dxW * (span + 1),
                                             y + dyW * (span + 1));
                if (w == nullptr || !IsWaterTile(w))
                    break;
                ++span;
            }
            if (span < 1 || span > 3)
                continue;

            // 对岸桥头：3 格宽同高程、干净
            const int fx = x + dxW * (span + 1);
            const int fy = y + dyW * (span + 1);
            ok = true;
            for (int p = 0; p < 3 && ok; ++p)
            {
                const MapCell* s = GetCellAt(fx + dxP * p, fy + dyP * p);
                if (!cleanLand(s) || used[idxOf(s)])
                    ok = false;
                else if (s->Level != cell->Level)
                    ok = false;                   // 两端必须同高程
            }
            if (!ok)
                continue;

            // 3 行桥面：除两端外都必须是对应高度的水格
            for (int p = 0; p < 3 && ok; ++p)
            {
                for (int k = 1; k <= span; ++k)
                {
                    const MapCell* w = GetCellAt(x + dxW * k + dxP * p,
                                                 y + dyW * k + dyP * p);
                    if (w == nullptr || !IsWaterTile(w) || w->OverlayTypeIndex != -1)
                    {
                        ok = false;
                        break;
                    }
                }
            }
            if (!ok)
                continue;

            // ---- 向陆地纵深延伸 2 格 ---------------------------------------
            // 正常桥的桥头要落在陆地内部，不能紧贴水岸。这里要求两端各再
            // 深入 2 格都是同高程的干净地面；桥端覆盖物（94/92 或 96/98）
            // 就落在这两格的最外侧，保证桥头完全在陆地上。
            const int kExtend = 2;
            for (int p = 0; p < 3 && ok; ++p)
            {
                for (int k = 1; k <= kExtend; ++k)
                {
                    const MapCell* a = GetCellAt(x - dxW * k + dxP * p,
                                                 y - dyW * k + dyP * p);
                    const MapCell* b = GetCellAt(fx + dxW * k + dxP * p,
                                                 fy + dyW * k + dyP * p);
                    if (!cleanLand(a) || a->Level != cell->Level
                        || !cleanLand(b) || b->Level != cell->Level)
                    {
                        ok = false;
                        break;
                    }
                }
            }
            if (!ok)
                continue;

            // ---- 桥头小屋：先验证能不能放，放不下就整条桥都不建 ------------
            // 要求（用户口径）：
            //   1) 必须落在桥梁两侧（p = -2 / p = 4），不能压在桥面那三行里；
            //   2) 放不下就整条桥放弃，不留没有小屋的孤立桥。
            // 小屋位置允许在桥两侧的 p = -2 / -1 / 3 / 4 四挡上（用户口径）。
            // 注意这里**不要求占位格**：河岸常常已经被岸片占用，要求占位格会
            // 让所有桥都被否掉（上一次就是这样归零的）。只要求非水、无覆盖物、
            // 无建筑。
            auto hutSpotOk = [this](int hx, int hy) -> bool
            {
                if (!CellExists(static_cast<int16_t>(hx), static_cast<int16_t>(hy)))
                    return false;
                const MapCell* c = CellAt(static_cast<int16_t>(hx),
                                          static_cast<int16_t>(hy));
                if (c == nullptr || IsWaterTile(c) || c->OverlayTypeIndex != -1)
                    return false;
                if ((c->AltFlags & AltCellFlags_ContainsBuilding) != 0)
                    return false;

                // 小屋不能压在沙滩（beach）上。
                // 注意不能用 cell->LandType == 6：LandType 要到最后的
                // RecalculateCellAttributes 才填，这时全是 0，判断无效（上一版
                // 就是这么没生效的）。这里直接按“沙滩 = 岸片族 tile”判定，并且
                // 额外要求离水 ≥2 格，保证小屋完全站在实地上。
                if (InRange(c->IsoTileTypeIndex, shorePieces_, 42))
                    return false;
                for (int dy = -1; dy <= 1; ++dy)
                {
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        const MapCell* n = GetCellAt(static_cast<int16_t>(hx + dx),
                                                     static_cast<int16_t>(hy + dy));
                        if (n != nullptr && IsWaterTile(n))
                            return false;
                    }
                }
                return true;
            };

            const int nearX = x - dxW * kExtend;
            const int nearY = y - dyW * kExtend;
            const int farX  = fx + dxW * kExtend;
            const int farY  = fy + dyW * kExtend;
            static const int kSideOff[4] = { -2, -1, 3, 4 };

            // 近端、远端各找一个可用的小屋位；任一端找不到就整条桥不建。
            CellStruct hutA{ 0, 0 };
            CellStruct hutB{ 0, 0 };
            bool gotA = false;
            bool gotB = false;
            for (int k = 0; k < 4 && !gotA; ++k)
            {
                const int hx = nearX + dxP * kSideOff[k];
                const int hy = nearY + dyP * kSideOff[k];
                if (hutSpotOk(hx, hy))
                {
                    hutA = CellStruct{ static_cast<int16_t>(hx),
                                       static_cast<int16_t>(hy) };
                    gotA = true;
                }
            }
            for (int k = 3; k >= 0 && !gotB; --k)
            {
                const int hx = farX + dxP * kSideOff[k];
                const int hy = farY + dyP * kSideOff[k];
                if (hutSpotOk(hx, hy))
                {
                    hutB = CellStruct{ static_cast<int16_t>(hx),
                                       static_cast<int16_t>(hy) };
                    gotB = true;
                }
            }
            if (!gotA || !gotB)
                continue;                         // 小屋放不下 -> 整条桥不建

            // ---- 盖章 ------------------------------------------------------
            for (int p = 0; p < 3; ++p)
            {
                for (int k = -kExtend; k <= span + 1 + kExtend; ++k)
                {
                    MapCell* c = GetCellAt(x + dxW * k + dxP * p,
                                           y + dyW * k + dyP * p);
                    if (c == nullptr)
                        continue;
                    const bool nearEnd = (k == -kExtend);
                    const bool farEnd  = (k == span + 1 + kExtend);
                    if (horizontal)
                    {
                        if (nearEnd)      c->OverlayTypeIndex = 94;
                        else if (farEnd)  c->OverlayTypeIndex = 92;
                        else c->OverlayTypeIndex = (x + k + 64) % 4 + 74;
                        c->OverlayData = p;
                    }
                    else
                    {
                        if (nearEnd)      c->OverlayTypeIndex = 96;
                        else if (farEnd)  c->OverlayTypeIndex = 98;
                        else c->OverlayTypeIndex = (y + k + 64) % 4 + 83;
                        c->OverlayData = p;
                    }
                    used[idxOf(c)] = 1;
                }
            }

            // 小屋位置已验证，直接落到指定格（不走 PlaceBridgeRepairHut 的
            // 「必须占位格」扫描，否则岸片格上永远放不下）。
            CreateNeutralBridgeRepairHut(hutA);
            CreateNeutralBridgeRepairHut(hutB);

            bridgeCentres.push_back(CellStruct{ static_cast<int16_t>(x),
                                                static_cast<int16_t>(y) });
            ++built;
            break;                                // 这一格修好就换下一格
        }
    }

    if (built > 0)
        DiagLog("LOWBRIDGE built=%d", built);
}

// ============================================================================
// StraightRampAt - 原版 Builder4..7 的等轴直带与完整两端坡件
// ============================================================================
bool RandomMapGenerator::StraightRampAt(MapRegion* owner, MapCell* highCell, int lowId, bool preview, int span)
{
    if (span < 8 || span > 12 || (span & 1) != 0)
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
    if (workCells_[hx + side * hy].data[14] != owner->id)
        return false;

    for (int d = 0; d < 8; d += 2)
    {
        const int nx = kDirX[d];
        const int ny = kDirY[d];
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
        if (ny < 0)
        {
            from = CellStruct{ static_cast<int16_t>(hx + half), static_cast<int16_t>(hy - 1) };
            to = CellStruct{ static_cast<int16_t>(hx - half), static_cast<int16_t>(hy - 1) };
            made = preview ? RampRectClear(owner, bx, by, bw, bh, targetId)
                           : RampBuilder5(owner, from, to, targetId);
        }
        else if (ny > 0)
        {
            from = CellStruct{ static_cast<int16_t>(hx - half), static_cast<int16_t>(hy + 1) };
            to = CellStruct{ static_cast<int16_t>(hx + half), static_cast<int16_t>(hy + 1) };
            made = preview ? RampRectClear(owner, bx, by, bw, bh, targetId)
                           : RampBuilder7(owner, from, to, targetId);
        }
        else if (nx < 0)
        {
            from = CellStruct{ static_cast<int16_t>(hx - 1), static_cast<int16_t>(hy - half) };
            to = CellStruct{ static_cast<int16_t>(hx - 1), static_cast<int16_t>(hy + half) };
            made = preview ? RampRectClear(owner, bx, by, bw, bh, targetId)
                           : RampBuilder4(owner, from, to, targetId);
        }
        else
        {
            from = CellStruct{ static_cast<int16_t>(hx + 1), static_cast<int16_t>(hy + half) };
            to = CellStruct{ static_cast<int16_t>(hx + 1), static_cast<int16_t>(hy - half) };
            made = preview ? RampRectClear(owner, bx, by, bw, bh, targetId)
                           : RampBuilder6(owner, from, to, targetId);
        }
        if (made != 0)
            return true;
    }
    return false;
}

#if 0
        // ---- 按原版 builder 的「两段式」构造一条直坡道 --------------------
        //
        // 原版 builder 的坡道 = ①把一大块地形重刷成低区高度（做出平台）
        //                     + ②在平台上铺坡带（每列一个坡度，逐列降一级）
        //                     + ③两端放 slopeSetPieces 端件
        // 之所以在原版里看起来「扭」，是因为它的 ①② 是沿两条边铺的（L 形）。
        // 这里保留同样的 ①②，但只沿**一条**法线方向铺，于是剖面就是直的。
        //
        // 全部常数取自原版（不是我编的）：
        //   band C（sub_593AF0）：SlopeIndex 4, tile = rampBase + 3,
        //                         Level = ownerLevel - n - 1
        //   band B（sub_593AF0）：SlopeIndex 1, tile = rampBase + 0
        //   斜率与瓦片的关系：tile = rampBase + (slope - 1)（1/2/3/4 对应
        //                     向西/向东/向北/向南）
        const int slope = (nx < 0) ? 1 : (nx > 0) ? 2 : (ny < 0) ? 3 : 4;
        const int bandTile = rampBaseIndex_ + (slope - 1);

        const int tx = -ny;                        // 崖壁切向
        const int ty = nx;

        // 法线方向向外 kShelfLong 格、切向 ±2 格：整块先压成低区平台。
        // 这样平台两侧与台地之间就有了一级落差，PlaceCliffs 的 CliffMask
        // 会在那里补上崖面 —— 也就是「坡道两侧的悬崖」。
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
                    ok = false;                       // 平台必须整块可写
                    break;
                }
            }
        }
        if (!ok)
            continue;

        // ① 平台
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

        // ② 坡带：3 格宽 × 4 级，逐列降一级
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
#endif   // 旧的「平台 + 自铺坡带」实现（已废弃：方向映射错误）

// ============================================================================
// PlaceStraightRamps - 全图铺直坡道
//
// 只看几何：高格紧邻低一格（差 4）的平地，就在那里沿法线铺一条 3 级、3 格宽
// 的直坡带。不依赖区域连通，因此覆盖所有崖线而不只是孤立高地。
// 间距控制：同一条崖线上每隔 8 格左右最多一条，避免糊成一片。
// ============================================================================
void RandomMapGenerator::PlaceStraightRamps()
{
    if (cellSlots_ == nullptr || workCells_ == nullptr || rampBaseIndex_ < 0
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
        const int quota = (segmentLength[segment] + 49) / 50
            + static_cast<int>(CoordHash(segment, region->level, salt) % 2);
        if (pass == 0 ? madeBySegment[segment] != 0
            : madeBySegment[segment] >= quota && distanceToRamp[index] <= 25)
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
            if (!StraightRampAt(owner, cell, -1, true, span)) continue;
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
// ConnectRegions - 区域连通（仅内陆 / 山地）
//
// 背景：原版的坡道之所以多，是因为「出生点必须彼此陆路可达」这条玩法约束
// 一直在逼着生成器把区域连起来。本项目去掉了出生点逻辑，就没有任何东西推动
// 连通，坡道只能靠 `CarveRegionRamps` 碰运气（它还要求 13×13 的整块空地）。
//
// 这里补上那条缺失的压力，做法是**有针对性地逼出坡道**：
//   1. 按原版坡型的共享边角点高度切分连通块；
//   2. 最大的连通块作为主干；
//   3. 在「主干 ? 孤立块」的边界上收集锚点：只取恰好差一级、且高侧那一格
//      属于孤立块的位置（CarveRampAt 的锚点语义就是高区边界格）；
//   4. 按完整坡道占地试原版直带，成功后才扣减连通块配额。
//
// 为什么不是「把高格削平做通道」：`PlaceCliffs` 的 pass1 会跑 `CliffPass`
// 填洼，`(mask & 0x88) == 0x88`（两侧都高）的格会被 `Level += 4` 抬回去，
// 削出来的通道根本留不住。坡道是唯一能穿透 CliffPass 的连接方式 —— 它写的是
// 坡道美术 + SlopeIndex，不是「凹陷」。
//
// 最多三轮，每个连通块每轮至多补一条成功坡道。
// ============================================================================
void RandomMapGenerator::ConnectRegions()
{
    if (cellSlots_ == nullptr || waterTileIndex_ < 0
        || EnvFlagSet("RMG_NOCONNECT"))
        return;

    const int landType = static_cast<int>(config_.landType);
    if (landType != 3 && landType != 4)
        return;                                   // 只有内陆 / 山地需要

    const int stride = slotStride_;
    const size_t total = static_cast<size_t>(slotRows_)
                       * static_cast<size_t>(stride);

    static const int kDX[4] = { 0, 1, 0, -1 };
    static const int kDY[4] = { -1, 0, 1, 0 };

    auto walkable = [this](const MapCell* c) -> bool
    {
        return c != nullptr && !IsWaterTile(c);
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
        // ---- 1. 连通块 ----------------------------------------------------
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
            break;                                // 已经全连通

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
            break;                                // 这一轮一个都没刻出来，别空转
        cuts += made;
    }

    if (cuts > 0)
        DiagLog("CONNECT ramps=%d", cuts);
}

// ============================================================================
// EnsurePlateauReachability - 台地可达性保证
//
// ConnectRegions 只给 ≥200 格的连通块切通道，PlaceStraightRamps 是覆盖目标
// 驱动的配额制，都不保证「每个高地平地口袋都有到外部低地的路」——小口袋
// （如 seed 2026 的 82 格 level-4 口袋）会被崖墙围死。
//
// 这里用与终态审计测试 UnreachablePlateauCells 完全相同的角高判据从基准面
// 泛洪；对每个仍不可达的同高平地连通块（大块优先）沿其边缘尝试
// StraightRampAt（span 8→12），刻通后重算，直到全部可达或再无合法落点
// （后者标记放弃，防止死循环）。必须在 PlaceCliffs 之前运行：此时还没有
// 崖片，新刻的坡道照常走下游的落崖/清理守卫。
// ============================================================================
void RandomMapGenerator::EnsurePlateauReachability()
{
    if (cellSlots_ == nullptr || workCells_ == nullptr
        || EnvFlagSet("RMG_NOREACH"))
        return;
    const int landType = static_cast<int>(config_.landType);
    if (landType != 3 && landType != 4)
        return;

    static const int kDX[4] = { 1, 0, -1, 0 };
    static const int kDY[4] = { 0, 1, 0, -1 };
    static const int kCorners[5][4] = {
        { 0, 0, 0, 0 }, { 0, 1, 1, 0 }, { 0, 0, 1, 1 },
        { 1, 0, 0, 1 }, { 1, 1, 0, 0 }
    };
    const int stride = slotStride_;
    const size_t total = static_cast<size_t>(slotRows_)
                       * static_cast<size_t>(stride);
    const int side = size_.workSide;

    auto traversable = [this](const MapCell* c) -> bool
    {
        return c != nullptr && !IsWaterTile(c) && !IsShoreTile(c)
            && c->SlopeIndex <= 4
            && !(c->IsoTileTypeIndex >= shoreTileIndex_
                 && c->IsoTileTypeIndex < shoreTileIndex_ + 40);
    };
    // 预测 PlaceCliffs 将要砌墙的格：占位平格只要有一个 4 邻恰好高 4，
    // 之后就会变成崖面（CliffMask），不能当作通路。坡道格（SlopeIndex 1..4）
    // 永远不会被砌墙，仍按可通行处理——终态测试正是这样判的。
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

    auto reflow = [&]()
    {
        std::fill(reachable.begin(), reachable.end(), 0);
        pending.clear();
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, stride);
        while (MapCell* cell = it.Next())
        {
            if (!passable(cell) || cell->Level != baseLevel_
                || cell->SlopeIndex != 0)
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

        // 收集不可达的高地平地连通块（与终态测试同口径：可用区内、
        // 非坡件端头装饰格），按面积降序处理。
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
                || cell->Level <= baseLevel_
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
                        || n->SlopeIndex != 0 || !passable(n))
                        continue;
                    const size_t nidx = static_cast<size_t>(CellY(n)) * stride
                                      + static_cast<size_t>(CellX(n));
                    if (seen[nidx] || reachable[nidx]) continue;
                    seen[nidx] = 1;
                    component.push_back(n);
                }
            }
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
                    if (!StraightRampAt(owner, cell, -1, true, span))
                        continue;
                    if (!StraightRampAt(owner, cell, -1, false, span))
                        continue;
                    ++carved;
                    made = true;
                    DiagLog("REACH ramp=(%d,%d) width=%d pocket=%d", x, y,
                            span - 5, static_cast<int>(component.size()));
                }
                if (made) break;
            }
            if (made) break;
        }
        if (made)
            continue;               // 刻通了：下一轮重算可达性

        // 所有口袋都没有合法落点：标记放弃并退出，避免死循环。
        int strandedCells = 0;
        for (const auto& component : pockets)
        {
            strandedCells += static_cast<int>(component.size());
            for (MapCell* cell : component)
                givenUp[static_cast<size_t>(CellY(cell)) * stride
                        + static_cast<size_t>(CellX(cell))] = 1;
        }
        DiagLog("REACH give-up pockets=%d cells=%d",
                static_cast<int>(pockets.size()), strandedCells);
        break;
    }

    if (carved > 0)
        DiagLog("REACH ramps=%d", carved);
}

// ============================================================================
// RoughenCliffEdges - 崖线曲折
//
// 原来的崖线就是「高差边界」的直接描边，长直段因此非常直。这里在长直
// 边界上把外侧低格抬高一格高（+4），形成凸出的崖角；只抬不降（PlaceCliffs
// 的 pass1 会再跑一次 CliffPass，只抬不会被它反噬）。
//
// 候选的附加条件不是离水距离，而是「抬完还能砌墙」：新格不能挨着水/岸片，
// 且抬完 4 邻差不许超过 4。
// ============================================================================
void RandomMapGenerator::RoughenCliffEdges()
{
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return;

    int rugged = globalOptions_.ruggedness;
    if (rugged <= 0) return;
    if (rugged > 100) rugged = 100;

    std::vector<std::pair<MapCell*, int>> raise;   // (格, 抬升前的 Level)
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

            // 只处理「恰好比外侧高一级」的台地边缘格。用相对高度判断，
            // 不写死 4：河谷水面在 Level 4 的图上 4 并不代表台地。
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

            // 垂直方向外侧的低格（比本格低一级）
            const int cand[2] = { straightEW ? 0 : 2, straightEW ? 4 : 6 };  // N/S 或 E/W
            for (int k = 0; k < 2; ++k)
            {
                const int d = cand[k];
                MapCell* c = GetCellAt(x + kDirX[d], y + kDirY[d]);
                if (c == nullptr || c->Level != lv - 4 || !IsPlaceholderTile(c)
                    || IsWaterTile(c))
                    continue;

                // 抬完必须还能砌墙：8 邻不得有水面 / 岸片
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
            continue;                            // 已被别的扰动改过
        c->Level += 4;                           // 相对抬升，不写死绝对高度
        ++raised;
    }
    if (raised > 0)
        DiagLog("CLIFF-ROUGH raise %d", raised);
}

// ============================================================================
// [已撤回 · 不参与编译] 岸线形状改造三件套
//
// MeanderCoastline / FillSmallWaterPockets / SmoothCoastShape 都直接改动水陆
// 归属。岸片组是 2x2 / 2x3 的固定几何（锚点还只能朝 +X/+Y 生长），边界一变，
// 岸片就铺不全、接缝变差，实测观感明显劣化。这条路走不通，代码留在这里只作
// 记录，用 #if 0 关掉，不再参与任何流程。
//
// 结论：海岸线保持原版流程；本轮的改动范围只在悬崖（高程场 / 崖片落位）。
// ============================================================================
#if 0

// ============================================================================
// MeanderCoastline - 岸线曲折
//
// 只在「铺岸之前」调用：这时水陆边界还只是 tile 层面的水/陆集合，改形状不会
// 和已落的岸片冲突（正是现存接缝 bug 的成因）。
//
// 两条规则，全部基于坐标哈希，概率由 coastMeander 控制：
//   啃入：岸上陆格（恰好 1 个正交水邻，且两侧都是陆）→ 变水，形成小海湾；
//   凸出：水里水格（恰好 1 个正交陆邻）→ 变陆，形成小岬角。
// 二者都只动裸格（占位格），不碰岸片 / 崖片 / 坡道 / 树。
// ============================================================================
void RandomMapGenerator::MeanderCoastline(int genCode, int amplitude)
{
    (void)genCode;                     // 与水体的 generation code 无关，仅为接口一致
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOMEANDER"))
        return;

    // [默认关闭] 岸线曲折会造出 1 格宽的水湾/岬角，而岸片组是 2x2 / 2x3 的
    // 固定几何，这类形状必然有片放不下。虽然铺岸已经改成逐格容错（不再全图
    // 中止），失败的那一格仍会留下缺口，观感上就是「海岸有豁口」。
    // 所以它默认关闭，确认基础地形稳定后可用 RMG_MEANDER=1 打开评估。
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

    // 目标格 + 目标 Level。Level 绝不能写死 0：山地/内陆图的河谷会把整条水面
    // 抬到 Level 4，硬写 0 会在水边砸出一圈深坑。这里一律沿用相邻格的 Level。
    std::vector<std::pair<MapCell*, int>> toWater;
    std::vector<std::pair<MapCell*, int>> toLand;

    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            // 已上美术的格一律不动；纯水格允许改（岬角），但岸片/崖片不算。
            const bool isWater = IsWaterTile(cell);
            if (!isWater && !IsPlaceholderTile(cell))
                continue;

            const int x = CellX(cell);
            const int y = CellY(cell);
            if (!CellExists(x - 2, y - 2) || !CellExists(x + 2, y + 2))
                continue;                   // 贴边界不动，避免切出越界窄条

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
                // 岸上陆格：恰好一个正交水邻，且垂直方向两侧是陆 → 直岸中段
                if (water4 != 1 || land4 != 3)
                    continue;
                const uint32_t h = CoordHash(x, y, 0x2B71u);
                if ((h % 1000u) >= static_cast<uint32_t>(strength))
                    continue;
                toWater.emplace_back(cell, waterLevel);
            }
            else
            {
                // 水里水格：恰好一个正交陆邻 → 岬角尖端，可填成陆
                if (land4 != 1)
                    continue;
                const uint32_t h = CoordHash(x, y, 0x2B71u);
                if ((h % 1000u) >= static_cast<uint32_t>(strength / 2))
                    continue;
                toLand.emplace_back(cell, landLevel);
            }
        }
    }

    // 改水陆归属时必须同步清掉 work 标记（data[14] = generation code、
    // data[15] = 占用标记）。否则新生成的水格还带着旧陆地的 genCode，随后
    // SmoothWaterBody 的 FloodFill 会把它判成「外来水体污染」直接返回 false，
    // 整个铺岸 pass 被 `if (!ok) break` 跳过 —— 表现就是「海岸全部消失」。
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
        item.first->IsoTileTypeIndex = waterTileIndex_;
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
// FillSmallWaterPockets - 填掉封闭的小水塘
//
// 水流/陆地生长会在大陆内部留下几十格的小水洼。它们的岸边与主水体靠得很近，
// 而岸片是 2×2 / 2×3 的固定几何、锚点还只能朝 +X/+Y 生长 —— 两套岸片在同一条
// 窄带上必然抢格，抢不过的那一格就空出来（用户看到的「两片水在一起」接缝）。
//
// 这里不做任何拼接魔法，直接从几何上消除冲突：4 邻连通地找水团，**不接触
// 菱形边界**（即封闭）且格数 <= maxCells 的，整团填成陆地。大地图上的主水体
// 与小湖只要够大就保留。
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
                    touchesEdge = true;          // 与菱形边界相接 = 主水体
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
// SmoothCoastShape - 岸线整形（减少拐角片）
//
// 用户的核心观感问题：「大量拐角里夹一两个直的」。这不是变体重复，而是**边界
// 形状本身**：等距砖里斜向海岸只能由一串转角片组成。只改变体选择不可能解决，
// 必须把边界推成「长直段 + 少量干净拐角」。
//
// 三条规则，跑 2 轮，全部基于坐标哈希（不消耗 rng_）：
//   1. 凹口填充：2×2 窗口 3 陆 1 水 → 把那格水填成陆（消除内凹小缺口）
//   2. 凸齿削平：2×2 窗口 1 陆 3 水 → 把那格陆改成水（消除外凸小尖刺）
//      但若该陆格只有 1 个陆地 8 邻则跳过，避免造出孤立岛
//   3. 一格宽地峡：陆格南北都是水、或东西都是水 → 改成水，把两片水并成一片
//
// 概率 p = coastMeander/100，所以这个参数现在控制的是「海岸被推平的程度」。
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

        // ---- 规则 1 / 2：2×2 窗口 -----------------------------------------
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
                // 凹口：填成陆。只动纯水格。
                MapCell* w = const_cast<MapCell*>(win[waterIdx]);
                if (IsWaterTile(w))
                    toLand.push_back(w);
            }
            else if (waterCount == 3 && landIdx >= 0)
            {
                // 凸齿：削成水。先确认它不会变成孤岛。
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
                    continue;                   // 会造出孤岛，放弃
                toWater.push_back(l);
            }
        }

        // ---- 规则 3：一格宽地峡 → 并水 -------------------------------------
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

        // ---- 应用（先水后陆，避免互相干扰）---------------------------------
        for (MapCell* c : toWater)
        {
            if (c->IsoTileTypeIndex != 0 && !IsPlaceholderTile(c))
                continue;                       // 期间被别的规则改过
            if (IsWaterTile(c))
                continue;
            c->IsoTileTypeIndex = waterTileIndex_;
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

#endif   // [已撤回] 岸线形状改造

// ============================================================================
// [已撤回 · 不参与编译] 崖片重建（原版 cliff_pieces.cpp 的贪心覆盖）
//
// 原版的崖面同样是「重复拐角」——它只是把 1×1 转角换成大模板，并没有解决
// 用户关心的重复问题；实测套到本项目上还打乱了现有崖面。已整段关闭。
// 原版真正值得借鉴的是**坡道**（placeCliffCornerComplexType1/2），不是崖片。
// ============================================================================
#if 0

// ============================================================================
// RebuildCliffTiles - 崖片重建（对齐 Topo-RA2 / 原版 cliff_pieces.cpp）
//
// 为什么需要：A 原本的落崖是「CliffMask → if 链 → 立刻定一个 slot」，一条崖线
// 逐格独立决定，结果大量 1×1 转角片（用户看到的「拐角重复」）。原版则把整片
// 崖区当成一个覆盖问题：**优先用最大的模板**，小片只在盖不住时兜底。
//
// 算法（与 cliff_pieces.cpp 的 rebuildCliffPieceTiles 一致）：
//   1. 收集所有 CliffSet 格（= 原版语义里的 terrain == Cliff）；
//   2. 对每个 Cliff 格、每个模板、模板里每个有效槽，反推锚点，生成候选；
//   3. 评分 = 槽位数*240 + 邻接一致*36 - 邻接缺失*18 + 抖动(0..12)；
//      合法性的硬条件：所有槽位都在界内、都是 Cliff 格、都未被占用、
//      且 Level 精确等于「锚点基准面 + 该槽 z」；
//   4. 按 分数降序 → anchor.y → anchor.x → tile 稳定排序，贪心落片；
//   5. 剩余格用 1×1 兜底（低侧 12/13/14，高侧 26/29/30/33/34/38/39/40）。
//
// 关键：锚点基准面取「本格与 4 邻最低 Level」。崖片写入的 Level 是锚点 Level+z，
// z=4 的格因此比低侧高一级 —— 反推时正好还原，不会改动地形高度。
// 覆盖率 < 80% 视为失败，整表回滚到重建前的状态。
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

    // ---- 1. 收集 Cliff 格 --------------------------------------------------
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

    // 基准面：本格与 4 邻的最低 Level。崖片锚点总落在这个基准面上。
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

    // 槽位是否被该模板覆盖（用于邻接一致度统计）
    auto coveredBy = [](const IsoFootprint* fp, int col, int row) -> bool
    {
        if (col < 0 || row < 0 || col >= fp->w || row >= fp->h)
            return false;
        return ((fp->mask >> (row * fp->w + col)) & 1ULL) != 0;
    };

    // ---- 2. 候选生成 ------------------------------------------------------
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

            // 该模板的有效槽（相对锚点）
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

            // 用「本格落在模板的哪个槽」反推锚点，每个槽一次
            for (int k = 0; k < slotCount; ++k)
            {
                const int ax = art.x - slots[k].col;
                const int ay = art.y - slots[k].row;
                const MapCell* anchor = GetCellAt(ax, ay);
                if (anchor == nullptr)
                    continue;
                const int base = baseOf(anchor);

                // 硬条件：所有槽位都是 Cliff 格、未占用、高度精确匹配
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

                // 邻接一致度：槽位 4 邻是 Cliff 且被本模板覆盖 -> 加分，
                // 是 Cliff 但没被覆盖 -> 扣分（留下碎片）。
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

    // ---- 3. 排序：分数降序 → y → x → tile（完全确定）---------------------
    std::stable_sort(cands.begin(), cands.end(),
                     [](const Cand& a, const Cand& b)
                     {
                         if (a.score != b.score) return a.score > b.score;
                         if (a.ay != b.ay)       return a.ay < b.ay;
                         if (a.ax != b.ax)       return a.ax < b.ax;
                         return a.tile < b.tile;
                     });

    // ---- 4. 贪心落片 ------------------------------------------------------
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
            // 崖/坡美术每片只有一个 TMP 帧，Height 必须是 0
            // （见 PlaceIsoTile 里 subCell 的处理）。
            c->Height = 0;
            c->Level = base + slots[s].z;
            placed[static_cast<size_t>(y) * stride + x] = 1;
            ++covered;
        }
    }

    // ---- 5. 兜底：未覆盖的 Cliff 格用 1×1 片 ------------------------------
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

    // ---- 6. 覆盖率守卫：低于 80% 认为重建失败，回滚 ------------------------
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

#endif   // [已撤回] 崖片重建

// ============================================================================
// FinalTerrainAudit - 终态地形审计
//
// 全部指标都从最终 tile 网格线性扫出来（O(N)），不依赖中间状态。第一轮只
// 度量不修地形：先拿到缺陷基线，后续每一步改造都能用同一组数字做前后对照。
//
// 判据说明：
//   * cliffAdjWater / cliffAdjShore 是「8 邻」代理判据，比真正的 footprint
//     重叠略宽（会把相邻但也合法的布局记成缺陷）。它的用途是趋势对照，
//     不是硬门槛 —— 硬门槛（footprint 级）在接缝裁决接进来之后再统计。
//   * levelStepOver4 统计 4 邻 |ΔLevel| > 4 的边数：CliffMask 只认「恰好高
//     4」，差 8 的边界根本不会出崖面，只能靠这种边数发现。
//   * longestCliffRun / longestShoreRun 是同 tile 沿 X / Y 的最长连续段，
//     直接对应「同一转角反复出现」的观感。
// ============================================================================
void RandomMapGenerator::FinalTerrainAudit()
{
    terrainAudit_ = TerrainAuditStats{};

    if (cellSlots_ == nullptr)
    {
        DiagLog("TERRAIN-AUDIT skipped: no cell array");
        return;
    }

    TerrainAuditStats& st = terrainAudit_;

    // ---- 族判定（与 IsCliffFamilyTile 同一套基址 + 宽度）------------------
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

    // 楼梯链指标：同 level 的 turn 窗口沿对角方向连续出现，即「拐角崖片
    // 连成一片」的量化。轴直崖线是 mask 5/10（不入链），圆滑轮廓的对角
    // 走向很快偏离，链自然断掉；只有真正的 45° 楼梯边界能连出长链。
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

    // 8 邻是否含水 / 含岸片 / 含崖片。越界格直接跳过（不当作水）。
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

    // ---- 第一遍：逐格计数 -------------------------------------------------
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
            // 注意基准面：MapCell 初始化时 Level = baseLevel_（4），所以「地面」
            // 不是 0。台地面积要按「高于基准面」统计，否则全图都算台地。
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

            // 4 邻高度差（只看 E / S，避免每条边记两次）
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

    // ---- 第二遍：最长同 tile 连续段（沿 +X 与 +Y）-------------------------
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
                        continue;   // 不是段首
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

    // ---- 第三遍：台地连通块（Level > 0 的 4 邻连通块）---------------------
    {
        // 槽数组是 [y * slotStride_ + x]，所以整块尺寸是 slotRows_ * slotStride_，
        // 不能只按 mapWidth 开（大图会越界）。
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
            if (!isCliff(tile))
                continue;
            const IsoFootprint* fp = FootprintForTile(tile);
            if (fp == nullptr || fp->w <= 0)
                continue;
            const int ax = CellX(cell) - cell->Height % fp->w;
            const int ay = CellY(cell) - cell->Height / fp->w;
            if (!checked.emplace(ax, ay, tile).second)
                continue;
            bool missing = false;
            for (int row = 0; row < fp->h && !missing; ++row)
            for (int col = 0; col < fp->w; ++col)
            {
                if ((fp->mask & (1ULL << (row * fp->w + col))) == 0)
                    continue;
                const MapCell* c = GetCellAt(ax + col, ay + row);
                if (c == nullptr || !isCliff(c->IsoTileTypeIndex))
                {
                    missing = true;
                    break;
                }
            }
            if (missing) ++st.cliffPartial;
        }
    }
    st.fallbackPieces = cliffFallbackUsed_;
    st.seamFixes = seamFixes_;

    // ---- 输出 --------------------------------------------------------------
    // DiagLog 默认关闭（头文件里明确写了：平时开它会拖慢并往游戏目录丢日志）。
    // 但审计只有每张图 5 行、且是后续每一步改造的验收依据，所以这里临时打开
    // 一次，写完立刻恢复，不影响其它 pass 与其它日志。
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

    // 硬门槛：cliff-partial 与 watercliff 必须为 0；其余为观感指标。
    DiagLog("TERRAIN-AUDIT gate cliff-partial=%d watercliff=%d fallback=%d "
            "seam-fixes=%d fail=%d",
            st.cliffPartial, st.waterCliffCells, st.fallbackPieces,
            st.seamFixes, cliffPieceFail_);

    s_bDiagLogEnabled = diagWasEnabled;
}
