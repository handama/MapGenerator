// ============================================================================
// MapGenMaking.cpp - the "Making regions" stage of the random map generator
//
//   MakeRegions             sub_598960 @ 0x598D44   stage body - the only
//                                                   function in this file
//
// The stage's six calls are the subordinate functions, and every one of them
// lives in MapGenMakingSub.cpp, one function per vanilla routine:
//
//   [MapGenMakingSub.cpp]
//   RebuildRegionBodies     sub_58EBC0   rebuild every region body + settle/merge
//   SplitOrDropRegion       sub_58D620   split / drop one large region
//   RegionNodePriority      sub_58C6F0   the growth node priority key
//   ReseedRegions           sub_58EF10   destroy + re-seed, adjacency, ramps
//   CliffPass               sub_579010   one recursive cliff-blob step
//   LinkRegionNeighbours    sub_58F0C0   a region's neighbour-id vector
//   CarveRegionRamps        sub_5905D0   ramps between neighbouring regions
//   FixCliffLevels          sub_5A19E0   cliff edge / corner +-4 Level fix-up
//   PlaceCliffs             sub_578E60   cliff placement driver
//   CorrectCliffTiles       sub_5A17F0   cliff correction pass
//   FillGreenPlaceholders   sub_59B740   fill the leftovers next to green ground
//
// The stage sits between "RMG: Init regions" (0x598C24, MapGenRegion.cpp) and
// "RMG: Recalculating cell attributes" (0x598E1F): its debug string is at
// 0x82BEEC and referenced only from 0x598D44. Five of the six calls are gated on
// LandType 3 / 4 (Inland / Mountainous) - the line this project targets; the
// last one runs for every land type.
//
// Vanilla body (disasm slice 0x598D44 - 0x598E1E; annotated copy with the raw
// listing: 598D44_MakingRegions.c in the project's decompile folder):
//   0x598D55  landType = this[0x3C]
//   0x598D58  if (landType == 4 || landType == 3)
//   {
//   0x598D62      sub_58EBC0()
//   0x598D67      sub_58EF10()
//   0x598D6E      sub_5A19E0(this)
//   0x598D7B      sub_578E60(0, -1)
//   0x598D82      sub_5A17F0(this)
//   }
//   0x598D87  ... UI / session / psub_48D1D0 tail - NOT ported (see below)
//   0x598E1A  sub_59B740(this)
//
// Deliberately not ported: the 0x598D87 - 0x598E18 tail - the progress-bar
// reset / session notification (sub_643C50 / sub_69AE90), the WM_PAINT repaint
// (sub_641140 / SendMessageA / sub_5E7EB0) and the psub_48D1D0 hook callback.
// This tool only generates maps and has no multiplayer, and the tail touches
// neither the work array, the region array, the cells nor the RNG (checked
// against the full dst_ @0xABE890 xref inventory).
//
// The subordinates are declared and called in the vanilla order. They used to
// live below this point; they now sit in MapGenMakingSub.cpp, which also carries
// each one's ported / still-stub status and the decompile pointer. The
// decompiles themselves are in the project's decompile folder (58EBC0.c,
// 58EF10.c, 5A19E0.c, 578E60.c, 5A17F0.c, 59B740.c plus the second-level files
// listed in 598D44_MakingRegions.c).
// ============================================================================

#include "pch.h"
#include "MapGen.h"
#include <algorithm>
#include <fstream>
#include <set>

// ---------------------------------------------------------------------------
// MakeRegions - the "RMG: Making regions" stage of sub_598960, 0x598D44 ..
// 0x598E1E.
//
// The gate is the only land-type dependency: LandType 3 (Inland) / 4
// (Mountainous) run the whole cliff / region-merge / ramp chain, every other
// land type jumps straight to the placeholder fill. The vanilla UI / session
// tail between the gate and the last call is not ported - see the file header.
// ---------------------------------------------------------------------------
void RandomMapGenerator::RestoreRegionStageCheckpoint()
{
    std::copy(beforeRegions_.cells.begin(), beforeRegions_.cells.end(), cellPool_);
    std::copy(beforeRegions_.work.begin(), beforeRegions_.work.end(), workCells_);
    decorativeTerrain_ = beforeRegions_.decoration;
    shoreStyleCells_ = beforeRegions_.shoreStyle;
    rng_ = beforeRegions_.rng;
    globalRng_ = beforeRegions_.globalRng;
    baseLevel_ = beforeRegions_.base;
    cliffPieceFail_ = beforeRegions_.cliffFailures;
    cliffFallbackUsed_ = beforeRegions_.cliffFallbacks;
    seamFixes_ = beforeRegions_.seamFixes;
    plateauWaterContacts_.clear();
    plateauWaterContactsAssembled_ = false;
    plateauWaterContactCells_.clear();
    ordinaryFusionShoulders_.clear();
    ordinaryPlateauCells_.clear();
    placedRamps_.clear();
    rampTransactions_.clear();
    beforeCliffs_.clear();
    beforeCliffDecor_.clear();
    cliffStamps_.clear();
    cliffGroundLevels_.clear();
    plannedCliffExits_.clear();
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    InitRegions();
}

void RandomMapGenerator::MakeRegions()
{
    if (!AssembleRegionTerrain() && !beforeRegions_.cells.empty()) {
        if (GetEnvironmentVariableA("RMG_CAPTURE_PLATEAU_RETRY", nullptr, 0)) {
            const auto path = outputDir_ + L"plateau-contact-rejected-" + std::to_wstring(config_.mapRngSeed) + L".state";
            std::ofstream output(path.c_str());
            output << size_.mapWidth << ' ' << size_.mapHeight << ' ' << baseLevel_ << '\n';
            const auto scene = CaptureTerrainConnections();
            for (const auto& entry : scene.cells) {
                const auto& at = entry.first;
                const auto& cell = entry.second;
                const size_t mark = at.first + size_.workSide * at.second;
                const int decoration = mark < decorativeTerrain_.size() ? decorativeTerrain_[mark] : 0;
                output << at.first << ' ' << at.second << ' ' << cell.tile << ' ' << cell.sub << ' '
                    << cell.level << ' ' << cell.ramp << ' ' << cell.locked << ' ' << decoration << ' '
                    << cell.overlay << ' ' << cell.overlayData << '\n';
            }
        }
        // Limit retries to one smaller contact and then the ordinary dry
        // candidate stream. Rebuild zones and ramps from the water checkpoint.
        for (regionStageAttempt_ = 1; regionStageAttempt_ <= 2; ++regionStageAttempt_) {
            DiagLog("PLATEAU-CONTACT retry=%d", regionStageAttempt_);
            RestoreRegionStageCheckpoint();
            if (AssembleRegionTerrain()) break;
        }
    }
    regionStageAttempt_ = 0;
    beforeRegions_ = {};
    MergePlateauWaterContacts();
    // Shape native contours while their supporting floors are still flat.
    // Hills, objects and bridge landings otherwise occupy the only legal
    // shallow detours before the final artwork pass gets to these runs.
    RefineConnectedTiles(false, true, 0, true);
    const int landType = static_cast<int>(config_.landType);
    if (landType == 3 || landType == 4) {
        PlaceWaterCliffs(true);
        PlaceWaterBridges();
        PlaceHighWoodBridges(true, false);
        PlaceLowBridges();
    }
}

bool RandomMapGenerator::AssembleRegionTerrain()
{
    // ---- 0x598d55 - 0x598d60: the LandType 3/4 gate ----------------------
    const int landType = static_cast<int>(config_.landType);

    // [地形整形] 悬崖密度滑块拉到 0：完全无悬崖（含原版 RebuildRegionBodies
    // 的跨地图悬崖），只保留 CreateHills 的坡丘，得到纯平地 + 坡丘地图。
    if ((landType == 3 || landType == 4)
        && globalOptions_.cliffDensity != 0)
    {
        // 新高程场由 ReseedRegions 重分区，不能按旧区域标记再执行合并。
        RebuildRegionBodies();
        NormalizeTerrainDatum();
        TrimUnwallableCliffRim();
        BuildCliffPlateaus();
        SmoothCliffShape();
        TrimUnwallableCliffRim();
        EnforceMaxLevelStep();
        // [SNAPSHOT-OFF] SaveStageSnapshot("RebuildRegionBodies");
        ReseedRegions();                            // 0x598d67  sub_58EF10
        // [SNAPSHOT-OFF] SaveStageSnapshot("ReseedRegions");

        // [地形整形] 区域连通：坡道刻完之后，把仍然「只能翻崖过去」的高地之间
        // 切出通道。原版靠「出生点必须彼此可达」施加这条压力，本项目没有出生点
        // 逻辑，所以必须显式补上，否则坡道只能靠碰运气。
        ConnectRegions();
        // [SNAPSHOT-OFF] SaveStageSnapshot("ConnectRegions");

        FixCliffLevels();                           // 0x598d6e  sub_5A19E0
        PlaceRiverbankRamps();
        // [SNAPSHOT-OFF] SaveStageSnapshot("FixCliffLevels");

        // [地形整形] 可达性保证：ConnectRegions 只处理 ≥200 格的连通块，
        // 坡道配额制也不保证覆盖小台地口袋；且 FixCliffLevels 还会就地抬
        // 高/降低边缘格（mask 131/56/224），可能把本来有出口的高地封死。
        // 放在 FixCliffLevels 之后、PlaceCliffs 之前：高度场此时定稿，
        // 「即将被砌墙的格」（4 邻恰好高 4 的占位平格）按不可通行预测，
        // 与终态测试的判定一致；坡道走廊此时尚未落任何崖片，可以直接刻。
        EnsurePlateauReachability();

        // [地形整形] RoughenCliffEdges 已停用：它会主动把低格抬高一级制造凸角，
        // 而用户当前的问题是「拐角太多、重复」，加凸角只会让拐角更密。
        // 形态变化改由 SmoothCliffShape（高程场上推平）承担，需要凸角时把下面
        // 这行取消注释即可。
        // RoughenCliffEdges();                     // [地形整形] 崖线曲折（停用）

        PlaceCliffs();                              // 0x598d7b  sub_578E60
        // [SNAPSHOT-OFF] SaveStageSnapshot("PlaceCliffs");
        CorrectCliffTiles();                        // 0x598d82  sub_5A17F0
        // [SNAPSHOT-OFF] SaveStageSnapshot("CorrectCliffTiles");
        RepairCliffPieces();                        // port-only swallowed-piece repair
        // [SNAPSHOT-OFF] SaveStageSnapshot("RepairCliffPieces");

        // [地形整形] 接缝裁决：残缺崖片整片回退 + 裸格补绿地。
        // 放在 RepairCliffPieces 之后、FillGreenPlaceholders 之前，这样补出来的
        // 绿地还能被后者的「贴绿地的占位格」规则继续扩散。
        ResolveTerrainSeams();
        // [SNAPSHOT-OFF] SaveStageSnapshot("ResolveTerrainSeams");
    }

    // ---- 0x598e1a: runs for every land type ------------------------------
    FillGreenPlaceholders();                        // sub_59B740
    return FinalizeRegionConnections();
}

bool RandomMapGenerator::FinalizeRegionConnections(bool allowRampRollback)
{
    // Complete the reserved height/shore joint before global shore refinement.
    if (!MaterializePlateauWaterContacts()) return false;
    const auto settle=[&]() {
    RepairRampCliffCorners();
    RepairWaterfallCliffSides();
    RefineConnectedTiles(false);
    RepairWaterfallCliffSides();
    RefineConnectedTiles(true);
    auto closure=RepairTerrainConnections();
    // A replacement near a waterfall may expose a second dependent join.
    // Retry only unresolved layouts through the same transaction checker;
    // ordinary successful maps do not pay for another contour search.
    for(int retry=0;retry<2 && closure.after.HardErrors()>0;++retry) {
        connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        RefineConnectedTiles(false);RepairWaterfallCliffSides();RefineConnectedTiles(true);
        EnsureShoreBeach();closure=RepairTerrainConnections(512,16);
    }
    EnsureShoreBeach();
        return closure;
    };
    auto closure=settle();
    for(int attempt=0;allowRampRollback && attempt<3 && closure.after.HardErrors()>0
        && !beforeCliffs_.empty() && !rampTransactions_.empty();++attempt) {
        int chosen=-1,best=5;
        for(size_t i=0;i<rampTransactions_.size();++i)for(const auto& issue:closure.after.issues) {
            if(!issue.hard || issue.code!="cliff_port")continue;
            for(const auto& cell:rampTransactions_[i].before) {
                const int x=cell.cell.MapCoords&0xffff,y=static_cast<uint32_t>(cell.cell.MapCoords)>>16;
                const int distance=std::abs(x-issue.x)+std::abs(y-issue.y);
                if(distance<=best){best=distance;chosen=static_cast<int>(i);}
            }
        }
        if(chosen<0)break;
        const auto& failed=rampTransactions_[chosen];
        std::vector<uint8_t> removed(rampTransactions_.size(),0);removed[chosen]=1;
        std::set<std::pair<int,int>> touched;
        const auto include=[&](size_t i){for(const auto& old:rampTransactions_[i].before)touched.emplace(old.cell.MapCoords&0xffff,static_cast<uint32_t>(old.cell.MapCoords)>>16);};
        include(chosen);
        for(size_t i=chosen+1;i<rampTransactions_.size();++i) {
            for(const auto& old:rampTransactions_[i].before)if(touched.count({old.cell.MapCoords&0xffff,static_cast<int>(static_cast<uint32_t>(old.cell.MapCoords)>>16)})){removed[i]=1;break;}
            if(removed[i])include(i);
        }
        for(const auto& old:beforeCliffs_) {
            const int x=old.cell.MapCoords&0xffff,y=static_cast<uint32_t>(old.cell.MapCoords)>>16;
            *GetCellAt(x,y)=old.cell;WorkAt(x,y)=old.work;
        }
        decorativeTerrain_=beforeCliffDecor_;
        for(int i=static_cast<int>(rampTransactions_.size())-1;i>=chosen;--i)if(removed[i])for(const auto& old:rampTransactions_[i].before) {
            const int x=old.cell.MapCoords&0xffff,y=static_cast<uint32_t>(old.cell.MapCoords)>>16;
            *GetCellAt(x,y)=old.cell;WorkAt(x,y)=old.work;
        }
        for(size_t i=0;i<rampTransactions_.size();++i)if(removed[i]) {
            const auto& transaction=rampTransactions_[i];
            placedRamps_.erase(std::remove_if(placedRamps_.begin(),placedRamps_.end(),[&](const PlacedRamp& p){return p.x==transaction.x && p.y==transaction.y && p.level==transaction.level;}),placedRamps_.end());
        }
        DiagLog("RAMP-ROLLBACK anchor=(%d,%d) before=%d cells=%zu",failed.x,failed.y,closure.after.HardErrors(),touched.size());
        for(int i=static_cast<int>(rampTransactions_.size())-1;i>=chosen;--i)if(removed[i])rampTransactions_.erase(rampTransactions_.begin()+i);
        beforeCliffs_.clear();beforeCliffDecor_.clear();connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        plateauWaterContactsAssembled_ = false;
        PlaceCliffs();CorrectCliffTiles();RepairCliffPieces();ResolveTerrainSeams();FillGreenPlaceholders();
        if (!MaterializePlateauWaterContacts()) return false;
        closure=settle();
    }
    rampTransactions_.clear();beforeCliffs_.clear();beforeCliffDecor_.clear();
    return !plateauWaterContactsAssembled_ || WaterLandformsIntact(CaptureTerrainConnections());
}
