// ============================================================================
// MapGenRiver.cpp - river / water-body subsystem of the random map generator
//
// Legacy addresses identify the original routines used by the generator.
//
//   GenerateRiver        sub_59D510   river carving + post-processing chain
//   RollbackRiver        LABEL_151    failed-river rollback
//   FindCandidateCenter  sub_5A08D0   candidate search / front growth
//   GenerateDelta        sub_59E740   river-mouth delta fan
//   BuildWaterShore      sub_57A0C0   four-pass water smoothing
//   ResetPreviewState    sub_4A8BF0   foundation preview reset
//   MarkFoundation       sub_4A95A0   foundation footprint marking
//   TileNeighbourMask    sub_57B210   8-direction connectivity mask
//   FloodFill            sub_57A430   smoothing pass 1
//   CleanupTile          sub_57A320   smoothing pass 2
//   SelectShoreTile      sub_57ACF0   smoothing passes 3 / 4
//   SetFoundationCenter  sub_4A91B0   foundation-preview center move
//   PlaceIsoTile         sub_57B440   isotile foundation stamping
//   BuildWaterRing       sub_5A0700   ring 0 of a water body
//   IsWaterFamilyTile    sub_4865D0   water / shore tile family test
//   ExpandWaterBody      sub_5A0160   ring expansion / absorption
//   DecorateWaterTiles   sub_59C630   whole-map water-detail pass
//   PlaceWaterDetailTile sub_5A6C10   water detail tile stamping
//   LoadTheaterTiles     [General] tile-range snapshots of sub_545150
//
// GenerateLake (sub_59C920) was moved to MapGenLake.cpp.
// ============================================================================

#include "pch.h"
#include "MapGen.h"
#include "MapGenControls.h"
#include "MapGenTiming.h"
#include <fstream>
#include "MapGenConnections.h"
#include "MapGenLandformOutline.h"
#include "MapGenWoodBridges.h"

using namespace MapGenConnections;

#include <cmath>
#include <cstring>
#include <cstdlib>
#include <vector>
#include <algorithm>
#include <map>
#include <queue>
#include <set>
#include <tuple>

double RandomMapGenerator::RiverProfileVariation(double station, int period, uint32_t seed)
{
    const int sample = static_cast<int>(station / period);
    const auto offset = [&](int index) { return static_cast<int>(CoordHash(index, 0, seed) % 5) - 2; };
    const double t = (station - sample * period) / period;
    const double blend = t * t * (3 - 2 * t);
    return offset(sample) * (1 - blend) + offset(sample + 1) * blend;
}

double RandomMapGenerator::RiverPoolVariation(double station, double width, uint32_t seed)
{
    const int period = 17 + seed % 9;
    const int phase = (seed >> 12) % period;
    const double sweep = RiverProfileVariation(station + phase, period, seed);
    const double detail = RiverProfileVariation(station, 7, seed ^ 0x61D7u);
    return sweep * (std::min)(2.35, width * .21) + detail * .25;
}

// ---------------------------------------------------------------------------
// GenerateRiver - sub_59D510 river carving (one attempt). Implemented:
// automatic-mode start + initial angle + width / target length parameters
// (0x59d541 - 0x59d925) + the main-loop skeleton: step (1) center diamond
// check, step (2) cross-section carving with generation-code stamping /
// pollution, step (3) river-mouth delta trigger, step (4) center advance,
// and step (6) angle jitter (steps > 5, gaussian sigma pi/10
// rejection-clamped into theta0 +/- pi/2), step (7) width jitter (gaussian
// sigma 0.5 clamped into the fixed [w0-w0/2, w0+w0/2] window, w0 >= 2
// only), step (8) the 0.5% natural-termination roll
// (0x59d9a3 - 0x59e18d). Post-loop: exit gates + terminal lake (0x59e1a2
// - 0x59e235) and the whole tail (0x59e241 - 0x59e52d): four smoothing
// passes, lakeshore ring expansion, shore tile correction, the mountainous
// canyon branch, the finish expansion and the rollback. Tributaries join the
// completed trunk before the shared native shore pass.
//   §5.2 start + initial angle (automatic mode: random edge, gaussian angle)
//   §5.3 river width / target length parameters
//   §5.4 main loop (per-step: carve cross-section, delta trigger, advance,
//        angle/width jitter, natural termination)
//   §5.5 exit conditions + terminal lake
//   §5.6 top-level post-processing (smoothing, outer ring, shore tiles)
//   §5.7 mountainous canyon lift
//   §5.8 success path / §5.9 failure rollback
// ---------------------------------------------------------------------------
namespace
{
    constexpr double LastFallProgress = 2.0 / 3.0;

    std::vector<double> RiverDistance(const std::vector<XY>& course)
    {
        std::vector<double> distance(course.size());
        for (size_t i = 1; i < course.size(); ++i)
            distance[i] = distance[i-1] + std::hypot(course[i].first-course[i-1].first,
                course[i].second-course[i-1].second);
        return distance;
    }
}

MapGenConnections::XY RandomMapGenerator::ReserveRiverBridgeReach(const std::vector<MapGenConnections::XY>& course)
{
    using MapGenConnections::XY;
    // Reserve one short crossing reach before shoreline ownership exists.
    // The wider sections and bends in the rest of the river stay available
    // to the normal valley and waterfall planners.
    constexpr int MaximumHalfReach = 5;
    const bool required = NeedsInlandConnections();
    const int halfReach = required ? 3 : MaximumHalfReach;
    const int maxAddedWater = required ? 22 : 16;
    const int bankRoom = required ? 5 : 7;
    XY crossing{-1, -1};
    std::vector<XY> best, bestReclaimed;
    unsigned bestRank = (std::numeric_limits<unsigned>::max)();
    const auto river = [&](XY at) {
        return CellExists(at.first, at.second) && WorkAt(at.first, at.second).data[14] == genCode_;
    };
    const auto free = [&](XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell && !WorkAt(at.first, at.second).data[14]
            && (cell->IsoTileTypeIndex == 0 || cell->IsoTileTypeIndex == 0xffff);
    };
    for (size_t i = 10; i + 10 < course.size(); i += 3) {
        const auto a = course[i - 5], b = course[i + 5], center = course[i];
        const bool alongX = std::abs(b.first - a.first) > std::abs(b.second - a.second);
        const int line = alongX ? center.first : center.second;
        const int normal = alongX ? center.second : center.first;
        const auto at = [alongX, line](int step, int across) {
            return alongX ? XY{line + step, across} : XY{across, line + step};
        };
        std::array<int, 2 * MaximumHalfReach + 1> lower{}, upper{};
        int left = normal, right = normal;
        bool fits = true;
        for (int step = -halfReach; step <= halfReach && fits; ++step) {
            int anchor = normal;
            const int drift = required ? 3 : 1;
            for (int offset = 1; !river(at(step,anchor)) && offset <= drift; ++offset) {
                if (river(at(step,normal-offset))) anchor = normal-offset;
                else if (river(at(step,normal+offset))) anchor = normal+offset;
            }
            if (!river(at(step,anchor))) { fits = false; break; }
            int low = anchor, high = anchor;
            while (low > normal - 15 && river(at(step, low - 1))) --low;
            while (high < normal + 15 && river(at(step, high + 1))) ++high;
            lower[step + halfReach] = low;
            upper[step + halfReach] = high;
            left = (std::min)(left, low);
            right = (std::max)(right, high);
        }
        if (!fits || right - left > 24) continue;
        // The native low bridge also spans the two wet shore transitions.
        // Keep that room in the raw bed where a dry route is required.
        const int bridgeBed = MapGenBridgeTiles::LowMaximumWater - 5;
        const bool narrow = required && right - left > bridgeBed;
        if (narrow) {
            int cost = (std::numeric_limits<int>::max)();
            int bestLeft = left;
            for (int bank = (std::max)(left,normal - bridgeBed); bank <= (std::min)(normal,right - bridgeBed); ++bank) {
                int changed = 0;
                for (int i = 0; i <= 2 * halfReach; ++i)
                    changed += std::abs(bank - lower[i]) + std::abs(bank + bridgeBed - upper[i]);
                if (changed < cost) { cost = changed; bestLeft = bank; }
            }
            left = bestLeft;
            right = bestLeft + bridgeBed;
        }
        if (right - left < 2) { --left; ++right; }

        std::vector<XY> added, reclaimed;
        for (int step = -halfReach; step <= halfReach && fits; ++step) {
            const int low = lower[step + halfReach], high = upper[step + halfReach];
            // Taper the outer row on each end of the straight shore.
            const int inset = std::abs(step) == halfReach;
            const int shoulder = (required ? 3 : 2) + inset;
            if (low - left > shoulder || right - high > shoulder) { fits = false; break; }
            const int start = narrow ? left - inset : (std::min)(low, left + inset);
            const int end = narrow ? right + inset : (std::max)(high, right - inset);
            if (narrow && (start - low > 4 || high - end > 4)) { fits = false; break; }
            for (int across = low; across < start; ++across) reclaimed.push_back(at(step, across));
            for (int across = end + 1; across <= high; ++across) reclaimed.push_back(at(step, across));
            for (int across = start; across <= end; ++across) {
                const auto xy = at(step, across);
                if (river(xy)) continue;
                if (!free(xy)) { fits = false; break; }
                added.push_back(xy);
            }
            const auto clearBank = [&](int across) {
                return (narrow && across >= low && across <= high) || free(at(step, across));
            };
            for (int offset = 1; offset <= bankRoom && fits; ++offset)
                fits = clearBank(start - offset) && clearBank(end + offset);
        }
        if (!fits || added.size() + reclaimed.size() > static_cast<size_t>(maxAddedWater)) continue;
        const unsigned rank = static_cast<unsigned>(added.size() + reclaimed.size()) * 16
            + CoordHash(center.first, center.second, config_.mapRngSeed ^ 0xAD319u) % 64;
        if (rank < bestRank) {
            bestRank = rank;
            best = std::move(added);
            bestReclaimed = std::move(reclaimed);
            crossing = at(0, (left + right) / 2);
        }
    }
    for (const auto xy : best) {
        auto* cell = GetCellAt(xy.first, xy.second);
        WorkAt(xy.first, xy.second).data[14] = genCode_;
        cell->IsoTileTypeIndex = WaterFillTile();
        cell->Height = 0;
    }
    for (const auto xy : bestReclaimed) {
        auto* cell = GetCellAt(xy.first, xy.second);
        WorkAt(xy.first, xy.second).data[14] = 0;
        cell->IsoTileTypeIndex = 0;
        cell->Height = 0;
    }
    if (crossing.first >= 0)
        DiagLog("RIVER bridge reach at=%d,%d widened=%zu narrowed=%zu", crossing.first, crossing.second, best.size(), bestReclaimed.size());
    return crossing;
}

void RandomMapGenerator::CarveRiverTributaries(const std::vector<XY>& trunk, int width, int budget,
    int limit, XY protectedCrossing, std::vector<std::vector<XY>>& branches)
{
    const int span = (std::min)(size_.mapWidth, size_.mapHeight);
    const int minimumChord = (std::max)(45, span / 3);
    const int padding = (std::max)(20, minimumChord / 3);
    if (limit <= 0 || budget < minimumChord * 4 || trunk.size() <= 2 * static_cast<size_t>(padding)) return;

    const uint32_t salt = CoordHash(trunk.front().first, trunk.front().second, config_.mapRngSeed ^ 0x54524942u);
    const int mapWidth = size_.mapWidth, mapHeight = size_.mapHeight;
    struct Inlet { XY at; int edge; };
    std::vector<Inlet> inlets;
    constexpr XY inward[] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
    for (int edge = 0; edge < 4; ++edge) {
        const int reach = edge % 2 ? mapHeight : mapWidth - (edge == 2);
        const int margin = std::clamp(reach / 7, 7, 18);
        for (int i = margin + static_cast<int>(CoordHash(edge, reach, salt) % 8); i < reach - margin; i += 8) {
            const XY at = edge == 0 ? XY{i + 1, mapWidth - i}
                : edge == 1 ? XY{mapWidth + i, i + 1}
                : edge == 2 ? XY{mapHeight + i + 1, mapWidth + mapHeight - i - 1}
                            : XY{i + 1, mapWidth + i};
            const auto* cell = GetCellAt(at.first, at.second);
            if (cell && IsPlaceholderTile(cell) && WorkAt(at.first, at.second).data[14] == 0)
                inlets.push_back({at, edge});
        }
    }

    const auto distance = [](XY a, XY b) { return std::hypot(a.first - b.first, a.second - b.second); };
    const auto trunkWater = [&](XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell && IsWaterTile(cell) && WorkAt(at.first, at.second).data[14] == genCode_;
    };
    struct Reach {
        Inlet inlet;
        size_t junction;
        double length, rank;
        uint32_t seed;
    };
    std::vector<Reach> candidates;
    for (size_t i = padding; i + padding < trunk.size(); i += 7) {
        const auto join = trunk[i];
        if (!trunkWater(join) || !IsWithinUsableArea(
                {static_cast<int16_t>(join.first), static_cast<int16_t>(join.second)}, true)
            || (protectedCrossing.first >= 0 && distance(join, protectedCrossing) < 28)) continue;
        const auto before = trunk[i - 5], after = trunk[i + 5];
        const double heading = distance(before, after);
        if (heading < 5) continue;
        const double tx = (after.first - before.first) / heading, ty = (after.second - before.second) / heading;
        for (const auto& inlet : inlets) {
            const double length = distance(inlet.at, join);
            if (length < minimumChord || length * 4.0 > budget) continue;
            const double ux = (join.first - inlet.at.first) / length, uy = (join.second - inlet.at.second) / length;
            const double across = tx * uy - ty * ux, along = tx * ux + ty * uy;
            if (std::abs(across) < .40 || along < -.25
                || ux * inward[inlet.edge].first + uy * inward[inlet.edge].second < .38) continue;
            const uint32_t seed = CoordHash(inlet.at.first, inlet.at.second, salt ^ static_cast<uint32_t>(i));
            const double rank = std::abs(along - .55) * 19 + std::abs(length - 1.55 * minimumChord) * .10
                + (seed % 100) * .075;
            candidates.push_back({inlet, i, length, rank, seed});
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](const Reach& a, const Reach& b) {
        return std::tie(a.rank, a.seed, a.junction, a.inlet.at)
            < std::tie(b.rank, b.seed, b.junction, b.inlet.at);
    });

    const auto trunkRng = rng_;
    constexpr int maximumSurveys = 64;
    int surveys = 0;
    for (const auto& plan : candidates) {
        if (branches.size() >= static_cast<size_t>((std::min)(limit, 2)) || budget < minimumChord * 4) break;
        if (plan.length * 4 > budget) continue;
        const XY target = trunk[plan.junction], inlet = plan.inlet.at;
        if (std::any_of(branches.begin(), branches.end(), [&](const auto& branch) {
            return distance(target, branch.back()) < minimumChord * .70 || distance(inlet, branch.front()) < minimumChord * .75;
        })) continue;
        if (++surveys > maximumSurveys) break;

        const RiverConfluence confluence{trunk, plan.junction, protectedCrossing, minimumChord,
            static_cast<int>(std::ceil(plan.length * 2.25)), budget};
        const double angle = std::atan2(inlet.second - target.second, target.first - inlet.first);
        int start = inlet.first | (inlet.second << 16);
        std::vector<XY> stations;
        const int oldWet = usedWaterCells_;
        rng_.Seed(plan.seed);
        if (!GenerateRiver(&start, angle, &stations, nullptr, nullptr, width, nullptr, nullptr, 0, 0, &confluence)) continue;
        const int wet = usedWaterCells_ - oldWet;
        budget -= wet + static_cast<int>(stations.size() / 2);
        const XY join = stations.back();
        DiagLog("RIVER-TRIBUTARY g=%d edge=%d inlet=(%d,%d) joint=(%d,%d) chord=%.1f stations=%zu new-wet=%d engine=river",
            genCode_, plan.inlet.edge, inlet.first, inlet.second, join.first, join.second,
            distance(inlet, join), stations.size(), wet);
        branches.push_back(std::move(stations));
    }
    rng_ = trunkRng;
}

bool RandomMapGenerator::RiverTributariesIntact(const std::vector<std::vector<XY>>& branches) const
{
    const int side = size_.workSide;
    constexpr XY steps[] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
    for (const auto& course : branches) {
        if (course.empty()) return false;
        const auto inlet = course.front(), joint = course.back();
        if (!IsRiverFallWater(GetCellAt(inlet.first, inlet.second))
            || !IsRiverFallWater(GetCellAt(joint.first, joint.second))) return false;

        // Follow the actual native wet subtiles in a corridor about the
        // planned course. A coincidental path through other water is not a
        // substitute for the branch's own bed.
        std::vector<uint8_t> wet(static_cast<size_t>(side) * side, 0);
        for (const auto& at : course) for (int dy = -3; dy <= 3; ++dy)
        for (int dx = -3; dx <= 3; ++dx) {
            const int x = at.first + dx, y = at.second + dy;
            if (IsRiverFallWater(GetCellAt(x, y))) wet[x + side * y] = 1;
        }

        std::vector<XY> pending{inlet};
        wet[inlet.first + side * inlet.second] = 2;
        for (size_t i = 0; i < pending.size(); ++i) for (const auto& step : steps) {
            const int x = pending[i].first + step.first, y = pending[i].second + step.second;
            if (x < 0 || y < 0 || x >= side || y >= side || wet[x + side * y] != 1) continue;
            wet[x + side * y] = 2;
            pending.emplace_back(x, y);
        }
        if (wet[joint.first + side * joint.second] != 2) return false;
    }
    return true;
}

// Survey wide chords through each sufficiently large island. The same
// river carver varies width and bends while the initial sea supplies the outlet.
void RandomMapGenerator::GenerateIslandRivers()
{
    if (waterAmount_ < 12 || !cellSlots_ || !workCells_) return;
    using MapGenConnections::XY;
    constexpr XY directions[] = {{1,0}, {0,1}, {-1,0}, {0,-1}};
    const int side = size_.workSide;
    const auto index = [side](XY at) { return at.first + side * at.second; };
    const auto advance = [](XY a, XY d, int step = 1) {
        return XY{a.first + step*d.first, a.second + step*d.second};
    };
    const auto land = [&](XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell && IsPlaceholderTile(cell);
    };
    struct CoastSite { XY inlet, direction; int length, island, islandArea, rank; };
    std::vector<CoastSite> sites;
    std::vector<int> island(static_cast<size_t>(side) * side, -1);
    int id = 0;
    CellIterator cells;
    int totalLand = 0;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) totalLand += IsPlaceholderTile(cell);
    if (!totalLand) return;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const XY seed{cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16};
        if (!land(seed) || island[index(seed)] >= 0) continue;
        ++id;
        std::vector<XY> coast;
        std::vector<XY> ground{seed};
        island[index(seed)] = id;
        for (size_t i = 0; i < ground.size(); ++i) {
            bool atCoast = false;
            for (const auto d : directions) {
                const auto next = advance(ground[i], d);
                if (!land(next)) { atCoast = true; continue; }
                if (island[index(next)] != -1) continue;
                island[index(next)] = id;
                ground.push_back(next);
            }
            if (atCoast) coast.push_back(ground[i]);
        }
        constexpr int MinimumIslandFloor = 1900;
        const auto share = (static_cast<int64_t>(ground.size()) * config_.playerCount + totalLand - 1) / totalLand;
        // Splitting a long island makes new shore and takes room from
        // both banks. Keep enough dry interior for the island's share of
        // starts, with room for two extra approaches around the channel.
        const int64_t capacity = share ? (share+2)*config_.startingArea*3 : 0;
        if (static_cast<int64_t>(ground.size()) < (std::max)(static_cast<int64_t>(MinimumIslandFloor),capacity)) continue;
        for (const auto inlet : coast) for (const auto d : directions) {
            const auto sea = advance(inlet, d, -1);
            const auto* origin = GetCellAt(sea.first, sea.second);
            if (!origin || !IsWaterTile(origin)) continue;
            int length = 0;
            while (land(advance(inlet, d, length))) ++length;
            const auto end = advance(inlet,d,length);
            const auto* outlet = GetCellAt(end.first, end.second);
            if (length < 46 || !outlet || !IsWaterTile(outlet)) continue;
            const XY bank{-d.second,d.first};
            const int width = (std::min)(8,3+waterAmount_/17);
            bool roomy = true;
            for (int station = 8; station < length - 8 && roomy; station += 4)
                for (int sign : {-1, 1})
                    roomy &= land(advance(advance(inlet,d,station),bank,sign*(width/2+6)));
            if (!roomy) continue;
            const int rank = length + static_cast<int>(CoordHash(inlet.first,inlet.second,config_.mapRngSeed)%23);
            sites.push_back({inlet,d,length,id,static_cast<int>(ground.size()),rank});
        }
    }
    if (sites.empty()) return;
    // Use the larger landmass first. A long chord through a slender
    // starting island can cut up all the land needed for its coast and
    // relief even though the river banks themselves have enough room.
    std::stable_sort(sites.begin(),sites.end(),[](const CoastSite& a,const CoastSite& b) {
        return std::tie(a.islandArea,a.rank) > std::tie(b.islandArea,b.rank);
    });
    // Keep the original sea for all river proposals. A pond enclosed in
    // the island or another river's newly cut mouth is not an ocean exit.
    std::vector<uint8_t> openSea(island.size());
    std::vector<XY> sea;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const int x = cell->MapCoords & 0xffff, y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        WorkAt(x,y).data[14] = 0;
        const XY at{x,y};
        if (IsWaterTile(cell) && std::any_of(std::begin(directions),std::end(directions),[&](XY d) {
            const auto next = advance(at,d);
            return !GetCellAt(next.first,next.second);
        })) {
            openSea[index(at)] = 1;
            sea.push_back(at);
        }
    }
    for (size_t i = 0; i < sea.size(); ++i) for (const auto d : directions) {
        const auto next = advance(sea[i],d);
        const auto* cell = GetCellAt(next.first,next.second);
        if (!cell || openSea[index(next)] || !IsWaterTile(cell)) continue;
        openSea[index(next)] = 1;
        sea.push_back(next);
    }
    std::set<int> usedIslands;
    std::vector<XY> tried;
    const int quota = 1 + (waterAmount_ >= 65);
    const auto originalRandom = rng_;
    for (const auto& site : sites) {
        if (plannedRiverPaths_ >= quota || tried.size() >= 8) break;
        if (!openSea[index(advance(site.inlet,site.direction,-1))] || usedIslands.count(site.island)
            || std::any_of(tried.begin(),tried.end(),[&](XY at) {
            return std::abs(at.first-site.inlet.first) + std::abs(at.second-site.inlet.second) < 8;
        })) continue;
        tried.push_back(site.inlet);
        ++genCode_;
        const double angle = std::atan2(-site.direction.second, site.direction.first);
        RiverCourse course;
        const int width = (std::min)(8,3+waterAmount_/17);
        // A failed shoreline approach should not advance the random stream
        // for the later cliffs, roads or bases.
        rng_.Seed(CoordHash(site.inlet.first,site.inlet.second,config_.mapRngSeed ^ 0x610A1u));
        const auto siteRandom = rng_;
        bool carved = false;
        // A sea-to-sea chord cannot be lifted without lifting the sea. For a
        // sufficiently long surveyed chord, start inside the island and keep
        // its far sea mouth. The draft below proves that no other sea contact
        // opens along the new bed; a miss retains the original chord behavior.
        if (site.length >= 90 && waterAmount_ > 20
            && MapGenControls::AllowsWaterfalls(globalOptions_.cliffDensity)) {
            const auto source = advance(site.inlet,site.direction,site.length/3);
            int start = source.first | (source.second << 16);
            const IslandRiverBoundary boundary{island,openSea,site.island,36,2*site.length+24,true};
            carved = GenerateRiver(&start, angle, &course.stations, nullptr, &course.outlet, width, nullptr, &boundary);
            course.islandSource = carved;
        }
        if (!carved) {
            course = {};
            rng_ = siteRandom;
            int start = site.inlet.first | (site.inlet.second << 16);
            const IslandRiverBoundary boundary{island,openSea,site.island,(std::max)(36,site.length/3),2*site.length+24};
            carved = GenerateRiver(&start, angle, &course.stations, nullptr, &course.outlet, width, nullptr, &boundary);
        }
        if (!carved) continue;
        DiagLog("ISLAND-RIVER island=%d stations=%zu width=%d trials=%zu inland-source=%d",site.island,course.stations.size(),width,tried.size(),static_cast<int>(course.islandSource));
        riverCourses_.push_back(std::move(course));
        usedIslands.insert(site.island);
        ++plannedRiverPaths_;
    }
    rng_ = originalRandom;
    if (plannedRiverPaths_ == 0) return;
    riverChannelMask_.resize(island.size(),0);
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const int x = cell->MapCoords & 0xffff, y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        if (IsWaterTile(cell) && WorkAt(x,y).data[14] > 0) riverChannelMask_[index({x,y})] = 1;
    }
}

bool RandomMapGenerator::GenerateRiver(int* startXY, double initialAngle,
                                       std::vector<MapGenConnections::XY>* course,
                                       std::vector<std::vector<XY>>* branches, RiverOutlet* outlet, int plannedWidth,
                                       MapGenConnections::XY* bridgeReach, const IslandRiverBoundary* islandBoundary, int branchBudget,
                                       int tributaryLimit, const RiverConfluence* confluence)
{
    int start;     // packed start cell, low16 = X, high16 = Y
    double angle;  // current flow direction theta (radians)

    const bool budgetedCourse = plannedWidth > 0;
    const bool plannedTributaries = branches && course && !islandBoundary && tributaryLimit > 0 && branchBudget >= 180;
    const bool deferWaterfall = course != nullptr;

    if (*startXY != 0)
    {
        // Specified-start branch (0x59d7f3): take the
        // given start cell and angle verbatim, no RNG consumed here.
        // (Vanilla also tests a2[2]; the top-level call passes a zeroed
        // start struct and surveyed inlets pass an on-map cell, so
        // "*startXY != 0" alone reproduces both vanilla branches.)
        start = *startXY;
        angle = initialAngle;
    }
    else
    {
        // ---- Automatic mode: random edge start (0x59d556 - 0x59d7e2) ----
        const int W = size_.mapWidth;   // W' = MapRect.Width
        const int H = size_.mapHeight;  // H' = MapRect.Height

        // (1) Pick one of the four diamond edges, edge in [0, 3]
        //     (0x59d5c4: F2I64(rand * 4 * kUnitScale), reject > 3)
        int edge = rng_.RandomFloatRange(0, 3);

        // (2) Two free edge parameters, both drawn unconditionally
        //     (0x59d60c / 0x59d659): u in [0, W'-1], v in [0, H'-1]
        int u = rng_.RandomFloatRange(0, W - 1);
        int v = rng_.RandomFloatRange(0, H - 1);

        // (3) Start cell from the 4-entry candidate table (built
        //     0x59d693 - 0x59d762, picked by edge at 0x59d772):
        //       edge=0: (u+1,       W'-u)     edge x+y = W'+1
        //       edge=1: (W'+H'-1-v, H'-v)     edge x-y = W'-1
        //       edge=2: (W'+H'-1-u, H'+u)     line parallel to the
        //                                       x+y = W'+2H' edge, inset 1
        //       edge=3: (v+1,       W'+v)     edge y-x = W'-1
        switch (edge)
        {
        case 0:  start = (u + 1) | ((W - u) << 16); break;
        case 1:  start = (W + H - 1 - v) | ((H - v) << 16); break;
        case 2:  start = (W + H - 1 - u) | ((H + u) << 16); break;
        default: start = (v + 1) | ((W + v) << 16); break;
        }

        // (4) Edge inward base angle (0x59d6a1):
        //       thetaEdge = 7*pi/4 - edge * pi/2
        //     (asm 0x59d67b: fild edge; fmul dbl_7E2820; fsubr dbl_7EDA30.
        //     The pi/2 constant is 0x3FF921FB54442D18, so the literal needs
        //     all 17 digits - the 16-digit 1.570796326794897 parses 2 ulp
        //     high and drifts the sampled edge angle.)
        //     The flow step is (x += cos t, y -= sin t), so each base
        //     angle points from its edge straight into the map.
        double thetaEdge = 5.497787143782138 - edge * 1.5707963267948966;

        // (5) Initial flow angle: gaussian rejection sampling inside
        //     [thetaEdge - pi/4, thetaEdge + pi/4] (0x59d7c5), sigma =
        //     pi/6 (0x59d6a9), center = thetaEdge. The degenerate-range
        //     fallback (0x59d78a) re-centers on the midpoint; it cannot
        //     fire here (pi/6 < pi/4) but is kept verbatim.
        double lo = thetaEdge - 0.7853981633974483;
        double hi = thetaEdge + 0.7853981633974483;
        double sigma = 0.5235987755982988;
        double center = thetaEdge;
        if (center - sigma > hi || center + sigma < lo)
        {
            sigma = (hi - lo) * 0.5;
            center = sigma + lo;
        }
        do
        {
            do
            {
                angle = rng_.Gaussian() * sigma + center;
            } while (angle < lo);
        } while (angle > hi);
    }

    // Start cell must be a valid diamond cell (0x59d817 - 0x59d83e):
    // W' < X+Y <= W'+2H' and |X-Y| < W'; outside -> the attempt fails.
    if (!CellExists(start & 0xFFFF, (uint32_t)start >> 16))
        return false;

    // ---- River width (0x59d84f - 0x59d8b6) ----
    // maxWidth = F2I64(max(waterAmount * 0.07, 1.0)); initial width is
    // drawn from [1, maxWidth] (waterAmount <= 14 pins the width at 1).
    double maxWidthF = waterAmount_ * 0.07;
    if (maxWidthF < 1.0)
        maxWidthF = 1.0;
    const int maxWidth = (int)maxWidthF;  // F2I64 truncation
    const bool narrowRiver = MapGenControls::NarrowRivers(waterAmount_);
    const bool narrowMainReach = narrowRiver && course;
    // Survey the usable banks along the approach to a broad reach. A long
    // thin map can have less room for it than a compact map of the same area.
    const auto roomForBroadApproach = [&] {
        const double dx = std::cos(angle), dy = -std::sin(angle);
        const int x = start & 0xffff, y = static_cast<uint32_t>(start) >> 16;
        const int halfWidth = (std::max)(5, plannedWidth / 2) + 10;
        for (int step = 22; step <= 58; step += 6)
            for (int bank : {-1, 1}) {
                const int px = x + static_cast<int>(std::lround(dx * step - dy * bank * halfWidth));
                const int py = y + static_cast<int>(std::lround(dy * step + dx * bank * halfWidth));
                const auto* cell = GetCellAt(px,py);
                if (!cell || IsWaterTile(cell)
                    || !IsWithinUsableArea({static_cast<int16_t>(px),static_cast<int16_t>(py)},true)) return false;
            }
        return true;
    };
    const bool broadMainReach = course && globalOptions_.cliffDensity > 0
        && waterAmount_ >= 40 && roomForBroadApproach();
    const int narrowWidth = 2 + waterAmount_ / 15;
    const int nominalWidth = plannedWidth > 0 ? plannedWidth
        : narrowMainReach ? rng_.RandomFloatRange(narrowWidth, narrowWidth + 1)
        : broadMainReach ? rng_.RandomFloatRange(9, (std::max)(12, maxWidth))
        : rng_.RandomFloatRange(1, maxWidth);
    const int width = plannedTributaries && plannedWidth == 0 && nominalWidth > 5 ? nominalWidth - 1 : nominalWidth;
    const bool variableNarrowReach = narrowMainReach && narrowWidth >= 3;
    const uint32_t widthSeed = CoordHash(start & 0xffff, static_cast<uint32_t>(start) >> 16,
        config_.mapRngSeed ^ 0x76F301Bu);
    const double gain = config_.WaterWave();
    const auto wave = config_.WaterWaveProfile();
    const MapGenLandformOutline::RiverBanks bankProfile(widthSeed,wave);
    const MapGenLandformOutline::LocalVariation widthVariation(widthSeed,0.,wave);
    const bool wideProfile = MapGenControls::WideRiver(plannedWidth);
    const bool unevenPoolSpacing = wideProfile && !islandBoundary && !confluence && course
        && waterAmount_ < 65 && size_.VisibleCellCount() >= 40000 && NeedsInlandConnections();
    constexpr int ReachStart = 11, BendStart = 30, BendLength = 20, ReachEnd = 73;
    double reachTurn = 0;
    const auto sectionWidth = [&](int step, double current) {
        if (!variableNarrowReach && !plannedWidth) return current;
        const auto local = widthVariation.At(step);
        // Wide pools and constrictions persist for several sections. A
        // smaller, shorter variation keeps their slopes from repeating.
        if (wideProfile) {
            // Use the original cross-sections until the turn has been
            // surveyed. Extra pool cuts on a turning corridor can leave
            // narrow returns where the inner bank already changes course.
            const bool varySpacing = unevenPoolSpacing && (!broadMainReach || (step > ReachStart && !reachTurn));
            const double station = varySpacing ? (std::max)(0.0, step
                + 4 * local.gain * RiverProfileVariation(local.gainPhase, 27, widthSeed ^ 0x7B8D1u)) : step;
            return (std::max)(5.0, width + local.gain * RiverPoolVariation(widthVariation.At(station).gainPhase,width,widthSeed));
        }
        const double variation = local.gain * RiverProfileVariation(local.gainPhase, 11, widthSeed);
        if (plannedWidth)
            return (std::max)(1.0, width + variation * (std::min)(.75, width * .15));
        return (std::max)(2.0, width + variation + (current - width) * .25);
    };
    constexpr int minimumLength = 40;

    // ---- Target length in [35, 125] cells (0x59d901 - 0x59d925) ----
    // Vanilla multiplies by the pre-folded constant 91 * kUnitScale
    // (2.118758857743526e-08); (rand * 91) * kUnitScale here is identical
    // except for a possible 1-ulp difference that cannot flip F2I64.
    const int targetLength = islandBoundary ? islandBoundary->maximumSteps : rng_.RandomFloatRange(35, 125);

    // [TEMP DIAG] resolved start and parameters for this attempt.
    DiagLog("RIVER g=%d start=(%d,%d) angle=%.3f width=%d target=%d%s",
            genCode_, start & 0xFFFF, static_cast<uint32_t>(start) >> 16,
            angle, width, targetLength, confluence ? " confluence" : "");

    // ---- Pre-loop state (0x59d940 - 0x59d9a3) ----
    const double theta0 = angle;  // vanilla `number`: the initial flow angle;
                                  // the step-6 jitter clamps the current
                                  // angle into theta0 +/- pi/2 and the delta
                                  // trigger measures drift against it
    double curWidth = (double)width;   // number_3: current width; lives as a
                                       // double because the width jitter
                                       // (step 7) adds gaussian deltas to it
    double cx = (double)(start & 0xFFFF) + 0.5;          // p_number 0x59d963
    double cy = (double)((uint32_t)start >> 16) + 0.5;   // number_11 0x59d974
    // Step-6 clamp bounds (0x59d988 - 0x59d99c): theta0 +/- pi/2; the pi/2
    // literal 1.5707963267948966 is dbl_7E2820's exact bit pattern.
    const double angleLo = theta0 - 1.5707963267948966;    // v112
    const double angleHi = theta0 + 1.5707963267948966;    // v114
    // Step-7 clamp bounds (0x59d8d7 - 0x59d8ee): [w0 - w0/2, w0 + w0/2]
    // with an integer-division half (cdq / sub / sar 1) - w0 = 5 gives
    // [3, 7], NOT [2.5, 7.5]. widthHalf doubles as the step-7 gate
    // (v86 > 0 <=> w0 >= 2 - a width-1 river never jitters).
    const int    widthHalf = width / 2;                     // v86
    const double widthLo   = curWidth - (double)widthHalf;  // v101
    const double widthHi   = curWidth + (double)widthHalf;  // v113

    bool   alive    = true;  // v73: survival flag; cleared when a carve cell
                             // hits another pass's water (pollution, checked
                             // at the top of the next iteration, 0x59da03)
    int    steps    = 0;     // n0x7D_1: cells advanced
    int minSection = width, maxSection = width;
    double termRand = 1.0;   // number_5: natural-termination random
    double reachAngle = angle;
    double reachDrift = 0;
    bool guidedNarrowReach = false;
    constexpr double QuarterTurn = 1.5707963267948966;
    const double detailWeight = std::clamp((static_cast<double>(size_.VisibleCellCount()) - 20000.0) / 24000.0, 0.0, 1.0);
    const bool variedBroadReach = broadMainReach && detailWeight >= .5;
    const int bendStart = variedBroadReach ? BendStart - 3 - static_cast<int>((widthSeed >> 7) % 6) : BendStart;
    const int bendLength = variedBroadReach ? BendLength + static_cast<int>((widthSeed >> 16) % 8) : BendLength;
    const int driftLength = std::clamp(4 * width, 24, ReachEnd - bendStart);
    const double bendSplit = .33 + ((widthSeed >> 4) % 33) * .01;
    const double secondBend = .45 + ((widthSeed >> 21) % 40) * .01;
    std::array<double,ReachEnd-ReachStart+1> riverOffsets{};
    const auto reachHeading = [&](int step, double turn, double drift = 0.0) {
        const int elapsed = (std::max)(0, (std::min)(bendLength, step - bendStart));
        const double t = std::clamp(static_cast<double>(step - bendStart) / driftLength, 0.0, 1.0);
        if (variedBroadReach) {
            // Shorten the straight approach to the turn. The surveyed
            // widening and narrowing can now sit on different shoulders
            // while the engineered reach keeps its end headings.
            const double u = static_cast<double>(elapsed) / bendLength;
            const double turnProgress = u * (.35 + .65 * u * (3 - 2*u));
            const bool beforeShoulder = t <= bendSplit;
            const double phase = beforeShoulder ? t / bendSplit : (t - bendSplit) / (1 - bendSplit);
            const double lobe = 4 * phase * (1 - phase);
            return reachAngle + turn * turnProgress + drift * lobe * (beforeShoulder ? 1 : -secondBend);
        }
        // The second harmonic has the same anchored end headings as the
        // long bend and adds local curvature without consuming RNG draws.
        return reachAngle + turn * elapsed / BendLength
            + drift * (std::sin(4 * QuarterTurn * t) + .35 * detailWeight * std::sin(8 * QuarterTurn * t));
    };
    const auto roomForBentReach = [&](double turn, double drift = 0.0) {
        if (reachAngle + turn - std::abs(drift) < angleLo || reachAngle + turn + std::abs(drift) > angleHi)
            return false;
        double x = cx, y = cy;
        // Check the water corridor plus enough adjoining ground to fit the
        // native upper banks. The first few approach cells are at the rim.
        for (int step = ReachStart; step < ReachEnd; ++step) {
            const int section = wideProfile ? static_cast<int>(sectionWidth(step, width) + .5) : width;
            const int bankMargin = section / 2 + 12;
            const double heading = reachHeading(step, turn, drift);
            if (detailWeight > 0.0 && (heading < angleLo || heading > angleHi)) return false;
            const double dx = std::cos(heading), dy = std::sin(heading);
            if (step >= bendStart - 8) for (int side : {-1, 1}) {
                const int sx = F2I64(x + side * bankMargin * dy);
                const int sy = F2I64(y + side * bankMargin * dx);
                if (!CellExists(sx, sy)
                    || !IsWithinUsableArea({static_cast<int16_t>(sx), static_cast<int16_t>(sy)}, true)) return false;
                // The added drift must have dry banks, not merely fall
                // inside the playable diamond. Existing turn fits keep their
                // original survey and fallback behavior.
                if (detailWeight > 0.0 && drift != 0.0 && IsWaterTile(GetCellAt(sx, sy))) return false;
            }
            x += dx;
            y -= dy;
        }
        return true;
    };
    // A long corridor reserves room for a valley. Its axis describes where
    // the valley goes, while the river can still cross that axis inside the
    // available land. Survey one continuous guide before carving this reach.
    // Both ends stay on the original axis. A tight bank only tapers the
    // displacement nearby, so it cannot straighten the entire river.
    const auto planRiverOffsets = [&] {
        constexpr size_t count=ReachEnd-ReachStart;
        const MapGenLandformOutline::LocalVariation variation(widthSeed ^ 0xAD41u,0.,wave);
        double x=cx,y=cy;
        for(size_t i=0;i<=count;++i) {
            const int step=ReachStart+static_cast<int>(i);
            const double heading=reachHeading(step,reachTurn,reachDrift);
            const double nx=std::sin(heading),ny=std::cos(heading);
            const double envelope=std::clamp((std::min)(i,count-i)/8.,0.,1.);
            const double amplitude=std::clamp(width*.48,1.75,6.)*envelope;
            const auto local=variation.At(step);
            const double broad=local.gain*MapGenLandformOutline::BankNoise(local.gainPhase/24.+.53*gain,1.73*gain,widthSeed ^ 0xB34D1u);
            const double shoulder=MapGenLandformOutline::BankShoulder(local.phase*.47+(widthSeed%37),widthSeed ^ 0xAD41u);
            const double requested=amplitude*(.82*broad+.58*local.amplitude*shoulder+.36*local.course);
            const double margin=sectionWidth(step,width)*.5+5.;
            // Only spend dry space on the side the channel moves towards.
            // The original reach already supplies the opposite bank.
            const double sign=requested<0 ? -1. : 1.;
            double room=0.;
            for(int d=1;d<=static_cast<int>(std::ceil(std::abs(requested)));++d) {
                const int px=F2I64(x+sign*(margin+d)*nx),py=F2I64(y+sign*(margin+d)*ny);
                if(!CellExists(px,py) || !IsWithinUsableArea({int16_t(px),int16_t(py)},true)
                    || IsWaterTile(GetCellAt(px,py))) break;
                room=d;
            }
            riverOffsets[i]=sign*(std::min)(std::abs(requested),room);
            x+=ny; y-=nx;
        }
        // Bound the bank's lateral slope in both directions. A narrowing
        // surveyed downstream influences the approach before the obstruction.
        const auto taper=[](double value,double neighbour) {
            const double limit=std::abs(neighbour)+.52;
            return std::clamp(value,-limit,limit);
        };
        for(size_t i=1;i<=count;++i) riverOffsets[i]=taper(riverOffsets[i],riverOffsets[i-1]);
        for(size_t i=count;i-->0;) riverOffsets[i]=taper(riverOffsets[i],riverOffsets[i+1]);
    };
    struct DraftCell { MapCell* cell; int tile; int frame; };
    std::vector<DraftCell> draftWrites;
    const bool draft = islandBoundary || confluence;
    // The new bed has a temporary mark so an unsuccessful confluence can
    // be undone without affecting the trunk or an earlier tributary.
    const int activeCode = genCode_ + (confluence != nullptr);
    bool reachedOuterWater = false;
    bool joinedTrunk = false;
    const XY inlet{start & 0xffff, static_cast<uint32_t>(start) >> 16};
    const XY target = confluence ? confluence->trunk[confluence->station] : XY{};
    const int joinRadius = (std::max)(15, width * 2);
    const auto distanceSquared = [](XY a, XY b) {
        const int dx = a.first - b.first, dy = a.second - b.second;
        return dx * dx + dy * dy;
    };
    const int side = size_.workSide;
    const auto isOpenSea = [&](int x, int y) {
        return x >= 0 && x < side && y >= 0 && y < side && islandBoundary->openSea[x + side*y];
    };
    const auto nearConfluence = [&](XY at) {
        const int reach = joinRadius + (std::max)(3, width);
        return distanceSquared(at, target) <= reach * reach;
    };
    int    deltaCount = 0;   // v83 (init 0x59d537): river-mouth deltas placed
                             // by this river - the trigger caps it at 1; the
                             // post-loop phases read it too (canyon / rollback
                             // selection, doc 5.7 - 5.9)

    // ---- Main loop (0x59d9a3 - 0x59e18d): all steps (1) - (8) implemented ----
    do
    {
        if (confluence && steps == confluence->maximumSteps) break;
        // (1) Center diamond check (0x59d9a3 - 0x59da03): the center cell
        //     (F2I64(cx), F2I64(cy)) must be a valid diamond cell; the four
        //     asm branches (x+y <= W', |x-y| >= W' twice, x+y > W'+2H') plus
        //     the alive test all jump past the loop.
        if (!CellExists(F2I64(cx), F2I64(cy)) || !alive)
            break;
        if (islandBoundary) {
            if (steps == islandBoundary->maximumSteps) break;
            const int x = F2I64(cx), y = F2I64(cy);
            if (IsWaterTile(GetCellAt(x, y)) && WorkAt(x, y).data[14] != genCode_) {
                const int chord = islandBoundary->minimumChord;
                reachedOuterWater = isOpenSea(x,y) && distanceSquared(inlet,{x,y}) >= chord*chord;
                break;
            }
        }

        // Apply displacement in map cells to the sampled bed. Feeding its
        // derivative back into the random walk changes later roll bounds and
        // can shorten a whole trunk. The drainage axis and its outlet remain
        // fixed; branches, crossings and falls receive the actual wet centre.
        const double sinT=std::sin(angle),cosT=std::cos(angle);
        const double shift=steps>ReachStart && steps<ReachEnd ? riverOffsets[steps-ReachStart] : 0.;
        const double bedX=cx+shift*sinT,bedY=cy+shift*cosT;
        const XY stationCell{F2I64(bedX), F2I64(bedY)};
        if (course) {
            if (course->empty() || course->back() != stationCell)
                course->push_back(stationCell);
        }
        if (confluence) {
            const auto crossing = confluence->bridgeReach;
            if (crossing.first >= 0 && distanceSquared(stationCell, crossing) < 13 * 13) break;
            if (nearConfluence(stationCell) && WorkAt(stationCell.first, stationCell.second).data[14] == genCode_
                && IsWaterTile(GetCellAt(stationCell.first, stationCell.second))) {
                const auto& trunk = confluence->trunk;
                const size_t station = confluence->station;
                const size_t span = 2 * joinRadius;
                size_t nearest = trunk.size();
                int best = 5;
                for (size_t i = station > span ? station - span : 0;
                    i < (std::min)(station + span + 1, trunk.size()); ++i) {
                    const XY joint = trunk[i];
                    const int distance = distanceSquared(stationCell, joint);
                    if (distance >= best || distanceSquared(joint, target) > joinRadius * joinRadius
                        || distanceSquared(inlet, joint) < confluence->minimumChord * confluence->minimumChord) continue;
                    const auto* cell = GetCellAt(joint.first, joint.second);
                    if (!cell || !IsWaterTile(cell) || WorkAt(joint.first, joint.second).data[14] != genCode_) continue;
                    nearest = i;
                    best = distance;
                }
                if (nearest != trunk.size()) {
                    if (course->back() != trunk[nearest]) course->push_back(trunk[nearest]);
                    joinedTrunk = true;
                    break;
                }
            }
        }

        // (2) Carve the two banks on one cross-section. Starting at the
        // left bank, walk along (sin,cos), perpendicular to (cos,-sin).
        // The native diamond and occupancy checks still apply per cell
        // (0x59da10 - 0x59dc93), including at an estuary or confluence.
        int count = F2I64(sectionWidth(steps, curWidth) + 0.5);
        if (islandBoundary && width <= 5 && steps < 8) count += steps < 4 ? 4 : 2;
        // Set the raw bed before shore art, cliff contacts or crossings
        // have selected a footprint; the downstream surveys see this bed.
        // Island outlets survey the precise raw cross-sections for a
        // waterfall. Style the finished wall and the shelf around that
        // mouth after the native wet-to-wet connection has been proven.
        const auto banks=bankProfile.At(count,steps,!islandBoundary);
        count=banks.cells;
        if (wideProfile) {
            minSection = steps == 0 ? count : (std::min)(minSection, count);
            maxSection = steps == 0 ? count : (std::max)(maxSection, count);
        }

        double px = bedX - banks.left * sinT;
        double py = bedY - banks.left * cosT;

        // Per-section collinearity flags (v75 / v74[0], set 0x59da4a /
        // 0x59da53): both start set and are cleared the moment the section
        // walk crosses a cell boundary on their axis; still set after the
        // section means every carved cell shared one F2I64 coordinate -
        // the section collapsed onto a single lattice line (a straight
        // column or row of cells).
        bool xCollinear = true;   // v75:  all section cells share X
        bool yCollinear = true;   // v74:  all section cells share Y

        for (int i = count; i > 0; --i)
        {
            int X = F2I64(px);   // 0x59dab9
            int Y = F2I64(py);   // 0x59dac2

            if (CellExists(X, Y))
            {
                WorkCell& wc   = workCells_[X + size_.workSide * Y];
                MapCell*  cell = cellSlots_[slotStride_ * Y + X];
                int mark = wc.data[14];   // generation mark, byte 56

                bool carve;
                if (mark == 0)
                {
                    // Free cell: carvable only while the tile is still plain
                    // land - sub_486380 (0x486380): IsoTileTypeIndex is 0 or
                    // 0xFFFF. Any other tile leaves mark 0 != genCode_ and
                    // falls into the pollution branch below.
                    int tile = cell->IsoTileTypeIndex;
                    carve = (tile == 0 || tile == 0xFFFF);
                }
                else
                {
                    carve = (mark == activeCode);   // own pass: re-carve
                }
                // The initial island shoreline has not been tiled yet. A
                // river section may overlap the sea at its mouth.
                const bool atSea = islandBoundary && mark == 0 && isOpenSea(X,Y);
                const bool atTrunk = confluence && mark == genCode_ && IsWaterTile(cell) && nearConfluence(stationCell);

                if (carve && (!islandBoundary || islandBoundary->landOwner[X + side*Y] == islandBoundary->island))
                {
                    // 0x59dbad - 0x59dc10: stamp the generation code,
                    // flatten and set the water base tile
                    if (draft && mark == 0)
                        draftWrites.push_back({cell, cell->IsoTileTypeIndex, cell->Height});
                    wc.data[14] = activeCode;
                    cell->Height = 0;
                    cell->IsoTileTypeIndex = WaterFillTile();
                }
                else if (!atSea && !atTrunk)
                {
                    // 0x59dc12: the mark belongs to another (older) water
                    // pass -> pollution; the whole attempt fails, but the
                    // rest of this cross-section is still carved
                    DiagLog("RIVER-POLLUTE step=%d cell=(%d,%d) mark=%d",
                            steps, X, Y, mark);
                    alive = false;
                }
            }

            px += sinT;   // 0x59dc1b / 0x59dc42
            py += cosT;
            if (F2I64(px) != X) xCollinear = false;   // 0x59dc25-37: x step
                                                      // crossed a boundary
            if (F2I64(py) != Y) yCollinear = false;   // 0x59dc4b-5f: y step
                                                      // crossed a boundary
        }
        if (confluence && draftWrites.size() + course->size() / 2 > static_cast<size_t>(confluence->waterBudget))
            break;

        // Post-section collinearity resolve (0x59dc7d - 0x59dca1): the flag
        // on the section's dominant axis is always dropped - |sinT| >=
        // |cosT| clears the x flag (0x59dc9c), else the y flag (0x59dc95).
        // Only a section that collapsed onto one lattice line keeps its
        // minor-axis flag, so at most one of the two can still be set.
        if (std::fabs(sinT) >= std::fabs(cosT))
            xCollinear = false;
        else
            yCollinear = false;

        // (3) River-mouth delta trigger (0x59dca1 - 0x59de18): no RNG. All
        //     six gates must pass - top-level river (tributaries get no
        //     delta), the terminal cross-section collapsed onto one lattice
        //     line, no delta placed yet by this river (at most one), the
        //     flow has drifted less than 1 radian from theta0, the map
        //     rolled "deltas allowed" (random25Flag_ / this[196], the 25%
        //     roll at the end of the land pass), and the walk has outlived
        //     its target length (the river is "looking for the sea").
        // Recorded production courses defer waterfalls until their source
        // and outlet can both be checked on the completed water surface.
        if (!deferWaterfall && MapGenControls::AllowsWaterfalls(globalOptions_.cliffDensity)
            && !narrowRiver && (xCollinear || yCollinear) && deltaCount < 1)
        {
            // Angle-drift gate (0x59dccb - 0x59dcf6): the drift is truncated
            // to an integer first, then compared against pi/4 - an integer
            // is below 0.785... only when it is 0, so the effective gate is
            // |angle - theta0| < 1 radian.
            if (std::abs(F2I64(angle - theta0)) < 0.7853981633974483
                && random25Flag_
                && steps > targetLength)
            {
                // Fan heading (0x59dd1a - 0x59dd59): quantize the flow
                // direction onto the cardinal axis of the surviving flag -
                //   vertical section (all X equal):   2 = +x (cos > 0),
                //                                     6 = -x (cos <= 0)
                //   horizontal section (all Y equal): 0 = -y (sin > 0),
                //                                     4 = +y (sin <= 0)
                int direction = xCollinear
                    ? (cosT <= 0.0 ? 6 : 2)
                    : (sinT <= 0.0 ? 4 : 0);

                // Delta end points (0x59dd5e - 0x59ddbe): the first and the
                // last cell of the terminal cross-section. The originals are
                // stored as int16 pairs, so pack with a 16-bit mask (an
                // off-map end cell keeps its sign through the high bit).
                bool deltaOk = false;   // v74[0], reused as the output flag
                                       // (pre-cleared 0x59dd66)
                int endX   = F2I64(px - sinT);   // 0x59dd7b: last section cell
                int endY   = F2I64(py - cosT);   // 0x59dd96
                int startX = F2I64(cx - (double)(count - 1) * sinT * 0.5);
                int startY = F2I64(cy - (double)(count - 1) * cosT * 0.5);

                GenerateDelta(genCode_,
                              (startX & 0xFFFF) | ((startY & 0xFFFF) << 16),
                              (endX   & 0xFFFF) | ((endY   & 0xFFFF) << 16),
                              direction, &deltaOk, &cx, &cy);

                if (deltaOk)   // 0x59de00 - 0x59de14
                {
                    ++deltaCount;   // v83
                    ++genCode_;     // fresh code for the continued channel
                }
            }
        }

        // (4) Center advance (0x59de18 - 0x59de3d): one cell-step along the
        //     flow - cx += cos, cy -= sin - reusing the cos/sin already
        //     computed for this step's cross-section (asm loads the same
        //     var_B0 / var_F0 slots, no recompute). All six delta-gate
        //     failure jumps land exactly here, and when a delta fired this
        //     step the advance adds on top of the 12-cell mouth jump
        //     GenerateDelta applied through the cx/cy pointers.
        cx += cosT;
        cy -= sinT;

        // Keep the trunk's jitter in step with the original river walk.
        rng_.Unit();

        // (6) Angle jitter (0x59dfab - 0x59e084): once more than 5 cells
        //     have been advanced, every step adds a gaussian delta to the
        //     flow angle. The sampling window is RELATIVE to the current
        //     angle - [angleLo - angle, angleHi - angle] - and the draw
        //     uses sigma = pi/10 centered at 0 while that window fits
        //     inside [-pi/10, pi/10]. The recenter branch (sigma =
        //     half-width, center = window midpoint) is structurally
        //     unreachable: angle starts at theta0, dead center of
        //     [angleLo, angleHi], and the rejection below never lets it
        //     leave, so relHi >= 0 >= relLo always fails the recenter
        //     condition. Kept verbatim anyway, same policy as the
        //     tributary fallback. The pull-back into theta0 +/- pi/2 is
        //     purely the rejection clipping at the window edges.
        if (steps > 5)
        {
            double relHi = angleHi - angle;    // number_7, 0x59dfeb
            double relLo = angleLo - angle;    // number_8, 0x59dffd
            double sigma = 0.3141592653589793; // v106: pi/10 (|dbl_7EDA00|)
            double center = 0.0;               // v108

            if (relHi < -0.3141592653589793 || relLo > 0.3141592653589793)
            {
                sigma = (relHi - relLo) * 0.5;   // 0x59e031
                center = sigma + relLo;          // 0x59e03c
            }

            double jitter;
            do
            {
                do
                {
                    jitter = rng_.Gaussian() * sigma + center;
                } while (jitter < relLo);
            } while (jitter > relHi);
            if (gain==1. || MapGenLandformOutline::WaveSite(CoordHash(steps,0,widthSeed),gain))
                angle += gain * jitter;   // 0x59e084
        }

        // Fit a sustained reach between native shore headings. A wide reach
        // can turn if both sides of its projected course have room for land.
        if ((broadMainReach || variableNarrowReach) && steps == ReachStart) {
            const double cardinal = std::round(angle / QuarterTurn) * QuarterTurn;
            reachAngle = (std::max)(angleLo, (std::min)(angleHi, cardinal));
            // Align a real inland valley for its ramps and crossings. A
            // one- or two-cell budget remainder and an island outlet can
            // keep the natural heading without reserving a long straight.
            guidedNarrowReach = variableNarrowReach && width >= 3 && !islandBoundary && globalOptions_.cliffDensity > 0
                && reachAngle == cardinal && roomForBentReach(0);
            if (guidedNarrowReach)
                DiagLog("RIVER narrow valley reach start=(%d,%d) heading=%.3f", F2I64(cx), F2I64(cy), cardinal);
            // The division planner measures the resulting landmasses. A
            // through-river may turn too if the projected corridor fits.
            const auto bendRank = CoordHash(F2I64(cx), F2I64(cy), config_.mapRngSeed);
            if (broadMainReach && reachAngle == cardinal && width <= 14 && (waterAmount_ < 50 || (bendRank >> 1) % 3 == 0)) {
                const double preferred = bendRank & 1 ? QuarterTurn : -QuarterTurn;
                if (roomForBentReach(preferred)) reachTurn = preferred;
                else if (roomForBentReach(-preferred)) reachTurn = -preferred;
                if (reachTurn) DiagLog("RIVER planned bend start=(%d,%d) from=%.3f to=%.3f width=%d",
                    F2I64(cx), F2I64(cy), reachAngle, reachAngle + reachTurn, width);
            }
            if (gain > 0. && (broadMainReach || (guidedNarrowReach && detailWeight > 0.0)) && !reachTurn) {
                const double preferred = gain * (bendRank & 1 ? 1.0 : -1.0) * (0.31 + (bendRank >> 8) % 13 / 100.0)
                    * (broadMainReach ? 1.0 : detailWeight);
                if (roomForBentReach(0, preferred)) reachDrift = preferred;
                else if (roomForBentReach(0, -preferred)) reachDrift = -preferred;
            }
            if(gain > 0. && (broadMainReach || guidedNarrowReach)) planRiverOffsets();
        }
        if ((broadMainReach || guidedNarrowReach) && steps >= ReachStart && steps < ReachEnd)
            angle += (reachHeading(steps,reachTurn,reachDrift) - angle) * (steps < 16 ? 0.65 : 0.99);

        // (7) Width jitter (0x59e08f - 0x59e15c): the same gaussian-window
        //     scheme with sigma = 0.5 around the CURRENT width, clamped by
        //     rejection into the FIXED init-time bounds [w0 - w0/2,
        //     w0 + w0/2] (integer-division half). Gate: widthHalf > 0
        //     (v86, asm 0x59e08b cmp/jle), i.e. only rivers whose initial
        //     width is >= 2 jitter. The recenter branch is unreachable for
        //     the same reason as step 6.
        if (!plannedWidth && widthHalf > 0)
        {
            double relHi = widthHi - curWidth;   // number_7, 0x59e0c9
            double relLo = widthLo - curWidth;   // number_8, 0x59e0db
            double sigma = 0.5;                  // number_13
            double center = 0.0;                 // v77

            if (relHi < -0.5 || relLo > 0.5)
            {
                sigma = (relHi - relLo) * 0.5;   // 0x59e10f
                center = sigma + relLo;          // 0x59e11a
            }

            double jitter;
            do
            {
                do
                {
                    jitter = rng_.Gaussian() * sigma + center;
                } while (jitter < relLo);
            } while (jitter > relHi);
            if (gain==1. || MapGenLandformOutline::WaveSite(CoordHash(steps,1,widthSeed),gain))
                curWidth += gain * jitter;   // 0x59e15c: feeds the next section's count
        }
        if (reachTurn && steps >= ReachStart && steps < ReachEnd)
            curWidth = (std::max)(width - 1.0, (std::min)(width + 1.0, curWidth));

        // (8) Natural termination roll (0x59e16d - 0x59e18d): 0.5% chance per
        //     step. Ships with the loop skeleton because it is the do-while's
        //     own condition update - without it (and before the step 4
        //     advance exists) the loop could never terminate and the UI
        //     would hang on Generate.
        termRand = rng_.Unit();
        ++steps;
    } while (budgetedCourse || termRand >= 0.005 || ((broadMainReach || guidedNarrowReach) && steps <= ReachEnd)
        || (narrowMainReach && steps < minimumLength));

    // [TEMP DIAG] main loop exited: advanced cells, live flag, last 0.5% roll.
    DiagLog("RIVER-END steps=%d alive=%d term=%.4f",
            steps, static_cast<int>(alive), termRand);
    if (wideProfile)
        DiagLog("RIVER-WIDTH g=%d base=%d min=%d max=%d steps=%d", genCode_, width, minSection, maxSection, steps);

    // ---- 5.5 Exit gates + terminal lake (0x59e1a2 - 0x59e235) ----
    // The loop left either by natural termination (termRand < 0.005, the
    // do-while condition) or by break - the center walked off the diamond
    // or pollution killed the pass. The step-count gate applies to both:
    // fewer than 40 advanced cells is an automatic failure no matter why
    // the loop ended.
    if (steps < minimumLength)
        alive = false;   // 0x59e1ad

    if (draft) {
        alive = alive && (confluence ? joinedTrunk : reachedOuterWater);
        if (alive && islandBoundary) {
            const XY mouth{F2I64(cx), F2I64(cy)};
            const auto nearMouth = [&](XY at, XY end) {
                return (std::max)(std::abs(at.first - end.first),std::abs(at.second - end.second)) <= width + 5;
            };
            bool openInlet = false, openOutlet = false;
            for (const auto& write : draftWrites) {
                const int x = write.cell->MapCoords & 0xffff;
                const int y = static_cast<uint32_t>(write.cell->MapCoords) >> 16;
                const bool touchesSea = isOpenSea(x-1,y) || isOpenSea(x+1,y) || isOpenSea(x,y-1) || isOpenSea(x,y+1);
                const bool nearSea = touchesSea || isOpenSea(x-2,y) || isOpenSea(x+2,y)
                    || isOpenSea(x,y-2) || isOpenSea(x,y+2);
                if (!nearSea) continue;
                const bool atInlet = nearMouth({x,y},inlet), atOutlet = nearMouth({x,y},mouth);
                // The shared river walk may turn toward any coast. Leave a
                // continuous collar between the channel and adjoining sea.
                if ((!atInlet && !atOutlet) || (islandBoundary->inlandSource && !atOutlet)) {
                    alive = false;
                    break;
                }
                openInlet |= atInlet && touchesSea;
                openOutlet |= atOutlet && touchesSea;
            }
            alive &= (islandBoundary->inlandSource || openInlet) && openOutlet;
        }
        if (islandBoundary) DiagLog("ISLAND-RIVER-DRAFT steps=%d sea-exit=%d bed=%zu accepted=%d",
            steps,static_cast<int>(reachedOuterWater),draftWrites.size(),static_cast<int>(alive));
        if (alive && outlet) *outlet = {{F2I64(cx), F2I64(cy)}, false};
        if (alive && islandBoundary && course && course->size() >= 55) {
            // Survey the long bank in the raw bed. Keep both sea mouths
            // and shape the dry/wet mask before native shoreline fitting.
            const auto wet = [&](XY at) {
                const auto* cell = GetCellAt(at.first, at.second);
                return cell && IsWaterTile(cell) && WorkAt(at.first, at.second).data[14] == activeCode;
            };
            const auto dry = [&](XY at) {
                const auto* cell = GetCellAt(at.first, at.second);
                return cell && IsPlaceholderTile(cell) && !WorkAt(at.first, at.second).data[14]
                    && islandBoundary->landOwner[at.first + side * at.second] == islandBoundary->island;
            };
            const auto pools = MapGenLandformOutline::PlanRiverBankPools({course},
                {inlet,{F2I64(cx),F2I64(cy)}},width,10,22,widthSeed,wet,dry,CoordHash,2,true,gain);
            const int water = WaterFillTile();
            for (const auto at : pools) {
                auto* cell = GetCellAt(at.first, at.second);
                WorkAt(at.first, at.second).data[14] = activeCode;
                cell->IsoTileTypeIndex = water;
                cell->Height = 0;
            }
            if (!pools.empty()) DiagLog("ISLAND-RIVER-BANK-PLAN generation=%d cells=%zu",genCode_,pools.size());
        }
        for (const auto& write : draftWrites) {
            const int x = write.cell->MapCoords & 0xffff;
            const int y = static_cast<uint32_t>(write.cell->MapCoords) >> 16;
            if (confluence || !alive) WorkAt(x, y).data[14] = alive ? genCode_ : 0;
            if (!alive) {
                write.cell->IsoTileTypeIndex = write.tile;
                write.cell->Height = write.frame;
            }
        }
        if (alive) usedWaterCells_ += confluence ? static_cast<int>(draftWrites.size()) : steps;
        return alive;
    }

    // Terminal lake (0x59e1bf - 0x59e235): natural termination only - a
    // broken-out river keeps its last roll, which was >= 0.005 by
    // construction, so this test distinguishes the two exits. The final
    // center cell must still pass the same four diamond bounds as the
    // loop-top check (asm re-reads the W' / W'+2H' globals - the
    // identical predicate), and the river must still be alive. The lake
    // itself is GenerateLake (sub_59C920), the very routine the top-level
    // lake stage uses, seeded here with the river-mouth cell; a lake
    // failure clears the river's success flag.
    // A budgeted trunk is routed through the map. Independent basins are
    // considered after all useful river corridors have been tried.
    if (!plannedWidth && !narrowRiver && termRand < 0.005)
    {
        int endX = F2I64(cx);   // 0x59e1d4
        int endY = F2I64(cy);   // 0x59e1dc
        if (CellExists(endX, endY) && alive)
        {
            int lakeStart = (endX & 0xFFFF) | ((endY & 0xFFFF) << 16);
            std::vector<MapGenConnections::XY> basin;
            if (!GenerateLake(lakeStart, 0, outlet ? &basin : nullptr))
                alive = false;               // 0x59e235
            else if (outlet)
                *outlet = {{endX, endY}, true, std::move(basin)};
        }
    }
    if (outlet && course && !course->empty() && !CellExists(F2I64(cx), F2I64(cy)))
        *outlet = {course->back(), false};

    // ---- 5.6 Top-level post-processing (0x59e241 - 0x59e307) ----
    // Three-stage pipeline for the completed inland river network.
    if (alive)
    {
        const bool inlandLinks = NeedsInlandConnections();
        std::vector<XY> crossings;
        if (bridgeReach && course && budgetedCourse
            && (inlandLinks || (globalOptions_.cliffDensity >= 75 && ElevatedBridgeBankRows() > 0))) {
            *bridgeReach = ReserveRiverBridgeReach(*course);
            if (bridgeReach->first >= 0) crossings.push_back(*bridgeReach);
        }
        if (plannedTributaries)
            CarveRiverTributaries(*course, width, branchBudget, tributaryLimit,
                bridgeReach ? *bridgeReach : XY{-1, -1}, *branches);
        if (inlandLinks && branches)
            for (const auto& branch : *branches) {
                const auto crossing = ReserveRiverBridgeReach(branch);
                if (crossing.first >= 0) crossings.push_back(crossing);
            }
        // Keep the transverse bridge's surveyed banks. A wide, long
        // course still has room beyond those approaches for uneven pools.
        const bool pavedCrossing = NeedsHighwayCliffCrossing();
        const bool longBanks = !reachTurn && plannedWidth >= 8 && course && course->size() >= 200
            && waterAmount_ >= 45 && waterAmount_ < 65 && size_.VisibleCellCount() >= 40000;
        const bool protectedCrossing = longBanks && !crossings.empty();
        if (plannedWidth >= 6 && course && branches && detailWeight >= .5 && (!pavedCrossing || protectedCrossing)) {
            const int water = WaterFillTile();
            const auto wet = [&](XY at) {
                const auto* cell = GetCellAt(at.first,at.second);
                return cell && cell->IsoTileTypeIndex == water && WorkAt(at.first,at.second).data[14] == genCode_;
            };
            const auto dry = [&](XY at) {
                const auto* cell = GetCellAt(at.first,at.second);
                return cell && IsPlaceholderTile(cell) && !WorkAt(at.first,at.second).data[14]
                    && IsWithinUsableArea({static_cast<int16_t>(at.first),static_cast<int16_t>(at.second)},true);
            };
            std::vector<const std::vector<XY>*> courses{course};
            for (const auto& branch : *branches) courses.push_back(&branch);
            const bool longWideRiver = inlandLinks && waterAmount_ >= 60 && waterAmount_ < 70
                && size_.VisibleCellCount() >= 40000 && course->size() >= 180;
            // On smaller water budgets the main course can still be long.
            // Follow its stepped banks when there is dry room for a pool.
            const bool steppedBank = inlandLinks && !pavedCrossing && !reachTurn && waterAmount_ < 40
                && size_.VisibleCellCount() >= 40000 && course->size() >= 160;
            const int landing = pavedCrossing ? 9 : inlandLinks ? 3 : 5;
            const int reach = longWideRiver ? 22 : longBanks ? 14 : 16;
            const int drift = longWideRiver || steppedBank ? 2 : longBanks ? 3 : 0;
            const auto pools = MapGenLandformOutline::PlanRiverBankPools(courses,crossings,width,
                landing,reach,widthSeed,wet,dry,CoordHash,drift,false,gain);
            for (const auto at : pools) {
                auto* cell = GetCellAt(at.first,at.second);
                WorkAt(at.first,at.second).data[14] = genCode_;
                cell->IsoTileTypeIndex = water;
                cell->Height = 0;
            }
            if (!pools.empty()) DiagLog("RIVER-BANK-POOLS generation=%d wet-cells=%zu",genCode_,pools.size());
        }
        // Stage 1 - four full-map smoothing passes (0x59e267): repairs the
        // water cells stamped with the current generation code; failure
        // kills the river.
        alive = BuildWaterShore(genCode_, 0, plannedWidth > 0);

        if (alive)
        {
            // Stage 2 - ring expansion, lakeshore mode (0x59e299): full
            // map - center (0, 0), range (512, 512), no lift. May bump
            // genCode_ (a fresh code for the ring cells). The return
            // value overwrites the success flag (asm 0x59e2a9).
            alive = ExpandWaterBody(genCode_, 1, 0, 0, 512, 512, 0, 0);

            // Stage 3 - shore tile correction (0x59e2ad - 0x59e307):
            // vanilla walks the map's full cell iterator (sub_578350 /
            // MapClass::CellIteratorNext); here the work square, a
            // superset of every cell the pass could have marked. The
            // comparison uses genCode_ RE-READ after the expansion (asm
            // 0x59e29e) - the ring cells carry the bumped code. A marked
            // cell whose tile is still a placeholder - 0 = plain land,
            // 0xFFFF = covered by a multi-cell tile - becomes the
            // green ground tile (game global dword_AA0E18).
            // Runs regardless of the expansion's own result (asm gates
            // this block on the SMOOTHING result only).
            for (int Y = 0; Y < size_.workSide; ++Y)
            {
                for (int X = 0; X < size_.workSide; ++X)
                {
                    if (workCells_[X + size_.workSide * Y].data[14] != genCode_)
                        continue;
                    MapCell* cell = cellSlots_[slotStride_ * Y + X];
                    if (cell == nullptr)
                        continue;   // non-diamond cell - never marked
                    int tile = cell->IsoTileTypeIndex;
                    if (tile == 0 || tile == 0xFFFF)
                        cell->IsoTileTypeIndex = greenTileIndex_;  // 0x59e301 (dword_AA0E18)
                }
            }
        }
    }

    // ---- 5.7 canyon branch / 5.8 finish expansion / 5.9 rollback ----
    // (0x59e31c - 0x59e52d, the tail of sub_59D510). The vanilla goto graph is
    // reproduced below with the label names quoted, so each branch can be
    // audited against the original.
    //
    // Local-variable wiring, verified in the decompilation:
    //   v74[0]      canyon flag (the slot also carries the river-mouth Y)
    //   v83         deltaCount
    //   v73         alive
    //   this[195]   baseLevel_
    //   this[193]   usedWaterCells_
    //   n0x7D_1     steps
    bool canyonLifted = false;                  // v74[0] = 0 (0x59e31c)

    // 0x59e33c: a canyon is only cut by a top-level, still-living river whose
    // base ground level is still the pristine 4, and only when no delta was
    // placed. The lift raises baseLevel_ to 8, so this fires at most once per
    // map (cross-referenced with the "first river wins" rule).
    const bool canyonGate = (deltaCount != 0 || !alive || baseLevel_ != 4);

    if (!canyonGate)
    {
        // 0x59e358: one main-RNG draw normalised to [0,1) - the asm is
        // Random() * 1/(2^32-1), i.e. R250Random::Unit().
        const double roll = rng_.Unit();
        if (roll < 0.7 && config_.landType != RmLandType::Inland
            && config_.landType != RmLandType::Mountainous)
        {
            // 0x59e384 - 0x59e3fd. Vanilla builds the search rect inline
            // ({0, 0, 512, 512}, 0x59e3a6 - 0x59e3bb) and passes the river's
            // start cell as the angle anchor (`v88`, written once at
            // 0x59d772 / 0x59d7f3 and never touched again). Both outputs of
            // the search are discarded here.
            const int rect[4] = { 0, 0, 512, 512 };
            const CellStruct anchor{ static_cast<int16_t>(start & 0xFFFF),
                                     static_cast<int16_t>((uint32_t)start >> 16) };
            if (!FindCandidateCenter(genCode_, 0.01, rect, anchor, 1))
                return RollbackRiver(genCode_, deltaCount);  // LABEL_151
            alive = ExpandWaterBody(genCode_, 6, 0, 0, 512, 512, 0, 0);
            if (!alive)
                return RollbackRiver(genCode_, deltaCount);

            // 0x59e40e - 0x59e468: raise every cell that does NOT belong to
            // this river by 4 levels - the carved channel becomes a canyon.
            for (int Y = 0; Y < size_.workSide; ++Y)
            {
                for (int X = 0; X < size_.workSide; ++X)
                {
                    MapCell* cell = cellSlots_[slotStride_ * Y + X];
                    if (cell == nullptr)
                        continue;
                    if (workCells_[X + size_.workSide * Y].data[14] != genCode_)
                        cell->Level += 4;
                }
            }
            canyonLifted = true;                            // 0x59e46b
        }
    }

    if (!alive)
        return RollbackRiver(genCode_, deltaCount);
    if (!canyonLifted && !ExpandWaterBody(genCode_, 2, 0, 0, 512, 512, deltaCount > 0, deltaCount > 0 ? baseLevel_ : 0))
        return RollbackRiver(genCode_, deltaCount);
    if (branches && !RiverTributariesIntact(*branches)) {
        DiagLog("RIVER-TRIBUTARY shore split g=%d count=%zu", genCode_, branches->size());
        return RollbackRiver(genCode_, deltaCount);
    }
    if (canyonLifted)
        baseLevel_ += 4;                                    // 0x59e512
    usedWaterCells_ += steps;                               // 0x59e525
    return true;                                            // 0x59e52d
}

// ---------------------------------------------------------------------------
// RollbackRiver - sub_59D510 LABEL_151 (0x59e538 - 0x59e629)
//
// Puts a failed river back to plain land. Two passes over the map's cell
// iterator, each touching only the cells that carry the code being undone:
//
//   pass 1 (0x59e543): code == genCode
//   pass 2 (0x59e5be): code == genCode - 1, and only when the river placed a
//                      delta (v83 > 0) - that code holds the earlier half of
//                      the channel plus the delta fan
//
// Each hit resets, in the original order (0x59e581 / 0x59e5fc):
//   work data[14]          = 0            generation code
//   work byte 75 (v69[75]) = 0            rollback helper marker
//   cell IsoTileTypeIndex  = 0
//   cell Height            = 0
//   cell Level             = baseLevel_
//
// The generation code itself is NOT decremented: vanilla leaves it bumped, so
// a failed attempt makes the next try skip a code (doc §5.9). Returns false so
// call sites read `return RollbackRiver(...)`.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::RollbackRiver(int genCode, int deltaCount)
{
    for (int pass = 0; pass < 2; ++pass)
    {
        if (pass == 1 && deltaCount <= 0)
            break;
        const int code = (pass == 0) ? genCode : genCode - 1;

        for (int Y = 0; Y < size_.workSide; ++Y)
        {
            for (int X = 0; X < size_.workSide; ++X)
            {
                // Vanilla walks the diamond iterator, so non-diamond cells are
                // never visited (and never carry a code in the first place).
                MapCell* cell = cellSlots_[slotStride_ * Y + X];
                if (cell == nullptr)
                    continue;
                WorkCell& work = workCells_[X + size_.workSide * Y];
                if (work.data[14] != code)
                    continue;
                work.data[14] = 0;
                work.Byte(75) = 0;
                cell->IsoTileTypeIndex = 0;
                cell->Height           = 0;
                cell->Level            = baseLevel_;
            }
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// FindCandidateCenter - sub_5A08D0 (0x5A08D0) - candidate search / front grow.
//
// Called with (ecx = this, edx = genCode, genCode, density, rect, anchor,
// flag). It does more than search: it grows a front of accepted cells and
// stamps them into the work array.
//
//   1. Buffers (0x5a08de): candidate records of 8 bytes {coords, float
//      priority}, capacity max(2*H*W, 100) (never bounds-checked - a cell can
//      enter the heap once), plus a 1-based min-heap of record pointers.
//   2. Base direction from the rect (0x5a0995): X==0 && rangeX!=512 -> pi,
//      Y!=0 -> 3pi/2, Y==0 && rangeY!=512 -> pi/2. A full-map rect lefts it
//      at 0.
//   3. Every diamond cell's work byte 15 is cleared (0x5a0a19).
//   4. Seed sweep over ring 0 (sub_5A0700), keeping the cells inside the rect,
//      scoring each by |angle(cell - anchor) - direction| * 1.5 plus one RNG
//      draw * 2.0 and pushing it (0x5a0a83 - 0x5a0c2e).
//   5. Step budget (0x5a0c40): steps = F2I64(0.5 * max(ln(X),1) / density)
//      with X read from the 4-byte slot whose top byte is the success flag
//      (0x5a0990 writes 1 there) - so X = 0x01xxxxxx, a deliberately huge
//      stand-in that makes the budget density-only. Then one rejection-sampled
//      RNG draw in [0, steps/2] is added (0x5a0c99).
//   6. Growth loop (0x5a0d06): pop the best candidate, mark it as part of the
//      body when it is still free (work byte 75 = 1, data[14] = genCode),
//      scan its FOUR orthogonal neighbours (direction indices 0,2,4,6), and
//      for each free in-rect placeholder neighbour: draw one RNG value, push
//      it with the same angle score, and set work byte 15 = genCode. Any
//      neighbour carrying a different generation clears the success flag.
//      After each pass the reference angle grows by one gaussian * pi/4.
//   7. flag != 0: drain the remaining heap, stamping data[14] = genCode on
//      cells still at 0 and clearing the success flag on foreign codes.
//
// Returns the success flag. RNG draws: one per pushed candidate (seed and
// growth), one per growth step (the gaussian), plus the rejection-sample loop.
// ---------------------------------------------------------------------------

// Direction offsets used by the growth scan - the same Neighbours order as
// GetNeighbourCell / CellClass::GetNeighbourCell (0x89F688).
static const int16_t kCandidateDirX[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
static const int16_t kCandidateDirY[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };

bool RandomMapGenerator::FindCandidateCenter(int genCode, double density,
                                             const int* rect,
                                             const CellStruct& anchor, int flag)
{
    // ---- 1. Work buffers (0x5a08de - 0x5a0987) ----------------------------
    // A record is 8 bytes: the packed CellStruct coordinates followed by the
    // float priority at +4. The vanilla capacity is max(2 * H * W, 100) and
    // the buffer is never bounds-checked - it holds because a cell can enter
    // the heap at most once (the work byte-15 marker below).
    struct Candidate
    {
        CellStruct coords;     // +0
        float      priority;   // +4
    };

    int capacity = 2 * size_.width * size_.height;    // 0x5a08f4
    if (capacity <= 100)
        capacity = 100;                               // 0x5a08f8

    std::vector<Candidate> records;
    records.reserve(capacity);          // heap slots point into this

    // Min-heap over candidate pointers. Vanilla's struct is
    // { count, capacity, slots, maxSeen, minSeen } with 1-based slots; only
    // count / slots are ever read back (the max/min fields are dead stores),
    // and a push is silently dropped once count + 1 >= capacity.
    struct MinHeap
    {
        std::vector<Candidate*> slots;   // slots[0] unused
        size_t count = 0;

        void SiftDown(size_t a2)                     // sub_5AD870 (0x5AD870)
        {
            size_t v2 = a2, v3 = 2 * a2;
            const size_t v4 = 2 * a2 + 1;
            if (!(2 * a2 <= count) ||
                slots[a2]->priority <= slots[2 * a2]->priority)
                v3 = a2;
            if (v4 <= count && slots[v3]->priority > slots[v4]->priority)
                v3 = 2 * a2 + 1;
            if (v3 == a2)
                return;
            do
            {
                const size_t v6 = 2 * v3 + 1;
                Candidate* v7 = slots[v2];
                slots[v2] = slots[v3];
                v2 = v3;
                slots[v3] = v7;
                if (2 * v3 <= count && slots[v3]->priority > slots[2 * v3]->priority)
                    v3 *= 2;
                if (v6 <= count && slots[v3]->priority > slots[v6]->priority)
                    v3 = v6;
            }
            while (v3 != v2);
        }

        void Push(Candidate* c)                      // 0x5a0ba7 - 0x5a0c14
        {
            size_t v32 = count + 1;
            size_t v33 = v32 >> 1;
            if (v32 < slots.size())
            {
                while (v32 > 1 && slots[v33]->priority > c->priority)
                {
                    slots[v32] = slots[v33];
                    v32 = v33;
                    v33 >>= 1;
                }
                slots[v32] = c;
                count = v32;                          // ++*v11
            }
        }

        Candidate* Pop()                             // 0x5a0cdc - 0x5a0cf7
        {
            if (count == 0)
                return nullptr;
            Candidate* root = slots[1];
            slots[1] = slots[count];
            slots[count] = nullptr;
            --count;
            SiftDown(1);
            return root;
        }
    } heap;
    heap.slots.assign(capacity + 1, nullptr);

    // ---- 2. Base direction from the rect (0x5a0995 - 0x5a09f3) ------------
    double referenceAngle = 0.0;                     // v10
    if (rect[0] == 0 && rect[2] != 512)
        referenceAngle = 3.141592653589793;
    if (rect[1] != 0)
        referenceAngle = 4.71238898038469;
    else if (rect[3] != 512)
        referenceAngle = 1.5707963267948966;

    const bool success = true;                       // pFoundationData_3 = 1

    // ---- 3. Clear the visited marker (0x5a0a19) --------------------------
    for (int Y = 0; Y < size_.workSide; ++Y)
    {
        for (int X = 0; X < size_.workSide; ++X)
        {
            if (cellSlots_[slotStride_ * Y + X] == nullptr)
                continue;                            // iterator walks cells
            workCells_[X + size_.workSide * Y].Byte(15) = 0;
        }
    }

    // ---- 4. Seed sweep over the body's ring 0 (0x5a0a58 - 0x5a0c2e) ------
    const std::vector<CellStruct> ring = BuildWaterRing(genCode);
    size_t recordCount = 0;                          // v86 / n8_7 counter

    for (size_t k = 0; k < ring.size(); ++k)
    {
        const CellStruct c = ring[k];
        const int x = c.X;
        const int y = c.Y;

        if (x < rect[0] || x >= rect[0] + rect[2])
            continue;                                // 0x5a0a94 - 0x5a0aa3
        if (y < rect[1] || y >= rect[1] + rect[3])
            continue;                                // 0x5a0aaf - 0x5a0abe

        // Angle from the anchor, measured against the base direction.
        const int dx = x - anchor.X;                  // n8_2
        const int dy = y - anchor.Y;                  // v26
        double angle;
        if (dx != 0)
        {
            angle = TableAtan(-((double)dy / (double)dx));   // sub_4CADE0 (table)
            if (dx < 0)
                angle += 3.141592653589793;           // 0x5a0b06
        }
        else
        {
            angle = 1.570796326794897;                // 0x5a0be9
        }

        double delta = std::fabs(angle - referenceAngle);
        while (delta >= 6.283185307179586)            // 0x5a0b23
            delta -= 6.283185307179586;
        if (delta > 3.141592653589793)                // 0x5a0b42
            delta = 6.283185307179586 - delta;

        if (records.size() >= (size_t)capacity)
            break;                                    // vanilla would overrun
        records.push_back(Candidate{ c, 0.0f });
        Candidate* record = &records.back();
        record->priority = (float)(delta * 1.5 +
            (double)rng_.Next() * kUnitScale * 2.0);     // 0x5a0b9f
        ++recordCount;                                // 0x5a0b91
        heap.Push(record);                            // 0x5a0ba7
    }

    // ---- 5. Step budget (0x5a0c40 - 0x5a0cc8) ----------------------------
    // The log argument is the 4-byte slot that also holds the success flag in
    // its top byte (0x5a0990 writes 1 there), so the value is 0x01xxxxxx -
    // deliberately huge, making the budget a function of the density alone.
    double logArg = (double)0x01000000;               // ln = 16.6355323...
    double v37 = std::log(logArg);
    if (v37 < 1.0)
        v37 = 1.0;
    int steps = F2I64(1.0 / (1.0 / v37 * density) * 0.5);   // n8_7
    const int halfSteps = steps / 2;                        // cdq/sub/sar

    int offset;                                       // v38
    do
    {
        offset = F2I64((double)(uint32_t)rng_.Next() *
                       (double)(halfSteps + 1) * (1.0 / 4294967295.0));
    }
    while (offset > halfSteps);                       // 0x5a0cc0
    steps += offset;

    Candidate* current = heap.Pop();                  // 0x5a0cdc - 0x5a0cf7

    // ---- 6. Growth loop (0x5a0d06 - 0x5a1045) ----------------------------
    // Each pass takes the best candidate, marks it if it is still free, scans
    // its four ORTHOGONAL neighbours (direction index steps 0,2,4,6 - the
    // scan only uses 4*(v44 & 7) with v44 = n8 + 2), pushes the accepted ones
    // and jitters the reference angle by one gaussian * pi/4.
    bool ok = success;                                // pFoundationData_3
    for (int taken = 0; taken < steps && ok && current != nullptr; ++taken)
    {
        const int cx = current->coords.X;
        const int cy = current->coords.Y;

        WorkCell& own = workCells_[cx + size_.workSide * cy];
        if (own.data[14] == 0)                        // 0x5a0d4a
        {
            MapCell* ownCell = cellSlots_[slotStride_ * cy + cx];
            if (IsPlaceholderTile(ownCell))
            {
                own.Byte(75) = 1;                     // 0x5a0d6a
                own.data[14] = genCode;               // 0x5a0d6e
            }
        }

        for (int dirStep = 0; dirStep < 8; dirStep += 2)
        {
            const int dir = dirStep & 7;
            const int16_t nx = static_cast<int16_t>(cx + kCandidateDirX[dir]);
            const int16_t ny = static_cast<int16_t>(cy + kCandidateDirY[dir]);

            if (!CellExists(nx, ny))                  // 0x5a0de6
                continue;

            WorkCell& nw = workCells_[nx + size_.workSide * ny];
            const int  nCode = nw.data[14];
            const bool inRect = (nx >= rect[0] && nx < rect[0] + rect[2] &&
                                 ny >= rect[1] && ny < rect[1] + rect[3]);
            MapCell*   nCell = cellSlots_[slotStride_ * ny + nx];

            if (nCode == 0 && nw.Byte(15) != genCode && inRect)
            {
                if (IsPlaceholderTile(nCell))         // 0x5a0e69
                {
                    const int dx = nx - anchor.X;
                    const int dy = ny - anchor.Y;
                    double angle;
                    if (dx != 0)
                    {
                        angle = TableAtan(-((double)dy / (double)dx));   // sub_4CADE0 (table)
                        if (dx < 0)
                            angle += 3.141592653589793;   // 0x5a0ec2
                    }
                    else
                    {
                        angle = 1.570796326794897;        // 0x5a0fe5
                    }

                    double delta = std::fabs(angle - referenceAngle);
                    while (delta >= 6.283185307179586)    // 0x5a0edf
                        delta -= 6.283185307179586;
                    if (delta > 3.141592653589793)        // 0x5a0f01
                        delta = 6.283185307179586 - delta;

                    if (records.size() < (size_t)capacity)
                    {
                        records.push_back(Candidate{ CellStruct{ nx, ny }, 0.0f });
                        Candidate* record = &records.back();
                        record->priority = (float)(delta * 1.5 +
                            (double)rng_.Next() * kUnitScale * 2.0);
                        nw.Byte(15) = static_cast<unsigned char>(genCode);  // 0x5a0f6a
                        ++recordCount;
                        heap.Push(record);            // 0x5a0f81
                    }
                    continue;                          // LABEL_108
                }
            }

            if (nCode != genCode)                      // 0x5a1023
                ok = false;                            // foreign water
        }

        // One gaussian * pi/4 per step keeps the fan from locking up.
        referenceAngle += rng_.Gaussian() * 0.7853981633974483;   // 0x5a104c
        current = heap.Pop();                          // 0x5a10xx
    }

    // ---- 7. Leftover-heap sweep (0x5a10aa - 0x5a115b) --------------------
    if (flag != 0)
    {
        for (Candidate* leaf = heap.Pop(); leaf != nullptr && ok; leaf = heap.Pop())
        {
            WorkCell& w = workCells_[leaf->coords.X +
                                     size_.workSide * leaf->coords.Y];
            if (w.data[14] == 0)
                w.data[14] = genCode;                  // 0x5a111d
            else if (w.data[14] != genCode)
                ok = false;                            // 0x5a1128
        }
    }

    return ok;                                         // 0x5a117d
}

// ---------------------------------------------------------------------------
// GenerateDelta - sub_59E740 river-mouth delta fan - IMPLEMENTED.
//
// Called from the river main loop's delta trigger (0x59ddf5) after all six
// gates pass. Carves a fan of water downstream of the river end; on success
// it also advances the river mouth center 12 cells along the fan heading
// (success exit 0x5a0008 - 0x5a0033: X += [0,12,0,-12][dir/2],
// Y += [-12,0,12,0][dir/2]) so the main channel continues past the fan.
//   genCode     generation code stamped on the fan cells (this[194])
//   startXY     packed first cell of the terminal cross-section (v94)
//   endXY       packed last cell of the terminal cross-section (v104)
//   direction   fan heading: 0 = -y, 2 = +x, 4 = +y, 6 = -x
//   success     output flag (vanilla v74[0]: cleared at entry 0x59e754,
//               written at exit 0x5a003f; also the return value)
//   centerX/Y   river mouth center (vanilla &p_number / &number_11),
//               advanced by the fan on success
// ---------------------------------------------------------------------------
void RandomMapGenerator::GenerateDelta(int genCode, int startXY, int endXY,
                                       int direction, bool* success,
                                       double* centerX, double* centerY)
{
    const int startX = static_cast<int16_t>(startXY & 0xFFFF);
    const int startY = static_cast<int16_t>((uint32_t)startXY >> 16);
    const int endX   = static_cast<int16_t>(endXY & 0xFFFF);
    const int endY   = static_cast<int16_t>((uint32_t)endXY >> 16);

    *success = false;                                  // 0x59e754

    // ---- A. Per-direction frame (0x59e7a7 - 0x59e9f4) --------------------
    // Four switch arms fill the same set of locals with direction-specific
    // band origins/spans. Vanilla's naming, kept for audit:
    //   scan*  <- X_8 / n12 / n12_1 / pMapCoord__20   (occupancy screen)
    //   band*  <- X_9 / n4 / n4_1 / pMapCoord__21     (first fan fill)
    //   wave*  <- MapCoords_9 / n8 / n8_1 / pMapCoord__22 (second fill)
    //   fan*   <- X_5 / Y / n512 / n512_1             (search rect + expansion)
    //   anchor <- v123                                (search anchor)
    int scanX = 0, scanY = 0, scanSpanX = 0, scanCountY = 0;
    int bandX = 0, bandY = 0, bandSpanX = 0, bandCountY = 0;
    int waveX = 0, waveY = 0, waveSpanX = 0, waveCountY = 0;
    int fanX = 0, fanY = 0, fanW = 0, fanH = 0;
    int anchorX = 0, anchorY = 0;

    switch (direction)
    {
    case 0:                                            // heading -y (0x59e7bc)
    {
        const int span = endX - startX;                // v13
        scanY = startY - 12; scanCountY = 12;  scanX = startX - 2; scanSpanX = span + 5;
        bandY = startY - 4;  bandCountY = 4;   bandX = startX;     bandSpanX = span + 1;
        waveY = startY - 12; waveCountY = 8;   waveX = startX;     waveSpanX = span + 1;
        fanX = 0; fanY = startY - 4; fanW = 512; fanH = 512 - (startY - 4);
        anchorX = startX; anchorY = startY - 4;
        break;
    }
    case 2:                                            // heading +x (0x59e8e1)
    {
        const int span = endY - startY;                // v21
        scanY = startY - 2; scanCountY = span + 5; scanX = startX + 1; scanSpanX = 12;
        bandY = startY;     bandCountY = span + 1; bandX = startX + 1; bandSpanX = 4;
        waveY = startY;     waveCountY = span + 1; waveX = startX + 5; waveSpanX = 8;
        fanX = 0; fanY = 0; fanW = startX + 4; fanH = 512;
        anchorX = startX + 5; anchorY = startY;
        break;
    }
    case 4:                                            // heading +y (0x59e855)
    {
        const int span = startX - endX;                // v18
        scanY = endY + 1; scanCountY = 12;     scanX = endX - 2; scanSpanX = span + 5;
        bandY = endY + 1; bandCountY = 4;      bandX = endX;     bandSpanX = span + 1;
        waveY = endY + 5; waveCountY = 8;      waveX = endX;     waveSpanX = span + 1;
        fanX = 0; fanY = 0; fanW = 512; fanH = endY + 4;
        anchorX = endX; anchorY = endY + 1;
        break;
    }
    case 6:                                            // heading -x (0x59e975)
    {
        const int span = startY - endY;                // v24
        scanY = endY - 2; scanCountY = span + 5; scanX = endX - 12; scanSpanX = 12;
        bandY = endY;     bandCountY = span + 1; bandX = endX - 4;  bandSpanX = 4;
        waveY = endY;     waveCountY = span + 1; waveX = endX - 12; waveSpanX = 8;
        fanX = endX - 4;  fanY = 0; fanW = 512 - (endX - 4); fanH = 512;
        anchorX = endX - 4; anchorY = endY;
        break;
    }
    default:
        return;                                        // vanilla: empty arm
    }

    // ---- B. Occupancy screen (0x59e9fa - 0x59eadc) -----------------------
    // Any occupied or non-placeholder cell inside the scan band aborts the
    // fan. Vanilla's early exits return 1 but leave *success at 0, so the
    // caller sees "no delta".
    for (int y = scanY; y < scanY + scanCountY; ++y)
    {
        for (int x = scanX; x < scanX + scanSpanX; ++x)
        {
            if (!CellExists(x, y))
                continue;                              // 0x59ea4e
            if (workCells_[x + size_.workSide * y].data[14] != 0)
                return;                                // 0x59ea6b
            if (!IsPlaceholderTile(cellSlots_[slotStride_ * y + x]))
                return;                                // 0x59eaca
        }
    }

    std::vector<std::pair<MapCell*,MapCell>> deltaCells;
    CellIterator snapshot;snapshot.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(auto*c=snapshot.Next())deltaCells.emplace_back(c,*c);
    const std::vector<WorkCell> deltaWork(workCells_,workCells_+size_.workSide*size_.workSide);

    // ---- C. First fan fill (0x59eadc - 0x59ec43) -------------------------
    // Use the same single-cell water fill as a lake or river bed.
    for (int y = bandY; y < bandY + bandCountY; ++y)
    {
        for (int x = bandX; x < bandX + bandSpanX; ++x)
        {
            if (!CellExists(x, y))
                continue;                              // 0x59eb42
            MapCell* cell = cellSlots_[slotStride_ * y + x];
            cell->IsoTileTypeIndex = WaterFillTile();
            cell->Height = 0;
            workCells_[x + size_.workSide * y].data[14] = genCode; // 0x59ec1e
        }
    }

    // ---- D. Search / smoothing / expansion (0x59ec6a - 0x59ed60) ---------
    const CellStruct anchor{ static_cast<int16_t>(anchorX),
                             static_cast<int16_t>(anchorY) };
    const int rect[4] = { fanX, fanY, fanW, fanH };
    bool ok = FindCandidateCenter(genCode, 0.003, rect, anchor, 0);  // 0x59ec6a
    if (ok)
    {
        ok = BuildWaterShore(genCode_, 0);

        // 0x59ec8d
        if (ok)
        {
            ok = ExpandWaterBody(genCode_, 2, fanX, fanY, fanW, fanH, 0, 0); // 0x59ecd5
            if (ok)
            {
                // 0x59ecee - 0x59ed36: raise every cell of THIS fan.
                for (int Y = 0; Y < size_.workSide; ++Y)
                {
                    for (int X = 0; X < size_.workSide; ++X)
                    {
                        MapCell* cell = cellSlots_[slotStride_ * Y + X];
                        if (cell == nullptr)
                            continue;
                        if (workCells_[X + size_.workSide * Y].data[14] == genCode)
                            cell->Level += 4;
                    }
                }

                // 0x59ed53 - 0x59eec4: the second band, same recipe.
                for (int y = waveY; y < waveY + waveCountY; ++y)
                {
                    for (int x = waveX; x < waveX + waveSpanX; ++x)
                    {
                        if (!CellExists(x, y))
                            continue;
                        MapCell* cell = cellSlots_[slotStride_ * y + x];
                        cell->IsoTileTypeIndex = WaterFillTile();
                        cell->Height = 0;
                        workCells_[x + size_.workSide * y].data[14] = genCode;
                    }
                }

                // A complete waterfall has two shore/cliff caps and an
                // optional run of one/two-cell interior art between them.
                const int familyIndex=direction==2?0:direction==6?1:direction==4?2:3;
                const int across=(direction==0 || direction==4)?std::abs(endX-startX)+1:std::abs(endY-startY)+1;
                const int ax=(direction==0 || direction==4)?(std::min)(startX,endX)-2
                    :direction==2?startX+3:endX-6;
                const int ay=(direction==2 || direction==6)?(std::min)(startY,endY)-2
                    :direction==4?endY+3:startY-6;
                ok=BuildWaterfallMouth(ax,ay,familyIndex,across,baseLevel_,genCode);

            }
        }
        ok = ok;                                       // v40 = v122 (0x59ffd4)
    }

    // ---- F. River-mouth advance (0x59ffe4 - 0x5a003f) --------------------
    if (ok)
    {
        static const int kMouthX[4] = { 0, 12, 0, -12 };   // X_5/Y/n512/n512_1
        static const int kMouthY[4] = { -12, 0, 12, 0 };   // X_9/pMapCoord__21/n4_1/n4
        *centerX += kMouthX[direction / 2];
        *centerY += kMouthY[direction / 2];
    }
    if(!ok) {
        for(const auto&saved:deltaCells)*saved.first=saved.second;
        std::copy(deltaWork.begin(),deltaWork.end(),workCells_);
    }
    *success = ok;                                     // 0x5a003f
}

namespace {
struct DividerShoreTile { int x, y, slot; };

std::vector<DividerShoreTile> PlanDividerShore(XY nearCap, XY farCap, int width, int nearOpening,
    int farOpening, bool horizontal, bool forward, uint32_t seed)
{
    // The contour follows the reference divider: a bend in one flank can
    // narrow or shift the nose, and a diagonal nose can offset its two ends.
    struct Profile { int nearShift, farShift, nearLength, noseStep; };
    constexpr Profile profiles[] = {
        {1, 0, 3, 0}, {0, -1, 2, 0}, {-1, 0, 2, 0}, {0, 1, 3, 0},
        {1, 1, 2, 0}, {-1, -1, 3, 0}, {0, 1, 2, -1}, {0, -1, 3, 1}, {1, 0, 2, -1},
    };
    constexpr size_t count = sizeof(profiles) / sizeof(profiles[0]);
    const Profile* profile = nullptr;
    for (size_t i = 0; i < count; ++i) {
        const auto& candidate = profiles[(seed + i) % count];
        const int nose = width + candidate.farShift - candidate.nearShift;
        if (nose < (candidate.noseStep ? 2 : 1)) continue;
        // A minimum-width opening needs both of its original wet lanes.
        // The bend can still taper toward the ridge on that side.
        if ((candidate.nearShift < 0 && nearOpening < 5) || (candidate.farShift > 0 && farOpening < 5))
            continue;
        profile = &candidate;
        break;
    }
    if (!profile) return {};

    // Approved native slot sequences for each reflected orientation. First
    // row uses the reference's X-flow axis and points toward negative X.
    struct Art {
        int nearPair, nearSingle, nearIn, nearOut, nearTurn;
        int nosePair, noseSingle, noseIn, noseOut;
        int farTurn, farPair, farSingle, farIn, farOut;
    };
    constexpr Art orientations[] = {
        {17,20,21,22,24, 25,28,29,30, 32,1,4,5,6},
        {17,20,22,21,16,  9,12,13,14,  7,1,4,6,5},
        {25,28,30,29,24, 17,20,22,21, 16,9,12,14,13},
        {25,28,29,30,32,  1, 4, 6, 5,  7,9,12,13,14},
    };
    const auto& art = orientations[(horizontal ? 2 : 0) + forward];
    const int startDir = horizontal ? (forward ? 0 : 2) : (forward ? 3 : 1);
    MicroCliffEnd port{nearCap.first, nearCap.second, startDir, 2};
    constexpr int dx[] = {0, 1, 0, -1}, dy[] = {-1, 0, 1, 0};
    std::vector<DividerShoreTile> pieces;
    bool valid = true;
    const auto append = [&](int slot) {
        const auto link = MicroShoreLinks(slot);
        const auto matches = [&](const auto& end) { return end.dir == port.dir && end.side == port.side; };
        const int entry = matches(link.ends[0]) ? 0 : 1;
        if (!matches(link.ends[entry])) { valid = false; return; }
        const auto& in = link.ends[entry];
        const auto& out = link.ends[entry ^ 1];
        const int x = port.x - in.x, y = port.y - in.y;
        pieces.push_back({x, y, slot});
        port = {x + out.x + dx[out.dir], y + out.y + dy[out.dir], out.dir ^ 2, out.side};
    };
    const int nearLength = profile->nearLength, farLength = nearLength - profile->noseStep;
    const int nearPair = profile->nearShift > 0 ? art.nearIn : profile->nearShift < 0 ? art.nearOut : art.nearPair;
    const int farPair = profile->farShift < 0 ? art.farIn : profile->farShift > 0 ? art.farOut : art.farPair;
    if (nearLength % 2) append(art.nearSingle);
    if (nearLength >= 2) append(nearPair);
    append(art.nearTurn);
    int nose = width + profile->farShift - profile->nearShift;
    if (profile->noseStep) {
        append(profile->noseStep > 0 ? art.noseIn : art.noseOut);
        nose -= 2;
    }
    for (int remaining = nose; remaining >= 2; remaining -= 2) append(art.nosePair);
    if (nose % 2) append(art.noseSingle);
    append(art.farTurn);
    // A staggered far turn needs the single tile before the bend to keep
    // its inner corner from overlapping the bend's wet frame.
    const bool offsetTurn = profile->noseStep < 0;
    if (offsetTurn && farLength % 2) append(art.farSingle);
    if (farLength >= 2) append(farPair);
    if (!offsetTurn && farLength % 2) append(art.farSingle);
    if (!valid || port.x != farCap.first + dx[startDir] || port.y != farCap.second + dy[startDir]
        || port.dir != (startDir ^ 2) || port.side != 1) return {};
    return pieces;
}
}

RandomMapGenerator::RiverFallDivider RandomMapGenerator::PlanRiverFallDivider(const RiverFallSite& site) const
{
    if (site.width < 12) return {};
    const auto shape = CoordHash(site.x, site.y, config_.mapRngSeed ^ (0xD174D5u + site.family));
    const int gap = 1 + shape % (std::min)(5, site.width - 8);
    const int openings = site.width - gap;
    // Both complete cap pairs must fit. Vary the position within the
    // middle third of the combined openings so neither side closes off.
    const int minimum = (std::max)(4, (openings + 2) / 3);
    return {minimum + static_cast<int>((shape >> 8) % (openings - 2 * minimum + 1)), gap};
}

// Build a complete, level-correct waterfall and its four outer shore joins.
bool RandomMapGenerator::BuildRiverFallMouth(const RiverFallSite& site, int low, RiverFallDivider* placedDivider)
{
    const auto divider = PlanRiverFallDivider(site);
    if (placedDivider) *placedDivider = {};
    if (divider.width && BuildWaterfallMouth(site.x, site.y, site.family, site.width - 4, low, genCode_, divider)) {
        if (placedDivider) *placedDivider = divider;
        return true;
    }
    return BuildWaterfallMouth(site.x, site.y, site.family, site.width - 4, low, genCode_);
}

// Local u runs across the channel, v follows the tile's normal axis. The
// openings and their shared rock divider form one native shore transaction.
bool RandomMapGenerator::BuildWaterfallMouth(int x, int y, int family, int interior, int low, int genCode,
    RiverFallDivider divider)
{
    if (!cellSlots_ || !workCells_ || family < 0 || family > 3 || interior < 0 || interior > MaxRiverFallWidth - 4
        || low < 0 || low + 4 > kMaxTerrainLevel || waterFamily4Base_[family] < 0 || divider.width < 0)
        return false;
    const bool horizontal=family>=2,front=family==0 || family==2;
    const int width=interior+4,depth=front?4:2;
    if (divider.width ? divider.offset < 4 || divider.offset + divider.width + 4 > width : interior > 18)
        return false;
    const auto coord=[&](int u,int v){return std::pair<int,int>{x+(horizontal?u:v),y+(horizontal?v:u)};};
    struct Write {int tile,sub,level;};std::map<std::pair<int,int>,Write> writes;
    const auto seed=[&](int u,int v,int tile,int sub,int level){writes[coord(u,v)]={tile,sub,level};};
    for(int v=-2;v<depth+2;++v)for(int u=-2;u<width+2;++u) {
        const int level=low+((front?v<2:v>=0)?4:0);
        seed(u,v,u>=1 && u<width-1?WaterFillTile():greenTileIndex_,0,level);
    }
    bool valid=true;
    const auto stamp=[&](int tile,int u,int v,int base) {
        const auto*a=TileCellAttrAt(tile,0);
        if(!a || a->cellsInX<1 || a->cellsInY<1){valid=false;return;}
        const auto anchor=coord(u,v);
        for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
            const int sub=xx+yy*a->cellsInX;const auto*f=TileCellAttrAt(tile,sub);if(!f || !f->hasFrame)continue;
            const int level=base+f->heightOffset;
            writes[{anchor.first+xx,anchor.second+yy}]={tile,sub,level};
            if(level<0 || level>kMaxTerrainLevel)valid=false;
        }
    };
    const int waterfall=waterFamily4Base_[family];
    const int before=front?low+4:low,after=front?low:low+4;
    const int leftShore=horizontal?9:1,rightShore=horizontal?25:17;
    const auto opening = [&](int start, int span) {
        const int end = start + span - 2;
        stamp(waterfall + (horizontal ? 0 : 3), start, 0, low);
        // Each alternating pair covers three cells. Start with the single on
        // spans that need one extra cell between the caps.
        int length = (span - 4) % 3 == 1 ? 1 : 2;
        for (int u = start + 2; u < end;) {
            stamp(waterfall + length, u, 0, low);
            u += length;
            length = 3 - length;
        }
        stamp(waterfall + (horizontal ? 3 : 0), end, 0, low);
    };
    if (divider.width) {
        const int first = divider.offset, last = first + divider.width;
        opening(0, first);
        opening(last, width - last);
        for (int u = first; u < last; ++u) for (int v = -1; v <= depth; ++v) {
            const int level = (front ? v < 2 : v >= 0) ? low + 4 : low;
            seed(u, v, greenTileIndex_, 0, level);
        }

        // Straight native cliff pieces continue the two cap ports across
        // the divider. The shore turns extend across its width on each plane.
        const int cliff = horizontal ? (front ? 5 : 23) : (front ? 15 : 35);
        const int variant = CoordHash(x, y, config_.mapRngSeed ^ 0xD14EDu) % 3;
        const auto bank = [&](int lip, int level, bool forward) {
            const auto salt = forward ? 0xB15DEu : 0xFA117u;
            const auto shape = PlanDividerShore(coord(first - 1, lip), coord(last, lip),
                divider.width, first, width - last, horizontal, forward,
                CoordHash(x, y, config_.mapRngSeed ^ salt));
            if (shape.empty()) return false;

            // Seed the dry land between the two flanks on each row. The
            // same shore material pass used by the outer mouth determines
            // which gaps in the native frames belong to the water plane.
            std::map<int, std::pair<int, int>> rowSpans;
            std::set<XY> used;
            for (const auto& part : shape) {
                const int tile = shorePieces_ + part.slot - 1;
                const auto* art = TileCellAttrAt(tile, 0);
                if (!art || art->cellsInX <= 0 || art->cellsInY <= 0) return false;
                for (int dy = 0; dy < art->cellsInY; ++dy) for (int dx = 0; dx < art->cellsInX; ++dx) {
                    if (!TileCellHasFrame(tile, dx + dy * art->cellsInX)) continue;
                    const XY at{part.x + dx, part.y + dy};
                    if (!used.insert(at).second) return false;
                    const int u = horizontal ? at.first - x : at.second - y;
                    const int v = horizontal ? at.second - y : at.first - x;
                    auto& span = rowSpans.emplace(v, std::make_pair(u, u)).first->second;
                    span.first = (std::min)(span.first, u);
                    span.second = (std::max)(span.second, u);
                }
            }
            for (const auto& row : rowSpans)
                for (int u = row.second.first; u <= row.second.second; ++u)
                    seed(u, row.first, greenTileIndex_, 0, level);
            for (const auto& part : shape) {
                const int u = horizontal ? part.x - x : part.y - y;
                const int v = horizontal ? part.y - y : part.x - x;
                stamp(shorePieces_ + part.slot - 1, u, v, level);
            }
            return valid;
        };
        if (!bank(-1, before, false) || !bank(depth, after, true)) return false;
        for (int u = first; u < last;) {
            const bool pair = u + 1 < last;
            const int slot = cliff + (pair ? (variant + (u - first) / 2) % 3 : 3);
            stamp(shoreTileIndex_ + slot - 1, u, front ? 1 : 0, low);
            u += pair ? 2 : 1;
        }
    } else {
        opening(0, width);
    }
    stamp(shorePieces_+leftShore-1,0,-2,before);stamp(shorePieces_+rightShore-1,width-2,-2,before);
    stamp(shorePieces_+leftShore-1,0,depth,after);stamp(shorePieces_+rightShore-1,width-2,depth,after);
    // Cliff extensions are chosen from the cap ports after region placement.
    // No fixed two-cell straight segment is imposed on either end.
    if(!valid)return false;
    // Source images touched by the new composition are removed in full. Reefs,
    // ramps, independent cliffs, buildings and terrain objects remain barriers.
    std::set<std::pair<int,int>> objectCells;
    for(const auto&o:terrainObjects_)objectCells.emplace(o.coords.X,o.coords.Y);
    const auto eligible=[&](int cx,int cy) {
        const auto*c=GetCellAt(cx,cy);if(!c || c->SlopeIndex || IsRampArtCell(c) || c->OverlayTypeIndex>=0
            || (c->AltFlags&AltCellFlags_ContainsBuilding) || objectCells.count({cx,cy}))return false;
        const int tile=c->IsoTileTypeIndex;
        if(tile==waterTileIndex_+6 || tile==waterTileIndex_+7 || tile==waterTileIndex_+13)return false;
        return (IsPlaceholderTile(c) || IsGreenGroundTile(c) || IsWaterTile(c) || IsShoreTile(c))
            && c->Level>=low && c->Level<=low+4;
    };
    auto source=writes;
    for(const auto&w:source) {
        const int cx=w.first.first,cy=w.first.second;if(!eligible(cx,cy))return false;
        const auto*c=GetCellAt(cx,cy);if(!IsWaterTile(c) && !IsShoreTile(c))continue;
        const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);if(!a || a->cellsInX<1 || a->cellsInY<1)return false;
        const int ax=cx-c->Height%a->cellsInX,ay=cy-c->Height/a->cellsInX;
        for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
            const int sub=xx+yy*a->cellsInX;if(!TileCellHasFrame(c->IsoTileTypeIndex,sub))continue;
            const auto*n=GetCellAt(ax+xx,ay+yy);if(!eligible(ax+xx,ay+yy))return false;
            // The legacy delta fill carries random water subframes before the
            // detail pass; shore art must still retain exact ownership.
            if(IsShoreTile(c) && (n->IsoTileTypeIndex!=c->IsoTileTypeIndex || n->Height!=sub))return false;
            const auto*f=TileCellAttrAt(n->IsoTileTypeIndex,n->Height);
            writes.emplace(std::make_pair(ax+xx,ay+yy),Write{IsShoreTile(n) && f && f->terrainType==14?greenTileIndex_:WaterFillTile(),0,n->Level});
        }
    }
    // Reconnect the four new bank ports to the original coastline. Removing
    // whole images alone is insufficient: a complete neighbouring rectangle
    // can still expose an incompatible endpoint at a different cell.
    const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
    struct Shore {int x,y,slot,level;};
    using Port=std::tuple<int,int,int,int,int>;
    std::vector<Shore> shores;
    std::map<Port,std::pair<int,int>> ports;
    std::set<std::tuple<int,int,int>> found;
    CellIterator shoreIt;shoreIt.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto*c=shoreIt.Next()) {
        if(!IsShoreTile(c))continue;
        const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);if(!a || a->cellsInX<1)continue;
        const int cx=c->MapCoords&0xffff,cy=static_cast<uint32_t>(c->MapCoords)>>16;
        Shore p{cx-c->Height%a->cellsInX,cy-c->Height/a->cellsInX,c->IsoTileTypeIndex-shorePieces_+1,c->Level};
        if(p.slot<1 || p.slot>42 || !found.emplace(p.x,p.y,p.slot).second)continue;
        bool complete=true;
        for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
            const int sub=xx+yy*a->cellsInX;if(!TileCellHasFrame(c->IsoTileTypeIndex,sub))continue;
            const auto*n=GetCellAt(p.x+xx,p.y+yy);
            if(!n || n->IsoTileTypeIndex!=c->IsoTileTypeIndex || n->Height!=sub || n->Level!=p.level)complete=false;
        }
        if(!complete)continue;
        const int id=static_cast<int>(shores.size());shores.push_back(p);
        for(int e=0;e<2;++e) {
            const auto end=MicroShoreLinks(p.slot).ends[e];ports[{p.x+end.x,p.y+end.y,end.dir,end.side,p.level}]={id,e};
        }
    }
    const auto shoreCells=[&](const Shore&p) {
        std::vector<std::pair<int,int>> cells;const auto*a=TileCellAttrAt(shorePieces_+p.slot-1,0);
        for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx)
            if(TileCellHasFrame(shorePieces_+p.slot-1,xx+yy*a->cellsInX))cells.emplace_back(p.x+xx,p.y+yy);
        return cells;
    };
    std::set<int> removed;
    for(size_t i=0;i<shores.size();++i)for(const auto&xy:shoreCells(shores[i]))if(writes.count(xy)){removed.insert(static_cast<int>(i));break;}
    // Two complete neighbours provide space for a bend without moving
    // the river reach or forcing the old bank into a rectangular channel.
    for(int expansion=0;expansion<2;++expansion) {
    const auto initialRemoved=removed;
    for(int id:initialRemoved)for(const auto&e:MicroShoreLinks(shores[id].slot).ends) {
        const auto&p=shores[id];const auto n=ports.find({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.level});
        if(n!=ports.end())removed.insert(n->second.first);
    }
    }
    std::set<std::pair<int,int>> cleared;
    for(const auto&w:writes)if(IsShoreTile(GetCellAt(w.first.first,w.first.second)))cleared.insert(w.first);
    for(int id:removed)for(const auto&xy:shoreCells(shores[id])) {
        if(!eligible(xy.first,xy.second))return false;
        const auto*c=GetCellAt(xy.first,xy.second);const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        writes.emplace(xy,Write{a && a->terrainType==14?greenTileIndex_:WaterFillTile(),0,c->Level});cleared.insert(xy);
    }
    std::vector<Port> goals;
    for(size_t id=0;id<shores.size();++id)if(!removed.count(static_cast<int>(id)))for(const auto&e:MicroShoreLinks(shores[id].slot).ends) {
        const auto&p=shores[id];const auto n=ports.find({p.x+e.x+dx[e.dir],p.y+e.y+dy[e.dir],e.dir^2,e.side,p.level});
        if(n!=ports.end() && removed.count(n->second.first))goals.emplace_back(p.x+e.x,p.y+e.y,e.dir,e.side,p.level);
    }
    if(!goals.empty())for(int u:{0,width-2})for(int v:{-2,depth}) {
        const int slot=u==0?leftShore:rightShore;const auto a=coord(u,v);const auto*f=TileCellAttrAt(shorePieces_+slot-1,0);
        for(int yy=0;yy<f->cellsInY;++yy)for(int xx=0;xx<f->cellsInX;++xx) {
            const auto*attr=TileCellAttrAt(shorePieces_+slot-1,xx+yy*f->cellsInX);if(!attr || !attr->hasFrame)continue;
            writes[{a.first+xx,a.second+yy}]={attr->terrainType==14?greenTileIndex_:WaterFillTile(),0,v<0?before:after};
            cleared.emplace(a.first+xx,a.second+yy);
        }
    }
    std::set<std::pair<int,int>> occupied;
    for(const auto&w:writes)if(w.second.tile>=shorePieces_ && w.second.tile<shorePieces_+42
        || w.second.tile>=waterfall && w.second.tile<waterfall+4
        || w.second.tile>=shoreTileIndex_ && w.second.tile<shoreTileIndex_+40)occupied.insert(w.first);
    const auto reserveWater=[&](int cx,int cy) {
        const auto*c=GetCellAt(cx,cy);if(!IsWaterTile(c))return true;
        const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);if(!a || a->cellsInX<1)return false;
        const int ax=cx-c->Height%a->cellsInX,ay=cy-c->Height/a->cellsInX;
        for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
            const int sub=xx+yy*a->cellsInX;if(!TileCellHasFrame(c->IsoTileTypeIndex,sub))continue;
            if(!eligible(ax+xx,ay+yy))return false;
            const auto*n=GetCellAt(ax+xx,ay+yy);
            writes.emplace(std::make_pair(ax+xx,ay+yy),Write{WaterFillTile(),0,n->Level});
        }
        return true;
    };
    for(int u:{0,width-2})for(int v:{-2,depth}) {
        const int slot=u==0?leftShore:rightShore;const auto anchor=coord(u,v);
        const auto link=MicroShoreLinks(slot);const int normalDir=horizontal?(v<0?0:2):(v<0?3:1);
        MicroCliffEnd out=link.ends[link.ends[0].dir==normalDir?1:0];out.x+=anchor.first;out.y+=anchor.second;
        const int level=v<0?before:after;
        std::vector<int> goalOrder;
        for(size_t i=0;i<goals.size();++i)if(std::get<4>(goals[i])==level)goalOrder.push_back(static_cast<int>(i));
        std::sort(goalOrder.begin(),goalOrder.end(),[&](int a,int b){
            return std::abs(std::get<0>(goals[a])-out.x)+std::abs(std::get<1>(goals[a])-out.y)
                <std::abs(std::get<0>(goals[b])-out.x)+std::abs(std::get<1>(goals[b])-out.y);
        });
        // Blank reference channels have no pre-existing coastline to join.
        if(goalOrder.empty()){if(!goals.empty())return false;continue;}
        bool connected=false;std::vector<Shore> path;
        for(int goalId:goalOrder) {
            const auto goal=goals[goalId];const int gx=std::get<0>(goal),gy=std::get<1>(goal),gd=std::get<2>(goal),gs=std::get<3>(goal);
            if(std::abs(gx-out.x)+std::abs(gy-out.y)>14)continue;
            int budget=1600;
            const auto grow=[&](const auto&self,MicroCliffEnd port,int depth)->void {
                if(connected || --budget<0 || depth>10)return;
                if(port.x==gx && port.y==gy && port.dir==gd && port.side==gs){connected=true;return;}
                struct Choice {int score,slot,in,x,y;};std::vector<Choice> choices;
                for(int s:{1,9,17,25,5,6,13,14,21,22,29,30,7,15,23,31,33,35,37,39,4,12,20,28})for(int in=0;in<2;++in) {
                    const auto a=MicroShoreLinks(s).ends[in];if(a.dir!=port.dir || a.side!=port.side)continue;
                    Shore p{port.x-a.x,port.y-a.y,s,level};bool fits=true;
                    const auto*attr=TileCellAttrAt(shorePieces_+s-1,0);if(!attr || !attr->hasFrame)continue;
                    for(const auto&xy:shoreCells(p)) {
                        const auto*c=GetCellAt(xy.first,xy.second);const auto w=writes.find(xy);
                        if(!eligible(xy.first,xy.second) || (w==writes.end()?c->Level:w->second.level)!=level || occupied.count(xy)
                            || (IsShoreTile(c) && !cleared.count(xy)) || std::abs(xy.first-out.x)>12 || std::abs(xy.second-out.y)>12
                            || (w!=writes.end() && w->second.level!=level)){fits=false;break;}
                    }
                    if(!fits)continue;
                    const auto e=MicroShoreLinks(s).ends[in^1];
                    choices.push_back({10*(std::abs(p.x+e.x+dx[e.dir]-gx)+std::abs(p.y+e.y+dy[e.dir]-gy))+(e.side!=gs?5:0),s,in,p.x,p.y});
                }
                std::stable_sort(choices.begin(),choices.end(),[](const Choice&a,const Choice&b){return a.score<b.score;});
                for(const auto&q:choices) {
                    Shore p{q.x,q.y,q.slot,level};path.push_back(p);const auto cells=shoreCells(p);for(const auto&xy:cells)occupied.insert(xy);
                    auto next=MicroShoreLinks(p.slot).ends[q.in^1];next.x+=p.x+dx[next.dir];next.y+=p.y+dy[next.dir];next.dir^=2;
                    self(self,next,depth+1);
                    if(connected)return;
                    for(const auto&xy:cells)occupied.erase(xy);path.pop_back();
                }
            };
            auto start=out;grow(grow,start,0);
            if(connected){goals.erase(goals.begin()+goalId);break;}
        }
        if(!connected)return false;
        for(const auto&p:path) {
            const auto*a=TileCellAttrAt(shorePieces_+p.slot-1,0);
            for(const auto&xy:shoreCells(p)) {
                if(!reserveWater(xy.first,xy.second))return false;
                writes[xy]={shorePieces_+p.slot-1,(xy.first-p.x)+(xy.second-p.y)*a->cellsInX,p.level};
            }
        }
    }
    if(!goals.empty())return false;
    // Clear images leave cells on both sides of the new bank. Classify each
    // connected remainder by its surrounding surface rather than copying a
    // beach frame's coarse terrain byte into an isolated square of water.
    std::set<std::pair<int,int>> remainder;
    for(const auto&w:writes)if(w.second.tile==greenTileIndex_ || w.second.tile==WaterFillTile())remainder.insert(w.first);
    while(!remainder.empty()) {
        std::vector<std::pair<int,int>> patch{*remainder.begin()};remainder.erase(remainder.begin());
        const int level=writes[patch.front()].level;bool dry=false,wet=false;
        for(size_t i=0;i<patch.size();++i)for(int d=0;d<4;++d) {
            const std::pair<int,int> xy{patch[i].first+dx[d],patch[i].second+dy[d]};
            const auto w=writes.find(xy);const auto*c=GetCellAt(xy.first,xy.second);if(!c)continue;
            const int nl=w==writes.end()?c->Level:w->second.level;if(nl!=level)continue;
            if(remainder.count(xy)){remainder.erase(xy);patch.push_back(xy);continue;}
            if(std::find(patch.begin(),patch.end(),xy)!=patch.end())continue;
            const int tile=w==writes.end()?c->IsoTileTypeIndex:w->second.tile,sub=w==writes.end()?c->Height:w->second.sub;
            if(tile>=waterTileIndex_ && tile<waterTileIndex_+14)wet=true;
            else if(tile>=shorePieces_ && tile<shorePieces_+42) {
                const auto*a=TileCellAttrAt(tile,sub);if(a && a->terrainType==14)dry=true;else if(a && a->terrainType==9)wet=true;
            } else if(tile==greenTileIndex_ || (w==writes.end() && IsPlaceholderTile(c)))dry=true;
        }
        if(dry && wet)return false;
        if(dry || wet)for(const auto&xy:patch)writes[xy].tile=dry?greenTileIndex_:WaterFillTile();
    }


    for(const auto&w:writes) {
        auto*c=GetCellAt(w.first.first,w.first.second);c->IsoTileTypeIndex=w.second.tile;c->Height=static_cast<uint8_t>(w.second.sub);
        c->Level=w.second.level;c->SlopeIndex=0;auto&work=WorkAt(w.first.first,w.first.second);work.data[14]=genCode;work.Byte(69)=1;
    }
    if(decorativeTerrain_.empty())decorativeTerrain_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
    for(const auto&w:writes)for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx) {
        const int cx=w.first.first+xx,cy=w.first.second+yy;if(!GetCellAt(cx,cy))continue;
        decorativeTerrain_[cx+size_.workSide*cy]|=8;WorkAt(cx,cy).Byte(69)=1;
    }
    DiagLog("WATERFALL family=%d origin=(%d,%d) interior=%d low=%d segments=%d divider=%d+%d",
        family, x, y, interior, low, divider.width ? 2 : 1, divider.offset, divider.width);
    return true;
}

// Add a modest number of falls at real narrow river necks. Removing the
// proposed cross-section must disconnect two water reaches; lifting a small
// upstream reach cannot introduce a height seam in a still-connected lake.
bool RandomMapGenerator::IsRiverFallWater(const MapCell* cell) const
{
    if (!cell) return false;
    if (IsWaterTile(cell)) return true;
    const auto* frame = TileCellAttrAt(cell->IsoTileTypeIndex, cell->Height);
    return IsShoreTile(cell) && frame && (frame->terrainType == 9 || frame->terrainType == 10);
}

bool RandomMapGenerator::PlanRiverFall(const RiverFallSite& site, RiverFallPlan& plan,
    const RiverCourse* course, bool longReach)
{
    if (course && (course->stations.empty() || course->outlet.at.first < 0)) return false;
    const int side = size_.workSide;
    const int x = site.x, y = site.y, width = site.width, family = site.family;
    const auto reject = [&]([[maybe_unused]] const char* reason) {
        if (!course || longReach || course->islandSource)
            DiagLog("WATERFALL-SITE origin=%d,%d width=%d family=%d rejected=%s",x,y,width,family,reason);
        return false;
    };
    const bool horizontal = family >= 2, front = (family % 2) == 0;
    const int depth = front ? 4 : 2;
    const auto point = [&](int u, int v) {
        return CellStruct{static_cast<int16_t>(x + (horizontal ? u : v)),
                          static_cast<int16_t>(y + (horizontal ? v : u))};
    };
    const bool dividedMouth = PlanRiverFallDivider(site).width != 0;
    bool valid = true;
    const auto*anchor=GetCellAt(x,y);const int low=anchor?anchor->Level:-1;if(low<0 || low+4>kMaxTerrainLevel)return false;
    for(int v=-3;v<depth+3 && valid;++v)for(int u=-3;u<width+3;++u) {
        const auto p=point(u,v);const auto*c=GetCellAt(p.X,p.Y);
        if(!c || c->Level!=low || c->SlopeIndex || IsCliffFamilyTile(c) || IsRampArtCell(c)
            || c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding)
            || (!IsPlaceholderTile(c) && !IsGreenGroundTile(c) && !IsWaterTile(c) && !IsShoreTile(c))
            || c->IsoTileTypeIndex==waterTileIndex_+6 || c->IsoTileTypeIndex==waterTileIndex_+7 || c->IsoTileTypeIndex==waterTileIndex_+13)
            return reject("occupied-mouth");
        if (v < 0 || v >= depth) {
            // A broad river can flare or pinch before and after the crest.
            // The wet-route proof below still requires a complete cut
            // between the upstream and downstream reaches at this site.
            const int margin = longReach ? (std::min)(3,(width-3)/3)
                : dividedMouth ? (v == -1 || v == depth ? 1 : 2) : 0;
            const bool wet = IsRiverFallWater(c);
            if ((u >= 1 + margin && u < width - 1 - margin && !wet)
                || ((u < -margin || u >= width + margin) && wet)) {
                return reject("uneven-mouth");
            }
        }
    }
    if (!valid) return false;
    // A bend near a downstream mouth can shift the wet shoulder by a few
    // cells. The central lanes still carry both reaches. The flood and
    // the native joins must prove the whole crossing after this survey.
    const int inletLane = longReach ? width/2 : dividedMouth ? 2 : 1;
    const auto highSeed = point(inletLane, front ? -1 : depth);
    const auto lowSeed = point(inletLane, front ? depth : -1);
    if (longReach && (!IsRiverFallWater(GetCellAt(highSeed.X,highSeed.Y))
        || !IsRiverFallWater(GetCellAt(lowSeed.X,lowSeed.Y)))) return reject("dry-approach");
    const auto inside=[&](int cx,int cy) {
        const int u=(horizontal?cx-x:cy-y),v=(horizontal?cy-y:cx-x);
        return u>=0 && u<width && v>=0 && v<depth;
    };
    constexpr CellStruct neighbors[] = {{1,0},{0,1},{-1,0},{0,-1}};
    // Keep a volumetric limit on a lifted reach. Scale it with the distance
    // a river can travel across the board and with its measured neck width.
    const int lengthBudget = size_.mapWidth + size_.mapHeight;
    const size_t reachLimit = longReach ? (std::max)(1500,
        (std::min)(static_cast<int>(cellCount_ / 8), lengthBudget * (std::min)(20, width + 3))) : 1500;
    const auto withinEndpoint = [](CellStruct at, XY end, int radius) {
        return std::abs(end.first - at.X) <= radius && std::abs(end.second - at.Y) <= radius;
    };
    bool edgeInlet = false;
    std::vector<uint8_t> seen(static_cast<size_t>(side)*side,0);std::vector<CellStruct> reach{highSeed};seen[highSeed.X+side*highSeed.Y]=1;
    for(size_t n=0;n<reach.size() && valid;++n) {
        if (reach.size() > reachLimit) return reject("reach-area");
        const auto p=reach[n];if(p.X==lowSeed.X && p.Y==lowSeed.Y) return reject("water-bypass");
        if (course && course->islandSource) {
            // The upper wet component must contain the inland spring and
            // must not reach the surveyed sea outlet around the proposed cut.
            // Test connectivity, not stale water-source labels: shore fitting
            // can add new wet frames after the original sea mask was made.
            if (withinEndpoint(p, course->stations.front(), 3)) edgeInlet = true;
            if (withinEndpoint(p, course->outlet.at, 0))
                return reject("island-source-reaches-sea");
        }
        for(const auto d : neighbors) {
            const int cx=p.X+d.X,cy=p.Y+d.Y;const auto*c=GetCellAt(cx,cy);
            if (!c) {
                if (course && withinEndpoint(p, course->stations.front(), 3)) edgeInlet = true;
                continue;
            }
            if(!IsRiverFallWater(c) || inside(cx,cy))continue;
            if(c->Level!=low){valid=false;break;}
            const int id=cx+side*cy;if(!seen[id]){seen[id]=1;reach.push_back({static_cast<int16_t>(cx),static_cast<int16_t>(cy)});}
        }
    }
    if (!valid || reach.size() < 18) return reject("upstream-reach");
    if (course) {
        if (!edgeInlet) {
            DiagLog("WATERFALL rejected origin=(%d,%d) family=%d reason=inland-inlet", x, y, family);
            return false;
        }
        // The mouth cuts the level river into two reaches. Prove that the
        // lower one exits the map or flows into a successfully carved lake
        // before building either bank apron.
        std::vector<CellStruct> downstream{lowSeed};
        seen[lowSeed.X + side * lowSeed.Y] = 1;
        bool outlet = false;
        for (size_t n = 0; n < downstream.size() && !outlet; ++n) {
            const auto at = downstream[n];
            // The outlet belongs to this main course. A different river
            // or a side branch touching the rim cannot justify the fall.
            // Island outlet.at is the actual open-sea cell accepted by the
            // carving draft. The downstream flood must reach that same cell.
            outlet = (course->outlet.lake && withinEndpoint(at, course->outlet.at, 2))
                || (course->islandSource && withinEndpoint(at, course->outlet.at, 0));
            for (const auto d : neighbors) {
                const int cx = at.X + d.X, cy = at.Y + d.Y;
                const auto* cell = GetCellAt(cx, cy);
                if (!cell) {
                    if (!course->outlet.lake && withinEndpoint(at, course->outlet.at, 3)) outlet = true;
                    continue;
                }
                if (inside(cx, cy) || !IsRiverFallWater(cell) || cell->Level != low) continue;
                const int id = cx + side * cy;
                if (!seen[id]) { seen[id] = 1; downstream.push_back({static_cast<int16_t>(cx), static_cast<int16_t>(cy)}); }
            }
        }
        if (!outlet) {
            DiagLog("WATERFALL rejected origin=(%d,%d) family=%d reason=inland-outlet", x, y, family);
            return false;
        }
        // The bank planner uses this mask to raise only the upstream side.
        for (const auto& at : downstream) seen[at.X + side * at.Y] = 0;
    }
    std::set<std::tuple<int,int,int>> upstreamShores;
    for(const auto&p:reach) {
        const auto*c=GetCellAt(p.X,p.Y);if(!IsShoreTile(c))continue;
        const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);if(!a || a->cellsInX<1)continue;
        upstreamShores.emplace(p.X-c->Height%a->cellsInX,p.Y-c->Height/a->cellsInX,c->IsoTileTypeIndex);
    }
    const auto upstreamShore=[&](int cx,int cy,const MapCell*c) {
        const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);
        return a && a->cellsInX>0 && upstreamShores.count({cx-c->Height%a->cellsInX,cy-c->Height/a->cellsInX,c->IsoTileTypeIndex});
    };
    using MapGenConnections::XY;
    // Reserve the wet reach, its dry bearing cells and the native mouth.
    // This collar is the minimum footprint for the raised water and wall.
    constexpr int mouthSupport = 6;
    constexpr int reachSupport = 3;
    std::set<XY> raised;
    for (const auto& p : reach) {
        for (int dy = -mouthSupport; dy <= mouthSupport; ++dy) {
            for (int dx = -mouthSupport; dx <= mouthSupport; ++dx) {
                const int cx = p.X + dx, cy = p.Y + dy;
                const auto* cell = GetCellAt(cx, cy);
                if (!cell || inside(cx, cy)) continue;
                const int u = horizontal ? cx - x : cy - y;
                const int v = horizontal ? cy - y : cx - x;
                const int upstream = front ? -1 - v : v - depth;
                const bool mouth = (std::max)({std::abs(upstream), -u, u - width + 1}) <= mouthSupport;
                if ((std::max)(std::abs(dx), std::abs(dy)) > (mouth ? mouthSupport : reachSupport)
                    || (u >= -8 && u < width + 8 && (front ? v >= 2 && v < depth + 7 : v < 0 && v >= -7)))
                    continue;
                const bool shore = IsShoreTile(cell), wet = IsRiverFallWater(cell);
                const bool available = (!shore || upstreamShore(cx, cy, cell)) && (!wet || seen[cx + side * cy])
                    && cell->Level == low && !cell->SlopeIndex && !IsCliffFamilyTile(cell) && !IsRampArtCell(cell)
                    && cell->OverlayTypeIndex < 0 && !(cell->AltFlags & AltCellFlags_ContainsBuilding)
                    && (IsPlaceholderTile(cell) || IsGreenGroundTile(cell) || wet || shore);
                if (!available) {
                    if (!longReach || mouth) return reject("bank-room");
                    continue;
                }
                raised.emplace(cx, cy);
            }
        }
    }
    // Finish complete shore images belonging to the upstream water reach.
    const auto current=raised;
    for(const auto&xy:current) {
        const auto*c=GetCellAt(xy.first,xy.second);if(!IsShoreTile(c))continue;
        const auto*a=TileCellAttrAt(c->IsoTileTypeIndex,0);if(!a || a->cellsInX<1){valid=false;break;}
        const int ax=xy.first-c->Height%a->cellsInX,ay=xy.second-c->Height/a->cellsInX;
        for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
            if(!TileCellHasFrame(c->IsoTileTypeIndex,xx+yy*a->cellsInX))continue;
            const auto*n=GetCellAt(ax+xx,ay+yy);if(!n)continue;if(n->Level!=low){valid=false;break;}
            if(!inside(ax+xx,ay+yy))raised.emplace(ax+xx,ay+yy);
        }
    }
    if (!valid) return reject("shore-height");
    plan.low = low;
    plan.inlet = {highSeed.X, highSeed.Y};
    plan.outlet = {lowSeed.X, lowSeed.Y};
    plan.raised.assign(raised.begin(), raised.end());
    plan.bearing = plan.raised;
    plan.upstream.clear();
    for (const auto& cell : reach) plan.upstream.emplace_back(cell.X, cell.Y);
    std::sort(plan.upstream.begin(), plan.upstream.end());
    return true;
}

void RandomMapGenerator::ExtendRiverFallHighland(const RiverFallSite& site, RiverFallPlan& plan,
    const RiverCourse* course, uint32_t salt, const RiverFallSite* lowerSite, RiverFallPlan* lowerPlan)
{
    if (plan.raised.empty() || plan.upstream.empty()) return;
    if (plan.bearing.empty()) plan.bearing = plan.raised;
    const int side = size_.workSide;
    const int high = plan.low + 4;
    const auto index = [&](XY at) { return at.first + side * at.second; };
    const auto point = [&](int id) { return XY{id % side, id / side}; };
    enum Room : uint8_t { Unknown, Blocked, Dry, Existing, Required };
    std::vector<uint8_t> room(static_cast<size_t>(side) * side);
    for (const auto at : plan.raised) room[index(at)] = Required;
    const bool horizontal = site.family >= 2, front = (site.family % 2) == 0;
    const int mouthDepth = front ? 4 : 2;
    const int island = course && course->islandSource ? SourceIslandAt(course->stations.front(), 2) : 0;
    // Count land by the same wet-subframe rule used by ordinary highlands.
    // Prefix counts also make clearance testing independent of the planned area.
    const int pitch = side + 1;
    std::vector<int> lowerWater(static_cast<size_t>(pitch) * pitch), levelWater(lowerWater.size());
    int mapCells = 0, landCells = 0;
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const XY at{cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16};
        ++mapCells;
        landCells += !IsRiverFallWater(cell);
        if (room[index(at)] == Required || (!IsWaterTile(cell) && !IsShoreTile(cell))) continue;
        if (cell->Level < plan.low) lowerWater[at.first + 1 + pitch * (at.second + 1)] = 1;
        if (cell->Level == plan.low) levelWater[at.first + 1 + pitch * (at.second + 1)] = 1;
    }
    for (auto* field : {&lowerWater, &levelWater}) {
        for (int y = 1; y <= side; ++y) for (int x = 1; x <= side; ++x) {
            const int at = x + pitch * y;
            (*field)[at] += (*field)[at - 1] + (*field)[at - pitch] - (*field)[at - pitch - 1];
        }
    }
    // Wet levels stay fixed throughout these dry grade trials. Share the
    // cached terrain clearance between each corner repair and its proof.
    CoastalCliffSurvey coastalGrade(*this);
    const auto wetWithin = [&](const std::vector<int>& field, XY at, int radius) {
        const int x0 = (std::max)(0, at.first - radius), x1 = (std::min)(side, at.first + radius + 1);
        const int y0 = (std::max)(0, at.second - radius), y1 = (std::min)(side, at.second + radius + 1);
        return field[x1 + pitch * y1] - field[x0 + pitch * y1] - field[x1 + pitch * y0] + field[x0 + pitch * y0];
    };
    const int areaLimit = PlateauArea::Limit(mapCells, landCells);
    if (areaLimit < PlateauArea::Minimum) return;
    const auto reserved = [&](XY at, int level) {
        return level > RegionViewHeightLimit(at.first, at.second)
            || IsPendingPlateauWaterFootprint(at.first, at.second) || IsReservedWaterfallApron(at.first, at.second)
            || IsReservedTerrainCorridor(at.first, at.second)
            || (protectPavedHighwayShoulders_ && highwayTerrainReservation_.count(at))
            || (course && course->bridgeReach.first >= 0
                && std::abs(at.first - course->bridgeReach.first) + std::abs(at.second - course->bridgeReach.second) < 19);
    };
    constexpr int clearance = MapGenControls::WaterfallBankClearance;
    constexpr int stacked = 2 * (clearance + 1);
    constexpr int shelfWidth = 4;
    std::vector<int> blockedSupport;
    const auto canRaiseSupport = [&](XY at, const MapCell* cell) {
        if (!cell || !lowerPlan || cell->Level != lowerPlan->low || cell->SlopeIndex
            || cell->OverlayTypeIndex >= 0 || (cell->AltFlags & AltCellFlags_ContainsBuilding)
            || IsRampArtCell(cell) || (!IsPlaceholderTile(cell) && !IsGreenGroundTile(cell))
            || (!decorativeTerrain_.empty() && decorativeTerrain_[index(at)] & 8)
            || (island && SourceIslandAt(at, 0) != island)
            || !IsWithinUsableArea({static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)}, true)
            || reserved(at, plan.low) || wetWithin(lowerWater, at, clearance)) return false;
        const int dx = at.first - lowerSite->x, dy = at.second - lowerSite->y;
        const int cross = lowerSite->family >= 2 ? dx : dy;
        const int along = lowerSite->family >= 2 ? dy : dx;
        return cross < -6 || cross >= lowerSite->width + 6 || std::abs(along) > 8;
    };
    if (lowerPlan) {
        // An upper footprint may use dry land beyond the current middle
        // shelf. Survey the space for both cliff feet before growing it.
        blockedSupport.resize(lowerWater.size());
        for (int y = 1; y <= side; ++y) for (int x = 1; x <= side; ++x) {
            const XY at{x - 1, y - 1};
            const auto* cell = GetCellAt(at.first, at.second);
            const bool clear = cell && (cell->Level >= plan.low || canRaiseSupport(at, cell));
            const int id = x + pitch * y;
            blockedSupport[id] = !clear + blockedSupport[id - 1] + blockedSupport[id - pitch]
                - blockedSupport[id - pitch - 1];
        }
    }
    const auto available = [&](XY at) -> Room {
        const auto* cell = GetCellAt(at.first, at.second);
        if (!cell) return Blocked;
        auto& state = room[index(at)];
        if (state != Unknown) return static_cast<Room>(state);
        state = Blocked;
        if ((cell->Level != plan.low && cell->Level != high && !canRaiseSupport(at, cell)) || cell->SlopeIndex
            || cell->OverlayTypeIndex >= 0 || (cell->AltFlags & AltCellFlags_ContainsBuilding)
            || IsRampArtCell(cell) || (!IsPlaceholderTile(cell) && !IsGreenGroundTile(cell))
            || (island && SourceIslandAt(at, 0) != island)
            || (!decorativeTerrain_.empty() && decorativeTerrain_[index(at)] & 8)
            || !IsWithinUsableArea({static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)}, true))
            return Blocked;
        const int u = horizontal ? at.first - site.x : at.second - site.y;
        const int v = horizontal ? at.second - site.y : at.first - site.x;
        if (u >= -8 && u < site.width + 8 && (front ? v >= 2 && v < mouthDepth + 7 : v < 0 && v >= -7))
            return Blocked;
        if (cell->Level != high && (reserved(at, high)
            || (lowerPlan && wetWithin(blockedSupport, at, shelfWidth)))) return Blocked;
        const int radius = plan.low > baseLevel_ ? stacked : clearance;
        if (wetWithin(lowerWater, at, radius) || wetWithin(levelWater, at, clearance)) return Blocked;
        state = cell->Level == high ? Existing : Dry;
        return static_cast<Room>(state);
    };

    constexpr std::array<XY, 4> directions{{{1,0},{0,1},{-1,0},{0,-1}}};
    const auto neighbors = [&](XY at, const auto& visit) {
        for (const auto [dx, dy] : directions) visit(XY{at.first + dx, at.second + dy});
    };
    const auto growable = [&](XY at) {
        const auto state = available(at);
        if (state != Dry && state != Existing) return false;
        if (state == Existing) return true;
        return std::none_of(directions.begin(), directions.end(), [&](XY step) {
            return available({at.first + step.first, at.second + step.second}) == Blocked;
        });
    };
    // If a native inner corner cannot be filled, back up its new edge
    // locally. A locked corner elsewhere in a large buildable basin need
    // not veto the whole new contour.
    const auto fitDryOutline = [&](std::vector<std::pair<MapCell*, int>>& grade, int elevation,
        const auto& editable) {
        const auto position = [](const MapCell* cell) -> XY {
            return {cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16};
        };
        const auto allowed = [&](const auto& edit) {
            const auto [cell, level] = edit;
            if (cell->Level == level) return true;
            const auto at = position(cell);
            return level == elevation && editable(at,cell)
                && (!IsPlaceholderTile(cell) || CoastalCliffLevelLimit(at.first,at.second) >= level);
        };
        grade.erase(std::remove_if(grade.begin(),grade.end(),[&](const auto& edit) { return !allowed(edit); }),grade.end());
        auto repaired = grade;
        const bool fitted = RepairCliffLayout(repaired);
        if (fitted && std::all_of(repaired.begin(),repaired.end(),allowed)) {
            grade = std::move(repaired);
            return true;
        }
        std::vector<uint8_t> lifted(room.size());
        std::vector<uint8_t> queued(room.size());
        std::vector<XY> pending;
        const auto border = [&](XY at) {
            for (int dy = -2; dy <= 1; ++dy) for (int dx = -2; dx <= 1; ++dx) {
                const XY next{at.first+dx,at.second+dy};
                if (!GetCellAt(next.first,next.second) || queued[index(next)]) continue;
                queued[index(next)] = 1;
                pending.push_back(next);
            }
        };
        for (const auto& [cell, level] : grade) {
            if (cell->Level == level) continue;
            const auto at = position(cell);
            lifted[index(at)] = 1;
            border(at);
        }
        const auto projected = [&](XY at) {
            const auto* cell = GetCellAt(at.first, at.second);
            if (!cell) return -1;
            const int level = lifted[index(at)] ? elevation : cell->Level;
            return IsPlaceholderTile(cell) ? (std::min)(level,CoastalCliffLevelLimit(at.first,at.second)) : level;
        };
        const auto retract = [&](XY at) {
            if (!GetCellAt(at.first, at.second) || !lifted[index(at)]) return false;
            lifted[index(at)] = 0;
            border(at);
            return true;
        };
        for (size_t i = 0; i < pending.size(); ++i) {
            const auto [x, y] = pending[i];
            queued[index({x,y})] = 0;
            const int low = projected({x,y}), high = low+4;
            // Use the same projected datum and two-step corner as the
            // native cliff proof. An existing corner can veto nearby edits
            // even when neither of its two walls is new.
            if (low < 0 || projected({x - 1,y - 1}) != high
                || projected({x,y - 1}) != high || projected({x + 1,y - 1}) != high
                || projected({x - 1,y}) != high || projected({x - 1,y + 1}) != high
                || projected({x + 1,y}) != low || projected({x,y + 1}) != low) continue;
            if (retract({x,y - 1}) || retract({x - 1,y}) || retract({x - 1,y - 1})) continue;
            for (int dy = -1; dy <= 2; ++dy) for (int dx = -1; dx <= 2; ++dx) retract({x+dx,y+dy});
        }
        grade.erase(std::remove_if(grade.begin(), grade.end(), [&](const auto& edit) {
            const auto [cell, level] = edit;
            return cell->Level != level && !lifted[index(position(cell))];
        }), grade.end());
        return CliffLayoutFits(grade);
    };

    // Count the dry ground connected to the full raised reach. All bank
    // joins compete against the same seeded contour across the reach.
    std::vector<int> component(room.size(), -1);
    std::vector<int> capacity;
    std::vector<XY> joins;
    std::vector<int> riverStation(room.size(), -1);
    std::vector<int> sourceStation(room.size(), -1);
    std::vector<XY> riverQueue;
    for (const auto at : plan.upstream) riverStation[index(at)] = -2;
    const XY inlet = std::binary_search(plan.upstream.begin(),plan.upstream.end(),plan.inlet) ? plan.inlet : plan.upstream.front();
    riverStation[index(inlet)] = 0;
    riverQueue.push_back(inlet);
    for (size_t i = 0; i < riverQueue.size(); ++i) {
        const auto at = riverQueue[i];
        const int station = riverStation[index(at)];
        sourceStation[index(at)] = station;
        neighbors(at, [&](XY next) {
            if (!GetCellAt(next.first,next.second)) return;
            auto& nextStation = riverStation[index(next)];
            if (nextStation != -2) return;
            nextStation = station + 1;
            riverQueue.push_back(next);
        });
    }
    // Propagate along-channel station across the actual bearing rows.
    // The same wet geometry gives the same field with or without a
    // recorded river course, including standalone waterfall fixtures.
    for (size_t i = 0; i < riverQueue.size(); ++i) {
        const auto at = riverQueue[i];
        const int station = sourceStation[index(at)];
        neighbors(at, [&](XY next) {
            if (!GetCellAt(next.first,next.second)) return;
            const int id = index(next);
            if (room[id] != Required || sourceStation[id] >= 0) return;
            sourceStation[id] = station;
            riverQueue.push_back(next);
        });
    }
    std::vector<int> joinStation(room.size(), -1);
    for (const auto anchor : plan.raised) {
        if (GetCellAt(anchor.first, anchor.second)->Level != high) continue;
        neighbors(anchor, [&](XY at) {
            if (!growable(at)) return;
            const int id = index(at);
            if (component[id] < 0) {
                const int label = static_cast<int>(capacity.size());
                component[id] = label;
                std::vector<XY> pending{at};
                int dry = 0;
                for (size_t i = 0; i < pending.size(); ++i) {
                    dry += available(pending[i]) == Dry;
                    neighbors(pending[i], [&](XY next) {
                        if (!growable(next) || component[index(next)] >= 0) return;
                        component[index(next)] = label;
                        pending.push_back(next);
                    });
                }
                capacity.push_back(dry);
            }
            if (capacity[component[id]] >= PlateauArea::Minimum) {
                joins.push_back(at);
                const int station = sourceStation[index(anchor)];
                if (station >= 0 && (joinStation[id] < 0 || station < joinStation[id])) joinStation[id] = station;
            }
        });
    }
    if (joins.empty()) return;
    std::sort(joins.begin(), joins.end());
    joins.erase(std::unique(joins.begin(), joins.end()), joins.end());
    const uint32_t seed = CoordHash(site.x, site.y, salt ^ 0x7FD61u);
    // Each part of each bank can grow. The nearest bearing row gives a
    // river station and side to the surrounding dry land, including at
    // bends. Growth follows these distances instead of one winning lobe.
    std::vector<int> distance(room.size(), -1), bankOf(room.size(), -1);
    std::vector<XY> bankCells;
    std::vector<double> widthFactors;
    for (const auto at : joins) {
        const double station = (std::max)(0,joinStation[index(at)]) / 24.;
        const double sideNoise = MapGenLandformOutline::BankNoise(at.first/20.+.66,at.second/20.+.49,seed);
        const double broad = MapGenLandformOutline::BankNoise(station*.70-.57,2.78,seed ^ 0xA771u);
        bankOf[index(at)] = static_cast<int>(widthFactors.size());
        widthFactors.push_back(std::clamp(1.+.88*broad+.56*sideNoise,.46,2.0));
        distance[index(at)] = 1;
        bankCells.push_back(at);
    }
    for (size_t i = 0; i < bankCells.size(); ++i) {
        const auto from = bankCells[i];
        const int current = index(from);
        neighbors(from, [&](XY next) {
            if (!GetCellAt(next.first,next.second)) return;
            const int id = index(next);
            if (distance[id] >= 0 || component[id] != component[current]) return;
            distance[id] = distance[current]+1;
            bankOf[id] = bankOf[current];
            bankCells.push_back(next);
        });
    }
    int availableLand = 0, behindCoast = 0;
    std::vector<float> coastCost(room.size());
    const double landWidth = std::sqrt(areaLimit) * .72;
    for (const auto at : bankCells) {
        if (available(at) != Dry) continue;
        ++availableLand;
        const int preferred = static_cast<int>(MapGenLandformOutline::PreferredBankGap(at.first,at.second,
            landWidth,clearance,seed ^ 0x21E9u));
        const auto nearCoast = [&](int reach) {
            return wetWithin(lowerWater,at,reach) || wetWithin(levelWater,at,reach);
        };
        const bool closeToWater = nearCoast(preferred);
        behindCoast += !closeToWater;
        if (closeToWater) {
            int lowerDistance = clearance, upperDistance = preferred;
            while (lowerDistance < upperDistance) {
                const int probe = (lowerDistance+upperDistance)/2;
                if (nearCoast(probe)) upperDistance = probe;
                else lowerDistance = probe+1;
            }
            const double shortage = static_cast<double>(preferred+1-lowerDistance) / (preferred+1-clearance);
            coastCost[index(at)] = static_cast<float>(1.65*shortage*shortage);
        }
    }
    // Keep a playable low shore on constrained islands. Its budget grows
    // from the surveyed shore and room for a descent, rather than a fixed
    // fraction of every waterfall or a fixed band along the entire coast.
    const int roomForHighland = island && seaWaterCode_ > 0 ? (std::min)(availableLand,
        (std::max)(availableLand/2,behindCoast + (availableLand-behindCoast)/3)) : availableLand;
    if (roomForHighland < PlateauArea::Minimum) return;
    const int density = PlateauArea::PlanningDensity(globalOptions_.cliffDensity);
    const int dryGoal = PlateauArea::Sample(PlateauArea::Minimum, (std::min)(areaLimit, roomForHighland), seed, density);
    using Candidate = std::pair<double, int>;
    std::vector<uint8_t> offered(room.size());
    std::vector<uint8_t> onGrade(room.size());
    const size_t required = plan.raised.size();

    // Redraw a blocked or excessively narrow outline within the same budget.
    for (int attempt = 0; attempt < 4; ++attempt) {
        const auto contourSeed = seed ^ (0x795Du * attempt);
        constexpr int areaShare[] = {100,88,73,60};
        const int target = (std::max)(PlateauArea::Minimum,dryGoal*areaShare[attempt]/100);
        const double span = std::clamp(std::sqrt(target / 2.75),8.,52.);
        const auto score = [&](XY at) {
            const int id = index(at);
            const double depth = distance[id] / (span*widthFactors[bankOf[id]]);
            const double u = at.first/span, v = at.second/span;
            const double mass = MapGenLandformOutline::BankNoise(u+.31,v+.43,contourSeed);
            const double recess = MapGenLandformOutline::BankNoise(u*1.72-.51,v*1.72+.62,contourSeed ^ 0xFC175u);
            return depth + .53*mass + .26*recess + coastCost[id];
        };
        std::fill(offered.begin(), offered.end(), 0);
        std::fill(onGrade.begin(), onGrade.end(), 0);
        std::priority_queue<Candidate, std::vector<Candidate>, std::greater<Candidate>> frontier;
        const auto offer = [&](XY at) {
            if (!GetCellAt(at.first,at.second)) return;
            const int id = index(at);
            if (distance[id] < 0 || offered[id]) return;
            offered[id] = 1;
            frontier.emplace(score(at),id);
        };
        for (const auto at : joins) offer(at);
        std::vector<XY> added;
        while (static_cast<int>(added.size()) < target && !frontier.empty()) {
            const auto at = point(frontier.top().second);
            frontier.pop();
            if (available(at) == Dry) added.push_back(at);
            neighbors(at, offer);
        }
        if (static_cast<int>(added.size()) < PlateauArea::Minimum) continue;
        std::vector<std::pair<MapCell*, int>> grade;
        grade.reserve(added.size());
        for (const auto at : added) {
            grade.emplace_back(GetCellAt(at.first, at.second), high);
            onGrade[index(at)] = 1;
        }

        // Borrow the complete connected same-level deck at each join.
        // Its cells participate in the width proof and keep their levels.
        std::vector<XY> merged;
        const auto offerExisting = [&](XY at) {
            if (available(at) != Existing || onGrade[index(at)]) return;
            onGrade[index(at)] = 1;
            merged.push_back(at);
        };
        for (const auto at : added) neighbors(at, offerExisting);
        for (size_t i = 0; i < merged.size(); ++i) {
            const auto at = merged[i];
            grade.emplace_back(GetCellAt(at.first, at.second), high);
            neighbors(at, offerExisting);
        }
        std::vector<std::pair<MapCell*, int>> support;
        if (lowerPlan) {
            std::fill(offered.begin(), offered.end(), 0);
            for (const auto at : added) for (int dy = -shelfWidth; dy <= shelfWidth; ++dy)
                for (int dx = -shelfWidth; dx <= shelfWidth; ++dx) {
                    const XY bearing{at.first + dx, at.second + dy};
                    auto* cell = GetCellAt(bearing.first, bearing.second);
                    if (!cell || offered[index(bearing)]
                        || (cell->Level != lowerPlan->low && (cell->Level != plan.low
                            || (!IsPlaceholderTile(cell) && !IsGreenGroundTile(cell))))) continue;
                    offered[index(bearing)] = 1;
                    support.emplace_back(cell, plan.low);
                }
            // Include the existing dry shelf where the new one meets it so
            // the native corner repair can round their shared outline.
            const bool supportFits = fitDryOutline(support, plan.low, canRaiseSupport);
            support.erase(std::remove_if(support.begin(), support.end(), [](const auto& edit) {
                return edit.first->Level == edit.second;
            }), support.end());
            if (!supportFits || std::any_of(support.begin(), support.end(), [&](const auto& edit) {
                const auto [cell, level] = edit;
                const XY at{cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16};
                return level != plan.low || !canRaiseSupport(at, cell);
            })) {
                DiagLog("WATERFALL-HIGHLAND rejected origin=%d,%d reason=middle-support attempt=%d planned=%zu support=%zu",
                    site.x, site.y, attempt, added.size(), support.size());
                continue;
            }
            for (const auto& edit : support) edit.first->Level = edit.second;
        }
        const auto restoreSupport = [&]() {
            if (lowerPlan) for (const auto& edit : support) edit.first->Level = lowerPlan->low;
        };
        const auto upperEditable = [&](XY at, const MapCell* cell) {
            if (available(at) != Dry) return false;
            if (!lowerPlan) return true;
            if (cell->Level != plan.low) return false;
            for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) {
                const auto* bearing = GetCellAt(at.first + dx, at.second + dy);
                if (!bearing || bearing->Level < plan.low) return false;
            }
            return true;
        };
        grade.erase(std::remove_if(grade.begin(), grade.end(), [&](const auto& edit) {
            const auto* cell = edit.first;
            const XY at{cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16};
            return cell->Level != high && !upperEditable(at, cell);
        }), grade.end());
        if (!fitDryOutline(grade, high, upperEditable)) {
            restoreSupport();
            DiagLog("WATERFALL-HIGHLAND rejected origin=%d,%d reason=cliff-layout attempt=%d planned=%zu",
                site.x, site.y, attempt, added.size());
            continue;
        }
        {
            const auto untrimmed = grade.size();
            std::fill(onGrade.begin(), onGrade.end(), 0);
            for (const auto& [cell, level] : grade)
                onGrade[index({cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16})] = 1;
            std::vector<XY> joined;
            const auto join = [&](XY at) {
                if (!GetCellAt(at.first, at.second) || onGrade[index(at)] != 1) return;
                onGrade[index(at)] = 2;
                joined.push_back(at);
            };
            for (const auto at : plan.raised)
                if (GetCellAt(at.first, at.second)->Level == high) neighbors(at, join);
            for (size_t i = 0; i < joined.size(); ++i) neighbors(joined[i], join);
            grade.erase(std::remove_if(grade.begin(), grade.end(), [&](const auto& edit) {
                const auto* cell = edit.first;
                return onGrade[index({cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16})] != 2;
            }), grade.end());
            if (grade.size() != untrimmed && !CliffLayoutFits(grade)) {
                restoreSupport();
                continue;
            }
        }
        if (!PlateauWidthFits(grade)) {
            restoreSupport();
            DiagLog("WATERFALL-HIGHLAND rejected origin=%d,%d reason=width attempt=%d planned=%zu shared=%zu",
                site.x, site.y, attempt, added.size(), merged.size());
            continue;
        }
        const auto editedArea = std::count_if(grade.begin(), grade.end(), [&](const auto& edit) {
            return edit.first->Level != high;
        });
        if (editedArea < PlateauArea::Minimum || editedArea > areaLimit || editedArea > availableLand
            || std::any_of(grade.begin(), grade.end(), [&](const auto& edit) {
            const auto [cell, level] = edit;
            const XY at{cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16};
            return cell->Level != high && (level != high || !upperEditable(at, cell));
        })) {
            restoreSupport();
            continue;
        }
        if (lowerPlan) for (const auto& [cell, level] : support) {
            const XY at{cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16};
            lowerPlan->raised.push_back(at);
            lowerPlan->bearing.push_back(at);
        }
#if RMG_DEV
        if (GetEnvironmentVariableA("RMG_CAPTURE_RELIEF_STAGES", nullptr, 0)) {
            const auto path = outputDir_ + L"relief-fall-" + std::to_wstring(site.x) + L"-" + std::to_wstring(site.y)
                + L"-" + std::to_wstring(config_.mapRngSeed) + L".txt";
            std::ofstream trace(path.c_str());
            trace << "draft " << attempt << " 1 " << high << '\n';
            for (const auto& [x, y] : plan.upstream) trace << "water " << x << ' ' << y << '\n';
            for (const auto& [x, y] : plan.raised) trace << "bearing " << x << ' ' << y << '\n';
            for (const auto& [cell, level] : grade) if (cell->Level != level)
                trace << "extension " << (cell->MapCoords & 0xffff) << ' '
                    << (static_cast<uint32_t>(cell->MapCoords) >> 16) << '\n';
        }
#endif
        for (const auto& [cell, level] : grade) {
            if (cell->Level == high) continue;
            cell->Level = level;
            plan.raised.emplace_back(cell->MapCoords & 0xffff, static_cast<uint32_t>(cell->MapCoords) >> 16);
        }
        std::sort(plan.raised.begin(), plan.raised.end());
        DiagLog("WATERFALL-HIGHLAND origin=%d,%d target=%d limit=%d capacity=%d required=%zu added=%zu shared=%zu support=%zu",
            site.x, site.y, dryGoal, areaLimit, availableLand, required, plan.raised.size() - required, merged.size(), support.size());
        return;
    }
}

void RandomMapGenerator::ProtectRiverFallHighland(const RiverFallPlan& plan)
{
    const int side = size_.workSide;
    if (waterfallApron_.empty()) waterfallApron_.resize(static_cast<size_t>(side)*side,0);
    const auto reserve = [&](XY at) { waterfallApron_[at.first+side*at.second] = 1; };
    for (const auto at : plan.bearing) reserve(at);
    // The dry enlargement is a planned landform, with the same editable
    // toe and rim as another plateau. Protect its interior and the full
    // engineering footprint so native repairs can close the outer edge.
    for (const auto at : plan.raised) {
        const auto* cell = GetCellAt(at.first,at.second);
        if (!cell || cell->Level != plan.low+4) continue;
        bool interior = true;
        for (int dy = -2; dy <= 2 && interior; ++dy) for (int dx = -2; dx <= 2; ++dx) {
            const auto* nearCell = GetCellAt(at.first+dx,at.second+dy);
            if (!nearCell || nearCell->Level < cell->Level) { interior = false; break; }
        }
        if (interior) reserve(at);
    }
}

std::vector<MapGenConnections::XY> RandomMapGenerator::PlanRiverFallShoulders(
    const RiverFallSite& site, int low, uint32_t salt)
{
    const bool acrossX = site.family >= 2;
    const bool front = site.family % 2 == 0;
    constexpr XY neighbors[] = {{1,0},{0,1},{-1,0},{0,-1}};
    const auto point = [&](int across, int downstream) {
        const int along = front ? 2 + downstream : -downstream;
        return XY{site.x + (acrossX ? across : along), site.y + (acrossX ? along : across)};
    };
    const auto dryGround = [&](const MapCell* cell) {
        return cell && !cell->SlopeIndex && cell->OverlayTypeIndex < 0
            && !(cell->AltFlags & AltCellFlags_ContainsBuilding)
            && (IsPlaceholderTile(cell) || IsGreenGroundTile(cell));
    };
    const auto highGround = [&](XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return dryGround(cell) && cell->Level == low + 4;
    };
    const auto fits = [&](XY at) {
        const auto [x,y] = at;
        const auto* cell = GetCellAt(x,y);
        if (!dryGround(cell) || cell->Level != low
            || !IsWithinUsableArea({static_cast<int16_t>(x),static_cast<int16_t>(y)}, true)
            || (!decorativeTerrain_.empty() && (decorativeTerrain_[x + size_.workSide*y] & 8))) return false;
        // Reserve the whole toe of the dry wall and the beach beyond it.
        // At a two-storey bank there must also be room for the lower foot.
        constexpr int room = MapGenControls::WaterfallBankClearance;
        for (int dy = -room; dy <= room; ++dy) for (int dx = -room; dx <= room; ++dx) {
            const int px = x+dx, py = y+dy;
            const auto* neighbor = GetCellAt(px,py);
            if (!neighbor || neighbor->Level < low
                || (neighbor->Level == low && (IsWaterTile(neighbor) || IsShoreTile(neighbor)))) return false;
            // The mouth's dry toe can use the next two cells beyond its
            // authored apron. Keep the extension out of that fit window.
            if (std::abs(dx) < room && std::abs(dy) < room && neighbor->Level == low
                && !decorativeTerrain_.empty() && (decorativeTerrain_[px + size_.workSide*py] & 8)) return false;
        }
        return true;
    };
    const int board = (std::min)(size_.mapWidth, size_.mapHeight);
    const uint32_t rank = CoordHash(site.x, site.y, salt ^ 0xF41A6u);
    struct Shoulder {
        std::vector<XY> cells;
        int forward = 0;
        bool right = false;
    };
    std::array<Shoulder,2> shoulders;
    for (int bank = 0; bank < 2; ++bank) {
        const bool right = ((rank + bank) & 1) != 0;
        const int bankSign = right ? 1 : -1;
        const int rim = right ? site.width - 1 : 0;
        const auto grain = CoordHash(bankSign, site.family, rank);
        const int reach = (std::min)(board / 5, 14 + static_cast<int>(grain % 19));
        if (reach < 10) continue;
        const int width = 9 + static_cast<int>((grain >> 13) % 11);
        const MapGenLandformOutline::BankProfile outline(grain,config_.CliffWave());
        constexpr int first = -14;
        int shore = 0;
        std::map<XY,int> candidates;
        for (int d = first; d <= reach; ++d) {
            if (d >= 3) {
                // Follow the near bank at the lower datum. A bounded
                // search stops another channel from pulling the shelf away.
                const auto wetAt = [&](int lane) {
                    const auto [x,y] = point(rim + bankSign*lane,d);
                    const auto* cell = GetCellAt(x,y);
                    return cell && cell->Level == low && IsRiverFallWater(cell);
                };
                constexpr int probe = 5;
                int edge = shore;
                while (edge > shore-probe && !wetAt(edge)) --edge;
                if (wetAt(edge)) {
                    while (edge < shore+probe && wetAt(edge+1)) ++edge;
                    shore = std::clamp(edge,shore-2,shore+2);
                }
            }
            // The inner face turns along the lower bank. Coherent noise
            // shapes the outer face independently of the river.
            constexpr int toe = MapGenControls::WaterfallBankClearance + 1;
            const int inner = (std::max)(d < 6 ? toe+2 : 2,shore+toe);
            const double advance = static_cast<double>(d-first)/(reach-first+1);
            const double uneven = MapGenLandformOutline::BankNoise(d/10.0,.63,grain ^ 0x5E17u,config_.CliffWave());
            const int breadth = static_cast<int>(std::lround(5*(1-advance)
                + (width+7*uneven)*outline.At(advance)));
            for (int u = inner; u < inner + breadth; ++u) {
                const auto at = point(rim + bankSign*u,d);
                if (fits(at)) candidates.emplace(at,d);
            }
        }
        const auto covered = [&](XY at) { return candidates.count(at) || highGround(at); };
        std::vector<XY> connected;
        std::set<XY> open;
        for (const auto& [at,d] : candidates) {
            const auto [x,y] = at;
            bool backed = false;
            for (int dx : {-1,1}) for (int dy : {-1,1})
                backed |= covered({x+dx,y}) && covered({x,y+dy}) && covered({x+dx,y+dy});
            if (!backed) continue;
            const bool attached = std::any_of(std::begin(neighbors), std::end(neighbors), [&](XY step) {
                return highGround({x+step.first,y+step.second});
            });
            if (attached) connected.push_back(at);
            else open.insert(at);
        }
        int forward = 0;
        for (size_t i = 0; i < connected.size(); ++i) {
            const auto [x,y] = connected[i];
            forward = (std::max)(forward,candidates.at(connected[i]));
            for (const auto [dx,dy] : neighbors) {
                const XY at{x+dx,y+dy};
                if (open.erase(at)) connected.push_back(at);
            }
        }
        if (forward < 6 || connected.size() < 30) continue;
        std::vector<std::pair<MapCell*,int>> footprint;
        for (const auto& at : connected)
            footprint.emplace_back(GetCellAt(at.first,at.second),low+4);
        if (!RepairCliffLayout(footprint)) continue;
        // Filling a re-entrant corner must leave the same water and cap
        // clearance as the original contour.
        if (std::any_of(footprint.begin()+connected.size(),footprint.end(),[&](const auto& edit) {
            const auto packed = static_cast<uint32_t>(edit.first->MapCoords);
            return !fits({packed & 0xffff,packed >> 16});
        })) continue;
        auto& shoulder = shoulders[bank];
        shoulder.forward = forward;
        shoulder.right = right;
        for (const auto& edit : footprint) {
            const auto packed = static_cast<uint32_t>(edit.first->MapCoords);
            shoulder.cells.emplace_back(packed & 0xffff, packed >> 16);
        }
    }
    // Both banks have independent footprints. Clear room on one side
    // should still produce a shoulder when the other is boxed in by water.
    const bool bothBanks = (rank >> 4) % 4 != 0;
    const auto score = [](const Shoulder& bank) { return bank.cells.size() + 4 * bank.forward; };
    if (!bothBanks && score(shoulders[0]) < score(shoulders[1])) std::swap(shoulders[0],shoulders[1]);
    std::vector<XY> apron;
    for (size_t i = 0; i < (bothBanks ? 2u : 1u); ++i) {
        const auto& bank = shoulders[i];
        if (bank.cells.empty()) continue;
        apron.insert(apron.end(),bank.cells.begin(),bank.cells.end());
        DiagLog("WATERFALL-SHOULDER origin=%d,%d bank=%d downstream=%d dry=%zu",
            site.x,site.y,bank.right,bank.forward,bank.cells.size());
    }
    return apron;
}

// The native mouth leaves green dry filler beside its cap ports. Give
// the ordinary cliff pass the bare foot and the correct high-side row.
void RandomMapGenerator::PrepareRiverFallCliffFeet(const RiverFallSite& site, int datum,
    std::set<XY>& cliffBeds)
{
    constexpr XY adjacent[] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};
    const auto mouthApron = [&](XY at) {
        return !decorativeTerrain_.empty() && (decorativeTerrain_[at.first + size_.workSide * at.second] & 8);
    };
    const auto dryApronCell = [&](XY at, int level) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell && cell->Level == level && !cell->SlopeIndex && cell->OverlayTypeIndex < 0
            && !(cell->AltFlags & AltCellFlags_ContainsBuilding)
            && (IsPlaceholderTile(cell) || IsGreenGroundTile(cell));
    };
    const bool acrossX = site.family >= 2;
    const auto point = [&](int across, int along) {
        return XY{site.x + (acrossX ? across : along), site.y + (acrossX ? along : across)};
    };
    for (const int slot : {1, 4}) {
        // Align the dry filler with the cap's real cliff port. The
        // provisional mouth cut can put the first dry foot one row too
        // far downriver, leaving two walls that meet without a match.
        const auto port = MapGenConnections::WaterfallCliffEnd(site.family, slot);
        const auto cap = point((acrossX ? slot == 1 : slot == 4) ? 0 : site.width - 2, 0);
        const auto step = adjacent[port.dir];
        const int highSign = port.side == 1 ? -1 : 1;
        const XY high{port.dir % 2 ? 0 : highSign, port.dir % 2 ? highSign : 0};
        for (int distance = 1; distance <= 2; ++distance) {
            const XY at{cap.first + port.x + step.first * distance, cap.second + port.y + step.second * distance};
            const XY crest{at.first + high.first, at.second + high.second};
            const XY toe{at.first - high.first, at.second - high.second};
            const auto* center = GetCellAt(at.first, at.second);
            if (!center || !IsGreenGroundTile(center) || !mouthApron(at)
                || !dryApronCell(at, datum + 4) || !dryApronCell(crest, datum + 4)
                || !dryApronCell(toe, datum)) break;
            GetCellAt(at.first, at.second)->Level = datum;
            cliffBeds.insert(at);
            const auto* ground = GetCellAt(toe.first, toe.second);
            if (IsGreenGroundTile(ground) && mouthApron(toe)) cliffBeds.insert(toe);
        }
    }
    for (int across = -3; across < site.width + 3; ++across) {
        for (int along = -2; along <= 5; ++along) {
            const XY at = point(across, along);
            const auto* cell = GetCellAt(at.first, at.second);
            if (!cell || !mouthApron(at) || !IsGreenGroundTile(cell)) continue;
            const bool needsFoot = std::any_of(std::begin(adjacent), std::end(adjacent), [&](XY offset) {
                const XY next{at.first + offset.first, at.second + offset.second};
                const auto* high = GetCellAt(next.first, next.second);
                return high && high->Level == cell->Level + 4 && mouthApron(next) && IsGreenGroundTile(high);
            });
            if (!needsFoot) continue;
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                const XY floor{at.first + dx, at.second + dy};
                const auto* filler = GetCellAt(floor.first, floor.second);
                if (filler && mouthApron(floor) && IsGreenGroundTile(filler)
                    && (filler->Level == cell->Level || filler->Level == cell->Level + 4))
                    cliffBeds.insert(floor);
            }
        }
    }
}

bool RandomMapGenerator::BuildRiverFallChain(const RiverFallSite& upper, const RiverFallSite& lower,
    uint32_t salt, bool longReach, const RiverCourse* plannedCourse)
{
    using MapGenConnections::XY;
    if (std::abs(upper.x - lower.x) + std::abs(upper.y - lower.y) < 22) return false;
    RiverFallPlan head, foot;
    if (!PlanRiverFall(upper, head, nullptr, longReach) || !PlanRiverFall(lower, foot, nullptr, longReach)
        || head.low != foot.low || foot.low + 8 > kMaxTerrainLevel) return false;
    if (!std::includes(foot.upstream.begin(), foot.upstream.end(), head.upstream.begin(), head.upstream.end())
        || !std::binary_search(foot.upstream.begin(), foot.upstream.end(), head.outlet)
        || std::binary_search(head.upstream.begin(), head.upstream.end(), foot.inlet)) return false;

    // Reserve the upper mouth's bearing surface on the middle plane before
    // the lower mouth is stamped. Leave space for the next four-level
    // cliff's dry footprint.
    std::set<XY> middlePlane(foot.raised.begin(), foot.raised.end());
    const auto onLowerMouth = [&](XY at) {
        const int cross = lower.family >= 2 ? at.first - lower.x : at.second - lower.y;
        const int along = lower.family >= 2 ? at.second - lower.y : at.first - lower.x;
        return cross >= -4 && cross < lower.width + 4 && std::abs(along) <= 7;
    };
    for (const auto& at : head.raised) for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) {
        const XY support{at.first + dx, at.second + dy};
        if (middlePlane.count(support) || onLowerMouth(support)) continue;
        const auto* cell = GetCellAt(support.first, support.second);
        if (!cell || cell->Level != foot.low || cell->SlopeIndex || cell->OverlayTypeIndex >= 0
            || (cell->AltFlags & AltCellFlags_ContainsBuilding)
            || (!IsPlaceholderTile(cell) && !IsGreenGroundTile(cell))) continue;
        bool clear = true;
        for (int y = -2; y <= 2 && clear; ++y) for (int x = -2; x <= 2; ++x) {
            const XY next{support.first + x, support.second + y};
            const auto* other = GetCellAt(next.first, next.second);
            if (other && (IsWaterTile(other) || IsShoreTile(other)) && !middlePlane.count(next)) {
                clear = false;
                break;
            }
        }
        if (clear) middlePlane.insert(support);
    }
    // The upper native image also owns a flat join on its *lower*
    // side. The crest plan excludes that ground by design, so preserve
    // the full site survey rectangle separately on the middle plane.
    const bool upperAcrossX = upper.family >= 2;
    const int upperDepth = upper.family % 2 == 0 ? 4 : 2;
    for (int v = -3; v < upperDepth + 3; ++v) for (int u = -3; u < upper.width + 3; ++u) {
        const XY at{upper.x + (upperAcrossX ? u : v), upper.y + (upperAcrossX ? v : u)};
        if (middlePlane.count(at) || onLowerMouth(at)) continue;
        const auto* cell = GetCellAt(at.first, at.second);
        if (cell && (IsPlaceholderTile(cell) || IsGreenGroundTile(cell))) middlePlane.insert(at);
    }
    foot.raised.assign(middlePlane.begin(), middlePlane.end());
    struct Saved { MapCell* live; MapCell cell; WorkCell work; };
    std::vector<Saved> saved;
    CellIterator capture;
    capture.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (auto* cell = capture.Next()) {
        const int x = cell->MapCoords & 0xffff, y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        saved.push_back({cell, *cell, WorkAt(x, y)});
    }
    const auto oldDecoration = decorativeTerrain_;
    const auto oldApron = waterfallApron_;
    const auto restore = [&]() {
        for (const auto& prior : saved) {
            *prior.live = prior.cell;
            const int x = prior.cell.MapCoords & 0xffff, y = static_cast<uint32_t>(prior.cell.MapCoords) >> 16;
            WorkAt(x, y) = prior.work;
        }
        decorativeTerrain_ = oldDecoration;
        waterfallApron_ = oldApron;
    };
    RiverFallDivider headDivider{}, footDivider{};
    const auto stamp = [&](const RiverFallSite& site, const RiverFallPlan& plan, RiverFallDivider& divider) {
        for (const auto& xy : plan.raised) GetCellAt(xy.first, xy.second)->Level = plan.low + 4;
        return BuildRiverFallMouth(site, plan.low, &divider);
    };
    // Lower lift establishes the middle plane. Requalify the upper site at
    // its new datum before committing its complete shore and mouth frames.
    if (!stamp(lower, foot, footDivider)) {
        DiagLog("WATERFALL-CHAIN rejected lower mouth at=%d,%d", lower.x, lower.y);
        restore();
        return false;
    }
    ExtendRiverFallHighland(lower, foot, plannedCourse, salt);
    if (!PlanRiverFall(upper, head, nullptr, longReach) || head.low != foot.low + 4) {
        DiagLog("WATERFALL-CHAIN rejected upper shelf at=%d,%d", upper.x, upper.y);
        restore();
        return false;
    }
    if (!stamp(upper,head,headDivider)) {
        DiagLog("WATERFALL-CHAIN rejected upper mouth at=%d,%d",upper.x,upper.y);
        restore();
        return false;
    }
    const auto upperBearing = head.raised;
    ExtendRiverFallHighland(upper, head, plannedCourse, salt, &lower, &foot);

    const auto dryApronCell = [&](XY at, int level) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell && cell->Level == level && !cell->SlopeIndex && cell->OverlayTypeIndex < 0
            && !(cell->AltFlags & AltCellFlags_ContainsBuilding)
            && (IsPlaceholderTile(cell) || IsGreenGroundTile(cell));
    };
    const auto lowerShoreWithin = [&](XY at, int low, int radius) {
        for (int dy = -radius; dy <= radius; ++dy)
            for (int dx = -radius; dx <= radius; ++dx) {
                const auto* cell = GetCellAt(at.first + dx, at.second + dy);
                if (cell && cell->Level <= low && (IsWaterTile(cell) || IsShoreTile(cell)))
                    return true;
            }
        return false;
    };
    constexpr int bankRoom = MapGenControls::WaterfallBankClearance;
    constexpr int twoTierRoom = 2 * (bankRoom + 1);
    // A separate low shoreline needs both walls and their dry landings.
    // Count the full shore frames. Moving optional dry banks cannot close
    // both walls once their required space overlaps between fixed shores.
    for (const auto& at : head.raised) {
        const auto* cell = GetCellAt(at.first, at.second);
        if (cell->Level == head.low + 4 && (IsShoreTile(cell) || IsWaterTile(cell))
            && lowerShoreWithin(at, foot.low, twoTierRoom)) {
            DiagLog("WATERFALL-CHAIN rejected crowded shore at=%d,%d", at.first, at.second);
            restore();
            return false;
        }
    }
    std::set<XY> upperRim(head.raised.begin(), head.raised.end());

    // The upper wall consumes up to two cells below its crest, and the
    // middle terrace needs its own crest plus a flat cell before that wall.
    // Extend the middle plane on dry land while both mouth footprints are
    // fixed. Using the upper reach itself as the lower bank leaves no shelf.
    constexpr int shelfWidth = 4;
    std::set<XY> middleShelf;
    for (const auto& at : upperBearing) {
        if (GetCellAt(at.first, at.second)->Level != head.low + 4) continue;
        for (int dy = -shelfWidth; dy <= shelfWidth; ++dy) for (int dx = -shelfWidth; dx <= shelfWidth; ++dx) {
            const XY cellAt{at.first + dx, at.second + dy};
            if (!dryApronCell(cellAt, foot.low)) continue;
            const int lowerX = cellAt.first - lower.x, lowerY = cellAt.second - lower.y;
            const int cross = lower.family >= 2 ? lowerX : lowerY;
            const int along = lower.family >= 2 ? lowerY : lowerX;
            if (cross >= -6 && cross < lower.width + 6 && std::abs(along) <= 8) continue;
            middleShelf.insert(cellAt);
        }
    }
    // The middle shelf can widen towards a different, lower branch. Its
    // cliff still needs the same dry space as a bank beside either mouth.
    for (auto it = middleShelf.begin(); it != middleShelf.end();) {
        if (lowerShoreWithin(*it, foot.low, bankRoom)) {
            it = middleShelf.erase(it);
            continue;
        }
        GetCellAt(it->first, it->second)->Level = foot.low + 4;
        ++it;
    }

    const auto mouthApron = [&](XY at) {
        return !decorativeTerrain_.empty() && (decorativeTerrain_[at.first + size_.workSide * at.second] & 8);
    };
    // Where the lower bank has already clipped the middle shelf, keep the
    // optional dry crest two cells back. The two cliff faces need separate
    // feet. The raised water and the fitted waterfall mouths stay in place.
    for (const auto at : upperRim) {
        if (!dryApronCell(at, head.low + 4) || mouthApron(at)) continue;
        bool nearLowFloor = false;
        for (int dy = -2; dy <= 2 && !nearLowFloor; ++dy) for (int dx = -2; dx <= 2; ++dx) {
            const auto* c = GetCellAt(at.first + dx, at.second + dy);
            if (c && c->Level == foot.low) { nearLowFloor = true; break; }
        }
        if (nearLowFloor) GetCellAt(at.first, at.second)->Level = head.low;
    }
    // The mouths already fix their bearing rows. Commit the planned dry
    // branches to the same early height field before any outer cliff pieces
    // or routes are fitted around it.
    for (const auto& at : PlanRiverFallShoulders(lower, foot.low, salt)) {
        GetCellAt(at.first,at.second)->Level = foot.low + 4;
        middleShelf.insert(at);
    }
    for (const auto& at : PlanRiverFallShoulders(upper, head.low, salt)) {
        GetCellAt(at.first,at.second)->Level = head.low + 4;
        upperRim.insert(at);
    }
    const auto wetReach = [&](XY start, int level) {
        const auto* cell = GetCellAt(start.first, start.second);
        if (!IsRiverFallWater(cell) || (level >= 0 && cell->Level != level)) return std::set<XY>{};
        const int dx[4] = {0, 1, 0, -1}, dy[4] = {-1, 0, 1, 0};
        std::set<XY> reached{start};
        std::vector<XY> pending{start};
        for (size_t i = 0; i < pending.size(); ++i) for (int dir = 0; dir < 4; ++dir) {
            const XY at{pending[i].first + dx[dir], pending[i].second + dy[dir]};
            const auto* next = GetCellAt(at.first, at.second);
            if (IsRiverFallWater(next) && (level < 0 || next->Level == level) && reached.insert(at).second)
                pending.push_back(at);
        }
        return reached;
    };
    const auto middle = wetReach(head.outlet, foot.low + 4);
    const auto withoutMouths = wetReach(head.outlet, -1);
    const auto upperWater = wetReach(head.inlet, foot.low + 8);
    const auto lowerWater = wetReach(foot.outlet, foot.low);
    if (middle.size() < 18 || !middle.count(foot.inlet) || upperWater.empty() || lowerWater.empty()
        || withoutMouths.count(head.inlet) || withoutMouths.count(foot.outlet)
        || wetReach(head.inlet, -1).count(foot.outlet)) {
        restore();
        return false;
    }

    std::set<XY> cliffBeds;
    PrepareRiverFallCliffFeet(upper, head.low, cliffBeds);
    PrepareRiverFallCliffFeet(lower, foot.low, cliffBeds);
    for (const auto at : cliffBeds) GetCellAt(at.first, at.second)->IsoTileTypeIndex = 0;
    if (!cliffBeds.empty()) DiagLog("WATERFALL-CHAIN bare cliff footing cells=%zu", cliffBeds.size());

    ProtectRiverFallHighland(foot);
    ProtectRiverFallHighland(head);
    for (const auto& at : middleShelf)
        waterfallApron_[at.first + size_.workSide * at.second] = 1;
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    riverFallWitness_ = RiverFallWitness{upper, lower, head.inlet, head.outlet, foot.inlet, foot.outlet,
        foot.low, headDivider, footDivider};
    DiagLog("WATERFALL-CHAIN upper=%d,%d lower=%d,%d low=%d middle=%zu",
        upper.x, upper.y, lower.x, lower.y, foot.low, middle.size());
    DiagLog("WATERFALL-CHAIN upper-rim=%zu middle-shelf=%zu", upperRim.size() - head.raised.size(), middleShelf.size());
    return true;
}

int RandomMapGenerator::AddRiverWaterfalls()
{
    using MapGenConnections::XY;
    if (!cellSlots_ || !workCells_ || !MapGenControls::AllowsWaterfalls(globalOptions_.cliffDensity)
        || waterAmount_ <= 20) return 0;
    const uint32_t salt = CoordHash(config_.mapRngSeed, globalOptions_.seed04C, 0xFA115u);
    const bool allowStraightFalls = random25Flag_ || salt % 100 < 35;
    ResetPreviewState();
    const int side = size_.workSide;
    std::vector<RiverFallSite> candidates;
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto*c=it.Next()) {
        const int slot=c->IsoTileTypeIndex-shorePieces_+1;
        const bool horizontal=slot>=9 && slot<=12;
        if(!horizontal && !(slot>=1 && slot<=4))continue;
        if(c->Height!=0)continue;
        const int x=c->MapCoords&0xFFFF,y=static_cast<uint32_t>(c->MapCoords)>>16;
        for (int width = 4; width <= MaxRiverFallWidth; ++width) {
            const auto*end=GetCellAt(x+(horizontal?width-2:0),y+(horizontal?0:width-2));if(!end)break;
            const int other=end->IsoTileTypeIndex-shorePieces_+1;
            if(!(horizontal?other>=25 && other<=28:other>=17 && other<=20))continue;
            for(int direction=0;direction<2;++direction) {
                const int family=(horizontal?2:0)+direction;
                candidates.push_back({x,y,width,family,CoordHash(x+family,y,salt)});
            }
            break;
        }
    }
    std::sort(candidates.begin(),candidates.end(),[](const RiverFallSite& a,const RiverFallSite& b){return a.rank<b.rank;});
    const size_t noCourse = riverCourses_.size();
    std::vector<size_t> alignedCourse(candidates.size(), noCourse);
    std::vector<double> courseProgress(candidates.size());
    std::vector<double> courseTarget(riverCourses_.size());
    std::vector<double> courseLength(riverCourses_.size());
    const double longCourseMinimum = (std::max)(105.0,.80*(std::min)(size_.mapWidth,size_.mapHeight));
    struct Chain {
        size_t upper, lower;
        double headProgress, footProgress;
        bool turns;
        double score;
        unsigned rank;
        bool longReach = false;
    };
    std::vector<std::vector<Chain>> riverPairs(riverCourses_.size());
    std::map<std::tuple<size_t, size_t, bool>, RiverFallPlan> plans;
    const auto prepare = [&](size_t site, size_t river, bool longReach = false) -> const RiverFallPlan& {
        const auto key = std::make_tuple(site, river, longReach);
        const auto previous = plans.find(key);
        if (previous != plans.end()) return previous->second;
        RiverFallPlan plan;
        const auto* course = &riverCourses_[river];
        if (!PlanRiverFall(candidates[site], plan, course, longReach)) plan.upstream.clear();
        return plans.emplace(key, std::move(plan)).first->second;
    };
    // The course orders both single and multiple falls. A geometrically
    // valid neck can otherwise raise the river's downstream dead end.
    for (size_t river = 0; river < riverCourses_.size(); ++river) {
        const auto& recorded = riverCourses_[river];
        const auto& course = recorded.stations;
        if (recorded.outlet.at.first < 0) {
            DiagLog("WATERFALL river=%zu skipped: no downstream outlet", river);
            continue;
        }
        struct Mouth { size_t station; size_t site; };
        std::vector<Mouth> mouths;
        std::set<std::pair<size_t, int>> offered;
        if (course.size() < 9) continue;
        const auto traveled = RiverDistance(course);
        if (traveled.back() <= 0) continue;
        courseLength[river] = traveled.back();
        const auto progress = [&](size_t station) { return traveled[station] / traveled.back(); };
        const auto profile = CoordHash(static_cast<int>(river), static_cast<int>(course.size()), salt);
        // Sample a landing along the actual river, including the far end
        // of the eligible two-thirds. A long winding river is not capped
        // by the straight-line width of the map.
        const double target = (profile & 3) == 0 ? LastFallProgress
            : .35 + ((profile >> 12) % 31) / 100.0;
        courseTarget[river] = target;
        for (size_t candidate = 0; candidate < candidates.size(); ++candidate) {
            const auto& site = candidates[candidate];
            const bool horizontal = site.family >= 2;
            const bool front = (site.family % 2) == 0;
            const int u = site.width / 2;
            const XY center{site.x + (horizontal ? u : 0), site.y + (horizontal ? 0 : u)};
            size_t station = 0;
            int nearest = 5;
            for (size_t i = 4; i + 4 < course.size(); ++i) {
                const int distance = std::abs(course[i].first - center.first) + std::abs(course[i].second - center.second);
                if (distance >= nearest) continue;
                station = i;
                nearest = distance;
            }
            if (nearest > 2) continue;
            const int along = horizontal ? course[station + 4].second - course[station - 4].second
                                         : course[station + 4].first - course[station - 4].first;
            if (front ? along < 4 : along > -4) continue;
            if (progress(station) > LastFallProgress) continue;
            if (alignedCourse[candidate] == noCourse) {
                alignedCourse[candidate] = river;
                courseProgress[candidate] = progress(station);
            }
            if (offered.emplace(station, site.family).second) mouths.push_back({station, candidate});
        }
        if (baseLevel_ > kMaxTerrainLevel - 8) continue;
        auto& pairs = riverPairs[river];
        for (const auto& lower : mouths) {
            for (const auto& upper : mouths) {
                const auto& head = candidates[upper.site];
                const auto& foot = candidates[lower.site];
                const bool turns = (head.family >= 2) != (foot.family >= 2);
                if (!turns && !allowStraightFalls) continue;
                if (lower.station < upper.station + (turns ? 24 : 28)
                    || std::abs(head.x - foot.x) + std::abs(head.y - foot.y) < 22) continue;
                const auto rank = CoordHash(head.rank, foot.rank, salt);
                const double headProgress = progress(upper.station);
                const double footProgress = progress(lower.station);
                const double score = std::abs(footProgress-target) + .38 * std::abs(headProgress-target*.63)
                    + (turns ? 0 : .055);
                pairs.push_back({upper.site,lower.site,headProgress,footProgress,turns,score,rank});
            }
        }
        std::stable_sort(pairs.begin(), pairs.end(), [](const Chain& a, const Chain& b) {
            return a.turns != b.turns ? a.turns : a.rank < b.rank;
        });
        // Offer separated downstream reaches before the normal ranked
        // search. Two almost identical necks don't both take this priority.
        size_t promoted = 0;
        for (; promoted < 3 && promoted < pairs.size(); ++promoted) {
            auto best = pairs.end();
            for (auto candidate = pairs.begin()+promoted; candidate != pairs.end(); ++candidate) {
                if (candidate->footProgress < .39) continue;
                if (std::any_of(pairs.begin(),pairs.begin()+promoted,[&](const Chain& prior) {
                    return std::abs(candidate->footProgress-prior.footProgress)*traveled.back() < 12
                        && std::abs(candidate->headProgress-prior.headProgress)*traveled.back() < 23;
                })) continue;
                if (best == pairs.end() || std::tie(candidate->score,candidate->rank) < std::tie(best->score,best->rank))
                    best = candidate;
            }
            if (best == pairs.end()) break;
            best->longReach = true;
            std::rotate(pairs.begin()+promoted,best,best+1);
        }
        DiagLog("WATERFALL-SURVEY river=%zu stations=%zu mouths=%zu downstream-pairs=%zu target=%.3f",
            river,course.size(),mouths.size(),promoted,target);
    }
    const auto placeChains = [&](bool downstream, bool longCourse) {
        for (size_t river = 0; river < riverPairs.size(); ++river) {
            // Two stacked shelves need a separate island-coast wall proof;
            // offer a single mouth until that proof is available.
            if (riverCourses_[river].islandSource) continue;
            if (downstream && longCourse != (courseLength[river] >= longCourseMinimum)) continue;
            const bool extend = downstream && longCourse;
            const auto& pairs = riverPairs[river];
            int tried = 0;
            for (const auto& pair : pairs) {
                if (pair.longReach != downstream) continue;
                const auto& lower = prepare(pair.lower,river,extend);
                if (lower.upstream.empty()) continue;
                const auto& upper = prepare(pair.upper,river,extend);
                if (upper.upstream.empty() || upper.low != lower.low
                    || !std::includes(lower.upstream.begin(),lower.upstream.end(),upper.upstream.begin(),upper.upstream.end())
                    || !std::binary_search(lower.upstream.begin(),lower.upstream.end(),upper.outlet)
                    || std::binary_search(upper.upstream.begin(),upper.upstream.end(),lower.inlet)) continue;
                if (++tried > 8) break;
                if (!BuildRiverFallChain(candidates[pair.upper],candidates[pair.lower],salt,extend,&riverCourses_[river])) continue;
                DiagLog("WATERFALL-COURSE river=%zu upper=%.3f lower=%.3f target=%.3f length=%.1f lower-cells=%.1f",
                    river,pair.headProgress,pair.footProgress,courseTarget[river],courseLength[river],pair.footProgress*courseLength[river]);
                return true;
            }
            if (!pairs.empty()) DiagLog("WATERFALL-PAIR river=%zu downstream=%d candidates=%zu sites=%zu tried=%d",
                river,downstream,pairs.size(),plans.size(),tried);
        }
        return false;
    };
    if (placeChains(true,true)) return 2;
    std::vector<CellStruct> origins;
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto*c=it.Next())if(!c->Height)for(int family=0;family<4;++family)
        if(c->IsoTileTypeIndex==waterFamily4Base_[family])origins.push_back({static_cast<int16_t>(c->MapCoords&0xFFFF),static_cast<int16_t>(static_cast<uint32_t>(c->MapCoords)>>16)});
    const int existing=static_cast<int>(origins.size());int made=existing,lifted=0;
    const int quota=(std::min)(2,1+size_.mapWidth*size_.mapHeight/20000);
    std::vector<size_t> singles;
    for (size_t site = 0; site < candidates.size(); ++site)
        if (alignedCourse[site] != noCourse) singles.push_back(site);
    std::stable_sort(singles.begin(),singles.end(),[&](size_t a,size_t b) {
        const auto priority = [&](size_t index) {
            const double at = courseProgress[index];
            return std::make_tuple(at < .39, at < .39 ? 0.0 : std::abs(at-courseTarget[alignedCourse[index]]),
                candidates[index].rank);
        };
        return priority(a) < priority(b);
    });
    const auto placeSingle = [&](size_t site, bool extend) {
        const auto& candidate = candidates[site];
        const int x = candidate.x, y = candidate.y;
        if (std::any_of(origins.begin(), origins.end(), [&](const CellStruct& old) {
            return std::abs(old.X - x) + std::abs(old.Y - y) < 45;
        })) return false;
        // Once a fall changes the common datum, subsequent sites must be
        // prepared against the new shore and water layout.
        auto plan = prepare(site,alignedCourse[site],extend);
        if (plan.upstream.empty()) return false;
        ++lifted;
        const auto& course=riverCourses_[alignedCourse[site]];
        const int low = plan.low;
        std::vector<std::pair<MapCell*,MapCell>> old;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);while(auto*c=it.Next())old.emplace_back(c,*c);
        const std::vector<WorkCell> oldWork(workCells_,workCells_+side*side);const auto oldMarks=decorativeTerrain_;
        const auto restore=[&](){for(const auto&p:old)*p.first=p.second;std::copy(oldWork.begin(),oldWork.end(),workCells_);decorativeTerrain_=oldMarks;};
        for(const auto& xy:plan.raised) GetCellAt(xy.first,xy.second)->Level=low+4;
        if (!BuildRiverFallMouth(candidate,low)) {
            DiagLog("WATERFALL-SINGLE origin=%d,%d rejected=mouth",x,y);
            restore(); return false;
        }
        // The rest of the upstream apron obeys normal coastal clearance. Only
        // the assembled, verified waterfall joins can meet a lower shore.
        bool valid = true;
        for(const auto&xy:plan.raised) {
            const auto*c=GetCellAt(xy.first,xy.second);
            if(!c || c->Level!=low+4 || IsWaterTile(c) || IsShoreTile(c) || IsCliffFamilyTile(c)
                || (!decorativeTerrain_.empty() && (decorativeTerrain_[xy.first+side*xy.second]&8)))continue;
            constexpr int room = MapGenControls::WaterfallBankClearance;
            for (int yy = -room; yy <= room && valid; ++yy) for (int xx = -room; xx <= room; ++xx) {
                const auto* n = GetCellAt(xy.first+xx,xy.second+yy);
                if(n && (IsWaterTile(n) || IsShoreTile(n)) && n->Level<c->Level){valid=false;break;}
            }
            if(!valid)break;
        }
        if(!valid){DiagLog("WATERFALL-SINGLE origin=%d,%d rejected=bank-clearance",x,y);restore();return false;}
        ExtendRiverFallHighland(candidate, plan, &course, salt);
        ProtectRiverFallHighland(plan);
        for (const auto& at : PlanRiverFallShoulders(candidate, low, salt)) {
            GetCellAt(at.first,at.second)->Level = low + 4;
            waterfallApron_[at.first + side * at.second] = 1;
        }
        std::set<XY> cliffBeds;
        PrepareRiverFallCliffFeet(candidate, low, cliffBeds);
        for (const auto at : cliffBeds) GetCellAt(at.first, at.second)->IsoTileTypeIndex = 0;
        origins.push_back({static_cast<int16_t>(x),static_cast<int16_t>(y)});++made;
        [[maybe_unused]] const size_t river = alignedCourse[site];
        DiagLog("WATERFALL-COURSE river=%zu single=%.3f target=%.3f length=%.1f lower-cells=%.1f",river,
            courseProgress[site],courseTarget[river],courseLength[river],courseProgress[site]*courseLength[river]);
        plans.clear();
        return true;
    };
    // A single mouth near the end of the eligible reach can lift an entire
    // main reach. Only give it priority over a complete chain if it reaches
    // the last part of the two-thirds window. Shorter sites still enter the
    // ordinary selection below.
    constexpr double lateSingleProgress = .60;
    int longProposals = 0;
    for (const size_t site : singles) {
        if (made >= quota) break;
        if (courseLength[alignedCourse[site]] < longCourseMinimum || courseProgress[site] < lateSingleProgress) continue;
        if (++longProposals > 7) break;
        if (placeSingle(site,true)) return 1;
    }
    if (placeChains(true,false) || placeChains(false,false)) return 2;
    for (const size_t site : singles) {
        if (made >= quota) break;
        if (!allowStraightFalls && !riverCourses_[alignedCourse[site]].islandSource) continue;
        placeSingle(site,false);
    }
    DiagLog("WATERFALL-PLAN candidates=%zu lifted=%d made=%d", candidates.size(), lifted, made - existing);
    return made - existing;
}

// ---------------------------------------------------------------------------
// BuildWaterShore - sub_57A0C0 four full-map smoothing passes.
//
// Repairs the water cells stamped with the given generation code (edge
// cleanup after carving). Call sites: river post-processing (0x59e267),
// lake post-processing (0x59d289) and delta post-processing (0x59ec8d) -
// always (genCode, 0). Failure clears the caller's success flag.
//
// Structure (0x57a0c0 - 0x57a309):
//   0. ResetPreviewState()          (sub_4A8BF0, DisplayClass foundation reset)
//   1. Lazy-allocate the work array if absent. Vanilla allocates the global
//      dword_ABED10 only when it is null and frees it again at exit when it
//      did. Here workCells_ is a class member created in GenerateMapBody, so
//      this is normally a no-op and the matching free is unnecessary.
//   2. Reset EVERY work cell's processing marker data[16] to -1 (a flat
//      linear sweep over workSide^2 cells, not the diamond iterator).
//   3. Four passes over the diamond cell iterator sharing ONE success flag
//      (vanilla `j`, initialised to 1):
//        pass 1: FloodFill(cell, genCode, flag)          sub_57A430
//        pass 2: CleanupTile(cell, genCode)              sub_57A320
//                (vanilla ignores this return value)
//        pass 3: SelectShoreTile(cell, 1, genCode, flag) sub_57ACF0
//        pass 4: SelectShoreTile(cell, 2, genCode, flag) sub_57ACF0
//      Each pass is an independent iterator loop whose body begins with
//      "if (!ok) break;" - so a failure stops that pass, but the following
//      passes still run and break out immediately. The returned value is the
//      LAST pass's result, exactly like vanilla returning the shared `j`.
//
// RNG note: SelectShoreTile consumes exactly one RandomFloatRange(0, 5) per
// visited cell, so passes 3 + 4 together consume 2 * (diamond cell count)
// draws in iterator order. FloodFill / CleanupTile consume none.
//
// Dropped from the vanilla body (no effect on map data): the
// MouseClass::CurrentBuilding / CurrentBuildingType teardown at 0x57a2ca.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::BuildWaterShore(int genCode, int flag, bool isolateShore)
{
    DiagLog("SMOOTH g=%d flag=%d", genCode, flag);
    ResetPreviewState();

    if (!workCells_)
        InitWorkArray();

    // Reset every work cell's processing marker (data[16]) to -1.
    const int workCount = size_.workSide * size_.workSide;
    for (int i = 0; i < workCount; ++i)
        WorkAtLinear(i).data[16] = -1;

    // One success flag shared by all four passes.
    bool ok = true;

    // Pass 1: recursive flood fill of the water body.
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            if (!ok)
                break;
            ok = FloodFill(cell, genCode, flag);
        }
    }

    // Pass 2: placeholder tile cleanup (return value deliberately ignored).
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            if (!ok)
                break;
            CleanupTile(cell, genCode);
        }
    }

    // [FIX] Carve staircase-bend inner tips before shore pieces are chosen,
    // so the bend resolves to one continuous piece instead of piece22/piece14
    // fighting at an internal seam.
    if (ok)
        FillStaircaseBends(genCode);

    // [FIX] Before laying shore pieces, fill the "no 2x2 shore piece exists" diagonal water corners back to land (one cell each).
    if (ok)
        FillUnsolvableShoreCorners(genCode);

    // Pass 3: shore tile selection, first round.
    //
    // [terrain shaping] The original wrote SelectShoreTile's return value straight back into
    // ok and broke out of the loop, so a single cell without a fitting piece threw away
    // the whole of passes 3 and 4 - not one shore piece was laid anywhere on the map
    // (the measured water=14000+ / shore=0 sea map came from exactly this path). A piece
    // that does not fit is a local, per-cell problem (that cell has no suitable
    // 2x2/2x3 piece); it must not escalate into a whole-map failure.
    // Now each cell is tried on its own: failures are counted and skipped, the pass continues.
    bool shoreOk = true;
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            if (!SelectShoreTile(cell, 1, genCode, flag, isolateShore))
            {
                shoreOk = false;
                ++shorePieceFails_;
            }
        }
    }

    // Pass 4: shore tile selection, second round - its result is the return.
    {
        CellIterator it;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (MapCell* cell = it.Next())
        {
            if (!SelectShoreTile(cell, 2, genCode, flag, isolateShore))
            {
                shoreOk = false;
                ++shorePieceFails_;
            }
        }
    }

    if (!shoreOk && ok)
        DiagLog("SHORE-PIECE-FAIL count=%d g=%d", shorePieceFails_, genCode);

    return ok && shoreOk;
}

// ---------------------------------------------------------------------------
// FillStaircaseBends - staircase river-bend repair (transplant-side fix).
//
// A narrow river that turns a sharp corner can leave two diagonally adjacent
// land cells A=(x,y) and B: water occupies the whole row north of A, the cell
// east of A, and (for B) the cells east/SE. The per-cell shore pass then
// stamps piece22 over A and piece14 over B; piece22 draws water to its tip and
// piece14 puts plain sand on B, so water visibly meets sand (art clash).
//
// Carving B (the bend's inner tip) gives A five water neighbours, which makes
// the continuous piece15 selectable: one 2x2 piece wraps the corner. Two
// mirror directions are handled. Only real water tiles count. No-op when no
// bend is present; running it twice carves nothing the second time.
// ---------------------------------------------------------------------------
void RandomMapGenerator::FillStaircaseBends(int genCode)
{
    const int side = size_.workSide;

    auto realWater = [&](int x, int y) -> bool
    {
        if (x < 0 || y < 0 || x >= side || y >= side)
            return false;
        MapCell* c = cellSlots_[slotStride_ * y + x];
        return c != nullptr && IsWaterTile(c);
    };

    // Collect every bend's inner-tip cell first, then carve them as one batch.
    std::vector<std::pair<int, int> > tips;

    for (int y = 0; y < side; ++y)
    {
        for (int x = 0; x < side; ++x)
        {
            MapCell* a = (CellExists(x, y)) ? cellSlots_[slotStride_ * y + x] : nullptr;
            if (a == nullptr || IsWaterTile(a))
                continue;

            // Direction + : B = (x+1,y+1). Water at NW,N,NE,E of A and at the
            // shared E cell plus E,SE of B.
            if (realWater(x - 1, y - 1) && realWater(x, y - 1) &&
                realWater(x + 1, y - 1) && realWater(x + 1, y) &&
                realWater(x + 2, y + 1) && realWater(x + 2, y + 2))
            {
                MapCell* b = (CellExists(x + 1, y + 1))
                    ? cellSlots_[slotStride_ * (y + 1) + (x + 1)] : nullptr;
                if (b != nullptr && !IsWaterTile(b))
                    tips.push_back(std::make_pair(x + 1, y + 1));
            }

            // Direction - (mirror): B = (x-1,y+1). Water at NE,N,NW,W of A and
            // at the shared W cell plus W,SW of B.
            if (realWater(x + 1, y - 1) && realWater(x, y - 1) &&
                realWater(x - 1, y - 1) && realWater(x - 1, y) &&
                realWater(x - 2, y + 1) && realWater(x - 2, y + 2))
            {
                MapCell* b = (CellExists(x - 1, y + 1))
                    ? cellSlots_[slotStride_ * (y + 1) + (x - 1)] : nullptr;
                if (b != nullptr && !IsWaterTile(b))
                    tips.push_back(std::make_pair(x - 1, y + 1));
            }
        }
    }

    for (size_t k = 0; k < tips.size(); ++k)
    {
        const int tx = tips[k].first;
        const int ty = tips[k].second;

        // Flatten the tip and make it real water of this body.
        MapCell* tip = cellSlots_[slotStride_ * ty + tx];
        tip->Height = 0;
        tip->IsoTileTypeIndex = WaterFillTile();
        WorkAt(tx, ty).data[14] = genCode;

        // Invalidate the neighbour masks so passes 3/4 recompute (above all
        // the outer-corner land cell A that now sees five water neighbours).
        for (int dy = -1; dy <= 1; ++dy)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                const int nx = tx + dx;
                const int ny = ty + dy;
                if (CellExists(nx, ny))
                    WorkAt(nx, ny).data[16] = -1;
            }
        }

        DiagLog("BEND-FILL tip=(%d,%d) g=%d", tx, ty, genCode);
    }
}

// ---------------------------------------------------------------------------
// FillUnsolvableShoreCorners - wipe the single-cell water corners where "no 2x2 shore
// piece exists" before laying shore pieces (a port-side shaping fix, not original
// logic; the check matched 0 cells on the original's six mountain maps).
//
// Root cause (screenshot evidence: a one-cell-wide sand neck, a single-cell sand
// diamond poking into deep water): the smallest shore piece is 2x2, and the two water
// shapes below cannot be covered completely whichever piece is chosen.
//   Type A: land cell a has all four orthogonal neighbours on land and touches water
//           only at one diagonal d, while the column/row the corner piece unfolds
//           into on the far side of d has two cells against an orthogonal deep-water
//           wall. The piece's shallow-water green edge faces d only, so it cannot
//           cover the wall side - sand or grass ends up directly against deep water.
//   Type B: two diagonally adjacent land cells each touch water only at the diagonal
//           pointing away from the other (NE vs SW, NW vs SE); the two 2x2 corner
//           pieces they pick overlap and contend, the green edges face opposite ways,
//           and the second one never fits - not even on a retry.
//
// Fix: fill the tightest of those diagonal water corners back to land (exactly one
// cell per site). The shoreline then retreats to a 2-cell scale and the sand neck
// thickens, so the 2x2 pieces of passes 3/4 fit. On this seed only two sites matched,
// 2 cells in total: type A filled (47,49), type B (109,67). Every site is located
// first and changed in one go,
// using the same restore as the lake rollback (tile 0 placeholder, Level back to the
// baseline, generation stamp cleared), and the 3x3 adjacency mask cache around them
// is invalidated so passes 3/4 recompute.
//
// Timing: after FillStaircaseBends, before pass 3 picks shore pieces.
// ---------------------------------------------------------------------------
void RandomMapGenerator::FillUnsolvableShoreCorners(int genCode)
{
    (void)genCode;
    const int side = size_.workSide;

    auto land = [&](int x, int y) -> bool
    {
        if (x < 0 || y < 0 || x >= side || y >= side)
            return false;
        MapCell* c = cellSlots_[slotStride_ * y + x];
        return c != nullptr && !IsWaterTile(c);
    };
    auto water = [&](int x, int y) -> bool
    {
        if (x < 0 || y < 0 || x >= side || y >= side)
            return false;
        MapCell* c = cellSlots_[slotStride_ * y + x];
        return c != nullptr && IsWaterTile(c);
    };

    // Candidate land cells are placeholder cells only (the same source as
    // SelectShoreTile's mode-0 gate). Slots inside the box but outside the diamond are
    // null, so they must be null-checked - dereferencing one crashes.
    auto placeholder = [&](int x, int y) -> bool
    {
        if (x < 0 || y < 0 || x >= side || y >= side)
            return false;
        MapCell* c = cellSlots_[slotStride_ * y + x];
        return c != nullptr && IsPlaceholderTile(c);
    };

    // Collect the coordinates of the diagonal water corners to fill back (deduplicated).
    std::vector<std::pair<int, int> > fills;
    auto addFill = [&](int x, int y)
    {
        const std::pair<int, int> key = std::make_pair(x, y);
        if (std::find(fills.begin(), fills.end(), key) == fills.end())
            fills.push_back(key);
    };

    for (int y = 0; y < side; ++y)
    {
        for (int x = 0; x < side; ++x)
        {
            if (!placeholder(x, y))
                continue;

            // All four orthogonal neighbours must be land.
            if (water(x, y - 1) || water(x + 1, y) ||
                water(x, y + 1) || water(x - 1, y))
                continue;

            const bool nw = water(x - 1, y - 1);
            const bool ne = water(x + 1, y - 1);
            const bool sw = water(x - 1, y + 1);
            const bool se = water(x + 1, y + 1);
            const int diagCount = (nw ? 1 : 0) + (ne ? 1 : 0)
                                + (sw ? 1 : 0) + (se ? 1 : 0);
            if (diagCount != 1)
                continue;

            // ---- type B: back-to-back corner pairs. a is the southern corner cell and is
            // handled first ----
            // The SW corner cell a=(x,y) pairs with the NE corner cell b=(x+1,y-1).
            if (sw && placeholder(x + 1, y - 1) && land(x + 1, y - 1)
                && !water(x + 1, y - 2) && !water(x + 2, y - 1)   // b's N/E
                && !water(x + 1, y)     && !water(x, y - 1)       // b's S/W
                && water(x + 2, y - 2)                            // b touches water only at NE
                && !water(x, y - 2) && !water(x + 2, y))
            {
                addFill(x - 1, y + 1);  // fill a's SW water corner
                continue;
            }
            // The SE corner cell a=(x,y) pairs with the NW corner cell b=(x-1,y-1).
            if (se && placeholder(x - 1, y - 1) && land(x - 1, y - 1)
                && !water(x - 1, y - 2) && !water(x, y - 1)       // b's N/E
                && !water(x - 1, y)     && !water(x - 2, y - 1)   // b's S/W
                && water(x - 2, y - 2)                            // b touches water only at NW
                && !water(x, y - 2) && !water(x - 2, y))
            {
                addFill(x + 1, y + 1);  // fill a's SE water corner
                continue;
            }

            // ---- type A: the column/row the corner piece unfolds into runs against an
            // orthogonal deep-water wall ----
            if (nw && water(x + 2, y) && water(x + 2, y + 1))
                addFill(x - 1, y - 1);  // fill the NW water corner
            else if (ne && water(x, y + 2) && water(x + 1, y + 2))
                addFill(x + 1, y - 1);  // fill the NE water corner
            else if (sw && water(x + 2, y) && water(x + 2, y + 1))
                addFill(x - 1, y + 1);  // fill the SW water corner
            else if (se && water(x, y - 2) && water(x + 1, y - 2))
                addFill(x + 1, y + 1);  // fill the SE water corner
        }
    }

    // Fill every matched water corner back to land (the same restore as the lake rollback).
    for (size_t k = 0; k < fills.size(); ++k)
    {
        const int fx = fills[k].first;
        const int fy = fills[k].second;
        MapCell* c = cellSlots_[slotStride_ * fy + fx];
        if (c == nullptr)
            continue;

        c->IsoTileTypeIndex = 0;
        c->Height = 0;
        c->Level = baseLevel_;
        WorkAt(fx, fy).data[14] = 0;
        WorkAt(fx, fy).Byte(75) = 0;

        for (int dy = -1; dy <= 1; ++dy)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                if (CellExists(fx + dx, fy + dy))
                    WorkAt(fx + dx, fy + dy).data[16] = -1;
            }
        }

        DiagLog("SHORE-CORNER-FILL water=(%d,%d) g=%d", fx, fy, genCode);
    }
}

// ---------------------------------------------------------------------------
// ResetPreviewState - sub_4A8BF0 - DisplayClass foundation-preview reset.
//
// Called once, as the FIRST statement of BuildWaterShore (0x57a0ce:
// `sub_4A8BF0(&MouseClass::Instance, 0)`). The second argument - the new
// foundation image data - is 0 here, so only the "clear" half runs. Read
// against the YRpp DisplayClass layout:
//
//   this+0x1174  CurrentFoundation_CenterCell     -> foundationPreview_.CenterCell
//   this+0x1178  CurrentFoundation_TopLeftOffset  -> foundationPreview_.TopLeftOffset
//   this+0x117C  CurrentFoundation_Data           -> foundationPreview_.Data
//
// The src_1 == 0 path is exactly three operations, in order:
//
//   1. 0x4a8c16  if CurrentFoundation_Data is non-null, unmark the cells the
//                preview covered: base = CenterCell + TopLeftOffset, then
//                MarkFoundation(base, false) (sub_4A95A0).
//   2. 0x4a8c49  CurrentFoundation_TopLeftOffset := dword_8A03F8, the global
//                default offset. IDA confirms 0x8A03F8 holds {0,0}.
//   3. 0x4a8d1f  CurrentFoundation_Data := nullptr.
//
// Both 16-bit adds in step 1 wrap to 16 bits, so the generator computes the
// sum in int and truncates into CellStruct - matching the vanilla __int16
// arithmetic. Step 2 stores a full 4-byte CellStruct, i.e. it clears both X
// and Y at once.
//
// The src_1 != 0 branch (0x4a8c85 - 0x4a8d11) memcpy's 0x1E0 bytes of
// foundation data into the static buffer dst_, re-points CurrentFoundation_Data
// at it, then derives TopLeftOffset from the foundation bounding size and
// stamps the new cells. It never runs from BuildWaterShore.
// ---------------------------------------------------------------------------
void RandomMapGenerator::ResetPreviewState()
{
    if (foundationPreview_.Data)
    {
        CellStruct base;
        base.X = static_cast<int16_t>(foundationPreview_.CenterCell.X
                                    + foundationPreview_.TopLeftOffset.X);
        base.Y = static_cast<int16_t>(foundationPreview_.CenterCell.Y
                                    + foundationPreview_.TopLeftOffset.Y);
        MarkFoundation(base, false);
    }

    foundationPreview_.TopLeftOffset = CellStruct{0, 0};
    foundationPreview_.Data = nullptr;
}

// ---------------------------------------------------------------------------
// MarkFoundation - sub_4A95A0 (YRpp DisplayClass::MarkFoundation).
//
//   baseCell = base cell the foundation is anchored at
//   mark     = true to stamp, false to un-stamp
//
// Walks the foundation list at CurrentFoundation_Data (CellStruct entries
// terminated by the sentinel (0x7FFF, 0x7FFF)) and, for each entry, computes
// cell = baseCell + entry and updates that cell:
//
//   if (mark) cell->AltFlags |=  AltCellFlags_ContainsBuilding;
//   else      cell->AltFlags &= ~AltCellFlags_ContainsBuilding;
//
// Two vanilla details:
//   - the routine bails out immediately when the base cell equals the global
//     p_src constant (0x8A03F8 = {0,0});
//   - "legal" is MapClass::CoordinatesLegal (0x568300), whose test
//     `x+y > W' && |x-y| < W' && x+y <= W'+2H'` is exactly CellExists.
// ---------------------------------------------------------------------------
void RandomMapGenerator::MarkFoundation(CellStruct baseCell, bool mark)
{
    if (baseCell.X == 0 && baseCell.Y == 0)
        return;

    for (const CellStruct* entry = foundationPreview_.Data;
         entry->X != 0x7FFF || entry->Y != 0x7FFF;
         ++entry)
    {
        const int x = baseCell.X + entry->X;
        const int y = baseCell.Y + entry->Y;

        if (!CellExists(x, y))
            continue;

        MapCell* cell = cellSlots_[slotStride_ * y + x];
        if (mark)
            cell->AltFlags |=  AltCellFlags_ContainsBuilding;
        else
            cell->AltFlags &= ~AltCellFlags_ContainsBuilding;
    }
}

// ---------------------------------------------------------------------------
// TileNeighbourMask - sub_57B210 - 8-direction connectivity mask.
//
// Gate order (0x57b214 - 0x57b2df):
//   1. diamond bounds (W' < x+y <= W'+2H' and |x-y| < W') -> 0 outside;
//   2. mode 1: reject water tile; mode 0: require placeholder tile; mode 2:
//      no tile gate;
//   3. work cell validity byte (+74) must be set, else 0;
//   4. a mask already cached in the work cell's data[16] (>= 0) is returned;
//   5. otherwise scan the 8 raw neighbour slots and build the mask.
//
// Bit <-> direction (read off the slot offsets -513 / -512 / -511 / -1 / +1 /
// +511 / +512 / +513, cross-checked against the corner patterns shared with
// FloodFill and SelectShoreTile):
//   0x40 NW(X-1,Y-1)  0x80 N (X,Y-1)  0x01 NE(X+1,Y-1)
//   0x20 W (X-1,Y)    0x02 E (X+1,Y)
//   0x10 SW(X-1,Y+1)  0x08 S (X,Y+1)  0x04 SE(X+1,Y+1)
//
// A bit is set when the neighbour slot holds a water tile, or when the slot is
// null and the cell itself is water (vanilla v32/v14 = sub_485060(cell)).
// ---------------------------------------------------------------------------
int RandomMapGenerator::TileNeighbourMask(MapCell* cell, int mode)
{
    const int x = cell->MapCoords & 0xFFFF;
    const int y = (uint32_t)cell->MapCoords >> 16;

    if (!CellExists(x, y))
        return 0;

    if (mode == 1)
    {
        const int tile = cell->IsoTileTypeIndex;
        if (tile >= waterTileIndex_ && tile < waterTileIndex_ + 14)
            return 0;
    }
    else if (mode == 0)
    {
        if (!IsPlaceholderTile(cell))
            return 0;
    }

    WorkCell& work = WorkAt(x, y);
    if (work.Byte(74) == 0)
        return 0;
    if (work.data[16] >= 0)
        return work.data[16];

    int mask = 0;
    const bool selfWater = IsWaterTile(cell);
    const int  base = x + (y * slotStride_);

    // Neighbour offsets are one row up/down in the slot array, so they follow
    // the row pitch. The retail engine hard-codes 512 and 513 here, which is
    // only correct while the pitch stays 512 - deriving them from slotStride_
    // is what keeps the water mask (and therefore the shoreline) right on maps
    // wider than that.
    const int step = slotStride_;

    auto setBit = [&](int index, int bit)
    {
        MapCell* n = RawSlot(index);
        if (n ? IsWaterTile(n) : selfWater)
            mask |= bit;
    };

    setBit(base - step - 1, 0x40);   // NW
    setBit(base - step,     0x80);   // N
    setBit(base - step + 1, 0x01);   // NE
    setBit(base - 1,        0x20);   // W
    setBit(base + 1,        0x02);   // E
    setBit(base + step - 1, 0x10);   // SW
    setBit(base + step,     0x08);   // S
    setBit(base + step + 1, 0x04);   // SE
    return mask;
}

// ---------------------------------------------------------------------------
// FloodFill - sub_57A430 - pass 1, recursive flood fill of one water body.
//
// Signature in the binary is (cell, genCode, flag); every call site passes
// flag = 0. Returns false only when THIS call's body reaches a cell already
// owned by a different, non-zero generation code (old-water pollution). The
// recursive calls' return values are discarded, exactly as in the vanilla body
// (0x57a8d5 has no assignment).
//
// Steps (0x57a435 - 0x57a8de):
//   1. Stamp this cell's work data[16] with its morphology code
//      (TileNeighbourMask(cell, 2)).
//   2. mask = TileNeighbourMask(cell, 0); mask <= 0 -> return true.
//   3. Decide the fall-back / absorb flag (vanilla v44):
//        - mask 11 (0x0B) or 26 (0x1A);
//        - a convex corner: one of 0xA0 / 0x82 / 0x0A / 0x28 set while its
//          two diagonals (0x11 / 0x44) are clear;
//        - axis probes: a connection on one side whose opposite side is still
//          connected one and two cells out (a one-wide bridge).
//   4. Body when the mask runs straight through (N&S 0x88 or W&E 0x22) or the
//      fall-back flag is set:
//        a. owner = work data[14]; owner > 0 && owner != genCode && !flag
//           -> return false (pollution);
//        b. cell->Height = 0, cell->IsoTileTypeIndex = nIdx (water base);
//        c. work data[14] = flag ? 0 : genCode;
//        d. recurse into all 8 in-diamond neighbours (their data[16] reset
//           to -1 first).
//
// Note: the mode-0 placeholder gate is what terminates the recursion - a cell
// converted by step 4b no longer has a placeholder tile, so re-entry returns
// mask 0 and does nothing. That requires nIdx (waterTileIndex_) to be non-zero
// (see the waterTileIndex_ declaration; with nIdx == 0 a converted cell keeps
// the placeholder tile 0 and the fill would not terminate).
// ---------------------------------------------------------------------------
bool RandomMapGenerator::FloodFill(MapCell* cell, int genCode, int flag)
{
    const int cx = cell->MapCoords & 0xFFFF;
    const int cy = (uint32_t)cell->MapCoords >> 16;

    // 1. Stamp the morphology code as the work marker.
    WorkAt(cx, cy).data[16] = TileNeighbourMask(cell, 2);

    // 2. Connectivity mask.
    const int mask = TileNeighbourMask(cell, 0);
    if (mask <= 0)
        return true;

    // 3. Fall-back / absorb flag (vanilla v44).
    bool fallback = (mask == 11 || mask == 26);

    if (((mask & 0xA0) == 0xA0 && (mask & 0x11) == 0)
        || ((mask & 0x82) == 0x82 && (mask & 0x44) == 0)
        || ((mask & 0x0A) == 0x0A && (mask & 0x11) == 0)
        || ((mask & 0x28) == 0x28 && (mask & 0x44) == 0))
        fallback = true;

    // Axis probes: a connection on one side whose opposite side is still
    // connected one and two cells out marks a one-wide bridge.
    if ((mask & 0x20) != 0)   // W set -> probe E and EE, test their E bit
    {
        if ((TileNeighbourMask(CellAt(cx + 1, cy), 0) & 0x02) != 0
            || (TileNeighbourMask(CellAt(cx + 2, cy), 0) & 0x02) != 0)
            fallback = true;
    }
    if ((mask & 0x02) != 0)   // E set -> probe W and WW, test their W bit
    {
        if ((TileNeighbourMask(CellAt(cx - 1, cy), 0) & 0x20) != 0
            || (TileNeighbourMask(CellAt(cx - 2, cy), 0) & 0x20) != 0)
            fallback = true;
    }
    if ((mask & 0x08) != 0)   // S set -> probe N and NN, test their N bit
    {
        if ((TileNeighbourMask(CellAt(cx, cy - 1), 0) & 0x80) != 0
            || (TileNeighbourMask(CellAt(cx, cy - 2), 0) & 0x80) != 0)
            fallback = true;
    }
    if ((mask & 0x80) != 0)   // N set -> probe S and SS, test their S bit
    {
        if ((TileNeighbourMask(CellAt(cx, cy + 1), 0) & 0x08) != 0
            || (TileNeighbourMask(CellAt(cx, cy + 2), 0) & 0x08) != 0)
            fallback = true;
    }

    // 4. Straight-through or absorbed?
    if ((mask & 0x88) != 0x88 && (mask & 0x22) != 0x22 && !fallback)
        return true;

    // 4a. Foreign-water pollution test.
    const int owner = WorkAt(cx, cy).data[14];
    if (owner > 0 && owner != genCode && !flag)
        return false;

    // 4b. Flatten and set the water base tile.
    cell->Height = 0;
    cell->IsoTileTypeIndex = WaterFillTile();

    // 4c. Write the generation code (flag ? 0 : genCode).
    WorkAt(cx, cy).data[14] = flag ? 0 : genCode;

    // 4d. Recurse into the 8 in-diamond neighbours.
    for (int facing = 0; facing < 8; ++facing)
    {
        MapCell* nb = GetNeighbourCell(cell, facing);
        const int nx = nb->MapCoords & 0xFFFF;
        const int ny = (uint32_t)nb->MapCoords >> 16;
        if (!CellExists(nx, ny))
            continue;
        WorkAt(nx, ny).data[16] = -1;
        FloodFill(nb, genCode, flag);
    }

    return true;
}

// ---------------------------------------------------------------------------
// CleanupTile - sub_57A320 - pass 2, placeholder tile reclaim.
//
// The binary signature is (cell, genCode, flag); the third argument is read
// only as its low byte and the single store it guards (see step 4) never runs
// from BuildWaterShore, which always passes flag = 0. The declared two-arg
// form is therefore behaviourally exact.
//
// Steps (0x57a320 - 0x57a425, 85 instructions):
//   1. Gate: only cells whose tile lies in [nIdx, nIdx + 12) are considered.
//      NOTE the bound is 12 here, NOT the 14 of IsWaterTile (sub_485060).
//      A cell outside the range returns its tile index unchanged.
//   2. code = TileNeighbourMask(cell, 2) - the cell's morphology code; this
//      is the value the function returns (the caller ignores it).
//   3. When code is one of the eight concave / convex shapes
//      199 / 124 / 241 / 31 / 198 / 108 / 177 / 27, the cell still carries a
//      leftover placeholder tile: it is reclaimed by setting the tile to
//      0xFFFF ("no own tile / covered by a multi-cell tile") and clearing
//      Height to 0.
//   4. (vanilla) when the dead flag's low byte != 0, the generation code is
//      also stamped into the work cell's data[14] (byte +56). All call sites
//      pass flag = 0, so this store is unreachable and is omitted.
//   5. The 8 neighbours are then refreshed so the change propagates into the
//      next pass: for every neighbour inside the diamond (CellExists), its
//      work processing marker data[16] (byte +64) is first cleared to -1 -
//      which forces TileNeighbourMask to recompute instead of reusing a
//      cached mask - and then re-stamped with TileNeighbourMask(nb, 2).
//
// Diamond test uses the same bounds as CellExists, i.e. vanilla globals
// IsoTileTypeIndex_0 (= W') and IsoTileTypeIndex_1 (= W' + 2H').
// ---------------------------------------------------------------------------
int RandomMapGenerator::CleanupTile(MapCell* cell, int genCode)
{
    (void)genCode;   // only used by the unreachable work data[14] store above

    const int tile = cell->IsoTileTypeIndex;
    if (tile < waterTileIndex_ || tile >= waterTileIndex_ + 12)
        return tile;

    const int code = TileNeighbourMask(cell, 2);
    if (code != 199 && code != 124 && code != 241 && code != 31
        && code != 198 && code != 108 && code != 177 && code != 27)
        return code;

    // Reclaim the leftover placeholder tile.
    cell->IsoTileTypeIndex = 0xFFFF;
    cell->Height = 0;

    // Refresh the 8 neighbours' processing markers.
    for (int facing = 0; facing < 8; ++facing)
    {
        MapCell* nb = GetNeighbourCell(cell, facing);
        const int nx = nb->MapCoords & 0xFFFF;
        const int ny = (uint32_t)nb->MapCoords >> 16;
        if (!CellExists(nx, ny))
            continue;

        WorkCell& work = WorkAt(nx, ny);
        work.data[16] = -1;
        work.data[16] = TileNeighbourMask(nb, 2);
    }

    return code;
}

// ---------------------------------------------------------------------------
// SelectShoreTile - sub_57ACF0 - passes 3/4, shore-tile selection.
//
// Binary signature is (this, cell, mode, genCode, flag) - 427 instructions,
// `retn 10h`; only the four stack arguments matter. mode 1 = pass 3 (first
// round), mode 2 = pass 4 (second round).
//
// Decision logic (0x57acf0 - 0x57b127):
//   0. roll = RandomFloatRange(0, 5)  (sub_598030; 0x57ad04). EXACTLY ONE
//      draw per visited cell, so passes 3 + 4 consume 2 * (diamond cell
//      count) draws in iterator order.
//   1. mask = TileNeighbourMask(cell, mode == 2 ? 1 : 0)  (0x57ad12 - 0x57ad26)
//        mode 1 -> mode 0 mask (require placeholder tile)
//        mode 2 -> mode 1 mask (reject water tile)
//      mask == 0 -> return true  (0x57ad2f).
//   2. Derive the shore variant n12:
//
//      mode 2 (0x57ad3e - 0x57ae0a) - four corner combinations, tested in
//      this order:
//        (mask & 0xA0) == 0xA0 -> (mask & 0x11) == 0x11 ? (roll&1)+23
//                                                       : ((mask&1) ? 21 : 30)
//        (mask & 0x82) == 0x82 -> (mask & 0x44) == 0x44 ? (roll&1)+15
//                                                       : ((mask&4) ? 14 : 22)
//        (mask & 0x0A) == 0x0A -> (mask & 0x11) == 0x11 ? (roll&1)+7
//                                                       : ((mask&1) ? 13 : 6)
//        (mask & 0x28) == 0x28 -> (mask & 0x44) == 0x44 ? (roll&1)+31
//                                                       : ((mask&4) ? 5 : 29)
//        none of the four outer tests -> return true.
//
//      mode 1 (0x57ae0f - 0x57b120) - one side bit at a time; the matching
//      branch first walks an edge to count its run length n, then picks the
//      variant from the run's parity plus the neighbour bits:
//        0x02 (probe +Y then +X, walk +Y):
//             n12 = 12  if ((n&1) && !(mask&0x80)) || !(mask&4) || (mask&0x18)
//             else        roll % 3 + 9
//        0x20 (probe +Y then -X, walk +Y):
//             n12 = 28  if ((n&1) && !(mask&0x80)) || !(mask&0x10) || (mask&0x0C)
//             else        roll % 3 + 25
//        0x08 (probe +X then +Y, walk +X):
//             n12 = 4   if (n&1) || !(mask&4) || (mask&3)
//             else        roll % 3 + 1
//        0x80 (probe +X then -Y, walk +X):
//             n12 = 20  if (n&1) || !(mask&1) || (mask&6)
//             else        roll % 3 + 17
//        none of 0x02 / 0x20 / 0x08 / 0x80 -> the LABEL_61 fallback
//        (0x57b0ed): (roll&1)+35 if (mask&1), +33 elif (mask&4),
//        +39 elif (mask&0x10), +37 elif (mask&0x40), else return true
//   3. n12 <= 0 -> return true  (0x57b125, 0x57b127). Unreachable in practice
//      (every computed n12 is > 0); kept for fidelity.
//
// Placement tail (LABEL_71, 0x57b12d - 0x57b1e3) - implemented:
//     currentBuildingType_ = shorePieces_ + n12 - 1
//         (vanilla Array[ShorePieces + n12 - 1]; only the type's own tile
//          index - its ArrayIndex - ever reaches the map, so that is what we
//          carry)
//     target = cell->MapCoords + shoreAnchor_[n12]
//         (vanilla offset table @ 0xABDB64, paired int16 X/Y, indexed by n12).
//         That table has no writer in the shipped image - it sits in the
//         uninitialised tail of .data and every reference to it is a read - so
//         the offset is 0 and the stamp runs straight into the water on its +X
//         / +Y side. ShoreStampOffset supplies the shift instead.
//     SetFoundationCenter(target)                 (sub_4A91B0)
//     placed = true
//     mode 1 -> PlaceIsoTile(0, 0, cell->Level, genCode, &placed, flag)
//     mode 2 -> PlaceIsoTile(shorePieces_, shorePieces_ + 41,
//                            cell->Level, genCode, &placed, flag)
//     return placed
// The one remaining dependency is PlaceIsoTile (sub_57B440), the shared
// isotile-foundation primitive - see its declaration for why it is still a
// seam. Until it lands the stamp is not performed and the body reports "not
// rejected", keeping the shared pass 3/4 ok-chain (BuildWaterShore's `ok`)
// intact; the RNG draw of step 0 is consumed in the correct order and count
// either way.
// ---------------------------------------------------------------------------
// Water-side pull-back of a shore stamp, in cells. Defined next to
// kShoreFootprints, which holds the piece sizes it needs.
static CellStruct ShoreStampOffset(int n12, int mask);

bool RandomMapGenerator::SelectShoreTile(MapCell* cell, int mode, int genCode, int flag, bool isolateBody)
{
    // 0. One RNG draw per visited cell.
    const int roll = rng_.RandomFloatRange(0, 5);

    // Trigger coordinates, used by the shore anchor / placement tail.
    const int cellX = cell->MapCoords & 0xFFFF;
    const int cellY = static_cast<uint32_t>(cell->MapCoords) >> 16;

    // 1. Connectivity mask (mode 1 -> require placeholder, mode 2 -> reject water).
    const int mask = (mode == 2) ? TileNeighbourMask(cell, 1)
                                 : TileNeighbourMask(cell, 0);
    if (mask == 0)                                          // 0x57ad2f
        return true;

    // A later lake must not retry an unrelated body's unfinished shore and
    // roll itself back when that foreign footprint rejects its generation.
    // Keep the per-cell RNG draw above, and retain all placement checks at
    // actual contacts between this body and an older one.
    if (isolateBody && genCode > 0 && !flag)
    {
        bool belongs = WorkAt(cellX, cellY).data[14] == genCode;
        for (int d = 0; d < 8 && !belongs; ++d)
        {
            const auto* neighbour = GetNeighbourCell(cell, d);
            const int nx = neighbour->MapCoords & 0xFFFF;
            const int ny = static_cast<uint32_t>(neighbour->MapCoords) >> 16;
            belongs = CellExists(nx, ny) && WorkAt(nx, ny).data[14] == genCode;
        }
        if (!belongs) return true;
    }

    int n12;

    if (mode == 2)
    {
        if ((mask & 0xA0) == 0xA0)
            n12 = ((mask & 0x11) == 0x11) ? (roll & 1) + 23
                                          : ((mask & 1) ? 21 : 30);
        else if ((mask & 0x82) == 0x82)
            n12 = ((mask & 0x44) == 0x44) ? (roll & 1) + 15
                                          : ((mask & 4) ? 14 : 22);
        else if ((mask & 0x0A) == 0x0A)
            n12 = ((mask & 0x11) == 0x11) ? (roll & 1) + 7
                                          : ((mask & 1) ? 13 : 6);
        else if ((mask & 0x28) == 0x28)
            n12 = ((mask & 0x44) == 0x44) ? (roll & 1) + 31
                                          : ((mask & 4) ? 5 : 29);
        else
            return true;                                    // 0x57ae05
    }
    else
    {
        // Walk the edge: from `cell`, step dirA to n1, then dirB to n2, then
        // advance both by dirA while n1 stays land and n2 stays water. The
        // run length counts from 1.
        auto edgeRun = [&](int dirA, int dirB) -> int
        {
            int count = 1;
            MapCell* n1 = GetNeighbourCell(cell, dirA);
            MapCell* n2 = GetNeighbourCell(n1, dirB);
            bool land = !IsWaterTile(n1);
            bool water = IsWaterTile(n2);

            while (land)
            {
                if (!water)
                    break;
                ++count;
                n1 = GetNeighbourCell(n1, dirA);
                n2 = GetNeighbourCell(n2, dirA);
                land = !IsWaterTile(n1);
                water = IsWaterTile(n2);
            }
            return count;
        };

        if ((mask & 0x02) != 0)
        {
            const int n = edgeRun(4, 2);   // +Y then +X
            n12 = (((n & 1) != 0 && (mask & 0x80) == 0)
                   || (mask & 0x04) == 0 || (mask & 0x18) != 0)
                      ? 12 : roll % 3 + 9;
        }
        else if ((mask & 0x20) != 0)
        {
            const int n = edgeRun(4, 6);   // +Y then -X
            n12 = (((n & 1) != 0 && (mask & 0x80) == 0)
                   || (mask & 0x10) == 0 || (mask & 0x0C) != 0)
                      ? 28 : roll % 3 + 25;
        }
        else if ((mask & 0x08) != 0)
        {
            const int n = edgeRun(2, 4);   // +X then +Y
            n12 = (((n & 1) != 0 || (mask & 0x04) == 0 || (mask & 0x03) != 0))
                      ? 4 : roll % 3 + 1;
        }
        else if ((mask & 0x80) != 0)
        {
            const int n = edgeRun(2, 0);   // +X then -Y
            n12 = (((n & 1) != 0 || (mask & 0x01) == 0 || (mask & 0x06) != 0))
                      ? 20 : roll % 3 + 17;
        }
        else
        {
            // LABEL_61 fallback: no side bit matched.
            if ((mask & 0x01) != 0)      n12 = (roll & 1) + 35;
            else if ((mask & 0x04) != 0) n12 = (roll & 1) + 33;
            else if ((mask & 0x10) != 0) n12 = (roll & 1) + 39;
            else if ((mask & 0x40) != 0) n12 = (roll & 1) + 37;
            else                         return true;
        }
    }

    // 2. Reject (vanilla 0x57b125); unreachable as every n12 above is > 0.
    if (n12 <= 0)
        return true;

    // 3. Placement tail (LABEL_71): resolve the shore isotile, move the
    //    foundation anchor to the target cell and stamp it through
    //    PlaceIsoTile (which carries the shore family's geometry).
    currentBuildingType_ = shorePieces_ + n12 - 1;

    const CellStruct pull = ShoreStampOffset(n12, mask);
    const CellStruct target{
        static_cast<int16_t>(cellX + pull.X),
        static_cast<int16_t>(cellY + pull.Y) };
    if (mode == 2 && isolateBody && genCode > 0 && shorePieces_ >= 0) {
        // The corner pass may replace provisional straight shore frames.
        // Two corners on the same bank can also share cells. Keep the first
        // corner if this one cannot replace its entire visible image.
        const auto& next = *FootprintForTile(currentBuildingType_);
        for (int frame = 0; frame < next.w * next.h; ++frame) {
            if (!(next.mask & (1ULL << frame))) continue;
            const int x = target.X + frame % next.w, y = target.Y + frame / next.w;
            const auto* previous = GetCellAt(x,y);
            if (!previous || WorkAt(x,y).data[14] != genCode) continue;
            const int slot = previous->IsoTileTypeIndex - shorePieces_;
            // The second pass uses variants 5 to 8, 13 to 16, 21 to 24,
            // and 29 to 32 in SelectShoreTile's one-based numbering.
            if (slot < 0 || slot >= 32 || slot % 8 < 4) continue;
            const auto& old = *FootprintForTile(previous->IsoTileTypeIndex);
            const int ox = x - previous->Height % old.w, oy = y - previous->Height / old.w;
            for (int i = 0; i < old.w * old.h; ++i) {
                if (!(old.mask & (1ULL << i))) continue;
                const int xx = ox + i % old.w, yy = oy + i / old.w;
                const int dx = xx - target.X, dy = yy - target.Y;
                if (dx >= 0 && dx < next.w && dy >= 0 && dy < next.h
                    && (next.mask & (1ULL << (dx + dy * next.w)))) continue;
                const auto* remaining = GetCellAt(xx,yy);
                if (remaining && remaining->IsoTileTypeIndex == previous->IsoTileTypeIndex
                    && remaining->Height == i) return true;
            }
        }
    }
    SetFoundationCenter(target);

    bool placed = true;
    if (mode == 1)
        PlaceIsoTile(0, 0, cell->Level, genCode, &placed, flag);
    else
        PlaceIsoTile(shorePieces_, shorePieces_ + 41, cell->Level,
                     genCode, &placed, flag);

    // [TEMP DIAG] the actual stamping decision for this trigger cell.
    DiagLog("SHORE mode=%d g=%d cell=(%d,%d) mask=0x%02X n12=%d off=(%d,%d) placed=%d",
            mode, genCode, cellX, cellY, mask, n12,
            static_cast<int>(pull.X), static_cast<int>(pull.Y),
            static_cast<int>(placed));

    return placed;
}

// ---------------------------------------------------------------------------
// SetFoundationCenter - sub_4A91B0 - move the foundation-preview center.
//
// Only the CurrentFoundation_Data == null branch is reachable from the
// generation path: ResetPreviewState nulls Data at the start of
// BuildWaterShore and nothing between then and passes 3/4 ever sets it, so
// this is exactly "return the old center, store the new one" (0x4a92b5 -
// 0x4a92d2):
//     old = CenterCell; CenterCell = target; *out = old;
//
// The Data != null branch (0x4a92e3 - 0x4a94e6) instead unmarks the previous
// footprint with MarkFoundation(base, false), marks the new one, recomputes
// CurrentFoundation_InAdjacent / NoShrouded via sub_4A8EB0 / sub_4A9070 and
// still ends with the same CenterCell store - all DisplayClass-only work.
// The entry special case (0x4a91bd - 0x4a92b1) reads the mouse position when
// the requested target is the (0,0) sentinel; our generator has no mouse and
// no valid diamond cell maps to (0,0), so it cannot fire.
// ---------------------------------------------------------------------------
CellStruct RandomMapGenerator::SetFoundationCenter(CellStruct target)
{
    const CellStruct previous = foundationPreview_.CenterCell;
    foundationPreview_.CenterCell = target;
    return previous;
}

// ---------------------------------------------------------------------------
// PlaceIsoTile - sub_57B440 - isotile foundation stamping, IMPLEMENTED for
// every family whose geometry is tabulated (shore, cliff, cliff/water,
// destroyable cliffs and the waterfall sets); a tile index outside those
// ranges has no image and is a no-op.
//
// Replicates the engine's "place the selected isotile's foundation" routine
// (0x57b440 - 0x57b78d, 257 instructions, `retn 18h`). It is shared: the
// cliff chain (sub_578E60 / sub_578D80 vicinity) reaches it too, so it is
// declared once here and consumed by the SelectShoreTile tail.
//
// Structure (every address below is vanilla's):
//   1. CurrentBuildingType->WhatAmI() must be AbstractType 0x12
//      (IsotileType), else return 0; flag != 0 forces genCode = 0.
//   2. The type's GetImage() (SHP) must be non-null, else return 0.
//   3. Foundation loop: rows [0, type+0x2E8), cols [0, type+0x2E4); for each
//      cell = CurrentFoundation_CenterCell + (col, row), skip outside the
//      diamond (same test as CellExists) and skip slots that are null
//      (falling back to MapClass::InvalidCell with the coords stamped).
//   4. Per-cell value = image[0x10 + 4 * (row * width + col)] - a pointer; a
//      null entry skips the cell.
//   5. Occupancy: value = work data[14] of the cell (sub_5A00C0), and the
//      acceptance rules branch on flag / genCode against the type's own tile
//      index (type+0x294), dword_ABAD28 (shorePieces_) and the two 42-entry
//      variant tables dword_82A7F4 / dword_82A89C; sub_486380 (placeholder),
//      sub_4865B0 (shore), sub_4863D0 (slope/cliff) and sub_578D80 gate the
//      rest. sub_5A0090 writes a generation code into the cell's work
//      data[14].
//   6. Accepted cells get: IsoTileTypeIndex = type+0x294, Height = the
//      foundation cell index, Level = level + imageValue[0x28].
//   7. Any rejection sets *placed = 0 and returns 0.
//
// The footprint width / height (+0x2E4 / +0x2E8) and the per-cell occupancy
// array (+0x10 of the SHP image) come from the tile art, which is shipped in
// the theater .MIX archives. They are measured once and tabulated below; the
// generator carries the geometry, the engine resolves the art by tile index.
//
// Measurements: the 42 "Shore Pieces" variants of the isotile sets. Source is
// the contiguous 42-entry block that starts at offset 0x00B5230 of
// ISOSNOW.MIX, in storage order - cross-checked against XCC Mixer's listing
// (identical widths/heights and identical file order, and the file sizes match
// the block exactly). Both the anchor table dword_ABDB64 and every per-cell Z
// (frame+0x28) are zero for the whole set, so neither needs a table.
//
//   n12  1-3 : 2x2   4: 1x2   5-6: 2x3   7-11: 2x2   12: 2x1
//       13-14: 3x2  15-19: 2x2  20: 1x2  21-22: 2x3  23-27: 2x2
//       28: 2x1     29-30: 3x2  31-40: 2x2  41: 6x4   42: 9x5
// ---------------------------------------------------------------------------

// Footprint of one isotile: the foundation size, the occupied cells (bit
// (row * w + col)) and the per-cell Z offsets (frame+0x28) of the OCCUPIED
// cells in row-major order (empty cells contribute no entry, so the Z array is
// indexed by the occupied-cell counter).
// 42 entries, k = tile - shorePieces_ (shore01 .. shore42). Tiles 41 and 42
// are the two irregular pieces; all the others are full rectangles. The whole
// shore set has Z = 0 on every cell, so the Z arrays stay empty.
static const IsoFootprint kShoreFootprints[42] =
{
    { 2, 2, 0xFULL }, { 2, 2, 0xFULL }, { 2, 2, 0xFULL },
    { 1, 2, 0x3ULL }, { 2, 3, 0x3FULL }, { 2, 3, 0x3FULL },
    { 2, 2, 0xFULL }, { 2, 2, 0xFULL }, { 2, 2, 0xFULL },
    { 2, 2, 0xFULL }, { 2, 2, 0xFULL }, { 2, 1, 0x3ULL },
    { 3, 2, 0x3FULL }, { 3, 2, 0x3FULL }, { 2, 2, 0xFULL },
    { 2, 2, 0xFULL }, { 2, 2, 0xFULL }, { 2, 2, 0xFULL },
    { 2, 2, 0xFULL }, { 1, 2, 0x3ULL }, { 2, 3, 0x3FULL },
    { 2, 3, 0x3FULL }, { 2, 2, 0xFULL }, { 2, 2, 0xFULL },
    { 2, 2, 0xFULL }, { 2, 2, 0xFULL }, { 2, 2, 0xFULL },
    { 2, 1, 0x3ULL }, { 3, 2, 0x3FULL }, { 3, 2, 0x3FULL },
    { 2, 2, 0xFULL }, { 2, 2, 0xFULL }, { 2, 2, 0xFULL },
    { 2, 2, 0xFULL }, { 2, 2, 0xFULL }, { 2, 2, 0xFULL },
    { 2, 2, 0xFULL }, { 2, 2, 0xFULL }, { 2, 2, 0xFULL },
    { 2, 2, 0xFULL }, { 6, 4, 0xFFFFCEULL },
    { 9, 5, 0x1FEFF7FC380CULL },
};

// ---------------------------------------------------------------------------
// ShoreStampOffset - where SelectShoreTile puts the shore stamp's origin.
//
// PlaceIsoTile always grows +X/+Y from the foundation center (cell X =
// CenterCell.X + col, cell Y = CenterCell.Y + row), so a piece of size w x h
// anchored at the trigger cell covers [x, x+w-1] x [y, y+h-1]. Water inside
// that rectangle is fatal: the per-cell acceptance gate rejects it, and the
// first rejection abandons the whole footprint (PlaceIsoTile returns on the
// spot), which leaves the water-adjacent cell bare.
//
// The shipped image's own anchor table (0xABDB64) would place the shift, but
// it sits in the uninitialised tail of .data with no writer anywhere in the
// binary, so it is all zero and the piece runs straight into the water on its
// +X / +Y side. This helper supplies the shift instead.
//
// Two anchors are tried, in this order:
//
// 1. The piece's own facing (ShoreFacesEast / ShoreFacesSouth): the art is
//    drawn against the water on one edge, so the trigger cell has to end up on
//    that edge and the stamp - which only grows +X/+Y - must be pulled back by
//    w-1 in X and/or h-1 in Y.  Used only when that rectangle is water-clear.
//    The search below happens to return the same anchor for every piece whose
//    water is on a SIDE, but not for the corner (diagonal) groups NE 35/36,
//    SW 39/40 and SE 33/34: the water they must dodge is on a corner the
//    zero-shift rectangle never covers, so the search stops one step short and
//    the corner art ends up painted one row/column into the land - over cells
//    that then keep the corner art even though they have water on a side of
//    their own (the bend defect).  This anchor is what fixes those.
//
// 2. Otherwise it looks at the four placements the trigger allows - no shift,
//    either single shift, both - and keeps the LEAST displaced one whose
//    rectangle holds none of the water cells the mask names.
//    Least-displacement matters: shifting further than the water requires
//    pushes the origin onto a cell an earlier piece has already stamped, which
//    is the failure the rectangle check alone would miss.
//    Ties (w == h, both single shifts clear) go to the X shift by loop order.
//
// `mask` is TileNeighbourMask's: NE 0x01, E 0x02, SE 0x04, S 0x08, SW 0x10,
// W 0x20, NW 0x40, N 0x80.
// ---------------------------------------------------------------------------

// Does the rectangle [dx, dx+w-1] x [dy, dy+h-1], taken relative to the
// trigger cell, cover any of the trigger's water neighbours?
static bool FootprintCoversWater(int mask, int dx, int dy, int w, int h)
{
    static const struct { int bit; int ox; int oy; } kNeighbours[8] =
    {
        { 0x80,  0, -1 }, { 0x01,  1, -1 }, { 0x02,  1,  0 }, { 0x04,  1,  1 },
        { 0x08,  0,  1 }, { 0x10, -1,  1 }, { 0x20, -1,  0 }, { 0x40, -1, -1 },
    };

    for (int i = 0; i < 8; ++i)
    {
        if ((mask & kNeighbours[i].bit) == 0)
            continue;
        const int ox = kNeighbours[i].ox;
        const int oy = kNeighbours[i].oy;
        if (ox >= dx && ox <= dx + w - 1 && oy >= dy && oy <= dy + h - 1)
            return true;
    }
    return false;
}

// Which edge of the piece its art is drawn against water on, read straight off
// the n12 dispatch in SelectShoreTile: a group only reaches the n12 it names
// when the trigger cell has water on that side, so the group itself says which
// side the piece faces. 6..16 and 22 come from the E-bearing branches (E,
// N+E, E+S) and 33..36 from the NE / SE fallbacks; 1..8, 13, 29, 31..34 and
// 39/40 come from the S-bearing ones (S, S+W, E+S) and the SW / SE fallbacks.
static bool ShoreFacesEast(int n12)
{
    switch (n12)
    {
    case 6:  case 7:  case 8:  case 9:  case 10: case 11: case 12: case 13:
    case 14: case 15: case 16: case 22:
    case 33: case 34: case 35: case 36:
        return true;
    default:
        return false;
    }
}

static bool ShoreFacesSouth(int n12)
{
    switch (n12)
    {
    case 1:  case 2:  case 3:  case 4:  case 5:  case 6:  case 7:  case 8:
    case 13: case 29: case 31: case 32: case 33: case 34:
    case 39: case 40:
        return true;
    default:
        return false;
    }
}

static CellStruct ShoreStampOffset(int n12, int mask)
{
    CellStruct offset;
    offset.X = 0;
    offset.Y = 0;

    const int idx = n12 - 1;
    if (idx < 0 || idx >= 42)
        return offset;

    const int w = kShoreFootprints[idx].w;
    const int h = kShoreFootprints[idx].h;

    // The anchor the piece's art asks for: the trigger cell sits on the piece's
    // water edge, so the stamp (which only grows +X/+Y) has to be pulled back
    // to keep its far edge there.
    CellStruct facing;
    facing.X = ShoreFacesEast(n12) ? static_cast<int16_t>(-(w - 1)) : 0;
    facing.Y = ShoreFacesSouth(n12) ? static_cast<int16_t>(-(h - 1)) : 0;
    if ((facing.X != 0 || facing.Y != 0)
        && !FootprintCoversWater(mask, facing.X, facing.Y, w, h))
        return facing;

    int bestScore = 0;
    bool found = false;

    for (int iy = 0; iy < 2; ++iy)
    {
        for (int ix = 0; ix < 2; ++ix)
        {
            const int dx = (ix != 0) ? -(w - 1) : 0;
            const int dy = (iy != 0) ? -(h - 1) : 0;
            if (FootprintCoversWater(mask, dx, dy, w, h))
                continue;

            const int score = ((dx < 0) ? -dx : dx) + ((dy < 0) ? -dy : dy);
            if (!found || score < bestScore)
            {
                found = true;
                bestScore = score;
                offset.X = static_cast<int16_t>(dx);
                offset.Y = static_cast<int16_t>(dy);
            }
        }
    }

    // Water on both sides of a piece this wide: no placement is clear, so fall
    // back to the trigger cell itself, exactly as a zero anchor would.
    return offset;
}

// Waterfall pieces - GenerateDelta's river-mouth dressing. Measured from the
// released w-a- .. w-d- tiles: both theaters share the same geometry (only the
// file sizes differ). Family order matches the delta's direction switch and the
// nIdx_0..3 mapping: [0] East = W-b-, [1] West = W-d-, [2] South = W-a-,
// [3] North = W-c-. The four pieces are -01 .. -04, -02 being the thin one.
static const IsoFootprint kWaterfallFootprints[4][4] =
{
    {   // [0] East - W-b-
        { 4, 2, 0xFFULL, { 4, 4, 0, 0, 4, 4, 0, 0 } },
        { 4, 1, 0xFULL,  { 4, 4, 0, 0 } },
        { 4, 2, 0xFFULL, { 4, 4, 0, 0, 4, 4, 0, 0 } },
        { 4, 2, 0xFFULL, { 4, 4, 0, 0, 4, 4, 0, 0 } }
    },
    {   // [1] West - W-d-
        { 2, 2, 0xFULL, { 4, 4, 4, 4 } },
        { 2, 1, 0x3ULL, { 4, 4 } },
        { 2, 2, 0xFULL, { 4, 4, 4, 4 } },
        { 2, 2, 0xFULL, { 4, 4, 4, 4 } }
    },
    {   // [2] South - W-a-
        { 2, 4, 0xFFULL, { 4, 4, 4, 4, 0, 0, 0, 0 } },
        { 1, 4, 0xFULL,  { 4, 4, 0, 0 } },
        { 2, 4, 0xFFULL, { 4, 4, 4, 4, 0, 0, 0, 0 } },
        { 2, 4, 0xFFULL, { 4, 4, 4, 4, 0, 0, 0, 0 } }
    },
    {   // [3] North - W-c-
        { 2, 2, 0xFULL, { 4, 4, 4, 4 } },
        { 1, 2, 0x3ULL, { 4, 4 } },
        { 2, 2, 0xFULL, { 4, 4, 4, 4 } },
        { 2, 2, 0xFULL, { 4, 4, 4, 4 } }
    },
};

// Cliff set - 40 pieces, k = tile - shoreTileIndex_ (CliffSet). Measured from
// the released cliff01 .. cliff40 tiles; cliff41/42 and cliff33a/34a exist as
// extra art but lie outside TilesInSet = 40, so they carry no tile index.
static const IsoFootprint kCliffFootprints[40] =
{
    { 2, 3, 0x2DULL, { 4, 0, 4, 0 } },        // cliff01
    { 1, 2, 0x3ULL,  { 4, 0 } },              // cliff02
    { 2, 3, 0x2DULL, { 4, 0, 4, 0 } },        // cliff03
    { 2, 3, 0x2DULL, { 4, 0, 4, 0 } },        // cliff04
    { 2, 2, 0xFULL,  { 4, 4, 0, 0 } },        // cliff05
    { 2, 2, 0xFULL,  { 4, 4, 0, 0 } },        // cliff06
    { 2, 2, 0xFULL,  { 4, 4, 0, 0 } },        // cliff07
    { 1, 2, 0x3ULL,  { 4, 0 } },              // cliff08
    { 2, 2, 0x7ULL,  { 4, 0, 0 } },           // cliff09
    { 2, 2, 0x7ULL,  { 4, 0, 0 } },           // cliff10
    { 2, 2, 0x7ULL,  { 4, 0, 0 } },           // cliff11
    { 1, 1, 0x1ULL,  { 0 } },                 // cliff12
    { 1, 1, 0x1ULL,  { 0 } },                 // cliff13
    { 1, 1, 0x1ULL,  { 0 } },                 // cliff14
    { 2, 2, 0xFULL,  { 4, 0, 4, 0 } },        // cliff15
    { 2, 2, 0xFULL,  { 4, 0, 4, 0 } },        // cliff16
    { 2, 2, 0xFULL,  { 4, 0, 4, 0 } },        // cliff17
    { 2, 1, 0x3ULL,  { 4, 0 } },              // cliff18
    { 3, 2, 0x33ULL, { 4, 0, 4, 0 } },        // cliff19
    { 3, 2, 0x33ULL, { 4, 0, 4, 0 } },        // cliff20
    { 3, 2, 0x33ULL, { 4, 0, 4, 0 } },        // cliff21
    { 2, 1, 0x3ULL,  { 4, 0 } },              // cliff22
    { 2, 1, 0x3ULL,  { 4, 4 } },              // cliff23
    { 2, 1, 0x3ULL,  { 4, 4 } },              // cliff24
    { 2, 1, 0x3ULL,  { 4, 4 } },              // cliff25
    { 1, 1, 0x1ULL,  { 4 } },                 // cliff26
    { 2, 2, 0x7ULL,  { 4, 4, 4 } },           // cliff27
    { 2, 2, 0xEULL,  { 4, 4, 4 } },           // cliff28
    { 1, 1, 0x1ULL,  { 4 } },                 // cliff29
    { 1, 1, 0x1ULL,  { 4 } },                 // cliff30
    { 2, 2, 0x7ULL,  { 4, 4, 4 } },           // cliff31
    { 2, 2, 0xEULL,  { 4, 4, 4 } },           // cliff32
    { 1, 1, 0x1ULL,  { 4 } },                 // cliff33
    { 1, 1, 0x1ULL,  { 4 } },                 // cliff34
    { 1, 2, 0x3ULL,  { 4, 4 } },              // cliff35
    { 1, 2, 0x3ULL,  { 4, 4 } },              // cliff36
    { 1, 2, 0x3ULL,  { 4, 4 } },              // cliff37
    { 1, 1, 0x1ULL,  { 4 } },                 // cliff38
    { 1, 1, 0x1ULL,  { 4 } },                 // cliff39
    { 1, 1, 0x1ULL,  { 4 } },                 // cliff40
};

// Cliff/Water pieces - 28, k = tile - waterCliffsIndex_ (WaterCliffs).
static const IsoFootprint kCliffWaterFootprints[28] =
{
    { 2, 3, 0x2DULL, { 4, 0, 4, 0 } },        // wcliff01
    { 1, 2, 0x3ULL,  { 4, 0 } },              // wcliff02
    { 2, 3, 0x2DULL, { 4, 0, 4, 0 } },        // wcliff03
    { 2, 3, 0x2DULL, { 4, 0, 4, 0 } },        // wcliff04
    { 2, 2, 0xFULL,  { 4, 4, 0, 0 } },        // wcliff05
    { 2, 2, 0xFULL,  { 4, 4, 0, 0 } },        // wcliff06
    { 2, 2, 0xFULL,  { 4, 4, 0, 0 } },        // wcliff07
    { 1, 2, 0x3ULL,  { 4, 0 } },              // wcliff08
    { 2, 2, 0x7ULL,  { 4, 0, 0 } },           // wcliff09
    { 2, 2, 0xFULL,  { 4, 0, 0, 0 } },        // wcliff10
    { 2, 2, 0x7ULL,  { 4, 0, 0 } },           // wcliff11
    { 1, 1, 0x1ULL,  { 0 } },                 // wcliff12
    { 1, 1, 0x1ULL,  { 0 } },                 // wcliff13
    { 1, 1, 0x1ULL,  { 0 } },                 // wcliff14
    { 2, 2, 0xFULL,  { 4, 0, 4, 0 } },        // wcliff15
    { 2, 2, 0xFULL,  { 4, 0, 4, 0 } },        // wcliff16
    { 2, 2, 0xFULL,  { 4, 0, 4, 0 } },        // wcliff17
    { 2, 1, 0x3ULL,  { 4, 0 } },              // wcliff18
    { 3, 2, 0x33ULL, { 4, 0, 4, 0 } },        // wcliff19
    { 3, 2, 0x33ULL, { 4, 0, 4, 0 } },        // wcliff20
    { 3, 2, 0x33ULL, { 4, 0, 4, 0 } },        // wcliff21
    { 2, 1, 0x3ULL,  { 4, 0 } },              // wcliff22
    { 2, 3, 0x3DULL, { 4, 0, 4, 0, 0 } },     // wcliff23
    { 1, 3, 0x7ULL,  { 0, 0, 0 } },           // wcliff24
    { 3, 1, 0x7ULL,  { 0, 0, 0 } },           // wcliff25
    { 2, 2, 0xFULL,  { 4, 0, 0, 0 } },        // wcliff26
    { 2, 2, 0xFULL,  { 4, 0, 0, 0 } },        // wcliff27
    { 3, 2, 0x37ULL, { 4, 0, 0, 4, 0 } },     // wcliff28
};

// Destroyable Cliffs - 2, k = tile - destroyableCliffsIndex_.
static const IsoFootprint kDestroyableCliffFootprints[2] =
{
    { 6, 4, 0x7BFFDEULL,
      { 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 } },  // dcliff01
    { 4, 6, 0x6FFFF6ULL,
      { 4, 0, 4, 4, 0, 0, 4, 4, 0, 0, 4, 4, 0, 0, 4, 4, 0, 0, 4, 0 } },  // dcliff02
};

// The footprint of one isotile, resolved from the family tables by the very
// rule PlaceIsoTile applies: the shore set (42), the cliff set (40), the
// cliff/water pieces (28), the destroyable cliffs (2) and the four waterfall
// sets (4 each). nullptr for a tile that is none of them.
//
// sub_5A6C10 (PlaceWaterDetailTile) stamps whatever tile it is handed, so it
// needs the same lookup the foundation stamp uses - that is what this helper
// is for.
static const IsoFootprint* FindFamilyFootprint(
    int tile, int shorePieces, int shoreTileIndex, int waterCliffsIndex,
    int destroyableCliffsIndex, const int waterFamily4Base[4])
{
    if (shorePieces >= 0 && tile >= shorePieces && tile < shorePieces + 42)
        return &kShoreFootprints[tile - shorePieces];
    if (shoreTileIndex >= 0 && tile >= shoreTileIndex && tile < shoreTileIndex + 40)
        return &kCliffFootprints[tile - shoreTileIndex];
    if (waterCliffsIndex >= 0 && tile >= waterCliffsIndex &&
        tile < waterCliffsIndex + 28)
        return &kCliffWaterFootprints[tile - waterCliffsIndex];
    if (destroyableCliffsIndex >= 0 && tile >= destroyableCliffsIndex &&
        tile < destroyableCliffsIndex + 2)
        return &kDestroyableCliffFootprints[tile - destroyableCliffsIndex];
    for (int f = 0; f < 4; ++f)
    {
        if (waterFamily4Base[f] >= 0 && tile >= waterFamily4Base[f] &&
            tile < waterFamily4Base[f] + 4)
            return &kWaterfallFootprints[f][tile - waterFamily4Base[f]];
    }
    return nullptr;
}

// [terrain shaping] The public read-only query entry point: the new translation unit
// (MapGenTerrainShape.cpp) uses it to reach the piece geometry for its "cell pre-check"
// and "seam arbitration" without touching this file's static arrays.
const IsoFootprint* RandomMapGenerator::FootprintForTile(int tile) const
{
    return FindFamilyFootprint(tile, shorePieces_, shoreTileIndex_,
                               waterCliffsIndex_, destroyableCliffsIndex_,
                               waterFamily4Base_);
}

// The two 42-entry variant tables sub_57B440 consults when an existing shore
// piece and the one being placed share a cell: dword_82A7F4 @0x82A7F4 ("side"
// id per shore variant) and dword_82A89C @0x82A89C (turn id), both int[42] read
// straight out of the image.
static const int kShoreVariantSide[42] =
{
    0, 0, 0, 1, 2, 3, 4, 4, 5, 5, 5, 6, 7, 8, 9, 9, 10, 10, 10, 11, 12,
    13, 14, 14, 15, 15, 15, 16, 17, 18, 19, 19, 20, 20, 21, 21, 22, 22, 23,
    23, 24, 25
};
static const int kShoreVariantTurn[42] =
{
    4, 4, 4, 4, 4, 4, 3, 3, 2, 2, 2, 2, 2, 2, 1, 1, 0, 0, 0, 0, 0,
    0, 7, 7, 6, 6, 6, 6, 6, 6, 5, 5, 3, 3, 1, 1, 7, 7, 5, 5, 4, 4
};

// Family bases for the two gate helpers below (all filled from the theater INI;
// -1 = the key was missing, which the helpers treat as "family absent").
struct TileFamilyBases
{
    int cliff;          // CliffSet          (40 wide)
    int waterCliffs;    // WaterCliffs       (28 wide)
    int destroyable;    // DestroyableCliffs  (2 wide)
    int ramps;          // CliffRamps        (20 wide)
    int caves;          // WaterCaves         (4 wide)
    int bridge;         // BridgeSet         (16 wide)
    int woodBridge;     // WoodBridgeSet     (16 wide)
    int waterfall[4];   // East, West, South, North (4 each)
};

// sub_578D80 (0x578D80) - may `tile` be placed on foundation cell `h`?
// The four waterfall families only restrict their FIRST and LAST piece, by the
// cell's position inside the foundation.
static bool TileFitsFoundation(const TileFamilyBases& b, int tile, int h)
{
    if (b.cliff >= 0 && tile >= b.cliff && tile < b.cliff + 40)
        return true;                                     // 0x578d8f
    if (b.waterfall[0] >= 0 && tile >= b.waterfall[0] && tile < b.waterfall[0] + 4)
        return (tile == b.waterfall[0] || tile == b.waterfall[0] + 3)
                   ? (h != 0 && h != 4) : true;          // East  0x578dae
    if (b.waterfall[1] >= 0 && tile >= b.waterfall[1] && tile < b.waterfall[1] + 4)
        return (tile == b.waterfall[1] || tile == b.waterfall[1] + 3)
                   ? (h != 1 && h != 3) : true;          // West  0x578de2
    if (b.waterfall[2] >= 0 && tile >= b.waterfall[2] && tile < b.waterfall[2] + 4)
        return (tile == b.waterfall[2] || tile == b.waterfall[2] + 3)
                   ? (h >= 2) : true;                    // South 0x578e0b
    if (b.waterfall[3] >= 0 && tile >= b.waterfall[3] && tile < b.waterfall[3] + 4)
        return (tile == b.waterfall[3] || tile == b.waterfall[3] + 3)
                   ? (h != 2 && h != 3) : true;          // North 0x578e33
    return b.ramps >= 0 && tile >= b.ramps && tile < b.ramps + 20;  // 0x578d93
}

// sub_4863D0 (0x4863D0) - does the cell already carry a tile of one of the
// cliff-like families? Same waterfall arms as above, but read off the CELL
// (tile at +0x38, Height at +0x11A).
static bool IsCliffFamilyCell(const TileFamilyBases& b, const MapCell* cell)
{
    const int t = cell->IsoTileTypeIndex;
    if (b.cliff >= 0 && t >= b.cliff && t < b.cliff + 40)
        return true;                                     // 0x4863dc
    if (b.waterfall[0] >= 0 && t >= b.waterfall[0] && t < b.waterfall[0] + 4)
        return (t == b.waterfall[0] || t == b.waterfall[0] + 3)
                   ? (cell->Height != 0 && cell->Height != 4) : true;
    if (b.waterfall[1] >= 0 && t >= b.waterfall[1] && t < b.waterfall[1] + 4)
        return (t == b.waterfall[1] || t == b.waterfall[1] + 3)
                   ? (cell->Height != 1 && cell->Height != 3) : true;
    if (b.waterfall[2] >= 0 && t >= b.waterfall[2] && t < b.waterfall[2] + 4)
        return (t == b.waterfall[2] || t == b.waterfall[2] + 3)
                   ? (cell->Height >= 2) : true;
    if (b.waterfall[3] >= 0 && t >= b.waterfall[3] && t < b.waterfall[3] + 4)
        return (t == b.waterfall[3] || t == b.waterfall[3] + 3)
                   ? (cell->Height != 2 && cell->Height != 3) : true;
    if (b.ramps >= 0 && t >= b.ramps && t < b.ramps + 20) return true;
    if (b.caves >= 0 && t >= b.caves && t < b.caves + 4) return true;
    if (b.bridge >= 0 && t >= b.bridge && t < b.bridge + 16) return true;
    if (b.woodBridge >= 0 && t >= b.woodBridge && t < b.woodBridge + 16) return true;
    if (b.destroyable >= 0 && t >= b.destroyable && t < b.destroyable + 2) return true;
    return b.waterCliffs >= 0 && t >= b.waterCliffs && t < b.waterCliffs + 28;
}

bool RandomMapGenerator::PlaceIsoTile(int lo, int hi, int level, int genCode,
                                      bool* placed, int flag)
{
    // Vanilla also asserts CurrentBuildingType->WhatAmI() == 0x12
    // (IsotileType) and a non-null GetImage(); here the family tables stand in
    // for the image, so a tile with no tabulated geometry cannot be placed.
    if (flag != 0)
        genCode = 0;                                  // 0x57b463

    // 1. Geometry lookup by tile index. Tabulated: the shore set (42), the
    //    cliff set (40), the cliff/water pieces (28), the destroyable cliffs
    //    (2) and the four waterfall sets (4 each). A -1 base (missing INI key)
    //    never matches, and the lookup is by explicit range so a tile of one
    //    family can never borrow another family's table.
    const int tile = currentBuildingType_;
    const IsoFootprint* fp = nullptr;
    if (shorePieces_ >= 0 && tile >= shorePieces_ && tile < shorePieces_ + 42)
        fp = &kShoreFootprints[tile - shorePieces_];
    else if (shoreTileIndex_ >= 0 && tile >= shoreTileIndex_ &&
             tile < shoreTileIndex_ + 40)
        fp = &kCliffFootprints[tile - shoreTileIndex_];
    else if (waterCliffsIndex_ >= 0 && tile >= waterCliffsIndex_ &&
             tile < waterCliffsIndex_ + 28)
        fp = &kCliffWaterFootprints[tile - waterCliffsIndex_];
    else if (destroyableCliffsIndex_ >= 0 && tile >= destroyableCliffsIndex_ &&
             tile < destroyableCliffsIndex_ + 2)
        fp = &kDestroyableCliffFootprints[tile - destroyableCliffsIndex_];
    else
    {
        for (int f = 0; f < 4 && fp == nullptr; ++f)
        {
            if (waterFamily4Base_[f] >= 0 && tile >= waterFamily4Base_[f] &&
                tile < waterFamily4Base_[f] + 4)
                fp = &kWaterfallFootprints[f][tile - waterFamily4Base_[f]];
        }
    }
    if (fp == nullptr)
        return false;                                 // no image: 0x57b486
    if (fp->h <= 0)
        return true;                                  // 0x57b49c
    if (shoreTileIndex_ >= 0 && tile >= shoreTileIndex_ && tile < shoreTileIndex_ + 40
        && !CliffFootprintFits(GetCellAt(foundationPreview_.CenterCell.X,
                                        foundationPreview_.CenterCell.Y),
                               tile - shoreTileIndex_ + 1, level))
    {
        if (placed) *placed = false;
        return false;
    }

    TileFamilyBases families;
    families.cliff       = shoreTileIndex_;           // CliffSet
    families.waterCliffs = waterCliffsIndex_;
    families.destroyable = destroyableCliffsIndex_;
    families.ramps       = cliffRampsIndex_;
    families.caves       = waterCavesIndex_;
    families.bridge      = bridgeSetIndex_;
    families.woodBridge  = woodBridgeSetIndex_;
    for (int f = 0; f < 4; ++f)
        families.waterfall[f] = waterFamily4Base_[f];

    const int cx = foundationPreview_.CenterCell.X;
    const int cy = foundationPreview_.CenterCell.Y;
    int zIndex = 0;                                   // occupied-cell counter
    const bool shoreImage = shorePieces_ >= 0 && tile >= shorePieces_ && tile < shorePieces_ + 42;
    struct ShoreFrameWrite {
        MapCell* cell;
        WorkCell* owner;
        int sub, level;
    };
    std::array<ShoreFrameWrite, 64> shoreFrames;
    size_t shoreFrameCount = 0;

    // 2. Foundation loop (0x57b4a2): rows [0, h) then cols [0, w). The image
    //    entry for a cell is the occupied mask; cells without one are skipped
    //    (vanilla: a null frame pointer).
    for (int row = 0; row < fp->h; ++row)
    {
        for (int col = 0; col < fp->w; ++col)
        {
            if (((fp->mask >> (row * fp->w + col)) & 1ULL) == 0)
                continue;                             // frame == null
            const int z = fp->z[zIndex];
            ++zIndex;

            const int x = cx + col;
            const int y = cy + row;
            if (!CellExists(x, y))
                continue;                             // 0x57b516
            MapCell*  cell = cellSlots_[slotStride_ * y + x];
            const int h = col + row * fp->w;          // 0x57b555

            // 3. Occupancy preamble (0x57b571 - 0x57b628), driven by the work
            //    cell's generation code (sub_5A00C0 reads, sub_5A0090 marks).
            //    flag forces the code to 0, so only the second variant table is
            //    consulted.
            WorkCell& work = workCells_[x + size_.workSide * y];
            const int wc = (flag != 0) ? 0 : work.data[14];
            bool markShoreOwner = false;

            // Port extension: record per-footprint-cell stamp/block outcomes for
            // CliffSet pieces so RepairCliffPieces can fix swallowed pieces.
            const auto recordCliff = [&](int okx)
            {
                if (genCode == -1 && shoreTileIndex_ >= 0
                    && tile >= shoreTileIndex_ && tile < shoreTileIndex_ + 40)
                {
                    cliffStamps_.push_back(
                        { static_cast<int16_t>(cx), static_cast<int16_t>(cy),
                          static_cast<int16_t>(x), static_cast<int16_t>(y),
                          static_cast<uint8_t>(tile - shoreTileIndex_ + 1),
                          static_cast<uint8_t>(h),
                          static_cast<int8_t>(z),
                          static_cast<uint8_t>(okx) });
                }
            };

            if (genCode == -1 && shoreTileIndex_ >= 0
                && tile >= shoreTileIndex_ && tile < shoreTileIndex_ + 40
                && cell->IsoTileTypeIndex >= shoreTileIndex_
                && cell->IsoTileTypeIndex < shoreTileIndex_ + 40)
            {
                recordCliff(0);
                continue;
            }

            if (flag == 0 && wc > 0 && wc != genCode && genCode != -1)
            {
                if (!IsPlaceholderTile(cell))
                {
                    const int nOld = cell->IsoTileTypeIndex - shorePieces_;
                    const int nNew = tile - shorePieces_;
                    if (nOld < 0 || nNew < 0 || nOld > 41 || nNew > 41 ||
                        kShoreVariantSide[nOld] != kShoreVariantSide[nNew])
                    {
                        if (placed)
                            *placed = false;          // 0x57b718
                        return false;
                    }
                    return true;                      // 0x57b703
                }
                if (shoreImage) markShoreOwner = true;
                else work.data[14] = genCode;          // 0x57b623
            }
            else if (wc == genCode)                   // LABEL_19 -> LABEL_20
            {
                const int nOld = cell->IsoTileTypeIndex - shorePieces_;
                const int nNew = tile - shorePieces_;
                if (nOld >= 0 && nNew >= 0 && nOld <= 41 && nNew <= 41)
                {
                    int d = kShoreVariantTurn[nOld] - kShoreVariantTurn[nNew];
                    if (d < 0)
                        d = -d;
                    if (d >= 3 && d <= 5)
                    {
                        if (placed)
                            *placed = false;          // 0x57b72b
                        return false;
                    }
                }
            }
            else if (!IsPlaceholderTile(cell))
            {
                if (genCode != -1)
                {
                    if (placed)
                        *placed = false;              // LABEL_58 / 0x57b77d
                    return false;
                }
                if (shoreTileIndex_ >= 0 && tile >= shoreTileIndex_
                    && tile < shoreTileIndex_ + 40)
                    recordCliff(0);
                continue;                             // LABEL_36: leave it be
            }
            else
            {
                if (shoreImage) markShoreOwner = true;
                else work.data[14] = genCode;          // 0x57b6cc
            }

            // 4. LABEL_32 - the per-cell acceptance gate (0x57b64a): the stamp
            //    only replaces placeholder cells, or cells already carrying a
            //    tile inside the caller's [lo, hi] range.
            if (IsPlaceholderTile(cell) ||
                (cell->IsoTileTypeIndex >= lo && cell->IsoTileTypeIndex <= hi))
            {
                // The Height byte names a cell inside the tile's OWN image, and
                // it has to be one that exists - RecalcAttributes wipes the cell
                // (tile -> 0xFFFF, Height -> 0, Slope -> 0) as soon as
                // TileCellHasFrame(tile, Height) answers false.
                //
                // The footprint's cell index is not that number: RA2's cliff,
                // shore and waterfall art is one cell per TMP (every clat*.tem
                // in the theater is CellsInX = CellsInY = 1), while the
                // footprints here are 2 x 2 up to 2 x 3. Writing h verbatim
                // therefore pointed at cells the art does not have and every
                // fresh cliff/ramp tile was wiped again on the next recalc.
                // Vanilla writes the index inside the tile's CellsInX x CellsInY
                // image grid (sub_57B440: mov [esi+11Ah], bl), so keep h only
                // when the tile really has that cell.
                int subCell = h;
                if (const TileCellAttr* first = TileCellAttrAt(tile, 0))
                {
                    const int cells = first->cellsInX * first->cellsInY;
                    if (cells > 0 && h >= cells)
                        subCell = 0;
                }

                // The corner pass can meet an incompatible frame later
                // in its footprint. Keep the earlier images and water
                // ownership until the entire new shore has passed.
                if (shoreImage) {
                    shoreFrames[shoreFrameCount++] = {cell, markShoreOwner ? &work : nullptr, subCell, level + z};
                    continue;
                }
                cell->IsoTileTypeIndex = tile;
                cell->Height           = subCell;
                cell->Level            = level + z;
                if (shoreTileIndex_ >= 0 && tile >= shoreTileIndex_ &&
                    tile < shoreTileIndex_ + 40)
                    recordCliff(1);
                continue;                             // LABEL_36
            }

            // 5. Rejection (0x57b774): a cliff-like existing tile that cannot
            //    take this piece clears the caller's success flag.
            const bool existingIsShore =
                (cell->IsoTileTypeIndex >= shorePieces_ &&
                 cell->IsoTileTypeIndex < shorePieces_ + 42);
            if ((existingIsShore && TileFitsFoundation(families, tile, h)) ||
                (tile >= shorePieces_ && tile < shorePieces_ + 42 &&
                 IsCliffFamilyCell(families, cell)))
            {
                if (placed)
                    *placed = false;                  // 0x57b77d
            }
            if (shoreTileIndex_ >= 0 && tile >= shoreTileIndex_
                && tile < shoreTileIndex_ + 40)
                recordCliff(0);
            return false;                             // 0x57b6aa
        }
    }

    for (size_t i = 0; i < shoreFrameCount; ++i) {
        const auto& write = shoreFrames[i];
        write.cell->IsoTileTypeIndex = tile;
        write.cell->Height = write.sub;
        write.cell->Level = write.level;
        if (write.owner) write.owner->data[14] = genCode;
    }
    if (placed)
        *placed = true;
    return true;                                      // 0x57b6b3
}

// ---------------------------------------------------------------------------
// RepairCliffPieces - PORT-ONLY post pass (runs right after CorrectCliffTiles).
//
// Westwood's PlaceCliffs has two unfixed corner cases left in the final map:
//
//  A. A multi-cell CliffSet piece has footprint cells that were already taken
//     by a CliffRamp piece (carved earlier by the region ramp builder) or by
//     another CliffSet piece. PlaceIsoTile skips those cells (or aborts the
//     whole stamp midway), so the multi-cell art is left half-rendered:
//       - retain each surviving wall/foot pair as the matching small piece
//         C2, C8, C18 or C22, preserving its facade direction;
//       - use the matching single wall or flat C12..C14 foot only for cells
//         that cannot form a complete pair.
//
// Only art (IsoTileTypeIndex / Height) is changed; Level, marks, SlopeIndex
// and the RNG stream are never touched.
// ---------------------------------------------------------------------------
void RandomMapGenerator::RepairCliffPieces()
{
    if (shoreTileIndex_ < 0)
    {
        cliffStamps_.clear();
        return;
    }

    const auto isCliffTile = [&](int t)
    {
        return t >= shoreTileIndex_ && t < shoreTileIndex_ + 40;
    };

    // CorrectCliffTiles swaps pieces inside these slot clusters, so a surviving
    // cell of a damaged piece may carry any cluster mate afterwards. Arguments
    // are 0-BASED family indices (tile - shoreTileIndex_, 0..39):
    //   slots 4-6  -> 3..5   slots 8-10 -> 7..9    slots 11-13 -> 10..12
    //   slots 14-16-> 13..15 slots 22-24 -> 21..23 slots 34-36 -> 33..35
    const auto clusterOf = [](int s) -> int
    {
        if (s >= 4  && s <= 6)  return 1;
        if (s >= 8  && s <= 10) return 2;
        if (s >= 11 && s <= 13) return 3;
        if (s >= 14 && s <= 16) return 4;
        if (s >= 22 && s <= 24) return 5;
        if (s >= 34 && s <= 36) return 6;
        return 0;
    };

    const auto stillHoldsPiece = [&](MapCell* c, int slot1)
    {
        if (c == nullptr || !isCliffTile(c->IsoTileTypeIndex))
            return false;
        const int idx = c->IsoTileTypeIndex - shoreTileIndex_;
        const int cluster = clusterOf(slot1 - 1);
        return idx == slot1 - 1 || (cluster != 0 && clusterOf(idx) == cluster);
    };

    const auto writeTile = [&](int x, int y, int tile, int height)
    {
        if (!CellExists(static_cast<int16_t>(x), static_cast<int16_t>(y)))
            return;
        MapCell* c = CellAt(static_cast<int16_t>(x), static_cast<int16_t>(y));
        DiagLog("CLIFF-REPAIR (%d,%d) t%d/h%d -> t%d/h%d L%d",
                x, y, c->IsoTileTypeIndex, c->Height, tile, height, c->Level);
        c->IsoTileTypeIndex = tile;
        c->Height           = static_cast<uint8_t>(height);
    };

    const int tFlatBase = shoreTileIndex_ + 11;  // C12..C14 flat caps, z0

    // ---- A. damaged multi-cell pieces (outcomes are contiguous per piece) ---
    size_t i = 0;
    while (i < cliffStamps_.size())
    {
        const CliffStampOutcome& first = cliffStamps_[i];
        size_t j = i;
        int blockedMask = 0;
        while (j < cliffStamps_.size()
               && cliffStamps_[j].ox == first.ox
               && cliffStamps_[j].oy == first.oy
               && cliffStamps_[j].slot == first.slot)
        {
            if (!cliffStamps_[j].ok)
                blockedMask |= 1 << cliffStamps_[j].h;
            ++j;
        }

        if (blockedMask != 0)
        {
            int baseLevel = -1;
            for (size_t k = i; k < j; ++k)
            {
                const CliffStampOutcome& o = cliffStamps_[k];
                MapCell* c = GetCellAt(o.x, o.y);
                if (o.ok && stillHoldsPiece(c, first.slot))
                {
                    baseLevel = c->Level - o.z;
                    break;
                }
            }
            if (baseLevel >= 0)
            {
                int missingMask = 0;
                for (size_t k = i; k < j; ++k)
                {
                    const CliffStampOutcome& o = cliffStamps_[k];
                    const MapCell* c = GetCellAt(o.x, o.y);
                    if (!c || !isCliffTile(c->IsoTileTypeIndex)
                        || c->Level != baseLevel + o.z
                        || (CliffSubCellZ(c->IsoTileTypeIndex - shoreTileIndex_ + 1, c->Height) >= 4) != (o.z >= 4))
                        missingMask |= 1 << o.h;
                }
                if (missingMask == 0)
                {
                    i = j;
                    continue;
                }
            }
            const int slot = first.slot;

            const int pairSlot = CliffPairSlot(slot);
            if (pairSlot)
            {
                const bool vertical = pairSlot == 2 || pairSlot == 8;
                for (size_t k=i;k<j;++k)
                {
                    const auto& o=cliffStamps_[k];
                    if (!o.ok || o.z!=4) continue;
                    auto* wall=GetCellAt(o.x,o.y);
                    auto* foot=GetCellAt(o.x+(vertical?0:1),o.y+(vertical?1:0));
                    if (!stillHoldsPiece(wall,slot) || wall->Height!=o.h || !stillHoldsPiece(foot,slot)
                        || CliffSubCellZ(slot,foot->Height)!=0 || wall->Level!=foot->Level+4) continue;
                    writeTile(o.x,o.y,shoreTileIndex_+pairSlot-1,0);
                    writeTile(o.x+(vertical?0:1),o.y+(vertical?1:0),shoreTileIndex_+pairSlot-1,1);
                }
            }
            {
                // A2: take the surviving cells apart into 1x1 pieces.
                for (size_t k = i; k < j; ++k)
                {
                    const CliffStampOutcome& o = cliffStamps_[k];
                    if (!o.ok)
                        continue;
                    MapCell* c = CellAt(o.x, o.y);
                    if (!stillHoldsPiece(c, slot))
                        continue;
                    if (o.z >= 4)
                    {
                        writeTile(o.x, o.y,
                            shoreTileIndex_ + CliffSingleSlot(slot, o.h) - 1, 0);
                    }
                    else
                    {
                        const int pick = (static_cast<int>(o.ox)
                                        + static_cast<int>(o.oy) + o.h) % 3;
                        writeTile(o.x, o.y, tFlatBase + pick, 0);
                    }
                }
            }
        }

        i = j;
    }

    cliffStamps_.clear();
}

// ---------------------------------------------------------------------------
// CliffCellsInX - Array.Items[tile]->CellsInX for a CliffSet tile.
//
// sub_5A17F0 (the cliff correction pass, MapGenMakingSub.cpp) needs the
// family's column count to invert the Height a stamped cliff cell carries:
// Height encodes col + row * CellsInX, so col = Height % CellsInX and
// row = Height / CellsInX recover the cell's offset inside the tile. The port
// tabulates the cliff geometry as kCliffFootprints (above), whose `w` is
// exactly that column count, so this is a range-checked table read. A tile
// outside the 40-wide CliffSet family answers 1, which keeps the caller's
// modulo and division defined.
// ---------------------------------------------------------------------------
int RandomMapGenerator::CliffSubCellZ(int slot, int subCell) const
{
    if (slot < 1 || slot > 40 || subCell < 0)
        return -1;
    const IsoFootprint& fp = kCliffFootprints[slot - 1];
    int zi = 0;
    for (int bit = 0; bit < fp.w * fp.h; ++bit)
    {
        if (((fp.mask >> bit) & 1ULL) == 0)
            continue;
        if (bit == subCell)
            return fp.z[zi];
        ++zi;
    }
    return -1;
}

int RandomMapGenerator::CliffPairSlot(int slot) const
{
    if (slot == 1 || slot == 3 || slot == 4) return 2;
    if (slot >= 5 && slot <= 7) return 8;
    if (slot >= 15 && slot <= 17) return 18;
    if (slot >= 19 && slot <= 21) return 22;
    return 0;
}

int RandomMapGenerator::CliffSingleSlot(int slot, int subCell) const
{
    if (slot < 1 || slot > 40) return 34;
    const IsoFootprint& fp = kCliffFootprints[slot - 1];
    int zi = 0;
    for (int bit = 0; bit < fp.w * fp.h; ++bit)
    {
        if (((fp.mask >> bit) & 1ULL) == 0) continue;
        const int z = fp.z[zi++];
        if (bit == subCell && z == 0)
            return 12 + static_cast<int>(CoordHash(slot, subCell, 0xC41Fu) % 3);
    }
    if (fp.w == 1 && fp.h == 1) return slot;
    if (slot >= 5 && slot <= 8) return 39;
    if (slot >= 9 && slot <= 11) return 34;
    if (slot >= 15 && slot <= 18) return 40;
    if (slot >= 19 && slot <= 25) return 26;
    if (slot == 27 || slot == 28) return 33;
    if (slot == 31 || slot == 32) return 34;
    return 38;
}

int RandomMapGenerator::CliffCellsInX(int tile) const
{
    const int slot = tile - shoreTileIndex_;
    if (slot < 0 || slot >= 40)
        return 1;
    return kCliffFootprints[slot].w;
}

// ---------------------------------------------------------------------------
// IsRampArtCell / IsCliffWallRiding / CliffPieceHitsRamp / TrimCliffPieceForRamp
// - port-only pre-stamp ramp-collision handling for PlaceCliffPiece.
//
// A multi-cell ramp face (3x4 / 4x3 SlopeSetPiece or a builder strip) meets a
// cliff wall in two visually different ways, and they must be told apart:
//
//  * Ramp-top seam: the L8 wall cell is met at its own level (L7/L8) by a ramp
//    cell - the ramp's top row / shoulder. The wall facade then drops onto the
//    ramp face naturally; that facade is REQUIRED art (it fills the notch
//    between a cliff plateau and the ramp top). Removing it leaves a white
//    triangle.
//
//  * Ramp-body ride: every ramp neighbour sits >= 2 levels below the wall and
//    no ramp cell meets it at the top level - the wall was dropped into the
//    ramp corridor and its facade rides down the ramp face, cutting the ramp.
//
// Only the second kind is rejected, and even then the surviving footprint
// cells are re-stamped as smaller CliffSet pieces (C8 vertical strip, or C34a
// / C12-14 single cells) instead of being flattened to t0 - same prescription
// as RepairCliffPieces: a partially covered piece becomes a smaller piece, not
// bare ground.
//
// Eight map neighbours are used (not four orthogonal): the ramp's L8 top meets
// a wall orthogonally while its L4..L6 body sits on the wall's diagonal side,
// and in the iso projection the facade occupies that diagonal space.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::IsRampArtCell(const MapCell* n) const
{
    if (n == nullptr)
        return false;
    if (n->SlopeIndex != 0)
        return true;
    const int t = n->IsoTileTypeIndex;
    return (cliffRampsIndex_ >= 0
            && t >= cliffRampsIndex_ && t < cliffRampsIndex_ + 20)
        || (rampBaseIndex_ >= 0
            && t >= rampBaseIndex_ && t < rampBaseIndex_ + 15)
        || (slopeSetPiecesIndex_ >= 0
            && t >= slopeSetPiecesIndex_ && t < slopeSetPiecesIndex_ + 10);
}

// A "big ramp piece" is the multi-cell SlopeSetPieces family (3x4 / 4x3 faces).
// Its art spans several cells and can reach the diagonal screen space of a wall,
// so a diagonal neighbour of this family can still ride. The single-cell
// families (CliffRamps, RampBase) only paint their own cell and never overlap a
// diagonally placed wall - they are checked on the four orthogonal sides only.
bool RandomMapGenerator::IsBigRampPiece(const MapCell* n) const
{
    if (n == nullptr)
        return false;
    const int t = n->IsoTileTypeIndex;
    return slopeSetPiecesIndex_ >= 0
        && t >= slopeSetPiecesIndex_ && t < slopeSetPiecesIndex_ + 10;
}

bool RandomMapGenerator::IsCliffWallRiding(int wx, int wy, int wallLevel)
{
    // The wall is built on the low cell; its drawn face (the facade the player
    // sees) points AWAY from the high ground, i.e. toward the low side. Only a
    // ramp sitting in front of that facade can be covered by it. A ramp on the
    // side or behind the facade never overlaps it.
    //
    // Step 1: sum the direction vectors of every high neighbour (Level >=
    // wallLevel) to get the "high ground direction". The facade points the
    // opposite way.
    // Step 2: pick the 8-direction index closest to the facade direction.
    // Step 3: only check that direction and its two diagonal neighbours for
    // ramp art (orthogonal: any ramp; diagonal: big multi-cell ramp pieces).
    static const int kDirX[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    static const int kDirY[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };
    // index: 0=N 1=NE 2=E 3=SE 4=S 5=SW 6=W 7=NW

    int highX = 0, highY = 0;
    for (int d = 0; d < 8; ++d)
    {
        const int16_t nx = static_cast<int16_t>(wx + kDirX[d]);
        const int16_t ny = static_cast<int16_t>(wy + kDirY[d]);
        if (!CellExists(nx, ny))
            continue;
        const MapCell* n = CellAt(nx, ny);
        if (n->Level >= wallLevel)
        {
            highX += kDirX[d];
            highY += kDirY[d];
        }
    }
    const int faceX = -highX;
    const int faceY = -highY;

    int bestDir = -1;
    int bestDot = 0;
    int bestLen2 = 1;
    if (faceX == 0 && faceY == 0)
        return false;
    for (int d = 0; d < 8; ++d)
    {
        const int dot = kDirX[d] * faceX + kDirY[d] * faceY;
        if (dot <= 0)
            continue;
        const int dirLen2 = kDirX[d] * kDirX[d] + kDirY[d] * kDirY[d];
        if (bestDir < 0
            || dot * dot * bestLen2 > bestDot * bestDot * dirLen2)
        {
            bestDot = dot;
            bestLen2 = dirLen2;
            bestDir = d;
        }
    }
    if (bestDir < 0)
        return false;

    bool lowRamp = false;
    bool topRamp = false;
    // Only the cell directly in front of the facade can be ridden by the wall.
    // Ramps on the diagonal neighbours beside the facade lead somewhere else
    // and must not count.
    {
        const int d = bestDir;
        const int16_t nx = static_cast<int16_t>(wx + kDirX[d]);
        const int16_t ny = static_cast<int16_t>(wy + kDirY[d]);
        if (CellExists(nx, ny))
        {
            const MapCell* n = CellAt(nx, ny);
            const bool isRamp = (d % 2 == 0) ? IsRampArtCell(n)
                                             : IsBigRampPiece(n);
            if (isRamp)
            {
                if (n->Level <= wallLevel - 2)
                {
                    lowRamp = true;
                    // A large diagonal slope cell only counts as straddling the slope when the slope
                    // surface really reaches below the wall face. CliffSet's faces run along the
                    // orthogonal directions only, so when one of the two diagonal orthogonal neighbours
                    // is not a slope and is no higher than this cell's ground, this is the wall-foot row
                    // meeting flush with the slope's own level (slope top at (x,y-1), slope foot at
                    // (x+1,y-1), wall foot at (x+1,y) - a collinear join); the slope continues the cliff
                    // line instead of being cut off by the wall. Without this gate the height field after
                    // all wall pieces are laid biases high-platform synthesis toward the diagonal and the
                    // removal stage later tears down perfectly good wall pieces.
                    if ((d & 1) != 0)
                    {
                        const MapCell* gx = CellAt(
                            static_cast<int16_t>(wx + kDirX[d]),
                            static_cast<int16_t>(wy));
                        const MapCell* gy = CellAt(
                            static_cast<int16_t>(wx),
                            static_cast<int16_t>(wy + kDirY[d]));
                        const int rl = n->Level;
                        if ((gx != nullptr && !IsRampArtCell(gx)
                             && gx->Level <= rl)
                            || (gy != nullptr && !IsRampArtCell(gy)
                                && gy->Level <= rl))
                        {
                            lowRamp = false;
                        }
                    }
                }
                if (n->Level >= wallLevel - 1)
                    topRamp = true;
            }
        }
    }
    if (lowRamp && !topRamp)
        topRamp = HasRampTopSeam(wx, wy, wallLevel, kDirX[bestDir], kDirY[bestDir]);
    DiagLog("RIDING (%d,%d) L%d faceDir=%d low=%d top=%d",
            wx, wy, wallLevel, bestDir, lowRamp ? 1 : 0, topRamp ? 1 : 0);
    return lowRamp && !topRamp;
}

bool RandomMapGenerator::CliffPieceHitsRamp(const MapCell* anchor, int slot)
{
    if (anchor == nullptr || slot < 1 || slot > 40)
        return false;

    const IsoFootprint& fp = kCliffFootprints[slot - 1];
    const int ax = static_cast<int16_t>(anchor->MapCoords & 0xFFFF);
    const int ay = static_cast<int16_t>((uint32_t)anchor->MapCoords >> 16);
    const int baseLevel = anchor->Level;

    int zIndex = 0;
    for (int row = 0; row < fp.h; ++row)
    {
        for (int col = 0; col < fp.w; ++col)
        {
            if (((fp.mask >> (row * fp.w + col)) & 1ULL) == 0)
                continue;
            const int z = fp.z[zIndex];
            ++zIndex;
            const int x = ax + col;
            const int y = ay + row;
            if (!CellExists(static_cast<int16_t>(x), static_cast<int16_t>(y)))
                continue;
            const MapCell* c = CellAt(static_cast<int16_t>(x),
                                      static_cast<int16_t>(y));
            if (z >= 4)
            {
                // Wall cell: riding the ramp facade is the original conflict.
                if (IsCliffWallRiding(x, y, baseLevel + z))
                    return true;
            }
            else
            {
                // Foot cell: if it lands on ramp art the wall has no base and
                // floats over the ramp body. Treat as a hit so the trim pass
                // can drop the piece instead of stamping a wall without feet.
                if (IsRampArtCell(c))
                    return true;
            }
        }
    }
    return false;
}

// Re-stamp rejected footprints as complete, correctly oriented wall/foot
// pairs first. Remaining cells use directional single walls or C12..C14 feet.
// Only placeholder cells are written, so ramp / plateau art is never touched.
int RandomMapGenerator::TrimCliffPieceForRamp(const MapCell* anchor, int slot)
{
    const IsoFootprint& fp = kCliffFootprints[slot - 1];
    const int ax = static_cast<int16_t>(anchor->MapCoords & 0xFFFF);
    const int ay = static_cast<int16_t>((uint32_t)anchor->MapCoords >> 16);
    const int baseLevel = anchor->Level;

    struct CellRef { int x, y, h, level; };
    std::vector<CellRef> walls;
    std::vector<CellRef> feet;
    int zIndex = 0;
    for (int row = 0; row < fp.h; ++row)
    {
        for (int col = 0; col < fp.w; ++col)
        {
            if (((fp.mask >> (row * fp.w + col)) & 1ULL) == 0)
                continue;
            const int z = fp.z[zIndex++];
            const int x = ax + col;
            const int y = ay + row;
            if (IsPendingPlateauWaterFootprint(x, y)) continue;
            if (!CellExists(static_cast<int16_t>(x), static_cast<int16_t>(y)))
                continue;
            const MapCell* c = CellAt(static_cast<int16_t>(x),
                                      static_cast<int16_t>(y));
            if (!IsPlaceholderTile(c))
                continue;                               // ramp / art: keep it
            const int newLevel = baseLevel + z;
            if (!cliffGroundLevels_.empty() && CliffGroundLevel(c)!=baseLevel
                && !(z>=4 && CliffGroundLevel(c)==newLevel)) continue;
            if (z >= 4 && IsCliffWallRiding(x, y, newLevel))
                continue;                               // the rejected side
            (z >= 4 ? walls : feet)
                .push_back(CellRef{ x, y, row * fp.w + col, newLevel });
        }
    }

    int written = 0;
    // Nothing has been stamped yet, so like PlaceIsoTile the wall cells must
    // also be RAISED to their piece level (anchor L4 + z4 = L8); feet keep the
    // anchor level.
    const auto write = [&](int x, int y, int tile, int height, int level)
    {
        MapCell* c = CellAt(static_cast<int16_t>(x), static_cast<int16_t>(y));
        if (c == nullptr || !IsPlaceholderTile(c) || level < 0 || level > kMaxTerrainLevel)
            return;
        DiagLog("CLIFF-TRIM slot=%d (%d,%d) -> t%d/h%d L%d",
                slot, x, y, tile, height, level);
        c->IsoTileTypeIndex = tile;
        c->Height = static_cast<uint8_t>(height);
        c->Level = level;
        ++written;
    };

    const int tFlatBase = shoreTileIndex_ + 11;
    const int pairSlot = CliffPairSlot(slot);
    if (pairSlot)
    {
        const bool vertical = pairSlot == 2 || pairSlot == 8;
        for (const CellRef& wall : walls)
        {
            const int fx=wall.x+(vertical?0:1), fy=wall.y+(vertical?1:0);
            const auto foot=std::find_if(feet.begin(),feet.end(),
                [&](const CellRef& r) { return r.x==fx && r.y==fy && r.level==wall.level-4; });
            if (foot==feet.end() || !IsPlaceholderTile(GetCellAt(wall.x,wall.y))
                || !IsPlaceholderTile(GetCellAt(foot->x,foot->y))) continue;
            // The reduced image has its own ramp ports and beach apron.
            // Check it as a whole before writing either of its frames.
            if (!CliffFootprintFits(GetCellAt(wall.x,wall.y),pairSlot,foot->level)) continue;
            write(wall.x,wall.y,shoreTileIndex_+pairSlot-1,0,wall.level);
            write(foot->x,foot->y,shoreTileIndex_+pairSlot-1,1,foot->level);
        }
    }

    const auto writeSingle = [&](const CellRef& r, int art) {
        const auto& shape = kCliffFootprints[art-1];
        if (shape.w != 1 || shape.h != 1) return;
        if (CliffFootprintFits(GetCellAt(r.x,r.y),art,r.level-shape.z[0]))
            write(r.x,r.y,shoreTileIndex_+art-1,0,r.level);
    };
    for (const CellRef& r : walls) writeSingle(r,CliffSingleSlot(slot,r.h));
    for (const CellRef& r : feet) writeSingle(r,tFlatBase-shoreTileIndex_+1+(ax+ay+r.h)%3);
    return written;
}

// ---------------------------------------------------------------------------
// BuildWaterRing - sub_5A0700 (0x5A0700) - ring 0 of a water body.
//
// Sweeps every work cell (a slot counts only when its MapCoords in data[0] is
// non-zero) and keeps those that carry `genCode`. For each kept cell it scans
// the 8 neighbours inside the diamond and appends the cell once per neighbour
// that does NOT carry the same code - so ring 0 is the body's boundary, with
// one entry per outside neighbour (vanilla never de-duplicates; the consumer
// tolerates the repeats because an already-marked neighbour is skipped).
//
// The sweep order is the work array's linear order, so the ring is
// deterministic. The per-cell code lookup re-derives the index from the cell's
// own MapCoords (0x5a0788 / 0x5a07b5), exactly as vanilla does.
// ---------------------------------------------------------------------------
std::vector<CellStruct> RandomMapGenerator::BuildWaterRing(int genCode) const
{
    static const int16_t kDirX[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    static const int16_t kDirY[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };

    std::vector<CellStruct> ring;
    const int side = size_.workSide;

    for (int idx = 0; idx < side * side; ++idx)
    {
        const int coords = workCells_[idx].data[0];      // MapCoords
        if (coords == 0)
            continue;                                    // 0x5a0788
        const int16_t x = static_cast<int16_t>(coords & 0xFFFF);
        const int16_t y = static_cast<int16_t>((uint32_t)coords >> 16);
        if (workCells_[x + side * y].data[14] != genCode)
            continue;                                    // 0x5a07b5

        for (int dir = 0; dir < 8; ++dir)
        {
            const int16_t nx = static_cast<int16_t>(x + kDirX[dir]);
            const int16_t ny = static_cast<int16_t>(y + kDirY[dir]);
            if (!CellExists(nx, ny))
                continue;                                // 0x5a07f1
            if (workCells_[nx + side * ny].data[14] == genCode)
                continue;                                // still ours
            ring.push_back(CellStruct{ x, y });          // 0x5a0891
        }
    }
    return ring;
}

// ---------------------------------------------------------------------------
// IsWaterFamilyTile - sub_4865D0 (0x4865D0) - water / shore tile test.
//
// Reads IsoTileTypeIndex (CellClass +0x38, seen as this[14] on a _DWORD*) and
// returns true for, in order:
//   [shorePieces_,     shorePieces_ + 42)   game global nIdx_4 @0xABAD28
//   [waterTileIndex_,  waterTileIndex_ + 14) game global nIdx  @0xAA0738
//   [nIdx_0, +4)  [nIdx_1, +4)  [nIdx_2, +4)  [nIdx_3, +4)
// All six bases are filled by the theater tile INI at runtime; the project
// carries them as members (values still 0, see the header).
// ---------------------------------------------------------------------------
bool RandomMapGenerator::IsWaterFamilyTile(const MapCell* cell) const
{
    if (cell == nullptr)
        return false;

    const int tile = cell->IsoTileTypeIndex;
    if (IsShoreTile(cell))
        return true;
    if (tile >= waterTileIndex_ && tile < waterTileIndex_ + 14)
        return true;
    for (int i = 0; i < 4; ++i)
    {
        if (tile >= waterFamily4Base_[i] && tile < waterFamily4Base_[i] + 4)
            return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// IsShoreTile - sub_4865B0 (0x4865B0) - the shore family test alone.
//
//   tile in [shorePieces_, shorePieces_ + 42)      game global nIdx_4 @0xABAD28
//
// The narrower sibling of IsWaterFamilyTile (sub_4865D0), which is the same
// range plus the water set and the four waterfall families. Its only consumer
// in the port is the hill stage's protection pre-mark, sub_5A33F0.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::IsShoreTile(const MapCell* cell) const
{
    if (cell == nullptr)
        return false;

    const int tile = cell->IsoTileTypeIndex;
    return (shorePieces_ >= 0 && tile >= shorePieces_ && tile < shorePieces_ + 42)
        || (waterBridgeIndex_ >= 0 && tile >= waterBridgeIndex_ && tile < waterBridgeIndex_ + 2);
}

// ---------------------------------------------------------------------------
// IsGreenGroundTile - sub_4867B0 (0x4867B0) - green-ground family test.
//
//   tile == dword_AA0E18                    GreenTile: the base green ground
//                                           tile of the theater
//   or tile in [dword_AA0748, +16)          ClearToGreenLat: the clear-to-green
//                                           LAT transition tiles
//
// (0x4867b0 reads CellClass +0x38 into v1 and returns exactly that test.)
//
// Both globals hold the running tile count of the theater INI [General] keys
// of the same names - verified in IsometricTileTypeClass::ReadINI: the
// "GreenTile" ReadInteger result is stored into dword_AA0E18 at 0x545d54, the
// "ClearToGreenLat" one into dword_AA0748 at 0x545d9f. dword_AA0E18 is the
// global the IDB names IsoTileTypeIndex_1; it is NOT the CliffSet global -
// CliffSet lives at dword_AA1020 and is carried here as shoreTileIndex_.
//
// This is the Init-regions stage's second seeding / growth gate (sub_58CF90
// 0x58cfe9, sub_58C800 0x58c882, sub_58E740 0x58e8a9): a cell qualifies when
// it is water family (sub_4865D0) OR green ground.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::IsGreenGroundTile(const MapCell* cell) const
{
    if (cell == nullptr)
        return false;

    const int tile = cell->IsoTileTypeIndex;
    return tile == greenTileIndex_                                   // 0x4867bd
        || (tile >= clearToGreenLatIndex_
            && tile < clearToGreenLatIndex_ + 16);
}

// ---------------------------------------------------------------------------
// The four pave-family tile tests of the lateral-corridor builder (sub_58F2C0)
// and its rectangle predicates.
//
//   sub_4866D0  0x4866D0  tile in [dword_ABBEC8, +15)  PavedRoads
//   sub_4866F0  0x4866F0  tile in [dword_ABBEC4, + 4)  PavedRoadEnds
//   sub_486650  0x486650  tile in [dword_AA10A4, +14)  MiscPaveTile
//   sub_486670  0x486670  tile in [dword_ABC2B0, +16)  PaveTile
//
// Each global is the running tile total of the theater INI [General] key of the
// same name (stored by IsometricTileTypeClass::ReadINI at 0x545eda / 0x545ee9 /
// 0x545d72 / 0x545d63); LoadTheaterTiles fills the four members.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::IsPavedRoadTile(const MapCell* cell) const
{
    if (cell == nullptr)
        return false;
    const int tile = cell->IsoTileTypeIndex;
    return (pavedRoadsIndex_ >= 0 && tile >= pavedRoadsIndex_ && tile < pavedRoadsIndex_ + 21)
        || (pavedRoadSlopesIndex_ >= 0 && tile >= pavedRoadSlopesIndex_ && tile < pavedRoadSlopesIndex_ + 4);
}

bool RandomMapGenerator::IsPavedRoadEndTile(const MapCell* cell) const
{
    if (cell == nullptr)
        return false;
    const int tile = cell->IsoTileTypeIndex;
    return pavedRoadEndsIndex_ >= 0 && tile >= pavedRoadEndsIndex_ && tile < pavedRoadEndsIndex_ + 4;
}

bool RandomMapGenerator::IsMiscPaveTile(const MapCell* cell) const
{
    if (cell == nullptr)
        return false;
    const int tile = cell->IsoTileTypeIndex;
    return tile >= miscPaveTileIndex_ && tile < miscPaveTileIndex_ + 14;
}

bool RandomMapGenerator::IsPaveTile(const MapCell* cell) const
{
    if (cell == nullptr)
        return false;
    const int tile = cell->IsoTileTypeIndex;
    return tile >= paveTileIndex_ && tile < paveTileIndex_ + 16;
}

// ---------------------------------------------------------------------------
// ExpandWaterBody - sub_5A0160 (0x5A0160) - ring expansion / absorption.
//
// Vanilla (recovered in full):
//   ring = sub_5A0700(this, genCode);                 // 0x5a0171, ring 0
//   for (i = 0; i < mode; ++i)                        // 0x5a0181, one ring/step
//   {
//     next = new vector; next.capacity = 3 * ring.count;   // 0x5a01cc
//     for each cell in ring                              // 0x5a01f3
//       for dir in 0..7                                  // 0x5a01fd
//       {
//         n = cell + Neighbours[dir];                    // 16-bit adds
//         if (!in diamond || !inside rect) continue;     // 0x5a0285
//         code = work[n].data[14];
//         prev = flag && code == genCode - 1;            // 0x5a02b6
//         if ((code == 0 || prev) &&
//             (placeholder(cell) || (prev && waterFamily(cell))))
//         {
//             next.push(n);                              // 0x5a033b
//             work[n].data[14] = genCode;                // 0x5a0348
//             if (flag && placeholder(cell))
//                 cell->Level = level;                   // 0x5a036b
//         }
//         else if (code != genCode)
//             return 0;                                  // pollution 0x5a03fd
//       }
//     ring = next;
//   }
//   return 1;                                            // 0x5a03d2
//
// Notes: no RNG is consumed. mode is a ring count, not a style switch - the
// call sites use 1 / 2 / 6. The rect gates use the same diamond bounds as
// CellExists; the incoming cell is looked up with GetCellAt_MapCrd, which
// cannot miss because the diamond gate already passed.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::ExpandWaterBody(int genCode, int mode, int centerX,
                                         int centerY, int rangeX, int rangeY,
                                         int flag, int level)
{
    static const int16_t kDirX[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    static const int16_t kDirY[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };

    std::vector<CellStruct> ring = BuildWaterRing(genCode);

    for (int step = 0; step < mode; ++step)
    {
        std::vector<CellStruct> next;
        next.reserve(3 * ring.size());                   // 0x5a01cc hint

        for (size_t k = 0; k < ring.size(); ++k)
        {
            const CellStruct src = ring[k];
            for (int dir = 0; dir < 8; ++dir)
            {
                const int16_t nx = static_cast<int16_t>(src.X + kDirX[dir]);
                const int16_t ny = static_cast<int16_t>(src.Y + kDirY[dir]);

                if (!CellExists(nx, ny))
                    continue;                            // 0x5a0285
                if (nx < centerX || nx >= centerX + rangeX ||
                    ny < centerY || ny >= centerY + rangeY)
                    continue;                            // rect window

                WorkCell& work = workCells_[nx + size_.workSide * ny];
                const int  code = work.data[14];
                const bool previousGeneration = (flag != 0 && code == genCode - 1);
                MapCell*   cell = cellSlots_[slotStride_ * ny + nx];

                if ((code == 0 || previousGeneration) &&
                    (IsPlaceholderTile(cell) ||
                     (previousGeneration && IsWaterFamilyTile(cell))))
                {
                    next.push_back(CellStruct{ nx, ny });        // 0x5a033b
                    work.data[14] = genCode;                     // 0x5a0348
                    if (flag != 0 && IsPlaceholderTile(cell))
                        cell->Level = level;                     // 0x5a036b
                }
                else if (code != genCode)
                {
                    return false;                                // 0x5a03fd
                }
            }
        }
        ring.swap(next);
    }
    return true;                                                 // 0x5a03d2
}

// ---------------------------------------------------------------------------
// The shape passes and the final surface pass share the WaterSet 09 fill.
// All shore, waterfall and bridge art is already in place at decoration time.
void RandomMapGenerator::DecorateWaterTiles()
{
    if (waterTileIndex_ < 0)
        return;
    const auto bridgeOverlay = [](int type) {
        return MapGenBridgeTiles::Low(type) || MapGenBridgeTiles::High(type);
    };
    const auto plainAt = [&](int x, int y, int level) {
        const auto* cell = GetCellAt(x, y);
        return cell && cell->IsoTileTypeIndex == WaterFillTile() && cell->Height == 0
            && cell->Level == level && !cell->SlopeIndex
            // The deck is a separate overlay, so water underneath uses
            // the same TMPs as the uncovered lanes beside it.
            && (cell->OverlayTypeIndex < 0 || bridgeOverlay(cell->OverlayTypeIndex))
            && !(cell->AltFlags & AltCellFlags_ContainsBuilding);
    };

    using MapGenConnections::XY;
    constexpr std::array<int, 3> reefSlots{7, 8, 14};
    constexpr std::array<XY, 4> steps{{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
    struct ReefFrame { int x, y, sub; };
    struct ReefImage { int tile, width, height; std::vector<ReefFrame> frames; };
    std::vector<ReefImage> images;
    for (int slot : reefSlots) {
        const int tile = waterTileIndex_ + slot - 1;
        const auto* first = TileCellAttrAt(tile, 0);
        if (!first || first->cellsInX < 1 || first->cellsInY < 1 || first->cellsInX * first->cellsInY > 256) continue;
        ReefImage image{tile, first->cellsInX, first->cellsInY, {}};
        bool flat = true;
        for (int sub = 0; sub < image.width * image.height; ++sub) {
            const auto* frame = TileCellAttrAt(tile, sub);
            if (!frame || !frame->hasFrame) continue;
            flat &= !frame->rampType && !frame->heightOffset;
            image.frames.push_back({sub % image.width, sub / image.width, sub});
        }
        if (flat && !image.frames.empty()) images.push_back(std::move(image));
    }

    const int side = size_.workSide;
    const auto reefWater = [&](int x, int y, int level) {
        if (!plainAt(x, y, level)) return false;
        const size_t index = x + side * y;
        const auto* cell = GetCellAt(x, y);
        return cell->OverlayTypeIndex < 0 && !IsHighWoodBridgeClearance(x, y)
            && (index >= islandSeaLanes_.size() || !islandSeaLanes_[index])
            && (index >= decorativeTerrain_.size() || !(decorativeTerrain_[index] & 8));
    };
    const auto leavesWaterRoute = [&](int x, int y, int level, const ReefImage& image) {
        // Slots 7/8/14 are rock to naval units. The water that touched the
        // footprint must still be able to pass around it at the same level.
        constexpr int margin = 2;
        const int width = image.width + 2 * margin, height = image.height + 2 * margin;
        std::vector<uint8_t> water(width * height);
        for (int dy = 0; dy < height; ++dy) for (int dx = 0; dx < width; ++dx) {
            const auto* cell = GetCellAt(x + dx - margin, y + dy - margin);
            if (!cell || cell->Level != level || cell->SlopeIndex || MapGenBridgeTiles::Low(cell->OverlayTypeIndex)) continue;
            const auto* frame = TileCellAttrAt(cell->IsoTileTypeIndex, cell->Height);
            water[dx + width * dy] = frame && frame->hasFrame && LandTypeFromTerrainType(frame->terrainType) == 2;
        }
        for (const auto& frame : image.frames) water[frame.x + margin + width * (frame.y + margin)] = 0;
        std::vector<int> contacts;
        for (const auto& frame : image.frames) for (const auto step : steps) {
            const int at = frame.x + margin + step.first + width * (frame.y + margin + step.second);
            if (water[at]) contacts.push_back(at);
        }
        if (contacts.empty()) return false;
        std::vector<int> reached{contacts.front()};
        water[reached.front()] = 2;
        for (size_t i = 0; i < reached.size(); ++i) for (const auto step : steps) {
            const int nx = reached[i] % width + step.first, ny = reached[i] / width + step.second;
            if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
            const int at = nx + width * ny;
            if (water[at] != 1) continue;
            reached.push_back(at);
            water[at] = 2;
        }
        return std::all_of(contacts.begin(), contacts.end(), [&](int at) { return water[at] == 2; });
    };

    constexpr int neighborRadius = 30;
    constexpr int mixedGap = 5;
    struct Reef { int slot, sameGap; size_t neighbors = 0; std::vector<XY> cells; };
    // A pair respects the larger spacing draw, regardless of placement order.
    const auto sameGap = [](XY anchor, int slot) {
        return 25 + static_cast<int>(CoordHash(anchor.first, anchor.second, 0x82CC98u + slot) % 16);
    };
    const auto distanceSquared = [](const std::vector<XY>& a, const std::vector<XY>& b) {
        int closest = (std::numeric_limits<int>::max)();
        for (const auto p : a) for (const auto q : b) {
            const int dx = p.first - q.first, dy = p.second - q.second;
            closest = (std::min)(closest, dx * dx + dy * dy);
        }
        return closest;
    };
    std::vector<Reef> reefs;
    std::vector<std::pair<uint32_t, XY>> candidates;
    CellIterator it;
    if (!images.empty()) {
        std::map<std::tuple<int, int, int>, size_t> existing;
        it.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (const auto* cell = it.Next()) {
            const int x = cell->MapCoords & 0xffff, y = static_cast<uint32_t>(cell->MapCoords) >> 16;
            const int slot = cell->IsoTileTypeIndex - waterTileIndex_ + 1;
            if (std::find(reefSlots.begin(), reefSlots.end(), slot) != reefSlots.end()) {
                const auto* frame = TileCellAttrAt(cell->IsoTileTypeIndex, cell->Height);
                const int width = frame ? (std::max)(1, frame->cellsInX) : 1;
                const XY anchor{x - cell->Height % width, y - cell->Height / width};
                const auto [entry, added] = existing.try_emplace({slot, anchor.first, anchor.second}, reefs.size());
                if (added) reefs.push_back({slot, sameGap(anchor, slot), 0, {}});
                reefs[entry->second].cells.emplace_back(x, y);
            } else if (reefWater(x, y, cell->Level)) {
                candidates.emplace_back(CoordHash(x, y, config_.mapRngSeed ^ 0x7EF318u), XY{x, y});
            }
        }
        for (size_t i = 0; i < reefs.size(); ++i) for (size_t j = 0; j < i; ++j)
            if (distanceSquared(reefs[i].cells, reefs[j].cells) <= neighborRadius * neighborRadius) {
                ++reefs[i].neighbors;
                ++reefs[j].neighbors;
            }
        std::sort(candidates.begin(), candidates.end());
        for (const auto& [rank, at] : candidates) {
            const auto [x, y] = at;
            const int level = GetCellAt(x, y)->Level;
            if (!reefWater(x, y, level)) continue;
            for (size_t i = 0; i < images.size(); ++i) {
                const auto& image = images[(rank + i) % images.size()];
                if (!std::all_of(image.frames.begin(), image.frames.end(), [&](const ReefFrame& frame) {
                    return reefWater(x + frame.x, y + frame.y, level);
                })) continue;
                const int slot = image.tile - waterTileIndex_ + 1;
                Reef reef{slot, sameGap(at, slot), 0, {}};
                for (const auto& frame : image.frames) reef.cells.emplace_back(x + frame.x, y + frame.y);
                std::array<size_t, 2> nearby{};
                const auto fitsSpacing = [&]() {
                    for (size_t j = 0; j < reefs.size(); ++j) {
                        const auto& prior = reefs[j];
                        const int distance = distanceSquared(reef.cells, prior.cells);
                        const int required = (std::max)(reef.sameGap, prior.sameGap);
                        if (slot == prior.slot ? distance <= required * required : distance < mixedGap * mixedGap) return false;
                        if (distance > neighborRadius * neighborRadius) continue;
                        // Enforce the cap on the new reef and on each reef
                        // that would gain it as a neighbor.
                        if (reef.neighbors == nearby.size() || prior.neighbors >= nearby.size()) return false;
                        nearby[reef.neighbors++] = j;
                    }
                    return true;
                };
                if (!fitsSpacing() || !leavesWaterRoute(x, y, level, image)) continue;
                for (const auto& frame : image.frames) {
                    auto* cell = GetCellAt(x + frame.x, y + frame.y);
                    cell->IsoTileTypeIndex = image.tile;
                    cell->Height = static_cast<uint8_t>(frame.sub);
                }
                for (size_t j = 0; j < reef.neighbors; ++j) ++reefs[nearby[j]].neighbors;
                DiagLog("WATER-REEF slot=%d at=%d,%d level=%d frames=%zu same-gap=%d neighbors=%zu",
                    slot, x, y, level, image.frames.size(), reef.sameGap, reef.neighbors);
                reefs.push_back(std::move(reef));
                break;
            }
        }
    }

    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (auto* cell = it.Next())
    {
        const int x = cell->MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        const int level = cell->Level;
        if (!plainAt(x, y, level))
            continue;

        const auto detail = CoordHash(x, y, config_.mapRngSeed ^ 0xA9E741u);
        const int tile = waterTileIndex_ + detail / 10 % 6;
        if (detail % 10 != 0 && plainAt(x + 1, y, level) && plainAt(x, y + 1, level)
            && plainAt(x + 1, y + 1, level) && TileCellHasFrame(tile, 0)
            && TileCellHasFrame(tile, 1) && TileCellHasFrame(tile, 2) && TileCellHasFrame(tile, 3))
        {
            PlaceWaterDetailTile(tile, cell->MapCoords, WorkAt(x, y).data[14], -1);
            continue;
        }

        int offset = detail / 60 % 5;
        // A narrow channel under a bridge may have no room for a full TMP.
        // Give that cell a one-cell water variant instead of the planning tile.
        if (offset == 0 && (bridgeOverlay(cell->OverlayTypeIndex) || IsHighWoodBridgeClearance(x, y)))
            offset = 1 + detail / 300 % 4;
        const int variant = WaterFillTile() + offset;
        if (TileCellHasFrame(variant, 0))
            cell->IsoTileTypeIndex = variant;
    }
}

// ---------------------------------------------------------------------------
// sub_5A6C10 (0x5a6c10 - 0x5a6d6e) - multi-cell tile stamping anchored at an
// explicit cell. The vanilla walks the tile object's own grid:
//
//   tile = Array.Items[tileIndex];
//   if (tile->GetImage() == nullptr) return;                 // 0x5a6c32
//   for (row = 0; row < tile->CellsInY; ++row)
//     for (col = 0; col < tile->CellsInX; ++col)
//     {
//         x = anchorX + col, y = anchorY + row;
//         if (!in diamond) continue;                         // 0x5a6c92 / 0x5a6cb4
//         frame = image[Height + 4] with Height = col + row * CellsInX;
//         if (!frame) continue;                              // 0x5a6ce2
//         cell->Height           = Height;                   // 0x5a6cea
//         cell->IsoTileTypeIndex = tile->ArrayIndex;         // 0x5a6cf4
//         if (level != -1)
//             cell->Level        = level + frame[+0x28] - 4; // 0x5a6d04
//         cell->SlopeIndex       = frame[+0x2A];             // 0x5a6d0d
//         work[+56]              = genCode;                  // 0x5a6d3a
//     }
//
// The port tabulates the geometry in place of the tile objects:
//   CellsInX / CellsInY   -> IsoFootprint::w / h
//   "frame != null" cells -> IsoFootprint::mask, bit (row * w + col)
//   frame[+0x28]          -> IsoFootprint::z, indexed by the OCCUPIED-cell
//                            counter (empty cells contribute no entry)
//   frame[+0x2A]          -> NOT tabulated. The store below writes 0, which is
//                            exact for the water-detail pieces this routine
//                            started with; a cliff piece whose art carries a
//                            slope would need the value measured first.
//
// Two callers stamp through here now, which is why the geometry can no longer
// be hard-coded to 2x2: DecorateWaterTiles (the eight water detail tiles,
// waterTileIndex_ + 0..7, all full 2x2 rectangles with Z = 0) and
// CorrectCliffTiles (CliffSet pieces - width 1 or 2, height up to 3).
void RandomMapGenerator::PlaceWaterDetailTile(int tileIndex, int packedCoords,
                                              int genCode, int level)
{
    // The eight water-detail pieces (waterTileIndex_ + 0..7) really are plain
    // 2x2 rectangles with Z = 0 on every cell - the original caller this routine
    // was written for (DecorateWaterTiles).
    static const IsoFootprint k2x2Footprint = { 2, 2, 0xFULL };

    // TileSet0025 is BOTH [General] SlopeSetPieces and CliffRamps
    // (temperatmd.ini: CliffRamps = 25, FileName = RAMP -> ramp01..10): the
    // multi-cell cliff-ramp pieces every RampBuilder1..7 stamps. Measured
    // straight out of the TMPs - grid, non-empty sub-cell mask and each
    // occupied cell's frame[+0x28] z (cell Level = level + z - 4; z runs
    // 0..4, so an L8 owner fills L4..L8, the whole four-level ramp).
    //
    // The previous table hard-coded all ten pieces as a full 2x2 square. That
    // is only close for ramp07/ramp10 (2x2 with one empty cell); the other
    // eight are 3x4 / 4x3 with 7 or 10 occupied cells. The wrong walk wrote
    // Height = col + row*2 against a 3/4-wide TMP, so the frames did not line
    // up, most stamped cells failed TileCellHasFrame and Recalc washed them to
    // 0xFFFF - the long white strip hanging off every cliff ramp.
    static const IsoFootprint kSlopeSetPieceFootprints[10] =
    {
        { 3, 4, 0xDFEULL, { 3, 3, 4, 3, 2, 0, 0, 1, 0, 0 } }, // ramp01 .##/###/###/.##
        { 3, 4, 0x7FBULL, { 3, 3, 2, 3, 4, 1, 0, 0, 0, 0 } }, // ramp02 ##./###/###/##.
        { 4, 3, 0x6FFULL, { 3, 2, 1, 0, 3, 3, 0, 0, 4, 0 } }, // ramp03 ####/####/.##.
        { 4, 3, 0xFF6ULL, { 4, 0, 3, 3, 0, 0, 3, 2, 1, 0 } }, // ramp04 .##./####/####
        { 3, 4, 0xDFEULL, { 0, 0, 0, 0, 1, 4, 3, 2, 3, 3 } }, // ramp05 .##/###/###/.##
        { 3, 4, 0x27BULL, { 0, 0, 1, 0, 0, 2, 3 } },          // ramp06 ##./###/#../#..
        { 2, 2, 0x7ULL,  { 3, 4, 3 } },                        // ramp07 ##/#.
        { 4, 3, 0xFF6ULL, { 0, 4, 0, 0, 3, 3, 0, 1, 2, 3 } }, // ramp08 .##./####/####
        { 4, 3, 0x23FULL, { 0, 1, 2, 3, 0, 0, 0 } },          // ramp09 ####/##../.#..
        { 2, 2, 0x7ULL,  { 3, 3, 4 } },                        // ramp10 ##/#.
    };

    const IsoFootprint* fp = nullptr;
    if (waterTileIndex_ >= 0 && tileIndex >= waterTileIndex_ &&
        tileIndex < WaterFillTile())
        fp = &k2x2Footprint;
    else if (slopeSetPiecesIndex_ >= 0 && tileIndex >= slopeSetPiecesIndex_ &&
             tileIndex < slopeSetPiecesIndex_ + 10)
        fp = &kSlopeSetPieceFootprints[tileIndex - slopeSetPiecesIndex_];
    else
        fp = FindFamilyFootprint(tileIndex, shorePieces_, shoreTileIndex_,
                                 waterCliffsIndex_, destroyableCliffsIndex_,
                                 waterFamily4Base_);
    if (fp == nullptr)
        return;                                       // no image: 0x5a6c32

    const TileCellAttr* first = TileCellAttrAt(tileIndex, 0);
    const int width = first != nullptr ? first->cellsInX : fp->w;
    const int rows = first != nullptr ? first->cellsInY : fp->h;
    const int anchorX = static_cast<int16_t>(packedCoords & 0xFFFF);
    const int anchorY = static_cast<int16_t>((uint32_t)packedCoords >> 16);
    int zIndex = 0;                                   // occupied-cell counter

    for (int row = 0; row < rows; ++row)
    {
        for (int col = 0; col < width; ++col)
        {
            const int subCell = col + row * width;
            const TileCellAttr* attr = TileCellAttrAt(tileIndex, subCell);
            if (first != nullptr ? attr == nullptr || !attr->hasFrame
                : ((fp->mask >> subCell) & 1ULL) == 0)
                continue;
            const int z = attr != nullptr ? attr->heightOffset : fp->z[zIndex];
            ++zIndex;

            const int16_t x = static_cast<int16_t>(anchorX + col);
            const int16_t y = static_cast<int16_t>(anchorY + row);
            if (!CellExists(x, y))                    // 0x5a6cb4
                continue;

            MapCell* cell = CellAt(x, y);
            cell->Height           = subCell;
            cell->IsoTileTypeIndex = tileIndex;
            if (level != -1)
                cell->Level = level + z - 4;
            cell->SlopeIndex = attr != nullptr ? attr->rampType : 0;
            WorkAt(x, y).data[14] = genCode;              // 0x5a6d3a
        }
    }
}

// ---------------------------------------------------------------------------
// LoadTheaterTiles - the [General] tile-range snapshots of
// IsometricTileTypeClass::ReadINI (0x545150).
//
// ReadINI walks the theater's tile sets keeping a running global tile index
// and snapshots that index into a family global whenever it reaches the value
// of the matching [General] key, e.g.
//     0x545d4b: if (section == <"CliffSet" key>)         dword_AA1020 = running;
//     0x545d52: if (section == <"GreenTile" key>)        dword_AA0E18 = running;
//     0x545d9d: if (section == <"ClearToGreenLat" key>)  dword_AA0748 = running;
//
// IMPORTANT: the [General] values are TileSet SECTION NUMBERS, not tile
// indices - CliffSet = 10 means "[TileSet0010]", and the global that ReadINI
// stores is the RUNNING TILE COUNT at the moment that section is reached:
//
//   ShorePieces = 12  -> [TileSet0012] 'Shore Pieces' -> 89
//   WaterSet    = 21  -> [TileSet0021] 'Water'        -> 314
//   CliffSet    = 10  -> [TileSet0010] 'Cliff Set'    -> 49   (40 wide)
//   GreenTile         -> the green ground set (dword_AA0E18, the IDB names it
//                        IsoTileTypeIndex_1)      (sub_4867B0's first branch)
//   ClearToGreenLat   -> the clear-to-green LAT set, 16 wide
//                        (sub_4867B0's second branch)
//   WaterCliffs = 15  -> [TileSet0015] 'Cliff/Water pieces' -> 148 (28 wide)
//   DestroyableCliffs = 56 -> [TileSet0056] 'Destroyable Cliffs' -> 572
//                       (snow: 61 -> 694; 2 wide)
//   WaterfallEast/West/South/North -> 'Waterfalls A..D' -> per theater
//   (temperate 49/51/30/50 -> 539/547/414/543, snow 35/37/30/36 ->
//   418/426/414/422)
//
// (Cross-check: the shore art measured out of ISOSNOW.MIX is a 42-entry block
// whose position corresponds to 89, matching the cumulative count.)
//
// So the globals are computed here the same way the game does it: walk the
// [TileSetNNNN] sections in numeric order, accumulate TilesInSet, and take the
// running total just before the named section.
//
// The theater INI sits next to the executable like RMGMD.INI. Vanilla builds
// the name as "%sMD.INI" from the theater name, so theater 0 -> TEMPERATMD.INI
// and theater 1 -> SNOWMD.INI. A missing key or file leaves -1.
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
void RandomMapGenerator::LoadTheaterTiles(int theater)
{
    // [FA2sp] ResolveGameIni() points at the game folder under the editor, so
    // these are the same values FA2 loaded into CINI::Temperate / CINI::Snow.
    wchar_t wpath[MAX_PATH] = L"";
    ResolveGameIni(theater == 1 ? L"snowmd.ini" : L"temperatmd.ini",
                   wpath, MAX_PATH);

    char path[MAX_PATH];
    WideCharToMultiByte(CP_ACP, 0, wpath, -1, path, MAX_PATH, nullptr, nullptr);

    // Section numbers named by [General].
    const int shoreSection = (int)RmReadInt(
        "General", "ShorePieces", (UINT)-1, path);
    const int waterSection = (int)RmReadInt(
        "General", "WaterSet", (UINT)-1, path);
    const int cliffSection = (int)RmReadInt(
        "General", "CliffSet", (UINT)-1, path);
    const int greenTileSection = (int)RmReadInt(
        "General", "GreenTile", (UINT)-1, path);
    const int clearToGreenLatSection = (int)RmReadInt(
        "General", "ClearToGreenLat", (UINT)-1, path);
    const int eastSection = (int)RmReadInt(
        "General", "WaterfallEast", (UINT)-1, path);
    const int westSection = (int)RmReadInt(
        "General", "WaterfallWest", (UINT)-1, path);
    const int southSection = (int)RmReadInt(
        "General", "WaterfallSouth", (UINT)-1, path);
    const int northSection = (int)RmReadInt(
        "General", "WaterfallNorth", (UINT)-1, path);
    const int waterCliffsSection = (int)RmReadInt(
        "General", "WaterCliffs", (UINT)-1, path);
    const int destroyableCliffsSection = (int)RmReadInt(
        "General", "DestroyableCliffs", (UINT)-1, path);
    const int cliffRampsSection = (int)RmReadInt(
        "General", "CliffRamps", (UINT)-1, path);
    const int waterCavesSection = (int)RmReadInt(
        "General", "WaterCaves", (UINT)-1, path);
    const int bridgeSetSection = (int)RmReadInt(
        "General", "BridgeSet", (UINT)-1, path);
    const int woodBridgeSetSection = (int)RmReadInt(
        "General", "WoodBridgeSet", (UINT)-1, path);
    const int rampBaseSection = (int)RmReadInt(
        "General", "RampBase", (UINT)-1, path);
    const int slopeSetPiecesSection = (int)RmReadInt(
        "General", "SlopeSetPieces", (UINT)-1, path);

    // The rest of the tile-family keys. SetupLAT (sub_47CA80) is the consumer;
    // the ones it does not touch are still read so the table matches ReadINI's.
    const int rampSmoothSection = (int)RmReadInt(
        "General", "RampSmooth", (UINT)-1, path);
    const int mmRampBaseSection = (int)RmReadInt(
        "General", "MMRampBase", (UINT)-1, path);
    const int clearTileSection = (int)RmReadInt(
        "General", "ClearTile", (UINT)-1, path);
    const int roughTileSection = (int)RmReadInt(
        "General", "RoughTile", (UINT)-1, path);
    const int sandTileSection = (int)RmReadInt(
        "General", "SandTile", (UINT)-1, path);
    const int clearToRoughLatSection = (int)RmReadInt(
        "General", "ClearToRoughLat", (UINT)-1, path);
    const int clearToSandLatSection = (int)RmReadInt(
        "General", "ClearToSandLat", (UINT)-1, path);
    const int clearToPaveLatSection = (int)RmReadInt(
        "General", "ClearToPaveLat", (UINT)-1, path);
    const int heightBaseSection = (int)RmReadInt(
        "General", "HeightBase", (UINT)-1, path);
    const int blackTileSection = (int)RmReadInt(
        "General", "BlackTile", (UINT)-1, path);
    const int slopeSetPieces2Section = (int)RmReadInt(
        "General", "SlopeSetPieces2", (UINT)-1, path);
    const int monorailSlopesSection = (int)RmReadInt(
        "General", "MonorailSlopes", (UINT)-1, path);
    const int tunnelsSection = (int)RmReadInt(
        "General", "Tunnels", (UINT)-1, path);
    const int trackTunnelsSection = (int)RmReadInt(
        "General", "TrackTunnels", (UINT)-1, path);
    const int dirtTunnelsSection = (int)RmReadInt(
        "General", "DirtTunnels", (UINT)-1, path);
    const int dirtTrackTunnelsSection = (int)RmReadInt(
        "General", "DirtTrackTunnels", (UINT)-1, path);
    const int mediansSection = (int)RmReadInt(
        "General", "Medians", (UINT)-1, path);
    const int roughGroundSection = (int)RmReadInt(
        "General", "RoughGround", (UINT)-1, path);
    const int dirtRoadJunctionSection = (int)RmReadInt(
        "General", "DirtRoadJunction", (UINT)-1, path);
    const int dirtRoadCurveSection = (int)RmReadInt(
        "General", "DirtRoadCurve", (UINT)-1, path);
    const int dirtRoadStraightSection = (int)RmReadInt(
        "General", "DirtRoadStraight", (UINT)-1, path);
    const int pavedRoadSlopesSection = (int)RmReadInt(
        "General", "PavedRoadSlopes", (UINT)-1, path);
    const int dirtRoadSlopesSection = (int)RmReadInt(
        "General", "DirtRoadSlopes", (UINT)-1, path);
    const int rocksSection = (int)RmReadInt(
        "General", "Rocks", (UINT)-1, path);
    const int waterBridgeSection = (int)RmReadInt(
        "General", "WaterBridge", (UINT)-1, path);
    // The four pave families sub_4866D0 / sub_4866F0 / sub_486650 / sub_486670
    // test and sub_58F2C0 stamps with. ReadINI stores their running totals into
    // dword_ABBEC8 / dword_ABBEC4 / dword_AA10A4 / dword_ABC2B0 (0x545eda,
    // 0x545ee9, 0x545d72, 0x545d63).
    const int pavedRoadsSection = (int)RmReadInt(
        "General", "PavedRoads", (UINT)-1, path);
    const int pavedRoadEndsSection = (int)RmReadInt(
        "General", "PavedRoadEnds", (UINT)-1, path);
    const int miscPaveTileSection = (int)RmReadInt(
        "General", "MiscPaveTile", (UINT)-1, path);
    const int paveTileSection = (int)RmReadInt(
        "General", "PaveTile", (UINT)-1, path);

    // Collect every [TileSetNNNN] section with its TilesInSet.
    std::vector<std::pair<int, int> > sets;
    std::vector<std::string> sectionNames;
    RmReadSectionNames(sectionNames, path);
    for (const std::string& name : sectionNames)
    {
        if (_strnicmp(name.c_str(), "TileSet", 7) != 0)
            continue;
        const int section = std::atoi(name.c_str() + 7);
        const int tiles = RmReadInt(name.c_str(), "TilesInSet", 0, path);
        sets.push_back(std::make_pair(section, tiles));
    }
    std::sort(sets.begin(), sets.end());

    // ---- per-tile Morphable flag -----------------------------------------
    // The INI documents the key as "Can this tile set be modified using the
    // raise/lower ground function?" - exactly what the hill stage does, so it
    // only levels cells whose tile set is morphable. Absolute tile indices
    // follow the same section order the RunningTotal bases below use.
    //
    // The vanilla reads it with CCINIClass::ReadBool(ini, section, "Morphable",
    // FALSE):
    //   0x546124  xor  ebx, ebx          <- the default it pushes (0x54612d)
    //   0x54613f  call CCINIClass::ReadBool
    // and ReadBool (0x5295F0) decides on the uppercased FIRST character of the
    // value: '0' / 'F' / 'N' -> false, '1' / 'T' / 'Y' -> true, and ANY other
    // character - like a missing value - falls back to the default, false
    // (0x529787 switch, `default: return a4`). So the port must not accept
    // arbitrary numbers, and must accept a bare "y" / "t".
    {
        int total = 0;
        for (size_t i = 0; i < sets.size(); ++i)
            total += sets[i].second;

        tileMorphable_.assign(static_cast<size_t>(total), 0);

        int running = 0;
        for (size_t i = 0; i < sets.size(); ++i)
        {
            char section[32];
            sprintf_s(section, "TileSet%04d", sets[i].first);
            char value[16] = "";
            RmReadString(section, "Morphable", "",
                                     value, sizeof(value), path);

            const char lead = (value[0] != '\0')
                            ? static_cast<char>(toupper(
                                  static_cast<unsigned char>(value[0])))
                            : '\0';
            if (lead == '1' || lead == 'T' || lead == 'Y')
            {
                for (int k = 0; k < sets[i].second; ++k)
                    tileMorphable_[running + k] = 1;
            }

            running += sets[i].second;
        }
    }

    // Running tile count in section order, up to (excluding) `section`.
    struct RunningTotal
    {
        static int Start(const std::vector<std::pair<int, int> >& v, int section)
        {
            if (section < 0)
                return -1;
            int cum = 0;
            for (size_t i = 0; i < v.size(); ++i)
            {
                if (v[i].first >= section)
                    break;
                cum += v[i].second;
            }
            return cum;
        }
    };

    shorePieces_            = RunningTotal::Start(sets, shoreSection);
    waterTileIndex_         = RunningTotal::Start(sets, waterSection);
    shoreTileIndex_         = RunningTotal::Start(sets, cliffSection);
    greenTileIndex_         = RunningTotal::Start(sets, greenTileSection);
    rampBaseIndex_          = RunningTotal::Start(sets, rampBaseSection);
    slopeSetPiecesIndex_    = RunningTotal::Start(sets, slopeSetPiecesSection);
    rampSmoothIndex_        = RunningTotal::Start(sets, rampSmoothSection);
    mmRampBaseIndex_        = RunningTotal::Start(sets, mmRampBaseSection);
    clearTileIndex_         = RunningTotal::Start(sets, clearTileSection);
    roughTileIndex_         = RunningTotal::Start(sets, roughTileSection);
    sandTileIndex_          = RunningTotal::Start(sets, sandTileSection);
    clearToRoughLatIndex_   = RunningTotal::Start(sets, clearToRoughLatSection);
    clearToSandLatIndex_    = RunningTotal::Start(sets, clearToSandLatSection);
    clearToPaveLatIndex_    = RunningTotal::Start(sets, clearToPaveLatSection);
    heightBaseIndex_        = RunningTotal::Start(sets, heightBaseSection);
    blackTileIndex_         = RunningTotal::Start(sets, blackTileSection);
    slopeSetPieces2Index_   = RunningTotal::Start(sets, slopeSetPieces2Section);
    monorailSlopesIndex_    = RunningTotal::Start(sets, monorailSlopesSection);
    tunnelsIndex_           = RunningTotal::Start(sets, tunnelsSection);
    trackTunnelsIndex_      = RunningTotal::Start(sets, trackTunnelsSection);
    dirtTunnelsIndex_       = RunningTotal::Start(sets, dirtTunnelsSection);
    dirtTrackTunnelsIndex_  = RunningTotal::Start(sets, dirtTrackTunnelsSection);
    mediansIndex_           = RunningTotal::Start(sets, mediansSection);
    roughGroundIndex_       = RunningTotal::Start(sets, roughGroundSection);
    dirtRoadJunctionIndex_  = RunningTotal::Start(sets, dirtRoadJunctionSection);
    dirtRoadCurveIndex_     = RunningTotal::Start(sets, dirtRoadCurveSection);
    dirtRoadStraightIndex_  = RunningTotal::Start(sets, dirtRoadStraightSection);
    pavedRoadSlopesIndex_   = RunningTotal::Start(sets, pavedRoadSlopesSection);
    // The stock snow INI carries the Prslpe family without the General key.
    if (pavedRoadSlopesIndex_ < 0 && theater == 1) {
        for (const auto& set : sets) {
            if (set.second != 4) continue;
            char section[32], name[64] = {};
            sprintf_s(section, "TileSet%04d", set.first);
            RmReadString(section, "FileName", "", name, sizeof(name), path);
            if (_stricmp(name, "Prslpe") != 0) continue;
            pavedRoadSlopesIndex_ = RunningTotal::Start(sets, set.first);
            break;
        }
    }
    dirtRoadSlopesIndex_    = RunningTotal::Start(sets, dirtRoadSlopesSection);
    rocksIndex_             = RunningTotal::Start(sets, rocksSection);
    waterBridgeIndex_       = RunningTotal::Start(sets, waterBridgeSection);
    pavedRoadsIndex_        = RunningTotal::Start(sets, pavedRoadsSection);
    pavedRoadEndsIndex_     = RunningTotal::Start(sets, pavedRoadEndsSection);
    miscPaveTileIndex_      = RunningTotal::Start(sets, miscPaveTileSection);
    paveTileIndex_          = RunningTotal::Start(sets, paveTileSection);
    clearToGreenLatIndex_   = RunningTotal::Start(sets, clearToGreenLatSection);
    waterCliffsIndex_       = RunningTotal::Start(sets, waterCliffsSection);
    destroyableCliffsIndex_ = RunningTotal::Start(sets, destroyableCliffsSection);
    cliffRampsIndex_        = RunningTotal::Start(sets, cliffRampsSection);
    waterCavesIndex_        = RunningTotal::Start(sets, waterCavesSection);
    bridgeSetIndex_         = RunningTotal::Start(sets, bridgeSetSection);
    woodBridgeSetIndex_     = RunningTotal::Start(sets, woodBridgeSetSection);
    waterFamily4Base_[0] = RunningTotal::Start(sets, eastSection);
    waterFamily4Base_[1] = RunningTotal::Start(sets, westSection);
    waterFamily4Base_[2] = RunningTotal::Start(sets, southSection);
    waterFamily4Base_[3] = RunningTotal::Start(sets, northSection);
}
