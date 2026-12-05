#include "pch.h"
#include "MapGen.h"

#include <bitset>
#include <cmath>
#include <limits>
#include <numeric>
#include <tuple>

namespace
{
    using namespace MapGenConnections;

    constexpr int MaxPlayers = MapGenControls::MaximumPlayers;
    constexpr int MaxTechScore = 10;
    constexpr int MaxAreaBonus = 2;
    constexpr int MaxSlotsPerGroup = MaxPlayers + MaxAreaBonus + 1;
    constexpr int MaxPrivateScore = MaxSlotsPerGroup * MaxTechScore;
    constexpr int ScoreUnits = 840; // LCM of 1 through 8, so shared scores stay exact.
    constexpr int SharedRouteTolerance = 8;
    constexpr double OffshoreDistanceTolerance = 8.0;
    constexpr double OffshoreRelativeTolerance = 0.30;
    constexpr int NoRoute = (std::numeric_limits<int>::max)();
    constexpr std::array<const char*, 4> UniqueTechTypes{"CASLAB", "CAAIRP", "CAMACH", "CATHOSP"};
    constexpr unsigned UnlimitedTechBucket = 0;
    constexpr unsigned UniqueTechMask = (1u << UniqueTechTypes.size()) - 1;

    unsigned TechTypeBucket(const char* name)
    {
        for (unsigned i = 0; i < UniqueTechTypes.size(); ++i)
            if (!_stricmp(name, UniqueTechTypes[i])) return i + 1;
        return UnlimitedTechBucket;
    }

    unsigned TechTypeBit(unsigned bucket)
    {
        return bucket == UnlimitedTechBucket ? 0 : 1u << (bucket - 1);
    }

    struct TechSite {
        XY at{};
        const NeutralTechBuilding* type = nullptr;
        int rank = 0;
        uint32_t tie = 0;
        unsigned players = 0;
        bool offshore = false;
        bool bridgeRelay = false;
        unsigned typeBucket = UnlimitedTechBucket;
    };

    using SitesByScore = std::array<std::vector<TechSite>, MaxTechScore + 1>;
    using ScoreOptions = std::bitset<MaxPrivateScore + 1>;
    using SlotOptions = std::bitset<MaxSlotsPerGroup + 1>;
    using PlayerSlots = std::array<int, MaxPlayers>;
    using ScoresBySlotCount = std::array<ScoreOptions, MaxSlotsPerGroup + 1>;

    std::array<XY, 4> TechApproaches(XY at, const NeutralTechBuilding& type)
    {
        const int midX = at.first + (type.width - 1) / 2;
        const int midY = at.second + (type.height - 1) / 2;
        return {{{at.first - 1, midY}, {at.first + type.width, midY},
            {midX, at.second - 1}, {midX, at.second + type.height}}};
    }

    bool SitesTooClose(const TechSite& a, const TechSite& b)
    {
        constexpr int gap = 2;
        return a.at.first < b.at.first + b.type->width + gap
            && b.at.first < a.at.first + a.type->width + gap
            && a.at.second < b.at.second + b.type->height + gap
            && b.at.second < a.at.second + a.type->height + gap;
    }

    int CountPlayers(unsigned players)
    {
        return static_cast<int>(std::bitset<MaxPlayers>{players}.count());
    }

    bool CanScore(const ScoreOptions& options, int minimum, int maximum)
    {
        for (int score = (std::max)(0, minimum); score <= (std::min)(MaxPrivateScore, maximum); ++score)
            if (options[score]) return true;
        return false;
    }

    bool AssignIslandSlots(const std::vector<unsigned>& groups, int quota, unsigned islandPlayers,
        const std::array<SlotOptions, MaxPlayers>& allowed, PlayerSlots& slots)
    {
        for (const unsigned group : groups) {
            std::vector<int> members;
            for (int p = 0; p < MaxPlayers; ++p)
                if (group & (1u << p)) members.push_back(p);
            // Every team that can contest the island spends one slot, even
            // when several of its players share the building's points.
            int remaining = quota - ((group & islandPlayers) != 0);
            std::array<SlotOptions, MaxPlayers + 1> totals{};
            totals[members.size()].set(0);
            for (size_t i = members.size(); i-- > 0;)
                for (int count = 0; count <= remaining; ++count)
                    if (allowed[members[i]][count]) totals[i] |= totals[i + 1] << count;
            if (!totals[0][remaining]) return false;

            for (size_t i = 0; i < members.size(); ++i) {
                const int playersLeft = static_cast<int>(members.size() - i);
                const int ideal = (remaining + playersLeft - 1) / playersLeft;
                int chosen = -1;
                for (int count = 0; count <= remaining; ++count) {
                    if (!allowed[members[i]][count] || !totals[i + 1][remaining - count]) continue;
                    if (chosen < 0 || std::abs(count - ideal) < std::abs(chosen - ideal))
                        chosen = count;
                }
                slots[members[i]] = chosen;
                remaining -= chosen;
            }
        }
        return true;
    }

    bool SiteRank(const TechSite& a, const TechSite& b)
    {
        return std::tuple{!a.bridgeRelay, a.rank, a.tie} < std::tuple{!b.bridgeRelay, b.rank, b.tie};
    }
}

void RandomMapGenerator::AddTechBuildings()
{
    using namespace MapGenConnections;
    if (!workCells_ || !config_.withTechBuildings || neutralTechBuildings_.empty()) return;

    const int players = static_cast<int>(startingPoints_.size());
    std::vector<unsigned> groups(players);
    for (int p = 0; p < players; ++p)
        groups[startingTeams_.empty() ? p : startingTeams_[p] - 1] |= 1u << p;
    groups.erase(std::remove(groups.begin(), groups.end(), 0), groups.end());

    const int side = size_.workSide;
    const auto index = [side](XY at) { return at.first + side * at.second; };
    const uint32_t salt = CoordHash(config_.mapRngSeed, globalOptions_.seed04C, 0x5AE7u);
    const int areaBonus = (std::min)(MaxAreaBonus,
        (size_.VisibleCellCount() + static_cast<int>(salt % 5001)) / 28000);
    const int privateDistance = static_cast<int>(std::sqrt(config_.startingArea)) + 8;
    const auto scene = CaptureTerrainConnections();
    const auto beach = ShoreBeachCells(scene);
    const auto occupied = OccupiedLandCells(scene);
    const auto bridgeRelayFloors = ElevatedBridgeRelayFloors(scene);

    using Distances = std::array<int, MaxPlayers>;
    std::vector<Distances> distances;
    if (players) {
        Distances unreachable;
        unreachable.fill(NoRoute);
        distances.assign(static_cast<size_t>(side) * side, unreachable);
        const WheelNetwork wheel(scene, occupied, true);
        for (int p = 0; p < players; ++p) {
            const auto start = startingPoints_[p].coords;
            const auto travel = wheel.RoutesFrom({start.X, start.Y});
            for (const auto& [at, cell] : scene.cells) {
                if (cell.ramp) continue;
                const int steps = wheel.DistanceAt(travel, at);
                if (steps >= 0) distances[index(at)][p] = steps;
            }
        }
    }

    std::vector<int> openGround(static_cast<size_t>(side) * side, -1);
    for (const auto& [at, cell] : scene.cells) {
        const bool relay = !bridgeRelayFloors.empty() && bridgeRelayFloors.count(at);
        if (cell.tile != 0 && cell.tile != 0xffff && !(relay && cell.sand)) continue;
        // The relay roof is locked against terrain edits. Its building sites
        // still need to avoid actual objects, shoulders and protected routes.
        if ((!cell.locked || (relay && !occupied.count(at))) && !cell.ramp && !beach.count(at)
            && !MapGenConnections::IsCliffBackCovered(scene, at) && !MapGenConnections::TerrainViewBlocked(scene, at, cell.level))
            openGround[index(at)] = cell.level;
    }

    std::vector<SitesByScore> sites(1u << players);
    using IslandChoices = std::array<std::optional<TechSite>, UniqueTechTypes.size() + 1>;
    std::vector<std::array<IslandChoices, MaxTechScore + 1>> islandSites(1u << players);
    std::array<std::array<std::bitset<MaxTechScore + 1>, UniqueTechTypes.size() + 1>, MaxPlayers> privateScores;
    std::vector<unsigned> typeBuckets;
    typeBuckets.reserve(neutralTechBuildings_.size());
    for (const auto& type : neutralTechBuildings_) typeBuckets.push_back(TechTypeBucket(type.name));
    for (const auto& [at, cell] : scene.cells) {
        if (openGround[index(at)] < 0) continue;
        const CellStruct base{static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)};
        const auto island = offshoreIslandFloors_.find(at);
        const int offshoreId = island == offshoreIslandFloors_.end() ? 0 : island->second;
        const bool bridgeRelay = !offshoreId && !bridgeRelayFloors.empty() && bridgeRelayFloors.count(at);
        for (const auto& type : neutralTechBuildings_) {
            if (type.width <= 0 || type.height <= 0 || type.width > side - at.first || type.height > side - at.second
                || type.score <= 0 || type.score > MaxTechScore) continue;
            bool clear = true;
            for (int dy = 0; dy < type.height && clear; ++dy)
                for (int dx = 0; dx < type.width && clear; ++dx)
                    clear = openGround[index({at.first + dx, at.second + dy})] == cell.level;
            if (!clear || !FoundationFitsAt(base, cell.level, type.width, type.height, offshoreId,
                    bridgeRelay ? &bridgeRelayFloors : nullptr)) continue;

            const auto typeIndex = static_cast<size_t>(&type - neutralTechBuildings_.data());
            TechSite candidate{at, &type, 0, CoordHash(at.first, at.second, salt ^ static_cast<uint32_t>(typeIndex))};
            candidate.bridgeRelay = bridgeRelay;
            candidate.typeBucket = typeBuckets[typeIndex];
            if (offshoreId) {
                // Measure from the foundation center. The closest players
                // can contest the island and share its points.
                const double x = at.first + (type.width - 1) * 0.5;
                const double y = at.second + (type.height - 1) * 0.5;
                std::array<double, MaxPlayers> direct{};
                for (int p = 0; p < players; ++p) {
                    const auto start = startingPoints_[p].coords;
                    direct[p] = std::hypot(x - start.X, y - start.Y);
                }
                const double closest = players ? *std::min_element(direct.begin(), direct.begin() + players) : 0.0;
                const double tolerance = (std::min)(OffshoreDistanceTolerance, OffshoreRelativeTolerance * closest);
                double farthest = closest;
                for (int p = 0; p < players; ++p) {
                    if (direct[p] - closest > tolerance) continue;
                    candidate.players |= 1u << p;
                    farthest = (std::max)(farthest, direct[p]);
                }
                candidate.offshore = true;
                candidate.rank = static_cast<int>(std::lround(12.0 * (farthest - closest)
                    + std::abs(closest - privateDistance)));
                auto& best = islandSites[candidate.players][type.score][candidate.typeBucket];
                if (!best || SiteRank(candidate, *best)) best = candidate;
                continue;
            }

            Distances steps;
            steps.fill(NoRoute);
            if (players) for (const auto approach : TechApproaches(at, type)) {
                const auto edge = scene.cells.find(approach);
                if (edge == scene.cells.end() || edge->second.level != cell.level) continue;
                for (int p = 0; p < players; ++p)
                    steps[p] = (std::min)(steps[p], distances[index(approach)][p]);
            }
            if (!players) {
                sites[0][type.score].push_back(candidate);
                continue;
            }
            const auto nearest = std::min_element(steps.begin(), steps.begin() + players);
            if (*nearest == NoRoute) continue;
            const int p = static_cast<int>(nearest - steps.begin());
            unsigned closePlayers = 0;
            int farthest = *nearest;
            int next = NoRoute;
            for (int i = 0; i < players; ++i) {
                if (i != p) next = (std::min)(next, steps[i]);
                if (steps[i] - *nearest > SharedRouteTolerance - 2) continue;
                closePlayers |= 1u << i;
                farthest = (std::max)(farthest, steps[i]);
            }
            const int jitter = static_cast<int>(candidate.tie % 11);
            if (next > *nearest) {
                candidate.players = 1u << p;
                candidate.rank = 3 * std::abs(*nearest - privateDistance)
                    + (std::max)(0, SharedRouteTolerance + *nearest - next) * 5 + jitter;
                sites[candidate.players][type.score].push_back(candidate);
                privateScores[p][candidate.typeBucket].set(type.score);
            }
            // One contest can fill one slot in each participating group.
            if (CountPlayers(closePlayers) > 1 && std::none_of(groups.begin(), groups.end(),
                [closePlayers](unsigned group) { return CountPlayers(group & closePlayers) > 1; })) {
                candidate.players = closePlayers;
                candidate.rank = 12 * (farthest - *nearest) + std::abs(*nearest - privateDistance) + jitter;
                sites[closePlayers][type.score].push_back(candidate);
            }
        }
    }

    std::vector<const TechSite*> shared;
    for (auto& byScore : sites) for (auto& list : byScore) {
        if (list.empty()) continue;
        std::sort(list.begin(), list.end(), SiteRank);
        if (CountPlayers(list.front().players) > 1) {
            // Two equally scored buildings can consume different per-player
            // allowances. Keep the best shared site for each allowance.
            std::array<bool, UniqueTechTypes.size() + 1> seen{};
            for (const auto& site : list) if (!seen[site.typeBucket]) {
                shared.push_back(&site);
                seen[site.typeBucket] = true;
            }
        }
    }
    std::sort(shared.begin(), shared.end(), [](const auto* a, const auto* b) { return SiteRank(*a, *b); });

    std::vector<const TechSite*> islands;
    for (const auto& byScore : islandSites)
        for (const auto& byType : byScore)
            for (const auto& site : byType)
                if (site) islands.push_back(&*site);
    const auto islandRank = [&](const TechSite* site) {
        const int contenders = static_cast<int>(std::count_if(groups.begin(), groups.end(),
            [&](unsigned group) { return (group & site->players) != 0; }));
        return std::tuple{-contenders, site->rank, site->tie};
    };
    std::sort(islands.begin(), islands.end(), [&](const auto* a, const auto* b) { return islandRank(a) < islandRank(b); });

    std::vector<const TechSite*> plan;
    const auto clearOfPlan = [&](const TechSite& site) {
        return std::none_of(plan.begin(), plan.end(), [&](const auto* placed) { return SitesTooClose(site, *placed); });
    };

    const auto findSite = [&](unsigned mask, int score, const auto& fitsScoreBand) -> const TechSite* {
        const auto& list = sites[mask][score];
        const auto site = std::find_if(list.begin(), list.end(), [&](const auto& site) {
            return fitsScoreBand(site) && clearOfPlan(site);
        });
        return site == list.end() ? nullptr : &*site;
    };

    std::array<int, MaxTechScore> scoreOrder{};
    std::iota(scoreOrder.begin(), scoreOrder.end(), 1);
    std::sort(scoreOrder.begin(), scoreOrder.end(), [salt](int a, int b) {
        return CoordHash(a, 0, salt) < CoordHash(b, 0, salt);
    });

    if (!players) {
        if (!islands.empty()) plan.push_back(islands.front());
        for (int i = 0; i < 1 + areaBonus; ++i)
            for (const int score : scoreOrder)
                if (const auto* site = findSite(0, score, [](const TechSite&) { return true; })) {
                    plan.push_back(site);
                    break;
                }
    } else {
        int minimumQuota = 0;
        for (const unsigned group : groups)
            minimumQuota = (std::max)(minimumQuota, CountPlayers(group));
        const int areaQuota = minimumQuota + areaBonus;
        const int largestQuota = areaQuota + !islands.empty();

        // Index by player, unused unique types, then remaining building slots.
        // Unlimited types can fill any number of slots. For a unique type,
        // take it at most once by extending the table that excludes its bit.
        std::array<std::array<ScoresBySlotCount, UniqueTechMask + 1>, MaxPlayers> possible{};
        for (int p = 0; p < players; ++p) {
            auto& player = possible[p];
            player[0][0].set(0);
            for (int count = 1; count <= largestQuota; ++count)
                for (const int score : scoreOrder)
                    if (privateScores[p][UnlimitedTechBucket][score])
                        player[0][count] |= player[0][count - 1] << score;
            for (unsigned bucket = 1; bucket <= UniqueTechTypes.size(); ++bucket) {
                const unsigned bit = TechTypeBit(bucket);
                for (unsigned mask = 0; mask < bit; ++mask) {
                    auto& withType = player[mask | bit];
                    withType = player[mask];
                    for (int count = 1; count <= largestQuota; ++count)
                        for (const int score : scoreOrder)
                            if (privateScores[p][bucket][score])
                                withType[count] |= player[mask][count - 1] << score;
                }
            }
        }

        const auto draft = [&](PlayerSlots slots, const TechSite* fixed, int quota = 0) {
            const bool offshore = fixed && fixed->offshore;
            std::array<int, MaxPlayers> credit{};
            std::array<unsigned, MaxPlayers> unusedTypes;
            unusedTypes.fill(UniqueTechMask);
            if (fixed) {
                const int share = ScoreUnits * fixed->type->score / CountPlayers(fixed->players);
                for (int p = 0; p < players; ++p) if (fixed->players & (1u << p)) {
                    if (!offshore) --slots[p];
                    credit[p] = share;
                    // Every credited player spends this allowance, including
                    // players sharing a contested or offshore building.
                    unusedTypes[p] &= ~TechTypeBit(fixed->typeBucket);
                }
            }

            // The lower end of a feasible band is an attainable score.
            // Try bands in seed order to vary the types across maps.
            std::vector<int> scores;
            for (int p = 0; p < players; ++p) {
                const auto& player = possible[p][unusedTypes[p]];
                ScoreOptions reachable = player[slots[p]];
                if (offshore)
                    for (int count = 1; count <= quota; ++count)
                        reachable |= player[count];
                const int limit = (offshore ? quota : slots[p]) * MaxTechScore;
                for (int score = 0; score <= limit; ++score)
                    if (reachable[score]) scores.push_back(credit[p] + score * ScoreUnits);
            }
            std::sort(scores.begin(), scores.end(), [salt](int a, int b) {
                return std::pair{CoordHash(a, 1, salt), a} < std::pair{CoordHash(b, 1, salt), b};
            });
            scores.erase(std::unique(scores.begin(), scores.end()), scores.end());

            for (const int lower : scores) {
                const int upper = 13 * lower / 10;
                PlayerSlots remaining = slots;
                std::array<int, MaxPlayers> minimum{}, maximum{};
                std::array<SlotOptions, MaxPlayers> allowed{};
                bool complete = true;
                for (int p = 0; p < players && complete; ++p) {
                    minimum[p] = (std::max)(0, lower - credit[p] + ScoreUnits - 1) / ScoreUnits;
                    maximum[p] = (upper - credit[p]) / ScoreUnits;
                    if (upper < credit[p]) {
                        complete = false;
                        break;
                    }
                    if (offshore) {
                        for (int count = 0; count <= quota; ++count)
                            if (CanScore(possible[p][unusedTypes[p]][count], minimum[p], maximum[p])) allowed[p].set(count);
                        complete = allowed[p].any();
                    } else {
                        complete = CanScore(possible[p][unusedTypes[p]][slots[p]], minimum[p], maximum[p]);
                    }
                }
                if (!complete || (offshore && !AssignIslandSlots(groups, quota, fixed->players, allowed, remaining))) continue;

                plan.clear();
                if (fixed) plan.push_back(fixed);
                for (int p = 0; p < players && complete; ++p) {
                    int lo = minimum[p], hi = maximum[p];
                    unsigned available = unusedTypes[p];
                    for (int count = remaining[p]; count > 0; --count) {
                        const TechSite* site = nullptr;
                        for (const int score : scoreOrder) {
                            if (!CanScore(possible[p][available][count - 1], lo - score, hi - score)) continue;
                            site = findSite(1u << p, score, [&](const TechSite& candidate) {
                                const unsigned bit = TechTypeBit(candidate.typeBucket);
                                return (!bit || (available & bit))
                                    && CanScore(possible[p][available & ~bit][count - 1], lo - score, hi - score);
                            });
                            if (site) break;
                        }
                        if (!site) {
                            complete = false;
                            break;
                        }
                        plan.push_back(site);
                        available &= ~TechTypeBit(site->typeBucket);
                        lo -= site->type->score;
                        hi -= site->type->score;
                    }
                }
                if (complete) return true;
            }
            plan.clear();
            return false;
        };

        const auto tryIsland = [&](int quota) {
            return std::any_of(islands.begin(), islands.end(), [&](const auto* site) { return draft({}, site, quota); });
        };
        bool placedIsland = false;
        for (int quota = areaQuota; quota >= minimumQuota && !placedIsland; --quota)
            placedIsland = tryIsland(quota);
        // A team sharing an island among several of its players can need
        // one extra slot per group to keep every player's totals comparable.
        if (!placedIsland && !islands.empty()) placedIsland = tryIsland(largestQuota);

        for (int quota = areaQuota; quota >= minimumQuota && !placedIsland; --quota) {
            PlayerSlots slots{};
            for (const unsigned group : groups) {
                std::vector<int> members;
                for (int p = 0; p < players; ++p)
                    if (group & (1u << p)) members.push_back(p);
                const size_t offset = salt % members.size();
                for (int i = 0; i < quota; ++i) ++slots[members[(offset + i) % members.size()]];
            }

            const bool preferContest = salt % 3 != 0;
            if (!preferContest && draft(slots, nullptr)) break;
            if (std::any_of(shared.begin(), shared.end(), [&](const auto* contest) {
                return draft(slots, contest);
            })) break;
            if (preferContest && draft(slots, nullptr)) break;
        }
    }

    std::array<int, MaxPlayers> playerScores{};
    std::vector<int> groupCounts(groups.size());
    for (const auto* site : plan) {
        const auto& type = *site->type;
        const auto [x, y] = site->at;
        RecordPlacedBuilding({static_cast<int16_t>(x), static_cast<int16_t>(y)}, type.name, type.width, type.height);
        structures_.back().techPlayers = static_cast<uint8_t>(site->players);
        if (!site->offshore) {
            for (const auto at : TechApproaches(site->at, type)) {
                const auto edge = scene.cells.find(at);
                if (edge != scene.cells.end() && !edge->second.ramp && edge->second.level == CellAt(x, y)->Level)
                    WorkAt(at.first, at.second).Byte(69) = 1;
            }
        }
        DiagLog("TECH-PLACED type=%s at=%d,%d players=%u score=%d offshore=%d relay=%d",
            type.name, x, y, site->players, type.score, site->offshore, site->bridgeRelay);
        for (int p = 0; p < players; ++p)
            if (site->players & (1u << p)) playerScores[p] += ScoreUnits * type.score / CountPlayers(site->players);
        for (size_t group = 0; group < groups.size(); ++group)
            if (groups[group] & site->players) ++groupCounts[group];
    }
    for (int p = 0; p < players; ++p)
        DiagLog("TECH-PLAYER id=%d score=%.3f", p, static_cast<double>(playerScores[p]) / ScoreUnits);
    for (size_t group = 0; group < groups.size(); ++group)
        DiagLog("TECH-GROUP players=%u buildings=%d", groups[group], groupCounts[group]);
}

void RandomMapGenerator::CheckTechAccess(const MapGenConnections::Snapshot& scene, const std::set<XY>& occupied,
    std::vector<Issue>& issues, std::set<XY>* reserved, std::optional<StartingTravelRoutes>* prepared) const
{
    std::array<unsigned, UniqueTechTypes.size() + 1> creditedPlayers{};
    for (const auto& structure : structures_) {
        if (!structure.techPlayers) continue;
        const unsigned bucket = TechTypeBucket(structure.typeName);
        if (bucket == UnlimitedTechBucket) continue;
        if (creditedPlayers[bucket] & structure.techPlayers)
            issues.push_back({"tech_player_type_limit", structure.coords.X, structure.coords.Y, -1, -1, 1, 2});
        creditedPlayers[bucket] |= structure.techPlayers;
    }
    const auto onLand = [&](const MapStructure& structure) {
        return structure.techPlayers && !offshoreIslandFloors_.count({structure.coords.X, structure.coords.Y});
    };
    if (std::none_of(structures_.begin(), structures_.end(), onLand)) return;

    std::optional<StartingTravelRoutes> local;
    auto& travel = prepared ? *prepared : local;
    if (!travel) travel.emplace(SurveyStartingTravelRoutes(scene,occupied));
    const auto& wheel = travel->wheel;
    const auto& routes = travel->fromStarts;
    for (const auto& structure : structures_) {
        if (!onLand(structure)) continue;
        const XY at{structure.coords.X, structure.coords.Y};
        const auto type = std::find_if(neutralTechBuildings_.begin(), neutralTechBuildings_.end(),
            [&](const auto& entry) { return !_stricmp(entry.name, structure.typeName); });
        const auto base = scene.cells.find(at);
        if (type == neutralTechBuildings_.end() || base == scene.cells.end()) continue;
        int nearest = NoRoute, farthest = 0;
        for (size_t p = 0; p < routes.size(); ++p) {
            if (!(structure.techPlayers & (1u << p))) continue;
            int steps = NoRoute;
            XY access{};
            for (const auto approach : TechApproaches(at, *type)) {
                const auto edge = scene.cells.find(approach);
                if (edge == scene.cells.end() || edge->second.ramp || edge->second.level != base->second.level) continue;
                const int distance = wheel.DistanceAt(routes[p], approach);
                if (distance < 0 || distance >= steps) continue;
                steps = distance;
                access = approach;
            }
            if (steps == NoRoute) {
                Issue warning{"tech_access", at.first, at.second};
                warning.hard = false;
                issues.push_back(std::move(warning));
                continue;
            }
            nearest = (std::min)(nearest, steps);
            farthest = (std::max)(farthest, steps);
            if (reserved) wheel.ReserveRoute(routes[p], access, *reserved);
        }
        if (farthest - nearest > SharedRouteTolerance) {
            Issue warning{"tech_shared_distance", at.first, at.second, -1, -1,
                SharedRouteTolerance, farthest - nearest};
            warning.hard = false;
            issues.push_back(std::move(warning));
        }
    }
}
