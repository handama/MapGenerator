#include "pch.h"
#include "MapGen.h"
#include "MapGenOre.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <queue>
#include <tuple>

namespace
{
    using MapGenConnections::XY;
    using ResourceKind = MapGenOre::Kind;
    constexpr XY Cardinal[] = {{0,-1},{1,0},{0,1},{-1,0}};
    constexpr char OrePillar[] = "TIBTRE01";
    constexpr int SharedRouteTolerance = 8;

    int OwnerCount(unsigned owners)
    {
        int count = 0;
        for (; owners; owners &= owners-1) ++count;
        return count;
    }

    int MinimumOutsideMultiplier(int players) { return players <= 4 ? 2 : 1; }
    int MinimumWildOreFieldValue(int mainOreValue) { return (mainOreValue * 2 + 4) / 5; }

    // Two-cell spacing leaves a continuous ore floor between the supports.
    constexpr XY PillarOffsets[][6] = {
        {{0,0},{2,0},{-2,0},{1,2},{-1,2},{0,-2}},
        {{0,0},{1,2},{3,1},{-2,1},{0,-2},{-2,-1}},
        {{0,0},{-2,1},{1,-2},{2,1},{-1,3},{-2,-1}}
    };

    XY Offset(XY at, XY delta)
    {
        return {at.first+delta.first, at.second+delta.second};
    }

    bool IsOrePillar(const MapTerrainObject& object)
    {
        return object.typeName && std::strncmp(object.typeName,"TIBTRE",6) == 0;
    }

    XY TurnOffset(XY at, unsigned direction)
    {
        if (direction & 1) std::swap(at.first,at.second);
        if (direction & 2) at.first = -at.first;
        if (direction & 4) at.second = -at.second;
        return at;
    }

    struct FieldFootprint {
        std::vector<XY> cells;
        // Index of each pillar and the prefix length that covers all eight
        // neighbours. A cramped site can still take a complete smaller field.
        std::vector<std::pair<size_t,size_t>> pillars;

        int PillarCount(size_t prefix) const
        {
            return static_cast<int>(std::count_if(pillars.begin(),pillars.end(),[&](const auto& pillar) {
                return pillar.second <= prefix;
            }));
        }
    };

    template<class Allows>
    void GrowField(FieldFootprint& shape, int count, uint32_t salt, Allows allows)
    {
        if (shape.cells.size() >= static_cast<size_t>(count)) return;
        using Site = std::pair<int,XY>;
        std::priority_queue<Site,std::vector<Site>,std::greater<Site>> frontier;
        std::set<XY> visited(shape.cells.begin(),shape.cells.end());
        const int radius = (std::max)(3,static_cast<int>(std::sqrt(count/3.14159)));
        const auto cape = TurnOffset({radius*2/3,1},salt & 7);
        const auto shoulder = TurnOffset({-radius/2,-radius/3},(salt >> 4) & 7);
        const int xWeight = 10 + (salt % 5), yWeight = 10 + ((salt>>8) % 5);
        const auto cost = [&](XY at, XY origin) {
            const int x = at.first-origin.first, y = at.second-origin.second;
            return x*x*xWeight+y*y*yWeight;
        };
        const auto offerNeighbors = [&](XY at) {
            for (XY direction : Cardinal) {
                const auto next = Offset(at,direction);
                if (!visited.insert(next).second || !allows(next)) continue;
                const int x = next.first, y = next.second;
                const int edge = static_cast<int>(RandomMapGenerator::CoordHash(x,y,salt)%57) * (radius/3);
                const int lobe = (std::min)(cost(next,cape)+4*radius*radius, cost(next,shoulder)+5*radius*radius);
                frontier.emplace((std::min)(cost(next,{0,0}),lobe)+edge,next);
            }
        };
        for (const auto at : shape.cells) offerNeighbors(at);
        while (static_cast<int>(shape.cells.size()) < count && !frontier.empty()) {
            const auto at = frontier.top().second;
            frontier.pop();
            shape.cells.push_back(at);
            offerNeighbors(at);
        }
    }

    // The core completes each pillar ring before growing the irregular
    // edge. One footprint keeps native smoothed values equal across owners.
    FieldFootprint FieldShape(int deposits, int pillars, uint32_t salt)
    {
        FieldFootprint shape{{{0,0}},{}};
        std::set<XY> used{{0,0}};
        const auto append = [&](XY at) {
            if (used.insert(at).second) shape.cells.push_back(at);
        };
        const auto& pillarLayout = PillarOffsets[salt%std::size(PillarOffsets)];
        for (int p = 0; p < pillars; ++p) {
            const auto center = pillarLayout[p];
            const auto position = p ? shape.cells.size() : 0;
            append(center);
            for (const auto step : Cardinal) append(Offset(center,step));
            for (int y : {-1,1}) for (int x : {-1,1}) append(Offset(center,{x,y}));
            shape.pillars.emplace_back(position,shape.cells.size());
        }
        GrowField(shape,deposits+pillars,salt,[](XY) { return true; });
        return shape;
    }

    int SmoothedData(const RandomMapGenerator& map, XY at, const std::set<XY>& pillars)
    {
        int neighbors = 0;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const auto adjacent = Offset(at,{dx,dy});
            const auto* cell = map.GetCellAt(adjacent.first,adjacent.second);
            // Keep the ore under the pillar in the smoothing footprint only.
            // Its overlay and price are absent from the exported map.
            neighbors += (cell && MapGenOre::OverlayKind(cell->OverlayTypeIndex) != ResourceKind::None)
                || pillars.count(adjacent);
        }
        return MapGenOre::SmoothData(neighbors);
    }

    struct FieldSite {
        XY at;
        int rank;
        uint32_t salt;
    };

    struct Plot {
        std::vector<XY> cells;
        uint8_t owners = 0;
        unsigned orientation = 0;
    };

    struct FieldDraft {
        ResourceKind kind;
        FieldFootprint footprint;
        std::vector<int> values;
        std::vector<Plot> plots;
        size_t count = 0;
        size_t minimumCount = 2;
        int minimumValue = 0;
        int Value() const { return values[count]; }
    };

    // Price each possible prefix using the same 3x3 smoothing as a real
    // field. Pillar centers contribute to that stencil once their ring fits.
    std::vector<int> FieldValues(const FieldFootprint& shape, int unitValue)
    {
        std::map<XY,size_t> placed;
        std::vector<int> values(shape.cells.size()+1), neighbors(shape.cells.size(),1);
        std::vector<bool> pillars(shape.cells.size());
        int data = 0;
        auto pillar = shape.pillars.begin();
        for (size_t i = 0; i < shape.cells.size(); ++i) {
            const auto at = shape.cells[i];
            for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
                const auto other = placed.find(Offset(at,{x,y}));
                if (other == placed.end()) continue;
                const auto peer = other->second;
                const int previous = neighbors[peer]++;
                if (!pillars[peer]) data += MapGenOre::SmoothData(previous+1)-MapGenOre::SmoothData(previous);
                ++neighbors[i];
            }
            placed.emplace(at,i);
            data += MapGenOre::SmoothData(neighbors[i]);
            if (pillar != shape.pillars.end() && pillar->second == i+1) {
                pillars[pillar->first] = true;
                data -= MapGenOre::SmoothData(neighbors[pillar->first]);
                ++pillar;
            }
            values[i+1] = data*unitValue;
        }
        return values;
    }

    size_t AffordablePrefix(const std::vector<int>& values, size_t limit, int price,
        size_t minimumCount = 2, int minimumValue = 1)
    {
        // A prefix which makes room for another pillar can lose its
        // previous center's price, so compare values instead of lengths.
        size_t best = 0;
        for (size_t i = minimumCount; i <= limit; ++i)
            if (values[i] >= minimumValue && values[i] <= price && values[i] >= values[best]) best = i;
        return values[best] > 0 ? best : 0;
    }

    struct OreCell {
        uint8_t owners;
        bool atBase;
        bool pillar;
        int value;
    };

    struct OreField {
        XY at;
        uint8_t owners;
        bool atBase;
        int value = 0, cells = 0, pillars = 0;
    };

    std::vector<OreField> SurveyOreFields(std::map<XY,OreCell>& unvisited)
    {
        std::vector<OreField> fields;
        while (!unvisited.empty()) {
            const auto first = unvisited.begin();
            OreField field{first->first,first->second.owners,first->second.atBase};
            std::vector<XY> walk;
            const auto take = [&](auto cell) {
                walk.push_back(cell->first);
                field.value += cell->second.value;
                field.cells += !cell->second.pillar;
                field.pillars += cell->second.pillar;
                unvisited.erase(cell);
            };
            take(first);
            for (size_t i = 0; i < walk.size(); ++i) for (const auto step : Cardinal) {
                const auto peer = unvisited.find(Offset(walk[i],step));
                if (peer != unvisited.end() && peer->second.owners == field.owners && peer->second.atBase == field.atBase)
                    take(peer);
            }
            if (field.cells) fields.push_back(field);
        }
        return fields;
    }
}

int RandomMapGenerator::OreBudget() const
{
    return settings_.MinTiberium + (settings_.MaxTiberium-settings_.MinTiberium)*config_.oreDensity/5;
}

void RandomMapGenerator::AddTiberium(std::set<MapGenConnections::XY>* surfaceReservations)
{
    const int budget = OreBudget();
    if (!workCells_ || budget <= 0 || ToTiberiumIdx(102) < 0 || ToTiberiumIdx(27) < 0) return;
    using namespace MapGenConnections;
    const int side = size_.workSide, players = static_cast<int>(startingAreas_.size());
    const auto index = [side](XY at) { return at.first + side*at.second; };
    const int baseFirst = 1, wildFirst = baseFirst+players;
    const int neutral = wildFirst+players;
    const uint32_t salt = CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0x07E711u);
    const auto scene = CaptureTerrainConnections();
    const auto occupied = OccupiedLandCells(scene);
    const auto makeRoutes = [&](const WheelNetwork& routes) {
        std::vector<WheelNetwork::RouteTree> trees;
        for (const auto& start : startingPoints_)
            trees.push_back(routes.RoutesFrom({start.coords.X,start.coords.Y}));
        return trees;
    };
    WheelNetwork routes(scene,occupied,players > 0);
    auto travel = makeRoutes(routes);

    struct Ground {
        int group = 0;
        int level = -1;
        int reserved = 0;
        bool ownerBoundary = false;
    };
    std::vector<Ground> ground(static_cast<size_t>(side)*side);
    std::vector<std::vector<FieldSite>> sites(neutral+1);
    resourceOwners_.assign(ground.size(),0);
    const auto within = [side](XY at) {
        return at.first >= 0 && at.first < side && at.second >= 0 && at.second < side;
    };
    const int area = config_.startingArea;
    const int apron = area >= 70 ? kStartClearOuter : 0;
    const int wildRadius = static_cast<int>(std::sqrt(area)) + 14;
    for (const auto& entry : scene.cells) {
        const auto at = entry.first;
        const int x = at.first, y = at.second;
        const auto* cell = GetCellAt(x,y);
        const CellStruct coords{static_cast<int16_t>(x),static_cast<int16_t>(y)};
        if (!cell || cell->SlopeIndex || cell->OverlayTypeIndex >= 0 || occupied.count(at)
            || (cell->AltFlags & AltCellFlags_ContainsBuilding) || !IsWithinUsableArea(coords,true)
            || !(IsPlaceholderTile(cell) || IsGreenGroundTile(cell))
            || IsWoodBridgeLanding(x,y) || IsHighWoodBridgeClearance(x,y) || IsStartExpansionArea(x,y)
            || (surfaceReservations && surfaceReservations->count(at))) continue;

        const int id = index(at);
        int group = neutral, rank = 0;
        if (players) {
            const int owner = IsStartClearArea(x,y) ? startAreaMask_[id]-1 : -1;
            if (owner >= 0) {
                const auto start = startingPoints_[owner].coords;
                const int dx = x-start.X, dy = y-start.Y;
                if ((dx >= -apron && dx <= apron+1 && dy >= -apron && dy <= apron+1)
                    || routes.DistanceAt(travel[owner],at) < 0) continue;
                group = baseFirst+owner;
                rank = -4*(std::abs(dx)+std::abs(dy));
            } else {
                int nearest = -1, distance = (std::numeric_limits<int>::max)();
                for (int i = 0; i < players; ++i) {
                    const int steps = routes.DistanceAt(travel[i],at);
                    if (steps < 0 || steps >= distance) continue;
                    distance = steps;
                    nearest = i;
                }
                if (nearest < 0) continue;
                group = wildFirst+nearest;
                rank = 4*std::abs(distance-wildRadius);
            }
        } else if (IsStartClearArea(x,y)) continue;
        const uint32_t grain = CoordHash(x,y,salt);
        sites[group].push_back({at,rank+static_cast<int>(grain%67),grain});
        ground[id] = {group,cell->Level};
    }
    // Private fields are drafted together, before any overlays are written.
    // Give different owners' plots a margin at their distance boundaries too.
    for (int first : {baseFirst,wildFirst}) for (int i = 0; i < players; ++i) {
        for (const auto& site : sites[first+i]) {
            const auto at = site.at;
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                const auto next = Offset(at,{dx,dy});
                if (!within(next)) continue;
                const int neighbor = ground[index(next)].group;
                if (first <= neighbor && neighbor < first+players && neighbor != first+i)
                    ground[index(at)].ownerBoundary = true;
            }
        }
    }
    const auto rankSites = [](auto& group) {
        std::sort(group.begin(),group.end(),[](const FieldSite& a,const FieldSite& b) {
            return std::tie(a.rank,a.salt,a.at) < std::tie(b.rank,b.salt,b.at);
        });
    };
    for (auto& group : sites) rankSites(group);

    const auto fitField = [&](const std::vector<FieldSite>& candidates, const std::vector<XY>& shape,
        size_t count, const auto& accepts) {
        Plot best;
        std::vector<XY> cells;
        cells.reserve(count);
        for (const auto& site : candidates) {
            const auto& anchor = ground[index(site.at)];
            if (anchor.reserved) continue;
            for (unsigned direction = 0; direction < 8; ++direction) {
                cells.clear();
                for (size_t i = 0; i < count; ++i) {
                    const auto at = Offset(site.at,TurnOffset(shape[i],direction ^ (site.salt & 7)));
                    if (!within(at)) break;
                    const auto id = index(at);
                    const auto& member = ground[id];
                    if (member.level != anchor.level || member.reserved || !accepts(id)) break;
                    cells.push_back(at);
                }
                if (cells.size() > best.cells.size()) {
                    best.cells = cells;
                    best.orientation = direction ^ (site.salt & 7);
                }
                if (cells.size() == count) return best;
            }
        }
        return best;
    };

    // Keep smoothing stencils independent. Counts also let a contested
    // field try the same land as the private plots it would replace.
    const auto reserve = [&](const Plot& plot, size_t count, int change) {
        for (size_t i = 0; i < count; ++i) {
            const auto at = plot.cells[i];
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                const auto next = Offset(at,{dx,dy});
                if (within(next)) ground[index(next)].reserved += change;
            }
        }
    };

    std::vector<FieldDraft> fields;
    const double oreScale = 1.3 + .004*(CoordHash(players,area,salt ^ 0x9F27u)%101);
    DiagLog("RESOURCE-ORE-SCALE target=%.3f",oreScale);
    const auto unitValue = [&](ResourceKind kind) {
        return kind == ResourceKind::Ore ? settings_.OreValuePerUnit : settings_.GemValuePerUnit;
    };
    const auto planFields = [&](int first, int groups, int wanted, ResourceKind kind, int pillars,
        uint32_t shapeSeed, int priceLimit = (std::numeric_limits<int>::max)(), int minimumValue = 1) {
        if (wanted < 2) return 0;
        auto shape = FieldShape(wanted,pillars,shapeSeed);
        auto values = FieldValues(shape,unitValue(kind));
        const bool wildOre = players && first == wildFirst && kind == ResourceKind::Ore;
        if (wildOre && shape.pillars.empty()) return 0;
        const size_t minimumCount = wildOre ? shape.pillars.front().second : 2;
        const size_t desired = AffordablePrefix(values,shape.cells.size(),priceLimit,minimumCount,minimumValue);
        if (!desired) return 0;
        size_t common = desired;
        std::vector<Plot> plots;
        for (int i = 0; i < groups; ++i) {
            const int group = first+i;
            auto plot = fitField(sites[group],shape.cells,wildOre ? desired : common,[&](int id) {
                return ground[id].group == group && !ground[id].ownerBoundary;
            });
            common = (std::min)(common,plot.cells.size());
            if (common < minimumCount) return 0;
            plot.owners = first == neutral ? 0 : static_cast<uint8_t>(1u<<i);
            plots.push_back(std::move(plot));
        }
        if (kind == ResourceKind::Ore && players) {
            const int fittedPillars = shape.PillarCount(common);
            const int target = wildOre ? static_cast<int>(desired)
                : fittedPillars + static_cast<int>(std::lround((common-fittedPillars)*oreScale));
            if (target > static_cast<int>(common)) {
                // Extend the fitted core in offsets usable by all copies.
                // Skip obstructed offsets so a single rock or slope does
                // not end growth on the open sides of a mine.
                shape.cells.resize(common);
                shape.pillars.resize(fittedPillars);
                GrowField(shape,target,shapeSeed,[&](XY offset) {
                    for (size_t i = 0; i < plots.size(); ++i) {
                        const XY anchor = plots[i].cells.front();
                        const XY at = Offset(anchor,TurnOffset(offset,plots[i].orientation));
                        if (!within(at)) return false;
                        const auto& cell = ground[index(at)];
                        if (cell.level != ground[index(anchor)].level || cell.reserved || cell.ownerBoundary
                            || cell.group != first+static_cast<int>(i)) return false;
                    }
                    return true;
                });
                for (auto& plot : plots) {
                    plot.cells.resize(common);
                    const XY anchor = plot.cells.front();
                    for (size_t i = common; i < shape.cells.size(); ++i)
                        plot.cells.push_back(Offset(anchor,TurnOffset(shape.cells[i],plot.orientation)));
                }
                common = shape.cells.size();
                values = FieldValues(shape,unitValue(kind));
            }
        }
        common = AffordablePrefix(values,common,priceLimit,minimumCount,minimumValue);
        if (!common) return 0;
        for (const auto& plot : plots) reserve(plot,common,1);
        fields.push_back({kind,std::move(shape),std::move(values),std::move(plots),common,minimumCount,minimumValue});
        return fields.back().Value();
    };
    const auto sum = [&](size_t first, size_t last) {
        int total = 0;
        for (size_t i = first; i < last; ++i) total += fields[i].Value();
        return total;
    };
    const auto trim = [&](size_t first, size_t last, int budget) {
        for (size_t i = first; i < last; ++i) {
            auto& field = fields[i];
            const size_t count = AffordablePrefix(field.values,field.count,budget,field.minimumCount,field.minimumValue);
            for (const auto& plot : field.plots) {
                reserve(plot,field.count,-1);
                reserve(plot,count,1);
            }
            field.count = count;
            budget -= field.Value();
        }
    };

    const double density = (std::min)(1.0,budget/2750.0);
    const int startingPillars = static_cast<int>(std::lround(density*std::size(PillarOffsets[0])));
    const int wildPillars = static_cast<int>(std::lround(density*4));
    const auto gemCount = [density](int total) {
        const int count = static_cast<int>(std::lround(total*(.08+.25*density)));
        return count < 2 ? 0 : (std::min)(count,total-2);
    };
    size_t sharedField = size_t(-1);
    if (players > 0) {
        const int minerals = (std::max)(2,static_cast<int>(std::lround(area*.31*density)));
        const int gems = gemCount(minerals);
        const int mainOreValue = planFields(baseFirst,players,minerals-gems,ResourceKind::Ore,startingPillars,salt ^ 0x61B3u);
        planFields(baseFirst,players,gems,ResourceKind::Gems,0,salt ^ 0x3021u);
        const size_t wildStart = fields.size();
        const int baseValue = sum(0,wildStart);
        const int minimum = MinimumOutsideMultiplier(players);
        const int goal = (minimum+1)*baseValue;
        const int gemGoal = static_cast<int>(std::lround(goal*(.18+.32*density)));
        int wildValue = 0;

        // Spend the existing pillar quota on one or two full ore fields.
        // Only a native smoothed value above the main-mine floor counts.
        const int fieldFloor = MinimumWildOreFieldValue(mainOreValue);
        const int oreGoal = goal-gemGoal;
        const int cores = (wildPillars+1)/2;
        const int valuePerOreCell = (std::max)(1,unitValue(ResourceKind::Ore)*8);
        int remainingPillars = wildPillars;
        for (int i = 0; i < cores && remainingPillars; ++i) {
            const int left = cores-i;
            const int pillars = (remainingPillars+left-1)/left;
            const int target = (std::max)(fieldFloor,(oreGoal-wildValue+left-1)/left);
            const int limit = (std::min)(target+valuePerOreCell*3,goal-wildValue-fieldFloor*(left-1));
            if (limit < fieldFloor) continue;
            const int wanted = (std::max)(8,limit/valuePerOreCell+8);
            const int placed = planFields(wildFirst,players,wanted,ResourceKind::Ore,pillars,
                (salt ^ 0x7001u)+193u*i,limit,fieldFloor);
            if (!placed) continue;
            wildValue += placed;
            remainingPillars -= fields.back().footprint.PillarCount(fields.back().count);
        }

        // Gem fields absorb the rest of the wild budget without creating
        // tiny ore fields. Keep one compact field available for sharing.
        if (players > 1 && density >= .20 && gemGoal > 0) {
            const size_t slot = fields.size();
            const int placed = planFields(wildFirst,players,9,ResourceKind::Gems,0,salt ^ 0xBC4Au,
                (std::min)(gemGoal,goal-wildValue));
            if (placed) sharedField = slot;
            wildValue += placed;
        }

        for (unsigned section = 0; wildValue < goal && section < 16; ++section) {
            const int placed = planFields(wildFirst,players,48,ResourceKind::Gems,0,
                (salt ^ 0x9B27u)+193u*section,goal-wildValue);
            if (!placed) break;
            wildValue += placed;
            // Once only tiny fragments fit, the remaining pockets are
            // better left as ordinary land.
            if (section >= 10 && wildValue >= minimum*baseValue) break;
        }
        if (wildValue < minimum*baseValue) {
            trim(0,wildStart,wildValue/minimum);
            const int fittedBase = sum(0,wildStart);
            trim(wildStart,fields.size(),(minimum+2)*fittedBase);
            // The smallest legal patch still has a nonzero discrete value.
            // If it cannot satisfy both bounds, keep the incomplete plan out.
            if (sum(wildStart,fields.size()) < minimum*fittedBase) trim(0,fields.size(),0);
            DiagLog("RESOURCE-CAPACITY base=%d fitted=%d wild=%d",baseValue,sum(0,wildStart),sum(wildStart,fields.size()));
        }
    } else {
        const int count = (std::min)(6,(std::max)(2,size_.width*size_.height/1950));
        const int minerals = (std::max)(2*count,budget/7);
        const int gems = gemCount(minerals);
        const int cells = static_cast<int>(std::lround((minerals-gems)*oreScale/(count-1)));
        for (int i = 0; i < count-1; ++i)
            planFields(neutral,1,cells,ResourceKind::Ore,wildPillars,salt+i*193u);
        planFields(neutral,1,gems,ResourceKind::Gems,0,salt ^ 0x3021u);
    }

    auto oreOccupied = occupied;
    for (const auto& field : fields) for (const auto& pillar : field.footprint.pillars) {
        if (pillar.second > field.count) break;
        for (const auto& plot : field.plots) oreOccupied.insert(plot.cells[pillar.first]);
    }

    // Price a shared field once. A group of n players gets n equivalent
    // gem plots near its midpoint, replacing one private plot per player.
    // Each player receives exactly one plot's value after dividing the
    // common deposit. Players with no suitable midpoint keep their plot.
    if (players && oreOccupied.size() != occupied.size()) {
        routes = WheelNetwork(scene,oreOccupied,true);
        travel = makeRoutes(routes);
    }
    if (sharedField < fields.size() && fields[sharedField].count) {
        auto& field = fields[sharedField];
        std::vector<uint8_t> shareOwners(ground.size());
        std::map<uint8_t,std::vector<FieldSite>> sharedSites;
        for (int p = 0; p < players; ++p) for (const auto& site : sites[wildFirst+p]) {
            std::array<int,MapGenControls::MaximumPlayers> distances{};
            int nearest = (std::numeric_limits<int>::max)();
            for (int i = 0; i < players; ++i) {
                distances[i] = routes.DistanceAt(travel[i],site.at);
                if (distances[i] >= 0) nearest = (std::min)(nearest,distances[i]);
            }
            if (nearest < wildRadius || nearest == (std::numeric_limits<int>::max)()) continue;
            unsigned owners = 0;
            int spread = 0;
            for (int i = 0; i < players; ++i) {
                if (distances[i] < nearest || distances[i]-nearest > SharedRouteTolerance) continue;
                owners |= 1u<<i;
                spread = (std::max)(spread,distances[i]-nearest);
            }
            if (OwnerCount(owners) < 2) continue;
            const auto mask = static_cast<uint8_t>(owners);
            shareOwners[index(site.at)] = mask;
            sharedSites[mask].push_back({site.at,spread*36+(nearest-wildRadius)*3,site.salt});
        }
        std::vector<uint8_t> groups;
        for (auto& entry : sharedSites) {
            if (entry.second.size() < field.count*OwnerCount(entry.first)) continue;
            rankSites(entry.second);
            groups.push_back(entry.first);
        }
        std::sort(groups.begin(),groups.end(),[&](uint8_t a,uint8_t b) {
            return std::make_tuple(OwnerCount(a),sharedSites.at(a).size(),a)
                > std::make_tuple(OwnerCount(b),sharedSites.at(b).size(),b);
        });
        unsigned placed = 0;
        for (const auto owners : groups) {
            if (placed & owners) continue;
            std::vector<size_t> members;
            for (size_t i = 0; i < field.plots.size(); ++i) if (owners & (1u<<i)) {
                members.push_back(i);
                reserve(field.plots[i],field.count,-1);
            }
            std::vector<Plot> replacements;
            for (size_t i = 0; i < members.size(); ++i) {
                auto plot = fitField(sharedSites.at(owners),field.footprint.cells,field.count,
                    [&](int id) { return shareOwners[id] == owners; });
                if (plot.cells.size() != field.count) break;
                plot.owners = owners;
                reserve(plot,field.count,1);
                replacements.push_back(std::move(plot));
            }
            if (replacements.size() == members.size()) {
                for (size_t i = 0; i < members.size(); ++i) field.plots[members[i]] = std::move(replacements[i]);
                placed |= owners;
            } else {
                for (const auto& replacement : replacements) reserve(replacement,field.count,-1);
                for (const auto i : members) reserve(field.plots[i],field.count,1);
            }
        }
    }

    std::vector<XY> deposits;
    std::set<XY> pillarCells;
    for (const auto& field : fields) {
        if (!field.count) continue;
        const int family = field.kind == ResourceKind::Ore ? 102 : 27;
        std::vector<bool> pillars(field.count);
        for (const auto& pillar : field.footprint.pillars)
            if (pillar.second <= field.count) pillars[pillar.first] = true;
        for (const auto& plot : field.plots) {
            for (size_t i = 0; i < field.count; ++i) {
                const auto at = plot.cells[i];
                resourceOwners_[index(at)] = plot.owners;
                const int x = at.first, y = at.second;
                if (pillars[i]) {
                    pillarCells.insert(at);
                    terrainObjects_.emplace_back(CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)},OrePillar);
                    if (surfaceReservations) surfaceReservations->insert(at);
                } else {
                    auto* cell = GetCellAt(x,y);
                    const int image = family + CoordHash(x,y,salt)%12;
                    cell->OverlayTypeIndex = ToTiberiumIdx(image) >= 0 ? image : family;
                    deposits.push_back(at);
                }
            }
            if (!plot.owners) continue;
            const auto member = std::find(pillars.begin(),pillars.end(),false);
            const auto at = plot.cells[member-pillars.begin()];
            resourceApproaches_.emplace_back(at,plot.owners);
            if (surfaceReservations)
                for (int i = 0; i < players; ++i) if (plot.owners & (1u<<i))
                    routes.ReserveRoute(travel[i],at,*surfaceReservations);
        }
    }
    for (const auto at : deposits)
        GetCellAt(at.first,at.second)->OverlayData = static_cast<uint8_t>(SmoothedData(*this,at,pillarCells));

    if (!players) return;
    const auto plans = MeasureResourceBudgets();
    startingResourceBudget_ = plans.front()[0];
    wildResourceBudget_ = plans.front()[1];
}

std::vector<RandomMapGenerator::PlayerResourceBudget> RandomMapGenerator::MeasureResourceBudgets() const
{
    std::vector<PlayerResourceBudget> budgets(startingAreas_.size());
    if (resourceOwners_.empty() || budgets.empty()) return budgets;
    const int side = size_.workSide;
    std::array<PlayerResourceBudget,1u<<MapGenControls::MaximumPlayers> shares{};
    const auto collect = [&](XY at, int kind, int data) {
        if (at.first < 0 || at.first >= side || at.second < 0 || at.second >= side) return;
        const uint8_t owners = resourceOwners_[at.first+side*at.second];
        if (!owners) return;
        const int band = IsStartClearArea(at.first,at.second) && !IsStartExpansionArea(at.first,at.second) ? 0 : 1;
        auto& budget = shares[owners][band];
        ++budget[kind];
        if (kind < 4) budget[kind+1] += data;
    };
    CellIterator cells;
    cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = cells.Next()) {
        const auto kind = MapGenOre::OverlayKind(cell->OverlayTypeIndex);
        if (kind != ResourceKind::Ore && kind != ResourceKind::Gems) continue;
        const XY at{cell->MapCoords & 0xffff,static_cast<int>(static_cast<uint32_t>(cell->MapCoords)>>16)};
        collect(at,kind == ResourceKind::Ore ? 0 : 2,cell->OverlayData);
    }
    for (const auto& object : terrainObjects_)
        if (IsOrePillar(object)) collect({object.coords.X,object.coords.Y},4,0);
    // Divide only after summing the whole shared deposit. Its equal plots
    // make every amount divisible by the number of owners.
    for (unsigned owners = 1; owners < (1u<<budgets.size()); ++owners) {
        const int members = OwnerCount(owners);
        for (size_t player = 0; player < budgets.size(); ++player) if (owners & (1u<<player))
            for (size_t band = 0; band < 2; ++band) for (size_t i = 0; i < 5; ++i)
                budgets[player][band][i] += shares[owners][band][i]/members;
    }
    return budgets;
}

bool RandomMapGenerator::PreservesSharedResourceRoutes(const MapGenConnections::Snapshot& scene,
    const std::set<MapGenConnections::XY>& occupied) const
{
    using namespace MapGenConnections;
    if (std::none_of(resourceApproaches_.begin(),resourceApproaches_.end(),[](const auto& plot) {
        return OwnerCount(plot.second) > 1;
    })) return true;
    const WheelNetwork routes(scene,occupied,true);
    std::vector<WheelNetwork::RouteTree> travel;
    for (const auto& start : startingPoints_) travel.push_back(routes.RoutesFrom({start.coords.X,start.coords.Y}));
    for (const auto& approach : resourceApproaches_) {
        if (OwnerCount(approach.second) < 2) continue;
        int nearest = (std::numeric_limits<int>::max)(), farthest = 0;
        for (size_t i = 0; i < travel.size(); ++i) if (approach.second & (1u<<i)) {
            const int distance = routes.DistanceAt(travel[i],approach.first);
            if (distance < 0) return false;
            nearest = (std::min)(nearest,distance);
            farthest = (std::max)(farthest,distance);
        }
        if (farthest-nearest > SharedRouteTolerance) return false;
        DiagLog("RESOURCE-SHARE at=%d,%d owners=%u wheel=%d..%d",approach.first.first,approach.first.second,
            static_cast<unsigned>(approach.second),nearest,farthest);
    }
    return true;
}

void RandomMapGenerator::AuditResources(const MapGenConnections::Snapshot& scene,
    std::vector<MapGenConnections::Issue>& issues) const
{
    using namespace MapGenConnections;
    const auto budget = MeasureResourceBudgets();
    const size_t groupCount = startingTeams_.empty() ? budget.size()
        : *std::max_element(startingTeams_.begin(),startingTeams_.end());
    struct GroupBudget { PlayerResourceBudget resources{}; XY anchor{}; int members = 0; };
    std::vector<GroupBudget> groups(groupCount);
    const auto value = [&](const std::array<int,5>& totals) {
        return totals[1]*settings_.OreValuePerUnit+totals[3]*settings_.GemValuePerUnit;
    };
    const int minimum = MinimumOutsideMultiplier(static_cast<int>(budget.size()));
    for (size_t i = 0; i < budget.size(); ++i) {
        const auto start = startingPoints_[i].coords;
        auto& group = groups[startingTeams_.empty() ? i : startingTeams_[i]-1];
        if (!group.members++) group.anchor = {start.X,start.Y};
        for (size_t band = 0; band < 2; ++band) for (size_t j = 0; j < 5; ++j)
            group.resources[band][j] += budget[i][band][j];
        const int base = value(budget[i][0]), wild = value(budget[i][1]);
        if (wild < minimum*base || wild > (minimum+2)*base)
            issues.push_back({"resource_wild_ratio",start.X,start.Y,-1,-1,minimum*base,wild});
        DiagLog("RESOURCE-PLAYER id=%zu base=%d/%d/%d wild=%d/%d/%d value=%d/%d",i,
            budget[i][0][1],budget[i][0][3],budget[i][0][4],budget[i][1][1],budget[i][1][3],budget[i][1][4],base,wild);
    }
    for (size_t i = 0; i < groups.size(); ++i) {
        const auto& group = groups[i];
        const auto check = [&](const std::array<int,5>& actual,const std::array<int,5>& perPlayer,const char* code) {
            for (size_t j = 0; j < actual.size(); ++j) {
                const int expected = perPlayer[j]*group.members;
                if (actual[j] == expected) continue;
                issues.push_back({code,group.anchor.first,group.anchor.second,-1,-1,expected,actual[j]});
                break;
            }
        };
        check(group.resources[0],startingResourceBudget_,"starting_area_resources");
        check(group.resources[1],wildResourceBudget_,"nearby_resources");
        if (!startingTeams_.empty()) DiagLog("RESOURCE-TEAM id=%zu players=%d base=%d wild=%d",i+1,group.members,
            value(group.resources[0]),value(group.resources[1]));
    }

    std::set<XY> pillars;
    for (const auto& object : terrainObjects_) if (IsOrePillar(object)) {
        const XY at{object.coords.X,object.coords.Y};
        if (!pillars.insert(at).second) issues.push_back({"ore_pillar_spacing",at.first,at.second});
    }

    std::map<XY,OreCell> ore;
    const auto recordOre = [&](XY at, int amount, bool pillar) {
        if (budget.empty()) return;
        const uint8_t owners = resourceOwners_[at.first+size_.workSide*at.second];
        if (owners) ore.emplace(at,OreCell{owners,IsStartClearArea(at.first,at.second),pillar,
            amount*settings_.OreValuePerUnit});
    };
    if (!resourceOwners_.empty()) for (const auto& entry : scene.cells) {
        const auto at = entry.first;
        const auto& cell = entry.second;
        const auto kind = MapGenOre::OverlayKind(cell.overlay);
        if (kind == ResourceKind::None) continue;
        const int expected = SmoothedData(*this,at,pillars);
        if (cell.overlayData != expected)
            issues.push_back({"resource_smoothing",at.first,at.second,cell.overlay,-1,expected,cell.overlayData});
        if (!budget.empty() && !resourceOwners_[at.first+size_.workSide*at.second])
            issues.push_back({"resource_unassigned",at.first,at.second});
        if (kind == ResourceKind::Ore) recordOre(at,cell.overlayData,false);
    }

    if (!resourceApproaches_.empty()) {
        const auto occupied = OccupiedLandCells(scene);
        const WheelNetwork wheel(scene,occupied);
        for (const auto& approach : resourceApproaches_) {
            const auto at = approach.first;
            const auto owners = approach.second;
            const int component = wheel.Component(at);
            for (size_t i = 0; i < budget.size(); ++i) if (owners & (1u<<i)) {
                const auto start = startingPoints_[i].coords;
                if (component < 0 || wheel.Component({start.X,start.Y}) != component)
                    issues.push_back({"resource_access",at.first,at.second});
            }
        }
        if (!PreservesSharedResourceRoutes(scene,occupied)) issues.push_back({"resource_shared_distance"});
    }

    for (const auto at : pillars) {
        const auto* cell = GetCellAt(at.first,at.second);
        bool interior = cell && cell->OverlayTypeIndex < 0 && !cell->SlopeIndex;
        bool separated = true;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            if (!dx && !dy) continue;
            const auto other = Offset(at,{dx,dy});
            const auto* neighbor = GetCellAt(other.first,other.second);
            interior &= neighbor && MapGenOre::OverlayKind(neighbor->OverlayTypeIndex) == ResourceKind::Ore;
            separated &= !pillars.count(other);
        }
        if (!interior) issues.push_back({"ore_pillar_interior",at.first,at.second});
        if (!separated) issues.push_back({"ore_pillar_spacing",at.first,at.second});
        if (!resourceOwners_.empty() && cell) recordOre(at,0,true);
    }

    // Audit the connected fields after terrain decoration, using their
    // real owners and ignoring the ore price hidden under each pillar.
    const auto fields = SurveyOreFields(ore);
    std::vector<int> mainOre(budget.size());
    for (const auto& field : fields) if (field.atBase)
        for (size_t i = 0; i < budget.size(); ++i) if (field.owners & (1u<<i))
            mainOre[i] = (std::max)(mainOre[i],field.value);
    struct Coverage { int fields = 0, supported = 0; int64_t value = 0, supportedValue = 0; };
    std::vector<Coverage> coverage(budget.size());
    for (const auto& field : fields) {
        DiagLog("RESOURCE-ORE-FIELD at=%d,%d owners=%u base=%d cells=%d value=%d pillars=%d",
            field.at.first,field.at.second,static_cast<unsigned>(field.owners),field.atBase,field.cells,field.value,field.pillars);
        if (field.atBase) continue;
        for (size_t i = 0; i < budget.size(); ++i) if (field.owners & (1u<<i)) {
            const int minimum = MinimumWildOreFieldValue(mainOre[i]);
            if (field.value < minimum)
                issues.push_back({"wild_ore_field_value",field.at.first,field.at.second,-1,-1,minimum,field.value});
            auto& covered = coverage[i];
            ++covered.fields;
            covered.value += field.value;
            if (field.pillars) {
                ++covered.supported;
                covered.supportedValue += field.value;
            }
        }
    }
    for (size_t i = 0; i < budget.size(); ++i) {
        const auto& ore = coverage[i];
        if (ore.supported*5 < ore.fields*4 || ore.supportedValue*5 < ore.value*4) {
            const auto& at = startingPoints_[i].coords;
            const int percent = ore.value ? static_cast<int>(ore.supportedValue*100/ore.value) : 0;
            issues.push_back({"wild_ore_pillars",at.X,at.Y,-1,-1,80,(std::min)(percent,ore.supported*100/ore.fields)});
        }
    }
}
