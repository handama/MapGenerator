#include "pch.h"
#include "MapGen.h"
#include <fstream>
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
    constexpr int MaximumWildFields = 4;
    constexpr int MaximumStartingPillars = 6;
    constexpr int OffshoreGemChance = 40;
    constexpr size_t MinimumOffshoreGemCells = 4;

    int OwnerCount(unsigned owners)
    {
        int count = 0;
        for (; owners; owners &= owners-1) ++count;
        return count;
    }

    int MinimumOutsideMultiplier(int players) { return players <= 4 ? 2 : 1; }
    int MinimumWildOreFieldValue(int mainOreValue) { return (mainOreValue * 2 + 4) / 5; }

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
        int pillarLimit = 0;
        uint32_t salt = 0;
        // For each cell, the first prefix containing its complete 3x3 ring.
        std::vector<size_t> interiorAt;
        std::vector<uint8_t> pillarCapacity;
        std::map<XY, size_t> position;

        int PillarCount(size_t prefix) const { return pillarCapacity.empty() ? 0 : pillarCapacity[prefix]; }
        bool Contains(XY at, size_t prefix) const
        {
            const auto found = position.find(at);
            return found != position.end() && found->second <= prefix;
        }

        void IndexInterior(const std::vector<uint8_t>* pillarSites = nullptr)
        {
            if (!pillarLimit) return;
            const size_t absent = cells.size() + 1;
            interiorAt.assign(cells.size(), absent);
            pillarCapacity.assign(absent, 0);
            position.clear();
            for (size_t i = 0; i < cells.size(); ++i) position.emplace(cells[i], i + 1);
            std::vector<std::array<int, 4>> activated(absent);
            for (size_t i = 0; i < cells.size(); ++i) {
                if (pillarSites && !(*pillarSites)[i]) continue;
                size_t ring = 0;
                for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                    const auto found = position.find(Offset(cells[i], {dx, dy}));
                    ring = (std::max)(ring, found == position.end() ? absent : found->second);
                }
                interiorAt[i] = ring;
                if (ring != absent) ++activated[ring][Parity(cells[i])];
            }
            // A parity class guarantees one ore cell between its pillars.
            // Count feasible pillars for pricing before fitting the plots.
            std::array<int, 4> eligible{};
            for (size_t prefix = 1; prefix < absent; ++prefix) {
                for (size_t phase = 0; phase < eligible.size(); ++phase)
                    eligible[phase] += activated[prefix][phase];
                pillarCapacity[prefix] = static_cast<uint8_t>((std::min)(pillarLimit,
                    *std::max_element(eligible.begin(), eligible.end())));
            }
        }

        std::vector<size_t> DistributePillars(size_t prefix) const
        {
            const int wanted = PillarCount(prefix);
            if (!wanted) return {};
            std::array<std::vector<size_t>, 4> separated;
            std::vector<size_t> interior;
            std::vector<int> outerGaps(prefix);
            for (size_t i = 0; i < prefix; ++i) {
                if (interiorAt[i] > prefix) continue;
                interior.push_back(i);
                separated[Parity(cells[i])].push_back(i);
                for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx)
                    outerGaps[i] += !Contains(Offset(cells[i], {dx, dy}), prefix);
            }
            const auto& initial = *std::max_element(separated.begin(), separated.end(), [](const auto& a, const auto& b) {
                return a.size() < b.size();
            });
            const auto squared = [](XY a, XY b) {
                const int dx = a.first - b.first, dy = a.second - b.second;
                return dx * dx + dy * dy;
            };
            std::vector<size_t> chosen{initial[salt % initial.size()]};
            while (chosen.size() < static_cast<size_t>(wanted)) {
                const auto distance = [&](size_t c) {
                    int nearest = (std::numeric_limits<int>::max)();
                    for (const auto mark : chosen) nearest = (std::min)(nearest, squared(cells[c], cells[mark]));
                    return nearest;
                };
                chosen.push_back(*std::max_element(initial.begin(), initial.end(), [&](size_t a, size_t b) {
                    return distance(a) < distance(b);
                }));
            }

            // Assign the field's interior to the nearest pillars. Excluding
            // the outer ring keeps a long edge from pulling pillars outward.
            struct Cluster { int x = 0, y = 0, count = 0; };
            for (int round = 0; round < 8; ++round) {
                std::vector<Cluster> clusters(chosen.size());
                for (const auto i : interior) {
                    const auto nearest = std::min_element(chosen.begin(), chosen.end(), [&](size_t a, size_t b) {
                        return squared(cells[i], cells[a]) < squared(cells[i], cells[b]);
                    });
                    auto& cluster = clusters[nearest - chosen.begin()];
                    cluster.x += cells[i].first;
                    cluster.y += cells[i].second;
                    ++cluster.count;
                }
                bool moved = false;
                for (size_t p = 0; p < chosen.size(); ++p) {
                    const auto& cluster = clusters[p];
                    const double x = static_cast<double>(cluster.x) / cluster.count;
                    const double y = static_cast<double>(cluster.y) / cluster.count;
                    const auto score = [&](size_t c) {
                        const double dx = cells[c].first - x, dy = cells[c].second - y;
                        return dx * dx + dy * dy + outerGaps[c] * .08;
                    };
                    size_t best = chosen[p];
                    double bestScore = score(best);
                    for (const auto c : interior) {
                        const double scoreAt = score(c);
                        if (scoreAt >= bestScore) continue;
                        bool clear = true;
                        for (size_t other = 0; other < chosen.size(); ++other) {
                            if (other == p) continue;
                            const auto at = cells[chosen[other]];
                            if (std::abs(at.first - cells[c].first) <= 1 && std::abs(at.second - cells[c].second) <= 1) {
                                clear = false;
                                break;
                            }
                        }
                        if (clear) {
                            best = c;
                            bestScore = scoreAt;
                        }
                    }
                    moved |= chosen[p] != best;
                    chosen[p] = best;
                }
                if (!moved) break;
            }
            return chosen;
        }

    private:
        static int Parity(XY at) { return (at.first & 1) + 2 * (at.second & 1); }
    };

    template<class Allows>
    void GrowField(FieldFootprint& shape, int count, uint32_t salt, Allows allows, int crossAxisBias = 0)
    {
        if (shape.cells.size() >= static_cast<size_t>(count)) return;
        using Site = std::pair<int,XY>;
        std::priority_queue<Site,std::vector<Site>,std::greater<Site>> frontier;
        std::set<XY> visited(shape.cells.begin(),shape.cells.end());
        const int radius = (std::max)(3,static_cast<int>(std::sqrt(count/3.14159)));
        const auto cape = TurnOffset({radius*4/5, radius/4},salt & 7);
        const auto shoulder = TurnOffset({-radius*2/3, radius/2},(salt >> 4) & 7);
        const int xWeight = 8 + (salt % 8), yWeight = 10 + ((salt>>8) % 10) + crossAxisBias;
        const int diagonalBias = static_cast<int>((salt >> 16) % 13) - 6;
        const auto cost = [&](XY at, XY origin) {
            const int x = at.first-origin.first, y = at.second-origin.second;
            return x*x*xWeight + y*y*yWeight + x*y*diagonalBias;
        };
        const int pitch = (std::max)(2, radius / 2);
        const auto edgeNoise = [&](XY at) {
            const int x = at.first, y = at.second;
            const int latticeX = (x < 0 ? x + 1 - pitch : x) / pitch;
            const int latticeY = (y < 0 ? y + 1 - pitch : y) / pitch;
            const int dx = x - latticeX * pitch, dy = y - latticeY * pitch;
            const auto grain = [&](int px, int py) {
                return static_cast<int>(RandomMapGenerator::CoordHash(px, py, salt ^ 0x5F21u) % 17);
            };
            const int top = (pitch - dx) * grain(latticeX, latticeY) + dx * grain(latticeX + 1, latticeY);
            const int bottom = (pitch - dx) * grain(latticeX, latticeY + 1) + dx * grain(latticeX + 1, latticeY + 1);
            return static_cast<int>(static_cast<int64_t>(top * (pitch - dy) + bottom * dy) * radius * radius
                / (4 * pitch * pitch));
        };
        const auto offerNeighbors = [&](XY at) {
            for (XY direction : Cardinal) {
                const auto next = Offset(at,direction);
                if (!visited.insert(next).second || !allows(next)) continue;
                const int x = next.first, y = next.second;
                const int grain = static_cast<int>(RandomMapGenerator::CoordHash(x,y,salt)%29) * (std::max)(1,radius/3);
                const int lobe = (std::min)(cost(next,cape)+2*radius*radius, cost(next,shoulder)+3*radius*radius);
                frontier.emplace((std::min)(cost(next,{0,0}),lobe)+edgeNoise(next)+grain,next);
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

    // Give a small supported field one complete ring. Larger fitted fields
    // choose pillar positions from their own interiors after all trimming.
    FieldFootprint FieldShape(int deposits, int pillars, uint32_t salt, int crossAxisBias = 0, bool leaveGaps = false)
    {
        FieldFootprint shape;
        shape.cells.emplace_back(0, 0);
        shape.pillarLimit = pillars;
        shape.salt = salt;
        if (pillars) {
            for (const auto step : Cardinal) shape.cells.push_back(step);
            for (int y : {-1,1}) for (int x : {-1,1}) shape.cells.emplace_back(x, y);
        }
        const int radius = (std::max)(3, static_cast<int>(std::sqrt((deposits + pillars) / 3.14159)));
        const auto firstGap = TurnOffset({radius*2/3, radius/3}, salt & 7);
        const auto secondGap = TurnOffset({-radius/2, -radius/2}, salt & 7);
        GrowField(shape, deposits + pillars, salt, [&](XY at) {
            if (!leaveGaps || (std::abs(at.first) <= 1 && std::abs(at.second) <= 1)) return true;
            const auto insideGap = [&](XY center, int breadth) {
                const int x = at.first - center.first, y = at.second - center.second;
                return x*x + 2*y*y <= breadth;
            };
            if (insideGap(firstGap, radius >= 7 ? 6 : 2) || insideGap(secondGap, radius >= 6 ? 4 : 1)) return false;
            const int distance = (std::max)(std::abs(at.first), std::abs(at.second));
            return distance > radius || RandomMapGenerator::CoordHash(at.first, at.second, salt ^ 0xA133u) % 19 != 0;
        }, crossAxisBias);
        shape.IndexInterior();
        return shape;
    }

    int SmoothedData(const RandomMapGenerator& map, XY at)
    {
        int neighbors = 0;
        for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const auto adjacent = Offset(at,{dx,dy});
            const auto* cell = map.GetCellAt(adjacent.first,adjacent.second);
            neighbors += cell && MapGenOre::OverlayKind(cell->OverlayTypeIndex) != ResourceKind::None;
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
        std::vector<int> gemPrices;
    };

    // Translation, quarter rotations and reflection cannot make two
    // otherwise identical gem patches count as different landforms.
    std::vector<XY> GemOutline(const std::vector<XY>& cells,size_t count)
    {
        std::vector<XY> best;
        std::vector<XY> sorted(count);
        for (unsigned direction=0;direction<8;++direction) {
            XY corner{INT_MAX,INT_MAX};
            for (size_t i=0;i<count;++i) {
                const auto [x,y]=sorted[i]=TurnOffset(cells[i],direction);
                corner.first=(std::min)(corner.first,x);
                corner.second=(std::min)(corner.second,y);
            }
            for (auto& [x,y] : sorted) {x-=corner.first;y-=corner.second;}
            std::sort(sorted.begin(),sorted.end());
            if (best.empty() || sorted<best) best=sorted;
        }
        return best;
    }

    struct FieldDraft {
        ResourceKind kind;
        FieldFootprint footprint;
        std::vector<int> values;
        std::vector<Plot> plots;
        size_t count = 0;
        size_t minimumCount = 2;
        int minimumValue = 0;
        std::vector<size_t> pillars;
        int value = 0;
    };

    // Price the prefix with the pillar's own ore removed. This is an upper
    // bound until the neighbouring frames have been smoothed around the hole.
    std::vector<int> FieldValues(const FieldFootprint& shape, int unitValue)
    {
        std::map<XY,size_t> placed;
        std::vector<int> values(shape.cells.size()+1), neighbors(shape.cells.size(),1);
        int data = 0;
        for (size_t i = 0; i < shape.cells.size(); ++i) {
            const auto at = shape.cells[i];
            for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
                const auto other = placed.find(Offset(at,{x,y}));
                if (other == placed.end()) continue;
                const auto peer = other->second;
                const int previous = neighbors[peer]++;
                data += MapGenOre::SmoothData(previous+1)-MapGenOre::SmoothData(previous);
                ++neighbors[i];
            }
            placed.emplace(at,i);
            data += MapGenOre::SmoothData(neighbors[i]);
            values[i+1] = (data - shape.PillarCount(i+1) * MapGenOre::SmoothData(9)) * unitValue;
        }
        return values;
    }

    struct FieldPrice {
        size_t count = 0;
        int value = 0;
        std::vector<size_t> pillars;
    };

    FieldPrice AffordablePrefix(const FieldFootprint& shape, const std::vector<int>& values, int unitValue,
        size_t limit, int price, size_t minimumCount, int minimumValue)
    {
        FieldPrice best;
        for (size_t count = limit; count >= minimumCount; --count) {
            int value = values[count];
            // Removing a pillar can lower each of eight neighbouring frames
            // by at most two. Skip prefixes that cannot match the price.
            if (value < minimumValue || value <= best.value
                || value - 16 * shape.PillarCount(count) * unitValue > price) continue;
            auto pillars = shape.DistributePillars(count);
            std::map<XY, int> holesNear;
            for (const auto pillar : pillars)
                for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx)
                    if (dx || dy) ++holesNear[Offset(shape.cells[pillar], {dx, dy})];
            for (const auto& entry : holesNear) {
                int neighbors = 0;
                for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx)
                    neighbors += shape.Contains(Offset(entry.first, {dx, dy}), count);
                value -= (MapGenOre::SmoothData(neighbors) - MapGenOre::SmoothData(neighbors - entry.second)) * unitValue;
            }
            if (value >= minimumValue && value <= price && value > best.value)
                best = {count, value, std::move(pillars)};
        }
        return best;
    }

    struct MineralCell {
        ResourceKind kind;
        uint8_t owners;
        bool atBase;
        bool pillar;
        int value;
    };

    struct MineralField {
        XY at;
        ResourceKind kind;
        uint8_t owners;
        bool atBase;
        int value = 0, cells = 0, pillars = 0;
    };

    std::vector<MineralField> SurveyMineralFields(std::map<XY,MineralCell>& unvisited)
    {
        std::vector<MineralField> fields;
        while (!unvisited.empty()) {
            const auto first = unvisited.begin();
            MineralField field{first->first,first->second.kind,first->second.owners,first->second.atBase};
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
                if (peer != unvisited.end() && peer->second.kind == field.kind
                    && peer->second.owners == field.owners && peer->second.atBase == field.atBase)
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

void RandomMapGenerator::AddTiberium(const std::set<MapGenConnections::XY>* travelRoutes)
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
#if RMG_DEV
    if (travelRoutes && GetEnvironmentVariableA("RMG_CAPTURE_RESOURCE_ROUTES",nullptr,0)) {
        const auto path = outputDir_+L"before-minerals-routes-"+std::to_wstring(config_.mapRngSeed)+L".txt";
        std::ofstream trace(path.c_str());
        trace << "x y tile sub level ramp travel_only\n";
        for (const auto at : *travelRoutes) {
            const auto cell = scene.cells.find(at);
            if (cell == scene.cells.end()) continue;
            const auto& c = cell->second;
            trace << at.first << ' ' << at.second << ' ' << c.tile << ' ' << c.sub << ' '
                << c.level << ' ' << c.ramp << ' ' << c.reservedLandRoute << '\n';
        }
    }
#endif
    const auto occupied = OccupiedLandCells(scene);
    const auto beach = ShoreBeachCells(scene);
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
        bool onTravelRoute = false;
    };
    std::vector<Ground> ground(static_cast<size_t>(side)*side);
    std::vector<std::vector<FieldSite>> sites(neutral+1);
    std::map<int,int> offshoreGroups;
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
            || IsWoodBridgeLanding(x,y) || IsHighBridgeObjectClearance(x,y) || IsStartExpansionArea(x,y)
            || IsFixedTerrainCell(x,y)
            || beach.count(at) || MapGenConnections::IsCliffBackCovered(scene,at)
            || MapGenConnections::TerrainViewBlocked(scene, at, cell->Level)) continue;

        const int id = index(at);
        int group = neutral, rank = 0;
        const auto offshore = entry.second.builtIsland ? offshoreIslandFloors_.find(at) : offshoreIslandFloors_.end();
        if (offshore != offshoreIslandFloors_.end()) {
            const auto [slot, added] = offshoreGroups.try_emplace(offshore->second,static_cast<int>(sites.size()));
            if (added) sites.emplace_back();
            group = slot->second;
        } else if (players) {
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
        ground[id] = {group,cell->Level,0,false,travelRoutes && travelRoutes->count(at) != 0};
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
    const auto indexPillarSites = [&](FieldFootprint& shape,const std::vector<Plot>& plots,size_t prefix,int unit) {
        // Mineral overlays are traversable. The terrain objects in an ore
        // field are the part that can obstruct a proved vehicle route.
        // Price all copies using positions where each copy can place a pillar.
        if (travelRoutes && shape.pillarLimit) {
            std::vector<uint8_t> allowed(shape.cells.size(),1);
            for (const auto& plot : plots) for (size_t i = 0; i < prefix; ++i)
                if (ground[index(plot.cells[i])].onTravelRoute) allowed[i] = 0;
            shape.IndexInterior(&allowed);
        }
        return FieldValues(shape,unit);
    };
    using GemOffers=std::vector<Plot>;
    const auto gemOffers = [&](const std::vector<FieldSite>& candidates,int wanted,uint32_t grain,uint8_t owners,
                               const auto& accepts) {
        GemOffers offers;
        std::vector<XY> tried;
        const int spread=(std::max)(3,static_cast<int>(std::sqrt(wanted)) / 3);
        for (const auto& site : candidates) {
            const int origin=index(site.at);
            if (ground[origin].reserved || !accepts(origin)) continue;
            if (std::any_of(tried.begin(),tried.end(),[&](XY at) {
                return (std::max)(std::abs(at.first-site.at.first),std::abs(at.second-site.at.second))<spread;
            })) continue;
            tried.push_back(site.at);
            const uint32_t shapeSeed=CoordHash(site.at.first,site.at.second,grain);
            FieldFootprint shape;
            shape.cells.emplace_back(0,0);
            // Start with an empty footprint for this physical plot. The
            // frontier sees its own free ground, elevation and ownership.
            GrowField(shape,wanted,shapeSeed,[&](XY offset) {
                const auto at=Offset(site.at,offset);
                if (!within(at)) return false;
                const int id=index(at);
                return !ground[id].reserved && ground[id].level==ground[origin].level && accepts(id);
            },static_cast<int>((shapeSeed>>22)%11)-4);
            if (shape.cells.size()>=2) {
                auto values=FieldValues(shape,unitValue(ResourceKind::Gems));
                for (auto& at : shape.cells) at=Offset(at,site.at);
                offers.push_back({std::move(shape.cells),owners,0,std::move(values)});
            }
            if (offers.size()==8 || tried.size()==32) break;
        }
        return offers;
    };
    const auto gemOutlines = [&](const FieldDraft* exclude = nullptr) {
        std::set<std::vector<XY>> outlines;
        for (const auto& field : fields)
            if (&field!=exclude && field.kind==ResourceKind::Gems && field.count)
                for (const auto& plot : field.plots)
                    if (plot.cells.size()>=4) outlines.insert(GemOutline(plot.cells,plot.cells.size()));
        return outlines;
    };
    // Choose a price *after* the plots have each grown independently.
    // A smooth 40-cell patch can be worth more than a narrow 45-cell one.
    // Matching the actual overlay value keeps this independent of shape.
    const auto matchGemPrice = [&](const std::vector<GemOffers>& offers,size_t minimumCount,
                                   int limit,int minimumValue,const std::set<std::vector<XY>>& used) {
        using Choice=std::pair<size_t,size_t>;
        std::vector<std::map<int,std::vector<Choice>>> choices(offers.size());
        for (size_t group=0;group<offers.size();++group) {
            for (size_t i=0;i<offers[group].size();++i) {
                const auto& plot=offers[group][i];
                for (size_t count=minimumCount;count<=plot.cells.size();++count) {
                    const int value=plot.gemPrices[count];
                    if (value>=minimumValue && value<=limit) choices[group][value].emplace_back(i,count);
                }
            }
            if (choices[group].empty()) return std::pair{0,std::vector<Plot>{}};
        }
        if (choices.empty()) return std::pair{0,std::vector<Plot>{}};
        for (auto price=choices.front().rbegin();price!=choices.front().rend();++price) {
            const int value=price->first;
            if (!std::all_of(choices.begin()+1,choices.end(),[&](const auto& prices) {return prices.count(value);})) continue;
            std::set<std::vector<XY>> selected;
            std::vector<Plot> plots;
            for (size_t group=0;group<offers.size();++group) {
                const size_t before=plots.size();
                for (const auto [offer,count] : choices[group].at(value)) {
                    const auto& plot=offers[group][offer];
                    // The smallest fields can have only one possible legal
                    // silhouette at a given price. They still grow separately.
                    if (count>=4) {
                        auto outline=GemOutline(plot.cells,count);
                        if (used.count(outline) || !selected.insert(std::move(outline)).second) continue;
                    }
                    plots.push_back({{},plot.owners,0,{}});
                    plots.back().cells.assign(plot.cells.begin(),plot.cells.begin()+count);
                    plots.back().gemPrices.assign(plot.gemPrices.begin(),plot.gemPrices.begin()+count+1);
                    break;
                }
                if (before==plots.size()) break;
            }
            if (plots.size()==offers.size()) return std::pair{value,std::move(plots)};
        }
        return std::pair{0,std::vector<Plot>{}};
    };
    const auto planFields = [&](int first, int groups, int wanted, ResourceKind kind, int pillars,
        uint32_t shapeSeed, int priceLimit = (std::numeric_limits<int>::max)(), int minimumValue = 1) {
        if (wanted < 2) return 0;
        if (kind==ResourceKind::Gems) {
            const size_t minimumCount=first>neutral ? MinimumOffshoreGemCells : 2;
            const int capacity=first==wildFirst && players && wanted>=15 ? wanted+wanted/4 : wanted;
            std::vector<GemOffers> offers;
            for (int i=0;i<groups;++i) {
                const int group=first+i;
                const auto accepts=[&](int id) {return ground[id].group==group && !ground[id].ownerBoundary;};
                const auto grain=CoordHash(group,i,shapeSeed);
                offers.push_back(gemOffers(sites[group],capacity,grain,first>=neutral ? 0 : uint8_t(1u<<i),accepts));
            }
            auto [value,plots]=matchGemPrice(offers,minimumCount,priceLimit,minimumValue,gemOutlines());
            if (!value) return 0;
            size_t count=plots.front().cells.size();
            for (const auto& plot : plots) {
                reserve(plot,plot.cells.size(),1);
                count=(std::min)(count,plot.cells.size());
            }
            fields.push_back({kind,{}, {},std::move(plots),count,minimumCount,minimumValue,{},value});
            return value;
        }
        const int unit = unitValue(kind);
        auto shape = FieldShape(wanted,pillars,shapeSeed);
        auto values = FieldValues(shape,unit);
        const bool wildOre = players && first == wildFirst && kind == ResourceKind::Ore;
        const bool islandOre = first > neutral && kind == ResourceKind::Ore;
        if ((wildOre || islandOre) && !pillars) return 0;
        const size_t minimumCount = wildOre || islandOre ? 9 : (first > neutral ? MinimumOffshoreGemCells : 2);
        const size_t desired = AffordablePrefix(shape,values,unit,shape.cells.size(),priceLimit,minimumCount,minimumValue).count;
        if (!desired) return 0;
        const auto fitPlots = [&](const FieldFootprint& footprint, size_t target) {
            size_t common = target;
            std::vector<Plot> plots;
            for (int i = 0; i < groups; ++i) {
                const int group = first+i;
                auto plot = fitField(sites[group],footprint.cells,wildOre ? target : common,[&](int id) {
                    return ground[id].group == group && !ground[id].ownerBoundary;
                });
                common = (std::min)(common,plot.cells.size());
                if (common < minimumCount) return std::pair{size_t{0},std::vector<Plot>{}};
                plot.owners = first >= neutral ? 0 : static_cast<uint8_t>(1u<<i);
                plots.push_back(std::move(plot));
            }
            return std::pair{common,std::move(plots)};
        };
        auto [common,plots] = fitPlots(shape,desired);
        if (!common) return 0;
        if (kind == ResourceKind::Ore && players && !islandOre) {
            const int fittedPillars = shape.PillarCount(common);
            const int target = wildOre ? static_cast<int>(desired)
                : fittedPillars + static_cast<int>(std::lround((common-fittedPillars)*oreScale));
            if (target > static_cast<int>(common)) {
                // Extend the fitted core in offsets usable by all copies.
                // Skip obstructed offsets so a single rock or slope does
                // not end growth on the open sides of a mine.
                shape.cells.resize(common);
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
                shape.IndexInterior();
                if (first == baseFirst && common < static_cast<size_t>(target)) {
                    // A compact core can fit while its expanded shape hits the
                    // build apron or a road. Try a longer footprint using the
                    // same candidate sites, before reserving any cells.
                    auto longer = FieldShape(target-fittedPillars,pillars,shapeSeed,16);
                    auto [length,alternate] = fitPlots(longer,longer.cells.size());
                    if (length > common && longer.PillarCount(length) >= fittedPillars) {
                        common = length;
                        shape = std::move(longer);
                        plots = std::move(alternate);
                    }
                }
            }
        }
        values = indexPillarSites(shape,plots,common,unit);
        auto priced = AffordablePrefix(shape,values,unit,common,priceLimit,minimumCount,minimumValue);
        if (!priced.count || ((wildOre || islandOre) && priced.pillars.empty())) return 0;

        const bool atBase = players && first == baseFirst;
        const int solidCount = static_cast<int>(priced.count);
        const bool extraSpace = !atBase && solidCount >= (pillars ? 24 : 15)
            && std::all_of(sites.begin()+first, sites.begin()+first+groups, [&](const auto& group) {
                return group.size() >= 2 * priced.count;
            });
        if (extraSpace) {
            const int expanded = solidCount + (std::max)(8, solidCount/4);
            auto sparse = FieldShape(expanded-pillars, pillars, shapeSeed ^ 0x6319u, 0, true);
            auto [space, candidates] = fitPlots(sparse, sparse.cells.size());
            if (space >= priced.count) {
                auto sparseValues = indexPillarSites(sparse,candidates,space,unit);
                const int lowerValue = (std::max)(minimumValue, priced.value - (std::max)(unit*3, priced.value/20));
                const int upperValue = (std::min)(priceLimit, priced.value + (std::max)(unit*4, priced.value/35));
                auto trial = AffordablePrefix(sparse,sparseValues,unit,space,upperValue,minimumCount,lowerValue);
                if (trial.count && trial.pillars.size() >= priced.pillars.size()) {
                    DiagLog("RESOURCE-SPARSE base=0 kind=%d compact=%d sparse=%zu value=%d/%d",
                        static_cast<int>(kind),solidCount,trial.count,priced.value,trial.value);
                    shape = std::move(sparse);
                    values = std::move(sparseValues);
                    plots = std::move(candidates);
                    priced = std::move(trial);
                }
            }
        }
        for (const auto& plot : plots) reserve(plot,priced.count,1);
        fields.push_back({kind,std::move(shape),std::move(values),std::move(plots),priced.count,minimumCount,minimumValue,
            std::move(priced.pillars),priced.value});
        return priced.value;
    };
    const auto sum = [&](size_t first, size_t last) {
        int total = 0;
        for (size_t i = first; i < last; ++i) total += fields[i].value;
        return total;
    };
    const auto trim = [&](size_t first, size_t last, int budget) {
        for (size_t i = first; i < last; ++i) {
            auto& field = fields[i];
            if (field.kind==ResourceKind::Gems) {
                if (field.value<=budget) {budget-=field.value;continue;}
                std::vector<GemOffers> offered;
                for (const auto& plot : field.plots) {
                    reserve(plot,plot.cells.size(),-1);
                    offered.push_back({plot});
                }
                auto [value,plots]=matchGemPrice(offered,field.minimumCount,budget,field.minimumValue,
                    gemOutlines(&field));
                field.value=value;
                field.plots=std::move(plots);
                field.count=field.plots.empty() ? 0 : field.plots.front().cells.size();
                for (const auto& plot : field.plots) {
                    reserve(plot,plot.cells.size(),1);
                    field.count=(std::min)(field.count,plot.cells.size());
                }
                budget-=value;
                continue;
            }
            auto priced = AffordablePrefix(field.footprint,field.values,unitValue(field.kind),field.count,
                budget,field.minimumCount,field.minimumValue);
            for (const auto& plot : field.plots) {
                reserve(plot,field.count,-1);
                reserve(plot,priced.count,1);
            }
            field.count = priced.count;
            field.pillars = std::move(priced.pillars);
            field.value = priced.value;
            budget -= field.value;
        }
    };

    const auto varyStartingFields = [&](size_t end) {
        int spareCells = area * 3 / 10;
        for (size_t i = 0; i < end; ++i) spareCells -= static_cast<int>(fields[i].count);
        if (spareCells <= 3) return;
        std::vector<int> remaining(players, spareCells);
        std::vector<FieldDraft> variants;
        for (size_t i = 0; i < end; ++i) {
            auto& field = fields[i];
            if (field.kind==ResourceKind::Gems) continue;
            const int pillars = static_cast<int>(field.pillars.size());
            const int compact = static_cast<int>(field.count);
            if (compact < (pillars ? 24 : 15)) continue;
            const int unit = unitValue(field.kind);
            for (size_t owner = 0; owner < field.plots.size(); ++owner) {
                const int group = baseFirst + static_cast<int>(owner);
                if (remaining[owner] <= 3 || sites[group].size() < 2 * field.count) continue;
                const auto start = startingPoints_[owner].coords;
                const auto roll = CoordHash(start.X, start.Y, salt ^ 0xC9B31u);
                if (roll % 2 != 0) continue;

                auto& plot = field.plots[owner];
                reserve(plot, field.count, -1);
                const int expanded = compact + (std::min)(remaining[owner], (std::max)(8, compact / 4));
                for (uint32_t attempt = 0; attempt < 8; ++attempt) {
                    const auto seed = CoordHash(start.X, start.Y, (field.footprint.salt ^ 0x6319u) + 193u * attempt);
                    auto sparse = FieldShape(expanded - pillars, pillars, seed, 0, true);
                    auto values = FieldValues(sparse, unit);
                    // Spread the same smoothed value and keep every pillar.
                    auto price = AffordablePrefix(sparse, values, unit, sparse.cells.size(), field.value,
                        field.count + 1, field.value);
                    if (!price.count || price.pillars.size() != field.pillars.size()) continue;
                    auto replacement = fitField(sites[group], sparse.cells, price.count, [&](int id) {
                        return ground[id].group == group && !ground[id].ownerBoundary;
                    });
                    if (replacement.cells.size() != price.count || std::any_of(price.pillars.begin(),price.pillars.end(),
                        [&](size_t i) { return ground[index(replacement.cells[i])].onTravelRoute; })) continue;
                    replacement.owners = plot.owners;
                    reserve(replacement, price.count, 1);
                    remaining[owner] -= static_cast<int>(price.count) - compact;
                    DiagLog("RESOURCE-START-SPARSE player=%zu kind=%d compact=%d sparse=%zu value=%d",
                        owner, static_cast<int>(field.kind), compact, price.count, price.value);
                    variants.push_back({field.kind, std::move(sparse), std::move(values), {},
                        price.count, field.minimumCount, field.minimumValue, std::move(price.pillars), price.value});
                    variants.back().plots.push_back(std::move(replacement));
                    plot.cells.clear();
                    break;
                }
                if (!plot.cells.empty()) reserve(plot, field.count, 1);
            }
            field.plots.erase(std::remove_if(field.plots.begin(), field.plots.end(), [](const Plot& plot) {
                return plot.cells.empty();
            }), field.plots.end());
        }
        for (auto& variant : variants) fields.push_back(std::move(variant));
    };

    const double density = (std::min)(1.0,budget/2750.0);
    const int startingPillars = static_cast<int>(std::lround(density*MaximumStartingPillars));
    const int wildPillars = static_cast<int>(std::lround(density*4));
    const auto gemCount = [density](int total) {
        const int count = static_cast<int>(std::lround(total*(.08+.25*density)));
        return count < 2 ? 0 : (std::min)(count,total-2);
    };
    size_t sharedField = size_t(-1);
    int wildFieldCount = 0;
    if (players > 0) {
        const int minerals = (std::max)(2,static_cast<int>(std::lround(area*.31*density)));
        const int gems = gemCount(minerals);
        const int mainOreValue = planFields(baseFirst,players,minerals-gems,ResourceKind::Ore,startingPillars,salt ^ 0x61B3u);
        planFields(baseFirst,players,gems,ResourceKind::Gems,0,salt ^ 0x3021u);
        const size_t wildStart = fields.size();
        const int baseValue = sum(0,wildStart);
        const int minimum = MinimumOutsideMultiplier(players);
        const int goal = (minimum+1)*baseValue;
        // The larger main mine raises the wild budget too. Put a slightly
        // larger share into gems so wild ore can stay in a few fields.
        const int gemGoal = static_cast<int>(std::lround(goal*(.20+.37*density)));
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
            remainingPillars -= static_cast<int>(fields.back().pillars.size());
        }

        // Gem fields absorb the rest of the wild budget without creating
        // tiny ore fields. Keep one compact field available for sharing.
        if (players > 1 && density >= .20 && gemGoal > 0
            && fields.size()-wildStart+1 < MaximumWildFields) {
            const size_t slot = fields.size();
            const int placed = planFields(wildFirst,players,9,ResourceKind::Gems,0,salt ^ 0xBC4Au,
                (std::min)(gemGoal,goal-wildValue));
            if (placed) sharedField = slot;
            wildValue += placed;
        }

        const int valuePerGemCell = (std::max)(1,unitValue(ResourceKind::Gems)*8);
        for (unsigned section = 0; wildValue < goal && fields.size()-wildStart < MaximumWildFields; ++section) {
            const int missing = goal-wildValue;
            const int wanted = (std::max)(2,missing/valuePerGemCell+6);
            const int floor = wildValue >= minimum*baseValue ? (std::max)(1,baseValue/10) : 1;
            const int placed = planFields(wildFirst,players,wanted,ResourceKind::Gems,0,
                (salt ^ 0x9B27u)+193u*section,missing,floor);
            if (!placed) break;
            wildValue += placed;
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
        for (size_t i = wildStart; i < fields.size(); ++i) wildFieldCount += fields[i].count != 0;
        varyStartingFields(wildStart);
    } else {
        const int count = (std::min)(6,(std::max)(2,size_.width*size_.height/1950));
        const int minerals = (std::max)(2*count,budget/7);
        const int gems = gemCount(minerals);
        const int cells = static_cast<int>(std::lround((minerals-gems)*oreScale/(count-1)));
        for (int i = 0; i < count-1; ++i)
            planFields(neutral,1,cells,ResourceKind::Ore,wildPillars,salt+i*193u);
        planFields(neutral,1,gems,ResourceKind::Gems,0,salt ^ 0x3021u);
    }

    // Island deposits belong to the contestable terrain rather than to any
    // player's starting or mainland resource allotment.
    const int offshoreGemCells = (std::max)(static_cast<int>(MinimumOffshoreGemCells),2+static_cast<int>(std::lround(6*density)));
    for (const auto& [island, group] : offshoreGroups) {
        const auto roll = CoordHash(island,0,salt ^ 0x4E85Du);
        const bool lake = playableLakeIslands_.count(island) != 0;
        if (!lake && (roll%100 >= OffshoreGemChance || sites[group].size() < MinimumOffshoreGemCells)) continue;
        const int cells = lake ? std::clamp(static_cast<int>(sites[group].size() / 12), 8, 24) : offshoreGemCells;
        const int value = planFields(group, 1, cells, ResourceKind::Gems, 0, roll);
        if (!value) continue;
        const auto gems = fields.back().count;
        DiagLog("RESOURCE-OFFSHORE island=%d gems=%zu value=%d", island, gems, value);
        // Leave room for a complete 3x3 ore ring around one regenerating
        // pillar. A small island keeps its gems when the ring cannot fit.
        if (lake && gems >= 12 && (roll >> 9) % 4 == 0)
            planFields(group, 1, 8, ResourceKind::Ore, 1, roll ^ 0xAB03u);
    }

    auto oreOccupied = occupied;
    for (const auto& field : fields) {
        for (const auto pillar : field.pillars)
            for (const auto& plot : field.plots) oreOccupied.insert(plot.cells[pillar]);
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
            const int owners = OwnerCount(entry.first);
            // Every physical plot counts for every owner who can share it.
            if (wildFieldCount+owners-1 > MaximumWildFields || entry.second.size() < field.minimumCount*owners) continue;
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
                reserve(field.plots[i],field.plots[i].cells.size(),-1);
            }
            std::vector<Plot> replacements;
            auto used=gemOutlines(&field);
            for (size_t i=0;i<field.plots.size();++i)
                if (!(owners&(1u<<i)) && field.plots[i].cells.size()>=4)
                    used.insert(GemOutline(field.plots[i].cells,field.plots[i].cells.size()));
            for (size_t i = 0; i < members.size(); ++i) {
                const auto accepts=[&](int id) {return shareOwners[id]==owners;};
                const size_t count=field.plots[members[i]].cells.size();
                // A thinner plot can need more cells to carry the same price.
                const int wanted=static_cast<int>(count+(std::max)(size_t{3},count/4));
                auto offers=gemOffers(sharedSites.at(owners),wanted,CoordHash(owners,static_cast<int>(i),salt),owners,accepts);
                auto [value,plots]=matchGemPrice({std::move(offers)},field.minimumCount,field.value,field.value,used);
                if (!value) break;
                auto& plot=plots.front();
                if (plot.cells.size()>=4) used.insert(GemOutline(plot.cells,plot.cells.size()));
                reserve(plot,plot.cells.size(),1);
                replacements.push_back(std::move(plot));
            }
            if (replacements.size() == members.size()) {
                for (size_t i = 0; i < members.size(); ++i) field.plots[members[i]] = std::move(replacements[i]);
                placed |= owners;
            } else {
                for (const auto& replacement : replacements) reserve(replacement,replacement.cells.size(),-1);
                for (const auto i : members) reserve(field.plots[i],field.plots[i].cells.size(),1);
            }
        }
    }

    std::vector<XY> deposits;
    for (const auto& field : fields) {
        if (!field.count) continue;
        const int family = field.kind == ResourceKind::Ore ? 102 : 27;
        std::vector<bool> pillars(field.count);
        for (const auto pillar : field.pillars) pillars[pillar] = true;
        for (const auto& plot : field.plots) {
            const size_t count=field.kind==ResourceKind::Gems ? plot.cells.size() : field.count;
            for (size_t i = 0; i < count; ++i) {
                const auto at = plot.cells[i];
                resourceOwners_[index(at)] = plot.owners;
                const int x = at.first, y = at.second;
                if (field.kind==ResourceKind::Ore && pillars[i]) {
                    terrainObjects_.emplace_back(CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)},OrePillar);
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
        }
    }
    for (const auto at : deposits)
        GetCellAt(at.first,at.second)->OverlayData = static_cast<uint8_t>(SmoothedData(*this,at));

    if (!players) return;
    const auto plans = MeasureResourceBudgets();
    for (size_t i = 0; i < plans.size(); ++i) startingResourceBudgets_[i] = plans[i][0];
    wildResourceBudget_ = plans.front()[1];
}

void RandomMapGenerator::PaintMineralGround(const std::map<MapGenConnections::XY, int>& shoreBeach)
{
    const int density = MapGenControls::Percent(config_.surfaceDensity);
    if (!cellSlots_ || OreBudget() <= 0 || density == 0) return;
    const int wetness = MapGenControls::Percent(config_.wetness);

    // GreenTile is sand in Temperate and ice in Snow. SandTile is rocky
    // grass or dirty snow. RoughTile is the theater's darker grass.
    const auto available = [&](int plain, int transition) {
        return transition >= 0 && CanUseGroundDecoration(plain, transition) ? plain : -1;
    };
    const int sandOrIce = available(greenTileIndex_, clearToGreenLatIndex_);
    const int rockyGround = available(sandTileIndex_, clearToSandLatIndex_);
    const int darkGrass = available(roughTileIndex_, clearToRoughLatIndex_);
    if (sandOrIce < 0 && rockyGround < 0 && darkGrass < 0) return;

    constexpr int reach = 4;
    struct Distance {
        uint8_t ore;
        uint8_t gems;
    };
    const auto stride = static_cast<size_t>(slotStride_);
    std::vector<Distance> minerals(stride * slotRows_, {reach + 1, reach + 1});
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const auto kind = MapGenOre::OverlayKind(cell->OverlayTypeIndex);
        if (kind != ResourceKind::Ore && kind != ResourceKind::Gems) continue;
        const int x = cell->MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        for (int dy = -reach; dy <= reach; ++dy) {
            const int span = reach - std::abs(dy);
            for (int dx = -span; dx <= span; ++dx) {
                const int nx = x + dx, ny = y + dy;
                const auto* neighbor = GetCellAt(nx, ny);
                if (!neighbor || neighbor->Level != cell->Level) continue;
                auto& mark = minerals[nx + stride * ny];
                auto& distance = kind == ResourceKind::Ore ? mark.ore : mark.gems;
                distance = (std::min)(distance, static_cast<uint8_t>(std::abs(dx) + std::abs(dy)));
            }
        }
    }

    // Broad noise varies how much ground the local patches cover.
    // Mineral distance fades their influence into the surrounding ground.
    const uint32_t seed = config_.mapRngSeed ^ 0x0A78E5u;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (auto* cell = cells.Next()) {
        if (cell->IsoTileTypeIndex != 0 || cell->SlopeIndex || cell->Height
            || (cell->AltFlags & AltCellFlags_ContainsBuilding)) continue;
        const int x = cell->MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        const auto& mark = minerals[x + stride * y];
        const int distance = (std::min)(mark.ore, mark.gems);
        if (distance > reach || (distance != 0 && cell->OverlayTypeIndex >= 0)) continue;

        const int contour = ShapeNoise(x, y, 5, seed)
            + ShapeNoise(x, y, 4, seed ^ 0x59E13u) / 3
            + ShapeNoise(x, y, 15, seed ^ 0xA5077u) / 2;
        if (contour + 2 * (density - 50) < 14 * distance || shoreBeach.count({x, y}) || IsCliffBackCovered(cell)
            || IsFixedTerrainCell(x,y)
            || IsHighWoodBridgeClearance(x, y) || IsWoodBridgeLanding(x, y)) continue;

        const bool ore = mark.ore < mark.gems || (mark.ore == mark.gems && ShapeNoise(x, y, 7, seed ^ 0x2F5Eu) < 0);
        const int darkCutoff = ore ? 128 - 2 * (std::max)(0, wetness - 50)
                                   : -129 + 2 * (std::max)(0, 50 - wetness);
        int tile = -1;
        if (darkGrass >= 0 && ShapeNoise(x, y, 9, seed ^ 0x37D2u) > darkCutoff)
            tile = darkGrass;
        else {
            const bool sandy = ShapeNoise(x, y, 11, seed ^ 0x09B13u) < 0;
            tile = sandy ? sandOrIce : rockyGround;
            if (tile < 0) tile = sandy ? rockyGround : sandOrIce;
            if (tile < 0) tile = darkGrass;
        }
        if (tile >= 0) cell->IsoTileTypeIndex = tile;
    }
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
    // Sum the whole shared deposit before dividing. The priced amounts
    // divide evenly because each plot supplies the same yield. Cell and
    // pillar counts are descriptive and can round when reported per owner.
    for (unsigned owners = 1; owners < (1u<<budgets.size()); ++owners) {
        const int members = OwnerCount(owners);
        for (size_t player = 0; player < budgets.size(); ++player) if (owners & (1u<<player))
            for (size_t band = 0; band < 2; ++band) for (size_t i = 0; i < 5; ++i)
                budgets[player][band][i] += shares[owners][band][i]/members;
    }
    return budgets;
}

bool RandomMapGenerator::PreservesSharedResourceRoutes(const MapGenConnections::Snapshot& scene,
    const std::set<MapGenConnections::XY>& occupied, const StartingTravelRoutes* prepared) const
{
    using namespace MapGenConnections;
    if (std::none_of(resourceApproaches_.begin(),resourceApproaches_.end(),[](const auto& plot) {
        return OwnerCount(plot.second) > 1;
    })) return true;
    std::optional<StartingTravelRoutes> local;
    if (!prepared) prepared = &local.emplace(SurveyStartingTravelRoutes(scene,occupied));
    const auto& routes = prepared->wheel;
    const auto& travel = prepared->fromStarts;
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

bool RandomMapGenerator::RefitSharedResources(const MapGenConnections::Snapshot& scene, const StartingTravelRoutes* prepared)
{
    std::optional<StartingTravelRoutes> local;
    if (!prepared) prepared = &local.emplace(SurveyStartingTravelRoutes(scene,OccupiedLandCells(scene)));
    const auto& [occupied,wheels,travel] = *prepared;
    const auto reachable = [&](const auto& approach) {
        const int component = wheels.Component(approach.first);
        for (size_t i = 0; i < startingPoints_.size(); ++i) if (approach.second & (1u << i)) {
            const auto start = startingPoints_[i].coords;
            if (component < 0 || wheels.Component({start.X,start.Y}) != component) return false;
        }
        return true;
    };
    const auto balanced = [&](const auto& approach) {
        if (!reachable(approach)) return false;
        if (OwnerCount(approach.second) < 2) return true;
        int nearest = (std::numeric_limits<int>::max)(), farthest = 0;
        for (size_t i = 0; i < travel.size(); ++i) if (approach.second & (1u << i)) {
            const int distance = wheels.DistanceAt(travel[i],approach.first);
            if (distance < 0) return false;
            nearest = (std::min)(nearest,distance);
            farthest = (std::max)(farthest,distance);
        }
        return farthest-nearest <= SharedRouteTolerance;
    };
    // Each approach marks one mineral cell. A new grade can close access or
    // change the owners' relative distances while another cell in the same
    // deposit remains accessible and fair to exactly the same owners.
    for (auto& approach : resourceApproaches_) {
        if (balanced(approach)) continue;
        const auto start = scene.cells.find(approach.first);
        if (start == scene.cells.end()) continue;
        const auto kind = MapGenOre::OverlayKind(start->second.overlay);
        if (kind == ResourceKind::None) continue;
        std::set<MapGenConnections::XY> visited{approach.first};
        std::vector<MapGenConnections::XY> cells{approach.first};
        for (size_t i = 0; i < cells.size(); ++i) {
            const auto at = cells[i];
            if (balanced(std::pair{at,approach.second})) {
                DiagLog("RESOURCE-APPROACH moved from=%d,%d to=%d,%d",approach.first.first,approach.first.second,at.first,at.second);
                approach.first = at;
                break;
            }
            for (const auto step : {MapGenConnections::XY{1,0},{0,1},{-1,0},{0,-1}}) {
                const MapGenConnections::XY xy{at.first+step.first,at.second+step.second};
                const auto c = scene.cells.find(xy);
                if (c == scene.cells.end() || MapGenOre::OverlayKind(c->second.overlay) != kind
                    || resourceOwners_[xy.first+size_.workSide*xy.second] != approach.second || !visited.insert(xy).second) continue;
                cells.push_back(xy);
            }
        }
    }
    const bool lostApproach = std::any_of(resourceApproaches_.begin(),resourceApproaches_.end(),
        [&](const auto& approach) { return !reachable(approach); });
    if (!lostApproach && PreservesSharedResourceRoutes(scene,occupied,prepared)) return false;

    if (lostApproach && !resourceOwners_.empty()) {
        // A late cliff can isolate a whole wild gem plot. Move that plot
        // within its owner's reachable area and keep its exact priced shape.
        using namespace MapGenConnections;
        const int side = size_.workSide;
        const auto index = [side](XY at) { return at.first+side*at.second; };
        const auto beach = ShoreBeachCells(scene);
        const auto originalApproaches = resourceApproaches_;
        struct GemCell { int overlay, amount; uint8_t owners; };
        std::map<XY,GemCell> originalCells;
        const auto read = [&](XY at) {
            const auto* cell = GetCellAt(at.first,at.second);
            return GemCell{cell->OverlayTypeIndex,cell->OverlayData,resourceOwners_[index(at)]};
        };
        const auto write = [&](XY at,GemCell gem) {
            originalCells.try_emplace(at,read(at));
            auto* cell = GetCellAt(at.first,at.second);
            cell->OverlayTypeIndex = gem.overlay;
            cell->OverlayData = gem.amount;
            resourceOwners_[index(at)] = gem.owners;
        };
        const int reach = (std::max)(8,static_cast<int>(std::sqrt(config_.startingArea)));
        for (auto& approach : resourceApproaches_) {
            if (reachable(approach) || OwnerCount(approach.second) != 1) continue;
            const auto center = approach.first;
            if (!GetCellAt(center.first,center.second) || IsStartClearArea(center.first,center.second)
                || MapGenOre::OverlayKind(read(center).overlay) != ResourceKind::Gems) continue;
            std::vector<XY> field{center};
            std::set<XY> members{center};
            bool independent = true;
            for (size_t i=0; i<field.size() && independent; ++i) {
                const auto at = field[i];
                for (int y=-1; y<=1; ++y) for (int x=-1; x<=1; ++x) {
                    const auto next = Offset(at,{x,y});
                    if (!GetCellAt(next.first,next.second) || members.count(next)) continue;
                    const auto gem = read(next);
                    const auto kind = MapGenOre::OverlayKind(gem.overlay);
                    if (kind == ResourceKind::None) continue;
                    // Smoothing uses a full 3x3 neighborhood across all
                    // minerals. The translated field must carry all of it.
                    if (kind != ResourceKind::Gems || gem.owners != approach.second
                        || IsStartClearArea(next.first,next.second)) independent = false;
                    else {
                        members.insert(next);
                        field.push_back(next);
                    }
                }
            }
            if (!independent) continue;
            const auto fits = [&](XY shift) {
                const XY target = Offset(center,shift);
                int nearest = -1, best = (std::numeric_limits<int>::max)();
                for (size_t i=0; i<travel.size(); ++i) {
                    const int distance = wheels.DistanceAt(travel[i],target);
                    if (distance < 0 || distance >= best) continue;
                    nearest = static_cast<int>(i);
                    best = distance;
                }
                if (nearest < 0 || approach.second != (1u<<nearest)) return false;
                const auto root = scene.cells.find(target);
                if (root == scene.cells.end()) return false;
                for (const auto source : field) {
                    const auto at = Offset(source,shift);
                    const auto cell = scene.cells.find(at);
                    const auto* live = GetCellAt(at.first,at.second);
                    if (cell == scene.cells.end() || !live || (!members.count(at) && live->OverlayTypeIndex >= 0)
                        || live->SlopeIndex || live->Level != root->second.level || occupied.count(at)
                        || !InsideLocalSize(scene,at,cell->second) || IsStartClearArea(at.first,at.second)
                        || IsStartExpansionArea(at.first,at.second) || IsWoodBridgeLanding(at.first,at.second)
                        || IsHighBridgeObjectClearance(at.first,at.second) || beach.count(at)
                        || !(IsPlaceholderTile(live) || IsGreenGroundTile(live))
                        || MapGenConnections::IsCliffBackCovered(scene,at)
                        || MapGenConnections::TerrainViewBlocked(scene,at,live->Level)) return false;
                    for (int y=-1; y<=1; ++y) for (int x=-1; x<=1; ++x) {
                        const auto next = Offset(at,{x,y});
                        const auto* rim = GetCellAt(next.first,next.second);
                        if (rim && !members.count(next) && MapGenOre::OverlayKind(rim->OverlayTypeIndex) != ResourceKind::None)
                            return false;
                    }
                }
                return true;
            };
            std::optional<XY> shift;
            for (int distance=1; distance<=reach && !shift; ++distance)
                for (int x=-distance; x<=distance && !shift; ++x) {
                    const int y = distance-std::abs(x);
                    for (const int sign : {1,-1}) if (fits({x,y*sign})) { shift = XY{x,y*sign}; break; }
                }
            if (!shift) continue;
            std::vector<GemCell> mineral;
            mineral.reserve(field.size());
            for (const auto at : field) {
                mineral.push_back(read(at));
                write(at,{-1,0,0});
            }
            for (size_t i=0; i<field.size(); ++i) write(Offset(field[i],*shift),mineral[i]);
            for (auto& entrance : resourceApproaches_) if (members.count(entrance.first))
                entrance.first = Offset(entrance.first,*shift);
            DiagLog("RESOURCE-ACCESS moved gem field from=%d,%d offset=%d,%d cells=%zu",
                center.first,center.second,shift->first,shift->second,field.size());
        }
        if (!originalCells.empty()) {
            std::vector<Issue> issues;
            AuditResources(CaptureTerrainConnections(),issues);
            if (issues.empty()) return true;
            for (const auto& [at,gem] : originalCells) {
                auto* cell = GetCellAt(at.first,at.second);
                cell->OverlayTypeIndex = gem.overlay;
                cell->OverlayData = gem.amount;
                resourceOwners_[index(at)] = gem.owners;
            }
            resourceApproaches_ = originalApproaches;
        }
    }

    // Relief and highway work can move the equidistant corridor after ore
    // planning. Refit the deposits without disturbing the settled terrain.
    struct Deposit {
        MapCell* cell;
        int overlay;
        int data;
    };
    std::vector<Deposit> originalDeposits;
    for (const auto& [at, value] : scene.cells) {
        if (MapGenOre::OverlayKind(value.overlay) == ResourceKind::None) continue;
        auto* cell = GetCellAt(at.first, at.second);
        originalDeposits.push_back({cell, cell->OverlayTypeIndex, cell->OverlayData});
        cell->OverlayTypeIndex = -1;
        cell->OverlayData = 0;
    }
    const auto originalObjects = terrainObjects_;
    const auto originalStarting = startingResourceBudgets_;
    const auto originalWild = wildResourceBudget_;
    auto originalOwners = std::move(resourceOwners_);
    auto originalApproaches = std::move(resourceApproaches_);
    resourceApproaches_.clear();
    startingResourceBudgets_ = {};
    wildResourceBudget_ = {};
    terrainObjects_.erase(std::remove_if(terrainObjects_.begin(), terrainObjects_.end(), IsOrePillar),
        terrainObjects_.end());

    AddTiberium(&protectedLandRouteCells_);
    const auto updated = CaptureTerrainConnections();
    std::vector<MapGenConnections::Issue> issues;
    AuditResources(updated, issues);
    // Keep the starting yields. At the same ore setting a wild refit may add
    // up to one full ore cell of value. Pillar placement is audited separately.
    const bool sameStartingYield = std::equal(startingResourceBudgets_.begin(), startingResourceBudgets_.end(),
        originalStarting.begin(), [](const auto& next, const auto& prior) {
            return std::tie(next[1], next[3]) == std::tie(prior[1], prior[3]);
        });
    const int wildValueChange = (wildResourceBudget_[1] - originalWild[1]) * settings_.OreValuePerUnit
        + (wildResourceBudget_[3] - originalWild[3]) * settings_.GemValuePerUnit;
    const int fullOreCell = MapGenOre::SmoothData(9) * settings_.OreValuePerUnit;
    if (issues.empty() && sameStartingYield && wildValueChange >= 0 && wildValueChange <= fullOreCell) {
        DiagLog("RESOURCE-REFIT accepted on settled terrain");
        return true;
    }

    for (const auto& [at, value] : updated.cells) {
        if (MapGenOre::OverlayKind(value.overlay) == ResourceKind::None) continue;
        auto* cell = GetCellAt(at.first, at.second);
        cell->OverlayTypeIndex = -1;
        cell->OverlayData = 0;
    }
    for (const auto& deposit : originalDeposits) {
        deposit.cell->OverlayTypeIndex = deposit.overlay;
        deposit.cell->OverlayData = deposit.data;
    }
    terrainObjects_ = originalObjects;
    startingResourceBudgets_ = originalStarting;
    wildResourceBudget_ = originalWild;
    resourceOwners_ = std::move(originalOwners);
    resourceApproaches_ = std::move(originalApproaches);
    DiagLog("RESOURCE-REFIT rejected issues=%zu", issues.size());
    return false;
}

void RandomMapGenerator::AuditResources(const MapGenConnections::Snapshot& scene,
    std::vector<MapGenConnections::Issue>& issues, std::optional<StartingTravelRoutes>* prepared) const
{
    using namespace MapGenConnections;
    const auto budget = MeasureResourceBudgets();
    const size_t groupCount = startingTeams_.empty() ? budget.size()
        : *std::max_element(startingTeams_.begin(),startingTeams_.end());
    struct GroupBudget { PlayerResourceBudget resources{}, expected{}; XY anchor{}; int members = 0; };
    std::vector<GroupBudget> groups(groupCount);
    const auto prices = [&](const std::array<int,5>& totals) {
        return std::array{totals[1]*settings_.OreValuePerUnit,totals[3]*settings_.GemValuePerUnit};
    };
    const auto value = [&](const std::array<int,5>& totals) {
        const auto [ore,gems] = prices(totals);
        return ore+gems;
    };
    const int minimum = MinimumOutsideMultiplier(static_cast<int>(budget.size()));
    for (size_t i = 0; i < budget.size(); ++i) {
        const auto start = startingPoints_[i].coords;
        auto& group = groups[startingTeams_.empty() ? i : startingTeams_[i]-1];
        if (!group.members++) group.anchor = {start.X,start.Y};
        // Price ore and gems after smoothing. The planned value for each
        // kind is shared; individual plots can use different amounts of land.
        for (const size_t j : {1u,3u}) {
            group.resources[0][j] += budget[i][0][j];
            group.resources[1][j] += budget[i][1][j];
            group.expected[0][j] += startingResourceBudgets_.front()[j];
            group.expected[1][j] += wildResourceBudget_[j];
        }
        const int base = value(budget[i][0]), wild = value(budget[i][1]);
        if (wild < minimum*base || wild > (minimum+2)*base)
            issues.push_back({"resource_wild_ratio",start.X,start.Y,-1,-1,minimum*base,wild});
        DiagLog("RESOURCE-PLAYER id=%zu base=%d/%d/%d wild=%d/%d/%d value=%d/%d",i,
            budget[i][0][1],budget[i][0][3],budget[i][0][4],budget[i][1][1],budget[i][1][3],budget[i][1][4],base,wild);
    }
    for (size_t i = 0; i < groups.size(); ++i) {
        const auto& group = groups[i];
        const auto check = [&](size_t band,const char* code) {
            const auto actual = prices(group.resources[band]);
            const auto expected = prices(group.expected[band]);
            for (size_t j = 0; j < actual.size(); ++j) {
                if (actual[j] == expected[j]) continue;
                issues.push_back({code,group.anchor.first,group.anchor.second,-1,-1,expected[j],actual[j]});
                break;
            }
        };
        check(0,"starting_area_resources");
        check(1,"nearby_resources");
        if (!startingTeams_.empty()) DiagLog("RESOURCE-TEAM id=%zu players=%d base=%d wild=%d",i+1,group.members,
            value(group.resources[0]),value(group.resources[1]));
    }

    std::set<XY> pillars;
    for (const auto& object : terrainObjects_) if (IsOrePillar(object)) {
        const XY at{object.coords.X,object.coords.Y};
        if (!pillars.insert(at).second) issues.push_back({"ore_pillar_spacing",at.first,at.second});
    }
    std::set<int> islandPillars;
    for (const auto& at : pillars) {
        const auto floor = offshoreIslandFloors_.find(at);
        if (floor != offshoreIslandFloors_.end()) islandPillars.insert(floor->second);
    }

    std::map<XY,MineralCell> minerals;
    const auto recordMineral = [&](XY at, ResourceKind kind, int amount, bool pillar) {
        if (budget.empty()) return;
        const uint8_t owners = resourceOwners_[at.first+size_.workSide*at.second];
        const bool atBase = IsStartClearArea(at.first,at.second) && !IsStartExpansionArea(at.first,at.second);
        const int unitValue = kind == ResourceKind::Ore ? settings_.OreValuePerUnit : settings_.GemValuePerUnit;
        if (owners) minerals.emplace(at,MineralCell{kind,owners,atBase,pillar,amount*unitValue});
    };
    if (!resourceOwners_.empty()) for (const auto& entry : scene.cells) {
        const auto at = entry.first;
        const auto& cell = entry.second;
        const auto kind = MapGenOre::OverlayKind(cell.overlay);
        if (kind == ResourceKind::None) continue;
        const int expected = SmoothedData(*this,at);
        if (cell.overlayData != expected)
            issues.push_back({"resource_smoothing",at.first,at.second,cell.overlay,-1,expected,cell.overlayData});
        const auto island = offshoreIslandFloors_.find(at);
        const bool islandDeposit = cell.builtIsland && island != offshoreIslandFloors_.end()
            && (kind == ResourceKind::Gems || (kind == ResourceKind::Ore && islandPillars.count(island->second)));
        if (!budget.empty() && !resourceOwners_[at.first+size_.workSide*at.second] && !islandDeposit)
            issues.push_back({"resource_unassigned",at.first,at.second});
        if (kind == ResourceKind::Ore || kind == ResourceKind::Gems) {
            if (cell.ramp || scene.shapes.count(cell.tile))
                issues.push_back({"resource_on_slope_or_structure",at.first,at.second,cell.tile});
            recordMineral(at,kind,cell.overlayData,false);
        }
    }

    if (!resourceApproaches_.empty()) {
        std::optional<StartingTravelRoutes> local;
        auto& travel = prepared ? *prepared : local;
        std::set<XY> ownedOccupancy;
        if (!travel) {
            ownedOccupancy = OccupiedLandCells(scene);
            if (std::any_of(resourceApproaches_.begin(),resourceApproaches_.end(),[](const auto& approach) {
                return OwnerCount(approach.second) > 1;
            })) travel.emplace(SurveyStartingTravelRoutes(scene,ownedOccupancy));
        }
        const auto& occupied = travel ? travel->occupied : ownedOccupancy;
        std::optional<WheelNetwork> connectivity;
        const auto& wheel = travel ? travel->wheel : connectivity.emplace(scene,occupied);
        for (const auto& approach : resourceApproaches_) {
            const int component = wheel.Component(approach.first);
            for (size_t i = 0; i < startingPoints_.size(); ++i) if (approach.second & (1u << i)) {
                const auto start = startingPoints_[i].coords;
                if (component < 0 || wheel.Component({start.X, start.Y}) != component)
                    issues.push_back({"resource_access", approach.first.first, approach.first.second});
            }
        }
        if (!PreservesSharedResourceRoutes(scene,occupied,travel ? &*travel : nullptr))
            issues.push_back({"resource_shared_distance"});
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
        if (!resourceOwners_.empty() && cell) recordMineral(at,ResourceKind::Ore,0,true);
    }

    // Audit the connected fields after terrain decoration, using their
    // real owners and ignoring the ore price hidden under each pillar.
    const auto fields = SurveyMineralFields(minerals);
    std::vector<int> mainOre(budget.size());
    for (const auto& field : fields) if (field.atBase && field.kind == ResourceKind::Ore)
        for (size_t i = 0; i < budget.size(); ++i) if (field.owners & (1u<<i))
            mainOre[i] = (std::max)(mainOre[i],field.value);
    struct Coverage { int outsideFields = 0, oreFields = 0, supported = 0; int64_t value = 0, supportedValue = 0; };
    std::vector<Coverage> coverage(budget.size());
    for (const auto& field : fields) {
        DiagLog("RESOURCE-%s-FIELD at=%d,%d owners=%u base=%d cells=%d value=%d pillars=%d",
            field.kind == ResourceKind::Ore ? "ORE" : "GEM",field.at.first,field.at.second,
            static_cast<unsigned>(field.owners),field.atBase,field.cells,field.value,field.pillars);
        if (field.atBase) continue;
        for (size_t i = 0; i < budget.size(); ++i) if (field.owners & (1u<<i)) {
            auto& covered = coverage[i];
            ++covered.outsideFields;
            if (field.kind != ResourceKind::Ore) continue;
            const int fieldFloor = MinimumWildOreFieldValue(mainOre[i]);
            if (field.value < fieldFloor)
                issues.push_back({"wild_ore_field_value",field.at.first,field.at.second,-1,-1,fieldFloor,field.value});
            ++covered.oreFields;
            covered.value += field.value;
            if (field.pillars) {
                ++covered.supported;
                covered.supportedValue += field.value;
            }
        }
    }
    for (size_t i = 0; i < budget.size(); ++i) {
        const auto& report = coverage[i];
        const auto& at = startingPoints_[i].coords;
        if (report.outsideFields > MaximumWildFields || (!report.outsideFields && value(budget[i][0]) > 0))
            issues.push_back({"wild_resource_field_count",at.X,at.Y,-1,-1,
                report.outsideFields ? MaximumWildFields : 1,report.outsideFields});
        if (report.supported*5 < report.oreFields*4 || report.supportedValue*5 < report.value*4) {
            const int percent = report.value ? static_cast<int>(report.supportedValue*100/report.value) : 0;
            issues.push_back({"wild_ore_pillars",at.X,at.Y,-1,-1,80,(std::min)(percent,report.supported*100/report.oreFields)});
        }
    }
}
