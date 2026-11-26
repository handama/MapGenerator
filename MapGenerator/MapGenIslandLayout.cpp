#include "pch.h"
#include "MapGen.h"
#include "MapGenContourPath.h"
#include "MapGenTiming.h"
#include "MapGenWoodBridges.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>

namespace
{
    using namespace MapGenConnections;
    constexpr XY Neighbors[] = {{0,-1}, {1,0}, {0,1}, {-1,0}};
    constexpr int FullConnectivity = 80;
    constexpr unsigned StartingCliffChance = 40;

    uint32_t StartingCliffRoll(size_t group, size_t starts, uint32_t seed)
    {
        return RandomMapGenerator::CoordHash(static_cast<int>(group),static_cast<int>(starts),seed);
    }

    bool ChoseStartingCliffs(uint32_t roll)
    {
        return roll%100 < StartingCliffChance;
    }

    // Score near-boundary cells before the shoreline is traced. Four
    // independent broad profiles create capes and inlets along the map or
    // a land allocation's edge, without imprinting its straight boundary.
    struct IslandRim
    {
        int width, height;
        std::array<std::vector<float>,4> sides;

        float Pressure(int u, int v, int extraRoom = 0) const
        {
            const std::array<int,4> room{u,width-u,v,height-v};
            float penalty = 0;
            for (size_t d = 0; d < room.size(); ++d) {
                const float inset = sides[d][d < 2 ? v : u]+extraRoom-room[d];
                if (inset > 0) penalty += .035f*inset*inset;
            }
            return penalty;
        }
    };

    template<class Noise>
    IslandRim MakeIslandRim(int width, int height, uint32_t seed, const Noise& noise)
    {
        IslandRim rim{width,height,{}};
        const int span = (std::min)(width,height);
        const float depth = static_cast<float>((std::min)(28,(std::max)(9,span/5)));
        for (size_t d = 0; d < rim.sides.size(); ++d) {
            const int length = d < 2 ? height : width;
            const int wave = (std::min)(42,(std::max)(17,length/5));
            const auto salt = RandomMapGenerator::CoordHash(static_cast<int>(d),length,seed);
            auto& profile = rim.sides[d];
            profile.resize(length+1);
            for (int at = 0; at <= length; ++at) {
                const int broad = noise(at,0,wave,salt);
                const int middle = noise(at,0,wave*2/3,salt ^ 0x4F621u);
                profile[at] = 4+depth*(.74f+(broad+.45f*middle)/250);
            }
        }
        return rim;
    }

    // Scan the raw land envelope in map projection. Several short tile
    // turns can still make one long coast pressed against the map edge.
    std::array<int,4> IslandEdgeRuns(const std::vector<XY>& land, int width, int height, int band)
    {
        std::array<std::vector<uint8_t>,4> nearbyRows;
        for (size_t d = 0; d < nearbyRows.size(); ++d) nearbyRows[d].resize(2*(d < 2 ? height : width)+1);
        for (const auto at : land) {
            const int u = at.first-at.second+width, v = at.first+at.second-width;
            if (u <= band) nearbyRows[0][v] = 1;
            if (2*width-u <= band) nearbyRows[1][v] = 1;
            if (v <= band) nearbyRows[2][u] = 1;
            if (2*height-v <= band) nearbyRows[3][u] = 1;
        }
        std::array<int,4> longest{};
        for (size_t d = 0; d < nearbyRows.size(); ++d) {
            int run = 0;
            for (const auto present : nearbyRows[d]) {
                run = present ? run+1 : 0;
                longest[d] = (std::max)(longest[d],run);
            }
        }
        return longest;
    }

    XY OnCrossing(bool alongX, int station, int lane)
    {
        return alongX ? XY{station, lane} : XY{lane, station};
    }

    struct SpanEnds
    {
        XY first, last;
    };

    template<class Bridge>
    SpanEnds Landings(const Bridge& bridge)
    {
        // Sample beyond the end overlay, where the approach is on solid land.
        return {{bridge.x + bridge.dy - bridge.dx, bridge.y + bridge.dx - bridge.dy},
                {bridge.x + bridge.dy + bridge.dx*(bridge.length+1),
                 bridge.y + bridge.dx + bridge.dy*(bridge.length+1)}};
    }

    template<class Bridge>
    std::array<int,4> LowBridgeFootprint(const Bridge& bridge)
    {
        return {bridge.x-bridge.dx,bridge.y-bridge.dy,
            bridge.x+bridge.dx*(bridge.length+1)+bridge.dy*2,
            bridge.y+bridge.dy*(bridge.length+1)+bridge.dx*2};
    }

    template<class Bridge>
    bool BridgeFootprintsOverlap(const Bridge& first, const Bridge& last)
    {
        const auto a = LowBridgeFootprint(first), b = LowBridgeFootprint(last);
        return a[0] <= b[2] && b[0] <= a[2] && a[1] <= b[3] && b[1] <= a[3];
    }

    class Components
    {
    public:
        int Root(int cell)
        {
            auto added = links_.emplace(cell, cell);
            int at = added.first->second;
            while (links_.at(at) != at) at = links_.at(at);
            added.first->second = at;
            return at;
        }

        bool Join(int a, int b)
        {
            a = Root(a);
            b = Root(b);
            if (a == b) return false;
            links_.at(a) = b;
            return true;
        }
    private:
        std::map<int,int> links_;
    };

    bool SameIslandSurface(const Cell& a, const Cell& b)
    {
        return std::tie(a.tile,a.sub,a.level,a.ramp,a.sand) == std::tie(b.tile,b.sub,b.level,b.ramp,b.sand);
    }

    unsigned FirstOfTwoTeams(const std::vector<uint8_t>& teams)
    {
        if (teams.empty() || *std::max_element(teams.begin(),teams.end()) != 2) return 0;
        unsigned mask = 0;
        for (size_t i = 0; i < teams.size(); ++i) if (teams[i] == 1) mask |= 1u<<i;
        return mask;
    }

    // Find opposite start positions before the numeric IDs are assigned.
    // With teams, each pair still has one member in each connected team.
    std::vector<size_t> OrderIslandStarts(const std::vector<XY>& starts, unsigned team)
    {
        const size_t count = starts.size(), half = count/2;
        std::vector<size_t> order(count);
        std::iota(order.begin(),order.end(),size_t{0});
        if (team) std::stable_partition(order.begin(),order.end(),[&](size_t i) { return (team>>i)&1u; });
        if (count%2 || count < 2) return order;

        XY sum{};
        for (const auto at : starts) {
            sum.first += at.first;
            sum.second += at.second;
        }
        const auto distance = [&](size_t a, size_t b) {
            const auto p = starts[order[a]], q = starts[order[b]];
            const auto x = static_cast<int64_t>(count)*(p.first+q.first)-2*sum.first;
            const auto y = static_cast<int64_t>(count)*(p.second+q.second)-2*sum.second;
            return x*x+y*y;
        };
        const unsigned all = (1u<<count)-1;
        std::vector<size_t> best(order.size()), pairs(order.size());
        int64_t bestCost = (std::numeric_limits<int64_t>::max)();
        const auto match = [&](const auto& self, unsigned used, size_t pair, int64_t cost) -> void {
            if (cost >= bestCost) return;
            if (used == all) {
                bestCost = cost;
                best = pairs;
                return;
            }
            size_t first = 0;
            while (used & (1u<<first)) ++first;
            const unsigned next = used | (1u<<first);
            for (size_t other = team ? half : first+1; other < count; ++other) {
                if (next & (1u<<other)) continue;
                pairs[pair] = order[first];
                pairs[pair+half] = order[other];
                self(self,next | (1u<<other),pair+1,cost+distance(first,other));
            }
        };
        match(match,0,0,0);
        return best;
    }
}

int RandomMapGenerator::MainIslandMinimum() const
{
    // Islands above this scale can own a branch of the main route.
    return (std::max)(400, cellCount_/28);
}

uint32_t RandomMapGenerator::PrimaryIslandReliefSeed() const
{
    return CoordHash(size_.mapWidth,size_.mapHeight,config_.mapRngSeed ^ 0x149A620u);
}

bool RandomMapGenerator::GrowArchipelagoMasses(const MapRectTag& visible, const std::vector<MapRectTag>& seedAreas)
{
    if (seedAreas.empty() || seedAreas.size() > MapGenControls::MaximumPlayers) return false;

    constexpr double Pi = 3.14159265358979323846;
    const int side = size_.workSide;
    // Both shores need the same room for their native images at every
    // connectivity level. The bridge planner can choose local approaches.
    constexpr int SeaWidth = 8;
    const auto index = [side](XY at) { return at.first + side*at.second; };
    const auto projected = [&](XY at) -> XY {
        return {at.first-at.second+size_.mapWidth-1-2*visible.X,
            at.first+at.second-size_.mapWidth-1-2*visible.Y};
    };
    const auto margin = [&](XY at) {
        const auto uv = projected(at);
        return (std::min)({uv.first,uv.second,2*visible.Width-uv.first,2*visible.Height-uv.second});
    };
    const auto layoutSeed = CoordHash(visible.Width,visible.Height,config_.mapRngSeed ^ 0xAA457u);
    std::vector<XY> centers;
    for (const auto& rect : seedAreas) {
        const int u = rect.X+rect.Width/2, v = rect.Y+rect.Height/2;
        centers.emplace_back(u+v+1,size_.mapWidth+v-u);
    }

    // Reserve enough land to fit a base once the shore images take up its
    // edge. Check the complete cores against the sea lane before growing
    // any islands, so an early cape cannot take a later player's land.
    const auto coreFits = [&](size_t id, XY at, int radius, const std::vector<int>* radii = nullptr) {
        if (margin(at) <= static_cast<int>(std::ceil(std::sqrt(2.0)*radius))+1) return false;
        for (size_t peer = 0; peer < centers.size(); ++peer) {
            if (peer == id) continue;
            const int dx = std::abs(at.first-centers[peer].first);
            const int dy = std::abs(at.second-centers[peer].second);
            // Dilate the two circular cores by the cardinal water distance.
            // Test the sides of that dilation, including diagonal passages.
            for (int gapX = 0; gapX <= SeaWidth; ++gapX) {
                const int x = (std::max)(0,dx-gapX), y = (std::max)(0,dy-(SeaWidth-gapX));
                const int both = radius+(radii ? (*radii)[peer] : radius);
                if (x*x+y*y <= both*both) return false;
            }
        }
        return true;
    };
    const int baseRadius = config_.playerCount
        ? static_cast<int>(std::ceil(std::sqrt(config_.startingArea/Pi))) : 6;
    int coreRadius = baseRadius+4;
    for (; coreRadius >= baseRadius+2; --coreRadius) {
        size_t id = 0;
        while (id < centers.size() && coreFits(id,centers[id],coreRadius)) ++id;
        if (id == centers.size()) break;
    }
    if (coreRadius < baseRadius+2) return false;

    const auto targets = MatchStartingTargets(centers);
    const size_t first = layoutSeed % centers.size();
    for (size_t n = 0; n < centers.size(); ++n) {
        const size_t id = (first+n) % centers.size();
        const auto origin = centers[id];
        const int shiftU = (std::min)(17,seedAreas[id].Width/(targets.empty() ? 3 : 2));
        const int shiftV = (std::min)(19,seedAreas[id].Height/(targets.empty() ? 3 : 2));
        const auto loss = [&](XY at) {
            if (targets.empty()) return 0;
            const int dx = at.first-targets[id].first, dy = at.second-targets[id].second;
            return dx*dx+dy*dy;
        };
        int best = loss(origin);
        if (!targets.empty()) {
            // Try the target itself, then slide back along the line to the
            // original core. A local random sample alone rarely gets out
            // of the seed rectangles when the map has room to spread.
            const auto target = targets[id];
            for (int weight = 8; weight > 0; --weight) {
                const XY candidate{origin.first+(target.first-origin.first)*weight/8,
                    origin.second+(target.second-origin.second)*weight/8};
                if (!coreFits(id,candidate,coreRadius)) continue;
                centers[id] = candidate;
                best = loss(candidate);
                break;
            }
        }
        for (int attempt = 0; attempt < 24; ++attempt) {
            const auto hash = CoordHash(static_cast<int>(id),attempt,layoutSeed);
            const int u = static_cast<int>(hash % (2*shiftU+1))-shiftU;
            const int v = static_cast<int>((hash>>16) % (2*shiftV+1))-shiftV;
            const XY candidate{origin.first+u+v,origin.second-u+v};
            if ((!targets.empty() && loss(candidate) >= best) || !coreFits(id,candidate,coreRadius)) continue;
            centers[id] = candidate;
            if (targets.empty()) break;
            best = loss(candidate);
        }
    }

    const bool playerIslands = centers.size() == static_cast<size_t>(config_.playerCount);
    const auto order = playerIslands ? OrderIslandStarts(centers,FirstOfTwoTeams(SpatialStartingTeams(centers)))
        : std::vector<size_t>{};
    const bool paired = !order.empty() && order.size()%2 == 0;
    std::vector<int> coreRadii(centers.size(),coreRadius);
    if (globalOptions_.cliffDensity && playerIslands) {
        // Leave room for the raised starting floor plus two low ramp aprons
        // before other islands spend their land budgets toward this core.
        // Team membership is settled after tracing shores. There every core
        // may need the room because the final draw uses those team slots.
        const size_t groups = paired ? order.size()/2 : order.size();
        const auto reliefSeed = PrimaryIslandReliefSeed();
        const bool teams = NeedsTeamConnections() && config_.connectivity < FullConnectivity;
        for (size_t group = 0; group < groups; ++group) {
            if (!teams && !ChoseStartingCliffs(StartingCliffRoll(group,order.size(),reliefSeed))) continue;
            const size_t firstIsland = order[group], other = paired ? order[group+groups] : firstIsland;
            const auto firstCenter = centers[firstIsland], otherCenter = centers[other];
            constexpr XY offsets[] = {{0,0},{-3,0},{0,-3},{3,0},{0,3},
                {-3,-3},{3,-3},{3,3},{-3,3},{-6,0},{0,-6},{6,0},{0,6}};
            // Try every usable core at the original coordinates first.
            // Only move an island if the pair would otherwise lack room.
            const int prior = coreRadii[firstIsland], priorOther = coreRadii[other];
            const auto grant = [&](XY a,XY b) {
                centers[firstIsland] = {firstCenter.first+a.first,firstCenter.second+a.second};
                if (paired) centers[other] = {otherCenter.first+b.first,otherCenter.second+b.second};
                for (int radius = baseRadius+7; radius >= baseRadius+5; --radius) {
                    coreRadii[firstIsland] = coreRadii[other] = radius;
                    if (coreFits(firstIsland,centers[firstIsland],radius,&coreRadii)
                        && coreFits(other,centers[other],radius,&coreRadii)
                        && OrderIslandStarts(centers,FirstOfTwoTeams(SpatialStartingTeams(centers))) == order) return true;
                }
                return false;
            };
            if (grant({0,0},{0,0})) continue;
            bool granted = false;
            for (const auto a : offsets) {
                for (const auto b : offsets) {
                    if ((granted = grant(a,b)) || !paired) break;
                }
                if (granted) break;
            }
            if (granted) continue;
            centers[firstIsland] = firstCenter;
            centers[other] = otherCenter;
            coreRadii[firstIsland] = prior;
            coreRadii[other] = priorOther;
        }
    }

    using Site = std::pair<float,XY>;
    struct Mass {
        XY profileCenter;
        int radius, budget, area;
        uint16_t bit;
        std::vector<float> profile;
        std::vector<uint8_t> offered;
        std::priority_queue<Site,std::vector<Site>,std::greater<Site>> edge;
    };
    std::vector<Mass> masses;
    masses.reserve(centers.size());
    std::vector<int> landBudgets;
    for (size_t id = 0; id < centers.size(); ++id) {
        const auto& room = seedAreas[id];
        const double landShare = .53 + .08*(100-waterAmount_)/100.0 + .13*rng_.Unit();
        const int desired = static_cast<int>(2.0*room.Width*room.Height*landShare);
        const int core = coreRadii[id];
        const int coreAndCoast = static_cast<int>(Pi*core*core)+8*core+24;
        landBudgets.push_back((std::max)(desired,coreAndCoast));
    }
    // Spread the land budget within a pair before growing either coast.
    // The seed rectangles can have very unequal areas. Keep some of the
    // initial difference so each island still grows into its own room.
    if (paired) {
        const size_t half = order.size()/2;
        for (size_t i = 0; i < half; ++i) {
            auto& a = landBudgets[order[i]];
            auto& b = landBudgets[order[i+half]];
            if ((std::max)(a,b)*4 <= (std::min)(a,b)*5) continue;
            const int transfer = (a-b)/4;
            a -= transfer;
            b += transfer;
        }
    }
    int family = static_cast<int>(layoutSeed % 8);
    const int familyStep = 2*static_cast<int>((layoutSeed>>8) % 4)+1;
    for (size_t id = 0; id < centers.size(); ++id) {
        const auto at = centers[id];
        const auto salt = CoordHash(at.first,at.second,layoutSeed);
        const int core = coreRadii[id];
        const int budget = landBudgets[id];
        const int radius = (std::max)(core+8,static_cast<int>(std::ceil(1.55*std::sqrt(budget/Pi))));
        const int drift = core/3;
        const XY profileCenter{at.first+static_cast<int>(salt % (2*drift+1))-drift,
            at.second+static_cast<int>((salt>>16) % (2*drift+1))-drift};
        auto profile = MassifShapeScores(radius,radius,1,salt,MassifProfile::IslandShore,family);
        std::vector<uint8_t> offered(profile.size());
        masses.push_back({profileCenter,radius,budget,0,static_cast<uint16_t>(1u<<id),
            std::move(profile),std::move(offered),{}});
        family = (family+familyStep) % 8;
    }

    const auto diamond = [](int radius) {
        std::vector<XY> cells;
        for (int y = -radius; y <= radius; ++y)
            for (int x = std::abs(y)-radius; x <= radius-std::abs(y); ++x)
                cells.emplace_back(x,y);
        return cells;
    };
    const std::array<std::vector<XY>,4> halos{diamond(SeaWidth),diamond(SeaWidth+1),
        diamond(SeaWidth+2),diamond(SeaWidth+3)};
    constexpr int ShoreInset = 2;
    const auto shoreWidth = diamond(ShoreInset);
    auto growthFootprint = shoreWidth;
    // A diamond alone supports a five-cell cardinal headland, but only
    // three diagonal rows of land. Keep a little extra along the diagonals
    // so opposing shore frames still fit across a bent neck.
    for (int x : {-ShoreInset,ShoreInset}) for (int y : {-1,1}) {
        growthFootprint.emplace_back(x,y);
        growthFootprint.emplace_back(y,x);
    }
    std::vector<uint16_t> reserved(GetWorkCellCount()), shoreFootings(reserved.size());
    const auto fits = [&](const Mass& mass, XY at) {
        return std::all_of(growthFootprint.begin(),growthFootprint.end(),[&](XY delta) {
            const XY p{at.first+delta.first,at.second+delta.second};
            return margin(p) > 1 && GetCellAt(p.first,p.second) && !(reserved[index(p)] & ~mass.bit);
        });
    };
    const auto claim = [&](Mass& mass, XY at, int extraSea) {
        auto* cell = GetCellAt(at.first,at.second);
        if (IsPlaceholderTile(cell)) return;
        cell->IsoTileTypeIndex = 0;
        ++mass.area;
        const auto mark = [&](const auto& footprint, auto& mask) {
            for (const auto delta : footprint) {
                const XY p{at.first+delta.first,at.second+delta.second};
                if (p.first >= 0 && p.first < side && p.second >= 0 && p.second < side)
                    mask[index(p)] |= mass.bit;
            }
        };
        mark(halos[extraSea],reserved);
        mark(shoreWidth,shoreFootings);
    };
    // The cores reserve room for starts, independently of the coast profile.
    const auto visitDisc = [](XY center, int radius, const auto& visit) {
        for (int y = -radius; y <= radius; ++y)
            for (int x = -radius; x <= radius; ++x)
                if (x*x+y*y <= radius*radius) visit(XY{center.first+x,center.second+y});
    };
    for (size_t id = 0; id < masses.size(); ++id)
        visitDisc(centers[id],coreRadii[id],[&](XY at) { claim(masses[id],at,0); });

    const auto rim = MakeIslandRim(2*visible.Width,2*visible.Height,layoutSeed,ShapeNoise);
    const auto offer = [&](Mass& mass, XY at) {
        const int edge = margin(at);
        if (edge <= ShoreInset+1) return;
        const int dx = at.first-mass.profileCenter.first, dy = at.second-mass.profileCenter.second;
        const int distance = dx*dx+dy*dy, limit = mass.radius*mass.radius;
        if (distance > limit) return;
        const int r = mass.radius+1, slot = dx+r+(dy+r)*(2*r+1);
        if (mass.offered[slot]) return;
        mass.offered[slot] = 1;
        if (!fits(mass,at)) return;
        const auto uv = projected(at);
        const float rank = mass.profile[slot] + .8f*distance/limit + rim.Pressure(uv.first,uv.second);
        mass.edge.emplace(rank,at);
    };
    const auto expand = [&](Mass& mass, XY at) {
        for (const auto d : Neighbors) offer(mass,{at.first+d.first,at.second+d.second});
    };
    for (size_t id = 0; id < masses.size(); ++id)
        visitDisc(centers[id],coreRadii[id]-ShoreInset,[&](XY at) { expand(masses[id],at); });

    // Grow from overlapping land footprints wide enough for both shores.
    // The front can split into headlands, but each branch keeps this width
    // all the way to its core, even where another island limits its growth.
    bool grew;
    do {
        grew = false;
        for (auto& mass : masses) {
            if (mass.area >= mass.budget) continue;
            while (!mass.edge.empty()) {
                const auto at = mass.edge.top().second;
                mass.edge.pop();
                // A neighbour may have reserved this water since it was queued.
                if (!fits(mass,at)) continue;
                // Vary the clearance along a cape so an opposing island
                // cannot follow a long, constant offset of this coast.
                const int noise = ShapeNoise(at.first,at.second,22,layoutSeed ^ 0xB2A61u);
                const int extraSea = (std::min)(3,(16+(std::max)(0,noise))/32);
                for (const auto delta : growthFootprint)
                    claim(mass,{at.first+delta.first,at.second+delta.second},extraSea);
                expand(mass,at);
                grew = true;
                break;
            }
        }
    } while (grew);

    // A bent spine can spend its budget at the far ends of a bay and
    // leave the starting core exposed. Give that core an off-center
    // shoulder before tracing shores, within the same sea-lane limits.
    if (config_.playerCount) for (size_t n = 0; n < masses.size(); ++n) {
        const size_t id = (first+n)%masses.size();
        auto& mass = masses[id];
        const auto center = centers[id];
        const int core = coreRadii[id], survey = core+5;
        int around = 0, sea = 0;
        visitDisc(center,survey,[&](XY at) {
            const int dx = at.first-center.first, dy = at.second-center.second;
            if (dx*dx+dy*dy <= (core+1)*(core+1)) return;
            // The starting core fits on the map. The wider coast survey
            // can also reach beyond the playable diamond.
            const auto* cell = GetCellAt(at.first,at.second);
            if (!cell) return;
            ++around;
            sea += !IsPlaceholderTile(cell);
        });
        if (sea*2 <= around) continue;

        const auto salt = CoordHash(center.first,center.second,layoutSeed ^ 0xDA6E3u);
        const double angle = (salt%6283)*.001;
        const int radius = core*2/3, reach = core+radius/4;
        int best = 0, added = 0;
        XY shoulder{};
        for (int direction = 0; direction < 12; ++direction) {
            const double heading = angle+direction*Pi/6;
            const XY at{center.first+static_cast<int>(std::lround(std::cos(heading)*reach)),
                        center.second+static_cast<int>(std::lround(std::sin(heading)*reach))};
            int extra = 0;
            bool room = true;
            visitDisc(at,radius,[&](XY cell) {
                if (!room) return;
                const auto* ground = GetCellAt(cell.first,cell.second);
                if (!ground || margin(cell) <= ShoreInset+1 || (reserved[index(cell)] & ~mass.bit)) {
                    room = false;
                    return;
                }
                extra += !IsPlaceholderTile(ground);
            });
            const int rank = extra+static_cast<int>(CoordHash(at.first,at.second,salt)%43);
            if (!room || extra < radius*radius || rank <= best) continue;
            best = rank;
            added = extra;
            shoulder = at;
        }
        if (added) {
            visitDisc(shoulder,radius,[&](XY at) { claim(mass,at,0); });
            DiagLog("ARCHIPELAGO-SHOULDER core=%d,%d at=%d,%d land=%d",
                center.first,center.second,shoulder.first,shoulder.second,added);
        }
    }

    // The shore pieces can turn around a small concave corner. Opposing
    // shore footprints run into each other when a fork encloses a long
    // sliver of water. Find those runs within one island's shore inset
    // before painting any tiles; wider bays and channels stay open.
    std::vector<uint16_t> enclosed(reserved.size());
    std::vector<XY> inletSeeds;
    CellIterator cells;
    cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = cells.Next()) {
        if (!IsWaterFamilyTile(cell)) continue;
        const XY at{cell->MapCoords&0xffff,static_cast<int>(static_cast<uint32_t>(cell->MapCoords)>>16)};
        const int slot = index(at);
        const auto bit = shoreFootings[slot];
        if (!bit || (bit & (bit-1)) || (reserved[slot] & ~bit)) continue;
        const bool covered = std::all_of(shoreWidth.begin(),shoreWidth.end(),[&](XY delta) {
            const XY around{at.first+delta.first,at.second+delta.second};
            return GetCellAt(around.first,around.second) && shoreFootings[index(around)] == bit;
        });
        if (!covered) continue;
        enclosed[slot] = bit;
        inletSeeds.push_back(at);
    }
    size_t closedCells = 0;
    std::vector<XY> inlet;
    for (const auto seed : inletSeeds) {
        const auto bit = std::exchange(enclosed[index(seed)],0);
        if (!bit) continue;
        XY low = seed, high = seed;
        inlet.assign(1,seed);
        for (size_t next = 0; next < inlet.size(); ++next) {
            const auto at = inlet[next];
            low = {(std::min)(low.first,at.first),(std::min)(low.second,at.second)};
            high = {(std::max)(high.first,at.first),(std::max)(high.second,at.second)};
            for (const auto d : Neighbors) {
                const XY peer{at.first+d.first,at.second+d.second};
                if (!GetCellAt(peer.first,peer.second) || enclosed[index(peer)] != bit) continue;
                enclosed[index(peer)] = 0;
                inlet.push_back(peer);
            }
        }
        if ((std::max)(high.first-low.first,high.second-low.second) < 2*ShoreInset) continue;
        const auto owner = std::find_if(masses.begin(),masses.end(),[&](const Mass& mass) { return mass.bit == bit; });
        for (const auto at : inlet) claim(*owner,at,0);
        closedCells += inlet.size();
    }
    if (closedCells) DiagLog("ARCHIPELAGO closed narrow inlets=%zu",closedCells);

    for (size_t id = 0; id < centers.size(); ++id) {
        const auto at = centers[id];
        primaryIslandSeeds_.push_back(at);
        DiagLog("ARCHIPELAGO-MASS center=%d,%d core=%d budget=%d grown=%d",
            at.first,at.second,coreRadii[id],masses[id].budget,masses[id].area);
    }
    return true;
}

int RandomMapGenerator::GrowIslandMass(const MapRectTag& bounds, int center, int landBudget, int shapeFamily)
{
    if (bounds.Width < 5 || bounds.Height < 5 || landBudget <= 0) return 0;
    const int rx = bounds.Width, ry = bounds.Height, stride = 2*rx+3;
    const int cx = center & 0xffff, cy = static_cast<uint32_t>(center) >> 16;
    const auto seed = CoordHash(cx,cy,config_.mapRngSeed ^ 0x72E111u);
    const int offsetX = rx*(static_cast<int>((seed>>12)%17)-8)/32;
    const int offsetY = ry*(static_cast<int>((seed>>20)%17)-8)/32;
    const int family = shapeFamily < 0 ? static_cast<int>((seed>>8)%8) : shapeFamily;
    const auto allocationRim = MakeIslandRim(2*rx,2*ry,seed,ShapeNoise);
    const auto visibleRim = MakeIslandRim(2*size_.mapWidth,2*size_.mapHeight,seed ^ 0x1A13u,ShapeNoise);
    std::vector<XY> targets;
    if (config_.landType != RmLandType::Archipelago) {
        for (const auto at : startingLayoutTargets_) {
            const int u = at.first-at.second+size_.mapWidth-1-2*bounds.X-rx;
            const int v = at.first+at.second-size_.mapWidth-1-2*bounds.Y-ry;
            if (std::abs(u) < rx && std::abs(v) < ry) targets.push_back(at);
        }
    }
    const int side = size_.workSide;
    const auto index = [side](XY at) { return at.first + side*at.second; };
    const auto gridSize = GetWorkCellCount();
    // Shore images occupy up to three rows. Give neighbouring islands
    // room for both shore walks while land budgets can still move inward.
    const int seaWidth = config_.connectivity < FullConnectivity ? 8 : 5;
    std::vector<uint8_t> fromPrevious(gridSize);
    std::vector<XY> coast;
    CellIterator previous;
    previous.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = previous.Next()) {
        if (!IsPlaceholderTile(cell)) continue;
        const XY at{cell->MapCoords&0xffff,static_cast<uint32_t>(cell->MapCoords)>>16};
        fromPrevious[index(at)] = 1;
        coast.push_back(at);
    }
    for (size_t i = 0; i < coast.size(); ++i) {
        const auto at = coast[i];
        const auto step = fromPrevious[index(at)];
        if (step > seaWidth+8) continue;
        for (const auto d : Neighbors) {
            const XY next{at.first+d.first,at.second+d.second};
            if (!GetCellAt(next.first,next.second)) continue;
            auto& distance = fromPrevious[index(next)];
            if (distance) continue;
            distance = step+1;
            coast.push_back(next);
        }
    }
    struct GrowthCell { XY at; int u, v; float edge, peer, allocation, startRoom; };
    std::vector<GrowthCell> eligible;
    const int mapRim = (std::min)(9,(std::min)(size_.mapWidth,size_.mapHeight)/9);
    CellIterator it;
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = it.Next()) {
        if (!IsWaterFamilyTile(cell)) continue;
        const int x = cell->MapCoords & 0xffff, y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        const int sea = fromPrevious[index({x,y})];
        if (sea && sea <= seaWidth+1) continue;
        const int across = x-y+size_.mapWidth, down = x+y-size_.mapWidth;
        if ((std::min)({across,down,2*size_.mapWidth-across,2*size_.mapHeight-down}) < mapRim) continue;
        const int u = x-y+size_.mapWidth-1-2*bounds.X-rx;
        const int v = x+y-size_.mapWidth-1-2*bounds.Y-ry;
        if (std::abs(u) >= rx || std::abs(v) >= ry) continue;
        const double fx = static_cast<double>(u)/rx, fy = static_cast<double>(v)/ry;
        const double marginX = fx*fx*fx, marginY = fy*fy*fy;
        // Resist crowding the assignment rectangle, even when a large
        // land budget extends beyond the ordinary massif's unit contour.
        const float edge = static_cast<float>((marginX*marginX+marginY*marginY)*1.65);
        const float nearPeer = sea ? (seaWidth+9-sea)/8.0f : 0;
        // Give the connected landmass broad shoulders toward feasible
        // starts. The same land budget and coast clearance still apply.
        float startRoom = 0;
        for (const auto target : targets) {
            const int tx = x-target.first, ty = y-target.second;
            const float proximity = 1-(tx*tx+ty*ty)/(2.5f*config_.startingArea);
            if (proximity > 0) startRoom = (std::max)(startRoom,1.8f*proximity*proximity);
        }
        eligible.push_back({{x,y},u,v,edge,nearPeer*nearPeer,.45f*allocationRim.Pressure(u+rx,v+ry),startRoom});
    }
    if (eligible.empty()) return 0;

    // Spend the land budget by growing out from the best part of the same
    // spine. Taking an arbitrary score threshold could detach a headland.
    const auto grow = [&](double spineScale, int extraRoom) {
        const auto shape = MassifShapeScores(rx,ry,1,seed,MassifProfile::IslandShore,family,spineScale);
        const int shiftX = static_cast<int>(std::lround(offsetX*spineScale));
        const int shiftY = static_cast<int>(std::lround(offsetY*spineScale));
        const float blocked = (std::numeric_limits<float>::max)();
        std::vector<float> score(gridSize,blocked);
        XY first{};
        float best = blocked;
        for (const auto& site : eligible) {
            const int dx = (std::max)(-rx,(std::min)(rx,site.u-shiftX));
            const int dy = (std::max)(-ry,(std::min)(ry,site.v-shiftY));
            const int across = site.at.first-site.at.second+size_.mapWidth;
            const int down = site.at.first+site.at.second-size_.mapWidth;
            const float rank = shape[dx+rx+1+(dy+ry+1)*stride]+site.edge+site.peer+site.allocation
                + visibleRim.Pressure(across,down,extraRoom)-site.startRoom;
            score[index(site.at)] = rank;
            if (rank < best) { first = site.at; best = rank; }
        }

        using Site = std::pair<float,XY>;
        std::priority_queue<Site,std::vector<Site>,std::greater<Site>> open;
        open.emplace(best,first);
        score[index(first)] = blocked;
        std::vector<XY> land;
        while (!open.empty() && static_cast<int>(land.size()) < landBudget) {
            const auto at = open.top().second;
            open.pop();
            land.push_back(at);
            for (const auto d : Neighbors) {
                const XY next{at.first+d.first,at.second+d.second};
                if (next.first < 0 || next.first >= side || next.second < 0 || next.second >= side) continue;
                auto& rank = score[index(next)];
                if (rank == blocked) continue;
                open.emplace(rank,next);
                rank = blocked;
            }
        }
        return land;
    };

    auto land = grow(1.0,0);
    if (config_.landType == RmLandType::Continent) {
        const int band = (std::max)(12,(std::min)(24,(std::min)(size_.mapWidth,size_.mapHeight)/5));
        const auto crowding = [&](const std::array<int,4>& runs) {
            return (std::max)((std::max)(runs[0],runs[1])*50/size_.mapHeight,
                (std::max)(runs[2],runs[3])*50/size_.mapWidth);
        };
        auto runs = IslandEdgeRuns(land,size_.mapWidth,size_.mapHeight,band);
        const auto originalRuns = runs;
        double fittedScale = 1.0;
        // A large bay can force a fixed land budget onto the outer rim.
        // Shorten the same spine and keep room for the outer shoreline
        // before painting land, then grow the same area into the bend.
        for (const double scale : {.76,.68,.60}) {
            if (crowding(runs) <= 25) break;
            const int extraRoom = static_cast<int>(band*(1-scale));
            auto fitted = grow(scale,extraRoom);
            if (fitted.size() < land.size()) continue;
            const auto trial = IslandEdgeRuns(fitted,size_.mapWidth,size_.mapHeight,band);
            if (crowding(trial) >= crowding(runs)) continue;
            land = std::move(fitted);
            runs = trial;
            fittedScale = scale;
        }
        DiagLog("ISLAND-RIM band=%d original=%d,%d,%d,%d fitted=%d,%d,%d,%d spine=%.2f",
            band,originalRuns[0],originalRuns[1],originalRuns[2],originalRuns[3],runs[0],runs[1],runs[2],runs[3],fittedScale);
    }

    const auto first = land.front();
    // Take a few broad bites out of an otherwise level side before the
    // shore tracer turns it into dozens of identical native images.
    std::vector<uint8_t> mass(gridSize);
    for (const auto at : land) mass[index(at)] = 1;
    for (bool alongMapWidth : {false,true}) for (int sign : {-1,1}) {
        const auto station = [&](XY at) { return alongMapWidth ? side+at.first-at.second : at.first+at.second; };
        const auto offset = [&](XY at) { return sign*(alongMapWidth ? at.first+at.second : at.first-at.second); };
        constexpr int absent = (std::numeric_limits<int>::min)();
        std::vector<int> edge(2*side,absent), inset(edge.size());
        for (const auto at : land) if (mass[index(at)]) {
            auto& value = edge[station(at)];
            value = (std::max)(value,offset(at));
        }
        constexpr int straightReach = 18;
        for (int start = 0; start < static_cast<int>(edge.size());) {
            if (edge[start] == absent) { ++start; continue; }
            int low = edge[start], high = low, end = start+1;
            while (end < static_cast<int>(edge.size()) && edge[end] != absent
                && (std::max)(high,edge[end])-(std::min)(low,edge[end]) <= 2) {
                low = (std::min)(low,edge[end]);
                high = (std::max)(high,edge[end]);
                ++end;
            }
            const int length = end-start;
            const int bays = length/straightReach;
            for (int n = 1; n <= bays; ++n) {
                const auto roll = CoordHash(start+3*n,high,seed);
                const int center = start+length*n/(bays+1)+static_cast<int>(roll%5)-2;
                const int reach = 9+static_cast<int>((roll>>5)%5);
                const int depth = 6+static_cast<int>((roll>>10)%4);
                for (int i = (std::max)(start,center-reach); i < end && i < center+reach; ++i)
                    inset[i] = (std::max)(inset[i],depth*(reach-std::abs(i-center))/reach);
            }
            start = end;
        }
        for (const auto at : land) {
            const int cross = station(at);
            if (inset[cross] && offset(at) > edge[cross]-inset[cross]) mass[index(at)] = 0;
        }
    }
    const auto keep = std::count(mass.begin(),mass.end(),1);
    const int grown = static_cast<int>(land.size());
    if (keep < grown && keep*8 >= grown*7 && mass[index(first)]) {
        std::vector<XY> connected{first};
        mass[index(first)] = 2;
        for (size_t i = 0; i < connected.size(); ++i) for (const auto d : Neighbors) {
            const XY next{connected[i].first+d.first,connected[i].second+d.second};
            if (next.first < 0 || next.second < 0 || next.first >= side || next.second >= side
                || mass[index(next)] != 1) continue;
            mass[index(next)] = 2;
            connected.push_back(next);
        }
        if (connected.size() == static_cast<size_t>(keep)) land = std::move(connected);
    }
    // Land only. The final shore trace owns the water generation marks
    // after the rivers and any necessary bridge approaches have been planned.
    for (const auto at : land) GetCellAt(at.first,at.second)->IsoTileTypeIndex = 0;
    DiagLog("ISLAND-GROW center=%d,%d family=%d budget=%d eligible=%zu grown=%zu",
        cx,cy,family,landBudget,eligible.size(),land.size());
    return first.first | (first.second<<16);
}

void RandomMapGenerator::RecordSourceIslands()
{
    const int side = size_.workSide;
    const auto index = [side](XY at) { return at.first + side*at.second; };
    sourceIslandLabels_.assign(static_cast<size_t>(side)*side, 0);
    sourceIslandSizes_.assign(1, 0);
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const XY at{cell->MapCoords & 0xFFFF, static_cast<int>(static_cast<uint32_t>(cell->MapCoords) >> 16)};
        if (!IsPlaceholderTile(cell) || sourceIslandLabels_[index(at)]) continue;
        const int id = static_cast<int>(sourceIslandSizes_.size());
        std::vector<XY> land{at};
        sourceIslandLabels_[index(at)] = id;
        for (size_t i = 0; i < land.size(); ++i) for (const auto delta : Neighbors) {
            const XY next{land[i].first + delta.first, land[i].second + delta.second};
            const auto* neighbor = GetCellAt(next.first,next.second);
            if (!neighbor || !IsPlaceholderTile(neighbor) || sourceIslandLabels_[index(next)]) continue;
            sourceIslandLabels_[index(next)] = id;
            land.push_back(next);
        }
        sourceIslandSizes_.push_back(static_cast<int>(land.size()));
    }
    std::set<int> assigned;
    for (const auto seed : primaryIslandSeeds_) {
        const int island = SourceIslandAt(seed,0);
        if (island && assigned.insert(island).second) primaryIslandIds_.push_back(island);
    }
    DiagLog("ISLAND-LAYOUT sources=%zu main=%zu",sourceIslandSizes_.size()-1,primaryIslandIds_.size());
}

void RandomMapGenerator::ReserveIslandSeaLanes()
{
    if (sourceIslandSizes_.size() <= 2 || config_.connectivity >= FullConnectivity) return;
    const int side = size_.workSide;
    const auto index = [side](XY at) { return at.first+side*at.second; };
    struct Nearest { int id = 0, distance = 0; };
    std::vector<Nearest> nearest(GetWorkCellCount());
    std::vector<XY> frontier;
    CellIterator cells;
    cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = cells.Next()) {
        const XY at{cell->MapCoords&0xffff,static_cast<uint32_t>(cell->MapCoords)>>16};
        const int id = SourceIslandAt(at,0);
        if (!id || IsRiverFallWater(cell)) continue;
        nearest[index(at)].id = id;
        frontier.push_back(at);
    }
    // Distances across the traced coast locate the middle of each close
    // passage. Keep only the open sea there free for later shore fitting.
    // The separate bridge pass can still connect permitted islands.
    for (size_t i = 0; i < frontier.size(); ++i) {
        const auto at = frontier[i];
        const auto from = nearest[index(at)];
        if (from.distance >= 6) continue;
        for (const auto d : Neighbors) {
            const XY next{at.first+d.first,at.second+d.second};
            if (!GetCellAt(next.first,next.second)) continue;
            auto& entry = nearest[index(next)];
            if (entry.id) continue;
            entry = {from.id,from.distance+1};
            frontier.push_back(next);
        }
    }
    int reserved = 0;
    islandSeaLanes_.assign(nearest.size(),0);
    for (const auto at : frontier) {
        const auto* cell = GetCellAt(at.first,at.second);
        if (cell->IsoTileTypeIndex != WaterFillTile()) continue;
        const auto from = nearest[index(at)];
        if (std::any_of(std::begin(Neighbors),std::end(Neighbors),[&](XY d) {
            const XY next{at.first+d.first,at.second+d.second};
            if (!GetCellAt(next.first,next.second)) return false;
            const auto peer = nearest[index(next)];
            return peer.id && peer.id != from.id && from.distance+peer.distance <= 11;
        })) {
            islandSeaLanes_[index(at)] = 1;
            ++reserved;
        }
    }
    DiagLog("ISLAND-SEA-LANES reserved=%d",reserved);
}

int RandomMapGenerator::SourceIslandAt(XY at, int searchRadius) const
{
    if (sourceIslandLabels_.empty()) return 0;
    const int side = size_.workSide;
    const auto atCell = [&](XY point) {
        if (point.first < 0 || point.first >= side || point.second < 0 || point.second >= side) return 0;
        return sourceIslandLabels_[point.first + side*point.second];
    };
    int id = atCell(at);
    if (id) return id;
    // Native shore frames may extend a few cells past the raw land mask.
    // An equidistant frame cannot identify either island's approach.
    for (int distance = 1; distance <= searchRadius; ++distance) {
        for (int x = -distance; x <= distance; ++x) {
            const int y = distance - std::abs(x);
            for (const int direction : {-1, 1}) {
                const int candidate = atCell({at.first+x, at.second+direction*y});
                if (!candidate) continue;
                if (id && candidate != id) return 0;
                id = candidate;
            }
        }
        if (id) return id;
    }
    return 0;
}

bool RandomMapGenerator::AllowsIslandCrossing(XY first, XY last) const
{
    if (sourceIslandLabels_.empty() || config_.connectivity >= FullConnectivity) return true;
    const int a = SourceIslandAt(first), b = SourceIslandAt(last);
    if (a && a == b) return true;
    if (!UsesIslandTeams() || !a || !b || islandTeamMasks_.empty()) return false;
    return (islandTeamMasks_[a] & islandTeamMasks_[b]) != 0;
}

bool RandomMapGenerator::UsesIslandTeams() const
{
    return !sourceIslandLabels_.empty() && config_.connectivity < FullConnectivity && NeedsTeamConnections();
}

bool RandomMapGenerator::NeedsRequiredLandConnections() const
{
    return !config_.editorSelection[0] && (NeedsTeamConnections()
        || (!sourceIslandLabels_.empty() && config_.connectivity >= FullConnectivity));
}

void RandomMapGenerator::SetIslandTeams(const std::vector<XY>& starts, const std::vector<uint8_t>& teams)
{
    if (!UsesIslandTeams() || teams.empty()) return;
    islandTeamMasks_.assign(sourceIslandSizes_.size(),0);
    for (size_t i = 0; i < starts.size(); ++i) {
        const int island = SourceIslandAt(starts[i]);
        if (island) islandTeamMasks_[island] |= static_cast<uint8_t>(1u<<(teams[i]-1));
    }
}

bool RandomMapGenerator::AllowsHighwayMapExit() const
{
    return !UsesIslandWaterLayout(config_.landType) || IslandHighwayRoll() < 50;
}

unsigned RandomMapGenerator::IslandHighwayRoll() const
{
    return CoordHash(size_.mapWidth,size_.mapHeight,config_.mapRngSeed ^ 0x498CC3u)%100;
}

bool RandomMapGenerator::PrefersIslandHighwaySplit() const
{
    // An optional through route uses the same balance proof as mainland
    // roads. The team and local modes still keep their separate networks.
    return UsesIslandWaterLayout(config_.landType) && config_.connectivity >= FullConnectivity
        && config_.highwayDensity > 50 && !config_.editorSelection[0] && IslandHighwayRoll() < 12;
}

bool RandomMapGenerator::RequiresCoreHighway() const
{
    // The island planner connects the required land groups at their shores.
    return config_.highwayDensity > 50 && !config_.editorSelection[0] && !UsesIslandWaterLayout(config_.landType);
}

bool RandomMapGenerator::PlanPrimaryIslandRelief()
{
    if (!UsesIslandWaterLayout(config_.landType) || config_.editorSelection[0]
        || primaryIslandIds_.empty() || !startingAreas_.empty() || !config_.playerCount) return false;
    const auto original = CaptureTerrainConnections();
    auto starts = DraftStartingAreas(original);
    if (starts.anchors.empty()) return false;

    const bool linkTeams = UsesIslandTeams();
    const auto teams = linkTeams && starts.anchors.size() >= 2
        ? ChooseIslandTeams(original,starts.anchors) : SpatialStartingTeams(starts.anchors);
    auto positions = starts.anchors;
    if (teams.empty() && config_.landType == RmLandType::Archipelago && primaryIslandSeeds_.size() == positions.size()) {
        // Reuse the core positions that received their apron allowance.
        // The fitted base can move within its island without changing pairs.
        for (auto& position : positions) {
            const int island = SourceIslandAt(position,0);
            const auto seed = std::find_if(primaryIslandSeeds_.begin(),primaryIslandSeeds_.end(),[&](XY at) {
                return SourceIslandAt(at,0) == island;
            });
            if (seed != primaryIslandSeeds_.end()) position = *seed;
        }
    }
    const auto order = OrderIslandStarts(positions,FirstOfTwoTeams(teams));
    StartingAreaPlan ordered;
    ordered.mask = std::move(starts.mask);
    std::vector<int> slots;
    for (const size_t i : order) {
        const auto at = starts.anchors[i];
        const int island = SourceIslandAt(at,0);
        if (!island) return false;
        slots.push_back(island);
        ordered.anchors.push_back(at);
        if (!teams.empty()) ordered.teams.push_back(teams[i]);
        ordered.areas.push_back(std::move(starts.areas[i]));
        for (const auto cell : ordered.areas.back())
            ordered.mask[cell.first+size_.workSide*cell.second] = static_cast<uint8_t>(slots.size());
    }
    SetIslandTeams(ordered.anchors,ordered.teams);
    if (!globalOptions_.cliffDensity) {
        CommitStartingAreas(std::move(ordered),original);
        return false;
    }

    const double diagonal = std::sqrt(2.0)*std::hypot(size_.mapWidth,size_.mapHeight);
    const auto spacingDeficit = [&](const std::vector<XY>& anchors) {
        using MapGenControls::StartDistribution;
        if (anchors.size() < 2 || startingDistribution_ == StartDistribution::Random) return 0.0;
        if (startingDistribution_ == StartDistribution::Spread) {
            double closest = diagonal;
            for (size_t i = 0; i < anchors.size(); ++i) for (size_t j = i+1; j < anchors.size(); ++j)
                closest = (std::min)(closest,std::hypot(anchors[i].first-anchors[j].first,anchors[i].second-anchors[j].second));
            return (std::max)(0.0,diagonal*MapGenControls::SpreadDistance(static_cast<int>(anchors.size()))-closest);
        }
        if (ordered.teams.empty()) return 0.0;
        const auto count = *std::max_element(ordered.teams.begin(),ordered.teams.end());
        std::vector<XY> centers(count);
        for (size_t i = 0; i < anchors.size(); ++i) {
            auto& center = centers[ordered.teams[i]-1];
            center.first += anchors[i].first;
            center.second += anchors[i].second;
        }
        double closest = diagonal;
        for (size_t i = 0; i < centers.size(); ++i) for (size_t j = i+1; j < centers.size(); ++j) {
            const double gap = std::hypot(centers[i].first-centers[j].first,centers[i].second-centers[j].second);
            closest = (std::min)(closest,gap*count/anchors.size());
        }
        return (std::max)(0.0,diagonal*(count == 2 ? .5 : .4)-closest);
    };
    // The already packed low ground supplies a feasible reference for
    // this seed. Keep some freedom to move a base to its raised floor,
    // and seek another crest if it would undo the chosen spacing.
    const double permittedDeficit = spacingDeficit(ordered.anchors)+diagonal*.05;

    // One draw per opposing pair. A physical island can contain several
    // starts on a continent; keep all its opposing islands in one draw.
    Components paired;
    if (slots.size()%2 == 0)
        for (size_t i = 0; i < slots.size()/2; ++i) paired.Join(slots[i],slots[i+slots.size()/2]);
    std::map<int,int> playerCounts;
    std::map<int,size_t> groupIndices;
    std::vector<std::vector<int>> groups;
    for (const int island : slots) {
        if (++playerCounts[island] != 1) continue;
        auto added = groupIndices.emplace(paired.Root(island),groups.size());
        if (added.second) groups.emplace_back();
        groups[added.first->second].push_back(island);
    }

    const auto seed = PrimaryIslandReliefSeed();
    std::vector<IslandRelief> styles(sourceIslandSizes_.size(),IslandRelief::Flat);
    std::vector<PrimaryIslandDraft> accepted;
    auto scene = original;
    const auto originalProof = Check(original);
    const auto shoreRings = ClosedNativeShoreRings(original,originalProof);
    std::vector<int> dryLand(sourceIslandSizes_.size());
    if (config_.landType == RmLandType::Archipelago && slots.size()%2 == 0) {
        // A river can cut through a source island. Measure the traced
        // land, so its partner is compared with ground that still exists.
        for (const auto& entry : original.cells) {
            const int island = SourceIslandAt(entry.first,0);
            if (island && IsDryIslandCell(original,entry.second)) ++dryLand[island];
        }
    }
    int balance = 0;
    bool rampCoastsPrepared = false;
    std::vector<IslandRampCoast> rampCoasts;
    for (size_t group = 0; group < groups.size(); ++group) {
        const auto& islands = groups[group];
        const auto roll = StartingCliffRoll(group,slots.size(),seed);
        const bool chosen = ChoseStartingCliffs(roll);
        DiagLog("START-ISLAND-DRAW group=%zu islands=%zu roll=%u chosen=%d",group,islands.size(),roll%100,chosen);
        if (!chosen) continue;
        const bool waterFirst = islands.size()%2 && balance ? balance > 0 : ((roll>>9)&1) != 0;
        // A pair can often keep both drawn styles by swapping which land
        // owns the wet rim. Try that before using a compact native fallback
        // with fewer directions or landings.
        const bool pairedContinents = islands.size() == 2 && slots.size() >= 4 && UsesIslandTeams();
        const int passes = pairedContinents ? 2 : 1;
        std::map<int,PrimaryIslandDraft> dryDrafts;
        for (int trialType = 0; trialType < 2*passes; ++trialType) {
            const bool preferDesignedCoast = pairedContinents && trialType < 2;
            const bool flip = trialType%2 != 0;
            const bool firstWet = waterFirst != flip;
            const int nextBalance = balance+(islands.size()%2 ? (firstWet ? -1 : 1) : 0);
            if (std::abs(nextBalance) > 1) continue;

            auto nextStyles = styles;
            std::vector<int> dry, wet;
            for (size_t i = 0; i < islands.size(); ++i) {
                const int id = islands[i];
                const bool water = firstWet != (i%2 != 0);
                nextStyles[id] = water ? IslandRelief::WaterCliffs : IslandRelief::LandCliffs;
                (water ? wet : dry).push_back(id);
            }
            // Fit the terraces first. The last coast can still try another
            // position when a valid ramp or shoreline loses an island link.
            std::vector<int> draftOrder = dry;
            draftOrder.insert(draftOrder.end(),wet.begin(),wet.end());
            auto proposal = scene;
            const auto applyDraft = [&](Snapshot& target, const PrimaryIslandDraft& draft) {
                for (const auto& edit : draft.edits) {
                    auto& cell = target.cells.at(edit.first);
                    if (!SameIslandSurface(cell,original.cells.at(edit.first)) && !SameIslandSurface(cell,edit.second))
                        return false;
                    cell = edit.second;
                }
                return true;
            };

            Snapshot approved;
            StartingAreaPlan fittedStarts;
            unsigned checks = 0, disconnected = 0;
            unsigned overlaps = 0, exposedShore = 0, structure = 0, water = 0, packing = 0, spacing = 0;
            const auto require = [](bool ok, unsigned& rejected) {
                rejected += !ok;
                return ok;
            };
            std::set<XY> editedCoast;
            const auto acceptLast = [&](const PrimaryIslandDraft& draft) {
                ++checks;
                auto trial = proposal;
                auto edits = editedCoast;
                for (const auto& entry : draft.edits) edits.insert(entry.first);
                if (!require(applyDraft(trial,draft),overlaps)
                    || !require(PreservesShoreCoverage(scene,trial,edits),exposedShore)
                    || !require(PreservesHardConstraints(original,trial,originalProof,Check(trial)),structure)
                    || !require(WaterLandformsIntact(trial),water)) return false;
                auto packed = DraftStartingAreas(trial,slots,nextStyles);
                if (!require(!packed.anchors.empty(),packing)
                    || !require(spacingDeficit(packed.anchors) <= permittedDeficit,spacing)) return false;
                packed.teams = ordered.teams;
                if (NeedsRequiredLandConnections() && !SelectRequiredIslandBridges(trial,true,&packed).connected) {
                    ++disconnected;
                    return false;
                }
                fittedStarts = std::move(packed);
                approved = std::move(trial);
                return true;
            };

            std::vector<PrimaryIslandDraft> candidates;
            for (const int id : draftOrder) {
                const bool last = candidates.size()+1 == draftOrder.size();
                const auto style = nextStyles[id];
                if (style == IslandRelief::WaterCliffs && !rampCoastsPrepared) {
                    // These local native aprons depend on the theatre,
                    // not the specific island beneath them.
                    rampCoasts = LakeCliffIslandRampCoasts(original);
                    rampCoastsPrepared = true;
                }
                // The raised coast must retain a comparable footprint
                // after both landforms are built. A river can shrink the
                // traced dry surface without shrinking its source island.
                const int partnerLand = config_.landType == RmLandType::Archipelago && dry.size() == 1 && wet.size() == 1
                    && style == IslandRelief::WaterCliffs ? (std::max)(dryLand[dry.front()],sourceIslandSizes_[dry.front()]) : 0;
                const bool reuseDry = pairedContinents && !last && style == IslandRelief::LandCliffs;
                auto cached = dryDrafts.find(id);
                auto draft = reuseDry && cached != dryDrafts.end() ? cached->second
                    : DraftPrimaryIslandRelief(original,shoreRings,id,playerCounts.at(id),style,seed,partnerLand,preferDesignedCoast,
                        rampCoasts,last ? std::function<bool(const PrimaryIslandDraft&)>(acceptLast) : nullptr);
                if (reuseDry && cached == dryDrafts.end()) dryDrafts.emplace(id,draft);
                if (draft.edits.empty() || (!last && !applyDraft(proposal,draft))) break;
                if (!last) for (const auto& entry : draft.edits) editedCoast.insert(entry.first);
                candidates.push_back(std::move(draft));
            }
            if (checks && (overlaps || exposedShore || structure || water || packing || spacing || disconnected))
                DiagLog("START-ISLAND-PROOF group=%zu flip=%d checked=%u fitted=%d overlap=%u shore=%u structure=%u water=%u packing=%u spacing=%u network=%u",
                    group,flip,checks,!approved.cells.empty(),overlaps,exposedShore,structure,water,packing,spacing,disconnected);
            if (approved.cells.empty() || candidates.size() != draftOrder.size()) continue;

            balance = nextBalance;
            styles = std::move(nextStyles);
            scene = std::move(approved);
            ordered = std::move(fittedStarts);
            for (auto& draft : candidates) accepted.push_back(std::move(draft));
            break;
        }
    }

    CommitStartingAreas(std::move(ordered),scene);
    for (size_t i = 0; i < slots.size(); ++i)
        DiagLog("START-ISLAND-RELIEF player=%zu island=%d style=%d",i,slots[i],static_cast<int>(styles[slots[i]]));
    if (accepted.empty()) return false;

    ApplyTerrainConnectionChanges(scene);
    primaryIslandRelief_ = std::move(styles);
    primaryIslandReliefCells_.assign(GetWorkCellCount(),0);
    for (const auto& draft : accepted) ReservePrimaryIslandRelief(draft,scene);
    return true;
}

bool RandomMapGenerator::FitsPrimaryIslandStarts(const Snapshot& scene, int island, int players,
    IslandRelief relief, int minimumLand)
{
    // Both cliff planners use the same packer as final waypoint placement.
    // A large but narrow crest can still be unusable for a compact start.
    std::vector<IslandRelief> styles(sourceIslandSizes_.size(),IslandRelief::Flat);
    styles[island] = relief;
    auto starts = DraftStartingAreas(scene,std::vector<int>(players,island),styles);
    if (starts.anchors.empty()) return false;
    if (relief != IslandRelief::WaterCliffs) return true;

    const auto coast = MeasureIslandCoast(scene,starts.anchors.front());
    const bool fits = coast.FitsRaisedCoast(minimumLand);
    DiagLog("PRIMARY-ISLAND-COAST id=%d cliff=%d/%d land=%d minimum=%d ok=%d",
        island,coast.cliffEdges,coast.edges,coast.dryCells,minimumLand,fits);
    return fits;
}

RandomMapGenerator::PrimaryIslandDraft RandomMapGenerator::DraftPrimaryIslandRelief(
    const Snapshot& original, const std::vector<std::vector<Placement>>& shoreRings,
    int id, int players, IslandRelief relief, uint32_t seed, int partnerLand, bool preferDesignedCoast,
    const std::vector<IslandRampCoast>& rampCoasts,
    const std::function<bool(const PrimaryIslandDraft&)>& accept)
{
    enum Step { PrepareCrest, Contour, ExistingWall, CutRamps, SealCoast, PackFloor, ProveRoutes, RebuildNative, StepCount };
    static constexpr const char* steps[StepCount] = {
        "shape-crest", "fit-contour", "fit-walls", "cut-ramps", "seal-wet-coast", "pack-crest", "prove-routes", "fit-native"
    };
    using Timing = MapGenTiming::Breakdown<StepCount>;
    Timing timing("starting-island",id,steps);
    timing.Begin(PrepareCrest);
    const bool wetCoast = relief == IslandRelief::WaterCliffs;
    const int side = size_.workSide, high = baseLevel_+4;
    const auto index = [side](XY at) { return at.first+side*at.second; };
    const auto inside = [side](XY at) {
        return at.first >= 0 && at.first < side && at.second >= 0 && at.second < side;
    };
    constexpr XY surroundings[] = {{-1,-1},{0,-1},{1,-1},{-1,0},{1,0},{-1,1},{0,1},{1,1}};
    const int area = sourceIslandSizes_[id];
    // Compare the surviving dry footprint as well as the elevated base.
    // The paired coast has already supplied its land in the source layout.
    const int minimumIsland = (std::max)(area*3/5,(partnerLand*7+9)/10);
    if (players && config_.startingArea > area/players) return {};
    const int plotted = (std::max)(100,players*config_.startingArea);
    const int required = (std::max)(100,players*MapGenControls::StartingCrestArea(config_.startingArea));
    if (plotted > area*3/4 || required > area) return {};
    // Grow toward a broad crest, then let the real starting-area packer
    // establish capacity after the cliff and ramp images are present.
    // The additional contour budget guides the shape before fitting.
    const int preferredFloor = plotted+(wetCoast ? (std::max)(48,plotted/3) : (std::max)(24,plotted/12));
    const int crestTarget = (std::max)(required,preferredFloor);
    const int expectedWallFootprint = static_cast<int>(std::ceil(2.5*std::sqrt(crestTarget)));
    // Use the rim estimate to grow the contour. Dry terraces can lose less
    // ground than a wet ring, so their exact ground test decides close fits.
    const int minimumContour = required+(wetCoast ? expectedWallFootprint : 16);

    int left = side, right = 0, top = side, bottom = 0;
    for (const auto& entry : original.cells) {
        const auto at = entry.first;
        if (SourceIslandAt(at,0) != id) continue;
        left = (std::min)(left,at.first); right = (std::max)(right,at.first);
        top = (std::min)(top,at.second); bottom = (std::max)(bottom,at.second);
    }
    if (left > right) return {};
    struct ShoreOwnership { bool ours = false, sea = false; };
    const auto canRetireShore = [&](const Placement& piece, ShoreOwnership& ownership) {
        if (piece.datum != baseLevel_) return false;
        for (const auto& frame : original.shapes.at(piece.tile).frames) {
            const XY at{piece.x+frame.x,piece.y+frame.y};
            const auto cell = original.cells.find(at);
            if (cell == original.cells.end() || cell->second.locked || cell->second.overlay >= 0
                || cell->second.waterfallPlane || IsReservedWaterfallApron(at.first,at.second)
                || (!riverChannelMask_.empty() && riverChannelMask_[index(at)])) return false;
            const int owner = SourceIslandAt(at,frame.terrain == 14 ? 3 : 0);
            if (owner && owner != id) return false;
            ownership.ours |= owner == id;
            ownership.sea |= frame.terrain != 14 && seaWaterCode_ > 0 && !waterSourceCodes_.empty()
                && waterSourceCodes_[index(at)] == seaWaterCode_;
        }
        return true;
    };
    std::vector<Placement> retire;
    int cropLeft = left, cropRight = right, cropTop = top, cropBottom = bottom;
    if (wetCoast) for (const auto& ring : shoreRings) {
        ShoreOwnership ownership;
        if (!std::all_of(ring.begin(),ring.end(),[&](const Placement& p) { return canRetireShore(p,ownership); })
            || !ownership.ours || !ownership.sea) continue;
        // A smoothed shore can extend beyond the initial land labels.
        // Refit its entire native loop so an unlabelled cape cannot
        // leave an unmatched port at every position of the new island.
        for (const auto& piece : ring) {
            const auto& art = original.shapes.at(piece.tile);
            cropLeft = (std::min)(cropLeft,piece.x);
            cropRight = (std::max)(cropRight,piece.x+art.width-1);
            cropTop = (std::min)(cropTop,piece.y);
            cropBottom = (std::max)(cropBottom,piece.y+art.height-1);
            retire.push_back(piece);
        }
    }
    const auto coast = Crop(original,cropLeft-8,cropTop-8,cropRight+8,cropBottom+8);
    auto canvas = coast;
    std::vector<XY> workingShelf;
    if (wetCoast) {
        // Leave clipped shores and waterfalls to the local shore fitter.
        // It can retire owned images where the source coast has no loop.
        if (retire.empty()) for (const auto& piece : Check(coast).pieces) {
            const auto& art = coast.shapes.at(piece.tile);
            if (!piece.complete || art.kind != Kind::Shore) continue;
            ShoreOwnership ownership;
            if (!canRetireShore(piece,ownership) || !ownership.ours) continue;
            if (std::any_of(art.frames.begin(),art.frames.end(),[&](const Frame& f) {
                return !coast.cells.count({piece.x+f.x,piece.y+f.y});
            })) continue;
            retire.push_back(piece);
        }
        // The initial land labels predate the smoothed shore. A complete
        // retired image can therefore own a green apron on unlabeled
        // cells. Include that apron when refitting the island's low edge.
        std::set<XY> oldApron;
        for (const auto& piece : retire) {
            ForEachDryShoreNeighbor(coast.shapes.at(piece.tile),piece,[&](XY at,int level) {
                const auto found = coast.cells.find(at);
                if (found == coast.cells.end() || level != baseLevel_ || SourceIslandAt(at,0)
                    || SourceIslandAt(at,3) != id) return;
                const auto& cell = found->second;
                const int mark = index(at);
                if (cell.tile != greenTileIndex_ || cell.level != level || cell.locked || cell.ramp
                    || cell.overlay >= 0 || cell.waterfallPlane || IsReservedWaterfallApron(at.first,at.second)
                    || (!riverChannelMask_.empty() && riverChannelMask_[mark])
                    || (!islandSeaLanes_.empty() && islandSeaLanes_[mark])) return;
                oldApron.insert(at);
            });
        }
        workingShelf.assign(oldApron.begin(),oldApron.end());
        for (const auto& piece : retire)
            for (const auto& frame : coast.shapes.at(piece.tile).frames) {
                const XY at{piece.x+frame.x,piece.y+frame.y};
                auto& cell = canvas.cells.at(at);
                cell.tile = SourceIslandAt(at,0) == id ? 0 : WaterFillTile();
                cell.sub = cell.ramp = 0;
                cell.sand = false;
            }
        // Trace the cliff and fit the ramp flanks on a dry working shelf.
        // A dry foot with a bare sea neighbour would fail before the
        // water-cliff art is fitted. Keep this extra row outside the crest
        // and remove its temporary ground before sealing the wet shore.
        for (auto& entry : canvas.cells) {
            const auto at = entry.first;
            auto& cell = entry.second;
            if (cell.tile != WaterFillTile() || cell.level != baseLevel_ || cell.locked || cell.waterfallPlane
                || cell.ramp || cell.overlay >= 0 || SourceIslandAt(at,1) != id
                || (!riverChannelMask_.empty() && riverChannelMask_[index(at)])
                || (!islandSeaLanes_.empty() && islandSeaLanes_[index(at)])) continue;
            cell.tile = cell.sub = 0;
            cell.sand = false;
            workingShelf.push_back(at);
        }
    }

    std::vector<int> depth(GetWorkCellCount());
    std::vector<XY> land, boundary;
    for (auto& entry : canvas.cells) {
        const auto at = entry.first;
        auto& cell = entry.second;
        if (SourceIslandAt(at,0) != id || cell.level != baseLevel_ || cell.locked || cell.ramp
            || cell.overlay >= 0 || cell.waterfallPlane || canvas.shapes.count(cell.tile)
            || canvas.roadShapes.count(cell.tile) || IsReservedWaterfallApron(at.first,at.second)) continue;
        if (cell.tile != 0 && cell.tile != 0xffff && cell.tile != greenTileIndex_) continue;
        // The final beach pass restores eligible green ground. For local
        // cliff construction it is the same surface as ordinary clear land.
        cell.tile = cell.sub = 0;
        cell.sand = false;
        land.push_back(at);
        depth[index(at)] = -1;
    }
    if (land.size() < static_cast<size_t>(required)) {
        DiagLog("PRIMARY-ISLAND-PLAN id=%d land=%zu required=%d",id,land.size(),required);
        return {};
    }
    for (const auto at : land) {
        if (std::none_of(std::begin(surroundings),std::end(surroundings),[&](XY d) {
            const XY next{at.first+d.first,at.second+d.second};
            return !inside(next) || depth[index(next)] == 0;
        })) continue;
        depth[index(at)] = 1;
        boundary.push_back(at);
    }
    for (size_t i = 0; i < boundary.size(); ++i) for (const auto d : surroundings) {
        const auto at = boundary[i];
        const XY next{at.first+d.first,at.second+d.second};
        if (!inside(next)) continue;
        auto& distance = depth[index(next)];
        if (distance != -1) continue;
        distance = depth[index(at)]+1;
        boundary.push_back(next);
    }

    const XY center{(left+right)/2,(top+bottom)/2};
    const int rx = (std::max)(7,right-center.first), ry = (std::max)(7,bottom-center.second);
    const int stride = 2*rx+3;
    const auto grain = CoordHash(center.first,center.second,seed);
    // The bent and branched families leave space outside the start in
    // broad bays and shoulders, even when only part of a profile fits.
    const int family = 1+static_cast<int>((grain>>6)%6);
    const auto field = MassifShapeScores(rx,ry,1,grain,MassifProfile::Fitted,family);
    using Site = std::pair<float,XY>;
    const auto rank = [&](XY at) {
        const int x = at.first-center.first+rx+1, y = at.second-center.second+ry+1;
        return field[x+stride*y] + 3.0f/depth[index(at)];
    };
    const auto canRaise = [&](XY at) { return inside(at) && depth[index(at)] >= 3; };
    const auto root = std::min_element(land.begin(),land.end(),[&](XY a,XY b) {
        return (canRaise(a) ? rank(a) : 1e6f) < (canRaise(b) ? rank(b) : 1e6f);
    });
    if (root == land.end() || !canRaise(*root)) return {};
    std::priority_queue<Site,std::vector<Site>,std::greater<Site>> open;
    std::vector<uint8_t> seen(depth.size());
    const auto offer = [&](XY at) {
        if (!canRaise(at)) return;
        const int cell = index(at);
        if (seen[cell]) return;
        seen[cell] = 1;
        open.emplace(rank(at),at);
    };
    std::vector<std::pair<MapCell*,int>> proposed;
    std::vector<uint8_t> startingFloor(depth.size());
    std::vector<XY> startingAnchors;
    if (players > 1 || (!wetCoast && required > area/3)) {
        // Seed broad shelves for the real bases before following the
        // massif. A long lobe can have enough total area but no two places
        // wide enough for starting plots.
        auto room = canvas;
        for (auto& entry : room.cells) if (depth[index(entry.first)] < 5) entry.second.locked = true;
        const auto layout = DraftStartingAreas(room,std::vector<int>(players,id));
        startingAnchors = layout.anchors;
        for (const auto& base : layout.areas) for (const auto at : base) {
            startingFloor[index(at)] = seen[index(at)] = 1;
            proposed.emplace_back(GetCellAt(at.first,at.second),high);
        }
        for (const auto& base : layout.areas) for (const auto at : base)
            for (const auto d : Neighbors) offer({at.first+d.first,at.second+d.second});
    }
    if (proposed.empty()) offer(*root);
    // A wet coast replaces most of the old low shore with a raised
    // coastline. It needs a larger share of the source island than a
    // terrace that leaves its original coast in place.
    // The native ramp aprons cost a larger share of a compact island.
    const int riseShare = wetCoast ? 56+(std::min)(13,(std::max)(0,area-1500)/100) : 47;
    const int share = riseShare+static_cast<int>((grain>>17)%10);
    const int target = (std::max)(crestTarget+expectedWallFootprint,area*share/100);
    while (!open.empty() && static_cast<int>(proposed.size()) < target) {
        const auto at = open.top().second;
        open.pop();
        proposed.emplace_back(GetCellAt(at.first,at.second),high);
        for (const auto d : Neighbors) offer({at.first+d.first,at.second+d.second});
    }
    // Survey real landing space around the massif before drawing its rim.
    std::vector<uint8_t> upper(depth.size());
    for (const auto& edit : proposed) {
        const auto packed = static_cast<uint32_t>(edit.first->MapCoords);
        upper[index({static_cast<int>(packed&0xffff),static_cast<int>(packed>>16)})] = 1;
    }
    // Close small holes and trim unsupported fingers before matching
    // native frames. Even a large cliff block has to fit the rim whole.
    auto naturalCrest = upper;
    for (int pass = 0; pass < 2; ++pass) {
        auto adjusted = naturalCrest;
        for (const auto at : land) {
            const int pos = index(at);
            if (depth[pos] < 3 || startingFloor[pos]) continue;
            const auto neighbors = std::count_if(std::begin(surroundings),std::end(surroundings),[&](XY d) {
                return naturalCrest[index({at.first+d.first,at.second+d.second})] != 0;
            });
            if (neighbors >= 5) adjusted[pos] = 1;
            else if (neighbors <= 2) adjusted[pos] = 0;
        }
        naturalCrest = std::move(adjusted);
    }
    if (wetCoast) {
        std::set<XY> contour;
        for (const auto at : land)
            if (naturalCrest[index(at)]) contour.insert(at);
        const auto canBend = [&](XY at,bool raise) {
            if (!inside(at)) return false;
            const auto pos = index(at);
            if (raise) return depth[pos] >= 3;
            // These are provisional plots. Keep their centers and prove
            // the full areas again after the real perimeter is placed.
            return std::none_of(startingAnchors.begin(),startingAnchors.end(),[&](XY anchor) {
                return std::abs(at.first-anchor.first) <= 5 && std::abs(at.second-anchor.second) <= 5;
            });
        };
        // The starting plots and the sea clearance constrain the shape
        // while it is a height mask. Do this before any ramp or wall image
        // owns the cells, when a whole bay can still change.
        int bends = 0;
        for (int pass = 0; pass < 6; ++pass)
            bends += MapGenContours::VaryCells(contour,CoordHash(id,pass,grain),7,20,-1,1,canBend,true);
        if (bends) {
            std::fill(naturalCrest.begin(),naturalCrest.end(),0);
            proposed.clear();
            for (const auto at : contour) {
                naturalCrest[index(at)] = 1;
                proposed.emplace_back(GetCellAt(at.first,at.second),high);
            }
        }
        upper = naturalCrest;
        DiagLog("PRIMARY-ISLAND-CONTOUR-SHAPE id=%d macro-bends=%d",id,bends);
    }
    struct Mouth { XY crest, outward; int direction, rank, apronIntrusions; };
    std::vector<Mouth> mouths;
    const auto shoulder = [](XY center, XY outward, int row, int lane) {
        return XY{center.first+outward.first*row+outward.second*lane,
            center.second+outward.second*row+outward.first*lane};
    };
    for (const auto at : land) {
        if (!upper[index(at)]) continue;
        for (int direction = 0; direction < 4; ++direction) {
            const auto d = Neighbors[direction];
            const auto apron = shoulder(at,d,6,0);
            // A packed coast can leave just two dry rows outside the
            // plateau. Move this ramp's crest inland to make its landing.
            if (!inside(apron) || upper[index(apron)]) continue;
            if (wetCoast) {
                const auto next = shoulder(at,d,1,0);
                if (!inside(next) || upper[index(next)]) continue;
            }
            int changes = 0, movedStartingCells = 0;
            bool fits = true;
            for (int row = -3; row <= 5 && fits; ++row) for (int lane = -5; lane <= 5; ++lane) {
                const auto p = shoulder(at,d,row,lane);
                if (!inside(p) || (!wetCoast && depth[index(p)] < (row > 1 ? 1 : 2))) { fits = false; break; }
                changes += upper[index(p)] != (row <= 0);
                movedStartingCells += row > 0 && startingFloor[index(p)];
            }
            if (!fits || changes > 48) continue;
            const int jitter = static_cast<int>(CoordHash(at.first,at.second,grain)%7);
            int intrusion = 0;
            if (wetCoast) for (int row = 2; row <= 9; ++row) for (int lane = -6; lane <= 6; ++lane) {
                const auto p = shoulder(at,d,row,lane);
                if (!inside(p)) { intrusion += 2; continue; }
                const auto cell = canvas.cells.find(p);
                intrusion += upper[index(p)] || cell == canvas.cells.end() || cell->second.locked
                    || cell->second.level != baseLevel_;
            }
            mouths.push_back({at,d,direction,2*changes+jitter+8*movedStartingCells,intrusion});
        }
    }
    const auto desiredMouths = static_cast<size_t>(MapGenControls::StartingIslandExits(static_cast<int>(proposed.size())));
    std::set<std::pair<XY,int>> blockedWetMouths;
    const auto selectMouths = [&](int sheltered, int apronWeight, bool separateAprons = false, int frontSide = 0,
                                  const Mouth* first = nullptr) {
        std::vector<Mouth> selected;
        std::array<int,4> bySide{};
        if (first && !blockedWetMouths.count({first->crest,first->direction})) {
            selected.push_back(*first);
            ++bySide[first->direction];
        }
        const auto goal = sheltered ? (std::min)(desiredMouths,static_cast<size_t>(sheltered)) : desiredMouths;
        while (selected.size() < goal) {
            const Mouth* best = nullptr;
            int score = (std::numeric_limits<int>::max)();
            for (const auto& mouth : mouths) {
                if (blockedWetMouths.count({mouth.crest,mouth.direction})) continue;
                // Rear faces leave a small independent beach. Test that
                // combination when a front would need a shared dry bank.
                const bool front = mouth.direction == 1 || mouth.direction == 2;
                if (wetCoast && sheltered && front && (mouth.direction != frontSide || bySide[frontSide])) continue;
                constexpr int separation = 15;
                if (std::any_of(selected.begin(),selected.end(),[&](const Mouth& other) {
                    if (separateAprons) {
                        const auto a = shoulder(mouth.crest,mouth.outward,8,0);
                        const auto b = shoulder(other.crest,other.outward,8,0);
                        const int acrossX = 12+2*std::abs(mouth.outward.second+other.outward.second);
                        const int acrossY = 12+2*std::abs(mouth.outward.first+other.outward.first);
                        if (std::abs(a.first-b.first) < acrossX && std::abs(a.second-b.second) < acrossY) return true;
                    }
                    return std::abs(mouth.crest.first-other.crest.first)+std::abs(mouth.crest.second-other.crest.second)
                        < separation;
                })) continue;
                // Spread exits even when one side has more clear ground.
                const int cost = mouth.rank+52*bySide[mouth.direction]+apronWeight*mouth.apronIntrusions
                    -(frontSide && front ? 88 : 0);
                if (cost < score) {
                    score = cost;
                    best = &mouth;
                }
            }
            if (!best) break;
            selected.push_back(*best);
            ++bySide[best->direction];
        }
        return selected;
    };
    const auto reservedMouths = selectMouths(0,0);
    if (!reservedMouths.empty()) {
        if (!wetCoast) {
            for (const auto& mouth : reservedMouths)
                for (int row = -3; row <= 5; ++row) for (int lane = -5; lane <= 5; ++lane)
                    upper[index(shoulder(mouth.crest,mouth.outward,row,lane))] = row <= 0;
            proposed.clear();
            for (const auto at : land)
                if (upper[index(at)]) proposed.emplace_back(GetCellAt(at.first,at.second),high);
        }
        for (const auto& mouth : reservedMouths)
            DiagLog("PRIMARY-ISLAND-MOUTH id=%d crest=%d,%d outward=%d,%d",id,
                mouth.crest.first,mouth.crest.second,mouth.outward.first,mouth.outward.second);
    }

    const auto buildableFloor = [&](const Snapshot& trial) {
        return std::count_if(trial.cells.begin(),trial.cells.end(),[&](const auto& entry) {
            const auto& cell = entry.second;
            return cell.level == high && !cell.locked && IsBuildableStartingSurface(trial,cell)
                && SourceIslandAt(entry.first,0) == id;
        });
    };
    const auto fitsExits = [&](const PrimaryIslandRampLayout& ramps) {
        if (ramps.MeetsWidth() && ramps.MeetsDistribution()) return true;
        DiagLog("PRIMARY-ISLAND-EXIT-LAYOUT id=%d style=%d exits=%d width=%d directions=%u spread=%d",
            id,static_cast<int>(relief),ramps.count,ramps.treadLanes,ramps.directions,ramps.spread);
        return false;
    };
    const auto finish = [&](const Snapshot& trial, size_t upperArea) -> PrimaryIslandDraft {
        // Every silhouette and native fallback uses the same measured
        // outlets. Recheck when style edits change a ramp or its crest.
        const auto ramps = MeasurePrimaryIslandRamps(trial,id);
        if (!fitsExits(ramps)) return {};
        TerrainCells::Entries edits;
        for (const auto& entry : trial.cells) {
            const auto& old = coast.cells.at(entry.first);
            auto cell = entry.second;
            // The native cliff back can hide clear filler at water level.
            // Keep that surface when the new cliff now covers old beach.
            if (old.tile == greenTileIndex_ && cell.tile == 0 && !cell.ramp
                && !MapGenConnections::IsCliffBackCovered(trial,entry.first)) {
                cell.tile = old.tile;
                cell.sand = old.sand;
            }
            if (!SameIslandSurface(old,cell)) edits.emplace_back(entry.first,cell);
        }
        PrimaryIslandDraft result{coast,std::move(edits),center,id,relief,ramps.count,upperArea};
        if (!result.edits.empty() && accept) {
            const Timing::Step measured(timing,ProveRoutes);
            if (!accept(result)) return {};
        }
        return result;
    };
    const auto finishBeforeRoutes = [&](const Snapshot& trial, size_t upperArea) -> PrimaryIslandDraft {
        // Prove the unstyled draft first. A disconnected island has no
        // route to protect, and there is no benefit to restyling each
        // translated copy while searching for a compatible landing.
        auto raw = finish(trial,upperArea);
        if (raw.edits.empty()) return {};
        if (!wetCoast || !CliffStyleRuns(trial,Check(trial)).empty()) {
            // A corner toe can use ground needed by the future wheel
            // route. Refine the draft before reserving that route and
            // keep existing shores and other islands outside the edit.
            auto styled = trial;
            for (auto& entry : styled.cells) {
                const int owner = SourceIslandAt(entry.first,0);
                const auto& old = coast.cells.at(entry.first);
                const auto art = coast.shapes.find(old.tile);
                if ((owner != id && (owner || !wetCoast))
                    || (art != coast.shapes.end() && (!wetCoast
                        || (art->second.kind != Kind::Water && SameIslandSurface(old,entry.second)))))
                    entry.second.locked = true;
            }
            auto proof = Check(styled);
            const int changes = RefineCliffContours(styled,proof,CliffContourPass::Repair,
                [&](const Snapshot& proposal) { return buildableFloor(proposal) >= required; });
            if (changes) {
                for (auto& entry : styled.cells) entry.second.locked = trial.cells.at(entry.first).locked;
                if (FitsPrimaryIslandStarts(styled,id,players,relief,minimumIsland)) {
                    auto result = finish(styled,upperArea);
                    if (!result.edits.empty()) {
                        DiagLog("PRIMARY-ISLAND-STYLE id=%d changes=%d",id,changes);
                        return result;
                    }
                }
            }
        }
        return raw;
    };
    const auto fitRampedIsland = [&](Snapshot trial, size_t upperArea, bool preferBacks, int& exits,
                                      bool addExits = true,
                                      const std::set<XY>& fittedApron = {}) -> PrimaryIslandDraft {
        // Counting the elevations before tracing includes cliff caps and
        // slope tiles. Test the real buildable crest after reserving exits.
        const int desiredExits = MapGenControls::StartingIslandExits(static_cast<int>(upperArea));
        if (addExits) {
            const Timing::Step measured(timing,CutRamps);
            FitPrimaryIslandRamps(canvas,trial,id,desiredExits,wetCoast,preferBacks);
        }
        const auto ramps = MeasurePrimaryIslandRamps(trial,id);
        exits = ramps.count;
        if (!fitsExits(ramps)) return {};
        const auto floor = buildableFloor(trial);
        if (floor < required) {
            DiagLog("PRIMARY-ISLAND-PLAN id=%d style=%d crest=%d required=%d",
                id,static_cast<int>(relief),static_cast<int>(floor),required);
            return {};
        }
        if (wetCoast) {
            const Timing::Step measured(timing,SealCoast);
            for (const auto at : workingShelf) {
                auto& cell = trial.cells.at(at);
                if (cell.level == baseLevel_ && !trial.shapes.count(cell.tile) && !cell.ramp && !fittedApron.count(at)) {
                    cell.tile = WaterFillTile();
                    cell.sand = false;
                }
            }
            // Fit the lower shore while the ramp and wall geometry is still
            // local. Later candidates can choose different ramp mouths.
            bool fitted = false;
            for (const auto shoreSeed : {seed,seed ^ 0x84511u}) {
                auto sea = trial;
                bool retryWithDifferentSeed = false;
                if (!StagePrimaryIslandWetCoast(coast,sea,id,shoreSeed,fittedApron,retryWithDifferentSeed)) {
                    if (!retryWithDifferentSeed) break;
                    continue;
                }
                trial = std::move(sea);
                fitted = true;
                break;
            }
            if (!fitted) return {};
        }
        {
            const Timing::Step measured(timing,PackFloor);
            if (!FitsPrimaryIslandStarts(trial,id,players,relief,minimumIsland)) return {};
        }
        return finishBeforeRoutes(trial,upperArea);
    };
    const int requiredMouths = (std::min)(6,static_cast<int>(desiredMouths));
    struct CoastWithExits {
        Snapshot walls;
        std::set<XY> apron;
        int exits;
    };
    std::vector<CoastWithExits> fewerMouths;
    const auto fitGates = [&](const std::vector<Mouth>& gates, bool needsFront) {
        auto plannedCrest = naturalCrest;
        std::vector<PrimaryIslandRampSite> sites;
        for (const auto& mouth : gates) {
            const int width = (CoordHash(mouth.crest.first,mouth.crest.second,grain)%4 == 0) ? 3 : 2;
            if (!wetCoast)
                for (int row = -2; row <= 3; ++row) for (int lane = -3; lane <= 3; ++lane)
                    plannedCrest[index(shoulder(mouth.crest,mouth.outward,row,lane))] = row <= 0;
            sites.push_back({mouth.crest,mouth.direction,width});
        }
        std::set<XY> fittedApron;
        Snapshot walls;
        {
            const Timing::Step measured(timing,Contour);
            walls = StagePrimaryIslandContour(canvas,plannedCrest,sites,id,wetCoast,rampCoasts,fittedApron,
                wetCoast ? 0 : 1,wetCoast ? &blockedWetMouths : nullptr);
            if (!wetCoast && walls.cells.empty())
                walls = StagePrimaryIslandContour(canvas,plannedCrest,sites,id,false,rampCoasts,fittedApron,2);
            if (!wetCoast && walls.cells.empty())
                walls = StagePrimaryIslandContour(canvas,plannedCrest,sites,id,false,rampCoasts,fittedApron);
        }
        if (walls.cells.empty()) return PrimaryIslandDraft{};
        const auto ramps = wetCoast ? MeasurePrimaryIslandRamps(walls,id) : PrimaryIslandRampLayout{};
        if (needsFront && !(ramps.directions & 0b1100)) return PrimaryIslandDraft{};
        if (wetCoast && !fitsExits(ramps)) return PrimaryIslandDraft{};
        if (wetCoast && ramps.count < requiredMouths) {
            // Survey another native mouth before sealing, packing and
            // measuring routes through a coast with too few exits.
            if (!preferDesignedCoast)
                fewerMouths.push_back({std::move(walls),std::move(fittedApron),ramps.count});
            return PrimaryIslandDraft{};
        }
        int exits = 0;
        return fitRampedIsland(std::move(walls),proposed.size(),false,exits,!wetCoast,fittedApron);
    };
    struct RampPlan {
        int rearLimit, apronWeight;
        bool separateAprons;
        int frontSide = 0;
        const Mouth* first = nullptr;
    };
    const int firstFront = 1+static_cast<int>(grain&1u);
    std::vector<RampPlan> plans{
        {0,3,false}, // All four orientations.
        {requiredMouths,3,false,firstFront},
        {requiredMouths,3,false,3-firstFront},
    };
    if (wetCoast && desiredMouths >= 6) {
        // Keep one of the sites from the mixed contour fixed. Its known
        // lake entrance can fit even when other front mouths obstruct
        // the return. Fill the rest of the crest with separated exits.
        for (const auto& mouth : reservedMouths)
            if (mouth.direction == 1 || mouth.direction == 2)
                plans.push_back({requiredMouths,3,false,mouth.direction,&mouth});
        // One spare site lets a full coast survive a blocked lake ramp.
        plans.push_back({requiredMouths+1,3,false,firstFront});
        plans.push_back({requiredMouths+1,3,false,3-firstFront});
    }
    const RampPlan shelteredPlans[] = {
        {7,3,false}, // Extra rear site in case one is obstructed.
        {6,3,false},
        {6,3,true}, // Independent lower beaches.
        {6,0,false}, // Base the candidate order on the native cliff footprint.
    };
    plans.insert(plans.end(),std::begin(shelteredPlans),std::end(shelteredPlans));
    timing.Pause();
    std::set<std::pair<bool,std::vector<std::pair<XY,int>>>> triedMouths;
    for (const auto plan : plans) {
        const auto gates = selectMouths(plan.rearLimit,wetCoast ? plan.apronWeight : 0,plan.separateAprons,plan.frontSide,plan.first);
        if (gates.size() < 2) continue;
        const bool sheltered = plan.rearLimit > 0;
        const bool needsFront = wetCoast && (!sheltered || plan.frontSide);
        std::vector<std::pair<XY,int>> layout;
        for (const auto& mouth : gates) layout.emplace_back(mouth.crest,mouth.direction);
        if (!triedMouths.emplace(needsFront,std::move(layout)).second) continue;
        auto island = fitGates(gates,needsFront);
        if (!island.edits.empty()) return island;
        if (!wetCoast) break;
    }
    if (wetCoast && preferDesignedCoast) return {};
    std::stable_sort(fewerMouths.begin(),fewerMouths.end(),[](const auto& a,const auto& b) { return a.exits > b.exits; });
    for (auto& coast : fewerMouths) {
        int exits = 0;
        auto candidate = fitRampedIsland(std::move(coast.walls),proposed.size(),false,exits,false,coast.apron);
        if (!candidate.edits.empty()) return candidate;
    }
    const auto fit = [&](const std::vector<std::pair<MapCell*,int>>& shape) -> PrimaryIslandDraft {
        Snapshot walls;
        {
            const Timing::Step measured(timing,ExistingWall);
            walls = StagePrimaryIslandWalls(canvas,shape,id);
        }
        if (walls.cells.empty()) return {};
        int exits = 0;
        auto island = fitRampedIsland(walls,shape.size(),false,exits);
        // With zero exits every orientation and the native descent fitter
        // has already failed against this footprint. Changing priority
        // only helps where the first pass placed at least one exit.
        if (island.edits.empty() && wetCoast && exits)
            island = fitRampedIsland(std::move(walls),shape.size(),true,exits);
        return island;
    };
    if (static_cast<int>(proposed.size()) >= minimumContour) {
        auto natural = fit(proposed);
        if (!natural.edits.empty()) return natural;
    }
    const auto fitNative = [&]() {
        const Timing::Step measured(timing,RebuildNative);
        auto nativeCanvas = canvas;
        for (const auto at : workingShelf) nativeCanvas.cells.at(at) = {WaterFillTile(),0,baseLevel_};
        PrimaryIslandDraft result;
        FitNativeStartingIsland(nativeCanvas,id,players,relief,crestTarget,minimumIsland,center,seed,[&](const Snapshot& trial) {
            const auto crest = std::count_if(trial.cells.begin(),trial.cells.end(),[&](const auto& entry) {
                return entry.second.level == high && SourceIslandAt(entry.first,0) == id;
            });
            result = finishBeforeRoutes(trial,crest);
            return !result.edits.empty();
        });
        return result;
    };
    if (wetCoast) {
        auto native = fitNative();
        if (!native.edits.empty()) return native;
    }

    // Survey simpler silhouettes for crowded coasts. A broad cape
    // extends toward usable land. Where a cape would consume a ramp
    // landing, the angled contour uses unequal shoulders instead.
    const auto deep = *std::max_element(land.begin(),land.end(),[&](XY a,XY b) {
        return depth[index(a)] < depth[index(b)];
    });
    const int narrowSize = static_cast<int>(std::ceil(std::sqrt((crestTarget+36)/3.5)));
    const int size = (std::max)(narrowSize,static_cast<int>(std::sqrt(target/3.5))-1);
    struct Outline {
        int score = (std::numeric_limits<int>::max)();
        std::vector<std::pair<MapCell*,int>> heights;
    };
    std::array<Outline,16> outlines;
    std::set<XY> centers;
    for (int ox : {-3,0,3}) for (int oy : {-3,0,3}) centers.emplace(deep.first+ox,deep.second+oy);
    const auto planted = std::find_if(primaryIslandSeeds_.begin(),primaryIslandSeeds_.end(),[&](XY at) {
        return SourceIslandAt(at,0) == id;
    });
    if (planted != primaryIslandSeeds_.end()) centers.insert(*planted);
    for (const auto origin : centers) {
        for (int style = 0; style < (wetCoast ? 2 : 4); ++style)
        for (int aspect : {-4,-3,-2,0,2,3,4}) for (int stretch : {-2,-1,0,1,2})
        for (int direction = 0; direction < (style >= 2 ? 2 : 4); ++direction) {
            // A dry island has a separately shaped low coast. A small
            // terrace may still fit there without dictating the island rim.
            const bool terrace = style >= 2;
            const int terraceRoom = (std::max)(narrowSize,(std::min)(size,depth[index(deep)]-1));
            const int narrowTerrace = narrowSize+(area < 1500);
            const int extent = terrace ? (style == 2 ? terraceRoom : narrowTerrace) : size;
            const int skew = aspect*(std::max)(12,extent)/12;
            const int halfX = extent+skew+stretch, halfY = extent-skew+stretch;
            if (halfX < 5 || halfY < 5) continue;
            const auto outward = Neighbors[direction];
            const auto salt = terrace ? grain : CoordHash(origin.first,origin.second,grain+direction);
            const int cut = (std::min)(halfX,halfY)*(terrace ? 2+direction%2 : 1)/(terrace ? 4 : 3);
            const int reach = style == 0 ? (std::max)(6,size/2)+static_cast<int>(salt%4) : 0;
            const int width = (outward.first ? halfY : halfX)*2/3;
            const int offset = (salt&8 ? 1 : -1)*(width/3);
            const int edge = outward.first ? halfX : halfY;
            const auto raised = [&](int x,int y) {
                const int corner = (x>0)+2*(y>0);
                if (std::abs(x) <= halfX && std::abs(y) <= halfY) {
                    const int taper = terrace ? static_cast<int>((salt>>(2*corner))%3)
                        : static_cast<int>((salt>>(5+3*corner))%7);
                    return std::abs(x)+std::abs(y) <= halfX+halfY-cut-taper;
                }
                const int station = x*outward.first+y*outward.second-edge;
                const int lane = std::abs(x*outward.second+y*outward.first-offset);
                return station > 0 && station <= reach && lane <= width && station+lane <= reach+width-3;
            };
            int clearance = 99;
            std::vector<std::pair<MapCell*,int>> heights;
            const int farX = halfX+reach*std::abs(outward.first), farY = halfY+reach*std::abs(outward.second);
            for (int sy = -farY; sy <= farY && clearance >= 2; ++sy)
                for (int sx = -farX; sx <= farX; ++sx) {
                    if (!raised(sx,sy)) continue;
                    const XY at{origin.first+sx,origin.second+sy};
                    clearance = inside(at) ? (std::min)(clearance,depth[index(at)]) : 0;
                    if (clearance < 2) break;
                    heights.emplace_back(GetCellAt(at.first,at.second),high);
                }
            if (clearance < 2 || static_cast<int>(heights.size()) < minimumContour) continue;

            int roomySides = 0;
            for (const auto d : Neighbors) {
                const bool acrossX = d.first != 0;
                const int along = acrossX ? halfX : halfY;
                const int across = acrossX ? halfY : halfX;
                for (int lane = -across+cut+4; lane <= across-cut-4; ++lane) {
                    bool room = true;
                    for (int row = along+1; row <= along+5 && room; ++row)
                        for (int side = lane-3; side <= lane+3; ++side) {
                            const auto at = shoulder(origin,d,row,side);
                            if (!inside(at) || depth[index(at)] <= 0
                                || raised(at.first-origin.first,at.second-origin.second)) { room = false; break; }
                        }
                    if (room) { ++roomySides; break; }
                }
            }
            const int count = static_cast<int>(heights.size());
            const int wanted = style == 3 ? 4*narrowSize*narrowSize : target;
            const int cost = std::abs(count-wanted)-28*clearance-80*(std::min)(roomySides,2);
            auto& best = outlines[style*4+direction];
            if (cost < best.score) best = {cost,std::move(heights)};
        }
    }
    for (auto first = outlines.begin(); first != outlines.end(); first += 4) {
        const auto last = first+4;
        std::stable_sort(first,last,[](const Outline& a,const Outline& b) { return a.score < b.score; });
        for (auto outline = first; outline != last && !outline->heights.empty(); ++outline) {
            auto plan = fit(outline->heights);
            if (!plan.edits.empty()) return plan;
        }
    }
    if (!wetCoast) {
        auto native = fitNative();
        if (!native.edits.empty()) return native;
    }
    DiagLog("PRIMARY-ISLAND-PLAN id=%d rejected=relief style=%d upper=%zu",
        id,static_cast<int>(relief),proposed.size());
    return {};
}

void RandomMapGenerator::ReservePrimaryIslandRelief(const PrimaryIslandDraft& draft, const Snapshot& placed)
{
    const int id = draft.island;
    const bool wet = draft.relief == IslandRelief::WaterCliffs;
    const auto& coast = draft.coast;
    const auto index = [&](XY at) { return at.first+size_.workSide*at.second; };
    for (const auto& entry : draft.edits) {
        const auto at = entry.first;
        const auto& cell = entry.second;
        auto& label = sourceIslandLabels_[index(at)];
        auto& work = WorkAt(at.first,at.second);
        // A wet rim or a refitted low bank can shift the island's
        // dry boundary. Later road and bridge plans use that ownership.
        const bool dry = IsDryIslandCell(coast,cell);
        if (!wet && dry == IsDryIslandCell(coast,coast.cells.at(at))) continue;
        if (dry && !label) {
            label = id;
            ++sourceIslandSizes_[id];
        } else if (!dry && label == id) {
            label = 0;
            --sourceIslandSizes_[id];
        }
        work.data[14] = IsRiverFallWater(GetCellAt(at.first,at.second)) ? seaWaterCode_ : -1;
        if (!waterSourceCodes_.empty()) waterSourceCodes_[index(at)] = work.data[14];
        work.data[15] = -1;
    }
    const auto reserve = [&](XY at) {
        primaryIslandReliefCells_[index(at)] = 1;
        WorkAt(at.first,at.second).Byte(69) = 1;
    };
    std::set<XY> plantedFrames;
    for (const auto& entry : draft.edits) plantedFrames.insert(entry.first);
    const auto flexibleTreads = wet ? std::set<XY>{} : PrimaryIslandCornerRelief(placed,draft);
    primaryIslandCornerTreads_.insert(flexibleTreads.begin(),flexibleTreads.end());
    if (s_bDiagLogEnabled) {
        const auto exits = MeasurePrimaryIslandRamps(placed,id);
        DiagLog("STARTING-CLIFF-RESERVED island=%d exits=%d width=%d flexible=%zu",
            id,exits.count,exits.treadLanes,flexibleTreads.size());
    }
    // A ramp flank or lower end of a wet wall can extend past the source
    // island's old ground. Reserve the complete placed image before the
    // region and shore passes revisit those cells.
    for (const auto& entry : coast.cells) {
        const auto at = entry.first;
        if (SourceIslandAt(at,0) != id && !plantedFrames.count(at)) continue;
        const auto& before = entry.second;
        const auto* after = GetCellAt(at.first,at.second);
        if (before.tile == after->IsoTileTypeIndex && before.sub == after->Height
            && before.level == after->Level && before.ramp == after->SlopeIndex) continue;
        const int slope = after->SlopeIndex;
        const auto art = coast.shapes.find(after->IsoTileTypeIndex);
        if (art != coast.shapes.end() && art->second.kind == Kind::Water) continue;
        if (!slope && art == coast.shapes.end()) continue;
        reserve(at);
        if (art != coast.shapes.end()) {
            const auto& frames = art->second.frames;
            const auto part = std::find_if(frames.begin(),frames.end(),[&](const Frame& frame) {
                return frame.sub == after->Height;
            });
            if (part != frames.end()) for (const auto& frame : frames) {
                const XY member{at.first-part->x+frame.x,at.second-part->y+frame.y};
                const auto* cell = GetCellAt(member.first,member.second);
                if (cell && cell->IsoTileTypeIndex == after->IsoTileTypeIndex && cell->Height == frame.sub)
                    reserve(member);
            }
        }
        if (slope >= 1 && slope <= 8 && after->IsoTileTypeIndex == rampBaseIndex_+slope-1
            && !flexibleTreads.count(at)) {
            // The regional reservation expires before bridges. Carry the
            // actual travel lanes and their landings into the hill pass.
            // Surplus corner treads can then follow the ordinary hill solve.
            protectedLandRouteCells_.insert(at);
            // The diagonal spine joins both legs into one corner outlet.
            // Keep it while allowing the extra treads beside it to vary.
            if (slope <= 4) for (const int step : {-1,1}) {
                const XY landing{at.first+((slope%2) ? step : 0),
                                 at.second+((slope%2) ? 0 : step)};
                const auto* cell = GetCellAt(landing.first,landing.second);
                const int level = after->Level + ((slope <= 2) == (step > 0));
                if (cell && !cell->SlopeIndex && cell->Level == level
                    && SourceIslandAt(landing,0) == id && !coast.shapes.count(cell->IsoTileTypeIndex)
                    && !IsWaterTile(cell) && !IsShoreTile(cell)) protectedLandRouteCells_.insert(landing);
            }
        }
        for (int y = -2; y <= 2; ++y) for (int x = -2; x <= 2; ++x) {
            const XY support{at.first+x,at.second+y};
            if (SourceIslandAt(support,0) != id) continue;
            const auto* footing = GetCellAt(support.first,support.second);
            if (IsWaterTile(footing) || IsShoreTile(footing)) continue;
            reserve(support);
        }
    }
    connectionRefineValid_[0] = connectionRefineValid_[1] = false;
    DiagLog("PRIMARY-ISLAND-RELIEF id=%d center=%d,%d land=%d upper=%zu ramps=%d wet=%d",
        id,draft.center.first,draft.center.second,sourceIslandSizes_[id],draft.upperCells,draft.exits,wet);
}

Snapshot RandomMapGenerator::StagePrimaryIslandWalls(const Snapshot& original,
    const std::vector<std::pair<MapCell*,int>>& heights, int island)
{
    struct Saved { MapCell* cell; MapCell value; WorkCell work; XY at; };
    std::vector<Saved> saved;
    for (const auto& entry : original.cells) {
        const auto at = entry.first;
        auto* cell = GetCellAt(at.first,at.second);
        saved.push_back({cell,*cell,WorkAt(at.first,at.second),at});
    }
    // Paint in the same diagonal order as the region pass. Adjacent
    // pieces can claim the same apron before the other piece reaches it.
    std::sort(saved.begin(), saved.end(), [](const Saved& a, const Saved& b) {
        return std::make_pair(a.at.first+a.at.second,a.at.first)
            < std::make_pair(b.at.first+b.at.second,b.at.first);
    });
    const auto random = rng_;
    const auto preview = foundationPreview_;
    const auto selection = currentBuildingType_;
    const auto stamps = cliffStamps_.size();
    const auto failures = cliffPieceFail_, fallbacks = cliffFallbackUsed_;
    const int previousIsland = std::exchange(draftingPrimaryIsland_,island);
    // CliffPass can visit adjacent cells recursively. Enable only this
    // island's editable ground so the dry wall cannot claim an apron.
    std::vector<MapCell*> land;
    for (const auto& entry : saved) {
        const auto& planned = original.cells.at(entry.at);
        entry.cell->IsoTileTypeIndex = planned.tile;
        entry.cell->Height = static_cast<uint8_t>(planned.sub);
        entry.cell->Level = planned.level;
        entry.cell->SlopeIndex = static_cast<uint8_t>(planned.ramp);
        auto& active = WorkAt(entry.at.first,entry.at.second).Byte(74);
        active = SourceIslandAt(entry.at,0) == island && IsPlaceholderTile(entry.cell)
            && !planned.locked && !entry.cell->SlopeIndex;
        if (active) land.push_back(entry.cell);
    }
    for (const auto& edit : heights) edit.first->Level = edit.second;
    SmoothCliffShape(&land);
    TrimUnwallableCliffRim(&land);
    PlaceCliffs(&land);
    auto draft = original;
    for (const auto& entry : saved) {
        const auto& cell = *entry.cell;
        auto& out = draft.cells.at(entry.at);
        out.tile = cell.IsoTileTypeIndex;
        out.sub = cell.Height;
        out.level = cell.Level;
        out.ramp = cell.SlopeIndex;
        *entry.cell = entry.value;
        WorkAt(entry.at.first,entry.at.second) = entry.work;
    }
    cliffStamps_.resize(stamps);
    cliffPieceFail_ = failures;
    cliffFallbackUsed_ = fallbacks;
    rng_ = random;
    foundationPreview_ = preview;
    currentBuildingType_ = selection;
    draftingPrimaryIsland_ = previousIsland;

    // Repair only the wall just drafted. The coast is already traced and
    // remains on its original tiles throughout this transaction.
    for (auto& cell : draft.cells) {
        const auto shape = draft.shapes.find(cell.second.tile);
        if (SourceIslandAt(cell.first,0) != island || (shape != draft.shapes.end() && shape->second.kind != Kind::Cliff))
            cell.second.locked = true;
    }
    const auto previous = Check(original);
    // Use the same local commit windows as the region pass. Most wall
    // faults are at a few joins; each trial only needs their native rim.
    const auto proof = RepairRegionWindows(draft,128,8,RepairScope::Cliffs).after;
    if (!PreservesHardConstraints(original,draft,previous,proof)) {
        const auto issue = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& i) { return i.hard; });
        DiagLog("PRIMARY-ISLAND-WALL rejected id=%d code=%s at=%d,%d",island,issue->code.c_str(),issue->x,issue->y);
        return {};
    }
    for (auto& cell : draft.cells) cell.second.locked = original.cells.at(cell.first).locked;
    return draft;
}

bool RandomMapGenerator::IsReservedTerrainCorridor(int x, int y) const
{
    return IsStartTerrainReserved(x,y) || IsPrimaryIslandReliefReserved(x,y) || islandBridgeReservations_.count({x,y}) != 0;
}

void RandomMapGenerator::PlanIslandShorePassages()
{
    if (!NeedsRequiredLandConnections()) return;
    // Two full teams already have one continent each. Pairs on an odd
    // number of slots per continent may need to cross the open sea.
    if (UsesIslandTeams() && config_.landType == RmLandType::TeamContinent
        && (startingDistribution_ != MapGenControls::StartDistribution::Pairs || config_.playerCount%4 == 0)) return;
    const int side = size_.workSide;
    const bool pave = config_.highwayDensity > 0 && pavedRoadsIndex_ >= 0 && pavedRoadEndsIndex_ >= 0;
    // A wide shore mouth also gives a timber high bridge room for its
    // bridge wall, low green apron and descent into the existing island.
    const bool wideApproaches = pave || ElevatedBridgeBankRows() > 0;
    struct Passage { bool alongX, wide; int line, first, last, a, b, length, rank; };
    std::vector<Passage> passages;
    const auto dry = [&](XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell && IsPlaceholderTile(cell) ? SourceIslandAt(at, 0) : 0;
    };
    const auto sea = [&](XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell && IsWaterTile(cell) && !SourceIslandAt(at, 0);
    };
    const int minimum = (std::min)(MainIslandMinimum(), (std::max)(240, config_.startingArea));
    const auto usableIsland = [&](int id) {
        return sourceIslandSizes_[id] >= minimum
            || std::find(primaryIslandIds_.begin(),primaryIslandIds_.end(),id) != primaryIslandIds_.end();
    };
    for (bool alongX : {true, false}) for (int line = 5; line < side-5; ++line) {
        const auto at = [&](int station, int lane) { return OnCrossing(alongX, station, line+lane); };
        int before = 0, previousStation = 0;
        for (int station = 1; station < side-1; ++station) {
            const int island = dry(at(station,0));
            if (!island || !usableIsland(island)) continue;
            bool apron = true;
            for (int lane : {-2,-1,1,2}) apron &= dry(at(station,lane)) == island;
            if (!apron) continue;
            const int length = station-previousStation-1;
            if (before && before != island && length >= 4 && length <= 43) {
                bool clear = true;
                for (int n = previousStation+1; n < station && clear; ++n) for (int lane = -2; lane <= 2; ++lane) {
                    const auto point = at(n,lane);
                    if (!sea(point) && dry(point) != before && dry(point) != island) { clear = false; break; }
                }
                if (clear) {
                    const int rank = length*16 + static_cast<int>(CoordHash(line,previousStation,config_.mapRngSeed)%55);
                    if (wideApproaches) {
                        // Prefer banks where the widened mouth has a broad
                        // connection to the existing island, before forming it.
                        int missingShoulder = 0;
                        for (int n = 0; n < 3; ++n) for (int lane = -4; lane <= 4; ++lane) {
                            missingShoulder += dry(at(previousStation-n,lane)) != before;
                            missingShoulder += dry(at(station+n,lane)) != island;
                        }
                        passages.push_back({alongX,true,line,previousStation,station,before,island,length,rank+12*missingShoulder});
                    }
                    passages.push_back({alongX,false,line,previousStation,station,before,island,length,rank});
                }
            }
            before = island;
            previousStation = station;
        }
    }
    if (wideApproaches && config_.landType == RmLandType::Archipelago) {
        // Two spans can share an approach through the same island.
        // Prefer these alignments before shaping their banks so each
        // landing has space for its real cliff wall, descent or turn.
        using Alignment = std::tuple<int,bool,int>;
        std::map<Alignment,std::array<std::vector<size_t>,2>> approaches;
        for (size_t i = 0; i < passages.size(); ++i) {
            const auto& p = passages[i];
            if (!p.wide) continue;
            approaches[{p.a,p.alongX,p.line}][0].push_back(i);
            approaches[{p.b,p.alongX,p.line}][1].push_back(i);
        }
        std::vector<uint8_t> through(passages.size());
        for (const auto& entry : approaches) {
            int island, line;
            bool alongX;
            std::tie(island,alongX,line) = entry.first;
            for (const auto i : entry.second[0]) for (const auto j : entry.second[1]) {
                const int first = passages[j].last, last = passages[i].first;
                if (last-first < 6 || last-first > 65) continue;
                bool clear = true;
                for (int station = first; station <= last && clear; ++station)
                    for (int lane = -1; lane <= 1; ++lane)
                        if (dry(OnCrossing(alongX,station,line+lane)) != island) { clear = false; break; }
                if (clear) through[i] = through[j] = 1;
            }
        }
        for (size_t i = 0; i < passages.size(); ++i)
            if (through[i]) passages[i].rank -= 112;
    }
    std::sort(passages.begin(), passages.end(), [](const Passage& a, const Passage& b) {
        if (a.wide != b.wide) return a.wide;
        return a.rank < b.rank;
    });
    Components connected;
    std::set<std::pair<int,int>> joined;
    std::vector<XY> centers;
    const int limit = static_cast<int>(sourceIslandSizes_.size()) + 1;
    // First give isolated groups a bridge option. Short cycles also give
    // island groups another route if the traced coast blocks one landing.
    const bool archipelago = config_.landType == RmLandType::Archipelago;
    const bool fullArchipelago = archipelago && config_.connectivity >= FullConnectivity;
    // Track which selected shore links survive when a drawn island is
    // reshaped. Both islands are eligible for either type of relief.
    std::map<int,Components> routesWithoutCliffIsland;
    if (fullArchipelago && globalOptions_.cliffDensity
        && primaryIslandSeeds_.size() == static_cast<size_t>(config_.playerCount)) {
        const auto order = OrderIslandStarts(primaryIslandSeeds_,FirstOfTwoTeams(SpatialStartingTeams(primaryIslandSeeds_)));
        const bool paired = order.size()%2 == 0;
        const size_t groups = paired ? order.size()/2 : order.size();
        const auto seed = PrimaryIslandReliefSeed();
        const auto track = [&](size_t orderedIndex) {
            const int id = SourceIslandAt(primaryIslandSeeds_[order[orderedIndex]],0);
            if (id) routesWithoutCliffIsland.emplace(id,Components{});
        };
        for (size_t group = 0; group < groups; ++group) {
            if (!ChoseStartingCliffs(StartingCliffRoll(group,order.size(),seed))) continue;
            track(group);
            if (paired) track(group+groups);
        }
    }
    const auto bypassesReshapedIsland = [&](const Passage& passage) {
        // A raised coast can shorten a landing or turn it into a ramp.
        // Offer a spare crossing when one such island owns every path
        // between the proposed banks. Use the same surveyed shore fit.
        for (auto& cut : routesWithoutCliffIsland) {
            if (cut.first == passage.a || cut.first == passage.b) continue;
            if (cut.second.Root(passage.a) != cut.second.Root(passage.b)) return true;
        }
        return false;
    };
    for (const bool connectGroups : {true,false}) {
        if (!connectGroups && config_.connectivity >= FullConnectivity && !fullArchipelago) break;
        for (const auto& passage : passages) {
            const auto ids = std::minmax(passage.a, passage.b);
            if (joined.count(ids) || static_cast<int>(joined.size()) >= limit) continue;
            const bool joins = connected.Root(passage.a) != connected.Root(passage.b);
            const bool bypass = !joins && !connectGroups && passage.length > 17 && bypassesReshapedIsland(passage);
            if (!joins && (connectGroups || (passage.length > (fullArchipelago ? 17 : 24) && !bypass))) continue;
            const XY center = OnCrossing(passage.alongX, (passage.first+passage.last)/2, passage.line);
            if (std::any_of(centers.begin(), centers.end(), [&](XY old) {
                return std::abs(old.first-center.first) + std::abs(old.second-center.second) < 15;
            })) continue;

            // Leave open water for the span. A broad approach needs extra
            // room beside and behind all three lanes before the shore tracer
            // claims the outer cells for native beach pieces.
            const auto shapeSeed = CoordHash(center.first,center.second,config_.mapRngSeed);
            const int desired = MapGenBridgeTiles::LowMaximumWater - (passage.wide ? 6 : 4)
                + static_cast<int>(shapeSeed % 2);
            int firstTip = 0, lastTip = 0;
            if (archipelago) {
                // A curved bank can protrude farther along one lane than
                // the survey's five-wide row. Bring the whole end to that
                // tip and check the remaining channel before tracing shore.
                for (int step = 1; step <= passage.length; ++step)
                    for (int lane = -2; lane <= 2; ++lane) {
                        const int owner = dry(OnCrossing(passage.alongX,passage.first+step,passage.line+lane));
                        if (owner == passage.a) firstTip = (std::max)(firstTip,step);
                        if (owner == passage.b) lastTip = (std::max)(lastTip,passage.length+1-step);
                    }
                if (passage.length-firstTip-lastTip < 8) continue;
            }
            const int addLand = (std::max)(firstTip+lastTip, passage.length-desired);
            const int preferred = addLand * (4+static_cast<int>((shapeSeed>>8)%3))/10;
            const int firstReach = (std::max)(firstTip,(std::min)({19,addLand-lastTip,preferred}));
            const int lastReach = addLand-firstReach;
            if (firstReach > 19 || lastReach > 21) continue;
            struct ShoreAddition { XY at; int island; };
            std::vector<ShoreAddition> additions;
            bool fits = true;
            for (int end = 0; end < 2 && fits; ++end) {
                const int reach = end ? lastReach : firstReach;
                const int direction = end ? -1 : 1;
                const int station = end ? passage.last : passage.first;
                const int island = end ? passage.b : passage.a;
                const int sideWidth = (passage.wide ? 7 : 6) + static_cast<int>((shapeSeed >> (16+end*5)) % 4);
                const int requiredHalfWidth = passage.wide ? 4 : 3;
                // Extend the same taper two rows inward so a narrow point
                // on the original coast does not pinch the route behind it.
                for (int step = passage.wide ? -2 : 1; step <= reach && fits; ++step) {
                    const double progress = reach ? static_cast<double>((std::max)(0,step))/reach : 1.0;
                    const int halfWidth = (std::max)(requiredHalfWidth,
                        static_cast<int>(sideWidth * std::sqrt(1-.79*progress*progress)));
                    for (int lane = -halfWidth; lane <= halfWidth; ++lane) {
                        const auto at = OnCrossing(passage.alongX, station+direction*step, passage.line+lane);
                        if (dry(at) == island) continue;
                        if (!sea(at)) {
                            if (std::abs(lane) <= requiredHalfWidth) { fits = false; break; }
                            continue;
                        }
                        bool nextToOther = false;
                        for (int y = -2; y <= 2; ++y) for (int x = -2; x <= 2; ++x) {
                            const int other = SourceIslandAt({at.first+x, at.second+y}, 0);
                            nextToOther |= other && other != island;
                        }
                        if (nextToOther) {
                            if (std::abs(lane) <= requiredHalfWidth) { fits = false; break; }
                            continue;
                        }
                        additions.push_back({at,island});
                    }
                }
            }
            if (!fits) continue;
            for (const auto& add : additions) {
                auto* cell = GetCellAt(add.at.first,add.at.second);
                cell->IsoTileTypeIndex = 0;
                cell->Height = 0;
                sourceIslandLabels_[add.at.first + side*add.at.second] = add.island;
            }
            joined.insert(ids);
            connected.Join(passage.a, passage.b);
            for (auto& cut : routesWithoutCliffIsland)
                if (cut.first != passage.a && cut.first != passage.b) cut.second.Join(passage.a,passage.b);
            centers.push_back(center);
            DiagLog("ISLAND-COAST islands=%d,%d center=%d,%d original=%d added=%zu wide=%d",
                passage.a, passage.b, center.first, center.second, passage.length, additions.size(), passage.wide);
            if (bypass) DiagLog("ISLAND-COAST-BYPASS islands=%d,%d",passage.a,passage.b);
        }
    }
}

std::vector<std::vector<XY>> RandomMapGenerator::IslandConnectionTargets(
    const Snapshot& scene, const WheelNetwork& routes, const StartingAreaPlan* plannedStarts) const
{
    if (!NeedsRequiredLandConnections()) return {};
    const bool full = !sourceIslandLabels_.empty() && config_.connectivity >= FullConnectivity;
    const auto& teams = plannedStarts ? plannedStarts->teams : startingTeams_;
    if (!full && teams.empty()) return {};
    std::vector<std::vector<XY>> groups(full ? 1 : *std::max_element(teams.begin(),teams.end()));
    const size_t count = plannedStarts ? plannedStarts->anchors.size() : startingPoints_.size();
    for (size_t i = 0; i < count; ++i) {
        const auto at = plannedStarts ? plannedStarts->anchors[i] : XY{startingPoints_[i].coords.X,startingPoints_[i].coords.Y};
        groups[full ? 0 : teams[i]-1].push_back(at);
    }
    if (!full) return groups;

    // Use the main wheel-accessible part of each island as its witness.
    // A tiny ledge or an artificial highway relay cannot satisfy this test.
    struct LandCell { int count = 0; XY witness{}; };
    std::vector<std::map<int,LandCell>> reach(sourceIslandSizes_.size());
    for (const auto& entry : scene.cells) {
        if (entry.second.builtIsland || entry.second.ramp || scene.shapes.count(entry.second.tile)) continue;
        const int island = SourceIslandAt(entry.first, 0);
        const int component = routes.Component(entry.first);
        if (!island || component < 0) continue;
        if (sourceIslandSizes_[island] < MainIslandMinimum()
            && std::find(primaryIslandIds_.begin(),primaryIslandIds_.end(),island) == primaryIslandIds_.end()) continue;
        auto& land = reach[island][component];
        if (!land.count++) land.witness = entry.first;
    }
    for (const auto& island : reach) {
        if (island.empty()) continue;
        const auto main = std::max_element(island.begin(), island.end(), [](const auto& a, const auto& b) {
            return a.second.count < b.second.count;
        });
        groups.front().push_back(main->second.witness);
    }
    return groups;
}

RandomMapGenerator::IslandBridgePlan RandomMapGenerator::SelectRequiredIslandBridges(
    const Snapshot& scene, bool planPaving, const StartingAreaPlan* plannedStarts)
{
    IslandBridgePlan plan;
    const auto occupied = OccupiedLandCells(scene);
    const WheelNetwork routes(scene,occupied);
    const auto groups = IslandConnectionTargets(scene,routes,plannedStarts);
    Components paths;
    const auto united = [&](const std::vector<XY>& group) {
        if (group.size() < 2) return true;
        const int first = routes.Component(group.front());
        if (first < 0) return false;
        const int root = paths.Root(first);
        return std::all_of(group.begin()+1,group.end(),[&](XY at) {
            const int component = routes.Component(at);
            return component >= 0 && paths.Root(component) == root;
        });
    };
    const auto allConnected = [&] { return std::all_of(groups.begin(),groups.end(),united); };
    if (allConnected()) {
        plan.connected = true;
        return plan;
    }
    const auto bySpan = [](const LowBridgeSite& a, const LowBridgeSite& b) {
        return std::tie(a.length,a.rank) < std::tie(b.length,b.rank);
    };
    const auto* plannedTerrain = plannedStarts ? &scene : nullptr;
    auto candidates = SurveyLowBridges(true,LowBridgeApproach::Wood,plannedTerrain,plannedStarts);
    std::sort(candidates.begin(),candidates.end(),bySpan);
    if (planPaving && config_.highwayDensity > 0 && pavedRoadsIndex_ >= 0 && pavedRoadEndsIndex_ >= 0) {
        // Keep dedicated paved approaches intact through cliff and hill
        // generation. The same spans can still take a wooden deck if a
        // complete highway route cannot be proved.
        auto paved = SurveyLowBridges(true,LowBridgeApproach::Paved,plannedTerrain,plannedStarts);
        std::sort(paved.begin(),paved.end(),bySpan);
        candidates.insert(candidates.begin(),paved.begin(),paved.end());
    }
    const auto banks = MeasureBridgeBanks(scene);
    std::vector<std::set<int>> groupIslands;
    for (const auto& group : groups) {
        if (group.size() < 2) continue;
        if (routes.Component(group.front()) < 0) continue;
        groupIslands.emplace_back();
        auto& islands = groupIslands.back();
        for (const auto at : group) islands.insert(SourceIslandAt(at));
        for (const auto& candidate : candidates) {
            if (united(group)) break;
            const auto ends = Landings(candidate);
            if (!islands.count(SourceIslandAt(ends.first)) || !islands.count(SourceIslandAt(ends.last))
                || !banks.SupportsWoodBridge(ends.first) || !banks.SupportsWoodBridge(ends.last)) continue;
            const int a = routes.Component(ends.first), b = routes.Component(ends.last);
            if (a < 0 || b < 0 || paths.Root(a) == paths.Root(b)) continue;
            if (std::any_of(plan.low.begin(),plan.low.end(),[&](const LowBridgeSite& prior) {
                return BridgeFootprintsOverlap(prior,candidate);
            })) continue;
            paths.Join(a,b);
            plan.low.push_back(candidate);
        }
    }
    plan.connected = allConnected();
    if (plan.connected || woodBridgeSetIndex_ < 0) return plan;

    // Plain links only need three flat rows. An elevated link changes
    // native cliff images, so prove its two heads, deck and wheel route.
    // Mark planned low spans with the same exclusive footprint used above.
    auto elevated = scene;
    if (plannedStarts) for (const auto& area : plannedStarts->areas) for (const auto at : area) {
        auto& cell = elevated.cells.at(at);
        cell.locked = true;
        cell.reservedSeaLane = cell.reservedLandRoute = false;
    }
    for (const auto& bridge : plan.low) {
        const auto box = LowBridgeFootprint(bridge);
        for (int x = box[0]; x <= box[2]; ++x) for (int y = box[1]; y <= box[3]; ++y) {
            const auto at = elevated.cells.find({x,y});
            if (at == elevated.cells.end()) continue;
            at->second.locked = true;
            at->second.reservedSeaLane = at->second.reservedLandRoute = false;
        }
    }
    const auto proof = Check(elevated);
    if (proof.HardErrors()) return plan;
    const auto survey = SurveyElevatedBridges(elevated,proof,false,true,plannedStarts);
    for (const auto& span : survey.layouts) {
        const auto& first = survey.sites[span.a];
        const auto& last = survey.sites[span.b];
        const auto landing = [](const ElevatedBridgeSite& site) {
            return MapGenWoodBridges::ApproachCell(MapGenWoodBridges::Heads[site.direction],site.head.x,site.head.y,0,0);
        };
        const XY a = landing(first), b = landing(last);
        const int islandA = SourceIslandAt(a), islandB = SourceIslandAt(b);
        if (!span.water || std::none_of(groupIslands.begin(),groupIslands.end(),
            [&](const std::set<int>& group) { return group.count(islandA) && group.count(islandB); })) continue;
        const int ca = routes.Component(a), cb = routes.Component(b);
        if (ca < 0 || cb < 0 || paths.Root(ca) == paths.Root(cb)
            || !banks.SupportsWoodBridge(a) || !banks.SupportsWoodBridge(b)) continue;
        Snapshot trial;
        std::set<XY> bankRoute;
        if (ProveElevatedWoodBridge(elevated,survey,span,trial,bankRoute) != WoodBridgeFit::Accepted) continue;
        const WheelNetwork stagedRoutes(trial,occupied);
        if (stagedRoutes.Component(a) < 0 || stagedRoutes.Component(a) != stagedRoutes.Component(b)) continue;

        paths.Join(ca,cb);
        const ElevatedBridgeHeads heads{{{first.head.x,first.head.y},{last.head.x,last.head.y}}};
        plan.elevated.push_back({heads,{{a,b}}});
        plan.elevatedFootprint.insert(bankRoute.begin(),bankRoute.end());
        for (const auto& entry : trial.cells) {
            const auto& previous = elevated.cells.at(entry.first);
            const auto& next = entry.second;
            if (!SameIslandSurface(previous,next) || previous.overlay != next.overlay
                || previous.locked != next.locked || previous.reservedSeaLane != next.reservedSeaLane
                || previous.reservedLandRoute != next.reservedLandRoute)
                plan.elevatedFootprint.insert(entry.first);
        }
        elevated = std::move(trial);
        plan.connected = allConnected();
        if (plan.connected) break;
    }
    return plan;
}

std::vector<uint8_t> RandomMapGenerator::ChooseIslandTeams(const Snapshot& scene, const std::vector<XY>& starts)
{
    const size_t count = starts.size();
    const auto spatial = SpatialStartingTeams(starts);
    if (spatial.empty()) return {};
    const int teamCount = *std::max_element(spatial.begin(),spatial.end());
    const size_t teamSize = count/teamCount;
    const auto banks = MeasureBridgeBanks(scene);
    const WheelNetwork routes(scene);
    std::vector<int> islands, components;
    for (const auto at : starts) {
        islands.push_back(SourceIslandAt(at));
        components.push_back(routes.Component(at));
    }
    struct Link { int firstIsland, lastIsland, firstComponent, lastComponent; };
    std::vector<Link> links;
    std::set<std::pair<int,int>> unique;
    for (const auto& candidate : SurveyLowBridges(false)) {
        const auto ends = Landings(candidate);
        const int a = SourceIslandAt(ends.first), b = SourceIslandAt(ends.last);
        const int from = routes.Component(ends.first), to = routes.Component(ends.last);
        if (a && b && from >= 0 && to >= 0 && from != to
            && banks.SupportsWoodBridge(ends.first) && banks.SupportsWoodBridge(ends.last)
            && unique.insert(std::minmax(from,to)).second) links.push_back({a,b,from,to});
    }

    std::vector<uint8_t> teams(count), best = spatial;
    int bestCost = (std::numeric_limits<int>::max)();
    const auto rate = [&] {
        int cost = 0;
        std::vector<uint8_t> ownership(sourceIslandSizes_.size());
        for (size_t i = 0; i < count; ++i) ownership[islands[i]] |= static_cast<uint8_t>(1u<<(teams[i]-1));
        for (int team = 1; team <= teamCount; ++team) {
            const unsigned bit = 1u<<(team-1);
            Components paths;
            for (const auto& link : links)
                if (ownership[link.firstIsland] & ownership[link.lastIsland] & bit)
                    paths.Join(link.firstComponent,link.lastComponent);
            int origin = -1;
            for (size_t i = 0; i < count; ++i) if (teams[i] == team) {
                if (components[i] < 0) { cost += 10000; continue; }
                if (origin < 0) origin = components[i];
                else if (paths.Root(components[i]) != paths.Root(origin)) cost += 10000;
            }
        }
        bool moved = false;
        for (size_t a = 0; a < count; ++a) for (size_t b = a+1; b < count; ++b) {
            const bool teammates = teams[a] == teams[b];
            moved |= teammates != (spatial[a] == spatial[b]);
            if (teammates) {
                cost += std::abs(starts[a].first-starts[b].first) + std::abs(starts[a].second-starts[b].second);
                if (islands[a] != islands[b]) cost += 50;
            } else if (islands[a] == islands[b]) cost += 600;
        }
        if (moved) cost += 1800;
        if (cost < bestCost) { bestCost = cost; best = teams; }
    };

    // Try each balanced partition once. The least numbered free start
    // always belongs to the next group, so renaming teams adds no trials.
    const auto assign = [&](const auto& self, unsigned free, uint8_t team) -> void {
        if (!free) { rate(); return; }
        const unsigned first = free & (~free+1u);
        for (unsigned group = free; group; group = (group-1)&free) {
            if (!(group & first)) continue;
            size_t members = 0;
            for (unsigned bits = group; bits; bits &= bits-1) ++members;
            if (members != teamSize) continue;
            for (size_t i = 0; i < count; ++i) if (group & (1u<<i)) teams[i] = team;
            self(self,free^group,team+1);
        }
    };
    assign(assign,(1u<<count)-1,1);
    return best;
}

void RandomMapGenerator::PlanIslandConnections()
{
    if (!NeedsRequiredLandConnections()) return;

    // The native island walls can already host a head. Preserve start,
    // ramp and sea reservations while letting this planner survey those walls.
    const auto scene = CaptureTerrainConnections(false);
    requiredIslandBridges_ = SelectRequiredIslandBridges(scene,true);
    islandBridgeReservations_.insert(requiredIslandBridges_.elevatedFootprint.begin(),
                                     requiredIslandBridges_.elevatedFootprint.end());
    const WheelNetwork routes(scene);
    std::map<int,std::set<XY>> approaches;
    for (const auto& group : IslandConnectionTargets(scene,routes))
        for (const auto at : group) approaches[SourceIslandAt(at)].insert(at);
    for (const auto& bridge : requiredIslandBridges_.elevated) {
        DiagLog("ISLAND-ELEVATED-PLAN from=%d,%d to=%d,%d",
            bridge.heads[0].first,bridge.heads[0].second,bridge.heads[1].first,bridge.heads[1].second);
        for (const auto landing : bridge.landings)
            approaches[SourceIslandAt(landing)].insert(landing);
    }
    for (const auto& bridge : requiredIslandBridges_.low) {
        const auto ends = Landings(bridge);
        approaches[SourceIslandAt(ends.first)].insert(ends.first);
        approaches[SourceIslandAt(ends.last)].insert(ends.last);
        // Keep the three deck lanes, two native end rows and the immediate
        // shoulders out of the relief stage. The road planner still goes
        // first and can satisfy the same connection with a paved crossing.
        for (int step = -4; step <= bridge.length+4; ++step)
            for (int lane = -2; lane <= 4; ++lane)
                islandBridgeReservations_.emplace(bridge.x+bridge.dx*step+bridge.dy*lane,
                    bridge.y+bridge.dy*step+bridge.dx*lane);
    }
    // Protect the existing approach to a starting area or a bridge from
    // the height field. Only reserve real wheel paths on each dry island;
    // the river, bridge deck and other islands keep their original grade.
    for (auto& island : approaches) {
        auto& targets = island.second;
        while (targets.size() > 1) {
            const auto origin = *targets.begin();
            targets.erase(targets.begin());
            const auto parents = LandRouteParents(scene,origin);
            for (auto next = targets.begin(); next != targets.end(); ) {
                if (!parents.count(*next)) { ++next; continue; }
                for (XY at = *next;; at = parents.at(at)) {
                    protectedLandRouteCells_.insert(at);
                    if (at == origin) break;
                }
                next = targets.erase(next);
            }
        }
    }
    for (const auto at : protectedLandRouteCells_) {
        for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
            const XY shoulder{at.first+x,at.second+y};
            if (scene.cells.count(shoulder)) islandBridgeReservations_.insert(shoulder);
        }
    }
    DiagLog("ISLAND-PLAN connectivity=%d reserved-crossings=%zu elevated=%zu connected=%d",
        config_.connectivity,requiredIslandBridges_.low.size(),requiredIslandBridges_.elevated.size(),
        requiredIslandBridges_.connected);
}

void RandomMapGenerator::PlaceRequiredIslandBridges(bool elevatedOnly)
{
    if (!NeedsRequiredLandConnections()
        || (elevatedOnly && requiredIslandBridges_.elevated.empty())) return;
    auto scene = CaptureTerrainConnections();
    WheelNetwork routes(scene, OccupiedLandCells(scene));
    const auto groups = IslandConnectionTargets(scene,routes);
    const auto needsBridges = [&] {
        return std::any_of(groups.begin(),groups.end(),[&](const std::vector<XY>& group) {
            if (group.size() < 2) return false;
            const int first = routes.Component(group.front());
            return first < 0 || std::any_of(group.begin()+1,group.end(),[&](XY at) { return routes.Component(at) != first; });
        });
    };
    if (!needsBridges()) return;
    const auto place = [&](const std::vector<LowBridgeSite>& sites) {
        for (const auto& bridge : sites) {
            const auto ends = Landings(bridge);
            const int first = routes.Component(ends.first), last = routes.Component(ends.last);
            if (first < 0 || last < 0 || first == last) continue;
            if (!TryPlaceLowBridge(bridge,true)) {
                DiagLog("ISLAND-BRIDGE landing changed from=%d,%d to=%d,%d",
                    ends.first.first,ends.first.second,ends.last.first,ends.last.second);
                continue;
            }
            DiagLog("ISLAND-BRIDGE built from=%d,%d to=%d,%d",ends.first.first,ends.first.second,ends.last.first,ends.last.second);
            scene = CaptureTerrainConnections();
            routes = WheelNetwork(scene, OccupiedLandCells(scene));
            if (!needsBridges()) break;
        }
    };
    const auto buildElevated = [&](const IslandBridgePlan& plan) {
        for (const auto& bridge : plan.elevated) {
            const int first = routes.Component(bridge.landings[0]), last = routes.Component(bridge.landings[1]);
            if (first < 0 || last < 0 || first == last) continue;
            const size_t before = placedBridges_.size();
            PlaceHighWoodBridges(false,false,&bridge.heads,true);
            if (placedBridges_.size() == before) continue;
            scene = CaptureTerrainConnections();
            routes = WheelNetwork(scene,OccupiedLandCells(scene));
            if (!needsBridges()) break;
        }
    };
    if (elevatedOnly) {
        buildElevated(requiredIslandBridges_);
        return;
    }
    if (needsBridges()) place(requiredIslandBridges_.low);
    if (needsBridges()) {
        const auto plan = SelectRequiredIslandBridges(scene);
        buildElevated(plan);
        if (needsBridges()) place(plan.low);
    }
}

void RandomMapGenerator::AuditIslandConnections(const Snapshot& scene, std::vector<Issue>& issues) const
{
    if ((sourceIslandLabels_.empty() && !NeedsTeamConnections()) || config_.editorSelection[0]) return;
    const WheelNetwork routes(scene, OccupiedLandCells(scene));
    const auto groups = IslandConnectionTargets(scene,routes);
    for (size_t i = 0; i < groups.size(); ++i) {
        const auto& group = groups[i];
        if (group.size() < 2) continue;
        const auto start = group.front();
        const int component = routes.Component(start);
        for (const auto at : group) {
            const int target = routes.Component(at);
            if (component >= 0 && target == component) continue;
            issues.push_back({sourceIslandLabels_.empty() ? "starting_team_link_missing" : "island_link_missing",
                at.first,at.second,-1,-1,component,target});
        }
        DiagLog("ISLAND-AUDIT team=%zu targets=%zu component=%d",i,group.size(),component);
    }
    for (const auto& start : startingPoints_) {
        const XY at{start.coords.X,start.coords.Y};
        DiagLog("ISLAND-START at=%d,%d source=%d component=%d",at.first,at.second,SourceIslandAt(at),routes.Component(at));
    }
    if (sourceIslandLabels_.empty() || config_.connectivity >= FullConnectivity) return;
    std::map<int, std::map<int,XY>> land;
    for (const auto& entry : scene.cells) {
        if (entry.second.builtIsland || scene.shapes.count(entry.second.tile)) continue;
        const int component = routes.Component(entry.first);
        const int island = SourceIslandAt(entry.first,0);
        if (component >= 0 && island) land[component].emplace(island,entry.first);
    }
    for (const auto& component : land) {
        const auto& islands = component.second;
        if (islands.size() < 2) continue;
        if (UsesIslandTeams() && !islandTeamMasks_.empty()) {
            // A mixed mainland can carry two teams on the same wheel
            // component. Every inter-island link still needs a shared team.
            unsigned linked = islandTeamMasks_[islands.begin()->first], before;
            do {
                before = linked;
                for (const auto& island : islands) {
                    const unsigned teams = islandTeamMasks_[island.first];
                    if (teams & linked) linked |= teams;
                }
            } while (linked != before);
            if (std::all_of(islands.begin(),islands.end(),[&](const auto& at) {
                return (islandTeamMasks_[at.first] & linked) != 0;
            })) continue;
        }
        const auto at = islands.rbegin()->second;
        for (const auto& original : islands)
            DiagLog("ISLAND-FORBIDDEN source=%d area=%d witness=%d,%d",original.first,
                sourceIslandSizes_[original.first],original.second.first,original.second.second);
        issues.push_back({"island_link_forbidden",at.first,at.second,-1,-1,1,static_cast<int>(islands.size())});
    }
}
