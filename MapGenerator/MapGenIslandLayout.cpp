#include "pch.h"
#include "MapGen.h"
#include "MapGenContourPath.h"
#include "MapGenLandformOutline.h"
#include "MapGenTiming.h"
#include "MapGenWoodBridges.h"

#include <algorithm>
#include <cmath>
#include <fstream>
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

    int IslandCoastRoom(int width, int height)
    {
        return std::clamp((std::min)(width,height)/12,4,12);
    }

    using BankPoint = std::pair<double,double>;
    using BankSamples = std::array<BankPoint,17>;
    struct BankCircle {
        BankPoint center{};
        double radius = 0, error = 0, turn = 0;
    };

    BankCircle FitBankCircle(const BankSamples& bank)
    {
        BankPoint mean{};
        for (const auto& p : bank) {
            mean.first += p.first;
            mean.second += p.second;
        }
        mean.first /= bank.size();
        mean.second /= bank.size();
        double xx = 0, xy = 0, yy = 0, xr = 0, yr = 0;
        for (const auto& p : bank) {
            const double x = p.first-mean.first, y = p.second-mean.second, r = x*x+y*y;
            xx += x*x;
            xy += x*y;
            yy += y*y;
            xr += x*r;
            yr += y*r;
        }
        const double determinant = xx*yy-xy*xy;
        if (determinant < .001) return {};
        const double cx = (xr*yy-yr*xy)/(2*determinant), cy = (yr*xx-xr*xy)/(2*determinant);
        BankCircle fit;
        fit.center = {cx+mean.first,cy+mean.second};
        fit.radius = std::sqrt((xx+yy)/bank.size()+cx*cx+cy*cy);
        BankPoint previous{bank.front().first-fit.center.first,bank.front().second-fit.center.second};
        for (const auto& p : bank) {
            const BankPoint at{p.first-fit.center.first,p.second-fit.center.second};
            const double residual = std::hypot(at.first,at.second)-fit.radius;
            fit.error += residual*residual;
            fit.turn += std::atan2(previous.first*at.second-previous.second*at.first,
                previous.first*at.first+previous.second*at.second);
            previous = at;
        }
        fit.error = std::sqrt(fit.error/bank.size());
        return fit;
    }

    template<class Noise>
    IslandRim MakeIslandRim(int width, int height, uint32_t seed, const Noise& noise, int setback = 0)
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
                profile[at] = 4+setback+depth*(.74f+(broad+.45f*middle)/250);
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

bool RandomMapGenerator::GrowArchipelagoMasses(const MapRectTag& visible, const std::vector<MapRectTag>& seedAreas,
    unsigned layoutAttempt, uint16_t previousConflict, uint16_t& conflict)
{
    if (seedAreas.empty() || seedAreas.size() > MapGenControls::MaximumPlayers) return false;

    constexpr double Pi = 3.14159265358979323846;
    const int side = size_.workSide;
    // Both shores need the same room for their native images at every
    // connectivity level. The bridge planner can choose local approaches.
    constexpr int SeaWidth = 8;
    constexpr int EdgeInset = kPrimaryIslandEdgeLimit;
    const int coastRoom = IslandCoastRoom(visible.Width,visible.Height);
    const auto index = [side](XY at) { return at.first + side*at.second; };
    const auto margin = [&](XY at) { return PrimaryIslandEdgeDistance(at); };
    const auto layoutSeed = CoordHash(visible.Width,visible.Height,config_.mapRngSeed ^ 0xAA457u);
    // Where island fronts run out of room, their actual growth limit becomes
    // the bank. Shape that limit as well as the preference for open space.
    std::array<std::vector<int>,4> bankInsets;
    for (size_t edge = 0; edge < bankInsets.size(); ++edge) {
        const int length = 2*(edge < 2 ? visible.Height : visible.Width);
        const int span = std::clamp(length/7,26,54);
        const auto salt = CoordHash(static_cast<int>(edge),length,layoutSeed ^ 0xB43A5u);
        auto& insets = bankInsets[edge];
        insets.reserve(length+1);
        for (int station = 0; station <= length; ++station) {
            const int broad = TerrainWaveNoise(station,0,span,salt,config_.WaterWaveProfile());
            const int turn = TerrainWaveNoise(station,0,span/2,salt ^ 0x8197u,config_.WaterWaveProfile());
            const int depth = std::clamp(156+2*broad+turn,0,390);
            insets.push_back(EdgeInset+(coastRoom*depth+120)/240);
        }
    }
    const auto bankFits = [&](XY at) {
        const auto [u,v] = ProjectPrimaryIslandCell(at);
        const int right = 2*visible.Width-u, bottom = 2*visible.Height-v;
        if ((std::min)({u,right,v,bottom}) <= EdgeInset) return false;
        return u > bankInsets[0][v] && right > bankInsets[1][v]
            && v > bankInsets[2][u] && bottom > bankInsets[3][u];
    };
    std::vector<XY> centers;
    for (const auto& rect : seedAreas) {
        const int u = rect.X+rect.Width/2, v = rect.Y+rect.Height/2;
        centers.emplace_back(u+v+1,size_.mapWidth+v-u);
    }

    // Reserve enough land to fit a base once the shore images take up its
    // edge. Check the complete cores against the sea lane before growing
    // any islands, so an early cape cannot take a later player's land.
    const auto coreMargin = [](int radius) {
        return static_cast<int>(std::ceil(std::sqrt(2.0)*radius))+EdgeInset;
    };
    const auto coreFits = [&](size_t id, XY at, int radius, const std::vector<int>* radii = nullptr) {
        if (margin(at) <= coreMargin(radius)) return false;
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
    const auto allCoresFit = [&](int radius) {
        for (size_t id = 0; id < centers.size(); ++id)
            if (!coreFits(id,centers[id],radius)) return false;
        return true;
    };
    const int minimumRadius = baseRadius+2;
    int coreRadius = baseRadius+4;
    while (coreRadius > minimumRadius && !allCoresFit(coreRadius)) --coreRadius;
    if (!allCoresFit(coreRadius)) {
        // A seed rectangle can put its center too close to the playable edge.
        // Move it to the nearest legal projected row or column and recheck
        // spacing between all the cores before growing any coast.
        const int inset = coreMargin(coreRadius)/2+1;
        if (2*inset > (std::min)(visible.Width,visible.Height)) return false;
        for (auto& center : centers) {
            const auto [u,v] = ProjectPrimaryIslandCell(center);
            const int shiftU = std::clamp(u/2,inset,visible.Width-inset)-u/2;
            const int shiftV = std::clamp(v/2,inset,visible.Height-inset)-v/2;
            center.first += shiftU+shiftV;
            center.second += shiftV-shiftU;
        }
        if (!allCoresFit(coreRadius)) return false;
    }

    const auto targets = MatchStartingTargets(centers);
    const size_t first = layoutSeed % centers.size();
    const int preferredCoreMargin = coreMargin(coreRadius)+coastRoom;
    const double channelSpacing = .94*std::sqrt(static_cast<double>(primaryIslandFootprint_.visibleCells)/centers.size());
    const size_t passes = previousConflict ? 3 : 1;
    for (size_t n = 0; n < passes*centers.size(); ++n) {
        const size_t id = (first+n) % centers.size();
        const auto origin = centers[id];
        const int shiftU = (std::min)(17,seedAreas[id].Width/(targets.empty() ? 3 : 2));
        const int shiftV = (std::min)(19,seedAreas[id].Height/(targets.empty() ? 3 : 2));
        const auto loss = [&](XY at) {
            const int lostRoom = (std::max)(0,preferredCoreMargin-margin(at));
            double cost = 12.0*lostRoom*lostRoom;
            if (previousConflict & (1u<<id)) {
                for (size_t peer = 0; peer < centers.size(); ++peer) {
                    if (peer == id) continue;
                    const auto [x,y] = centers[peer];
                    const double shortage = channelSpacing-std::hypot(at.first-x,at.second-y);
                    if (shortage > 0) cost += (6.0+3*layoutAttempt)*shortage*shortage;
                }
            }
            if (targets.empty()) return cost;
            const int dx = at.first-targets[id].first, dy = at.second-targets[id].second;
            return dx*dx+dy*dy+cost;
        };
        double best = loss(origin);
        if (!targets.empty()) {
            // Follow the target while leaving space for the coast around the core.
            const auto target = targets[id];
            for (int weight = 8; weight > 0; --weight) {
                const XY candidate{origin.first+(target.first-origin.first)*weight/8,
                    origin.second+(target.second-origin.second)*weight/8};
                const double cost = loss(candidate);
                if (cost >= best || !coreFits(id,candidate,coreRadius)) continue;
                centers[id] = candidate;
                best = cost;
            }
        }
        for (int attempt = 0; attempt < 24; ++attempt) {
            const auto hash = CoordHash(static_cast<int>(id),attempt,layoutSeed ^ (0xB1225u*layoutAttempt));
            const int u = static_cast<int>(hash % (2*shiftU+1))-shiftU;
            const int v = static_cast<int>((hash>>16) % (2*shiftV+1))-shiftV;
            const XY candidate{origin.first+u+v,origin.second-u+v};
            const double cost = loss(candidate);
            if (cost > best || (!targets.empty() && cost == best) || !coreFits(id,candidate,coreRadius)) continue;
            centers[id] = candidate;
            if (targets.empty() && cost == 0) break;
            best = cost;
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
#if RMG_DEV
        int rejectedPeer = 0, rejectedMinimumLane = 0;
#endif
    };
    std::vector<Mass> masses;
    masses.reserve(centers.size());
    std::vector<int> weights, coreAreas;
    for (size_t id = 0; id < centers.size(); ++id) {
        const auto& room = seedAreas[id];
        // Preserve independent island sizes inside the common footprint.
        const double variation = .90+.20*rng_.Unit();
        weights.push_back((std::max)(1,static_cast<int>(room.Width*room.Height*variation)));
        const int core = coreRadii[id];
        int cells = 0;
        for (int y = -core; y <= core; ++y)
            cells += 2*static_cast<int>(std::sqrt(core*core-y*y))+1;
        coreAreas.push_back(cells);
    }
    const int landLimit = primaryIslandFootprint_.MaximumCells();
    if (std::accumulate(coreAreas.begin(),coreAreas.end(),0) > landLimit) return false;
    auto coreRoom = coreAreas;
    for (size_t id = 0; id < coreRoom.size(); ++id) coreRoom[id] += 8*coreRadii[id]+24;
    auto landBudgets = AllocatePrimaryIslandLand(weights,
        std::accumulate(coreRoom.begin(),coreRoom.end(),0) <= landLimit ? coreRoom : coreAreas);
    // Spread the land budget within a pair before growing either coast.
    // The seed rectangles can have very unequal areas. Keep some of the
    // initial difference so each island still grows into its own room.
    if (paired) {
        const size_t half = order.size()/2;
        for (size_t i = 0; i < half; ++i) {
            const size_t firstIsland = order[i], lastIsland = order[i+half];
            auto& a = landBudgets[firstIsland];
            auto& b = landBudgets[lastIsland];
            if ((std::max)(a,b)*4 <= (std::min)(a,b)*5) continue;
            const int transfer = std::clamp((a-b)/4,coreAreas[lastIsland]-b,a-coreAreas[firstIsland]);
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
#if RMG_DEV
    std::vector<uint16_t> minimumLane(reserved.size());
#endif
    const auto fits = [&](Mass& mass, XY at, [[maybe_unused]] bool countRejection = false) {
        for (const auto delta : growthFootprint) {
            const XY p{at.first+delta.first,at.second+delta.second};
            if (!bankFits(p) || !GetCellAt(p.first,p.second)) return false;
            const auto key = index(p);
            if (!(reserved[key] & ~mass.bit)) continue;
#if RMG_DEV
            if (countRejection) {
                ++mass.rejectedPeer;
                mass.rejectedMinimumLane += (minimumLane[key] & ~mass.bit) != 0;
            }
#endif
            return false;
        }
        return true;
    };
    const auto claim = [&](Mass& mass, XY at, int extraSea) {
        auto* cell = GetCellAt(at.first,at.second);
        if (IsPlaceholderTile(cell)) return;
        cell->IsoTileTypeIndex = 0;
        ++mass.area;
        ++primaryIslandFootprint_.cells;
        const auto mark = [&](const auto& footprint, auto& mask) {
            for (const auto delta : footprint) {
                const XY p{at.first+delta.first,at.second+delta.second};
                if (p.first >= 0 && p.first < side && p.second >= 0 && p.second < side)
                    mask[index(p)] |= mass.bit;
            }
        };
        mark(halos[extraSea],reserved);
        mark(shoreWidth,shoreFootings);
#if RMG_DEV
        mark(halos.front(),minimumLane);
#endif
    };
    // The cores reserve room for starts, independently of the coast profile.
    const auto visitDisc = [](XY center, int radius, const auto& visit) {
        for (int y = -radius; y <= radius; ++y)
            for (int x = -radius; x <= radius; ++x)
                if (x*x+y*y <= radius*radius) visit(XY{center.first+x,center.second+y});
    };
    for (size_t id = 0; id < masses.size(); ++id)
        visitDisc(centers[id],coreRadii[id],[&](XY at) { claim(masses[id],at,0); });

    // Estimate the room a front can claim without spending its entire bank
    // along an adjacent island. The room survey guides budgets only; the
    // growing fronts still use their native shapes and real reservations.
    std::vector<int> coastRoomByIsland = coreAreas, contested(masses.size());
    CellIterator roomSurvey;
    roomSurvey.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = roomSurvey.Next()) {
        if (IsPlaceholderTile(cell)) continue;
        const XY at{cell->MapCoords&0xffff,static_cast<int>(static_cast<uint32_t>(cell->MapCoords)>>16)};
        if (!bankFits(at)) continue;
        size_t owner = masses.size();
        double nearest = 1e6, next = 1e6;
        for (size_t id = 0; id < masses.size(); ++id) {
            const auto& mass = masses[id];
            if (std::abs(at.first-mass.profileCenter.first) > mass.radius
                || std::abs(at.second-mass.profileCenter.second) > mass.radius) continue;
            const double distance = std::hypot(at.first-centers[id].first,at.second-centers[id].second)-coreRadii[id];
            if (distance < nearest) {
                next = nearest;
                nearest = distance;
                owner = id;
            } else if (distance < next) next = distance;
        }
        if (owner == masses.size()) continue;
        if (next-nearest < SeaWidth) { ++contested[owner]; continue; }
        if (fits(masses[owner],at)) ++coastRoomByIsland[owner];
    }

    const auto& coreFloor = std::accumulate(coreRoom.begin(),coreRoom.end(),0) <= landLimit ? coreRoom : coreAreas;
    const int cores = std::accumulate(coreFloor.begin(),coreFloor.end(),0);
    std::vector<int> extraRoom(masses.size());
    for (size_t id = 0; id < masses.size(); ++id)
        extraRoom[id] = (std::max)(0,coastRoomByIsland[id]-coreFloor[id]);
    const int available = std::accumulate(extraRoom.begin(),extraRoom.end(),0);
    const int wanted = std::clamp(primaryIslandFootprint_.targetCells,cores,landLimit);
    const int surveyedLand = (std::min)(wanted,cores+available);
    if (surveyedLand >= primaryIslandFootprint_.MinimumCells() && available > 0) {
        int prefix = 0, assigned = 0;
        for (size_t id = 0; id < masses.size(); ++id) {
            prefix += extraRoom[id];
            const int through = static_cast<int>(static_cast<int64_t>(prefix)*(surveyedLand-cores)/available);
            masses[id].budget = coreFloor[id]+through-assigned;
            assigned = through;
        }
    }

    const auto rim = MakeIslandRim(2*visible.Width,2*visible.Height,layoutSeed,ShapeNoise,EdgeInset+coastRoom);
    const auto offer = [&](Mass& mass, XY at) {
        const int edge = margin(at);
        if (edge <= ShoreInset+EdgeInset) return;
        const int dx = at.first-mass.profileCenter.first, dy = at.second-mass.profileCenter.second;
        // Let a blocked front spend its budget on a shoulder or a headland
        // elsewhere in the same profile. A hard circular search bound can
        // become the visible shore when neighbouring islands claim land.
        if (std::abs(dx) > mass.radius || std::abs(dy) > mass.radius) return;
        const int distance = dx*dx+dy*dy, limit = mass.radius*mass.radius;
        const int r = mass.radius+1, slot = dx+r+(dy+r)*(2*r+1);
        if (mass.offered[slot]) return;
        mass.offered[slot] = 1;
        if (!fits(mass,at,true)) return;
        const auto uv = ProjectPrimaryIslandCell(at);
        const float rank = mass.profile[slot] + .4f*distance/limit + rim.Pressure(uv.first,uv.second);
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
                if (!fits(mass,at,true)) continue;
                const int remaining = landLimit-primaryIslandFootprint_.cells;
                if (remaining < static_cast<int>(growthFootprint.size())
                    && std::count_if(growthFootprint.begin(),growthFootprint.end(),[&](XY delta) {
                        return !IsPlaceholderTile(GetCellAt(at.first+delta.first,at.second+delta.second));
                    }) > remaining) continue;
                // Vary the clearance along a cape so an opposing island
                // cannot follow a long, constant offset of this coast.
                const int noise = TerrainWaveNoise(at.first,at.second,22,layoutSeed ^ 0xB2A61u,config_.WaterWaveProfile());
                const int extraSea = (std::min)(3,(16+(std::max)(0,noise))/32);
                for (const auto delta : growthFootprint)
                    claim(mass,{at.first+delta.first,at.second+delta.second},extraSea);
                expand(mass,at);
                grew = true;
                break;
            }
        }
    } while (grew && primaryIslandFootprint_.cells < landLimit);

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
                if (!ground || !bankFits(cell) || margin(cell) <= ShoreInset+EdgeInset || (reserved[index(cell)] & ~mass.bit)) {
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
        if (added && added <= landLimit-primaryIslandFootprint_.cells) {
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
        if (!bankFits(at)) continue;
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
        if ((std::max)(high.first-low.first,high.second-low.second) < 2*ShoreInset
            || static_cast<int>(inlet.size()) > landLimit-primaryIslandFootprint_.cells) continue;
        const auto owner = std::find_if(masses.begin(),masses.end(),[&](const Mass& mass) { return mass.bit == bit; });
        for (const auto at : inlet) claim(*owner,at,0);
        closedCells += inlet.size();
    }
    if (closedCells) DiagLog("ARCHIPELAGO closed narrow inlets=%zu",closedCells);

    // A sea reservation is the minimum width of a route. When two growing
    // banks reach it together, one can still copy the other for a long run.
    // Read that contact on the completed land draft, before shores and routes.
    std::vector<uint16_t> owner(reserved.size());
    std::vector<std::set<XY>> land(masses.size());
    cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = cells.Next()) {
        if (!IsPlaceholderTile(cell)) continue;
        const XY at{cell->MapCoords&0xffff,static_cast<int>(static_cast<uint32_t>(cell->MapCoords)>>16)};
        const auto bit = shoreFootings[index(at)];
        const auto mass = std::find_if(masses.begin(),masses.end(),[bit](const Mass& m) { return m.bit == bit; });
        if (mass == masses.end()) continue;
        owner[index(at)] = bit;
        land[mass-masses.begin()].insert(at);
    }
    const auto step = [](XY p,XY d) { return XY{p.first+d.first,p.second+d.second}; };
    const auto belongs = [&](XY p,uint16_t bit) {
        return p.first >= 0 && p.second >= 0 && p.first < side && p.second < side && owner[index(p)] == bit;
    };
    const auto squaredLength = [](XY p) { return p.first*p.first+p.second*p.second; };
    const int contactReach = SeaWidth+5;
    std::vector<XY> offsets;
    visitDisc({0,0},contactReach,[&](XY d) { if (d != XY{}) offsets.push_back(d); });
    std::sort(offsets.begin(),offsets.end(),[&](XY a,XY b) { return squaredLength(a) < squaredLength(b); });
    struct FacingCell { XY bank{}, opposite{}; uint16_t peer = 0; int distanceSquared = 0; };
    const auto facing = [&](XY bank,uint16_t bit) -> FacingCell {
        for (const auto d : offsets) {
            const auto p = step(bank,d);
            if (p.first < 0 || p.second < 0 || p.first >= side || p.second >= side) continue;
            const auto peer = owner[index(p)];
            if (peer && peer != bit) return {bank,p,peer,squaredLength(d)};
        }
        return {bank};
    };
    struct BankRun { size_t island; uint16_t peer; double bend; std::vector<FacingCell> cells; };
    const auto traceBanks = [&] {
        std::vector<BankRun> runs;
        for (size_t id = 0; id < land.size(); ++id) {
            const auto outline = MapGenContours::OutsideRim(land[id]);
            std::vector<FacingCell> contacts;
            for (size_t n = 0; n < outline.size(); ++n) {
                const auto a = outline[n], b = outline[(n+1)%outline.size()];
                const XY bank{(std::min)(a.first,b.first)-(b.second > a.second),
                    (std::min)(a.second,b.second)-(b.first < a.first)};
                auto contact = facing(bank,masses[id].bit);
                if (contact.distanceSquared > (SeaWidth+3)*(SeaWidth+3)) contact.peer = 0;
                contacts.push_back(contact);
            }
            if (contacts.empty()) continue;
            size_t start = 0;
            while (start+1 < contacts.size() && contacts[start].peer == contacts.back().peer) ++start;
            for (size_t n = 0; n < contacts.size();) {
                const auto peer = contacts[(start+n)%contacts.size()].peer;
                size_t end = n+1;
                while (end < contacts.size() && contacts[(start+end)%contacts.size()].peer == peer) ++end;
                if (peer && end-n >= 8*SeaWidth) {
                    BankRun run{id,peer,0,{}};
                    std::vector<int> distances;
                    for (size_t at = n; at < end; ++at) {
                        const auto& sample = contacts[(start+at)%contacts.size()];
                        run.cells.push_back(sample);
                        distances.push_back(sample.distanceSquared);
                    }
                    std::sort(distances.begin(),distances.end());
                    if (std::sqrt(distances[distances.size()*9/10])-std::sqrt(distances[distances.size()/10]) <= 4.0) {
                        const auto heading = [&](size_t begin,size_t finish) {
                            const auto p = run.cells[(run.cells.size()-1)*begin/100].bank;
                            const auto q = run.cells[(run.cells.size()-1)*finish/100].bank;
                            return XY{q.first-p.first,q.second-p.second};
                        };
                        const auto first = heading(10,28), last = heading(72,90);
                        const int cross = first.first*last.second-first.second*last.first;
                        const int dot = first.first*last.first+first.second*last.second;
                        run.bend = std::atan2(std::abs(cross),dot);
                        runs.push_back(std::move(run));
                    }
                }
                n = end;
            }
        }
        return runs;
    };
    auto draftBanks = traceBanks();
    std::vector<uint16_t> matchedBanks(masses.size());
    for (const auto& run : draftBanks) {
        // Both sampled contours must turn around essentially the same
        // point, with their spacing explained by the two fitted radii.
        constexpr int sampleCount = std::tuple_size<BankSamples>::value;
        const auto peer = std::find_if(masses.begin(),masses.end(),[&](const Mass& mass) { return mass.bit == run.peer; });
        const size_t peerId = peer-masses.begin();
        if (matchedBanks[run.island] & run.peer) continue;
        bool matched = false;
        for (const size_t span : {64,80,96,112,128}) {
            if (span+5 > run.cells.size()) break;
            for (size_t start = 2; start+span+2 < run.cells.size(); start += 4) {
                BankSamples bank{}, other{};
                std::array<double,sampleCount> gaps{};
                for (int station = 0; station < sampleCount; ++station) {
                    const size_t at = start+span*station/(sampleCount-1);
                    for (int d = -2; d <= 2; ++d) {
                        const auto& sample = run.cells[at+d];
                        bank[station].first += .2*sample.bank.first;
                        bank[station].second += .2*sample.bank.second;
                        other[station].first += .2*sample.opposite.first;
                        other[station].second += .2*sample.opposite.second;
                    }
                    gaps[station] = std::hypot(bank[station].first-other[station].first,
                        bank[station].second-other[station].second);
                }
                std::sort(gaps.begin(),gaps.end());
                if (gaps[sampleCount-2]-gaps[1] > 3.6) continue;
                const auto a = FitBankCircle(bank), b = FitBankCircle(other);
                if (a.error > 1.25 || b.error > 1.25 || a.turn*b.turn <= 0
                    || (std::min)(std::abs(a.turn),std::abs(b.turn)) < Pi*55/180
                    || std::abs(a.turn-b.turn) > Pi/6) continue;
                if (std::hypot(a.center.first-b.center.first,a.center.second-b.center.second) > 2.5
                    || std::abs(std::abs(a.radius-b.radius)-gaps[sampleCount/2]) > 2) continue;
                const auto at = run.cells[start+span/2].bank;
                DiagLog("ARCHIPELAGO-FACING banks=%zu,%zu at=%d,%d span=%zu fit=%.2f,%.2f gap=%.1f",
                    run.island,peerId,at.first,at.second,span,a.error,b.error,gaps[sampleCount/2]);
                matchedBanks[run.island] |= run.peer;
                matchedBanks[peerId] |= masses[run.island].bit;
                matched = true;
                break;
            }
            if (matched) break;
        }
    }

    const auto flood = [&](std::vector<XY>& queue,const auto& take) {
        for (size_t n = 0; n < queue.size(); ++n) for (const auto d : Neighbors) {
            const auto next = step(queue[n],d);
            if (take(next)) queue.push_back(next);
        }
    };
    std::vector<uint8_t> reached(owner.size());
    std::vector<uint8_t> neckFloor(owner.size());
    bool changedBanks = false;
    const auto carve = [&](size_t id,const std::vector<XY>& cut,int keep,bool retainGrowthRoom = true) {
        auto& mass = masses[id];
        const int count = static_cast<int>(cut.size());
        const int minimum = retainGrowthRoom ? coreFloor[id] : coreAreas[id];
        if (count < SeaWidth || count > mass.area/4 || mass.area-count < minimum
            || primaryIslandFootprint_.cells-count < primaryIslandFootprint_.MinimumCells()) return false;
        const auto center = centers[id];
        if (std::any_of(cut.begin(),cut.end(),[&](XY p) {
                return neckFloor[index(p)] || squaredLength({p.first-center.first,p.second-center.second}) <= keep*keep;
            })) return false;
        for (const auto p : cut) owner[index(p)] = 0;
        std::fill(reached.begin(),reached.end(),0);
        std::vector<XY> attached{center};
        reached[index(center)] = 1;
        flood(attached,[&](XY p) { return belongs(p,mass.bit) && !std::exchange(reached[index(p)],1); });
        if (static_cast<int>(attached.size()) != mass.area-count) {
            for (const auto p : cut) owner[index(p)] = mass.bit;
            return false;
        }
        for (const auto p : cut) {
            GetCellAt(p.first,p.second)->IsoTileTypeIndex = WaterFillTile();
            land[id].erase(p);
        }
        mass.area -= count;
        primaryIslandFootprint_.cells -= count;
        changedBanks = true;
        return true;
    };

    // A shore image can leave a large limb with just a ribbon of dry land
    // between it and the body. Trace wide land from each starting core and
    // only trim isolated limbs where they crowd another island's bank.
    const int neck = ShoreInset+1;
    const auto neckWidth = diamond(neck);
    std::vector<uint8_t> support(owner.size());
    std::vector<int> previous(owner.size());
    bool widenedNeck = false;
    const auto hasShoulders = [&](XY p,uint16_t bit,const std::vector<XY>& footprint) {
        return belongs(p,bit) && std::all_of(footprint.begin(),footprint.end(),[&](XY d) { return belongs(step(p,d),bit); });
    };
    for (size_t id = 0; id < land.size(); ++id) {
        const auto bit = masses[id].bit;
        if (masses[id].area <= coreFloor[id]+SeaWidth*SeaWidth) continue;
        std::fill(support.begin(),support.end(),0);
        std::vector<XY> wide{centers[id]};
        support[index(centers[id])] = 1;
        flood(wide,[&](XY p) {
            if (!hasShoulders(p,bit,neckWidth) || support[index(p)]) return false;
            support[index(p)] = 1;
            return true;
        });
        const auto broad = wide.size();
        for (int depth = 0, from = 0; depth < neck; ++depth) {
            const int to = static_cast<int>(wide.size());
            for (; from < to; ++from) for (const auto d : Neighbors) {
                const auto p = step(wide[from],d);
                if (belongs(p,bit) && !std::exchange(support[index(p)],1)) wide.push_back(p);
            }
        }
        std::vector<XY> cut;
        uint16_t limbPeers = 0;
        for (const auto seed : land[id]) {
            if (std::exchange(support[index(seed)],1)) continue;
            std::vector<XY> limb{seed};
            flood(limb,[&](XY p) { return belongs(p,bit) && !std::exchange(support[index(p)],1); });
            if (limb.size() < static_cast<size_t>(SeaWidth*SeaWidth) || limb.size() <= cut.size()) continue;
            int boundary = 0, crowded = 0;
            uint16_t nearby = 0;
            for (const auto p : limb) {
                if (std::all_of(std::begin(Neighbors),std::end(Neighbors),[&](XY d) { return belongs(step(p,d),bit); })) continue;
                ++boundary;
                const auto peer = facing(p,bit).peer;
                crowded += peer != 0;
                nearby |= peer;
            }
            if (crowded >= SeaWidth*2 && crowded*3 >= boundary) {
                limbPeers = nearby;
                cut = std::move(limb);
            }
        }
        // Follow the existing connection into the separated limb. Add only
        // the shoulders that fit the original sea reservations, and prove
        // that the widened neck still connects after a deeper shore inset.
        if (!cut.empty()) {
            std::fill(previous.begin(),previous.end(),-2);
            for (const auto p : cut)
                if (hasShoulders(p,bit,neckWidth)) previous[index(p)] = -3;
            wide.resize(broad);
            for (const auto p : wide) previous[index(p)] = -1;
            int goal = -1;
            for (size_t n = 0; n < wide.size() && goal < 0; ++n) for (const auto d : Neighbors) {
                const auto p = step(wide[n],d);
                if (!belongs(p,bit)) continue;
                auto& parent = previous[index(p)];
                if (parent >= -1) continue;
                if (parent == -3) goal = index(p);
                parent = index(wide[n]);
                wide.push_back(p);
            }
            if (goal >= 0) {
                std::vector<XY> spine;
                for (int p = goal; p >= 0; p = previous[p]) spine.emplace_back(p%side,p/side);
                const auto peers = matchedBanks[id];
                const bool wrapsSeveralIslands = (peers & (peers-1)) != 0;
                const bool lostRoom = coastRoomByIsland[id]*5 < landBudgets[id]*3
                    && contested[id] >= SeaWidth*SeaWidth;
                if ((limbPeers & peers) && (wrapsSeveralIslands || lostRoom)
                    && spine.size() >= 2*neck+2) {
                    // This is a distinct piece of land connected only by
                    // a long narrow neck against a matching bank. Try a
                    // different raw layout while the whole draft is disposable.
                    conflict = bit | peers;
                    DiagLog("ARCHIPELAGO-REJECT attempt=%u center=%d,%d neck=%zu limb=%zu peers=%x land=%d",
                        layoutAttempt,centers[id].first,centers[id].second,spine.size(),cut.size(),peers,
                        primaryIslandFootprint_.cells);
                    return false;
                }
                const auto shoulders = diamond(neck+3);
                std::vector<XY> raised;
                for (const auto p : spine) for (const auto d : shoulders) {
                    const auto at = step(p,d);
                    if (!bankFits(at) || !GetCellAt(at.first,at.second) || owner[index(at)] || (reserved[index(at)] & ~bit)) continue;
                    owner[index(at)] = bit;
                    raised.push_back(at);
                }
                const auto proveWidth = diamond(neck+1);
                const auto reachesLimb = [&] {
                    if (raised.empty() || static_cast<int>(raised.size()) > landLimit-primaryIslandFootprint_.cells
                        || static_cast<int>(raised.size()) > masses[id].area/5) return false;
                    std::fill(reached.begin(),reached.end(),0);
                    std::vector<XY> floor{centers[id]};
                    reached[index(centers[id])] = 1;
                    flood(floor,[&](XY p) {
                        return hasShoulders(p,bit,proveWidth) && !std::exchange(reached[index(p)],1);
                    });
                    return reached[goal] != 0;
                };
                if (reachesLimb()) {
                    for (const auto p : raised) {
                        claim(masses[id],p,0);
                        land[id].insert(p);
                    }
                    for (const auto at : spine) for (const auto d : proveWidth) {
                        const auto p = step(at,d);
                        if (belongs(p,bit)) neckFloor[index(p)] = 1;
                    }
                    widenedNeck = true;
                    changedBanks = true;
                    DiagLog("ARCHIPELAGO-NECK center=%d,%d path=%zu land=%zu",centers[id].first,centers[id].second,spine.size(),raised.size());
                    continue;
                }
                for (const auto p : raised) owner[index(p)] = 0;
            }
        }
        if (carve(id,cut,coreRadii[id]+ShoreInset))
            DiagLog("ARCHIPELAGO-LIMB center=%d,%d cut=%zu",centers[id].first,centers[id].second,cut.size());
    }

    // Open a broad bay on one bank of a long, constant-width sea passage.
    // Its axis comes from the actual opposite bank. Other coast segments,
    // already varied or next to open sea, stay outside the search.
    auto runs = changedBanks ? traceBanks() : std::move(draftBanks);
    std::sort(runs.begin(),runs.end(),[](const auto& a,const auto& b) { return a.cells.size() > b.cells.size(); });
    std::set<std::pair<uint16_t,uint16_t>> opened;
    // An isthmus that needed widening signals crowded growth across this
    // layout. Make room for the other prolonged contacts as well. Otherwise
    // keep the intervention to the few channels with conflicting bearings.
    const size_t coveLimit = widenedNeck ? masses.size() : 2;
    for (const auto& run : runs) {
        if (opened.size() >= coveLimit) break;
        const auto bit = masses[run.island].bit;
        if (opened.count(std::minmax(bit,run.peer))) continue;
        const auto opposite = std::find_if(runs.begin(),runs.end(),[&](const BankRun& other) {
            return masses[other.island].bit == run.peer && other.peer == bit;
        });
        // Matching turns can be a natural channel. Make room where a long
        // close run wraps onto a different heading across the gap.
        const bool conflictingBends = opposite != runs.end() && (std::max)(run.bend,opposite->bend) >= Pi*65/180
            && std::abs(run.bend-opposite->bend) >= Pi/4;
        if (!widenedNeck && !conflictingBends) continue;
        const int reach = std::clamp(static_cast<int>(run.cells.size()/5),2*SeaWidth,3*SeaWidth);
        for (const int station : {5,3,7}) {
            const auto& sample = run.cells[(run.cells.size()-1)*station/10];
            if (!belongs(sample.bank,bit) || !belongs(sample.opposite,run.peer)) continue;
            const double length = std::sqrt(sample.distanceSquared);
            const double nx = (sample.bank.first-sample.opposite.first)/length;
            const double ny = (sample.bank.second-sample.opposite.second)/length;
            const auto center = centers[run.island];
            const int keep = coreRadii[run.island]+ShoreInset;
            std::vector<XY> cut;
            visitDisc(sample.bank,reach,[&](XY p) {
                if (!belongs(p,bit) || neckFloor[index(p)]
                    || squaredLength({p.first-center.first,p.second-center.second}) <= keep*keep) return;
                const int x = p.first-sample.bank.first, y = p.second-sample.bank.second;
                const double along = (x*ny-y*nx)/reach, inward = x*nx+y*ny;
                const double depth = SeaWidth*(1-along*along)*(1+.24*along);
                if (inward >= -ShoreInset && inward < depth) cut.push_back(p);
            });
            if (!carve(run.island,cut,keep)) continue;
            opened.insert(std::minmax(bit,run.peer));
            DiagLog("ARCHIPELAGO-BAY at=%d,%d span=%zu cut=%zu",sample.bank.first,sample.bank.second,run.cells.size(),cut.size());
            break;
        }
    }

    if (playerIslands) for (size_t id = 0; id < masses.size(); ++id) {
        auto& mass = masses[id];
        const auto center = centers[id];
        const int core = coreRadii[id];
        const auto outline = MapGenContours::OutsideRim(land[id]);
        if (outline.size() < static_cast<size_t>(2*core)) continue;
        // A long shore at the same radius can expose either a flat start
        // or a larger core with room for cliff aprons. Shape the shore
        // around it, preserving the starting floor and the sea lane.
        std::vector<XY> banks;
        std::vector<int> radii;
        std::vector<uint8_t> exposed;
        for (size_t n = 0; n < outline.size(); ++n) {
            const auto a = outline[n], b = outline[(n+1)%outline.size()];
            const XY at{(std::min)(a.first,b.first)-(b.second > a.second),
                (std::min)(a.second,b.second)-(b.first < a.first)};
            const int distance = squaredLength({at.first-center.first,at.second-center.second});
            banks.push_back(at);
            radii.push_back(distance);
            exposed.push_back(distance >= (core-2)*(core-2) && distance <= (core+3)*(core+3));
        }
        const auto breaks = std::find(exposed.begin(),exposed.end(),0);
        const size_t firstBank = breaks == exposed.end() ? 0 : breaks-exposed.begin();
        size_t bestStart = 0, bestLength = 0;
        for (size_t n = 0; n < banks.size();) {
            if (!exposed[(firstBank+n)%banks.size()]) { ++n; continue; }
            const size_t begin = n;
            do { ++n; } while (n < banks.size() && exposed[(firstBank+n)%banks.size()]);
            if (n-begin > bestLength) {
                bestStart = firstBank+begin;
                bestLength = n-begin;
            }
        }
        if (bestLength < static_cast<size_t>(core+core/2)) continue;
        const auto angle = [&](XY p) { return std::atan2(p.second-center.second,p.first-center.first); };
        const auto from = banks[bestStart%banks.size()];
        const size_t length = (std::min)(bestLength,static_cast<size_t>(4*core+1));
        const auto to = banks[(bestStart+length-1)%banks.size()];
        const double bearing = angle(from);
        const auto along = [&](XY p) {
            const double delta = angle(p)-bearing;
            return delta < 0 ? delta+2*Pi : delta;
        };
        const double span = along(to);
        if (span < Pi*.40 || span > Pi*1.45) continue;
        std::vector<int> arc;
        arc.reserve(length);
        for (size_t n = 0; n < length; ++n) arc.push_back(radii[(bestStart+n)%banks.size()]);
        std::sort(arc.begin(),arc.end());
        if (std::sqrt(arc[arc.size()*9/10])-std::sqrt(arc[arc.size()/10]) > 2.7) continue;
        const double shoreRadius = (std::max)(static_cast<double>(core),std::sqrt(arc[arc.size()/2]));

        const auto salt = CoordHash(center.first,center.second,layoutSeed ^ 0xE7157u);
        const double peak = .24+(salt%13)*.01, shoulder = .72+((salt>>8)%12)*.01;
        const auto swell = [](double t, double at, double width) {
            const double p = (std::max)(0.0,1-std::abs(t-at)/width);
            return p*p*(3-2*p);
        };
        std::vector<XY> best;
        for (int variation = 0; variation < 6; ++variation) {
            const double shift = .09*(variation/2);
            const bool reflected = variation%2 != 0;
            std::set<XY> proposal;
            int expected = 0;
            visitDisc(center,core+core/2+2,[&](XY p) {
                if (belongs(p,mass.bit)) return;
                double t = along(p)/span;
                if (t >= 1) return;
                if (reflected) t = 1-t;
                const double body = swell(t,peak+shift,.30), toe = swell(t,shoulder-shift*.6,.23);
                const double depth = config_.WaterWave()*core*(.34*body+.21*toe)
                    + (body+toe)*TerrainWaveNoise(p.first,p.second,7,salt,config_.WaterWaveProfile())/100.0;
                const double extent = shoreRadius+depth;
                if (depth < 1 || squaredLength({p.first-center.first,p.second-center.second}) > extent*extent) return;
                ++expected;
                if (margin(p) <= EdgeInset+2*ShoreInset || !GetCellAt(p.first,p.second) || owner[index(p)]
                    || (reserved[index(p)] & ~mass.bit)) return;
                proposal.insert(p);
            });
            if (proposal.size()*5 < static_cast<size_t>(expected)*3) continue;
            std::vector<XY> attached;
            for (auto it = proposal.begin(); it != proposal.end();) {
                if (std::any_of(std::begin(Neighbors),std::end(Neighbors),[&](XY d) {
                    return belongs(step(*it,d),mass.bit);
                })) {
                    attached.push_back(*it);
                    it = proposal.erase(it);
                } else ++it;
            }
            flood(attached,[&](XY p) { return proposal.erase(p) != 0; });
            if (attached.size() > best.size()) best = std::move(attached);
        }
        DiagLog("ARCHIPELAGO-CORE-SURVEY center=%d,%d radius=%d span=%zu turn=%.0f room=%zu",
            center.first,center.second,core,bestLength,span*180/Pi,best.size());
        const auto midpoint = banks[(bestStart+bestLength/2)%banks.size()];
        if (best.size() < static_cast<size_t>(core)
            || static_cast<int>(best.size()) > landLimit-primaryIslandFootprint_.cells) {
            // A coast near the edge can have room only inward. Leave a
            // full starting floor and shape the outer shore apron there.
            const int keep = (std::max)(baseRadius+2,core-3);
            if (keep == core) continue;
            std::vector<XY> scallop;
            visitDisc(center,core+1,[&](XY p) {
                const double t = along(p)/span;
                if (t >= 1 || !belongs(p,mass.bit)) return;
                const double depth = (core-keep)*(swell(t,.33,.32)+.72*swell(t,.70,.28));
                const double radius = core-depth;
                const int distance = squaredLength({p.first-center.first,p.second-center.second});
                if (depth >= .6 && distance > radius*radius && distance > keep*keep)
                    scallop.push_back(p);
            });
            // The extension budget is for growing the island, and can be
            // spent on this small redraw once the protected start fits.
            if (carve(id,scallop,keep,false))
                DiagLog("ARCHIPELAGO-CORE-SHORE center=%d,%d at=%d,%d span=%zu land=-%zu",
                    center.first,center.second,midpoint.first,midpoint.second,bestLength,scallop.size());
            continue;
        }
        for (const auto at : best) {
            claim(mass,at,0);
            owner[index(at)] = mass.bit;
            land[id].insert(at);
        }
        DiagLog("ARCHIPELAGO-CORE-SHORE center=%d,%d at=%d,%d span=%zu land=%zu",
            center.first,center.second,midpoint.first,midpoint.second,bestLength,best.size());
    }

    // A crowded growth front can leave a long staircase even without a
    // close opposite bank. Open its bay before tiles or approaches are fit.
    // Each accepted cut must keep the starting core and one dry component.
    std::vector<XY> bayWitnesses;
    const auto outlineWave=config_.WaterWaveProfile();
    const int baySurveyLength=static_cast<int>(std::lround(26.-8.*outlineWave.detail));
    const int baySpacing=static_cast<int>(std::lround(34.-8.*outlineWave.detail));
    for (size_t id = 0; id < masses.size(); ++id) {
        const auto& mass = masses[id];
        if (mass.area < coreFloor[id]+4*SeaWidth*SeaWidth) continue;
        const auto outline = MapGenContours::OutsideRim(land[id]);
        if (outline.size() < 64) continue;
        const int keep = coreRadii[id]+ShoreInset;
        std::vector<XY> bays;
        const size_t limit = outline.size() >= 256 ? 3 : (std::min)(size_t{2},outline.size()/64);
        // At the midpoint 26 raster steps cover about 18 diagonal cells.
        // The higher setting also offers a bay on a shorter fitted reach.
        MapGenPathStyle::ForEachSustainedDirection(outline,true,[&](size_t first,size_t last,const auto&) {
            if (bays.size() >= limit) return;
            const auto a = outline[first%outline.size()], b = outline[last%outline.size()];
            const double dx = b.first-a.first, dy = b.second-a.second;
            const double length = std::hypot(dx,dy);
            if (length < 17.-4.*outlineWave.detail) return;
            const double tx = dx/length, ty = dy/length;
            const auto salt = CoordHash(a.first,a.second,layoutSeed ^ 0x41A1Eu);
            if (!MapGenLandformOutline::WaveSite(salt,outlineWave.base)) return;
            const MapGenLandformOutline::BankProfile profile(salt,outlineWave.base);
            const double peak = length*profile.peak;
            const double activity=(salt>>16)/65535.;
            const double shoulder=.55+.45*outlineWave.ShoulderDisplacement(activity);
            const double depth = outlineWave.base*shoulder*(std::min)(length*.42, 6.0+.5*((salt>>13)%13));
            const XY middle{a.first+static_cast<int>(std::lround(peak*tx)),
                a.second+static_cast<int>(std::lround(peak*ty))};
            if (std::any_of(bays.begin(),bays.end(),[&](XY p) {
                return squaredLength({p.first-middle.first,p.second-middle.second}) < baySpacing*baySpacing;
            })) return;
            std::vector<XY> cut;
            const auto center = centers[id];
            visitDisc(middle,static_cast<int>(length)+1,[&](XY p) {
                if (!belongs(p,mass.bit) || neckFloor[index(p)]
                    || squaredLength({p.first-center.first,p.second-center.second}) <= keep*keep) return;
                const double x = p.first+.5-a.first, y = p.second+.5-a.second;
                const double along = x*tx+y*ty, inward = y*tx-x*ty;
                if (along <= 0 || along >= length || inward < -1.25) return;
                if (inward < depth*profile.At(along/length)) cut.push_back(p);
            });
            if (cut.size() < 24) return;
            const std::set<XY> removed(cut.begin(),cut.end());
            XY witness{};
            double best = 1e9;
            for (const auto p : cut) {
                const double x = p.first+.5-a.first, y = p.second+.5-a.second;
                const double rank = std::abs(x*tx+y*ty-peak)+std::abs(y*tx-x*ty-2.5);
                if (rank >= best || !std::all_of(std::begin(Neighbors),std::end(Neighbors),[&](XY d) {
                        const auto neighbour = step(p,d);
                        return belongs(neighbour,0) || removed.count(neighbour);
                    })) continue;
                best = rank;
                witness = p;
            }
            if (best >= 2.0 || !carve(id,cut,keep)) return;
            bays.push_back(middle);
            bayWitnesses.push_back(witness);
            DiagLog("ARCHIPELAGO-OUTLINE-BAY at=%d,%d length=%.0f cut=%zu",witness.first,witness.second,length,cut.size());
        },baySurveyLength,.8,1.25);
    }

    if (primaryIslandFootprint_.cells < primaryIslandFootprint_.MinimumCells()) return false;
    plannedIslandBayWater_.insert(plannedIslandBayWater_.end(),bayWitnesses.begin(),bayWitnesses.end());
    DiagLog("ARCHIPELAGO-ACCEPT attempt=%u land=%d target=%d",
        layoutAttempt,primaryIslandFootprint_.cells,primaryIslandFootprint_.targetCells);
    for (size_t id = 0; id < centers.size(); ++id) {
        const auto at = centers[id];
        primaryIslandSeeds_.push_back(at);
        DiagLog("ARCHIPELAGO-MASS center=%d,%d core=%d budget=%d grown=%d",
            at.first,at.second,coreRadii[id],masses[id].budget,masses[id].area);
#if RMG_DEV
        DiagLog("ARCHIPELAGO-ROOM core=%d,%d prior=%d surveyed=%d contested=%d minimum=%d target=%d actual=%d peer=%d min-sea=%d",
            at.first,at.second,landBudgets[id],coastRoomByIsland[id],contested[id],coreFloor[id],masses[id].budget,
            masses[id].area,masses[id].rejectedPeer,masses[id].rejectedMinimumLane);
#endif
    }
    return true;
}

RandomMapGenerator::TeamIslandChannel RandomMapGenerator::PlanTeamIslandChannel(
    const MapRectTag& visible, bool horizontal) const
{
    const int along = 2*(horizontal ? visible.Width : visible.Height);
    const int middle = horizontal ? visible.Height : visible.Width;
    const auto salt = CoordHash(visible.Width,visible.Height,config_.mapRngSeed ^ 0x3981BFu);
    const int broad = std::clamp(along/6,12,58), detail = std::clamp(along/17,6,23);
    const int displacement = (std::min)(40,(std::max)(1,middle/5));
    const int drift = salt & 1 ? middle/6 : -middle/6;
    std::vector<int> offsets(along+1);
    for (int station = 0; station <= along; ++station) {
        const int bend = TerrainWaveNoise(station,0,broad,salt,config_.WaterWaveProfile());
        const int shoulder = TerrainWaveNoise(station,0,detail,salt ^ 0x5A771u,config_.WaterWaveProfile());
        offsets[station] = drift*(2*station-along)/(std::max)(1,along)
            + displacement*(3*bend+2*shoulder)/(4*128);
    }
    // Move the two sides past the nominal midpoint without taking most of
    // the land budget away from either team. Independent setbacks also keep
    // the banks from tracing two copies of the same curve.
    const int average = std::accumulate(offsets.begin(),offsets.end(),0)/(along+1);
    const int limit = middle*3/8;
    const int setback = (std::min)(8,middle/17);
    TeamIslandChannel channel{horizontal,{}};
    channel.banks.reserve(offsets.size());
    for (int station = 0; station <= along; ++station) {
        const int axis = middle+std::clamp(offsets[station]-average,-limit,limit);
        const auto margin = [&](uint32_t bank) {
            return 2+setback*(128+TerrainWaveNoise(station,0,detail,salt ^ bank,config_.WaterWaveProfile()))/256;
        };
        channel.banks.emplace_back(axis-margin(0xBC11u),axis+margin(0xD673u));
    }
    return channel;
}

int RandomMapGenerator::GrowIslandMass(const MapRectTag& bounds, int center, int landBudget, int minimumLand, int shapeFamily,
    const TeamIslandChannel* channel, bool beyondChannel)
{
    if (bounds.Width < 5 || bounds.Height < 5 || landBudget <= 0) return 0;
    const int rx = bounds.Width, ry = bounds.Height, stride = 2*rx+3;
    const int cx = center & 0xffff, cy = static_cast<uint32_t>(center) >> 16;
    const auto seed = CoordHash(cx,cy,config_.mapRngSeed ^ 0x72E111u);
    const int offsetX = rx*(static_cast<int>((seed>>12)%17)-8)/32;
    const int offsetY = ry*(static_cast<int>((seed>>20)%17)-8)/32;
    const int family = shapeFamily < 0 ? static_cast<int>((seed>>8)%8) : shapeFamily;
    const auto allocationRim = MakeIslandRim(2*rx,2*ry,seed,ShapeNoise);
    const int coastRoom = IslandCoastRoom(size_.width,size_.height);
    const auto visibleRim = MakeIslandRim(2*size_.width,2*size_.height,seed ^ 0x1A13u,ShapeNoise,
        kPrimaryIslandEdgeLimit+coastRoom);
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
    const int mapRim = (std::min)(9,(std::min)(size_.mapWidth,size_.mapHeight)/9)+2*kPrimaryIslandEdgeInset;
    CellIterator it;
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = it.Next()) {
        if (!IsWaterFamilyTile(cell)) continue;
        const int x = cell->MapCoords & 0xffff, y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        const int sea = fromPrevious[index({x,y})];
        if (sea && sea <= seaWidth+1) continue;
        const int across = x-y+size_.mapWidth, down = x+y-size_.mapWidth;
        if ((std::min)({across,down,2*size_.mapWidth-across,2*size_.mapHeight-down}) < mapRim) continue;
        if (PrimaryIslandEdgeDistance({x,y}) <= kPrimaryIslandEdgeLimit) continue;
        int u = x-y+size_.mapWidth-1-2*bounds.X-rx;
        int v = x+y-size_.mapWidth-1-2*bounds.Y-ry;
        if (channel) {
            const auto [across,down] = ProjectPrimaryIslandCell({x,y});
            const int station = channel->horizontal ? across : down;
            const int position = channel->horizontal ? down : across;
            const auto [nearBank,farBank] = channel->banks[station];
            const int end = 2*(channel->horizontal ? size_.height : size_.width);
            const int first = beyondChannel ? farBank : 0;
            const int last = beyondChannel ? end : nearBank;
            if (position <= first || position >= last) continue;
            // Sample the same island profile within this slice's actual
            // width. Checking the old rectangle here would cut off capes
            // that reach across the midpoint into their side of the sea.
            const int radius = channel->horizontal ? ry : rx;
            const int offset = std::clamp(2*radius*(position-first)/(last-first)-radius,1-radius,radius-1);
            (channel->horizontal ? v : u) = offset;
        }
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

    // Spend the land budget by growing out from the best part of the noise
    // field. Taking an arbitrary score threshold could detach a headland.
    const float blocked = (std::numeric_limits<float>::max)();
    struct IslandGrowth {
        std::vector<XY> land;
        std::vector<float> rank;
    };
    using GrowthSite = std::pair<float, XY>;
    const auto grow = [&](double outlineScale, int extraRoom) {
        const auto shape = MassifShapeScores(rx,ry,1,seed,MassifProfile::IslandShore,family,outlineScale);
        const int shiftX = static_cast<int>(std::lround(offsetX*outlineScale));
        const int shiftY = static_cast<int>(std::lround(offsetY*outlineScale));
        IslandGrowth draft;
        draft.rank.assign(gridSize, blocked);
        XY first{};
        float best = blocked;
        for (const auto& site : eligible) {
            const auto slot = index(site.at);
            const int dx = (std::max)(-rx,(std::min)(rx,site.u-shiftX));
            const int dy = (std::max)(-ry,(std::min)(ry,site.v-shiftY));
            const auto [across,down] = ProjectPrimaryIslandCell(site.at);
            const float rank = shape[dx+rx+1+(dy+ry+1)*stride]+site.edge+site.peer+site.allocation
                + visibleRim.Pressure(across,down,extraRoom)-site.startRoom;
            draft.rank[slot] = rank;
            if (rank < best) { first = site.at; best = rank; }
        }

        if (best == blocked) return draft;
        // Keep the ranks from the selected draft. A bay returns only its
        // displaced cells through this same terrain preference, without
        // building another shape field or regrowing the interior.
        std::vector<uint8_t> queued(gridSize);
        std::priority_queue<GrowthSite,std::vector<GrowthSite>,std::greater<GrowthSite>> open;
        open.emplace(best,first);
        queued[index(first)] = 1;
        while (!open.empty() && static_cast<int>(draft.land.size()) < landBudget) {
            const auto at = open.top().second;
            open.pop();
            draft.land.push_back(at);
            for (const auto d : Neighbors) {
                const XY next{at.first+d.first,at.second+d.second};
                if (next.first < 0 || next.first >= side || next.second < 0 || next.second >= side) continue;
                const auto slot = index(next);
                if (queued[slot] || draft.rank[slot] == blocked) continue;
                open.emplace(draft.rank[slot],next);
                queued[slot] = 1;
            }
        }
        return draft;
    };

    auto draft = grow(1.0, 0);
    auto& land = draft.land;
    if (land.empty()) return 0;
    std::array<int,4> edgeRuns{};
    if (config_.landType != RmLandType::Archipelago) {
        const int band = (std::max)(12,(std::min)(24,(std::min)(size_.mapWidth,size_.mapHeight)/5));
        const auto crowding = [&](const std::array<int,4>& runs) {
            return (std::max)((std::max)(runs[0],runs[1])*50/size_.mapHeight,
                (std::max)(runs[2],runs[3])*50/size_.mapWidth);
        };
        auto runs = IslandEdgeRuns(land,size_.mapWidth,size_.mapHeight,band);
        const auto originalRuns = runs;
        double fittedScale = 1.0;
        // A large bay can force a fixed land budget onto the outer rim.
        // Refit the noise field inside a wider setback before painting, then
        // grow the same area into the resulting coast.
        for (const double scale : {.76,.68,.60}) {
            if (crowding(runs) <= 25) break;
            const int extraRoom = static_cast<int>(band*(1-scale));
            auto fitted = grow(scale,extraRoom);
            if (fitted.land.size() < land.size()) continue;
            const auto trial = IslandEdgeRuns(fitted.land,size_.mapWidth,size_.mapHeight,band);
            if (crowding(trial) >= crowding(runs)) continue;
            draft = std::move(fitted);
            runs = trial;
            fittedScale = scale;
        }
        DiagLog("ISLAND-RIM band=%d original=%d,%d,%d,%d fitted=%d,%d,%d,%d scale=%.2f",
            band,originalRuns[0],originalRuns[1],originalRuns[2],originalRuns[3],runs[0],runs[1],runs[2],runs[3],fittedScale);
        edgeRuns = runs;
    }

    const auto first = land.front();
    const auto onGrid = [side](XY at) {
        return at.first >= 0 && at.first < side && at.second >= 0 && at.second < side;
    };
    // Measure the overall course of a shore. Small steps and gentle
    // bends can still read as one straight line once the tiles are drawn.
    std::vector<uint8_t> bays(gridSize);
    struct BayWitness { XY water, bank; int width, depth; };
    std::vector<BayWitness> bayWitnesses;
    const int grown = static_cast<int>(land.size());
    const int longestRim = *std::max_element(edgeRuns.begin(),edgeRuns.end());
    const bool prioritizeFarReaches = grown >= 7200 && ((config_.landType == RmLandType::Continent
        && (waterAmount_ < 65 || longestRim >= 100))
        || (config_.landType == RmLandType::TeamContinent && config_.connectivity > 50));
    // Reserve room for native bank returns among the bays, and replace only
    // the area we actually remove. Long banks can offer another independent
    // bay without deepening the one already chosen.
    const bool roomForBroadBays = grown >= 7200;
    const auto outlineWave=config_.WaterWaveProfile();
    const double bayBudget=.60+.40*outlineWave.ShoulderDisplacement(0.);
    const int maximumCut = static_cast<int>(outlineWave.base * (grown / (roomForBroadBays ? 27 : 34)) * bayBudget);
    const auto clearance = PrimaryIslandEdgeDistance(*std::min_element(land.begin(),land.end(),[&](XY a,XY b) {
        return PrimaryIslandEdgeDistance(a) < PrimaryIslandEdgeDistance(b);
    }));
    std::vector<uint8_t> capes(roomForBroadBays ? gridSize : 0);
    int cut = 0, bayCount = 0;
    const bool wider = rx >= ry;
    std::array<std::pair<bool,int>,4> faces = {{{wider,-1},{wider,1},{!wider,-1},{!wider,1}}};
    if (prioritizeFarReaches && config_.landType == RmLandType::Continent && longestRim >= 70) {
        primaryIslandFootprint_.plannedRimBays = true;
        const auto run = [&](std::pair<bool,int> face) {
            return edgeRuns[2*face.first+(face.second > 0)];
        };
        // Give the longest near-edge course first choice of the same bay
        // area. Otherwise an easier side can spend it before we get here.
        std::stable_sort(faces.begin(),faces.end(),[&](auto a,auto b) { return run(a) > run(b); });
    }
    for (const auto [alongMapWidth,sign] : faces) {
        const auto station = [&](XY at) { return alongMapWidth ? side+at.first-at.second : at.first+at.second; };
        const auto offset = [&](XY at) { return sign*(alongMapWidth ? at.first+at.second : at.first-at.second); };
        // Each face has a continuing material coordinate shared by its bays
        // and capes. The diagonal map projection advances sqrt(2) stations
        // per terrain cell. Starting over at each mouth gave adjacent cuts
        // the same smooth profile irrespective of their surroundings.
        const auto faceSeed=CoordHash(alongMapWidth,sign,seed ^ 0x26BA4Du);
        const MapGenLandformOutline::LocalVariation bankVariation(faceSeed,0.,outlineWave);
        const auto localBank=[&](int row) {return bankVariation.At(row*.7071067811865475);};
        std::vector<int> outer(2*side,-2*side), inner(2*side,2*side);
        std::vector<std::vector<XY>> byStation(2*side);
        std::vector<std::vector<XY>> eligibleByStation(2*side);
        for (const auto& site : eligible) eligibleByStation[station(site.at)].push_back(site.at);
        int low = 2*side, high = 0;
        for (const auto at : land) {
            const int along = station(at), across = offset(at);
            outer[along] = (std::max)(outer[along],across);
            inner[along] = (std::min)(inner[along],across);
            low = (std::min)(low,along);
            high = (std::max)(high,along);
            byStation[along].push_back(at);
        }
        struct Bay { int start, middle, end, depth; double rank; };
        std::vector<Bay> candidates;
        const auto chord = [&](int from,int to,int at) {
            return outer[from]+static_cast<double>(outer[to]-outer[from])*(at-from)/(to-from);
        };
        for (int middle = low+13; middle <= high-13; ++middle) {
            const auto roll = CoordHash(middle,sign*(alongMapWidth ? 1 : 2),seed ^ 0x6E29u);
            // The diagonal projection travels sqrt(2) stations per cell.
            // These mouths cover roughly 10 to 30 cells along a real bank.
            const int start = middle-(roomForBroadBays ? 8+static_cast<int>(roll%14) : 7+static_cast<int>(roll%10));
            const int end = middle+(roomForBroadBays ? 9+static_cast<int>((roll>>8)%15) : 8+static_cast<int>((roll>>8)%11));
            if (start < low || end > high || 4*std::abs(outer[end]-outer[start]) > 3*(end-start)) continue;
            // A smooth arc can dominate a shore as much as a straight
            // segment. Fit its bow against the chord before choosing a bay.
            const auto bow = [&](int at) {
                const double t = static_cast<double>(at-start)/(end-start);
                return 4*t*(1-t);
            };
            double weight = 0, sum = 0;
            for (int at = start+1; at < end; ++at) {
                const double basis = bow(at);
                weight += basis*basis;
                sum += basis*(outer[at]-chord(start,end,at));
            }
            const double height = sum/weight;
            double deviation = 0;
            for (int at = start+1; at < end; ++at)
                deviation += std::abs(outer[at]-chord(start,end,at)-height*bow(at));
            deviation /= end-start-1;
            if (deviation > 2.5 || height < -4) continue;
            const int depth = roomForBroadBays ? (std::min)(9+static_cast<int>((roll>>16)%15),(end-start)*2/3)
                : 7+static_cast<int>((roll>>16)%6);
            double flatPriority = 0;
            if (prioritizeFarReaches) {
                int firstFlat = middle, lastFlat = middle;
                // Two steps in this projection are one diagonal map
                // cell. Detect the long, almost level stairs left by the
                // map margin and put a reserved bay in their middle.
                const auto runsFlat = [&](int at) { return std::abs(outer[at]-outer[middle]) <= 2; };
                while (firstFlat > low && middle-firstFlat < 64 && runsFlat(firstFlat-1)) --firstFlat;
                while (lastFlat < high && lastFlat-middle < 64 && runsFlat(lastFlat+1)) ++lastFlat;
                const int reach = 2 * (std::min)(middle-firstFlat,lastFlat-middle);
                if (reach >= 34) flatPriority = (reach-33) * .12;
            } else if (roomForBroadBays && config_.landType == RmLandType::Continent && std::abs(height) <= 3) {
                // Even with plenty of sea margin, a large island can have
                // a long straight shore at an oblique angle. Survey its
                // continuation before the bay budget goes to shorter arcs.
                const double slope = static_cast<double>(outer[end]-outer[start])/(end-start);
                const auto followsBank = [&](int row) {
                    return std::abs(outer[row]-outer[middle]-slope*(row-middle)) <= 3.0;
                };
                int firstStraight = middle, lastStraight = middle;
                while (firstStraight > low && middle-firstStraight < 52 && followsBank(firstStraight-1)) --firstStraight;
                while (lastStraight < high && lastStraight-middle < 52 && followsBank(lastStraight+1)) ++lastStraight;
                const int reach = 2 * (std::min)(middle-firstStraight,lastStraight-middle);
                if (reach >= 38) flatPriority = (reach-37) * .12;
            }
            candidates.push_back({start,middle,end,depth,
                deviation + static_cast<double>((roll>>24)%13)/12 - (end-start)*.022 - flatPriority});
        }
        std::sort(candidates.begin(),candidates.end(),[](const Bay& a,const Bay& b) {
            return std::tie(a.rank,a.middle) < std::tie(b.rank,b.middle);
        });
        const int baysOnSide = (std::max)(1,(high-low)/110);
        std::vector<std::pair<int,int>> fittedMouths;
        for (const auto& bay : candidates) {
            if (maximumCut-cut < 24) break;
            // Two shoulders of a previously chosen bay still belong to
            // that bay. Leave a native return's worth of room between them.
            if (std::any_of(fittedMouths.begin(), fittedMouths.end(), [&](const auto& mouth) {
                return mouth.first-8 <= bay.end && mouth.second+8 >= bay.start;
            })) continue;
            const int width = bay.end-bay.start;
            std::vector<int> shore(width+1);
            const auto baySeed = CoordHash(bay.middle,width,seed ^ static_cast<uint32_t>(sign*(alongMapWidth ? 1 : 2)));
            const auto middleBank=localBank(bay.middle);
            if (!MapGenLandformOutline::WaveSite(baySeed,middleBank.gain*(.20+.80*middleBank.Activity()))) continue;
            const MapGenLandformOutline::BankProfile profile(baySeed,middleBank.gain);
            for (int at = bay.start; at <= bay.end; ++at) {
                const double t = static_cast<double>(at-bay.start)/width;
                const double opening = profile.At(t);
                const auto local=localBank(at);
                const double shoulder=local.amplitude*MapGenLandformOutline::BankShoulder(local.phase,faceSeed);
                // Retain part of the actual bank and carry a signed shift
                // through the short turn. The two ends still meet the land
                // we surveyed; available depth and the sea lane bound the cut.
                const double straight=chord(bay.start,bay.end,at);
                const double bank=straight+local.Activity()*(outer[at]-straight);
                const double reach=.55+.45*outlineWave.ShoulderDisplacement(local.Activity());
                shore[at-bay.start] = (std::max)(inner[at]+18,
                    static_cast<int>(std::lround(bank-opening*reach*(local.gain*bay.depth+3.*shoulder+1.5*local.course))));
            }
            const auto inBay = [&](XY at) {
                const int along = station(at);
                return along >= bay.start && along <= bay.end && offset(at) > shore[along-bay.start];
            };
            if (inBay(first)) continue;
            std::vector<XY> removed;
            bool overlaps = false;
            for (int along = bay.start; along <= bay.end; ++along)
                for (const auto at : byStation[along]) if (inBay(at)) {
                    overlaps |= bays[index(at)] != 0;
                    removed.push_back(at);
                }
            if (overlaps || removed.size() < 24 || static_cast<int>(removed.size()) > maximumCut-cut
                || std::any_of(targets.begin(), targets.end(), [&](XY target) {
                    return std::any_of(removed.begin(), removed.end(), [&](XY at) {
                        const int dx = at.first - target.first, dy = at.second - target.second;
                        return 2 * (dx * dx + dy * dy) < config_.startingArea;
                    });
                })) continue;
            // Retain a broad mouth in the raster. A few central water cells
            // clear of either bank can serve as witnesses after shore fitting.
            int clearStart = -1, clearRun = 0;
            for (int at = bay.start; at <= bay.end; ++at) {
                if (outer[at]-shore[at-bay.start] >= 8) {
                    if (clearStart < 0) clearStart = at;
                    clearRun = (std::max)(clearRun, at-clearStart+1);
                } else clearStart = -1;
            }
            if (clearRun < (std::max)(12,width/4)) continue;
            for (int along = bay.start; along <= bay.end; ++along)
                for (const auto at : eligibleByStation[along])
                    if (offset(at) > shore[along-bay.start]) bays[index(at)] = 1;
            // Protect a few open cells of a broad bay. The coast fitter
            // can still move either shoulder or fill a shallow corner.
            const int deepest = bay.start+static_cast<int>(std::lround(profile.peak*width));
            for (const int shoulder : {0,-1,1}) {
                if (shoulder && !roomForBroadBays) break;
                const int target = deepest+shoulder*width/7;
                XY witness{};
                int bestWitness = (std::numeric_limits<int>::max)();
                for (const auto at : removed) {
                    const int along = station(at);
                    const int across = offset(at)-shore[along-bay.start];
                    if (std::abs(along-target) > 5 || across < 7) continue;
                    const int rank = 3*std::abs(along-target) + std::abs(across-9);
                    if (rank < bestWitness) {
                        witness = at;
                        bestWitness = rank;
                    }
                }
                if (bestWitness == (std::numeric_limits<int>::max)()) continue;
                XY bank{-1,-1};
                const int row = station(witness);
                const int dryBoundary = shore[row-bay.start]-6;
                int closest = (std::numeric_limits<int>::max)();
                for (const auto at : byStation[row]) {
                    const int setback = dryBoundary-offset(at);
                    if (setback < 0 || setback >= closest || bays[index(at)]) continue;
                    bank = at;
                    closest = setback;
                }
                bayWitnesses.push_back({witness,bank,width,bay.depth});
            }
            cut += static_cast<int>(removed.size());
            ++bayCount;
            fittedMouths.emplace_back(bay.start,bay.end);
            if (static_cast<int>(fittedMouths.size()) == baysOnSide) break;
        }
        if (capes.empty()) continue;
        // Plan a dry extension on another reach of this same face. The
        // growth queue accepts only cells attached to the remaining island,
        // within the original sea margin and the area given back by cuts.
        for (const auto& site : candidates) {
            if (std::any_of(fittedMouths.begin(),fittedMouths.end(),[&](const auto& mouth) {
                return mouth.first-9 <= site.end && mouth.second+9 >= site.start;
            })) continue;
            const int width = site.end-site.start;
            const auto salt = CoordHash(site.middle,sign*(alongMapWidth ? 1 : 2),seed ^ 0xA374Bu);
            const auto middleBank=localBank(site.middle);
            if (!MapGenLandformOutline::WaveSite(salt,middleBank.gain*(.20+.80*middleBank.Activity()))) continue;
            const MapGenLandformOutline::BankProfile profile(salt,middleBank.gain);
            const double depth = 7+static_cast<int>((salt>>17)%10);
            std::vector<XY> extension;
            for (int row = site.start; row <= site.end; ++row) {
                const double t = static_cast<double>(row-site.start)/width;
                const auto local=localBank(row);
                const double shoulder=local.amplitude*MapGenLandformOutline::BankShoulder(local.phase,faceSeed);
                const double extensionScale=.55+.45*outlineWave.ShoulderDisplacement(local.Activity());
                const int reach = static_cast<int>(std::lround(extensionScale*(local.gain*depth+3.*shoulder+1.5*local.course)*profile.At(t)));
                for (const auto at : eligibleByStation[row]) {
                    const int beyond = offset(at)-outer[row];
                    if (beyond > 0 && beyond <= reach && !bays[index(at)] && PrimaryIslandEdgeDistance(at) >= clearance)
                        extension.push_back(at);
                }
            }
            if (extension.size() < 32) continue;
            for (const auto at : extension) capes[index(at)] = 1;
            break;
        }
    }
    if (bayCount) {
        // Prove the cuts retain a single dry island before moving any cells.
        // Both connectivity and redistribution read only this draft.
        enum : uint8_t { Empty, OriginalLand, KeptLand, Queued };
        std::vector<uint8_t> state(gridSize);
        for (const auto at : land) {
            if (!bays[index(at)]) state[index(at)] = OriginalLand;
        }
        std::vector<XY> fitted{first};
        fitted.reserve(land.size());
        state[index(first)] = KeptLand;
        using BorderSite = std::tuple<float, float, int, XY>;
        std::priority_queue<BorderSite, std::vector<BorderSite>, std::greater<BorderSite>> fringe;
        const auto offer = [&](XY at, int distance) {
            if (!onGrid(at)) return;
            const auto slot = index(at);
            if (state[slot] != Empty || bays[slot] || draft.rank[slot] == blocked
                || PrimaryIslandEdgeDistance(at) < clearance) return;
            // Use the existing growth scores to put displaced land on
            // favorable shoulders. Distance still keeps a growing cape
            // attached without spreading the area over every shore row.
            const bool headland = !capes.empty() && capes[slot];
            const float priority = roomForBroadBays ? draft.rank[slot]+.21f*(distance-1)-(headland ? 2.4f : 0.0f)
                : static_cast<float>(distance);
            fringe.emplace(priority,draft.rank[slot],distance,at);
            state[slot] = Queued;
        };
        for (size_t next = 0; next < fitted.size(); ++next) {
            const auto at = fitted[next];
            for (const auto d : Neighbors) {
                const XY peer{at.first+d.first, at.second+d.second};
                if (!onGrid(peer)) continue;
                const auto slot = index(peer);
                if (state[slot] == OriginalLand) {
                    state[slot] = KeptLand;
                    fitted.push_back(peer);
                } else offer(peer, 1);
            }
        }
        if (static_cast<int>(fitted.size()) == grown-cut) {
            int capeCells = 0;
            while (!fringe.empty() && static_cast<int>(fitted.size()) < grown) {
                const auto [priority, rank, distance, at] = fringe.top();
                fringe.pop();
                fitted.push_back(at);
                capeCells += !capes.empty() && capes[index(at)];
                for (const auto d : Neighbors) offer({at.first+d.first, at.second+d.second}, distance+1);
            }
            if (static_cast<int>(fitted.size()) >= (std::max)(minimumLand, grown)) {
                land = std::move(fitted);
                for (const auto& witness : bayWitnesses) {
                    plannedIslandBayWater_.push_back(witness.water);
                    if (onGrid(witness.bank) && state[index(witness.bank)] == KeptLand)
                        plannedIslandBayBanks_.push_back(witness.bank);
                    DiagLog("ISLAND-BAY-WITNESS water=%d,%d bank=%d,%d width=%d depth=%d",
                        witness.water.first,witness.water.second,witness.bank.first,witness.bank.second,witness.width,witness.depth);
                }
                DiagLog("ISLAND-COAST-BAYS center=%d,%d bays=%d cut=%d cape-cells=%d",cx,cy,bayCount,cut,capeCells);
            }
        }
    }
    // The coarse island field can rasterize a flat edge for many cells.
    // Exchange short strips along that face before river and shore stamps
    // begin. The inner dry row and outer wet row stay continuous, and the
    // same number of cells moves each way.
    struct StraightCoast { XY start, tangent, ocean; int length; uint32_t rank; };
    std::vector<uint8_t> islandMask(gridSize);
    for (const auto at : land) islandMask[index(at)] = 1;
    const auto offset = [](XY at, XY direction, int distance = 1) {
        return XY{at.first + direction.first * distance, at.second + direction.second * distance};
    };
    const auto islandAt = [&](XY at) { return onGrid(at) && islandMask[index(at)]; };
    const auto outside = [&](XY at) {
        const auto* cell = GetCellAt(at.first, at.second);
        return cell && IsWaterFamilyTile(cell) && !islandAt(at);
    };
    const auto straightAt = [&](XY at, XY ocean) {
        return islandAt(at) && islandAt(offset(at, ocean, -1)) && outside(offset(at, ocean))
            && outside(offset(at, ocean, 2));
    };
    constexpr int minimumFace = 9;
    std::vector<StraightCoast> straight;
    for (const auto at : land) for (const auto ocean : Neighbors) {
        const XY tangent{std::abs(ocean.second), std::abs(ocean.first)};
        if (!straightAt(at, ocean) || straightAt(offset(at, tangent, -1), ocean)) continue;
        int length = 1;
        while (straightAt(offset(at, tangent, length), ocean)) ++length;
        if (length < minimumFace) continue;
        straight.push_back({at, tangent, ocean, length, CoordHash(at.first, at.second, seed ^ 0xC06D2u)});
    }
    std::sort(straight.begin(), straight.end(), [](const auto& a, const auto& b) {
        return std::tie(a.length, a.rank) > std::tie(b.length, b.rank);
    });
    const std::set<XY> bayWater(plannedIslandBayWater_.begin(), plannedIslandBayWater_.end());
    const std::set<XY> bayBanks(plannedIslandBayBanks_.begin(), plannedIslandBayBanks_.end());
    std::set<XY> moved;
    int shapedFaces = 0;
    for (const auto& face : straight) {
        const int strip = std::clamp(face.length / 4, 2, 4);
        const int first = (face.length - 2 * strip - 1) / 2;
        const int second = first + strip + 1;
        const bool capeFirst = (face.rank & 1) != 0;
        std::vector<XY> cut, fill;
        for (int k = 0; k < strip; ++k) {
            const auto recede = offset(face.start, face.tangent, (capeFirst ? second : first) + k);
            const auto extend = offset(face.start, face.tangent, (capeFirst ? first : second) + k);
            const auto added = offset(extend, face.ocean);
            if (!straightAt(recede, face.ocean) || !straightAt(extend, face.ocean)
                || draft.rank[index(added)] == blocked || PrimaryIslandEdgeDistance(added) < clearance
                || bayWater.count(added) || bayBanks.count(recede)
                || moved.count(recede) || moved.count(added)) break;
            cut.push_back(recede);
            fill.push_back(added);
        }
        if (static_cast<int>(cut.size()) != strip) continue;
        for (const auto at : cut) { islandMask[index(at)] = 0; moved.insert(at); }
        for (const auto at : fill) { islandMask[index(at)] = 1; moved.insert(at); }
        land.insert(land.end(), fill.begin(), fill.end());
        DiagLog("ISLAND-COAST-CURVE origin=%d,%d face=%d moved=%d",
            face.start.first, face.start.second, face.length, strip);
        if (++shapedFaces == 6) break;
    }
    if (shapedFaces) land.erase(std::remove_if(land.begin(), land.end(), [&](XY at) {
        return !islandMask[index(at)];
    }), land.end());
    // Land only. The final shore trace owns the water generation marks
    // after the rivers and any necessary bridge approaches have been planned.
    for (const auto at : land) GetCellAt(at.first,at.second)->IsoTileTypeIndex = 0;
    primaryIslandFootprint_.cells += static_cast<int>(land.size());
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

void RandomMapGenerator::ReserveIslandEdgeWater()
{
    // Early growth leaves this water outside the main islands. Preserve the
    // same sea lane through later cliff, shore and bridge fitting.
    islandSeaLanes_.assign(GetWorkCellCount(),0);
    const int side = size_.workSide;
    CellIterator cells;
    cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = cells.Next()) {
        if (cell->IsoTileTypeIndex != WaterFillTile()) continue;
        const XY at{cell->MapCoords&0xffff,static_cast<uint32_t>(cell->MapCoords)>>16};
        if (PrimaryIslandEdgeDistance(at) <= kPrimaryIslandEdgeLimit)
            islandSeaLanes_[at.first+side*at.second] = 1;
    }
    // Retain the evidence that survives the initial shore trace. The
    // other sand and cliff frames around these bays can still be fitted.
    for (const auto at : plannedIslandBayWater_) {
        const auto* cell = GetCellAt(at.first, at.second);
        if (cell && IsWaterTile(cell) && std::all_of(std::begin(Neighbors), std::end(Neighbors), [&](XY d) {
                const auto* neighbor = GetCellAt(at.first + d.first, at.second + d.second);
                return neighbor && IsWaterTile(neighbor);
            })) islandSeaLanes_[at.first+side*at.second] = 1;
    }
    const auto runoff = std::remove_if(plannedIslandBayBanks_.begin(), plannedIslandBayBanks_.end(), [&](XY at) {
        const auto* cell = GetCellAt(at.first,at.second);
        return !cell || IsRiverFallWater(cell);
    });
    plannedIslandBayBanks_.erase(runoff, plannedIslandBayBanks_.end());
}

void RandomMapGenerator::ReserveIslandSeaLanes()
{
    plateauSeaPassages_.clear();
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
    // A coastal plateau can reclaim ground for its cliff toe beyond the
    // traced beach. Survey both banks far enough to find the middle of
    // these passages before a plateau can fill them from the side. Only
    // their central open-water cells are reserved; each bank stays editable.
    // The separate bridge pass can still connect permitted islands.
    constexpr int surveyDepth = 12;
    for (size_t i = 0; i < frontier.size(); ++i) {
        const auto at = frontier[i];
        const auto from = nearest[index(at)];
        if (from.distance >= surveyDepth) continue;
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
    islandSeaLanes_.resize(nearest.size());
    for (const auto at : frontier) {
        const auto* cell = GetCellAt(at.first,at.second);
        if (cell->IsoTileTypeIndex != WaterFillTile()) continue;
        const auto from = nearest[index(at)];
        int gap = 2*surveyDepth;
        for (const auto d : Neighbors) {
            const XY next{at.first+d.first,at.second+d.second};
            if (!GetCellAt(next.first,next.second)) continue;
            const auto peer = nearest[index(next)];
            if (peer.id && peer.id != from.id) gap = (std::min)(gap,from.distance+peer.distance);
        }
        // For narrow passages, late shoreline and decoration edits also
        // need the middle lane. Wider passages need this reservation only
        // when a new plateau can reclaim open water toward another island.
        constexpr int narrowPassage = 11;
        if (gap <= narrowPassage) {
            islandSeaLanes_[index(at)] = 1;
            ++reserved;
        } else if (gap < 2*surveyDepth && !islandSeaLanes_[index(at)]) {
            plateauSeaPassages_.push_back(at);
        }
    }
    DiagLog("ISLAND-SEA-LANES reserved=%d plateau=%zu",reserved,plateauSeaPassages_.size());
}

void RandomMapGenerator::LockPlateauSeaPassages(Snapshot& scene) const
{
    for (const auto at : plateauSeaPassages_) {
        const auto cell = scene.cells.find(at);
        if (cell == scene.cells.end() || cell->second.locked || cell->second.tile != WaterFillTile()) continue;
        cell->second.locked = true;
        cell->second.reservedSeaLane = true;
    }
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
    if (!HasRestrictedIslandCrossings()) return true;
    const int a = SourceIslandAt(first), b = SourceIslandAt(last);
    if (a && a == b) return true;
    if (!UsesIslandTeams() || !a || !b || islandTeamMasks_.empty()) return false;
    return (islandTeamMasks_[a] & islandTeamMasks_[b]) != 0;
}

bool RandomMapGenerator::HasRestrictedIslandCrossings() const
{
    return !sourceIslandLabels_.empty() && config_.connectivity < FullConnectivity;
}

bool RandomMapGenerator::UsesIslandTeams() const
{
    return !sourceIslandLabels_.empty() && config_.connectivity < FullConnectivity && NeedsTeamConnections();
}

bool RandomMapGenerator::NeedsRequiredLandConnections() const
{
    return !config_.editorSelection[0] && (NeedsTeamConnections()
        || NeedsInlandConnections() || (!sourceIslandLabels_.empty() && config_.connectivity >= FullConnectivity));
}

bool RandomMapGenerator::NeedsInlandConnections() const
{
    return config_.connectivity > 50 && !config_.editorSelection[0] && waterAmount_ > 0
        && !UsesIslandWaterLayout(config_.landType);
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

bool RandomMapGenerator::PlanPrimaryIslandRelief(bool allowSmallerStartingAreas)
{
    if (!UsesIslandWaterLayout(config_.landType) || config_.editorSelection[0]
        || primaryIslandIds_.empty() || !startingAreas_.empty() || !config_.playerCount) return false;
    const auto original = CaptureTerrainConnections();
    auto starts = FitStartingAreas(original, allowSmallerStartingAreas);
    if (starts.anchors.empty()) return false;

    if (starts.teams.empty()) {
        starts.teams = UsesIslandTeams() && starts.anchors.size() >= 2
            ? ChooseIslandTeams(original,starts.anchors) : SpatialStartingTeams(starts.anchors);
    }
    const auto& teams = starts.teams;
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
    const auto requiredSpacing = [&]() -> StartingIslandSpacing {
        using MapGenControls::StartDistribution;
        if (slots.size() < 2 || startingDistribution_ == StartDistribution::Random
            || std::any_of(slots.begin(),slots.end(),[&](int slot) { return slot != slots.front(); }))
            return {};
        if (startingDistribution_ == StartDistribution::Spread)
            return {diagonal*MapGenControls::SpreadDistance(static_cast<int>(slots.size()))-permittedDeficit,1};
        if (ordered.teams.empty()) return {};
        const int count = *std::max_element(ordered.teams.begin(),ordered.teams.end());
        if (count < 2 || slots.size()%count) return {};
        for (int team = 1; team <= count; ++team)
            if (std::count(ordered.teams.begin(),ordered.teams.end(),team) != static_cast<ptrdiff_t>(slots.size()/count))
                return {};
        // With equal team sizes, the spacing proof compares centroids.
        // Two centroids on the same crest stay within its bounding box.
        return {diagonal*(count == 2 ? .5 : .4)-permittedDeficit,static_cast<int>(slots.size()/count)};
    }();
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
        // A continent can be the shared mainland of most players. The
        // primary-island kit packs every assigned start onto one crest.
        // Keep the full mainland available for that group and let the
        // regional cliff planner form its separate highlands around it.
        if (config_.landType == RmLandType::Continent && std::any_of(islands.begin(),islands.end(),[&](int island) {
            return playerCounts[island] >= 3 && 2*playerCounts[island] > config_.playerCount;
        })) {
            DiagLog("START-ISLAND-DRAW group=%zu islands=%zu shared-mainland=1",group,islands.size());
            continue;
        }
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
            unsigned overlaps = 0, exposedShore = 0, structure = 0, water = 0, packing = 0, spacing = 0, exits = 0;
            const auto require = [](bool ok, unsigned& rejected) {
                rejected += !ok;
                return ok;
            };
            std::set<XY> editedCoast;
            const auto acceptLast = [&](const PrimaryIslandDraft& draft, const Snapshot* unverifiedDraft) {
                ++checks;
                auto trial = proposal;
                auto edits = editedCoast;
                for (const auto& entry : draft.edits) edits.insert(entry.first);
                if (!require(applyDraft(trial,draft),overlaps)) return false;
                auto packed = DraftStartingAreas(trial,slots,nextStyles);
                const auto crestsHaveExits = [&] {
                    // Ramps on a separate terrace do not serve the packed
                    // starts. Prove width and spread on the occupied crest.
                    return std::all_of(islands.begin(), islands.end(), [&](int island) {
                        const auto layout = MeasurePrimaryIslandRamps(trial, island, true, &packed.anchors);
                        return layout.MeetsWidth() && layout.MeetsDistribution();
                    });
                };
                if (!require(!packed.anchors.empty(),packing)
                    || !require(spacingDeficit(packed.anchors) <= permittedDeficit,spacing)
                    || !require(crestsHaveExits(),exits)
                    || !require(PreservesShoreCoverage(scene,trial,edits),exposedShore)
                    || !require(PreservesCliffDraft(original,trial,originalProof,false),structure)
                    || !require(WaterLandformsIntact(trial),water)) return false;
                packed.teams = ordered.teams;
                if (NeedsRequiredLandConnections() && !SelectRequiredIslandBridges(trial,true,&packed).connected) {
                    ++disconnected;
                    return false;
                }
                if (unverifiedDraft && !require(!HasHardTerrainIssues(*unverifiedDraft),structure)) return false;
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
                        rampCoasts,requiredSpacing,last ? PrimaryIslandApproval(acceptLast) : nullptr);
                if (reuseDry && cached == dryDrafts.end()) dryDrafts.emplace(id,draft);
                if (draft.edits.empty() || (!last && !applyDraft(proposal,draft))) break;
                if (!last) for (const auto& entry : draft.edits) editedCoast.insert(entry.first);
                candidates.push_back(std::move(draft));
            }
            if (checks && (overlaps || exposedShore || structure || water || packing || spacing || exits || disconnected))
                DiagLog("START-ISLAND-PROOF group=%zu flip=%d checked=%u fitted=%d overlap=%u shore=%u structure=%u water=%u packing=%u spacing=%u exits=%u network=%u",
                    group,flip,checks,!approved.cells.empty(),overlaps,exposedShore,structure,water,packing,spacing,exits,disconnected);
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

    if (!ApplyTerrainConnectionChanges(scene)) return false;
    primaryIslandRelief_ = std::move(styles);
    primaryIslandReliefCells_.assign(GetWorkCellCount(),0);
    for (const auto& draft : accepted) ReservePrimaryIslandRelief(draft,scene);
    return true;
}

bool RandomMapGenerator::FitsPrimaryIslandStarts(const Snapshot& scene, int island, int players,
    IslandRelief relief, int minimumLand, const std::vector<XY>* raisedCells)
{
    // Both cliff planners use the same packer as final waypoint placement.
    // A large but narrow crest can still be unusable for a compact start.
    std::vector<IslandRelief> styles(sourceIslandSizes_.size(),IslandRelief::Flat);
    styles[island] = relief;
    auto starts = DraftStartingAreas(scene,std::vector<int>(players,island),styles,nullptr,raisedCells);
    if (starts.anchors.empty()) return false;
    if (relief != IslandRelief::WaterCliffs) return true;

    const auto coast = MeasureIslandCoast(scene,starts.anchors.front());
    const bool fits = coast.FitsRaisedCoast(minimumLand);
    DiagLog("PRIMARY-ISLAND-COAST id=%d cliff=%d/%d wet=%d dry=%d land=%d minimum=%d ok=%d",
        island,coast.cliffEdges,coast.edges,coast.wetCliffEdges,coast.dryCliffFeet,coast.dryCells,minimumLand,fits);
    return fits;
}

RandomMapGenerator::PrimaryIslandDraft RandomMapGenerator::DraftPrimaryIslandRelief(
    const Snapshot& original, const std::vector<std::vector<Placement>>& shoreRings,
    int id, int players, IslandRelief relief, uint32_t seed, int partnerLand, bool preferDesignedCoast,
    const std::vector<IslandRampCoast>& rampCoasts, StartingIslandSpacing spacing,
    const PrimaryIslandApproval& accept)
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
    std::vector<float> crestScores(depth.size());
    const double crestWidth = 1.15*std::sqrt(crestTarget);
    const auto cliffWave = config_.CliffWaveProfile();
    for (const auto at : land) {
        const auto pos = index(at);
        if (depth[pos] < 3) continue;
        const int x = at.first-center.first+rx+1, y = at.second-center.second+ry+1;
        // A constant clearance copies a straight source coast onto the
        // crest. Plan variable room for shoulders before growing the mask,
        // so packing the same area can turn inland onto a different bearing.
        double setback;
        if (wetCoast) {
            // This crest must place native water faces and two complete
            // coastal landings. Survey its existing approach band before
            // choosing which reaches keep a dry shore during the seal.
            const double broad = TerrainWaveNoise(at.first,at.second,25,grain ^ 0x5CD7u,cliffWave) / 128.;
            const double shoulder = TerrainWaveNoise(at.first,at.second,14,grain ^ 0x6A39u,cliffWave) / 128.;
            setback = std::clamp(7.+10.*broad+5.*shoulder,3.,17.);
        } else setback = MapGenLandformOutline::PreferredBankGap(at.first,at.second,crestWidth,3.,grain ^ 0x5CD7u);
        const double close = (std::max)(0.0, setback - depth[pos]);
        crestScores[pos] = field[x+stride*y] + 3.0f/depth[pos] + static_cast<float>(close * close * .13);
    }
    const auto rank = [&](XY at) {
        return crestScores[index(at)];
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
    upper = naturalCrest;
    std::set<XY> contour;
    for (const auto at : land) if (upper[index(at)]) contour.insert(at);
    const auto rim = MapGenContours::OutsideRim(contour);
    if (rim.empty()) return {};
    struct Mouth { XY crest, outward; int direction, rank, apronIntrusions, station; };
    std::vector<Mouth> mouths;
    const auto shoulder = [](XY center, XY outward, int row, int lane) {
        return XY{center.first+outward.first*row+outward.second*lane,
            center.second+outward.second*row+outward.first*lane};
    };
    // The native wall follows the exterior of the main connected crest.
    // Survey its ramp sites directly, including their order on the rim.
    for (size_t station = 0; station < rim.size(); ++station) {
        const int direction = MapGenContours::RimOutward(rim[station],rim[(station+1)%rim.size()]);
        const auto at = MapGenContours::RimLandCell(rim[station],direction);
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
        mouths.push_back({at,d,direction,2*changes+jitter+8*movedStartingCells,intrusion,static_cast<int>(station)});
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
                const int perimeter = static_cast<int>(rim.size());
                int nearest = perimeter;
                for (const auto& other : selected) {
                    const int gap = std::abs(mouth.station-other.station);
                    nearest = (std::min)({nearest,gap,perimeter-gap});
                }
                // A cluster on one headland leaves a long unsupported arc
                // between the final outlets. Leave room on both sides early.
                const int separationCost = 2*(std::max)(0,perimeter/static_cast<int>(goal)-nearest);
                const int cost = mouth.rank+52*bySide[mouth.direction]+apronWeight*mouth.apronIntrusions+separationCost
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
    {
        // Pick both the cliff direction and room for the exits while
        // everything is still a height mask. A bend may spend space on
        // either side between the planned ramps, but not their landings.
        std::vector<uint8_t> reserved(depth.size());
        for (const auto& mouth : reservedMouths)
            for (int row = -4; row <= 7; ++row) for (int lane = -5; lane <= 5; ++lane) {
                const auto at = shoulder(mouth.crest,mouth.outward,row,lane);
                if (inside(at)) reserved[index(at)] = 1;
            }
        const auto canBend = [&](XY at,bool raise) {
            if (!inside(at) || reserved[index(at)] || depth[index(at)] < 4) return false;
            if (raise) return true;
            return std::none_of(startingAnchors.begin(),startingAnchors.end(),[&](XY anchor) {
                return std::abs(at.first-anchor.first) <= 5 && std::abs(at.second-anchor.second) <= 5;
            });
        };
        const auto bends = MapGenContours::ShapeCliffHeadings(contour, grain, minimumContour, canBend,12,0,config_.CliffWaveProfile());
#if RMG_DEV
        if (GetEnvironmentVariableA("RMG_CAPTURE_PRIMARY_RELIEF_OUTLINE",nullptr,0)) {
            const auto path = outputDir_ + L"primary-relief-" + std::to_wstring(id)
                + (wetCoast ? L"-wet.txt" : L"-dry.txt");
            std::ofstream outline(path.c_str());
            for (const auto at : land)
                outline << at.first << ' ' << at.second << ' ' << int(naturalCrest[index(at)])
                    << ' ' << contour.count(at) << '\n';
        }
#endif
        if (bends.fitted) {
            std::fill(naturalCrest.begin(),naturalCrest.end(),0);
            proposed.clear();
            for (const auto at : contour) {
                naturalCrest[index(at)] = 1;
                proposed.emplace_back(GetCellAt(at.first,at.second),high);
            }
            upper = naturalCrest;
        }
        DiagLog("PRIMARY-ISLAND-CONTOUR-SHAPE id=%d wet=%d reaches=%d paths=%d turn=%d raster=%d macro-bends=%d",
            id,wetCoast,bends.reaches,bends.paths,bends.shaped,bends.raster,bends.fitted);
    }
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
    const auto finish = [&](const Snapshot& trial, size_t upperArea, const Snapshot* unverifiedDraft) -> PrimaryIslandDraft {
        if (wetCoast && std::any_of(plannedIslandBayBanks_.begin(),plannedIslandBayBanks_.end(),[&](XY at) {
            if (SourceIslandAt(at,0) != id) return false;
            const auto cell = trial.cells.find(at);
            return cell != trial.cells.end() && !IsDryIslandCell(trial,cell->second);
        })) return {};
        // Every silhouette and native fallback uses the same measured
        // outlets. Recheck when style edits change a ramp or its crest.
        const auto ramps = MeasurePrimaryIslandRamps(trial,id);
        if (!fitsExits(ramps)) return {};
        const auto contours = CliffDirectionRuns(trial,Check(trial));
        if (std::any_of(contours.begin(),contours.end(),[&](const NativeDirectionRun& run) {
            return std::any_of(run.steps.begin(),run.steps.end(),[&](const NativeDirectionStep& step) {
                const auto& piece = step.piece;
                const auto& shape = trial.shapes.at(piece.tile);
                return shape.kind == Kind::Ramp && std::any_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                    const auto old = coast.cells.find({piece.x+frame.x,piece.y+frame.y});
                    return old == coast.cells.end() || old->second.tile != piece.tile
                        || old->second.sub != frame.sub || old->second.level != piece.datum+frame.z;
                });
            });
        })) return {};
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
        if (result.edits.empty()) return {};
        if (accept) {
            const Timing::Step measured(timing,ProveRoutes);
            if (!accept(result,unverifiedDraft)) return {};
        }
        else if (unverifiedDraft && HasHardTerrainIssues(*unverifiedDraft)) return {};
        return result;
    };
    const auto finishBeforeRoutes = [&](const Snapshot& trial, size_t upperArea, bool needsAudit = false) -> PrimaryIslandDraft {
        // Prove the unstyled draft first. A disconnected island has no
        // route to protect, and there is no benefit to restyling each
        // translated copy while searching for a compatible landing.
        auto raw = finish(trial,upperArea,needsAudit ? &trial : nullptr);
        if (raw.edits.empty()) return {};
        if (!wetCoast || !CliffStyleRuns(trial).empty()) {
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
            // The ramp images already exist in this accepted draft. Use
            // the finished contour rules so the first wheel routes do not
            // freeze a long straight wall that continues across a ramp.
            const int changes = RefineCliffContours(styled,proof,CliffContourPass::Finish,
                [&](const Snapshot& proposal) { return buildableFloor(proposal) >= required; });
            if (changes) {
                for (auto& entry : styled.cells) entry.second.locked = trial.cells.at(entry.first).locked;
                if (FitsPrimaryIslandStarts(styled,id,players,relief,minimumIsland)) {
                    auto result = finish(styled,upperArea,nullptr);
                    if (!result.edits.empty()) {
                        DiagLog("PRIMARY-ISLAND-STYLE id=%d changes=%d",id,changes);
                        return result;
                    }
                }
            }
        }
        return raw;
    };
    bool mixedCoastTried = false;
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
        const auto finishPacked = [&](const Snapshot& packed) -> PrimaryIslandDraft {
            {
                const Timing::Step measured(timing,PackFloor);
                if (!FitsPrimaryIslandStarts(packed,id,players,relief,minimumIsland)) return {};
            }
            return finishBeforeRoutes(packed,upperArea);
        };
        if (!wetCoast) return finishPacked(trial);
        // Seal, pack and prove the routes as one trial. A partial coast
        // can fail after sealing; the same dry draft can still fit a full
        // wet coast without changing its ramp sites.
        const auto seal = [&](bool mixed, unsigned shoreSeed, bool& retry) -> PrimaryIslandDraft {
            auto sea = trial;
            {
                const Timing::Step measured(timing,SealCoast);
                for (const auto at : workingShelf) {
                    auto& cell = sea.cells.at(at);
                    if (mixed && SourceIslandAt(at,0) == id) continue;
                    if (cell.level == baseLevel_ && !sea.shapes.count(cell.tile) && !cell.ramp && !fittedApron.count(at)) {
                        cell.tile = WaterFillTile();
                        cell.sand = false;
                    }
                }
                if (!StagePrimaryIslandWetCoast(coast,sea,id,shoreSeed,fittedApron,retry,mixed)) return {};
            }
            return finishPacked(sea);
        };
        bool retry = false;
        if (!mixedCoastTried && area >= 2*crestTarget) {
            mixedCoastTried = true;
            auto partial = seal(true,seed,retry);
            if (!partial.edits.empty()) return partial;
        }
        auto complete = seal(false,seed,retry);
        if (complete.edits.empty() && retry) complete = seal(false,seed ^ 0x84511u,retry);
        return complete;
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
            walls = StageCliffHeightfield(canvas,shape,id);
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
        FitNativeStartingIsland(nativeCanvas,id,players,relief,crestTarget,minimumIsland,center,seed,spacing,
            [&](const Snapshot& trial, bool needsAudit) {
                const auto crest = std::count_if(trial.cells.begin(),trial.cells.end(),[&](const auto& entry) {
                    return entry.second.level == high && SourceIslandAt(entry.first,0) == id;
                });
                result = finishBeforeRoutes(trial,crest,needsAudit);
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

Snapshot RandomMapGenerator::StageCliffHeightfield(const Snapshot& original,
    const std::vector<std::pair<MapCell*,int>>& heights, int island,const std::set<XY>* editable)
{
    const auto writable = [&](XY at) { return editable ? editable->count(at) != 0 : SourceIslandAt(at,0) == island; };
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
    // CliffPass can visit adjacent cells recursively. Enable only the
    // ground that owns this heightfield, with the existing rim as context.
    std::vector<MapCell*> land;
    for (const auto& entry : saved) {
        const auto& planned = original.cells.at(entry.at);
        entry.cell->IsoTileTypeIndex = planned.tile;
        entry.cell->Height = static_cast<uint8_t>(planned.sub);
        entry.cell->Level = planned.level;
        entry.cell->SlopeIndex = static_cast<uint8_t>(planned.ramp);
        auto& active = WorkAt(entry.at.first,entry.at.second).Byte(74);
        active = writable(entry.at) && !planned.locked && !entry.cell->SlopeIndex;
        if (active && editable) {
            entry.cell->IsoTileTypeIndex = 0;
            entry.cell->Height = 0;
        }
        active &= IsPlaceholderTile(entry.cell);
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
        if (editable && writable(entry.at) && !out.tile && out.level == entry.value.Level && !out.ramp)
            out = original.cells.at(entry.at);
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
        if (!writable(cell.first) || (shape != draft.shapes.end() && shape->second.kind != Kind::Cliff))
            cell.second.locked = true;
    }
    const auto previous = Check(original);
    // Use the same local commit windows as the region pass. Most wall
    // faults are at a few joins; each trial only needs their native rim.
    const auto proof = RepairRegionWindows(draft,128,8,RepairScope::Cliffs).after;
    if (!PreservesHardConstraints(original,draft,previous,proof)) {
        const auto issue = std::find_if(proof.issues.begin(),proof.issues.end(),[](const Issue& i) { return i.hard; });
        DiagLog("CLIFF-FIELD rejected island=%d code=%s at=%d,%d",island,issue->code.c_str(),issue->x,issue->y);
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
    // The team starts already share their source island in this mode.
    if (UsesIslandTeams() && config_.landType == RmLandType::TeamContinent) return;
    const int side = size_.workSide;
    const bool pave = config_.highwayDensity > 0 && pavedRoadsIndex_ >= 0 && pavedRoadEndsIndex_ >= 0;
    // A wide shore mouth also gives a timber high bridge room for its
    // bridge wall, low green apron and descent into the existing island.
    const bool wideApproaches = pave || ElevatedBridgeBankRows() > 0;
    const std::set<XY> bayWater(plannedIslandBayWater_.begin(),plannedIslandBayWater_.end());
    // Full connectivity includes every main island. When teams have
    // separate islands, the closest pair of banks can exceed the reach
    // used by the ordinary shore survey. Use longer tapered approaches
    // only after the shorter passages have had the chance to connect them.
    constexpr int ordinaryGap = 43;
    constexpr int extendedBankReach = 27;
    const bool extendedTeamPassages = config_.landType == RmLandType::TeamContinent
        && config_.connectivity >= FullConnectivity && primaryIslandIds_.size() > 2;
    const int maximumGap = extendedTeamPassages
        ? 2 * extendedBankReach + MapGenBridgeTiles::LowMaximumWater - 6 : ordinaryGap;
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
            if (before && before != island && length >= 4 && length <= maximumGap) {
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
    struct ShoreAddition { XY at; int island, priorTile, priorHeight, priorIsland; };
    struct CoastCrossing { Passage passage; XY center; size_t additions; bool bypass; };
    struct PassageDraft {
        std::vector<ShoreAddition> additions;
        std::vector<CoastCrossing> passages;
        bool connected = false;
    };
    const bool mayFitCompact = extendedTeamPassages;
    std::vector<int> requiredIslands;
    if (mayFitCompact) {
        const int mainIslandMinimum = MainIslandMinimum();
        for (size_t id = 1; id < sourceIslandSizes_.size(); ++id)
            if (sourceIslandSizes_[id] >= mainIslandMinimum
                || std::find(primaryIslandIds_.begin(), primaryIslandIds_.end(), id) != primaryIslandIds_.end())
                requiredIslands.push_back(static_cast<int>(id));
    }
    const auto apply = [&](const ShoreAddition& addition, bool advance) {
        const auto [x,y] = addition.at;
        auto* cell = GetCellAt(x,y);
        cell->IsoTileTypeIndex = advance ? 0 : addition.priorTile;
        cell->Height = advance ? 0 : addition.priorHeight;
        sourceIslandLabels_[x + side*y] = advance ? addition.island : addition.priorIsland;
        primaryIslandFootprint_.cells += advance ? 1 : -1;
    };
    const auto retract = [&](const PassageDraft& draft) {
        for (auto edit = draft.additions.rbegin(); edit != draft.additions.rend(); ++edit)
            apply(*edit, false);
    };
    const auto drawPassages = [&](bool compact) {
        PassageDraft draft;
        auto order = passages;
        std::sort(order.begin(), order.end(), [ordinaryGap, compact](const Passage& a, const Passage& b) {
            if ((a.length > ordinaryGap) != (b.length > ordinaryGap)) return a.length <= ordinaryGap;
            if (a.wide != b.wide) return compact ? !a.wide : a.wide;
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
            for (const auto& passage : order) {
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
                const bool extended = passage.length > ordinaryGap;
                const int firstLimit = extended ? extendedBankReach : 19;
                const int lastLimit = extended ? extendedBankReach : 21;
                const int minimumFirst = extended ? (std::max)(firstTip,addLand-lastLimit) : firstTip;
                const int maximumFirst = (std::min)(firstLimit,addLand-lastTip);
                if (minimumFirst > maximumFirst) continue;
                const int firstReach = std::clamp(preferred,minimumFirst,maximumFirst);
                const int lastReach = addLand-firstReach;
                if (lastReach > lastLimit) continue;
                std::vector<std::pair<XY,int>> additions;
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
                            if (!sea(at) || bayWater.count(at) || PrimaryIslandEdgeDistance(at) <= kPrimaryIslandEdgeLimit) {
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
                if (!fits || static_cast<int>(additions.size()) > primaryIslandFootprint_.MaximumCells()-primaryIslandFootprint_.cells)
                    continue;
                for (const auto& [at,island] : additions) {
                    const auto* cell = GetCellAt(at.first,at.second);
                    const auto oldLabel = sourceIslandLabels_[at.first + side*at.second];
                    const ShoreAddition addition{at,island,cell->IsoTileTypeIndex,cell->Height,oldLabel};
                    draft.additions.push_back(addition);
                    apply(addition, true);
                }
                joined.insert(ids);
                connected.Join(passage.a, passage.b);
                for (auto& cut : routesWithoutCliffIsland)
                    if (cut.first != passage.a && cut.first != passage.b) cut.second.Join(passage.a,passage.b);
                centers.push_back(center);
                draft.passages.push_back({passage,center,additions.size(),bypass});
            }
        }
        const int root = requiredIslands.empty() ? 0 : connected.Root(requiredIslands.front());
        draft.connected = std::all_of(requiredIslands.begin(), requiredIslands.end(), [&](int island) {
            return connected.Root(island) == root;
        });
        return draft;
    };

    auto layout = drawPassages(false);
    if (mayFitCompact && !layout.connected) {
        // Wide paved-capable banks take more source land. If they split the
        // required island network, fit compact approaches to the same
        // coast under the original coverage cap. Keep that draft only if
        // every required source island gains a planned crossing path.
        retract(layout);
        auto compact = drawPassages(true);
        if (compact.connected) layout = std::move(compact);
        else {
            retract(compact);
            for (const auto& edit : layout.additions) apply(edit, true);
        }
    }
    for (const auto& [passage,center,added,bypass] : layout.passages) {
        DiagLog("ISLAND-COAST islands=%d,%d center=%d,%d original=%d added=%zu wide=%d",
            passage.a, passage.b, center.first, center.second, passage.length, added, passage.wide);
        if (bypass) DiagLog("ISLAND-COAST-BYPASS islands=%d,%d",passage.a,passage.b);
    }
}

std::vector<std::vector<XY>> RandomMapGenerator::IslandConnectionTargets(
    const Snapshot& scene, const WheelNetwork& routes, const StartingAreaPlan* plannedStarts) const
{
    if (!NeedsRequiredLandConnections()) return {};
    const bool inland = NeedsInlandConnections();
    const bool full = inland || (!sourceIslandLabels_.empty() && config_.connectivity >= FullConnectivity);
    const auto& teams = plannedStarts ? plannedStarts->teams : startingTeams_;
    if (!full && teams.empty()) return {};
    std::vector<std::vector<XY>> groups(full ? 1 : *std::max_element(teams.begin(),teams.end()));
    const size_t count = plannedStarts ? plannedStarts->anchors.size() : startingPoints_.size();
    for (size_t i = 0; i < count; ++i) {
        const auto at = plannedStarts ? plannedStarts->anchors[i] : XY{startingPoints_[i].coords.X,startingPoints_[i].coords.Y};
        groups[full ? 0 : teams[i]-1].push_back(at);
    }
    if (!full) return groups;
    if (inland) {
        // A river divides geographical banks even when a bridge passes over
        // it. Within each bank, choose a witness from its largest wheel route
        // so an isolated decorative ledge does not stand in for the landmass.
        const int side = size_.workSide;
        const auto index = [=](XY at) { return at.first + side * at.second; };
        std::vector<uint8_t> dry(static_cast<size_t>(side) * side, 0);
        for (const auto& [at,cell] : scene.cells)
            if (!cell.builtIsland && InsideLocalSize(scene,at,cell) && !IsWetSurface(scene,cell)) dry[index(at)] = 1;
        constexpr XY orthogonal[] = {{0,-1},{1,0},{0,1},{-1,0}};
        std::vector<XY> bank;
        const int minimum = MainIslandMinimum();
        for (const auto& entry : scene.cells) {
            const auto first = entry.first;
            if (!dry[index(first)]) continue;
            dry[index(first)] = 0;
            bank.assign(1,first);
            for (size_t i = 0; i < bank.size(); ++i) for (const auto offset : orthogonal) {
                const XY next{bank[i].first+offset.first,bank[i].second+offset.second};
                if (next.first < 0 || next.second < 0 || next.first >= side || next.second >= side) continue;
                auto& remaining = dry[index(next)];
                if (!remaining) continue;
                remaining = 0;
                bank.push_back(next);
            }
            if (bank.size() < static_cast<size_t>(minimum)) continue;
            struct Reach { int size = 0; XY witness{}; };
            std::map<int,Reach> reaches;
            for (const auto at : bank) {
                const int component = routes.Component(at);
                if (component >= 0 && !reaches[component].size++) reaches[component].witness = at;
            }
            if (reaches.empty()) continue;
            const auto largest = std::max_element(reaches.begin(),reaches.end(),
                [](const auto& a,const auto& b) { return a.second.size < b.second.size; });
            if (std::find(groups.front().begin(),groups.front().end(),largest->second.witness) == groups.front().end())
                groups.front().push_back(largest->second.witness);
        }
        return groups;
    }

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
    const bool includeRepairs = !NeedsInlandConnections();
    const WheelNetwork routes(scene,occupied,false,includeRepairs);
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
    const bool preferSurveyedReach = planPaving && !plannedStarts && startingAreas_.empty()
        && NeedsInlandConnections() && !NeedsHighwayCliffCrossing();
    const auto adjustedSpan = [&](const LowBridgeSite& site) {
        if (!preferSurveyedReach) return site.length;
        const XY center{site.x + site.dx*(site.length/2) + site.dy,
                        site.y + site.dy*(site.length/2) + site.dx};
        // Use the short crossing surveyed by the river planner when the
        // real three-lane bridge fits there. Leave the nearby bank free
        // to grow its planned bends and cap the tradeoff in deck length.
        const bool prepared = std::any_of(riverCourses_.begin(),riverCourses_.end(),[&](const RiverCourse& course) {
            const auto at = course.bridgeReach;
            return at.first >= 0 && std::abs(at.first-center.first) + std::abs(at.second-center.second) <= 4;
        });
        return site.length - (prepared ? 4 : 0);
    };
    const auto bySpan = [&](const LowBridgeSite& a, const LowBridgeSite& b) {
        return std::tuple{adjustedSpan(a),a.rank} < std::tuple{adjustedSpan(b),b.rank};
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
    const auto supportsRequiredBank = [&](XY at) {
        // A built-island mark can share a large original shore component.
        // Inland maps have no source-island labels, so use the landing's
        // own mark there; island maps still require original source land.
        const auto cell = scene.cells.find(at);
        const bool mainlandLanding = NeedsInlandConnections() && cell != scene.cells.end() && !cell->second.builtIsland;
        return banks.SupportsWoodBridge(at) || ((mainlandLanding || SourceIslandAt(at, 0)) && banks.Supports(at));
    };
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
                || !supportsRequiredBank(ends.first) || !supportsRequiredBank(ends.last)) continue;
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
    const auto survey = SurveyElevatedBridges(elevated,proof.pieces,false,true,plannedStarts);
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
            || !supportsRequiredBank(a) || !supportsRequiredBank(b)) continue;
        Snapshot trial;
        std::set<XY> bankRoute;
        if (ProveElevatedWoodBridge(elevated,survey,span,trial,bankRoute) != WoodBridgeFit::Accepted) continue;
        const WheelNetwork stagedRoutes(trial,occupied,false,includeRepairs);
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
    auto plan = SelectRequiredIslandBridges(scene,true);
    const bool inland = NeedsInlandConnections();
    if (inland && !plan.connected) {
        // A later survey can still leave a bank unlinked. Offer the exact
        // crossings reserved before shore work to the native placement
        // check as well as the newly surveyed spans.
        for (const auto& bridge : requiredIslandBridges_.low) {
            if (std::none_of(plan.low.begin(),plan.low.end(),[&](const LowBridgeSite& current) {
                return BridgeFootprintsOverlap(current,bridge);
            })) plan.low.push_back(bridge);
        }
    }
    requiredIslandBridges_ = std::move(plan);
    islandBridgeReservations_.insert(requiredIslandBridges_.elevatedFootprint.begin(),
                                     requiredIslandBridges_.elevatedFootprint.end());
    std::map<int,std::set<XY>> approaches;
    if (!inland) {
        const WheelNetwork routes(scene);
        for (const auto& group : IslandConnectionTargets(scene,routes))
            for (const auto at : group) approaches[SourceIslandAt(at)].insert(at);
    }
    for (const auto& bridge : requiredIslandBridges_.elevated) {
        DiagLog("ISLAND-ELEVATED-PLAN from=%d,%d to=%d,%d",
            bridge.heads[0].first,bridge.heads[0].second,bridge.heads[1].first,bridge.heads[1].second);
        if (!inland) for (const auto landing : bridge.landings)
            approaches[SourceIslandAt(landing)].insert(landing);
    }
    for (const auto& bridge : requiredIslandBridges_.low) {
        const auto ends = Landings(bridge);
        DiagLog("ISLAND-LOW-PLAN from=%d,%d to=%d,%d",ends.first.first,ends.first.second,
            ends.last.first,ends.last.second);
        if (!inland) {
            approaches[SourceIslandAt(ends.first)].insert(ends.first);
            approaches[SourceIslandAt(ends.last)].insert(ends.last);
        }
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
    if (inland && !startingPoints_.empty()) {
        // Reserve a wheel route from the starts to the main banks while the
        // low bridge approaches are still flat. The search can cross bridge
        // decks. Only dry ground needs a separate relief reservation.
        const WheelNetwork routes(scene, OccupiedLandCells(scene), true, false);
        std::set<XY> cliffToes;
        if (!waterfallApron_.empty()) {
            const auto bareGrade = [&](const Cell& cell) {
                return !cell.ramp && !scene.shapes.count(cell.tile);
            };
            for (const auto& [at, cell] : scene.cells) {
                if (!IsReservedWaterfallApron(at.first, at.second) || !bareGrade(cell)) continue;
                const bool nearDrop = std::any_of(std::begin(Neighbors), std::end(Neighbors), [&](XY offset) {
                    const auto peer = scene.cells.find({at.first + offset.first, at.second + offset.second});
                    return peer != scene.cells.end() && peer->second.level <= cell.level - 4 && bareGrade(peer->second);
                });
                if (!nearDrop) continue;
                // A two-cell native toe plus the route's own dry verge
                // need room around this already surveyed terrace lip.
                for (int y = -3; y <= 3; ++y) for (int x = -3; x <= 3; ++x)
                    cliffToes.emplace(at.first + x, at.second + y);
            }
        }
        std::set<XY> routeCells;
        for (const auto& group : IslandConnectionTargets(scene, routes)) {
            std::map<int, std::vector<XY>> reachable;
            for (const auto at : group) {
                const int component = routes.Component(at);
                if (component >= 0) reachable[component].push_back(at);
            }
            for (const auto& entry : reachable) {
                const auto& targets = entry.second;
                if (targets.size() < 2) continue;
                const auto shortest = routes.RoutesFrom(targets.front());
                std::optional<WheelNetwork::RouteTree> clearOfCliffToes;
                for (size_t i = 1; i < targets.size(); ++i) {
                    const auto target = targets[i];
                    if (cliffToes.empty()) {
                        routes.ReserveRoute(shortest, target, routeCells);
                        continue;
                    }
                    std::set<XY> path;
                    routes.ReserveRoute(shortest, target, path);
                    if (std::any_of(path.begin(), path.end(), [&](XY at) { return cliffToes.count(at); })) {
                        // Replan only paths that would occupy unfinished rock
                        // work. Paths on existing native terrain keep the
                        // ordinary wheel search's choice and reservations.
                        if (!clearOfCliffToes) clearOfCliffToes = routes.RoutesFrom(targets.front(), cliffToes);
                        routes.ReserveRoute(*clearOfCliffToes, target, routeCells);
                    } else routeCells.merge(path);
                }
            }
        }
        for (const auto at : routeCells) {
            if (!IsWetSurface(scene, scene.cells.at(at))) protectedLandRouteCells_.insert(at);
        }
    }
    // A route's one-cell verge must not freeze the unfinished native wall
    // along a waterfall shelf. The route itself remains reserved.
    std::set<XY> waterfallWallRoom;
    if (UsesIslandWaterLayout(config_.landType) && !waterfallApron_.empty()) for (const auto& [at, cell] : scene.cells) {
        if (!IsReservedWaterfallApron(at.first, at.second) || cell.ramp || scene.shapes.count(cell.tile)) continue;
        const bool nearDrop = std::any_of(std::begin(Neighbors), std::end(Neighbors), [&](XY offset) {
            const auto peer = scene.cells.find({at.first + offset.first, at.second + offset.second});
            return peer != scene.cells.end() && peer->second.level <= cell.level - 4
                && !peer->second.ramp && !scene.shapes.count(peer->second.tile);
        });
        if (nearDrop) for (int y = -3; y <= 3; ++y) for (int x = -3; x <= 3; ++x)
            waterfallWallRoom.emplace(at.first + x, at.second + y);
    }
    for (const auto at : protectedLandRouteCells_) {
        const auto path = scene.cells.find(at);
        if (path == scene.cells.end()) continue;
        for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
            const XY shoulder{at.first+x,at.second+y};
            const auto cell = scene.cells.find(shoulder);
            if (cell == scene.cells.end()) continue;
            if (shoulder != at && waterfallWallRoom.count(shoulder)) continue;
            // An inland wheel path needs its own grade and its dry verge.
            // Reserving neighbouring river cells or another terrace can
            // freeze an unfinished wet-cliff joint throughout every retry.
            // Actual span and landing footprints were reserved separately.
            if (inland && shoulder != at
                && (cell->second.level != path->second.level || IsWetSurface(scene, cell->second))) continue;
            islandBridgeReservations_.insert(shoulder);
        }
    }
    DiagLog("ISLAND-PLAN connectivity=%d reserved-crossings=%zu elevated=%zu connected=%d",
        config_.connectivity,requiredIslandBridges_.low.size(),requiredIslandBridges_.elevated.size(),
        requiredIslandBridges_.connected);
}

void RandomMapGenerator::PlaceRequiredIslandBridges(bool elevatedOnly, BridgeRepairHutTiming huts)
{
    if (!NeedsRequiredLandConnections()
        || (elevatedOnly && requiredIslandBridges_.elevated.empty())) return;
    auto scene = CaptureTerrainConnections();
    const bool includeRepairs = !NeedsInlandConnections();
    WheelNetwork routes(scene, OccupiedLandCells(scene),false,includeRepairs);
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
            if (!TryPlaceLowBridge(bridge, true, huts)) {
                DiagLog("ISLAND-BRIDGE landing changed from=%d,%d to=%d,%d",
                    ends.first.first,ends.first.second,ends.last.first,ends.last.second);
                continue;
            }
            DiagLog("ISLAND-BRIDGE built from=%d,%d to=%d,%d",ends.first.first,ends.first.second,ends.last.first,ends.last.second);
            scene = CaptureTerrainConnections();
            routes = WheelNetwork(scene, OccupiedLandCells(scene),false,includeRepairs);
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
            routes = WheelNetwork(scene,OccupiedLandCells(scene),false,includeRepairs);
            if (!needsBridges()) break;
        }
    };
    if (elevatedOnly) {
        buildElevated(requiredIslandBridges_);
        return;
    }
    const size_t originalBridges = placedBridges_.size();
    if (needsBridges()) place(requiredIslandBridges_.low);
    if (needsBridges()) {
        const auto plan = SelectRequiredIslandBridges(scene);
        buildElevated(plan);
        if (needsBridges()) place(plan.low);
    }
    if (placedBridges_.size() != originalBridges) ProtectWoodBridgeLandings();
}

void RandomMapGenerator::AuditIslandConnections(const Snapshot& scene, std::vector<Issue>& issues,
    const WheelNetwork* repairableRoutes) const
{
    if ((sourceIslandLabels_.empty() && !NeedsRequiredLandConnections()) || config_.editorSelection[0]) return;
    std::optional<WheelNetwork> local;
    const bool repairable = !NeedsInlandConnections();
    const auto& routes = repairable && repairableRoutes ? *repairableRoutes
        : local.emplace(scene,OccupiedLandCells(scene),false,repairable);
    const auto groups = IslandConnectionTargets(scene,routes);
    const char* missingLink = NeedsInlandConnections() ? "inland_land_link_missing"
        : sourceIslandLabels_.empty() ? "starting_team_link_missing" : "island_link_missing";
    for (size_t i = 0; i < groups.size(); ++i) {
        const auto& group = groups[i];
        if (group.size() < 2) continue;
        const auto start = group.front();
        const int component = routes.Component(start);
        for (const auto at : group) {
            const int target = routes.Component(at);
            if (component >= 0 && target == component) continue;
            issues.push_back({missingLink,at.first,at.second,-1,-1,component,target});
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
