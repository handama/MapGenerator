#include "pch.h"
#include "MapGen.h"
#include "MapGenTiming.h"

namespace {
    int CellX(const MapCell* c) { return static_cast<int16_t>(c->MapCoords & 0xffff); }
    int CellY(const MapCell* c) { return static_cast<int16_t>(static_cast<uint32_t>(c->MapCoords) >> 16); }
}
#include "MapGenRoadConnections.h"
#include "MapGenHillSurface.h"
#include "MapGenPathStyle.h"
#include "MapGenWoodBridges.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace {
    struct TrailInventory {
        struct Port { int x,y,z,end; const MapGenRoads::Art* art; };
        using PortKey = std::tuple<int,int,int,int>;
        std::vector<MapGenRoads::Art> catalogue;
        std::map<PortKey,Port> ports;
        std::vector<std::tuple<int,int,int>> cells;
    };
    class TrailInfluenceField {
        static constexpr int Levels = 13;
        static constexpr int BlockSide = 16;
        static constexpr int DistanceReach = 8;
        static constexpr int DensityReach = 6;
        using Position = std::tuple<int,int,int>;
        struct Cell {
            // In a Chebyshev ring of radius eight there are at most 64
            // distinct source cells. The mask retains the nearest ring.
            std::array<uint8_t,DistanceReach+1> rings{};
            uint8_t density = 0;
            uint16_t occupiedRings = 0;
        };
        using Block = std::array<Cell,BlockSide*BlockSide>;
        int side_ = 0, blockSide_ = 0, peak_ = 64;
        std::array<int,Levels> sources_{};
        std::vector<std::unique_ptr<Block>> blocks_;
        std::vector<Position> roads_;

        static auto Order(const Position& road) {
            const auto [x,y,z] = road;
            return std::pair{x+y,x};
        }
        size_t BlockIndex(int x,int y,int layer) const {
            return (static_cast<size_t>(layer)*blockSide_+y)*blockSide_+x;
        }
        const Cell* Read(int x,int y,int layer) const {
            if (!HasSources(layer) || static_cast<unsigned>(x) >= static_cast<unsigned>(side_)
                || static_cast<unsigned>(y) >= static_cast<unsigned>(side_)) return nullptr;
            const auto& block = blocks_[BlockIndex(x/BlockSide,y/BlockSide,layer)];
            return block ? &(*block)[x%BlockSide+BlockSide*(y%BlockSide)] : nullptr;
        }
        void Add(Position road,int delta) {
            const auto [x,y,z] = road;
            const int left = (std::max)(0,x-DistanceReach), right = (std::min)(side_-1,x+DistanceReach);
            const int top = (std::max)(0,y-DistanceReach), bottom = (std::min)(side_-1,y+DistanceReach);
            for (int layer = (std::max)(0,z-1); layer <= (std::min)(Levels-1,z+1); ++layer) {
                sources_[layer] += delta;
                for (int by = top/BlockSide; by <= bottom/BlockSide; ++by) {
                    const int y0 = by*BlockSide;
                    const int lo = (std::max)(top,y0), hi = (std::min)(bottom,y0+BlockSide-1);
                    for (int bx = left/BlockSide; bx <= right/BlockSide; ++bx) {
                        auto& block = blocks_[BlockIndex(bx,by,layer)];
                        if (!block) block = std::make_unique<Block>();
                        const int x0 = bx*BlockSide;
                        const int first = (std::max)(left,x0), last = (std::min)(right,x0+BlockSide-1);
                        for (int v = lo; v <= hi; ++v) {
                            auto* row = block->data()+(v-y0)*BlockSide;
                            const int dy = std::abs(v-y);
                            for (int u = first; u <= last; ++u) {
                                const int ring = (std::max)(std::abs(u-x),dy);
                                auto& cell = row[u-x0];
                                const auto bit = static_cast<uint16_t>(1 << ring);
                                auto& count = cell.rings[ring];
                                count = static_cast<uint8_t>(count+delta);
                                if (count) cell.occupiedRings |= bit;
                                else cell.occupiedRings &= static_cast<uint16_t>(~bit);
                                if (ring <= DensityReach) cell.density = static_cast<uint8_t>(cell.density+delta);
                            }
                        }
                    }
                }
            }
        }
    public:
        bool HasSources(int level) const {
            return static_cast<unsigned>(level) < sources_.size() && sources_[level] != 0;
        }
        int Distance(int x,int y,int level) const {
            static constexpr auto gaps = [] {
                std::array<uint8_t,1 << (DistanceReach+1)> values{};
                values[0] = DistanceReach+1;
                for (size_t mask = 1; mask < values.size(); ++mask)
                    values[mask] = (mask & 1) ? 0 : static_cast<uint8_t>(values[mask/2]+1);
                return values;
            }();
            const auto* cell = Read(x,y,level);
            return cell ? gaps[cell->occupiedRings] : DistanceReach+1;
        }
        int Density(int x,int y,int level) const {
            const auto* cell = Read(x,y,level);
            return cell ? cell->density : 0;
        }
        int Peak() const { return peak_; }

        bool Matches(int side,const std::vector<Position>& roads) const { return side_ == side && roads_ == roads; }
        void Update(int side,const std::vector<Position>& roads) {
            if (side_ != side) {
                side_ = side;
                blockSide_ = (side+BlockSide-1)/BlockSide;
                blocks_.clear();
                blocks_.resize(static_cast<size_t>(Levels)*blockSide_*blockSide_);
                roads_.clear();
                sources_.fill(0);
                peak_ = 64;
            }
            // The road inventory keeps CellIterator's order, including
            // after restoring a tentative junction. Only a changed source
            // can affect the three height planes in its eight-cell square.
            auto old = roads_.begin();
            auto next = roads.begin();
            while (old != roads_.end() || next != roads.end()) {
                if (next == roads.end() || (old != roads_.end() && Order(*old) < Order(*next))) Add(*old++,-1);
                else if (old == roads_.end() || Order(*next) < Order(*old)) Add(*next++,1);
                else {
                    if (*old != *next) {
                        Add(*old,-1);
                        Add(*next,1);
                    }
                    ++old;
                    ++next;
                }
            }
            roads_ = roads;
            peak_ = 64;
            for (const auto& [x,y,z] : roads_) peak_ = (std::max)(peak_,Density(x,y,z));
        }
    };
    struct RoadSearchCache {
        const RandomMapGenerator* owner;
        bool bridgeHeadsKnown = false;
        std::vector<MapGenRoads::BridgeLanding> bridgeHeads;
        std::set<std::vector<int>> entries;
        bool roadCellsKnown = false;
        std::map<std::pair<int,int>, const MapCell*> roadCells;
        std::optional<TrailInventory> inventory;
        TrailInfluenceField influence;
        int hits=0,misses=0;

        static std::pair<int,int> RoadOrder(const MapCell* cell) {
            // CellIterator walks one isometric row at a time, from its
            // smallest X. Keep its order for image and port tie breaks.
            return {CellX(cell) + CellY(cell), CellX(cell)};
        }
        void UpdateRoadCell(const MapCell* cell, bool isRoad) {
            inventory.reset();
            if (!roadCellsKnown) return;
            if (isRoad) roadCells.emplace(RoadOrder(cell), cell);
            else roadCells.erase(RoadOrder(cell));
        }
    };
    thread_local RoadSearchCache* roadSearchCache = nullptr;

    RoadSearchCache* ActiveRoadSearch(const RandomMapGenerator* map)
    {
        return roadSearchCache && roadSearchCache->owner == map ? roadSearchCache : nullptr;
    }

    template<class IsRoad, class Visit>
    void ForEachTrailCell(RoadSearchCache* cache, MapCell* const* slots, int width, int stride,
                         IsRoad isRoad, Visit visit)
    {
        if (cache && cache->roadCellsKnown) {
            for (const auto& entry : cache->roadCells) visit(entry.second);
            return;
        }
        CellIterator cells;
        cells.Reset(slots, width, stride);
        while (const auto* cell = cells.Next()) if (isRoad(cell)) {
            if (cache) cache->roadCells.emplace_hint(cache->roadCells.end(), RoadSearchCache::RoadOrder(cell), cell);
            visit(cell);
        }
        if (cache) cache->roadCellsKnown = true;
    }

    struct RoadSearchCacheScope {
        RoadSearchCache cache;
        RoadSearchCache* previous = roadSearchCache;
        explicit RoadSearchCacheScope(const RandomMapGenerator* owner) : cache{owner} { roadSearchCache = &cache; }
        ~RoadSearchCacheScope(){
            roadSearchCache = previous;
#if RMG_DEV
            char flag[4]={};if(GetEnvironmentVariableA("RMG_PROFILE_ROAD_TIME",flag,sizeof(flag)))
                std::printf("ROAD-FAILURE-CACHE hits=%d misses=%d\n",cache.hits,cache.misses);
#endif
        }
    };

    struct RoadPhaseTimer {
        const char* name;
        bool enabled;
        int phase=0;
        uint64_t tick=0,ms[3]={};
        explicit RoadPhaseTimer(const char* label):name(label) {
#if RMG_DEV
            char flag[4]={};enabled=GetEnvironmentVariableA("RMG_PROFILE_ROAD_TIME",flag,sizeof(flag))!=0;
#else
            enabled=false;
#endif
            if(enabled)tick=GetTickCount64();
        }
        void Next(int next) {
            if(enabled){const auto now=GetTickCount64();ms[phase]+=now-tick;tick=now;phase=next;}
        }
        ~RoadPhaseTimer() {
            if(enabled){Next(phase);std::printf("ROAD-PHASE %s setup=%llu search=%llu finish=%llu\n",name,ms[0],ms[1],ms[2]);}
        }
    };

    enum TrailStep {
        TrailEntry, TrailArt, TrailExistingRoads, TrailFieldBuild, TrailFieldReuse, TrailWindow,
        TrailFailureKey, TrailInitialize, TrailTopology, TrailSearch, TrailWrite, TrailRecordFailure, TrailStepCount
    };
    constexpr const char* TrailSteps[TrailStepCount] = {
        "resolve-endpoints", "load-road-art", "scan-existing-roads", "rebuild-road-field", "reuse-road-field", "scan-window",
        "failure-cache-key", "initialize-search", "reverse-port-probe", "search", "stamp-route", "record-failure"
    };
    using TrailTiming = MapGenTiming::Breakdown<TrailStepCount>;

    struct TrailProfile {
        const int id = MapGenTiming::NextDetailId();
        TrailTiming timing{"road-trial", id, TrailSteps};
        CellStruct start, finish;
        const char* result = "precheck";
        int visits = 0;
        size_t reversePorts = 0, forwardPorts = 0;

        TrailProfile(CellStruct from, CellStruct to) : start(from), finish(to) {}
        ~TrailProfile() {
            timing.Pause();
            if (id) std::printf("ROAD-TRIAL id=%d result=%s from=%d,%d to=%d,%d visits=%d reverse_ports=%zu forward_ports=%zu\n",
                id, result, start.X, start.Y, finish.X, finish.Y, visits, reversePorts, forwardPorts);
        }
    };

    enum RoadNetworkStep {
        RoadNetworkPrepare, RoadGroundRegions, RoadComponents, RoadGrowEnds, RoadDirectJoin, RoadJunctionSites,
        RoadJunctionToBridge, RoadEndToBridge, RoadJunctionToEnd, RoadJunctionPair, RoadSpurs, RoadEndJunction,
        RoadValidate, RoadTrim, RoadNetworkStepCount
    };
    constexpr const char* RoadNetworkSteps[RoadNetworkStepCount] = {
        "prepare", "ground-regions", "rebuild-components", "grow-existing-ends", "direct-end-joins", "enumerate-junction-sites",
        "junction-to-bridge", "road-end-to-bridge", "junction-to-road-end", "junction-pairs", "junction-spurs", "end-junctions",
        "verify-network", "trim-fragments"
    };
    using RoadNetworkTiming = MapGenTiming::Breakdown<RoadNetworkStepCount>;
}

bool RandomMapGenerator::IsDirtRoadTile(const MapCell* c) const
{
    if (!c) return false;
    const int t = c->IsoTileTypeIndex;
    return (dirtRoadCurveIndex_ >= 0 && t >= dirtRoadCurveIndex_ && t < dirtRoadCurveIndex_ + 24)
        || (dirtRoadStraightIndex_ >= 0 && t >= dirtRoadStraightIndex_ && t < dirtRoadStraightIndex_ + 66)
        || (dirtRoadJunctionIndex_ >= 0 && t >= dirtRoadJunctionIndex_ && t < dirtRoadJunctionIndex_ + 11)
        || (dirtRoadSlopesIndex_ >= 0 && t >= dirtRoadSlopesIndex_ && t < dirtRoadSlopesIndex_ + 8);
}

std::vector<MapGenRoads::BridgeLanding> RandomMapGenerator::RoadBridgeLandings(bool includePaved) const
{
    using namespace MapGenRoads;
    // Dirt trails use only timber bridge ports and keep their own cached
    // geometry. Terrain reservations need both bridge families.
    const auto collect = [&]() {
        std::vector<BridgeLanding> heads;
        CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto*c=it.Next()) {
            const int x=CellX(c),y=CellY(c),o=c->OverlayTypeIndex;
            if (c->OverlayData == 1 && MapGenBridgeTiles::LowEnd(o) >= 0 && (includePaved || !MapGenBridgeTiles::PavedLow(o)))
                heads.push_back(LowBridgeLanding(x,y,c->Level,o));
            if(c->Height)continue;
            for (const auto& head : MapGenWoodBridges::Heads) {
                const int tile = c->IsoTileTypeIndex;
                const bool wood = woodBridgeSetIndex_ >= 0 && tile == woodBridgeSetIndex_+head.slot-1;
                const bool paved = includePaved && bridgeSetIndex_ >= 0 && tile == bridgeSetIndex_+head.slot-1;
                if (!wood && !paved) continue;
                const auto* frame = TileCellAttrAt(tile,0);
                if (frame) heads.push_back(HighBridgeLanding(x,y,c->Level-frame->heightOffset,head,paved));
            }
        }
        return heads;
    };
    std::vector<BridgeLanding> result;
    // Road trials may repaint the approaches, but they do not move any
    // bridge heads. Read the three approach lanes from the live trial below.
    if (!includePaved && roadSearchCache && roadSearchCache->owner == this) {
        if (!roadSearchCache->bridgeHeadsKnown) {
            roadSearchCache->bridgeHeads = collect();
            roadSearchCache->bridgeHeadsKnown = true;
        }
        result = roadSearchCache->bridgeHeads;
    } else {
        result = collect();
    }
    for(auto& bank:result)for(int lane=-1;lane<=1;++lane) {
        const auto at = bank.ApronCell(lane);
        const auto* c = GetCellAt(at.first,at.second);
        if(!c || c->Level!=bank.z || c->SlopeIndex || IsShoreTile(c) || IsWaterTile(c) || IsCliffFamilyTile(c) || IsCliffBackCovered(c))bank.direct=false;
    }
    return result;
}

bool RandomMapGenerator::BuildDirtTrail(CellStruct start, CellStruct finish, CellStruct via,
                                      int startDir,int startLevel,int finishDir,int finishLevel,TrailJournal* journal)
{
    RoadPhaseTimer timer("trail");
    TrailProfile profile(start, finish);
    auto& timing = profile.timing;
    timing.Begin(TrailEntry);
    using namespace MapGenRoads;
    if (!cellSlots_ || dirtRoadCurveIndex_ < 0 || dirtRoadStraightIndex_ < 0) return false;
    const auto bridgeLandings=RoadBridgeLandings();
    if(startDir<0 && via.X==start.X && via.Y==start.Y)for(const auto& bank:bridgeLandings)if(bank.Contains(start.X,start.Y,bank.z)) {
        const auto p=bank.RoadPort(CoordHash(start.X,start.Y,config_.mapRngSeed)&1u);
        start={static_cast<int16_t>(p.x),static_cast<int16_t>(p.y)};via=start;startDir=bank.dir;startLevel=bank.z;break;
    }
    const int side = size_.workSide;
    const bool required = via.X >= 0 && via.Y >= 0;
    const bool approach=required && via.X==start.X && via.Y==start.Y;
    const auto bridgeApron=[&](int x,int y,int z){for(const auto& bank:bridgeLandings)if(bank.Contains(x,y,z))return true;return false;};
    const bool joining=startDir>=0 && finishDir>=0;
    const auto distance = [](int x, int y, CellStruct p) { return (std::max)(std::abs(x - p.X), std::abs(y - p.Y)); };
    const int reach = distance(start.X, start.Y, finish);
    const bool edgeGoal = finishDir<0 && GetCellAt(finish.X,finish.Y)==nullptr;
    const bool bridgeTarget = startDir >= 0 && finishDir < 0 && !edgeGoal && required
        && via.X == finish.X && via.Y == finish.Y;
    if (reach < (joining || (required && startDir>=0)?1:approach?4:startDir<0?8:3) || reach > 110) return false;
    const uint32_t salt = CoordHash(start.X + finish.X, start.Y + finish.Y, config_.mapRngSeed ^ 0xD170ADu);
    const int runLimit=startDir>=0?9:(salt%4==0)?4+static_cast<int>((salt>>4)%3):8+static_cast<int>((salt>>6)%2);
    timing.Begin(TrailArt);
    struct Frame {int x,y,sub,z,slope;};
    struct Piece {
        int tile;
        std::vector<Port> ports;
        std::vector<Frame> frames;
        int shape = 0, rhythmGroup = 0;
        bool flexible = false, grade = false;
        std::vector<int> selfDensity;
    };
    std::vector<Piece> pieces;
    std::vector<int> caps, entering[8];
    std::map<int,int> rhythmGroups;
    for (const auto& a : Catalogue(dirtRoadCurveIndex_, dirtRoadStraightIndex_, dirtRoadSlopesIndex_)) {
        const auto* attr = TileCellAttrAt(a.tile, 0); if (!attr || attr->cellsInX <= 0) continue;
        Piece p{a.tile,a.ports,{}};
        for (int sub = 0; sub < attr->cellsInX * attr->cellsInY; ++sub) {
            const auto* f = TileCellAttrAt(a.tile, sub);
            if (f && f->hasFrame) p.frames.push_back({sub % attr->cellsInX, sub / attr->cellsInX, sub, f->heightOffset, f->rampType});
        }
        if (p.frames.empty()) continue;
        p.flexible = FlexibleAxis(p.tile,dirtRoadStraightIndex_) >= 0;
        p.grade = p.tile >= dirtRoadSlopesIndex_ && p.tile < dirtRoadSlopesIndex_+8;
        p.rhythmGroup = rhythmGroups.try_emplace(p.tile,static_cast<int>(rhythmGroups.size())).first->second;
        p.selfDensity.assign(p.frames.size(),0);
        for(size_t k=0;k<p.frames.size();++k)for(const auto& g:p.frames) {
            const auto& f=p.frames[k];
            if(std::abs(f.x-g.x)<=6 && std::abs(f.y-g.y)<=6 && std::abs(f.z-g.z)<=1)++p.selfDensity[k];
        }
        const int n = static_cast<int>(pieces.size());p.shape=n;
        for(const auto& prior:pieces)if(prior.ports.size()==p.ports.size() && prior.frames.size()==p.frames.size()) {
            bool same=true;
            for(size_t k=0;k<p.ports.size();++k){const auto& u=p.ports[k];const auto& v=prior.ports[k];same&=std::tie(u.x,u.y,u.dir,u.z)==std::tie(v.x,v.y,v.dir,v.z);}
            for(size_t k=0;k<p.frames.size();++k){const auto& u=p.frames[k];const auto& v=prior.frames[k];same&=std::tie(u.x,u.y,u.sub,u.z,u.slope)==std::tie(v.x,v.y,v.sub,v.z,v.slope);}
            if(same){p.shape=prior.shape;break;}
        }
        pieces.push_back(std::move(p));
        if (a.ports.size() == 1) caps.push_back(n);
        else for (const auto& port : a.ports) entering[(port.dir + 4) % 8].push_back(n);
    }
    if (caps.size() != 24) return false;
    timing.Begin(TrailExistingRoads);
    auto* failures = ActiveRoadSearch(this);
    std::optional<TrailInventory> localInventory;
    auto& roadInventory = failures ? failures->inventory : localInventory;
    if (!roadInventory) {
        // Rejected trials between writes see the same authored road ends
        // and density input. A stamp or restore invalidates the inventory.
        auto& inventory = roadInventory.emplace();
        inventory.catalogue = Catalogue(dirtRoadCurveIndex_,dirtRoadStraightIndex_,dirtRoadSlopesIndex_,dirtRoadJunctionIndex_);
        std::map<int,const Art*> existingArt;
        for (const auto& art : inventory.catalogue) existingArt[art.tile] = &art;
        std::set<std::tuple<int,int,int>> seenImages;
        ForEachTrailCell(failures,cellSlots_,size_.mapWidth,slotStride_,
            [&](const MapCell* cell) { return IsDirtRoadTile(cell); },[&](const MapCell* cell) {
            const int x = CellX(cell), y = CellY(cell);
            inventory.cells.emplace_back(x,y,cell->Level);
            const auto found = existingArt.find(cell->IsoTileTypeIndex);
            const auto* head = TileCellAttrAt(cell->IsoTileTypeIndex,0);
            const auto* frame = TileCellAttrAt(cell->IsoTileTypeIndex,cell->Height);
            if (found == existingArt.end() || !head || head->cellsInX <= 0 || !frame) return;
            const int ax = x-cell->Height%head->cellsInX, ay = y-cell->Height/head->cellsInX;
            const int z = cell->Level-frame->heightOffset;
            if (!seenImages.emplace(ax,ay,cell->IsoTileTypeIndex).second) return;
            for (size_t p = 0; p < found->second->ports.size(); ++p) {
                const auto& port = found->second->ports[p];
                inventory.ports[{ax+port.x,ay+port.y,port.dir,z+port.z}] = {ax,ay,z,static_cast<int>(p),found->second};
            }
        });
    }
    const auto& existingPorts = roadInventory->ports;
    const auto& existingCells = roadInventory->cells;
    const auto tail=[&](int x,int y,int direction,int z) {
        int reach=0;auto found=existingPorts.find({x-DX[direction],y-DY[direction],direction,z});
        for(int n=0;n<32 && found!=existingPorts.end();++n) {
            const auto& image=found->second;if(image.art->ports.size()!=2)break;
            const auto a=image.art->ports[image.end^1],b=image.art->ports[image.end];
            if(a.dir!=(b.dir+4)%8)break;
            reach+=(std::max)(std::abs(b.x-a.x+DX[b.dir]),std::abs(b.y-a.y+DY[b.dir]));
            if(reach>=9)return 9;
            found=existingPorts.find({image.x+a.x+DX[a.dir],image.y+a.y+DY[a.dir],(a.dir+4)%8,image.z+a.z});
        }
        return reach;
    };
    const int startRun=startDir<0?0:tail(start.X,start.Y,startDir,startLevel);
    const int endRun=finishDir<0?0:tail(finish.X+DX[finishDir],finish.Y+DY[finishDir],finishDir,finishLevel);
    std::vector<std::pair<int,int>> startHistory;
    if(startDir>=0) {
        auto found=existingPorts.find({start.X-DX[startDir],start.Y-DY[startDir],startDir,startLevel});
        int length=0,px=start.X,py=start.Y;
        for(int k=0;k<12 && found!=existingPorts.end() && length<10;++k) {
            const auto& image=found->second;if(image.art->ports.size()!=2)break;
            const auto input=image.art->ports[image.end^1];
            const int x=image.x+input.x,y=image.y+input.y;
            length+=(std::max)(std::abs(x-px),std::abs(y-py));
            startHistory.emplace_back(x,y);px=x;py=y;
            found=existingPorts.find({x+DX[input.dir],y+DY[input.dir],(input.dir+4)%8,image.z+input.z});
        }
    }
    // The influence field follows the planned trail cells, including any
    // temporary junction that a failed plan restores. It updates only the
    // changed route's local distance and density, on the same height bands.
    static thread_local TrailInfluenceField independentField;
    auto& field = failures ? failures->influence : independentField;
    const bool needsUpdate = !field.Matches(side,existingCells);
    timing.Begin(needsUpdate ? TrailFieldBuild : TrailFieldReuse);
    if (needsUpdate) field.Update(side,existingCells);
    const auto roadGap = [&](int x,int y,int z) { return field.Distance(x,y,z); };
    const auto nearbyRoads = [&](int x,int y,int z) { return field.Density(x,y,z); };
    const int peakLimit = field.Peak();
    timing.Begin(TrailWindow);
    const int left = (std::max)(0, (std::min)(start.X, finish.X) - 12);
    const int right = (std::min)(side - 1, (std::max)(start.X, finish.X) + 12);
    const int top = (std::max)(0, (std::min)(start.Y, finish.Y) - 12);
    const int bottom = (std::min)(side - 1, (std::max)(start.Y, finish.Y) + 12);
    if (right < left || bottom < top) return false;
    const int width = right - left + 1;
    std::vector<uint8_t> available(static_cast<size_t>(width) * (bottom - top + 1), 0);
    const auto inWindow = [&](int x, int y) { return x >= left && x <= right && y >= top && y <= bottom; };
    const auto routeCell = [&](int x, int y) { return x - left + width * (y - top); };
    for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x) {
        const auto* c = GetCellAt(x, y);
        if (!c) continue;
        if (c->OverlayTypeIndex >= 0 || (c->AltFlags & AltCellFlags_ContainsBuilding)
            || IsHighWoodBridgeClearance(x,y) || IsDirtRoadTile(c) || IsWaterTile(c) || IsShoreTile(c)
            || IsCliffFamilyTile(c) || IsBigRampPiece(c) || c->SlopeIndex >= 19 || IsCliffBackCovered(c)
            || (frozenTerrainReservations_ && frozenTerrainReservations_->sockets.count({x,y}))
            || (cliffRampsIndex_>=0 && c->IsoTileTypeIndex>=cliffRampsIndex_ && c->IsoTileTypeIndex<cliffRampsIndex_+20)) continue;
        const int t = c->IsoTileTypeIndex;
        const bool ground = t == 0 || t == 65535 || IsMorphableTile(t) || IsGreenGroundTile(c)
            || t == sandTileIndex_ || t == roughTileIndex_
            || (rampBaseIndex_ >= 0 && t >= rampBaseIndex_ && t < rampBaseIndex_ + 18)
            || (rampSmoothIndex_ >= 0 && t >= rampSmoothIndex_ && t < rampSmoothIndex_ + 12);
        if (!ground) continue;
        bool beach = false;
        for (int dy = -1; dy <= 1 && !beach; ++dy) for (int dx = -1; dx <= 1; ++dx) {
            const auto* n = GetCellAt(x + dx, y + dy);
            if (n && IsShoreTile(n) && TileCellHasFrame(n->IsoTileTypeIndex,n->Height)) {beach = true; break;}
        }
        if (!beach || bridgeApron(x,y,c->Level)) available[routeCell(x, y)] = 1;
    }
    for (const auto& o : terrainObjects_) {
        if (o.typeName && std::string(o.typeName).find("TREE") == 0) continue;
        if (inWindow(o.coords.X, o.coords.Y)) available[routeCell(o.coords.X, o.coords.Y)] = 0;
    }
    if (required && (!inWindow(via.X, via.Y) || !available[routeCell(via.X, via.Y)])) {
        profile.result = "blocked-waypoint";
        return false;
    }
    timing.Begin(TrailFailureKey);
    std::vector<int> failureKey;
    if(failures) {
        // Existing roads affect cells within eight tiles. The final density
        // test also checks existing road cells within six tiles of a new road
        // and their own six-cell neighbourhoods. Include that whole margin,
        // plus the global density limit and the actual entry-port history.
        // Edits beyond the margin cannot change this search.
        constexpr int roadInfluence = 12;
        failureKey={start.X,start.Y,finish.X,finish.Y,via.X,via.Y,startDir,startLevel,finishDir,finishLevel,
            startRun,endRun,peakLimit,static_cast<int>(startHistory.size())};
        for (const auto& at : startHistory) failureKey.insert(failureKey.end(), {at.first, at.second});
        failureKey.push_back(static_cast<int>(bridgeLandings.size()));
        for(const auto& bank:bridgeLandings)failureKey.insert(failureKey.end(),{bank.x,bank.y,bank.z,bank.dir,bank.direct?1:0});
        const auto roadCount = failureKey.size();
        failureKey.push_back(0);
        for (const auto& cell : existingCells) {
            const int x = std::get<0>(cell), y = std::get<1>(cell);
            if (x < left - roadInfluence || x > right + roadInfluence
                || y < top - roadInfluence || y > bottom + roadInfluence) continue;
            failureKey.insert(failureKey.end(), {x, y, std::get<2>(cell)});
            ++failureKey[roadCount];
        }
        for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x) {
            if (!available[routeCell(x, y)]) continue;
            const auto* cell = GetCellAt(x, y);
            failureKey.insert(failureKey.end(), {x + side * y, cell->Level, cell->SlopeIndex});
        }
        if(failures->entries.count(failureKey)){
            profile.result = "cached-failure";
            ++failures->hits;return false;
        }
        ++failures->misses;
    }
    timing.Begin(TrailInitialize);
    // The route salt is fixed for this search. Cache its endpoint noise
    // only inside the fit window, and compute isolated exit ports directly.
    std::vector<double> routeNoise(available.size());
    std::vector<uint8_t> noiseReady(available.size());
    const auto noiseAt = [&](int x, int y) {
        if (!inWindow(x,y)) return MapGenHills::Noise(x/9.0,y/9.0,salt);
        const int at = routeCell(x,y);
        if (!noiseReady[at]) {
            routeNoise[at] = MapGenHills::Noise(x/9.0,y/9.0,salt);
            noiseReady[at] = 1;
        }
        return routeNoise[at];
    };
    struct Stamp {int piece,x,y,z;bool through;};
    constexpr int UncheckedFit = -2;
    struct FitGround { int level, slope; };
    std::vector<FitGround> fitGround(available.size(), {UncheckedFit, 0});
    const auto groundAt = [&](int x, int y, int index) -> const FitGround& {
        auto& ground = fitGround[index];
        if (ground.level != UncheckedFit) return ground;
        const auto* cell = GetCellAt(x, y);
        ground.level = -1;
        if (!cell) return ground;
        if (field.HasSources(cell->Level)) {
            const int gap = roadGap(x, y, cell->Level);
            const int fromStart = distance(x, y, start), fromFinish = distance(x, y, finish);
            const bool contact = (startDir >= 0 && fromStart <= 3) || (finishDir >= 0 && fromFinish <= 3);
            int spacing = joining || required ? 3 : 6;
            if (!joining && !required && startDir >= 0) spacing = (std::min)(spacing, (std::max)(3, fromStart - 2));
            if ((gap < spacing && !contact) || (!joining && !required && nearbyRoads(x, y, cell->Level) > 60))
                return ground;
        }
        ground.level = cell->Level;
        ground.slope = cell->SlopeIndex;
        return ground;
    };
    std::vector<std::vector<int>> fits(pieces.size());
    const auto fit = [&](int piece, int x, int y, Stamp& result) {
        const auto& p = pieces[piece];
        const int firstX = x + p.frames.front().x, firstY = y + p.frames.front().y;
        result = {piece, x, y, -1, false};
        if (!inWindow(firstX, firstY) || !available[routeCell(firstX, firstY)]) return false;
        // Equal shapes share one fit grid. Index by the first occupied frame
        // so a sparse image may still have an anchor outside the trial window.
        auto& fitsByCell = fits[p.shape];
        if (fitsByCell.empty()) fitsByCell.assign(available.size(), UncheckedFit);
        auto& cached = fitsByCell[routeCell(firstX, firstY)];
        if (cached != UncheckedFit) {
            if (cached < 0) return false;
            result.z = cached / 2;
            result.through = (cached & 1) != 0;
            return true;
        }
        int z = -1;
        for (const auto& f : p.frames) {
            const int xx = x + f.x, yy = y + f.y;
            if (!inWindow(xx, yy) || !available[routeCell(xx, yy)]) { z = -1; break; }
            const auto& ground = groundAt(xx, yy, routeCell(xx, yy));
            if (ground.level < 0 || ground.slope != f.slope) { z = -1; break; }
            if (z < 0) z = ground.level - f.z;
            if (ground.level != z + f.z) { z = -1; break; }
            result.through |= required && xx == via.X && yy == via.Y;
        }
        result.z = z;
        cached = z < 0 ? -1 : z * 2 + result.through;
        return z >= 0;
    };
    const auto overlaps = [&](const Stamp& a, const Stamp& b) {
        if(a.piece<0 || b.piece<0)return false;
        if (std::abs(a.x-b.x)>7 || std::abs(a.y-b.y)>7) return false;
        for (const auto& f:pieces[a.piece].frames) for (const auto& g:pieces[b.piece].frames)
            if (a.x+f.x==b.x+g.x && a.y+f.y==b.y+g.y) return true;
        return false;
    };
    const auto crowded=[&](const Stamp&a,const Stamp&b) {
        if(a.piece<0 || b.piece<0 || std::abs(a.x-b.x)>10 || std::abs(a.y-b.y)>10)return false;
        for(const auto& f:pieces[a.piece].frames)for(const auto& g:pieces[b.piece].frames)
            if((std::max)(std::abs(a.x+f.x-b.x-g.x),std::abs(a.y+f.y-b.y-g.y))<(joining || required?3:4))return true;
        return false;
    };
    const auto separated=[&](const std::vector<Stamp>& trial) {
        for(size_t i=0;i<trial.size();++i)for(size_t j=i+5;j<trial.size();++j)if(crowded(trial[i],trial[j]))return false;
        std::vector<std::tuple<int,int,int>> added;
        for(const auto& stamp:trial)for(const auto& f:pieces[stamp.piece].frames)added.emplace_back(stamp.x+f.x,stamp.y+f.y,stamp.z+f.z);
        const auto fitsDensity=[&](const std::tuple<int,int,int>& at) {
            const int x=std::get<0>(at),y=std::get<1>(at),z=std::get<2>(at);int count=nearbyRoads(x,y,z);
            for(const auto& p:added)if(std::abs(x-std::get<0>(p))<=6 && std::abs(y-std::get<1>(p))<=6 && std::abs(z-std::get<2>(p))<=1)++count;
            return count<=peakLimit;
        };
        for(const auto& p:added)if(!fitsDensity(p))return false;
        if (added.empty()) return true;
        const auto [left,right] = std::minmax_element(added.begin(),added.end(),[](const auto& a,const auto& b) {
            return std::get<0>(a) < std::get<0>(b);
        });
        const auto [top,bottom] = std::minmax_element(added.begin(),added.end(),[](const auto& a,const auto& b) {
            return std::get<1>(a) < std::get<1>(b);
        });
        for (const auto& p : existingCells) {
            const auto [x,y,z] = p;
            if (x < std::get<0>(*left)-6 || x > std::get<0>(*right)+6
                || y < std::get<1>(*top)-6 || y > std::get<1>(*bottom)+6) continue;
            if (!fitsDensity(p)) return false;
        }
        return true;
    };
    const auto portKey = [side](int x, int y, int direction, int datum) {
        return ((static_cast<uint64_t>(x) + side * y) * 8 + direction) * 13 + datum;
    };
    const auto insideMap = [side](int x, int y, int datum) {
        return x >= 0 && x < side && y >= 0 && y < side && datum >= 0 && datum <= 12;
    };
    const double routeCostLimit = reach * 2.5 + 25;
    const auto travelCost = [&](const Stamp& stamp, int x, int y, int dir, int datum, int nextX, int nextY, int nextDir) {
        const auto& piece = pieces[stamp.piece];
        const int step = (std::max)(std::abs(nextX - x), std::abs(nextY - y));
        const int gap = roadGap(stamp.x + piece.frames.front().x, stamp.y + piece.frames.front().y, datum);
        const bool nearEnd = ((startDir >= 0 || approach) && distance(nextX, nextY, start) <= 5)
            || (finishDir >= 0 && distance(nextX, nextY, finish) <= 5);
        const double proximity = nearEnd ? 0 : (std::max)(0, 8 - gap) * .42;
        const bool flexible = MapGenRoads::FlexibleAxis(piece.tile, dirtRoadStraightIndex_) >= 0;
        const int turn = std::abs(nextDir - dir);
        return step * (1.25 + .60 * noiseAt(nextX, nextY) + proximity - (flexible ? .18 : 0))
            + .12 + (std::max)(0, (std::min)(turn, 8 - turn) - 1) * 1.4;
    };
    std::unordered_map<uint64_t, double> nativeRemaining;
    const auto remainingCost = [&](uint64_t key, bool through) {
        double cost = (std::numeric_limits<double>::infinity)();
        const auto via = nativeRemaining.find(key + 1);
        if (via != nativeRemaining.end()) cost = via->second;
        if (!required || through) {
            const auto direct = nativeRemaining.find(key);
            if (direct != nativeRemaining.end()) cost = (std::min)(cost, direct->second);
        }
        return cost;
    };
    struct RoadEnd { int x, y, direction, datum; bool through; };
    const auto cannotJoinEnds = [&](const std::vector<RoadEnd>& startingPorts) {
        TrailTiming::Step topologyTiming(timing, TrailTopology);
        const auto keyOf = [&](const RoadEnd& end) {
            return 2 * portKey(end.x, end.y, end.direction, end.datum);
        };
        const RoadEnd entrance{start.X, start.Y, startDir, startLevel, !required};
        std::vector<RoadEnd> reverse, forward;
        // A repeated join probe can visit thousands of road ends. One word
        // records all eight bearings, both search frontiers and both states
        // of the required crossing at one (x,y,grade). Most trials use only
        // one or two grades. Sparse native frames may reach just outside the
        // fitted rectangle, so those ports keep their own exact entries.
        std::array<std::vector<uint32_t>,13> portPlanes;
        std::unordered_map<uint64_t,uint32_t> outsideWindow;
        const auto wordAt=[&](const RoadEnd& end)->uint32_t& {
            if(!inWindow(end.x,end.y))
                return outsideWindow[(static_cast<uint64_t>(end.x+side*end.y)*13)+end.datum];
            auto& plane=portPlanes[end.datum];
            if(plane.empty()) plane.resize(available.size());
            return plane[routeCell(end.x,end.y)];
        };
        const auto flag=[](const RoadEnd& end,bool towardsStart) {
            return uint32_t{1} << (end.direction*4 + (towardsStart ? 2 : 0) + end.through);
        };
        const auto addStart = [&](const RoadEnd& end) {
            auto& word = wordAt(end);
            const auto bit = flag(end,false);
            if (word & bit) return;
            word |= bit;
            forward.push_back(end);
        };
        if (startDir >= 0) addStart(entrance);
        else for (const auto& end : startingPorts) addStart(end);
        const auto closeAt = [&](RoadEnd end) {
            if (!insideMap(end.x,end.y,end.datum)) return;
            auto& word=wordAt(end);
            const auto bit=flag(end,true);
            if(!(word&bit)) {word|=bit;reverse.push_back(end);}
        };
        if (finishDir >= 0) {
            closeAt({finish.X, finish.Y, (finishDir + 4) % 8, finishLevel, !required});
        } else {
            // Any interior end can close with a cap within three cells.
            // Bridge approaches can also meet either native deck lane.
            if (bridgeTarget) for (const auto& bank : bridgeLandings) {
                if (!bank.Contains(finish.X, finish.Y, bank.z)) continue;
                for (int lane = 0; lane < 2; ++lane) {
                    const auto p = bank.RoadPort(lane);
                    closeAt({p.x + DX[p.dir], p.y + DY[p.dir], p.dir, p.z, false});
                }
            }
            for (const int id : caps) {
                if (pieces[id].shape != id) continue;
                const auto p = pieces[id].ports[0];
                for (int y = finish.Y - 3; y <= finish.Y + 3; ++y)
                    for (int x = finish.X - 3; x <= finish.X + 3; ++x) {
                        Stamp stamp;
                        if (fit(id, x - p.x, y - p.y, stamp))
                            closeAt({x, y, (p.dir + 4) % 8, stamp.z + p.z, false});
                    }
            }
        }
        if (reverse.empty()) return true;
        const auto meetsOtherHalf = [&](RoadEnd end, uint32_t word, bool towardsStart) {
            const bool through = end.through;
            end.through = true;
            const auto bit = flag(end,!towardsStart);
            return (word&bit) || (through && (word&(bit>>1)));
        };
        if (std::any_of(forward.begin(),forward.end(),[&](const RoadEnd& end) {
            return meetsOtherHalf(end,wordAt(end),false);
        })) return false;
        std::array<std::vector<std::pair<int, int>>, 8> exits;
        for (int id = 0; id < static_cast<int>(pieces.size()); ++id) {
            const auto& piece = pieces[id];
            if (piece.shape != id || piece.ports.size() != 2) continue;
            for (int end = 0; end < 2; ++end)
                exits[piece.ports[end].dir].emplace_back(id, end);
        }
        const auto predecessors = [&](const RoadEnd& end, const auto& visit) {
            for (const auto& exit : exits[end.direction]) {
                const auto& piece = pieces[exit.first];
                const auto output = piece.ports[exit.second];
                const auto input = piece.ports[exit.second ^ 1];
                const int x = end.x - DX[output.dir] - output.x;
                const int y = end.y - DY[output.dir] - output.y;
                Stamp stamp;
                if (!fit(exit.first, x, y, stamp) || stamp.z + output.z != end.datum) continue;
                const RoadEnd prior{x + input.x, y + input.y, (input.dir + 4) % 8,
                    stamp.z + input.z, end.through || stamp.through};
                if (insideMap(prior.x, prior.y, prior.datum) && visit(prior, stamp)) return true;
            }
            return false;
        };
        if (startDir >= 0 && finishDir < 0 && !bridgeTarget && reach >= 28) {
            // Long growth trials often reach the right terrace only through
            // a detour. Rank by native travel cost after the cheap first
            // pass. The guide ignores history and spacing, so it is also
            // a lower bound for rejecting a route beyond its cost limit.
            struct Step { RoadEnd at; double cost; };
            const auto later = [](const Step& a, const Step& b) { return a.cost > b.cost; };
            std::priority_queue<Step, std::vector<Step>, decltype(later)> pending(later);
            for (const auto& end : reverse) {
                nativeRemaining.emplace(keyOf(end) + end.through, 0);
                pending.push({end, 0});
            }
            while (!pending.empty()) {
                const auto current = pending.top();
                pending.pop();
                const auto& end = current.at;
                if (nativeRemaining.at(keyOf(end) + end.through) != current.cost) continue;
                predecessors(end, [&](const RoadEnd& prior, const Stamp& stamp) {
                    const auto cost = current.cost + travelCost(stamp, prior.x, prior.y, prior.direction,
                        prior.datum, end.x, end.y, end.direction);
                    if (cost > routeCostLimit) return false;
                    const auto key = keyOf(prior) + prior.through;
                    const auto known = nativeRemaining.find(key);
                    if (known == nativeRemaining.end() || cost < known->second) {
                        nativeRemaining.insert_or_assign(key, cost);
                        pending.push({prior, cost});
                    }
                    return false;
                });
            }
            profile.reversePorts = nativeRemaining.size();
            return remainingCost(keyOf(entrance), entrance.through) > routeCostLimit;
        }
        const auto advance = [&](const RoadEnd& end, auto& queue, bool towardsStart) {
            if (!insideMap(end.x, end.y, end.datum)) return false;
            auto& word=wordAt(end);
            if (meetsOtherHalf(end,word,towardsStart)) return true;
            const auto bit=flag(end,towardsStart);
            if(!(word&bit)) {word|=bit;queue.push_back(end);}
            return false;
        };
        // Expand the smaller frontier of actual native road ports. This
        // exhausts a short terrace on either end before exploring a broad
        // one. Each half records whether it can pass through the required
        // cell. Disconnection here rules out every full route before spacing
        // and style history make the search more expensive.
        size_t front = 0, back = 0;
        bool joined = false;
        while (!joined && front < forward.size() && back < reverse.size()) {
            if (reverse.size() - back <= forward.size() - front) {
                const auto end = reverse[back++];
                joined = predecessors(end, [&](const RoadEnd& prior, const Stamp&) {
                    return advance(prior, reverse, true);
                });
            } else {
                const auto end = forward[front++];
                for (const auto& entranceArt : exits[(end.direction + 4) % 8]) {
                    const auto& piece = pieces[entranceArt.first];
                    const auto input = piece.ports[entranceArt.second];
                    const auto output = piece.ports[entranceArt.second ^ 1];
                    Stamp stamp;
                    if (!fit(entranceArt.first, end.x - input.x, end.y - input.y, stamp)
                        || stamp.z + input.z != end.datum) continue;
                    if (advance({stamp.x + output.x + DX[output.dir], stamp.y + output.y + DY[output.dir],
                        output.dir, stamp.z + output.z, end.through || stamp.through}, forward, false)) {
                        joined = true;
                        break;
                    }
                }
            }
        }
        profile.forwardPorts = forward.size();
        profile.reversePorts = reverse.size();
        return !joined;
    };

    struct Node {int x,y,dir,parent;bool through;double cost;Stamp stamp;int datum,run,stiff;};
    struct Item {double score;int node;bool operator<(const Item& other)const{return score!=other.score?score>other.score:node>other.node;}};
    std::vector<Node> nodes;std::priority_queue<Item> open;std::unordered_map<uint64_t,int> best;
    nodes.reserve(32000);best.reserve(64000);
    const auto heuristic = [&](int x,int y,bool through) {
        return required && !through ? distance(x,y,via)+distance(via.X,via.Y,finish) : (std::max)(0,distance(x,y,finish)-3);
    };
    const auto score = [&](const Node& node, uint64_t port) {
        return nativeRemaining.empty() ? node.cost + 2.4 * heuristic(node.x, node.y, node.through)
            : node.cost + 1.35 * remainingCost(port * 2, node.through);
    };
    const auto push = [&](const Node& node) {
        if (!insideMap(node.x,node.y,node.datum) || node.cost > routeCostLimit) return;
        const uint64_t port = portKey(node.x,node.y,node.dir,node.datum);
        if (!nativeRemaining.empty() && node.cost + remainingCost(port * 2, node.through) > routeCostLimit) return;
        const uint64_t key = port * 2 + node.through;
        // Compete by real port; each retained path still carries and checks
        // its own run, stiffness, artwork history and occupied frames.
        const auto prior=best.find(key);
        if(prior!=best.end() && nodes[prior->second].cost<=node.cost)return;
        const int id=static_cast<int>(nodes.size());nodes.push_back(node);best[key]=id;
        open.push({score(node, port), id});
    };
    if(startDir>=0)push({start.X,start.Y,startDir,-1,false,0,{-1,0,0,0,false},startLevel,startRun,0});
    else for(int dy=approach?-5:-2;dy<=(approach?5:2);++dy)for(int dx=approach?-5:-2;dx<=(approach?5:2);++dx)for(int id:caps) {
        const auto p=pieces[id].ports[0];
        const auto aim=required && !approach?via:finish;
        if((aim.X-start.X)*DX[p.dir]+(aim.Y-start.Y)*DY[p.dir]<=0)continue;
        Stamp stamp;
        if(fit(id,start.X+dx-p.x,start.Y+dy-p.y,stamp))
            push({start.X+dx+DX[p.dir],start.Y+dy+DY[p.dir],p.dir,-1,stamp.through,
                  2.0+std::abs(dx)+std::abs(dy)+pieces[id].frames.size()*.04,stamp,stamp.z+p.z,0,0});
    }
    const size_t initialNodes = nodes.size();
    const bool startsBeforeRamp = startDir < 0 && required && !approach && (via.X != finish.X || via.Y != finish.Y);
    std::vector<Stamp> route;
    const auto joinsEndRun=[&](int node) {
        int length=endRun;const int direction=nodes[node].dir;
        while(node>=0) {
            const auto& n=nodes[node];
            if(n.stamp.piece<0){length+=startRun;break;}
            const auto& p=pieces[n.stamp.piece];if(p.ports.size()!=2)break;
            const auto a=p.ports[0],b=p.ports[1];if(a.dir!=(b.dir+4)%8)break;
            const auto out=a.dir==direction?a:b,in=a.dir==direction?b:a;
            if(out.dir!=direction)break;
            length+=(std::max)(std::abs(out.x-in.x+DX[out.dir]),std::abs(out.y-in.y+DY[out.dir]));
            if(length>9)return false;node=n.parent;
        }
        return length<=9;
    };
    timer.Next(1);
    timing.Begin(TrailSearch);
    int visits=0;
    bool finishUnreachable = false;
    bool probedFinish = false;
    std::vector<int8_t> ancestry(pieces.size()*2,-1);
    int ancestorRadiusX=12,ancestorRadiusY=12;
    for(const auto& p:pieces)for(const auto& port:p.ports) {
        ancestorRadiusX=(std::max)(ancestorRadiusX,12+std::abs(port.x));
        ancestorRadiusY=(std::max)(ancestorRadiusY,12+std::abs(port.y));
    }
    std::vector<std::pair<int,int>> nearAncestors;
    nearAncestors.reserve(64);
    std::vector<std::pair<int,int>> styleTail;
    styleTail.reserve(32);
    struct TailScore { int x, y; double penalty; };
    std::vector<TailScore> tailScores;
    tailScores.reserve(32);
    std::vector<int> repeatedTiles(rhythmGroups.size());
    std::vector<int> repeatedPairs(pieces.size());
    while(!open.empty() && visits<28000) {
        const int index=open.top().node;open.pop();const Node n=nodes[index];
        const uint64_t port = portKey(n.x,n.y,n.dir,n.datum);
        if(best[port * 2 + n.through]!=index)continue;
        // A new trail through a ramp has several possible first cap images.
        // Use their actual ports and the same native footprint proof as an
        // existing trail end. This can reject an impossible approach before
        // testing style on thousands of partial paths. A reachable new trail
        // keeps its original search order and costs.
        if ((startDir >= 0 || startsBeforeRamp) && !edgeGoal && !probedFinish && visits == 128) {
            probedFinish = true;
            std::vector<RoadEnd> startingPorts;
            if (startDir < 0) {
                startingPorts.reserve(initialNodes);
                for (size_t i = 0; i < initialNodes; ++i) {
                    const auto& seed = nodes[i];
                    startingPorts.push_back({seed.x,seed.y,seed.dir,seed.datum,seed.through});
                }
            }
            finishUnreachable = cannotJoinEnds(startingPorts);
            if (finishUnreachable) break;
            if (!nativeRemaining.empty()) {
                decltype(open) guided;
                open.push({score(n, port), index});
                while (!open.empty()) {
                    const int pending = open.top().node;
                    open.pop();
                    const auto& next = nodes[pending];
                    const auto end = portKey(next.x, next.y, next.dir, next.datum);
                    if (best.at(end * 2 + next.through) != pending
                        || next.cost + remainingCost(end * 2, next.through) > routeCostLimit) continue;
                    guided.push({score(next, end), pending});
                }
                open = std::move(guided);
                continue;
            }
        }
        ++visits;
        std::fill(ancestry.begin(),ancestry.end(),int8_t(-1));
        // Every candidate anchor is the current port minus its incoming
        // local port. All three ancestor checks already ignore anchors more
        // than twelve cells away. Walk the complete parent chain once per
        // state, preserving depth for the four-piece spacing exemption.
        nearAncestors.clear();
        for(int parent=index,depth=0;parent>=0;parent=nodes[parent].parent,++depth) {
            const auto& prior=nodes[parent].stamp;
            if(prior.piece>=0 && std::abs(prior.x-n.x)<=ancestorRadiusX && std::abs(prior.y-n.y)<=ancestorRadiusY)
                nearAncestors.emplace_back(parent,depth);
        }
        // Keep a geometric tail across small turns and native image variants.
        // An occasional one-cell dogleg must not restart the style history.
        styleTail.clear();
        styleTail.emplace_back(n.x, n.y);
        tailScores.clear();
        int styleLength=0,parent=n.parent;
        for(int k=0;k<16 && parent>=0 && styleLength<11;++k) {
            const auto& p=nodes[parent];
            styleLength+=(std::max)(std::abs(p.x-styleTail.back().first),std::abs(p.y-styleTail.back().second));
            styleTail.emplace_back(p.x,p.y);parent=p.parent;
        }
        if(parent<0 && styleLength<11)for(const auto p:startHistory) {
            styleLength+=(std::max)(std::abs(p.first-styleTail.back().first),std::abs(p.second-styleTail.back().second));
            styleTail.push_back(p);if(styleLength>=11)break;
        }
        std::reverse(styleTail.begin(),styleTail.end());
        bool bridgeEnd=false;
        if(finishDir<0 && required && via.X==finish.X && via.Y==finish.Y)for(const auto& bank:bridgeLandings)
            if(bank.Contains(finish.X,finish.Y,bank.z) && bank.Matches(n.x-DX[n.dir],n.y-DY[n.dir],n.dir,n.datum))bridgeEnd=true;
        if((bridgeEnd || (finishDir>=0 && n.x==finish.X && n.y==finish.Y
            && n.dir==(finishDir+4)%8 && n.datum==finishLevel && joinsEndRun(index))) && (!required || n.through)) {
            std::vector<Stamp> trial;int parent=index;bool clear=true;
            while(parent>=0 && clear) {
                const auto& v=nodes[parent];
                for(const auto& placed:trial)if(overlaps(v.stamp,placed)){clear=false;break;}
                if(v.stamp.piece>=0)trial.push_back(v.stamp);parent=v.parent;
            }
            if(clear && trial.size()>=(joining || bridgeEnd?1u:3u) && separated(trial)){route=std::move(trial);break;}
        }
        if(edgeGoal && (!required || n.through) && distance(n.x,n.y,finish)<=4
            && !GetCellAt(n.x,n.y) && GetCellAt(n.x-DX[n.dir],n.y-DY[n.dir])) {
            std::vector<Stamp> trial;int parent=index;bool clear=true;
            while(parent>=0 && clear) {
                const auto& v=nodes[parent];
                for(const auto& placed:trial)if(overlaps(v.stamp,placed)){clear=false;break;}
                if(v.stamp.piece>=0)trial.push_back(v.stamp);parent=v.parent;
            }
            if(clear && trial.size()>=4 && separated(trial)){route=std::move(trial);break;}
        }
        if(finishDir<0 && !edgeGoal && (!required || n.through) && distance(n.x,n.y,finish)<=3) {
            for(int id:caps) {
                const auto p=pieces[id].ports[0];if(p.dir!=(n.dir+4)%8)continue;
                Stamp end;if(!fit(id,n.x-p.x,n.y-p.y,end) || end.z+p.z!=n.datum)continue;
                std::vector<Stamp> trial{end};int parent=index;bool clear=true;
                while(parent>=0 && clear) {
                    const auto& v=nodes[parent];
                    for(const auto& placed:trial)if(overlaps(v.stamp,placed)){clear=false;break;}
                    if(v.stamp.piece>=0)trial.push_back(v.stamp);parent=v.parent;
                }
                if(clear && trial.size()>=(required && startDir>=0?1u:approach?2u:4u) && separated(trial)){route=std::move(trial);break;}
            }
            if(!route.empty())break;
        }
        // Every next tile uses the same short history. Measure it once
        // per reached state, retaining the authored tile and pair costs.
        std::fill(repeatedTiles.begin(),repeatedTiles.end(),0);
        std::fill(repeatedPairs.begin(),repeatedPairs.end(),0);
        const int last = n.stamp.piece;
        int travel = 0;
        for (int previous = index; previous >= 0 && travel <= 16; previous = nodes[previous].parent) {
            const auto& before = nodes[previous];
            const int art = before.stamp.piece;
            if (art >= 0) {
                ++repeatedTiles[pieces[art].rhythmGroup];
                if (before.parent >= 0 && nodes[before.parent].stamp.piece == last) ++repeatedPairs[art];
            }
            if (before.parent < 0) break;
            const auto& prior = nodes[before.parent];
            travel += (std::max)(std::abs(before.x-prior.x),std::abs(before.y-prior.y));
        }
        for(int id:entering[n.dir]) {
            const auto& p=pieces[id];
            for(int input=0;input<2;++input) {
                const auto a=p.ports[input],b=p.ports[1-input];
                if(a.dir!=(n.dir+4)%8)continue;
                Stamp stamp;if(!fit(id,n.x-a.x,n.y-a.y,stamp) || stamp.z+a.z!=n.datum)continue;
                const int x=stamp.x+b.x+DX[b.dir],y=stamp.y+b.y+DY[b.dir];
                const int step=(std::max)(std::abs(x-n.x),std::abs(y-n.y));
                const int run=b.dir==n.dir?n.run+step:step;
                if(run>runLimit)continue;
                const bool grade=p.grade;
                const int stiff=p.flexible || grade?0:n.stiff+1;
                // Long chains of rigid diagonal/curve images would flatten
                // the whole track. Leave regular native slope-sized strips
                // for the subsequent shared-vertex terrain solve.
                if(stiff>3)continue;
                // Measure actual distance along this route. A cheap short
                // strip or an ABAB
                // bend must not win simply because its footprint is small.
                const int repeated = repeatedTiles[p.rhythmGroup], paired = repeatedPairs[id];
                if(!grade && repeated>=3)continue;
                const double rhythmCost=grade?0:repeated*repeated*.65+paired*paired*1.4;
                const int datum = stamp.z + b.z;
                if (!insideMap(x, y, datum)) continue;
                const bool through = n.through || stamp.through;
                const auto offerPort = portKey(x, y, b.dir, datum) * 2;
                const double baseCost = n.cost + travelCost(stamp, n.x, n.y, n.dir, n.datum, x, y, b.dir)
                    + .12 * (std::max)(0, run - 3) + rhythmCost;
                // The remaining cost and style penalty cannot improve this
                // lower bound. Skip collision and style tests for dominated offers.
                if (baseCost > routeCostLimit
                    || (!nativeRemaining.empty() && baseCost + remainingCost(offerPort, through) > routeCostLimit))
                    continue;
                const auto known = best.find(offerPort + through);
                if (known != best.end() && nodes[known->second].cost <= baseCost) continue;
                auto& allowed=ancestry[p.shape*2+input];
                if(allowed<0) {
                    std::array<int,64> local{};if(p.frames.size()>local.size()){allowed=0;continue;}
                    for(size_t k=0;k<p.frames.size();++k) {
                        const auto& f=p.frames[k];local[k]=nearbyRoads(stamp.x+f.x,stamp.y+f.y,stamp.z+f.z)+p.selfDensity[k];
                    }
                    bool clear=true;
                    for(const auto& ancestor:nearAncestors) {
                        const int parent=ancestor.first,depth=ancestor.second;
                        if(overlaps(stamp,nodes[parent].stamp) || (depth>=4 && crowded(stamp,nodes[parent].stamp))){clear=false;break;}
                        const auto& prior=nodes[parent].stamp;
                        if(prior.piece>=0 && std::abs(prior.x-stamp.x)<=12 && std::abs(prior.y-stamp.y)<=12)
                            for(size_t k=0;k<p.frames.size() && clear;++k) {
                                const auto& f=p.frames[k];for(const auto& g:pieces[prior.piece].frames)
                                    if(std::abs(stamp.x+f.x-prior.x-g.x)<=6 && std::abs(stamp.y+f.y-prior.y-g.y)<=6 && std::abs(stamp.z+f.z-prior.z-g.z)<=1)++local[k];
                                if(local[k]>64)clear=false;
                            }
                        if(!clear)break;
                    }
                    allowed=clear?1:0;
                }
                if(!allowed)continue;
                const bool contact=((startDir>=0 || approach) && distance(x,y,start)<=5)
                    || (finishDir>=0 && distance(x,y,finish)<=5);
                const auto tail = std::find_if(tailScores.begin(), tailScores.end(), [&](const TailScore& item) {
                    return item.x == x && item.y == y;
                });
                double penalty;
                if (tail == tailScores.end()) {
                    styleTail.emplace_back(x, y);
                    penalty = MapGenPathStyle::TailPenalty(styleTail);
                    styleTail.pop_back();
                    tailScores.push_back({x, y, penalty});
                } else {
                    penalty = tail->penalty;
                }
                const double cost = baseCost + step * (contact || grade ? .25 : 1.2) * penalty;
                push({x,y,b.dir,index,through,cost,stamp,datum,run,stiff});
            }
        }
    }
    timer.Next(2);
    profile.visits = visits;
    if(route.empty()) {
        timing.Begin(TrailRecordFailure);
        profile.result = finishUnreachable ? "unreachable-port" : open.empty() ? "search-exhausted" : "visit-limit";
        // A dead-end port costs almost nothing to prove. Keep the cache for
        // routes that actually spent work exploring alternatives.
        if(failures && (!finishUnreachable || profile.reversePorts + profile.forwardPorts > 512)) {
            if(failures->entries.size()>=128)failures->entries.clear();
            failures->entries.insert(std::move(failureKey));
        }
        DiagLog("TRAIL rejected=(%d,%d)-(%d,%d) via=%d visits=%d",start.X,start.Y,finish.X,finish.Y,required,visits);
#if RMG_DEV
        char trace[4]={};if(GetEnvironmentVariableA("RMG_PROFILE_ROADS",trace,sizeof(trace)))
        {
            int closest=-1;for(size_t k=0;k<nodes.size();++k)
                if(closest<0 || distance(nodes[k].x,nodes[k].y,finish)<distance(nodes[closest].x,nodes[closest].y,finish))closest=static_cast<int>(k);
            std::printf("ROAD-SEARCH rejected=(%d,%d)-(%d,%d) via=%d visits=%d run=%d nodes=%zu closest=(%d,%d) cost=%.1f\n",start.X,start.Y,finish.X,finish.Y,required,visits,runLimit,nodes.size(),closest<0?-1:nodes[closest].x,closest<0?-1:nodes[closest].y,closest<0?0:nodes[closest].cost);
        }
#endif
        return false;
    }
    timing.Begin(TrailWrite);
    profile.result = "stamped";
    std::set<std::pair<int,int>> covered;
    for(const auto& stamp:route) {
        const auto& p=pieces[stamp.piece];
        for(const auto& f:p.frames) {
            const int x = stamp.x+f.x, y = stamp.y+f.y;
            auto* c=GetCellAt(x,y);
            // A highway junction can require two trail connections. Record
            // only the written footprints so both arms can roll back together.
            if (journal) journal->emplace(MapGenConnections::XY{x,y},
                TrailCellBackup{*c, workCells_ ? WorkAt(x,y).Byte(69) : uint8_t(0)});
            c->IsoTileTypeIndex=p.tile;c->Height=static_cast<uint8_t>(f.sub);
            if (failures) failures->UpdateRoadCell(c, true);
            if(workCells_)WorkAt(stamp.x+f.x,stamp.y+f.y).Byte(69)=1;
            // Keep actual height and slope: fit proved equality at every corner.
            covered.emplace(stamp.x+f.x,stamp.y+f.y);
        }
    }
    terrainObjects_.erase(std::remove_if(terrainObjects_.begin(),terrainObjects_.end(),[&](const MapTerrainObject& o) {
        return o.typeName && std::string(o.typeName).find("TREE")==0 && covered.count({o.coords.X,o.coords.Y});
    }),terrainObjects_.end());
    DiagLog("TRAIL placed=(%d,%d)-(%d,%d) via=%d pieces=%zu cells=%zu visits=%d",start.X,start.Y,finish.X,finish.Y,required,route.size(),covered.size(),visits);
    return true;
}

bool RandomMapGenerator::BuildBridgeApproachRoad(CellStruct landing,int dx,int dy)
{
    if(config_.roadDensity<=0)return false;
    const auto* anchor=GetCellAt(landing.X,landing.Y);if(!anchor)return false;
    if(IsDirtRoadTile(anchor) && !anchor->SlopeIndex)return true;
    const auto point=[](int x,int y){return CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)};};
    struct Goal {CellStruct at;int rank;};std::vector<Goal> goals;
    for(int yy=-28;yy<=28;++yy)for(int xx=-28;xx<=28;++xx) {
        const int reach=(std::max)(std::abs(xx),std::abs(yy));if(reach<4 || reach>28 || xx*dx+yy*dy<0)continue;
        const auto*c=GetCellAt(landing.X+xx,landing.Y+yy);
        if(!c || c->Level!=anchor->Level || c->SlopeIndex || c->OverlayTypeIndex>=0
            || IsWaterTile(c) || IsShoreTile(c) || IsCliffFamilyTile(c) || IsRampArtCell(c) || IsDirtRoadTile(c) || IsCliffBackCovered(c))continue;
        const auto hash=CoordHash(landing.X+xx,landing.Y+yy,config_.mapRngSeed^0xB2A0ADu);
        if(hash%7 && reach>6)continue;
        goals.push_back({point(landing.X+xx,landing.Y+yy),std::abs(reach-12)*4+static_cast<int>((hash>>8)%23)});
    }
    std::sort(goals.begin(),goals.end(),[](const Goal&a,const Goal&b){return a.rank<b.rank;});
    bool direct=true;
    for(const auto& bank:RoadBridgeLandings())if(bank.x==landing.X && bank.y==landing.Y)direct=bank.direct;
    std::set<std::pair<int,int>> tried;int attempts=0;
    for(const auto& goal:goals) {
        if(!tried.emplace(goal.at.X/3,goal.at.Y/3).second)continue;
        if(++attempts>18)break;
        if(direct && BuildDirtTrail(landing,goal.at,landing))return true;
        // A shoreline cell in any of the three lanes disables the whole
        // direct landing. Keep its shore and green margin, then fade the
        // road on ordinary ground a few cells farther into this bank.
        for(int back:{3,4})if(BuildDirtTrail(point(landing.X+dx*back,landing.Y+dy*back),goal.at))return true;
    }
#if RMG_DEV
    char profile[4]={};if(GetEnvironmentVariableA("RMG_PROFILE_ROADS",profile,sizeof(profile)))
        std::printf("BRIDGE-ROAD rejected=(%d,%d) level=%d tile=%d slope=%d goals=%zu attempts=%d\n",landing.X,landing.Y,anchor->Level,anchor->IsoTileTypeIndex,anchor->SlopeIndex,goals.size(),attempts);
#endif
    return false;
}

void RandomMapGenerator::CreateDirtRoads()
{
    const int density=MapGenControls::Percent(config_.roadDensity);
    if(!cellSlots_ || dirtRoadStraightIndex_<0 || density==0)return;
    RoadSearchCacheScope searchCache(this);
    RoadPhaseTimer timer("create");
    MapGenTiming::Steps steps("road-planner");
    const auto quota=[&](int baseline){return MapGenControls::RoadQuota(baseline,density);};
    CellIterator scan;scan.Reset(cellSlots_,size_.mapWidth,slotStride_);
    bool existing=false;
    int usableLand=0;
    while(const auto* c=scan.Next()) {
        existing|=IsDirtRoadTile(c);
        const auto at=CellStruct{static_cast<int16_t>(CellX(c)),static_cast<int16_t>(CellY(c))};
        if(IsWithinUsableArea(at,true) && !IsWaterTile(c) && !IsShoreTile(c) && !IsCliffFamilyTile(c))
            ++usableLand;
    }
    if(existing && dirtRoadsCreated_)return;
    const auto point=[](int x,int y){return CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)};};
    const uint32_t seed=CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0x7011Au);
    std::vector<CellStruct> places;
    for(const auto& b:structures_)if(b.purpose==MapStructurePurpose::NeutralTech)
        places.push_back(point(b.coords.X+4,b.coords.Y+3));
    for (const auto& waypoint : waypoints_) {
        if (waypoint.X == 0 && waypoint.Y == 0) continue;
        places.push_back(point(waypoint.X + 8, waypoint.Y + 8));
    }
    for (const auto& [at, owners] : resourceApproaches_)
        if (owners) places.push_back(point(at.first,at.second));
    DiagLog("TRAILS destinations=%zu", places.size());
    int built=0,bridgeAttempts=0,bridgeBuilt=0,rampBuilt=0;
    scan.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=scan.Next()) {
        if(c->OverlayData!=1)continue;
        const int o=c->OverlayTypeIndex;
        if(o!=92 && o!=94 && o!=96 && o!=98)continue;
        const int dx=o==94?-1:o==92?1:0,dy=o==96?-1:o==98?1:0;
        const int x=CellX(c),y=CellY(c);
        ++bridgeAttempts;
        const auto landing=point(x+dx,y+dy);
        for(int attempt=0;attempt<8;++attempt) {
            const bool direct=attempt<2;
            const auto start=direct?landing:point(x+dx*(2+(attempt-2)%3),y+dy*(2+(attempt-2)%3));
            const uint32_t rank=CoordHash(x,y,seed^attempt);
            const int length=attempt<2?22+rank%17:attempt<4?14+rank%11:12;
            const int side=attempt<4?static_cast<int>((rank>>8)%13)-6:(attempt==4?-12:12);
            auto target=point(start.X+dx*length-dy*side,start.Y+dy*length+dx*side);
            for(const auto p:places)if(attempt==0) {
                const int px=p.X-start.X,py=p.Y-start.Y;
                if(px*dx+py*dy>6 && px*px+py*py<40*40 && px*px+py*py>12*12){target=p;break;}
            }
            if(BuildDirtTrail(start,target,direct?landing:point(-1,-1))){++built;++bridgeBuilt;places.push_back(start);break;}
        }
    }
    // The normal slope cells beside each committed ramp anchor form the
    // central passage. Require the road to actually cover one of those cells.
    scan.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto*c=scan.Next())if(c->Height==0)for(const auto& h:MapGenWoodBridges::Heads) {
        if(c->IsoTileTypeIndex!=woodBridgeSetIndex_+h.slot-1)continue;
        ++bridgeAttempts;const int x=CellX(c)+h.entryX,y=CellY(c)+h.entryY;
        const auto landing=point(x,y);
        if(BuildBridgeApproachRoad(landing,-h.dx,-h.dy)){++built;++bridgeBuilt;places.push_back(landing);}
    }
    steps.Mark("seed-bridge-approaches");
    auto roadRamps=placedRamps_;
    std::sort(roadRamps.begin(),roadRamps.end(),[&](const auto&a,const auto&b){return CoordHash(a.x,a.y,seed)<CoordHash(b.x,b.y,seed);});
    const int rampQuota=quota((std::max)(2,usableLand/5500+1));
    for(const auto& ramp:roadRamps) {
        if(rampBuilt>=rampQuota)break;
        std::vector<CellStruct> middle;
        for(int y=ramp.y-7;y<=ramp.y+7;++y)for(int x=ramp.x-7;x<=ramp.x+7;++x) {
            const auto* c=GetCellAt(x,y);
            if(!c || c->SlopeIndex<1 || c->SlopeIndex>4 || IsBigRampPiece(c) || IsCliffFamilyTile(c)
                || c->Level<ramp.level-4 || c->Level>=ramp.level)continue;
            middle.push_back(point(x,y));
        }
        if(middle.empty())continue;
        int sx=0,sy=0;for(const auto p:middle){sx+=p.X;sy+=p.Y;}
        std::stable_sort(middle.begin(),middle.end(),[&](CellStruct a,CellStruct b){
            const int ax=a.X*static_cast<int>(middle.size())-sx,ay=a.Y*static_cast<int>(middle.size())-sy;
            const int bx=b.X*static_cast<int>(middle.size())-sx,by=b.Y*static_cast<int>(middle.size())-sy;
            return ax*ax+ay*ay<bx*bx+by*by;
        });
        for(size_t k=0;k<(std::min)(size_t(3),middle.size());++k) {
            const auto p=middle[k];const auto* c=GetCellAt(p.X,p.Y);
            const int dx=(c->SlopeIndex==1 || c->SlopeIndex==3)?1:0,dy=1-dx;
            bool placed=false;
            for(int radius:{12,16,20,8})if(BuildDirtTrail(point(p.X-dx*radius,p.Y-dy*radius),point(p.X+dx*radius,p.Y+dy*radius),p)){placed=true;break;}
            if(placed) {++built;++rampBuilt;break;}
        }
    }
    // Landmark tracks form initial components. Native junctions join those
    // components after bridge approaches and ramp crossings have been kept.
    scan.Reset(cellSlots_,size_.mapWidth,slotStride_);
    steps.Mark("seed-ramp-crossings");
    constexpr int siteSpacing = 12;
    std::map<std::pair<int,int>,std::pair<uint32_t,CellStruct>> sectors;
    while(const auto* c=scan.Next()) {
        if(c->SlopeIndex || c->OverlayTypeIndex>=0
            || !IsMorphableTile(c->IsoTileTypeIndex) || IsDirtRoadTile(c) || IsCliffBackCovered(c))continue;
        const int x=CellX(c), y=CellY(c);
        const auto at=point(x,y);
        if(!IsWithinUsableArea(at,true))continue;
        const int index=x+size_.workSide*y;
        if(!decorativeTerrain_.empty() && (decorativeTerrain_[index]&3))continue;
        const auto rank=CoordHash(x,y,seed);
        const auto [entry, inserted]=sectors.try_emplace({x/siteSpacing,y/siteSpacing},rank,at);
        if(!inserted && rank<entry->second.first)entry->second={rank,at};
    }
    std::vector<std::pair<uint32_t,CellStruct>> open;
    open.reserve(sectors.size());
    for(const auto& [sector, candidate]:sectors)open.push_back(candidate);
    std::sort(open.begin(),open.end(),[](const auto&a,const auto&b){return a.first<b.first;});
    const size_t siteTarget=places.size()+quota(3+usableLand/1000);
    for(const auto& c:open) {
        if(places.size()>=siteTarget)break;
        bool distant=true;for(const auto p:places)if(std::abs(p.X-c.second.X)<16 && std::abs(p.Y-c.second.Y)<16){distant=false;break;}
        if(distant)places.push_back(c.second);
    }
    struct Link {int a,b,d;uint32_t rank;};std::vector<Link> links;
    for(size_t a=0;a<places.size();++a)for(size_t b=a+1;b<places.size();++b) {
        const int dx=places[a].X-places[b].X,dy=places[a].Y-places[b].Y,d=dx*dx+dy*dy;
        if(d>=16*16 && d<=90*90)links.push_back({static_cast<int>(a),static_cast<int>(b),d,CoordHash(static_cast<int>(a),static_cast<int>(b),seed)});
    }
    std::sort(links.begin(),links.end(),[](const Link& a,const Link& b){
        const bool shortA=a.d<24*24, shortB=b.d<24*24;
        if(shortA!=shortB)return !shortA;
        return a.d!=b.d?a.d<b.d:a.rank<b.rank;
    });
    const int landLinkBudget=quota(5+usableLand/2300);
    const int landSearchBudget=(std::max)(quota(18),3*landLinkBudget);
    std::vector<int> uses(places.size(),0);int attempts=0,landLinks=0;
    for(const auto& link:links) {
        if(landLinks>=landLinkBudget || attempts>=landSearchBudget)break;
        if(uses[link.a]>=2 || uses[link.b]>=2)continue;
        ++attempts;
        if(BuildDirtTrail(places[link.a],places[link.b])){++built;++landLinks;++uses[link.a];++uses[link.b];}
    }
    // A cramped island or terrace can have a good local path between open
    // pockets but no route between the global landmarks. Seed the ordinary
    // network from such a surveyed passage before giving up on this terrain.
    if(!landLinks && landLinkBudget) {
        constexpr std::pair<int,int> directions[]={{1,0},{0,1},{-1,0},{0,-1}};
        const auto flat = [&](CellStruct at, int level) {
            const auto* cell=GetCellAt(at.X,at.Y);
            return cell && IsWithinUsableArea(at,true) && cell->Level==level && cell->SlopeIndex==0
                && cell->OverlayTypeIndex<0 && IsMorphableTile(cell->IsoTileTypeIndex)
                && !IsCliffBackCovered(cell);
        };
        int surveyed=0;
        for(const auto& [rank, from]:open) {
            if(landLinks || surveyed>=landSearchBudget)break;
            for(int bearing=0; bearing<4 && !landLinks && surveyed<landSearchBudget; ++bearing) {
                const auto [dx,dy]=directions[(bearing+rank)%4];
                const int level=GetCellAt(from.X,from.Y)->Level;
                for(const int length:{24,16}) {
                    const auto at=[&](int distance){return point(from.X+dx*distance,from.Y+dy*distance);};
                    if(!flat(at(length/2),level) || !flat(at(length),level))continue;
                    ++surveyed;
                    if(BuildDirtTrail(from,at(length))){++built;++landLinks;break;}
                    if(surveyed>=landSearchBudget)break;
                }
            }
        }
    }
    // A small number of tracks may continue out of the map. Such a terminal
    // is a real boundary port and does not need a fading end cap.
    steps.Mark("seed-inland-trails");
    std::vector<std::pair<uint32_t,CellStruct>> exits;
    scan.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=scan.Next()) {
        if(c->SlopeIndex || c->OverlayTypeIndex>=0 || !IsMorphableTile(c->IsoTileTypeIndex) || IsDirtRoadTile(c) || IsCliffBackCovered(c))continue;
        const int x=CellX(c),y=CellY(c);
        for(int d=0;d<8;++d)if(!GetCellAt(x+MapGenRoads::DX[d],y+MapGenRoads::DY[d]))
            exits.push_back({CoordHash(x,y,seed^0xE017u),point(x+MapGenRoads::DX[d],y+MapGenRoads::DY[d])});
    }
    std::sort(exits.begin(),exits.end(),[](const auto&a,const auto&b){return a.first<b.first;});
    int edgeAttempts=0;
    for(const auto& e:exits) {
        if(edgeAttempts>=quota(3))break;
        CellStruct start{};int nearest=50*50;
        for(const auto p:places) {
            const int dx=p.X-e.second.X,dy=p.Y-e.second.Y,d=dx*dx+dy*dy;
            if(d>14*14 && d<nearest){nearest=d;start=p;}
        }
        if(nearest==50*50)continue;
        ++edgeAttempts;if(BuildDirtTrail(start,e.second)){++built;break;}
    }
    timer.Next(1);
    steps.Mark("seed-edge-trails");
    ConnectDirtRoadNetwork();
    steps.Mark("grow-and-connect");
    ConnectDirtRoadNetwork(false);
    steps.Mark("connect-without-growth");
    dirtRoadsCreated_=true;
    DiagLog("TRAILS survey land=%d sites=%zu links=%d/%d attempts=%d",usableLand,places.size(),landLinks,landLinkBudget,attempts);
    DiagLog("TRAILS total=%d bridge-approaches=%d/%d ramp-crossings=%d",built,bridgeBuilt,bridgeAttempts,rampBuilt);
}

void RandomMapGenerator::ConnectDirtRoadNetwork(bool grow)
{
    RoadPhaseTimer timer("network");
    using namespace MapGenRoads;
    if(dirtRoadJunctionIndex_<0 || !cellSlots_ || config_.roadDensity<=0)return;
    const int networkId = MapGenTiming::NextDetailId();
    RoadNetworkTiming timing("road-network", networkId, RoadNetworkSteps);
    if (networkId) std::printf("ROAD-NETWORK id=%d grow=%d\n", networkId, grow);
    timing.Begin(RoadNetworkPrepare);
    auto* search = ActiveRoadSearch(this);
    using Key=std::tuple<int,int,int,int>;
    struct Image {int x,y,z;const Art* art;};
    const auto catalogue=Catalogue(dirtRoadCurveIndex_,dirtRoadStraightIndex_,dirtRoadSlopesIndex_,dirtRoadJunctionIndex_);
    std::map<int,const Art*> byTile;for(const auto& art:catalogue)byTile[art.tile]=&art;
    const auto point=[](int x,int y){return CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)};};
    const auto frames=[&](const Image& image,const auto& fn) {
        const auto* a=TileCellAttrAt(image.art->tile,0);if(!a || a->cellsInX<=0)return;
        for(int sub=0;sub<a->cellsInX*a->cellsInY;++sub) {
            const auto* f=TileCellAttrAt(image.art->tile,sub);if(f && f->hasFrame)
                fn(image.x+sub%a->cellsInX,image.y+sub/a->cellsInX,sub,*f);
        }
    };
    const auto images=[&]() {
        std::vector<Image> out;std::set<Key> seen;
        ForEachTrailCell(search, cellSlots_, size_.mapWidth, slotStride_,
            [&](const MapCell* cell) { return IsDirtRoadTile(cell); }, [&](const MapCell* c) {
            const auto found=byTile.find(c->IsoTileTypeIndex);if(found==byTile.end())return;
            const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,0);const auto* f=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            if(!a || a->cellsInX<=0 || !f)return;
            const int x=CellX(c)-c->Height%a->cellsInX,y=CellY(c)-c->Height/a->cellsInX,z=c->Level-f->heightOffset;
            if(seen.emplace(x,y,c->IsoTileTypeIndex,z).second)out.push_back({x,y,z,found->second});
        });
        return out;
    };
    const int densityStride = size_.workSide;
    const size_t densityArea = static_cast<size_t>(densityStride)*densityStride;
    std::vector<uint8_t> rowCounts(densityArea*13,0);
    std::vector<size_t> usedCounts;
    std::vector<std::tuple<int,int,int>> roadPositions;
    const auto roadPeak=[&]() {
        roadPositions.clear();
        ForEachTrailCell(search, cellSlots_, size_.mapWidth, slotStride_,
            [&](const MapCell* cell) { return IsDirtRoadTile(cell); }, [&](const MapCell* c) {
            const int x=CellX(c),y=CellY(c),z=c->Level;roadPositions.emplace_back(x,y,z);
            // At most thirteen cells contribute to a horizontal window.
            for(int level=(std::max)(0,z-1);level<=(std::min)(12,z+1);++level)
                for(int xx=(std::max)(0,x-6);xx<=(std::min)(densityStride-1,x+6);++xx) {
                    const size_t index = xx + densityStride*y + densityArea*level;
                    if (rowCounts[index]++ == 0) usedCounts.push_back(index);
                }
        });
        int peak=0;
        for(const auto& road:roadPositions) {
            const int x=std::get<0>(road),y=std::get<1>(road),z=std::get<2>(road);
            int count=0;
            for(int yy=(std::max)(0,y-6);yy<=(std::min)(densityStride-1,y+6);++yy)
                count+=rowCounts[x+densityStride*yy+densityArea*z];
            peak=(std::max)(peak,count);
        }
        // Every proposed route uses the same density check. Reset only
        // rows which contained a trail instead of clearing the entire map.
        for (const size_t index : usedCounts) rowCounts[index] = 0;
        usedCounts.clear();
        return peak;
    };
    const int peakLimit=(std::max)(64,roadPeak());
    struct Bank {CellStruct at;int z,dx,dy;};std::vector<Bank> bridgeLandings;
    const auto nativeLandings=RoadBridgeLandings();
    for(const auto& bank:nativeLandings)bridgeLandings.push_back({point(bank.x,bank.y),bank.z,DX[bank.dir],DY[bank.dir]});
    std::vector<CellStruct> protectedLandings;
    for(const auto& bank:bridgeLandings) {
        bool road=false;
        for(int lane=-1;lane<=1;++lane)road|=IsDirtRoadTile(GetCellAt(bank.at.X+bank.dy*lane,bank.at.Y+bank.dx*lane));
        if(road)protectedLandings.push_back(bank.at);
    }
    const auto bridgeApron=[&](int x,int y,int z) {
        for(const auto& bank:nativeLandings)if(bank.Contains(x,y,z))return true;
        return false;
    };
    const auto valid=[&]() {
        RoadNetworkTiming::Step verifyTiming(timing, RoadValidate);
        std::map<Key,int> ports;
        for(const auto& image:images()) {
            bool complete=true;
            frames(image,[&](int x,int y,int sub,const TileCellAttr& f) {
                const auto* c=GetCellAt(x,y);
                complete&=c && c->IsoTileTypeIndex==image.art->tile && c->Height==sub
                    && c->Level==image.z+f.heightOffset && c->SlopeIndex==f.rampType;
            });
            if(!complete)return false;
            for(const auto& p:image.art->ports)++ports[{image.x+p.x,image.y+p.y,p.dir,image.z+p.z}];
        }
        for(const auto& e:ports) {
            const int x=std::get<0>(e.first),y=std::get<1>(e.first),d=std::get<2>(e.first),z=std::get<3>(e.first);
            const auto other=ports.find({x+DX[d],y+DY[d],(d+4)%8,z});
            bool bridge=false;for(const auto& bank:nativeLandings)bridge|=bank.Matches(x,y,d,z);
            if(e.second!=1 || (!bridge && GetCellAt(x+DX[d],y+DY[d]) && (other==ports.end() || other->second!=1)))return false;
        }
        for(const auto p:protectedLandings) {
            bool road=false;for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)road|=IsDirtRoadTile(GetCellAt(p.X+xx,p.Y+yy));
            if(!road)return false;
        }
        return roadPeak()<=peakLimit;
    };
    const auto free=[&](int x,int y,int z) {
        const auto* c=GetCellAt(x,y);
        if(!c || c->Level!=z || c->SlopeIndex || c->OverlayTypeIndex>=0 || IsDirtRoadTile(c)
            || (c->AltFlags&AltCellFlags_ContainsBuilding) || IsWaterTile(c)
            || IsShoreTile(c) || IsCliffFamilyTile(c) || IsRampArtCell(c) || IsHighWoodBridgeClearance(x,y)
            || IsCliffBackCovered(c) || IsFixedTerrainCell(x,y)) return false;
        const int t=c->IsoTileTypeIndex;
        if(t!=0 && t!=65535 && !IsMorphableTile(t) && !IsGreenGroundTile(c) && t!=sandTileIndex_ && t!=roughTileIndex_)return false;
        if(!bridgeApron(x,y,z))for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)if(IsShoreTile(GetCellAt(x+xx,y+yy)))return false;
        for(const auto& object:terrainObjects_)if(object.coords.X==x && object.coords.Y==y)return false;
        return true;
    };
    // Do not spend route searches trying to join opposite shores or separate
    // plateaux. These labels describe drawable ground, including real ramp
    // passages; bridge overlays remain reserved for the bridge itself.
    timing.Begin(RoadGroundRegions);
    const int side=size_.workSide;
    std::vector<int> ground(static_cast<size_t>(side)*side,-1);
    int groundArea=0;
    CellIterator flood;flood.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=flood.Next()) {
        const int x=CellX(c),y=CellY(c);
        if(c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding)
            || IsWaterTile(c) || IsShoreTile(c) || IsCliffFamilyTile(c) || IsBigRampPiece(c) || IsCliffBackCovered(c)
            || (frozenTerrainReservations_ && frozenTerrainReservations_->sockets.count({x,y}))) continue;
        bool beach=false;for(int yy=-1;yy<=1 && !beach;++yy)for(int xx=-1;xx<=1;++xx)beach|=IsShoreTile(GetCellAt(x+xx,y+yy));
        if(!beach || bridgeApron(x,y,c->Level)) {
            ground[x+side*y]=-2;
            if(IsWithinUsableArea({static_cast<int16_t>(x),static_cast<int16_t>(y)},true)) ++groundArea;
        }
    }
    int groundId=0;
    flood.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=flood.Next()) {
        const int x=CellX(c),y=CellY(c);if(ground[x+side*y]!=-2)continue;
        std::vector<std::pair<int,int>> pending{{x,y}};ground[x+side*y]=groundId;
        for(size_t q=0;q<pending.size();++q)for(int d=0;d<8;d+=2) {
            const int nx=pending[q].first+DX[d],ny=pending[q].second+DY[d];
            if(GetCellAt(nx,ny) && ground[nx+side*ny]==-2){ground[nx+side*ny]=groundId;pending.emplace_back(nx,ny);}
        }
        ++groundId;
    }
    const auto remember = [&](TrailJournal& journal, MapGenConnections::XY at, const MapCell& cell) {
        journal.try_emplace(at, TrailCellBackup{cell, workCells_ ? WorkAt(at.first, at.second).Byte(69) : uint8_t(0)});
    };
    const auto clear = [&](const Image& image, TrailJournal& journal) {
        frames(image, [&](int x, int y, int, const TileCellAttr&) {
            auto& cell = *GetCellAt(x, y);
            remember(journal, {x, y}, cell);
            cell.IsoTileTypeIndex = 0;
            cell.Height = 0;
            cell.SlopeIndex = 0;
            if (search) search->UpdateRoadCell(&cell, IsDirtRoadTile(&cell));
        });
    };
    const auto stamp = [&](const Image& image, TrailJournal& journal, bool setLevel = true) {
        frames(image, [&](int x, int y, int sub, const TileCellAttr& frame) {
            auto& cell = *GetCellAt(x, y);
            remember(journal, {x, y}, cell);
            cell.IsoTileTypeIndex = image.art->tile;
            cell.Height = static_cast<uint8_t>(sub);
            if (setLevel) cell.Level = image.z + frame.heightOffset;
            cell.SlopeIndex = frame.rampType;
            if (workCells_) WorkAt(x, y).Byte(69) = 1;
            if (search) search->UpdateRoadCell(&cell, true);
        });
    };
    const auto restoreCells = [&](TrailJournal& journal) {
        for (const auto& [at, backup] : journal) {
            auto* cell = GetCellAt(at.first, at.second);
            *cell = backup.cell;
            if (workCells_) WorkAt(at.first, at.second).Byte(69) = backup.protection;
            // A rollback must restore both the cells and their membership
            // in the sparse road list seen by the next junction trial.
            if (search) search->UpdateRoadCell(cell, IsDirtRoadTile(cell));
        }
        journal.clear();
    };
    const auto rollback = [&](TrailJournal& journal, const std::vector<MapTerrainObject>& objects) {
        restoreCells(journal);
        terrainObjects_ = objects;
    };
    const uint32_t seed=CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0xB12A7u);
    std::vector<std::vector<const MapCell*>> growthSites;
    int joins=0,branches=0,initialComponents=0,lastComponents=0;
    int grown=0,spurs=0;bool allowGrowth=false;std::set<std::tuple<int,int,int,int>> triedGrowth;
    const int growthBudget=MapGenControls::RoadQuota(6+groundArea/2100,config_.roadDensity);
    const int spurBudget=MapGenControls::RoadQuota(3+groundArea/4200,config_.roadDensity);
    const int coverageGoal=groundArea*(2+MapGenControls::Percent(config_.roadDensity)/9)/100;
    std::set<std::tuple<int,int,int,int>> failed;
    std::set<std::tuple<int,int,int,int>> failedDirect;
    std::set<std::tuple<int,int,int,int,int>> failedSites;
    for(int round=0;round<40;++round) {
        timing.Begin(RoadComponents);
        const auto current=images();if(current.empty())break;
        std::vector<int> parent(current.size());for(size_t i=0;i<parent.size();++i)parent[i]=static_cast<int>(i);
        const auto root=[&](int id){while(parent[id]!=id)id=parent[id];return id;};
        std::map<Key,int> ports;
        std::vector<int> caps;
        for(size_t i=0;i<current.size();++i) {
            for(const auto& p:current[i].art->ports)ports[{current[i].x+p.x,current[i].y+p.y,p.dir,current[i].z+p.z}]=static_cast<int>(i);
            if(current[i].art->ports.size()==1)caps.push_back(static_cast<int>(i));
        }
        for(const auto& e:ports) {
            const int x=std::get<0>(e.first),y=std::get<1>(e.first),d=std::get<2>(e.first),z=std::get<3>(e.first);
            const auto next=ports.find({x+DX[d],y+DY[d],(d+4)%8,z});
            if(next!=ports.end())parent[root(e.second)]=root(next->second);
        }
        std::set<int> components;for(size_t i=0;i<current.size();++i)components.insert(root(static_cast<int>(i)));
        std::map<int,int> componentSize;for(size_t i=0;i<current.size();++i)++componentSize[root(static_cast<int>(i))];
        struct Stem {int x,y,z,dir;std::vector<int> removed;};std::map<int,Stem> stems;
        for(int cap:caps) {
            const auto& image=current[cap];const auto p=image.art->ports[0];
            Stem stem{image.x+p.x,image.y+p.y,image.z+p.z,(p.dir+4)%8,{cap}};
            const int budget=componentSize[root(cap)]>=10?2:componentSize[root(cap)]>=7?1:0;
            for(int depth=0;depth<budget;++depth) {
                const auto found=ports.find({stem.x-DX[stem.dir],stem.y-DY[stem.dir],stem.dir,stem.z});
                if(found==ports.end())break;const auto& previous=current[found->second];
                if(previous.art->ports.size()!=2)break;bool flat=true;
                frames(previous,[&](int,int,int,const TileCellAttr& f){flat&=!f.rampType && !f.heightOffset;});
                if(!flat)break;int outside=-1;
                for(int end=0;end<2;++end){const auto q=previous.art->ports[end];if(previous.x+q.x==stem.x-DX[stem.dir] && previous.y+q.y==stem.y-DY[stem.dir] && q.dir==stem.dir)outside=end;}
                if(outside<0)break;const auto q=previous.art->ports[outside^1];
                stem.removed.push_back(found->second);stem.x=previous.x+q.x;stem.y=previous.y+q.y;stem.z=previous.z+q.z;stem.dir=(q.dir+4)%8;
            }
            stems[cap]=std::move(stem);
        }
        lastComponents=static_cast<int>(components.size());if(!round)initialComponents=lastComponents;
        int roadCells=0,largestSize=0;
        for(const auto&e:componentSize)largestSize=(std::max)(largestSize,e.second);
        for(const auto& image:current)frames(image,[&](int,int,int,const TileCellAttr&){++roadCells;});
        if(grow && grown<growthBudget && (components.size()==1 || allowGrowth) && roadCells<coverageGoal) {
            timing.Begin(RoadGrowEnds);
            if (growthSites.empty()) {
                // Ground component labels and the coordinate sample stay
                // fixed for this pass. Preserve cell iteration order for
                // tied targets and recheck mutable terrain for each cap.
                growthSites.resize(groundId);
                CellIterator siteScan;siteScan.Reset(cellSlots_,size_.mapWidth,slotStride_);
                while (const auto* cell=siteScan.Next()) {
                    const int x=CellX(cell),y=CellY(cell),region=ground[x+side*y];
                    if (region >= 0 && CoordHash(x,y,seed^0x671E9u)%31 == 0)
                        growthSites[region].push_back(cell);
                }
            }
            struct Growth {int cap,rank;CellStruct to,via;};std::vector<Growth> growth;
            // Candidate enumeration leaves the map unchanged. Different
            // caps can reuse the same ramp scan until a route is committed.
            std::vector<std::optional<CellStruct>> rampCenters(placedRamps_.size());
            for(int cap:caps) {
                const auto& stem=stems.at(cap);const int penalty=(largestSize-componentSize[root(cap)])*12;
                const int region=ground[stem.x+side*stem.y];if(region<0)continue;
                for (const auto* c : growthSites[region]) {
                    const int x=CellX(c),y=CellY(c);
                    if(c->Level!=stem.z || c->SlopeIndex)continue;
                    const int vx=x-stem.x,vy=y-stem.y,reach=(std::max)(std::abs(vx),std::abs(vy));
                    if(reach<20 || reach>65 || vx*DX[stem.dir]+vy*DY[stem.dir]<-8 || !free(x,y,c->Level)
                        || triedGrowth.count({stem.x,stem.y,x,y}))continue;
                    const int rank=penalty+80+std::abs(reach-40)*3+static_cast<int>(CoordHash(x,y,seed^cap)%47);
                    growth.push_back({cap,rank,point(x,y),{-1,-1}});
                }
                // Reach another plateau through an unused real ramp as part
                // of the existing trunk, instead of seeding an isolated stub.
                for(size_t index=0;index<placedRamps_.size();++index) {
                    const auto& ramp = placedRamps_[index];
                    if((std::max)(std::abs(ramp.x-stem.x),std::abs(ramp.y-stem.y))>55)continue;
                    auto& center = rampCenters[index];
                    if (!center) {
                        center = CellStruct{-1,-1};
                        int nearest = 1000;
                        for(int y=ramp.y-6;y<=ramp.y+6;++y)for(int x=ramp.x-6;x<=ramp.x+6;++x) {
                            const auto*c=GetCellAt(x,y);if(!c || c->SlopeIndex<1 || c->SlopeIndex>4 || IsDirtRoadTile(c)
                                || IsBigRampPiece(c) || IsCliffFamilyTile(c) || c->Level<ramp.level-4 || c->Level>=ramp.level)continue;
                            const int d=std::abs(x-ramp.x)+std::abs(y-ramp.y);if(d<nearest){nearest=d;center=point(x,y);}
                        }
                    }
                    const auto middle = *center;
                    if(middle.X<0)continue;const auto*c=GetCellAt(middle.X,middle.Y);
                    const int dx=c->SlopeIndex==1 || c->SlopeIndex==3,dy=1-dx;
                    const int direction=(stem.x-middle.X)*dx+(stem.y-middle.Y)*dy>=0?-1:1;
                    for(int length:{10,14,18}) {
                        const auto to=point(middle.X+direction*dx*length,middle.Y+direction*dy*length);const auto*end=GetCellAt(to.X,to.Y);
                        const int reach=(std::max)(std::abs(to.X-stem.x),std::abs(to.Y-stem.y));
                        if(!end || end->Level==stem.z || reach<24 || reach>90 || !free(to.X,to.Y,end->Level)
                            || triedGrowth.count({stem.x,stem.y,to.X,to.Y}))continue;
                        growth.push_back({cap,penalty+reach, to,middle});break;
                    }
                }
            }
            std::sort(growth.begin(),growth.end(),[](const Growth&a,const Growth&b){return std::tie(a.rank,a.cap,a.to.X,a.to.Y)<std::tie(b.rank,b.cap,b.to.X,b.to.Y);});
            bool extended=false;int attempts=0;std::set<int> triedCaps;
            for(const auto& goal:growth) {
                const auto& stem=stems.at(goal.cap);if(triedGrowth.count({stem.x,stem.y,goal.to.X,goal.to.Y}))continue;
                if(triedCaps.count(goal.cap))continue;
                if(++attempts>12)break;triedCaps.insert(goal.cap);triedGrowth.emplace(stem.x,stem.y,goal.to.X,goal.to.Y);
                TrailJournal journal;
                const auto objects=terrainObjects_;for(int id:stem.removed)clear(current[id], journal);
                if(BuildDirtTrail(point(stem.x,stem.y),goal.to,goal.via,stem.dir,stem.z,-1,-1,&journal) && valid()){extended=true;++grown;break;}
                rollback(journal, objects);
            }
            if(extended){allowGrowth=false;continue;}
        }
        timing.Begin(RoadDirectJoin);
        struct Goal {int a,b,d;};std::vector<Goal> goals;
        for(size_t i=0;i<caps.size();++i)for(size_t j=i+1;j<caps.size();++j) {
            const auto& a=current[caps[i]];const auto& b=current[caps[j]];
            const int dx=a.x-b.x,dy=a.y-b.y,d=dx*dx+dy*dy;
            const auto ap=a.art->ports[0],bp=b.art->ports[0];
            const int ar=ground[a.x+ap.x+side*(a.y+ap.y)],br=ground[b.x+bp.x+side*(b.y+bp.y)];
            if(root(caps[i])!=root(caps[j]) && d>=3*3 && d<=90*90
                && ar>=0 && ar==br
                && !failed.count({a.x,a.y,b.x,b.y}))goals.push_back({caps[i],caps[j],d});
        }
        std::sort(goals.begin(),goals.end(),[](const Goal& a,const Goal& b){return a.d<b.d;});
        // Join fading ends directly when possible. A continuous trunk does
        // not need a junction or a randomly capped extra arm to be useful.
        bool direct=false;int directAttempts=0;
        for(const auto& goal:goals) {
            const auto& a=current[goal.a];const auto& b=current[goal.b];const auto ap=a.art->ports[0],bp=b.art->ports[0];
            if(failedDirect.count({a.x,a.y,b.x,b.y}))continue;
            const auto& as=stems.at(goal.a);const auto& bs=stems.at(goal.b);
            const int vx=bs.x-as.x,vy=bs.y-as.y,ad=as.dir,bd=bs.dir;
            if(vx*DX[ad]+vy*DY[ad]<-12 || -vx*DX[bd]-vy*DY[bd]<-12)continue;
            if(++directAttempts>8)break;
            TrailJournal journal;
            const auto objects=terrainObjects_;for(int id:as.removed)clear(current[id], journal);for(int id:bs.removed)clear(current[id], journal);
            const auto from=point(as.x,as.y),to=point(bs.x-DX[bd],bs.y-DY[bd]);
            if(BuildDirtTrail(from,to,{-1,-1},ad,as.z,bd,bs.z,&journal) && valid()){direct=true;++joins;break;}
            rollback(journal, objects);
            failedDirect.emplace(a.x,a.y,b.x,b.y);
        }
        if(direct)continue;
        timing.Begin(RoadJunctionSites);
        struct BranchTarget { int id, distanceSquared; };
        const auto branchTargets = [&](CellStruct from, int direction, const std::set<int>& used) {
            std::vector<BranchTarget> targets;
            const int region=GetCellAt(from.X,from.Y)?ground[from.X+side*from.Y]:-1;
            if(region<0)return targets;
            for(int cap:caps) {
                if(used.count(root(cap)))continue;const auto& image=current[cap];const auto p=image.art->ports[0];const auto& stem=stems.at(cap);
                const int vx=stem.x-from.X,vy=stem.y-from.Y,d=vx*vx+vy*vy;
                if(d<3*3 || d>80*80 || vx*DX[direction]+vy*DY[direction]<1
                    || ground[image.x+p.x+side*(image.y+p.y)]!=region)continue;
                targets.push_back({cap,d});
            }
            std::sort(targets.begin(),targets.end(),[](const BranchTarget& a,const BranchTarget& b){
                return a.distanceSquared < b.distanceSquared;
            });
            return targets;
        };
        const auto connectBranch=[&](CellStruct from,int direction,int level,std::set<int>& used,
                                     const std::vector<BranchTarget>& targets, TrailJournal& parentJournal) {
            int attempts=0;
            for(const auto& target:targets) {
                // A preceding arm can consume a component after targets
                // were listed. Its new road also affects the actual route fit.
                if (used.count(root(target.id))) continue;
                if (++attempts > 4) break;
                const auto& stem = stems.at(target.id);
                TrailJournal branchJournal;
                for (int id : stem.removed) clear(current[id], branchJournal);
                const auto to = point(stem.x - DX[stem.dir], stem.y - DY[stem.dir]);
                if (BuildDirtTrail(from, to, {-1,-1}, direction, level, stem.dir, stem.z, &branchJournal)) {
                    // The parent owns the original value of any shared cell.
                    // Keep it when a later arm touches that cell again.
                    parentJournal.merge(branchJournal);
                    used.insert(root(target.id));
                    return true;
                }
                restoreCells(branchJournal);
            }
            return false;
        };
        // Match exact outside ports of one or two complete flat images.
        // This permits junctions at existing curves and diagonal roads too,
        // rather than requiring two particular adjacent cardinal strips.
        struct Site {int a,b,target,output,input,through,x,y,z,rank;const Art* art;};std::vector<Site> sites,hubs;
        std::set<std::tuple<int,int,int,int>> hubKeys;
        const auto flat=[&](const Image& image) {bool result=image.art->ports.size()==2;
            frames(image,[&](int,int,int,const TileCellAttr& f){result&=!f.rampType && !f.heightOffset;});return result;};
        const auto offerChain=[&](int ia,int ib,Port first,Port last) {
            const auto& a=current[ia];const int region=ground[first.x+side*first.y];if(region<0)return;
            std::set<std::pair<int,int>> reusable;frames(a,[&](int x,int y,int,const TileCellAttr&){reusable.emplace(x,y);});
            if(ib>=0)frames(current[ib],[&](int x,int y,int,const TileCellAttr&){reusable.emplace(x,y);});
            for(const auto& art:catalogue)if(art.ports.size()>=3)for(size_t input=0;input<art.ports.size();++input) {
                const auto pi=art.ports[input];if(pi.dir!=first.dir)continue;
                const Image hub{first.x-pi.x,first.y-pi.y,first.z-pi.z,&art};
                for(size_t through=0;through<art.ports.size();++through) {
                    const auto po=art.ports[through];if(through==input || po.dir!=last.dir || hub.x+po.x!=last.x || hub.y+po.y!=last.y || hub.z+po.z!=last.z)continue;
                    bool fits=true;frames(hub,[&](int x,int y,int,const TileCellAttr&){const auto*c=GetCellAt(x,y);
                        fits&=reusable.count({x,y})?(c && !c->SlopeIndex && c->Level==hub.z):free(x,y,hub.z);});
                    if(!fits)continue;
                    // Two interior junctions can join entire trunks even when
                    // their ends point away from each other or lie far away.
                    if(art.ports.size()==3)for(size_t p=0;p<3;++p)if(p!=input && p!=through
                        && hubKeys.emplace(hub.x,hub.y,art.tile,static_cast<int>(p)).second)
                        hubs.push_back({ia,ib,-1,static_cast<int>(p),static_cast<int>(input),static_cast<int>(through),hub.x,hub.y,hub.z,0,&art});
                    for(int target:caps) {
                        const auto& end=current[target];const auto ep=end.art->ports[0];
                        if(root(ia)==root(target) || ground[end.x+ep.x+side*(end.y+ep.y)]!=region
                            || failedSites.count({hub.x,hub.y,end.x,end.y,art.tile}))continue;
                        for(size_t p=0;p<art.ports.size();++p) {
                            if(p==input || p==through)continue;const auto q=art.ports[p];
                            const int vx=end.x+ep.x-hub.x-q.x,vy=end.y+ep.y-hub.y-q.y,d=vx*vx+vy*vy;
                            if(d<3*3 || d>80*80 || vx*DX[q.dir]+vy*DY[q.dir]<1)continue;
                            const int bias=art.ports.size()==4?(CoordHash(hub.x,hub.y,seed)%5==0?0:8):2;
                            sites.push_back({ia,ib,target,static_cast<int>(p),static_cast<int>(input),static_cast<int>(through),hub.x,hub.y,hub.z,d+bias,&art});
                        }
                    }
                }
            }
        };
        for(size_t i=0;i<current.size();++i) {
            const auto& a=current[i];if(!flat(a))continue;
            const auto absolute=[&](const Image& image,int p){auto v=image.art->ports[p];v.x+=image.x;v.y+=image.y;v.z+=image.z;return v;};
            offerChain(static_cast<int>(i),-1,absolute(a,0),absolute(a,1));
            for(int input=0;input<2;++input) {
                const auto exit=absolute(a,input^1);const auto found=ports.find({exit.x+DX[exit.dir],exit.y+DY[exit.dir],(exit.dir+4)%8,exit.z});
                if(found==ports.end() || found->second==static_cast<int>(i))continue;
                const int b=found->second;if(!flat(current[b]))continue;
                for(int at=0;at<2;++at) {
                    const auto incoming=absolute(current[b],at);
                    if(incoming.x==exit.x+DX[exit.dir] && incoming.y==exit.y+DY[exit.dir] && incoming.dir==(exit.dir+4)%8 && incoming.z==exit.z)
                        offerChain(static_cast<int>(i),b,absolute(a,input),absolute(current[b],at^1));
                }
            }
        }
        // A trunk passing a bridge is an explicit destination for a short
        // third arm, even when its existing fading ends point elsewhere.
        // Reuse the exact two outside ports so the through road stays joined.
        timing.Begin(RoadJunctionToBridge);
        struct BankLink {int hub,bank,rank;};std::vector<BankLink> bankLinks;
        for(size_t bank=0;bank<bridgeLandings.size();++bank) {
            const auto& landing=bridgeLandings[bank];const auto* approachCell=GetCellAt(landing.at.X,landing.at.Y);
            const bool reached=approachCell && approachCell->Level==landing.z && IsDirtRoadTile(approachCell);
            if(reached)continue;
            for(size_t id=0;id<hubs.size();++id) {
                const auto& site=hubs[id];const auto p=site.art->ports[site.output];
                const int x=site.x+p.x+DX[p.dir],y=site.y+p.y+DY[p.dir];
                const int vx=landing.at.X-x,vy=landing.at.Y-y,reach=(std::max)(std::abs(vx),std::abs(vy));
                if(reach<2 || reach>24 || site.z+p.z!=landing.z || vx*DX[p.dir]+vy*DY[p.dir]<0
                    || (x-landing.at.X)*landing.dx+(y-landing.at.Y)*landing.dy<-2)continue;
                const int a=GetCellAt(x,y)?ground[x+side*y]:-1;
                const int b=ground[landing.at.X+side*landing.at.Y];
                if(a>=0 && a==b)bankLinks.push_back({static_cast<int>(id),static_cast<int>(bank),reach*100+static_cast<int>(CoordHash(x,y,seed)%31)});
            }
        }
        std::sort(bankLinks.begin(),bankLinks.end(),[](const BankLink&a,const BankLink&b){return a.rank<b.rank;});
        bool bankConnected=false;int bankAttempts=0;
        for(const auto& link:bankLinks) {
            if(++bankAttempts>24)break;const auto& site=hubs[link.hub];const auto& bank=bridgeLandings[link.bank];
            if(failedSites.count({site.x,site.y,bank.at.X,bank.at.Y,site.art->tile}))continue;
            TrailJournal journal;
            const auto objects=terrainObjects_;clear(current[site.a], journal);if(site.b>=0)clear(current[site.b], journal);
            const Image hub{site.x,site.y,site.z,site.art};bool fits=true;
            frames(hub,[&](int x,int y,int,const TileCellAttr&){fits&=free(x,y,hub.z);});
            if(fits)stamp(hub, journal);
            const auto p=hub.art->ports[site.output];
            if(fits && BuildDirtTrail(point(hub.x+p.x+DX[p.dir],hub.y+p.y+DY[p.dir]),bank.at,bank.at,p.dir,hub.z+p.z,-1,-1,&journal) && valid()) {
                bankConnected=true;++branches;protectedLandings.push_back(bank.at);break;
            }
            rollback(journal, objects);
            failedSites.emplace(site.x,site.y,bank.at.X,bank.at.Y,site.art->tile);
        }
        if(bankConnected)continue;
        // A fading diagonal end can already pass within two cells of a
        // bridge, while its nearest replaceable through strip lies far away.
        // Keep that end's outside port, insert a native T, and retain a real
        // fading cap on its other arm while the third arm reaches the bank.
        timing.Begin(RoadEndToBridge);
        struct CapBank {int cap,bank,rank;bool retract;};std::vector<CapBank> capBanks;
        for(size_t bank=0;bank<bridgeLandings.size();++bank) {
            const auto& landing=bridgeLandings[bank];if(IsDirtRoadTile(GetCellAt(landing.at.X,landing.at.Y)))continue;
            for(int cap:caps) {
                const auto& image=current[cap];const auto p=image.art->ports[0];
                const int reach=(std::max)(std::abs(image.x+p.x-landing.at.X),std::abs(image.y+p.y-landing.at.Y));
                if(image.z+p.z==landing.z && reach>=2 && reach<=18)
                    for(bool retract:{true,false})capBanks.push_back({cap,static_cast<int>(bank),reach,retract});
            }
        }
        std::sort(capBanks.begin(),capBanks.end(),[](const CapBank&a,const CapBank&b){return a.rank<b.rank;});
        int capAttempts=0;
        for(const auto& link:capBanks) {
            const auto& old=current[link.cap];const auto port=old.art->ports[0];const auto& bank=bridgeLandings[link.bank];
            const Stem tip=link.retract?stems.at(link.cap):Stem{old.x+port.x,old.y+port.y,old.z+port.z,(port.dir+4)%8,{link.cap}};
            for(const auto& art:catalogue)if(art.ports.size()==3)for(size_t input=0;input<3 && !bankConnected && capAttempts<=72;++input) {
                const auto pi=art.ports[input];if(pi.dir!=(tip.dir+4)%8)continue;
                const Image hub{tip.x-pi.x,tip.y-pi.y,tip.z-pi.z,&art};
                std::set<std::pair<int,int>> reusable, hubCells;
                for(int id:tip.removed)frames(current[id],[&](int x,int y,int,const TileCellAttr&){reusable.emplace(x,y);});
                bool fits=true;frames(hub,[&](int x,int y,int,const TileCellAttr& f){const auto*c=GetCellAt(x,y);
                    hubCells.emplace(x,y);
                    fits&=reusable.count({x,y})?(c && c->Level==hub.z && !c->SlopeIndex):free(x,y,hub.z);fits&=!f.rampType && !f.heightOffset;});
                if(!fits)continue;
                for(size_t output=0;output<3;++output)if(output!=input) {
                    const size_t spare=3-input-output;const auto p=art.ports[output],q=art.ports[spare];
                    const auto start=point(hub.x+p.x+DX[p.dir],hub.y+p.y+DY[p.dir]);
                    if((bank.at.X-start.X)*DX[p.dir]+(bank.at.Y-start.Y)*DY[p.dir]<0)continue;
                    for(const auto& cap:catalogue)if(cap.ports.size()==1 && cap.ports[0].dir==(q.dir+4)%8) {
                        if(++capAttempts>72)break;
                        const auto ep=cap.ports[0];
                        const Image end{hub.x+q.x+DX[q.dir]-ep.x,hub.y+q.y+DY[q.dir]-ep.y,hub.z+q.z-ep.z,&cap};
                        // Reject impossible caps before starting the road trial. Cells
                        // from the retracted stem are checked after it is cleared;
                        // all other cells must already be free and outside the hub.
                        bool possible=true;
                        frames(end,[&](int x,int y,int,const TileCellAttr& f){
                            if(f.rampType || f.heightOffset || hubCells.count({x,y})
                                || (!reusable.count({x,y}) && !free(x,y,end.z)))possible=false;
                        });
                        if(!possible)continue;
                        TrailJournal journal;
                        const auto objects=terrainObjects_;for(int id:tip.removed)clear(current[id], journal);
                        stamp(hub, journal, false);
                        bool clearCap=true;frames(end,[&](int x,int y,int,const TileCellAttr& f){clearCap&=free(x,y,end.z) && !f.rampType && !f.heightOffset;});
                        if(clearCap) {
                            stamp(end, journal, false);
                            if(BuildDirtTrail(start,bank.at,bank.at,p.dir,hub.z+p.z,-1,-1,&journal) && valid()) {
                                bankConnected=true;++branches;protectedLandings.push_back(bank.at);break;
                            }
                        }
                        rollback(journal, objects);
                    }
                    if(bankConnected || capAttempts>72)break;
                }
                if(bankConnected || capAttempts>72)break;
            }
            if(bankConnected || capAttempts>72)break;
        }
        if(bankConnected)continue;
        timing.Begin(RoadJunctionToEnd);
        std::sort(sites.begin(),sites.end(),[](const Site&a,const Site&b){return a.rank<b.rank;});
        bool inserted=false;int siteTries=0;
        for(const auto& site:sites) {
            const auto& a=current[site.a];const auto& end=current[site.target];const auto ep=end.art->ports[0];
            if(failedSites.count({site.x,site.y,end.x,end.y,site.art->tile}))continue;
            if(++siteTries>12)break;
            TrailJournal journal;
            const auto objects=terrainObjects_;
            const auto restore=[&]() {rollback(journal, objects);};
            clear(a, journal);if(site.b>=0)clear(current[site.b], journal);const auto& targetStem=stems.at(site.target);for(int id:targetStem.removed)clear(current[id], journal);
            const Image hub{site.x,site.y,site.z,site.art};bool fits=true;
            frames(hub,[&](int x,int y,int,const TileCellAttr&){fits&=free(x,y,hub.z);});
            if(fits) {
                stamp(hub, journal);
                const auto p=hub.art->ports[site.output];const auto start=point(hub.x+p.x+DX[p.dir],hub.y+p.y+DY[p.dir]);
                const auto target=point(targetStem.x-DX[targetStem.dir],targetStem.y-DY[targetStem.dir]);
                fits=BuildDirtTrail(start,target,{-1,-1},p.dir,hub.z+p.z,targetStem.dir,targetStem.z,&journal);
                if(fits && hub.art->ports.size()==4) {
                    for(size_t k=0;k<hub.art->ports.size();++k) {
                        const auto q=hub.art->ports[k];
                        if(static_cast<int>(k)==site.output || static_cast<int>(k)==site.input || static_cast<int>(k)==site.through)continue;
                        const auto from=point(hub.x+q.x+DX[q.dir],hub.y+q.y+DY[q.dir]);
                        std::set<int> used{root(site.a),root(site.target)};
                        fits=connectBranch(from,q.dir,hub.z+q.z,used,branchTargets(from,q.dir,used),journal);
                        if(!fits)break;
                    }
                }
            }
            if(fits && valid()){inserted=true;++joins;++branches;break;}
            rollback(journal, objects);failedSites.emplace(site.x,site.y,end.x,end.y,site.art->tile);
        }
        if(inserted)continue;
        timing.Begin(RoadJunctionPair);
        struct HubLink {int a,b,rank;};std::vector<HubLink> hubLinks;
        for(size_t i=0;i<hubs.size();++i)for(size_t j=i+1;j<hubs.size();++j) {
            const auto& a=hubs[i];const auto& b=hubs[j];if(root(a.a)==root(b.a))continue;
            const auto ap=a.art->ports[a.output],bp=b.art->ports[b.output];
            const int ax=a.x+ap.x+DX[ap.dir],ay=a.y+ap.y+DY[ap.dir];
            const int bx=b.x+bp.x+DX[bp.dir],by=b.y+bp.y+DY[bp.dir];
            const int vx=bx-ax,vy=by-ay,d=vx*vx+vy*vy;
            if(d<2*2 || d>105*105 || !GetCellAt(ax,ay) || !GetCellAt(bx,by)
                || ground[ax+side*ay]<0 || ground[ax+side*ay]!=ground[bx+side*by]
                || vx*DX[ap.dir]+vy*DY[ap.dir]<-8 || -vx*DX[bp.dir]-vy*DY[bp.dir]<-8
                || failedSites.count({a.x,a.y,b.x,b.y,a.art->tile}))continue;
            hubLinks.push_back({static_cast<int>(i),static_cast<int>(j),d+(d<=18*18?-100000
                :(largestSize-(std::max)(componentSize[root(a.a)],componentSize[root(b.a)]))*16)});
        }
        std::sort(hubLinks.begin(),hubLinks.end(),[](const HubLink&a,const HubLink&b){return a.rank<b.rank;});
        int hubAttempts=0;
        for(const auto& link:hubLinks) {
            if(++hubAttempts>18)break;const auto&a=hubs[link.a];const auto&b=hubs[link.b];
            TrailJournal journal;
            const auto objects=terrainObjects_;
            clear(current[a.a], journal);if(a.b>=0)clear(current[a.b], journal);clear(current[b.a], journal);if(b.b>=0)clear(current[b.b], journal);
            bool fits=true;
            for(const auto* site:{&a,&b}) {
                const Image hub{site->x,site->y,site->z,site->art};
                frames(hub,[&](int x,int y,int,const TileCellAttr&){fits&=free(x,y,hub.z);});
                if(!fits)break;
                stamp(hub, journal);
            }
            const auto ap=a.art->ports[a.output],bp=b.art->ports[b.output];
            if(fits && BuildDirtTrail(point(a.x+ap.x+DX[ap.dir],a.y+ap.y+DY[ap.dir]),point(b.x+bp.x,b.y+bp.y),{-1,-1},ap.dir,a.z+ap.z,bp.dir,b.z+bp.z,&journal) && valid()) {
                inserted=true;++joins;branches+=2;break;
            }
            rollback(journal, objects);
            failedSites.emplace(a.x,a.y,b.x,b.y,a.art->tile);
        }
        if(inserted)continue;
        // Grow additional coverage from a real trunk junction. Seeding a new
        // capped trail here would increase the fragment count again.
        if(grow && allowGrowth && spurs<spurBudget && roadCells<coverageGoal) {
            timing.Begin(RoadSpurs);
            std::vector<int> order;for(size_t i=0;i<hubs.size();++i)order.push_back(static_cast<int>(i));
            std::sort(order.begin(),order.end(),[&](int i,int j) {
                const auto rank=[&](int k){return (largestSize-componentSize[root(hubs[k].a)])*1000
                    +static_cast<int>(CoordHash(hubs[k].x,hubs[k].y,seed^spurs)%1000);};return rank(i)<rank(j);
            });
            int attempts=0;
            for(int id:order) {
                const auto& site=hubs[id];const auto p=site.art->ports[site.output];
                const auto start=point(site.x+p.x+DX[p.dir],site.y+p.y+DY[p.dir]);
                for(int length:{28,40,20}) {
                    const auto target=point(start.X+DX[p.dir]*length,start.Y+DY[p.dir]*length);
                    if(triedGrowth.count({site.x,site.y,target.X,target.Y}) || !free(target.X,target.Y,site.z+p.z))continue;
                    if(++attempts>12)break;triedGrowth.emplace(site.x,site.y,target.X,target.Y);
                    TrailJournal journal;
                    const auto objects=terrainObjects_;clear(current[site.a], journal);if(site.b>=0)clear(current[site.b], journal);
                    const Image hub{site.x,site.y,site.z,site.art};bool fits=true;
                    frames(hub,[&](int x,int y,int,const TileCellAttr&){fits&=free(x,y,hub.z);});
                    if(fits)stamp(hub, journal);
                    if(fits && BuildDirtTrail(start,target,{-1,-1},p.dir,site.z+p.z,-1,-1,&journal) && valid()){inserted=true;++spurs;++branches;allowGrowth=false;break;}
                    rollback(journal, objects);
                }
                if(inserted || attempts>12)break;
            }
        }
        if(inserted)continue;
        if(goals.empty()){if(grow && !allowGrowth && grown<growthBudget && roadCells<coverageGoal){allowGrowth=true;continue;}break;}
        timing.Begin(RoadEndJunction);
        bool committed=false;int tries=0;
        for(const auto& goal:goals) {
            if(++tries>6)break;
            const auto& a=current[goal.a];const auto ap=a.art->ports[0];
            const auto& b=current[goal.b];
            const auto& targetStem=stems.at(goal.b);
            const auto target=point(targetStem.x-DX[targetStem.dir],targetStem.y-DY[targetStem.dir]);
            TrailJournal journal;
            const auto objects=terrainObjects_;
            const auto restore=[&]() {rollback(journal, objects);};
            struct Choice {const Art* art;int input,output;uint32_t rank;};std::vector<Choice> choices;
            for(const auto& art:catalogue)if(art.ports.size()>=3)for(size_t input=0;input<art.ports.size();++input) {
                if(art.ports[input].dir!=ap.dir)continue;
                for(size_t output=0;output<art.ports.size();++output)if(output!=input) {
                    const auto p=art.ports[output];const int heading=(target.X-a.x)*DX[p.dir]+(target.Y-a.y)*DY[p.dir];
                    choices.push_back({&art,static_cast<int>(input),static_cast<int>(output),
                        static_cast<uint32_t>(1000-(std::max)(-100,(std::min)(100,heading)))*1000
                        +CoordHash(art.tile,a.x+a.y,seed)%1000});
                }
            }
            std::sort(choices.begin(),choices.end(),[](const Choice& a,const Choice& b){return a.rank<b.rank;});
            int candidates=0;
            for(const auto& choice:choices) {
                const auto input=choice.art->ports[choice.input];
                const Image hub{a.x+ap.x-input.x,a.y+ap.y-input.y,a.z+ap.z-input.z,choice.art};
                // Find a destination for every spare arm before carving the
                // direct route. These lists use the immutable ground regions
                // and road components of this round, even during a trial.
                struct BranchExit {
                    CellStruct from;
                    int direction, level;
                    std::vector<BranchTarget> targets;
                };
                std::vector<BranchExit> branchesToConnect;
                std::set<int> used{root(goal.a),root(goal.b)};
                bool hasDestinations = true;
                for (int k = 0; k < static_cast<int>(hub.art->ports.size()); ++k) {
                    if (k == choice.input || k == choice.output) continue;
                    const auto& port = hub.art->ports[k];
                    const auto from = point(hub.x + port.x + DX[port.dir], hub.y + port.y + DY[port.dir]);
                    auto targets = branchTargets(from, port.dir, used);
                    if (targets.empty()) {
                        hasDestinations = false;
                        break;
                    }
                    branchesToConnect.push_back({from, port.dir, hub.z + port.z, std::move(targets)});
                }
                if (!hasDestinations) continue;
                if (++candidates > 7) break;
                rollback(journal, objects);
                clear(a, journal);
                for (int id : targetStem.removed) clear(current[id], journal);
                bool fits=true;frames(hub,[&](int x,int y,int,const TileCellAttr&){fits&=free(x,y,hub.z);});
                if(!fits)continue;
                stamp(hub, journal);
                const auto& output = hub.art->ports[choice.output];
                const auto start = point(hub.x + output.x + DX[output.dir], hub.y + output.y + DY[output.dir]);
                if (!BuildDirtTrail(start,target,{-1,-1},output.dir,hub.z+output.z,targetStem.dir,targetStem.z,&journal)) continue;
                const bool connected = std::all_of(branchesToConnect.begin(), branchesToConnect.end(), [&](const BranchExit& branch) {
                    return connectBranch(branch.from,branch.direction,branch.level,used,branch.targets,journal);
                });
                if(connected && valid()){committed=true;++branches;++joins;break;}
            }
            if(committed)break;
            rollback(journal, objects);failed.emplace(a.x,a.y,b.x,b.y);
        }
        if(!committed){if(grow && !allowGrowth && grown<growthBudget && roadCells<coverageGoal){allowGrowth=true;continue;}break;}
    }
    // A disconnected little decorative fragment adds visual noise. Keep
    // the main network and useful bridge/ramp approaches; withdraw short
    // remnants which could not be joined, restoring their actual surface.
    timing.Begin(RoadTrim);
    const auto final=images();std::vector<int> parent(final.size());for(size_t i=0;i<parent.size();++i)parent[i]=static_cast<int>(i);
    const auto root=[&](int id){while(parent[id]!=id)id=parent[id];return id;};std::map<Key,int> finalPorts;
    for(size_t i=0;i<final.size();++i)for(const auto&p:final[i].art->ports)finalPorts[{final[i].x+p.x,final[i].y+p.y,p.dir,final[i].z+p.z}]=static_cast<int>(i);
    for(const auto&e:finalPorts){const int x=std::get<0>(e.first),y=std::get<1>(e.first),d=std::get<2>(e.first),z=std::get<3>(e.first);const auto mate=finalPorts.find({x+DX[d],y+DY[d],(d+4)%8,z});if(mate!=finalPorts.end())parent[root(e.second)]=root(mate->second);}
    struct Extent {int x0=100000,y0=100000,x1=-1,y1=-1,cells=0;bool useful=false;};std::map<int,Extent> extent;
    std::vector<std::tuple<int,int,int>> banks;
    CellIterator bankScan;bankScan.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto*c=bankScan.Next())if(c->OverlayData==1 && (c->OverlayTypeIndex==92 || c->OverlayTypeIndex==94 || c->OverlayTypeIndex==96 || c->OverlayTypeIndex==98))banks.emplace_back(CellX(c),CellY(c),c->Level);
    bankScan.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto*c=bankScan.Next())if(!c->Height)for(const auto& h:MapGenWoodBridges::Heads)
        if(c->IsoTileTypeIndex==woodBridgeSetIndex_+h.slot-1) {
            const auto*f=TileCellAttrAt(c->IsoTileTypeIndex,0);
            banks.emplace_back(CellX(c)+h.entryX,CellY(c)+h.entryY,c->Level-(f?f->heightOffset:0)+4);
        }
    for(size_t i=0;i<final.size();++i)frames(final[i],[&](int x,int y,int,const TileCellAttr&) {
        auto&e=extent[root(static_cast<int>(i))];++e.cells;e.x0=(std::min)(e.x0,x);e.y0=(std::min)(e.y0,y);e.x1=(std::max)(e.x1,x);e.y1=(std::max)(e.y1,y);const auto*c=GetCellAt(x,y);
        for(const auto&b:banks)if((std::max)(std::abs(x-std::get<0>(b)),std::abs(y-std::get<1>(b)))<=10 && std::abs(c->Level-std::get<2>(b))<=1)e.useful=true;
        if(c->SlopeIndex)for(const auto&r:placedRamps_)if((std::max)(std::abs(x-r.x),std::abs(y-r.y))<=9 && c->Level>=r.level-4 && c->Level<=r.level)e.useful=true;
    });
    int mainRoot=-1,most=0,withdrawn=0;for(const auto&e:extent)if(e.second.cells>most){most=e.second.cells;mainRoot=e.first;}
    std::set<int> remove;for(const auto&e:extent)if(e.first!=mainRoot && !e.second.useful && (std::max)(e.second.x1-e.second.x0,e.second.y1-e.second.y0)<24)remove.insert(e.first);
    for(size_t i=0;i<final.size();++i)if(remove.count(root(static_cast<int>(i))))frames(final[i],[&](int x,int y,int,const TileCellAttr&) {
        auto*c=GetCellAt(x,y);c->IsoTileTypeIndex=c->SlopeIndex?rampBaseIndex_+c->SlopeIndex-1:0;c->Height=0;if(workCells_)WorkAt(x,y).Byte(69)=0;++withdrawn;
        if (search) search->UpdateRoadCell(c, IsDirtRoadTile(c));
    });
    DiagLog("TRAIL-NETWORK components=%d/%d joined=%d junctions=%d grown=%d spurs=%d withdrawn=%d",initialComponents,lastComponents,joins,branches,grown,spurs,withdrawn);
}
