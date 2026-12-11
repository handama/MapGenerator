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
#include "MapGenContourPlan.inl"
#include "MapGenLandformOutline.h"
#include "MapGenShorePath.h"
#include "MapGenOre.h"
#include "MapGenConnections.h"
#include "MapGenHillSurface.h"
#include "MapGenHighwayGeometry.h"

using namespace MapGenConnections;

#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_map>
#include <vector>
#include <functional>

void RandomMapGenerator::CaptureRampBoundaryContours()
{
    const int side = size_.workSide;
    const auto count = GetWorkCellCount();
    rampBoundaryLevels_.assign(count,0xff);
    std::vector<MapGenContours::ContourSurface> surface(count);
    const auto catalogue = CaptureTerrainCatalogue();
    CellIterator ground;
    ground.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell = ground.Next()) {
        const auto at = static_cast<uint32_t>(cell->MapCoords);
        const auto index = (at&0xffff)+side*(at>>16);
        const Cell image{cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex};
        const auto art = catalogue.shapes.find(image.tile);
        const auto* fall = art != catalogue.shapes.end() && art->second.kind == Kind::Waterfall
            ? TileCellAttrAt(image.tile,image.sub) : nullptr;
        const bool wet = IsWetSurface(catalogue,image) || (fall && (fall->terrainType == 9 || fall->terrainType == 10));
        rampBoundaryLevels_[index] = cell->Level;
        surface[index] = {cell->Level,wet};
    }
    rampBoundaryContours_ = std::make_shared<MapGenContours::ContourPlan>(
        MapGenContours::ContourPlan::Trace(side,side,surface));
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    if (GetEnvironmentVariableA("RMG_CAPTURE_CONTOUR_PLAN",nullptr,0)) {
        const auto path = outputDir_ + L"ordered-contours-r" + std::to_wstring(regionStageAttempt_)
            + L"-" + std::to_wstring(config_.mapRngSeed) + L".txt";
        std::ofstream capture(path.c_str());
        capture << "RMG_CONTOURS 1 " << size_.mapWidth << ' ' << size_.mapHeight
            << ' ' << config_.mapRngSeed << '\n';
        for (int y = 0; y < side; ++y) for (int x = 0; x < side; ++x) {
            const auto& cell = surface[x+y*side];
            if (cell.level < 0) continue;
            capture << "C " << x << ' ' << y << ' ' << cell.level << ' ' << cell.wet << '\n';
        }
        const auto& curves = rampBoundaryContours_->Contours();
        for (size_t id = 0; id < curves.size(); ++id) {
            const auto& curve = curves[id];
            capture << "R " << id << ' ' << curve.plane.low << ' ' << curve.plane.high << ' ' << curve.closed << '\n';
            for (size_t order = 0; order < curve.edges.size(); ++order) {
                const auto& edge = curve.edges[order];
                capture << "E " << id << ' ' << order << ' ' << edge.rim.corner.first << ' '
                    << edge.rim.corner.second << ' ' << edge.rim.outward << ' ' << static_cast<int>(edge.family) << '\n';
            }
        }
    }
#endif
}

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
void RandomMapGenerator::ReserveRampApproach(TerrainReservations& reservations,
    const Snapshot& catalogue, const Placement& ramp) const
{
    const auto end = MicroRampEnd(catalogue.shapes.at(ramp.tile).slot);
    if (end.dir < 0) return;
    for (const auto at : CliffRampApproachArea(ramp.x+end.x,ramp.y+end.y,end.dir))
        if (CellExists(at.first,at.second)) reservations.rampApproach.emplace(at,ramp.datum);
}

template<class TileAt>
static bool RampPortHasMate(const ShapeCatalogue& shapes,const Shape& ramp,const Port& port,XY mouth,
    const TileAt& tileAt)
{
    const auto cell = tileAt(mouth);
    if (!cell) return false;
    const auto art = shapes.find(cell->tile);
    if (art == shapes.end()) return false;
    const auto& mate = art->second;
    const auto member = std::find_if(mate.frames.begin(),mate.frames.end(),[&](const Frame& frame) {
        return frame.sub == cell->sub;
    });
    if (member == mate.frames.end()) return false;
    const int x=mouth.first-member->x, y=mouth.second-member->y, datum=cell->level-member->z;
    if (std::none_of(mate.ports.begin(),mate.ports.end(),[&](const Port& next) {
        return next.domain == port.domain && next.dir == (port.dir^2) && next.side == port.side
            && next.x == member->x && next.y == member->y && datum+next.datum == port.datum
            && CompatibleCliffPorts(ramp,port,mate,next);
    })) return false;
    return std::all_of(mate.frames.begin(),mate.frames.end(),[&](const Frame& frame) {
        const auto placed = tileAt({x+frame.x,y+frame.y});
        return placed && placed->tile == mate.tile && placed->sub == frame.sub && placed->level == datum+frame.z;
    });
}

void RandomMapGenerator::RefreshRampApproachReservations(const Snapshot& catalogue)
{
    if (!frozenTerrainReservations_ || frozenTerrainReservations_->rampApproach.empty()) return;
    const auto& previous = frozenTerrainReservations_->rampApproach;
    decltype(TerrainReservations::rampApproach) pending;
    const auto tileAt = [&](XY at) -> std::optional<Cell> {
        const auto* cell = GetCellAt(at.first,at.second);
        if (!cell) return {};
        return Cell{cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex};
    };
    // Rebuild the shared alternative seats from the unresolved sockets.
    // The slope frames, exact sockets and any overlapping owner stay protected.
    for (const auto& [mouth,bindings] : frozenTerrainReservations_->sockets) for (const auto& [tile,port] : bindings) {
        const auto art = catalogue.shapes.find(tile);
        const auto owner = tileAt({port.x,port.y});
        if (!owner || owner->tile != tile || art == catalogue.shapes.end()
            || art->second.kind != Kind::Ramp || port.domain != Domain::Cliff
            || RampPortHasMate(catalogue.shapes,art->second,port,mouth,tileAt)) continue;
        for (const auto at : CliffRampApproachArea(port.x,port.y,port.dir)) {
            const auto prior = previous.find(at);
            if (prior == previous.end()) continue;
            const auto [kept,inserted] = pending.try_emplace(at,port.datum);
            if (!inserted && prior->second == port.datum) kept->second = port.datum;
        }
    }
    if (pending == previous) return;
    auto reservations = std::make_shared<TerrainReservations>(*frozenTerrainReservations_);
    reservations->rampApproach = std::move(pending);
    frozenTerrainReservations_ = std::move(reservations);
}

void RandomMapGenerator::RegisterFixedTerrain(const RegionalContourPlan* contourPlan)
{
    using namespace MapGenConnections;
    const auto scene = CaptureTerrainConnections(false);
    auto reservations = frozenTerrainReservations_
        ? std::make_shared<TerrainReservations>(*frozenTerrainReservations_)
        : std::make_shared<TerrainReservations>();
    // Flat road frames are still queued during the last inventory. They
    // are reserved by the approved paving plan until they are published.
    const auto images = InventoryNativeImages(scene);
    reservations->rampApproach.clear();
    reservations->elevatedDeckFloor.clear();
    for (const auto& image : images) {
        const auto& shape = scene.shapes.at(image.tile);
        if (!image.complete || (shape.ports.empty() && shape.kind != Kind::HighBridge)) continue;
        if (IsOrdinaryContour(shape)) {
            // Some river transitions use a shared ordinary cliff tile.
            // Reserve the transition and its dry socket, just as for a ramp
            // or abutment. The tile family alone does not identify its role.
            if (shape.kind != Kind::Cliff || std::none_of(plateauWaterContacts_.begin(),plateauWaterContacts_.end(),
                [&](const PlateauWaterContact& bank) {
                    return std::any_of(bank.riverJunctions.begin(),bank.riverJunctions.end(),[&](const auto& junction) {
                        const auto& piece = junction.piece;
                        return junction.wetPort >= 0 && std::tie(piece.x,piece.y,piece.tile,piece.datum)
                            == std::tie(image.x,image.y,image.tile,image.datum);
                    });
                })) continue;
        }
        ReserveTerrainImage(*reservations,shape,image);
    }
    // The elevated overlay lives on the middle lane. The two other lanes
    // have to keep their original floor and datum through cliff placement
    // and hills as well, including for a shorter single-span crossing.
    for (const auto& [at,cell] : scene.cells) {
        if (!MapGenBridgeTiles::PavedHigh(cell.overlay)) continue;
        const bool alongX = MapGenBridgeTiles::HighX(cell.overlay);
        for (int lane = -1; lane <= 1; ++lane) {
            const XY floor{at.first+!alongX*lane,at.second+alongX*lane};
            if (scene.cells.count(floor)) reservations->elevatedDeckFloor.insert(floor);
        }
    }
    for (const auto& ramp : rampTransactions_) for (const auto& frame : ramp.before) {
        const XY at{CellX(&frame.cell),CellY(&frame.cell)};
        const auto* cell = GetCellAt(at.first,at.second);
        if (cell && cell->SlopeIndex) reservations->frames.insert(at);
    }
    std::map<XY,const Cell*> planned;
    if (contourPlan) for (const auto& [at,frame] : contourPlan->frames) planned[at] = &frame;
    const auto effectiveFrame = [&](XY at) -> const Cell* {
        const auto pending = planned.find(at);
        if (pending != planned.end()) return pending->second;
        const auto live = scene.cells.find(at);
        return live == scene.cells.end() ? nullptr : &live->second;
    };
    const auto hasPublishedMate = [&](const Placement& ramp, const Shape& shape) {
        if (!contourPlan) return false;
        return std::all_of(shape.ports.begin(),shape.ports.end(),[&](Port port) {
            const XY at{ramp.x+port.x+kDirX[2*port.dir],ramp.y+port.y+kDirY[2*port.dir]};
            port.datum += ramp.datum;
            return RampPortHasMate(scene.shapes,shape,port,at,effectiveFrame);
        });
    };
    for (const auto& image : images) {
        const auto& shape = scene.shapes.at(image.tile);
        // A verified companion uses the named socket. The other seats were
        // alternatives while the port was open, including in a road draft
        // whose approved cliff tiles have not been installed yet.
        if (image.complete && shape.kind == Kind::Ramp && !hasPublishedMate(image,shape))
            ReserveRampApproach(*reservations,scene,image);
    }
    frozenTerrainReservations_ = std::move(reservations);
}

void RandomMapGenerator::RegisterFixedRamp(const RampTransaction& ramp)
{
    if (!frozenTerrainReservations_ && !regionalLayoutDraft_) return;
    auto reservations = frozenTerrainReservations_
        ? std::make_shared<TerrainReservations>(*frozenTerrainReservations_)
        : std::make_shared<TerrainReservations>();
    const auto catalogue = CaptureTerrainCatalogue();
    std::vector<Placement> wings;
    // The journal lists the changed cells. Read only these frames and their
    // owners so every accepted ramp can reserve its own native joints.
    for (const auto& before : ramp.before) {
        const XY at{CellX(&before.cell), CellY(&before.cell)};
        const auto* cell = GetCellAt(at.first, at.second);
        if (cell->SlopeIndex) reservations->frames.insert(at);
        const auto shape = catalogue.shapes.find(cell->IsoTileTypeIndex);
        if (shape == catalogue.shapes.end() || shape->second.kind != Kind::Ramp) continue;
        const auto& art = shape->second;
        const auto frame = std::find_if(art.frames.begin(), art.frames.end(), [&](const Frame& member) {
            return member.sub == cell->Height;
        });
        if (frame == art.frames.end()) continue;
        const Placement image{at.first-frame->x, at.second-frame->y, art.tile, cell->Level-frame->z, true};
        if (std::all_of(art.frames.begin(), art.frames.end(), [&](const Frame& member) {
            const auto* actual = GetCellAt(image.x+member.x, image.y+member.y);
            return actual && actual->IsoTileTypeIndex == image.tile && actual->Height == member.sub
                && actual->Level == image.datum+member.z;
        }) && std::none_of(wings.begin(),wings.end(),[&](const Placement& prior) {
            return std::tie(prior.x,prior.y,prior.tile) == std::tie(image.x,image.y,image.tile);
        })) {
            ReserveTerrainImage(*reservations, art, image);
            wings.push_back(image);
        }
    }
    for (const auto& wing : wings) ReserveRampApproach(*reservations,catalogue,wing);
    frozenTerrainReservations_ = std::move(reservations);
}

bool RandomMapGenerator::IsFixedTerrainCell(int x,int y) const
{
    const XY at{x,y};
    return (frozenTerrainReservations_ && frozenTerrainReservations_->Contains(at))
        || std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),at);
}

bool RandomMapGenerator::FitsFixedTerrain(const MapCell& cell,int x,int y,int sub,int level,
    const MapGenConnections::Placement& image) const
{
    const MapGenConnections::XY at{x,y};
    // A fixed frame can be read or specified unchanged. A vacant socket
    // belongs to the connecting image, so its intended mate may change it.
    if ((frozenTerrainReservations_ && frozenTerrainReservations_->FixedFrame(at))
        || std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),at))
        return cell.IsoTileTypeIndex == image.tile && cell.Height == sub && cell.Level == level;
    return !frozenTerrainReservations_ || !frozenTerrainReservations_->Contains(at)
        || RespectsTerrainSocket(*frozenTerrainReservations_,CaptureTerrainCatalogue().shapes,at,image);
}

bool RandomMapGenerator::CliffFootprintFits(const MapCell* anchor, int slot, int baseLevel, bool protectRoadGuide) const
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
        const auto* n=GetCellAt(x,y);
        if (!n) continue;
        const int headSlot = n->IsoTileTypeIndex-bridgeSetIndex_+1;
        const bool bridgeHead = bridgeSetIndex_ >= 0 && headSlot >= 1 && headSlot <= 6;
        if (!bridgeHead && !IsBigRampPiece(n)) {
            // A proposed return can use the spare land along the road. Its
            // end still needs a native cliff socket, which normal paving
            // does not provide. Check the frozen road, not a guide's apron.
            if (regionalLayoutDraft_ && (IsPavedRoadTile(n) || IsPavedRoadEndTile(n))
                && std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),MapGenConnections::XY{x,y})) return false;
            continue;
        }
        const auto* attr=TileCellAttrAt(n->IsoTileTypeIndex,n->Height);
        if(!attr || !attr->hasFrame || attr->cellsInX<=0)return false;
        const int rx=x-n->Height%attr->cellsInX,ry=y-n->Height/attr->cellsInX;
        if (bridgeHead) {
            using namespace MapGenConnections;
            static const auto headPorts = [] {
                std::array<std::vector<Port>,6> ports;
                for (int i = 0; i < 6; ++i) ports[i] = PortsFor(Kind::HighBridge,i+1);
                return ports;
            }();
            const auto& ports = headPorts[headSlot-1];
            Shape head, cliff;
            head.slot = headSlot;
            head.kind = Kind::HighBridge;
            cliff.slot = slot;
            cliff.kind = Kind::Cliff;
            if (std::none_of(ports.begin(),ports.end(),[&](const Port& p) {
                return p.dir == (port.dir^2) && p.side == port.side && rx+p.x == x && ry+p.y == y
                    && n->Level-attr->heightOffset+p.datum == datum
                    && CompatibleCliffPorts(cliff,{port.x,port.y,port.dir,port.side},head,p);
            })) return false;
            continue;
        }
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
            if (std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),MapGenConnections::XY{x,y})) return false;
            if (!CellExists(x, y))
    return false;               // out of bounds: half the piece would stick out

            const MapCell* c = GetCellAt(x, y);
            if (c == nullptr)
                return false;
            if (!FitsFixedTerrain(*c,x,y,bit,level,{ax,ay,shoreTileIndex_+slot-1,datum,true})) return false;
            if (level > RegionViewHeightLimit(x, y))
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
            // Preserve shoulders already graded as part of a bridge or
            // road formation. The exact port solver can still use bare
            // land outside the frozen pavement for its local return.
            if (protectRoadGuide && protectPavedHighwayShoulders_ && highwayTerrainReservation_.count({x,y})) {
                const bool roadTread = std::any_of(highwayGuides_.begin(),highwayGuides_.end(),[&](const HighwayGuide& guide) {
                    const int station = guide.alongX ? x : y;
                    const int lane = guide.alongX ? y : x;
                    return guide.first <= station && station <= guide.last && std::abs(lane-guide.line) <= 1;
                });
                if (roadTread || (!decorativeTerrain_.empty() && (decorativeTerrain_[x + size_.workSide*y] & 32)))
                    return false;
            }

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
    // Native ramp flanks extend beyond their tread. Keep them clear of a
    // shared cliff face surveyed just outside the ramp's main corridor.
    const auto elevation = [&](int across,int forward) {
        const int x = hx+nx*forward-ny*across, y = hy+ny*forward+nx*across;
        const auto* cell = GetCellAt(x,y);
        return !cell ? -1 : projectedLevels ? (*projectedLevels)[x+side*y] : cell->Level;
    };
    for (int bank : {-1,1}) {
        int shared = 0;
        for (int lane = half+1; lane <= half+4; ++lane) {
            const int t = bank*lane;
            const bool close = elevation(t,-2) == highLevel+4 && elevation(t,-1) == highLevel
                && elevation(t,0) == highLevel && elevation(t,1) == highLevel-4;
            shared = close ? shared+1 : 0;
            if (shared == 3) return false;
        }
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
    if (!highwayTerrainReservation_.empty())
        for (int col = x; col < x+w; ++col) {
            const auto cell = highwayTerrainReservation_.lower_bound({col,y});
            if (cell != highwayTerrainReservation_.end() && cell->first == col && cell->second < y+h) return false;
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

std::vector<std::pair<MapCell*,int>> RandomMapGenerator::DryRampBankSupport(
    const std::vector<MapCell*>& grade, int high, int ownerId, int targetId)
{
    constexpr int dx[]{1,0,-1,0},dy[]{0,1,0,-1};
    constexpr int edge[][2]{{1,2},{3,2},{0,3},{0,1}};
    const std::set<const MapCell*> used(grade.begin(),grade.end());
    std::map<MapCell*,int> requested;
    for (const auto* cell : grade) {
        if (cell->SlopeIndex==0 || cell->SlopeIndex>=std::size(MapGenHills::Corners)) continue;
        const auto* frame=TileCellAttrAt(cell->IsoTileTypeIndex,cell->Height);
        if (!frame || frame->terrainType==15) continue;
        const auto& corners=MapGenHills::Corners[cell->SlopeIndex];
        for (int d=0;d<4;++d) {
            if (corners[edge[d][0]]!=corners[edge[d][1]]) continue;
            const int plane=cell->Level+corners[edge[d][0]];
            if (plane!=high && plane!=high-4) continue;
            const int x=CellX(cell)+dx[d],y=CellY(cell)+dy[d];
            auto* ground=GetCellAt(x,y);
            if (!ground || used.count(ground) || !IsPlaceholderTile(ground) || ground->SlopeIndex
                || ground->Level==plane || (ground->Level!=high && ground->Level!=high-4)
                || ground->OverlayTypeIndex>=0 || (ground->AltFlags&AltCellFlags_ContainsBuilding)
                || !IsWithinUsableArea({static_cast<int16_t>(x),static_cast<int16_t>(y)},true)
                || IsFixedTerrainCell(x,y) || IsStartClearArea(x,y) || IsReservedTerrainCorridor(x,y)
                || highwayTerrainReservation_.count({x,y}) || IsReservedWaterfallApron(x,y)
                || IsPendingPlateauWaterFootprint(x,y)) continue;
            const int mark=WorkAt(x,y).data[14];
            if (mark!=ownerId && mark!=targetId) continue;
            // A flat edge may borrow the cell immediately outside the
            // grade. It has to join the existing bank on another side.
            // Such a flat cell cannot justify any further earthwork.
            bool joinsBank=false;
            for (int side=0;side<4 && !joinsBank;++side) {
                const auto* bank=GetCellAt(x+dx[side],y+dy[side]);
                if (!bank || bank->Level!=plane || bank->SlopeIndex) continue;
                if (IsPlaceholderTile(bank) && !used.count(bank)) joinsBank=true;
                else if (used.count(bank) && IsBigRampPiece(bank)) {
                    const auto* art=TileCellAttrAt(bank->IsoTileTypeIndex,bank->Height);
                    joinsBank=art && art->terrainType!=15;
                }
            }
            if (!joinsBank) continue;
            const auto [position,inserted]=requested.emplace(ground,plane);
            if (!inserted && position->second!=plane) position->second=-1;
        }
    }
    std::vector<std::pair<MapCell*,int>> supports;
    for (const auto& [ground,plane] : requested)
        if (plane>=0) supports.emplace_back(ground,plane);
    return supports;
}

bool RandomMapGenerator::FitDryRampFootprint(const std::vector<MapCell*>& grade, int high,
    std::vector<XY>* landings) const
{
    if (grade.empty()) return false;
    constexpr int dx[]{1,0,-1,0},dy[]{0,1,0,-1};
    constexpr int edge[][2]{{1,2},{3,2},{0,3},{0,1}};
    const auto connected = [&](const MapCell& cell, const MapCell& next, int dir) {
        if (cell.SlopeIndex >= std::size(MapGenHills::Corners) || next.SlopeIndex >= std::size(MapGenHills::Corners))
            return false;
        for (int corner = 0; corner < 2; ++corner)
            if (cell.Level+MapGenHills::Corners[cell.SlopeIndex][edge[dir][corner]]
                != next.Level+MapGenHills::Corners[next.SlopeIndex][edge[dir^2][corner]])
                return false;
        return true;
    };
    const auto ordinaryTread=[&](const MapCell& cell) {
        return cell.SlopeIndex && cell.IsoTileTypeIndex==rampBaseIndex_+cell.SlopeIndex-1;
    };
    const auto walkable=[&](const MapCell& cell) {
        if (shoreTileIndex_ >= 0 && cell.IsoTileTypeIndex >= shoreTileIndex_
            && cell.IsoTileTypeIndex < shoreTileIndex_+40) return false;
        if (!IsBigRampPiece(&cell)) return true;
        const auto* frame=TileCellAttrAt(cell.IsoTileTypeIndex,cell.Height);
        return frame && frame->hasFrame && frame->terrainType!=15;
    };
    const auto becomesWall=[&](const MapCell& cell) {
        if (cell.SlopeIndex || !IsPlaceholderTile(&cell)) return false;
        const int x=CellX(&cell),y=CellY(&cell);
        for (int dir=0;dir<4;++dir) {
            const auto* wall=GetCellAt(x+dx[dir],y+dy[dir]);
            if (wall && !IsRampArtCell(wall) && wall->Level==cell.Level+4) return true;
        }
        return false;
    };
    std::map<XY,size_t> footprint;
    for (size_t i=0;i<grade.size();++i) footprint.emplace(XY{CellX(grade[i]),CellY(grade[i])},i);
    std::vector<uint8_t> seen(grade.size());
    std::vector<size_t> members;
    bool crossing=false;
    for (size_t i=0;i<grade.size();++i) {
        if (seen[i]) continue;
        seen[i]=1;
        if (!walkable(*grade[i])) continue;
        members.assign(1,i);
        bool upper=false,lower=false,tread=false;
        for (size_t j=0;j<members.size();++j) {
            const auto* cell=grade[members[j]];
            const int x=CellX(cell),y=CellY(cell);
            const bool ordinary=ordinaryTread(*cell);
            tread |= ordinary;
            for (int dir=0;dir<4;++dir) {
                const XY at{x+dx[dir],y+dy[dir]};
                const auto* next=GetCellAt(at.first,at.second);
                if (!next || !walkable(*next)) continue;
                if (!connected(*cell,*next,dir)) {
                    // The sloped outer frames of a native wing also own a
                    // surface. It must meet the bank now. Wall painting
                    // leaves ground that supports an existing ramp alone,
                    // so a mismatched bare cell here cannot be fixed later.
                    if ((ordinaryTread(*next) || IsPlaceholderTile(next) || IsGreenGroundTile(next))
                        && (cell->SlopeIndex || next->SlopeIndex || !becomesWall(*next))) {
                        if (MapGenTiming::DetailEnabled()) std::printf(
                            "DRY-GRADE-EDGE at=%d,%d tile=%d/%d level=%d ramp=%d peer=%d,%d tile=%d/%d level=%d ramp=%d\n",
                            x,y,cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex,
                            at.first,at.second,next->IsoTileTypeIndex,next->Height,next->Level,next->SlopeIndex);
                        return false;
                    }
                    continue;
                }
                const auto own=footprint.find(at);
                if (own!=footprint.end()) {
                    if (!std::exchange(seen[own->second],1)) members.push_back(own->second);
                    continue;
                }
                if (next->SlopeIndex || !IsPlaceholderTile(next) || IsWaterTile(next)
                    || next->OverlayTypeIndex >= 0 || (next->AltFlags & AltCellFlags_ContainsBuilding)
                    || (next->Level!=high && next->Level!=high-4)) continue;
                // A low flat cell directly beside an unrelated cliff will
                // be covered by PlaceCliffs and cannot be a landing.
                if (!becomesWall(*next)) {
                    upper |= next->Level==high;
                    lower |= next->Level==high-4;
                    if (landings) landings->push_back(at);
                }
            }
        }
        // A side of the sculpted tread can lead to one bank or rejoin the
        // crossing. Ordinary slopes completely isolated from both banks
        // have no support. At least one component must join both banks.
        if (tread && !upper && !lower) return false;
        crossing |= upper && lower;
    }
    if (landings) {
        std::sort(landings->begin(),landings->end());
        landings->erase(std::unique(landings->begin(),landings->end()),landings->end());
    }
    return crossing;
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

namespace
{
    struct NoiseAxis { int corner, weight; };

    NoiseAxis ShapeNoiseAxis(int coordinate, int scale)
    {
        const int corner = coordinate >= 0 ? coordinate / scale : (coordinate + 1) / scale - 1;
        const int fraction = (coordinate - corner * scale) * 256 / scale;
        return {corner, fraction * fraction * (768 - 2 * fraction) / 65536};
    }

    int ShapeNoiseCorner(int x, int y, uint32_t seed)
    {
        return static_cast<int>(RandomMapGenerator::CoordHash(x, y, seed) % 257) - 128;
    }

    int BlendShapeNoise(int topLeft, int topRight, int bottomLeft, int bottomRight, int sx, int sy)
    {
        const int top = topLeft * (256 - sx) + topRight * sx;
        const int bottom = bottomLeft * (256 - sx) + bottomRight * sx;
        return (top * (256 - sy) + bottom * sy) / 65536;
    }

    // A contour reads every cell in a rectangle. Hash each lattice corner
    // and quantize each axis once, then reuse the scalar noise arithmetic.
    // Each field belongs to one proposed shape, including rejected shapes.
    class ShapeNoiseField {
    public:
        ShapeNoiseField(int rx, int ry, int scale, uint32_t seed)
        {
            const int left = ShapeNoiseAxis(-rx, scale).corner;
            const int top = ShapeNoiseAxis(-ry, scale).corner;
            horizontal_.reserve(2 * rx + 1);
            vertical_.reserve(2 * ry + 1);
            for (int x = -rx; x <= rx; ++x) {
                auto axis = ShapeNoiseAxis(x, scale);
                horizontal_.push_back({axis.corner - left, axis.weight});
            }
            for (int y = -ry; y <= ry; ++y) {
                auto axis = ShapeNoiseAxis(y, scale);
                vertical_.push_back({axis.corner - top, axis.weight});
            }
            pitch_ = horizontal_.back().corner + 2;
            const int rows = vertical_.back().corner + 2;
            corners_.resize(static_cast<size_t>(pitch_) * rows);
            for (int y = 0; y < rows; ++y)
                for (int x = 0; x < pitch_; ++x)
                    corners_[x + y * pitch_] = static_cast<int16_t>(ShapeNoiseCorner(left + x, top + y, seed));
        }

        int At(int column, int row) const
        {
            const auto x = horizontal_[column], y = vertical_[row];
            const size_t first = x.corner + y.corner * pitch_;
            return BlendShapeNoise(corners_[first], corners_[first + 1],
                corners_[first + pitch_], corners_[first + pitch_ + 1], x.weight, y.weight);
        }

    private:
        std::vector<NoiseAxis> horizontal_, vertical_;
        std::vector<int16_t> corners_;
        int pitch_ = 0;
    };
}

int RandomMapGenerator::ShapeNoise(int x, int y, int scale, uint32_t seed)
{
    const auto sx = ShapeNoiseAxis(x, scale), sy = ShapeNoiseAxis(y, scale);
    const int qx = sx.corner, qy = sy.corner;
    return BlendShapeNoise(ShapeNoiseCorner(qx, qy, seed), ShapeNoiseCorner(qx + 1, qy, seed),
        ShapeNoiseCorner(qx, qy + 1, seed), ShapeNoiseCorner(qx + 1, qy + 1, seed), sx.weight, sy.weight);
}

int RandomMapGenerator::TerrainWaveNoise(int x,int y,int scale,uint32_t seed,MapGenControls::WaveRange wave)
{
    // Before a rim exists there is no arc length. Vary amplitude on a smooth
    // 20-cell field and keep the carrier phase continuous across the plane.
    const double gain = wave.Sample(.5+ShapeNoise(x,y,20,seed ^ 0xD81BFu)/256.);
    return static_cast<int>(gain * ShapeNoise(x,y,MapGenControls::TerrainWavePeriod(scale,wave.base),seed));
}

std::vector<float> RandomMapGenerator::MassifShapeScores(
    int rx, int ry, int layers, uint32_t seed, MassifProfile profile, int shapeFamily, double spineScale, bool accentBends) const
{
    const bool coast = profile == MassifProfile::IslandShore;
    const auto wave = coast ? config_.WaterWaveProfile() : config_.CliffWaveProfile();
    const double gain = wave.base;
    const bool dryRidge = profile == MassifProfile::DryRidge || profile == MassifProfile::DetailedRidge;
    const bool detailedPlateau = profile == MassifProfile::DetailedPlateau;
    const bool fittedCrest = profile == MassifProfile::Fitted;
    const bool wetBank = profile == MassifProfile::WetBank;
    const bool fitAspect = fittedCrest || coast || dryRidge || wetBank;
    struct Node { double x,y,radius;int parent; };
    const int mode = shapeFamily >= 0 ? shapeFamily : static_cast<int>((seed>>6)%8);
    const double span=(std::min)(rx,ry),reach=span-3.0;
    const double thick=(std::min)(reach,layers>1
        ? (std::max)(12.0,span*0.43+layers*1.5) : 6.0+(seed%4));
    const double angle=(seed>>12)%6283/1000.0,cs=std::cos(angle),sn=std::sin(angle);
    const double arm=(std::max)(2.0,reach-thick);
    const double axisX = fitAspect ? span/rx : 1.0, axisY = fitAspect ? span/ry : 1.0;
    std::optional<MapGenLandformOutline::OutlineField> macro;
    std::vector<Node> nodes;
    const auto add=[&](double x,double y,double radius,int parent) {
        // On a cramped coast, pull the spine in before growing its fixed
        // land area. The extra land can fill the inside of the bend.
        nodes.push_back({spineScale*(x*cs-y*sn),spineScale*(x*sn+y*cs),radius,parent});
        return static_cast<int>(nodes.size())-1;
    };
    // The source island flood ranks whole capes and bays from the same
    // field that defines broad highlands. Raised starting-island relief
    // keeps its compact fit against existing shores and ramp landings.
    if (coast || wetBank || (!fittedCrest && span >= 12)) {
        macro.emplace((rx-3.)*axisX,(ry-3.)*axisY,angle,mode,seed);
    } else if (dryRidge) {
        // A broad core carries the ramps and upper shelves. The two ends
        // turn and taper independently so the core cannot fill every recess.
        const double coreWidth = (std::min)(reach * .65, (std::max)(5.0, span * .30 + 1.5 * (layers - 1)));
        const double endWidth = (std::min)(coreWidth, (std::max)(3.8, coreWidth * .62));
        const double run = reach - endWidth;
        const double sign = seed & 1 ? 1.0 : -1.0;
        const double bend = sign * run * (.50 + ((seed >> 21) % 23) / 100.0);
        const double leftRun = run * (.79 + ((seed >> 3) % 23) / 100.0);
        const double rightRun = run * (.77 + ((seed >> 27) % 25) / 100.0);
        const double leftBend = bend * (mode < 3 ? .78 : -.82);
        const int core = add(run * .06, -bend * .15, coreWidth, -1);
        const bool roomForArms = accentBends && span >= 19;
        const int left = add(-leftRun * .44, leftBend * .22, coreWidth * .91, core);
        const int right = add(rightRun * .42, bend * .32, coreWidth * .87, core);
        if (roomForArms) {
            // The wider saddle carries the upper shelves. The thinner
            // arms leave that saddle in different directions, with room
            // for a bay in between and a sideways return at the end.
            const int shoulder = add(-leftRun * .83, -sign * run * .17, endWidth, left);
            add(-leftRun * .68, -sign * run * (.63 + (mode % 3) * .10), endWidth * .83, shoulder);
            const int arm = add(rightRun * .88, bend * .55, endWidth, right);
            add(rightRun * (.54 + (mode % 3) * .10), sign * run * .82, endWidth * .88, arm);
        } else {
            add(-leftRun, leftBend, endWidth, left);
            add(rightRun, bend, endWidth * (.87 + (mode % 4) * .07), right);
        }
        if (mode >= 3 || roomForArms) {
            // A side ridge leaves a broad recess where it departs from the
            // main shelf. Its attachment, bearing and extent vary by site.
            const bool fromLeft = !roomForArms && ((seed >> 10) & 1);
            const int attached = fromLeft ? left : right;
            const double side = fromLeft ? -1.0 : 1.0;
            const double tip = side * run * (.18 + ((seed >> 14) % 47) / 100.0);
            const int elbow = add(side * run * (roomForArms ? .38 : .27), -sign * run * .48, coreWidth * .73, attached);
            add(tip, -sign * run * (.76 + ((seed >> 17) % 21) / 100.0), endWidth, elbow);
        }
    } else if(mode==0) {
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
        const double bend=gain*arm*(0.2+(seed>>20)%25/100.0);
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
    const double scale = (std::min)(1.0,(std::min)((rx-3.0)*axisX/extentX,(ry-3.0)*axisY/extentY));
    for (auto& node : nodes) { node.x *= scale; node.y *= scale; node.radius *= scale; }
    struct Segment { double x, y, dx, dy, lengthSquared, startRadius, endRadius; };
    std::vector<Segment> segments;
    segments.reserve(nodes.size());
    for (const auto& node : nodes) {
        const auto& from = node.parent < 0 ? node : nodes[node.parent];
        const double dx = node.x-from.x, dy = node.y-from.y;
        segments.push_back({from.x,from.y,dx,dy,dx*dx+dy*dy,from.radius,node.radius});
    }
    const int w = 2 * rx + 3, rows = 2 * ry + 3;
    std::vector<float> scores(static_cast<size_t>(w) * rows, 1e6f);
    const int broadPeriod = dryRidge ? std::clamp(static_cast<int>(span / 3), 8, 15)
        : coast ? std::clamp(static_cast<int>(span / 2), 16, 38)
        : fitAspect ? (std::max)(14, static_cast<int>(span / 2)) : 9;
    const double calm=(std::max)(0.,-wave.detail);
    const double blendWidth=calm*std::clamp((span-7.)/20.,0.,1.)*(coast ? .58 : .36);
    const double blendWeight=blendWidth>0. ? .25/blendWidth : 0.;
    const double coastGrain=4.-2.*calm;
    const int amp = dryRidge ? 2
        : coast ? std::clamp(static_cast<int>(span / 4), 3, 16)
        : fitAspect ? (std::max)(3, static_cast<int>(span / 5)) : 3;
    const int coastWave = std::clamp(static_cast<int>(span / 4), 11, 17);
    const bool detailed = profile == MassifProfile::DetailedRidge || detailedPlateau || fittedCrest;
    const double reliefDetail = detailed ? gain * std::clamp((span - 12) / 14.0, 0.0, 1.0) : 0.0;
    const int firstDetail = fittedCrest ? 21 + static_cast<int>((seed >> 18) % 10)
        : std::clamp(static_cast<int>(span * .72), 12, 22);
    const int crestSpan = 9 + (seed >> 19) % 5;
    const double crestAmplitude = accentBends ? 6.4 * reliefDetail : 0.0;
    const uint32_t broadSeeds[] = {seed, seed ^ 0x51C7u};
    const uint32_t fineSeeds[] = {seed ^ 0x35A1u, seed ^ 0x9E37u};
    using NoisePair = std::array<ShapeNoiseField, 2>;
    // Increase the distance between samples as the variation is reduced.
    // Beyond the fitting window the next interval has no visible detail.
    const auto wavelength = [&](int stride) { return MapGenControls::TerrainWavePeriod(stride,gain); };
    const auto noisePair = [&](int stride, uint32_t x, uint32_t y) {
        stride = wavelength(stride);
        return NoisePair{ShapeNoiseField(rx, ry, stride, x), ShapeNoiseField(rx, ry, stride, y)};
    };
    const auto broadNoise = noisePair(broadPeriod, broadSeeds[0], broadSeeds[1]);
    const auto fineNoise = noisePair(4, fineSeeds[0], fineSeeds[1]);
    std::optional<NoisePair> coastNoise, shortCoastNoise;
    if (coast) {
        coastNoise = noisePair(coastWave, broadSeeds[0] ^ 0xDE67u, broadSeeds[1] ^ 0xDE67u);
        shortCoastNoise = noisePair(8, fineSeeds[0] ^ 0x2C53u, fineSeeds[1] ^ 0x2C53u);
    }
    const ShapeNoiseField waveField(rx,ry,20,seed ^ 0xD81BFu);
    std::optional<ShapeNoiseField> crestNoise;
    if (crestAmplitude > 0.0) crestNoise.emplace(rx, ry, wavelength(crestSpan), seed ^ 0x37A18Bu);
    // Even a one-tier cliff can form a substantial shoulder. Make this a
    // radial change to its footprint before the area and starts are fitted.
    const double ledgeRoom=coast ? 0. : (std::max)(0.,wave.detail)*std::clamp((span-12.)*.26,0.,6.);
    std::optional<ShapeNoiseField> ledgeNoise;
    if (ledgeRoom > 0.) ledgeNoise.emplace(rx,ry,std::clamp(static_cast<int>(span*.38),11,19),seed ^ 0x73295u);
    std::vector<std::pair<int, NoisePair>> details;
    if (reliefDetail > 0 && !coast)
        for (int period = firstDetail; period >= 5; period /= 2)
            details.emplace_back(period, noisePair(period, CoordHash(period, layers, broadSeeds[0]),
                CoordHash(period, layers, broadSeeds[1])));
    for (int dy = -ry; dy <= ry; ++dy)
    for (int dx = -rx; dx <= rx; ++dx)
    {
        const int column = dx + rx, row = dy + ry;
        const double activity = .5 + waveField.At(column,row)/256.;
        const double localGain = wave.Sample(activity);
        const double shoulder = wave.ShoulderDisplacement(activity);
        const auto warp = [&](int axis) -> double {
            const int broad = amp * broadNoise[axis].At(column, row);
            const int grain = fineNoise[axis].At(column, row);
            if (coast) {
                // Bend several adjacent frames together. Scaling the grain
                // alone would be swallowed by the native shore tiles.
                const int middle = (*coastNoise)[axis].At(column, row);
                const int shortBends = (*shortCoastNoise)[axis].At(column, row);
                return localGain * (3 * broad + shoulder*(16*middle + 8*shortBends) + coastGrain*grain) / 384.0;
            }
            if (reliefDetail == 0 && !detailedPlateau) return localGain * ((broad + 2 * grain) / 128);
            double offset = localGain * (broad + 2 * grain) / 128.0;
            // Layer the detail warp at successively shorter periods. The
            // coarse density field is seeded independently of this warp.
            for (const auto& [period, noise] : details)
                offset += period * (fittedCrest ? .62 : dryRidge ? .24 : .20)
                    * reliefDetail * shoulder * noise[axis].At(column, row) / 128.0;
            return offset;
        };
        const double u = axisX*(dx+warp(0));
        const double v = axisY*(dy+warp(1));
        // Offset the cutoff at roughly ten-cell intervals. The finer warp
        // remains available to both density and compact fit profiles.
        const double crestOffset = crestNoise ? crestAmplitude * shoulder * crestNoise->At(column, row) / 128.0 : 0.0;
        const double ledgeOffset = ledgeNoise ? ledgeRoom*(shoulder-1.)*ledgeNoise->At(column,row)/256.0 : 0.0;
        // A cramped source island samples farther out in the same seeded
        // field. Its size penalty becomes stronger relative to its capes,
        // and the connected grower can fill the budget away from the rim.
        const double outlineScale = coast ? spineScale : 1.;
        double score = macro ? macro->Score(u/outlineScale,v/outlineScale,crestOffset+ledgeOffset) : 1e6;
        for (const auto& segment : segments) {
            const double x = u-segment.x, y = v-segment.y;
            const double t = segment.lengthSquared
                ? std::clamp((x*segment.dx+y*segment.dy)/segment.lengthSquared,0.0,1.0) : 0.0;
            const double px = x-segment.dx*t, py = y-segment.dy*t;
            const double nominal = segment.startRadius*(1-t)+segment.endRadius*t;
            const double radius = crestNoise || ledgeNoise ? (std::max)(2.5, nominal + crestOffset + ledgeOffset) : nominal;
            const double distance = px*px+py*py;
            // Preserve the ordinary cliff height mask's exact cutoff.
            if (!fitAspect && !detailedPlateau && blendWidth==0.) {
                if (distance <= radius*radius) { score = 0; break; }
                continue;
            }
            const double part=static_cast<float>(distance/(radius*radius));
            // A calm outline rounds where two curved shoulders of the same
            // footprint meet. The land budget is still chosen from this
            // field. An angular seam can fade without straightening the rim.
            const double overlap=blendWidth>0. ? (std::max)(0.,blendWidth-std::abs(score-part)) : 0.;
            score=(std::min)(score,part)-overlap*overlap*blendWeight;
        }
        if (!fitAspect && !detailedPlateau && (macro || blendWidth>0.)) score=score<=1. ? 0. : 1e6;
        float rank=static_cast<float>(score);
        if (reliefDetail > 0 && !fittedCrest) {
            // Cut a broad embayment and carry its area onto an asymmetrical
            // shoulder. Their size follows the local span, while the warp
            // above keeps the edges of both from tracing a single arc.
            const double along = (u * cs + v * sn) / span;
            const double across = (v * cs - u * sn) / span * (seed & 2 ? 1 : -1);
            const double center = static_cast<int>((seed >> 23) % 23) / 40.0 - .27;
            const auto shoulder = [&](double x, double y) {
                return (std::max)(0.0, 1.0 - x * x - y * y);
            };
            const double recess = shoulder((along - center) / .46, (across - .66) / .58);
            const double ridge = shoulder((along - center * .55 - .34) / .53, (across + .64) / .36);
            rank += static_cast<float>(reliefDetail * ((dryRidge ? .72 : .88) * recess - .36 * ridge));
        }
        scores[dx + rx + 1 + (dy + ry + 1) * w] = rank;
    }
    return scores;
}

static void BuildPlateauOutline(std::vector<int>& footprint, const std::vector<float>& scores,
                                int width, int rows, uint32_t seed, MapGenControls::WaveRange wave)
{
    if (wave.base == 0.) return;
    const int area = static_cast<int>(std::count_if(footprint.begin(), footprint.end(), [](int d) { return d > 0; }));
    const double span = std::sqrt(static_cast<double>(area));
    if (span < 17) return;
    std::set<MapGenContours::Point> cells;
    for (int y = 1; y < rows - 1; ++y)
        for (int x = 1; x < width - 1; ++x)
            if (footprint[x + y * width]) cells.emplace(x, y);
    const auto rim = MapGenContours::OutsideRim(cells);
    if (rim.size() < 40) return;
    // A noise seed determines the bend's shape. Give it room first on
    // the stretches that already form a long line, arc or square elbow.
    // Keep the original distribution of sites and the component area budget.
    const std::vector<MapGenMacroContour::Point> outline(rim.begin(),rim.end());
    const MapGenMacroContour::FitLimits fitLimits(wave.detail);
    std::map<MapGenContours::Point,double> macroRisk;
    MapGenMacroContour::SurveyWindows(outline,true,[&](double x,double y,int spanCells,double risk) {
        if(risk<.60 || !MapGenMacroContour::PlausibleFit(risk,spanCells)) return;
        auto& value=macroRisk[{static_cast<int>(std::lround(x)),static_cast<int>(std::lround(y))}];
        value=(std::max)(value,risk);
    },fitLimits);
    auto shaped = footprint;
    std::vector<uint8_t> openRecess(footprint.size(),0);
    std::vector<MapGenContours::Point> edited;
    const int budget = area * 14 / 100;
    int change = 0;
    const MapGenLandformOutline::LocalVariation variation(seed, static_cast<double>(rim.size()),wave);
    // Schedule real silhouette defects first. Scout optional headlands every
    // four cells so a short accent between two 20-cell knots can actually be
    // sampled. Their density follows the local material field; a quiet reach
    // can remain untouched while several headlands occupy a long active reach.
    struct Site { size_t at; double risk; uint32_t rank; };
    std::vector<Site> sites;
    for(size_t offset=0;offset<rim.size();++offset) {
        const size_t at=(size_t(seed)+offset)%rim.size();
        const uint32_t rank=MapGenHills::Hash(static_cast<int>(at),area,seed);
        const auto defect=macroRisk.find(rim[at]);
        if(defect!=macroRisk.end()) sites.push_back({at,defect->second,rank});
        else if(offset%4==0) {
            const auto sample=variation.At(static_cast<double>(at));
            const double optionalRate=sample.gain*(.025+.47*sample.Activity()*sample.Activity())*(1.+.40*wave.detail);
            if(MapGenLandformOutline::WaveSite(rank,optionalRate))
                sites.push_back({at,0.,rank});
        }
    }
    std::stable_sort(sites.begin(),sites.end(),[](const Site& a,const Site& b) {return a.risk>b.risk;});
    for (const auto& site:sites) {
        const size_t at=site.at;
        const uint32_t rank=site.rank;
        const auto local = variation.At(static_cast<double>(at));
        const double gain=local.gain;
        const double activity=local.Activity();
        const auto lead = rim[(at + rim.size() - 5) % rim.size()];
        const auto tail = rim[(at + 5) % rim.size()];
        const auto [ox, oy] = rim[at];
        const double dx = tail.first - lead.first, dy = tail.second - lead.second;
        const double chord = std::hypot(dx, dy);
        if (chord < 5 || std::any_of(edited.begin(), edited.end(), [&](const auto& p) {
            return std::hypot(p.first - ox, p.second - oy) < 16.-8.*activity;
        })) continue;
        const double tx = dx / chord, ty = dy / chord;
        const bool optional = site.risk==0.;
        const double widthScale = std::clamp(span*.028+2.5+.17*((rank>>19)%7),3.0,5.6)
            * (optional ? 1.-.12*wave.detail : 1.);
        const double depth = gain * (optional ? (.54+.46*activity)*(1.+.12*wave.detail) : 1.)
            * std::clamp(span*.14+5.0+.48*((rank>>25)%9),8.0,16.0);
        if (depth < 2.) continue;
        for (int trial = 0; trial < 4; ++trial) {
            const bool grow = change < -budget / 2 || (change < 0 && ((rank + trial) & 1));
            const double side = grow ? -1.0 : 1.0;
            const MapGenLandformOutline::Bend arm(depth - trial * .6, widthScale,
                MapGenHills::Hash(trial, static_cast<int>(at), rank),gain);
            const int reach = static_cast<int>(std::ceil(arm.Extent()+.60));
            std::vector<int> patch, mouth;
            bool fits = true;
            for (int y = oy-reach; y <= oy+reach && fits; ++y)
            for (int x = ox-reach; x <= ox+reach; ++x) {
                const double px = x + .5 - ox, py = y + .5 - oy;
                const double u = px * tx + py * ty, v = side * (-px * ty + py * tx);
                if (v < -2.5 || v > depth+1) continue;
                const double distance = arm.Distance(u, v);
                if (distance > .60 || (distance > -.60
                    && distance + MapGenLandformOutline::BankDetail(at + u, v, .19, rank, variation) > 0))
                    continue;
                if (x < 2 || y < 2 || x >= width - 2 || y >= rows - 2) {
                    if (grow) { fits = false; break; }
                    continue;
                }
                const int index = x + y * width;
                const bool raised = shaped[index] != 0;
                if ((grow && openRecess[index]) || (!grow && raised && !footprint[index])) {
                    fits = false;
                    break;
                }
                if (grow != raised) patch.push_back(index);
                else if (!grow) mouth.push_back(index);
            }
            const int size = static_cast<int>(patch.size());
            const int after = change + (grow ? size : -size);
            if (!fits || size < 13 || size > budget || after < -budget || after > 0) continue;
            for (int index : patch) shaped[index] = grow ? width + rows : 0;
            for (int index : mouth) openRecess[index] = 1;
            if (!grow) for (int index : patch) openRecess[index] = 1;
            change = after;
            edited.emplace_back(ox, oy);
            break;
        }
    }
    if (edited.empty()) return;
    // A cut can reach another side of a narrow shelf. Keep the outline
    // only if its whole footprint is still one connected platform.
    const auto first = std::find_if(shaped.begin(), shaped.end(), [](int d) { return d > 0; });
    std::vector<int> pending{static_cast<int>(first - shaped.begin())};
    std::vector<uint8_t> seen(shaped.size(), 0);
    seen[pending.front()] = 1;
    for (size_t i = 0; i < pending.size(); ++i) {
        for (int next : {pending[i] - width, pending[i] + 1, pending[i] + width, pending[i] - 1}) {
            if (!seen[next] && shaped[next]) {
                seen[next] = 1;
                pending.push_back(next);
            }
        }
    }
    if (static_cast<int>(pending.size()) != area + change) return;
    if (change < 0) {
        // Return the cells from the recesses to other shoulders. The
        // original noise scores rank the connected growth fringe, and
        // the pre-edit footprint identifies the cuts to keep open.
        using FringeCell = std::pair<float,int>;
        std::priority_queue<FringeCell,std::vector<FringeCell>,std::greater<FringeCell>> fringe;
        const auto offerNeighbors = [&](int at) {
            for (const int next : {at-width,at+1,at+width,at-1}) {
                const int x = next % width, y = next / width;
                if (x < 1 || x >= width-1 || y < 1 || y >= rows-1
                    || seen[next] || footprint[next] || openRecess[next]) continue;
                seen[next] = 1;
                fringe.emplace(scores[next],next);
            }
        };
        for (const int at : pending) offerNeighbors(at);
        while (change < 0 && !fringe.empty()) {
            const int at = fringe.top().second;
            fringe.pop();
            shaped[at] = width + rows;
            pending.push_back(at);
            ++change;
            offerNeighbors(at);
        }
        if (change != 0) return;
    }
    cells.clear();
    for (int at : pending) cells.emplace(at % width, at / width);
    const auto curvedRim = MapGenContours::OutsideRim(cells);
    const auto beforeHeadings = MapGenPathStyle::CliffHeadingReaches(rim,true,true).size();
    const auto afterHeadings = MapGenPathStyle::CliffHeadingReaches(curvedRim,true,true).size();
    const auto sideReach = [](const std::vector<MapGenContours::Point>& outline) {
        if (outline.size() < 16) return 0.0;
        std::vector<std::pair<double, double>> smooth;
        smooth.reserve(outline.size() + 15);
        for (size_t i = 0; i < outline.size() + 15; ++i) {
            double x = 0, y = 0;
            for (size_t k = 0; k < 5; ++k) {
                const auto p = outline[(outline.size() + i + k - 2) % outline.size()];
                x += p.first;
                y += p.second;
            }
            smooth.emplace_back(x / 5, y / 5);
        }
        return MapGenPathStyle::Analyze(smooth, MapGenPathStyle::DirectionWindow).lateral;
    };
    if (afterHeadings < beforeHeadings || (afterHeadings == beforeHeadings && sideReach(curvedRim) > sideReach(rim) + .10))
        footprint.swap(shaped);
}

static void MeasurePlateauDepth(std::vector<int>& distance, int w, int rows)
{
    for (int y = 1; y < rows - 1; ++y)
        for (int x = 1; x < w - 1; ++x) {
            int& d = distance[x + y * w];
            if (d) d = (std::min)({d, 3 + (std::min)(distance[x - 1 + y * w], distance[x + (y - 1) * w]),
                4 + (std::min)(distance[x - 1 + (y - 1) * w], distance[x + 1 + (y - 1) * w])});
        }
    for (int y = rows - 2; y > 0; --y)
        for (int x = w - 2; x > 0; --x) {
            int& d = distance[x + y * w];
            if (d) d = (std::min)({d, 3 + (std::min)(distance[x + 1 + y * w], distance[x + (y + 1) * w]),
                4 + (std::min)(distance[x + 1 + (y + 1) * w], distance[x - 1 + (y + 1) * w])});
        }
}

static std::array<int, 13> PlateauCoreOffsets(int pitch)
{
    return {0, -1, 1, -2, 2, -pitch, pitch, -pitch-1, -pitch+1,
        pitch-1, pitch+1, -2*pitch, 2*pitch};
}

static int CutNarrowTerraces(std::vector<int>& levels, int width, int rows, int base)
{
    const auto apron = PlateauCoreOffsets(width);
    const std::array steps{-1, 1, -width, width};
    const auto hasRoom = [&](int at, int level) {
        const int x = at % width, y = at / width;
        return x >= 2 && x + 2 < width && y >= 2 && y + 2 < rows
            && std::all_of(apron.begin(), apron.end(), [&](int offset) { return levels[at + offset] == level; });
    };
    int cutCells = 0;
    const int top = *std::max_element(levels.begin(), levels.end());
    for (int floor = top - 4; floor > base; floor -= 4) {
        struct Shelf { std::vector<int> cells; bool wide = false; };
        std::vector<Shelf> shelves;
        std::vector<int> owner(levels.size(), -1);
        for (int i = 0; i < static_cast<int>(levels.size()); ++i) {
            if (levels[i] != floor || owner[i] >= 0) continue;
            const int id = static_cast<int>(shelves.size());
            auto& shelf = shelves.emplace_back();
            shelf.cells.push_back(i);
            owner[i] = id;
            for (size_t j = 0; j < shelf.cells.size(); ++j) {
                const int at = shelf.cells[j];
                shelf.wide |= hasRoom(at, floor);
                for (const int step : steps) {
                    const int peer = at + step;
                    if (levels[peer] != floor || owner[peer] >= 0) continue;
                    owner[peer] = id;
                    shelf.cells.push_back(peer);
                }
            }
        }
        for (const auto& shelf : shelves) {
            if (shelf.wide) continue;
            // Open a short gap through the upper shelf to a usable part of
            // the lower floor. The cuts stay inside the existing base and
            // never lower cells underneath a third tier.
            std::vector<int> best, cut;
            const auto offer = [&](int start, int step, int length) {
                cut.clear();
                for (int n = 0; n < length; ++n) {
                    const int at = start + n * step, x = at % width, y = at / width;
                    if (x < 2 || x + 2 >= width || y < 2 || y + 2 >= rows) return;
                    for (const int offset : apron) {
                        const int index = at + offset, level = levels[index];
                        if (level < floor || level > floor + 4) return;
                        if (level == floor + 4) cut.push_back(index);
                    }
                }
                std::sort(cut.begin(), cut.end());
                cut.erase(std::unique(cut.begin(), cut.end()), cut.end());
                if (!cut.empty() && (best.empty() || cut.size() < best.size())) best = cut;
            };
            constexpr int reach = 10;
            for (const int at : shelf.cells) {
                for (const int step : steps) {
                    int peer = at + step, length = 0;
                    while (length < reach && levels[peer] == floor + 4) {
                        peer += step;
                        ++length;
                    }
                    if (length && owner[peer] >= 0 && shelves[owner[peer]].wide)
                        offer(at + step, step, length);
                }
            }
            if (best.empty()) {
                // An exposed tip may have no nearby lower floor. Trim the
                // upper edge just far enough to leave one full flat core.
                // The normal exit audit still decides whether it is usable.
                for (const int at : shelf.cells) {
                    offer(at, 0, 1);
                    for (const int step : steps)
                        if (levels[at + step] == floor + 4) offer(at + step, 0, 1);
                }
            }
            for (const int at : best) levels[at] = floor;
            cutCells += static_cast<int>(best.size());
        }
    }
    return cutCells;
}

std::vector<int> RandomMapGenerator::PlateauFootprint(int rx, int ry, int layers, uint32_t seed,
    MassifProfile profile, bool accentBends, int* referenceArea) const
{
    const auto scores = MassifShapeScores(rx,ry,layers,seed,profile,-1,1.0,accentBends);
    const int w = 2 * rx + 3, rows = 2 * ry + 3;
    float cutoff = 1.0f;
    if (profile == MassifProfile::DryRidge || profile == MassifProfile::DetailedRidge
        || profile == MassifProfile::DetailedPlateau) {
        // Keep the footprint budget for these radii. Space taken by the
        // recesses goes into the ridge shoulders at the same site's scale.
        int floor = referenceArea ? *referenceArea : -1;
        if (floor < 0) {
            const auto reference = MassifShapeScores(rx,ry,layers,seed,MassifProfile::Plateau);
            floor = static_cast<int>(std::count(reference.begin(),reference.end(),0.0f));
            if (referenceArea) *referenceArea = floor;
        }
        if (floor > 0) {
            auto ordered = scores;
            std::nth_element(ordered.begin(),ordered.begin() + floor - 1,ordered.end());
            cutoff = ordered[floor - 1];
        }
    }
    std::vector<int> distance(scores.size());
    std::transform(scores.begin(),scores.end(),distance.begin(),[&](float score) {
        return score <= cutoff ? w+rows : 0;
    });
    if (accentBends && profile != MassifProfile::Plateau)
        BuildPlateauOutline(distance, scores, w, rows, seed,config_.CliffWaveProfile());
    return distance;
}

std::vector<int> RandomMapGenerator::PlateauContour(int rx, int ry, int layers, uint32_t seed,
    MassifProfile profile, bool accentBends, int* referenceArea) const
{
    auto distance = PlateauFootprint(rx,ry,layers,seed,profile,accentBends,referenceArea);
    MeasurePlateauDepth(distance,2*rx+3,2*ry+3);
    return distance;
}

static void ShapePlateauShoulders(std::vector<int>& levels, int width, int rows, int foot, uint32_t seed,
    const std::vector<uint8_t>& fixed,double gain)
{
    if (gain == 0.) return;
    using namespace MapGenContours;
    std::set<Point> cells;
    for (int y = 1; y < rows - 1; ++y)
        for (int x = 1; x < width - 1; ++x)
            if (levels[x + y * width] >= foot) cells.emplace(x, y);
    const int area = static_cast<int>(cells.size());
    if (area < 500) return;
    const double span = std::sqrt(static_cast<double>(area));
    const int areaAllowance = area * 13 / 100;
    struct Scale { int halfArc, depth, count; };
    const Scale scales[] = {
        {std::clamp(static_cast<int>(std::lround(span * .29)), 9, 14),
         std::clamp(static_cast<int>(std::lround(span * .33)), 8, 15), std::clamp(area / 470 + 1, 2, 4)},
        {std::clamp(static_cast<int>(span * .19), 6, 9),
         std::clamp(static_cast<int>(span * .21), 5, 9), std::clamp(area / 800 + 1, 1, 3)}
    };
    struct Site {
        size_t at;
        double rank;
        uint32_t salt;
    };
    std::vector<Point> edited;
    const auto eligible = [&](Point at, bool raise) {
        const auto [x, y] = at;
        if (x < 2 || y < 2 || x >= width - 2 || y >= rows - 2) return false;
        const int i = x + y * width;
        return raise ? levels[i] < 0 : !fixed[i] && levels[i] == foot;
    };
    for (const auto& scale : scales) {
        for (int piece = 0; piece < scale.count; ++piece) {
            std::set<Point> vertices;
            const auto rim = OutsideRim(cells, &vertices);
            const size_t n = rim.size();
            const size_t half = scale.halfArc;
            if (n < half * 4) break;
            std::vector<Site> sites;
            for (size_t i = 0; i < n; i += 2) {
                const auto center = rim[i];
                if (std::any_of(edited.begin(), edited.end(), [&](Point other) {
                    return std::hypot(other.first - center.first, other.second - center.second) < half + 4;
                })) continue;
                const size_t first = (i + n - half) % n, last = (i + half) % n;
                const auto a = rim[first], b = rim[last];
                const double dx = b.first - a.first, dy = b.second - a.second;
                const double chord = std::hypot(dx, dy);
                if (chord < half * 1.3) continue;
                double departure = 0;
                for (size_t k = 1; k < 2 * half; ++k) {
                    const auto p = rim[(first + k) % n];
                    const double side = std::abs((p.first - a.first) * dy - (p.second - a.second) * dx) / chord;
                    departure = (std::max)(departure, side);
                }
                if (departure > half * .36) continue;
                const uint32_t salt = MapGenHills::Hash(center.first, center.second, seed ^ scale.depth);
                sites.push_back({i, departure + (2 * half - chord) * .125 + (salt % 17) * .025, salt});
            }
            std::sort(sites.begin(), sites.end(), [](const Site& a, const Site& b) {
                return std::tie(a.rank, a.salt, a.at) < std::tie(b.rank, b.salt, b.at);
            });
            bool applied = false;
            for (size_t candidate = 0; candidate < sites.size() && candidate < 18 && !applied; ++candidate) {
                const auto& site = sites[candidate];
                if (!MapGenLandformOutline::WaveSite(site.salt,gain)) continue;
                const auto center = rim[site.at];
                std::vector<Point> arc;
                for (size_t k = 0; k <= 2 * half; ++k)
                    arc.push_back(rim[(site.at + n - half + k) % n]);
                const std::set<Point> reusable(arc.begin(), arc.end());
                const auto before = MapGenPathStyle::Analyze(arc);
                const double longSpan = (std::min)(16.0, static_cast<double>(2 * half));
                const auto beforeLong = MapGenPathStyle::Analyze(arc, longSpan);
                const int dx = arc.back().first - arc.front().first, dy = arc.back().second - arc.front().second;
                const bool horizontal = std::abs(dx) >= std::abs(dy);
                const int normal = horizontal ? (dx > 0 ? 1 : -1) : (dy > 0 ? -1 : 1);
                const int axis = horizontal ? center.second : center.first;
                const int extent = horizontal ? rows : width;
                for (int trial = 0; trial < 8; ++trial) {
                    const auto rank = (MapGenHills::Hash(trial, scale.depth, site.salt) & ~1u)
                        | ((site.salt + trial) & 1u);
                    // Pick the scale after measuring space on the side
                    // used by this path. A wide shoulder next to the fit
                    // margin can still take a deep bend on its other side.
                    const int direction = rank & 1u ? normal : -normal;
                    const int available = direction > 0 ? extent - 2 - axis : axis - 2;
                    const int depth = (std::min)(available, scale.depth - trial / 2);
                    if (depth < 4) continue;
                    const auto path = Reroute(arc, rank, trial < 4, depth,nullptr,0.,gain);
                    if (path.empty() || std::any_of(path.begin(), path.end(), [&](Point p) {
                        return vertices.count(p) && !reusable.count(p);
                    })) continue;
                    const auto after = MapGenPathStyle::Analyze(path);
                    const auto afterLong = MapGenPathStyle::Analyze(path, longSpan);
                    if (after.lateral < before.lateral + .72 || afterLong.lateral < beforeLong.lateral + .85) continue;
                    auto next = ReplaceContourArc(cells, arc, path, eligible, true);
                    if (next.empty() || std::abs(static_cast<int>(next.size()) - area) > areaAllowance) continue;
                    // Check the segment survived rasterizing. A thin diagonal
                    // cut can disappear even though the requested path turned.
                    const auto result = OutsideRim(next);
                    const std::set<Point> resultVertices(result.begin(), result.end());
                    const auto preserved = std::count_if(path.begin(), path.end(), [&](Point p) {
                        return resultVertices.count(p) != 0;
                    });
                    if (static_cast<size_t>(preserved) != path.size()) continue;
                    for (const auto& p : cells)
                        if (!next.count(p)) levels[p.first + p.second * width] = -1;
                    for (const auto& p : next)
                        if (!cells.count(p)) levels[p.first + p.second * width] = foot;
                    cells.swap(next);
                    edited.push_back(center);
                    applied = true;
                    break;
                }
            }
            if (!applied) break;
        }
    }
}

std::vector<int> RandomMapGenerator::PlateauElevations(const std::vector<int>& distance,
    int rx, int ry, int layers, int base, uint32_t seed, bool basin, std::vector<CellStruct>* frontOpenings,
    MassifProfile footProfile, bool accentBends, bool sculptShoulders, bool dominantBase) const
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
                + 3 * TerrainWaveNoise(dx, dy, 9, seed ^ 0x9E37u,config_.CliffWaveProfile()) / 128;
            levels[i] = (std::max)(0, base + 4
                - 4 * (std::min)(layers, (std::max)(0, (depth - 12) / spacing)));
        }
        return levels;
    }
    const bool refitFoot=footProfile!=MassifProfile::Plateau && (!accentBends || sculptShoulders);
    if(layers<=1 && !refitFoot) return levels;
    // The footprint can approach a parallel parent face. Ramp aprons
    // still need their own wider patch of low ground.
    constexpr int shelfWidth = 4;
    std::vector<uint8_t> lowerRampAprons, parentRampAprons;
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
            if (support[x + y * w] >= 12)
                centers.push_back({x, y, support[x + y * w], CoordHash(x, y, salt)});
        std::sort(centers.begin(), centers.end(), [&](const Summit& a, const Summit& b) {
            // A random direction biases the main summit toward one shoulder.
            // Its footprint is clipped by native support, so a large summit
            // can approach an outer wall without forcing its centre inward.
            const double da=(a.x-w*0.5)*directionX+(a.y-rows*0.5)*directionY;
            const double db=(b.x-w*0.5)*directionX+(b.y-rows*0.5)*directionY;
            const double ar=a.rank%101/100.0-(eccentric?.15:.03)*da;
            const double br=b.rank%101/100.0-(eccentric?.15:.03)*db;
            return ar!=br?ar<br:a.rank<b.rank;
        });
        std::vector<int> wallRoom(support.size());
        for (int y = 1; y < rows-1; ++y) for (int x = 1; x < w-1; ++x) {
            const int i = x+y*w;
            if (support[i]) wallRoom[i] = 1+(std::min)({wallRoom[i-1],wallRoom[i-w-1],wallRoom[i-w],wallRoom[i-w+1]});
        }
        for (int y = rows-2; y > 0; --y) for (int x = w-2; x > 0; --x) {
            const int i = x+y*w;
            if (wallRoom[i]) wallRoom[i] = (std::min)(wallRoom[i],
                1+(std::min)({wallRoom[i+1],wallRoom[i+w-1],wallRoom[i+w],wallRoom[i+w+1]}));
        }
        const bool preferCloseFace = !dominantBase && (salt >> 3) % 3 == 0;
        const int shift = 3 + static_cast<int>((salt >> 17) % ((std::min)(rx,ry)/3 + 1));
        const int translateX = static_cast<int>(std::round(directionX * shift));
        const int translateY = static_cast<int>(std::round(directionY * shift));
        const auto parent = [&](int x,int y) {
            return x >= 0 && y >= 0 && x < w && y < rows && support[x+y*w];
        };
        const auto parallelFace = [&](int x,int y) {
            for (int dir = 0; dir < 8; dir += 2) {
                const int nx = kDirX[dir], ny = kDirY[dir];
                if (parent(x+3*nx,y+3*ny)) continue;
                bool fits = true;
                for (int lane = -2; lane <= 2 && fits; ++lane) {
                    const int tx = x-lane*ny, ty = y+lane*nx;
                    fits = parent(tx+2*nx,ty+2*ny) && !parent(tx+4*nx,ty+4*ny);
                }
                if (fits) return true;
            }
            return false;
        };
        std::vector<uint8_t> clearShelf(support.size());
        for (int y = 1; y < rows-1; ++y) for (int x = 1; x < w-1; ++x) {
            const int i = x+y*w;
            // Any side can carry the upper wall. Two low cells suffice
            // along compatible parallel faces. A turning face needs room
            // for the native footprint, and a ramp keeps its wider apron.
            if (!parentRampAprons.empty() && parentRampAprons[i]) continue;
            // On a major base leave a continuous dry floor around the
            // broad upper ridge. A short two-cell seam can accept wall
            // art, but leaves isolated strips when the ridge has branches.
            clearShelf[i] = dominantBase ? wallRoom[i] > 6
                : wallRoom[i] > 3 || (wallRoom[i] == 3 && parallelFace(x,y));
        }
        struct CloseFace { int start, normal, along, length; };
        std::vector<CloseFace> closeFaces;
        if (preferCloseFace) for (int dir = 0; dir < 8; dir += 2) {
            const int nx = kDirX[dir], ny = kDirY[dir];
            const int along = nx ? w : 1, normal = nx+ny*w;
            const auto fits = [&](int i) {
                return i >= 0 && i < static_cast<int>(support.size()) && clearShelf[i] && wallRoom[i] == 3
                    && parent(i%w+2*nx,i/w+2*ny) && !parent(i%w+3*nx,i/w+3*ny);
            };
            for (int y = 1; y < rows-1; ++y) for (int x = 1; x < w-1; ++x) {
                const int i = x+y*w;
                if (!fits(i) || fits(i-along)) continue;
                int length = 1;
                while (fits(i+length*along)) ++length;
                if (length >= 5) closeFaces.push_back({i,normal,along,length});
            }
        }
        std::sort(closeFaces.begin(),closeFaces.end(),[&](const CloseFace& a,const CloseFace& b) {
            const unsigned rankA = CoordHash(a.start,a.normal,salt)%31 + 4*a.length;
            const unsigned rankB = CoordHash(b.start,b.normal,salt)%31 + 4*b.length;
            return rankA != rankB ? rankA > rankB : std::tie(a.start,a.normal) < std::tie(b.start,b.normal);
        });
        std::vector<int> next(distance.size(), 0);
        const int parentArea = static_cast<int>(std::count_if(support.begin(), support.end(),
            [](int depth) { return depth > 0; }));
        const int share = 25 + static_cast<int>((salt >> 16) % 56);
        const int shelfArea = static_cast<int>(std::count(clearShelf.begin(), clearShelf.end(), 1));
        const int terraceArea = PlateauArea::Sample(1, shelfArea, CoordHash(layer, base, salt ^ 0x21C7u));
        // A draw that occupies most of the allowed shelf is shaped against
        // the parent itself. Independent summits are fitted in the free
        // space left by previously accepted walls and ramps.
        const bool broadTerrace = dominantBase || (terraceArea > 0 && 3 * terraceArea >= 2 * shelfArea);
        int independent = 0;
        // Fit independently drawn summits even when the parent can carry
        // only one. Larger shelves can take several different footprints.
        // Some seeds still use the small peaks and pits below.
        if (terraceArea > 0 && !broadTerrace) {
            struct Opening { int x, y, left, top, width, height, nx, ny; };
            std::vector<Opening> openings;
            std::vector<uint8_t> occupied(next.size(), 0);
            std::vector<uint8_t> rampAprons(next.size(), 0);
            int spareShelf = shelfArea;
            const auto occupy = [&](int index) {
                if (clearShelf[index] && !occupied[index]) --spareShelf;
                occupied[index] = 1;
            };
            // Every successful summit takes real space, along with the wall
            // and the bottom landing of its ramp. Remaining room provides
            // both the size of another candidate and the stopping condition.
            for (int summit = 0; spareShelf >= 100; ++summit) {
                const bool carriesTier = summit == 0 && layer + 1 < layers;
                const auto childSeed = CoordHash(summit, layer, salt);
                const int area = PlateauArea::Sample(1, spareShelf, CoordHash(summit, layer, salt ^ 0x58DFu));
                const int preferred = (std::min)({rx,ry,maximumDepth/3-1,
                    (std::max)(9,3+static_cast<int>(std::lround(std::sqrt(area/2.0))))});
                bool fitted = false;
                for (int radius : {preferred, (std::max)(8,preferred*3/4), 8}) {
                    if (radius < 8 || radius > preferred) continue;
                    const int shortSide = radius-(std::max)(3,radius/4);
                    const bool across = (childSeed & 1) != 0;
                    const int childX = across ? radius : shortSide, childY = across ? shortSide : radius;
                    const auto child = PlateauContour(childX, childY, carriesTier ? 2 : 1,
                        childSeed, MassifProfile::DetailedPlateau, true);
                    const int childWidth = 2 * childX + 3;
                    const auto raised = [&](int x, int y) {
                        return std::abs(x) <= childX && std::abs(y) <= childY
                            && child[x + childX + 1 + (y + childY + 1) * childWidth] != 0;
                    };
                    std::vector<CellStruct> footprint;
                    for (int y = -childY; y <= childY; ++y)
                    for (int x = -childX; x <= childX; ++x)
                        if (raised(x,y))
                            footprint.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
                    const size_t minimumFootprint = 52;
                    if (footprint.size() < minimumFootprint) continue;
                    std::vector<Opening> exits;
                    constexpr int rampHalf = 4;
                    for (auto crest : footprint) for (int dir = 0; dir < 8; dir += 2) {
                        const int nx = kDirX[dir], ny = kDirY[dir];
                        if (raised(crest.X + nx, crest.Y + ny) || !raised(crest.X - nx, crest.Y - ny)) continue;
                        bool fits = true;
                        for (int t = -rampHalf; t <= rampHalf && fits; ++t) {
                            const int x = crest.X - ny * t, y = crest.Y + nx * t;
                            fits = raised(x - 2 * nx, y - 2 * ny) && !raised(x + 6 * nx, y + 6 * ny);
                        }
                        if (!fits) continue;
                        Opening exit{crest.X, crest.Y,0,0,0,0,nx,ny};
                        RampBuilderBlockRect(crest.X, crest.Y, nx, ny, rampHalf, exit.left, exit.top, exit.width, exit.height);
                        exits.push_back(exit);
                    }
                    if (exits.empty()) continue;
                    const bool fitNearRim = !closeFaces.empty() && summit == 0;
                    std::vector<uint8_t> candidateRoom(next.size());
                    for (int pass = fitNearRim ? 1 : 0; pass >= 0 && !fitted; --pass)
                    for (const auto& center : centers) {
                        const int centerCell = center.x + center.y * w;
                        if (center.depth < radius || !clearShelf[centerCell] || occupied[centerCell]) continue;
                        std::vector<int> cells;
                        bool occupiedSite = false;
                        for (const auto offset : footprint) {
                            const int x = center.x + offset.X, y = center.y + offset.Y;
                            if (x <= 0 || x >= w-1 || y <= 0 || y >= rows-1 || !clearShelf[x+y*w]) continue;
                            if (occupied[x+y*w]) { occupiedSite = true; break; }
                            cells.push_back(x+y*w);
                        }
                        if (occupiedSite || cells.size() < minimumFootprint
                            || (pass ? cells.size()*5 < footprint.size()*4 : cells.size() != footprint.size())) continue;
                        if (pass) {
                            std::fill(candidateRoom.begin(), candidateRoom.end(), uint8_t{});
                            for (int index : cells) candidateRoom[index] = 1;
                            bool meetsRim = false;
                            for (const auto& face : closeFaces) {
                                std::vector<int> extension;
                                bool fits = true;
                                for (int lane = 0; lane < face.length && fits; ++lane) {
                                    int nextCell = face.start+lane*face.along;
                                    int depth = 0;
                                    for (; depth <= radius/2+3 && !candidateRoom[nextCell]; ++depth) {
                                        if (!clearShelf[nextCell] || occupied[nextCell]) { fits = false; break; }
                                        extension.push_back(nextCell);
                                        nextCell -= face.normal;
                                    }
                                    fits &= candidateRoom[nextCell] != 0;
                                }
                                if (!fits || extension.size()*3 > cells.size()) continue;
                                for (int index : extension) candidateRoom[index] = 1;
                                cells.insert(cells.end(),extension.begin(),extension.end());
                                meetsRim = true;
                                break;
                            }
                            if (!meetsRim) continue;
                            std::vector<int> island{cells.front()};
                            candidateRoom[cells.front()] = 2;
                            for (size_t i = 0; i < island.size(); ++i) for (int step : {1,-1,w,-w}) {
                                const int peer = island[i]+step;
                                if (candidateRoom[peer] != 1) continue;
                                candidateRoom[peer] = 2;
                                island.push_back(peer);
                            }
                            if (island.size() != cells.size()) continue;
                        }
                        const auto opening = std::find_if(exits.begin(), exits.end(), [&](const Opening& exit) {
                            const int x = center.x + exit.left, y = center.y + exit.top;
                            if (x < 1 || y < 1 || x + exit.width >= w || y + exit.height >= rows) return false;
                            for (int py = y; py < y + exit.height; ++py)
                            for (int px = x; px < x + exit.width; ++px) {
                                const int index = px + py * w;
                                if (!support[index] || next[index] || rampAprons[index]) return false;
                            }
                            if (pass) for (int lane = -rampHalf; lane <= rampHalf; ++lane) {
                                const int topX = center.x+exit.x-lane*exit.ny-2*exit.nx;
                                const int topY = center.y+exit.y+lane*exit.nx-2*exit.ny;
                                if (!candidateRoom[topX+topY*w]) return false;
                            }
                            return true;
                        });
                        if (opening == exits.end()) continue;
                        const Opening exit{center.x + opening->x, center.y + opening->y,
                            center.x + opening->left, center.y + opening->top, opening->width, opening->height};
                        openings.push_back(exit);
                        for (int py = exit.top; py < exit.top + exit.height; ++py)
                        for (int px = exit.left; px < exit.left + exit.width; ++px) {
                            rampAprons[px + py * w] = 1;
                            occupy(px + py * w);
                        }
                        const int summitGap = 2;
                        for (int index : cells) {
                            const int x = index%w, y = index/w;
                            next[index] = w + rows;
                            for (int py = (std::max)(1,y-summitGap); py <= (std::min)(rows-2,y+summitGap); ++py)
                            for (int px = (std::max)(1,x-summitGap); px <= (std::min)(w-2,x+summitGap); ++px)
                                occupy(px + py * w);
                        }
                        ++independent;
                        fitted = true;
                        break;
                    }
                    if (fitted) break;
                }
                if (!fitted) break;
            }
            if (independent) {
                if (frontOpenings) for (const auto& exit : openings)
                    frontOpenings->push_back({static_cast<int16_t>(exit.x - w / 2), static_cast<int16_t>(exit.y - rows / 2)});
                if (layer == 1 && refitFoot) lowerRampAprons = rampAprons;
                parentRampAprons = std::move(rampAprons);
            }
        }
        // The area share sizes the upper plane. A separate contour and a
        // fixed clearance in cells determine where that area can go.
        if (!independent && (share >= 40 || broadTerrace)) {
            struct UpperCell {int index;double score;};std::vector<UpperCell> available;
            const int family = 1 + static_cast<int>((salt >> 24) % 6);
            const auto summit = MassifShapeScores(rx,ry,layers-layer+1,salt ^ 0xC92D1u,
                MassifProfile::DetailedPlateau,family,.78,true);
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
            if (broadTerrace || ((salt >> 6) & 1)) {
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
                const int fromX = x-translateX, fromY = y-translateY;
                const int summitX = std::clamp(fromX, 1, w - 2);
                const int summitY = std::clamp(fromY, 1, rows - 2);
                const double beyond = std::hypot(fromX - summitX, fromY - summitY);
                // Translate the independently shaped ridge, then clip it
                // against real wall and ramp room in the parent shelf.
                const double score = .32 * along + 40 / (1 + summit[summitX + summitY*w]) - beyond
                    + TerrainWaveNoise(x,y,11,salt,config_.CliffWaveProfile())/44.0;
                available.push_back({index,score});
            }
            const auto byScore = [](const UpperCell& a, const UpperCell& b) {
                return a.score!=b.score?a.score>b.score:a.index<b.index;
            };
            // A dominant base gets a continuous ridge occupying a useful
            // part of its *buildable* shelf before considering smaller tops.
            // The draw shapes this ridge; it does not limit the total size
            // of the upper plane or the number of other peaks the base fits.
            const int ridgeArea = dominantBase
                ? (std::max)(terraceArea,shelfArea*(38+static_cast<int>((salt>>7)%23))/100)
                : terraceArea;
            const size_t count=(std::min)(available.size(),static_cast<size_t>((std::max)(0,ridgeArea-crestCells)));
            if (count < available.size())
                std::nth_element(available.begin(), available.begin() + count, available.end(), byScore);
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
            if (shallow && next[indexAt(lip, 0)]) {
                if (frontOpenings) frontOpenings->push_back({static_cast<int16_t>(lip * nx), static_cast<int16_t>(lip * ny)});
                if (layer+1<layers) {
                    // The next tier must leave the actual upper landing of
                    // the planned opening on this plane.
                    if (parentRampAprons.empty()) parentRampAprons.resize(next.size());
                    for (int along=lip-6;along<=lip;++along) for (int across=-8;across<=8;++across) {
                        const int at=indexAt(along,across);
                        if (at>=0) parentRampAprons[at]=1;
                    }
                }
            }
        }
        // Leftover rooms can carry additional peaks or a small basin. Each
        // center is visited once and must have its own geometric clearance.
        const bool mixedShelf = layer == 1 && parentArea >= 1800;
        int made = std::any_of(next.begin(),next.end(),[](int d){return d>0;})?1:0;
        bool placedPit = false;
        for (const Summit& center : centers)
        {
            // On a broad shelf, leave room beside the first peak for a
            // sunken court with its own access down from the parent floor.
            const bool pit = layer == 1 && made > 0 && !placedPit
                && (mixedShelf ? made == 1 : center.rank % 5 == 0);
            const int cap = made == 0 && layer + 1 < layers ? (mixedShelf ? 21 : 30)
                : mixedShelf && pit ? 12 + static_cast<int>((center.rank >> 8) % 4)
                : 7 + static_cast<int>((center.rank >> 8) % 6);
            const int radius = (std::min)(cap, maximumDepth / 3 - 2);
            if (radius < 6 || center.depth < 21 || next[center.x + center.y * w]) continue;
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
                if (!clearShelf[index] || support[index] < minimumGap
                    || (!parentRampAprons.empty() && parentRampAprons[index])) continue;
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
            if (mixedShelf && pit) {
                std::vector<uint8_t> low(next.size());
                for (const int index : footprint) low[index] = 1;
                const auto hasMouth = [&](int index) {
                    for (int dir = 0; dir < 8; dir += 2) {
                        const int nx = kDirX[dir], ny = kDirY[dir];
                        const int x = index % w - nx, y = index / w - ny;
                        int left = 0, top = 0, width = 0, height = 0;
                        constexpr int half = 4;
                        RampBuilderBlockRect(x,y,nx,ny,half,left,top,width,height);
                        if (left < 1 || top < 1 || left+width >= w || top+height >= rows) continue;
                        const int high = x+y*w, normal = nx+ny*w, across = -ny+nx*w;
                        bool fits = !low[high];
                        for (int depth = 1; depth <= 6 && fits; ++depth) fits = low[high+depth*normal];
                        for (int lane = -half; lane <= half && fits; ++lane)
                            fits = !low[high+lane*across-2*normal] && low[high+lane*across+6*normal];
                        for (int py = top; py < top+height && fits; ++py)
                        for (int px = left; px < left+width && fits; ++px)
                            fits = support[px+py*w] && !next[px+py*w];
                        if (fits) return true;
                    }
                    return false;
                };
                if (std::none_of(footprint.begin(), footprint.end(), hasMouth)) continue;
            }
            for (int index : footprint)
            {
                if (pit) {
                    levels[index] = base;
                    const int px = index % w, py = index / w;
                    for (int y = (std::max)(1, py - shelfWidth); y <= (std::min)(rows - 2, py + shelfWidth); ++y)
                        for (int x = (std::max)(1, px - shelfWidth); x <= (std::min)(w - 2, px + shelfWidth); ++x)
                            clearShelf[x + y * w] = 0;
                } else {
                    next[index] = w + rows;
                }
            }
            if (pit) placedPit = true;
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
    if (refitFoot) {
        // Fit the upper terraces first. Keep their apron intact when
        // changing the lowest shelf.
        const int foot = base + 4;
        auto fixed = std::move(lowerRampAprons);
        fixed.resize(levels.size(), 0);
        for (int y = 1; y < rows - 1; ++y)
        for (int x = 1; x < w - 1; ++x) {
            const int level = levels[x + y * w];
            if (level <= foot && level != base) continue;
            for (int py = (std::max)(1,y-shelfWidth); py <= (std::min)(rows-2,y+shelfWidth); ++py)
            for (int px = (std::max)(1,x-shelfWidth); px <= (std::min)(w-2,x+shelfWidth); ++px)
                fixed[px + py * w] = 1;
        }
        if (accentBends) {
            ShapePlateauShoulders(levels, w, rows, foot, seed, fixed,config_.CliffWave());
            return levels;
        }
        int ground = 0;
        std::vector<int> movable;
        movable.reserve(levels.size());
        for (int y = 1; y < rows - 1; ++y)
        for (int x = 1; x < w - 1; ++x) {
            const int index = x + y * w;
            if (fixed[index] || (levels[index] >= base && levels[index] != foot)) continue;
            if (levels[index] == foot) {
                ++ground;
                levels[index] = -1;
            }
            movable.push_back(index);
        }
        if (ground == 0) return levels;
        const auto scores = MassifShapeScores(rx,ry,layers,seed,footProfile,-1,1.0,accentBends);
        const auto order = [&](int a, int b) {
            return scores[a] != scores[b] ? scores[a] < scores[b] : a < b;
        };
        if (ground < static_cast<int>(movable.size()))
            std::nth_element(movable.begin(),movable.begin() + ground,movable.end(),order);
        for (int i = 0; i < ground; ++i)
            levels[movable[i]] = foot;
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
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return false;

    const int density = std::clamp(globalOptions_.cliffDensity, 0, 100);
    if (density == 0)
    {
        DiagLog("PLATEAU disabled (cliffDensity=0)");
        return false;
    }
    const bool inland = config_.landType == RmLandType::Inland;
    const int planningDensity = inland ? PlateauArea::PlanningDensity(density) : density;
    const bool coverByArea = planningDensity > 100;
    const int highGroundLevel = baseLevel_ + 4;
    const int terraces = std::clamp((std::max)(globalOptions_.cliffTerraces, 1 + planningDensity / 45), 1, 3);
    const uint32_t layoutSalt = CoordHash(static_cast<int>(config_.mapRngSeed),
                                         globalOptions_.seed04C, 0x9A3Du);
    // A retry can keep the water and starts from the region checkpoint.
    // Change the dry sites when the coastal plans are fixed or no coast
    // exists, so the same unbuildable wall cannot be reproduced verbatim.
    const bool newDryLayout = reuseWaterContacts || (regionStageAttempt_ && waterSourceCodes_.empty());
    const uint32_t salt = newDryLayout ? CoordHash(layoutSalt, regionStageAttempt_, 0xB431u) : layoutSalt;
    const int side = size_.workSide;
    std::vector<uint8_t> usable(static_cast<size_t>(side) * side, 0);
    std::vector<uint8_t> reservedDryCells;
    std::vector<uint8_t> waterfallJoinRoom;
    if (!waterfallApron_.empty()) waterfallJoinRoom.resize(usable.size(), 0);
    const auto waterfallFloor = [&](const MapCell* cell, int x, int y) {
        return cell && (IsPlaceholderTile(cell) || IsGreenGroundTile(cell)) && cell->Level >= baseLevel_ + 4 && !cell->SlopeIndex
            && IsReservedWaterfallApron(x,y)
            && (decorativeTerrain_.empty() || !(decorativeTerrain_[x + side*y] & 8));
    };
    CoastalCliffSurvey coast(*this);
    const int prefixSide = side + 1;
    const auto makePrefix = [&](int base, bool allowGreen = false, bool remainingOnly = false, bool allowFall = false) {
        std::vector<int> prefix(static_cast<size_t>(prefixSide) * prefixSide, 0);
        for (int y = 0; y < side; ++y)
        {
            int row = 0;
            for (int x = 0; x < side; ++x)
            {
                const MapCell* cell = GetCellAt(x, y);
                // The future foot of a dry massif may share a waterfall's existing
                // crest. Count that compatible floor in its surveyed room before
                // sampling the size. A flat-only survey otherwise shrinks a large
                // candidate away from the very edge the native join can accept.
                const bool sharedFloor = allowFall && cell && cell->Level == base + 4 && waterfallFloor(cell,x,y);
                row += !cell || (!sharedFloor && (cell->Level != base
                    || (!IsPlaceholderTile(cell) && !(allowGreen && IsGreenGroundTile(cell)))))
                    || IsWaterTile(cell) || cell->SlopeIndex != 0 || cell->OverlayTypeIndex >= 0
                    || IsReservedTerrainCorridor(x,y) || highwayTerrainReservation_.count({x,y})
                    || (remainingOnly && (IsPendingPlateauWaterFootprint(x, y)
                        || (!reservedDryCells.empty() && reservedDryCells[x + side * y])));
                prefix[x + 1 + (y + 1) * prefixSide] = row + prefix[x + 1 + y * prefixSide];
            }
        }
        return prefix;
    };
    const auto windowClear = [&](const std::vector<int>& prefix, int x, int y, int radius) {
        const int x0 = x - radius, y0 = y - radius;
        const int x1 = x + radius + 1, y1 = y + radius + 1;
        return x0 >= 0 && y0 >= 0 && x1 <= side && y1 <= side
            && prefix[x1 + y1 * prefixSide] - prefix[x0 + y1 * prefixSide]
                - prefix[x1 + y0 * prefixSide] + prefix[x0 + y0 * prefixSide] == 0;
    };
    const auto windowAtLevel = [&](int x, int y, int radius, int level) {
        for (int yy = y - radius; yy <= y + radius; ++yy)
            for (int xx = x - radius; xx <= x + radius; ++xx) {
                const auto* cell = GetCellAt(xx, yy);
                if (!cell || cell->Level != level) return false;
            }
        return true;
    };
    // Closely ranked sites ask about the same five-by-five flat windows.
    // Cache one byte per queried level and cell. Only the accepted contour
    // and its two-cell halo can invalidate those answers.
    std::array<std::vector<int8_t>, kMaxTerrainLevel + 1> levelWindows;
    const auto flatWindow = [&](int x, int y, int level) {
        auto& cache = levelWindows[level];
        if (cache.empty()) cache.assign(usable.size(), -1);
        auto& answer = cache[x + side * y];
        if (answer < 0) answer = windowAtLevel(x, y, 2, level);
        return answer != 0;
    };
    std::map<int, std::vector<int>> qualificationPrefixes;
    std::map<int, std::vector<int>> greenPrefixes, joinedPrefixes;
    const auto ordinaryPrefix = [&](int base) -> const std::vector<int>& {
        if (waterfallJoinRoom.empty()) return qualificationPrefixes.at(base);
        auto found = joinedPrefixes.find(base);
        if (found == joinedPrefixes.end())
            found = joinedPrefixes.emplace(base,makePrefix(base,false,false,true)).first;
        return found->second;
    };
    std::vector<PlateauCandidate> candidates, coastCandidates;
    const bool islandDensity = UsesIslandWaterLayout(config_.landType)
        && density > PlateauArea::ReferenceDensity;
    // Count each source island separately so a large free island cannot
    // consume all of the small-platform attempts. The target is a search
    // budget, not a guarantee: starts, bridge approaches and native ramp
    // footprints must keep their existing reservations and connection proof.
    struct IslandBudget { int land = 0, high = 0, free = 0, target = 0; };
    std::map<int, IslandBudget> islandBudgets;
    int availableLand = 0, mapCells = 0, landCells = 0, plannedHighGround = 0;
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* c = it.Next())
    {
        const bool water = IsWaterTile(c);
        if (islandDensity && !water) {
            const int x = CellX(c), y = CellY(c);
            const int id = SourceIslandAt({x,y}, 0);
            const auto* frame = TileCellAttrAt(c->IsoTileTypeIndex, c->Height);
            if (id && (!frame || !frame->hasFrame || (frame->terrainType != 9 && frame->terrainType != 10))) {
                auto& budget = islandBudgets[id];
                ++budget.land;
                budget.high += c->Level >= highGroundLevel;
                budget.free += c->Level == baseLevel_ && IsPlaceholderTile(c)
                    && !c->SlopeIndex && c->OverlayTypeIndex < 0
                    && IsWithinUsableArea({static_cast<int16_t>(x),static_cast<int16_t>(y)},true)
                    && !IsReservedTerrainCorridor(x,y) && !highwayTerrainReservation_.count({x,y});
            }
        }
        ++mapCells;
        if (!water) {
            const auto* frame = TileCellAttrAt(c->IsoTileTypeIndex, c->Height);
            if (!frame || !frame->hasFrame || (frame->terrainType != 9 && frame->terrainType != 10)) {
                ++landCells;
                if (inland && c->Level >= highGroundLevel) ++plannedHighGround;
            }
        }
        if ((!IsPlaceholderTile(c) && !IsGreenGroundTile(c)) || water
            || c->SlopeIndex != 0 || c->OverlayTypeIndex >= 0) continue;
        const int x = CellX(c), y = CellY(c);
        if (!IsWithinUsableArea({static_cast<int16_t>(x), static_cast<int16_t>(y)}, true)
            || IsReservedTerrainCorridor(x,y) || highwayTerrainReservation_.count({x,y})
           ) continue;
        if (!waterfallJoinRoom.empty() && waterfallFloor(c,x,y)) {
            // Index only the dry edge's local fit windows. Ordinary height
            // plans away from the waterfall still use the flat-land cache.
            const int left = (std::max)(0, x-3), right = (std::min)(side-1, x+3);
            for (int row = (std::max)(0,y-3); row <= (std::min)(side-1,y+3); ++row)
                std::fill_n(waterfallJoinRoom.begin()+left+side*row,right-left+1,uint8_t{1});
        }
        ++availableLand;
        const PlateauCandidate candidate{x, y, c->Level, CoordHash(x, y, salt)};
        auto prefix = qualificationPrefixes.find(c->Level);
        if (prefix == qualificationPrefixes.end())
            prefix = qualificationPrefixes.emplace(c->Level, makePrefix(c->Level)).first;
        if (windowClear(prefix->second, x, y, 3)) {
            usable[x + side * y] = 1;
            candidates.push_back(candidate);
            coastCandidates.push_back(candidate);
        } else {
            if (!waterfallJoinRoom.empty() && windowClear(ordinaryPrefix(c->Level),x,y,3)) {
                usable[x + side * y] = 1;
                candidates.push_back(candidate);
            }
            if (!waterAmount_) continue;
            // Water shaping may already have filled some otherwise dry cells
            // with green art. The coast transaction can own those cells too.
            auto green = greenPrefixes.find(c->Level);
            if (green == greenPrefixes.end())
                green = greenPrefixes.emplace(c->Level, makePrefix(c->Level, true)).first;
            if (windowClear(green->second, x, y, 3)) coastCandidates.push_back(candidate);
        }
    }
    // Fit the shoreline variants of the same qualified dry candidates before
    // choosing the disjoint, entirely inland contours.
    const int baseline = std::clamp(globalOptions_.cliffMassifs, 1, 6);
    // Budget sites from free land after starts, water and major routes are
    // reserved. Each site still has to clear its actual wall and ramp footprint.
    constexpr int referenceLand = 14300;
    const auto siteBudget = [&](int adjustedDensity) {
        return (std::max)(1, static_cast<int>((int64_t{availableLand} * adjustedDensity * baseline + referenceLand * 25)
            / (referenceLand * 50)));
    };
    const int want = siteBudget(planningDensity);
    // Water still has the same surveyed shore reaches. Give fitted banks
    // more landward room without lengthening the search for additional banks.
    const int bankQuota = siteBudget((std::min)(100, planningDensity));
    const int plateauAreaLimit = inland ? PlateauArea::Limit(mapCells, landCells) : 0;
    if (inland && plateauAreaLimit < PlateauArea::Minimum) return false;
    // The reference layouts average about 19% raised land. Above that
    // density, measure the footprint in addition to the number of cliffs.
    // Upper shelves share the footprint of their base.
    constexpr int referenceHighGroundPercent = 19;
    const int calibratedHighGround = coverByArea
        ? static_cast<int>(int64_t{landCells} * referenceHighGroundPercent * planningDensity / 10000)
        : 0;
    const double densityFraction = density / 100.0;
    const double denseEnd = (std::max)(0.0, (density - PlateauArea::ReferenceDensity)
        / static_cast<double>(100 - PlateauArea::ReferenceDensity));
    int highGroundTarget = calibratedHighGround + static_cast<int>(std::lround(landCells * .02 * denseEnd));
    bool areaCoverage = coverByArea;
    const auto highGroundChange = [=](int from, int to) {
        return (to >= highGroundLevel) - (from >= highGroundLevel);
    };
    const auto bankHighGround = [&](const PlateauWaterContact& contact) {
        return static_cast<int>(std::count_if(contact.edits.begin(), contact.edits.end(), [&](const auto& edit) {
            return edit.result.tile == clearTileIndex_ && highGroundChange(edit.original.level, edit.result.level) > 0;
        }));
    };
    const int areaSearchRadius = 3 + static_cast<int>(std::ceil(std::sqrt(plateauAreaLimit / 2.0)));
    // The existing middle-scale contour details need room. Their use no
    // longer depends on assigning extra sites to compact platforms.
    const bool detailedDryLand = inland && (availableLand - referenceLand) * planningDensity >= 5000 * 100;
    DiagLog("PLATEAU survey land=%d dry-sites=%zu shore-sites=%zu target=%d",
        availableLand,candidates.size(),coastCandidates.size(),want);
    timing.Mark("qualify-sites");
    if (reuseWaterContacts && !ReuseRegionWaterContacts()) return false;
    const bool highWater = waterAmount_ >= 70;
    int waterContacts = 0;
    int dryQuota = want;
    ordinaryFusionShoulders_.clear();
    const auto fitWaterContacts = [&](int areaLimit, const std::vector<XY>& reservedDry) {
        waterContacts = reuseWaterContacts ? static_cast<int>(plateauWaterContacts_.size())
            : BuildPlateauWaterContacts(bankQuota, salt, coastCandidates, allowBentBanks, areaLimit, reservedDry);
        timing.Mark(reuseWaterContacts ? "reuse-water-contacts" : "fit-water-contacts");
        // Keep enough dry sites to meet the backs of fitted wet contacts.
        dryQuota = (std::max)(want - waterContacts, waterContacts ? (want + 1) / 2 : 0);
        if (waterContacts) ordinaryPlateauCells_.resize(usable.size(), 0);
        for (const auto& contact : plateauWaterContacts_) {
            if (inland) plannedHighGround += bankHighGround(contact);
            int depth = 0;
            for (const auto& [x,y] : contact.dryGrade) {
                if (inland) plannedHighGround += highGroundChange(contact.datum,contact.datum+4);
                if (islandDensity) {
                    const auto found = islandBudgets.find(SourceIslandAt({x,y},0));
                    if (found != islandBudgets.end())
                        found->second.high += highGroundChange(contact.datum,contact.datum+4);
                }
                depth = (std::max)(depth,(contact.shore.first-x)*contact.intoX+(contact.shore.second-y)*contact.intoY);
            }
            if (islandDensity) for (const auto& edit : contact.edits) {
                if (edit.result.tile != clearTileIndex_) continue;
                const auto found = islandBudgets.find(SourceIslandAt(edit.at, 0));
                if (found != islandBudgets.end())
                    found->second.high += highGroundChange(edit.original.level, edit.result.level);
            }
            for (const auto& edit : contact.edits) {
                if (edit.result.tile != clearTileIndex_ || edit.result.level != contact.datum + 4) continue;
                depth = (std::max)(depth, (contact.shore.first - edit.at.first) * contact.intoX
                              + (contact.shore.second - edit.at.second) * contact.intoY);
            }
            if (depth < 8) continue;
            // Leave room for the ordinary wall to approach the dry return.
            // Required ramps can still cross this shoulder if other exits fail.
            ordinaryFusionShoulders_.push_back({contact.shore.first - depth * contact.intoX,
                contact.shore.second - depth * contact.intoY, contact.intoX, contact.intoY,
                contact.datum + 4, (std::max)(9, contact.bankSpan / 2 + 3), contact.river < 0});
        }
        coast.InvalidateWetLevels();
    };
    // If only one bank fits, the normal inland massifs still need a chance
    // to occupy its dry return before the ordinary candidate budget is used.
    // The old score always preferred zero tangent: both ends of a lake
    // massif landed on one grid axis even when there was room on either
    // side. Rank eligible dry sites along the real shoulder with a broad
    // spatial field. Width and native fit continue to limit the choice.
    const auto preferredTangent = [&](const OrdinaryFusionShoulder& shoulder) {
        const double bias = MapGenLandformOutline::BankNoise(shoulder.x/37.,shoulder.y/37.,salt ^ 0xB131u,config_.CliffWave());
        return static_cast<int>(std::lround(shoulder.halfWidth*std::clamp(1.7*bias,-1.,1.)));
    };
    const auto bankApproach = [&](const PlateauCandidate& c, const OrdinaryFusionShoulder& shoulder) {
        if (c.base + 4 != shoulder.level) return 1000;
        const int dx = c.x - shoulder.x, dy = c.y - shoulder.y;
        const int depth = -dx * shoulder.intoX - dy * shoulder.intoY;
        const int tangent = std::abs(shoulder.intoX ? dy : dx);
        if (depth < 8 || depth > 24 || tangent > shoulder.halfWidth + 6) return 1000;
        const int lateral = shoulder.intoX ? dy : dx;
        return 2 * std::abs(lateral - preferredTangent(shoulder)) + std::abs(depth - 14);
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
                score = (std::min)(score, std::abs(depth - 17)
                    + 2 * std::abs((shoulder.intoX ? dy : dx) - preferredTangent(shoulder)));
        }
        return score;
    };
    const auto fitSquare = [](int radius, const auto& clear) {
        int lo = 3, hi = radius + 1;
        while (hi - lo > 1) {
            const int middle = (lo + hi) / 2;
            if (clear(middle)) lo = middle;
            else hi = middle;
        }
        return (std::min)(radius, lo * 3 / 2);
    };
    const auto fitRadiusAt = [&](const PlateauCandidate& site, int radius, const std::vector<int>& prefix) {
        return fitSquare(radius,[&](int extent) { return windowClear(prefix, site.x, site.y, extent); });
    };
    std::vector<int16_t> siteRadius(inland ? usable.size() : 0);
    if (inland) for (const auto& site : candidates)
        siteRadius[site.x + side * site.y] = static_cast<int16_t>(
            fitRadiusAt(site, areaSearchRadius, ordinaryPrefix(site.base)));
    const auto weightedSiteRank = [&](const PlateauCandidate& site) {
        if (!inland) return site.rank;
        // Spacious sites should have a better chance to be used while
        // their neighbors are still free. Keep an independent hash for
        // the actual area draw so a spacious site can still host a small cliff.
        const int room = siteRadius[site.x + side * site.y];
        return site.rank / static_cast<uint32_t>(room * room);
    };
    const auto rankSite = [&](const PlateauCandidate& a, const PlateauCandidate& b) {
        return std::make_tuple(weightedSiteRank(a), a.rank, a.y, a.x)
             < std::make_tuple(weightedSiteRank(b), b.rank, b.y, b.x);
    };
    const auto drawArea = [&](const PlateauCandidate& site, int minimumArea, int areaLimit) {
        const int reach = siteRadius[site.x + side * site.y] - 3;
        return PlateauArea::Sample(minimumArea, (std::min)(areaLimit, 2 * reach * reach),
            CoordHash(site.x, site.y, salt ^ 0x6C37Du), planningDensity);
    };
    std::vector<PlateauCandidate> firstCandidates;
    if (inland && !reuseWaterContacts) {
        // Draw for a finite set of sites, then try the largest draw first.
        // Scoring every grid cell by its random area would choose almost
        // exactly the ceiling on every map.
        const size_t sampleCount = static_cast<size_t>(coverByArea ? std::clamp(want + 12, 24, 40)
            : std::clamp(want, 12, 32));
        const auto* pool = &candidates;
        std::vector<PlateauCandidate> separated;
        if (coverByArea) {
            // A large first plan needs alternative neighborhoods. Several
            // centers on the same few cells otherwise spend that search on
            // the same local obstruction.
            constexpr int bucketWidth = 6;
            const int pitch = (side + bucketWidth - 1) / bucketWidth;
            std::vector<const PlateauCandidate*> blocks(static_cast<size_t>(pitch) * pitch);
            for (const auto& site : candidates) {
                auto& best = blocks[site.x / bucketWidth + pitch * (site.y / bucketWidth)];
                if (!best || rankSite(site, *best)) best = &site;
            }
            for (const auto* best : blocks) if (best) separated.push_back(*best);
            pool = &separated;
        }
        firstCandidates.resize((std::min)(sampleCount, pool->size()));
        std::partial_sort_copy(pool->begin(), pool->end(),
            firstCandidates.begin(), firstCandidates.end(), rankSite);
        std::stable_sort(firstCandidates.begin(), firstCandidates.end(), [&](const auto& a, const auto& b) {
            return drawArea(a, PlateauArea::Minimum, plateauAreaLimit) > drawArea(b, PlateauArea::Minimum, plateauAreaLimit);
        });
    }
    // A square clearance window underestimates room along a curving valley.
    // For large draws, fit one connected contour over qualified ground.
    // Draw the large-massif preference from immutable map inputs. A local
    // change in the shoreline changes how much usable ground is available,
    // but must not reroll the shape family for the entire inland layout.
    // The measured land area still limits every candidate and its budget.
    const uint32_t wideRoll = CoordHash(size_.mapWidth,size_.mapHeight,salt^0x2C71u);
    // The whole area range remains possible. Lower density puts less
    // probability in the large-draw tail without an on/off threshold.
    const auto wideRank = density == 100 ? wideRoll : static_cast<uint32_t>(
        UINT32_MAX * std::pow(wideRoll / static_cast<double>(UINT32_MAX), 1.0 / densityFraction));
    const int wideArea = inland ? PlateauArea::Sample(PlateauArea::Minimum, plateauAreaLimit, wideRank) : 0;
    std::vector<PlateauCandidate> wideCandidates;
    const int wideRadius = 8 + static_cast<int>(std::ceil(std::sqrt(wideArea / 1.50)));
    if (!firstCandidates.empty() && wideArea * 4 >= plateauAreaLimit * 3
        && wideArea > drawArea(firstCandidates.front(), PlateauArea::Minimum, plateauAreaLimit)) {
        const auto openArea = [&](const PlateauCandidate& site) {
            const auto& prefix = ordinaryPrefix(site.base);
            const int left = (std::max)(0, site.x - wideRadius), right = (std::min)(side, site.x + wideRadius + 1);
            const int top = (std::max)(0, site.y - wideRadius), bottom = (std::min)(side, site.y + wideRadius + 1);
            const int blocked = prefix[right + bottom * prefixSide] - prefix[left + bottom * prefixSide]
                - prefix[right + top * prefixSide] + prefix[left + top * prefixSide];
            return (right - left) * (bottom - top) - blocked;
        };
        std::vector<std::pair<int, PlateauCandidate>> sites;
        for (const auto& site : firstCandidates) {
            const int available = openArea(site);
            if (available >= wideArea) sites.emplace_back(available, site);
        }
        std::stable_sort(sites.begin(), sites.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        for (const auto& entry : sites) {
            const auto& site = entry.second;
            if (std::any_of(wideCandidates.begin(), wideCandidates.end(), [&](const auto& previous) {
                return std::abs(previous.x - site.x) + std::abs(previous.y - site.y) < wideRadius / 4;
            })) continue;
            wideCandidates.push_back(site);
            if (wideCandidates.size() == 4) break;
        }
        DiagLog("PLATEAU wide-draw area=%d sites=%zu", wideArea, wideCandidates.size());
    }
    std::vector<PlateauCandidate> flankCandidates;
    const auto orderRemainingSites = [&] {
        std::vector<int16_t> sitePriority(usable.size());
        for (const auto& site : candidates)
            sitePriority[site.x + side * site.y] = static_cast<int16_t>(fusionApproach(site));
        std::sort(candidates.begin(), candidates.end(), [&](const PlateauCandidate& a, const PlateauCandidate& b) {
            const int approachA = sitePriority[a.x + side * a.y], approachB = sitePriority[b.x + side * b.y];
            return approachA != approachB ? approachA < approachB : rankSite(a, b);
        });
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
        for (const PlateauCandidate& candidate : candidates) {
            if (IsPlateauWaterContactCell(candidate.x, candidate.y)) {
                usable[candidate.x + side * candidate.y] = 0;
                continue;
            }
            auto& count = bucketCounts[candidate.x / 4 + bucketSide * (candidate.y / 4)];
            if (count) continue;
            ++count;
            candidates[candidateCount++] = candidate;
        }
        candidates.resize(candidateCount);
    };

    struct Massif { int x, y, rx, ry; };
    std::vector<Massif> placed;
    struct CliffCenter { int x, y, area; };
    std::vector<CliffCenter> dryCliffCenters;
    // Keep the temporary projection buffers across candidate fits. They
    // contain only nearby accepted centers, never a scan of the map.
    std::array<std::vector<int>, 4> rowStations;
    const auto rowAxis = [&](CliffCenter next) {
        constexpr int minGap = 12, maxGap = 58, maxReach = 128, halfBand = 11;
        for (auto& stations : rowStations) stations.clear();
        for (const auto& cliff : dryCliffCenters) {
            const int dx = cliff.x - next.x, dy = cliff.y - next.y;
            if (cliff.area > 8 * next.area || next.area > 8 * cliff.area) continue;
            if (std::abs(dx) <= halfBand && std::abs(dy) >= minGap && std::abs(dy) <= maxReach)
                rowStations[dy < 0 ? 0 : 1].push_back(std::abs(dy));
            if (std::abs(dy) <= halfBand && std::abs(dx) >= minGap && std::abs(dx) <= maxReach)
                rowStations[dx < 0 ? 2 : 3].push_back(std::abs(dx));
        }
        // The two grid-axis strips appear diagonal in the game. Count
        // consecutive stations on either side; a close pair is one station,
        // and a wide break ends the row. Three naturally aligned sites can
        // still fit in a valley before we have to spread the next one out.
        for (size_t axis : {size_t{0}, size_t{2}}) {
            if (rowStations[axis].size() + rowStations[axis + 1].size() < 3) continue;
            int stations = 1;
            for (size_t direction = axis; direction <= axis + 1; ++direction) {
                auto& distances = rowStations[direction];
                std::sort(distances.begin(), distances.end());
                int last = 0;
                for (int distance : distances) {
                    if (distance - last < minGap) continue;
                    if (distance - last > maxGap) break;
                    last = distance;
                    if (++stations >= 4) return static_cast<int>(axis / 2);
                }
            }
        }
        return -1;
    };
    int rowContours = 0, shiftedSites = 0;
    Massif firstMassif{};
    CliffCenter firstCenter{};
    std::vector<std::pair<MapCell*, int>> firstLevels;
    std::vector<CellStruct> firstExits;
    std::vector<XY> reservedDry;
    int firstLayers = 0;
    int firstArea = 0;
    int firstAreaDraw = 0;
    bool firstWide = false;
    int remainingAreaLimit = plateauAreaLimit;
    int raised = 0;
    int basinWidth = 0, basinLayout = 0, basinExit = 0;
    std::vector<int> tierQuota(terraces + 1, 0);
    std::vector<int> tierPlaced(terraces + 1, 0);
    tierQuota[terraces] = (std::max)(1, want / 6);
    for (int tier = 2; tier < terraces; ++tier)
        tierQuota[tier] = (std::max)(1, want / 6);
    // Survey a few more single-tier platforms after the main massifs have
    // taken their sites. Their area stays in the range of ordinary small
    // platforms. Free land sets the number, and live clearance sets the fit.
    constexpr int remainingPass = -1;
    const int firstPass = terraces + 2;
    const int widePass = firstPass + 1;
    constexpr int landPerSmallPlatform = 6200;
    int smallQuota = inland ? 0
        : static_cast<int>(int64_t{availableLand} * density / (landPerSmallPlatform * 100));
    const int baselineSmallQuota = smallQuota;
    if (islandDensity) {
        int needingRoom = 0;
        for (auto& [id, budget] : islandBudgets) {
            // Preserve the already chosen player relief and avoid promising
            // more high ground than the remaining unreserved plain can fit.
            budget.target = (std::min)(budget.land * 31 * density / 10000,
                budget.high + budget.free / 2);
            if (budget.free >= 400 && budget.high < budget.target) ++needingRoom;
            DiagLog("PLATEAU island=%d land=%d high=%d free=%d target=%d",
                id, budget.land, budget.high, budget.free, budget.target);
        }
        smallQuota = (std::max)(smallQuota, needingRoom);
    }
    int smallPlaced = 0;
    std::vector<int> contourAttempts(widePass + 2, 0);
    const int contourBudget = (std::max)(256, (detailedDryLand ? 18 : 14) * want);
    int cramped = 0, layoutRejected = 0, exitRejected = 0;
    std::set<size_t> refittedBanks;
    std::vector<int> remainingLowland;
    std::vector<PlateauCandidate> remainingCandidates;
    const int rowWords = (side + 63) / 64;
    std::vector<uint64_t> newlyRaised;
    // The prefix describes the surveyed plain. During the fill pass, keep
    // only the newly occupied cells as row bitsets so an accepted cliff
    // invalidates neighboring sites without another tile survey.
    const auto remainingWindow = [&](int x, int y, int radius) {
        if (!windowClear(remainingLowland,x,y,radius)) return false;
        const int left = x - radius, right = x + radius;
        const int first = left / 64, last = right / 64;
        const uint64_t from = UINT64_MAX << (left % 64), through = UINT64_MAX >> (63 - right % 64);
        for (int row = y - radius; row <= y + radius; ++row) {
            const auto* words = newlyRaised.data() + row * rowWords;
            if (first == last) {
                if (words[first] & from & through) return false;
            } else {
                if ((words[first] & from) || (words[last] & through)) return false;
                for (int i = first + 1; i < last; ++i) if (words[i]) return false;
            }
        }
        return true;
    };
    const auto preparePass = [&](int pass) -> const std::vector<PlateauCandidate>& {
        if (pass == widePass) return wideCandidates;
        if (pass == firstPass) return firstCandidates;
        if (pass == terraces + 1) {
            timing.Mark("plan-leading-plateau");
            fitWaterContacts(remainingAreaLimit, reservedDry);
            tierQuota[1] = dryQuota;
            if (!firstLevels.empty()) {
                // The bank solver read the low plane under the reservation.
                // Publish the proven height field once its neighbors are known.
                for (const auto& [cell, level] : firstLevels) {
                    raised += (level - cell->Level) / 4;
                    if (inland) plannedHighGround += highGroundChange(cell->Level, level);
                    cell->Level = level;
                }
                plannedCliffExits_.insert(plannedCliffExits_.end(), firstExits.begin(), firstExits.end());
                placed.push_back(firstMassif);
                const double sizeShare = firstArea / static_cast<double>(landCells);
                // Blend through the area around 15% of the land. Near
                // one fifth at full density, make room for another tenth.
                const double sizeWeight = std::clamp((sizeShare - .10) / .10, 0.0, 1.0);
                const int bonus = static_cast<int>(std::lround(landCells * .10
                    * sizeWeight * sizeWeight * (3.0 - 2.0 * sizeWeight) * densityFraction * densityFraction));
                if (bonus) {
                    areaCoverage = true;
                    highGroundTarget = (std::max)(highGroundTarget, plannedHighGround) + bonus;
                    DiagLog("PLATEAU coverage bonus=%d main=%d land=%d density=%d target-area=%d",
                        bonus, firstArea, landCells, density, highGroundTarget);
                }
                if (areaCoverage) dryCliffCenters.push_back(firstCenter);
                ++tierPlaced[firstLayers];
                for (auto& cache : levelWindows) cache.clear();
                DiagLog("PLATEAU shape=(%d,%d) layers=%d bounds=%dx%d area=%d area-draw=%d",
                    firstMassif.x, firstMassif.y, firstLayers, 2 * firstMassif.rx + 1,
                    2 * firstMassif.ry + 1, firstArea, firstAreaDraw);
            }
            orderRemainingSites();
        }
        if (pass != remainingPass) return pass == 0 ? flankCandidates : candidates;
        if (!smallQuota && (!areaCoverage || plannedHighGround >= highGroundTarget)) return remainingCandidates;
        // The earlier candidates were ranked before the main cliffs took
        // their land. Resurvey the remaining plain so failed fits along an
        // existing wall do not exhaust the search for a free ramp apron.
        remainingLowland = makePrefix(baseLevel_, false, areaCoverage, !waterfallJoinRoom.empty());
        if (areaCoverage) newlyRaised.assign(static_cast<size_t>(side) * rowWords, 0);
        std::vector<std::pair<int, PlateauCandidate>> byClearance;
        const auto remainingSiteFits = [&](int x, int y) {
            return usable[x + side * y] && windowClear(remainingLowland, x, y, 7);
        };
        for (int y = 7; y + 7 < side; y += 3)
            for (int x = 7; x + 7 < side; x += 3) {
                int cx = x, cy = y;
                if (areaCoverage) {
                    const auto offset = CoordHash(x, y, salt ^ 0x8FB21u);
                    const int px = x + static_cast<int>(offset % 3);
                    const int py = y + static_cast<int>((offset >> 16) % 3);
                    // The survey can skip cells, but its centers should
                    // not all occupy the same phase of a three-cell lattice.
                    if (remainingSiteFits(px, py)) { cx = px; cy = py; }
                }
                if (!remainingSiteFits(cx, cy)) continue;
                const PlateauCandidate site{cx, cy, baseLevel_, CoordHash(cx, cy, salt ^ 0x788Du)};
                int room = 7;
                if (areaCoverage) {
                    room = fitRadiusAt(site, areaSearchRadius, remainingLowland);
                    siteRadius[cx + side * cy] = static_cast<int16_t>(room);
                } else {
                    while (room < 16 && windowClear(remainingLowland, x, y, room + 1)) ++room;
                }
                byClearance.emplace_back(room, site);
            }
        std::sort(byClearance.begin(), byClearance.end(), [&](const auto& a, const auto& b) {
            if (islandDensity) {
                const auto deficit = [&](const PlateauCandidate& site) {
                    const auto found = islandBudgets.find(SourceIslandAt({site.x,site.y},0));
                    return found == islandBudgets.end() ? 0 : (std::max)(0, found->second.target - found->second.high);
                };
                const int da = deficit(a.second), db = deficit(b.second);
                if (da != db) return da > db;
            }
            if (a.first != b.first) return a.first > b.first;
            return a.second.rank < b.second.rank;
        });
        remainingCandidates.reserve(byClearance.size());
        for (const auto& site : byClearance) remainingCandidates.push_back(site.second);
        DiagLog("PLATEAU remaining-sites=%zu high-ground=%d target-area=%d small-target=%d",
            remainingCandidates.size(), plannedHighGround, highGroundTarget, smallQuota);
        return remainingCandidates;
    };
    // One mutually exclusive breakdown of the inland fitting loop. Early
    // returns and rejected trials leave the previous candidate's scope,
    // so a costly mask cannot be attributed to the next coastal refit.
    enum FitStep { SiteRoom, Footprint, Layers, LiveMask, WallFit, RimBends, WidthFit, CoastRefit, Exits, FitStepCount };
    static constexpr const char* fitSteps[FitStepCount]={"site-room","footprint","layers","live-mask",
        "wall-fit","rim-bends","width-fit","coast-refit","exits-and-commit"};
    using PlateauTiming=MapGenTiming::Breakdown<FitStepCount>;
    PlateauTiming fitTiming("inland-plateau",regionStageAttempt_,fitSteps);
    for (int pass = widePass; pass >= remainingPass; --pass)
    for (const PlateauCandidate& site : preparePass(pass))
    {
        const PlateauTiming::Step siteTime(fitTiming,SiteRoom);
        PlateauCandidate c = site;
        const bool wide = pass == widePass;
        const bool leading = pass >= firstPass;
        const bool coveragePass = pass == remainingPass && areaCoverage;
        const bool smallPlatform = pass == remainingPass && !coveragePass;
        const bool flank = pass == 0;
        const bool basin = pass == terraces + 1;
        const int attemptLimit = coveragePass ? std::clamp(want * 8, 192, 352)
            : leading ? 128 : smallPlatform ? 96 + smallQuota * 40 : contourBudget;
        if (leading && firstArea) break;
        if (contourAttempts[pass + 1] >= attemptLimit) break;
        if (flank && std::none_of(ordinaryFusionShoulders_.begin(), ordinaryFusionShoulders_.end(),
            [&](const OrdinaryFusionShoulder& shoulder) {
                if (flankApproach(c, shoulder) >= 1000) return false;
                return std::none_of(placed.begin(), placed.end(), [&](const Massif& massif) {
                    const int dx = massif.x - shoulder.x, dy = massif.y - shoulder.y;
                    return -dx * shoulder.intoX - dy * shoulder.intoY >= -2 && std::abs(dx) + std::abs(dy) <= 36;
                });
            })) continue;
        if (coveragePass) {
            if (plannedHighGround >= highGroundTarget) break;
            if (!flatWindow(c.x, c.y, c.base)) continue;
        } else if (smallPlatform) {
            if (smallPlaced >= smallQuota) break;
            if (c.base != baseLevel_ || fusionApproach(c) < 1000) continue;
            if (islandDensity && smallPlaced >= baselineSmallQuota) {
                const auto found = islandBudgets.find(SourceIslandAt({c.x,c.y},0));
                if (found == islandBudgets.end() || found->second.high >= found->second.target) continue;
            }
        } else if (static_cast<int>(placed.size()) >= dryQuota
            || (basin ? generatedBasins_ >= (salt % 3 == 0 ? 1 : 0)
                      : !leading && !flank && tierPlaced[pass] >= tierQuota[pass])) break;
        const uint32_t h = CoordHash(c.x, c.y, salt ^ 0x51C7u);
        const int firstDraw = wide ? wideArea : leading ? drawArea(c, PlateauArea::Minimum, plateauAreaLimit) : 0;
        const int layers = wide ? 1 + static_cast<int>((h >> 9) % terraces)
            : leading ? (std::min)(terraces, 1 + static_cast<int>(std::sqrt(firstDraw / 2.0)) / 31)
            : basin ? (std::min)(terraces, 1 + c.base / 4) : (std::max)(1, pass);
        if (c.base < 0 || c.base + 4 * layers > kMaxTerrainLevel)
            continue;
        if (!usable[c.x + side * c.y] || GetCellAt(c.x, c.y)->Level != c.base) continue;
        if (smallPlatform && !windowAtLevel(c.x, c.y, 7, c.base)) continue;
        const bool bankShoulder = !leading && !coveragePass && !smallPlatform && !basin && layers == 1
            && (flank || fusionApproach(c) < 1000);
        // Fit the ordinary massifs on the original structural budget.
        // The same remaining-land pass fills the extra coverage wherever
        // there is room after those shapes and banks have taken their sites.
        if (firstWide && !leading && !coveragePass && !basin && !flank && !bankShoulder
            && calibratedHighGround > 0 && plannedHighGround >= calibratedHighGround) break;
        const bool dry = inland && !basin && !bankShoulder;
        const bool sampleArea = inland && !basin;
        const bool trackDryCenter = (areaCoverage || leading) && sampleArea;
        bool broad = !smallPlatform && !basin && (layers > 1 || (h >> 20) % 5 == 0);
        const int radius = smallPlatform ? 14 + static_cast<int>(h % 6)
            : basin ? 26 + (layers - 1) * 8 + static_cast<int>(h % 5)
            : broad ? 25 + (layers - 1) * 6 + static_cast<int>(h % 11)
            : 10 + static_cast<int>(h % 11);
        // Area-driven layouts already shape broad ridges and layered
        // terraces from their fitted floor. The older dry profile squeezes
        // a second narrow backbone into those same fitting windows.
        const bool dryRidge = dry && !(coverByArea && detailedDryLand)
            && dryCliffProfile_ == DryCliffProfile::Ridge;
        const bool roomForDetails = dry && detailedDryLand;
        const auto detailProfile = !dryRidge ? MassifProfile::DetailedPlateau
            : roomForDetails ? MassifProfile::DetailedRidge : MassifProfile::DryRidge;
        const int minRadius = smallPlatform ? (islandDensity ? 10 : 12)
            : layers > 1 ? 12 + 5 * (layers - 1) : bankShoulder ? 11 : 10;
        int fitRadius = radius;
        if (wide) fitRadius = wideRadius;
        else if (sampleArea) {
            auto& surveyedRadius = siteRadius[c.x + side * c.y];
            if (coveragePass)
                surveyedRadius = static_cast<int16_t>(fitSquare(surveyedRadius,
                    [&](int extent) { return remainingWindow(c.x,c.y,extent); }));
            fitRadius = surveyedRadius;
        }
        else if (!bankShoulder && !basin)
            fitRadius = fitRadiusAt(c, radius, smallPlatform ? remainingLowland : ordinaryPrefix(c.base));
        if (fitRadius < minRadius) { ++cramped; continue; }
        int targetArea = 0;
        if (sampleArea) {
            // Convert the clear radius to a footprint budget using the
            // native contour's approximate fill. Higher tiers need room
            // for their own cliff feet and ramp landings.
            const int minimumArea = layers > 1 ? 2 * (minRadius - 3) * (minRadius - 3) : PlateauArea::Minimum;
            targetArea = leading ? firstDraw : drawArea(c, minimumArea, remainingAreaLimit);
            if (targetArea < minimumArea) continue;
            const int sampledRadius = 3 + static_cast<int>(std::lround(std::sqrt(targetArea / 2.0)));
            if (!wide) fitRadius = std::clamp(sampledRadius, minRadius, fitRadius);
            broad = layers > 1 || fitRadius >= 25;
            if (trackDryCenter && !leading && !bankShoulder) {
                const int area = 2 * (fitRadius - 3) * (fitRadius - 3);
                const int axis = rowAxis({c.x, c.y, area});
                if (axis >= 0) {
                    // Try a nearby site across the strip before fitting
                    // the contour. Keep the same area draw and use the
                    // existing clearance survey to look up open ground.
                    const auto& prefix = coveragePass ? remainingLowland : ordinaryPrefix(c.base);
                    const int sign = (h & 1) ? 1 : -1;
                    const int tangent = static_cast<int>((h >> 1) % 9) - 4;
                    const int surveyRadius = (2 * fitRadius + 2) / 3;
                    const int apron = (std::max)(3, surveyRadius - 3);
                    const std::array shifts{13 * sign, -13 * sign, 21 * sign, -21 * sign};
                    for (const int delta : shifts) {
                        const int x = c.x + (axis == 0 ? delta : tangent);
                        const int y = c.y + (axis == 0 ? tangent : delta);
                        const bool clears = coveragePass ? remainingWindow(x,y,surveyRadius)
                            : windowClear(prefix, x, y, surveyRadius);
                        if (!clears || !usable[x + side * y]
                            || (!reservedDryCells.empty() && reservedDryCells[x + side * y])
                            || IsPendingPlateauWaterFootprint(x,y) || !windowAtLevel(x, y, apron, c.base)
                            || rowAxis({x, y, area}) >= 0) continue;
                        c.x = x;
                        c.y = y;
                        ++shiftedSites;
                        break;
                    }
                }
            }
        }
        const int profiles = wide ? 1 : roomForDetails ? 3 : dryRidge && layers > 1 ? 2 : 1;
        const int reach = (std::max)(minRadius,fitRadius+14);
        const int eligibilityPitch = 2*reach+1;
        enum CellFit : uint8_t { Unchecked, Open, ShoreLimit, Blocked };
        std::vector<uint8_t> cellFits(static_cast<size_t>(eligibilityPitch)*eligibilityPitch);
        const bool mayJoinFall = !waterfallJoinRoom.empty() && !bankShoulder && !basin;
        const auto fitsWaterfallShelf = [&](int x, int y) {
            if (!waterfallJoinRoom[x + side*y]) return false;
            bool meetsFall = false;
            for (int row = y-3; row <= y+3; ++row) for (int col = x-3; col <= x+3; ++col) {
                const auto* cell = GetCellAt(col,row);
                if (!cell || (!IsPlaceholderTile(cell) && !waterfallFloor(cell,col,row)) || cell->SlopeIndex || cell->OverlayTypeIndex >= 0
                    || (cell->AltFlags & AltCellFlags_ContainsBuilding) || IsReservedTerrainCorridor(col,row)
                    || IsPendingPlateauWaterFootprint(col,row) || highwayTerrainReservation_.count({col,row})
                    || (!decorativeTerrain_.empty() && (decorativeTerrain_[col + side*row] & 8))) return false;
                if (cell->Level == c.base) continue;
                if (cell->Level != c.base+4 || !waterfallFloor(cell,col,row)) return false;
                meetsFall = true;
            }
            return meetsFall;
        };
        const auto fitCell = [&](int dx,int dy) {
            auto& cached = cellFits[dx+reach+(dy+reach)*eligibilityPitch];
            if (cached != Unchecked) return cached;
            // All sizes and profiles at this center read the same terrain.
            // Keep the result only until a contour is committed at this site.
            const int x = c.x+dx, y = c.y+dy;
            const auto* cell = GetCellAt(x,y);
            if (IsReservedTerrainCorridor(x,y)) return cached = Blocked;
            const bool dryShoulder = cell && bankShoulder && IsPlaceholderTile(cell) && cell->Level == c.base
                && !IsPlateauWaterContactCell(x,y) && cell->SlopeIndex == 0 && cell->OverlayTypeIndex < 0;
            if (cell && !reservedDryCells.empty() && reservedDryCells[x + side * y]) return cached = Blocked;
            if (cell && !IsPendingPlateauWaterFootprint(x,y)
                && (usable[x+side*y] || dryShoulder) && flatWindow(x,y,c.base)
                && CoastalCliffLevelLimit(x,y) >= c.base+4) return cached = Open;
            // Fit the new plateau and an existing same-height waterfall
            // shelf as one dry contour. Neither the mouth nor a water
            // frame can enter the shared footprint.
            if (cell && mayJoinFall && fitsWaterfallShelf(x,y) && CoastalCliffLevelLimit(x,y) >= c.base+4)
                return cached = Open;
            if (smallPlatform) return cached = Blocked;
            if (bankShoulder) return cached = ShoreLimit;
            if (layers != 1 || !cell || cell->Level != c.base) return cached = Blocked;
            if (IsWaterTile(cell) || IsShoreTile(cell) || IsPlateauWaterContactCell(x,y)
                || CoastalCliffLevelLimit(x,y) < c.base+4) return cached = ShoreLimit;
            for (int yy = -3; yy <= 3; ++yy) for (int xx = -3; xx <= 3; ++xx) {
                const auto* neighbor = GetCellAt(x+xx,y+yy);
                if (neighbor && (IsWaterTile(neighbor) || IsShoreTile(neighbor))) return cached = ShoreLimit;
            }
            return cached = Blocked;
        };
        std::array<std::tuple<int, int, int, MassifProfile, bool>, 16> triedVariants{};
        size_t distinctVariants = 0;
        bool surveyedHeading = false;
        const int trials = (leading ? 2 : 4) * profiles;
        int referenceArea = -1;
        for (int trial = 0; trial < trials; ++trial)
        {
        const PlateauTiming::Step trialTime(fitTiming,Footprint);
        const int fit = trial / profiles;
        int fittedLayers = leading && fit > 0 ? (std::max)(1, layers - 1) : layers;
        const int variant = trial % profiles;
        // The variants of one size share the original plateau area budget.
        // A large second draft can turn its outline before the site shrinks.
        if (variant == 0) referenceArea = -1;
        const bool accentBends = roomForDetails && variant == 0;
        const auto profile = (dryRidge || roomForDetails) && variant < (roomForDetails ? 2 : 1)
            ? detailProfile : MassifProfile::Plateau;
        const int extraWidth = broad ? static_cast<int>((h >> 8) % 14) : 0;
        const int rx = wide ? fitRadius + 6 * fit : (std::max)(minRadius, (fitRadius + extraWidth) * (4 - fit) / 4);
        const int ry = wide ? fitRadius + 6 * fit : (std::max)(minRadius, (fitRadius + static_cast<int>((h >> 16) % 4)) * (4 - fit) / 4);
        bool clear = true;
        const int w = 2 * rx + 3, rows = 2 * ry + 3;
        const uint32_t shapeSeed = basin ? (h & ~(3u << 6))
            : variant && !bankShoulder && (std::min)(rx,ry) >= 12 ? CoordHash(fit,variant,h ^ 0x4B861u) : h;
        if (contourAttempts[pass + 1] >= attemptLimit) break;
        if (!bankShoulder && !wide) {
            // Several shrink steps can clamp to the same dimensions. Each
            // failed dry probe restores its cells. Preserve the search
            // budget and skip evaluating an identical raster again.
            const auto key = std::tuple{rx, ry, fittedLayers, profile, accentBends};
            const auto end = triedVariants.begin() + distinctVariants;
            if (std::find(triedVariants.begin(), end, key) != end) continue;
            triedVariants[distinctVariants++] = key;
        }
        ++contourAttempts[pass + 1];
        triedDryCliffRidge_ |= !wide && dryRidge && profile != MassifProfile::Plateau;
        std::vector<int> distance;
        if (wide) {
            const auto& prefix = ordinaryPrefix(c.base);
            distance.resize(static_cast<size_t>(w)*rows);
            int available=0;
            for (int dy = -ry; dy <= ry; ++dy)
                for (int dx = -rx; dx <= rx; ++dx)
                    if (windowClear(prefix, c.x + dx, c.y + dy, 4) && fitCell(dx, dy) == Open
                        && RegionViewHeightLimit(c.x + dx, c.y + dy) >= c.base + 4) {
                        distance[dx + rx + 1 + (dy + ry + 1) * w] = 1;
                        ++available;
                    }
            // Every diamond in the eventual plateau must lie inside this
            // mask. A smaller mask cannot reach the existing area minimum.
            if(available<targetArea*9/10) continue;
            // Survey a continuous walkable core before drawing the cliff.
            // Every core cell carries its two-cell diamond. Growing these
            // diamonds leaves room for the walls and rules out thin links.
            const auto apron = PlateauCoreOffsets(w);
            std::vector<uint8_t> core(distance.size());
            for (int y = 3; y < rows - 3; ++y)
                for (int x = 3; x < w - 3; ++x) {
                    const int at = x + y * w;
                    core[at] = std::all_of(apron.begin(), apron.end(),
                        [&](int offset) { return distance[at + offset] != 0; });
                }
            std::vector<int> largest, component;
            for (int i = 0; i < static_cast<int>(core.size()); ++i) {
                if (!core[i]) continue;
                component.assign(1, i);
                core[i] = 0;
                for (size_t j = 0; j < component.size(); ++j)
                    for (const int next : {component[j]-w, component[j]+w, component[j]-1, component[j]+1}) {
                        if (!core[next]) continue;
                        core[next] = 0;
                        component.push_back(next);
                    }
                if (component.size() > largest.size()) largest.swap(component);
            }
            if (largest.empty()) continue;
            const int minimumArea = targetArea * 9 / 10;
            if (largest.size() < static_cast<size_t>(minimumArea)) {
                // The priority flood below can only visit this connected core.
                // Its union of diamonds bounds the final area independent of
                // every noise value. Discard provably undersized sites before
                // building the score field. The flood clears distance before use.
                int supported = 0;
                for (const int center : largest) {
                    for (const int offset : apron) {
                        int& cell = distance[center + offset];
                        if (cell == 1) { cell = 2; ++supported; }
                    }
                    if (supported >= minimumArea) break;
                }
                if (supported < minimumArea) {
                    DiagLog("PLATEAU wide rejected center=%d,%d reason=connected-room cells=%d", c.x, c.y, supported);
                    continue;
                }
            }
            // A fully reserved fitting window cannot place even its first
            // core cell. Build the seeded score field only for a real core.
            const auto scores = MassifShapeScores(rx,ry,layers,CoordHash(fit,c.x,shapeSeed),
                MassifProfile::DetailedPlateau,-1,1.0,true);
            const auto noiseOrder = [&](int a, int b) { return std::tie(scores[a], a) < std::tie(scores[b], b); };
            const auto later = [&](int a, int b) { return noiseOrder(b, a); };
            std::priority_queue<int, std::vector<int>, decltype(later)> boundary(later);
            for (const int i : largest) core[i] = 1;
            const auto offer = [&](int i) {
                if (!core[i]) return;
                core[i] = 0;
                boundary.push(i);
            };
            offer(*std::min_element(largest.begin(), largest.end(), noiseOrder));
            std::fill(distance.begin(), distance.end(), 0);
            int area = 0;
            // An added diamond can overshoot by at most twelve cells.
            const int goal = (std::min)(targetArea, plateauAreaLimit - 12);
            while (area < goal && !boundary.empty()) {
                const int at = boundary.top();
                boundary.pop();
                for (const int offset : apron) {
                    int& depth = distance[at + offset];
                    if (!depth) {
                        depth = w + rows;
                        ++area;
                    }
                }
                for (const int peer : {at-w, at+w, at-1, at+1}) offer(peer);
            }
            if (area < targetArea * 9 / 10) {
                DiagLog("PLATEAU wide rejected center=%d,%d reason=connected-room cells=%d", c.x, c.y, area);
                continue;
            }
        } else distance = PlateauFootprint(rx,ry,layers,shapeSeed,profile,accentBends,&referenceArea);
        // Survey a single lower footprint against the live land before
        // choosing upper terraces and their ramp aprons. Both now grow
        // inside that footprint. Previously an entire family of shelves
        // was computed, then its bottom was reshaped and often rejected
        // on the first blocked cell. The native rim pass below can still
        // move an available shoulder after the real upper shelves exist.
        std::vector<int> clippedShore;
        fitTiming.Begin(LiveMask);
        for (int dy = -ry; dy <= ry && clear; ++dy)
        for (int dx = -rx; dx <= rx && clear; ++dx)
        {
            const int index = dx + rx + 1 + (dy + ry + 1) * w;
            auto& depth = distance[index];
            if (!depth) continue;
            const auto cellFit = fitCell(dx,dy);
            if (cellFit == Open) continue;
            if (cellFit == ShoreLimit) {
                depth = 0;
                if (!bankShoulder && (std::min)(rx,ry) >= 12) clippedShore.push_back(index);
            }
            else { clear = false; break; }
        }
        if (!clear) { ++cramped; continue; }
        if (!clippedShore.empty()) {
            // A flat cut against the safe coast mask would trace the coast
            // at one constant distance. Only where that cut occurred, give
            // the outline room to turn back into its own landform.
            std::vector<uint8_t> toShore(distance.size(), 64);
            for (const int cell : clippedShore) toShore[cell] = 0;
            for (int y = 1; y < rows-1; ++y) for (int x = 1; x < w-1; ++x) {
                const int at = x + y*w;
                toShore[at] = (std::min)(int(toShore[at]), 1+(std::min)(toShore[at-1],toShore[at-w]));
            }
            for (int y = rows-2; y > 0; --y) for (int x = w-2; x > 0; --x) {
                const int at = x + y*w;
                toShore[at] = (std::min)(int(toShore[at]), 1+(std::min)(toShore[at+1],toShore[at+w]));
                if (!distance[at] || toShore[at] > 17) continue;
                const double clearance = inland ? 12. : 3.;
                const double setback = MapGenLandformOutline::PreferredBankGap(c.x+x-rx-1,c.y+y-ry-1,
                    2.*(std::min)(rx,ry),clearance,shapeSeed ^ 0xC511u);
                if (toShore[at] < setback-clearance) distance[at] = 0;
            }
        }
        int highestLayer = 0;
        std::vector<std::pair<MapCell*, int>> proposed;
        fitTiming.Begin(Layers);
        bool dominantBase=false;
        if (!basin && c.base+8<=kMaxTerrainLevel &&
            10*std::count_if(distance.begin(),distance.end(),[](int depth){return depth>0;})>landCells) {
            // Start with the fitted footprint, since the original radius
            // overstates a mass clipped by a reservation or a wet shore.
            std::vector<uint8_t> seen(distance.size(),0);
            std::vector<int> component;
            for (int i=0;i<static_cast<int>(distance.size()) && !dominantBase;++i) {
                if (!distance[i] || seen[i]) continue;
                component.assign(1,i);
                seen[i]=1;
                for (size_t j=0;j<component.size();++j) {
                    for (int peer : {component[j]-1,component[j]+1,component[j]-w,component[j]+w}) {
                        if (!distance[peer] || seen[peer]) continue;
                        seen[peer]=1;
                        component.push_back(peer);
                    }
                }
                dominantBase=10*component.size()>static_cast<size_t>(landCells);
            }
            if (dominantBase) fittedLayers=(std::max)(fittedLayers,(kMaxTerrainLevel-c.base)/4);
        }
        // Distance to the edge is only used to fit nested terraces and
        // pits. Compute it on the surviving footprint once the live shore
        // and the requested height tiers are known.
        if (fittedLayers > 1 || basin) MeasurePlateauDepth(distance,w,rows);
        std::vector<CellStruct> frontOpenings;
        auto elevations=PlateauElevations(distance,rx,ry,fittedLayers,c.base,h,basin,&frontOpenings,
            MassifProfile::Plateau,false,true,dominantBase);
        if (inland && !basin && fittedLayers > 1) {
            const int cut = CutNarrowTerraces(elevations, w, rows, c.base);
            if (cut) DiagLog("PLATEAU terrace-cut center=%d,%d cells=%d", c.x, c.y, cut);
        }
        for (int dy = -ry; dy <= ry; ++dy)
        for (int dx = -rx; dx <= rx; ++dx)
        {
            int level = elevations[dx + rx + 1 + (dy + ry + 1) * w];
            if (level < 0) continue;
            const int x = c.x + dx, y = c.y + dy;
            // Share the existing dry crest at its original elevation. Subsequent
            // tiers can still occupy the rest of this massif. Preserving the
            // old floor keeps its river, apron and downstream fall intact.
            const int viewLimit = mayJoinFall && IsReservedWaterfallApron(x,y)
                ? (std::min)(GetCellAt(x,y)->Level,RegionViewHeightLimit(x,y)) : RegionViewHeightLimit(x,y);
            if (level > viewLimit) {
                // Leave the lower tier in place when only the upper cliff
                // would cover the bridge. Native walls need whole 4-step rises.
                level -= 4 * ((level - viewLimit + 3) / 4);
                if (level <= c.base) continue;
            }
            MapCell* cell = GetCellAt(x, y);
            proposed.emplace_back(cell, level);
            highestLayer = (std::max)(highestLayer, (level - c.base) / 4);
        }
        if (!basin && highestLayer < layers && (!inland || highestLayer == 0)) { ++layoutRejected; continue; }
        fitTiming.Begin(WallFit);
        [[maybe_unused]] const size_t cellsBeforeWallFit=proposed.size();
        if (!RepairCliffLayout(proposed)) {
            if (wide) DiagLog("PLATEAU wide rejected center=%d,%d reason=wall", c.x, c.y);
            ++layoutRejected;
            if (basin) ++basinLayout;
            continue;
        }
        fitTiming.Begin(RimBends);
        bool widthProven=false;
        if (!surveyedHeading && !regionStageAttempt_ && !bankShoulder && !smallPlatform && !basin
            && proposed.size() >= 150) {
            surveyedHeading = true;
            // Use the actual admissible footprint. River banks, starts
            // and high shelves already constrain it. A new shoulder is
            // part of that height field before the ramp survey begins.
            using MapGenContours::Point;
            const int foot = c.base+4;
            std::set<Point> floor;
            for (const auto& [cell,height] : proposed)
                if (height >= foot) floor.emplace(CellX(cell)-c.x,CellY(cell)-c.y);
            auto bent = floor;
            const auto editable = [&](Point p, bool raise) {
                const auto [x,y] = p;
                if (std::abs(x) > rx || std::abs(y) > ry || fitCell(x,y) != Open) return false;
                const int px = c.x+x, py = c.y+y;
                const auto* cell = GetCellAt(px,py);
                if (cell->Level != c.base || IsReservedWaterfallApron(px,py)) return false;
                if (raise) return elevations[x+rx+1+(y+ry+1)*w] < 0;
                if (highestLayer == 1) return true;
                for (int yy = (std::max)(-ry,y-3); yy <= (std::min)(ry,y+3); ++yy)
                    for (int xx = (std::max)(-rx,x-3); xx <= (std::min)(rx,x+3); ++xx)
                        if (elevations[xx+rx+1+(yy+ry+1)*w] > foot) return false;
                return true;
            };
            const auto turns = MapGenContours::ShapeCliffHeadings(bent,shapeSeed,floor.size()*95/100,editable,12,24,config_.CliffWaveProfile());
            if (turns.fitted) {
                std::vector<std::pair<MapCell*,int>> draft;
                for (const auto& [cell,height] : proposed) {
                    const Point at{CellX(cell)-c.x,CellY(cell)-c.y};
                    if (height != foot || bent.count(at)) draft.emplace_back(cell,height);
                }
                for (const auto& at : bent)
                    if (!floor.count(at)) draft.emplace_back(GetCellAt(c.x+at.first,c.y+at.second),foot);
                if (RepairCliffLayout(draft) && PlateauWidthFits(draft)) {
                    proposed.swap(draft);
                    widthProven=true;
                    DiagLog("PLATEAU-HEADING center=%d,%d reaches=%d turns=%d",c.x,c.y,turns.reaches,turns.fitted);
                }
            }
        }
        fitTiming.Begin(WidthFit);
        if (proposed.size() < static_cast<size_t>(sampleArea ? PlateauArea::Minimum : 75)) continue;
        int raisedArea = 0;
        CliffCenter fittedCenter{c.x, c.y, 0};
        if (sampleArea) {
            int sumX = 0, sumY = 0, sharedFoot = 0;
            for (const auto& [cell, level] : proposed) {
                if (level <= cell->Level) {
                    if (mayJoinFall && level == c.base + 4 && level == cell->Level
                        && waterfallFloor(cell,CellX(cell),CellY(cell))) ++sharedFoot;
                    continue;
                }
                ++raisedArea;
                if (trackDryCenter) {
                    sumX += CellX(cell);
                    sumY += CellY(cell);
                }
            }
            const int floorArea = wide ? targetArea * 9 / 10
                : leading ? (std::max)(PlateauArea::Minimum, targetArea / 2) : PlateauArea::Minimum;
            // The area draw describes the footprint. Shared crest occupies
            // real space in that footprint without consuming new high ground.
            // A new massif still needs a dry body of its own.
            if (raisedArea < PlateauArea::Minimum || raisedArea + sharedFoot < floorArea
                || raisedArea > remainingAreaLimit) continue;
            if (trackDryCenter) {
                fittedCenter = {(sumX + raisedArea / 2) / raisedArea, (sumY + raisedArea / 2) / raisedArea, raisedArea};
                // The fitted area may be offset from its sampling center.
                // Keep the bank-join candidates eligible for their native fit.
                if (!leading && !bankShoulder && rowAxis(fittedCenter) >= 0) { ++rowContours; continue; }
            }
        }
        if (!reservedDryCells.empty() && std::any_of(proposed.begin(), proposed.end(), [&](const auto& item) {
            return reservedDryCells[CellX(item.first) + side * CellY(item.first)] != 0;
        })) continue;
        // Repair may extend a footing by one cell. It cannot repurpose a
        // previously reserved waterfall tile, even at a multi-tier join.
        if (mayJoinFall && std::any_of(proposed.begin(),proposed.end(),[&](const auto& item) {
            return item.second != item.first->Level && IsReservedWaterfallApron(CellX(item.first),CellY(item.first));
        })) continue;
        if (smallPlatform && (proposed.size() < 150 || proposed.size() > 400)) continue;
        if (!widthProven && !PlateauWidthFits(proposed)) {
            if (wide) DiagLog("PLATEAU wide rejected center=%d,%d reason=thin fit=%d layers=%d cells=%zu->%zu",
                c.x, c.y, fit, highestLayer, cellsBeforeWallFit, proposed.size());
            if (basin) ++basinWidth;
            continue;
        }
        // A recovery retains the original native coast. The later fusion
        // pass may still connect it to a dry contour after both are assembled.
        if (bankShoulder && !reuseWaterContacts && refittedBanks.size() < 2) {
            size_t target = 0;
            int best = 1000;
            for (size_t i = 0; i < plateauWaterContacts_.size(); ++i) {
                const auto& contact = plateauWaterContacts_[i];
                if (contact.HasRiverJunctions() || !contact.ordinaryWall.empty() || contact.waterwardArc.empty()) continue;
                const int offset = (contact.core.first - c.x) * contact.intoX + (contact.core.second - c.y) * contact.intoY;
                if (offset < -2) continue;
                const int rank = std::abs(contact.core.first - c.x) + std::abs(contact.core.second - c.y);
                if (rank < best) { best = rank; target = i; }
            }
            // An infeasible dry return on one bank should not spend both
            // full native fits before another shoreline gets a candidate.
            if (best < 1000 && refittedBanks.insert(target).second) {
                const int previousArea = inland ? bankHighGround(plateauWaterContacts_[target]) : 0;
                const PlateauTiming::Step measuredRefit(fitTiming,CoastRefit);
                if (RefitPlateauWaterContact(c, proposed, target)) {
                    if (inland) plannedHighGround += bankHighGround(plateauWaterContacts_[target]) - previousArea;
                    coast.InvalidateWetLevels();
                    for (auto& cache : levelWindows) cache.clear();
                    placed.push_back({c.x, c.y, rx, ry});
                    break;
                }
            }
        }
        fitTiming.Begin(Exits);
        std::vector<std::pair<MapCell*,int>> original;
        original.reserve(proposed.size());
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
        std::vector<RECT> landings;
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
                        if (valid && leading) landings.push_back({bx, by, bx + bw, by + bh});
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
            ++exitRejected;
            if (wide) DiagLog("PLATEAU wide rejected center=%d,%d reason=no-ramp", c.x, c.y);
            if (bankShoulder) DiagLog("PLATEAU dry return rejected for lack of exit center=%d,%d cells=%zu", c.x, c.y, proposed.size());
            if (basin) ++basinExit;
            for (const auto& saved : original) saved.first->Level=saved.second;
            continue;
        }
        if (leading) {
            // Keep the largest accepted footprint and its native ramp
            // rectangles out of every later dry or wet fit.
            reservedDryCells.resize(usable.size(), 0);
            const auto reserve = [&](int left, int top, int right, int bottom) {
                for (int y = (std::max)(0, top); y < (std::min)(side, bottom); ++y)
                    for (int x = (std::max)(0, left); x < (std::min)(side, right); ++x) {
                        auto& flag = reservedDryCells[x + side * y];
                        if (!flag) {
                            const auto* cell = GetCellAt(x, y);
                            if (!cell || IsWaterTile(cell) || IsShoreTile(cell)) continue;
                            flag = 1;
                            reservedDry.emplace_back(x, y);
                        }
                    }
            };
            for (const auto& [cell, level] : original) {
                cell->Level = level;
                const int x = CellX(cell), y = CellY(cell);
                reserve(x - 3, y - 3, x + 4, y + 4);
            }
            for (const auto& rect : landings) reserve(rect.left - 2, rect.top - 2, rect.right + 2, rect.bottom + 2);
            firstMassif = {c.x, c.y, rx, ry};
            firstCenter = fittedCenter;
            firstLayers = highestLayer;
            firstLevels = std::move(proposed);
            firstExits = std::move(exits);
            firstArea = remainingAreaLimit = raisedArea;
            firstAreaDraw = targetArea;
            firstWide = wide;
#if RMG_DEV
            // Compare the selected footprint with the packed map after
            // roads and ordinary hills have changed its surface heights.
            if (EnvFlagSet("RMG_CAPTURE_PRIMARY_PLATEAU")) {
                const auto path = outputDir_ + L"primary-plateau-" + std::to_wstring(config_.mapRngSeed)
                    + L"-" + std::to_wstring(regionStageAttempt_) + L".txt";
                std::ofstream output(path.c_str());
                output << size_.mapWidth << ' ' << size_.mapHeight << ' ' << baseLevel_ << ' ' << c.base << '\n';
                for (const auto& [cell, level] : firstLevels)
                    if (level > cell->Level) output << CellX(cell) << ' ' << CellY(cell) << ' ' << level << '\n';
            }
#endif
            if (wide) DiagLog("PLATEAU wide accepted center=%d,%d area=%d layers=%d", c.x, c.y, raisedArea, highestLayer);
            generatedNetworks_ += (shapeSeed >> 6) % 4 != 0;
            DiagLog("PLATEAU first=(%d,%d) target-area=%d area=%d reserved=%zu", c.x, c.y,
                targetArea, firstArea, reservedDry.size());
            break;
        }
        plannedCliffExits_.insert(plannedCliffExits_.end(), exits.begin(), exits.end());
        int left = side, right = -1, top = side, bottom = -1;
        int sharedFallFloor = 0;
        for (const auto& saved : original)
        {
            raised += (saved.first->Level - saved.second) / 4;
            if (islandDensity && saved.first->Level != saved.second) {
                const int id = SourceIslandAt({CellX(saved.first),CellY(saved.first)},0);
                const auto found = islandBudgets.find(id);
                if (found != islandBudgets.end()) found->second.high += highGroundChange(saved.second, saved.first->Level);
            }
            if (inland) plannedHighGround += highGroundChange(saved.second, saved.first->Level);
            if (!ordinaryPlateauCells_.empty() && saved.first->Level == saved.second + 4)
                ordinaryPlateauCells_[CellX(saved.first) + side * CellY(saved.first)] = 1;
            const int x = CellX(saved.first), y = CellY(saved.first);
            if (saved.first->Level == saved.second) {
                sharedFallFloor += mayJoinFall && saved.second == c.base+4 && waterfallFloor(saved.first,x,y);
                continue;
            }
            if (coveragePass) newlyRaised[y * rowWords + x / 64] |= uint64_t{1} << (x % 64);
            left = (std::min)(left, x);
            right = (std::max)(right, x);
            top = (std::min)(top, y);
            bottom = (std::max)(bottom, y);
            if (IsWaterTile(saved.first) || IsShoreTile(saved.first)) coast.InvalidateWetLevels();
        }
        if (left <= right) {
            const int first = (std::max)(0, left - 2), last = (std::min)(side - 1, right + 2);
            for (auto& cache : levelWindows) if (!cache.empty())
                for (int y = (std::max)(0, top - 2); y <= (std::min)(side - 1, bottom + 2); ++y)
                    std::fill_n(cache.begin() + first + side * y, last - first + 1, int8_t{-1});
        }
        if (sharedFallFloor)
            DiagLog("PLATEAU waterfall-join center=%d,%d level=%d shared=%d",c.x,c.y,c.base+4,sharedFallFloor);
        DiagLog("PLATEAU shape=(%d,%d) layers=%d bounds=%dx%d area=%zu area-draw=%d", c.x, c.y,
                highestLayer, 2 * rx + 1, 2 * ry + 1, proposed.size(), targetArea);
        bool hasPit = basin;
        for (const auto& saved : original) if (saved.first->Level <= c.base) hasPit = true;
        if (hasPit) ++generatedBasins_;
        if (!basin && ((shapeSeed >> 6) % 4) != 0) ++generatedNetworks_;
        if (smallPlatform) {
            ++smallPlaced;
            DiagLog("PLATEAU small=(%d,%d) cells=%zu exits=%zu", c.x, c.y, proposed.size(), exits.size());
        } else ++tierPlaced[layers];
        placed.push_back(Massif{ c.x, c.y, rx, ry });
        if (trackDryCenter) dryCliffCenters.push_back(fittedCenter);
        break;
        }
    }
    DiagLog("PLATEAU blocks=%d target=%d terraces=%d raised=%d",
            static_cast<int>(placed.size()), want, terraces, raised);
    DiagLog("PLATEAU dry-target=%d area-limit=%d small=%d/%d", dryQuota, plateauAreaLimit, smallPlaced, smallQuota);
    if (areaCoverage) {
        DiagLog("PLATEAU high-ground=%d target-area=%d land=%d", plannedHighGround, highGroundTarget, landCells);
        DiagLog("PLATEAU spacing shifted-sites=%d row-contours=%d", shiftedSites, rowContours);
    }
    DiagLog("PLATEAU variety networks=%d basins=%d rejects=%d/%d/%d",
            generatedNetworks_, generatedBasins_, basinWidth, basinLayout, basinExit);
    DiagLog("PLATEAU fit-rejections space=%d layout=%d exits=%d",cramped,layoutRejected,exitRejected);
    // Compose both height plans before shaping the shared rim or planning
    // roads. Cells already raised by the ordinary plateau are part of the
    // same crest and need no separate inland return.
    PrepareWetCliffHandoff();
    for (const auto& contact : plateauWaterContacts_) for (const auto& [x,y] : contact.dryGrade) {
        auto* cell = GetCellAt(x,y);
        if (!cell || (!IsPlaceholderTile(cell) && !IsGreenGroundTile(cell)) || cell->Level != contact.datum
            || IsPendingPlateauWaterFootprint(x,y)) continue;
        cell->IsoTileTypeIndex = clearTileIndex_;
        cell->Level = contact.datum+4;
    }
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
namespace {
    template<class HasCell>
    std::vector<uint32_t> CoastalPrefixCounts(int side, HasCell hasCell)
    {
        // The extra row and column hold the zero-area prefixes. A square
        // neighbourhood can then be counted with four reads, including at
        // the map edge. Cells outside the map diamond contribute nothing.
        const size_t stride = static_cast<size_t>(side) + 1;
        std::vector<uint32_t> counts(stride * stride);
        for (int y = 0; y < side; ++y) {
            uint32_t row = 0;
            for (int x = 0; x < side; ++x) {
                row += hasCell(x, y);
                counts[x + 1 + (y + 1) * stride] = row + counts[x + 1 + y * stride];
            }
        }
        return counts;
    }
}

RandomMapGenerator::CoastalCliffSurvey::CoastalCliffSurvey(const RandomMapGenerator& map)
    : map_(map), previous_(map.coastalCliffSurvey_)
{
    map_.coastalCliffSurvey_ = this;
}

RandomMapGenerator::CoastalCliffSurvey::~CoastalCliffSurvey()
{
    map_.coastalCliffSurvey_ = previous_;
}

bool RandomMapGenerator::CoastalCliffSurvey::AnyInWindow(const Counts& counts, int x, int y, int radius) const
{
    const int side = map_.size_.workSide;
    const size_t stride = static_cast<size_t>(side) + 1;
    const int left = std::clamp(x - radius, 0, side), right = std::clamp(x + radius + 1, 0, side);
    const int top = std::clamp(y - radius, 0, side), bottom = std::clamp(y + radius + 1, 0, side);
    return counts[right + bottom * stride] - counts[left + bottom * stride]
        > counts[right + top * stride] - counts[left + top * stride];
}

int RandomMapGenerator::CoastalCliffSurvey::MinimumWetLevel(int x, int y, int radius)
{
    if (!wetLevels_) {
        wetLevels_.emplace();
        const int side = map_.size_.workSide;
        std::array<bool, kMaxTerrainLevel> present{};
        std::vector<uint8_t> levels(static_cast<size_t>(side) * side, kMaxTerrainLevel);
        CellIterator cells;
        cells.Reset(map_.cellSlots_, map_.size_.mapWidth, map_.slotStride_);
        while (const auto* cell = cells.Next()) {
            if (static_cast<unsigned>(cell->Level) >= kMaxTerrainLevel
                || (!map_.IsWaterTile(cell) && !map_.IsShoreTile(cell))) continue;
            levels[CellX(cell) + static_cast<size_t>(side) * CellY(cell)] = cell->Level;
            present[cell->Level] = true;
        }
        // Most layouts have only one or two wet planes. Allocate a count
        // grid only for the heights that can lower the dry terrain limit.
        for (int level = 0; level < kMaxTerrainLevel; ++level) if (present[level]) {
            wetLevels_->emplace_back(level, CoastalPrefixCounts(side, [&](int xx, int yy) {
                return levels[xx + static_cast<size_t>(side) * yy] == level;
            }));
        }
    }
    for (const auto& entry : *wetLevels_)
        if (AnyInWindow(entry.second, x, y, radius)) return entry.first;
    return kMaxTerrainLevel;
}

int RandomMapGenerator::CoastalCliffSurvey::WetLevelLimit(int x, int y)
{
    // Contour candidates frequently overlap. Reuse the clearance radius
    // and the wet-plane answer at this cell while this dry survey is live.
    // The caller resolves live reservations before entering this cache.
    const int side = map_.size_.workSide;
    if (x < 0 || y < 0 || x >= side || y >= side)
        return MinimumWetLevel(x, y, map_.CoastalCliffClearance(x, y));
    if (wetLimits_.empty()) wetLimits_.assign(static_cast<size_t>(side) * side, -1);
    auto& limit = wetLimits_[x + side * y];
    if (limit < 0) limit = static_cast<int8_t>(MinimumWetLevel(x, y, map_.CoastalCliffClearance(x, y)));
    return limit;
}

bool RandomMapGenerator::CoastalCliffSurvey::HasFallNearby(int x, int y, int radius)
{
    if (!fallingWater_) {
        const auto& marks = map_.decorativeTerrain_;
        fallingWater_.emplace();
        if (std::any_of(marks.begin(), marks.end(), [](uint8_t mark) { return (mark & 8) != 0; })) {
            const int side = map_.size_.workSide;
            *fallingWater_ = CoastalPrefixCounts(side, [&](int xx, int yy) {
                return (marks[xx + static_cast<size_t>(side) * yy] & 8) != 0;
            });
        }
    }
    return !fallingWater_->empty() && AnyInWindow(*fallingWater_, x, y, radius);
}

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
    if (coastalCliffSurvey_) {
        if (coastalCliffSurvey_->HasFallNearby(x, y, 12)) return 3;
    } else if (!decorativeTerrain_.empty()) {
        for (int dy = -12; dy <= 12; ++dy) for (int dx = -12; dx <= 12; ++dx) {
            const int xx = x + dx, yy = y + dy;
            if (xx < 0 || yy < 0 || xx >= size_.workSide || yy >= size_.workSide) continue;
            if (decorativeTerrain_[xx + size_.workSide * yy] & 8) return 3;
        }
    }
    // The twelve-cell inland setback consumes most of a small primary
    // island. Keep the ordinary two-cell wall apron plus one cell of
    // clearance on its low ground. This is only a candidate height limit:
    // reserved player/bridge/waterfall cells, full native cliff and ramp
    // footprints, and the whole-map connection audit remain mandatory.
    if (UsesIslandWaterLayout(config_.landType) && SourceIslandAt({x,y},0)) return 3;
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

int RandomMapGenerator::RegionViewHeightLimit(int x, int y) const
{
    const auto& limits = beforeRegions_.viewHeightLimits;
    const int side = size_.workSide;
    if (static_cast<unsigned>(x) >= static_cast<unsigned>(side)
        || static_cast<unsigned>(y) >= static_cast<unsigned>(side)) return kMaxTerrainLevel;
    const size_t at = x + side * y;
    const int earlier = limits.empty() ? kMaxTerrainLevel : limits[at];
    const auto* bridgeLimits = activeBridgeViewHeightLimits_;
    if (!bridgeLimits || bridgeLimits->empty()) return earlier;
    return (std::min)(earlier,static_cast<int>((*bridgeLimits)[at]));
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
    int limit = RegionViewHeightLimit(x, y);
    const int reservedDatum = PlateauWaterContactDatumLimit(x, y);
    if (reservedDatum < kMaxTerrainLevel) return (std::min)(limit, reservedDatum);
    if (coastalCliffSurvey_) return (std::min)(limit, coastalCliffSurvey_->WetLevelLimit(x, y));
    const int radius = CoastalCliffClearance(x, y);
    for (int dy = -radius; dy <= radius; ++dy)
    for (int dx = -radius; dx <= radius; ++dx)
    {
        const MapCell* n = GetCellAt(x + dx, y + dy);
        if (n && (IsWaterTile(n) || IsShoreTile(n)))
            limit = (std::min)(limit, n->Level);
    }
    return limit;
}

void RandomMapGenerator::TrimUnwallableCliffRim(const std::vector<MapCell*>* window)
{
    if (cellSlots_ == nullptr || EnvFlagSet("RMG_NOPLATEAU"))
        return;

    const int cliffBase = shoreTileIndex_;
    const int rampBase = cliffRampsIndex_;
    CoastalCliffSurvey coast(*this);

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
                // A view ceiling can fall between two native cliff grades.
                // Keep a whole grade so trimming cannot introduce a ledge
                // that the wall fitter has no tile for.
                int level = coastLimit;
                if (coastLimit == RegionViewHeightLimit(x, y))
                    level = (std::max)(0, cell->Level - 4 * ((cell->Level - coastLimit + 3) / 4));
                lower.emplace_back(cell, level);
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
    const auto localGain = [&](int x,int y) {
        return config_.CliffWaveProfile().Sample(.5+ShapeNoise(x,y,20,config_.mapRngSeed ^ 0xD81BFu)/256.);
    };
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
        if (IsPendingPlateauWaterFootprint(x,y) || IsReservedTerrainCorridor(x,y)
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
    const bool shapedLakeApproach = broadLake_ && protectPavedHighwayShoulders_;
    const auto flatLakeRoad = [&](const MapCell* cell, int low) {
        // A flat engineered road is a fixed part of the lower plane. The
        // wall can recess into its upper shelf while the road stays intact.
        return shapedLakeApproach && cell->Level == low && !cell->SlopeIndex
            && IsPavedRoadTile(cell);
    };
    const auto trace=[&](const std::vector<int8_t>* staged=nullptr,int left=0,int top=0,int right=0,int bottom=0) {
        std::vector<Edge> edges;
        std::map<std::pair<int,int>,std::vector<int>> starts;
        const auto level=[&](const MapCell* c){const int id=CellX(c)+side*CellY(c);return staged && (*staged)[id]>=0?int((*staged)[id]):int(c->Level);};
        const auto collect=[&](const MapCell* c) {
            if(!c || level(c)<4 || !IsPlaceholderTile(c) || c->SlopeIndex || IsWaterTile(c))return;
            const int x=CellX(c),y=CellY(c),high=level(c);
            for(int d=0;d<4;++d) {
                const auto* n=GetCellAt(x+dx[d],y+dy[d]);
                if(!n || level(n)!=high-4 || IsWaterTile(n)
                    || (!IsPlaceholderTile(n) && !flatLakeRoad(n,high-4))) continue;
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
    const auto bendScore = [](const std::vector<std::vector<Edge>>& chains, int high) {
        double total = 0;
        int windows = 0;
        for (const auto& chain : chains) {
            if (chain.empty() || chain.front().high != high) continue;
            for (size_t i = 0; i + 10 <= chain.size(); ++i) {
                const auto& a = chain[i];
                const auto& b = chain[i + 9];
                const double dx = b.ex - a.x, dy = b.ey - a.y;
                const double chord = std::hypot(dx, dy);
                if (chord < 1.0) continue;
                double retreat = 0, side = 0;
                for (size_t j = i + 1; j < i + 9; ++j) {
                    const auto& p = chain[j];
                    retreat += (std::max)(0.0, -(dx * (p.ex - p.x) + dy * (p.ey - p.y)) / chord);
                    const double offset = ((p.x - a.x) * dy - (p.y - a.y) * dx) / chord;
                    side = (std::max)(side, std::abs(offset));
                }
                total += side + .65 * retreat;
                ++windows;
            }
        }
        return total / (std::max)(1, windows);
    };
    struct CoreGraph {
        std::vector<uint8_t> mask;
        std::vector<int> owner;
        int count = 0;
    };
    std::map<std::pair<int,int>,CoreGraph> coreGraphs;
    const auto liveLevel = [](const MapCell* cell) { return cell->Level; };
    const auto coreAt = [&](int x, int y, int plane, int radius, const auto& levelOf) {
        const auto* center = GetCellAt(x,y);
        if (!center || levelOf(center) != plane) return false;
        for (int dy = -radius; dy <= radius; ++dy) for (int dx = -radius; dx <= radius; ++dx) {
            if (radius == 1 && std::abs(dx) + std::abs(dy) > 1) continue;
            const auto* neighbor = GetCellAt(x+dx,y+dy);
            if (!neighbor || levelOf(neighbor) != plane) return false;
        }
        return true;
    };
    const auto coreGraph = [&](int plane, int radius) -> CoreGraph& {
        auto [entry, inserted] = coreGraphs.try_emplace({plane,radius});
        auto& graph = entry->second;
        if (!inserted) return graph;
        graph.mask.resize(static_cast<size_t>(side) * side);
        CellIterator it;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while (const auto* cell = it.Next()) {
            const int x = CellX(cell), y = CellY(cell);
            graph.mask[x+side*y] = coreAt(x,y,plane,radius,liveLevel);
        }
        return graph;
    };
    const auto labelCoreGraph = [&](CoreGraph& graph) {
        if (!graph.owner.empty()) return;
        graph.owner.assign(graph.mask.size(),-1);
        graph.count = 0;
        std::vector<int> queue;
        for (int seed = 0; seed < static_cast<int>(graph.mask.size()); ++seed) {
            if (!graph.mask[seed] || graph.owner[seed] >= 0) continue;
            queue.assign(1,seed);
            graph.owner[seed] = graph.count;
            for (size_t i = 0; i < queue.size(); ++i) for (int delta : {1,-1,side,-side}) {
                const int peer = queue[i] + delta;
                if (peer < 0 || peer >= side*side || !graph.mask[peer] || graph.owner[peer] >= 0) continue;
                graph.owner[peer] = graph.count;
                queue.push_back(peer);
            }
            ++graph.count;
        }
    };
    const auto commitContour = [&](const std::vector<std::pair<MapCell*,int>>& proposal) {
        int left = side, top = side, right = -1, bottom = -1;
        for (const auto& [cell, level] : proposal) {
            if (cell->Level == level) continue;
            const int x = CellX(cell), y = CellY(cell);
            left = (std::min)(left,x);
            right = (std::max)(right,x);
            top = (std::min)(top,y);
            bottom = (std::max)(bottom,y);
            cell->Level = level;
        }
        // A core cell reads at most its radius around its center. Publish
        // the accepted grades together and refresh only the dependent mask.
        // Label the full graph later if a local proof needs an outside route.
        for (auto& [key, graph] : coreGraphs) {
            const auto [plane, radius] = key;
            bool changed = false;
            for (int y = (std::max)(0,top-radius); y <= (std::min)(side-1,bottom+radius); ++y)
                for (int x = (std::max)(0,left-radius); x <= (std::min)(side-1,right+radius); ++x) {
                    auto& slot = graph.mask[x+side*y];
                    const bool updated = coreAt(x,y,plane,radius,liveLevel);
                    changed |= slot != updated;
                    slot = updated;
                }
            if (changed) graph.owner.clear();
        }
    };
    const auto keepsLocalCoreConnections = [&](const std::vector<uint8_t>& before,
        const std::vector<std::pair<int, uint8_t>>& edits) {
        if (edits.empty()) return true;
        int left = side, right = 0, top = side, bottom = 0;
        for (const auto& edit : edits) {
            const int x = edit.first % side, y = edit.first / side;
            left = (std::min)(left, x);
            right = (std::max)(right, x);
            top = (std::min)(top, y);
            bottom = (std::max)(bottom, y);
        }
        constexpr int Context = 4;
        left = (std::max)(0, left - Context);
        top = (std::max)(0, top - Context);
        right = (std::min)(side - 1, right + Context);
        bottom = (std::min)(side - 1, bottom + Context);
        const int stride = right - left + 3;
        const auto slot = [&](int x, int y) { return x - left + 1 + stride * (y - top + 1); };
        // The empty one-cell border keeps flood steps within the grid. The
        // two bits record membership of the original and revised core.
        std::vector<uint8_t> core(static_cast<size_t>(stride) * (bottom - top + 3));
        for (int y = top; y <= bottom; ++y) for (int x = left; x <= right; ++x)
            if (before[x + side * y]) core[slot(x,y)] = 3;
        for (const auto& [id, inside] : edits) {
            auto& cell = core[slot(id % side, id / side)];
            cell = static_cast<uint8_t>((cell & 1) | (inside << 1));
        }
        std::vector<int> queue;
        const auto label = [&](int membership) {
            std::vector<int> labels(core.size());
            int component = 0;
            for (int at = 0; at < static_cast<int>(core.size()); ++at) {
                if (!(core[at] & membership) || labels[at]) continue;
                labels[at] = ++component;
                queue.assign(1, at);
                for (size_t i = 0; i < queue.size(); ++i) for (int delta : {1, -1, stride, -stride}) {
                    const int next = queue[i] + delta;
                    if (!(core[next] & membership) || labels[next]) continue;
                    labels[next] = component;
                    queue.push_back(next);
                }
            }
            return std::make_pair(std::move(labels), component);
        };
        const auto old = label(1), revised = label(2);
        std::vector<int> retained(old.second + 1);
        std::vector<uint8_t> anchored(revised.second + 1);
        for (size_t at = 0; at < core.size(); ++at) if (core[at] == 3) {
            auto& connection = retained[old.first[at]];
            const int next = revised.first[at];
            if (connection && connection != next) return false;
            connection = next;
            anchored[next] = 1;
        }
        // Every surviving path through the window can still join its old
        // exits, and every new core reaches an old cell. If either needs an
        // exterior detour, the caller can still prove it on the whole map.
        return std::all_of(anchored.begin() + 1, anchored.end(), [](uint8_t found) { return found != 0; });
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
    constexpr int BroadBend = 4;
    std::vector<int8_t> levels(static_cast<size_t>(side) * side, -1);
    std::vector<uint32_t> visited(levels.size()), targets(levels.size());
    uint32_t visit = 0;
    const auto apply=[&](std::vector<std::pair<MapCell*,int>>& proposed,int high,int style=2,const std::vector<MapGenContours::Point>* boundary=nullptr) {
        ContourTimer timer(contourTimes,contourCalls,profile);
        if(proposed.empty() || !triedRaw.insert(proposalKey(proposed)).second)return false;
        // Reject fixed/occupied raw cells before invoking the art solver.
        for(const auto&p:proposed)if(p.first->Level!=p.second) {
            const int x=CellX(p.first),y=CellY(p.first);
            if(!IsPlaceholderTile(p.first) || protectedCells[x+side*y] || shapedContours[x+side*y]
                || CoastalCliffLevelLimit(x,y)<p.second)return false;
            for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx) {
                const auto*n=GetCellAt(x+xx,y+yy);
                if (n && flatLakeRoad(n,high-4)) continue;
                if(!n || !IsPlaceholderTile(n) || IsWaterTile(n) || IsRampArtCell(n) || n->SlopeIndex
                    || n->OverlayTypeIndex>=0 || (n->AltFlags&AltCellFlags_ContainsBuilding)
                    || (n->Level!=high && n->Level!=high-4))return false;
            }
        }
        if(++phaseAttempts[contourPhase]>phaseBudget[contourPhase])return false;
        if(!RepairCliffLayout(proposed) || !triedRepaired.insert(proposalKey(proposed)).second)return false;
        timer.next(2);
        // The same scratch grid serves every draft. Restore the cells that
        // were staged even when a later footprint or route check rejects it.
        struct HeightDraft {
            std::vector<int8_t>& heights;
            std::vector<int> cells;
            ~HeightDraft() { for (int at : cells) heights[at] = -1; }
        } heightDraft{levels};
        int edits=0;
        for(const auto&p:proposed) {
            const int x=CellX(p.first),y=CellY(p.first);
            if((p.second!=high && p.second!=high-4) || protectedCells[x+side*y] || shapedContours[x+side*y])return false;
            if(p.second==p.first->Level)continue;
            if(!IsPlaceholderTile(p.first) || CoastalCliffLevelLimit(x,y)<p.second)return false;
            for(int yy=-2;yy<=2;++yy)for(int xx=-2;xx<=2;++xx) {
                const auto*n=GetCellAt(x+xx,y+yy);
                if (n && flatLakeRoad(n,high-4)) continue;
                if(!n || !IsPlaceholderTile(n) || IsWaterTile(n) || IsRampArtCell(n) || n->SlopeIndex
                    || n->OverlayTypeIndex>=0 || (n->AltFlags&AltCellFlags_ContainsBuilding)
                    || (n->Level!=high && n->Level!=high-4))return false;
            }
            const int at = x + side * y;
            levels[at] = static_cast<int8_t>(p.second);
            heightDraft.cells.push_back(at);
            ++edits;
        }
        if(edits<3)return false;
        int left=side,top=side,right=0,bottom=0;
        for(const auto& p:proposed){left=(std::min)(left,CellX(p.first));top=(std::min)(top,CellY(p.first));right=(std::max)(right,CellX(p.first));bottom=(std::max)(bottom,CellY(p.first));}
        left=(std::max)(0,left-12);top=(std::max)(0,top-12);right=(std::min)(side-1,right+12);bottom=(std::min)(side-1,bottom+12);
        const auto priorChains=trace(nullptr,left,top,right,bottom),nextChains=trace(&levels,left,top,right,bottom);
        const int before=repeated(priorChains),after=repeated(nextChains);
        if(after>before+(style==BroadBend?2:0) || (style==1 && after>=before))return false;
        if(style==BroadBend && bendScore(nextChains,high)<bendScore(priorChains,high)+.10)return false;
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
        const auto component=[&](const std::vector<MapCell*>& seeds,int level,bool reachOnly = false) {
            std::vector<MapCell*> queue;if(seeds.empty())return queue;
            ++visit;
            const auto index = [side](const MapCell* c) { return CellX(c) + side * CellY(c); };
            int outstanding = 0;
            if (reachOnly) for (const auto* seed : seeds) {
                auto& target = targets[index(seed)];
                if (target == visit) continue;
                target = visit;
                ++outstanding;
            }
            const auto add = [&](MapCell* cell) {
                const int at = index(cell);
                if (visited[at] == visit) return;
                visited[at] = visit;
                if (reachOnly && targets[at] == visit) --outstanding;
                queue.push_back(cell);
            };
            add(seeds.front());
            // The low floor only needs to join the edited shoulders. Stop
            // once those exits meet instead of traversing the whole lowland.
            for (size_t i = 0; i < queue.size() && (!reachOnly || outstanding); ++i) for (int d = 0; d < 4; ++d) {
                auto*n=GetCellAt(CellX(queue[i])+dx[d],CellY(queue[i])+dy[d]);
                if(!n || updated(n)!=level || IsWaterTile(n) || IsShoreTile(n))continue;
                add(n);
            }
            for(const auto*n:seeds)if(visited[index(n)]!=visit){queue.clear();break;}
            return queue;
        };
        const auto highCells=component(highNeighbors,high);if(highCells.empty())return false;
        int owner=-1;
        for(const auto* c:highCells) {
            const int id=CellX(c)+side*CellY(c);if(originalLevel[id]!=high || originalPart[id]<0)continue;
            if(owner>=0 && owner!=originalPart[id])return false;owner=originalPart[id];
        }
        if(owner<0 || std::abs(static_cast<int>(highCells.size())-originalArea[owner])*100>originalArea[owner]*15)return false;
        const auto lowCells=component(lowNeighbors,high-4,true);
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
            auto& original=coreGraph(plane,radius);
            std::set<int> changed;
            for(const auto&p:proposed)if(p.first->Level!=p.second) {
                const int x=CellX(p.first),y=CellY(p.first);
                for(int yy=-radius;yy<=radius;++yy)for(int xx=-radius;xx<=radius;++xx)
                    if(GetCellAt(x+xx,y+yy))changed.insert(x+xx+side*(y+yy));
            }
            std::vector<std::pair<int, uint8_t>> coreEdits;
            for(int id:changed) {
                const bool inside = coreAt(id%side,id/side,plane,radius,updated);
                if (inside != (original.mask[id] != 0)) coreEdits.emplace_back(id, static_cast<uint8_t>(inside));
            }
            if (keepsLocalCoreConnections(original.mask, coreEdits)) continue;
            labelCoreGraph(original);
            auto mask = original.mask;
            for (const auto& [id, inside] : coreEdits) mask[id] = inside;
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
        commitContour(proposed);
        triedRaw.clear();triedRepaired.clear();return true;
    };
    // Put the large shapes down before the smaller corner edits reserve
    // their footprints. Each site is taken from the actual elevation rim.
    struct BendSite {
        Edge anchor;
        double tx, ty, weakness;
        int owner;
        uint32_t rank;
    };
    std::vector<BendSite> sites;
    std::vector<int> remaining(originalArea.size(), 0);
    for (const auto& chain : trace()) {
        for (size_t i = 5; i + 5 < chain.size(); i += 3) {
            const auto& anchor = chain[i];
            const int owner = originalPart[anchor.cx + side * anchor.cy];
            if (owner < 0 || originalArea[owner] < 130) continue;
            const auto& first = chain[i - 5];
            const auto& last = chain[i + 5];
            const double dx = last.ex - first.x, dy = last.ey - first.y;
            const double length = std::hypot(dx, dy);
            if (length < 6.0) continue;
            const double offset = std::abs((anchor.x - first.x) * dy - (anchor.y - first.y) * dx) / length;
            sites.push_back({anchor, dx / length, dy / length, offset, owner,
                CoordHash(anchor.cx, anchor.cy, salt)});
            // Several overlapping candidate sites can share one slot.
            ++remaining[owner];
        }
    }
    for (auto& count : remaining) count = (count + 4) / 5;
    std::sort(sites.begin(), sites.end(), [&](const BendSite& a, const BendSite& b) {
        return std::make_tuple(originalArea[a.owner] < 400, static_cast<int>(a.weakness * 2), a.rank, a.anchor.x, a.anchor.y)
            < std::make_tuple(originalArea[b.owner] < 400, static_cast<int>(b.weakness * 2), b.rank, b.anchor.x, b.anchor.y);
    });
    std::vector<CellStruct> changed;
    int edits = 0;
    for (const auto& site : sites) {
        if (!remaining[site.owner] || phaseAttempts[0] >= phaseBudget[0] / 2) continue;
        const double gain = localGain(site.anchor.x,site.anchor.y);
        const int grainPeriod=MapGenControls::TerrainWavePeriod(5,gain);
        if (!MapGenLandformOutline::WaveSite(site.rank,gain)) continue;
        const auto& a = site.anchor;
        const int cx = a.cx, cy = a.cy;
        if (std::any_of(changed.begin(), changed.end(), [&](const CellStruct& point) {
            return std::hypot(point.X - cx, point.Y - cy) < 14;
        })) continue;
        const auto* edge = GetCellAt(cx, cy);
        const auto* outside = GetCellAt(cx + a.ey - a.y, cy + a.x - a.ex);
        if (!edge || !outside || edge->Level != a.high || outside->Level != a.high - 4) continue;
        const double span = std::sqrt(static_cast<double>(originalArea[site.owner]));
        const double room = std::clamp((span-18.0)/24.0,0.0,1.0);
        const double mouth = std::clamp(2.45+span*.061+room*.18*((site.rank>>18)%7),3.15,5.8);
        const double depth = gain * std::clamp(4.10+span*.149+room*.65*((site.rank>>25)%7),6.0,15.0);
        if (depth < 2.) continue;
        for (int trial = 0; trial < 5; ++trial) {
            const uint32_t rank = CoordHash(trial, site.owner, site.rank);
            const bool extend = (trial + (site.rank & 1)) % 2 != 0;
            const double direction = extend ? -1 : 1;
            const int target = a.high - (extend ? 0 : 4);
            const double scale = 1 - .10 * (trial / 2);
            const MapGenLandformOutline::Bend bend(depth * scale, mouth * (1 - .045 * trial), rank,gain);
            const double ox = (a.x + a.ex) * .5, oy = (a.y + a.ey) * .5;
            const int bound = static_cast<int>(std::ceil(bend.Extent()+1.0));
            std::vector<std::pair<MapCell*, int>> proposed;
            bool safe = true;
            for (int y = cy - bound; y <= cy + bound && safe; ++y)
            for (int x = cx - bound; x <= cx + bound; ++x) {
                const double dx = x + .5 - ox, dy = y + .5 - oy;
                const double u = dx * site.tx + dy * site.ty;
                const double v = (-dx * site.ty + dy * site.tx) * direction;
                if (v < -2 || v > depth + 1) continue;
                const double grain = .48 * gain * ShapeNoise(x, y, grainPeriod, rank) / 128.0;
                if (bend.Distance(u, v) + grain > 0) continue;
                auto* cell = GetCellAt(x, y);
                if (!cell || (cell->Level != a.high && cell->Level != a.high - 4)) { safe = false; break; }
                if (cell->Level != target) proposed.emplace_back(cell, target);
            }
            const int size = static_cast<int>(proposed.size());
            if (!safe || size < 9 || size * 100 > originalArea[site.owner] * 15
                || !apply(proposed, a.high, BroadBend)) continue;
            --remaining[site.owner];
            edits += static_cast<int>(proposed.size());
            changed.push_back({static_cast<int16_t>(cx), static_cast<int16_t>(cy)});
            for (const auto& edit : proposed) {
                const int x = CellX(edit.first), y = CellY(edit.first);
                for (int yy = y - 1; yy <= y + 1; ++yy)
                    for (int xx = x - 1; xx <= x + 1; ++xx)
                        shapedContours[xx + side * yy] = 1;
            }
            break;
        }
    }
    // Blend the small runs into the new silhouette without recutting it.
    // The rasterizer can leave an eight/ten-cell straight edge even when the
    // original skeleton was curved. Repair that elevation contour before art
    // selection, trying both sides rather than splitting a two-cell tile.
    int straightChanges=0;
    const auto bendTerraces = [&](const Edge& edge,int runLength,double gain,uint32_t rank) {
        std::vector<std::pair<MapCell*,int>> proposed;
        if (runLength < 14 || edge.high + 4 > kMaxTerrainLevel) return proposed;
        const int alongX = edge.ex-edge.x, alongY = edge.ey-edge.y;
        const auto cellAt = [&](int station,int offset) {
            return GetCellAt(edge.cx+alongX*station+alongY*offset,edge.cy+alongY*station-alongX*offset);
        };
        // Nearby tiers can each be too narrow for the ordinary independent
        // bend. Move their crests together so the middle shelf keeps its
        // width and can still hold its two complete native cliff faces.
        const int width = (std::min)(runLength-2,10+static_cast<int>(rank%5));
        const int middle = (runLength-width)/2;
        int shelf = 1;
        for (; shelf <= 4; ++shelf) {
            const auto* cell = cellAt(middle,-shelf);
            if (!cell || cell->Level != edge.high) break;
        }
        const auto* upper = cellAt(middle,-shelf);
        if (shelf < 2 || shelf > 4 || !upper || upper->Level != edge.high+4) return proposed;
        const auto baseHeight = [&](int offset) {
            return offset > 0 ? edge.high-4 : offset <= -shelf ? edge.high+4 : edge.high;
        };
        const int reach = std::clamp(static_cast<int>(std::lround((2+int((rank>>8)%2))*gain)),1,3);
        const MapGenLandformOutline::BankProfile profile(rank,gain);
        const int preferredSide = rank&1u ? 1 : -1;
        for (int sign : {preferredSide,-preferredSide}) {
            proposed.clear();
            int previous = 0;
            bool clear = true;
            for (int u = 0; u < width && clear; ++u) {
                const int ideal = static_cast<int>(std::lround(reach*profile.At((u+.5)/width)));
                // Move by at most one cell between stations so diagonal
                // neighbors on the outer planes cannot touch across the shelf.
                previous = (std::min)(width-u-1,std::clamp(ideal,(std::max)(0,previous-1),previous+1));
                for (int v = -shelf-reach; v <= reach; ++v) {
                    auto* cell = cellAt(middle+u,v);
                    if (!cell || !IsPlaceholderTile(cell) || cell->SlopeIndex || cell->OverlayTypeIndex >= 0
                        || (cell->AltFlags & AltCellFlags_ContainsBuilding) || cell->Level != baseHeight(v)) {
                        clear = false;
                        break;
                    }
                    const int next = baseHeight(v-sign*previous);
                    if (next == cell->Level) continue;
                    const int x = CellX(cell), y = CellY(cell), at = x+side*y;
                    if (protectedCells[at] || shapedContours[at] || next > CoastalCliffLevelLimit(x,y)) {
                        clear = false;
                        break;
                    }
                    proposed.emplace_back(cell,next);
                }
            }
            if (clear && !proposed.empty() && CliffLayoutFits(proposed,config_.connectivity >= 50)) return proposed;
        }
        proposed.clear();
        return proposed;
    };
    const auto markStraightEdit = [&](const auto& proposed) {
        for (const auto& edit : proposed) {
            const int x=CellX(edit.first),y=CellY(edit.first);
            for (int yy=(std::max)(0,y-2); yy<=(std::min)(side-1,y+2); ++yy)
                for (int xx=(std::max)(0,x-2); xx<=(std::min)(side-1,x+2); ++xx)
                    shapedContours[xx+side*yy]=1;
        }
        ++straightChanges;
        edits+=static_cast<int>(proposed.size());
    };
    for(int sweep=0;sweep<2;++sweep) {
        for(const auto&chain:trace())for(size_t begin=0;begin<chain.size();) {
            const auto&a=chain[begin];const int ux=a.ex-a.x,uy=a.ey-a.y;
            size_t end=begin+1;
            while(end<chain.size() && chain[end].ex-chain[end].x==ux && chain[end].ey-chain[end].y==uy)++end;
            const int length=static_cast<int>(end-begin);begin=end;
            if(length<6 || straightChanges>=32)continue;
            const double gain = localGain(a.x,a.y);
            if (!MapGenLandformOutline::WaveSite(CoordHash(a.x,a.y,salt ^ 0x173u),gain)) continue;
            const auto paired = bendTerraces(a,length,gain,CoordHash(a.x,a.y,salt+0x173u+sweep));
            if (!paired.empty()) {
                commitContour(paired);
                triedRaw.clear();triedRepaired.clear();
                if (profile) std::printf("CLIFF-TERRACE-BEND x=%d y=%d straight=%d cells=%zu\n",a.cx,a.cy,length,paired.size());
                markStraightEdit(paired);
                continue;
            }
            for(int attempt=0;attempt<16;++attempt) {
                const auto rank=CoordHash(a.x+attempt,a.y,salt+0x173u+sweep);
                const bool expand=(attempt&1)!=0;
                const bool irregular = attempt >= 8;
                // Broad shoulders survive native cliff footprint packing;
                // one-cell dents otherwise collapse back into the same wall.
                const int width=(std::min)(length-2,(irregular ? 10 : 8)+static_cast<int>(rank%6));
                const int offset=1+static_cast<int>((rank>>8)%(length-width-1));
                const int depth=static_cast<int>(std::lround(gain*(3+static_cast<int>((rank>>16)%3))));
                const MapGenLandformOutline::BankProfile profile(rank,gain);
                std::vector<std::pair<MapCell*,int>> proposed;bool safe=true;
                for(int u=0;u<width && safe;++u) {
                    const int shoulder=(std::min)(u,width-1-u);
                    const int reach = irregular ? static_cast<int>(std::lround(depth*profile.At((u+.5)/width)))
                        : (std::min)(depth,1+(shoulder+1)/2);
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
                    markStraightEdit(proposed);
                    break;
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
                const double gain = localGain(first.x,first.y);
                if (!MapGenLandformOutline::WaveSite(rank,gain)) continue;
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
                    const auto path=MapGenContours::Reroute(old,choice,choice%5==0,3+int((choice>>4)&1),nullptr,0.,gain);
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
                const double gain = localGain(first.x,first.y);
                if (!MapGenLandformOutline::WaveSite(rank,gain)) continue;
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
                    const auto path=MapGenContours::LocalDetailPath(old,choice,gain);if(path.empty())continue;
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
            const double gain = localGain(stair.arc.front().x,stair.arc.front().y);
            if (!MapGenLandformOutline::WaveSite(stair.rank,gain)) continue;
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
                    if(oldHeight[uu]<0 || std::abs(newHeight[uu]-oldHeight[uu])>4*gain){safe=false;break;}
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
    DiagLog("CLIFF-RUNS arcs=%zu broad-bends=%zu cells=%d",sites.size(),changed.size(),edits);
    if(profile)std::printf("CONTOUR-EFFORT phases=%d/%d/%d\n",phaseAttempts[0],phaseAttempts[1],phaseAttempts[2]);
    if(profile)std::printf("CONTOUR-PROFILE art=%llu/%d exit=%llu/%d topology=%llu/%d cores=%llu/%d width=%llu/%d accepted=%d\n",
        contourTimes[0],contourCalls[0],contourTimes[1],contourCalls[1],contourTimes[2],contourCalls[2],contourTimes[3],contourCalls[3],contourTimes[4],contourCalls[4],contourCalls[5]);
}

bool RandomMapGenerator::PlateauWidthFits(
    const std::vector<std::pair<MapCell*, int>>& proposed, std::vector<MapCell*>* unsupported) const
{
    if (unsupported) unsupported->clear();
    if (proposed.empty()) return false;
    int minX = size_.workSide, minY = size_.workSide, maxX = 0, maxY = 0;
    std::vector<int> tiers;
    for (const auto& item : proposed)
    {
        minX = (std::min)(minX, CellX(item.first));
        minY = (std::min)(minY, CellY(item.first));
        maxX = (std::max)(maxX, CellX(item.first));
        maxY = (std::max)(maxY, CellY(item.first));
        // A contour can have thousands of cells but only a few grades.
        if(std::find(tiers.begin(),tiers.end(),item.second)==tiers.end()) tiers.push_back(item.second);
    }
    std::sort(tiers.begin(), tiers.end());
    const int w = maxX - minX + 5, rows = maxY - minY + 5;
    const auto apron = PlateauCoreOffsets(w);
    std::vector<int> levels(static_cast<size_t>(w) * rows, -1);
    std::vector<uint8_t> narrow(unsupported ? levels.size() : 0);
    for (const auto& item : proposed)
        levels[CellX(item.first) - minX + 2 + (CellY(item.first) - minY + 2) * w] = item.second;
    for (int tier : tiers)
    {
        std::vector<uint8_t> core(levels.size(), 0);
        int first = -1;
        for (int y = 2; y < rows - 2; ++y)
        for (int x = 2; x < w - 2; ++x)
        {
            if (levels[x + y * w] != tier) continue;
            const int at = x + y * w;
            const bool clear = std::all_of(apron.begin(), apron.end(),
                [&](int offset) { return levels[at + offset] == tier; });
            if (clear)
            {
                core[x + y * w] = 1;
                first = x + y * w;
            }
        }
        if (first < 0) {
            if (proposed.size() >= 2000) DiagLog("PLATEAU width tier=%d reason=no-walkable-core", tier);
            if (!unsupported) return false;
        }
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
        // Lower shelves must each have a walkable core. The 12% uncovered
        // budget applies only to the summit. Skip dilation and the second
        // component search when they cannot alter the answer.
        if(tier<tiers.back()) {
            for(const auto& component:components) if(std::none_of(component.begin(),component.end(),
                [&](int cell){return core[cell]!=0;})) {
                if(proposed.size()>=2000) DiagLog("PLATEAU width tier=%d reason=isolated-strip cells=%zu",
                    tier,component.size());
                if (!unsupported) return false;
                for (const int cell : component) narrow[cell] = 1;
            }
            continue;
        }
        std::vector<uint8_t> seen(levels.size(),0);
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
            if (largest[id].empty()) {
                if (proposed.size() >= 2000) DiagLog("PLATEAU width tier=%d reason=isolated-strip cells=%zu",
                    tier, components[id].size());
                if (!unsupported) return false;
                for (const int cell : components[id]) narrow[cell] = 1;
                continue;
            }
            for (int index : largest[id])
            for (int dy = -2; dy <= 2; ++dy)
            for (int dx = -2; dx <= 2; ++dx)
                covered[index + dx + dy * w] = 1;
            int bare = 0;
            for (int index : components[id]) if (!covered[index]) ++bare;
            if (bare * 100 > static_cast<int>(components[id].size()) * 12) {
                if (proposed.size() >= 2000) DiagLog("PLATEAU width tier=%d reason=split-core cells=%zu bare=%d",
                    tier, components[id].size(), bare);
                if (!unsupported) return false;
                for (const int cell : components[id]) narrow[cell] = !covered[cell];
            }
        }
    }
    // A caller with an editable footprint can keep the broad cores and
    // re-prove the boundary after removing the unsupported dry extensions.
    if (!unsupported) return true;
    for (const auto& item : proposed) {
        auto* cell = item.first;
        if (narrow[CellX(cell)-minX+2+(CellY(cell)-minY+2)*w]) unsupported->push_back(cell);
    }
    return unsupported->empty();
}

bool RandomMapGenerator::RepairCliffLayout(
    std::vector<std::pair<MapCell*, int>>& proposed) const
{
    if (proposed.empty()) return true;
    const int side = size_.workSide;
    int x0 = side, y0 = side, x1 = 0, y1 = 0;
    for (const auto& item : proposed) {
        const int x = CellX(item.first), y = CellY(item.first);
        x0 = (std::min)(x0, x); y0 = (std::min)(y0, y);
        x1 = (std::max)(x1, x); y1 = (std::max)(y1, y);
    }
    // The repair writes inside the proposed contour. Capture the local
    // heights and the one-cell halo once. Every subsequent corner probe
    // reads the latest draft there, including newly repaired cells.
    const int pitch = x1 - x0 + 3;
    const auto indexOf = [=](int x, int y) { return x - x0 + 1 + pitch * (y - y0 + 1); };
    std::vector<int> levels(static_cast<size_t>(pitch) * (y1 - y0 + 3), -1);
    std::vector<int> indices(levels.size(), -1);
    for (int y = y0-1; y <= y1+1; ++y) for (int x = x0-1; x <= x1+1; ++x)
        if (const auto* cell = GetCellAt(x,y)) levels[indexOf(x,y)] = cell->Level;
    for (size_t i = 0; i < proposed.size(); ++i) {
        const int index = indexOf(CellX(proposed[i].first), CellY(proposed[i].first));
        levels[index] = proposed[i].second >= 0 ? proposed[i].second : proposed[i].first->Level;
        indices[index] = static_cast<int>(i);
    }
    const auto at = [&](int x, int y) { return levels[indexOf(x,y)]; };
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
            // Only close a corner on the proposed face. A wide bounding
            // box can also contain existing terrain across a river. Its
            // isolated one-cell repair would be part of the wrong cliff.
            const bool westIsPlanned = x > x0 && indices[indexOf(x - 1, y)] >= 0;
            const bool northIsPlanned = y > y0 && indices[indexOf(x, y - 1)] >= 0;
            if (!westIsPlanned && !northIsPlanned) continue;
            const int index = indexOf(x, y);
            MapCell* c = GetCellAt(x, y);
            if (!IsPlaceholderTile(c) || IsRampArtCell(c) || IsPendingPlateauWaterFootprint(x, y)
                || IsFixedTerrainCell(x,y)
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

bool RandomMapGenerator::PreservesRampSupportGrade(const MapCell* cell,int level) const
{
    if (level == cell->Level || frozenHighwayPaving_.empty() || pavedRoadSlopesIndex_ < 0) return true;
    const int x = CellX(cell), y = CellY(cell);
    for (int dir = 0; dir < 4; ++dir) {
        const XY wing{x+kDirX[2*dir],y+kDirY[2*dir]};
        const auto* ramp = GetCellAt(wing.first,wing.second);
        if (!ramp || !IsRampArtCell(ramp)) continue;
        if (IsBigRampPiece(ramp) && MicroRampEnd(ramp->IsoTileTypeIndex-slopeSetPiecesIndex_+1).dir >= 0)
            continue; // The native return owns the ground at this terminal.
        const auto* frame = TileCellAttrAt(ramp->IsoTileTypeIndex,ramp->Height);
        if (!frame || !frame->hasFrame || frame->terrainType == 15) continue;
        if (MapGenConnections::RampEdgeLevels(ramp->Level,frame->rampType,dir^2)
            != std::pair{static_cast<int>(cell->Level),static_cast<int>(cell->Level)}) continue;
        // Keep the support beside the body of the frozen paved grade.
        constexpr int flankReach = MapGenHighways::HighwayWidth;
        for (int dy = -flankReach; dy <= flankReach; ++dy)
            for (int dx = -flankReach; dx <= flankReach; ++dx) {
                const auto* tread = GetCellAt(wing.first+dx,wing.second+dy);
                if (tread && tread->SlopeIndex && tread->IsoTileTypeIndex >= pavedRoadSlopesIndex_
                    && tread->IsoTileTypeIndex < pavedRoadSlopesIndex_+4)
                    return false;
            }
    }
    return true;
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
    const bool repairDryRecesses = !window && config_.landType == RmLandType::Inland;
    const auto dryLevel = [&](int x, int y) {
        const auto* c = GetCellAt(x, y);
        return c && IsPlaceholderTile(c) && !c->SlopeIndex ? c->Level : -1;
    };
    const auto dryRecess = [&](int x, int y, int low) {
        const int high = low + 4;
        for (int back : {-1, 1}) {
            if (dryLevel(x + back, y) != high || dryLevel(x - back, y) != low) continue;
            for (int along : {-1, 1}) {
                const int otherY = y + along;
                if (dryLevel(x, otherY) != low || dryLevel(x + back, otherY) != high
                    || dryLevel(x - back, otherY) != low || dryLevel(x, y - along) != high
                    || dryLevel(x, y + 2 * along) != high) continue;
                const auto canRaise = [&](int row) {
                    const auto* c = GetCellAt(x, row);
                    if (!c || c->OverlayTypeIndex >= 0 || (c->AltFlags & AltCellFlags_ContainsBuilding)
                        || IsPendingPlateauWaterFootprint(x, row) || IsReservedWaterfallApron(x, row)
                        || IsFixedTerrainCell(x,row) || IsReservedTerrainCorridor(x, row)
                        || highwayTerrainReservation_.count({x, row})
                        || CoastalCliffLevelLimit(x, row) < high) return false;
                    for (int d = 0; d < 8; ++d) {
                        const int level = dryLevel(x + kDirX[d], row + kDirY[d]);
                        if (level != low && level != high) return false;
                    }
                    return true;
                };
                if (canRaise(y) && canRaise(otherY)) return true;
            }
        }
        return false;
    };
    // Consecutive NW-facing corners compete for the same facade subtiles.
    // Fill alternating notches once, before taking the immutable stamp field.
    // This changes the contour by one cell and preserves both cliff levels.
    for (auto& item : proposed)
    {
        MapCell* c = item.first;
        const int x = CellX(c), y = CellY(c), low = c->Level;
        if (!IsPlaceholderTile(c) || IsRampArtCell(c) || IsPendingPlateauWaterFootprint(x, y)
            || IsFixedTerrainCell(x,y)
            || c->SlopeIndex || c->OverlayTypeIndex >= 0 || low + 4 > kMaxTerrainLevel) continue;
        // Opposite ends of a one-cell-deep recess ask the cliff set to use
        // the same cell as both a low foot and a raised wall. Seal the two
        // floor cells together on the original heightfield before stamping.
        if (repairDryRecesses && dryRecess(x, y, low)) {
            item.second += 4;
            continue;
        }
        if (((x - y) & 3) >= 2 || (CliffMask(c) & 0xA0) != 0xA0) continue;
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
        if (safe) item.second += 4;
    }
    // Consecutive dry tiers share a landing. Give the upper cliff room for
    // its native feet and leave a row for the lower crest before stamping
    // either. This also sees terrain inherited from waterfalls and bridge
    // construction, which did not pass through the nested plateau planner.
    const int side = size_.workSide;
    const auto slot = [side](int x,int y) { return x + side*y; };
    std::vector<int> planned(static_cast<size_t>(side)*side,-1);
    int top = 0, bottom = kMaxTerrainLevel;
    for (int i = 0; i < static_cast<int>(proposed.size()); ++i) {
        const auto [cell, level] = proposed[i];
        planned[slot(CellX(cell),CellY(cell))] = i;
        if (!IsPlaceholderTile(cell) || cell->SlopeIndex) continue;
        top = (std::max)(top,level);
        bottom = (std::min)(bottom,level);
    }
    const auto canRetreatThroughApproach = [&](const MapCell* cell,int level) {
        if (!frozenTerrainReservations_ || cell->Level != level + 4) return false;
        const XY at{CellX(cell),CellY(cell)};
        const auto& reservations = *frozenTerrainReservations_;
        const auto seat = reservations.rampApproach.find(at);
        // A lower return reserves room for its native art. Bare ground
        // above that return can settle to its crest plane before stamping.
        return seat != reservations.rampApproach.end() && level == seat->second + 4
            && !reservations.FixedFrame(at) && !reservations.sockets.count(at)
            && !std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),at);
    };
    const auto editable = [&](const MapCell* cell,int level,bool retreat = false) {
        const int x = CellX(cell), y = CellY(cell);
        return IsPlaceholderTile(cell) && !cell->SlopeIndex && cell->OverlayTypeIndex < 0
            && !(cell->AltFlags & AltCellFlags_ContainsBuilding)
            && (!IsFixedTerrainCell(x,y) || (retreat && canRetreatThroughApproach(cell,level)))
            && !IsStartClearArea(x,y) && !IsPrimaryIslandReliefReserved(x,y)
            && !IsPendingPlateauWaterFootprint(x,y) && !IsReservedWaterfallApron(x,y)
            && !IsReservedTerrainCorridor(x,y) && !highwayTerrainReservation_.count({x,y})
            && level <= RegionViewHeightLimit(x,y) && level <= CoastalCliffLevelLimit(x,y)
            && PreservesRampSupportGrade(cell,level);
    };
    // Upper cliff feet cannot use a lower ramp's approach even when that
    // approach is still recorded at the middle grade. Use its reserved
    // datum for clearance and let the upper rim retreat as a whole.
    std::vector<int8_t> approachDatums;
    if (frozenTerrainReservations_ && !frozenTerrainReservations_->rampApproach.empty()) {
        approachDatums.assign(planned.size(),-1);
        for (const auto& [at,datum] : frozenTerrainReservations_->rampApproach)
            approachDatums[slot(at.first,at.second)] = static_cast<int8_t>(datum);
    }
    const auto nearbyFloor = [&](const MapCell* crest,int floor,int reach,const auto& visit) {
        const int x = CellX(crest), y = CellY(crest);
        for (int dy = -reach; dy <= reach; ++dy) {
            const int span = reach - std::abs(dy);
            for (int dx = -span; dx <= span; ++dx) {
                const auto* cell = GetCellAt(x+dx,y+dy);
                if (!cell || cell->SlopeIndex) continue;
                const int at = slot(x+dx,y+dy);
                const int index = planned[at];
                const int level = index < 0 ? cell->Level : proposed[index].second;
                if (!approachDatums.empty() && approachDatums[at] == floor) {
                    visit(cell,index,at);
                    continue;
                }
                if (level == floor && !IsWaterTile(cell) && !IsShoreTile(cell)
                    && (IsPlaceholderTile(cell) || IsGreenGroundTile(cell)
                    || IsFixedTerrainCell(x+dx,y+dy))) visit(cell,index,at);
            }
        }
    };
    int extended = 0, retreated = 0;
    std::vector<uint8_t> blockedFloor(planned.size());
    for (int high = top; high >= bottom + 8; --high) {
        const int middle = high - 4, floor = high - 8;
        std::vector<MapCell*> widen;
        for (const auto& [crest,level] : proposed) {
            if (level != high || !IsPlaceholderTile(crest) || crest->SlopeIndex) continue;
            bool pinched = false;
            nearbyFloor(crest,floor,2,[&](const MapCell* cell,int index,int at) {
                pinched = true;
                if (index < 0 || !editable(cell,middle)) blockedFloor[at] = static_cast<uint8_t>(high);
            });
            if (pinched) widen.push_back(crest);
        }
        if (widen.empty()) continue;

        // Give each changed landing a spare row where it fits. Existing
        // two-cell landings stay untouched away from a pinch.
        for (const auto* crest : widen) {
            nearbyFloor(crest,floor,3,[&](const MapCell* cell,int index,int at) {
                if (index >= 0 && blockedFloor[at] != high && editable(cell,middle)) {
                    proposed[index].second = middle;
                    ++extended;
                }
            });
        }
        // Where a fixed low cell prevented widening, back up the whole
        // upper return around that cell. Moving individual crest cells
        // only at the tightest point leaves a tooth at either end.
        for (auto& [crest,level] : proposed) {
            if (level != high || !IsPlaceholderTile(crest) || crest->SlopeIndex) continue;
            bool shouldRetreat = false;
            nearbyFloor(crest,floor,3,[&](const MapCell*,int,int at) {
                if (blockedFloor[at] == high) shouldRetreat = true;
            });
            if (shouldRetreat && editable(crest,middle,true)) {
                level = middle;
                ++retreated;
            }
        }
    }
    if (extended || retreated)
        DiagLog("CLIFF-TIER-CLEARANCE extended=%d retreated=%d",extended,retreated);

    // The footprint correction can move a corner. Check the final grades
    // here so the ordinary corner proof sees the widened or retracted rim.
    RepairCliffLayout(proposed);
    if (repairDryRecesses && !waterfallApron_.empty()) {
        const auto indexAt = [&](int x,int y) {
            return CellExists(x,y) ? planned[slot(x,y)] : -1;
        };
        const auto levelAt = [&](int x,int y) {
            const int index = indexAt(x,y);
            return index >= 0 ? proposed[index].second : -1;
        };
        std::map<int,int> retreat;
        for (const auto& [cell,low] : proposed) {
            const int x = CellX(cell), y = CellY(cell), high = low+4;
            if (low < 4 || !IsPlaceholderTile(cell) || !IsReservedWaterfallApron(x,y)
                || levelAt(x-1,y) != high || levelAt(x+1,y) != high
                || levelAt(x,y-1) != high || levelAt(x,y+1) != high) continue;
            int openX = 0, openY = 0, openCorners = 0, highCorners = 0;
            for (const int dx : {-1,1}) for (const int dy : {-1,1}) {
                const int corner = levelAt(x+dx,y+dy);
                if (corner == high) ++highCorners;
                if (corner == low) { openX = dx; openY = dy; ++openCorners; }
            }
            if (openCorners != 1 || highCorners != 3) continue;
            const auto canRetreat = [&](int index) {
                if (index < 0 || !editable(proposed[index].first,low)) return false;
                const auto* crest = proposed[index].first;
                for (int d = 0; d < 8; ++d)
                    if (levelAt(CellX(crest)+kDirX[d],CellY(crest)+kDirY[d]) > high) return false;
                return true;
            };
            // A protected middle shelf cannot rise to the top grade.
            // Open its diagonal corner by moving only editable upper
            // ground beside it, before either wall takes the same corner.
            const int a = indexAt(x+openX,y), b = indexAt(x,y+openY);
            if (canRetreat(a)) retreat.emplace(a,low);
            if (canRetreat(b)) retreat.emplace(b,low);
        }
        for (const auto [index,level] : retreat) proposed[index].second = level;
    }
    if (!rampBoundaryLevels_.empty() && !frozenHighwayPaving_.empty()) {
        constexpr int MaxSliver = 3;
        constexpr XY sides[]{{1,0},{-1,0},{0,1},{0,-1}};
        std::set<XY> roadside;
        for (const auto& [x,y] : frozenHighwayPaving_) {
            for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx)
                if (CellExists(x+dx,y+dy)) roadside.emplace(x+dx,y+dy);
        }
        const auto levelAt = [&](XY at) {
            const auto index = planned[slot(at.first,at.second)];
            return index < 0 ? GetCellAt(at.first,at.second)->Level : proposed[index].second;
        };
        std::set<XY> visited;
        for (const auto root : roadside) {
            const int high = levelAt(root), low = high-4;
            if (low < 0 || rampBoundaryLevels_[slot(root.first,root.second)] != high || visited.count(root)) continue;
            std::vector<XY> cells{root};
            bool detachedByGrade = false, removable = true;
            for (size_t i = 0; i < cells.size() && removable; ++i) {
                const XY at = cells[i];
                const auto index = planned[slot(at.first,at.second)];
                if (index < 0 || !editable(proposed[index].first,low)) { removable = false; break; }
                for (const auto [dx,dy] : sides) {
                    const XY next{at.first+dx,at.second+dy};
                    if (!CellExists(next.first,next.second)) { removable = false; break; }
                    const int level = levelAt(next);
                    if (level == low) {
                        detachedByGrade |= rampBoundaryLevels_[slot(next.first,next.second)] == high;
                        continue;
                    }
                    if (level != high || !roadside.count(next)) { removable = false; break; }
                    if (std::find(cells.begin(),cells.end(),next) != cells.end()) continue;
                    cells.push_back(next);
                    if (cells.size() > MaxSliver) { removable = false; break; }
                }
            }
            visited.insert(root);
            if (!removable) continue;
            visited.insert(cells.begin(),cells.end());
            if (!detachedByGrade) continue;
            // These cells were part of the rim before the road cut it.
            // Retire the whole isolated remnant before wall selection.
            for (const auto at : cells) proposed[planned[slot(at.first,at.second)]].second = low;
        }
    }
    int repaired = 0;
    for (const auto& item : proposed)
        if (item.first->Level != item.second
            && (!IsFixedTerrainCell(CellX(item.first),CellY(item.first))
                || canRetreatThroughApproach(item.first,item.second))
            && PreservesRampSupportGrade(item.first,item.second))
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
    int minX = side, minY = side, maxX = 0, maxY = 0;
    for (const auto& item : proposed)
    {
        const int x = CellX(item.first), y = CellY(item.first);
        const bool moved = item.second != item.first->Level;
        if (moved && item.second > RegionViewHeightLimit(x, y)) return false;
        if (moved && (IsFixedTerrainCell(x,y) || IsPendingPlateauWaterFootprint(x, y)
            || IsReservedWaterfallApron(x,y) || IsReservedTerrainCorridor(x,y)
            || (protectPavedHighwayShoulders_ && highwayTerrainReservation_.count({x,y}))))
            return false;
        minX = (std::min)(minX, x); minY = (std::min)(minY, y);
        maxX = (std::max)(maxX, x); maxY = (std::max)(maxY, y);
    }
    // A corner can only involve a changed cell up to two steps from its
    // center and needs one more row for its height pattern. Only the ramp
    // survey reads the larger shoulder beyond that three-cell margin.
    const int margin = requireExit ? 12 : 3;
    const int x0 = (std::max)(0, minX - margin), y0 = (std::max)(0, minY - margin);
    const int x1 = (std::min)(side - 1, maxX + margin);
    const int y1 = (std::min)(side - 1, maxY + margin);
    // Ramp builders index their projected heightfield by map coordinate.
    // A contour-only proof needs just this rectangle and its existing halo.
    const int pitch = requireExit ? side : x1 - x0 + 1;
    const int left = requireExit ? 0 : x0, top = requireExit ? 0 : y0;
    const auto indexOf = [=](int x, int y) { return x - left + pitch * (y - top); };
    std::vector<int> levels(static_cast<size_t>(pitch) * (requireExit ? side : y1 - y0 + 1), -1);
    std::vector<uint8_t> changed(levels.size(), 0);
    for (const auto& item : proposed) {
        const int index = indexOf(CellX(item.first), CellY(item.first));
        levels[index] = item.second;
        changed[index] = item.second != item.first->Level;
    }
    for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x)
    {
        const auto* c = GetCellAt(x, y);
        if (!c) continue;
        int& level = levels[indexOf(x, y)];
        if (level < 0) level = c->Level;
        if (IsPlaceholderTile(c))
            level = (std::min)(level, CoastalCliffLevelLimit(x, y));
    }
    const auto at = [&](int x, int y) {
        if (x < x0 || x > x1 || y < y0 || y > y1) return -1;
        return levels[indexOf(x, y)];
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
            if (changed[indexOf(x + dx, y + dy)]) affected = true;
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
    const StartingAreaPlan* starts, const HighwayOpenEnd* departure, int lateralReach, LowBridgeAnchorSurvey* anchorSurvey)
{
    if (!config_.connectivity || !cellSlots_ || waterTileIndex_ < 0 || EnvFlagSet("RMG_NOBRIDGE")) return {};
    // The relief planner can test candidate grades before commit. Use the
    // same TMP, visibility and landing checks as the live bridge survey.
    // Landing checks repeatedly read the same edited cells. The hash table
    // is for lookup only. Candidate order still follows the map iterator.
    std::unordered_map<MapGenConnections::XY,MapCell,MapGenConnections::DryCliffCellHash> changed;
    const auto channel=[&](const MapCell* c) {
        if(!c)return false;
        if(IsWaterTile(c))return true;
        if(!IsShoreTile(c))return false;
        const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        return a && a->terrainType!=14;
    };
    const auto adaptCell = [&](const MapGenConnections::TerrainCells::Entry& entry,const MapCell* live) -> const MapCell* {
        if (!live) return nullptr;
        const auto& p = entry.second;
        if (std::tie(live->IsoTileTypeIndex,live->Height,live->Level,live->SlopeIndex,live->OverlayTypeIndex,live->OverlayData)
            == std::tie(p.tile,p.sub,p.level,p.ramp,p.overlay,p.overlayData)) return live;
        auto& cell = changed.emplace(entry.first,*live).first->second;
        cell.IsoTileTypeIndex = p.tile;
        cell.Height = static_cast<uint8_t>(p.sub);
        cell.Level = p.level;
        cell.SlopeIndex = static_cast<uint8_t>(p.ramp);
        cell.OverlayTypeIndex = p.overlay;
        cell.OverlayData = static_cast<uint8_t>(p.overlayData);
        return &cell;
    };
    // A bridge starts next to a channel cell in one of its three lanes.
    // Mark those possible anchor rows once. The original cell order and
    // complete deck, bank and visibility checks rank the resulting sites.
    const int width = size_.workSide;
    std::vector<uint8_t> anchorAxes(departure ? 0 : static_cast<size_t>(width)*width);
    if (!departure) {
        const auto offer = [&](int x,int y,uint8_t axis) {
            if (x >= 0 && y >= 0 && x < width && y < width) anchorAxes[x+width*y] |= axis;
        };
        const auto markChannel = [&](const MapCell* cell) {
            if (!channel(cell)) return;
            const int x=CellX(cell), y=CellY(cell);
            for (int lane = 0; lane < 3; ++lane) {
                offer(x-1,y-lane,1);
                offer(x-lane,y-1,2);
            }
        };
        CellIterator it;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while (const auto* live = it.Next()) {
            const auto* cell = live;
            if (plannedTerrain) {
                const auto entry = plannedTerrain->cells.find({CellX(live),CellY(live)});
                if (entry != plannedTerrain->cells.end()) cell = adaptCell(*entry,live);
            }
            markChannel(cell);
        }
    }
    const auto cellAt = [&](int x,int y) -> const MapCell* {
        if (!changed.empty()) {
            const auto found = changed.find({x,y});
            if (found != changed.end()) return &found->second;
        }
        const auto* live = GetCellAt(x,y);
        // A cap only probes its approach and a small band of the river.
        // Read draft overrides on demand so every possible bridge lane
        // can share one survey without preparing the entire map each time.
        if (departure && plannedTerrain && live) {
            const auto entry = plannedTerrain->cells.find({x,y});
            if (entry != plannedTerrain->cells.end()) return adaptCell(*entry,live);
        }
        return live;
    };
    const int maxSpan=MapGenBridgeTiles::LowMaximumWater;
    constexpr int ShoreRoom = 5;
    // A route may start below the river bank, back from its original bend
    // and four-level grade. Survey enough of the bank for that alignment
    // to reach a different bridgehead and fit the approach as one route.
    constexpr int CapReach = 16;
    // A road continuation has a surveyed destination. Keep the open
    // water limit, but count the native shallow shore as an approach.
    const int scanSpan = maxSpan + (departure ? 2 * ShoreRoom : 0);
    const bool paved = approach == LowBridgeApproach::Paved;
    const auto cleanLand=[&](const MapCell* c, bool deck = true) {
        if(!c || !CanHostLowBridgeDeck(c,c->Level,deck,starts) || IsWaterTile(c) || IsRampArtCell(c)) return false;
        if(const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height))
            if(LandTypeFromTerrainType(a->terrainType)==2)return false;
        return !InRange(c->IsoTileTypeIndex,cliffRampsIndex_,20);
    };
    const auto pavedLandingFits = [&](int x, int y, int dx, int dy, int level) {
        // The deck needs one plain row for its pavement connection. A
        // continuation can build a grade or turn on the rest of its
        // approach, including at the rim of a lake on a plateau. A bridge
        // surveyed without a route still needs room for a full approach.
        const int approachRows = departure ? 1 : MapGenBridgeTiles::ApproachRows(true);
        for (int step = 1; step <= approachRows; ++step)
            for (int lane = 0; lane < 3; ++lane) {
                const int px = x+dx*step+std::abs(dy)*lane;
                const int py = y+dy*step+std::abs(dx)*lane;
                const auto* cell = cellAt(px,py);
                // Flat pavement is allowed in an outer starting-area
                // shoulder. The deck and building apron stay separate.
                const bool existingRoad = departure && cell && !cell->SlopeIndex && cell->OverlayTypeIndex < 0
                    && (IsPavedRoadTile(cell) || IsPavedRoadEndTile(cell));
                if ((!existingRoad && !cleanLand(cell,false)) || cell->Level != level || IsShoreTile(cell)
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
    const auto inspect = [&](int x, int y, const MapCell* cell, int dir) -> std::optional<LowBridgeSite> {
        if (!cleanLand(cell)) return {};
        const int level=cell->Level;
        const int dx=dir==0,dy=1-dx;
        for (int p=1;p<3;++p) {
            const auto* c=cellAt(x+dy*p,y+dx*p);
            if (!cleanLand(c) || c->Level!=level) return {};
        }
        int span=0, openWater=0;
        while (span<=scanSpan) {
            bool wet = false, open = false;
            for (int lane = 0; lane < 3; ++lane) {
                const auto* water = cellAt(x+dx*(span+1)+dy*lane,y+dy*(span+1)+dx*lane);
                wet |= channel(water);
                open |= departure && water && IsWaterTile(water);
            }
            if (!wet) break;
            ++span;
            openWater += open;
        }
        if (span<1 || span>scanSpan || openWater>maxSpan) return {};
        for (int p=0;p<3;++p) for (int k=1;k<=span;++k) {
            const auto* c=cellAt(x+dx*k+dy*p,y+dy*k+dx*p);
            if (!CanHostLowBridgeDeck(c,level,true,starts) || (!channel(c) && !cleanLand(c))) return {};
        }
        const int fx=x+dx*(span+1),fy=y+dy*(span+1);
        // Find the nearest complete dry three-lane endpoint independently
        // on each bank. Extra land deck is only allowed for a real shore.
        const auto findEnd = [&](int startX, int startY, int outward) {
            for (int offset = 0; offset <= ShoreRoom; ++offset) {
                const int px = startX+dx*outward*offset, py = startY+dy*outward*offset;
                if (!BridgeEndsOnLand(px,py,dx,dy,0,cellAt,starts)) continue;
                const bool apronFits = paved ? pavedLandingFits(px,py,dx*outward,dy*outward,level)
                    : BridgeEndsOnLand(px+dx*outward,py+dy*outward,dx,dy,0,cellAt,starts);
                if (apronFits) return offset;
            }
            return -1;
        };
        const int nearOffset = findEnd(x,y,-1), farOffset = findEnd(fx,fy,1);
        if (nearOffset < 0 || farOffset < 0) return {};
        const int nx=x-dx*nearOffset,ny=y-dy*nearOffset,length=span+1+nearOffset+farOffset;
        for (int p=0;p<3;++p) for (int k=-nearOffset;k<=span+1+farOffset;++k) {
            if (k>=1 && k<=span) continue;
            const auto* c=cellAt(x+dx*k+dy*p,y+dy*k+dx*p);
            if (!CanHostLowBridgeDeck(c,level,true,starts) || (!channel(c) && !cleanLand(c))) return {};
        }
        if (!BridgeSpanVisible(nx, ny, dx, dy, length + 1, level, plannedTerrain)) return {};
        const MapGenConnections::XY first{nx+dy-dx,ny+dx-dy};
        const MapGenConnections::XY last{nx+dy+dx*(length+1),ny+dx+dy*(length+1)};
        if (enforceIslandPolicy && !AllowsIslandCrossing(first,last)) return {};
        return LowBridgeSite{nx,ny,dx,dy,length,level,CoordHash(nx,ny,config_.mapRngSeed^0xB21Du)};
    };
    std::vector<LowBridgeSite> candidates;
    std::set<std::tuple<int,int,int,int,int>> offered;
    const auto offer = [&](const std::optional<LowBridgeSite>& site) {
        if (site && offered.emplace(site->x,site->y,site->dy,site->length,site->level).second)
            candidates.push_back(*site);
    };
    if (departure) {
        const int axis = departure->direction % 2;
        const bool alongX = axis == 0;
        const int start = alongX ? departure->at.first : departure->at.second;
        const int side = (alongX ? departure->at.second : departure->at.first) - 1;
        const bool forward = departure->direction < 2;
        const int first = forward ? start + 1 : start - CapReach - scanSpan - 2 * ShoreRoom - 1;
        const int last = forward ? start + CapReach + ShoreRoom : start - 2;
        for (int lane = -lateralReach; lane <= lateralReach; ++lane)
            for (int i = first; i <= last; ++i) {
                const int x = alongX ? i : side+lane, y = alongX ? side+lane : i;
                std::optional<LowBridgeSite> site;
                if (anchorSurvey) {
                    const uint64_t key = (uint64_t(uint32_t(x))<<32) | uint32_t(y);
                    const auto [cached,fresh] = anchorSurvey->anchors[axis].try_emplace(key);
                    if (fresh) cached->second = inspect(x,y,cellAt(x,y),axis);
                    site = cached->second;
                } else site = inspect(x,y,cellAt(x,y),axis);
                if (!site) continue;
                const int lowEnd = alongX ? site->x : site->y;
                const int lead = forward ? lowEnd-start : start-(lowEnd+site->length);
                if (lead >= 1 && lead <= CapReach) offer(site);
            }
    } else {
        CellIterator it;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while (const auto* live = it.Next()) {
            const int x = CellX(live), y = CellY(live);
            const uint8_t axes = anchorAxes[x+width*y];
            if (!axes) continue;
            const auto* cell = changed.empty() ? live : cellAt(x,y);
            for (int dir = 0; dir < 2; ++dir)
                if (axes & (1<<dir)) offer(inspect(x,y,cell,dir));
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

bool RandomMapGenerator::TryPlaceLowBridge(const LowBridgeSite& bridge, bool required,
    BridgeRepairHutTiming huts)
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
    if (huts == BridgeRepairHutTiming::AtPlacement)
        PlaceBridgeRepairHuts({LowBridgeRepairEnd(first,c.level,c.dx ? 94 : 96),LowBridgeRepairEnd(last,c.level,c.dx ? 92 : 98)});
    RecordBridge(c.x,c.y,c.dx,c.dy,c.length);
    if (required) {
        protectedLandRouteCells_.insert(first);
        protectedLandRouteCells_.insert(last);
    }
    return true;
}

// ============================================================================
    // StraightRampAt - vanilla Builder4..7's isometric straight bands with complete end pieces
// ============================================================================
int RandomMapGenerator::RampSpacing() const
{
    const int density=config_.connectivity;
    if (density == 100 || requiredRamp_) return MapGenControls::MinAdjacentCliffRampSpacing;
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
    if (density == 0 && !requiredRamp_) return false;
    if (!requiredRamp_ && density < 50
        && CoordHash(region,level,config_.mapRngSeed^0xC011EC7u)%100u >= unsigned(2*density)) return false;
    if (rampBoundaryLevels_.empty() || placedRamps_.empty()) return true;

    const int spacing = RampSpacing();
    std::vector<XY> openings;
    for (const auto& ramp : placedRamps_) {
        // A rim walk cannot reach a cell outside its coordinate bounds.
        if (ramp.level == level && std::abs(ramp.x-x)+std::abs(ramp.y-y) <= spacing+1)
            openings.emplace_back(ramp.x,ramp.y);
    }
    if (openings.empty()) return true;

    const int side = size_.workSide;
    const auto elevation = [&](XY at) {
        const auto [px,py] = at;
        if (px < 0 || py < 0 || px >= side || py >= side) return 255;
        return static_cast<int>(rampBoundaryLevels_[px+side*py]);
    };
    using MapGenContours::RimEdge;
    constexpr XY outside[]{{0,-1},{1,0},{0,1},{-1,0}};
    const auto land = [](RimEdge edge) { return MapGenContours::RimLandCell(edge.corner,edge.outward); };
    const auto onRim = [&](RimEdge edge) {
        const auto [lx,ly] = land(edge);
        const auto [dx,dy] = outside[edge.outward];
        return elevation({lx,ly}) == level && elevation({lx+dx,ly+dy}) == level-4;
    };
    for (int d = 0; d < 4; ++d) {
        const auto start = MapGenContours::CliffRimEdge({x,y},d);
        if (!onRim(start)) continue;
        for (bool reverse : {false,true}) {
            auto cursor = start;
            for (int distance = 0; distance < spacing; ++distance) {
                if (std::find(openings.begin(),openings.end(),land(cursor)) != openings.end()) return false;
                const auto next = MapGenContours::NextCliffRimEdge(cursor,reverse,onRim);
                if (!next || *next == start) break;
                cursor = *next;
            }
        }
    }
    return true;
}

bool RandomMapGenerator::VaryDryRampTread(const std::vector<MapCell*>& available, int high, int anchorX, int anchorY,
    const std::function<bool()>& fitsRoute,bool straightenLimit)
{
    if (rampBaseIndex_ < 0) return false;
    const unsigned seed = CoordHash(anchorX,anchorY,config_.mapRngSeed);
    std::map<XY,MapCell*> cells;
    std::set<XY> treads;
    std::map<XY,MapCell*> grade;
    for (auto* cell : available) {
        const XY at{CellX(cell),CellY(cell)};
        // At initial carving the adjoining wall may not exist yet. Read
        // native flank centers as witnesses but keep them out of the editor.
        if(!straightenLimit && cell->SlopeIndex && cell->Level>=high-4 && cell->Level<=high
            && IsRampArtCell(cell)) grade.emplace(at,cell);
        if (cell->Level < high-4 || cell->Level > high || cell->OverlayTypeIndex >= 0
            || (cell->AltFlags & AltCellFlags_ContainsBuilding) || IsStartClearArea(at.first,at.second)
            || IsFixedTerrainCell(at.first,at.second)
            || IsReservedTerrainCorridor(at.first,at.second) || highwayTerrainReservation_.count(at)
            || IsReservedWaterfallApron(at.first,at.second) || IsPendingPlateauWaterFootprint(at.first,at.second)) continue;
        const int slope = cell->SlopeIndex;
        if (slope > 0 && slope < std::size(MapGenHills::Corners) && cell->IsoTileTypeIndex == rampBaseIndex_+slope-1)
            treads.insert(at);
        else if (slope || !IsPlaceholderTile(cell) || IsWaterTile(cell)) continue;
        cells.emplace(at,cell);
    }
    if (treads.empty()) return false;
    const auto straightGrade=[&]() {
        int longest=0;
        for(const auto& [at,cell]:grade) {
            const int slope=cell->SlopeIndex;
            if(slope<1 || slope>4 || cell->Level!=high-2) continue;
            // R1/R3 rise along X, R2/R4 along Y. Follow the contour,
            // perpendicular to the rise, through the same real grade.
            const XY step{slope%2==0,slope%2!=0};
            const auto follows=[&](int distance) {
                const auto p=grade.find({at.first+distance*step.first,at.second+distance*step.second});
                return p!=grade.end() && p->second->Level==high-2 && p->second->SlopeIndex==slope;
            };
            if(follows(-1)) continue;
            int length=1;
            while(follows(length)) ++length;
            longest=(std::max)(longest,length);
        }
        return longest;
    };
    if(!straightenLimit) for(const auto at:treads) grade.emplace(at,cells.at(at));
    const int initialGrade=straightGrade();
    // The two fixed flank-to-wall leads add length to this center span.
    // Resolve long provisional treads before roads can reserve their surface.
    const bool shapeGrade=straightenLimit || initialGrade>=5;
    if(!shapeGrade && (seed%3==0 || treads.size()<9)) return false;

    struct Vertex { int height = -1, cells = 0, treads = 0; bool continuous = true; };
    std::map<XY,Vertex> vertices;
    const auto cornerAt = [](XY at, int k) { return XY{at.first+MapGenHills::X[k],at.second+MapGenHills::Y[k]}; };
    for (const auto& [at,cell] : cells) {
        for (int k = 0; k < 4; ++k) {
            auto& vertex = vertices[cornerAt(at,k)];
            const int z = cell->Level+MapGenHills::Corners[cell->SlopeIndex][k];
            vertex.continuous &= vertex.height < 0 || vertex.height == z;
            vertex.height = z;
            ++vertex.cells;
            vertex.treads += treads.count(at) != 0;
        }
    }
    std::vector<XY> starts;
    for (const auto& [at,vertex] : vertices) {
        // A vertex on the boundary between a tread and ordinary ground is
        // editable when all four owners agree. Requiring four tread owners
        // excluded the shoulders of narrow or staggered ramps. Native flank
        // art and reservations are absent from cells, so remain fixed.
        if (vertex.cells == 4 && vertex.continuous && vertex.height > high-4 && vertex.height < high
            && (shapeGrade ? vertex.treads > 0 : vertex.treads == 4))
            starts.push_back(at);
    }
    if(shapeGrade) std::stable_sort(starts.begin(),starts.end(),[&](XY a,XY b) {
        // Only the vertices straddling the +2 isoline can displace it with
        // a one-level edit. Give these priority over changes on the landing.
        const auto priority=[&](XY p) {
            const int h=vertices.at(p).height;
            return std::pair{h!=high-2 && h!=high-1,std::abs(p.first-anchorX)+std::abs(p.second-anchorY)};
        };
        return priority(a)<priority(b);
    });
    constexpr XY steps[]{{0,-1},{1,0},{0,1},{-1,0}};
    std::set<std::pair<std::set<XY>,int>> attempted;
    for (size_t attempt = 0; attempt < (std::min)(starts.size(),shapeGrade ? size_t{16} : size_t{8}); ++attempt) {
        const XY start = starts[shapeGrade ? attempt : (attempt+seed)%starts.size()];
        // A single displaced vertex can make two native triangular slopes
        // and still leave every +2 cell center on the same axis. Moving both
        // ends of one level edge can shift an entire center one cell. The
        // existing continuous-surface and route proofs apply to both moves.
        for (int edge=shapeGrade ? -5 : -1;edge<(shapeGrade ? 4 : 0);++edge)
        for (const int delta : {seed&1 ? 1 : -1,seed&1 ? -1 : 1}) {
            std::set<XY> changed{start};
            std::vector<XY> queue{start};
            if (edge <= -2) {
                // Translate a short strip of grade as a whole. When three
                // consecutive +2 centers cross an open tread, shifting only
                // one corner may change the triangles but keep their centers
                // collinear. Two adjacent vertex lanes give the crossing a
                // real one-cell stagger, using the same native slope patterns
                // as a staggered island ramp and retaining both fixed flanks.
                int slope=0;
                for(int k=0;k<4 && !slope;++k) {
                    const auto owner=cells.find({start.first-MapGenHills::X[k],start.second-MapGenHills::Y[k]});
                    if(owner!=cells.end() && owner->second->Level==high-2 && owner->second->SlopeIndex>=1
                        && owner->second->SlopeIndex<=4) slope=owner->second->SlopeIndex;
                }
                if(!slope) continue;
                const XY rise{slope%2,slope%2==0},across{rise.second,rise.first};
                // The actual pivot can be against a fixed wing. Offer the
                // strip on either side, at two lengths, so a short grade
                // adjustment does not have to move both approaches.
                const int acrossSign = edge == -3 || edge == -5 ? -1 : 1;
                const int reach = edge <= -4 ? 2 : 4;
                for (int lane : {0,acrossSign}) for (int station = -reach; station <= reach; ++station) {
                    const XY p{start.first+lane*across.first+station*rise.first,start.second+lane*across.second+station*rise.second};
                    const auto v=vertices.find(p);
                    if(v!=vertices.end() && v->second.continuous && v->second.cells==4 && v->second.treads>0
                        && v->second.height+delta>=high-4 && v->second.height+delta<=high && changed.insert(p).second)
                        queue.push_back(p);
                }
                if(queue.size()<3) continue;
            } else if(edge>=0) {
                const XY end{start.first+steps[edge].first,start.second+steps[edge].second};
                const auto peer=vertices.find(end);
                if(peer==vertices.end() || end<start || peer->second.height!=vertices.at(start).height) continue;
                changed.insert(end);
                queue.push_back(end);
            }
            bool fits = true;
            for (size_t i = 0; i < queue.size() && fits; ++i) {
                const auto at = queue[i];
                const auto& vertex = vertices.at(at);
                const int z = vertex.height+delta;
                if (!vertex.continuous || vertex.cells != 4 || !vertex.treads || z < high-4 || z > high) {
                    fits = false;
                    break;
                }
                for (const auto d : steps) {
                    const XY next{at.first+d.first,at.second+d.second};
                    const auto peer = vertices.find(next);
                    if (peer != vertices.end() && (z-peer->second.height)*delta > 1 && changed.insert(next).second)
                        queue.push_back(next);
                }
            }
            if (!fits || (shapeGrade && !attempted.emplace(changed,delta).second)) continue;
            std::set<XY> touched;
            for (const auto at : changed) for (int k = 0; k < 4; ++k)
                touched.emplace(at.first-MapGenHills::X[k],at.second-MapGenHills::Y[k]);
            struct Adjustment { MapCell* cell; MapCell before; int level, slope; };
            std::vector<Adjustment> adjustments;
            for (const auto at : touched) {
                auto* cell = cells.at(at);
                int heights[4];
                for (int k = 0; k < 4; ++k) {
                    const auto xy = cornerAt(at,k);
                    heights[k] = cell->Level+MapGenHills::Corners[cell->SlopeIndex][k]
                        +(changed.count(xy) ? delta : 0);
                }
                const int slope = MapGenHills::Pattern(heights);
                if (slope < 0 || (slope && !TileCellHasFrame(rampBaseIndex_+slope-1,0))) {
                    fits = false;
                    break;
                }
                adjustments.push_back({cell,*cell,*(std::min_element)(std::begin(heights),std::end(heights)),slope});
            }
            if (!fits) continue;
            for (const auto& edit : adjustments) {
                edit.cell->IsoTileTypeIndex = edit.slope ? rampBaseIndex_+edit.slope-1 : clearTileIndex_;
                edit.cell->Height = 0;
                edit.cell->Level = static_cast<uint8_t>(edit.level);
                edit.cell->SlopeIndex = static_cast<uint8_t>(edit.slope);
            }
            if ((!straightenLimit && shapeGrade && straightGrade()>=initialGrade) || (fitsRoute && !fitsRoute())) {
                for (const auto& edit : adjustments) *edit.cell = edit.before;
                if(shapeGrade) continue;
                // The caller now checks the original placement against this route.
                return false;
            }
            DiagLog("DRY-RAMP-TREAD at=%d,%d changed=%zu",anchorX,anchorY,adjustments.size());
            return true;
        }
    }
    return false;
}

void RandomMapGenerator::RecordBridge(int x,int y,int dx,int dy,int length)
{
    placedBridges_.push_back({static_cast<int16_t>(x+dx*length/2+dy),
                              static_cast<int16_t>(y+dy*length/2+dx)});
}

bool RandomMapGenerator::FitCliffRampAt(MapRegion* owner, MapCell* highCell, int lowId, int span,
                                       CellStruct downhill, const std::function<bool()>& fitsRoute)
{
    if (!owner || !highCell || !workCells_ || (!config_.connectivity && !requiredRamp_) || EnvFlagSet("RMG_NOSTRAIGHTRAMP")
        || highCell->Level != owner->level || !IsPlaceholderTile(highCell)
        || slopeSetPiecesIndex_<0 || rampBaseIndex_<0) return false;
    const int x=CellX(highCell), y=CellY(highCell);
    if (WorkAt(x,y).data[14]!=owner->id || !RampPlacementAllowed(x,y,owner->id,owner->level)) return false;
    std::array<int,4> neighbors{};
    std::array<int,4> faceOwner{-1,-1,-1,-1};
    size_t count = 0;
    bool corner = false;
    for (int d=0; d<8; d+=2) {
        const int dx=kDirX[d],dy=kDirY[d];
        if ((downhill.X || downhill.Y) && (dx!=downhill.X || dy!=downhill.Y)) continue;
        const int xx=x+dx, yy=y+dy;
        const auto* c=GetCellAt(xx,yy);
        if (!c || c->Level != owner->level-4 || IsWaterTile(c)) continue;
        const int id=WorkAt(xx,yy).data[14];
        if (lowId>=0 && lowId!=id) continue;
        const auto* region=FindRegionById(id);
        if (!region || region->waterFamily || region->level!=c->Level) continue;
        faceOwner[d/2]=id;
        if (std::find(neighbors.begin(),neighbors.begin()+count,id)==neighbors.begin()+count) neighbors[count++]=id;
        // A turn in the existing lip makes native angled flanks the first
        // candidates. On a uniform face the independent parallel flanks
        // usually fit without any trial writes by the old builders.
        for (const int side : {-1,1}) {
            const auto* inner=GetCellAt(x-3*dy*side,y+3*dx*side);
            const auto* outer=GetCellAt(xx-3*dy*side,yy+3*dx*side);
            corner |= (inner && inner->Level==owner->level-4) || (outer && outer->Level==owner->level);
        }
    }
    if (!count) return false;
    if (!fitsRoute && !downhill.X && !downhill.Y) {
        const auto seed=CoordHash(x,y,config_.mapRngSeed ^ 0xE62A17u);
        // Walk the existing four-level rim before proposing a long bend.
        // The temporary grade can only use these two linked banks. This also
        // lets a rim turn back in the same direction it started in.
        if (span>8 && corner && seed%3u==0) for (int face=0; face<4; ++face) {
            const int target=faceOwner[face];
            if (target<0) continue;
            const auto followsBank=[&](XY vertex,int outward) {
                const auto top=MapGenContours::RimLandCell(vertex,outward);
                const auto* upper=GetCellAt(top.first,top.second);
                if (!upper || upper->Level!=owner->level || !IsPlaceholderTile(upper)
                    || WorkAt(top.first,top.second).data[14]!=owner->id) return false;
                const int bx=top.first+kDirX[2*outward],by=top.second+kDirY[2*outward];
                const auto* lower=GetCellAt(bx,by);
                return lower && lower->Level==owner->level-4 && IsPlaceholderTile(lower)
                    && !IsWaterTile(lower) && WorkAt(bx,by).data[14]==target;
            };
            constexpr XY corners[]{{0,0},{1,0},{1,1},{0,1}};
            XY at{x+corners[face].first,y+corners[face].second};
            std::vector<XY> guide{at};
            std::vector<XY> visited{at};
            int outward=face, turn=0, leg=0;
            const int desired=seed&4u ? 4 : 3;
            for (int distant=0; distant<44; ++distant) {
                const int travel=2*((outward+1)%4);
                const XY next{at.first+kDirX[travel],at.second+kDirY[travel]};
                if (std::find(visited.begin(),visited.end(),next)!=visited.end()) break;
                at=next;
                visited.push_back(at);
                ++leg;
                if (std::abs(turn)>=desired && leg>=4
                    && std::abs(at.first-guide.front().first)+std::abs(at.second-guide.front().second)>=7) {
                    guide.push_back(at);
                    const auto kit=NativeGuidedRamp(CaptureTerrainCatalogue(),slopeSetPiecesIndex_,guide,true);
                    if (!kit.flanks.empty()
                        && FitNativeDryRamp(owner,target,{x,y},{0,0},kit.flanks,kit.tread,false,false,{})) return true;
                    break;
                }
                int nextOut=-1;
                for (const int offset : {1,0,3}) {
                    const int side=(outward+offset)%4;
                    if (followsBank(at,side)) {nextOut=side;break;}
                }
                if (nextOut<0) break;
                if (nextOut==outward) continue;
                if (leg<3) break;
                turn+=(nextOut-outward+4)%4==1 ? 1 : -1;
                outward=nextOut;
                guide.push_back(at);
                leg=0;
            }
        }
        // Both sides of an existing spur can face the same way along the
        // cliff. Survey the opposite bank before offering a full return.
        // This cannot create a new spur merely to house a ramp.
        if (corner || span>8) for (int face=0; face<4; ++face) {
            const int target=faceOwner[face];
            if (target<0) continue;
            const int nx=kDirX[face*2],ny=kDirY[face*2];
            for (int width : {7+static_cast<int>(seed%3),6}) {
                const auto* middle=GetCellAt(x-nx*3,y-ny*3);
                const auto* lower=GetCellAt(x-nx*width,y-ny*width);
                if (!middle || middle->Level!=owner->level || !lower || lower->Level!=owner->level-4
                    || WorkAt(x-nx*width,y-ny*width).data[14]!=target) continue;
                const auto scene=CaptureTerrainCatalogue();
                for (int outward : {(face+1)%4,(face+3)%4}) {
                    const int inside=outward^2;
                    const bool reverses = -kDirY[inside*2]*nx+kDirX[inside*2]*ny>0;
                    const XY origin=reverses ? XY{x-(width-1)*nx,y-(width-1)*ny} : XY{x,y};
                    const auto kit=NativeReturnRamp(scene,slopeSetPiecesIndex_,outward,width-1,
                        4+static_cast<int>((seed>>5)%4),0,seed,true);
                    if (!kit.flanks.empty()
                        && FitNativeDryRamp(owner,target,{x,y},origin,kit.flanks,kit.tread,false,false,{})) return true;
                }
            }
        }
        struct Corner { int first, second; CliffTurn turn; };
        constexpr Corner turns[]{{2,3,CliffTurn::SouthWest},{3,0,CliffTurn::NorthWest},
            {0,1,CliffTurn::NorthEast}};
        for (const auto& turn : turns) {
            const int target=faceOwner[turn.first];
            if (target<0 || target!=faceOwner[turn.second]) continue;
            const XY elbow{x+kDirX[2*turn.first]+kDirX[2*turn.second],
                y+kDirY[2*turn.first]+kDirY[2*turn.second]};
            // The two faces share an original corner. Survey native flank
            // placements on both axes while the high and low banks exist.
            const int increase=(std::max)(0,(span-8)/2);
            const auto kit=NativeCornerRamp(slopeSetPiecesIndex_,turn.turn,elbow,5+increase,6+increase);
            if (!kit.flanks.empty()
                && FitNativeDryRamp(owner,target,{x,y},{0,0},kit.flanks,kit.tread,false,span>8,{})) return true;
        }
    }
    const CellStruct crest{static_cast<int16_t>(x),static_cast<int16_t>(y)};
    const bool preferCorner=corner && !fitsRoute;
    if (preferCorner)
        for (size_t i=0;i<count;++i)
            if (CarveRampAt(owner,crest,neighbors[i],.5f,span)) return true;
    if (StraightRampAt(owner,highCell,lowId,false,span,downhill,fitsRoute)) return true;
    if (!preferCorner)
        for (size_t i=0;i<count;++i)
            if (CarveRampAt(owner,crest,neighbors[i],.5f,span,fitsRoute)) return true;
    return false;
}

namespace
{
    const DryCliffPalette& DryRampWalls()
    {
        static const DryCliffPalette palette = [] {
            std::vector<int> slots(40);
            std::iota(slots.begin(), slots.end(), 1);
            return DryCliffPalette(slots, MicroCliffLinks);
        }();
        return palette;
    }

    MicroCliffEnd AcrossRampFlank(const Snapshot& catalogue,const Placement& part)
    {
        constexpr int dx[]{0,1,0,-1}, dy[]{-1,0,1,0};
        const auto end = MicroRampEnd(catalogue.shapes.at(part.tile).slot);
        if (end.dir < 0) return end;
        return {part.x+end.x+dx[end.dir],part.y+end.y+dy[end.dir],end.dir^2,end.side};
    }

    int CliffReturnRimDistance(XY at,MicroCliffEnd first,MicroCliffEnd last,
        const std::vector<MapGenContours::RimEdge>& rim,size_t length)
    {
        const auto distance = [&](XY other) {
            return (std::max)(std::abs(at.first-other.first),std::abs(at.second-other.second));
        };
        int nearest = (std::min)(distance({first.x,first.y}),distance({last.x,last.y}));
        for (size_t i = 0; i < (std::min)(length,rim.size()); ++i)
            nearest = (std::min)(nearest,distance(MapGenContours::RimLandCell(rim[i].corner,rim[i].outward)));
        return nearest;
    }
}

// Keep the complete cliff socket beside a grade. Once a planned dry mate
// has been installed in the draft, its native port still has to agree.
bool RandomMapGenerator::DryRampTerminalsFit(const Snapshot& catalogue, const std::vector<Placement>& flanks,
    std::vector<Placement>* approaches, std::vector<Placement>* mates, const Placement* firstMate) const
{
    const auto& dryWalls = DryRampWalls();
    const auto wallFits = [&](const DryCliffPalette::Turn& wall, MicroCliffEnd entry, int datum) {
        const int x = entry.x-wall.entry.x, y = entry.y-wall.entry.y;
        const auto* anchor = GetCellAt(x,y);
        if (!anchor || !IsPlaceholderTile(anchor) || anchor->SlopeIndex)
            return false;
        const auto shape = catalogue.shapes.find(shoreTileIndex_+wall.slot-1);
        if (shape == catalogue.shapes.end() || shape->second.frames.empty()) return false;
        for (const auto& frame : shape->second.frames) {
            const auto* ground = GetCellAt(x+frame.x,y+frame.y);
            if (!ground || ground->SlopeIndex || (ground->Level != datum
                && (frame.z < 4 || ground->Level != datum+frame.z))) return false;
        }
        return CliffFootprintFits(anchor,wall.slot,datum);
    };
    for (const auto& part : flanks) {
        const auto entry = AcrossRampFlank(catalogue,part);
        if (entry.dir < 0) continue;
        const XY next{entry.x,entry.y};
        const auto* adjacent = GetCellAt(next.first,next.second);
        if (!adjacent || IsPendingPlateauWaterFootprint(next.first,next.second)) continue;
        // A dry cell can be reserved for the waterfall approach. Its
        // reservation cannot substitute for the cliff image at the port.
        const auto attached = catalogue.shapes.find(adjacent->IsoTileTypeIndex);
        if (attached != catalogue.shapes.end() && !IsBigRampPiece(adjacent)) {
            if (attached->second.kind != Kind::Cliff) continue;
            const auto& art = attached->second;
            const auto frame = std::find_if(art.frames.begin(),art.frames.end(),[&](const Frame& f) {
                return f.sub == adjacent->Height;
            });
            if (frame == art.frames.end() || adjacent->Level-frame->z != part.datum) return false;
            const bool fits = std::any_of(art.ports.begin(),art.ports.end(),[&](const Port& port) {
                return port.domain == Domain::Cliff && port.x == frame->x && port.y == frame->y
                    && port.dir == entry.dir && port.side == entry.side;
            });
            if (!fits) return false;
            if (approaches) approaches->push_back({next.first-frame->x,next.second-frame->y,art.tile,part.datum,true});
            continue;
        }

        if (IsBigRampPiece(adjacent)) {
            const auto shape = catalogue.shapes.find(adjacent->IsoTileTypeIndex);
            if (shape == catalogue.shapes.end()) return false;
            const auto peer = MicroRampEnd(shape->second.slot);
            const auto frame = std::find_if(shape->second.frames.begin(),shape->second.frames.end(),[&](const Frame& f) {
                return f.sub == adjacent->Height;
            });
            if (frame != shape->second.frames.end() && peer.dir == entry.dir && peer.side == entry.side
                && frame->x == peer.x && frame->y == peer.y && adjacent->Level-frame->z == part.datum) {
                if (approaches) approaches->push_back({next.first-frame->x,next.second-frame->y,
                    adjacent->IsoTileTypeIndex,part.datum,true});
                continue;
            }
            return false;
        }

        const auto& candidates = dryWalls.Entering(entry);
        // The first cliff may fit the flank in isolation and still point
        // its free port at ground with no native continuation. Prove the
        // next complete image while another ramp position can still win.
        const auto continues = [&](const DryCliffPalette::Turn& first) {
            const int ax = entry.x-first.entry.x, ay = entry.y-first.entry.y;
            const auto end = first.exit;
            const MicroCliffEnd nextPort{ax+end.x+kDirX[2*end.dir],ay+end.y+kDirY[2*end.dir],end.dir^2,end.side};
            const auto* peer = GetCellAt(nextPort.x,nextPort.y);
            if (!peer || IsWaterTile(peer) || IsShoreTile(peer)
                || IsPendingPlateauWaterFootprint(nextPort.x,nextPort.y)) return true;
            const auto& firstShape = catalogue.shapes.at(shoreTileIndex_+first.slot-1);
            const Port exit{end.x,end.y,end.dir,end.side};
            const auto attached = catalogue.shapes.find(peer->IsoTileTypeIndex);
            if (attached != catalogue.shapes.end() && IsCliffStructure(attached->second.kind)) {
                const auto& shape = attached->second;
                const auto member = std::find_if(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                    return frame.sub == peer->Height;
                });
                if (member == shape.frames.end() || peer->Level-member->z != part.datum) return false;
                return std::any_of(shape.ports.begin(),shape.ports.end(),[&](const Port& port) {
                    return port.x == member->x && port.y == member->y && port.dir == nextPort.dir
                        && port.side == nextPort.side && CompatibleCliffPorts(firstShape,exit,shape,port);
                });
            }
            const auto& nextWalls = dryWalls.Entering(nextPort);
            return std::any_of(nextWalls.begin(),nextWalls.end(),[&](const auto& wall) {
                if (!wallFits(wall,nextPort,part.datum)) return false;
                const int bx = nextPort.x-wall.entry.x, by = nextPort.y-wall.entry.y;
                const auto& frames = catalogue.shapes.at(shoreTileIndex_+wall.slot-1).frames;
                return std::none_of(frames.begin(),frames.end(),[&](const Frame& second) {
                    return std::any_of(firstShape.frames.begin(),firstShape.frames.end(),[&](const Frame& frame) {
                        return ax+frame.x == bx+second.x && ay+frame.y == by+second.y;
                    });
                });
            });
        };
        const auto mate = std::find_if(candidates.begin(),candidates.end(),[&](const auto& wall) {
            if (firstMate && (firstMate->tile != shoreTileIndex_+wall.slot-1
                || firstMate->x != entry.x-wall.entry.x || firstMate->y != entry.y-wall.entry.y)) return false;
            return wallFits(wall,entry,part.datum) && continues(wall);
        });
        if (mate == candidates.end()) {
            DiagLog("RAMP-FIT no dry wall at terminal (%d,%d) datum=%d",next.first,next.second,part.datum);
            return false;
        }
        // Use the already verified mate when the generic height mask sees
        // no suitable image. A matching natural choice is preferred below.
        if (mates) mates->push_back({entry.x-mate->entry.x,entry.y-mate->entry.y,
            shoreTileIndex_+mate->slot-1,part.datum,true});
        if (!approaches) continue;

        // Survey the actual native pieces the ordinary wall phase selects
        // for this heightfield. A short approach is enough to tell whether
        // the flank and tread complete a long straight wall. Stop where an
        // authored bank or a more complex joint takes over the placement.
        auto frontier = entry;
        constexpr int ApproachPieces = 6;
        for (int n = 0; n < ApproachPieces; ++n) {
            const auto& choices = dryWalls.Entering(frontier);
            auto chosen = std::find_if(choices.begin(),choices.end(),[&](const auto& wall) {
                const auto* anchor = GetCellAt(frontier.x-wall.entry.x,frontier.y-wall.entry.y);
                if (!anchor || !wallFits(wall,frontier,part.datum) || (!n && !continues(wall))) return false;
                const int natural = CliffSlotForHeightfield(anchor,false);
                return natural == wall.slot || (natural && CliffSingleSlot(natural) == wall.slot
                    && !CliffFootprintFits(anchor,natural,part.datum));
            });
            if (chosen == choices.end()) break;
            const int x = frontier.x-chosen->entry.x, y = frontier.y-chosen->entry.y;
            if (n == 0 && chosen->exit.dir != (frontier.dir^2)) {
                // Clearing or correcting the neighbouring crest can turn a
                // corner into a straight wall on the same real footprint.
                // Test that approach too while the tread can still turn.
                const auto& frames = catalogue.shapes.at(shoreTileIndex_+chosen->slot-1).frames;
                const auto straight = std::find_if(choices.begin(),choices.end(),[&](const auto& wall) {
                    if (wall.exit.dir != (frontier.dir^2) || wall.exit.side != frontier.side
                        || wall.entry.x != chosen->entry.x || wall.entry.y != chosen->entry.y
                        || !wallFits(wall,frontier,part.datum) || !continues(wall)) return false;
                    const auto& alternative = catalogue.shapes.at(shoreTileIndex_+wall.slot-1).frames;
                    return std::equal(frames.begin(),frames.end(),alternative.begin(),alternative.end(),
                        [](const Frame& a,const Frame& b) { return std::tie(a.x,a.y,a.z)==std::tie(b.x,b.y,b.z); });
                });
                if (straight != choices.end()) chosen = straight;
            }
            if (std::any_of(approaches->begin(),approaches->end(),[&](const auto& existing) {
                return existing.x == x && existing.y == y;
            })) break;
            approaches->push_back({x,y,shoreTileIndex_+chosen->slot-1,part.datum,true});
            if (mates && !n) mates->back() = approaches->back();
            const auto exit = chosen->exit;
            frontier = {x+exit.x+kDirX[2*exit.dir],y+exit.y+kDirY[2*exit.dir],exit.dir^2,exit.side};
        }
    }
    return true;
}

bool RandomMapGenerator::FinishDryRampTread(const std::vector<MapCell*>& grade, int high, int x, int y,
    const std::function<bool()>& fitsRoute, std::vector<XY>& landings, bool bankAlreadyProved,
    std::vector<Placement>* approvedWalls, DryRampRimPlan* rim)
{
    const auto reject = [&](const char* step) {
        if (fitsRoute && MapGenTiming::DetailEnabled())
            std::printf("HIGHWAY-ELEVATION-KIT at=%d,%d cells=%zu failed=%s\n",x,y,grade.size(),step);
        return false;
    };
    if (!bankAlreadyProved && !FitDryRampFootprint(grade,high)) return reject("bank-grade");
    if (high <= kMaxTerrainLevel-4) {
        // A lower tread can fit both of its banks and still sit directly
        // under the facade of the next terrace. Test that untouched upper
        // height edge with the same native pieces used by the cliff pass.
        const auto blocksUpperWall = [&](const MapCell* cell) {
            if (!IsRampArtCell(cell)) return false;
            const int x = CellX(cell), y = CellY(cell);
            for (int d=0; d<8; d+=2) {
                const int dx=kDirX[d], dy=kDirY[d];
                const auto* foot = GetCellAt(x+dx,y+dy);
                const auto* crest = GetCellAt(x+2*dx,y+2*dy);
                if (!foot || !crest || foot->Level!=high || crest->Level!=high+4
                    || foot->SlopeIndex || crest->SlopeIndex || !IsPlaceholderTile(foot) || !IsPlaceholderTile(crest)
                    || IsPendingPlateauWaterFootprint(x+dx,y+dy) || IsPendingPlateauWaterFootprint(x+2*dx,y+2*dy)) continue;
                if (!IsCliffWallRiding(x+dx,y+dy,high+4)) continue;
                const int slot = CliffSlotForHeightfield(foot,false);
                if (slot && CliffPieceHitsRamp(foot,slot) && CliffPieceHitsRamp(foot,CliffSingleSlot(slot))) return true;
            }
            return false;
        };
        if (std::any_of(grade.begin(),grade.end(),blocksUpperWall)) {
            if (MapGenTiming::DetailEnabled())
                std::printf("RAMP-FIT-TERRACE at=%d,%d failed=upper-wall-clearance\n",x,y);
            return reject("upper-wall-clearance");
        }
    }
    auto local=CaptureTerrainCatalogue();
    Audit art;
    bool hasAdjacentShore = false;
    for (const auto* cell : grade) {
        const XY at{CellX(cell),CellY(cell)};
        local.cells.emplace(at,Cell{cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex});
        for (int d=0; d<8; ++d) {
            const XY neighbor{at.first+kDirX[d],at.second+kDirY[d]};
            const auto* shore = GetCellAt(neighbor.first,neighbor.second);
            if (!IsShoreTile(shore) || IsPendingPlateauWaterFootprint(neighbor.first,neighbor.second)) continue;
            hasAdjacentShore = true;
            local.cells.emplace(neighbor,Cell{shore->IsoTileTypeIndex,shore->Height,shore->Level,shore->SlopeIndex});
        }
        const auto shape=local.shapes.find(cell->IsoTileTypeIndex);
        if (shape==local.shapes.end() || shape->second.kind!=Kind::Ramp) continue;
        const auto& frames=shape->second.frames;
        const auto frame=std::find_if(frames.begin(),frames.end(),[&](const Frame& f){return f.sub==cell->Height;});
        if (frame==frames.end()) return false;
        const Placement part{at.first-frame->x,at.second-frame->y,cell->IsoTileTypeIndex,cell->Level-frame->z,true};
        if (rejectedRampWings_.count({part.x,part.y,part.tile,part.datum})) return false;
        const auto key=[](const Placement& p){return std::tie(p.x,p.y,p.tile);};
        auto pos=std::lower_bound(art.pieces.begin(),art.pieces.end(),part,[&](const auto& a,const auto& b) {
            return key(a)<key(b);
        });
        if (pos==art.pieces.end() || key(*pos)!=key(part)) art.pieces.insert(pos,part);
    }
    for (const auto& part : art.pieces) {
        for (const auto& frame : local.shapes.at(part.tile).frames) {
            const auto cell=local.cells.find({part.x+frame.x,part.y+frame.y});
            if (cell==local.cells.end() || cell->second.tile!=part.tile || cell->second.sub!=frame.sub
                || cell->second.level!=part.datum+frame.z) return false;
        }
    }
    // The newly offered ramp checks its own wings below. Also check the
    // reverse direction: an existing wing or bridgehead can point into
    // the new tread. A native mate can share it; a plain slope body cannot.
    const auto cliffPortAt = [](const Shape& shape,const MapCell& cell,int dir) -> const Port* {
        const auto frame = std::find_if(shape.frames.begin(),shape.frames.end(),[&](const Frame& f) {
            return f.sub == cell.Height;
        });
        if (frame == shape.frames.end()) return nullptr;
        const auto port = std::find_if(shape.ports.begin(),shape.ports.end(),[&](const Port& p) {
            return p.domain == Domain::Cliff && p.dir == dir && p.x == frame->x && p.y == frame->y;
        });
        return port == shape.ports.end() ? nullptr : &*port;
    };
    for (const auto* cell : grade) {
        if (!cell->SlopeIndex && IsPlaceholderTile(cell)) continue;
        const auto piece = local.shapes.find(cell->IsoTileTypeIndex);
        for (int dir = 0; dir < 4; ++dir) {
            const XY at{CellX(cell)+kDirX[dir*2],CellY(cell)+kDirY[dir*2]};
            const auto* neighbor = GetCellAt(at.first,at.second);
            if (!neighbor || local.cells.count(at)) continue;
            const auto fixed = local.shapes.find(neighbor->IsoTileTypeIndex);
            if (fixed == local.shapes.end() || (fixed->second.kind != Kind::Ramp && fixed->second.kind != Kind::HighBridge)) continue;
            const auto* incoming = cliffPortAt(fixed->second,*neighbor,dir^2);
            if (!incoming) continue;
            const auto* outgoing = piece == local.shapes.end() ? nullptr : cliffPortAt(piece->second,*cell,dir);
            if (!outgoing || incoming->side != outgoing->side
                || !CompatibleCliffPorts(fixed->second,*incoming,piece->second,*outgoing)) return reject("existing-cliff-terminal");
            const auto* neighborFrame = TileCellAttrAt(neighbor->IsoTileTypeIndex,neighbor->Height);
            const auto* newFrame = TileCellAttrAt(cell->IsoTileTypeIndex,cell->Height);
            if (!neighborFrame || !newFrame || (neighbor->Level-neighborFrame->heightOffset+incoming->datum)
                != (cell->Level-newFrame->heightOffset+outgoing->datum)) return reject("existing-cliff-datum");
        }
    }
    const auto leavesBeach = [&] {
        if (!hasAdjacentShore) return true;
        std::map<XY,int> blockedByFlank;
        const auto beach = ShoreBeachCells(local,nullptr,&blockedByFlank);
        return blockedByFlank.empty() && std::none_of(grade.begin(),grade.end(),[&](const auto* cell) {
            return cell->SlopeIndex && beach.count({CellX(cell),CellY(cell)}) != 0;
        });
    };
    // An ordinary grade and an existing native shore can both fit in empty
    // cells but compete for the same flat beach. Prove the actual collar
    // before any later repair starts searching for a new shoreline.
    if (!leavesBeach()) {
        DiagLog("RAMP-FIT beach clearance at anchor=(%d,%d)",x,y);
        return reject("beach-clearance");
    }
    // Keep the cliff returns on both sides of a lower road section usable.
    // An optional ramp from the side can merge their two high banks and
    // leave no continuous wall back to one of the fixed road wings.
    if (!fitsRoute && regionalLayoutDraft_ && !local.roadShapes.empty()) {
        const auto pavedRise = [&](int xx,int yy,bool alongX,int outward) {
            const auto* cell = GetCellAt(xx,yy);
            if (!cell || cell->Level > high-3 || !cell->SlopeIndex
                || cell->SlopeIndex >= std::size(MapGenHills::Corners)) return false;
            const auto road = local.roadShapes.find(cell->IsoTileTypeIndex);
            if (road == local.roadShapes.end() || road->second.family < 0) return false;
            const auto& h = MapGenHills::Corners[cell->SlopeIndex];
            const int rise = alongX ? h[1]+h[2]-h[0]-h[3] : h[2]+h[3]-h[0]-h[1];
            return outward*rise > 0;
        };
        // Two three-cell approaches cover the seats of the opposing road
        // wings. A longer low stretch leaves room for a separate return.
        constexpr int ReturnSpan = 6;
        const auto crossesRoadReturns = [&](bool alongX,int offset) {
            const int roadX = x + (!alongX ? offset : 0);
            const int roadY = y + (alongX ? offset : 0);
            const auto rises = [&](int direction) {
                for (int step = 0; step <= ReturnSpan; ++step)
                    if (pavedRise(roadX+alongX*step*direction,roadY+!alongX*step*direction,alongX,direction))
                        return true;
                return false;
            };
            return rises(-1) && rises(1);
        };
        for (int offset = -ReturnSpan; offset <= ReturnSpan; ++offset)
            if (crossesRoadReturns(true,offset) || crossesRoadReturns(false,offset))
                return reject("paved-valley-return");
    }
    // Check the same cells that the accepted wing will reserve for
    // the cliff solver. Include the road's approved, deferred wall art.
    const auto& fixed = frozenTerrainReservations_;
    const auto hasConflictingReservation = [&](XY at, int datum) {
        if (!fixed) return false;
        const auto existing = fixed->rampApproach.find(at);
        return fixed->FixedFrame(at) || fixed->sockets.count(at)
            || (existing != fixed->rampApproach.end() && existing->second != datum);
    };
    for (const auto& wing : art.pieces) {
        const auto end = MicroRampEnd(local.shapes.at(wing.tile).slot);
        if (end.dir < 0) continue;
        const auto approach = CliffRampApproachArea(wing.x+end.x,wing.y+end.y,end.dir);
        for (const auto at : approach) {
            const auto* ground = GetCellAt(at.first,at.second);
            if (!ground) return reject("cliff-terminal-clearance");
            const auto existing = local.shapes.find(ground->IsoTileTypeIndex);
            const bool ordinaryWall = existing != local.shapes.end() && existing->second.kind == Kind::Cliff;
            if ((!IsPlaceholderTile(ground) && !ordinaryWall) || ground->SlopeIndex || ground->OverlayTypeIndex >= 0
                || ground->Level < wing.datum || ground->Level > wing.datum+4
                || (ground->AltFlags & AltCellFlags_ContainsBuilding) || IsStartClearArea(at.first,at.second)
                || IsReservedWaterfallApron(at.first,at.second) || IsPendingPlateauWaterFootprint(at.first,at.second)
                || std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),at)
                || (regionalLayoutDraft_ && regionalLayoutDraft_->pendingRoadContourCells.count(at))
                || hasConflictingReservation(at,wing.datum)) {
                if (MapGenTiming::DetailEnabled()) std::printf("RAMP-APPROACH-BLOCKED at=%d,%d wing=%d,%d tile=%d/%d\n",
                    at.first,at.second,wing.x,wing.y,wing.tile,ground->IsoTileTypeIndex);
                return reject("cliff-terminal-clearance");
            }
            // The next terrace needs a foot outside the reserved seats. A
            // high cell alongside the reservation can put its lower frame
            // inside the mouth even though the approach itself fits.
            if (!fitsRoute) for (int d = 0; d < 8; d += 2) {
                const auto* neighbor = GetCellAt(at.first+kDirX[d],at.second+kDirY[d]);
                if (neighbor && IsPlaceholderTile(neighbor) && !neighbor->SlopeIndex
                    && neighbor->Level > wing.datum+4) return reject("upper-wall-at-terminal");
            }
        }
    }
    std::vector<Placement> approaches;
    if (!DryRampTerminalsFit(local,art.pieces,&approaches,approvedWalls)) return reject("cliff-terminal");
    // A real flank can join a previously reserved ramp directly. Reuse
    // those ramps' recorded footprints to read both wings and the actual
    // +2 tread. A port match alone does not prove the combined contour.
    std::vector<XY> linkedPorts;
    std::set<XY> knownPorts;
    const auto copyRampCell = [&](XY at) {
        const auto* cell = GetCellAt(at.first,at.second);
        if (!cell || !IsRampArtCell(cell)) return;
        const auto saved = local.cells.emplace(at,Cell{cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex});
        if (!saved.second || !IsBigRampPiece(cell)) return;
        const auto shape = local.shapes.find(cell->IsoTileTypeIndex);
        if (shape == local.shapes.end()) return;
        const auto end = MicroRampEnd(shape->second.slot);
        if (end.dir < 0) return;
        const auto frame = std::find_if(shape->second.frames.begin(),shape->second.frames.end(),[&](const Frame& f) {
            return f.sub == cell->Height;
        });
        if (frame == shape->second.frames.end() || frame->x != end.x || frame->y != end.y) return;
        const XY peer{at.first+kDirX[2*end.dir],at.second+kDirY[2*end.dir]};
        if (!local.cells.count(peer) && IsBigRampPiece(GetCellAt(peer.first,peer.second)) && knownPorts.insert(peer).second)
            linkedPorts.push_back(peer);
    };
    for (const auto& approach : approaches) {
        const auto& shape = local.shapes.at(approach.tile);
        if (shape.kind == Kind::Ramp) {
            const auto end = MicroRampEnd(shape.slot);
            const XY port{approach.x+end.x,approach.y+end.y};
            if (knownPorts.insert(port).second) linkedPorts.push_back(port);
            for (const auto& frame : shape.frames) copyRampCell({approach.x+frame.x,approach.y+frame.y});
        } else {
            for (const auto& port : shape.ports) {
                if (port.domain != Domain::Cliff) continue;
                const XY at{approach.x+port.x+kDirX[2*port.dir],approach.y+port.y+kDirY[2*port.dir]};
                if (!local.cells.count(at) && IsBigRampPiece(GetCellAt(at.first,at.second)) && knownPorts.insert(at).second)
                    linkedPorts.push_back(at);
            }
        }
    }
    if (!linkedPorts.empty()) {
        std::vector<bool> copied(rampTransactions_.size());
        const auto coordinates = [](const RampCellBackup& backup) { return XY{CellX(&backup.cell),CellY(&backup.cell)}; };
        for (size_t i=0; i<linkedPorts.size(); ++i) {
            const auto at = linkedPorts[i];
            for (size_t j=0; j<rampTransactions_.size(); ++j) {
                const auto& footprint = rampTransactions_[j].before;
                if (copied[j] || std::none_of(footprint.begin(),footprint.end(),[&](const auto& c) { return coordinates(c)==at; })) continue;
                copied[j] = true;
                for (const auto& c : footprint) copyRampCell(coordinates(c));
            }
        }
    }
    const bool linked = !linkedPorts.empty();
    Audit projected = linked ? SurveyCliffContourImages(local) : art;
    for (const auto& wall : approaches) {
        const auto& shape = local.shapes.at(wall.tile);
        if (shape.kind == Kind::Ramp) continue;
        if (std::any_of(shape.frames.begin(),shape.frames.end(),[&](const auto& frame) {
            return local.cells.count({wall.x+frame.x,wall.y+frame.y}) != 0;
        })) continue;
        for (const auto& frame : shape.frames) local.cells.emplace({wall.x+frame.x,wall.y+frame.y},
            Cell{wall.tile,frame.sub,wall.datum+frame.z,frame.ramp});
        projected.pieces.push_back(wall);
    }
    if (linked) std::sort(projected.pieces.begin(),projected.pieces.end(),[](const Placement& a,const Placement& b) {
        return std::tie(a.x,a.y,a.tile) < std::tie(b.x,b.y,b.tile);
    });
    const auto newWing = [&](int x,int y,int datum) {
        return std::any_of(art.pieces.begin(),art.pieces.end(),[&](const Placement& part) {
            return part.x==x && part.y==y && part.datum==datum;
        });
    };
    const auto checkDirection=[&](const Audit& pieces, bool includeApproach) {
        for (const auto* cell : grade)
            local.cells.at({CellX(cell),CellY(cell)})={cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex};
        RampFlankPairs crossings;
        const auto runs = CliffDirectionRuns(local,pieces,&crossings);
        if (!includeApproach) return runs.empty() && crossings.size()==1;
        const bool crossesRamp = std::any_of(runs.begin(),runs.end(),[&](const auto& run) {
            return std::any_of(run.steps.begin(),run.steps.end(),[&](const auto& step) {
                const auto& piece = step.piece;
                // Count only the half-cell leads belonging to a reported
                // row of directly connected ramps.
                return local.shapes.at(piece.tile).kind == Kind::Ramp && newWing(piece.x,piece.y,piece.datum);
            });
        });
        if (crossesRamp) return false;
        if (!linked) return crossings.size()==1;
        return std::count_if(crossings.begin(),crossings.end(),[&](const auto& pair) {
            return newWing(pair[0],pair[1],pair[2]) && newWing(pair[3],pair[4],pair[5]);
        }) == 1;
    };
    const auto fits=[&] {
        return FitDryRampFootprint(grade,high) && checkDirection(art,false) && leavesBeach()
            && (!fitsRoute || fitsRoute());
    };
    // The native limbs must join across one physical +2 tread. A bend can
    // also break up a row of directly connected neighbouring crossings.
    const bool needsBend=!checkDirection(art,false);
    const bool needsApproachTurn = projected.pieces.size() != art.pieces.size() && !checkDirection(projected,true);
    const auto fitsApproach = [&] { return checkDirection(projected,true) && fits(); };
    // Try a bend before rejecting a new opening that would extend a straight
    // row of ramps, while its own tread is still editable.
    const bool turned = needsApproachTurn && VaryDryRampTread(grade,high,x,y,fitsApproach,true);
    if (needsApproachTurn && !turned) {
        if (linked && MapGenTiming::DetailEnabled())
            std::printf("RAMP-FIT-LINKED at=%d,%d terminals=%zu failed=approach-direction\n",x,y,linkedPorts.size());
        return reject("approach-direction");
    }
    if (!turned && !VaryDryRampTread(grade,high,x,y,fits,needsBend)
        && (needsBend || (fitsRoute && !fitsRoute())))
        return reject(needsBend ? "tread-direction" : "road-profile");

    // Use separate parts of a wide tread for extra relief. The same shared
    // vertex and wheel-access proofs apply after each edit.
    if (grade.size()>=40 && config_.slopeDensity>0
        && CoordHash(x,y,config_.mapRngSeed ^ 0x85A21Bu)%100u<static_cast<unsigned>(config_.slopeDensity)) {
        const auto outer=std::max_element(grade.begin(),grade.end(),[&](const MapCell* a,const MapCell* b) {
            const auto reach=[&](const MapCell* c) { return std::abs(CellX(c)-x)+std::abs(CellY(c)-y); };
            return reach(a)<reach(b);
        });
        if (turned) VaryDryRampTread(grade,high,CellX(*outer),CellY(*outer),fitsApproach);
        else VaryDryRampTread(grade,high,CellX(*outer),CellY(*outer),fits);
    }
    const bool joined = FitDryRampFootprint(grade,high,&landings);
    if (!joined) return false;
    if (linked) {
        // Enforce the gap where this trial has actual connecting
        // frames. Unbuilt wall reaches are checked after native assembly.
        for (const auto* cell : grade)
            local.cells.at({CellX(cell),CellY(cell)})={cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex};
        if (!NativeCliffRampsSpaced(local,projected,high-4,MapGenControls::MinAdjacentCliffRampSpacing,art.pieces))
            return reject("nearby-ramp-opening");
    }

    // Few candidates can reach a previously installed opening. Look for
    // real wing ports first, including road grades installed from the
    // highway draft without a walking-ramp transaction.
    constexpr int spacing = MapGenControls::MinAdjacentCliffRampSpacing;
    std::map<XY,MicroCliffEnd> neighbors;
    std::vector<MicroCliffEnd> newEnds;
    for (const auto& wing : art.pieces) {
        const auto end = AcrossRampFlank(local,wing);
        if (end.dir < 0) continue;
        newEnds.push_back(end);
        for (int dx = -spacing; dx <= spacing; ++dx) for (int dy = -spacing; dy <= spacing; ++dy) {
            if (dx*dx+dy*dy > spacing*spacing) continue;
            const XY at{end.x+dx,end.y+dy};
            const auto* cell = GetCellAt(at.first,at.second);
            if (!IsBigRampPiece(cell)) continue;
            const auto shape = local.shapes.find(cell->IsoTileTypeIndex);
            if (shape == local.shapes.end()) continue;
            const auto port = MicroRampEnd(shape->second.slot);
            if (port.dir < 0) continue;
            const auto frame = std::find_if(shape->second.frames.begin(),shape->second.frames.end(),[&](const Frame& f) {
                return f.x == port.x && f.y == port.y && f.sub == cell->Height && cell->Level-f.z == wing.datum;
            });
            if (frame == shape->second.frames.end()) continue;
            const int ax = at.first-frame->x, ay = at.second-frame->y;
            if (std::none_of(art.pieces.begin(),art.pieces.end(),[&](const Placement& own) {
                return own.x == ax && own.y == ay && own.tile == cell->IsoTileTypeIndex;
            })) neighbors.try_emplace(at,MicroCliffEnd{
                at.first+kDirX[2*port.dir],at.second+kDirY[2*port.dir],port.dir^2,port.side});
        }
    }
    if (!neighbors.empty()) {
        // Complete native paths may be impossible precisely because the
        // gap is too tight. Measure the accepted wings on the original
        // height rim before attempting to fit any ordinary return images.
        if (!rampBoundaryLevels_.empty()) {
            const int side = size_.workSide;
            const auto gradeAt = [&](XY at) {
                const auto [px,py] = at;
                if (px < 0 || py < 0 || px >= side || py >= side) return 255;
                return static_cast<int>(rampBoundaryLevels_[px+side*py]);
            };
            const auto lowSide = [](MicroCliffEnd end) {
                return end.dir%2 ? (end.side == 1 ? 2 : 0) : (end.side == 1 ? 1 : 3);
            };
            for (const auto end : newEnds) for (const auto& [at,peer] : neighbors) {
                if (!MapGenContours::RampTerminalsTooCloseOnRim({end.x,end.y},lowSide(end),
                    {peer.x,peer.y},lowSide(peer),high,spacing,gradeAt)) continue;
                if (MapGenTiming::DetailEnabled())
                    std::printf("RAMP-FIT-SPACING at=%d,%d previous-port=%d,%d reason=short-height-rim\n",
                        x,y,at.first,at.second);
                return reject("nearby-ramp-height-rim");
            }
        }
        // Include the full native treads as well as the editable dry bank
        // between the ports. This draft does not publish ordinary images.
        int left = x, top = y, right = x, bottom = y;
        const auto include = [&](XY at) {
            left = (std::min)(left,at.first); right = (std::max)(right,at.first);
            top = (std::min)(top,at.second); bottom = (std::max)(bottom,at.second);
        };
        for (const auto& part : art.pieces) include({part.x,part.y});
        for (const auto& neighbor : neighbors) include(neighbor.first);
        auto draft = CaptureTerrainCatalogue();
        TerrainCells::Entries cells;
        for (int px = left-kRampTrialRadius; px <= right+kRampTrialRadius; ++px) {
            for (int py = top-kRampTrialRadius; py <= bottom+kRampTrialRadius; ++py) {
                const auto* cell = GetCellAt(px,py);
                if (!cell) continue;
                const XY at{px,py};
                const bool ordinaryWall = shoreTileIndex_ >= 0 && InRange(cell->IsoTileTypeIndex,shoreTileIndex_,40);
                const bool locked = (!IsPlaceholderTile(cell) && !ordinaryWall) || cell->OverlayTypeIndex >= 0
                    || (cell->AltFlags & AltCellFlags_ContainsBuilding) || IsStartClearArea(px,py)
                    || IsReservedTerrainCorridor(px,py) || IsReservedWaterfallApron(px,py)
                    || IsPendingPlateauWaterFootprint(px,py) || highwayTerrainReservation_.count(at)
                    || IsPrimaryIslandReliefReserved(px,py) || IsWoodBridgeLanding(px,py)
                    || IsHighWoodBridgeClearance(px,py) || protectedLandRouteCells_.count(at)
                    || std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),at);
                cells.push_back({at,{cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex,
                    locked,IsGreenGroundTile(cell),false,cell->OverlayTypeIndex,cell->OverlayData}});
            }
        }
        draft.cells.Assign(std::move(cells));
        if (!PendingDryRampOpeningsSpaced(draft,high-4,spacing,art.pieces)) {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            if (GetEnvironmentVariableA("RMG_CAPTURE_RAMP_ROLLBACK",nullptr,0))
                std::printf("RAMP-TERMINAL-REJECT anchor=%d,%d reason=short-native-join\n",x,y);
#endif
            return reject("nearby-ramp-opening");
        }
    }
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    static const bool traceRampTerminals = GetEnvironmentVariableA("RMG_CAPTURE_RAMP_ROLLBACK",nullptr,0) != 0;
#endif
    if (rim && !fitsRoute && !PlanDryRampRim(local,art.pieces,grade,{x,y},high-4,*rim)) {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        if (traceRampTerminals)
            std::printf("RAMP-RIM-RETURN unavailable anchor=%d,%d\n",x,y);
#endif
    }
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    if (traceRampTerminals) for (const auto& part : art.pieces) {
        const auto end = MicroRampEnd(local.shapes.at(part.tile).slot);
        if (end.dir < 0) continue;
        const XY target{part.x+end.x+kDirX[2*end.dir],part.y+end.y+kDirY[2*end.dir]};
        const auto* adjacent = GetCellAt(target.first,target.second);
        // Log the actual native mouth and its current support. The ramp
        // commit record distinguishes accepted trials from previews.
        std::printf("RAMP-TERMINAL-TRIAL anchor=%d,%d part=%d,%d,%d datum=%d target=%d,%d tile=%d level=%d\n",
            x,y,part.x,part.y,part.tile,part.datum,target.first,target.second,
            adjacent ? adjacent->IsoTileTypeIndex : -1,adjacent ? adjacent->Level : -1);
    }
#endif
    return true;
}

bool RandomMapGenerator::PlanDryRampRim(const Snapshot& catalogue,const std::vector<Placement>& wings,
    const std::vector<MapCell*>& grade,XY crest,int datum,DryRampRimPlan& plan)
{
    if (!regionalLayoutDraft_ || rampBoundaryLevels_.empty()) return true;
    using namespace MapGenContours;
    struct End {
        const Placement* wing;
        const Port* art;
        MicroCliffEnd port;
        bool needsReturn;
    };
    std::vector<End> ends;
    for (const auto& wing : wings) for (const auto& port : catalogue.shapes.at(wing.tile).ports) {
        if (port.domain != Domain::Cliff || port.dir < 0 || port.dir >= 4) continue;
        const MicroCliffEnd end{wing.x+port.x,wing.y+port.y,port.dir,port.side};
        const auto approach = CliffRampApproachArea(end.x,end.y,end.dir);
        const bool reachesOriginalBank = std::any_of(approach.begin(),approach.end(),[&](XY at) {
            const auto [x,y] = at;
            return CellExists(x,y) && rampBoundaryLevels_[x+size_.workSide*y] == datum;
        });
        ends.push_back({&wing,&port,end,!reachesOriginalBank});
    }
    if (std::none_of(ends.begin(),ends.end(),[](const End& end) { return end.needsReturn; })) return true;
    if (ends.size() != 2) return false;
    if (!rampBoundaryContours_) return false;
    const auto& contours = *rampBoundaryContours_;
    const ContourPlane plane{datum,datum+4};
    const auto first = contours.Project(plane,{ends[0].port.x,ends[0].port.y},CliffLowSide(ends[0].port));
    if (!first) return false;
    const auto last = contours.Project(plane,{ends[1].port.x,ends[1].port.y},CliffLowSide(ends[1].port),first->contour);
    if (!last) return false;
    const auto& firstEdge = contours.Edge(*first).rim;
    const auto& lastEdge = contours.Edge(*last).rim;
    const bool firstForward = ends[0].port.dir == ((firstEdge.outward+1)&3);
    if (firstForward == (ends[1].port.dir == ((lastEdge.outward+1)&3))) return false;
    int extent = 0;
    for (const auto* cell : grade)
        extent = (std::max)(extent,std::abs(CellX(cell)-crest.first)+std::abs(CellY(cell)-crest.second));
    const auto distance = contours.Distance(*first,*last,firstForward);
    if (!distance || *distance == 0 || *distance > static_cast<size_t>(4*extent+4)) return false;
    auto seat = first;
    while (seat && RimLandCell(contours.Edge(*seat).rim.corner,contours.Edge(*seat).rim.outward) != crest
        && !(*seat == *last)) seat = contours.Advance(*seat,firstForward);
    if (!seat) return false;
    const auto& crestEdge = contours.Edge(*seat).rim;
    if (RimLandCell(crestEdge.corner,crestEdge.outward) != crest) return false;
    DryRampRimPlan fitted;
    for (size_t index = 0; index < ends.size(); ++index) {
        const auto& end = ends[index];
        if (!end.needsReturn) continue;
        const auto& edge = index == 0 ? firstEdge : lastEdge;
        if (CliffRimEdge({end.port.x,end.port.y},edge.outward) == edge) continue;
        // A socket buried in the crest needs an explicit native return.
        // Leave an ordinary offset with a real low bank for the contour pass.
        const CliffRimAttachment attachment{end.port,edge.corner,edge.outward};
        TerrainCells::Entries images;
        if (!JoinFixedHighwayCliffPort(catalogue,*end.wing,*end.art,true,&attachment,&images))
            return false;
        for (const auto& [at,image] : images)
            if (std::any_of(fitted.returns.begin(),fitted.returns.end(),[&](const auto& previous) {
                return previous.first == at;
            })) return false;
        fitted.returns.insert(fitted.returns.end(),images.begin(),images.end());
    }
    plan = std::move(fitted);
    return true;
}

bool RandomMapGenerator::JoinFixedHighwayCliffPort(const Snapshot& catalogue, const Placement& anchor, const Port& port,
    bool assembleReturn, const CliffRimAttachment* attachment, TerrainCells::Entries* plannedReturn)
{
    const auto& anchorShape = catalogue.shapes.at(anchor.tile);
    const bool bridgeHead = anchorShape.kind == Kind::HighBridge;
    if (port.domain != Domain::Cliff || port.dir < 0 || port.dir >= 4) return false;
    // A visible water face takes a WadingCliff or a transition. Its witness
    // is carried by the coastal plan and published before the dry contour.
    if (CliffMaterial(anchorShape,port) == 2) return false;
    const MicroCliffEnd start{anchor.x+port.x,anchor.y+port.y,port.dir,port.side};
    const MicroCliffEnd entry{start.x+kDirX[2*start.dir],start.y+kDirY[2*start.dir],start.dir^2,start.side};
    const auto* mouth = GetCellAt(entry.x,entry.y);
    if (!mouth || !IsPlaceholderTile(mouth) || mouth->SlopeIndex) return false;
    const int datum = anchor.datum+port.datum;
    const bool raisedMouth = mouth->Level == datum+4;
    const int Reach = plannedReturn ? 12 : 8;
    const int Context = Reach+4;
    const auto distance = [](MicroCliffEnd end,XY at) {
        return std::abs(at.first-end.x)+std::abs(at.second-end.y);
    };
    using MapGenContours::RimEdge;
    using MapGenContours::ContourPosition;
    const MapGenContours::ContourPlane plane{datum,datum+4};
    const auto* contours = rampBoundaryContours_.get();
    const auto onOriginalRim = [&](RimEdge edge) {
        const auto [x,y] = MapGenContours::RimLandCell(edge.corner,edge.outward);
        const auto height = [&](int xx,int yy) -> int {
            if (!CellExists(xx,yy)) return -1;
            return rampBoundaryLevels_[xx+size_.workSide*yy];
        };
        return height(x,y) == datum+4
            && height(x+kDirX[2*edge.outward],y+kDirY[2*edge.outward]) == datum;
    };
    // A road crossing can create a rim where there was no old edge at
    // its socket. In that case follow the approved approach grade.
    const auto onConstructedRim = [&](RimEdge edge) {
        const auto [x,y] = MapGenContours::RimLandCell(edge.corner,edge.outward);
        const auto* high = GetCellAt(x,y);
        const auto* low = GetCellAt(x+kDirX[2*edge.outward],y+kDirY[2*edge.outward]);
        const auto grade = [&](const MapCell* cell) {
            const int ground = CliffGroundLevel(cell);
            return ground < 0 ? static_cast<int>(cell->Level) : ground;
        };
        return high && low && !high->SlopeIndex && !low->SlopeIndex
            && !IsWaterTile(high) && !IsWaterTile(low) && !IsShoreTile(low)
            && grade(high) == datum+4 && grade(low) == datum;
    };
    bool constructedRim = false;
    const auto onRim = [&](RimEdge edge) {
        return constructedRim ? onConstructedRim(edge) : onOriginalRim(edge);
    };
    std::vector<RimEdge> plannedRim;
    const bool reverseRim = start.dir != ((CliffLowSide(start)+1)&3);
    std::optional<ContourPosition> rimStart;
    if (assembleReturn && contours) {
        rimStart = attachment ? contours->Locate(plane,{attachment->corner,attachment->outward})
            : contours->Project(plane,{start.x,start.y},CliffLowSide(start));
        for (auto cursor = rimStart; cursor && plannedRim.size() <= 3*Reach;
            cursor = contours->Advance(*cursor,reverseRim)) {
            if (!plannedRim.empty() && *cursor == *rimStart) break;
            plannedRim.push_back(contours->Edge(*cursor).rim);
        }
    }
    if (assembleReturn && plannedRim.empty() && !rampBoundaryLevels_.empty()) {
        auto edge = attachment ? std::optional<RimEdge>{RimEdge{attachment->corner,attachment->outward}}
            : MapGenContours::ProjectCliffPortToRim({start.x,start.y},CliffLowSide(start),onOriginalRim);
        if (!edge && !plannedReturn) {
            constructedRim = true;
            edge = MapGenContours::ProjectCliffPortToRim({start.x,start.y},CliffLowSide(start),onConstructedRim);
        }
        for (int step=0;edge && step<=3*Reach;++step) {
            if (!plannedRim.empty() && *edge == plannedRim.front()) break;
            plannedRim.push_back(*edge);
            edge = MapGenContours::NextCliffRimEdge(*edge,reverseRim,onRim);
        }
    }
    int stableReturn = 0;
    if (plannedReturn) {
        // Carry an interior socket past the first corner to an established
        // stretch. Ending on the first high cell can leave the rest of the
        // very same bare edge to a different, incompatible cliff chain.
        for (size_t index = 2; index < plannedRim.size(); ++index) {
            if (plannedRim[index-2].outward != plannedRim[index-1].outward
                || plannedRim[index-1].outward != plannedRim[index].outward) continue;
            const auto high = MapGenContours::RimLandCell(plannedRim[index].corner,plannedRim[index].outward);
            if (distance(start,high) > Reach) break;
            stableReturn = static_cast<int>(index);
            break;
        }
    }
    const auto rimOrder = [&](MicroCliffEnd target) -> std::optional<int> {
        if (plannedRim.empty()) return distance(start,{target.x,target.y});
        if (rimStart) {
            std::optional<int> order;
            MapGenContours::ProjectCliffPortToRim({target.x,target.y},CliffLowSide(target),[&](RimEdge edge) {
                const int forward = ((edge.outward+1)&3)^(reverseRim ? 2 : 0);
                if (target.dir != (forward^2)) return false;
                const auto endpoint = contours->Locate(plane,edge);
                if (!endpoint) return false;
                const auto length = contours->Distance(*rimStart,*endpoint,reverseRim);
                if (!length || *length >= plannedRim.size()) return false;
                order = static_cast<int>(*length);
                return true;
            });
            return order;
        }
        const auto edge = MapGenContours::ProjectCliffPortToRim({target.x,target.y},CliffLowSide(target),onRim);
        if (!edge) return {};
        int forward = (edge->outward+1)&3;
        if (reverseRim) forward ^= 2;
        if (target.dir != (forward^2)) return {};
        const auto found = std::find(plannedRim.begin(),plannedRim.end(),*edge);
        if (found == plannedRim.end()) return {};
        return static_cast<int>(found-plannedRim.begin());
    };
    const auto acrossShoulder = [&](MicroCliffEnd end) {
        return (end.x-start.x)*kDirY[2*start.dir]-(end.y-start.y)*kDirX[2*start.dir];
    };
    const auto opposite = [](MicroCliffEnd p) {
        return MicroCliffEnd{p.x+kDirX[2*p.dir],p.y+kDirY[2*p.dir],p.dir^2,p.side};
    };
    const auto inTightRoadShoulder = [&](int x,int y) {
        if (!assembleReturn || (bridgeHead && plannedRim.empty())) return false;
        constexpr int reach = 3;
        for (int dx = -reach; dx <= reach; ++dx) {
            const int width = reach-std::abs(dx);
            for (int dy = -width; dy <= width; ++dy)
                if (std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),XY{x+dx,y+dy})) return true;
        }
        return false;
    };
    const auto plannedSlot = [&](int x,int y,int plane) {
        const auto* cell = GetCellAt(x,y);
        if (!cell || !IsPlaceholderTile(cell) || cell->SlopeIndex || cell->Level != plane) return 0;
        const int slot = CliffSlotForHeightfield(cell,false);
        if (!slot) return 0;
        const bool keepGuide = !inTightRoadShoulder(x,y);
        if (CliffFootprintFits(cell,slot,plane,keepGuide)) return slot;
        const int single = CliffSingleSlot(slot);
        return CliffFootprintFits(cell,single,plane,keepGuide) ? single : 0;
    };
    struct Target {
        Placement wall, continuation;
        MicroCliffEnd in, out, reachExit;
        bool placed = false;
        bool reserveContinuation = false;
        int rimOrder = 0;
    };
    const auto nextWall = [&](MicroCliffEnd end,int plane,int excludeX,int excludeY) -> std::optional<Target> {
        const auto next = opposite(end);
        for (const auto& turn : DryRampWalls().Entering(next)) {
            const int x = next.x-turn.entry.x, y = next.y-turn.entry.y;
            if ((x == excludeX && y == excludeY) || plannedSlot(x,y,plane) != turn.slot) continue;
            const auto& exit = turn.exit;
            return Target{{x,y,shoreTileIndex_+turn.slot-1,plane,true},{},
                next,{x+exit.x,y+exit.y,exit.dir,exit.side},{},false,false};
        }
        return {};
    };
    const auto collectTargets = [&](int plane) {
        std::vector<Target> choices;
        for (int x = start.x-Reach; x <= start.x+Reach; ++x) for (int y = start.y-Reach; y <= start.y+Reach; ++y) {
            const int gap = distance(start,{x,y});
            if (gap < (bridgeHead && plane == datum ? 1 : 3) || gap > Reach) continue;
            const int slot = plannedSlot(x,y,plane);
            if (!slot) continue;
            const auto ends = MicroCliffLinks(slot).ends;
            for (int i = 0; i < 2; ++i) {
                const auto& a = ends[i];
                const auto& b = ends[i^1];
                const MicroCliffEnd in{x+a.x,y+a.y,a.dir,a.side}, out{x+b.x,y+b.y,b.dir,b.side};
                const auto next = opposite(out);
                const int along = distance(start,{in.x,in.y});
                const auto order = plane == datum ? rimOrder(in) : std::optional<int>{along};
                if (!order || (plane == datum && *order < stableReturn)) continue;
                // The lower contour can continue around the shoulder with
                // a lateral turn that briefly points back toward the grade.
                const int bank = acrossShoulder(in);
                const bool outwards = plane == datum ? !plannedRim.empty() || distance(start,{next.x,next.y}) > along
                    : bank != 0 && (acrossShoulder(next)-bank)*bank >= 0;
                if (along > Reach || !outwards) continue;
                const auto continuation = nextWall(out,plane,x,y);
                if (!continuation) continue;
                // At a crest opening the return can change which nearby
                // wall the free stamp would choose. Carry its already fitted
                // natural successor as part of the same joint.
                const bool keepSuccessor = (raisedMouth && plane == datum && assembleReturn)
                    || inTightRoadShoulder(continuation->wall.x,continuation->wall.y);
                choices.push_back({{x,y,shoreTileIndex_+slot-1,plane,true},continuation->wall,in,out,
                    continuation->out,false,keepSuccessor,*order});
            }
        }
        std::stable_sort(choices.begin(),choices.end(),[&](const Target& a,const Target& b) {
            return std::make_tuple(a.rimOrder,distance(start,{a.in.x,a.in.y}))
                < std::make_tuple(b.rimOrder,distance(start,{b.in.x,b.in.y}));
        });
        return choices;
    };
    auto targets = collectTargets(datum);
    const bool findPlacedTarget = bridgeHead || (targets.empty() && inTightRoadShoulder(entry.x,entry.y));

    // Build a small working copy around the fixed endpoint. The shoulder is
    // editable even when the old height edge sits on the wrong side of it.
    // Real lanes, bridges, and all the other reserved structures stay fixed.
    auto scene = catalogue;
    scene.terrainReservations = frozenTerrainReservations_;
    TerrainCells::Entries cells;
    for (int x = start.x-Context; x <= start.x+Context; ++x) for (int y = start.y-Context; y <= start.y+Context; ++y) {
        const auto* cell = GetCellAt(x,y);
        if (!cell) continue;
        const auto index = static_cast<size_t>(x+size_.workSide*y);
        const bool seaLane = index < islandSeaLanes_.size() && islandSeaLanes_[index];
        const bool locked = distance(start,{x,y}) > Context || !IsPlaceholderTile(cell) || cell->SlopeIndex
            || cell->OverlayTypeIndex >= 0 || (cell->AltFlags & AltCellFlags_ContainsBuilding)
            || IsStartClearArea(x,y) || IsReservedTerrainCorridor(x,y) || IsReservedWaterfallApron(x,y)
            || IsPendingPlateauWaterFootprint(x,y) || IsHighWoodBridgeClearance(x,y) || IsWoodBridgeLanding(x,y)
            || seaLane
            || std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),XY{x,y});
        const XY at{x,y};
        const bool fixedFrame = scene.terrainReservations && scene.terrainReservations->FixedFrame(at);
        const bool openSocket = !locked && !fixedFrame && scene.terrainReservations && scene.terrainReservations->Contains(at);
        Cell captured{cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex,
            locked || fixedFrame || openSocket,IsGreenGroundTile(cell),false,cell->OverlayTypeIndex,cell->OverlayData};
        captured.reservedTerrainPort = openSocket;
        cells.push_back({at,captured});
    }
    scene.cells.Assign(std::move(cells));
    const auto original = Check(scene);
    const auto anchorOpen = [&](const Audit& audit) {
        return std::any_of(audit.issues.begin(),audit.issues.end(),[&](const Issue& issue) {
            return issue.hard && issue.code == "cliff_port" && issue.tile == anchor.tile
                && issue.x == start.x && issue.y == start.y;
        });
    };
    if (!anchorOpen(original)) return false;
    if (findPlacedTarget) {
        // A fitted road can carry part of the ordinary cliff farther along
        // this contour. Join its exposed socket before choosing a new stub.
        std::vector<Target> existing;
        for (const auto& issue : original.issues) {
            if (!issue.hard || issue.code != "cliff_port" || issue.piece < 0) continue;
            const auto& wall = original.pieces[issue.piece];
            const auto& art = catalogue.shapes.at(wall.tile);
            const int gap = distance(start,{issue.x,issue.y});
            if (!wall.complete || wall.datum != datum || art.kind != Kind::Cliff || art.ports.size() != 2
                || gap < 2 || gap > Reach) continue;
            for (size_t i : {0u,1u}) {
                const auto& endpoint = art.ports[i];
                if (wall.x+endpoint.x != issue.x || wall.y+endpoint.y != issue.y) continue;
                const MicroCliffEnd in{issue.x,issue.y,endpoint.dir,endpoint.side};
                const auto order = rimOrder(in);
                if (!order || *order < stableReturn) continue;
                const auto& other = art.ports[i^1];
                if (distance(start,{wall.x+other.x,wall.y+other.y}) < gap
                    || distance(start,{in.x+kDirX[2*in.dir],in.y+kDirY[2*in.dir]}) >= gap) continue;
                existing.push_back({wall,{},in,{},{},true,false,*order});
            }
        }
        std::stable_sort(existing.begin(),existing.end(),[&](const Target& a,const Target& b) {
            return std::make_tuple(a.rimOrder,distance(start,{a.in.x,a.in.y}))
                < std::make_tuple(b.rimOrder,distance(start,{b.in.x,b.in.y}));
        });
        targets.insert(targets.begin(),existing.begin(),existing.end());
    }
    if (targets.empty() && (!plannedReturn || !attachment)) return false;
    const auto stageEnds = [&](Snapshot& draft,std::initializer_list<const Target*> anchors) {
        for (const auto* target : anchors) {
            if (target->reserveContinuation || !target->continuation.tile) continue;
            const auto& next = target->continuation;
            for (const auto& frame : catalogue.shapes.at(next.tile).frames) {
                const auto found = draft.cells.find({next.x+frame.x,next.y+frame.y});
                if (found == draft.cells.end() || found->second.locked || catalogue.shapes.count(found->second.tile)
                    || found->second.ramp) return false;
                found->second.locked = true;
            }
        }
        std::vector<Placement> images;
        for (const auto* target : anchors) {
            // Carry the first outward image through ordinary paving with
            // the return. Otherwise its seat can be borrowed by a nearby
            // free cliff, opening the already fitted roadway socket.
            for (const auto* image : {&target->continuation,&target->wall}) {
                if (image == &target->continuation && !target->reserveContinuation) continue;
                for (const auto& frame : catalogue.shapes.at(image->tile).frames) {
                    const auto found = draft.cells.find({image->x+frame.x,image->y+frame.y});
                    if (found == draft.cells.end() || (found->second.locked && !found->second.reservedTerrainPort)
                        || std::abs(found->second.level-image->datum-frame.z) > 4) return false;
                    found->second.level = image->datum+frame.z;
                }
                images.push_back(*image);
            }
        }
        return StageAdditionalImages(draft,images);
    };
    const auto outwardPort = [&](const Target& target,const Issue& issue) {
        const auto& end = target.reserveContinuation ? target.reachExit : target.out;
        const auto& image = target.reserveContinuation ? target.continuation : target.wall;
        return !target.placed && issue.code == "cliff_port" && issue.tile == image.tile
            && issue.x == end.x && issue.y == end.y;
    };
    const auto existingIssue = [&](const Issue& issue) {
        return std::any_of(original.issues.begin(),original.issues.end(),[&](const Issue& prior) {
            return prior.hard && std::tie(issue.code,issue.x,issue.y) == std::tie(prior.code,prior.x,prior.y);
        });
    };

    std::optional<std::vector<Target>> lowerTargets;
    struct Pair { const Target *first,*last; int reach; };
    std::vector<Pair> lowerPairs;
    int lowerSearches = 0;
    const bool overLowerTerrace = datum >= 4;
    const auto closeLowerWall = [&](Snapshot& draft, Audit& audit,const Target& upper) {
        if (!lowerTargets) {
            lowerTargets = collectTargets(datum-4);
            // The new upper face consumes parts of the old toe. Its lower
            // wall needs anchors on both sides, beyond the lifted seats.
            for (const auto& first : *lowerTargets) for (const auto& last : *lowerTargets) {
                if (acrossShoulder(first.in) <= 0 || acrossShoulder(last.in) >= 0
                    || distance(first.in,{last.in.x,last.in.y}) > Reach) continue;
                lowerPairs.push_back({&first,&last,distance(start,{first.in.x,first.in.y})+distance(start,{last.in.x,last.in.y})});
            }
            std::stable_sort(lowerPairs.begin(),lowerPairs.end(),[](const Pair& a,const Pair& b) {return a.reach < b.reach;});
        }
        int searches = 0;
        for (const auto& pair : lowerPairs) {
            if (searches == 4 || lowerSearches == 12) break;
            auto lower = draft;
            if (!stageEnds(lower,{pair.first,pair.last})) continue;
            ++searches;
            ++lowerSearches;
            auto proof = Check(lower);
            if (JoinDryCliffPorts(lower,proof,datum-4,pair.first->in,pair.last->in)
                && std::none_of(proof.issues.begin(),proof.issues.end(),[&](const Issue& issue) {
                    return issue.hard && !outwardPort(upper,issue) && !outwardPort(*pair.first,issue)
                        && !outwardPort(*pair.last,issue) && !existingIssue(issue);
                })) {
                draft = std::move(lower);
                audit = std::move(proof);
                if (MapGenTiming::DetailEnabled())
                    std::printf("CLIFF-PAVED-RAMP-LOWER from=%d,%d to=%d,%d datum=%d\n",
                        pair.first->in.x,pair.first->in.y,pair.last->in.x,pair.last->in.y,datum-4);
                return true;
            }
        }
        return false;
    };

    constexpr size_t MaximumTargets = 4;
    const size_t count = (std::min)(targets.size(),MaximumTargets);
    targets.resize(count);
    if (assembleReturn && (!bridgeHead || !plannedRim.empty())) {
        // The first ordinary image may demand a low foot inside an already
        // fixed ramp. Connect to the next natural socket on the same bank
        // in that case. Keep its outward continuation tied to the field.
        for (size_t i = 0; i < count; ++i) {
            const auto originalTarget = targets[i];
            if (originalTarget.placed) continue;
            const auto next = opposite(originalTarget.out);
            if (distance(start,{next.x,next.y}) > Reach) continue;
            const auto order = rimOrder(next);
            if (!order) continue;
            const auto remaining = nextWall(originalTarget.reachExit,datum,
                originalTarget.continuation.x,originalTarget.continuation.y);
            if (remaining) {
                targets.push_back({originalTarget.continuation,remaining->wall,
                    next,originalTarget.reachExit,remaining->out,false,true,*order});
            } else {
                // Leave the outward socket for the ordinary contour. The
                // attached image itself is still part of this native join.
                targets.push_back({originalTarget.continuation,{},next,originalTarget.reachExit,{},false,false,*order});
            }
        }
    }
    if (plannedReturn && attachment) {
        // The original rim can need one short turn to reach the fixed
        // slope. Offer native seats on that rim even if the old height mask
        // does not yet select them. The staged path owns the local grading.
        constexpr size_t MaximumShapedTargets = 8;
        size_t shaped = 0;
        const auto canSeat = [&](const Placement& image) {
            const auto& shape = catalogue.shapes.at(image.tile);
            return std::all_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                const XY at{image.x+frame.x,image.y+frame.y};
                const auto cell = scene.cells.find(at);
                return cell != scene.cells.end() && (!cell->second.locked || cell->second.reservedTerrainPort)
                    && (cell->second.level == datum || cell->second.level == datum+4)
                    && (!scene.terrainReservations || RespectsTerrainSocket(*scene.terrainReservations,
                        scene.shapes,at,image));
            });
        };
        for (size_t index = (std::max)(1,stableReturn);
            index < plannedRim.size() && shaped < MaximumShapedTargets; ++index) {
            const auto edge = plannedRim[index];
            const auto [x,y] = MapGenContours::RimLandCell(edge.corner,edge.outward);
            const int forward = ((edge.outward+1)&3)^(reverseRim ? 2 : 0);
            const int side = edge.outward == (forward%2 ? 2 : 1) ? 1 : 2;
            const MicroCliffEnd in{x,y,forward^2,side};
            if (distance(start,{x,y}) > Reach) continue;
            for (const auto& turn : DryRampWalls().Entering(in)) {
                const Placement wall{x-turn.entry.x,y-turn.entry.y,shoreTileIndex_+turn.slot-1,datum,true};
                if (!canSeat(wall)) continue;
                const MicroCliffEnd out{wall.x+turn.exit.x,wall.y+turn.exit.y,turn.exit.dir,turn.exit.side};
                const auto onward = rimOrder(opposite(out));
                if (!onward || *onward <= static_cast<int>(index)) continue;
                const auto successor = nextWall(out,datum,wall.x,wall.y);
                if (std::any_of(targets.begin(),targets.end(),[&](const Target& target) {
                    return target.wall.x == wall.x && target.wall.y == wall.y && target.wall.tile == wall.tile;
                })) continue;
                targets.push_back({wall,successor ? successor->wall : Placement{},in,out,
                    successor ? successor->out : MicroCliffEnd{},false,successor.has_value(),static_cast<int>(index)});
                if (++shaped == MaximumShapedTargets) break;
            }
        }
    }
    size_t seated = 0, joined = 0;
    for (const auto& target : targets) {
        auto draft = scene;
        // Anchor on the reach dictated by the unchanged height field. Its
        // free outward port stays available to the ordinary contour pass.
        if (!target.placed && !stageEnds(draft,{&target})) continue;
        ++seated;
        auto audit = Check(draft);
        size_t terraceSeats = 0;
        const CompleteCliffTerrace completeTerrace = overLowerTerrace ? CompleteCliffTerrace{
            [&](Snapshot& attempt,Audit& proof,const std::vector<XY>& seats) {
                if (!closeLowerWall(attempt,proof,target)) return false;
                terraceSeats = seats.size();
                return true;
            }} : CompleteCliffTerrace{};
        // A cliff image placed immediately next to the bridge may already
        // satisfy the socket. A longer return uses the same directed join
        // as the slope wing and keeps the fixed image outside its footprint.
        const CliffRimDistance distanceToRim = !plannedRim.empty() ? CliffRimDistance{[&](XY at) {
            return CliffReturnRimDistance(at,start,target.in,plannedRim,static_cast<size_t>(target.rimOrder)+1);
        }} : CliffRimDistance{};
        if (anchorOpen(audit) && !JoinDryCliffPorts(draft,audit,datum,start,target.in,completeTerrace,Reach,distanceToRim)) {
            if (MapGenTiming::DetailEnabled())
                std::printf("CLIFF-FIXED-RETURN-OPEN from=%d,%d facing=%d to=%d,%d facing=%d tile=%d continuation=%d reserved=%d datum=%d\n",
                    start.x,start.y,start.dir,target.in.x,target.in.y,target.in.dir,target.wall.tile,
                    target.continuation.tile,target.reserveContinuation,datum);
            continue;
        }
        ++joined;
        if (audit.Count("unpainted_height_edge") && FillCliffCrestPockets(draft,audit))
            audit = Check(draft);
        if (!terraceSeats && std::any_of(audit.issues.begin(),audit.issues.end(),[&](const Issue& issue) {
            return issue.hard && !outwardPort(target,issue) && !existingIssue(issue);
        })) continue;
        if (plannedReturn && std::any_of(audit.issues.begin(),audit.issues.end(),[&](const Issue& issue) {
            if (!issue.hard || issue.code != "unpainted_height_edge"
                || (std::min)(issue.expected,issue.actual) != datum
                || (std::max)(issue.expected,issue.actual) != datum+4) return false;
            return std::any_of(plannedRim.begin(),plannedRim.begin()+target.rimOrder,[&](RimEdge edge) {
                return MapGenContours::RimLandCell(edge.corner,edge.outward) == XY{issue.x,issue.y};
            });
        })) continue;
        const auto changed = [&](const TerrainCells::Entry& next) {
            const auto& [at,cell] = next;
            const auto& before = scene.cells.at(at);
            return std::tie(before.tile,before.sub,before.level,before.ramp) != std::tie(cell.tile,cell.sub,cell.level,cell.ramp);
        };
        if (std::any_of(draft.cells.begin(),draft.cells.end(),[&](const auto& next) {
            return changed(next) && next.second.level > RegionViewHeightLimit(next.first.first,next.first.second);
        })) continue;
        int edits = 0;
        for (const auto& next : draft.cells) {
            if (!changed(next)) continue;
            if (plannedReturn) {
                plannedReturn->push_back(next);
                ++edits;
                continue;
            }
            const auto& [at,frame] = next;
            auto* cell = GetCellAt(at.first,at.second);
            cell->IsoTileTypeIndex = frame.tile;
            cell->Height = static_cast<uint8_t>(frame.sub);
            cell->Level = static_cast<uint8_t>(frame.level);
            cell->SlopeIndex = static_cast<uint8_t>(frame.ramp);
            if (!cliffGroundLevels_.empty()) cliffGroundLevels_[at.first+size_.workSide*at.second] = cell->Level;
            ++edits;
        }
        if (MapGenTiming::DetailEnabled())
            std::printf("CLIFF-%s-%s-PLAN from=%d,%d to=%d,%d datum=%d edits=%d terrace-seats=%zu\n",
                plannedReturn ? "WALKING" : "PAVED",bridgeHead ? "BRIDGE" : "RAMP",
                start.x,start.y,target.in.x,target.in.y,datum,edits,terraceSeats);
        return true;
    }
    if (MapGenTiming::DetailEnabled())
        std::printf("CLIFF-PAVED-%s-PLAN-OPEN at=%d,%d datum=%d targets=%zu seated=%zu joined=%zu lower-searches=%d\n",
            bridgeHead ? "BRIDGE" : "RAMP",start.x,start.y,datum,targets.size(),seated,joined,lowerSearches);
    return false;
}

void RandomMapGenerator::StampHighwayCliffMates(const RegionalContourPlan* contours, int datum)
{
    if (rampTransactions_.empty() && (!contours || (contours->pavedRampWings.empty() && contours->pavedBridgeHeads.empty()
        && (!frozenTerrainReservations_ || frozenTerrainReservations_->sockets.empty())))) return;
    const auto catalogue = CaptureTerrainCatalogue();
    std::set<std::tuple<int,int,int,int>> fixedImages;
    const auto join = [&](const Placement& part) {
        if (part.datum != datum) return;
        if (!fixedImages.emplace(part.x,part.y,part.tile,part.datum).second) return;
        for (const auto& port : catalogue.shapes.at(part.tile).ports)
            JoinFixedHighwayCliffPort(catalogue,part,port,contours != nullptr);
    };
    const auto joinIfPresent = [&](const Placement& anchor) {
        if (anchor.datum != datum) return;
        const auto& shape = catalogue.shapes.at(anchor.tile);
        if (std::all_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
            const auto* cell = GetCellAt(anchor.x+frame.x,anchor.y+frame.y);
            return cell && cell->IsoTileTypeIndex == anchor.tile && cell->Height == frame.sub
                && cell->Level == anchor.datum+frame.z;
        })) join(anchor);
    };
    size_t stamped = 0, blocked = 0;
    const auto ordinaryCliffAlreadyFits = [&](MicroCliffEnd mouth,const Placement& ramp) {
        for (const auto& turn : DryRampWalls().Entering(mouth)) {
            const auto* cell = GetCellAt(mouth.x-turn.entry.x,mouth.y-turn.entry.y);
            if (!cell || !IsPlaceholderTile(cell) || cell->SlopeIndex || cell->Level != ramp.datum) continue;
            const int planned = CliffSlotForHeightfield(cell,true);
            if (!planned || CliffPieceHitsRamp(cell,planned)) continue;
            const int slot = CliffFootprintFits(cell,planned) ? planned : CliffSingleSlot(planned);
            if (slot != turn.slot) continue;
            const Placement image{CellX(cell),CellY(cell),shoreTileIndex_+slot-1,ramp.datum,true};
            if (DryRampTerminalsFit(catalogue,{ramp},nullptr,nullptr,&image)) return true;
        }
        return false;
    };
    const auto joinRimWindow = [&](MicroCliffEnd a,MicroCliffEnd b,int reach,
        const CliffRimDistance& distanceToRim = CliffRimDistance{},
        const std::vector<MapGenContours::RimEdge>* rim = nullptr) {
        auto draft = catalogue;
        draft.terrainReservations = frozenTerrainReservations_;
        TerrainCells::Entries cells;
        const int halo = distanceToRim ? 5 : 4;
        int left = (std::min)(a.x,b.x), right = (std::max)(a.x,b.x);
        int top = (std::min)(a.y,b.y), bottom = (std::max)(a.y,b.y);
        if (rim) for (const auto& edge : *rim) {
            const auto [x,y] = MapGenContours::RimLandCell(edge.corner,edge.outward);
            left = (std::min)(left,x);
            right = (std::max)(right,x);
            top = (std::min)(top,y);
            bottom = (std::max)(bottom,y);
        }
        for (int x=left-halo; x<=right+halo; ++x)
            for (int y=top-halo; y<=bottom+halo; ++y) {
                const auto* cell = GetCellAt(x,y);
                if (!cell) continue;
                const XY at{x,y};
                const bool occupied = !IsPlaceholderTile(cell) || cell->SlopeIndex || cell->OverlayTypeIndex >= 0
                    || (cell->AltFlags & AltCellFlags_ContainsBuilding) || IsStartTerrainReserved(x,y)
                    || IsReservedTerrainCorridor(x,y) || IsReservedWaterfallApron(x,y)
                    || IsPendingPlateauWaterFootprint(x,y) || IsWoodBridgeLanding(x,y) || IsHighWoodBridgeClearance(x,y)
                    || std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),at);
                const bool socket = !occupied && draft.terrainReservations && draft.terrainReservations->Contains(at)
                    && !draft.terrainReservations->FixedFrame(at);
                cells.push_back({at,{cell->IsoTileTypeIndex,cell->Height,cell->Level,cell->SlopeIndex,
                    occupied || IsFixedTerrainCell(x,y),IsGreenGroundTile(cell),false,
                    cell->OverlayTypeIndex,cell->OverlayData,false,false,false,socket}});
            }
        draft.cells.Assign(std::move(cells));
        auto audit = Check(draft);
        if (!JoinDryCliffPorts(draft,audit,datum,a,b,{},reach,distanceToRim)) return false;
        std::vector<std::pair<size_t,int>> changedGrades;
        for (const auto& [at,cell] : draft.cells) {
            const auto* live = GetCellAt(at.first,at.second);
            if (live->IsoTileTypeIndex == cell.tile && live->Height == cell.sub && live->Level == cell.level) continue;
            if (cell.level > RegionViewHeightLimit(at.first,at.second)) return false;
            changedGrades.emplace_back(at.first+size_.workSide*at.second,cell.level);
        }
        if (!ApplyTerrainConnectionChanges(draft)) return false;
        if (!cliffGroundLevels_.empty())
            for (const auto& [at,level] : changedGrades) cliffGroundLevels_[at] = level;
        return true;
    };
    if (contours && frozenTerrainReservations_ && rampBoundaryContours_) {
        using namespace MapGenContours;
        const auto& boundaries = *rampBoundaryContours_;
        const ContourPlane plane{datum,datum+4};
        constexpr int ConnectionReach = 12;
        const auto edgeKey = [](RimEdge edge) { return std::make_pair(edge.corner,edge.outward); };
        struct RimSocket {
            MicroCliffEnd port;
            ContourPosition position;
            XY mouth;
        };
        std::map<std::pair<XY,int>,std::vector<RimSocket>> sockets;
        for (const auto& [mouth,bindings] : frozenTerrainReservations_->sockets) {
            const auto* ground = GetCellAt(mouth.first,mouth.second);
            if (!ground || !IsPlaceholderTile(ground) || ground->SlopeIndex) continue;
            for (const auto& [tile,port] : bindings) {
                if (port.domain != Domain::Cliff || port.datum != datum
                    || CliffMaterial(catalogue.shapes.at(tile),port) == 2) continue;
                const auto* owner = GetCellAt(port.x,port.y);
                if (!owner || owner->IsoTileTypeIndex != tile) continue;
                const MicroCliffEnd end{port.x,port.y,port.dir,port.side};
                const auto position = boundaries.Project(plane,{end.x,end.y},CliffLowSide(end));
                if (!position) continue;
                sockets[edgeKey(boundaries.Edge(*position).rim)].push_back({end,*position,mouth});
            }
        }
        const auto freeMouth = [&](const RimSocket& socket) {
            const auto* cell = GetCellAt(socket.mouth.first,socket.mouth.second);
            return cell && IsPlaceholderTile(cell) && !cell->SlopeIndex;
        };
        // Measure the gap along the original contour. A different socket
        // across a hollow or on another rim cannot claim this approach.
        for (const auto& [key,socketGroup] : sockets) {
            if (socketGroup.size() != 1) continue;
            const auto& first = socketGroup.front();
            const auto a = first.port;
            const auto& startEdge = boundaries.Edge(first.position).rim;
            if (a.dir != ((startEdge.outward+1)&3) || !freeMouth(first)) continue;
            std::vector<RimEdge> arc{startEdge};
            for (auto next = boundaries.Advance(first.position,false);
                next && !(*next == first.position) && arc.size() <= ConnectionReach; next = boundaries.Advance(*next,false)) {
                const auto& endEdge = boundaries.Edge(*next).rim;
                arc.push_back(endEdge);
                const auto found = sockets.find(edgeKey(endEdge));
                if (found == sockets.end()) continue;
                if (found->second.size() != 1) break;
                const auto& last = found->second.front();
                const auto b = last.port;
                if (b.dir != ((endEdge.outward+3)&3) || !freeMouth(last)) break;
                const bool joined = joinRimWindow(a,b,ConnectionReach,[&](XY at) {
                    return CliffReturnRimDistance(at,a,b,arc,arc.size());
                },&arc);
                if (joined && MapGenTiming::DetailEnabled())
                    std::printf("CLIFF-FIXED-RIM-JOIN from=%d,%d to=%d,%d datum=%d rim=%zu\n",
                        a.x,a.y,b.x,b.y,datum,arc.size()-1);
                break;
            }
        }
    }
    if (contours) {
        // Abutments own their native footprint on both banks. The ordinary
        // wall approaches from the head's true sockets before free paving
        // can consume its return. A later road fit may supersede a ramp wing.
        for (const auto& head : contours->pavedBridgeHeads) joinIfPresent(head);
        for (const auto& wing : contours->pavedRampWings) joinIfPresent(wing);
        for (const auto& bank : plateauWaterContacts_) {
            if (bank.dryGrade.empty()) continue;
            for (const auto& junction : bank.riverJunctions) {
                const auto& anchor = junction.piece;
                if (anchor.datum != datum || junction.wetPort < 0) continue;
                const auto& shape = catalogue.shapes.at(anchor.tile);
                const auto* cell = GetCellAt(anchor.x+shape.frames.front().x,anchor.y+shape.frames.front().y);
                if (!cell || cell->IsoTileTypeIndex != anchor.tile) continue;
                JoinFixedHighwayCliffPort(catalogue,anchor,shape.ports[junction.wetPort^1],true);
            }
        }
    }
    // Two walking wings facing the same valley can share one ordinary
    // return. Claim their connection before either grows its own stub.
    if (contours && !rampBoundaryLevels_.empty()) {
        constexpr int Reach = 18;
        struct Opening { MicroCliffEnd port; const RampTransaction* ramp; };
        std::map<XY,Opening> mouths;
        for (const auto& ramp : rampTransactions_) for (const auto& saved : ramp.before) {
            const auto* cell = GetCellAt(CellX(&saved.cell),CellY(&saved.cell));
            if (!IsBigRampPiece(cell)) continue;
            const auto& shape = catalogue.shapes.at(cell->IsoTileTypeIndex);
            const auto end = MicroRampEnd(shape.slot);
            if (end.dir < 0) continue;
            const auto frame = std::find_if(shape.frames.begin(),shape.frames.end(),[&](const Frame& part) {
                return part.sub == cell->Height && part.x == end.x && part.y == end.y;
            });
            if (frame == shape.frames.end() || cell->Level-frame->z != datum) continue;
            const XY at{CellX(cell),CellY(cell)};
            const auto* next = GetCellAt(at.first+kDirX[2*end.dir],at.second+kDirY[2*end.dir]);
            if (next && IsPlaceholderTile(next) && !next->SlopeIndex)
                mouths.try_emplace(at,Opening{{at.first,at.second,end.dir,end.side},&ramp});
        }
        for (auto first = mouths.begin(); first != mouths.end(); ++first) {
            const auto a = first->second.port;
            const auto emptyMouth = [&](MicroCliffEnd end) {
                const auto* next = GetCellAt(end.x+kDirX[2*end.dir],end.y+kDirY[2*end.dir]);
                return next && IsPlaceholderTile(next) && !next->SlopeIndex;
            };
            if (!emptyMouth(a)) continue;
            const MicroCliffEnd* best = nullptr;
            int nearest = Reach+1;
            for (auto last = std::next(first); last != mouths.end() && last->first.first-a.x <= Reach; ++last) {
                const auto& [b,otherRamp] = last->second;
                const int distance = std::abs(a.x-b.x)+std::abs(a.y-b.y);
                if (otherRamp == first->second.ramp || distance >= nearest || !emptyMouth(b)) continue;
                const int forwardOffset = (b.x-a.x)*kDirX[2*a.dir]+(b.y-a.y)*kDirY[2*a.dir];
                const bool facesSameValley = a.dir == b.dir && a.side != b.side && std::abs(forwardOffset) <= 2
                    && (b.x-a.x)*kDirX[2*CliffLowSide(a)]+(b.y-a.y)*kDirY[2*CliffLowSide(a)] > 0;
                if (!facesSameValley) continue;
                best = &b;
                nearest = distance;
            }
            if (!best) continue;
            const auto b = *best;
            const bool joined = joinRimWindow(a,b,Reach);
            if (MapGenTiming::DetailEnabled())
                std::printf("CLIFF-SHARED-RETURN from=%d,%d to=%d,%d datum=%d joined=%d\n",a.x,a.y,b.x,b.y,datum,joined);
        }
    }
    for (const auto& ramp : rampTransactions_) {
        const bool paved = std::any_of(ramp.before.begin(),ramp.before.end(),[&](const auto& prior) {
            const XY at{CellX(&prior.cell),CellY(&prior.cell)};
            return std::binary_search(frozenHighwayPaving_.begin(),frozenHighwayPaving_.end(),at)
                && GetCellAt(at.first,at.second)->SlopeIndex != 0;
        });
        if (!paved && !contours) continue;
        for (const auto& prior : ramp.before) {
            const XY at{CellX(&prior.cell),CellY(&prior.cell)};
            const auto* cell = GetCellAt(at.first,at.second);
            if (!IsBigRampPiece(cell)) continue;
            const auto& shape = catalogue.shapes.at(cell->IsoTileTypeIndex);
            const auto frame = std::find_if(shape.frames.begin(),shape.frames.end(),[&](const Frame& part) {
                return part.sub == cell->Height;
            });
            if (frame == shape.frames.end()) continue;
            const Placement part{at.first-frame->x,at.second-frame->y,shape.tile,cell->Level-frame->z,true};
            if (part.datum != datum) continue;
            if (!paved) {
                const auto mouth = AcrossRampFlank(catalogue,part);
                // An ordinary facade is selected from a low ground cell.
                // A fixed walking wing can instead open into a high cell
                // on the crest. Let the same native join establish its
                // return before the free pass chooses the adjacent wall.
                if (mouth.dir < 0) continue;
                const auto* entry = GetCellAt(mouth.x,mouth.y);
                if (!entry || !IsPlaceholderTile(entry) || entry->SlopeIndex) continue;
                if (entry->Level == part.datum) {
                    if (!ordinaryCliffAlreadyFits(mouth,part)) joinIfPresent(part);
                    continue;
                }
                bool lowerTerrace = false;
                if (part.datum >= 4) {
                    for (int dir = 0; dir < 8 && !lowerTerrace; dir += 2) for (int step = 1; step <= 4; ++step) {
                        const auto* lower = GetCellAt(mouth.x+step*kDirX[dir],mouth.y+step*kDirY[dir]);
                        if (lower && IsPlaceholderTile(lower) && lower->Level == part.datum-4) lowerTerrace = true;
                    }
                }
                // Keep the existing two-terrace join. On a single terrace
                // only prepare the raised mouth when the free stamp cannot
                // itself place a native mate at the planned height edge.
                if (!lowerTerrace && (entry->Level != part.datum+4 || ordinaryCliffAlreadyFits(mouth,part))) continue;
            }
            joinIfPresent(part);
        }
        if (!paved) continue;
        for (const auto& wall : ramp.wallApproaches) {
            if (wall.datum != datum) continue;
            const auto& shape = catalogue.shapes.at(wall.tile);
            // Only the first image at a fixed ramp port belongs here. The
            // free end still belongs to the ordinary cliff contour.
            if (shape.kind != Kind::Cliff || std::none_of(shape.ports.begin(),shape.ports.end(),[&](const Port& port) {
                return port.domain == Domain::Cliff && port.dir >= 0 && port.dir < 4 && IsBigRampPiece(GetCellAt(
                    wall.x+port.x+kDirX[2*port.dir],wall.y+port.y+kDirY[2*port.dir]));
            })) continue;
            // An existing mate is already published. Otherwise every native
            // frame must still be free on the current height field.
            const auto atFrame = [&](const Frame& frame) {return GetCellAt(wall.x+frame.x,wall.y+frame.y);};
            if (std::all_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                const auto* cell = atFrame(frame);
                return cell && cell->IsoTileTypeIndex == wall.tile && cell->Height == frame.sub
                    && cell->Level == wall.datum+frame.z;
            })) continue;
            const auto* anchor = GetCellAt(wall.x,wall.y);
            if (!std::all_of(shape.frames.begin(),shape.frames.end(),[&](const Frame& frame) {
                const auto* cell = atFrame(frame);
                return cell && !cell->SlopeIndex && cell->OverlayTypeIndex < 0 && IsPlaceholderTile(cell)
                    && !(cell->AltFlags&AltCellFlags_ContainsBuilding);
            }) || !CliffFootprintFits(anchor,wall.tile-shoreTileIndex_+1,wall.datum)) {
                ++blocked;
                continue;
            }
            currentBuildingType_ = wall.tile;
            SetFoundationCenter({static_cast<int16_t>(wall.x),static_cast<int16_t>(wall.y)});
            if (PlaceIsoTile(0,0,wall.datum,-1,nullptr,0)) ++stamped;
        }
    }
    if (MapGenTiming::DetailEnabled() && (stamped || blocked))
        std::printf("CLIFF-PAVED-RAMP-MATES stamped=%zu blocked=%zu\n",stamped,blocked);
    if (!contours) return;
    // Existing native mates get their seats first. Apply the prepared
    // return before free contours only when its entire footprint is vacant.
    for (const auto& ramp : rampTransactions_) {
        if (ramp.level != datum+4 || ramp.rim.returns.empty()) continue;
        const bool ready = std::all_of(ramp.rim.returns.begin(),ramp.rim.returns.end(),[&](const auto& seat) {
            const auto& [at,frame] = seat;
            const auto* cell = GetCellAt(at.first,at.second);
            return cell && IsPlaceholderTile(cell) && !cell->SlopeIndex && cell->OverlayTypeIndex < 0
                && !(cell->AltFlags & AltCellFlags_ContainsBuilding)
                && (!frozenTerrainReservations_ || !frozenTerrainReservations_->FixedFrame(at))
                && frame.level <= RegionViewHeightLimit(at.first,at.second);
        });
        if (!ready) continue;
        for (const auto& [at,frame] : ramp.rim.returns) {
            auto* cell = GetCellAt(at.first,at.second);
            cell->IsoTileTypeIndex = frame.tile;
            cell->Height = static_cast<uint8_t>(frame.sub);
            cell->Level = static_cast<uint8_t>(frame.level);
            cell->SlopeIndex = static_cast<uint8_t>(frame.ramp);
            if (!cliffGroundLevels_.empty()) cliffGroundLevels_[at.first+size_.workSide*at.second] = frame.level;
        }
        if (MapGenTiming::DetailEnabled())
            std::printf("CLIFF-WALKING-RIM-COMMIT anchor=%d,%d datum=%d cells=%zu\n",
                ramp.x,ramp.y,datum,ramp.rim.returns.size());
    }

}

bool RandomMapGenerator::FitNativeDryRamp(MapRegion* owner, int targetId, XY crest, XY origin,
    const std::vector<Placement>& flanks, const std::vector<Frame>& treads, bool preview, bool extendBank,
    const std::function<bool()>& fitsRoute, bool highwayPreview)
{
    const auto [x,y]=crest;
    const int high=owner->level;
    const auto catalogue=CaptureTerrainCatalogue();
    const auto reject = [&](const char* step) {
        if (fitsRoute && MapGenTiming::DetailEnabled())
            std::printf("HIGHWAY-ELEVATION-KIT at=%d,%d cells=%zu failed=%s\n",x,y,treads.size(),step);
        return false;
    };
    struct Edit { MapCell* cell; int tile,sub,z,slope; };
    std::vector<Edit> edits;
    const auto editable = [&](XY at) -> MapCell* {
        auto* cell=GetCellAt(at.first,at.second);
        if (!cell || (cell->Level!=high && cell->Level!=high-4) || !IsPlaceholderTile(cell)
            || IsWaterTile(cell) || IsRampArtCell(cell) || cell->OverlayTypeIndex>=0
            || (cell->AltFlags&AltCellFlags_ContainsBuilding)
            || !IsWithinUsableArea({static_cast<int16_t>(at.first),static_cast<int16_t>(at.second)},true)
            || IsStartClearArea(at.first,at.second) || IsReservedTerrainCorridor(at.first,at.second)
            || highwayTerrainReservation_.count(at) || IsReservedWaterfallApron(at.first,at.second)
            || IsPendingPlateauWaterFootprint(at.first,at.second)) return nullptr;
        const int mark=WorkAt(at.first,at.second).data[14];
        return mark==owner->id || mark==targetId ? cell : nullptr;
    };
    const auto add=[&](XY at,int tile,int sub,int z,int grade,const Placement& image) {
        auto* cell=editable(at);
        if (!cell || !FitsFixedTerrain(*cell,at.first,at.second,sub,high-4+z,image)
            || std::any_of(edits.begin(),edits.end(),[&](const Edit& e){return e.cell==cell;})) return false;
        edits.push_back({cell,tile,sub,high-4+z,grade});
        return true;
    };
    for (const auto& wing : flanks) {
        const auto shape=catalogue.shapes.find(wing.tile);
        if (shape==catalogue.shapes.end() || shape->second.frames.empty()) return false;
        const Placement image{origin.first+wing.x,origin.second+wing.y,wing.tile,high-4,true};
        for (const auto& frame : shape->second.frames) {
            if (!add({image.x+frame.x,image.y+frame.y},wing.tile,frame.sub,frame.z,frame.ramp,image))
                return reject("flank-space");
        }
    }
    for (const auto& tread : treads) {
        const int tile=tread.ramp ? rampBaseIndex_+tread.ramp-1 : clearTileIndex_;
        const XY at{origin.first+tread.x,origin.second+tread.y};
        if (!TileCellHasFrame(tile,0)
            || !add(at,tile,0,tread.z,tread.ramp,{at.first,at.second,tile,high-4+tread.z,true})) return reject("tread-space");
    }

    std::set<MapCell*> outerCrest;
    for (const auto& edit : edits) {
        if (edit.cell->Level!=high || (!edit.slope && edit.z==high)) continue;
        const int xx=CellX(edit.cell),yy=CellY(edit.cell);
        for (int dir=0;dir<8;dir+=2) {
            const int cx=xx+kDirX[dir],cy=yy+kDirY[dir];
            auto* next=GetCellAt(cx,cy);
            if (next && next->Level==high && IsPlaceholderTile(next) && !next->SlopeIndex
                && WorkAt(cx,cy).data[14]==owner->id
                && std::none_of(edits.begin(),edits.end(),[&](const Edit& item){return item.cell==next;}))
                outerCrest.insert(next);
        }
    }
    const std::vector<MapCell*> shoulders(outerCrest.begin(),outerCrest.end());
    // Keep a sparse journal for the real native grade and the
    // individual cells required to attach it to the original banks.
    RampTransaction transaction{x,y,high,{}};
    transaction.before.reserve(edits.size());
    std::vector<MapCell*> grade;
    grade.reserve(edits.size());
    for (const auto& edit : edits) {
        auto* cell=edit.cell;
        auto& work=WorkAt(CellX(cell),CellY(cell));
        transaction.before.push_back({*cell,work});
        grade.push_back(cell);
        cell->IsoTileTypeIndex=edit.tile;
        cell->Height=static_cast<uint8_t>(edit.sub);
        cell->Level=static_cast<uint8_t>(edit.z);
        cell->SlopeIndex=static_cast<uint8_t>(edit.slope);
        work.data[14]=targetId;
    }
    const auto restore=[&] {
        for (const auto& saved : transaction.before) {
            const int xx=CellX(&saved.cell), yy=CellY(&saved.cell);
            *GetCellAt(xx,yy)=saved.cell;
            WorkAt(xx,yy)=saved.work;
        }
    };
    const auto seatPavedBanks = [&] {
        constexpr int dx[]{0,1,0,-1}, dy[]{-1,0,1,0};
        constexpr int edge[][2]{{0,1},{1,2},{3,2},{0,3}};
        const int datum=high-4;
        struct WallSeat {
            std::vector<Edit> frames;
            int cost=0;
        };
        const auto inGrade=[&](const MapCell* cell) {
            return std::find(grade.begin(),grade.end(),cell)!=grade.end();
        };
        const auto blocksShoreGround = [&](const Shape& shape, const Placement& image) {
            bool clipped = false;
            ForEachDryCliffApronCell(shape,image,[&](XY at,int level) {
                const auto* cell = GetCellAt(at.first,at.second);
                if (!IsShoreTile(cell) || cell->Level != level) return;
                const auto* frame = TileCellAttrAt(cell->IsoTileTypeIndex,cell->Height);
                clipped |= frame && frame->hasFrame && frame->terrainType == 14;
            });
            return clipped;
        };
        std::vector<std::vector<WallSeat>> ends;
        for (const auto& wing : flanks) {
            const auto joint=AcrossRampFlank(catalogue,{origin.first+wing.x,origin.second+wing.y,wing.tile,datum,true});
            if (joint.dir<0) continue;
            const auto* neighbor=GetCellAt(joint.x,joint.y);
            if (neighbor && catalogue.shapes.count(neighbor->IsoTileTypeIndex)) continue;
            auto& seats=ends.emplace_back();
            for (const auto& tile : DryRampWalls().Entering(joint)) {
                const int ax=joint.x-tile.entry.x, ay=joint.y-tile.entry.y;
                const int id=shoreTileIndex_+tile.slot-1;
                const auto art=catalogue.shapes.find(id);
                if (art==catalogue.shapes.end() || art->second.frames.empty()) continue;
                const XY exit{ax+tile.exit.x+dx[tile.exit.dir],ay+tile.exit.y+dy[tile.exit.dir]};
                const auto* out=GetCellAt(exit.first,exit.second);
                if (!out || inGrade(out) || !IsPlaceholderTile(out) || IsWaterTile(out)
                    || (out->Level!=datum && out->Level!=high)) continue;
                WallSeat seat;
                const Placement image{ax,ay,id,datum,true};
                if (blocksShoreGround(art->second,image)) continue;
                for (const auto& frame : art->second.frames) {
                    const XY at{ax+frame.x,ay+frame.y};
                    auto* ground=editable(at);
                    const int z=datum+frame.z;
                    if (!ground || inGrade(ground)
                        || !FitsFixedTerrain(*ground,at.first,at.second,frame.sub,z,image)) break;
                    seat.frames.push_back({ground,id,frame.sub,z,frame.ramp});
                    seat.cost+=1+2*std::abs(ground->Level-z);
                }
                if (seat.frames.size()!=art->second.frames.size()) continue;
                const MicroCliffEnd following{exit.first,exit.second,tile.exit.dir^2,tile.exit.side};
                const auto& nextWalls = DryRampWalls().Entering(following);
                const bool meetsShore = std::any_of(nextWalls.begin(),nextWalls.end(),[&](const auto& next) {
                    const auto& shape = catalogue.shapes.at(shoreTileIndex_+next.slot-1);
                    return blocksShoreGround(shape,{following.x-next.entry.x,following.y-next.entry.y,shape.tile,datum,true});
                });
                // Only a return that can intersect the shore needs extra
                // fitting. Keep the waterline's dry GreenTile connection
                // available while selecting and seating the cliff mates.
                if (meetsShore) {
                    std::optional<WallSeat> continuation;
                    for (const auto& next : nextWalls) {
                        const int bx = following.x-next.entry.x, by = following.y-next.entry.y;
                        const auto& shape = catalogue.shapes.at(shoreTileIndex_+next.slot-1);
                        const auto* bank = GetCellAt(bx,by);
                        if (!bank || !IsPlaceholderTile(bank) || bank->Level != datum
                            || CliffSlotForHeightfield(bank,false) != next.slot
                            || !CliffFootprintFits(bank,next.slot,datum)) continue;
                        const XY port{bx+next.exit.x+dx[next.exit.dir],by+next.exit.y+dy[next.exit.dir]};
                        const auto* beyond = GetCellAt(port.first,port.second);
                        if (!beyond || !IsPlaceholderTile(beyond) || inGrade(beyond)
                            || IsPendingPlateauWaterFootprint(port.first,port.second)
                            || (beyond->Level != datum && beyond->Level != high)) continue;
                        WallSeat reach;
                        for (const auto& frame : shape.frames) {
                            auto* ground = editable({bx+frame.x,by+frame.y});
                            const int z = datum+frame.z;
                            if (!ground || inGrade(ground)
                                || std::any_of(seat.frames.begin(),seat.frames.end(),
                                    [&](const Edit& occupied) { return occupied.cell == ground; })) break;
                            reach.frames.push_back({ground,shape.tile,frame.sub,z,frame.ramp});
                            reach.cost += 1+2*std::abs(ground->Level-z);
                        }
                        if (reach.frames.size() != shape.frames.size()) continue;
                        if (!continuation || reach.cost < continuation->cost) continuation = std::move(reach);
                    }
                    if (!continuation) continue;
                    seat.cost += continuation->cost;
                    seat.frames.insert(seat.frames.end(),continuation->frames.begin(),continuation->frames.end());
                }
                if (tile.exit.dir!=(joint.dir^2)) seat.cost+=2;
                seats.push_back(std::move(seat));
            }
            if (seats.empty()) return false;
            std::stable_sort(seats.begin(),seats.end(),
                [](const WallSeat& a,const WallSeat& b) { return a.cost<b.cost; });
        }
        // Select both native mates together. Sharing even one subtile
        // would require one of the wings to be rebuilt after planning.
        if (ends.size()>2) return false;
        const WallSeat empty;
        const WallSeat* first=ends.empty() ? &empty : &ends.front().front();
        const WallSeat* second=&empty;
        if (ends.size()==2) {
            int best=(std::numeric_limits<int>::max)();
            for (const auto& a : ends[0]) {
                for (const auto& b : ends[1]) {
                    if (a.cost+b.cost>=best) break;
                    const bool clash=std::any_of(a.frames.begin(),a.frames.end(),[&](const Edit& f) {
                        return std::any_of(b.frames.begin(),b.frames.end(),[&](const Edit& g) { return f.cell==g.cell; });
                    });
                    if (clash) continue;
                    first=&a;
                    second=&b;
                    best=a.cost+b.cost;
                }
            }
            if (second==&empty) return false;
        }
        const auto save=[&](MapCell* cell) {
            auto& work=WorkAt(CellX(cell),CellY(cell));
            transaction.before.push_back({*cell,work});
        };
        for (const auto* wall : {first,second}) for (const auto& frame : wall->frames) {
            auto* cell=frame.cell;
            save(cell);
            cell->IsoTileTypeIndex=frame.tile;
            cell->Height=static_cast<uint8_t>(frame.sub);
            cell->Level=static_cast<uint8_t>(frame.z);
            cell->SlopeIndex=static_cast<uint8_t>(frame.slope);
            WorkAt(CellX(cell),CellY(cell)).data[14]=frame.z==high ? owner->id : targetId;
        }
        // Set the exposed flat bank vertices required by the native wings.
        // The two planned cliff images already occupy their own frames.
        std::map<XY,int> supports;
        for (const auto* cell : grade) {
            if (!cell->SlopeIndex || cell->SlopeIndex>=std::size(MapGenHills::Corners)) continue;
            const auto* art=TileCellAttrAt(cell->IsoTileTypeIndex,cell->Height);
            if (!art || art->terrainType==15) continue;
            const auto& heights=MapGenHills::Corners[cell->SlopeIndex];
            for (int dir=0;dir<4;++dir) {
                if (heights[edge[dir][0]]!=heights[edge[dir][1]]) continue;
                const XY at{CellX(cell)+dx[dir],CellY(cell)+dy[dir]};
                auto* ground=editable(at);
                if (!ground || inGrade(ground) || IsFixedTerrainCell(at.first,at.second)) continue;
                const int level=cell->Level+heights[edge[dir][0]];
                if (level!=datum && level!=high) return false;
                const auto [atLevel,inserted]=supports.emplace(at,level);
                if (!inserted && atLevel->second!=level) return false;
            }
        }
        for (const auto& [at,level] : supports) {
            auto* cell=GetCellAt(at.first,at.second);
            if (cell->Level==level) continue;
            save(cell);
            cell->Level=static_cast<uint8_t>(level);
            WorkAt(at.first,at.second).data[14]=level==high ? owner->id : targetId;
            transaction.bankCells.push_back(at);
        }
        return true;
    };
    const bool bankAlreadyProved = extendBank && FitDryRampFootprint(grade,high);
    if (extendBank && !bankAlreadyProved) {
        if (fitsRoute) {
            if (!seatPavedBanks()) { restore(); return reject("bank-layout"); }
        } else {
            const auto supports = DryRampBankSupport(grade,high,owner->id,targetId);
            // Recheck the bank only if the support pass changed its surface.
            if (supports.empty()) { restore(); return reject("bank-grade"); }
            for (const auto& [cell,level] : supports) {
                auto& work=WorkAt(CellX(cell),CellY(cell));
                transaction.before.push_back({*cell,work});
                grade.push_back(cell);
                cell->Level=static_cast<uint8_t>(level);
                work.data[14]=level==high ? owner->id : targetId;
                transaction.bankCells.emplace_back(CellX(cell),CellY(cell));
            }
        }
    }
    if (!FinishDryRampTread(grade,high,x,y,fitsRoute,transaction.bankCells,bankAlreadyProved,
        fitsRoute ? &transaction.wallApproaches : nullptr,highwayPreview ? nullptr : &transaction.rim)) {
        restore();
        return false;
    }
    bool fits=true;
    if (!RampHighlandConnected(shoulders)) {
        // Only test the previous shoulder connectivity when
        // there is a split across the proposed grade.
        std::vector<RampCellBackup> surface;
        if (!preview) for (const auto& saved : transaction.before) {
            const int xx=CellX(&saved.cell), yy=CellY(&saved.cell);
            surface.push_back({*GetCellAt(xx,yy),WorkAt(xx,yy)});
        }
        restore();
        fits=!RampHighlandConnected(shoulders);
        if (fits && !preview) for (const auto& saved : surface) {
            const int xx=CellX(&saved.cell), yy=CellY(&saved.cell);
            *GetCellAt(xx,yy)=saved.cell;
            WorkAt(xx,yy)=saved.work;
        }
    } else if (preview) restore();
    if (!fits) return reject("highland-access");
    if (!preview) {
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        if (GetEnvironmentVariableA("RMG_CAPTURE_RAMP_ROLLBACK",nullptr,0))
            std::printf("RAMP-TERMINAL-COMMIT anchor=%d,%d height=%d builder=native\n",x,y,high);
#endif
        if (!highwayPreview) RegisterFixedRamp(transaction);
        rampTransactions_.push_back(std::move(transaction));
        placedRamps_.push_back({x,y,owner->id,high});
    }
    return true;
}

bool RandomMapGenerator::StraightRampAt(MapRegion* owner, MapCell* highCell, int lowId, bool preview,
                                         int span, CellStruct downhill, const std::function<bool()>& fitsRoute)
{
    if ((!config_.connectivity && !requiredRamp_) || span<8 || span>12 || (span&1) || !owner || !highCell || !workCells_
        || slopeSetPiecesIndex_<0 || rampBaseIndex_<0 || !IsPlaceholderTile(highCell)
        || highCell->Level!=owner->level || EnvFlagSet("RMG_NOSTRAIGHTRAMP")) return false;

    const int x=CellX(highCell), y=CellY(highCell), high=owner->level;
    if (WorkAt(x,y).data[14]!=owner->id || !RampPlacementAllowed(x,y,owner->id,high)) return false;
    for (int d=0;d<8;d+=2) {
        const int nx=kDirX[d],ny=kDirY[d];
        if ((downhill.X || downhill.Y) && (nx!=downhill.X || ny!=downhill.Y)) continue;
        const auto* low=GetCellAt(x+nx,y+ny);
        if (!low || low->Level!=high-4 || IsWaterTile(low)) continue;
        const int targetId=WorkAt(x+nx,y+ny).data[14];
        const auto* target=FindRegionById(targetId);
        if ((lowId>=0 && lowId!=targetId) || !target || target->waterFamily || target->level!=high-4)
            continue;

        const int sign=nx+ny, slope=nx ? (sign>0 ? 3 : 1) : (sign>0 ? 4 : 2);
        const int preferred=span-5;
        const int first=(CoordHash(x,y,config_.mapRngSeed ^ d)&1u) ? 1 : -1;
        for (int lanes=preferred;lanes>=(span==8 ? 0 : preferred);--lanes) {
            if (!fitsRoute && lanes>=5) {
                const auto kit=NativeCliffRamp(slopeSetPiecesIndex_,rampBaseIndex_,slope,lanes,first,0,false,
                    CoordHash(x,y,config_.mapRngSeed)|1u);
                const int along=(nx ? x : y)+(sign>0 ? 1 : -4);
                const int across=(nx ? y : x)-3-lanes/2;
                const XY origin=nx ? XY{along,across} : XY{across,along};
                if (!kit.flanks.empty() && FitNativeDryRamp(owner,targetId,{x,y},origin,kit.flanks,kit.tread,preview,true,{}))
                    return true;
            }
            // A wide tread needs a break closer to its middle. With a
            // two-station stagger the native grade steps in two places,
            // using the same real slope tiles as the hand-placed examples.
            const int initial=lanes>=5 ? 2 : 1, other=3-initial;
            std::array<XY,7> variants{{{first*initial,0},{-first*initial,0},{first*other,0},
                {-first*other,0},{0,first},{0,-first},{0,0}}};
            if (fitsRoute) std::rotate(variants.begin(),variants.begin()+4,variants.end());
            // On wide openings, a complete flank can reach the intended
            // contour a station further up or down the same real bank.
            for (const int station : {0,-1,1})
            for (const auto [stagger,offset] : variants) {
                if (station && lanes<5) continue;
                if (std::abs(stagger)>lanes || (offset && lanes<3)) continue;
                const bool middleTurn=!fitsRoute && lanes>=5 && offset!=0;
                const auto kit=NativeCliffRamp(slopeSetPiecesIndex_,rampBaseIndex_,slope,lanes,stagger,offset,middleTurn);
                if (kit.flanks.empty()) continue;
                const int along=(nx ? x : y)+(sign>0 ? 1 : -4)-(middleTurn ? 0 : offset)+station;
                const int across=(nx ? y : x)-3-lanes/2;
                const XY origin=nx ? XY{along,across} : XY{across,along};

                if (FitNativeDryRamp(owner,targetId,{x,y},origin,kit.flanks,kit.tread,preview,lanes>=5,fitsRoute))
                    return true;
            }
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
    const int side = size_.workSide;
    const auto indexOf = [side](const MapCell* cell) { return CellX(cell)+side*CellY(cell); };
    std::vector<uint8_t> riverFloor;
    if (!ordinaryPlateauCells_.empty() && std::any_of(plateauWaterContacts_.begin(),plateauWaterContacts_.end(),
        [](const PlateauWaterContact& plan) { return !plan.dryGrade.empty(); })) {
        riverFloor.resize(GetWorkCellCount());
        for (const auto& plan : plateauWaterContacts_)
            for (const auto& [x,y] : plan.dryGrade) riverFloor[x+side*y] = 1;
    }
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
        && !IsFixedTerrainCell(CellX(c),CellY(c))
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
            const int first = indexOf(a), last = indexOf(b);
            // A dry and a river plateau can already touch beyond this gap.
            // Close their remaining narrow seam before tracing the common
            // rim, without filling a recess belonging to just one plateau.
            const bool joinsRiverFloor = !riverFloor.empty() && riverFloor[first] != riverFloor[last]
                && ordinaryPlateauCells_[riverFloor[first] ? last : first];
            if (component[first] == component[last] && !joinsRiverFloor && !mouth) continue;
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
    int margin = MapGenConnections::TerrainViewDistance;
    for (const auto& shape : world.shapes)
        margin = (std::max)(margin, (std::max)(shape.second.width, shape.second.height) + 2);
    left-=margin;top-=margin;right+=margin;bottom+=margin;
    return MapGenConnections::Crop(world, left, top, right, bottom);
}

// A wide ramp can itself supply a long straight, or complete one with the
// wall at its shoulder. Use the ordinary tread vertex editor to change the
// +2 contour while preserving the two real flank pieces and every adjacent
// cell edge. Local proofs reuse the native picture inventory; only ground
// levels and ordinary slopes vary. This runs before road reservations.
void RandomMapGenerator::ShapeCliffRampDirections(bool allowFlankRefit)
{
    using namespace MapGenConnections;
    auto world=CaptureTerrainConnections();
    const auto audit=SurveyCliffContourImages(world);
    const auto excess=[](const auto& runs) {
        double result=0.;
        for(const auto& run:runs) result+=run.length-MapGenPathStyle::NativeCliffDirectionLimit;
        return result;
    };
    RampFlankPairs pairedWings;
    const auto runs=CliffDirectionRuns(world,audit,&pairedWings);
    const auto refitFlanks = [&](const NativeDirectionRun& run,bool hasTread) {
        if (!allowFlankRefit) return;
        // Tight native pairs have no ordinary center cell to reshape.
        // Read the downhill grade from their real +2 subframes and offer
        // the same natural staggered wings used by other cliff descents.
        using Wing = std::array<int,3>;
        std::set<Wing> wings;
        for (const auto& step : run.steps) {
            const auto& p = step.piece;
            if (world.shapes.at(p.tile).kind == Kind::Ramp) wings.insert({p.x,p.y,p.datum});
        }
        // A tread path has one representative owner in its contour.
        // Its other wing can have a completely different usable apron.
        for (const auto& pair : pairedWings) {
            const Wing first{pair[0],pair[1],pair[2]}, last{pair[3],pair[4],pair[5]};
            if (wings.count(first) || wings.count(last)) {
                wings.insert(first);
                wings.insert(last);
            }
        }
        std::optional<std::vector<NativeDirectionRun>> originalRuns;
        const auto fitWings = [&](const Snapshot& input,const std::vector<XY>& released) {
            std::set<std::tuple<XY,int>> tried;
            for (const int retreat : {0,1,-1}) for (const auto& part : audit.pieces) {
                if (!wings.count({part.x,part.y,part.datum})) continue;
                const auto& art = world.shapes.at(part.tile);
                if (art.kind != Kind::Ramp) continue;
                for (const auto& frame : art.frames) {
                    if (frame.z != 2 || frame.ramp < 1 || frame.ramp > 4) continue;
                    const XY center{part.x+frame.x,part.y+frame.y};
                    const auto actual = world.cells.find(center);
                    if (actual == world.cells.end() || actual->second.tile != part.tile || actual->second.sub != frame.sub)
                        continue;
                    const bool alongX = frame.ramp%2 != 0;
                    const int sign = frame.ramp <= 2 ? -1 : 1;
                    const CellStruct downhill{static_cast<int16_t>(alongX ? sign : 0),static_cast<int16_t>(alongX ? 0 : sign)};
                    const int side = CoordHash(center.first,center.second,config_.mapRngSeed)&1 ? 1 : -1;
                    for (const int lane : {0,side,-side}) {
                        const XY crest{center.first-(2+retreat)*downhill.X+lane*!alongX,
                            center.second-(2+retreat)*downhill.Y+lane*alongX};
                        const auto high = input.cells.find(crest);
                        if (high == input.cells.end() || high->second.level != run.datum+4
                            || high->second.locked || !tried.emplace(crest,frame.ramp).second) continue;
                        for (const int stagger : {side,-side}) for (const int width : {hasTread ? 3 : 1,2,hasTread ? 5 : 3}) {
                            Snapshot revised;
                            if (!StageCliffDescentVariant(input,crest,downhill,0,revised,true,nullptr,width,stagger)) continue;
                            if (!originalRuns) originalRuns = CliffDirectionRuns(world,SurveyCliffContourImages(world));
                            const auto nextRuns = CliffDirectionRuns(revised,SurveyCliffContourImages(revised));
                            if (excess(nextRuns)+1e-7 >= excess(*originalRuns) || !PreservesNativeDirections(*originalRuns,nextRuns)) continue;
                            if (!released.empty() && !PreservesLandAccess(world,revised)) continue;
                            if (!ApplyTerrainConnectionChanges(revised)) continue;
                            for (const auto at : released) {
                                auto& cell = revised.cells.at(at);
                                const auto picture = revised.shapes.find(cell.tile);
                                const bool wall = picture != revised.shapes.end() && IsCliffFace(picture->second.kind);
                                if (wall) protectedLandRouteCells_.erase(at);
                                cell.locked = cell.reservedLandRoute = !wall;
                            }
                            world = std::move(revised);
                            DiagLog("DRY-RAMP-DIRECTION native wings crest=%d,%d width=%d",crest.first,crest.second,width);
                            return true;
                        }
                    }
                }
            }
            return false;
        };
        if (fitWings(world,{})) return;
        // The initial ramp reserves a provisional path through its landing.
        // Let its own native replacement move that path. Real road, bridge,
        // coast, and start reservations stay fixed in the trial.
        constexpr int Margin = 12;
        const int left=(std::min)(run.start.first,run.end.first)/2-Margin;
        const int right=(std::max)(run.start.first,run.end.first)/2+Margin;
        const int top=(std::min)(run.start.second,run.end.second)/2-Margin;
        const int bottom=(std::max)(run.start.second,run.end.second)/2+Margin;
        std::vector<XY> released;
        for (int x=left; x<=right; ++x) for (int y=top; y<=bottom; ++y) {
            const XY at{x,y};
            const auto c = world.cells.find(at);
            if (c != world.cells.end() && c->second.locked && c->second.reservedLandRoute
                && !highwayTerrainReservation_.count(at) && !IsStartBuildingApron(x,y)) released.push_back(at);
        }
        if (released.empty()) return;
        auto replan = world;
        for (const auto at : released) replan.cells.at(at).locked = false;
        fitWings(replan,released);
    };
    for(const auto& run:runs) {
        std::vector<XY> targets;
        for(const auto& step:run.steps) {
            if(step.replaceable || (step.from.first|step.from.second|step.to.first|step.to.second)&1) continue;
            // The half-cell lead from an external port to the +2 frame is
            // built into the flank TMP. For a touching pair both +2 frames
            // belong to the flanks as well. Moving unrelated slopes next to
            // that pair cannot change its line. Only try to reshape actual
            // ordinary grade between the centers, before any road covers it.
            const int x=step.from.first/2,y=step.from.second/2;
            const int dx=step.to.first/2-x,dy=step.to.second/2-y;
            const int n=std::gcd(std::abs(dx),std::abs(dy));
            for(int i=0;n && i<=n;++i) {
                const XY p{x+i*dx/n,y+i*dy/n};
                const auto found=world.cells.find(p);
                if(found==world.cells.end()) continue;
                const auto& c=found->second;
                if(c.locked || c.overlay>=0 || c.builtIsland || c.waterfallPlane || c.ramp<1 ||
                    c.tile!=rampBaseIndex_+c.ramp-1 || (c.level!=run.datum+2 && c.level!=run.datum+1)) continue;
                if(targets.empty() || targets.back()!=p) targets.push_back(p);
            }
        }
        if(targets.empty()) { refitFlanks(run,false); continue; }
        const auto target=targets[targets.size()/2];
        const int left=(std::min)(run.start.first,run.end.first)/2-10,right=(std::max)(run.start.first,run.end.first)/2+10;
        const int top=(std::min)(run.start.second,run.end.second)/2-10,bottom=(std::max)(run.start.second,run.end.second)/2+10;
        auto local=ConnectionArea(world,left,top,right,bottom);
        const auto localArt=SurveyCliffContourImages(local);
        RampFlankPairs expected;
        const auto before=CliffDirectionRuns(local,localArt,&expected);
        const double initial=excess(before);
        if(initial<=0. || expected.empty()) continue;
        std::vector<MapCell*> editable;
        for(int y=target.second-7;y<=target.second+7;++y) for(int x=target.first-7;x<=target.first+7;++x) {
            const auto found=local.cells.find({x,y});
            if(found==local.cells.end() || found->second.locked || found->second.overlay>=0
                || found->second.builtIsland || found->second.waterfallPlane) continue;
            if(auto* cell=GetCellAt(x,y)) editable.push_back(cell);
        }
        const auto proof=[&]() {
            for(const auto* cell:editable) {
                auto& draft=local.cells.at({CellX(cell),CellY(cell)});
                draft.tile=cell->IsoTileTypeIndex;draft.sub=cell->Height;
                draft.level=cell->Level;draft.ramp=cell->SlopeIndex;
            }
            RampFlankPairs revised;
            const auto after=CliffDirectionRuns(local,localArt,&revised);
            return revised==expected && excess(after)+1e-7<initial && PreservesNativeDirections(before,after);
        };
        if(!VaryDryRampTread(editable,run.datum+4,target.first,target.second,proof,true)) {
            refitFlanks(run,true);
            continue;
        }
        for(const auto* cell:editable) {
            const XY at{CellX(cell),CellY(cell)};
            world.cells.at(at)=local.cells.at(at);
        }
    }
}

static bool PreservesDecorationRoutes(const Snapshot& before, const Snapshot& after,
    const std::set<XY>& reserved, LandAccessWindow window)
{
    // A new back wall can cover a reserved path outside the stamped art.
    window.left -= 2;
    window.top -= 2;
    auto at = reserved.lower_bound({window.left, (std::numeric_limits<int>::min)()});
    for (; at != reserved.end() && at->first <= window.right; ++at) {
        if (window.Contains(*at) && MapGenConnections::IsCliffBackCovered(after,*at)
            && !MapGenConnections::IsCliffBackCovered(before,*at)) return false;
    }
    return true;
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
        const bool occupied = scene.terrainObjects && scene.terrainObjects->count(at);
        if (!cell.sand && cell.level >= 0 && cell.level <= 12
            && (occupied || MapGenOre::OverlayKind(cell.overlay) != MapGenOre::Kind::None)) {
            // The beach painter skips terrain objects and mineral cells.
            // Keep new shore frames far enough away to leave a paintable collar.
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                const int x = at.first + dx, y = at.second + dy;
                if (x >= 0 && y >= 0 && x < side && y < side) blocked[x + side*y] |= 1u << cell.level;
            }
            continue;
        }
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

// A local proof only depends on its crop. Several passes can see that same
// crop while changing unrelated cliffs or rebuilding the larger region.
struct RandomMapGenerator::CliffDraftMemo
{
    using Bounds = std::tuple<int, int, int, int>;
    using CellKey = std::tuple<XY, int, int, int, int, int, int, bool, bool, bool, bool, bool, bool>;
    using Draft = std::pair<bool, std::vector<CellKey>>;
    using RampRuns = std::map<std::tuple<int,int,int,int>,double>;
    struct Window {
        MapGenConnections::Snapshot scene;
        MapGenConnections::Audit prior;
        std::set<Draft> rejected;
        std::optional<RampRuns> rampRuns;
    };

    static RampRuns RampDirectionRuns(const Snapshot& scene, const Audit& audit)
    {
        RampRuns lengths;
        for (const auto& run : CliffDirectionRuns(scene,audit)) for (const auto& step : run.steps) {
            const auto& p = step.piece;
            if (scene.shapes.at(p.tile).kind != Kind::Ramp) continue;
            auto& length = lengths[{p.x,p.y,p.tile,p.datum}];
            length = (std::max)(length,run.length);
        }
        return lengths;
    }

    template<class Entry>
    static CellKey Key(const Entry& entry)
    {
        const auto& cell = entry.second;
        return {entry.first, cell.tile, cell.sub, cell.level, cell.ramp, cell.overlay, cell.overlayData,
            cell.locked, cell.sand, cell.waterfallPlane, cell.builtIsland, cell.reservedSeaLane, cell.reservedLandRoute};
    }

    std::shared_ptr<Window> FindOrAudit(Bounds bounds, MapGenConnections::Snapshot local)
    {
        const auto found = windows.find(bounds);
        if (found != windows.end()) for (const auto& window : found->second)
            if (SameWindow(window->scene, local)) return window;

        auto prior = MapGenConnections::Check(local);
        auto window = std::make_shared<Window>(Window{std::move(local), std::move(prior), {}});
        if (numWindows < 256) {
            windows[bounds].push_back(window);
            ++numWindows;
        }
        return window;
    }

    void RememberRejection(Window& window, Draft draft)
    {
        if (numRejections < 16384 && window.rejected.insert(std::move(draft)).second)
            ++numRejections;
    }

private:
    static bool SameShapes(const MapGenConnections::ShapeCatalogue& a, const MapGenConnections::ShapeCatalogue& b)
    {
        if (a.SharesStorageWith(b)) return true;
        return std::equal(a.begin(), a.end(), b.begin(), b.end(), [](const auto& left, const auto& right) {
            const auto& x = left.second;
            const auto& y = right.second;
            return left.first == right.first
                && std::tie(x.tile, x.slot, x.family, x.kind, x.width, x.height, x.pavedBridge, x.straightPavement)
                == std::tie(y.tile, y.slot, y.family, y.kind, y.width, y.height, y.pavedBridge, y.straightPavement)
                && std::equal(x.frames.begin(), x.frames.end(), y.frames.begin(), y.frames.end(), [](const auto& p, const auto& q) {
                    return std::tie(p.x, p.y, p.sub, p.z, p.ramp, p.terrain) == std::tie(q.x, q.y, q.sub, q.z, q.ramp, q.terrain);
                })
                && std::equal(x.ports.begin(), x.ports.end(), y.ports.begin(), y.ports.end(), [](const auto& p, const auto& q) {
                    return std::tie(p.x, p.y, p.dir, p.side, p.datum, p.domain, p.highway)
                        == std::tie(q.x, q.y, q.dir, q.side, q.datum, q.domain, q.highway);
                });
        });
    }

    static bool SameWindow(const MapGenConnections::Snapshot& a, const MapGenConnections::Snapshot& b)
    {
        return std::tie(a.mapWidth, a.mapHeight, a.baseLevel, a.beachTile, a.wheelLandMask, a.wheelBlockedOverlays,
                   a.surfaceRamps, a.surfaceTerrains, a.foundations, a.bridgeRepairHuts)
            == std::tie(b.mapWidth, b.mapHeight, b.baseLevel, b.beachTile, b.wheelLandMask, b.wheelBlockedOverlays,
                   b.surfaceRamps, b.surfaceTerrains, b.foundations, b.bridgeRepairHuts)
            && (a.terrainObjects == b.terrainObjects || (a.terrainObjects && b.terrainObjects && *a.terrainObjects == *b.terrainObjects))
            && std::equal(a.cells.begin(), a.cells.end(), b.cells.begin(), b.cells.end(), [](const auto& x, const auto& y) {
                return Key(x) == Key(y);
            })
            && SameShapes(a.shapes, b.shapes) && SameShapes(a.roadShapes, b.roadShapes);
    }

    std::map<Bounds, std::vector<std::shared_ptr<Window>>> windows;
    int numWindows = 0, numRejections = 0;
};

void RandomMapGenerator::RefineConnectedTiles(bool shore,bool placeLandmarks,int naturalShoreCode,bool varyShoreline,
    bool regionWindows, ShoreStyleSearch shoreSearch)
{
    if (!cellSlots_ || !workCells_) return;
    const bool strictShore = shoreSearch == ShoreStyleSearch::DirectionLimit;
    const bool examplesOnly = shoreSearch != ShoreStyleSearch::LocalPaths;
    const bool crowdedCoastOnly = shoreSearch == ShoreStyleSearch::CrowdedCoastExamples;
    // Bound all recursive restarts and searches of this invocation. A repeated
    // terrain state cannot make further progress; leave it for the audit.
    struct RepairState { int depth=0,restarts=0,artRestarts=0,shoreStylePasses=0,search=0,joinSearch=0,clearanceSearch=0,candidates=0,reverseVisits=0,localRejected=0,localCacheHits=0,unpaintedEdges=0,repeatedDrafts=0; bool profile=false,proof=false,styleShoreline=false,shoreContoursSettled=false,sceneValid=false,artPhase=false,artChanged=false,artPrepared=false; uint64_t sceneHash=0; MapGenConnections::Snapshot scene; uint64_t started=0,auditMs=0,accessMs=0,copyMs=0,reverseMs=0,localMs=0; std::set<uint64_t> seen; std::set<std::tuple<std::string,int,int>> shoreTopologyIssues; std::map<std::tuple<int,int,int,uint64_t>,int> terminalBudgets;
        std::optional<Snapshot> reusableWorld;
        std::optional<ShoreTopologyInventory> shoreTopology;
        std::optional<std::set<XY>> originalUpperAccess;
        std::optional<XY> lostUpperGround;
        bool shoreStripsSettled = false;
    };
    static thread_local RepairState repairState;
    static thread_local bool finalRetry=false;
    static thread_local bool deferDryArt = false;
    if(!repairState.depth) {
        repairState.reusableWorld.reset();
        repairState.shoreTopology.reset();
        repairState.originalUpperAccess.reset();
        repairState.lostUpperGround.reset();
        deferDryArt = !shore && regionWindows;
        repairState.restarts=64;repairState.artRestarts=16;repairState.shoreStylePasses=0;repairState.styleShoreline=varyShoreline;repairState.shoreContoursSettled=false;repairState.artPhase=false;repairState.artChanged=false;repairState.artPrepared=false;repairState.search=36000;repairState.joinSearch=12000;repairState.clearanceSearch=6000;repairState.seen.clear();repairState.shoreTopologyIssues.clear();repairState.terminalBudgets.clear();
        repairState.shoreStripsSettled = false;
#if RMG_DEV
        char flag[4]={};repairState.profile=GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",flag,sizeof(flag))!=0;
        repairState.proof=GetEnvironmentVariableA("RMG_QA_VERIFY_CONNECTIONS",flag,sizeof(flag))!=0;repairState.sceneValid=false;
#else
        repairState.profile=false;
        repairState.proof=false;repairState.sceneValid=false;
#endif
        repairState.started=GetTickCount64();repairState.auditMs=repairState.accessMs=repairState.copyMs=repairState.reverseMs=0;repairState.candidates=repairState.reverseVisits=repairState.localRejected=repairState.localCacheHits=repairState.unpaintedEdges=repairState.repeatedDrafts=0;repairState.localMs=0;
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
        return hash^(placeLandmarks?0x9E3779B97F4A7C15ULL:0)^(static_cast<uint64_t>(naturalShoreCode)<<17)
            ^(repairState.styleShoreline?0x5348594C45ULL:0)^(deferDryArt ? 0x6F7649962C392173ULL : 0)
            ^(strictShore ? 0x48B96451ULL : 0)^(examplesOnly ? 0x67A1367EULL : 0)^(crowdedCoastOnly ? 0xB4A57u : 0);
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
    std::vector<MapGenConnections::NativeDirectionRun> straightShores;
    if (strictShore) {
        straightShores = MapGenConnections::WaterShoreDirectionRuns(original,originalAudit);
        if (std::none_of(straightShores.begin(),straightShores.end(),[](const auto& run) {
                return run.kind==MapGenConnections::NativeDirectionKind::NativeShore;
            })) return;
    }
    std::vector<MapGenConnections::ShoreStyleRun> earlyCoastReview;
    if (crowdedCoastOnly) {
        // The ordinary early pass still has the room to address isolated
        // repeats. Only a visibly crowded initial coast needs both chances.
        earlyCoastReview = MapGenConnections::ShoreStyleRuns(original, originalAudit, true);
        if ((primaryIslandFootprint_.plannedRimBays || waterAmount_ >= 70) && !riverChannelMask_.empty()) {
            const int side = size_.workSide;
            // Keep the rim's planned bays and the small dry margins of
            // high-water islands. Survey only the newly cut river here.
            earlyCoastReview.erase(std::remove_if(earlyCoastReview.begin(), earlyCoastReview.end(), [&](const auto& run) {
                for (int dy = -5; dy <= 5; ++dy) for (int dx = -5; dx <= 5; ++dx) {
                    const int x = run.at.first + dx, y = run.at.second + dy;
                    if (x >= 0 && y >= 0 && x < side && y < side && riverChannelMask_[x + side*y]) return false;
                }
                return true;
            }), earlyCoastReview.end());
            if (earlyCoastReview.size() < 8) return;
        } else {
            const auto repeats = std::count_if(earlyCoastReview.begin(), earlyCoastReview.end(),
                [](const auto& run) { return run.repeatedGeometry; });
            const auto longReaches = std::count_if(earlyCoastReview.begin(), earlyCoastReview.end(),
                [](const auto& run) { return run.directionPenalty > 0; });
            if (repeats < 24 && longReaches < 18) return;
        }
    }
    // Before a broad inland water body is used for cliff and bridge
    // planning, spend its local geometry budget on visible review runs.
    // Keep the tighter per-bank fitting on narrower transit corridors.
    const bool largeInlandBody = naturalShoreCode > 0 && !UsesIslandWaterLayout(config_.landType)
        && size_.VisibleCellCount() >= 40000;
    const bool highwayApproach = largeInlandBody && NeedsHighwayCliffCrossing();
    bool reviewInlandBody = largeInlandBody && (GetWaterAmount() >= 70
        || (GetWaterAmount() >= 55 && !highwayApproach));
    const auto belongsToBody = [&](const MapGenConnections::ShoreStyleRun& run) {
        const auto* cell = GetCellAt(run.at.first,run.at.second);
        return cell && WorkAt(run.at.first,run.at.second).data[14] == naturalShoreCode;
    };
    const auto bodyStyleIssue = [&](const MapGenConnections::ShoreStyleRun& run) {
        if (!belongsToBody(run)) return false;
        if (run.narrowReturn) return true;
        if (reviewInlandBody) return run.repeatedGeometry || run.repeatedDirection || run.directionPenalty > 0;
        if (!run.repeatedGeometry) return false;
        // A pair of complete equal offset tiles is already visible and
        // has catalogued substitutes. Fit it while the bank is still free.
        const int slot = GetCellAt(run.at.first,run.at.second)->IsoTileTypeIndex-shorePieces_+1;
        return run.length > MapGenPathStyle::NativeShoreGeometryLimit
            || (run.limit == 1 && MapGenPathStyle::IsShoreOffset(slot));
    };
    std::vector<MapGenConnections::ShoreStyleRun> firstBodyReview;
    if (largeInlandBody && !varyShoreline && NeedsInlandConnections()) {
        auto runs = MapGenConnections::ShoreStyleRuns(original,originalAudit,true);
        // A narrow overall water budget can still contain a long trunk.
        // Use the visible findings to select its work before high ground
        // and road approaches take away the free side of the shore.
        const auto repeatedReaches = std::count_if(runs.begin(), runs.end(), [&](const auto& run) {
            return belongsToBody(run) && (run.repeatedDirection || run.directionPenalty > 0 || run.narrowReturn);
        });
        const bool crowdedBody = repeatedReaches >= 5;
        reviewInlandBody |= crowdedBody;
        runs.erase(std::remove_if(runs.begin(),runs.end(),[&](const auto& run) {
            return !bodyStyleIssue(run);
        }),runs.end());
        if (reviewInlandBody && (crowdedBody || !highwayApproach) && runs.size() >= 8)
            firstBodyReview = std::move(runs);
    }
    const bool reviewAtFirstFit = !firstBodyReview.empty();
    ++repairState.depth;
    const auto finish=[&]() {
        if(!root)return;
        if(!shore)RefineWaterCliffTiles();
        auto finalScene = CaptureTerrainConnections();
        std::optional<MapGenConnections::Audit> finalProof{MapGenConnections::Check(finalScene)};
        auto& after = *finalProof;
        // This pass proves the original locked images unchanged. The
        // final strip pass separately proves surface-equivalent framing
        // under bridge decks without undoing these geometry edits.
        if (!examplesOnly && !naturalShoreCode && CompactNativeStrips(finalScene,after,config_.mapRngSeed,shore)
            && !ApplyTerrainConnectionChanges(finalScene)) {
            finalScene = CaptureTerrainConnections();
            after = MapGenConnections::Check(finalScene);
        }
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
        const bool keepsWater = WaterLandformsIntact(finalScene, &finalProof);
        if(valid && keepsWater && !after.HardErrors() && shore && !naturalShoreCode
            && shoreSearch==ShoreStyleSearch::NativeExamples) {
            RecordContourPatches(original,finalScene,Domain::Shore,earlyContourPatches_);
        }
        if(!valid || !keepsWater) {
            for(const auto&entry:original.cells) {
                auto*c=GetCellAt(entry.first.first,entry.first.second);const auto&v=entry.second;
                c->IsoTileTypeIndex=v.tile;c->Height=static_cast<uint8_t>(v.sub);c->Level=v.level;c->SlopeIndex=static_cast<uint8_t>(v.ramp);
            }
            decorativeTerrain_=originalDecorative;shoreStyleCells_=originalShoreStyle;
            DiagLog("CONNECTED rollback reason=%s", keepsWater ? "hard-constraint" : "water-landform");
        }
        // Lake-by-lake styling owns only its water body. An already proved
        // clean join also needs no further generic repair or full scan.
        const auto& settled = valid && keepsWater ? after : originalAudit;
        const auto current = naturalShoreCode > 0 || !settled.HardErrors() ? settled
            : RepairTerrainConnections(256,8,shore?MapGenConnections::RepairScope::Shores:MapGenConnections::RepairScope::Cliffs,
                regionWindows).after;
        connectionRefineHash_[shore?1:0]=fingerprint();
        connectionRefineValid_[shore?1:0]=true;
        if(repairState.profile)std::printf("CONNECTION-PROFILE shore=%d ms=%llu candidates=%d audit=%llu access=%llu copy=%llu reverse=%llu nodes=%d restarts=%d local=%llu rejected-local=%d cache-hits=%d early-height-edges=%d hard=%d/%d repeated-drafts=%d\n",
            shore?1:0,GetTickCount64()-repairState.started,repairState.candidates,repairState.auditMs,repairState.accessMs,repairState.copyMs,repairState.reverseMs,repairState.reverseVisits,64-repairState.restarts,repairState.localMs,repairState.localRejected,repairState.localCacheHits,repairState.unpaintedEdges,originalAudit.HardErrors(),after.HardErrors(),repairState.repeatedDrafts);
        const bool pending=shore?current.Count("shore_port")>0:(current.Count("cliff_port")>0 || current.Count("unpainted_height_edge")>0);
        const bool layoutChanged = connectionRefineHash_[shore ? 1 : 0] != stateHash;
        // An unchanged input would repeat the same deterministic searches.
        // A subsequent edit changes the fingerprint and makes it eligible again.
        connectionRefineValid_[shore ? 1 : 0] = !pending || !layoutChanged;
        if (naturalShoreCode > 0 && !varyShoreline && !reviewAtFirstFit) {
            // The freely formed bank already removes many repeats. Finish
            // only a remaining visible run before region and road planning.
            const auto& scene = valid && keepsWater ? finalScene : original;
            const auto runs = MapGenConnections::ShoreStyleRuns(scene, current, reviewInlandBody);
            if (std::any_of(runs.begin(), runs.end(), bodyStyleIssue))
                RefineConnectedTiles(true, false, naturalShoreCode, true);
            return;
        }
        // Corner/strip geometry can free space after a bounded structural
        // pass has already spent its searches. Give that new layout one
        // fresh structural pass before any objects occupy the repaired land.
        if(!examplesOnly && naturalShoreCode <= 0 && pending && layoutChanged && repairState.artChanged && !finalRetry) {
            finalRetry=true;RefineConnectedTiles(shore,placeLandmarks,0,false,regionWindows);finalRetry=false;
        }
    };
    struct Exit { RepairState& state; std::function<void()> finish; ~Exit(){--state.depth;finish();} } exit{repairState,finish};
    const int first=shore?shorePieces_:shoreTileIndex_,count=shore?42:40;
    if(first<0)return;
    const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
    struct Frame {int x,y,sub,z;};
    struct Shape {int w=0,h=0,tile=0;MicroCliffLink link;std::vector<Frame> frames;bool upperOnly=true;};
    std::vector<Shape> shapes(count+1);
    for(int slot=1;slot<=count;++slot) {
        const auto*a=TileCellAttrAt(first+slot-1,0);if(!a || a->cellsInX<1 || a->cellsInY<1)continue;
        auto&s=shapes[slot];s.w=a->cellsInX;s.h=a->cellsInY;s.tile=first+slot-1;
        s.link=shore?MicroShoreLinks(slot):MicroCliffLinks(slot);
        for(int y=0;y<s.h;++y)for(int x=0;x<s.w;++x) {
            const int sub=x+y*s.w,z=shore?0:CliffSubCellZ(slot,sub);
            if(z<0 || !TileCellHasFrame(first+slot-1,sub))continue;
            s.frames.push_back({x,y,sub,z});
            s.upperOnly &= z==4;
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
    const auto wallPortHash=[](const Key& key) {
        const auto [x,y,dir,side,datum]=key;
        return DryCliffPortHash{}({x,y,dir,side}) ^ (static_cast<size_t>(datum)*2166136261u);
    };
    using WallPorts = std::unordered_map<Key,int,decltype(wallPortHash)>;
    const auto wallPort = [&](const Piece& p,int end) -> Key {
        const auto& port = shapes[p.slot].link.ends[end];
        return {p.x+port.x,p.y+port.y,port.dir,port.side,p.base};
    };
    const auto acrossWall = [&](const Key& port) -> Key {
        const auto& [x,y,dir,side,datum] = port;
        return {x+dx[dir],y+dy[dir],dir^2,side,datum};
    };
    const auto unsupportedLoops=[&](const std::vector<Piece>&path) {
        // Lookups follow the pieces and their native end order. The index
        // still keeps the last owner of a port when two drafts overlap.
        WallPorts graph(0,wallPortHash);
        graph.reserve(2*path.size());
        for(size_t i=0;i<path.size();++i)for(int end : {0,1}) graph[wallPort(path[i],end)]=static_cast<int>(i);
        std::vector<uint8_t> visited(path.size(),0);std::vector<std::vector<int>> loops;
        for(size_t root=0;root<path.size();++root) {
            if(visited[root])continue;
            std::vector<int> group{static_cast<int>(root)};visited[root]=1;bool closed=true,allUpper=true;
            for(size_t j=0;j<group.size();++j) {
                const auto&p=path[group[j]];
                allUpper&=shapes[p.slot].upperOnly;
                for(int end : {0,1}) {
                    const auto n=graph.find(acrossWall(wallPort(p,end)));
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

    struct CurrentWallGraph {
        WallPorts ports;
        std::vector<std::vector<int>> existingLoops;
        uint64_t layout;
        bool ambiguousPorts = false;
    };
    std::optional<CurrentWallGraph> currentWalls;
    const auto keepsWallTopology = [&](const std::vector<int>& erased,const std::vector<Piece>& added) {
        const auto fullProof = [&] {
            std::vector<Piece> updated;
            for (size_t i = 0; i < pieces.size(); ++i)
                if (std::find(erased.begin(),erased.end(),static_cast<int>(i)) == erased.end() && holds(pieces[i]))
                    updated.push_back(pieces[i]);
            updated.insert(updated.end(),added.begin(),added.end());
            return unsupportedLoops(updated).empty();
        };
        if (!currentWalls || currentWalls->layout != expectedStateHash) {
            CurrentWallGraph graph{WallPorts(0,wallPortHash),{},expectedStateHash};
            graph.ports.reserve(2*pieces.size());
            std::vector<Piece> live;
            std::vector<int> originalIds;
            for (int i = 0; i < static_cast<int>(pieces.size()); ++i) {
                if (!holds(pieces[i])) continue;
                for (int end : {0,1}) graph.ambiguousPorts |= !graph.ports.emplace(wallPort(pieces[i],end),i).second;
                live.push_back(pieces[i]);
                originalIds.push_back(i);
            }
            if (!graph.ambiguousPorts) {
                graph.existingLoops = unsupportedLoops(live);
                for (auto& loop : graph.existingLoops) for (int& i : loop) i = originalIds[i];
            }
            currentWalls.emplace(std::move(graph));
        }
        const auto& graph = *currentWalls;
        if (graph.ambiguousPorts) return fullProof();
        const auto removed = [&](int id) { return std::find(erased.begin(),erased.end(),id) != erased.end(); };
        const int firstAdded = static_cast<int>(pieces.size());
        WallPorts edits(0,wallPortHash);
        for (size_t i = 0; i < added.size(); ++i) for (int end : {0,1}) {
            const auto port = wallPort(added[i],end);
            const auto prior = graph.ports.find(port);
            if ((prior != graph.ports.end() && !removed(prior->second))
                || !edits.emplace(port,firstAdded+static_cast<int>(i)).second) return fullProof();
        }
        for (const auto& loop : graph.existingLoops)
            if (std::none_of(loop.begin(),loop.end(),removed)) return false;
        const auto owner = [&](const Key& port) {
            const auto insert = edits.find(port);
            if (insert != edits.end()) return insert->second;
            const auto previous = graph.ports.find(port);
            return previous != graph.ports.end() && !removed(previous->second) ? previous->second : -1;
        };
        const auto pieceAt = [&](int id) -> const Piece& { return id < firstAdded ? pieces[id] : added[id-firstAdded]; };
        // With unique reciprocal ports, removing pieces can only break
        // loops. Every newly closed loop must include a new image. Follow
        // that chain until it closes, meets a real face, or opens out.
        for (int i = 0; i < static_cast<int>(added.size()); ++i) {
            const int root = firstAdded+i;
            if (!shapes[added[i].slot].upperOnly) continue;
            auto outgoing = wallPort(added[i],0);
            for (size_t step = 0; step <= pieces.size()+added.size(); ++step) {
                const auto mate = acrossWall(outgoing);
                const int peer = owner(mate);
                if (peer < 0 || !shapes[pieceAt(peer).slot].upperOnly) break;
                if (peer == root) return false;
                const auto& next = pieceAt(peer);
                outgoing = wallPort(next,wallPort(next,0) == mate ? 1 : 0);
                if (step == pieces.size()+added.size()) return fullProof();
            }
        }
        return true;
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
    std::map<CliffDraftMemo::Bounds, std::shared_ptr<CliffDraftMemo::Window>> localAudits;
    auto& originalUpperAccess=repairState.originalUpperAccess;
    auto& reusableWorld=repairState.reusableWorld;
    const auto invalidatePatchProof=[&](bool resetWorld=true) {
        localAudits.clear();
        originalUpperAccess.reset();
        repairState.lostUpperGround.reset();
        if (resetWorld) reusableWorld.reset();
    };
    const auto ensurePatchBase = [&] {
        if (repairState.sceneValid && repairState.sceneHash == expectedStateHash) return;
        patchBase = CaptureTerrainConnections();
        repairState.sceneHash = expectedStateHash;
        repairState.sceneValid = true;
        repairState.shoreTopology.reset();
        invalidatePatchProof();
    };
    if (!shore && !cliffDraftMemo_) cliffDraftMemo_ = std::make_shared<CliffDraftMemo>();
    const auto safeConnectionPatch=[&](std::map<std::pair<int,int>,MapGenConnections::Cell>& input,bool waterfallJoin=false,bool closeCliff=false,const std::function<bool()>& topology={}) {
        ensurePatchBase();
        ++repairState.candidates;if(input.empty())return false;
        auto patch=input;
        for(auto& entry:patch) {
            if (!FitsFixedTerrainFrame(entry.first,entry.second,patchBase.shapes)) return false;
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
        constexpr int RampDirectionReach = static_cast<int>(MapGenPathStyle::NativeCliffDirectionLimit)+2;
        const bool nearRamp = !shore && std::any_of(terminalCaps.begin()+waterfallCaps.size(),terminalCaps.end(),[&](const auto& cap) {
            return cap.end.x >= left-RampDirectionReach && cap.end.x <= right+RampDirectionReach
                && cap.end.y >= top-RampDirectionReach && cap.end.y <= bottom+RampDirectionReach;
        });
        auto cached=localAudits.find(bounds);
        if(cached==localAudits.end()) {
            if(localAudits.size()>=32)localAudits.clear();
            // A native crossing includes its second flank and the entire
            // tread. Read beyond the frame halo when closing a joint beside it.
            const int extra = nearRamp ? RampDirectionReach : 0;
            auto local=ConnectionArea(patchBase,left-extra,top-extra,right+extra,bottom+extra);
            std::shared_ptr<CliffDraftMemo::Window> window;
            if (shore) {
                auto prior = MapGenConnections::Check(local);
                window = std::make_shared<CliffDraftMemo::Window>(
                    CliffDraftMemo::Window{std::move(local), std::move(prior), {}});
            } else {
                window = cliffDraftMemo_->FindOrAudit(bounds, std::move(local));
            }
            cached=localAudits.emplace(bounds, std::move(window)).first;
        } else ++repairState.localCacheHits;
        auto& window = *cached->second;
        const auto& localBefore=window.scene;const auto& priorLocal=window.prior;
        CliffDraftMemo::Draft cliffDraft{closeCliff, {}};
        if (!shore) {
            cliffDraft.second.reserve(patch.size());
            for (const auto& entry : patch)
                cliffDraft.second.push_back(CliffDraftMemo::Key(entry));
            if (window.rejected.count(cliffDraft)) {
                ++repairState.localRejected;
                ++repairState.repeatedDrafts;
                return false;
            }
        }
        const auto rejectLocal = [&] {
            ++repairState.localRejected;
            if (!shore) cliffDraftMemo_->RememberRejection(window, std::move(cliffDraft));
            return false;
        };
        auto localAfter=localBefore;
        for(const auto& entry:patch)localAfter.cells[entry.first]=entry.second;
        // Moving a back wall can surround an untouched ground cell as well
        // as expose its former frames. Settle the whole proven low-side
        // pocket in this transaction, starting from both kinds of cells.
        constexpr MapGenConnections::XY touches[]{{0,0},{0,-1},{1,0},{0,1},{-1,0}};
        std::map<std::pair<int,int>,int> lowGround;
        std::set<MapGenConnections::XY> inspected;
        for(const auto& e:patch)for(const auto& offset:touches) {
            const MapGenConnections::XY at{e.first.first+offset.first,e.first.second+offset.second};
            const auto cell=localAfter.cells.find(at);
            if (cell==localAfter.cells.end() || cell->second.level<4 || cell->second.ramp
                || cell->second.locked || cell->second.overlay>=0 || localAfter.shapes.count(cell->second.tile)
                || !inspected.insert(at).second) continue;
            std::vector<MapGenConnections::XY> group;
            const int low=MapGenConnections::EnclosedCliffGroundPlane(localAfter,at,&group);
            if(low<0)continue;
            inspected.insert(group.begin(),group.end());
            const bool clear=std::all_of(group.begin(),group.end(),[&](const auto xy) {
                const auto& c=localAfter.cells.at(xy);
                return MapGenConnections::CanGradeTerrain(c,false) && !localAfter.roadShapes.count(c.tile)
                    && (!localAfter.terrainObjects || !localAfter.terrainObjects->count(xy));
            });
            if(clear)for(const auto xy:group)lowGround[xy]=low;
        }
        for(const auto& e:lowGround) {
            auto& c=localAfter.cells.at(e.first);
            c.level=e.second;
            if (!FitsFixedTerrainFrame(e.first,c,patchBase.shapes)) return rejectLocal();
            patch[e.first]=c;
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
                    if (repairState.profile) repairState.localMs += GetTickCount64() - localStarted;
                    return rejectLocal();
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
        const bool fullLocalAudit = shore || s_bDiagLogEnabled;
        auto nextLocal = fullLocalAudit ? MapGenConnections::Check(localAfter) : MapGenConnections::Audit{};
        const bool localValid = fullLocalAudit
            ? MapGenConnections::PreservesHardConstraints(localBefore, localAfter, priorLocal, nextLocal)
                && (!closeCliff || nextLocal.Count("cliff_port") < priorLocal.Count("cliff_port"))
            : MapGenConnections::PreservesCliffDraft(localBefore, localAfter, priorLocal, closeCliff);
        if(repairState.profile)repairState.localMs+=GetTickCount64()-localStarted;
        if(!localValid){
            if(s_bDiagLogEnabled)for(const auto& issue:nextLocal.issues)if(issue.hard) {
                bool existing=false;for(const auto& old:priorLocal.issues)if(old.hard && old.code==issue.code && old.x==issue.x && old.y==issue.y){existing=true;break;}
                if(!existing)DiagLog("CONNECTED-PATCH rejected %s (%d,%d) tile=%d expected=%d actual=%d",issue.code.c_str(),issue.x,issue.y,issue.tile,issue.expected,issue.actual);
            }
            return rejectLocal();
        }
        if (nearRamp) {
            // A native join can close a cliff port by moving a corner one
            // cell away from the ramp. That also extends the actual +2
            // contour. Keep the taper available to the road planner by
            // trying a different joint when this creates a long run.
            if (!window.rampRuns) window.rampRuns = CliffDraftMemo::RampDirectionRuns(localBefore,priorLocal);
            if (!fullLocalAudit) nextLocal = MapGenConnections::Check(localAfter);
            for (const auto& [ramp,length] : CliffDraftMemo::RampDirectionRuns(localAfter,nextLocal)) {
                const auto prior = window.rampRuns->find(ramp);
                if (prior == window.rampRuns->end() || length > prior->second+1e-7) return rejectLocal();
            }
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
        const auto access=repairState.profile?GetTickCount64():0;
        LandAccessWindow edited{left,top,right,bottom};
        for (const auto& entry : lowGround) {
            const auto [x,y] = entry.first;
            edited.left = (std::min)(edited.left,x);
            edited.top = (std::min)(edited.top,y);
            edited.right = (std::max)(edited.right,x);
            edited.bottom = (std::max)(edited.bottom,y);
        }
        const bool needsAccess = !addsOnly && !waterfallJoin;
        const bool withinCrop = edited.left == left && edited.right == right && edited.top == top && edited.bottom == bottom;
        // The cropped audit already owns the terrain that a local land
        // proof needs. Only make a whole-map copy for unresolved exits or
        // when a dependent edit expanded beyond that crop's verified rim.
        const auto accessProof = needsAccess && withinCrop
            ? CheckLocalLandAccess(localBefore,localAfter,edited) : LocalLandAccess::NeedsWholeMap;
        if(repairState.profile)repairState.accessMs+=GetTickCount64()-access;
        if (accessProof == LocalLandAccess::Broken) return rejectLocal();
        const bool needsWholeAccess = needsAccess && accessProof == LocalLandAccess::NeedsWholeMap;
        const bool needWorld = repairState.proof || shoreTopology || needsWholeAccess || strictShore;
        const auto copied=needWorld && repairState.profile ? GetTickCount64() : 0;
        const bool reuseWorld=needWorld && !repairState.proof
            && std::all_of(patch.begin(),patch.end(),[&](const auto& entry) {
                return patchBase.cells.count(entry.first)!=0;
            });
        if (reuseWorld && !reusableWorld) reusableWorld.emplace(patchBase);
        Snapshot coldWorld;
        Snapshot& staged=reuseWorld ? *reusableWorld : coldWorld;
        // These transactions change existing cell values. A rejected
        // candidate restores only those values in the reusable draft.
        struct RevertDraft {
            Snapshot* draft;
            const Snapshot& original;
            const std::map<XY,MapGenConnections::Cell>& patch;
            ~RevertDraft() {
                if (!draft) return;
                for (const auto& entry : patch)
                    draft->cells.at(entry.first)=original.cells.at(entry.first);
            }
        } revert{reuseWorld ? &staged : nullptr,patchBase,patch};
        if(needWorld) {
            if (!reuseWorld) staged=patchBase;
            for(const auto& entry:patch)staged.cells[entry.first]=entry.second;
            if(repairState.profile)repairState.copyMs+=GetTickCount64()-copied;
        }
        std::set<std::tuple<std::string,int,int>> shoreIssues;
        std::optional<ShoreTopologyInventory> revisedShore;
        if(shoreTopology) {
            if (!repairState.shoreTopology) repairState.shoreTopology.emplace(SurveyShoreTopology(patchBase));
            revisedShore.emplace(UpdateShoreTopology(patchBase,staged,*repairState.shoreTopology,patch));
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
            static const bool verifyShoreTopology = GetEnvironmentVariableA("RMG_VERIFY_SHORE_TOPOLOGY",nullptr,0) != 0;
            if (verifyShoreTopology) {
                auto exact = SurveyShoreTopology(staged);
                const bool equal = revisedShore->sand == exact.sand && std::equal(revisedShore->images.begin(),
                    revisedShore->images.end(),exact.images.begin(),exact.images.end(),[](const Placement& a,const Placement& b) {
                        return std::tie(a.x,a.y,a.tile,a.datum) == std::tie(b.x,b.y,b.tile,b.datum);
                    });
                std::printf("SHORE-TOPOLOGY-PROOF match=%d edited=%zu\n",static_cast<int>(equal),patch.size());
                if (!equal) revisedShore = std::move(exact);
            }
#endif
            for (const auto& artifact : MapGenConnections::MisplacedShoreComponents(staged,*revisedShore)) {
                const char* code = artifact.water ? "shore_lake_in_sea" : "shore_inland_back_chain";
                for (const auto& piece : artifact.pieces) {
                    const auto key = std::make_tuple(std::string(code),piece.x,piece.y);
                    if (!repairState.shoreTopologyIssues.count(key)) return false;
                    shoreIssues.insert(key);
                }
            }
        }
        if (needsWholeAccess) {
            const auto start = repairState.profile ? GetTickCount64() : 0;
            const auto access=withinCrop ? LocalLandAccess::NeedsWholeMap
                : CheckLocalLandAccess(patchBase,staged,edited);
            const auto checkWholeAccess=[&] {
                if (repairState.proof) return PreservesLandAccess(patchBase,staged);
                auto& witness=repairState.lostUpperGround;
                // A neighboring candidate can leave the same former crest
                // disconnected. Exhaust its actual component before paying
                // for another complete flood of the trial map.
                if (witness && StillLosesUpperGround(patchBase,staged,*witness)) return false;
                if (!originalUpperAccess) originalUpperAccess=ReachableUpperGround(patchBase);
                return PreservesPreparedLandAccess(patchBase,staged,*originalUpperAccess,&witness);
            };
            const bool reachable=access==LocalLandAccess::Preserved
                || (access==LocalLandAccess::NeedsWholeMap && checkWholeAccess());
            if (repairState.profile) repairState.accessMs += GetTickCount64() - start;
            if (!reachable) return false;
        }
        // A short splice can make the shore itself legal while breaking a
        // saved cliff landing or the wet route beside it. Refuse that splice
        // here so the search can try the next one and keep unrelated edits.
        if (strictShore && !WaterLandformsIntact(staged)) return rejectLocal();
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
            const auto prior=MapGenConnections::Check(actual),after=MapGenConnections::Check(staged);
            const bool exact=MapGenConnections::PreservesHardConstraints(patchBase,staged,prior,after)
                && (!closeCliff || after.Count("cliff_port")<prior.Count("cliff_port"));
            if(repairState.profile)repairState.auditMs+=GetTickCount64()-audited;
            if(!exact) {
                ++RandomMapGenerator::s_connectionCheckFailures;
                std::printf("FAIL: local connection preflight disagrees with full-map audit\n");return false;
            }
        }
        revert.draft=nullptr;
        invalidatePatchProof(false);
        repairState.shoreTopology = std::move(revisedShore);
        if(shoreTopology) {
            repairState.shoreTopologyIssues=std::move(shoreIssues);
            repairState.shoreContoursSettled=false;
        }
        if (needWorld && !reuseWorld) {
            patchBase=std::move(staged);
            reusableWorld.reset();
        } else {
            for (const auto& entry : patch) {
                patchBase.cells[entry.first]=entry.second;
                if (reusableWorld && !reuseWorld) reusableWorld->cells[entry.first]=entry.second;
            }
        }
        input=std::move(patch);
        return true;
    };
    const auto retireCliffCells=[&](const std::set<std::pair<int,int>>& cells,int tile,int level=-1,bool closeCliff=false) {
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
        if(!safeConnectionPatch(patch,false,closeCliff))return false;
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
            struct WallSegment { double x, y, dx, dy, lengthSquared, highSide; int base; };
            std::vector<WallSegment> segments;
            segments.reserve(replacement.size());
            for (const auto& p : replacement) {
                const auto& e = shapes[p.slot].link.ends[0];
                const auto& f = shapes[p.slot].link.ends[1];
                const double ax = p.x+e.x+0.5*dx[e.dir], ay = p.y+e.y+0.5*dy[e.dir];
                const double vx = p.x+f.x+0.5*dx[f.dir]-ax, vy = p.y+f.y+0.5*dy[f.dir]-ay;
                const double length = vx*vx+vy*vy;
                if (!length) continue;
                const int hx = e.dir%2 ? 0 : (e.side==1 ? -1 : 1);
                const int hy = e.dir%2 ? (e.side==1 ? -1 : 1) : 0;
                segments.push_back({ax,ay,vx,vy,length,vx*hy-vy*hx,p.base});
            }
            // The same oriented wall classifies both exposed old cells and
            // the free apron. Ambiguous junctions retain their original plane.
            const auto inferredLevel = [&](XY at, int current) -> std::optional<int> {
                double best = 4.01;
                int expected = current;
                bool ambiguous = false;
                for (const auto& wall : segments) {
                    const double x = at.first-wall.x, y = at.second-wall.y;
                    const double cross = wall.dx*y-wall.dy*x;
                    const double t = (std::max)(0.0,(std::min)(1.0,(x*wall.dx+y*wall.dy)/wall.lengthSquared));
                    const double qx = x-t*wall.dx, qy = y-t*wall.dy;
                    const double distance = qx*qx+qy*qy;
                    if (std::abs(cross)<1e-6 || distance>best+1e-6) continue;
                    const int level = wall.base+(cross*wall.highSide>0 ? 4 : 0);
                    if (distance<best-1e-6) {
                        best = distance;
                        expected = level;
                        ambiguous = false;
                    } else if (level!=expected) ambiguous = true;
                }
                if (best<=4 && !ambiguous) return expected;
                return std::nullopt;
            };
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
                    if (const auto expected = inferredLevel(xy,GetCellAt(xy.first,xy.second)->Level)) ground[xy]=*expected;
                }
            }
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
                if (const auto expected = inferredLevel(xy,c->Level); expected && std::abs(*expected-c->Level)<=4)
                    ground[xy]=*expected;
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
        const auto topology = [&] { return keepsWallTopology(ids,replacement); };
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
    const auto isDecorativeShoreIsland = [&](XY at) {
        const size_t index = at.first+size_.workSide*at.second;
        return index < decorativeTerrain_.size() && (decorativeTerrain_[index] & 3) == 3;
    };
    const auto riverShoreCell = [&](XY at) {
        return riverShoreStyle_.empty() ? RiverShoreCell::Other
            : riverShoreStyle_[at.first + at.second * size_.workSide];
    };
    // A bend may replace a wet source with a wet shore subframe, provided
    // the actual spring cell continues to feed the upstream river.
    std::set<XY> wetSprings;
    if (shore) for (const auto& course : riverCourses_) {
        if (!course.islandSource || course.stations.empty()) continue;
        const XY at=course.stations.front();
        const auto* source=GetCellAt(at.first,at.second);
        if (source && IsRiverFallWater(source)) wetSprings.insert(at);
    }
    const auto fitsShoreContour = [&](XY at, int tile, int sub) {
        if (wetSprings.count(at) && !wetShoreCell(tile,sub)) return false;
        // Even a wet shore frame changes the open channel. Reject it at
        // this cell so the final water proof cannot discard other bends.
        if (!riverOpenWater_.empty() && riverOpenWater_.count(at) && !InRange(tile, waterTileIndex_, 14)) return false;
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
        ensurePatchBase();
        int left=size_.workSide,top=size_.workSide,right=-1,bottom=-1;
        for(const auto& entry:patch){left=(std::min)(left,entry.first.first);right=(std::max)(right,entry.first.first);top=(std::min)(top,entry.first.second);bottom=(std::max)(bottom,entry.first.second);}
        auto local=ConnectionArea(patchBase,left,top,right,bottom);
        for(const auto& entry:patch) {
            const auto original=local.cells.find(entry.first);auto value=entry.second;
            if(original!=local.cells.end()){value.locked=original->second.locked;value.waterfallPlane=original->second.waterfallPlane;}
            local.cells[entry.first]=value;
        }
        const auto shoreAudit=MapGenConnections::Check(local);
        const int filledLand=MapGenConnections::FillShoreLandSides(local,&shoreAudit);
        const int clearedSea=MapGenConnections::ClearShoreWaterSides(local,filledLand ? nullptr : &shoreAudit);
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
        // The fill around multi-cell shore art can reach past the edited
        // pieces. Preserve both the river bounds and proved island outlines.
        if (edit == ShoreEdit::VaryContour && std::any_of(patch.begin(), patch.end(), [&](const auto& entry) {
            const auto at = entry.first;
            return isDecorativeShoreIsland(at) || !fitsShoreContour(at,entry.second.tile,entry.second.sub);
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
        // Both the catalogued pass and a per-body fit stay inside one
        // invocation. Every commit updates the scene read by the next
        // splice. Recompute the grid hash once when the pass finishes.
        if (!examplesOnly && naturalShoreCode <= 0) repairState.sceneHash=expectedStateHash=fingerprint();
        repairState.sceneValid=true;
        return true;
    };
    if (strictShore) {
        // Reuse the ordinary native replacement transaction: ownership, complete
        // water images, water/land connectivity and fixed mouths remain proven.
        // Search only windows which the final-state checker would reject.
        using namespace MapGenConnections;
        const auto fits = [&](XY at,const std::set<XY>& old) {
            const auto* cell=GetCellAt(at.first,at.second);
            if (!cell || isDecorativeShoreIsland(at) || cell->SlopeIndex || cell->OverlayTypeIndex>=0
                || (cell->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(at)) return false;
            const auto found=patchBase.cells.find(at);
            if (found==patchBase.cells.end() || found->second.locked) return false;
            return old.count(at) || IsWaterTile(cell) || plain(cell);
        };
        std::map<std::tuple<int,int,int,int>,int> byOrigin;
        const auto indexFrom = [&](int from) {
            for(int i=from;i<static_cast<int>(pieces.size());++i) {
                const auto& p=pieces[i];
                byOrigin[{p.x,p.y,shapes[p.slot].tile,p.base}]=i;
            }
        };
        indexFrom(0);
        // A local bend can simply move a seven-cell violation beyond its
        // search window, including across a bridge or a wet cliff. Reuse the
        // final audit's native port walker on the proposed piece inventory.
        // It needs no copies of the map grid or full connection re-audits.
        Audit coast;
        for(const auto& p:originalAudit.pieces) {
            const auto kind=patchBase.shapes.at(p.tile).kind;
            if(kind==Kind::Shore || kind==Kind::WaterCliff || kind==Kind::WaterBridge)
                coast.pieces.push_back(p);
        }
        const auto debt=[](const auto& runs) {
            int64_t total=0;
            for(const auto& run:runs) {
                if(run.kind==NativeDirectionKind::ExposedEdge) continue;
                const int64_t dx=run.end.first-run.start.first,dy=run.end.second-run.start.second;
                total+=dx*dx+dy*dy-4*WaterShoreDirectionLimit*WaterShoreDirectionLimit;
            }
            return total;
        };
        auto remaining=debt(straightShores);
        std::vector<NativeDirectionRun> nextRuns;
        const auto commit = [&](const std::vector<int>& removed,const std::vector<Piece>& path) {
            std::set<std::tuple<int,int,int,int>> old;
            for(const int id:removed) {
                const auto& p=pieces[id];
                old.emplace(p.x,p.y,shapes[p.slot].tile,p.base);
            }
            Audit draft;
            draft.pieces.reserve(coast.pieces.size()+path.size());
            for(const auto& p:coast.pieces)
                if(!old.count({p.x,p.y,p.tile,p.datum})) draft.pieces.push_back(p);
            for(const auto& p:path) draft.pieces.push_back({p.x,p.y,shapes[p.slot].tile,p.base});
            auto after=WaterShoreDirectionRuns(patchBase,draft,false);
            const auto revised=debt(after);
            if(revised>=remaining) return false;
            if (!replaceShore(removed,path,{},ShoreEdit::VaryContour)) return false;
            coast=std::move(draft);
            nextRuns=std::move(after);
            remaining=revised;
            const int firstNew=static_cast<int>(pieces.size());
            MapGenShorePath::PublishSplice(pieces,shapes,ports,removed,path);
            indexFrom(firstNew);
            return true;
        };
        while(!straightShores.empty()) {
            bool changed=false;
            for(const auto& run:straightShores) {
                if (run.kind!=NativeDirectionKind::NativeShore) continue;
                // Audit sees clipped tiles at the map border and can measure
                // their visible ports. The live inventory only contains full
                // footprints. Use each partial tile as a fixed shoulder and
                // fit the complete art beside it.
                const auto editable = [&](const NativeDirectionStep& step) -> std::optional<std::pair<int,int>> {
                    if (!step.replaceable || step.enterPort<0 || step.enterPort>1) return {};
                    const auto& p=step.piece;
                    const auto it=byOrigin.find({p.x,p.y,p.tile,p.datum});
                    if(it==byOrigin.end() || !holds(pieces[it->second])) return {};
                    return std::pair<int,int>{it->second,step.enterPort};
                };
                // Include the two adjoining bends; a diagonal staircase may
                // have no compatible replacement confined to its middle.
                const auto fitShorePart = [&](size_t first,size_t last,std::vector<std::pair<int,int>> chain) {
                    const int body=static_cast<int>(chain.size());
                    int leading=0;
                    for(int i=0;i<3;++i) {
                        auto peer=next(chain.front().first,chain.front().second);
                        if(peer.first<0 || std::any_of(chain.begin(),chain.end(),[&](auto entry){return entry.first==peer.first;})) break;
                        peer.second^=1; chain.insert(chain.begin(),peer); ++leading;
                    }
                    for(int i=0;i<3;++i) {
                        auto peer=next(chain.back().first,chain.back().second^1);
                        if(peer.first<0 || std::any_of(chain.begin(),chain.end(),[&](auto entry){return entry.first==peer.first;})) break;
                        chain.push_back(peer);
                    }
                    // The uneditable portion can be a bridge bank or a transition
                    // into a wet cliff. Its length still counts at the fixed port.
                    const auto straightShoulder=[&](std::pair<int,int> end)->std::optional<XY> {
                        const auto midpoint=[&](std::pair<int,int> at) {
                            const auto& p=pieces[at.first];
                            const auto& e=shapes[p.slot].link.ends[at.second];
                            return XY{2*(p.x+e.x)+dx[e.dir],2*(p.y+e.y)+dy[e.dir]};
                        };
                        // Supply the complete fixed ray to the cheap path
                        // search. Three neighbouring images can still end in
                        // the middle of a straight beyond the editable part.
                        const XY start=midpoint(end);
                        std::optional<XY> farthestPort;
                        for(auto peer=next(end.first,end.second);peer.first>=0;) {
                            if(peer.first==end.first) break;
                            peer.second^=1;
                            const XY p=midpoint(peer);
                            if(p==start || (farthestPort && *farthestPort==p)) break;
                            if(farthestPort) {
                                const int ax=farthestPort->first-start.first,ay=farthestPort->second-start.second;
                                const int bx=p.first-farthestPort->first,by=p.second-farthestPort->second;
                                if(ax*by!=ay*bx || ax*bx+ay*by<=0) break;
                            }
                            farthestPort=p;
                            peer=next(peer.first,peer.second);
                        }
                        return farthestPort;
                    };
                    const auto previous=first && !leading ? std::optional<XY>{run.start} : straightShoulder(chain.front());
                    const auto lastPiece=chain.back();
                    const auto following=last<run.steps.size() && static_cast<int>(chain.size())==leading+body
                        ? std::optional<XY>{run.end} : straightShoulder({lastPiece.first,lastPiece.second^1});
                    bool fitted=false;
                    for(int width=1;width<=7 && width<=static_cast<int>(chain.size()) && !fitted;++width) {
                        std::vector<int> starts;
                        for(int start=0;start+width<=static_cast<int>(chain.size());++start)
                            if(start<leading+body && start+width>leading) starts.push_back(start);
                        std::stable_sort(starts.begin(),starts.end(),[&](int a,int b) {
                            return std::abs(2*a+width-2*leading-body)<std::abs(2*b+width-2*leading-body);
                        });
                        for(int start:starts) {
                            const auto seed=CoordHash(run.at.first,run.at.second,config_.mapRngSeed);
                            if (!MapGenShorePath::BendStraightShore(pieces,shapes,chain,start,width,
                                WaterShoreDirectionLimit,seed,previous,following,fits,commit)) continue;
                            fitted=true; break;
                        }
                    }
                    return fitted;
                };
                bool fitted=false;
                for(size_t first=0;first<run.steps.size() && !fitted;) {
                    const auto head=editable(run.steps[first]);
                    if(!head) { ++first; continue; }
                    std::vector<std::pair<int,int>> chain{*head};
                    size_t last=first+1;
                    for(;last<run.steps.size();++last) {
                        const auto step=editable(run.steps[last]);
                        if(!step) break;
                        chain.push_back(*step);
                    }
                    fitted=fitShorePart(first,last,std::move(chain));
                    first=last;
                }
                changed|=fitted;
                DiagLog("SHORE-LIMIT reach=%d,%d length=%.3f fit=%d",run.at.first,run.at.second,run.length,fitted);
            }
            if (!changed) break;
            straightShores=std::move(nextRuns);
        }
        return;
    }
    const bool severalTeamCoasts = shore && naturalShoreCode == 0 && config_.landType == RmLandType::TeamContinent
        && primaryIslandIds_.size() > 2;
    const bool freeIslandCoast = severalTeamCoasts && startingAreas_.empty();
    const bool separateShoreStrips = !UsesIslandWaterLayout(config_.landType)
        || config_.landType == RmLandType::Archipelago;
    bool reframedShore = false;
    const auto styleShore=[&]() {
        ensurePatchBase();
        const int side = size_.workSide;
        // A large body with many visible defects can go straight to the
        // measured windows. This avoids an unscored variation pass and a
        // second full snapshot of the same shoreline.
        const bool repairBodyRepeats = naturalShoreCode > 0 && (varyShoreline || reviewAtFirstFit);
        auto audit = naturalShoreCode ? (repairBodyRepeats ? originalAudit : MapGenConnections::Audit{})
                                      : MapGenConnections::Check(patchBase);
        const auto clearance = ShoreContourClearance(patchBase, audit, side);
        unsigned blockedPlacements = 0;
        MapGenShorePath::Controls controls;
        controls.terrainWave = config_.WaterWaveProfile();
        controls.offerLegacyWave = !naturalShoreCode && shoreSearch==ShoreStyleSearch::NativeExamples
            && controls.terrainWave.detail>0.;
        if (!naturalShoreCode && shoreSearch==ShoreStyleSearch::NativeExamples)
            controls.macroSites=MacroContourSites(patchBase,audit,Domain::Shore,controls.terrainWave.detail);
        // Leave the per-body outlines available to the region and relief
        // planners. The whole-map pass fits bends around their reservations.
        controls.examplesOnly = examplesOnly;
        controls.smoothShoreBends = (naturalShoreCode == 0 || repairBodyRepeats) && (!examplesOnly || crowdedCoastOnly);
        // This pass defines the bank used by the cliff and road planners.
        // Keep broad bays from the original course, and avoid adding a
        // narrow return that the locked coastline would have to fix later.
        controls.preserveBendWidth = true;
        if (naturalShoreCode > 0) controls.returnChance = 0;
        if (!naturalShoreCode) {
            const bool islandCoast = UsesIslandWaterLayout(config_.landType);
            // Island silhouettes already have broad bays. Keep the free
            // pass close to the planned coastline.
            if (islandCoast) {
                controls.maxChanges = 7;
                controls.maxDeviation = 3.0;
            }
            // The early design pass already varies unobstructed shorelines.
            // Revisit measured repeats even where that pass placed artwork.
            // These edits still have to preserve roads, cliffs and water.
            // The regional finish can reframe reserved strips once all
            // directions and joins are fixed. Keep this pass's locks intact.
            if (!examplesOnly && (!separateShoreStrips || !repairState.shoreStripsSettled)) {
                repairState.shoreStripsSettled = true;
                if (CompactNativeStrips(patchBase,audit,config_.mapRngSeed,true) && ApplyTerrainConnectionChanges(patchBase)) {
                    repairState.sceneHash=expectedStateHash=fingerprint();
                    repairState.shoreTopology.reset();
                    invalidatePatchProof();
                    reframedShore = true;
                    return 1;
                }
            }
        }
        bool denseIslandReview = false;
        if (!naturalShoreCode || repairBodyRepeats) {
            const auto runs = crowdedCoastOnly ? std::move(earlyCoastReview)
                : reviewAtFirstFit ? std::move(firstBodyReview)
                : MapGenConnections::ShoreStyleRuns(patchBase, audit, !repairBodyRepeats || reviewInlandBody);
            denseIslandReview = UsesIslandWaterLayout(config_.landType) && size_.VisibleCellCount() >= 40000
                && runs.size() >= 12;
            if (repairState.shoreStylePasses && runs.empty() && controls.macroSites.empty()) return 0;
            const bool regionalInlandExamples = shoreSearch == ShoreStyleSearch::NativeExamples
                && !UsesIslandWaterLayout(config_.landType) && size_.VisibleCellCount() >= 40000;
            for (const auto& run : runs) {
                if (repairBodyRepeats && !bodyStyleIssue(run)) continue;
                // Offer local routes at the measured inland repeats while
                // remaining clearance beside the native ends can still be used.
                if (regionalInlandExamples && (run.repeatedGeometry || run.directionPenalty > 0))
                    controls.pathSearchAnchors.push_back(run.at);
                if (run.narrowReturn) {
                    controls.narrowReturnAnchors.push_back(run.at);
                    continue;
                }
                controls.styleAnchors.push_back(run.at);
                if (repairBodyRepeats)
                    DiagLog("SHORE-REPEAT body=%d at=(%d,%d) pieces=%.0f", naturalShoreCode,
                        run.at.first, run.at.second, run.length);
            }
        }
        if (controls.examplesOnly && controls.styleAnchors.empty() && controls.narrowReturnAnchors.empty()
            && controls.macroSites.empty() && !controls.offerLegacyWave) return 0;
        if (repairBodyRepeats && controls.styleAnchors.empty() && controls.narrowReturnAnchors.empty()) return 0;
        if (!controls.styleAnchors.empty() || !controls.narrowReturnAnchors.empty() || !controls.macroSites.empty()
            || controls.offerLegacyWave) {
            controls.repairStyleRuns = true;
            controls.prioritizeRepeatedGeometry = repairBodyRepeats
                || (!riverCourses_.empty() && startingAreas_.empty());
            controls.maxDeviation = 4.5;
            controls.maxChanges = 10;
            if (reviewAtFirstFit) {
                // Fit more of a crowded trunk in this same pass. Remaining
                // reaches will be harder to move once its cliff toes are set.
                const int sites = static_cast<int>(controls.styleAnchors.size());
                controls.maxChanges = std::clamp(sites,18,30);
            }
            if ((reviewInlandBody || denseIslandReview) && !reviewAtFirstFit && GetWaterAmount() < 70) {
                // A long water body can have more real defects than the
                // small-lake commit limit. Spend the same search allowance
                // across more of its measured sites while the bank is free.
                const auto sites = controls.styleAnchors.size()+controls.narrowReturnAnchors.size();
                controls.maxChanges += static_cast<int>((std::min)(size_t{10},sites/3));
            }
            if (freeIslandCoast) {
                // Fit the long coasts while their beach collars still have
                // room. The fixed per-body budget fits small lakes but can
                // stop after touching only one of several primary islands.
                const int islands = static_cast<int>(primaryIslandIds_.size());
                controls.maxChanges += 4 * islands;
                controls.totalBudget += 2400 * islands;
            }
            controls.maxGeometryRun = MapGenPathStyle::NativeShoreGeometryLimit;
            // Before starts occupy the outer banks, use the same visible
            // direction score that will be reported on the finished map.
            controls.reviewDirection = reviewInlandBody || denseIslandReview
                || (naturalShoreCode == 0 && (!UsesIslandWaterLayout(config_.landType)
                    || (config_.landType == RmLandType::Continent
                        && startingAreas_.empty() && size_.VisibleCellCount() >= 40000
                        && riverCourses_.size() == 1 && GetWaterAmount() >= 51 && GetWaterAmount() < 65)));
            controls.includeRiverBankExamples = denseIslandReview || (!UsesIslandWaterLayout(config_.landType)
                && size_.VisibleCellCount() >= 40000);
            controls.includeAlternateShoulders = controls.includeRiverBankExamples && GetWaterAmount() < 70;
            controls.maxDirectionRun = controls.reviewDirection ? MapGenPathStyle::ShoreReview.straightLength
                : MapGenPathStyle::NativeShoreDirectionLimit;
            controls.maxPatternRun = MapGenPathStyle::NativeShorePatternLimit;
            controls.contextPiece = [&](int id) { return holds(pieces[id]); };
            if (controls.examplesOnly) {
                const int sites = static_cast<int>(controls.styleAnchors.size() + controls.narrowReturnAnchors.size()
                    + controls.macroSites.size());
                controls.maxChanges = crowdedCoastOnly && GetWaterAmount() >= 70 ? (std::min)(10,sites) : sites;
                if (controls.offerLegacyWave) controls.maxChanges=(std::max)(4,controls.maxChanges);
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
                    || isDecorativeShoreIsland({x,y})
                    || (naturalShoreCode > 0 && WorkAt(x,y).data[14] != naturalShoreCode)
                    || alreadyStyled(x,y)) return false;
            }
            return true;
        };
        const auto eligible=[&](const std::pair<int,int>&at,const std::set<std::pair<int,int>>&old) {
            const auto*c=GetCellAt(at.first,at.second);if(!c)return false;
            const auto surface = patchBase.cells.find(at);
            if (surface == patchBase.cells.end() || surface->second.locked || isDecorativeShoreIsland(at)) return false;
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
        const auto commit=[&](const std::vector<int>&ids,const std::vector<Piece>&path,const std::set<std::pair<int,int>>&swept,bool,bool legacyWave) {
            std::set<std::pair<int,int>> old;
            for(int id:ids)for(const auto&f:shapes[pieces[id].slot].frames)old.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
            for(const auto&at:swept)if(!eligible(at,old))return false;
            if (!replaceShore(ids, path, swept, ShoreEdit::VaryContour)) return false;
            if(shoreStyleCells_.empty())shoreStyleCells_.resize(static_cast<size_t>(size_.workSide)*size_.workSide,0);
            for(const auto& at:old)shoreStyleCells_[at.first+size_.workSide*at.second]=1;
            for(const auto& p:path)for(const auto& f:shapes[p.slot].frames)shoreStyleCells_[p.x+f.x+size_.workSide*(p.y+f.y)]=1;
            if (legacyWave) DiagLog("CONTOUR-LEGACY-SITE shore at=%d,%d",path[path.size()/2].x,path[path.size()/2].y);
            if(!controls.macroSites.empty() || controls.offerLegacyWave) MapGenShorePath::PublishSplice(pieces,shapes,ports,ids,path);
            return true;
        };
        const auto styleStarted=GetTickCount64();MapGenShorePath::Stats stats;
        const int changed=MapGenShorePath::Refine(pieces,shapes,next,owned,eligible,commit,
            CoordHash(naturalShoreCode,config_.mapRngSeed,0x5A0AEu),&stats,controls);
        if(stats.surveyedSites) DiagLog("CONTOUR-CATALOGUE shore windows=%d improving=%d accepted=%d sites=%d editable=%d clipped=%d",
            stats.catalogueWindows,stats.catalogueChoices,stats.catalogueAccepted,stats.surveyedSites,stats.editableWindows,stats.clippedWindows);
        if(stats.legacyOffered)DiagLog("CONTOUR-LEGACY shore offered=%d accepted=%d",stats.legacyOffered,stats.legacyAccepted);
#if RMG_DEV
        char debug[4]={};if(GetEnvironmentVariableA("RMG_DEBUG_SHORE",debug,sizeof(debug)))
            std::printf("SHORE-STYLE g=%d arcs=%d goals=%d offsets=%d corners=%d runs=%d commits=%d "
                        "accepted=%d lateral=%d reverse=%d shortened=%d ms=%llu clearance=%u\n",
                naturalShoreCode, stats.arcs, stats.goals, stats.offsets, stats.corners, stats.runs, stats.commits,
                stats.accepted, stats.lateral, stats.returns, stats.shortened, GetTickCount64()-styleStarted, blockedPlacements);
#endif
        DiagLog("LAKE-CONNECTED code=%d changes=%d delta=%d",naturalShoreCode,changed,naturalWaterDelta);
        return changed;
    };
    if(shore && (naturalShoreCode>0 || examplesOnly)) {styleShore();return;}
    // Run texture and contour variety after structural joins have settled.
    const auto refineArt=[&]() {
    const auto varyArt=[&]() {
        ensurePatchBase();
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
    if (!shore) {
        // Windowed region repair closes native joints before late relief.
        // Finish chooses the wall textures on the settled contours.
        if (!deferDryArt) varyArt();
        return;
    }
    if (repairState.styleShoreline && !repairState.shoreContoursSettled) {
        // Rebuild the native shape graph from the new coast before choosing
        // texture variants. A palette-only restart cannot open new room.
        if (styleShore()) {
            // Exact strip edits only refresh the graph. The geometry budget
            // is for actual bends, and the last strip check runs at finish.
            if (!reframedShore || !separateShoreStrips) ++repairState.shoreStylePasses;
            if (repairState.shoreStylePasses < (freeIslandCoast ? 5 : 3)) RefineConnectedTiles(shore,placeLandmarks);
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
    std::vector<int> dryCliffSlots;
    if (!shore) {
        std::set<std::vector<int>> geometries;
        for (int slot = 1; slot <= 40; ++slot) {
            const auto& shape = shapes[slot];
            if (!shape.frames.empty()
                && geometries.insert(MapGenPathStyle::NativeGeometry(shape.link.ends, shape.frames)).second)
                dryCliffSlots.push_back(slot);
        }
    }
    const MapGenConnections::DryCliffPalette dryCliffPalette(dryCliffSlots, [&](int slot) { return shapes[slot].link; });
    const auto joinCliffPath=[&](MicroCliffEnd start,MicroCliffEnd goal,int base,
                                const std::vector<int>& ids,int depthLimit,int& totalBudget,const std::set<std::pair<int,int>>* vacate=nullptr) {
        if(totalBudget<=0)return false;
        std::set<std::pair<int,int>> allowed;
        for(int id:ids)for(const auto& f:shapes[pieces[id].slot].frames)allowed.emplace(pieces[id].x+f.x,pieces[id].y+f.y);
        int left=(std::min)(start.x,goal.x)-2,right=(std::max)(start.x,goal.x)+2;
        int top=(std::min)(start.y,goal.y)-2,bottom=(std::max)(start.y,goal.y)+2;
        for(const auto& xy:allowed){left=(std::min)(left,xy.first-1);right=(std::max)(right,xy.first+1);top=(std::min)(top,xy.second-1);bottom=(std::max)(bottom,xy.second+1);}
        // The forward and reverse searches evaluate many cliff images
        // against the same window. Read its original land and reservations
        // once. A rejected trial restores the window before the next query.
        constexpr int blocked=-128;
        const int width=right-left+1,height=bottom-top+1;
        std::vector<int16_t> surface(static_cast<size_t>(width)*height,blocked);
        for (int y=top;y<=bottom;++y) for (int x=left;x<=right;++x) {
            const XY at{x,y};
            const auto* cell=GetCellAt(x,y);
            if(!cell || (vacate && vacate->count(at)) || cell->SlopeIndex || cell->OverlayTypeIndex>=0
                || (cell->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(at)
                || (!allowed.count(at) && !plain(cell))) continue;
            surface[static_cast<size_t>(x-left)+static_cast<size_t>(y-top)*width]=cell->Level;
        }
        const int allowance=(std::min)(totalBudget,vacate?256:192);
        const auto readsFootprint = [&](int slot,int ax,int ay) {
            for(const auto& f:shapes[slot].frames) {
                const unsigned x=ax+f.x-left,y=ay+f.y-top;
                if(x>=static_cast<unsigned>(width) || y>=static_cast<unsigned>(height)) return false;
                const int level=surface[x+static_cast<size_t>(y)*width];
                if(level==blocked || std::abs(base+f.z-level)>4) return false;
            }
            return true;
        };
        // Native images can be offered in either direction and may be
        // reached through several earlier joins. Their static footprint
        // sees the same surface until this search commits a repair.
        std::vector<int8_t> footprintFits(shapes.size()*surface.size(),-1);
        const auto fits = [&](int slot,int ax,int ay) {
            const unsigned x = ax-left, y = ay-top;
            if (x >= static_cast<unsigned>(width) || y >= static_cast<unsigned>(height))
                return readsFootprint(slot,ax,ay);
            auto& result = footprintFits[slot*surface.size()+x+static_cast<size_t>(y)*width];
            if (result < 0) result = readsFootprint(slot,ax,ay) ? 1 : 0;
            return result != 0;
        };
        int budget=allowance;
        const bool joined=MapGenConnections::FindDryCliffPath(start,goal,dryCliffPalette,depthLimit,budget,
            [&](int slot)->const std::vector<Frame>&{return shapes[slot].frames;}, fits,
            [&](const std::vector<MapGenConnections::DryCliffStep>& steps) {
                std::vector<Piece> path;
                for(const auto& step:steps)path.push_back({step.x,step.y,step.slot,base});
                return replaceCliff(ids,path,true);
            },nullptr,{},0,true);
        totalBudget-=allowance-budget;
        return joined;
    };
    std::vector<int> cliffFrameOwners;
    const auto clearApron=[&](MicroCliffEnd start,int base,int excluded,int& budget) {
        if (budget<=0) return false;
        if (cliffFrameOwners.empty()) {
            // Every complete piece owns cells with its own tile and subframe
            // numbers. These uniquely identify its origin. Build the lookup
            // on demand so unaffected banks pay no indexing cost.
            cliffFrameOwners.assign(cellCount_,-1);
            for (size_t id=0;id<pieces.size();++id) {
                const auto& piece=pieces[id];
                for (const auto& frame : shapes[piece.slot].frames) {
                    const auto* cell=GetCellAt(piece.x+frame.x,piece.y+frame.y);
                    if (cell) cliffFrameOwners[cell-cellPool_]=static_cast<int>(id);
                }
            }
        }
        for(int margin:{1,2}) {
        std::set<std::pair<int,int>> apron;
        for(int yy=-margin;yy<=margin;++yy)for(int xx=-margin;xx<=margin;++xx)apron.emplace(start.x+xx,start.y+yy);
        std::vector<int> blockers;
        for (const auto& at : apron) {
            const auto* cell=GetCellAt(at.first,at.second);
            if (!cell) continue;
            const int id=cliffFrameOwners[cell-cellPool_];
            if (id>=0 && id!=excluded && pieces[id].base==base) blockers.push_back(id);
        }
        // Preserve the old piece order and apply the same native port filters.
        std::sort(blockers.begin(),blockers.end());
        blockers.erase(std::unique(blockers.begin(),blockers.end()),blockers.end());
        blockers.erase(std::remove_if(blockers.begin(),blockers.end(),[&](int id) {
            return capConnection(pieces[id],0) || capConnection(pieces[id],1)
                || next(id,0).first<0 || next(id,1).first<0;
        }),blockers.end());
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
        const bool useCache = repairState.sceneValid && repairState.sceneHash == expectedStateHash;
        const auto fresh = useCache ? Snapshot{} : CaptureTerrainConnections();
        const auto& scene = useCache ? patchBase : fresh;
        brokenCliffPorts = UnmatchedCliffPorts(scene);
#if RMG_DEV
        if (repairState.proof) {
            std::set<std::tuple<int,int,int>> expected;
            for (const auto& issue : Check(scene).issues)
                if (issue.hard && issue.code == "cliff_port") expected.emplace(issue.x,issue.y,issue.expected);
            if (expected != brokenCliffPorts) {
                ++s_connectionCheckFailures;
                std::printf("FAIL: scoped cliff-port search disagrees with complete-map audit\n");
            }
        }
#endif
    }
    const auto brokenEnd = [&](const Piece& piece, int end) {
        const auto& port = shapes[piece.slot].link.ends[end];
        return brokenCliffPorts.count({piece.x + port.x, piece.y + port.y, piece.base}) != 0;
    };
    // Membership depends on this exact native wall graph. Each successful
    // repair starts a new invocation and rebuilds it. Reuse the open ends for
    // cap, ordinary joint and clearance searches without scanning every
    // intact wall for each terminal.
    std::vector<std::pair<int,int>> openDryEnds;
    if (!shore && !repairState.artPhase) for (int id=0; id<static_cast<int>(pieces.size()); ++id) {
        const auto& piece=pieces[id];
        for (int end=0; end<2; ++end) {
            if (brokenEnd(piece,end) && next(id,end).first<0 && !capConnection(piece,end))
                openDryEnds.emplace_back(id,end);
        }
    }
    // Structural joins and cosmetic variation have separate bounded passes.
    // A map with many repairs must still receive its appearance pass.
    if(!repairState.artPhase) {
    // A complete cliff image may still expose the wrong port beside a fall.
    // Close those joins by the same front/back graph as the connected drawer.
    if(!shore) {
        // A front corner and its filler can make a one-cell step even
        // though the retained neighbors require a straight front.
        for (const auto& [id,end] : openDryEnds) {
            const auto& corner = pieces[id];
            if (corner.slot < 12 || corner.slot > 14 || end != 1) continue;
            const auto [fillerId,fillerPort] = next(id,0);
            if (fillerId < 0 || fillerPort != 1) continue;
            const auto& filler = pieces[fillerId];
            if (filler.slot != 34 || next(fillerId,0).first < 0) continue;
            const auto west = ports.find({filler.x-1,filler.y,1,1,filler.base});
            if (west == ports.end()) continue;
            if (replaceCliff({id,fillerId},{{filler.x,filler.y,8,filler.base}},true)) {
                if (MapGenTiming::DetailEnabled())
                    std::printf("CLIFF-STRAIGHT-PORT-REPAIR at=%d,%d old=C34+C%d new=C8\n",
                        filler.x,filler.y,corner.slot);
                RefineConnectedTiles(false,placeLandmarks);
                return;
            }
        }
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
            for (const auto& [id,end] : openDryEnds) {
                if (pieces[id].base!=cap.base) continue;
                const auto&t=shapes[pieces[id].slot].link.ends[end];
                if(std::abs(pieces[id].x+t.x-start.x)+std::abs(pieces[id].y+t.y-start.y)<=12)targets.emplace_back(id,end);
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
        for (const auto& [id,e] : openDryEnds) {
            const auto&p=pieces[id];const auto&port=shapes[p.slot].link.ends[e];
            const int px=p.x+port.x,py=p.y+port.y;
            const auto* terminal=GetCellAt(px+dx[port.dir],py+dy[port.dir]);
            if(!terminal)continue;
            if(IsRampArtCell(terminal) && !IsBigRampPiece(terminal)
                && HasRampTopSeam(px,py,p.base+4,dx[port.dir],dy[port.dir]))continue;
            open.emplace_back(id,e);
        }
        // A remote unrepairable ramp end must not starve nearby waterfall
        // joins. Terminal and ordinary searches have separate finite budgets.
        const auto fallDistance=[&](const std::pair<int,int>& at) {
            const auto&p=pieces[at.first];const auto&e=shapes[p.slot].link.ends[at.second];int distance=1000000;
            for(const auto&cap:terminalCaps)distance=(std::min)(distance,std::abs(p.x+e.x-cap.end.x)+std::abs(p.y+e.y-cap.end.y));
            return distance;
        };
        std::stable_sort(open.begin(),open.end(),[&](const auto&a,const auto&b){return fallDistance(a)<fallDistance(b);});
        // A short, completely detached wall can duplicate a nearby connected
        // contour. Retire whole images together with only a bounded high
        // ground pocket; the shared patch audit must prove the resulting
        // ports, height edges, fixed terrain and access before committing.
        for (const auto& root : open) {
            std::vector<int> ids;
            auto at = root;
            bool detached = false;
            while (at.first >= 0 && ids.size() < 8) {
                if (std::find(ids.begin(),ids.end(),at.first) != ids.end()) break;
                const auto& p = pieces[at.first];
                if (!holds(p) || capConnection(p,at.second) || capConnection(p,at.second^1)) break;
                ids.push_back(at.first);
                const auto n = next(at.first,at.second^1);
                if (n.first < 0) { detached = true; break; }
                at = n;
            }
            if (!detached || ids.size() < 2) continue;
            const int low = pieces[ids.front()].base;
            std::set<XY> owned;
            bool clear = true, nearbyWall = false;
            for (int id : ids) {
                const auto& p = pieces[id];
                if (p.base != low) { clear = false; break; }
                for (const auto& f : shapes[p.slot].frames) owned.emplace(p.x+f.x,p.y+f.y);
            }
            std::map<XY,MapGenConnections::Cell> patch;
            for (const auto xy : owned) {
                const auto* c = GetCellAt(xy.first,xy.second);
                if (!c || c->OverlayTypeIndex >= 0 || (c->AltFlags & AltCellFlags_ContainsBuilding)
                    || cliffObjects.count(xy)) { clear = false; break; }
                patch[xy] = {0,0,low,0,false,false};
                for (int yy=-2; yy<=2; ++yy) for (int xx=-2; xx<=2; ++xx) {
                    const XY neighbour{xy.first+xx,xy.second+yy};
                    if (!owned.count(neighbour) && IsCliffFamilyTile(GetCellAt(neighbour.first,neighbour.second))) nearbyWall = true;
                }
            }
            if (!clear || !nearbyWall) continue;
            std::vector<XY> pocket;
            std::set<XY> seen;
            const auto addHigh = [&](XY xy) {
                if (owned.count(xy) || seen.count(xy)) return;
                const auto* c = GetCellAt(xy.first,xy.second);
                if (plain(c) && c->Level == low+4) { seen.insert(xy); pocket.push_back(xy); }
            };
            for (const auto xy : owned) for (int d=0; d<4; ++d) addHigh({xy.first+dx[d],xy.second+dy[d]});
            for (size_t i=0; i<pocket.size() && pocket.size()<=8; ++i)
                for (int d=0; d<4; ++d) addHigh({pocket[i].first+dx[d],pocket[i].second+dy[d]});
            if (pocket.size()>8) continue;
            for (const auto xy : pocket) {
                const auto* c = GetCellAt(xy.first,xy.second);
                if (c->OverlayTypeIndex >= 0 || (c->AltFlags & AltCellFlags_ContainsBuilding) || cliffObjects.count(xy)) {
                    clear = false; break;
                }
                patch[xy] = {c->IsoTileTypeIndex,c->Height,low,0,false,IsGreenGroundTile(c)};
            }
            const auto topology = [&] { return keepsWallTopology(ids,{}); };
            if (!clear || !safeConnectionPatch(patch,false,true,topology)) continue;
            for (const auto& [xy,value] : patch) {
                auto* c = GetCellAt(xy.first,xy.second);
                c->IsoTileTypeIndex=value.tile; c->Height=static_cast<uint8_t>(value.sub);
                c->Level=static_cast<uint8_t>(value.level); c->SlopeIndex=static_cast<uint8_t>(value.ramp);
            }
            repairState.sceneHash=expectedStateHash=fingerprint(); repairState.sceneValid=true;
            RefineConnectedTiles(false,placeLandmarks);
            return;
        }
        std::vector<uint8_t> openEnds(pieces.size(),0);
        for (const auto& [id,end] : open) openEnds[id] |= static_cast<uint8_t>(1u<<end);
        for (const auto& [id,end] : open) {
            if (std::exchange(openEnds[id],0) != 3) continue;
            const auto&p=pieces[id];bool uniform=true;int level=-1;
            std::set<std::pair<int,int>> owned;for(const auto&f:shapes[p.slot].frames)owned.emplace(p.x+f.x,p.y+f.y);
            std::set<int> planes;bool clear=true;
            // Restore the plane at the exposed edges of the whole image.
            // A diagonally adjacent crest can belong to the retained wall.
            for(const auto&xy:owned)for(int direction=0;direction<4;++direction) {
                const std::pair<int,int> at{xy.first+dx[direction],xy.second+dy[direction]};if(owned.count(at))continue;
                const auto*c=GetCellAt(at.first,at.second);
                if(!c || c->SlopeIndex || IsWaterTile(c) || IsShoreTile(c) || c->OverlayTypeIndex>=0
                    || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(at)){clear=false;continue;}
                planes.insert(c->Level);
            }
            bool locked=false;
            for(const auto&xy:owned){const auto*c=GetCellAt(xy.first,xy.second);if(c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding) || cliffObjects.count(xy))locked=true;}
            if(locked)continue;
            if(clear && planes.size()==1) {
                if(retireCliffCells(owned,0,*planes.begin(),true)) {
                    if (MapGenTiming::DetailEnabled())
                        std::printf("CLIFF-DETACHED-REMOVED at=%d,%d slot=%d level=%d\n",p.x,p.y,p.slot,*planes.begin());
                    RefineConnectedTiles(false,placeLandmarks);
                    return;
                }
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
        for (size_t a=0; a<open.size(); ++a) {
            const auto& p=pieces[open[a].first];
            const auto& e=shapes[p.slot].link.ends[open[a].second];
            const bool nearFall=std::any_of(waterfallCaps.begin(),waterfallCaps.end(),[&](const auto& cap) {
                return std::abs(cap.end.x-p.x)+std::abs(cap.end.y-p.y)<=8;
            });
            const int reach=nearFall ? 14 : 6;
            for (size_t b=a+1; b<open.size(); ++b) {
                const auto& q=pieces[open[b].first];
                if (p.base!=q.base) continue;
                const auto& f=shapes[q.slot].link.ends[open[b].second];
                const int gap=std::abs(p.x+e.x-q.x-f.x)+std::abs(p.y+e.y-q.y-f.y);
                if (gap<=reach) pairs.emplace_back(gap,a,b);
            }
        }
        std::stable_sort(pairs.begin(),pairs.end());
        for(const auto& pair:pairs) {
            const auto one=open[std::get<1>(pair)],two=open[std::get<2>(pair)];
            const auto&p=pieces[one.first];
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
        for (const auto& [id,end] : openDryEnds) {
            const auto& p=pieces[id];auto start=shapes[p.slot].link.ends[end];start.x+=p.x+dx[start.dir];start.y+=p.y+dy[start.dir];start.dir^=2;
            if(!GetCellAt(start.x,start.y))continue;
            const bool nearby=std::any_of(openDryEnds.begin(),openDryEnds.end(),[&](const auto& entry) {
                const auto [other,e]=entry;
                const auto& peer=pieces[other];
                if (other==id || peer.base!=p.base) return false;
                const auto& port=shapes[peer.slot].link.ends[e];
                return std::abs(peer.x+port.x-start.x)+std::abs(peer.y+port.y-start.y)<=10;
            });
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
                struct Choice {int score,slot,in,x,y;};
                std::map<std::tuple<int,int,int,int>,std::vector<Choice>> choicesByPort;
                const auto choicesAt = [&](MicroCliffEnd port) -> const std::vector<Choice>& {
                    const auto [entry, inserted] = choicesByPort.try_emplace(DryCliffPortKey(port));
                    auto& choices = entry->second;
                    if (!inserted) return choices;

                    // Static footprint checks are shared by every search
                    // branch that reaches this port. Occupancy remains local
                    // to the branch currently being walked.
                    for(int slot=1;slot<=40;++slot)for(int in=0;in<2;++in) {
                        if(shapes[slot].frames.empty())continue;
                        const auto&e=shapes[slot].link.ends[in];if(e.dir!=port.dir || e.side!=port.side)continue;
                        Piece p{port.x-e.x,port.y-e.y,slot,pieces[root].base};if(crowded(p,allowed))continue;
                        bool fits=true;
                        for(const auto&f:shapes[slot].frames) {
                            const int x=p.x+f.x,y=p.y+f.y;const auto*c=GetCellAt(x,y);
                            if(!c || c->SlopeIndex || c->OverlayTypeIndex>=0 || cliffObjects.count({x,y}) || (c->AltFlags&AltCellFlags_ContainsBuilding)
                                || (!allowed.count({x,y}) && !plain(c))
                                || std::abs(x-start.x)>10 || std::abs(y-start.y)>10
                                || std::abs(p.base+f.z-c->Level)>4 || p.base+f.z>c->Level || (p.base+f.z!=c->Level && !allowed.count({x,y}))){fits=false;break;}
                        }
                        if(!fits)continue;const auto&o=shapes[slot].link.ends[in^1];
                        choices.push_back({10*(std::abs(p.x+o.x+dx[o.dir]-goal.x)+std::abs(p.y+o.y+dy[o.dir]-goal.y))+(o.side!=goal.side?5:0),slot,in,p.x,p.y});
                    }
                    std::stable_sort(choices.begin(),choices.end(),[](const Choice&a,const Choice&b){return a.score<b.score;});
                    return choices;
                };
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
                    for(const auto&c:choicesAt(port)) {
                        const auto& frames = shapes[c.slot].frames;
                        if (std::any_of(frames.begin(), frames.end(), [&](const Frame& f) {
                            return occupied.count({c.x + f.x, c.y + f.y}) != 0;
                        })) continue;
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
        std::vector<XY> pitOutline;
        int left = 0, top = 0, right = 0, bottom = 0;
    };

    std::vector<XY> CanonicalPitOutline(const MicroCells& lowerFace)
    {
        std::vector<XY> best;
        for (bool transpose : {false, true}) for (int signX : {-1, 1}) for (int signY : {-1, 1}) {
            XY origin{INT_MAX, INT_MAX};
            std::vector<XY> outline;
            outline.reserve(lowerFace.size());
            for (const auto& [x,y] : lowerFace) {
                const XY at{(transpose ? y : x) * signX, (transpose ? x : y) * signY};
                origin.first = (std::min)(origin.first, at.first);
                origin.second = (std::min)(origin.second, at.second);
                outline.push_back(at);
            }
            for (auto& [x,y] : outline) { x -= origin.first; y -= origin.second; }
            std::sort(outline.begin(), outline.end());
            if (best.empty() || outline < best) best = std::move(outline);
        }
        return best;
    }
}

struct RandomMapGenerator::DecorativeTerrainSearch
{
    std::map<std::tuple<int, uint32_t, int, bool>, MicroContour> shapes;
    Snapshot terrain;
    Snapshot draft;
    // Dry decorations replace flat ground with a new closed wall. Existing
    // native water-connected images and wet component labels can be reused.
    std::optional<Audit> waterAudit;
    std::map<int,std::vector<int>> wetComponents;
    std::optional<XY> lostUpperGround;
    // Alternative decorations share the same reference surface until one is
    // committed. Remember which existing upper cells can reach base terrain.
    std::optional<std::set<XY>> reachableUpperGround;
    int localAudits = 0;
    int localAccessProofs = 0;
    int landProofs = 0;
    int landRejects = 0;
    int repeatedLandRejects = 0;
    int cliffShadowRejects = 0;

    ~DecorativeTerrainSearch()
    {
        if (MapGenTiming::Enabled())
            std::printf("DECOR-WORK local_audits=%d local_access_proofs=%d land_proofs=%d land_rejects=%d repeated_land_rejects=%d cliff_shadow_rejects=%d\n",
                localAudits, localAccessProofs, landProofs, landRejects, repeatedLandRejects, cliffShadowRejects);
    }
};

bool RandomMapGenerator::GrowConnectedMicro(int x, int y, int kind, uint32_t seed, int minimumLand, bool requireNarrow,
                                             DecorativeTerrainSearch* cache, bool playableLakeIsland, Snapshot* islandDraft,
                                             BasinVariant basinVariant)
{
    const bool island=kind==2,pit=kind==1,waterCliff=kind==3,waterBody=island || waterCliff;
    const bool majorBasin = pit && basinVariant != BasinVariant::SmallDecoration;
    const bool wetBasin = pit && basinVariant == BasinVariant::Wet;
    // This fitter also draws real shore islands and submerged cliff faces.
    const auto wave = island ? config_.WaterWaveProfile() : config_.CliffWaveProfile();
    const double gain = wave.base;
    const MapGenMacroContour::FitLimits fitLimits(wave.detail);
    const bool largeIsland=island && minimumLand>=100;
    // Small four-corner rings have very few native arrangements. Once a
    // draft needs more land, use its requested area to size the guide and
    // let coherent noise change both the radius and the preferred tangent.
    const bool shoreDraft = island && islandDraft && minimumLand > 16;
    const bool guidedIsland = largeIsland || shoreDraft;
    const int base=islandDraft ? islandDraft->baseLevel : GetCellAt(x,y)->Level;
    const int side=size_.workSide,low=pit?base-4:base;
    // A depression needs a genuine four-level shelf above the lowland.
    // A flat spot on a shallow hill does not supply that depth.
    if (pit && low < baseLevel_) return false;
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
    const auto stampIsland = [&](Snapshot& draft,const std::vector<MicroContour::Piece>& pieces,
        const MicroCells& floor,const MicroCells& interior,int dx,int dy) {
        const auto write = [&](int x,int y,int tile,int sub,int level,bool sand) {
            const auto at = draft.cells.find({x+dx,y+dy});
            if (at == draft.cells.end()) return false;
            auto& cell = at->second;
            cell.tile = tile;
            cell.sub = sub;
            cell.level = level;
            cell.sand = sand;
            return true;
        };
        for (const auto& at : floor) {
            const bool crest = waterCliff || interior.count(at);
            if (!write(at.first,at.second,crest ? 0 : greenTileIndex_,0,waterCliff ? base+4 : base,!crest)) return false;
        }
        for (const auto& piece : pieces) for (const auto& frame : arts[piece.art].cells) {
            if (!write(piece.x+frame.x,piece.y+frame.y,tileFor(arts[piece.art].slot),frame.sub,base+frame.z,false))
                return false;
        }
        return true;
    };
    const auto findContour = [&]() -> MicroContour {
        using Piece = MicroContour::Piece;
        std::vector<Piece> path,solution;
        constexpr int occupiedOrigin=32,occupiedSide=2*occupiedOrigin+1;
        // Keep occupancy and native frame ownership in the same grid.
        // Owner -1 is free and -2 is reserved for the future floor.
        struct Occupant { int piece=-1,sub=0; };
        std::vector<Occupant> occupiedGrid(occupiedSide*occupiedSide);
        std::map<XY,Occupant> beyondGrid;
        const auto occupiedIndex=[=](int px,int py) {return px>=-occupiedOrigin && px<=occupiedOrigin && py>=-occupiedOrigin && py<=occupiedOrigin
            ?px+occupiedOrigin+occupiedSide*(py+occupiedOrigin):-1;};
        const auto occ=[&](int x,int y) {
            const int index=occupiedIndex(x,y);
            if (index>=0) return occupiedGrid[index];
            const auto entry=beyondGrid.find({x,y});
            return entry==beyondGrid.end() ? Occupant{} : entry->second;
        };
        const auto putOwner=[&](int x,int y,Occupant owner) {
            const int index=occupiedIndex(x,y);
            if (index>=0) occupiedGrid[index]=owner;
            else if (owner.piece==-1) beyondGrid.erase({x,y});
            else beyondGrid[{x,y}]=owner;
        };
        MicroCells floor,solutionFloor;
        const int dx[]={0,1,0,-1},dy[]={-1,0,1,0};
        uint32_t random=seed?seed:1;
        const bool tiny=island && minimumLand<=4 && (seed%8)==0;
        int target;
        if (largeIsland) target = 45+MicroRandom(random)%15;
        else if (shoreDraft) target = static_cast<int>(3*std::sqrt(minimumLand));
        else if (island) target = 8+MicroRandom(random)%8;
        else if (majorBasin) target = 28 + static_cast<int>(std::sqrt(minimumLand)) + MicroRandom(random)%10;
        else if (waterCliff) target = 24+MicroRandom(random)%20;
        else target = 12+MicroRandom(random)%19;
        double guideX=0,guideY=0,radius=0;int winding=1;
        double entranceX=0,entranceY=0;
        std::optional<MapGenLandformOutline::LandformWarp> material;
        std::optional<MapGenLandformOutline::OutlineField> body;
        const double bearing = ((seed >> 8) & 1023) * (6.283185307179586/1024.);
        const double bodyScale = std::sqrt((std::max)(24,minimumLand)/3.141592653589793)+2.6;
        const double bodyCut = .77 + ((seed >> 23) & 15)*.021;
        if (waterCliff)
            body.emplace(bodyScale,bodyScale,bearing,static_cast<int>(seed%7),seed^0x12A58u);
        MicroCells interiorGuide;
        double bestBodyFit = (std::numeric_limits<double>::max)();
        int completeBodies = 0, inspectedBodies = 0;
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
        // Deform the area that supplies the guide before choosing native
        // tiles. A point can move along the rim and across it. This permits
        // a cove to turn behind a headland on a lake island, and changes
        // both flanks of a dry ridge. Anchor the material field at the exact
        // entrance port so the already selected root image still fits.
        const auto surfaceDistance = [&](double px,double py) {
            if(material) {
                const auto p=material->At(px-entranceX,py-entranceY);
                px=entranceX+p.first; py=entranceY+p.second;
            }
            if (body) return (body->Score(px-guideX,py-guideY,0.)-bodyCut)*bodyScale*.65;
            return island ? std::hypot(px-guideX,py-guideY)-radius : guideDistance(px,py);
        };
        // The guide is fixed during a search. All pieces leaving through
        // the same terminal use the same deviation and tangent penalty.
        std::vector<std::array<int, 4>> guideCosts(occupiedGrid.size());
        const auto scoreGuide = [&](int x, int y, int dir) {
            const double px = x + 0.5 * dx[dir], py = y + 0.5 * dy[dir];
            const double qx = px - guideX, qy = py - guideY;
            const double deviation=surfaceDistance(px,py);
            double gx = qx, gy = qy;
            if (material || !island) {
                const double scale=island ? 2*radius : 2.4;
                gx=(surfaceDistance(px+.25,py)-surfaceDistance(px-.25,py))*scale;
                gy=(surfaceDistance(px,py+.25)-surfaceDistance(px,py-.25))*scale;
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
            {
                // These island and decorative cliff rings are reserved as
                // soon as they are placed. Prove the six-cell contour and
                // include any run crossing the first/last piece of the ring.
                auto closed=polygon;
                closed.push_back(polygon.front());
                bool overLimit=false;
                MapGenPathStyle::ForEachContourDirectionRun(closed,true,[&](size_t,size_t,double length) {
                    if(length>MapGenConnections::WaterShoreDirectionLimit+1e-8) overLimit=true;
                });
                if(overLimit) return false;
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
            const int spanLimit = wetBasin && minimumLand >= 140 ? 47 : largeIsland || majorBasin ? 32 : waterCliff ? 22 : 14;
            if (r-l > spanLimit || b-t > spanLimit || (requireNarrow && !narrow)) return false;
            if(!island)for(const auto&p:path)for(const auto&e:arts[p.art].link.ends) {
                // A front vertical wall has high ground to its west; a front
                // horizontal wall has high ground to its north. Back reverses it.
                const double px=p.x+e.x+0.5*dx[e.dir],py=p.y+e.y+0.5*dy[e.dir];
                const double offset=e.side==1?-0.2:0.2;
                if(inside(polygon,px+(e.dir%2?0:offset),py+(e.dir%2?offset:0))==pit)return false;
            }
            floor.clear();
            for(int yy=t-1;yy<=b+1;++yy)for(int xx=l-1;xx<=r+1;++xx) {
                const auto owner=occ(xx,yy);
                if(owner.piece>=0) {
                    if(island) {
                        const auto& a=arts[path[owner.piece].art];
                        const auto* attr=TileCellAttrAt(shorePieces_+a.slot-1,owner.sub);
                        if(attr && attr->terrainType==14)floor.emplace(xx,yy);
                    }
                } else if(inside(polygon,xx,yy))floor.emplace(xx,yy);
            }
            const size_t minimumArea = island ? (std::max)(4,minimumLand)
                : waterCliff ? (std::max)(24,minimumLand) : majorBasin ? minimumLand : pit ? 4 : 2;
            const size_t islandLimit = largeIsland ? 700 : shoreDraft ? minimumLand*2+8 : 16;
            const size_t maximumArea = island ? islandLimit : waterCliff ? 180
                : majorBasin ? 2 * minimumLand + 40 : pit ? 30 : 80;
            if (floor.size()<minimumArea || floor.size()>maximumArea
                || (tiny && floor.size()!=4) || !MicroConnected(floor)) return false;
            if (!std::all_of(interiorGuide.begin(),interiorGuide.end(),[&](XY at) {
                return floor.count(at) != 0;
            })) return false;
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
                    if(occ(c.first,c.second).piece<0 && v.second!=(floor.count(c)?1:-1))return false;
                }
            }
            if(!island)for(size_t id=0;id<path.size();++id) {
                const auto& p=path[id];const auto& art=arts[p.art];
                if(art.slot!=27 && art.slot!=28 && art.slot!=31 && art.slot!=32)continue;
                for(const auto& f:art.cells)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                    const auto other=occ(p.x+f.x+xx,p.y+f.y+yy);
                    if(other.piece<0 || other.piece==static_cast<int>(id))continue;
                    const auto& neighbour=arts[path[other.piece].art];
                    for(const auto& cell:neighbour.cells)if(cell.sub==other.sub && cell.z==0)return false;
                }
            }
            // Once this small, freestanding ring is stamped its island or
            // cliff cells are reserved. Evaluate the actual closed native
            // contour at that boundary, after the cheaper footprint tests.
            // A natural short bend will pass unchanged; a hard elbow can
            // still choose another legal branch of this very same search.
            if(MapGenMacroContour::Measure(polygon,[](double,double){return true;},true,fitLimits).peak>0.)
                return false;
            if (waterCliff) {
                double error = 0.;
                for (const auto& port : polygon) error += std::abs(surfaceDistance(port.first,port.second));
                error /= polygon.size();
                // Do not let the first legal loop erase the macro field.
                // Filled boxes get a poor score even when their four
                // walls carry locally legal cliff details.
                const double box = static_cast<double>(floor.size())/((r-l+1)*(b-t+1));
                error += 8.*(std::max)(0.,box-.68);
                // The same contour may be clear geometrically but leave an
                // unbanked tile or an invalid wet face. Compete only with
                // actual terrain drafts so one invalid loop cannot hide the
                // next connector variant at the same site.
                if (error < bestBodyFit && islandDraft) {
                    auto painted = *islandDraft;
                    if (!stampIsland(painted,path,floor,{},x-(l+r)/2,y-(t+b)/2)) return false;
                    const auto proof = Check(painted);
                    if (++inspectedBodies > 24) { budget = -1; return false; }
                    if (proof.HardErrors() || !WaterShoreDirectionRuns(painted,proof,false).empty()) return false;
                }
                if (error < bestBodyFit) {
                    bestBodyFit = error;
                    solution = path;
                    solutionFloor = floor;
                }
                return ++completeBodies >= 3 || bestBodyFit <= .9;
            }
            solution=path;solutionFloor=floor;return true;
        };
        struct Next {Piece p;int rank;};
        // The same depth is visited by many branches. Reuse its choice list.
        constexpr size_t MaximumImages=96;
        std::array<std::vector<Next>,MaximumImages> choiceAt;
        const auto grow=[&](auto&&self)->bool {
            if(--budget<0)return false;
            const auto&p=path.back();const auto&end=arts[p.art].link.ends[p.incoming^1];
            const int nx=p.x+end.x+dx[end.dir],ny=p.y+end.y+dy[end.dir];
            {
                // A fixed straight prefix cannot be shortened by later tiles.
                // Cut the branch here, while the same guide can still choose
                // a different native offset for its next image.
                const int ex=2*(p.x+end.x)+dx[end.dir],ey=2*(p.y+end.y)+dy[end.dir];
                int vx=0,vy=0;
                for(auto it=path.rbegin();it!=path.rend();++it) {
                    const auto& in=arts[it->art].link.ends[it->incoming];
                    const int ax=ex-2*(it->x+in.x)-dx[in.dir],ay=ey-2*(it->y+in.y)-dy[in.dir];
                    if(vx*ay!=vy*ax || (ax-vx)*vx+(ay-vy)*vy<0) break;
                    constexpr int diameter=2*MapGenConnections::WaterShoreDirectionLimit;
                    if(ax*ax+ay*ay>diameter*diameter) return false;
                    vx=ax;vy=ay;
                }
            }
            const auto&root=path.front();const auto&start=arts[root.art].link.ends[root.incoming];
            if(nx==root.x+start.x && ny==root.y+start.y && (end.dir^2)==start.dir && end.side==start.side)return validate();
            const int reach = wetBasin && minimumLand >= 140 ? 31 : largeIsland || majorBasin ? 25 : waterCliff ? 19 : 13;
            const size_t maxImages = largeIsland || majorBasin ? MaximumImages : waterCliff ? 64 : 40;
            if (path.size() >= maxImages || std::abs(nx) > reach || std::abs(ny) > reach) return false;
            auto& options=choiceAt[path.size()];
            options.clear();
            for (const auto& entry : entries[end.dir ^ 2][end.side]) {
                const int i = entry.first, incoming = entry.second;
                const auto&a=arts[i];const auto&e=a.link.ends[incoming];
                if (!waterBody && path.size() >= static_cast<size_t>(a.repeatLimit)
                    && std::all_of(path.rbegin(), path.rbegin() + a.repeatLimit,
                        [&](const Piece& prior) { return arts[prior.art].geometry == a.geometry; })) continue;
                Piece next{nx-e.x,ny-e.y,i,incoming};bool fits=true;
                for(const auto& c:a.cells)
                    if(occ(next.x+c.x,next.y+c.y).piece!=-1){fits=false;break;}
                if(!fits)continue;
                const auto&out=a.link.ends[incoming^1];
                const int ex=next.x+out.x,ey=next.y+out.y;
                int rank=static_cast<int>(MicroRandom(random)%80);
                rank += guideCost(ex, ey, out.dir);
                // A compatible return to the real entrance is cheap to
                // validate. Visit it before deeper branches when the rim
                // already contains enough native images to enclose a floor.
                if(!waterBody && path.size()>=5 && ex+dx[out.dir]==root.x+start.x
                    && ey+dy[out.dir]==root.y+start.y && (out.dir^2)==start.dir && out.side==start.side)
                    rank-=10000;
                if(guidedIsland || waterCliff) {
                    int straight=0;for(auto prior=path.rbegin();prior!=path.rend();++prior) {
                        if(arts[prior->art].link.ends[prior->incoming^1].dir!=out.dir)break;
                        ++straight;
                    }
                    if (guidedIsland && straight >= 2) rank += 70*straight*straight;
                    if (waterCliff && straight >= 3) rank += 18*(straight-2)*(straight-2);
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
                for(const auto& c:a.cells)putOwner(next.x+c.x,next.y+c.y,{id,c.sub});
                path.push_back(next);
                if(self(self))return true;
                path.pop_back();
                for(const auto& c:a.cells)putOwner(next.x+c.x,next.y+c.y,{});
                if(budget<0)break;
            }
            return false;
        };
        for(int attempt=0;attempt<8 && solution.empty();++attempt) {
            path.clear();beyondGrid.clear();std::fill(occupiedGrid.begin(),occupiedGrid.end(),Occupant{});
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
            for(const auto& c:arts[art].cells)putOwner(c.x,c.y,{0,c.sub});
            const auto&e=arts[art].link.ends[path.front().incoming^1];
            const int hx=e.dir%2?0:(e.side==1?-1:1),hy=e.dir%2?(e.side==1?-1:1):0;
            winding=(dx[e.dir]*hy-dy[e.dir]*hx)*(pit?-1:1);
            const double islandRadius = islandDraft ? std::sqrt(minimumLand / 3.141592653589793) + 3.0
                : minimumLand <= 170 ? 7.5 : minimumLand <= 200 ? 8.0 : 9.5;
            if (shoreDraft) radius = std::sqrt((minimumLand+6)/3.141592653589793)+.5;
            else if (largeIsland) radius = islandRadius+.5*(MicroRandom(random)%5);
            else if (tiny) radius = .5;
            else radius = (island ? 1.0 : pit ? 1.5 : 2.5)+.5*(MicroRandom(random)%5);
            entranceX=e.x+.5*dx[e.dir]; entranceY=e.y+.5*dy[e.dir];
            guideX=entranceX-winding*dy[e.dir]*radius;
            guideY=entranceY+winding*dx[e.dir]*radius;
            guide.clear();
            std::fill(guideCosts.begin(), guideCosts.end(), std::array<int, 4>{{-1, -1, -1, -1}});
            if (body) {
                // Anchor the seeded terrain field to the selected native
                // entrance. Its two shoulders and core stay inside the
                // resulting loop, even if an earlier closure would pass
                // the minimum area. The field itself stays fixed per site.
                const int ix = pit ? -hx : hx, iy = pit ? -hy : hy;
                double depth = .5;
                while (depth < 2*bodyScale && body->Score(-ix*depth,-iy*depth,0.) < bodyCut) depth += .25;
                guideX = entranceX+ix*depth;
                guideY = entranceY+iy*depth;
                radius = bodyScale;
                interiorGuide.clear();
                // Keep an interior core sampled from the 2D field. Include
                // off-axis shoulders where the same field provides room.
                const double cs = std::cos(bearing), sn = std::sin(bearing);
                for (const auto [u,v] : std::array<std::pair<double,double>,7>{{{-.56,0.},{-.26,0.},{0.,0.},{.26,0.},
                    {.56,0.},{.18,.26},{-.18,-.26}}}) {
                    if (v && (attempt < 2 || attempt >= 4)) continue;
                    const XY at{static_cast<int>(std::lround(guideX+bodyScale*(u*cs-v*sn))),
                                static_cast<int>(std::lround(guideY+bodyScale*(u*sn+v*cs)))};
                    if (body->Score(at.first-guideX,at.second-guideY,0.) > bodyCut-.24 || occ(at.first,at.second).piece != -1) continue;
                    interiorGuide.insert(at);
                    putOwner(at.first,at.second,{-2,0});
                }
            } else if(!island) {
                // Independent samples vary length, curvature, width and taper.
                const double width = majorBasin ? .49 * std::sqrt(minimumLand) + .35 * (MicroRandom(random)%5)
                    : pit ? 1.2+.25*(MicroRandom(random)%4) : 1.4+.3*(MicroRandom(random)%5);
                guideX=e.x+0.5*dx[e.dir]-winding*dy[e.dir]*width;
                guideY=e.y+0.5*dy[e.dir]+winding*dx[e.dir]*width;
                guide.push_back({guideX,guideY,width});
                const int steps=2+MicroRandom(random)%3;
                double heading=std::atan2(static_cast<double>(dy[e.dir]),static_cast<double>(dx[e.dir]));
                const double curvature=(static_cast<int>(MicroRandom(random)%201)-100)/135.0;
                for(int i=0;i<steps;++i) {
                    const double run = majorBasin ? 1.8+.52*(MicroRandom(random)%6) : 1.1+.3*(MicroRandom(random)%6);
                    const double length = wetBasin ? run * std::clamp(std::sqrt(minimumLand/95.),1.,1.8) : run;
                    heading+=gain*(curvature+(static_cast<int>(MicroRandom(random)%101)-50)/160.0);
                    const auto from=guide.back();
                    const double taper=0.65+0.1*(MicroRandom(random)%6);
                    const double nextWidth=(std::max)(1.0,width*(gain==1. ? taper
                        : 1.+gain*(taper-1.)));
                    guide.push_back({from.x+std::cos(heading)*length,from.y+std::sin(heading)*length,nextWidth});
                }
            }
            double span=2*radius;
            for(const auto& p:guide)
                span=(std::max)(span,std::hypot(p.x-guide.front().x,p.y-guide.front().y)+2*p.width);
            if(span>=6. && !body)
                material.emplace(span,2*occupiedOrigin,CoordHash(attempt,kind,seed),wave);
            else material.reset();
            if(!waterBody && !body) {
                // Native cliff frames consume cells on the inside of the
                // guide. Reserve a continuous piece of the actual floor
                // before searching its rim. A valid closed polygon can
                // otherwise have two unusable patches behind its corners.
                // This reservation exists only in the draft occupancy grid.
                // The final fill still checks every interior cell for access.
                using Ground=std::tuple<double,int,int>;
                Ground deepest{0.,0,0};
                const int extent=(std::min)(majorBasin ? 22 : 13,static_cast<int>(std::ceil(span)));
                for(int gy=-extent;gy<=extent;++gy) for(int gx=-extent;gx<=extent;++gx) {
                    if(occupiedGrid[occupiedIndex(gx,gy)].piece!=-1) continue;
                    deepest=(std::min)(deepest,Ground{surfaceDistance(gx,gy),gx,gy});
                }
                std::priority_queue<Ground,std::vector<Ground>,std::greater<Ground>> open;
                open.push(deepest);
                const int wanted=majorBasin ? minimumLand / 2 : pit ? 6 : 4;
                for(int placed=0;placed<wanted && !open.empty();) {
                    const auto [distance,gx,gy]=open.top();open.pop();
                    const int index=occupiedIndex(gx,gy);
                    if(distance>-.35 || index<0 || occupiedGrid[index].piece!=-1) continue;
                    occupiedGrid[index].piece=-2;
                    ++placed;
                    for(int dir=0;dir<4;++dir) {
                        const int xx=gx+dx[dir],yy=gy+dy[dir];
                        if(std::abs(xx)<=extent && std::abs(yy)<=extent && occupiedGrid[occupiedIndex(xx,yy)].piece==-1)
                            open.emplace(surfaceDistance(xx,yy),xx,yy);
                    }
                }
            }
            budget = largeIsland ? 12000 : island ? 1000 : majorBasin ? 3800 : waterCliff ? 2000 : 1400;
            grow(grow);
        }
        MicroContour contour;
        contour.pieces = std::move(solution);
        contour.floor = std::move(solutionFloor);
        if (contour.pieces.empty()) return contour;
        MicroCells lowerFace;
        if (pit) lowerFace = contour.floor;
        for (const auto& piece : contour.pieces) for (const auto& frame : arts[piece.art].cells) {
            const XY at{piece.x + frame.x, piece.y + frame.y};
            contour.artCells.insert(at);
            if (pit && !frame.z) lowerFace.insert(at);
        }
        if (pit) contour.pitOutline = CanonicalPitOutline(lowerFace);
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
    const auto rejectBasin = [&]([[maybe_unused]] const char* reason) {
        if (majorBasin) DiagLog("PLATEAU-BASIN rejected center=%d,%d request=%d wet=%d reason=%s",
            x,y,minimumLand,wetBasin,reason);
        return false;
    };
    if (solution.empty()) return rejectBasin("native-rim");
    if (pit && decorativePitOutlines_.count(contour->pitOutline)) return false;
    MicroCells islandInterior;
    if (playableLakeIsland || shoreDraft) {
        for (const auto& at : solutionFloor) {
            bool nearShore = false;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                    nearShore |= contour->artCells.count({at.first + dx, at.second + dy}) != 0;
            if (!nearShore) islandInterior.insert(at);
        }
        if (playableLakeIsland && islandInterior.size() < 80) return false;
    }
    const int ox = x - (contour->left + contour->right) / 2;
    const int oy = y - (contour->top + contour->bottom) / 2;
    if (islandDraft) {
        // Paint the native ring on a local water canvas. The caller audits
        // the ring and the water around it before fitting it to the map.
        for (const auto& p : contour->changes)
            if (!islandDraft->cells.count({ox+p.first,oy+p.second})) return false;
        return stampIsland(*islandDraft,solution,solutionFloor,islandInterior,ox,oy);
    }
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
        for (const auto& at : cells) if (!eligible(ox + at.first, oy + at.second)) return rejectBasin("occupied-footprint");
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
    if(waterBody) {
        if (largeIsland) {
            for (const auto& at : contour->waterMargin) touched.emplace(ox + at.first, oy + at.second);
        } else {
            for (int yy = t; yy <= b; ++yy) for (int xx = l; xx <= r; ++xx) touched.emplace(xx, yy);
        }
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
    saved.reserve(waterBody ? touched.size() : contour->changes.size());
    const auto save = [&](int xx,int yy) {
        auto* c = GetCellAt(xx,yy);
        const int index = xx + side*yy;
        saved.push_back({c,*c,WorkAt(xx,yy),hadDecoration ? decorativeTerrain_[index] : uint8_t(0)});
    };
    // A dry contour only writes its floor and native cliff footprint.
    // Keep the surrounding rectangle available to the audit without
    // allocating a set and copying work cells for the untouched margin.
    if (waterBody) {
        for (const auto& at : touched) save(at.first,at.second);
    } else {
        for (const auto& at : contour->changes) save(ox+at.first,oy+at.second);
    }
    Snapshot localTerrain;
    auto& terrain = cache ? cache->terrain : localTerrain;
    if (terrain.cells.empty()) terrain = CaptureTerrainConnections();
    if(decorativeTerrain_.empty())decorativeTerrain_.resize(static_cast<size_t>(side)*side,0);
    const int shoreMark = playableLakeIsland ? LakeIslandShoreMark : waterCliff ? WaterCliffIslandMark : kind + 1;
    const auto mark=[&](int xx,int yy){decorativeTerrain_[xx+side*yy]=static_cast<uint8_t>(shoreMark);WorkAt(xx,yy).Byte(69)=1;WorkAt(xx,yy).data[16]=-1;};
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
        const int xx = ox + p.first, yy = oy + p.second;
        auto* cell = GetCellAt(xx, yy);
        const bool interior = islandInterior.count(p) != 0;
        cell->IsoTileTypeIndex = interior || waterCliff ? 0 : island ? greenTileIndex_ : cell->IsoTileTypeIndex;
        cell->Height = 0;
        cell->Level = base + (island ? 0 : pit ? -4 : 4);
        mark(xx, yy);
        if (interior) {
            decorativeTerrain_[xx + side * yy] = 0;
            WorkAt(xx, yy).Byte(69) = 0;
        }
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
            if(!island && !waterCliff && !majorBasin)cliffStamps_.push_back({static_cast<int16_t>(ox+p.x),static_cast<int16_t>(oy+p.y),static_cast<int16_t>(xx),static_cast<int16_t>(yy),static_cast<uint8_t>(slot),static_cast<uint8_t>(v.sub),static_cast<int8_t>(v.z),1});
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
    const bool precheckShadow = GetEnvironmentVariableA("RMG_QA_SKIP_CLIFF_SHADOW_PRECHECK", nullptr, 0) == 0;
#else
    const bool prove = false;
    constexpr bool precheckShadow = true;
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
    if (precheckShadow && cache && cache->reachableUpperGround && !cache->reachableUpperGround->empty()
        && !prove && !waterBody && !majorBasin) {
        // A new wall can physically cover the retained floor behind it.
        // The candidate frames are already in the local working cells.
        // Check their two shadow positions there, before copying edits to
        // the connectivity snapshot and then undoing most of those copies.
        const auto shadowsOldFloor = [&](const Saved& entry) {
            if (!changedSurface(entry)) return false;
            for (const int offset : {1,2}) {
                const XY at{CellX(entry.cell)-offset,CellY(entry.cell)-offset};
                if (!cache->reachableUpperGround->count(at)) continue;
                const auto& old = terrain.cells.at(at);
                const auto* now = GetCellAt(at.first,at.second);
                if (now && old.tile == now->IsoTileTypeIndex && old.sub == now->Height && old.level == now->Level
                    && old.ramp == now->SlopeIndex && IsCliffBackCovered(now)) return true;
            }
            return false;
        };
        valid = std::none_of(saved.begin(),saved.end(),shadowsOldFloor);
        if (!valid) {
            ++cache->cliffShadowRejects;
            ++cache->landRejects;
        }
    }
    if (valid) {
        const auto before = ConnectionArea(terrain, l, t, r, b);
        auto after = before;
        applyTerrain(after);
        auto proof = Check(after);
        // Compact this landform's own strips while the candidate is still
        // being checked. A neighbouring, previously published image can
        // supply an endpoint but never take part in this reframe.
        const bool reframed = !majorBasin
            && CompactNativeStrips(after,proof,config_.mapRngSeed,island,false,island,&before);
        if (cache) ++cache->localAudits;
        valid = PreservesDecorationRoutes(before, after, protectedLandRouteCells_, {l, t, r, b})
            && PreservesHardConstraints(before, after, Check(before), proof);
        if (valid && reframed) {
            for (const auto& entry : saved) {
                if (!changedSurface(entry)) continue;
                auto* cell = entry.cell;
                const auto frame = after.cells.find({CellX(cell),CellY(cell)});
                if (frame == after.cells.end()) continue;
                cell->IsoTileTypeIndex = frame->second.tile;
                cell->Height = static_cast<uint8_t>(frame->second.sub);
            }
            if (staged) applyTerrain(world);
        }
    }
    int basinWetCells = 0;
    std::optional<XY> basinEntrance;
    if (valid && majorBasin) {
        stageWorld();
        const Snapshot unramped = wetBasin ? world : Snapshot{};
        // Look from the new floor towards the existing crest. The native
        // descent fitter chooses the two flanks and its ordinary tread.
        // Each trial sees the whole rim and must reach the actual floor.
        struct Entrance { XY crest, floor; CellStruct down; uint32_t rank; };
        std::vector<Entrance> entrances;
        for (const auto& [px,py] : solutionFloor) {
            const XY floor{ox+px,oy+py};
            for (const auto [dx,dy] : std::array<XY,4>{{{1,0},{0,1},{-1,0},{0,-1}}}) {
                const XY crest{floor.first-5*dx,floor.second-5*dy};
                const auto top = world.cells.find(crest);
                const auto back = world.cells.find({crest.first-dx,crest.second-dy});
                const auto in = world.cells.find({floor.first+dx,floor.second+dy});
                if (top == world.cells.end() || back == world.cells.end() || in == world.cells.end()
                    || top->second.level != base || back->second.level != base || in->second.level != low
                    || world.shapes.count(top->second.tile) || world.shapes.count(back->second.tile)
                    || world.shapes.count(in->second.tile)) continue;
                entrances.push_back({crest,floor,{static_cast<int16_t>(dx),static_cast<int16_t>(dy)},
                    CoordHash(crest.first,crest.second,seed ^ (dx+3*dy+9))});
            }
        }
        std::sort(entrances.begin(),entrances.end(),[](const Entrance& a,const Entrance& b) {
            return a.rank < b.rank;
        });
        std::optional<Entrance> fitted;
        for (size_t i = 0; i < (std::min)(size_t{10},entrances.size()); ++i) {
            const auto& entry = entrances[i];
            Snapshot ramped;
            if (!StageHighwayDescent(world,entry.crest,entry.down,1,ramped)) continue;
            const auto patch = ConnectionArea(ramped,l-3,t-3,r+3,b+3);
            const WheelNetwork walk(patch,OccupiedLandCells(patch),false,false);
            const int upper = walk.Component(entry.crest);
            if (upper < 0 || walk.Component(entry.floor) != upper) continue;
            world = std::move(ramped);
            fitted = entry;
            basinEntrance = entry.floor;
            break;
        }
        valid = fitted.has_value() || config_.connectivity < 60 || wetBasin;
        const auto fillBasin = [&](Snapshot& candidate,const std::optional<Entrance>& entry) {
            const auto dry = ConnectionArea(candidate,l-3,t-3,r+3,b+3);
            auto wet = dry;
            for (const auto& [px,py] : solutionFloor) {
                const XY at{ox+px,oy+py};
                auto& cell = wet.cells.at(at);
                if (cell.level != low || cell.ramp || cell.locked || wet.shapes.count(cell.tile)) continue;
                // A ramp meets a real bank. Reserve the lower tread and
                // the beach around its landing before filling the basin.
                if (entry && std::abs(at.first-entry->floor.first) + std::abs(at.second-entry->floor.second) <= 4) continue;
                cell.tile = WaterFillTile();
                cell.sub = 0;
                cell.sand = false;
            }
            int coastBudget = 1;
            if (!CloseNativeCoastStyle(dry,wet,coastBudget)) return rejectBasin("wet-seam");
            auto beforeFill = Check(dry), proof = Check(wet);
            // A lowered ramp apron can have fully connected native walls
            // and still touch water on bare ground. Prove the water edge
            // before committing the basin, while the dry draft is intact.
            AuditShoreCoverage(dry,beforeFill);
            AuditShoreCoverage(wet,proof);
            AuditCliffDirection(dry,beforeFill);
            AuditCliffDirection(wet,proof);
            AuditWaterShoreDirection(dry,beforeFill);
            AuditWaterShoreDirection(wet,proof);
            if (!PreservesHardConstraints(dry,wet,beforeFill,proof)) return rejectBasin("water-edge");
            const bool hasWetWall = std::any_of(proof.pieces.begin(),proof.pieces.end(),[&](const Placement& p) {
                return p.complete && p.datum == low && wet.shapes.at(p.tile).kind == Kind::WaterCliff;
            });
            const auto labels = LabelWaterSurface(wet,low);
            basinWetCells = static_cast<int>(std::count(labels.begin(),labels.end(),1));
            if (!hasWetWall || basinWetCells < 26 || std::any_of(labels.begin(),labels.end(),[](int id) { return id > 1; }))
                return rejectBasin("water-floor");
            if (entry) {
                const WheelNetwork walk(wet,OccupiedLandCells(wet),false,false);
                const int upper = walk.Component(entry->crest);
                if (upper < 0 || walk.Component(entry->floor) != upper) return false;
            }
            for (const auto& [at,cell] : wet.cells) candidate.cells.at(at) = cell;
            return true;
        };
        if (valid && wetBasin) {
            valid = fillBasin(world,fitted);
            if (!valid && fitted) {
                // The fully wet rim can provide native bridge approaches
                // even when the lower ramp apron and shore cannot coexist.
                world = unramped;
                valid = fillBasin(world,{});
                if (valid) basinEntrance.reset();
            }
        }
        if (valid) valid = PreservesHardConstraints(terrain,world,Check(terrain),Check(world));
    }
    if (valid && (!waterBody || prove || hasWaterWitness)) {
        stageWorld();
        if (!waterBody) {
            auto access = CheckLocalLandAccess(terrain, world, {l, t, r, b});
            auto* witness = cache && !prove ? &cache->lostUpperGround : nullptr;
            // A whole-map proof identifies an existing reachable upper cell
            // that the trial disconnects. Nearby variants can sever the same
            // route. Check that cell on this draft before repeating the flood.
            const bool repeatedLoss = access == LocalLandAccess::NeedsWholeMap && witness && *witness
                && StillLosesUpperGround(terrain, world, **witness);
            if (access == LocalLandAccess::NeedsWholeMap && !repeatedLoss && cache && !prove) {
                if (!cache->reachableUpperGround)
                    cache->reachableUpperGround = ReachableUpperGround(terrain);
                // Treat every edge of the window as an available exit. Even
                // under this assumption, a formerly reachable cell inside the
                // new wall may have no way out. The three-cell margin includes
                // the rock shadow and an unchanged perimeter for exterior paths.
                if (cache->reachableUpperGround->empty())
                    access = LocalLandAccess::Preserved;
                else if (!PreservesLocalLandAccess(terrain, world, *cache->reachableUpperGround,
                                                   {l - 3, t - 3, r + 3, b + 3}))
                    access = LocalLandAccess::Broken;
            }
            const bool needsWholeMap = prove || access == LocalLandAccess::NeedsWholeMap;
            const auto preservesRoutes = [&] {
                if (witness && cache->reachableUpperGround)
                    return PreservesPreparedLandAccess(terrain,world,*cache->reachableUpperGround,witness);
                return PreservesLandAccess(terrain,world,witness);
            };
            valid = !repeatedLoss && (needsWholeMap
                ? preservesRoutes() : access == LocalLandAccess::Preserved);
            if (cache) {
                cache->landProofs += needsWholeMap && !repeatedLoss;
                cache->localAccessProofs += !needsWholeMap;
                cache->landRejects += !valid;
                cache->repeatedLandRejects += repeatedLoss;
            }
        }
        if (valid && hasWaterWitness) {
            if (cache && !waterBody && !prove)
                valid = WaterLandformsIntact(world, &cache->waterAudit, &cache->wetComponents);
            else
                valid = WaterLandformsIntact(world);
        }
        if (valid && prove && !PreservesHardConstraints(terrain, world, Check(terrain), Check(world))) {
            ++RandomMapGenerator::s_connectionCheckFailures;
            std::printf("FAIL: connected micro-contour preflight disagrees with full-map audit\n");
            valid = false;
        }
    }
    if (valid && majorBasin) valid = ApplyTerrainConnectionChanges(world);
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
        cache->lostUpperGround.reset();
        cache->reachableUpperGround.reset();
        if (waterBody) {
            cache->waterAudit.reset();
            cache->wetComponents.clear();
        }
    }
    if (majorBasin) {
        for (const auto& [at,cell] : world.cells) {
            const auto& prior = terrain.cells.at(at);
            if (std::tie(prior.tile,prior.sub,prior.level,prior.ramp) == std::tie(cell.tile,cell.sub,cell.level,cell.ramp)) continue;
            mark(at.first,at.second);
            if (basinWetCells && cell.level == low && IsWetSurface(world,cell)) plateauPondWater_.insert(at);
            if (cell.ramp || (basinEntrance && std::abs(at.first-basinEntrance->first)
                + std::abs(at.second-basinEntrance->second) <= 2)) protectedLandRouteCells_.insert(at);
        }
        if (basinWetCells) usedWaterCells_ += basinWetCells;
        ++generatedBasins_;
        DiagLog("PLATEAU-BASIN center=%d,%d top=%d floor=%zu wet=%d ramp=%d",
            x,y,base,solutionFloor.size(),basinWetCells,basinEntrance.has_value());
    } else if (playableLakeIsland) {
        const int id = 1 + x + side * y;
        playableLakeIslands_.insert(id);
        for (const auto& at : islandInterior) offshoreIslandFloors_.emplace(XY{ox + at.first, oy + at.second}, id);
    } else if (island) {
        ++decorativeIslands_;
    } else if (pit) {
        decorativePitOutlines_.insert(contour->pitOutline);
        ++decorativePits_;
        DiagLog("DECOR-PIT center=%d,%d floor=%zu lower-silhouette=%zu",x,y,solutionFloor.size(),contour->pitOutline.size());
    } else if (!waterCliff) {
        ++decorativeHighlands_;
    }
    return true;
}

bool RandomMapGenerator::PlanWetPlateauBasin(Snapshot& original,XY center,int room,int area,uint32_t seed,
    TerrainCells::Entries& footprint)
{
    const auto [cx,cy] = center;
    MapGenTiming::Steps timing("plateau-pond",MapGenTiming::NextDetailId());
    const auto reject = [&](const char* reason) {
        timing.Mark(reason);
        DiagLog("PLATEAU-BASIN-FIELD rejected center=%d,%d request=%d reason=%s",cx,cy,area,reason);
        return false;
    };
    const int topLevel = GetCellAt(cx,cy)->Level;
    const int floorLevel = topLevel-4;
    const double radius = std::sqrt(area/3.141592653589793)+2.5;
    const int reach = (std::max)(room+6,static_cast<int>(std::ceil(radius))+8);
    const int west = cx-reach, north = cy-reach, extent = 2*reach+1;
    const auto editable = [&](XY at) {
        const auto [x,y] = at;
        const auto entry = original.cells.find(at);
        if (entry == original.cells.end()) return false;
        const auto& cell = entry->second;
        if (cell.locked || cell.level != topLevel
            || cell.ramp || cell.overlay >= 0 || cell.waterfallPlane || !InsideLocalSize(original,at,cell)
            || original.shapes.count(cell.tile) || original.roadShapes.count(cell.tile)
            || protectedLandRouteCells_.count(at) || IsReservedTerrainCorridor(x,y)
            || IsPendingPlateauWaterFootprint(x,y) || WorkAt(x,y).Byte(71)) return false;
        const auto* live = GetCellAt(x,y);
        return IsPlaceholderTile(live) || IsGreenGroundTile(live) || IsClearToSandLatTile(live)
            || cell.tile == sandTileIndex_ || cell.tile == roughTileIndex_;
    };
    const int pitch = extent+1;
    std::vector<int> shelf(static_cast<size_t>(pitch)*pitch);
    for (int row = 1; row <= extent; ++row) {
        int line = 0;
        for (int column = 1; column <= extent; ++column) {
            line += editable({west+column-1,north+row-1});
            shelf[column+row*pitch] = shelf[column+(row-1)*pitch] + line;
        }
    }
    // Reserve both banks and the whole wall footprint before deciding which
    // cells become part of the depression. Intersections with another wall
    // or a protected player apron cannot carve square holes in the mask.
    const auto fitsWall = [&](XY at) {
        const int x = at.first-west-2, y = at.second-north-2;
        constexpr int width = 5;
        if (x < 0 || y < 0 || x+width > extent || y+width > extent) return false;
        return shelf[x+width+(y+width)*pitch] - shelf[x+(y+width)*pitch]
            - shelf[x+width+y*pitch] + shelf[x+y*pitch] == width*width;
    };
    if (!fitsWall(center)) return reject("rim-room");
    timing.Mark("shelf-room");
    const MapGenLandformOutline::OutlineField field(radius,radius,(seed%6283)*.001,(seed>>13)%8,seed);
    // Bend the low-frequency field before thresholding it. The connected
    // growth follows the resulting coves rather than a circle around the site.
    // This is basin-scale geometry, independent of the shoreline detail slider.
    const MapGenLandformOutline::LandformWarp warp(2*radius,2*reach,seed ^ 0xB451A9u);
    using Candidate = std::pair<double,XY>;
    std::priority_queue<Candidate,std::vector<Candidate>,std::greater<>> fringe;
    std::set<XY> visited{center};
    fringe.emplace(0.,center);
    std::vector<XY> body;
    // The first cuts choose the basin body. The perimeter belongs to its
    // four-level wall, so grow enough cells to retain the requested water.
    const size_t target = static_cast<size_t>(area + 7*radius);
    while (!fringe.empty() && body.size() < target) {
        const auto [x,y] = fringe.top().second;
        fringe.pop();
        body.emplace_back(x,y);
        for (const auto [dx,dy] : std::array<XY,4>{{{1,0},{0,1},{-1,0},{0,-1}}}) {
            const XY at{x+dx,y+dy};
            if (!visited.insert(at).second || !fitsWall(at)) continue;
            const auto [u,v] = warp.At(at.first-cx,at.second-cy);
            fringe.emplace(field.Score(u,v,0.),at);
        }
    }
    if (body.size() < static_cast<size_t>(area)) {
        DiagLog("PLATEAU-BASIN-FIELD rejected center=%d,%d request=%d reason=shelf-room available=%zu",cx,cy,area,body.size());
        timing.Mark("undersized-footprint");
        return false;
    }
    // Only draft the lowered ground and the two cells needed by the rim.
    // Repainting the entire shelf also remakes unrelated cliff feet at
    // its other edge, which can reject a basin with plenty of room.
    std::set<XY> cut(body.begin(),body.end()), rim;
    const auto cardinal = [&](XY at) {
        int n = 0;
        for (const auto [dx,dy] : std::array<XY,4>{{{1,0},{0,1},{-1,0},{0,-1}}})
            n += cut.count({at.first+dx,at.second+dy}) != 0;
        return n;
    };
    body.erase(std::remove_if(body.begin(),body.end(),[&](XY at) {
        return at != center && cardinal(at) < 2;
    }),body.end());
    for (const auto at : visited)
        if (!cut.count(at) && cardinal(at) == 4 && fitsWall(at)) body.push_back(at);
    int left = cx, right = cx, top = cy, bottom = cy;
    std::vector<std::pair<MapCell*,int>> levels;
    for (const auto& [x,y] : body) {
        levels.emplace_back(GetCellAt(x,y),floorLevel);
        left = (std::min)(left,x-2); right = (std::max)(right,x+2);
        top = (std::min)(top,y-2); bottom = (std::max)(bottom,y+2);
        for (int dy = -2; dy <= 2; ++dy) for (int dx = -2; dx <= 2; ++dx) rim.emplace(x+dx,y+dy);
    }
    const auto context = ConnectionArea(original,left,top,right,bottom);
    auto basin = StageCliffHeightfield(context,levels,0,&rim);
    if (basin.cells.empty()) return reject("dry-rim");
    timing.Mark("fit-dry-rim");
    const auto dry = basin;
    std::set<XY> flooded;
    for (auto& [at,cell] : basin.cells) {
        if (!rim.count(at) || cell.level != floorLevel || cell.ramp || basin.shapes.count(cell.tile)) continue;
        cell.tile = WaterFillTile();
        cell.sub = 0;
        cell.sand = false;
        flooded.insert(at);
    }
    // Shore fitting measures the final water on these designated floor
    // cells. A footprint without enough of them cannot pass that proof.
    const int requiredFloor = 2*area/3;
    if (flooded.size() < static_cast<size_t>(requiredFloor)) return reject("floor-capacity");
    int coastBudget = 2;
    if (!CloseNativeCoastStyle(dry,basin,coastBudget,&flooded)) {
#if RMG_DEV
        if (MapGenTiming::DetailEnabled()) for (const auto& issue : Check(basin).issues) if (issue.hard)
            DiagLog("PLATEAU-BASIN-FIELD interface center=%d,%d code=%s at=%d,%d tile=%d",cx,cy,
                issue.code.c_str(),issue.x,issue.y,issue.tile);
#endif
        return reject("wet-seam");
    }
    timing.Mark("fit-wet-rim");
    const auto connectedFloor = [&](const Snapshot& trial) {
        const auto labels = LabelWaterSurface(trial,floorLevel);
        int count = 0, component = 0;
        for (const auto at : flooded) {
            const int label = labels[trial.cells.find(at)-trial.cells.begin()];
            if (!label) continue;
            if (component && label != component) return 0;
            component = label;
            ++count;
        }
        return count;
    };
    // Establish the connected floor before shaping its edge. A basin
    // that misses its area quota goes back to the site planner, which may
    // offer a smaller footprint, rather than spending its rim budget here.
    if (connectedFloor(basin) < requiredFloor) return reject("water-floor");
    timing.Mark("prove-water-floor");
    auto prior = Check(context), proof = Check(basin);
    // Large rings can already have complete TMP ports yet run too far in
    // one direction. Break those runs on the fitted wet contour, within
    // this draft, before the basin reaches the road planner.
    const auto retainsFloor = [&](const Snapshot& trial) { return connectedFloor(trial) >= requiredFloor; };
    RefineCliffContours(basin,proof,CliffContourPass::CliffDirection,retainsFloor,false,false);
    const int wet = connectedFloor(basin);
    timing.Mark("refine-wet-rim");
    AuditShoreCoverage(context,prior);
    AuditShoreCoverage(basin,proof);
    AuditCliffDirection(context,prior);
    AuditCliffDirection(basin,proof);
    AuditWaterShoreDirection(context,prior);
    AuditWaterShoreDirection(basin,proof);
    if (!PreservesHardConstraints(context,basin,prior,proof)) {
#if RMG_DEV
        if (MapGenTiming::DetailEnabled()) for (const auto& issue : proof.issues) if (issue.hard)
            DiagLog("PLATEAU-BASIN-FIELD proof center=%d,%d code=%s at=%d,%d tile=%d",cx,cy,
                issue.code.c_str(),issue.x,issue.y,issue.tile);
#endif
        return reject("water-edge");
    }
    if (std::none_of(proof.pieces.begin(),proof.pieces.end(),[&](const Placement& p) {
        return p.complete && p.datum == floorLevel && basin.shapes.at(p.tile).kind == Kind::WaterCliff;
    })) return reject("no-wet-wall");
    const auto access = CheckLocalLandAccess(context,basin,{left,top,right,bottom});
    if (access == LocalLandAccess::Broken) return reject("land-access");
    const bool touchesContact = plateauWaterContactsAssembled_ && std::any_of(rim.begin(),rim.end(),[&](XY at) {
        return IsPlateauWaterContactCell(at.first,at.second);
    });
    if (access == LocalLandAccess::NeedsWholeMap || touchesContact) {
        auto merged = original;
        for (const auto& [at,cell] : basin.cells) merged.cells.at(at) = cell;
        if (access == LocalLandAccess::NeedsWholeMap && !PreservesLandAccess(original,merged)) return reject("land-access");
        if (touchesContact && !WaterLandformsIntact(merged)) return reject("wet-plateau");
    }
    // Keep the full native rim and its immediate support in the plan. Other
    // ponds see these edits in the draft, and the road planner sees the
    // same water, rock and deck elevations before the live terrain is paved.
    for (const auto& [at,cell] : basin.cells) {
        const auto& prior = context.cells.at(at);
        if (!rim.count(at) && std::tie(prior.tile,prior.sub,prior.level,prior.ramp)
            == std::tie(cell.tile,cell.sub,cell.level,cell.ramp)) continue;
        footprint.emplace_back(at,cell);
        auto& planned = original.cells.at(at);
        planned = cell;
        planned.locked = true;
        if (cell.level == floorLevel && IsWetSurface(basin,cell)) plateauPondWater_.insert(at);
    }
    usedWaterCells_ += wet;
    ++generatedBasins_;
    timing.Mark("prove-and-record");
    DiagLog("PLATEAU-BASIN-FIELD center=%d,%d top=%d request=%d wet=%d",cx,cy,topLevel,area,wet);
    return true;
}

void RandomMapGenerator::PublishPlannedPlateauBasins()
{
    if (plannedPlateauBasinEdits_.empty()) return;
    if (decorativeTerrain_.empty()) decorativeTerrain_.resize(GetWorkCellCount());
    for (const auto& [at,cell] : plannedPlateauBasinEdits_) {
        const auto [x,y] = at;
        auto* live = GetCellAt(x,y);
        if (live->IsoTileTypeIndex == cell.tile && live->Height == cell.sub && live->Level == cell.level
            && live->SlopeIndex == cell.ramp) continue;
        live->IsoTileTypeIndex = cell.tile;
        live->Height = static_cast<uint8_t>(cell.sub);
        live->Level = cell.level;
        live->SlopeIndex = cell.ramp;
        decorativeTerrain_[x+y*size_.workSide] = 2;
        WorkAt(x,y).Byte(69) = 1;
        WorkAt(x,y).data[16] = -1;
    }
}

void RandomMapGenerator::PlacePlateauBasins(PlateauBasinPass pass)
{
    if (shoreTileIndex_ < 0 || !globalOptions_.cliffDensity) return;
    const bool planning = pass == PlateauBasinPass::PlanWater;
    const bool waterAvailable = waterTileIndex_ >= 0 && waterCliffsIndex_ >= 0 && GetWaterAmount() > 0;
    if (planning && !waterAvailable) return;
    const int side = size_.workSide;
    struct Site { XY at; int room, plane; uint32_t rank; };
    std::vector<Site> sites;
    std::vector<int> surfaceArea{0};
    const uint32_t salt = config_.mapRngSeed ^ 0xB45138u;
    for (int height = baseLevel_+4; height <= kMaxTerrainLevel; height += 4) {
        std::vector<int> depth(static_cast<size_t>(side) * side);
        int area = 0;
        CellIterator it;
        it.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while (const auto* cell = it.Next()) {
            const int x = CellX(cell), y = CellY(cell);
            if (cell->Level != height || cell->SlopeIndex || cell->OverlayTypeIndex >= 0
                || (!IsPlaceholderTile(cell) && !IsGreenGroundTile(cell) && !IsClearToSandLatTile(cell)
                    && cell->IsoTileTypeIndex != sandTileIndex_ && cell->IsoTileTypeIndex != roughTileIndex_)
                || protectedLandRouteCells_.count({x,y}) || IsStartClearArea(x,y)
                || (planning && (IsPendingPlateauWaterFootprint(x,y) || IsReservedTerrainCorridor(x,y)))
                || (cell->AltFlags & AltCellFlags_ContainsBuilding) || WorkAt(x,y).Byte(71)) continue;
            depth[x+y*side] = 3*side;
            ++area;
        }
        if (area < 360) continue;
        // Measure separate shelves at their real height. A large shelf
        // should get a candidate before an adjacent shelf is tried again.
        std::vector<int> planes(depth.size());
        std::vector<int> fill;
        for (int cell = side; cell < static_cast<int>(depth.size())-side; ++cell) {
            if (!depth[cell] || planes[cell]) continue;
            const int id = static_cast<int>(surfaceArea.size());
            fill.assign(1,cell);
            planes[cell] = id;
            for (size_t cursor = 0; cursor < fill.size(); ++cursor) {
                const int from = fill[cursor];
                for (int next : {from-1,from+1,from-side,from+side}) {
                    if (next < 0 || next >= static_cast<int>(depth.size()) || !depth[next] || planes[next]) continue;
                    planes[next] = id;
                    fill.push_back(next);
                }
            }
            surfaceArea.push_back(static_cast<int>(fill.size()));
        }
        MeasurePlateauDepth(depth,side,side);
        for (int y = 8; y < side-8; y += 4) for (int x = 8; x < side-8; x += 4) {
            const int room = depth[x+y*side]/3;
            if (room < 9 || !IsWithinUsableArea({static_cast<int16_t>(x),static_cast<int16_t>(y)},true)) continue;
            sites.push_back({{x,y},room,planes[x+y*side],CoordHash(x,y,salt)});
        }
    }
    std::sort(sites.begin(),sites.end(),[&](const Site& a,const Site& b) {
        return std::tuple{a.room,surfaceArea[a.plane],a.rank} > std::tuple{b.room,surfaceArea[b.plane],b.rank};
    });
    if (sites.empty()) return;

    auto pondTerrain = waterAvailable ? CaptureTerrainConnections() : Snapshot{};
    std::vector<int> massif;
    int massifCount = 0;
    const auto index = [side](XY at) { return at.first+side*at.second; };
    if (waterAvailable) {
        if (planning) for (const auto& contact : plateauWaterContacts_) for (const auto& edit : contact.edits) {
            // An inland pond can use the surrounding raw shelf. Its local
            // shore solver may not change an already designed wet bank.
            const auto cell = pondTerrain.cells.find(edit.at);
            if (cell != pondTerrain.cells.end()) cell->second.locked = true;
        }
        massif.resize(static_cast<size_t>(side)*side);
        // Label the raised land before trying any depressions. Reservations and
        // inner cliffs can split the room survey into multiple shelves while
        // still belonging to the same highland and sharing one pond allowance.
        for (const auto& [at,cell] : pondTerrain.cells)
            if (cell.level >= baseLevel_+4 && !IsWetSurface(pondTerrain,cell) && InsideLocalSize(pondTerrain,at,cell))
                massif[index(at)] = -1;
        std::vector<XY> pending;
        for (const auto& [at,cell] : pondTerrain.cells) {
            if (massif[index(at)] != -1) continue;
            ++massifCount;
            pending.assign(1,at);
            massif[index(at)] = massifCount;
            for (size_t i = 0; i < pending.size(); ++i) {
                const auto [x,y] = pending[i];
                for (const auto [dx,dy] : std::array<XY,4>{{{1,0},{0,1},{-1,0},{0,-1}}}) {
                    const XY next{x+dx,y+dy};
                    if (next.first < 0 || next.first >= side || next.second < 0 || next.second >= side) continue;
                    auto& label = massif[index(next)];
                    if (label != -1) continue;
                    label = massifCount;
                    pending.push_back(next);
                }
            }
        }
    }
    const int limit = size_.VisibleCellCount() >= 24000 ? 2 : 1;
    std::vector<XY> occupied;
    TerrainCells::Entries footprint;
    const auto place = [&](BasinVariant variant,int quota,int attempts) {
        const bool water = variant == BasinVariant::Wet;
        auto candidates = sites;
        if (!water) std::sort(candidates.begin(),candidates.end(),[](const Site& a,const Site& b) {
            return std::pair{(std::min)(a.room,18),a.rank} > std::pair{(std::min)(b.room,18),b.rank};
        });
        std::vector<XY> surveyed;
        std::vector<int> perPlane(surfaceArea.size());
        std::vector<uint8_t> pondPlaced(massifCount+1);
        if (water && !planning) {
            // The recorded water floor can be several subtiles from the
            // dry side of a native cliff. Include its rim when finding the
            // host massif so a structural pond uses the same allowance.
            for (const auto& [x,y] : plateauPondWater_)
                for (int dy = -3; dy <= 3; ++dy) for (int dx = -3; dx <= 3; ++dx) {
                    if (x+dx < 0 || x+dx >= side || y+dy < 0 || y+dy >= side) continue;
                    const int group = massif[index({x+dx,y+dy})];
                    if (group) pondPlaced[group] = 1;
                }
        }
        const int existing = static_cast<int>(std::count(pondPlaced.begin(),pondPlaced.end(),uint8_t{1}));
        bool resurveyPondTerrain = false;
        int accepted = 0;
        for (const int round : {0,1,2}) for (const auto& site : candidates) {
            if (accepted+existing >= quota || static_cast<int>(surveyed.size()) == attempts) break;
            if (water ? perPlane[site.plane] > round : round || site.room < 10) continue;
            const int group = water ? massif[index(site.at)] : 0;
            if (water && (!group || pondPlaced[group])) continue;
            const auto [x,y] = site.at;
            if (std::any_of(surveyed.begin(),surveyed.end(),[&](XY other) {
                return std::abs(x-other.first)+std::abs(y-other.second) < 12;
            }) || std::any_of(occupied.begin(),occupied.end(),[&](XY other) {
                return (std::max)(std::abs(x-other.first),std::abs(y-other.second)) < 28;
            })) continue;
            const int radius = site.room-2;
            const int room = (std::max)(52,radius*radius*3/2);
            const int capacity = (std::min)(room,(std::max)(52,surfaceArea[site.plane]/4));
            const int target = water ? capacity*(72+static_cast<int>((site.rank>>8)%29))/100
                : 52+static_cast<int>(site.rank%std::clamp(4*(site.room-8),8,52));
            if (planning && target < 96) continue;
            ++perPlane[site.plane];
            surveyed.push_back(site.at);
            const auto alternate = CoordHash(x,y,site.rank ^ 0xE0F74u);
            bool fitted = false;
            if (water && target >= 96) {
                if (std::exchange(resurveyPondTerrain,false)) pondTerrain = CaptureTerrainConnections();
                fitted = PlanWetPlateauBasin(pondTerrain,site.at,site.room,target,site.rank,footprint)
                    || (target >= 180 && PlanWetPlateauBasin(pondTerrain,site.at,site.room,2*target/3,alternate,footprint));
                if (fitted && !planning) {
                    // Some combined shelves only have usable room once the
                    // wet and dry walls meet. Finish that same basin plan on
                    // the available shelf before its road and bridge survey.
                    plannedPlateauBasinEdits_.Assign(std::exchange(footprint,{}));
                    PublishPlannedPlateauBasins();
                    plannedPlateauBasinEdits_.clear();
                }
            }
            if (!fitted && !planning) {
                // Compact decoration fits the remaining shelf, with the
                // same native pieces and a separate small-pond fallback.
                const int compact = water ? (std::min)(target,116) : target;
                fitted = GrowConnectedMicro(x,y,1,site.rank,compact,false,nullptr,false,nullptr,variant)
                    || (water && target >= 100 && GrowConnectedMicro(x,y,1,alternate,(std::min)(92,2*compact/3),
                        false,nullptr,false,nullptr,variant));
                resurveyPondTerrain |= water && fitted;
            }
            if (!fitted) continue;
            if (water) pondPlaced[group] = 1;
            occupied.push_back(site.at);
            ++accepted;
        }
        if (!surveyed.empty()) DiagLog("PLATEAU-BASINS type=%s sites=%zu surveyed=%zu accepted=%d",
            variant == BasinVariant::Wet ? "wet" : "dry",sites.size(),surveyed.size(),accepted);
        return accepted;
    };
    // A dry fit used to take a slot while wet candidates were still
    // available. Water pits get their own area draw and twice the slots.
    if (waterAvailable) place(BasinVariant::Wet,2*limit+1,8*limit);
    if (planning) plannedPlateauBasinEdits_.Assign(std::move(footprint));
    else place(BasinVariant::Dry,plateauPondWater_.empty() ? limit : 1,8);
}

bool RandomMapGenerator::PlaceDecorativeTerrain(int x, int y, int kind, uint32_t seed, int minimumLand, bool requireNarrow,
                                                 DecorativeTerrainSearch* cache, bool playableLakeIsland)
{
    // Count only committed small highlands. Both decoration passes share
    // this allowance, so a late retry cannot exceed the map-wide ratio.
    if (kind == 1 && decorativePits_ >= decorativeHighlands_ / 3) return false;
    if (kind == 1 && decorativePits_ == 0) decorativePitOutlines_.clear();
    const auto* center=GetCellAt(x,y);
    if(!center || kind<0 || kind>2 || (kind==2?!IsWaterTile(center):IsWaterTile(center)))return false;
    // Reject occupied centers before trying different connected contours.
    if(IsRampArtCell(center) || center->SlopeIndex || center->OverlayTypeIndex>=0
        || IsStartClearArea(x,y) || (center->AltFlags&AltCellFlags_ContainsBuilding))return false;
    if(!decorativeTerrain_.empty() && decorativeTerrain_[x+size_.workSide*y])return false;
    const auto fitsGround = [&](const MapCell* c) {
        return c && c->Level == center->Level && !c->SlopeIndex && !IsRampArtCell(c) && !IsCliffFamilyTile(c)
            && !IsShoreTile(c) && (kind == 2 ? IsWaterTile(c) : !IsWaterTile(c));
    };
    for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
        const auto* c=GetCellAt(x+dx,y+dy);
        if(!fitsGround(c) || c->OverlayTypeIndex>=0)return false;
        if(kind==2 && (c->IsoTileTypeIndex==waterTileIndex_+6 || c->IsoTileTypeIndex==waterTileIndex_+7
            || c->IsoTileTypeIndex==waterTileIndex_+13))return false;
    }
    if(kind==2 && !decorativeTerrain_.empty())for(int yy=-34;yy<=34;++yy)for(int xx=-34;xx<=34;++xx) {
        if(xx*xx+yy*yy>1156 || !GetCellAt(x+xx,y+yy))continue;
        if((decorativeTerrain_[x+xx+size_.workSide*(y+yy)]&3)==3)return false;
    }
    const int radius=2;
    for(int dy=-radius;dy<=radius;++dy)for(int dx=-radius;dx<=radius;++dx) {
        if (std::abs(dx) < radius && std::abs(dy) < radius) continue;
        const auto*c=GetCellAt(x+dx,y+dy);
        if(!fitsGround(c) || c->OverlayTypeIndex>=0)return false;
    }
    for(const auto&obj:terrainObjects_)
        if(std::abs(obj.coords.X-x)<=radius+1 && std::abs(obj.coords.Y-y)<=radius+1)return false;
    // Candidate position selects the order of a varied, map-local pool.
    // Each shape still has to fit the live terrain and pass its audit.
    constexpr unsigned contourVariants = 32;
    for (int attempt = 0; attempt < 8; ++attempt) {
        const unsigned variant = (seed + 13u * attempt) % contourVariants;
        const bool sharedVariant = cache && (kind != 1 || attempt < 6);
        const auto contourSeed = sharedVariant ? CoordHash(variant, kind, config_.mapRngSeed ^ 0xDEC07u)
                                       : CoordHash(attempt, kind, seed);
        if (GrowConnectedMicro(x, y, kind, contourSeed, minimumLand, requireNarrow, cache, playableLakeIsland)) return true;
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
        MapGenContours::VaryCells(contour,seed^0xBA7u,config_.CliffWave());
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
        ok = PreservesDecorationRoutes(before, after, protectedLandRouteCells_,
            {left, top, left+width-1, top+height-1})
            && MapGenConnections::PreservesHardConstraints(before,after,MapGenConnections::Check(before),MapGenConnections::Check(after));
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

int RandomMapGenerator::DecorativeLandformQuota() const
{
    return (std::max)(2, size_.mapWidth*size_.mapHeight/2400);
}

MapGenConnections::Issue RandomMapGenerator::AddDecorativeTerrain()
{
    if (!cellSlots_ || !workCells_) return {};
    const bool inlandCliffs = config_.landType == RmLandType::Inland && globalOptions_.cliffDensity > 0;
    const bool alreadyDecorated = std::any_of(decorativeTerrain_.begin(),decorativeTerrain_.end(),
        [](uint8_t v) { return (v & 3) != 0; });
    if (!inlandCliffs && alreadyDecorated) return {};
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
    if (!islandArt && (!globalOptions_.cliffDensity || !cliffArt)) return {};
    MapGenTiming::Steps timing("decorations");
    DecorativeTerrainSearch contours;
    struct Candidate { int x, y; uint32_t rank; int clearance=0; };
    std::vector<Candidate> candidates;
    const uint32_t salt = CoordHash(static_cast<int>(config_.mapRngSeed), globalOptions_.seed04C, 0xDEC07u);
    CellIterator it;
    int dryLand = 0;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* c = it.Next())
    {
        const int x = CellX(c), y = CellY(c);
        if (inlandCliffs && cliffArt && IsWithinUsableArea({static_cast<int16_t>(x),static_cast<int16_t>(y)},true)
            && !IsWaterTile(c) && !IsShoreTile(c) && !IsStartClearArea(x,y)) ++dryLand;
        const auto* a=IsWaterTile(c)?TileCellAttrAt(c->IsoTileTypeIndex,0):nullptr;
        if (((x % 2) == 0 && (y % 2) == 0) || (a && a->cellsInX==1 && a->cellsInY==1))
            candidates.push_back({x, y, CoordHash(x, y, salt)});
    }
    const int target = DecorativeLandformQuota();
    // Budget raised ornaments from the remaining dry land. Native rim
    // recipes stay the same size, and an existing ornament counts toward
    // the second pass's target without suppressing the rest of the map.
    constexpr int ornamentSiteArea = 2650;
    const int additionalOrnaments = (std::max)(0, (std::min)(dryLand / ornamentSiteArea - target,
        (dryLand - 17000) / ornamentSiteArea));
    const int cliffTarget = target + additionalOrnaments;
    if (cliffTarget == target && alreadyDecorated) return {};
    if (decorativeHighlands_ < cliffTarget || decorativePits_ < decorativeHighlands_ / 3)
        std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) { return a.rank < b.rank; });
    timing.Mark("rank-sites");
    const int microIslandQuota = (std::max)(0, target - static_cast<int>(playableLakeIslands_.size())) / 2;
    if (islandArt && !UsesIslandWaterLayout(config_.landType)) PlaceNativeIslands(microIslandQuota-decorativeIslands_, false);
    timing.Mark("island-tries");
    if (!globalOptions_.cliffDensity || !cliffArt) return {};

    // The dry ornaments cannot repair a missing bank or waterfall chain.
    // Check that prerequisite once, after the last edit to open water,
    // before probing every candidate against the same broken witness.
    if (plateauWaterContactsAssembled_ || riverFallWitness_.low >= 0) {
        contours.terrain = CaptureTerrainConnections();
        XY broken{};
        if (plateauWaterContactsAssembled_ && !CheckPlateauWaterContacts(contours.terrain,
            plateauWaterContacts_, nullptr, &broken, &contours.waterAudit, &contours.wetComponents))
            return {"plateau_water_contact", broken.first, broken.second};
        if (!RiverFallChainIntact(contours.terrain))
            return {"river_fall_chain", riverFallWitness_.upper.x, riverFallWitness_.upper.y};
    }
    // Existing plateau shoulders receive the reserved nested quota first.
    // Complete native footprints still decide whether a small rim can fit;
    // the broad centre remains a fallback rather than the default target.
    std::set<std::pair<int,int>> objects;
    for(const auto& object:terrainObjects_)objects.emplace(object.coords.X,object.coords.Y);
    const auto interiorCandidates=[&](bool plateauOnly, bool lakeOnly = false) {
        std::vector<Candidate> result;
        for(auto c:candidates) {
            if (lakeOnly && !offshoreIslandFloors_.count({c.x, c.y})) continue;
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
        std::sort(result.begin(),result.end(),[plateauOnly, lakeOnly](const Candidate& a,const Candidate& b) {
            if (lakeOnly && a.clearance != b.clearance) return a.clearance > b.clearance;
            const int ar=plateauOnly && a.clearance<=5?0:1;
            const int br=plateauOnly && b.clearance<=5?0:1;
            if(ar!=br)return ar<br;
            return a.rank<b.rank;
        });
        return result;
    };
    if (!playableLakeIslands_.empty() && decorativeHighlands_ < cliffTarget) {
        // A few hundred lake-floor cells would rarely win a mainland-wide
        // draw. Give a roomy floor one native cliff from the same quota.
        std::map<int, int> attempts;
        std::set<int> raisedIslands;
        for (const auto& [at, id] : offshoreIslandFloors_)
            if ((decorativeTerrain_[at.first + size_.workSide * at.second] & 3) == 1) raisedIslands.insert(id);
        for (const auto& c : interiorCandidates(false, true)) {
            if (c.clearance < 3 || decorativeHighlands_ >= cliffTarget) break;
            const int id = offshoreIslandFloors_.at({c.x, c.y});
            if (!playableLakeIslands_.count(id) || raisedIslands.count(id) || attempts[id]++ >= 6) continue;
            if (PlaceDecorativeTerrain(c.x, c.y, 0, c.rank, 4, false, &contours)) raisedIslands.insert(id);
        }
    }
    // Give existing plateaus the first choice of raised decorations. The
    // second pass can also use the lowland. Failed sites are retried only
    // after a placement has changed the surrounding terrain.
    std::set<std::pair<int, int>> rejectedSites;
    for (bool plateauOnly : {true, false}) {
        const int limit = plateauOnly ? (cliffTarget + 1) / 2 : cliffTarget;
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
            if (GetCellAt(c.x, c.y)->Level < baseLevel_ + 4) continue;
            PlaceDecorativeTerrain(c.x, c.y, 1, c.rank, 4, false, &contours);
            if (decorativePits_ >= pitLimit) break;
        }
    }
    DiagLog("DECOR raised=%d target=%d pits=%d dry=%d", decorativeHighlands_, cliffTarget, decorativePits_, dryLand);
    timing.Mark("cliff-and-pit-tries");
    return {};
}

void RandomMapGenerator::DressDecorativeTerrain(const std::set<MapGenConnections::XY>& reserved)
{
    if (decorativeTerrain_.empty())
        return;
    const int surfaceDensity = MapGenControls::Percent(config_.surfaceDensity);

    const auto rockOverlays = GroundRockOverlays();
    const int side=size_.workSide;
    const auto catalogue = CaptureTerrainCatalogue();
    std::vector<uint8_t> seen(decorativeTerrain_.size(),0);
    const auto eligible=[&](int x,int y)->bool {
        const auto* c=GetCellAt(x,y);
        if(!c || c->SlopeIndex || c->OverlayTypeIndex>=0 || IsWaterTile(c) || IsCliffFamilyTile(c)
            || IsStartClearArea(x,y) || (c->AltFlags&AltCellFlags_ContainsBuilding))return false;
        // A former basin floor can now be part of a road or the dry toe
        // that seals a shoreline. Use the final surface reservations here
        // for ground art as well as for trees and rocks.
        if (reserved.count({x,y}) || catalogue.roadShapes.count(c->IsoTileTypeIndex)
            || catalogue.shapes.count(c->IsoTileTypeIndex)) return false;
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
        if(kind!=3 && surfaceDensity > 0) {
            const int ground = GroundDecorationTile(salt);
            if(TileCellHasFrame(ground,0)) {
                int dressedCells=0;
                for(int i:floor) {
                    auto* c=GetCellAt(i%side,i/side);
                    if(!eligible(i%side,i/side) || IsShoreTile(c))continue;
                    if(CoordHash(i%side,i/side,salt^0x6A4Du)%100 >= 4u * surfaceDensity / 5)continue;
                    c->IsoTileTypeIndex=ground;c->Height=0;
                    if(++dressedCells>=(std::max)(2,static_cast<int>(floor.size())/3))break;
                }
            }
        }
        const int wanted=(std::min)(4,(std::max)(1,static_cast<int>(floor.size())/5));
        int placed=0;
        for(int i:floor) {
            const int xx=i%side,yy=i/side;
            if (!eligible(xx, yy) || IsHighBridgeObjectClearance(xx, yy)) continue;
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
                const int noise = TerrainWaveNoise(x, y, 18, salt,config_.CliffWaveProfile()) + TerrainWaveNoise(x, y, 37, salt ^ 0x72Bu,config_.CliffWaveProfile()) / 2;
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
    int placed = 0;
    for (const auto& a : anchors)
    {
        const int x = CellX(a.c), y = CellY(a.c);
        const int id = workCells_[x + side * y].data[14];
        MapRegion* owner = id < 0 ? nullptr : FindRegionById(id);
        const int preferred = 8+2*static_cast<int>((a.rank>>12)%3);
        bool fitted = false;
        for (int span = preferred; span >= 8 && !fitted; span -= 2)
            fitted = FitCliffRampAt(owner,a.c,a.target,span);
        if (fitted) ++placed;
    }
    DiagLog("RIVERBANK ramps=%d candidates=%zu", placed, anchors.size());
    return placed;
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
void RandomMapGenerator::PlaceCliffRamps()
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
                // Score the existing boundary before trying actual art.
                // A full rollback preview at every boundary cell repeated
                // the complete slope fit before the spacing filter could act.
                if (owner && RampPlacementAllowed(x,y,owner->id,owner->level))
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
        if (!RampPlacementAllowed(x,y,owner->id,owner->level)) continue;
        const int preferred = 8 + 2 * static_cast<int>((candidate.rank >> 12) % 3);
        for (int span = preferred; span >= 8; span -= 2)
        {
            if (!FitCliffRampAt(owner, cell, -1, span)) continue;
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
            DiagLog("RAMP-PLACED region=%d anchor=(%d,%d) surveyed-span=%d", candidate.region, x, y, span);
            break;
        }
    }

    if (made > 0)
        DiagLog("CLIFF-RAMPS made=%d", made);
}

void RandomMapGenerator::PlaceLongCliffRoutes()
{
    if (!config_.connectivity || !config_.slopeDensity || !cellSlots_ || !workCells_) return;
    const int side=size_.workSide;
    const auto index=[&](int x,int y) {return x+side*y;};
    const auto editable=[&](const MapCell* cell) {
        return cell && !cell->SlopeIndex && cell->OverlayTypeIndex<0
            && !IsWaterTile(cell) && IsPlaceholderTile(cell) && !IsRampArtCell(cell)
            && !IsPendingPlateauWaterPathBlocked(CellX(cell),CellY(cell));
    };
    int highest=baseLevel_;
    CellIterator cells;
    cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (const auto* cell=cells.Next()) highest=(std::max)(highest,static_cast<int>(cell->Level));
    if (highest<baseLevel_+8) return;

    using XY=MapGenConnections::XY;
    struct Anchor {
        int x,y,dx,dy;
        int owner,lower,level;
        uint32_t rank;
        XY Top() const {return {x-2*dx,y-2*dy};}
        XY Foot() const {return {x+6*dx,y+6*dy};}
    };
    struct Surface {int level;std::vector<MapCell*> cells;std::vector<Anchor> exits;int steps=0;};
    std::vector<int> surfaceOf(static_cast<size_t>(side)*side,-1);
    std::vector<Surface> surfaces;
    cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while (auto* first=cells.Next()) {
        const int pos=index(CellX(first),CellY(first));
        if (surfaceOf[pos]>=0 || !editable(first) || (first->Level-baseLevel_)%4) continue;
        const int id=static_cast<int>(surfaces.size());
        auto& region=surfaces.emplace_back(Surface{first->Level,{first}});
        surfaceOf[pos]=id;
        for (size_t i=0;i<region.cells.size();++i) {
            const auto* here=region.cells[i];
            for (int d=0;d<8;d+=2) {
                const int x=CellX(here)+kDirX[d],y=CellY(here)+kDirY[d];
                auto* next=GetCellAt(x,y);
                if (!next || next->Level!=region.level || surfaceOf[index(x,y)]>=0 || !editable(next)) continue;
                surfaceOf[index(x,y)]=id;
                region.cells.push_back(next);
            }
        }
    }
    const auto seed=CoordHash(config_.mapRngSeed,globalOptions_.seed04C,0x4C6A1u);
    std::vector<int> byLevel(surfaces.size());
    std::iota(byLevel.begin(),byLevel.end(),0);
    std::stable_sort(byLevel.begin(),byLevel.end(),[&](int a,int b) {return surfaces[a].level<surfaces[b].level;});
    std::unordered_map<int,MapRegion*> owners;
    for (auto* region : regions_) if (region) owners.emplace(region->id,region);
    // This acyclic graph describes the actual free approaches. Each edge
    // descends one native four-level grade. The route as a whole may use
    // all of the supported elevation range.
    for (int id : byLevel) {
        auto& surface=surfaces[id];
        if (surface.level<=baseLevel_) continue;
        for (const auto* cell : surface.cells) {
            const int x=CellX(cell),y=CellY(cell),ownerId=WorkAt(x,y).data[14];
            const auto owner=owners.find(ownerId);
            if (owner==owners.end() || owner->second->level!=surface.level) continue;
            for (int d=0;d<8;d+=2) {
                const int dx=kDirX[d],dy=kDirY[d];
                const auto* foot=GetCellAt(x+dx,y+dy);
                if (!foot || foot->Level+4!=surface.level) continue;
                const int lower=surfaceOf[index(x+dx,y+dy)];
                const int lowId=WorkAt(x+dx,y+dy).data[14];
                if (lower<0 || lowId<0) continue;
                if (!RampPlacementAllowed(x,y,ownerId,surface.level)) continue;
                if (!RampCorridorFits(x,y,dx,dy,4,surface.level,ownerId,lowId,true)) {
                    const auto* top=GetCellAt(x-2*dx,y-2*dy);
                    const auto* landing=GetCellAt(x+6*dx,y+6*dy);
                    if (!editable(top) || !editable(landing) || top->Level!=surface.level
                        || landing->Level!=foot->Level) continue;
                    bool clear=true;
                    if (RampMask({static_cast<int16_t>(x),static_cast<int16_t>(y)},clear,lowId,.5f)==255 || !clear)
                        continue;
                }
                surface.steps=(std::max)(surface.steps,surfaces[lower].steps+1);
                surface.exits.push_back({x,y,dx,dy,ownerId,lower,surface.level,CoordHash(x,y,seed^d)});
            }
        }
        std::sort(surface.exits.begin(),surface.exits.end(),[](const Anchor& a,const Anchor& b) {return a.rank<b.rank;});
    }

    // Verify each intervening landing on the live heightfield *after* both
    // builders run. Same-height raw cells that will become a cliff face
    // cannot be used to prove the connection.
    std::vector<int> parent(surfaceOf.size(),-1);
    std::vector<int> queue;
    const auto linksGrade=[&](const Anchor& anchor) {
        const auto from=anchor.Top(), to=anchor.Foot();
        const auto* start=GetCellAt(from.first,from.second);
        const auto* end=GetCellAt(to.first,to.second);
        if (!editable(start) || !editable(end) || start->Level!=anchor.level || end->Level!=anchor.level-4)
            return false;
        // Follow the actual native slope faces within the proposed grade.
        // A curved or staggered assembly can join the same two landings.
        constexpr int radius=kRampTrialRadius, width=2*radius+1;
        std::array<uint8_t,width*width> visited{};
        const auto localIndex=[&](int x,int y) {return x-anchor.x+radius+width*(y-anchor.y+radius);};
        std::vector<const MapCell*> pending{start};
        visited[localIndex(from.first,from.second)]=1;
        for (size_t i=0;i<pending.size();++i) {
            const auto* cell=pending[i];
            if (cell==end) return true;
            for (int d=0;d<8;d+=2) {
                const int x=CellX(cell)+kDirX[d],y=CellY(cell)+kDirY[d];
                if (std::abs(x-anchor.x)>radius || std::abs(y-anchor.y)>radius) continue;
                auto& seen=visited[localIndex(x,y)];
                if (seen) continue;
                const auto* next=GetCellAt(x,y);
                if (!next || next->Level<anchor.level-4 || next->Level>anchor.level
                    || !BridgeGroundLinked(cell,next)) continue;
                seen=1;
                pending.push_back(next);
            }
        }
        return false;
    };
    const auto connect=[&](XY start,XY end,int level,std::vector<XY>& landings) {
        const auto stable=[&](int x,int y) {
            const auto* cell=GetCellAt(x,y);
            if (!editable(cell) || cell->Level!=level) return false;
            for (int d=0;d<8;d+=2) {
                const auto* high=GetCellAt(x+kDirX[d],y+kDirY[d]);
                if (high && high->Level>=level+4) return false;
            }
            return true;
        };
        if (!stable(start.first,start.second) || !stable(end.first,end.second)) return false;
        const int from=index(start.first,start.second),to=index(end.first,end.second);
        parent[from]=from;
        queue.assign(1,from);
        for (size_t i=0;i<queue.size() && parent[to]<0;++i) {
            const int at=queue[i],x=at%side,y=at/side;
            for (int d=0;d<8;d+=2) {
                const int xx=x+kDirX[d],yy=y+kDirY[d];
                if (!stable(xx,yy) || parent[index(xx,yy)]>=0) continue;
                parent[index(xx,yy)]=at;
                queue.push_back(index(xx,yy));
            }
        }
        const bool joined=parent[to]>=0;
        if (joined) for (int at=to;;at=parent[at]) {
            landings.emplace_back(at%side,at/side);
            if (at==from) break;
        }
        for (int at : queue) parent[at]=-1;
        return joined;
    };

    const double density=MapGenControls::Percent(config_.slopeDensity)/100.;
    std::vector<uint8_t> used(surfaces.size());
    for (auto it=byLevel.rbegin();it!=byLevel.rend();++it) {
        const int root=*it;
        const auto& surface=surfaces[root];
        if (used[root] || surface.steps<2) continue;
        const auto* first=surface.cells.front();
        const double roll=CoordHash(CellX(first),CellY(first),seed^0x350D1u)/4294967296.;
        int steps=surface.steps;
        while (steps>=2 && roll>=std::pow(density,steps)) --steps;
        if (steps<2) continue;
        const auto firstTransaction=rampTransactions_.size(),firstRamp=placedRamps_.size();
        const auto firstReservations=frozenTerrainReservations_;
        const auto savedRng=rng_;
        const auto savedPreview=foundationPreview_;
        const int savedSelection=currentBuildingType_;
        std::vector<XY> landings;
        std::vector<int> crossed;
        std::vector<const Anchor*> committed;
        const auto undo=[&](size_t transaction,size_t ramp, const auto& reservations) {
            for (size_t i=rampTransactions_.size();i-->transaction;) for (const auto& saved : rampTransactions_[i].before) {
                const int x=CellX(&saved.cell),y=CellY(&saved.cell);
                *GetCellAt(x,y)=saved.cell;
                WorkAt(x,y)=saved.work;
            }
            rampTransactions_.resize(transaction);
            placedRamps_.resize(ramp);
            frozenTerrainReservations_=reservations;
            rng_=savedRng;foundationPreview_=savedPreview;currentBuildingType_=savedSelection;
        };
        const auto descend=[&](auto&& self,int id,int left,const Anchor* preceding)->bool {
            if (!left) return true;
            if (used[id]) return false;
            std::vector<const Anchor*> options;
            for (const auto& anchor : surfaces[id].exits)
                if (surfaces[anchor.lower].steps>=left-1) options.push_back(&anchor);
            if (preceding) {
                const auto from=preceding->Foot();
                std::stable_sort(options.begin(),options.end(),[&](const Anchor* a,const Anchor* b) {
                    const auto gap=[&](const Anchor* p) {const auto to=p->Top();return std::abs(from.first-to.first)+std::abs(from.second-to.second);};
                    return gap(a)<gap(b);
                });
            }
            // Nearby anchors often use the same write rectangle. Attempt
            // separate approaches before trying repeated nearby origins.
            std::set<std::tuple<int,int,int,int>> tried;
            for (const auto* anchor : options) {
                if (!tried.emplace(anchor->x/4,anchor->y/4,anchor->dx,anchor->dy).second) continue;
                if (tried.size()>8) break;
                const auto tx=rampTransactions_.size(),rp=placedRamps_.size(),landing=landings.size();
                const auto reservations=frozenTerrainReservations_;
                auto* owner=owners.at(anchor->owner);
                const CellStruct down{static_cast<int16_t>(anchor->dx),static_cast<int16_t>(anchor->dy)};
                if (!FitCliffRampAt(owner,GetCellAt(anchor->x,anchor->y),-1,8,down,
                    [&] { return linksGrade(*anchor); })) continue;
                if ((!preceding || connect(preceding->Foot(),anchor->Top(),anchor->level,landings))
                    && self(self,anchor->lower,left-1,anchor)) {
                    crossed.push_back(id);
                    committed.push_back(anchor);
                    return true;
                }
                landings.resize(landing);
                undo(tx,rp,reservations);
            }
            return false;
        };
        if (!descend(descend,root,steps,nullptr)) continue;
        // The last builder can touch a previous landing. Re-prove against
        // the complete sequence before publishing its combined journal.
        landings.clear();
        bool linked=true;
        for (size_t i=1;i<committed.size() && linked;++i)
            linked=connect(committed[i]->Foot(),committed[i-1]->Top(),committed[i-1]->level,landings);
        if (!linked) {undo(firstTransaction,firstRamp,firstReservations);continue;}
        auto& route=rampTransactions_[firstTransaction];
        std::set<XY> saved;
        for (const auto& old : route.before) saved.emplace(CellX(&old.cell),CellY(&old.cell));
        for (size_t i=firstTransaction+1;i<rampTransactions_.size();++i) {
            for (const auto& old : rampTransactions_[i].before)
                if (saved.emplace(CellX(&old.cell),CellY(&old.cell)).second) route.before.push_back(old);
            const auto& banks=rampTransactions_[i].bankCells;
            route.bankCells.insert(route.bankCells.end(),banks.begin(),banks.end());
        }
        route.linked.assign(placedRamps_.begin()+firstRamp+1,placedRamps_.end());
        route.landings=std::move(landings);
        rampTransactions_.resize(firstTransaction+1);
        for (int id : crossed) used[id]=1;
        DiagLog("RAMP-LONG at=%d,%d top=%d drop=%d landings=%zu",route.x,route.y,route.level,steps*4,route.landings.size());
    }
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
            if (owner != nullptr && FitCliffRampAt(owner, a.high, a.lowId))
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
    const bool startsOnly = config_.connectivity < 50;
    if (startsOnly && std::none_of(startingPoints_.begin(), startingPoints_.end(), [&](const auto& start) {
        const auto* cell = GetCellAt(start.coords.X, start.coords.Y);
        return cell && cell->Level >= baseLevel_ + 4;
    })) return;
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
            && IsWithinUsableArea({static_cast<int16_t>(CellX(c)), static_cast<int16_t>(CellY(c))}, true)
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
        const auto collect = [&](MapCell* cell) {
            if (!cell) return;
            const int x = CellX(cell), y = CellY(cell);
            const size_t idx = static_cast<size_t>(y) * stride
                             + static_cast<size_t>(x);
            if (reachable[idx] || givenUp[idx] || seen[idx] || !passable(cell) || cell->SlopeIndex != 0) return;
            if (slopeSetPiecesIndex_ >= 0
                && cell->IsoTileTypeIndex >= slopeSetPiecesIndex_
                && cell->IsoTileTypeIndex < slopeSetPiecesIndex_ + 10)
                return;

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
            if (!startsOnly && config_.connectivity < 100 && component.size() < 64) return;
            pockets.push_back(std::move(component));
        };
        if (startsOnly) {
            // Optional links still follow the density setting. A player on
            // a high shelf always gets its existing rim surveyed for an exit.
            for (const auto& start : startingPoints_) {
                auto* cell = GetCellAt(start.coords.X, start.coords.Y);
                if (cell && cell->Level >= baseLevel_ + 4) collect(cell);
            }
        } else {
            while (auto* cell = it.Next()) collect(cell);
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
                    if (!FitCliffRampAt(owner, cell, -1, span))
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
                        if (FitCliffRampAt(highOwner, high, mark, span))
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
    if (MapGenTiming::DetailEnabled() && !plateauWaterContacts_.empty())
        PlateauWaterContactsIntact(scene,"final");
    MapGenConnections::AuditBridgeRepairHuts(scene, connections);
    MapGenConnections::AuditShoreCoverage(scene, connections);
    MapGenConnections::AuditWaterShoreDirection(scene, connections);
    MapGenConnections::AuditCliffDirection(scene,connections);
    MapGenConnections::AuditCliffRampSpacing(scene,connections);
    AuditFrozenHighwayPaving(scene,connections.issues);
    const bool wholeHighways = config_.highwayDensity > 0 && !config_.editorSelection[0];
    if (wholeHighways) {
        auto spacing = MapGenConnections::HighwaySpacingIssue(scene);
        if (!spacing.code.empty()) connections.issues.push_back(std::move(spacing));
#if RMG_DEV
        const auto networks = MapGenConnections::HighwayNetworks(scene);
        size_t paved = 0;
        for (const auto& network : networks) paved += network.size();
        DiagLog("HIGHWAY-NETWORK components=%zu centerline=%zu largest=%zu",
            networks.size(),paved,networks.empty() ? 0 : networks.front().size());
#endif
    }
    const bool requiredCore = RequiresCoreHighway();
    if (requiredCore || PrefersIslandHighwaySplit()) {
        const auto division = MapGenConnections::FindBalancedHighway(scene,NeedsHighwayCliffCrossing());
        if (requiredCore && !division.Balanced())
            connections.issues.push_back({"highway_core_missing",0,0,-1,-1,30,0,-1,false});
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
