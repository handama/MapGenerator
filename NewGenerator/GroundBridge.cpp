#include "GroundBridge.h"
#include "../MapGenerator/MapGenConnectionAudit.h"
#include "ContourSolver.h"
#include "TerrainRules/RampGeometry.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/BoundaryWindows.h"
#include "../MapGenerator/MapGenHillSurface.h"

#include <algorithm>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
namespace Art=MapGenBridgeTiles;

int RowType(const BridgeSpan& span,int station)
{
    if (span.elevated) return Art::HighOverlay(span.AlongX(),span.paved);
    // The open end is still deck, never a landing. Keep the world
    // coordinate of every row for the repeating native overlay pattern.
    const int start=span.AlongX() ? span.first.x : span.first.y;
    const int left=span.Open(0);
    return Art::LowOverlay(span.AlongX(),start-left,station+left,span.Length()+left+span.Open(span.Length()),span.paved);
}

std::string Location(Point at)
{
    return "("+std::to_string(at.x)+","+std::to_string(at.y)+")";
}

const MapGenWoodBridges::Head& NativeHead(Point step)
{
    for (const auto& h : MapGenWoodBridges::Heads)
        if (Point{h.dx,h.dy}==step && MapGenWoodBridges::CanonicalSlot(h.slot)==h.slot) return h;
    throw std::logic_error("no native bridge head for the selected axis");
}

const MapGenWoodBridges::Head& NativeHead(const BridgeSpan& span,int row)
{
    return NativeHead(span.At(row ? row-1 : 1)-span.At(row));
}

Point HeadOrigin(Point center,const MapGenWoodBridges::Head& h)
{
    return center-Point{h.entryX+h.dx,h.entryY+h.dy};
}

Point HeadOrigin(const BridgeSpan& span,int row)
{
    return HeadOrigin(span.At(row),NativeHead(span,row));
}

const BridgeHeadShape* HeadShape(const CliffRules& rules,const MapGenWoodBridges::Head& h,bool paved,bool wet)
{
    for (const auto& head : rules.BridgeHeads())
        if (head.paved==paved && MapGenWoodBridges::CanonicalSlot(head.native.slot)==h.slot
            && head.FitsBank(wet)) return &head;
    return nullptr;
}

const BridgeHeadShape* HeadShape(const CliffRules& rules,const BridgeSpan& span,int row)
{
    return HeadShape(rules,NativeHead(span,row),span.paved,span.WetHead(row));
}

RimEdge HeadBank(const BridgeSpan& span,int row)
{
    const auto step=span.At(row ? row-1 : 1)-span.At(row);
    return {span.At(row),int(std::ranges::find(Direction,step)-Direction.begin())};
}

Point PierOrigin(const BridgeSpan& span,int row)
{
    return span.At(row,-2);
}

// A free terminal supplies a boundary, never an artificial second bank.
// A bend or another surface level between the bank and the edge invalidates it.
bool ExtendToEdge(BridgeSpan& span,int side,const PathCurve& path,const MapDomain& map,const PathSurface& surface)
{
    if (path.Closed() || span.exitSide>=0) return false;
    const auto step=span.At(1)-span.first;
    const auto outward=side ? step : Point{}-step;
    const auto line=path.Guide();
    auto& end=side ? span.last : span.first;
    for (int i : {0,1}) {
        const auto& exit=path.Ends()[i];
        if (exit.fixed || (path.EndLevel(i)!=span.level && !(span.elevated && path.PrefersHighExit(i)))
            || GridStep(exit.socket.facing)!=outward
            || !map.Contains(exit.terminal) || map.Contains(exit.terminal+outward)) continue;
        const auto it=std::ranges::find(line,end);
        if (it==line.end()) continue;
        auto p=end;
        auto station=it-line.begin();
        while (p!=exit.terminal) {
            p=p+outward;
            station+=i ? 1 : -1;
            if (station<0 || station>=int(line.size()) || line[station]!=p || !map.Contains(p)
                || surface(p).level!=span.Floor()) return false;
        }
        end=p;
        span.exitSide=side;
        return true;
    }
    return false;
}

bool FitBanks(BridgeSpan& span,const MapDomain& map,const PathSurface& surface,int owner,
    const PathCurve& section,bool optional,const CliffRules& rules,std::string* conflict,
    std::span<const MapCell> committed,const std::array<bool,2>& served)
{
    const auto excluded=section.Excluded();
    const auto allowed=[&](Point at,const char* part) {
        if (map.Contains(at) && std::ranges::find(excluded,at)==excluded.end()) return true;
        if (conflict) *conflict=std::string(part)+" at "+Location(at);
        return false;
    };
    if (span.elevated) for (int row : {0,span.Length()}) {
        if (span.Open(row)) continue;
        const auto* kit=HeadShape(rules,span,row);
        if (!kit) {
            if (conflict) *conflict="missing native head facing into span at "+Location(span.At(row));
            return false;
        }
        const auto origin=HeadOrigin(span,row);
        for (const auto& frame : kit->frames)
            if (!allowed(origin+frame.offset,"bridge head")) return false;
    }
    // The wet reaches of the outer lanes may end beyond the center.
    if (!span.elevated) for (int side : {0,1}) {
        if (side==span.exitSide) continue;
        auto& end=side ? span.last : span.first;
        const auto step=span.At(1)-span.first;
        while (true) {
            // Even a dry lip may lie outside the playable diamond. A
            // genuine exit can carry the deck across that last strip.
            if (!optional && span.exitSide<0 && !section.Intervals().Size()) {
                bool outside=false;
                for (int lane=-1; lane<=1; ++lane)
                    outside|=!map.InsideLocalSize(span.At(side ? span.Length()+1 : -1,lane),span.level);
                if (outside && ExtendToEdge(span,side,section,map,surface)) break;
            }
            bool dry=true;
            for (int lane=-1; lane<=1; ++lane) {
                const auto p=span.At(side ? span.Length() : 0,lane);
                if (!map.Contains(p)) return false;
                if (surface(p).waterOwner==owner) dry=false;
            }
            // The apron needs a real, flat row even outside LocalSize.
            if (dry && span.exitSide>=0) for (int lane=-1; lane<=1; ++lane) {
                const auto p=span.At(side ? span.Length()+1 : -1,lane);
                if (!map.Contains(p) || surface(p).level!=span.level) return false;
            }
            // An authorized arm must start beyond the actual shore and
            // its beach. Leave both layers intact below the overlay.
            if (dry && served[side]) for (int lane=-1; lane<=1; ++lane) {
                const auto p=span.At(side ? span.Length()+1 : -1,lane);
                if (!map.Contains(p)) return false;
                const auto& cell=committed[map.Index(p)];
                const auto* shape=rules.DecodeShape(cell.tile);
                if (cell.tile==rules.BeachTile() || (shape && shape->family==BoundaryFamily::Shore)) dry=false;
            }
            if (dry) break;
            end=side ? end+step : end-step;
        }
    }
    if (!span.elevated && !span.ValidExtent()) {
        if (conflict) *conflict="ground deck exceeds its available span at "+Location(span.first);
        return false;
    }
    for (int i=span.StartRow(); i<=span.EndRow(); ++i) for (int lane=-1; lane<=1; ++lane) {
        const auto p=span.At(i,lane);
        if (span.exitSide>=0 && i>=span.DeckFirst() && i<span.DeckPast() && lane && !map.Contains(p)) continue;
        if (lane && (i<0 || i>span.Length())) {
            if (optional) continue;
            const auto end=span.At(i);
            if (!map.Contains(p) && map.Contains(end) && !map.Contains(span.At(i+(i<0 ? -1 : 1)))) continue;
        }
        if (!allowed(p,i<0 || i>span.Length() ? "approach" : "deck")) return false;
    }
    return true;
}

void RecordWaters(PathBridge& bridge,std::span<const PathIntersection> reach)
{
    for (const auto& hit : reach) for (int owner : {hit.fromOwner,hit.toOwner})
        if (owner && std::ranges::find(bridge.waters,owner)==bridge.waters.end())
            bridge.waters.push_back(owner);
}

// The centreline and each full side lane must cross the channel.
// Only a physical exit can lose its last side frame beyond the diamond.
bool ClippedLane(const MapDomain& domain,const BridgeSpan& span,int lane)
{
    return lane && span.exitSide>=0 && !domain.Contains(span.At(span.exitSide ? span.Length() : 0,lane));
}

void RequireWater(const MapDomain& domain,const BridgeSpan& span,const auto& water)
{
    for (int lane=-1; lane<=1; ++lane)
        if (!ClippedLane(domain,span,lane) && !span.LaneIntersects(lane,water))
            throw std::runtime_error("missing water under bridge lane at "+Location(span.At(0,lane)));
}
}

std::vector<RimEdge> BridgeSpan::HeadWall(RimEdge bank)
{
    const int outward=bank.outward;
    const auto& head=NativeHead(Direction[outward]);
    const auto origin=HeadOrigin(bank.high,head);
    const auto step=Direction[(outward+1)%4];
    std::vector<RimEdge> wall;
    for (int i=0; i<MapGenWoodBridges::HeadWidth; ++i) {
        const int lane=step.x+step.y<0 ? MapGenWoodBridges::HeadWidth-1-i : i;
        const auto [x,y]=MapGenWoodBridges::BankWallOffset(head,lane);
        wall.push_back({origin+Point{x,y},outward});
    }
    return wall;
}

MapGenRoads::BridgeLanding BridgeSpan::Landing(int station) const
{
    if (elevated) {
        const auto origin=HeadOrigin(*this,station);
        return MapGenRoads::HighBridgeLanding(origin.x,origin.y,Floor(),NativeHead(*this,station),paved);
    }
    const auto p=At(station);
    return MapGenRoads::LowBridgeLanding(p.x,p.y,level,RowType(*this,station));
}

std::optional<DeckFrame> BridgeSpan::Deck(int row,int lane) const
{
    if (row<DeckFirst() || row>=DeckPast() || std::abs(lane)>(elevated ? 0 : 1)
        || std::ranges::find(piers,row)!=piers.end()) return {};
    const int frame=elevated ? Art::IntactHighFrame(AlongX()) : lane+1;
    return DeckFrame{std::uint8_t(RowType(*this,row)),std::uint8_t(frame)};
}

std::optional<FixedTerrainPiece> BridgeSpan::HeadAt(const CliffRules& rules,RimEdge bank,int datum,bool paved,bool wet)
{
    const auto& head=NativeHead(Direction[bank.outward]);
    const auto* kit=HeadShape(rules,head,paved,wet);
    if (!kit) return {};
    return FixedTerrainPiece{HeadOrigin(bank.high,head),kit->frames,datum,wet};
}

FixedTerrainPiece BridgeSpan::Head(const CliffRules& rules,int row) const
{
    const auto* kit=HeadShape(rules,*this,row);
    if (!kit || !elevated || Open(row)) throw std::runtime_error("missing bridge template at "+Location(At(row)));
    return {HeadOrigin(*this,row),kit->frames,Floor(),WetHead(row)};
}

PathFixture BridgeSpan::Passage(Point offset) const
{
    const auto center=exitSide<0 ? At(Length()/2) : exitSide ? last : first;
    PathFixture image{-1,{}, {},center-offset-first,exitSide>=0};
    for (int row : {0,Length()}) {
        if (Open(row)) continue;
        const auto landing=Landing(row);
        const CliffPort mouth{At(row)-offset,FacingFromOctant(landing.dir),CliffPort::Center};
        if (!Accepts(row,Across(mouth),level)) throw std::runtime_error("incompatible bridge socket");
        image.ports.push_back({{mouth.cell-first,mouth.facing,mouth.side},
            paved ? BoundaryFamily::Highway : BoundaryFamily::Trail});
    }
    return image;
}

bool BridgeSpan::Accepts(int station,CliffPort socket,int elevation) const
{
    const auto bank=Landing(station);
    if (paved) return socket.cell==Point{bank.x,bank.y} && socket.facing==(FacingFromOctant(bank.dir)^2)
        && elevation==bank.z;
    return socket.facing<4 && bank.Matches(socket.cell.x,socket.cell.y,socket.facing*2,elevation);
}

std::optional<Point> BridgeSpan::Overlap(const BridgeSpan& other) const
{
    const auto a=At(0,-1),b=At(Length(),1);
    const auto c=other.At(0,-1),d=other.At(other.Length(),1);
    const Point firstCell{std::max(a.x,c.x),std::max(a.y,c.y)};
    if (firstCell.x>std::min(b.x,d.x) || firstCell.y>std::min(b.y,d.y)) return {};
    return firstCell;
}

void BridgeSpan::Attach(LocalWalkGraph& graph) const
{
    if (exitSide>=0 || scenic) return; // no through connection between two playable banks
    if (elevated) {
        for (int lane=-1; lane<=1; ++lane) graph.Connect(At(-1,lane),level,At(Length()+1,lane),level,Length()+2);
        return;
    }
    std::vector<Point> deck;
    for (int lane=-1; lane<=1; ++lane)
        for (int i=0; i<=Length(); ++i) deck.push_back(At(i,lane));
    graph.RestrictToAxis(std::move(deck),level,AlongX());
}

std::pair<LocalWalkGraph::Trip,LocalWalkGraph::Trip> BridgeSpan::Measure(LocalWalkGraph& graph) const
{
    const auto a=At(-1),b=At(Length()+1);
    const auto before=graph.Measure(a,b);
    Attach(graph);
    return {before,graph.Measure(a,b)};
}

bool PathBridge::Direct(int row) const
{
    if (span.Open(row)) return false;
    const auto facing=FacingFromOctant(span.Landing(row).dir);
    return std::ranges::any_of(passage.ports,[&](const auto& p) { return p.seam.facing==facing; });
}

std::optional<PathBridge> PathBridges::Propose(const MapDomain& map,const PathSurface& surface,
    std::span<const PathIntersection> interval,const PathCurve& section,
    const CliffRules& rules,bool optional,std::string* conflict,std::span<const MapCell> committed)
{
    const auto& enter=interval.front();
    const auto& leave=interval.back();
    const bool elevated=enter.fromLevel>enter.toLevel;
    if (elevated && enter.fromLevel-enter.toLevel!=4) return {};
    const auto [a,b]=std::minmax(enter.from,leave.to);
    if (!elevated && (a.x==b.x)==(a.y==b.y)) throw std::runtime_error("unaligned bridge banks at "+Location(a));
    const auto family=section.Profile().family;
    BridgeSpan axis{a,b,enter.fromLevel,family==BoundaryFamily::Highway,elevated};
    if (elevated) {
        axis.SetHead(enter.from!=a,enter.toOwner!=0);
        axis.SetHead(leave.to!=a,leave.fromOwner!=0);
        if (!axis.PlanPiers(map,surface,section,rules)
            || leave.station-enter.station+1!=static_cast<std::size_t>(axis.Length())
            || std::min(enter.to,leave.from)!=axis.At(1)) {
            if (conflict) *conflict="invalid elevated span to "+Location(b)+" length="+std::to_string(axis.Length());
            return {};
        }
    }
    std::array<bool,2> served{};
    if (!committed.empty()) for (int side : {0,1})
        served[side]=section.Ends()[side^int(enter.from!=a)].IsStop();
    const auto bank=axis.Landing(0);
    // Align the fixed image with the original mouths. The two legal
    // trail contacts come from RoadPort, including its asymmetric offset.
    std::vector<Point> offsets{{}};
    if (!axis.paved) for (int lane=0; lane<2; ++lane) {
        const auto port=bank.RoadPort(lane);
        const auto shift=Point{bank.x,bank.y}-Point{port.x,port.y};
        if (shift!=Point{}) offsets.push_back(shift);
    }
    for (const auto offset : offsets) {
        auto span=axis;
        span.first=span.first+offset;
        span.last=span.last+offset;
        if (!FitBanks(span,map,surface,enter.toOwner,section,optional,rules,conflict,committed,served)) continue;
        // A supplemental demand has no prior seat in the road plan.
        // Check its complete declaration before choosing an attachment.
        PathBridge link{span,span.Passage(offset),{enter,leave},0,optional};
        if (optional && map.fixtures.All().PlacementConflict(map,link.Declaration(rules,map,surface))) continue;
        if (span.exitSide>=0) link.banks={span.exitSide==int(enter.from==a) ? enter : leave};
        RecordWaters(link,interval);
        return link;
    }
    return {};
}

// One actual contact and an original terminal, on either axis.
bool BridgeSpan::NativeExtent() const
{
    if (!(first<last) || (!AlongX() && first.x!=last.x)) return false;
    const int length=DeckPast()-DeckFirst();
    if (!elevated) return piers.empty() && length>=(exitSide>=0 ? 2 : 3)
        && (!paved || length<=MaximumGroundRows);
    if (exitSide<0 && !piers.empty() && (!paved || Length()<MinimumPierLength || piers.size()!=1 ||
        piers.front()<PierNear || piers.front()>Length()-PierFar)) return false;
    if (exitSide>=0) {
        if (!paved || length<=0) return false;
        int start=DeckFirst();
        for (int row : piers) {
            if (row<=start || row-start>MapGenWoodBridges::MaxOverlayCells) return false;
            start=row+1;
        }
        return start<DeckPast() && DeckPast()-start<=MapGenWoodBridges::MaxOverlayCells;
    }
    return length>0 && Length()<=MaximumHighLength;
}

FixedTerrainPiece BridgeSpan::Pier(const CliffRules& rules,int row) const
{
    return {PierOrigin(*this,row),rules.BridgePier(AlongX()),Floor(),true};
}

FixedSpace BridgeSpan::HeadSpace(const CliffRules& rules,RimEdge face,int datum,bool paved,bool wet)
{
    const auto piece=HeadAt(rules,face,datum,paved,wet);
    if (!piece) throw std::runtime_error("missing abutment declaration at "+Location(face.high));
    FixedSpace space;
    ReserveHead(space,face,*piece);
    return space;
}

BridgeSpan BridgeSpan::FromPath(const PathCurve& path,int at,const MapDomain& map)
{
    const auto line=path.Guide();
    const auto& plan=path.Intervals();
    const auto run=plan.At(at);
    if (run.form==PathRun::Land) throw std::logic_error("bridge declaration on land");
    const bool high=run.form==PathRun::HighBridge;
    auto [first,last]=plan.Range(at);
    // The low interval records wet rows. Its two banks are the
    // adjacent dry rows. A high interval already owns both heads.
    if (!high) {
        first=std::max(0,first-1);
        last=std::min(plan.Size()-1,last+1);
    }
    while (first<last && !map.Contains(line[first])) ++first;
    while (last>first && !map.Contains(line[last])) --last;
    const auto [x,y]=std::minmax(line[first],line[last]);
    BridgeSpan span{x,y,run.level,path.Profile().family==BoundaryFamily::Highway,high};
    const bool openA=!first || !map.Contains(line[first-1]);
    const bool openB=last+1==plan.Size() || !map.Contains(line[last+1]);
    if (openA && openB) throw std::runtime_error("bridge without a land approach at "+Location(x));
    if (openA || openB) span.exitSide=int((openA ? line[first] : line[last])==y);
    if (high) {
        for (int i : plan.Piers()) if (i>=first && i<=last)
            span.piers.push_back(line[first]==x ? i-first : last-i);
        std::ranges::sort(span.piers);
    }
    if (!span.ValidExtent() || span.Length()!=last-first)
        throw std::runtime_error("invalid planned bridge extent at "+Location(x)+" to "+Location(y));
    if (high) for (int row : {0,span.Length()}) if (!span.Open(row))
        span.SetHead(row,plan.Channel(span.At(row)==line[first] ? first : last)!=0);
    return span;
}


bool BridgeSpan::PlanPiers(const MapDomain& map,const PathSurface& surface,const PathCurve& section,
    const CliffRules& rules,const FixedSpace* reserved,std::uint32_t seed)
{
    if (!elevated || !paved) return ValidExtent();
    piers.clear();
    // The reference uses nine overlay rows between intact raised rows.
    // Only whole native supports fit. The last overlay runs to the rim.
    constexpr int pitch=10;
    const auto& intent=section.Intervals();
    const auto line=section.Guide();
    const auto fits=[&](int row) {
        // The low row exposed by either abutment must remain legible
        // independently of the next pier, including its wet toe.
        if (row<=DeckFirst()+!Open(0) || row+1+!Open(Length())>=DeckPast()) return false;
        const auto piece=Pier(rules,row);
        if (exitSide<0) {
            if (Length()<MinimumPierLength || row<PierNear || row>Length()-PierFar) return false;
            const auto owner=surface(At(row)).waterOwner;
            const auto open=[&](Point at) {
                if (!map.Contains(at)) return false;
                const auto face=surface(at);
                return owner && face.waterOwner==owner && face.level==Floor();
            };
            if (!std::ranges::all_of(piece.frames,[&](const auto& f){return open(piece.origin+f.offset);})) return false;
            const auto channel=[&](int station) {
                for (int lane=-3;lane<=3;++lane) if (!open(At(station,lane))) return false;
                return true;
            };
            if (!channel(row-1) && !channel(row+2)) return false;
        }
        FixedSpace space;
        if (piece.frames.empty() || !std::ranges::all_of(piece.frames,[&](const RampFrame& frame) {
            const auto at=piece.origin+frame.offset;
            space.Occupy(at);
            return map.Contains(at) && surface(at).waterOwner && surface(at).level==Floor()
                && std::ranges::find(section.Excluded(),at)==section.Excluded().end();
        })) return false;
        return !reserved || (reserved->Fits(space) && reserved->AllowsApproaches(space));
    };
    if (!reserved && section.AllowsSupport() && intent.Size()==int(line.size())) {
        // Downstream validation consumes the exact previously seated rows.
        for (int station : intent.Piers()) {
            const auto p=line[station];
            const int row=AlongX() ? p.x-first.x : p.y-first.y;
            if (row<=0 || row>=Length() || At(row)!=p) continue;
            if (!fits(row)) return false;
            piers.push_back(row);
        }
    } else if (exitSide<0) {
        // Only the interval owner can declare a new internal support.
        // A pier does not split the crossing or remove its repair sites.
        if (reserved && Length()>=MinimumPierLength &&
            CoordinateHash(AlongX() ? first.x : first.y,AlongX() ? first.y : first.x,seed)%4) {
            for (int shift : {0,1,-1,2,-2}) if (const int row=Length()/2+shift;fits(row)) {
                piers.push_back(row);
                break;
            }
        }
    } else {
        // Project the regular pitch onto full-width water. A single sweep
        // of the physical rows leaves narrow lips and retained cuts free.
        const bool reversed=exitSide==0;
        int prior=HeadDepth-1;
        for (int distance=prior+pitch; distance<Length(); distance+=pitch) {
            int best=-1;
            for (int d=std::max(prior+4,distance-pitch/2); d<=std::min(Length()-1,distance+pitch/2); ++d) {
                const int row=reversed ? Length()-d : d;
                if ((best<0 || std::abs(d-distance)<std::abs(best-distance)) && fits(row)) best=d;
            }
            if (best<0) continue;
            piers.push_back(reversed ? Length()-best : best);
            prior=best;
        }
    }
    std::ranges::sort(piers);
    return ValidExtent();
}

std::optional<PathBridge> PathBridges::ProposeExit(const MapDomain& map,const PathSurface& surface,
    std::span<const PathIntersection> reach,const PathCurve& section,const CliffRules& rules,std::string* conflict)
{
    const auto& hit=reach.front().fromLevel>reach.front().toLevel ? reach.front() : reach.back();
    const bool elevated=hit.fromLevel!=hit.toLevel;
    const bool paved=section.Profile().family==BoundaryFamily::Highway;
    if (elevated ? (!paved || std::abs(hit.fromLevel-hit.toLevel)!=4)
                 : ((hit.fromOwner==0)==(hit.toOwner==0))) return {};
    const bool forward=elevated ? hit.fromLevel>hit.toLevel : hit.toOwner!=0;
    const auto bank=forward ? hit.from : hit.to, next=forward ? hit.to : hit.from;
    const int owner=forward ? hit.toOwner : hit.fromOwner;
    const auto [a,b]=std::minmax(bank,next);
    BridgeSpan span{a,b,std::max(hit.fromLevel,hit.toLevel),paved,elevated};
    if (!ExtendToEdge(span,next==b,section,map,surface)) return {};
    if (elevated) span.SetHead(bank==b,owner!=0);
    if (!FitBanks(span,map,surface,owner,section,false,rules,conflict,{},{})) return {};
    if (!elevated) return PathBridge{span,span.Passage(),{hit},0,false,{}, {owner}};
    if (!span.PlanPiers(map,surface,section,rules)) {
        if (conflict) *conflict="no water support for elevated exit at "+Location(bank);
        return {};
    }
    PathBridge bridge{span,span.Passage(),{hit},0};
    RecordWaters(bridge,reach);
    return bridge;
}

// Adjust a low span only along its existing guide. A blocked end can
// leave the other end free to cover the remaining native bank faces.
bool PathBridge::BindGroundBanks(std::span<const PathIntersection> reach,const PathSurface& surface)
{
    const auto section=banks.front().section;
    banks.clear();
    waters.clear();
    if (reach.size()<2 || reach.front().fromOwner || !reach.front().toOwner ||
        !reach.back().fromOwner || reach.back().toOwner) return false;
    RecordWaters(*this,reach);
    for (int owner : waters) for (int lane=-1;lane<=1;++lane)
        if (!span.LaneIntersects(lane,[&](Point p){return surface(p).waterOwner==owner;})) return false;
    banks={reach.front(),reach.back()};
    for (auto& bank : banks) bank.section=section;
    return true;
}

void PathBridge::FitApproaches(const PathCurve& part,const CliffRules& rules,const MapDomain& domain,const PathSurface& surface,
    std::span<const Contour> rims,
    const std::vector<bool>& locked,const std::function<bool(const FixedSpace&)>& fits)
{
    if (span.elevated || optional) return;
    const auto guide=part.Guide();
    // Both trail sockets preserve their original lateral offset.
    const auto mouth=span.Open(0) ? span.last : span.first;
    const auto offset=mouth-span.first-passage.ports.front().seam.cell;
    const auto extend=[&](int side,bool needsSpace) {
        if (span.exitSide==side || span.Length()+1>=BridgeSpan::GroundRows(span.paved)) return false;
        const auto row=side ? span.Length() : 0;
        const auto dir=side ? 1 : -1;
        const auto out=span.At(dir)-span.first;
        const auto lip=span.At(row);
        // Only an intrusion into the existing two-face clearance
        // calls for a longer deck. Keep the shortest span at a stop.
        bool wet=false;
        for (int lane=-1; !needsSpace && !wet && lane<=1; ++lane)
            VisitClearanceVicinity(domain,span.At(row+dir,lane),[&](Point q) {
                const auto delta=q-lip;
                // A transverse contact can turn beside the outer
                // lane. Its last lip still belongs to this approach.
                if (delta.x*out.x+delta.y*out.y<=0 && surface(q).waterOwner) wet=true;
            });
        // A transverse face can turn beside the outer lane. The same
        // native contact then extends along both axes of the corner.
        const auto corner=[&](const PathIntersection& hit) {
            const auto& rim=rims[hit.contour];
            const int reach=ProfileFor(rim).ContactWidth()-1;
            return std::ranges::any_of(rim.Edges(),[&](const RimEdge& edge) {
                if (Direction[edge.outward]+out!=Point{}) return false;
                const auto d=edge.Low()-lip;
                const int ahead=d.x*out.x+d.y*out.y;
                const int lane=std::abs(d.x*out.y-d.y*out.x);
                return -reach<ahead && ahead<=0 && lane<=1+reach;
            });
        };
        if (!needsSpace && !wet && !std::ranges::any_of(banks,corner)) return false;
        const auto at=std::ranges::find(guide,lip-offset)-guide.begin();
        if (at==int(guide.size())) return false;
        const auto next=lip-offset+out;
        const int step=at+1<int(guide.size()) && guide[at+1]==next ? 1 : -1;
        if (at+2*step<0 || at+2*step>=int(guide.size()) || guide[at+step]!=next
            || guide[at+2*step]!=next+out || !part.Ends()[step>0].AcceptsContact(next+out,out)) return false;
        // A discretionary extension must leave the same turning room
        // used when projecting the two sockets onto the guide.
        if (!needsSpace && part.Ends()[step>0].CrowdsTurn(next+out,out,rules)) return false;
        FixedSpace added;
        const auto available=[&](Point p) {
            return domain.Contains(p) && (locked.empty() || !locked[domain.Index(p)])
                && std::ranges::find(part.Excluded(),p)==part.Excluded().end()
                && surface(p).level==span.level;
        };
        std::vector<Point> landing;
        for (int lane=-1; lane<=1; ++lane) {
            const auto p=span.At(row+dir,lane);
            if (!available(p) || !available(p+out)) break;
            added.Occupy(p);
            landing.push_back(p+out);
        }
        added.landings.Add(span.level,std::move(landing));
        if (added.body.size()!=3 || !fits(added)) return false;
        (side ? span.last : span.first)=lip+out;
        passage=span.Passage(offset);
        return true;
    };
    for (int side : {0,1}) while (extend(side,false)) {}
    // Count the rim itself and its attached first layer. There is
    // no additional water or stand-off row between opposing banks.
    int faces=0;
    for (const auto& bank : banks) {
        const auto& profile=ProfileFor(rims[bank.contour]);
        faces+=profile.ContactWidth();
    }
    // Every full lane must have room for the transverse contacts.
    const auto fitsContacts=[&] {
        for (int lane=-1; lane<=1; ++lane) {
            if (ClippedLane(domain,span,lane)) continue;
            int count=0;
            for (int row=span.DeckFirst(); row<span.DeckPast() && count<faces; ++row)
                count+=domain.Contains(span.At(row,lane));
            if (count<faces) return false;
        }
        return true;
    };
    while (!fitsContacts())
        if (!extend(0,true) && !extend(1,true)) break;
}

static int HeadSpan(const CliffRules& rules,RimEdge first,RimEdge last,
    int datum,bool paved,std::array<bool,2> wet,int contacts)
{
    // A dry head can extend beyond the high rows that carry the deck.
    // Where there is no intervening boundary, its foot may sit below it.
    if (!contacts) return BridgeSpan::MinimumHighLength;
    int rows=contacts;
    for (auto [wall,onWater] : {std::pair{first,wet[0]},std::pair{last,wet[1]}}) {
        const auto step=Direction[wall.outward];
        int depth=BridgeSpan::HeadDepth;
        if (const auto piece=BridgeSpan::HeadAt(rules,wall,datum,paved,onWater)) {
            for (const auto& frame : piece->frames) {
                const auto d=piece->origin+frame.offset-wall.high;
                depth=std::max(depth,1+d.x*step.x+d.y*step.y);
            }
        }
        rows+=depth;
    }
    return std::max(BridgeSpan::MinimumHighLength,rows-1);
}

int BridgeSpan::RequiredSpan(const CliffRules& rules,RimEdge first,RimEdge last,
    int datum,bool paved,const PathSurface& surface,int contacts)
{
    if (!contacts) return MinimumHighLength;
    return HeadSpan(rules,first,last,datum,paved,
        {surface(first.Low()).waterOwner!=0,surface(last.Low()).waterOwner!=0},contacts);
}

int BridgeSpan::RequiredSpan(const CliffRules& rules,RimEdge first,RimEdge last,
    int datum,bool paved,std::array<int,2> owners)
{
    if (owners[0]==owners[1]) return MinimumHighLength;
    const bool left=owners[0]!=0,right=owners[1]!=0;
    const int contacts=ProfileFor(BoundaryFamily::Shore).ContactWidth()*(left+right);
    return HeadSpan(rules,first,last,datum,paved,{left,right},contacts);
}

void BridgeSpan::ReserveHead(FixedSpace& space,RimEdge bank,const FixedTerrainPiece& head)
{
    auto& cut=space.walls.emplace_back(FixedWall{bank,HeadWall(bank),
        head.onWater ? BoundaryFamily::WaterCliff : BoundaryFamily::Cliff,head.datum});
    const auto& wall=cut.through;
    const auto level=head.datum+4;
    std::vector<Point> high,low;
    for (auto edge : wall) {
        high.push_back(edge.high);
        low.push_back(edge.Low());
    }
    space.faces.Add(level,std::move(high));
    space.faces.Add(head.datum,std::move(low));
    space.ReservePort(PortAtEdge(wall.front(),true),level,head.datum,{},false,0,head.onWater);
    space.ReservePort(PortAtEdge(wall.back(),false),level,head.datum,{},false,0,head.onWater);
    for (const auto& f : head.frames) {
        cut.outline.insert(head.origin+f.offset);
        space.OccupyFrame(head.origin,f);
    }
    space.tops.AddFrames(head.origin,head.datum,head.frames);
    std::vector<Point> landing;
    VisitHeadLanding(bank,[&](Point p){ landing.push_back(p); });
    space.landings.Add(level,std::move(landing));
}

// The two diagonal sight lines apply to every lane, including roads.
// Walking restrictions on susceptible surfaces use separate probes.
template<class Visit>
static void VisitLandingViews(const BridgeSpan& span,const MapDomain& domain,const Visit& visit)
{
    for (int end : {0,span.Length()}) if (!span.Open(end)) {
        const auto landing=span.Landing(end);
        for (int lane=-1; lane<=1; ++lane) {
            const auto [x,y]=landing.ApronCell(lane);
            MapGenHills::HasCliffBackAbove(x,y,landing.z,[&](int a,int b,int top) {
                const Point at{a,b};
                if (domain.Contains(at)) visit(at,top);
                return -1;
            });
        }
    }
}

FixedSpace BridgeSpan::Space(const CliffRules& rules,const MapDomain& domain,const PathSurface& surface,
    const PathFixture* passage) const
{
    FixedSpace space;
    VisitLandingViews(*this,domain,[&](Point at,int top) { space.landingViews.emplace_back(at,top); });
    for (int row : {0,Length()}) {
        if (Open(row)) continue;
        if (elevated) {
            ReserveHead(space,HeadBank(*this,row),Head(rules,row));
        } else {
            std::vector<Point> landing;
            for (int lane=-1; lane<=1; ++lane) landing.push_back(At(row ? row+1 : -1,lane));
            space.landings.Add(level,std::move(landing));
        }
    }
    for (int row : piers) {
        auto pier=Pier(rules,row);
        int owner=0;
        for (const auto& f : pier.frames) {
            const auto p=pier.origin+f.offset;
            const auto across=domain.Contains(p) ? surface(p).waterOwner : 0;
            if (!across || (owner && owner!=across))
                throw std::runtime_error("pier crosses its supporting boundary at "+Location(p));
            owner=across;
            space.Occupy(p);
        }
        space.mounted.push_back(pier);
    }
    std::vector<Point> deck,visible;
    for (int row=DeckFirst(); row<DeckPast(); ++row) for (int lane=-1; lane<=1; ++lane) {
        const auto at=At(row,lane);
        if (elevated) deck.push_back(at);
        if (!domain.Contains(at)) continue;
        visible.push_back(at);
        if (!elevated) space.OccupyOverlay(at);
    }
    if (!visible.empty()) space.exposed.push_back({level,std::move(visible)});
    space.overhead.Add(level,std::move(deck));
    // A trail can use either outer lane of a three-wide landing.
    // Once attached, its actual mouth owns the common socket room.
    // Only a bare span has the nominal centre-line passage.
    if (passage) space.ReserveMouths(*passage,first);
    else space.ReserveMouths(Passage(),first);
    return space;
}

std::vector<FixedBoundaryPiece> PathBridge::ProjectHeads(const CliffRules& rules,std::span<const Contour> rims) const
{
    std::vector<FixedBoundaryPiece> heads;
    for (const auto& hit : banks) {
        const auto& rim=rims[hit.contour];
        const auto& face=rim.Edges().at(hit.edge);
        const bool near=span.AlongX() ? face.high.x==span.first.x : face.high.y==span.first.y;
        const int row=near ? 0 : span.Length();
        const auto native=span.Head(rules,row);
        const auto origin=native.origin;
        auto wall=BridgeSpan::HeadWall(HeadBank(span,row));
        if (wall.front().outward!=face.outward) throw std::runtime_error("head faces away from bank at "+Location(face.high));
        const auto [a,b]=ProjectInsertionEnds(rim,static_cast<int>(hit.edge),wall);
        const auto cut=AnchorCurveInsertion(std::span(rim.Edges()),a,b,rim.closed);
        if (!cut) throw std::runtime_error("lost directed bridge interval at "+Location(face.high));
        const CurveConnection connection{hit.contour,span.Floor(),*cut,
            {PortAtEdge(wall.front(),true),PortAtEdge(wall.back(),false)}};
        CurveInsertion insert{connection,std::move(wall),{}};
        for (const auto& f : native.frames) {
            const auto at=origin+f.offset;
            insert.reservation.push_back(at);
            if (!f.elevation)
                insert.sides[BoundaryProfile::LeftLayer].support.push_back(at);
        }
        for (int lane=-1; lane<=1; ++lane)
            insert.sides[BoundaryProfile::RightLayer].landings.push_back(span.At(row ? row+1 : -1,lane));
        heads.push_back({origin,native.frames,std::move(insert)});
    }
    return heads;
}

void PathBridges::AppendHeads(PathBridge& bridge,std::vector<FixedBoundaryPiece> pieces)
{
    if (pieces.size()!=bridge.banks.size()) throw std::logic_error("missing projected bridge head");
    bridge.firstHead=heads.size();
    for (auto& head : pieces) heads.push_back(std::move(head));
}

void PathBridges::InsertHeads(PathBridge& bridge,const CliffRules& rules,std::vector<FixedBoundaryPiece> pieces)
{
    AppendHeads(bridge,std::move(pieces));
    const auto& span=bridge.span;
    for (int row : span.piers) piers.push_back(span.Pier(rules,row));
}

FixedSpace BridgeSpan::Declaration(const CliffRules& rules,const MapDomain& domain,const PathSurface& surface,
    const PathFixture* passage) const
{
    auto fixed=*this;
    if (elevated) for (int row : {0,Length()}) {
        if (!Open(row) && !fixed.headFamily[row!=0])
            fixed.SetHead(row,surface(HeadBank(*this,row).Low()).waterOwner!=0);
    }
    return fixed.Space(rules,domain,surface,passage);
}

FixedSpace PathBridge::Declaration(const CliffRules& rules,const MapDomain& map,const PathSurface& surface) const
{
    auto space=span.Declaration(rules,map,surface,&passage);
    for (int owner : waters) for (int lane=-1; lane<=1; ++lane) {
        if (ClippedLane(map,span,lane)) continue;
        space.crossings.emplace_back(owner,BoundaryProfile::LeftLayer,
            span.At(span.DeckFirst(),lane),span.At(span.DeckPast()-1,lane));
    }
    return space;
}

void PathBridges::Declare(MapDomain& map,const CliffRules& rules,const PathSurface& surface,std::size_t first)
{
    auto updated=map.fixtures;
    if (!first) updated.Erase(FixtureId::Bridge);
    std::size_t next=0;
    for (const auto& link : spans) if (link.fixture) next=std::max(next,link.fixture->source+1);
    for (auto i=first; i<spans.size(); ++i) {
        auto& link=spans[i];
        if (!link.fixture) link.fixture=FixtureId{FixtureId::Bridge,next++};
        if (updated.Items().contains(*link.fixture)) throw std::logic_error("duplicate physical span");
        updated.Set(*link.fixture,link.Declaration(rules,map,surface));
    }
    map.fixtures=std::move(updated);
}

void PathBridges::DeclareClearance(const HeightField& ground,const PathSurface& surface,
    const std::vector<bool>& locks,std::span<const Contour> rims,const std::set<Point>& occupied,
    CurveFootprints& seams) const
{
    auto reserved=occupied;
    for (const auto& part : seams) reserved.insert(part.body.begin(),part.body.end());
    // The underside is a volume, not a road footprint. An outer lane
    // intruding into high ground takes the adjacent low face at that
    // station. Retain water crossings on every full lane.
    for (const auto& bridge : spans) {
        const auto& span=bridge.span;
        std::vector<std::vector<Point>> lanes;
        for (int lane=-1; lane<=1; ++lane) {
            if (ClippedLane(ground,span,lane)) continue;
            auto& line=lanes.emplace_back();
            for (int i=span.DeckFirst(); i<span.DeckPast(); ++i)
                if (const auto p=span.At(i,lane); ground.Contains(p)) line.push_back(p);
        }
        for (int owner : bridge.waters) {
            const auto bank=BankSide(rims,owner,BoundaryProfile::LeftLayer);
            if (!bank) continue;
            const auto inside=[&](Point p){return ground.Contains(p) && surface(p).waterOwner==owner;};
            const auto free=[&](Point p) {
                return !locks[ground.Index(p)] && !reserved.contains(p) && surface(p)==BoundarySurfaceCell{span.Floor(),0};
            };
            for (auto& contact : ReachCrossing(rims,*bank,lanes,inside,free)) {
                reserved.insert(contact.body.begin(),contact.body.end());
                contact.fixture=bridge.fixture;
                seams.push_back(std::move(contact));
            }
        }
        if (!span.elevated) continue;
        for (int i=span.DeckFirst(); i<span.DeckPast(); ++i) {
            const auto floor=surface(span.At(i));
            if (floor.level!=span.Floor()) continue;
            for (int lane : {-1,1}) {
                const auto p=span.At(i,lane);
                if (!ground.Contains(p) || ground.Level(p)<=floor.level) continue;
                const auto toward=span.At(i)-p;
                const int normal=int(std::ranges::find(Direction,toward)-Direction.begin());
                if (const auto arm=FindArm(rims,{p,normal},BoundaryProfile::LeftLayer))
                    ContactArea(seams,*arm).push_back(p);
            }
        }
    }
}

void PathBridges::Protect(const MapDomain& map,std::vector<bool>& cells) const
{
    for (const auto& piece : piers) for (const auto& frame : piece.frames)
        cells[map.Index(piece.origin+frame.offset)]=true;
    for (const auto& head : heads) for (const auto p : head.arc.reservation) {
        if (!map.Contains(p)) throw std::runtime_error("incomplete bridge head at "+Location(p));
        cells[map.Index(p)]=true;
    }
}

// A detached loop can renumber every later wall. The two fixed ports
// retain the identity of the head through those edits. Publish its
// actual central edge to all users of the crossing, including the next
// traffic survey, instead of keeping the original discovery indices.
void PathBridges::BindHeadStations(std::span<const Contour> relief,std::span<const Contour> shores)
{
    // A low crossing has no fixed head. Its retained dry-to-wet
    // edge identifies the bank even if another edit reordered shores.
    for (auto& bridge : spans) if (!bridge.span.elevated) {
        for (auto& hit : bridge.banks) {
            if (bool(hit.fromOwner)==bool(hit.toOwner)) continue;
            const auto region=std::size_t(std::max(hit.fromOwner,hit.toOwner));
            const auto dry=hit.fromOwner ? hit.to : hit.from;
            const auto wet=hit.fromOwner ? hit.from : hit.to;
            const auto matches=[&](const RimEdge& edge){return edge.high==dry && edge.Low()==wet;};
            if (hit.contour>=relief.size() && hit.contour-relief.size()<shores.size() &&
                shores[hit.contour-relief.size()].waterRegion==region) {
                const auto& edges=shores[hit.contour-relief.size()].Edges();
                if (hit.edge<edges.size() && matches(edges[hit.edge])) continue;
            }
            bool found=false;
            for (std::size_t i=0;i<shores.size();++i) {
                if (shores[i].waterRegion!=region) continue;
                const auto& edges=shores[i].Edges();
                const auto it=std::ranges::find_if(edges,matches);
                if (it==edges.end()) continue;
                hit.contour=relief.size()+i;
                hit.edge=std::size_t(it-edges.begin());
                found=true;
                break;
            }
            if (!found) throw std::runtime_error("lost retained bridge bank at "+Location(dry));
        }
    }
    for (auto& bridge : spans) if (bridge.span.elevated) {
        for (std::size_t i=0;i<bridge.banks.size();++i) {
            const auto& c=heads.at(bridge.firstHead.value()+i).arc.connection;
            if (c.contour>=relief.size()+shores.size()) throw std::logic_error("lost bridge head contour");
            const auto& rim=c.contour<relief.size() ? relief[c.contour] : shores[c.contour-relief.size()];
            auto& hit=bridge.banks[i];
            const auto high=hit.fromLevel>hit.toLevel ? hit.from : hit.to;
            const auto& span=bridge.span;
            const bool far=span.AlongX() ? high.x==span.last.x : high.y==span.last.y;
            const auto wall=HeadBank(span,far ? span.Length() : 0);
            if (rim.Edges().empty()) throw std::logic_error("empty bridge head contour");
            const auto edge=std::size_t((c.cut.first+c.cut.last)/2)%rim.Edges().size();
            if (rim.Edges()[edge]!=wall) throw std::runtime_error("bridge station left its head at "+Location(high));
            hit.contour=c.contour;
            hit.edge=edge;
        }
    }
}

void PathBridges::SaveHeads(const std::filesystem::path& file) const
{
    std::ofstream out(file);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<"node\tcontour\tfirst\tlast\tx\ty\ttile\tdatum\tframes\tentry-x\tentry-y\texit-x\texit-y\n";
    for (const auto& bridge : spans) if (bridge.span.elevated) for (std::size_t bank=0; bank<bridge.banks.size(); ++bank) {
        const auto& head=heads.at(bridge.firstHead.value()+bank);
        const auto& c=head.arc.connection;
        out<<bridge.node<<'\t'<<c.contour<<'\t'<<c.cut.first<<'\t'<<c.cut.last<<'\t'<<head.origin.x<<'\t'
            <<head.origin.y<<'\t'<<head.frames.front().tile<<'\t'<<c.datum<<'\t'<<head.frames.size();
        for (auto port : c.ports) out<<'\t'<<port.cell.x<<'\t'<<port.cell.y;
        out<<'\n';
    }
}

void PathBridges::ConfirmSpans(const HeightField& ground,const CurveRegionValues& wet,
    std::span<const Contour> rims,std::span<const Contour> shores) const
{
    for (const auto& pier : piers) for (const auto& frame : pier.frames) {
        const auto p=pier.origin+frame.offset;
        if (wet.empty() || !wet[ground.Index(p)] || ground.Level(p)!=pier.datum)
            throw std::runtime_error("pier outside water at "+Location(p));
    }
    std::set<std::size_t> used;
    for (const auto& bridge : spans) {
        const auto& span=bridge.span;
        if (!span.ValidExtent()) throw std::runtime_error("invalid bridge axis or length at "+Location(span.first));
        if (span.elevated) for (std::size_t bank=0; bank<bridge.banks.size(); ++bank) {
            const auto& hit=bridge.banks[bank];
            const auto index=bridge.firstHead.value()+bank;
            if (!used.insert(index).second) throw std::logic_error("two owners of one bridge head");
            const auto& head=heads.at(index);
            const auto& c=head.arc.connection;
            if (c.contour>=rims.size()+shores.size()) throw std::runtime_error("lost original bank at "+Location(head.origin));
            const auto& rim=c.contour<rims.size() ? rims[c.contour] : shores[c.contour-rims.size()];
            const auto high=hit.fromLevel>hit.toLevel ? hit.from : hit.to;
            const bool far=span.AlongX() ? high.x==span.last.x : high.y==span.last.y;
            if (head.origin!=HeadOrigin(span,far ? span.Length() : 0) || c.datum!=span.Floor()
                || span.WetHead(far)!=(rim.waterRegion!=0) || rim.waterRegion!=std::size_t(std::max(hit.fromOwner,hit.toOwner)))
                throw std::runtime_error("bridge does not match its source bank at "+Location(head.origin));
            if (hit.contour!=c.contour || hit.edge>=rim.Edges().size() ||
                rim.Edges()[hit.edge]!=HeadBank(span,far ? span.Length() : 0))
                throw std::logic_error("obsolete station at fixed head "+Location(head.origin));
            ConfirmCurveConnection(ground,rim,c);
            for (const auto& frame : head.frames) if (!frame.elevation) {
                const auto p=head.origin+frame.offset;
                if (ground.Level(p)!=c.datum || (wet.empty() ? 0 : wet[ground.Index(p)])!=static_cast<int>(rim.waterRegion))
                    throw std::runtime_error("invalid low side of bridge head at "+Location(p));
            }
        }
        for (int i=span.StartRow(); i<=span.EndRow(); ++i) for (int lane=-1; lane<=1; ++lane) {
            const auto p=span.At(i,lane);
            const bool exit=span.exitSide>=0 && i>=span.DeckFirst() && i<span.DeckPast();
            if (exit && lane && !ground.Contains(p)) continue;
            const bool interior=span.elevated && ((i>0 && i<span.Length()) || span.Open(i));
            if (!ground.Contains(p) || ground.Level(p)!=(interior ? span.Floor() : span.level)
                || ((i<0 || i>span.Length()) && !wet.empty() && wet[ground.Index(p)]))
                throw std::runtime_error("invalid bridge surface at "+Location(p));
        }
        for (int owner : bridge.waters)
            RequireWater(ground,span,[&](Point p) { return ground.Contains(p) && wet[ground.Index(p)]==owner; });
    }
    if (used.size()!=heads.size()) throw std::runtime_error("unpaired fixed bridge head");
}

void PathBridges::Save(const std::filesystem::path& file) const
{
    std::ofstream out(file);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<"node\tsection\twater\tfirst-x\tfirst-y\tlast-x\tlast-y\tlevel\tenter\tleave\tfrom-contour\tfrom-edge\tto-contour\tto-edge\tkind\tpurpose\tfirst-service\tlast-service\tfirst-unserved\tlast-unserved\tenter-end\n";
    for (const auto& bridge : spans) {
        const auto& a=bridge.banks.front();
        const auto& b=bridge.banks.back();
        const auto& span=bridge.span;
        out<<bridge.node<<'\t'<<a.section<<'\t'<<(bridge.waters.empty() ? 0 : bridge.waters.front())<<'\t'<<span.first.x<<'\t'<<span.first.y<<'\t'
            <<span.last.x<<'\t'<<span.last.y<<'\t'<<span.level<<'\t'<<a.station<<'\t';
        if (span.exitSide<0) out<<b.station;
        out<<'\t'<<a.contour<<'\t'<<a.edge<<'\t';
        if (span.exitSide<0) out<<b.contour<<'\t'<<b.edge;
        else out<<'\t';
        out<<'\t'<<(span.paved ? "highway" : "trail")<<'\t'
            <<(bridge.optional ? "optional" : "required");
        for (int i : {0,span.Length()}) out<<'\t'<<(span.Open(i) ? "exit" : bridge.Direct(i) ? "direct" : bridge.nearby[i!=0] ? "nearby" : "independent");
        for (const auto& reason : bridge.unserved) out<<'\t'<<reason;
        const bool backwards=span.AlongX() ? a.from.x>a.to.x : a.from.y>a.to.y;
        out<<'\t'<<(backwards ? "last" : "first")<<'\n';
    }
}

// Planning and the actual lock use the same viewing rays. An exposed
// socket can turn before reaching a ray, so only a real frame is subject
// to the hard ceiling. Planning uses the declared upper side for ranking.
template<class Visit>
static void VisitBridgeView(const BridgeSpan& span,const MapDomain& domain,const Visit& visit)
{
    VisitLandingViews(span,domain,[&](Point at,int top) {
        visit(at,top,&FrameCeiling::cliffBack);
    });
    for (int row=span.DeckFirst(); row<span.DeckPast(); ++row) for (int lane=-1; lane<=1; ++lane) {
        const auto p=span.At(row,lane);
        if (!domain.Contains(p)) continue;
        MapGenConnections::ForEachTerrainViewHeightLimit({p.x,p.y},span.level,std::numeric_limits<std::uint8_t>::max(),
            [&](MapGenConnections::XY xy,int limit) {
                const Point q{xy.first,xy.second};
                if (domain.Contains(q)) visit(q,limit+1,&FrameCeiling::visible);
            });
    }
}

// On the row where a ground span meets land, a bend on either
// flank can sweep into a clear outer lane without covering it with
// a tile. Prefer a dry shoulder, but keep narrow crossings eligible.
bool BridgeSpan::CrowdsBankTurn(const MapDomain& domain,const PathSurface& surface) const
{
    if (elevated) return false;
    for (int row:{-1,Length()+1}) for (int lane=2;lane<=CliffPortApproach;++lane)
        for (int side:{-1,1}) {
            const auto at=At(row,side*lane);
            if (!domain.InsideLocalSize(at,level)) return true;
            const auto cell=surface(at);
            if (cell.waterOwner || cell.level!=level) return true;
        }
    return false;
}

bool BridgeSpan::CrowdsApproachView(const MapDomain& domain,const SocketRoom& room) const
{
    if (room.upper.empty()) return false;
    bool crowded=false;
    VisitBridgeView(*this,domain,[&](Point at,int top,auto) {
        if (!crowded && room.upper.Plane(at).value_or(-1)>=top) crowded=true;
    });
    return crowded;
}

BridgeLayer StageGroundBridges(const PathBridges& plan,const MapDomain& domain,
    std::vector<std::uint8_t>& overhead,std::vector<FrameCeiling>& limits,
    const std::filesystem::path& directory,std::size_t first)
{
    BridgeLayer layer;
    std::ofstream log;
    if (!directory.empty() && first<plan.spans.size()) {
        log.exceptions(std::ios::failbit|std::ios::badbit);
        log.open(directory/"bridge-stamps.tsv");
        log<<"node\tx\ty\ttype\tframe\n";
    }
    std::ofstream clearance,supports;
    if (first<plan.spans.size()) {
        overhead.resize(static_cast<std::size_t>(domain.Extent())*domain.Extent());
        limits.resize(overhead.size());
    }
    for (auto index=first; index<plan.spans.size(); ++index) {
        const auto& bridge=plan.spans[index];
        const auto& span=bridge.span;
        if (span.elevated) {
            if (!directory.empty()) for (const int row : span.piers) {
                if (!supports.is_open()) {
                    supports.exceptions(std::ios::failbit|std::ios::badbit);
                    supports.open(directory/"bridge-piers.tsv");
                    supports<<"node\trow\tx\ty\tlevel\n";
                }
                const auto center=span.At(row);
                supports<<bridge.node<<'\t'<<row<<'\t'<<center.x<<'\t'<<center.y<<'\t'<<span.level<<'\n';
            }
            if (!directory.empty() && !clearance.is_open()) {
                clearance.exceptions(std::ios::failbit|std::ios::badbit);
                clearance.open(directory/"bridge-clearance.tsv");
                clearance<<"node\tx\ty\tlevel\n";
            }
        }
        VisitBridgeView(span,domain,[&](Point at,int top,auto member) {
            FrameCeiling::Lower(limits[domain.Index(at)].*member,top);
        });
        // All three lanes own a vertical limit, including clipped
        // exits. A surface overlay leaves its own flat floor available
        // to a native frame, but cannot share it with a rising wall.
        const int ceiling=span.elevated ? span.level : span.Floor()+1;
        for (int row=span.DeckFirst(); row<span.DeckPast(); ++row) for (int lane=-1; lane<=1; ++lane) {
            const auto p=span.At(row,lane);
            if (!domain.Contains(p)) continue;
            auto& z=overhead[domain.Index(p)];
            if (z) throw std::runtime_error("overlapping bridge decks at "+Location(p));
            z=static_cast<std::uint8_t>(ceiling);
            if (span.elevated && clearance.is_open()) clearance<<bridge.node<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<span.level<<'\n';
        }
        const int half=span.elevated ? 0 : 1;
        for (int i=span.DeckFirst(); i<span.DeckPast(); ++i) for (int lane=-half; lane<=half; ++lane) {
            const auto p=span.At(i,lane);
            const auto image=span.Deck(i,lane);
            if (!domain.Contains(p) || !image) continue;
            if (!layer.emplace(p,*image).second)
                throw std::runtime_error("duplicate bridge overlay at "+Location(p));
            if (log.is_open()) log<<bridge.node<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<int(image->type)<<'\t'<<int(image->frame)<<'\n';
        }
    }
    return layer;
}

void CheckLanding(const MapGenRoads::BridgeLanding& landing,const MapDomain& domain,
    const CliffRules& rules,std::span<const MapCell> cells)
{
    const auto terrain=[&](int x,int y,int minimum) -> int {
        if (!domain.Contains({x,y})) return -1;
        const auto& cell=cells[domain.Index({x,y})];
        if (cell.elevation<minimum) return -1;
        if (!cell.tile) return 0;
        const auto* shape=rules.DecodeShape(cell.tile);
        if (!shape) return -1;
        const auto f=std::ranges::find(shape->frames,cell.subTile,&CliffFrame::subTile);
        return f==shape->frames.end() ? -1 : f->terrain;
    };
    for (int lane=-1; lane<=1; ++lane) {
        const auto [x,y]=landing.ApronCell(lane);
        const Point p{x,y};
        if (!domain.Contains(p))
            throw std::runtime_error("missing bridge landing at "+Location(p));
        const auto& cell=cells[domain.Index(p)];
        const auto* shape=rules.DecodeShape(cell.tile);
        const bool levelSurface=rules.IsFlatGround(cell.tile,cell.subTile)
            || (shape && CliffRules::Material(shape->family))
            || (!landing.direct && shape && shape->family==BoundaryFamily::Shore && terrain(x,y,landing.z)==14);
        if (!levelSurface || cell.slope || cell.overlay!=255 || cell.elevation!=landing.z
            || MapGenHills::HasCliffBackAbove(x,y,landing.z,terrain))
            throw std::runtime_error("blocked bridge landing at "+Location(p));
    }
}

namespace
{
bool WaterBelow(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,Point p,bool elevated)
{
    const auto& cell=cells[domain.Index(p)];
    if (rules.IsWaterFrame(cell.tile,cell.subTile)) return true;
    if (rules.IsFlatGround(cell.tile,cell.subTile)) return false;
    const auto* shape=rules.DecodeShape(cell.tile);
    if (elevated && shape && CliffRules::Material(shape->family)) return false;
    if (elevated) if (const auto* joint=rules.DecodeFixture(cell.tile); joint && joint->ports.size()>=3) {
        const auto frame=std::ranges::find(joint->frames,cell.subTile,&CliffFrame::subTile);
        if (frame!=joint->frames.end() && !frame->slope && !frame->elevation) return false;
    }
    if (shape && shape->family==BoundaryFamily::Shore) {
        const auto f=std::ranges::find(shape->frames,cell.subTile,&CliffFrame::subTile);
        if (f!=shape->frames.end() && !f->slope) return WetShoreFrame(*f);
    }
    throw std::runtime_error((elevated ? "blocked under elevated deck at " : "blocked bridge base at ")+Location(p));
}

// An approach can continue onto the raised carriageway of the next
// head. Its mounting wall and shoulders are not a traffic surface.
bool HeadContact(const CliffRules& rules,const MapCell& cell)
{
    const auto head=std::ranges::find(rules.BridgeHeads(),cell.tile,&BridgeHeadShape::Tile);
    if (head==rules.BridgeHeads().end()) return false;
    const auto frame=std::ranges::find(head->frames,cell.subTile,&RampFrame::subTile);
    if (frame==head->frames.end() || !frame->elevation || frame->slope) return false;
    const auto& axis=head->native;
    const auto [x,y]=MapGenWoodBridges::ApproachCell(axis,0,0,0,0);
    const auto d=frame->offset-Point{x,y};
    const int lane=d.x*axis.dy-d.y*axis.dx;
    return std::abs(lane)<=MapGenWoodBridges::RoadHalfWidth;
}

// Check the supporting surface, not the choice of straight or turning art.
void CheckApproach(const BridgeSpan& span,int row,const MapDomain& domain,
    const CliffRules& rules,std::span<const MapCell> cells)
{
    const auto& h=NativeHead(span,row);
    const auto base=HeadOrigin(span,row);
    const auto at=[&](int distance,int lane) {
        const auto [x,y]=MapGenWoodBridges::ApproachCell(h,base.x,base.y,distance,lane);
        return Point{x,y};
    };
    const auto connected=[&](Point a,Point b) {
        if (!domain.Contains(b)) return true; // no seam beyond the physical map edge
        const auto dir=int(std::ranges::find(Direction,b-a)-Direction.begin());
        const auto& first=cells[domain.Index(a)];
        const auto& second=cells[domain.Index(b)];
        return RampEdge(first.elevation,first.slope,dir)==RampEdge(second.elevation,second.slope,dir^2);
    };
    for (int distance=0; distance<Art::HighApproachDepth[span.paved]; ++distance) for (int lane=-1; lane<=1; ++lane) {
        const auto p=at(distance,lane);
        // The head owns its full landing. Beyond it a native road may
        // leave the diamond one lane at a time, just like any open end.
        if (!domain.Contains(p)) {
            if (!distance) throw std::runtime_error("missing approach at "+Location(p));
            continue;
        }
        const auto& cell=cells[domain.Index(p)];
        const auto* shape=rules.DecodeShape(cell.tile);
        if ((!distance && (cell.elevation!=span.level || cell.slope))
            || (!rules.IsFlatGround(cell.tile,cell.subTile) && !rules.DecodeFixture(cell.tile)
                && !HeadContact(rules,cell) && !(shape && (CliffRules::Material(shape->family) ||
                    std::ranges::any_of(shape->frames,[&](const auto& f) {
                        return f.subTile==cell.subTile && IsWalkableBoundaryFrame(f);
                    }))))
            || !connected(p,at(distance-1,lane)) || (lane>-1 && !connected(p,at(distance,lane-1))))
            throw std::runtime_error("discontinuous bridge approach at "+Location(p));
    }
}
}

// A supplemental deck must fit the committed native surface unchanged.
// Keep the same lane and landing checks as the independent map reader.
bool PathBridge::FitsSurface(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells) const
{
    if (span.elevated || span.paved || !optional) return false;
    for (int i=0; i<=span.Length(); ++i) for (int lane=-1; lane<=1; ++lane) {
        const auto& cell=cells[domain.Index(span.At(i,lane))];
        if (cell.overlay!=255 || cell.slope || cell.elevation!=span.level) return false;
    }
    try {
        RequireWater(domain,span,[&](Point p) { return WaterBelow(domain,rules,cells,p,false); });
        for (const auto i : {0,span.Length()}) {
            auto landing=span.Landing(i);
            landing.direct=false;
            CheckLanding(landing,domain,rules,cells);
        }
    } catch (const std::runtime_error&) { return false; }
    return true;
}

std::vector<BridgeSpan> ReadIntactSpans(const MapDomain& domain,const CliffRules& rules,
    std::span<const MapCell> cells,const BridgeSpan* only)
{
    std::vector<BridgeSpan> found;
    std::set<Point> claimed;
    std::size_t covered=0;
    std::set<Point> nativeHeads,paired;
    const auto expected=[&](const BridgeSpan& span,int row) {
        const auto p=HeadOrigin(span,row);
        const auto* match=HeadShape(rules,span,row);
        if (!match || !paired.insert(p).second)
            throw std::runtime_error("unpaired bridge head at "+Location(p));
        for (const auto& frame : match->frames) {
            const auto at=p+frame.offset;
            if (!domain.Contains(at)) throw std::runtime_error("missing bridge head at "+Location(at));
            const auto& cell=cells[domain.Index(at)];
            if (cell.tile!=frame.tile || cell.subTile!=frame.subTile || cell.elevation!=span.Floor()+frame.elevation
                || cell.slope!=frame.slope)
                throw std::runtime_error("invalid bridge head at "+Location(at));
        }
    };
    const auto begin=only ? only->At(only->DeckFirst()) : Point{};
    const auto pastEnd=only ? begin+Point{1,1} : Point{domain.Extent(),domain.Extent()};
    for (int y=begin.y; y<pastEnd.y; ++y) for (int x=begin.x; x<pastEnd.x; ++x) {
        const Point first{x,y};
        if (!domain.Contains(first)) continue;
        const auto& head=cells[domain.Index(first)];
        if (!head.subTile && std::ranges::find(rules.BridgeHeads(),head.tile,&BridgeHeadShape::Tile)!=rules.BridgeHeads().end())
            nativeHeads.insert(first);
        if (!head.subTile) for (bool axis : {false,true}) {
            const auto pier=rules.BridgePier(axis);
            if (!pier.empty() && head.tile==pier.front().tile) nativeHeads.insert(first);
        }
        if (Art::High(head.overlay)) {
            ++covered;
            const bool alongX=Art::HighX(head.overlay);
            const auto step=Direction[alongX ? 1 : 2];
            const auto same=[&](Point p) { return domain.Contains(p) && cells[domain.Index(p)].overlay==head.overlay; };
            const bool paved=Art::PavedHigh(head.overlay);
            const auto pierFrames=rules.BridgePier(alongX);
            const auto pier=[&](Point p) {
                if (!paved || pierFrames.empty() || !domain.Contains(p)) return false;
                const auto& cell=cells[domain.Index(p)];
                if (cell.tile!=pierFrames.front().tile || cell.overlay!=255) return false;
                const auto f=std::ranges::find(pierFrames,cell.subTile,&RampFrame::subTile);
                return f!=pierFrames.end() && f->offset==(alongX ? Point{0,2} : Point{2,0}) && f->elevation==4;
            };
            if (same(first-step) || pier(first-step)) continue;
            const bool left=!domain.Contains(first-step);
            auto past=first;
            std::vector<int> rows;
            for (int offset=left ? 0 : BridgeSpan::HeadDepth; same(past) || pier(past); ++offset,past=past+step)
                if (pier(past)) rows.push_back(offset);
            const bool right=!domain.Contains(past);
            if (left && right) throw std::runtime_error("bridge without a bank at "+Location(first));
            BridgeSpan span{left ? first : first-step-step,right ? past-step : past+step,head.elevation+4,paved,true,
                {},left ? 0 : right ? 1 : -1,std::move(rows)};
            if (!span.NativeExtent())
                throw std::runtime_error("overlong elevated bridge at "+Location(first));
            for (int row : span.piers) {
                const auto base=PierOrigin(span,row);
                if (!paired.insert(base).second) throw std::runtime_error("duplicate bridge pier at "+Location(base));
                for (const auto& f : pierFrames) {
                    const auto at=base+f.offset;
                    if (!domain.Contains(at)) throw std::runtime_error("missing pier frame at "+Location(at));
                    const auto& cell=cells[domain.Index(at)];
                    if (cell.tile!=f.tile || cell.subTile!=f.subTile || cell.elevation!=span.Floor()+f.elevation
                        || cell.slope!=f.slope || (f.elevation && cell.overlay!=255))
                        throw std::runtime_error("invalid pier frame at "+Location(at));
                }
            }
            for (const int row : {0,span.Length()}) {
                if (span.Open(row)) continue;
                const auto origin=HeadOrigin(span,row);
                if (!domain.Contains(origin)) throw std::runtime_error("missing bridge head at "+Location(origin));
                const auto tile=cells[domain.Index(origin)].tile;
                const auto kit=std::ranges::find(rules.BridgeHeads(),tile,&BridgeHeadShape::Tile);
                if (kit==rules.BridgeHeads().end()) throw std::runtime_error("invalid bridge head at "+Location(origin));
                // The rear face has no water-specific TMP. Its first
                // exposed low row, not the reference direction, identifies
                // the bank in the decoded map.
                if (!kit->NeutralBank()) span.SetHead(row,kit->WetBank());
                else {
                    const auto exposed=span.At(row ? span.DeckPast()-1 : span.DeckFirst());
                    // The opposite head may itself own the exposed row.
                    // Use only an exact frame of that already verified kit.
                    const auto* front=row && !span.Open(0) ? HeadShape(rules,span,0) : nullptr;
                    const bool shared=front && std::ranges::any_of(front->frames,[&](const auto& f) {
                        return HeadOrigin(span,0)+f.offset==exposed && !f.elevation && !f.slope;
                    });
                    span.SetHead(row,shared ? front->WetBank() : WaterBelow(domain,rules,cells,exposed,true));
                }
                expected(span,row);
                CheckApproach(span,row,domain,rules,cells);
            }
            for (int row=span.DeckFirst(); row<span.DeckPast(); ++row) for (int lane=-1; lane<=1; ++lane) {
                const auto p=span.At(row,lane);
                if (span.exitSide>=0 && lane && !domain.Contains(p)) continue;
                if (std::ranges::find(span.piers,row)!=span.piers.end()) continue;
                if (!domain.Contains(p) || (!lane && !claimed.insert(p).second))
                    throw std::runtime_error("invalid elevated deck footprint at "+Location(p));
                const auto& cell=cells[domain.Index(p)];
                if (cell.elevation!=span.Floor() || cell.slope
                    || (lane ? cell.overlay!=255 : cell.overlayData!=Art::IntactHighFrame(alongX)))
                    throw std::runtime_error("blocked under elevated deck at "+Location(p));
                // The first low row belongs to the already verified native head.
                if ((span.Open(0) || row!=span.DeckFirst()) && (pierFrames.empty() || cell.tile!=pierFrames.front().tile))
                    WaterBelow(domain,rules,cells,p,true);
            }
            found.push_back(span);
            continue;
        }
        if (!Art::Low(head.overlay)) continue;
        ++covered;
        const bool alongX=Art::LowAlongX(head.overlay);
        if (head.overlayData!=1) continue;
        const bool paved=Art::PavedLow(head.overlay);
        const auto step=Direction[alongX ? 1 : 2];
        const bool left=!domain.Contains(first-step);
        if (left ? !Art::IntactLowDeck(head.overlay,alongX,paved)
                 : Art::LowEnd(head.overlay)!=(alongX ? 94 : 96)) continue;
        auto last=first+step;
        while (domain.Contains(last) && Art::IntactLowDeck(cells[domain.Index(last)].overlay,alongX,paved)) last=last+step;
        const bool right=!domain.Contains(last);
        if (right) last=last-step;
        const BridgeSpan span{first,last,head.elevation,paved,false,{},left ? 0 : right ? 1 : -1};
        if ((left && right) || !span.NativeExtent()) throw std::runtime_error("incomplete deck at "+Location(first));
        for (int row=0; row<=span.Length(); ++row) for (int lane=-1; lane<=1; ++lane) {
            const auto p=span.At(row,lane);
            if (span.exitSide>=0 && lane && !domain.Contains(p)) continue;
            if (!domain.Contains(p) || !claimed.insert(p).second)
                throw std::runtime_error("invalid deck footprint at "+Location(p));
            const auto& cell=cells[domain.Index(p)];
            if (cell.overlayData!=lane+1 || cell.overlay!=RowType(span,row) || cell.elevation!=span.level || cell.slope)
                throw std::runtime_error("invalid bridge lane at "+Location(p));
        }
        RequireWater(domain,span,[&](Point p) { return domain.Contains(p) && WaterBelow(domain,rules,cells,p,false); });
        for (int i : {0,span.Length()}) {
            if (span.Open(i)) continue;
            auto landing=span.Landing(i);
            landing.direct=span.paved;
            CheckLanding(landing,domain,rules,cells);
        }
        found.push_back(span);
    }
    if (only) {
        if (found.size()!=1 || found.front().first!=only->first || found.front().last!=only->last
            || found.front().level!=only->level || found.front().paved!=only->paved
            || found.front().elevated!=only->elevated || found.front().exitSide!=only->exitSide
            || found.front().piers!=only->piers)
            throw std::runtime_error("bridge does not match retained banks at "+Location(begin));
        return found;
    }
    if (nativeHeads!=paired) throw std::runtime_error("orphan bridge head");
    if (claimed.size()!=covered) throw std::runtime_error("orphan bridge overlay");
    return found;
}

void PathBridges::CheckChannels(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells) const
{
    for (const auto& piece : heads) {
        const auto p=piece.origin;
        if (cells[domain.Index(p)].tile!=piece.frames.front().tile)
            throw std::runtime_error("changed bank material at "+Location(p));
    }
    for (const auto& bridge : spans) if (bridge.span.elevated && !bridge.waters.empty())
        RequireWater(domain,bridge.span,[&](Point p) {
            if (!domain.Contains(p)) return false;
            const auto& cell=cells[domain.Index(p)];
            const auto pier=rules.BridgePier(bridge.span.AlongX());
            if (!pier.empty() && cell.tile==pier.front().tile) return false;
            if (std::ranges::find(rules.BridgeHeads(),cell.tile,&BridgeHeadShape::Tile)!=rules.BridgeHeads().end())
                return rules.IsWaterFrame(cell.tile,cell.subTile);
            return WaterBelow(domain,rules,cells,p,true);
        });
}

void CheckGroundBridges(const MapDomain& domain,const CliffRules& rules,std::span<const MapCell> cells,
    const PathGraph& paths,const PathBridges& plan,std::span<const RampPlacement> ramps,std::span<const int> walkable,
    const std::filesystem::path& file,bool requireTravel,std::span<const std::uint8_t> slopes)
{
    const auto spans=ReadBridgeSpans(domain,rules,cells);
    plan.CheckChannels(domain,rules,cells);
    if (spans.size()!=plan.spans.size()) throw std::runtime_error("ground bridge count changed");
    for (const auto& bridge : plan.spans) {
        const auto& span=bridge.span;
        auto structure=span;
        structure.scenic.reset(); // the condition stage follows structural inspection
        if (std::ranges::find(spans,structure)==spans.end()) throw std::runtime_error("bridge moved from "+Location(span.first));
        for (int i : {0,span.Length()}) {
            if (span.Open(i)) continue;
            const auto landing=span.Landing(i);
            if (bridge.Direct(i)) CheckLanding(landing,domain,rules,cells);
            for (int lane=-1; lane<=1; ++lane) {
                const auto [x,y]=landing.ApronCell(lane);
                const Point p{x,y};
                if (walkable[domain.Index(p)]!=span.level)
                    throw std::runtime_error("blocked bridge landing at "+Location(p));
            }
        }
    }
    plan.CheckTravel(paths,LocalWalkGraph(domain,walkable,ramps,slopes),
        requireTravel ? TravelStage::AsBuilt : TravelStage::AsBuiltAdvisory,file);
}

std::vector<BridgeTravel> PathBridges::TravelNetwork(const MapDomain& domain,const PathGraph& paths) const
{
    std::vector<BridgeTravel> network;
    for (const auto& bridge : spans) {
        for (const auto& prior : network)
            if (auto at=bridge.span.Overlap(prior.crossing->span))
                throw std::runtime_error("overlapping decks at "+Location(*at));
        auto& trip=network.emplace_back(&bridge);
        // Ground spans only need the authored users. Elevated highways
        // also measure the complete ordered itinerary for automatic routes.
        if (bridge.span.exitSide<0)
            trip.routes=paths.PassageGoals(domain,bridge.node,!(bridge.span.elevated && bridge.span.paved));
    }
    return network;
}

void PathBridges::CheckTravel(const PathGraph& paths,const LocalWalkGraph& baselineGraph,TravelStage stage,
    const std::filesystem::path& file) const
{
    std::ofstream log,benefit;
    if (!file.empty()) {
        if (std::ranges::any_of(spans,[](const auto& b) { return b.span.elevated && b.span.paved; })) {
            benefit.exceptions(std::ios::failbit|std::ios::badbit);
            benefit.open(file.parent_path()/(PlanningTravel(stage) ? "planned-ground-benefit.tsv" : "ground-benefit.tsv"));
            benefit<<"route\tnode\tfrom-x\tfrom-y\tto-x\tto-y\twithout\twith\tnew-regions\tresult\n";
        }
        log.exceptions(std::ios::failbit|std::ios::badbit);
        log.open(file);
        log<<"node\tfrom-x\tfrom-y\tto-x\tto-y\twithout\twith\tresult\n";
    }
    const auto network=TravelNetwork(baselineGraph.Domain(),paths);
    for (const auto& trip : network) {
        auto issue=trip.Check(baselineGraph,network,stage,log.is_open() ? &log : nullptr,{},
            benefit.is_open() ? &benefit : nullptr);
        if (!issue.empty()) throw std::runtime_error(issue);
    }
}

namespace
{
using Status=LocalWalkGraph::Status;
using Trip=LocalWalkGraph::Trip;

void RecordTravel(std::ostream& out,std::string_view key,Point a,Point b,
    std::optional<Trip> before,std::optional<Trip> after,const char* result,int joined=-1)
{
    out<<key<<'\t'<<a.x<<'\t'<<a.y<<'\t'<<b.x<<'\t'<<b.y<<'\t';
    if (before) out<<before->length;
    out<<'\t';
    if (after) out<<after->length;
    if (joined>=0) {
        out<<'\t';
        if (before) out<<joined;
    }
    out<<'\t'<<result<<'\n';
}

struct HighwayGroup {
    std::string nodes;
    std::vector<Point> gates;
    std::vector<const BridgeSpan*> other;

    std::string Check(const RouteTrip& route,const LocalWalkGraph& terrain,LocalWalkGraph& graph,
        TravelStage stage,std::ostream* log,std::ostream* benefit,bool survey) const
    {
        const auto [start,finish]=route.goals;
        const auto connected=graph.Components();
        // The planning graph is undirected. With no distance report
        // requested its component labels also answer the remote query.
        const auto regionAt=[&](Point p) {
            return graph.Domain().Contains(p) ? connected.label[graph.Index(p)] : 0;
        };
        const auto from=regionAt(start),to=regionAt(finish);
        const bool measure=log || !PlanningTravel(stage);
        const auto actual=measure ? graph.Measure(start,finish) : Trip{};
        // Remote route goals can lie on a tread or beyond a playable
        // approach. In geometry mode measure them for the report, while
        // still checking the actual transit and every gate of the group.
        const bool remote=measure ? actual.status==Status::Reached : (from && from==to);
        const bool advisory=stage==TravelStage::PlanningAdvisory || stage==TravelStage::AsBuiltAdvisory;
        if (!remote && !advisory) {
            // Prefer the blocked end. For disconnected regions identify
            // the end separated from the first landing when possible.
            const auto near=regionAt(gates.front());
            const auto where=from && (!to || (from==near && to!=near)) ? finish : start;
            return "unreachable bridge route at "+Location(where)+" from "+Location(start)+" to "+Location(finish);
        }
        const auto region=connected.label[graph.Index(advisory ? gates.front() : start)];
        if (!region) return "blocked bridge landing at "+Location(gates.front());
        for (const auto at : gates)
            if (connected.label[graph.Index(at)]!=region) return "unreachable bridge landing at "+Location(at);
        const auto a=gates.front(),b=gates.back(),d=b-a;
        const bool distant=gates.size()>2 && d.x*d.x+d.y*d.y>60*60;
        std::optional<Trip> before,after;
        int joined=0;
        if (!distant) {
            auto baseline=terrain;
            for (const auto* span : other) span->Attach(baseline);
            before=baseline.Measure(a,b);
            if (gates.size()==2) {
                // For a single span these are exactly the two endpoints
                // measured above. Only a relay can have additional regions.
                if (before->status==Status::Blocked)
                    return "blocked bridge landing at "+Location(baseline.Level(baseline.Index(a))==MapDomain::Outside ? a : b);
                joined=before->status==Status::Disconnected;
            } else {
                const auto previous=baseline.Components();
                std::set<std::size_t> origins;
                for (const auto at : gates) {
                    const auto id=previous.label[baseline.Index(at)];
                    if (!id) return "blocked bridge landing at "+Location(at);
                    origins.insert(id);
                }
                joined=static_cast<int>(origins.size())-1;
            }
            after=graph.Measure(a,b);
            if (after->status!=Status::Reached || (before->status!=Status::Disconnected && before->status!=Status::Reached))
                return "unreachable bridge route at "+Location(a);
            // Retain the remote endpoint comparison as snapshot evidence
            // only. It never participates in accepting a crossing.
            if (log && !survey) {
                const auto prior=baseline.Measure(start,finish);
                RecordTravel(*log,nodes,start,finish,prior,actual,!remote ? "unreachable" :
                    prior.status==Status::Disconnected ? "connected" :
                    prior.length>actual.length ? "shortened" : "reachable");
            }
        } else if (log && !survey) RecordTravel(*log,nodes,start,finish,{},actual,remote ? "reachable" : "unreachable");
        const bool shorter=!distant && before->status==Status::Reached && after->length<before->length;
        const bool insufficient=!route.drawn && PlanningTravel(stage) && !distant && !joined && !shorter;
        const char* result=distant ? "long-relay" : joined ? "connected" : route.drawn ? "required" : shorter ? "shortened" :
            insufficient ? "insufficient" : "reachable";
        if (survey && log) RecordTravel(*log,nodes,a,b,before,after,result);
        if (benefit) {
            *benefit<<route.route<<'\t';
            RecordTravel(*benefit,nodes,a,b,before,after,result,joined);
        }
        return insufficient && stage==TravelStage::Planning ? "insufficient bridge saving at "+Location(a) : std::string{};
    }
};
}

std::string BridgeTravel::Check(const LocalWalkGraph& terrain,std::span<const BridgeTravel> network,
    TravelStage stage,std::ostream* log,std::string_view survey,std::ostream* benefit) const
{
    const auto& bridge=*crossing;
    const auto& span=bridge.span;
    // A route with a permanent break consists of several live approaches.
    // Test their gates locally. They cannot claim end-to-end time savings.
    const bool interrupted=std::ranges::any_of(network,[&](const BridgeTravel& other) {
        return other.crossing->span.scenic && std::ranges::any_of(routes,[&](const RouteTrip& r) {
            return std::ranges::find(other.routes,r.route,&RouteTrip::route)!=other.routes.end();
        });
    });
    const bool wholeRoute=span.elevated && span.paved && !interrupted;
    // The physical deck and its mouths are verified over the whole map.
    // A walking distance exists only between two playable gates.
    const auto& domain=terrain.Domain();
    const auto first=span.At(-1),last=span.At(span.Length()+1);
    const auto local=[&](const BridgeSpan& deck) {
        return deck.exitSide<0 && domain.InsideLocalSize(deck.At(-1),deck.level)
            && domain.InsideLocalSize(deck.At(deck.Length()+1),deck.level);
    };
    if (span.scenic) {
        if (log) RecordTravel(*log,std::to_string(bridge.node),first,last,{},{},"scenic");
        return {};
    }
    if (!local(span)) {
        for (auto gate : {first,last})
            if (domain.InsideLocalSize(gate,span.level) && terrain.Level(int(domain.Index(gate)))!=span.level)
                return "blocked exit approach at "+Location(gate);
        if (log) RecordTravel(*log,std::to_string(bridge.node),span.Open(0) ? span.first : first,
            span.Open(span.Length()) ? span.last : last,{},{},span.exitSide>=0 ? "exit" : "outside-local");
        return {};
    }
    if (wholeRoute && routes.empty()) return "unused bridge at "+Location(span.first);
    auto graph=terrain;
    for (const auto& other : network) if (other.crossing!=crossing) other.crossing->span.Attach(graph);
    for (int side=0; side<2; ++side) if (const auto& stop=bridge.nearby[side]) {
        const auto landing=span.Landing(side ? span.Length() : 0);
        const auto at=side ? last : first;
        if (stop->Mouth().facing!=FacingFromOctant(landing.dir)
            || graph.Measure(at,stop->terminal).status!=LocalWalkGraph::Status::Reached)
            return "unreachable bank service at "+Location(at);
    }
    const auto approach=wholeRoute ? LocalWalkGraph::Trip{} : graph.Measure(first,last);
    span.Attach(graph);
    const auto after=graph.Measure(first,last);
    if (after.length!=span.Length()+2) return "bridge transit failed at "+Location(first);
    const bool required=(!span.paved && !span.elevated && !bridge.optional) ||
        std::ranges::any_of(routes,&RouteTrip::drawn);
    // The access survey identifies physical spans by network index
    // before cuts have assigned nodes. Bound routes use the node IDs.
    const auto label=[&](const BridgeTravel& trip) {
        return std::to_string(survey.empty() ? trip.crossing->node : std::size_t(&trip-network.data()));
    };
    const auto key=std::string(survey)+label(*this);
    if (!wholeRoute) {
        if (approach.status!=Status::Disconnected && approach.status!=Status::Reached) {
            const auto where=terrain.Level(terrain.Index(first))==MapDomain::Outside ? first : last;
            return "unreachable bridge route at "+Location(where)+" from "+Location(first)+" to "+Location(last);
        }
        const bool reject=PlanningTravel(stage) && !required
            && !BridgeBenefit(approach,after,span.paved,span.elevated);
        if (log) RecordTravel(*log,key,first,last,approach,after,approach.status==Status::Disconnected
            ? "connected" : required ? "required" : reject ? "insufficient" :
            after.length<approach.length ? "shortened" : "reachable");
        if (reject && stage==TravelStage::Planning)
            return "insufficient bridge saving at "+Location(first)+" saving="+std::to_string(approach.length-after.length)
                +" required="+std::to_string(RequiredBridgeSaving(span.paved,span.elevated));
        return {};
    }

    // Physical registration order need not agree with any one user's
    // itinerary. Read its first entrance and last exit in reference order.
    for (const auto& route : routes) {
        HighwayGroup group;
        struct Crossing { const BridgeTravel* trip; std::array<Point,2> gates; };
        std::map<std::size_t,Crossing> ordered;
        for (const auto& other : network) {
            const auto& deck=other.crossing->span;
            const auto ref=std::ranges::find(other.routes,route.route,&RouteTrip::route);
            // An off-play approach has no vertex in the walking graph.
            // Its physical deck and local gate are checked above.
            if (!deck.elevated || !deck.paved || !local(deck) || ref==other.routes.end()) {
                group.other.push_back(&deck);
                continue;
            }
            std::array gates{deck.At(-1),deck.At(deck.Length()+1)};
            if (ref->reverse) std::swap(gates[0],gates[1]);
            if (!ordered.try_emplace(ref->order,&other,gates).second) return "ambiguous bridge order at "+Location(first);
        }
        if (ordered.empty()) return "missing bridge group at "+Location(first);
        if (route.order!=ordered.begin()->first) continue;
        group.nodes=survey;
        for (const auto& [order,member] : ordered) {
            if (!group.gates.empty()) group.nodes+=",";
            group.nodes+=label(*member.trip);
            group.gates.insert(group.gates.end(),member.gates.begin(),member.gates.end());
        }
        if (auto issue=group.Check(route,terrain,graph,stage,log,benefit,!survey.empty()); !issue.empty()) return issue;
    }
    return {};
}
}
