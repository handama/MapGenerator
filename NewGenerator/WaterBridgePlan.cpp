#include "WaterBridgePlan.h"
#include "FixedSpaceProjection.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/WalkConnectivity.h"

#include <algorithm>
#include <map>
#include <ostream>
#include <stdexcept>
#include <tuple>

namespace NewGenerator
{
namespace
{
constexpr int CrossingLength=5, MinimumSaving=15, CrossingSpacing=36;
constexpr int MaximumInsufficientRoute=CrossingLength+MinimumSaving;
constexpr int BankApproachLength=2;

WaterBridgePlacement PlaceBridge(const WaterBridgeShape& shape,Point origin,int level,int width)
{
    const auto at=[&](int lane,int depth) { return origin+shape.Offset(lane,depth); };
    return {&shape,origin,level,width-2,-1,{},{{{at(0,-1),at(1,-1)},{at(0,4),at(1,4)}}}};
}

using BankEdges=std::map<RimEdge,std::pair<std::size_t,int>>;

std::optional<CurveInsertion> BankInsertion(const WaterBridgeShape& shape,Point origin,int bank,Point oldOffset,
    int datum,const BankEdges& edges,std::span<const Contour> shores)
{
    const auto entry=At(shape.ports[bank][0],origin),exit=At(shape.ports[bank][1],origin);
    const int outward=CliffOutward(entry);
    const RimEdge first{entry.cell,outward},last{exit.cell,outward};
    const auto a=edges.find({first.high+oldOffset,outward}),b=edges.find({last.high+oldOffset,outward});
    if (a==edges.end() || b==edges.end() || a->second.first!=b->second.first || a->second.second+1!=b->second.second)
        return {};
    const auto id=a->second.first;
    const int before=a->second.second-BankApproachLength,past=b->second.second+BankApproachLength;
    if (before<1 || past+1>=static_cast<int>(shores[id].Edges().size())) return {};
    // Keep a straight approach and a free continuation on both sides.
    // This describes the guide geometry before selecting any shore pieces.
    const auto inlet=ApproachEdge(entry,BankApproachLength),outlet=ApproachEdge(exit,BankApproachLength);
    CurveInsertion insertion{{id,datum,{before,past},{PortAtEdge(inlet,true),PortAtEdge(outlet,false)},BankApproachLength},
        {inlet,ApproachEdge(entry,1),first,last,ApproachEdge(exit,1),outlet},{},{}};
    for (const auto& edge : insertion.replacement) {
        insertion.reservation.push_back(edge.high);
        insertion.reservation.push_back(edge.Low());
    }
    return insertion;
}
}

// Use the same sockets, straight arms and dry landings for displacement
// and publication. No ordinary bank image is selected here.
FixedSpace WaterBridgePlacement::Space() const
{
    FixedSpace space;
    for (const auto& frame : shape->frames) space.Occupy(origin+frame.offset);
    for (const auto& bank : landings) space.landings.Add(datum,{bank.begin(),bank.end()});
    const auto& profile=ProfileFor(BoundaryFamily::Shore);
    for (const auto& bank : shape->ports) for (auto port : bank) {
        port=At(port,origin);
        space.ReservePort(port,datum,datum,{},profile.needsFlatApron,BankApproachLength);
    }
    return space;
}

WaterBridgeRoute::WaterBridgeRoute(const MapDomain& domain,const WaterBridgePlacement& bridge)
    : landings_(bridge.landings)
{
    std::size_t next=0;
    for (const int lane : {0,1}) for (const int depth : {1,2})
        wetDeck_[next++]=static_cast<int>(domain.Index(bridge.origin+bridge.shape->Offset(lane,depth)));
}

bool WaterBridgeRoute::CouldChangeAt(Point at) const
{
    const auto distance=[&](Point landing) { return std::abs(at.x-landing.x)+std::abs(at.y-landing.y); };
    const auto distanceToBank=[&](const std::array<Point,2>& bank) {
        return std::min(distance(bank[0]),distance(bank[1]));
    };
    return distanceToBank(landings_[0])+distanceToBank(landings_[1])<=CrossingLength;
}

std::string_view WaterBridgeRoute::CrossingIssue(LocalWalkGraph& walking) const
{
    const auto& [nearLandings,farLandings]=landings_;
    if (walking.Distance(nearLandings,farLandings,CrossingLength)!=CrossingLength)
        return "WaterBridge lost its five-cell crossing";
    return {};
}

std::string_view WaterBridgeRoute::Issue(LocalWalkGraph& walking) const
{
    if (auto issue=CrossingIssue(walking); !issue.empty()) return issue;
    const auto& [nearLandings,farLandings]=landings_;
    if (walking.Distance(nearLandings,farLandings,MaximumInsufficientRoute,wetDeck_)>=0)
        return "WaterBridge bypass saves 15 cells or fewer";
    return {};
}

std::vector<WaterBridgePlacement> PlanWaterBridges(HeightField& ground,WaterPlan& water,CurveRegionValues& wet,
    const CliffRules& rules,std::span<const PlannedRamp> ramps,const std::vector<bool>& occupied,
    int connectivity,std::uint32_t seed,
    std::ostream* surveyLog)
{
    std::vector<WaterBridgePlacement> result;
    if (!connectivity || wet.empty() || rules.WaterBridges().empty()) return result;
    // A ford on one of several copies of a shore is not a local detail.
    // Island and valley crossings are allocated by the grouped bank survey.
    if (ground.symmetry.Enabled() && !water.primary.empty()) return result;
    if (surveyLog) *surveyLog << "x\ty\topen-water-width\troute-before\tstatus\treason\n";
    const auto wetAt=[&](Point at) { return ground.Contains(at) ? wet[ground.Index(at)] : -1; };
    auto protectedCells=water.FixtureLocks(ground);
    protectedCells.resize(wet.size());
    for (std::size_t i=0; i<occupied.size(); ++i) protectedCells[i]=protectedCells[i] || occupied[i];
    ProtectWaterEndpoints(ground,water,protectedCells);
    struct Seat { Point origin; const WaterBridgeShape* shape; int region, width; unsigned rank; Point delta{}; bool crowded=false; };
    std::vector<Seat> seats;
    for (const auto& shore : water.shores) {
        const auto region=static_cast<int>(shore.waterRegion);
        if (shore.heightStep || water.regions[region-1].course.empty()) continue;
        for (const auto& edge : shore.Edges()) for (const auto& shape : rules.WaterBridges()) {
            const auto port=shape.ports[0][0];
            if (edge.outward!=CliffOutward(port)) continue;
            const auto origin=edge.high-port.cell;
            const unsigned rank=CoordinateHash(origin.x,origin.y,seed^0x77627267u);
            if (rank%100>=static_cast<unsigned>(connectivity)) continue;
            const auto at=[&](int lane,int depth) { return origin+shape.Offset(lane,depth); };
            int width=0;
            while (width<4 && wetAt(at(0,width+1))==region) ++width;
            // Two native wet bank frames account for two cells of the
            // planned water cross-section before the open channel starts.
            if (width<2 || width>3 || wetAt(at(1,width+1)) || wetAt(at(0,width+1))) continue;
            if (!water.AllowsLink(ground,at(0,0),at(0,width+1))) continue;
            bool fits=true;
            for (int lane=0; lane<2; ++lane) {
                for (int depth=1; depth<=width; ++depth) fits&=wetAt(at(lane,depth))==region;
                for (int depth : {-1,0,width+1,width+2}) fits&=wetAt(at(lane,depth))==0;
            }
            for (int lane : {-1,2}) for (int depth : {1,2}) fits&=wetAt(at(lane,depth))==region;
            if (fits) seats.push_back({origin,&shape,region,width,rank});
        }
    }
    if (seats.empty()) return result;
    auto roadSpace=ground.fixtures.GroundSpace();
    if (!occupied.empty()) for (int y=0; y<ground.Extent(); ++y) {
        const auto [first,last]=ground.AxisRange(y);
        for (int x=first; x<=last; ++x)
            if (occupied[ground.Index({x,y})]) roadSpace.clearance.insert({x,y});
    }
    const FixedSpaceProjection claims(roadSpace);
    const auto project=[&](const Seat& seat)->std::optional<Point> {
        const auto& shape=*seat.shape;
        const auto space=PlaceBridge(shape,seat.origin,ground.Level(seat.origin),seat.width).Space();
        // If the body already fits, a shared landing is still a
        // possible answer. Prefer the same projection with its actual
        // socket approaches free, retaining the original when confined.
        const bool seated=roadSpace.Fits(space);
        if (seated && roadSpace.AllowsApproaches(space) && !roadSpace.CrowdsApron(space)) return Point{};
        const auto rows=claims.ClearOffsets(space,seated);
        FixedOffsets offsets{rows,space};
        const auto available=[&](Point d) {
            const int datum=ground.Level(seat.origin);
            for (auto p : space.body) {
                const auto q=p+d;
                if (!ground.Contains(q) || !ground.InsideLocalSize(q,datum) || ground.Level(q)!=datum
                    || (!occupied.empty() && occupied[ground.Index(q)])) return false;
            }
            return true;
        };
        std::optional<Point> nearest;
        for (auto axis : {shape.crossing,shape.alongBank}) for (int sign : {-1,1})
            if (auto d=offsets.Project(axis,sign,false,available); d && (!nearest ||
                std::abs(d->x)+std::abs(d->y)<std::abs(nearest->x)+std::abs(nearest->y))) nearest=d;
        if (!nearest && seated) return Point{};
        return nearest;
    };
    std::size_t accepted=0;
    for (auto seat : seats) {
        const auto d=project(seat);
        if (!d) {
            if (surveyLog) *surveyLog<<seat.origin.x<<'\t'<<seat.origin.y<<'\t'<<seat.width-2
                <<"\t\trejected\tfixed space unavailable\n";
            continue;
        }
        seat.delta=*d;
        const auto origin=seat.origin+*d;
        const auto bridge=PlaceBridge(*seat.shape,origin,ground.Level(seat.origin),seat.width);
        const auto space=bridge.Space();
        seat.crowded=!roadSpace.AllowsApproaches(space) || roadSpace.CrowdsApron(space);
        seats[accepted++]=seat;
    }
    seats.resize(accepted);
    const auto order=[](const Seat& a) { return std::tuple{a.crowded,std::abs(a.delta.x)+std::abs(a.delta.y),a.width,a.rank}; };
    std::ranges::sort(seats,{},order);
    const auto bankIndex=[&] {
        BankEdges edges;
        for (std::size_t id=0; id<water.shores.size(); ++id) {
            const auto& shore=water.shores[id];
            for (int i=1; i+1<static_cast<int>(shore.Edges().size()); ++i) edges.emplace(shore.Edges()[i],std::pair{id,i});
        }
        return edges;
    };
    auto edges=bankIndex();
    const std::vector<RampPlacement> walkingRamps(ramps.begin(),ramps.end());
    LocalWalkGraph travel(ground,wet,walkingRamps);
    std::set<std::pair<Point,Point>> examined;
    for (auto seat : seats) {
        if (result.size()==2) break;
        const auto& shape=*seat.shape;
        const auto sourceOffset=Point{}-seat.delta;
        seat.origin=seat.origin+seat.delta;
        if (!examined.emplace(seat.origin,shape.crossing).second) continue;
        const auto spaced=[&](Point at) {
            return std::ranges::none_of(result,[&](const WaterBridgePlacement& bridge) {
                const auto distance=bridge.origin-at;
                return std::max(std::abs(distance.x),std::abs(distance.y))<CrossingSpacing;
            });
        };
        if (!spaced(seat.origin)) continue;
        const int datum=ground.Level(seat.origin);
        const auto fits=[&](Point point) {
            return ground.Contains(point) && ground.Level(point)==datum && ground.InsideLocalSize(point,datum)
                && (occupied.empty() || !occupied[ground.Index(point)]);
        };
        const auto bridgeFits=[&](const WaterBridgePlacement& b) {
            return roadSpace.Fits(b.Space())
                && std::ranges::all_of(shape.frames,[&](const CliffFrame& f) { return fits(b.origin+f.offset); })
                && std::ranges::all_of(b.landings,[&](const auto& bank) { return std::ranges::all_of(bank,fits); });
        };
        auto bridge=PlaceBridge(shape,seat.origin,datum,seat.width);
        if (!bridgeFits(bridge)) continue;
        // Offsetting a bridge can change its receiving bank. Check every
        // final landing against the originating access group as well.
        if (!water.islandGroups.empty() && !std::ranges::all_of(bridge.landings,[&](const auto& bank) {
                return std::ranges::all_of(bank,[&](Point q) {
                    return water.AllowsLink(ground,seat.origin+sourceOffset,q);
                });
            })) continue;
        auto first=BankInsertion(shape,seat.origin,0,sourceOffset,datum,edges,water.shores);
        auto second=BankInsertion(shape,seat.origin,1,sourceOffset+shape.Offset(0,seat.width-2),datum,edges,water.shores);
        if (!first || !second || water.shores[first->connection.contour].waterRegion!=static_cast<std::size_t>(seat.region)
            || water.shores[second->connection.contour].waterRegion!=static_cast<std::size_t>(seat.region)) continue;
        std::array inserts{std::move(*first),std::move(*second)};
        const auto shift=AlignCurveApproaches(water.shores,inserts,roadSpace);
        if (shift!=Point{}) {
            auto moved=PlaceBridge(shape,seat.origin+shift,datum,seat.width);
            // An optional crossing must not leave the existing arm
            // behind its own straight mate. Keep the aligned placement
            // or continue with another candidate from the same survey.
            if (!spaced(moved.origin) || !bridgeFits(moved) || !roadSpace.AllowsApproaches(moved.Space())) {
                if (surveyLog) *surveyLog<<seat.origin.x<<'\t'<<seat.origin.y<<'\t'<<bridge.originalWidth
                    <<"\t\trejected\tunable to align declared fixture approaches\n";
                continue;
            }
            bridge=std::move(moved);
            seat.origin=bridge.origin;
            seat.delta=seat.delta+shift;
            for (auto& insert : inserts) insert.Translate(shift);
        }
        const auto& [nearLandings,farLandings]=bridge.landings;
        if (seat.delta==Point{} && travel.Distance(nearLandings,farLandings,MaximumInsufficientRoute)>=0) continue;
        auto trial=ground;
        auto banks=water.shores;
        auto trialWet=wet;
        // The two oriented seams meet the bridge at its native ports.
        // The outer landings are its only additional ground contacts.
        for (std::size_t bank=0; bank<inserts.size(); ++bank)
            for (const auto landing : bridge.landings[bank])
                inserts[bank].sides[BoundaryProfile::RightLayer].landings.push_back(landing);
        if (!ConnectCurveInsertions(trial,banks,inserts,CliffPortApproach,protectedCells,&trialWet)) continue;
        bool matches=true;
        for (std::size_t i=0; i<inserts.size(); ++i) {
            auto binding=inserts[i].connection;
            const auto& bank=banks[binding.contour];
            if (binding.cut.last-binding.cut.first!=2*BankApproachLength+1) { matches=false; break; }
            binding.cut.first+=BankApproachLength;
            binding.cut.last-=BankApproachLength;
            binding.ports={At(shape.ports[i][0],seat.origin),At(shape.ports[i][1],seat.origin)};
            ConfirmCurveConnection(trial,bank,binding);
            bridge.banks[i]=binding;
        }
        if (!matches) continue;
        auto adjusted=water;
        RejoinBankEdits(trial,adjusted,banks);
        if (!std::ranges::all_of(adjusted.regions,[&](const WaterBody& b) { return WaterBodyConnected(trial,b); })) continue;
        LocalWalkGraph trialTravel(trial,trialWet,walkingRamps);
        for (const auto& built : result) trialTravel.Attach(built);
        const auto before=seat.delta==Point{} ? travel.Distance(nearLandings,farLandings) : trialTravel.Distance(nearLandings,farLandings);
        if (before>=0 && before<=MaximumInsufficientRoute) continue;
        trialTravel.Attach(bridge);
        auto issue=WaterBridgeRoute(trial,bridge).Issue(trialTravel);
        for (const auto& built : result) if (issue.empty()) issue=WaterBridgeRoute(trial,built).Issue(trialTravel);
        if (!issue.empty()) {
            if (surveyLog) *surveyLog << seat.origin.x << '\t' << seat.origin.y << '\t' << bridge.originalWidth
                << "\t\trejected\t" << issue << '\n';
            continue;
        }
        bridge.routeBefore=before;
        // Both approaches and the footprint are ready. Native pieces join
        // these ports only when the confirmed structure reaches paving.
        result.push_back(bridge);
        // Rejoining may rotate, split or reorder the visible arcs.
        // Their original indices are not anchors. Only the ports are.
        for (auto& built : result) for (auto& bank : built.banks) {
            if (bank.contour>=adjusted.shores.size()
                || adjusted.shores[bank.contour].Edges()!=banks.at(bank.contour).Edges()) {
                const auto edge=ApproachEdge(bank.ports[0],0);
                const auto it=std::ranges::find_if(adjusted.shores,[&](const Contour& c) {
                    return std::ranges::find(c.Edges(),edge)!=c.Edges().end();
                });
                if (it==adjusted.shores.end()) throw std::logic_error("lost the native bank of a fixed fixture");
                bank.contour=it-adjusted.shores.begin();
            }
            bank.cut=LocateFixedCurveCut(adjusted.shores.at(bank.contour),bank.ports);
            ConfirmCurveConnection(trial,adjusted.shores.at(bank.contour),bank);
        }
        if (surveyLog) {
            *surveyLog<<seat.origin.x<<'\t'<<seat.origin.y<<'\t'<<bridge.originalWidth<<'\t'<<bridge.routeBefore<<"\taccepted\t";
            if (seat.delta!=Point{}) *surveyLog<<"projected from "<<seat.origin.x-seat.delta.x<<','<<seat.origin.y-seat.delta.y;
            *surveyLog<<'\n';
        }
        auto space=bridge.Space();
        roadSpace.Add(space);
        ground.fixtures.Set({FixtureId::WaterBridge,result.size()-1},std::move(space));
        water=std::move(adjusted);
        wet=std::move(trialWet);
        for (const auto& frame : shape.frames) protectedCells[ground.Index(seat.origin+frame.offset)]=true;
        for (const auto& insert : inserts) for (const auto point : insert.reservation)
            protectedCells[ground.Index(point)]=true;
        for (const auto& bank : bridge.landings) for (const auto landing : bank)
            protectedCells[ground.Index(landing)]=true;
        edges=bankIndex();
        travel=std::move(trialTravel);
    }
    return result;
}

void CheckWaterBridgeRoutes(const MapDomain& domain,std::span<const int> walkable,std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges,std::span<const std::uint8_t> slopes)
{
    if (bridges.empty()) return;
    LocalWalkGraph travel(domain,walkable,ramps,slopes);
    for (const auto& bridge : bridges) {
        const auto issue=WaterBridgeRoute(domain,bridge).CrossingIssue(travel);
        if (!issue.empty()) throw std::runtime_error(std::string(issue)+" at "
            +std::to_string(bridge.origin.x)+","+std::to_string(bridge.origin.y));
    }
}
}
