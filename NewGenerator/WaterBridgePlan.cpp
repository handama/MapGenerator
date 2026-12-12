#include "WaterBridgePlan.h"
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

void AddBridgeFrames(LocalWalkGraph& graph,const WaterBridgePlacement& bridge)
{
    for (const auto& frame : bridge.shape->frames)
        graph.SetLevel(bridge.origin+frame.offset,LocalWalkGraph::FrameLevel(frame,bridge.datum));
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
    // A route of at most 20 steps can only pass cells this close to both banks.
    return distanceToBank(landings_[0])+distanceToBank(landings_[1])<=MaximumInsufficientRoute;
}

std::string_view WaterBridgeRoute::Issue(LocalWalkGraph& walking) const
{
    const auto& [nearLandings,farLandings]=landings_;
    if (walking.Distance(nearLandings,farLandings,CrossingLength)!=CrossingLength)
        return "WaterBridge lost its five-cell crossing";
    if (walking.Distance(nearLandings,farLandings,MaximumInsufficientRoute,wetDeck_)>=0)
        return "WaterBridge bypass saves 15 cells or fewer";
    return {};
}

std::vector<WaterBridgePlacement> PlanWaterBridges(const HeightField& ground,WaterPlan& water,CurveRegionValues& wet,
    const CliffRules& rules,const RampPlan& ramps,int connectivity,std::uint32_t seed,
    std::ostream* surveyLog)
{
    std::vector<WaterBridgePlacement> result;
    if (!connectivity || wet.empty() || rules.WaterBridges().empty()) return result;
    if (surveyLog) *surveyLog << "x\ty\topen-water-width\troute-before\tstatus\treason\n";
    const auto wetAt=[&](Point at) { return ground.Contains(at) ? wet[ground.Index(at)] : -1; };
    auto protectedCells=water.protectedSurface;
    protectedCells.resize(wet.size());
    for (std::size_t i=0; i<ramps.keepElevation.size(); ++i) protectedCells[i]=protectedCells[i] || ramps.keepElevation[i];
    for (const auto& river : water.regions) {
        const auto protect=[&](const auto& route) {
            for (const auto at : route) if (ground.Contains(at)) protectedCells[ground.Index(at)]=true;
        };
        protect(river.course);
        for (const auto& branch : river.tributaries) protect(branch);
        for (const auto& course : river.joinedRivers) protect(course);
    }
    struct Seat { Point origin; const WaterBridgeShape* shape; int region, width; unsigned rank; };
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
            bool fits=true;
            for (int lane=0; lane<2; ++lane) {
                for (int depth=1; depth<=width; ++depth) fits&=wetAt(at(lane,depth))==region;
                for (int depth : {-1,0,width+1,width+2}) fits&=wetAt(at(lane,depth))==0;
            }
            for (int lane : {-1,2}) for (int depth : {1,2}) fits&=wetAt(at(lane,depth))==region;
            if (fits) seats.push_back({origin,&shape,region,width,rank});
        }
    }
    std::ranges::sort(seats,[](const Seat& a,const Seat& b) { return std::tie(a.width,a.rank)<std::tie(b.width,b.rank); });
    const auto bankIndex=[&] {
        BankEdges edges;
        for (std::size_t id=0; id<water.shores.size(); ++id) {
            const auto& shore=water.shores[id];
            for (int i=1; i+1<static_cast<int>(shore.Edges().size()); ++i) edges.emplace(shore.Edges()[i],std::pair{id,i});
        }
        return edges;
    };
    if (seats.empty()) return result;
    auto edges=bankIndex();
    const std::vector<RampPlacement> walkingRamps(ramps.ramps.begin(),ramps.ramps.end());
    LocalWalkGraph travel(ground,wet,walkingRamps);
    for (const auto& seat : seats) {
        if (result.size()==2) break;
        if (std::ranges::any_of(result,[&](const WaterBridgePlacement& bridge) {
            const auto distance=bridge.origin-seat.origin;
            return std::max(std::abs(distance.x),std::abs(distance.y))<CrossingSpacing;
        })) continue;
        const auto& shape=*seat.shape;
        const auto at=[&](int lane,int depth) { return seat.origin+shape.Offset(lane,depth); };
        const int datum=ground.Level(seat.origin);
        const auto fits=[&](Point point) {
            return ground.Contains(point) && ground.Level(point)==datum && ground.InsideLocalSize(point,datum)
                && (ramps.keepElevation.empty() || !ramps.keepElevation[ground.Index(point)]);
        };
        WaterBridgePlacement bridge{&shape,seat.origin,datum,seat.width-2,-1,{},
            {{{at(0,-1),at(1,-1)},{at(0,4),at(1,4)}}}};
        if (!std::ranges::all_of(shape.frames,[&](const CliffFrame& frame) { return fits(seat.origin+frame.offset); })
            || !std::ranges::all_of(bridge.landings,[&](const auto& bank) { return std::ranges::all_of(bank,fits); })) continue;
        auto first=BankInsertion(shape,seat.origin,0,{},datum,edges,water.shores);
        auto second=BankInsertion(shape,seat.origin,1,shape.Offset(0,seat.width-2),datum,edges,water.shores);
        if (!first || !second || water.shores[first->connection.contour].waterRegion!=static_cast<std::size_t>(seat.region)
            || water.shores[second->connection.contour].waterRegion!=static_cast<std::size_t>(seat.region)) continue;
        const auto& [nearLandings,farLandings]=bridge.landings;
        if (travel.Distance(nearLandings,farLandings,MaximumInsufficientRoute)>=0) continue;
        auto trial=ground;
        auto banks=water.shores;
        auto trialWet=wet;
        std::array inserts{std::move(*first),std::move(*second)};
        for (std::size_t bank=0; bank<inserts.size(); ++bank)
            for (const auto landing : bridge.landings[bank])
                inserts[bank].landingClearance.push_back({landing,datum,0});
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
        for (const auto& frame : shape.frames) {
            const int depth=shape.Depth(frame.offset);
            matches&=trialWet[ground.Index(seat.origin+frame.offset)]==(depth==1 || depth==2 ? seat.region : 0);
        }
        if (!matches) continue;
        LocalWalkGraph trialTravel(trial,trialWet,walkingRamps);
        for (const auto& built : result) AddBridgeFrames(trialTravel,built);
        AddBridgeFrames(trialTravel,bridge);
        auto issue=WaterBridgeRoute(trial,bridge).Issue(trialTravel);
        for (const auto& built : result) if (issue.empty()) issue=WaterBridgeRoute(trial,built).Issue(trialTravel);
        if (!issue.empty()) {
            if (surveyLog) *surveyLog << seat.origin.x << '\t' << seat.origin.y << '\t' << bridge.originalWidth
                << "\t\trejected\t" << issue << '\n';
            continue;
        }
        bridge.routeBefore=travel.Distance(nearLandings,farLandings);
        // Both approaches and the footprint are ready. Native pieces join
        // these ports only when the confirmed structure reaches paving.
        for (auto& built : result) for (auto& bank : built.banks)
            bank.cut=LocateFixedCurveCut(banks[bank.contour],bank.ports);
        result.push_back(bridge);
        if (surveyLog) *surveyLog << seat.origin.x << '\t' << seat.origin.y << '\t' << bridge.originalWidth << '\t'
            << bridge.routeBefore << "\taccepted\t\n";
        water.shores=std::move(banks);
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
    std::span<const WaterBridgePlacement> bridges)
{
    if (bridges.empty()) return;
    LocalWalkGraph travel(domain,walkable,ramps);
    for (const auto& bridge : bridges) {
        const auto issue=WaterBridgeRoute(domain,bridge).Issue(travel);
        if (!issue.empty()) throw std::runtime_error(std::string(issue)+" at "
            +std::to_string(bridge.origin.x)+","+std::to_string(bridge.origin.y));
    }
}
}
