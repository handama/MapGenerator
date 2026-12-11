#include "WaterBridgePlan.h"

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
constexpr int BankApproachLength=2;

class LandTravel {
public:
    template<class WetAt,class Ramp>
    LandTravel(const HeightField& ground,WetAt wet,std::span<const Ramp> ramps)
        : ground_(ground),levels_(static_cast<std::size_t>(ground.Extent())*ground.Extent(),HeightField::Outside),
          seen_(levels_.size())
    {
        for (int y=0; y<ground.Extent(); ++y) for (int x=0; x<ground.Extent(); ++x) {
            const Point at{x,y};
            if (ground.Contains(at) && ground.InsideLocalSize(at,ground.Level(at)) && !wet(at))
                levels_[ground.Index(at)]=ground.Level(at);
        }
        for (const auto& ramp : ramps) if (RampWalkInsideLocalSize(ground,ramp)) {
            const auto walk=RampWalk(ramp);
            for (std::size_t i=1; i<walk.size(); ++i) {
                links_[ground.Index(walk[i-1])].push_back(walk[i]);
                links_[ground.Index(walk[i])].push_back(walk[i-1]);
            }
        }
    }

    void AddBridge(const WaterBridgePlacement& bridge)
    {
        for (const auto& frame : bridge.shape->frames)
            levels_[ground_.Index(bridge.origin+frame.offset)]=bridge.datum;
    }

    int Distance(const std::array<std::array<Point,2>,2>& landings,int limit=-1)
    {
        ++search_;
        queue_.clear();
        const auto visit=[&](Point at,int distance) {
            const auto index=ground_.Index(at);
            if (seen_[index]==search_) return;
            seen_[index]=search_;
            queue_.emplace_back(at,distance);
        };
        for (const auto start : landings[0]) visit(start,0);
        for (std::size_t i=0; i<queue_.size(); ++i) {
            const auto [at,distance]=queue_[i];
            if (std::ranges::find(landings[1],at)!=landings[1].end()) return distance;
            if (distance==limit) continue;
            const auto index=ground_.Index(at);
            const int datum=levels_[index];
            if (datum!=HeightField::Outside) for (const auto direction : Direction) {
                const auto next=at+direction;
                if (ground_.Contains(next) && levels_[ground_.Index(next)]==datum) visit(next,distance+1);
            }
            if (const auto link=links_.find(index); link!=links_.end())
                for (const auto next : link->second) visit(next,distance+1);
        }
        return -1;
    }

private:
    const HeightField& ground_;
    std::vector<int> levels_;
    std::map<std::size_t,std::vector<Point>> links_;
    std::vector<unsigned> seen_;
    unsigned search_=0;
    std::vector<std::pair<Point,int>> queue_;
};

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
    if (before<1 || past+1>=static_cast<int>(shores[id].edges.size())) return {};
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
        if (water.regions[region-1].course.empty()) continue;
        for (const auto& edge : shore.edges) for (const auto& shape : rules.WaterBridges()) {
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
            for (int i=1; i+1<static_cast<int>(shore.edges.size()); ++i) edges.emplace(shore.edges[i],std::pair{id,i});
        }
        return edges;
    };
    if (seats.empty()) return result;
    auto edges=bankIndex();
    auto travel=std::make_unique<LandTravel>(ground,wetAt,std::span(ramps.ramps));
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
        if (travel->Distance(bridge.landings,CrossingLength+MinimumSaving)>=0) continue;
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
        bridge.routeBefore=travel->Distance(bridge.landings);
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
        travel=std::make_unique<LandTravel>(ground,wetAt,std::span(ramps.ramps));
        for (const auto& built : result) travel->AddBridge(built);
    }
    return result;
}

void CheckWaterBridgeRoutes(const HeightField& ground,std::span<const int> wet,std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges)
{
    if (bridges.empty()) return;
    for (const auto& bridge : bridges) {
        LandTravel travel(ground,[&](Point at) { return wet[ground.Index(at)]!=0; },ramps);
        for (const auto& peer : bridges) if (&peer!=&bridge) travel.AddBridge(peer);
        if (travel.Distance(bridge.landings,CrossingLength+MinimumSaving)>=0)
            throw std::runtime_error("WaterBridge finished bypass saves 15 cells or fewer");
        travel.AddBridge(bridge);
        if (travel.Distance(bridge.landings,CrossingLength)!=CrossingLength)
            throw std::runtime_error("WaterBridge lost its five-cell crossing");
    }
}
}
