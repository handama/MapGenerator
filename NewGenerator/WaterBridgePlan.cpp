#include "WaterBridgePlan.h"
#include "FixedSpaceProjection.h"
#include "GroundBridge.h"
#include "PassageOrder.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/WalkConnectivity.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <ostream>
#include <set>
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

struct Seat {
    Point origin;
    const WaterBridgeShape* shape;
    int region,width;
    unsigned rank;
    Point delta{};
    bool crowded=false;
    PassageOrder::Deck mouths{};
    bool strait=false;
    Point At() const { return origin+delta; }
    Point TwiceCentre() const { return At()+At()+shape->Offset(1,3); }
    void Reject(std::ostream* log,std::string_view reason) const {
        if (log) *log<<At().x<<'\t'<<At().y<<'\t'<<width-2<<"\t\trejected\t"<<reason<<"\t\t\n";
    }
};

using BankPair=std::array<CurveInsertion,2>;
std::optional<BankPair> BankInsertions(const Seat& seat,int datum,const BankEdges& edges,
    std::span<const Contour> shores)
{
    BankPair pair;
    for (int bank : {0,1}) {
        const auto source=seat.shape->Offset(0,bank*(seat.width-2))-seat.delta;
        auto insert=BankInsertion(*seat.shape,seat.At(),bank,source,datum,edges,shores);
        if (!insert) return {};
        const auto& shore=shores[insert->connection.contour];
        if (shore.heightStep || shore.low!=datum || shore.waterRegion!=std::size_t(seat.region)) return {};
        pair[bank]=std::move(*insert);
    }
    return pair;
}

// The same two banks can meet at several places. Identify their images
// by the directed faces first, then choose the nearest actual narrow
// section. The origin of a 2 x 4 tile is not its centre of rotation.
using CrossingGroup=std::vector<std::size_t>;
std::vector<CrossingGroup> CrossingGroups(const MapSymmetry& action,std::span<const Contour> shores,
    std::span<const Seat> seats,const PassageOrder& order,int connectivity,std::ostream* log)
{
    std::vector<CrossingGroup> groups;
    std::set<CrossingGroup> seen;
    for (std::size_t i=0;i<seats.size();++i) {
        const auto& source=seats[i];
        CrossingGroup group{i};
        const auto a=source.mouths[0].contour,b=source.mouths[1].contour;
        // A reflection exchanging two open riverbanks reverses both
        // arc orders. A crossing at a common station exchanges its own
        // ends, including on a meandering or oblique channel.
        const auto centre=source.TwiceCentre();
        const auto corner=source.shape->Offset(1,3);
        const bool exchanges=action.Enabled() && order.Peers()[a]==b && order.Peers()[b]==a;
        // The centre can be on either bank row of an even-sized tile.
        // Use the actual deck rectangle, including those rows, rather
        // than requiring the two central wet cells to contain the axis.
        const bool shared=exchanges && ((action.Reflection() && a!=b && !shores[a].closed && !shores[b].closed)
            || (action.transform==MapSymmetry::Transform::Center &&
                std::abs(centre.x-action.sum)<=corner.x && std::abs(centre.y-action.sum)<=corner.y));
        for (int k=1;!shared && k<action.order;++k) {
            const auto [x,y]=action.Project(centre.x*.5,centre.y*.5,k);
            std::optional<std::pair<double,std::size_t>> best;
            for (std::size_t j=0;j<seats.size();++j) {
                const auto& target=seats[j];
                const auto matches=[&](int end) {
                    return order.Matches(source.mouths[0],target.mouths[end],k)
                        && order.Matches(source.mouths[1],target.mouths[1-end],k);
                };
                if (!matches(0) && !matches(1)) continue;
                const auto peer=target.TwiceCentre();
                const auto cost=std::pair{std::max(std::abs(peer.x-2*x),std::abs(peer.y-2*y)),j};
                if (!best || cost<*best) best=cost;
            }
            if (!best) { group.clear(); break; }
            const auto [error,peer]=*best;
            if (std::ranges::find(group,peer)==group.end()) group.push_back(peer);
            // An even-sized tile straddling an integer axis is half
            // a cell off it. A distant unmatched site cannot stand in
            // for a whole family of player approaches.
            else if (error>2 || (!action.SameApproach(source.shape->crossing,seats[peer].shape->crossing,k)
                    && !action.SameApproach(source.shape->crossing,Point{}-seats[peer].shape->crossing,k))) {
                group.clear();
                break;
            }
        }
        if (group.empty() || action.order%group.size()) {
            source.Reject(log,"missing corresponding shore crossing");
            continue;
        }
        std::ranges::sort(group);
        if (!seen.insert(group).second) continue;
        // One draw per physical group, independent of which peer was
        // surveyed first. Sampling each bank separately costs p^order.
        const auto key=std::ranges::min(group,{},[&](auto j){return seats[j].origin;});
        if (seats[key].rank%100<static_cast<unsigned>(connectivity)) groups.push_back(std::move(group));
        else seats[key].Reject(log,"connectivity sample");
    }
    return groups;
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
    // A dry cell gained around the tip of a bank can invalidate
    // the shortcut without changing either landing or the deck.
    return distanceToBank(landings_[0])+distanceToBank(landings_[1])<=MaximumInsufficientRoute;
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
    if (Bypass(walking,MaximumInsufficientRoute)>=0)
        return "WaterBridge bypass saves 15 cells or fewer";
    return {};
}

int WaterBridgeRoute::Bypass(LocalWalkGraph& walking,int limit) const
{
    return walking.Distance(landings_[0],landings_[1],limit,wetDeck_);
}

std::vector<WaterBridgePlacement> PlanWaterBridges(HeightField& ground,WaterPlan& water,CurveRegionValues& wet,
    const CliffRules& rules,std::span<const PlannedRamp> ramps,const std::vector<bool>& occupied,
    int connectivity,std::uint32_t seed,
    std::ostream* surveyLog,const PathBridges* prior)
{
    std::vector<WaterBridgePlacement> result;
    if (!connectivity || wet.empty() || rules.WaterBridges().empty()) return result;
    const auto& action=ground.symmetry;
    if (surveyLog) *surveyLog << "x\ty\topen-water-width\troute-before\tstatus\treason\tgroup\tmembers\n";
    const auto wetAt=[&](Point at) { return ground.Contains(at) ? wet[ground.Index(at)] : -1; };
    auto protectedCells=water.FixtureLocks(ground);
    protectedCells.resize(wet.size());
    for (std::size_t i=0; i<occupied.size(); ++i) protectedCells[i]=protectedCells[i] || occupied[i];
    ProtectWaterEndpoints(ground,water,protectedCells);
    std::vector<Seat> seats;
    const auto coasts=water.ExtraIslandDecks(ground) ?
        IslandBankValues(ground,water) : CurveRegionValues{};
    const auto strait=[&](Point a,Point b) {
        if (coasts.empty() || !ground.Contains(a) || !ground.Contains(b)) return false;
        const int from=coasts[ground.Index(a)],to=coasts[ground.Index(b)];
        return from && to && from!=to;
    };
    for (const auto& shore : water.shores) {
        const auto region=static_cast<int>(shore.waterRegion);
        const auto& body=water.regions[region-1];
        if (shore.heightStep || (body.course.empty() && (coasts.empty() || body.seaBasins.empty()))) continue;
        for (const auto& edge : shore.Edges()) for (const auto& shape : rules.WaterBridges()) {
            const auto port=shape.ports[0][0];
            if (edge.outward!=CliffOutward(port)) continue;
            const auto origin=edge.high-port.cell;
            const unsigned rank=CoordinateHash(origin.x,origin.y,seed^0x77627267u);
            if (!action.Enabled() && rank%100>=static_cast<unsigned>(connectivity)) continue;
            const auto at=[&](int lane,int depth) { return origin+shape.Offset(lane,depth); };
            int width=0;
            while (width<4 && wetAt(at(0,width+1))==region) ++width;
            // Two native wet bank frames account for two cells of the
            // planned water cross-section before the open channel starts.
            if (width<2 || width>3 || wetAt(at(1,width+1)) || wetAt(at(0,width+1))) continue;
            if (!water.AllowsLink(ground,at(0,0),at(0,width+1))) continue;
            // A narrow strait is eligible only between the two permitted
            // residential banks. Never treat an inlet on one island, a
            // lake or a mixed river mouth as an inter-island crossing.
            const bool sea=strait(at(0,-1),at(0,width+2));
            if (!sea && body.course.empty()) continue;
            bool fits=true;
            for (int lane=0; lane<2; ++lane) {
                if (sea && !strait(at(lane,-1),at(lane,width+2))) fits=false;
                for (int depth=1; depth<=width; ++depth) {
                    const auto p=at(lane,depth);
                    fits&=wetAt(p)==region && Covers(body.seaBasins,p)==sea && !Covers(body.lakeBasins,p);
                }
                for (int depth : {-1,0,width+1,width+2}) fits&=wetAt(at(lane,depth))==0;
            }
            for (int lane : {-1,2}) for (int depth : {1,2}) fits&=wetAt(at(lane,depth))==region;
            if (fits) {
                seats.push_back({origin,&shape,region,width,rank});
                seats.back().strait=sea;
            }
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
            seat.Reject(surveyLog,"fixed space unavailable");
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
    const auto walking=[&](const HeightField& view,const CurveRegionValues& waterView) {
        LocalWalkGraph graph(view,waterView,walkingRamps);
        if (prior) for (const auto& route : prior->spans) route.span.Attach(graph);
        for (const auto& built : result) graph.Attach(built);
        return graph;
    };
    auto travel=walking(ground,wet);
    const auto fits=[&](const WaterBridgePlacement& bridge,Point source) {
        const auto allowed=[&](Point p) {
            return ground.Contains(p) && ground.Level(p)==bridge.datum && ground.InsideLocalSize(p,bridge.datum)
                && (occupied.empty() || !occupied[ground.Index(p)]);
        };
        for (const auto& frame : bridge.shape->frames) {
            const auto p=bridge.origin+frame.offset;
            if (!allowed(p) || (!wetAt(p) && !water.AllowsLink(ground,source,p))) return false;
        }
        for (const auto& bank : bridge.landings) for (auto p : bank)
            if (!allowed(p) || !water.AllowsLink(ground,source,p)) return false;
        return roadSpace.Fits(bridge.Space());
    };
    // Keep the surveyed order for matching. Subsequent insertions can
    // renumber a shore, so look up its current cut by the source edges.
    const auto original=action.Enabled() ? water.shores : std::vector<Contour>{};
    PassageOrder passages(action,original,{},PassageOrder::Domain::ShoresOnly);
    if (prior) passages.BindGroundCrossings(*prior);
    std::set<std::pair<Point,Point>> examined;
    accepted=0;
    for (auto seat : seats) {
        const int datum=ground.Level(seat.origin);
        auto bridge=PlaceBridge(*seat.shape,seat.At(),datum,seat.width);
        if (!fits(bridge,seat.origin)) {
            seat.Reject(surveyLog,"blocked or prohibited approach");
            continue;
        }
        const auto inserts=BankInsertions(seat,datum,edges,water.shores);
        if (!inserts) {
            seat.Reject(surveyLog,"missing flat bank interval");
            continue;
        }
        const auto shift=AlignCurveApproaches(water.shores,*inserts,roadSpace);
        if (shift!=Point{}) {
            auto moved=PlaceBridge(*seat.shape,seat.At()+shift,datum,seat.width);
            if (!fits(moved,seat.origin) || !roadSpace.AllowsApproaches(moved.Space())) {
                seat.Reject(surveyLog,"unable to align declared fixture approaches");
                continue;
            }
            bridge=std::move(moved);
            seat.delta=seat.delta+shift;
        }
        if (!examined.emplace(seat.At(),seat.shape->crossing).second) continue;
        if (seat.delta==Point{} && travel.Distance(bridge.landings[0],bridge.landings[1],MaximumInsufficientRoute)>=0) {
            seat.Reject(surveyLog,"existing bypass within 20 steps");
            continue;
        }
        for (int i : {0,1}) {
            const auto& c=(*inserts)[i].connection;
            seat.mouths[i]={c.contour,c.cut.first+BankApproachLength,0};
        }
        seats[accepted++]=seat;
    }
    seats.resize(accepted);
    const auto groups=CrossingGroups(action,original,seats,passages,connectivity,surveyLog);
    for (const auto& group : groups) {
        // Keep the two-site allowance, or one complete orbit when the
        // map has more than two corresponding banks.
        if (result.size()>=2) break;
        if (!result.empty() && group.size()>1) continue;
        std::vector<WaterBridgePlacement> proposals;
        std::vector<CurveInsertion> inserts;
        std::vector<PassageOrder::Deck> mouths;
        for (auto index : group) {
            const auto& seat=seats[index];
            const auto close=[&](const WaterBridgePlacement& other) {
                const auto d=other.origin-seat.At();
                return std::max(std::abs(d.x),std::abs(d.y))<CrossingSpacing;
            };
            if (std::ranges::any_of(result,close) || std::ranges::any_of(proposals,close)) {
                seat.Reject(surveyLog,"crossing spacing");
                break;
            }
            const int datum=ground.Level(seat.origin);
            auto bridge=PlaceBridge(*seat.shape,seat.At(),datum,seat.width);
            if (!fits(bridge,seat.origin)) break;
            if (seat.strait && (!strait(bridge.landings[0][0],bridge.landings[1][0]) ||
                !strait(bridge.landings[0][1],bridge.landings[1][1]))) break;
            auto pair=BankInsertions(seat,datum,edges,water.shores);
            if (!pair) break;
            for (int i : {0,1}) {
                auto& insert=(*pair)[i];
                for (auto p : bridge.landings[i]) insert.sides[BoundaryProfile::RightLayer].landings.push_back(p);
                inserts.push_back(std::move(insert));
            }
            proposals.push_back(bridge);
            mouths.push_back(seat.mouths);
        }
        if (proposals.size()!=group.size()) continue;
        auto trial=ground;
        auto banks=water.shores;
        auto trialWet=wet;
        // All four ports per member and every landing are one curve
        // transaction. No bank edit survives a rejected counterpart.
        std::string conflict;
        if (!ConnectCurveInsertions(trial,banks,inserts,CliffPortApproach,protectedCells,&trialWet,nullptr,
                surveyLog ? &conflict : nullptr)) {
            seats[group.front()].Reject(surveyLog,conflict);
            continue;
        }
        bool matches=true;
        for (std::size_t i=0; i<inserts.size(); ++i) {
            auto& bridge=proposals[i/2];
            const auto& ports=bridge.shape->ports[i%2];
            auto binding=inserts[i].connection;
            const auto& bank=banks[binding.contour];
            if (binding.cut.last-binding.cut.first!=2*BankApproachLength+1) { matches=false; break; }
            binding.cut.first+=BankApproachLength;
            binding.cut.last-=BankApproachLength;
            binding.ports={At(ports[0],bridge.origin),At(ports[1],bridge.origin)};
            ConfirmCurveConnection(trial,bank,binding);
            bridge.banks[i%2]=binding;
        }
        if (!matches) continue;
        auto adjusted=water;
        RejoinBankEdits(trial,adjusted,banks);
        if (!std::ranges::all_of(adjusted.regions,[&](const WaterBody& b) { return WaterBodyConnected(trial,b); })) continue;
        auto trialTravel=walking(trial,trialWet);
        for (const auto& bridge : proposals) trialTravel.Attach(bridge);
        std::string_view issue;
        for (auto& bridge : proposals) {
            const WaterBridgeRoute route(trial,bridge);
            issue=route.Issue(trialTravel);
            if (!issue.empty()) break;
            // Remove only this wet deck, retaining every corresponding
            // crossing and every previously attached highway.
            bridge.routeBefore=route.Bypass(trialTravel);
        }
        for (const auto& built : result) if (issue.empty()) issue=WaterBridgeRoute(trial,built).Issue(trialTravel);
        if (!issue.empty()) {
            if (surveyLog) for (const auto& bridge : proposals)
                *surveyLog << bridge.origin.x << '\t' << bridge.origin.y << '\t' << bridge.originalWidth
                    << "\t\trejected\t" << issue << "\t\t" << group.size() << '\n';
            continue;
        }
        if (!passages.Insert(mouths)) {
            seats[group.front()].Reject(surveyLog,"inconsistent shore port order");
            continue;
        }
        const auto first=result.size();
        for (auto& bridge : proposals) bridge.symmetryGroup=first+1;
        result.insert(result.end(),proposals.begin(),proposals.end());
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
        for (std::size_t i=0;i<group.size();++i) {
            const auto& seat=seats[group[i]];
            const auto& bridge=result[first+i];
            if (surveyLog) {
                *surveyLog<<bridge.origin.x<<'\t'<<bridge.origin.y<<'\t'<<bridge.originalWidth<<'\t'<<bridge.routeBefore<<"\taccepted\t";
                if (seat.delta!=Point{}) *surveyLog<<"projected from "<<seat.origin.x<<','<<seat.origin.y;
                *surveyLog<<'\t'<<bridge.symmetryGroup<<'\t'<<group.size()<<'\n';
            }
            auto space=bridge.Space();
            roadSpace.Add(space);
            ground.fixtures.Set({FixtureId::WaterBridge,first+i},std::move(space));
            for (const auto& frame : bridge.shape->frames) protectedCells[ground.Index(bridge.origin+frame.offset)]=true;
            for (const auto& bank : bridge.landings) for (const auto landing : bank)
                protectedCells[ground.Index(landing)]=true;
        }
        water=std::move(adjusted);
        wet=std::move(trialWet);
        for (const auto& insert : inserts) for (const auto point : insert.reservation)
            protectedCells[ground.Index(point)]=true;
        edges=bankIndex();
    }
    return result;
}

void CheckWaterBridgeRoutes(const MapDomain& domain,std::span<const int> walkable,std::span<const RampPlacement> ramps,
    std::span<const WaterBridgePlacement> bridges,std::span<const std::uint8_t> slopes)
{
    if (bridges.empty()) return;
    LocalWalkGraph travel(domain,walkable,ramps,slopes);
    for (const auto& bridge : bridges) {
        const auto issue=WaterBridgeRoute(domain,bridge).Issue(travel);
        if (!issue.empty()) throw std::runtime_error(std::string(issue)+" at "
            +std::to_string(bridge.origin.x)+","+std::to_string(bridge.origin.y));
    }
}
}
