#include "GroundBridge.h"
#include "BankLinks.h"
#include "MapObjects.h"
#include "ElevatedBridge.h"
#include "TerrainRules/BoundaryWindows.h"
#include "ContourEdit.h"
#include "PassageOrder.h"
#include "FreeHighways.h"
#include <algorithm>
#include <fstream>
#include <limits>
#include <bit>
#include <numeric>
#include "FixedSpaceProjection.h"

namespace NewGenerator
{
namespace
{
struct Corridor {
    int axis,lane,begin,end,terminalCost=0;
    bool shortened=false,interior=false;
    const HighwayGrade* grade=nullptr;
    std::optional<Point> shortcut{};
    Point At(int s) const { return axis ? Point{s,lane} : Point{lane,s}; }
};

constexpr int ParallelClearance=30;
constexpr int MinimumSidePercent=30;
constexpr int CentralShare=MinimumSidePercent+1; // leave room to move a free exit

int Lane(int axis,Point p) { return axis ? p.y : p.x; }
int Station(int axis,Point p) { return axis ? p.x : p.y; }
Corridor Leg(Point a,Point b)
{
    const int axis=a.y==b.y;
    const auto [lo,hi]=std::minmax({Station(axis,a),Station(axis,b)});
    return {axis,Lane(axis,a),lo,hi};
}

// Compare the space around contacts on the original curves. Crossing a
// river, lake or plateau is free. A bend can separate two crowded contacts
// or move a junction off a bank. No deck or ordinary piece is chosen here.
struct Survey {
    const TerrainPlan& terrain;
    LocalWalkGraph& walking;
    bool local;
    const CliffRules& rules;
    const HeightField& map=terrain.levels;
    int half=CliffRules::Highway().lanes/2;
    const std::set<Point> retainedWater=[&] {
        auto ends=terrain.water.RetainedEndpoints(map);
        // A river's retained station can lie well inside its mouth.
        // On the physical frame the two exposed banks need independent
        // outlets, even though neither is itself a river station.
        for (const auto& bank:terrain.water.shores) if (!bank.closed && !bank.Edges().empty()) {
            const auto include=[&](RimEdge edge,Point vertex) {
                for (int y:{-1,0}) for (int x:{-1,0})
                    if (!map.Contains(vertex+Point{x,y}) && map.Contains(edge.Low())) {
                        ends.insert(edge.Low());
                        return;
                    }
            };
            include(bank.Edges().front(),bank.Edges().front().Start());
            include(bank.Edges().back(),bank.Edges().back().End());
        }
        return ends;
    }();
    const std::vector<Point> lips=[&] {
        std::vector<Point> cells;
        for (auto [upper,lower] : terrain.water.drops)
            for (auto edge : terrain.water.DropLine(upper,lower)) {
                cells.push_back(edge.high);
                cells.push_back(edge.Low());
            }
        return cells;
    }();
    mutable std::map<std::pair<Point,Point>,int> detours;

    // A corridor may fit on the original faces, need a boundary edit,
    // or require moving an already declared fixture. These are ordered
    // alternatives, not additional distance penalties or hard rejections.
    enum Support { Direct, Edit, Coupled, Occupied, Bypass };
    struct Crossings {
        std::array<std::vector<int>,Occupied+1> stations;
        Support Query(int a,int b) const {
            const auto contains=[&](const auto& events) {
                const auto first=std::ranges::lower_bound(events,a);
                return first!=events.end() && *first<=b;
            };
            for (auto state : {Occupied,Coupled,Edit}) if (contains(stations[state])) return state;
            return Direct;
        }
    };
    mutable std::map<std::pair<int,int>,Crossings> strips;
    mutable std::vector<int> area;

    bool Central(int lane) const {
        const int extent=map.Extent();
        if (lane<1 || lane>=extent-1) return false;
        if (area.empty()) {
            area.resize(extent+1);
            for (int t=0;t<extent;++t) {
                const auto [a,b]=map.AxisRange(t);
                area[t+1]=area[t]+std::max(0,b-a+1);
            }
        }
        return 100*std::min(area[lane],area.back()-area[lane+1])>=CentralShare*area.back();
    }

    BoundarySurfaceCell At(Point p) const { return ReadBoundaryCell(map,terrain.wet,p); }
    // A dry depression needs only the two existing walls. Compare a
    // short deck to the actual walk around the rim before taking either
    // approach away from grades. The complete network is checked later.
    bool ShortGap(const Corridor& c,int first,int last) const {
        const int margin=CliffPortApproach+BridgeSpan::HeadDepth;
        if (first-c.begin<margin || c.end-last<margin ||
            last-first>BridgeSpan::MaximumHighLength/2) return false;
        const auto bank=At(c.At(first));
        BridgeSpan span{c.At(first),c.At(last),bank.level,true,true};
        if (bank.waterOwner || !span.ValidExtent() || !terrain.water.AllowsLink(map,span.first,span.last)) return false;
        for (int i=first-margin;i<=last+margin;++i) {
            const auto p=c.At(i);
            const auto face=At(p);
            if (face.waterOwner || face.level!=bank.level-4*(i>first && i<last) || NearHome(p)) return false;
        }
        return true;
    }
    std::optional<Point> Shortcut(const Corridor& c) const {
        int first=-1;
        for (int i=c.begin+1;i<=c.end;++i) {
            const auto prev=At(c.At(i-1)),next=At(c.At(i));
            if (prev==next) continue;
            if (first>=0 && ShortGap(c,first,i)) {
                BridgeSpan span{c.At(first),c.At(i),next.level,true,true};
                span.SetHead(0,false);
                span.SetHead(span.Length(),false);
                const auto space=span.Space(rules,map,[&](Point p){return At(p);});
                if (!map.fixtures.Established().PlacementConflict(map,space) && KeepsBankSupport(space)) {
                    auto graph=walking;
                    const auto [before,after]=span.Measure(graph);
                    if (BridgeBenefit(before,after)) return span.first;
                }
            }
            first=prev.level==next.level+4 ? i-1 : -1;
        }
        return {};
    }
    // Project both sides of a wall together. A tip held to its bank
    // only by the row becoming the low face would otherwise survive
    // clearance as a new, isolated four-edge contour.
    bool KeepsBankSupport(const FixedSpace& space) const {
        for (const auto& wall:space.walls) {
            const auto upper=[&](Point p) {
                for (auto e:wall.through) {
                    if (p==e.high) return true;
                    if (p==e.Low()) return false;
                }
                return map.Contains(p) && At(p).level>wall.datum;
            };
            for (auto e:wall.through) {
                const auto lost=e.Low();
                if (At(lost).level<=wall.datum) continue;
                for (auto d:Direction) {
                    const auto p=lost+d;
                    if (upper(p) && std::ranges::none_of(Direction,[&](Point step){return upper(p+step);}))
                        return false;
                }
            }
        }
        return true;
    }
    // A flat road may pass through a buildable start disk. A bridge
    // mouth or a grade needs the full approach outside that disk.
    bool NearHome(Point p) const {
        const auto radius=StartPlot::DiskSquared(terrain.water.startArea);
        return std::ranges::any_of(terrain.water.settlement.slots,[&](const auto& slot) {
            const auto d=slot.target-p;
            const int x=std::max(0,std::abs(d.x)-CliffPortApproach);
            const int y=std::max(0,std::abs(d.y)-CliffPortApproach);
            return x*x+y*y<=radius;
        });
    }
    // All the bend candidates reuse the same lines. Sweep each once,
    // then query just the stations between their actual endpoints.
    Support Strip(Corridor c,int a,int b) const {
        auto [found,fresh]=strips.try_emplace({c.axis,c.lane});
        auto& events=found->second;
        if (!fresh) return events.Query(a,b);
        const auto [lo,hi]=map.AxisRange(c.lane);
        const auto side=Direction[c.axis^1];
        const auto& held=map.fixtures.Established();
        // A through road may bridge the whole low interval, even when
        // both abutments are outside every start. Test the deck width
        // over that interval before comparing the candidate corridors.
        // Level pavement on an unbroken shelf remains buildable.
        std::vector<int> overHome;
        for (const auto& seat:terrain.water.settlement.slots) {
            const int along=Station(c.axis,seat.target);
            const int across=Lane(c.axis,seat.target);
            // The bridge head has an outer wing beyond the paved lanes.
            const int d=std::max(0,std::abs(across-c.lane)-half-1);
            const int rest=StartPlot::DiskSquared(terrain.water.startArea)-d*d;
            if (rest<0 || along<lo || along>hi) continue;
            const int radius=int(std::sqrt(rest))+CliffPortApproach;
            const auto level=At(c.At(along)).level;
            int left=along,right=along;
            while (left>lo && At(c.At(left)).level<=level) --left;
            while (right<hi && At(c.At(right)).level<=level) ++right;
            if (At(c.At(left)).level<=level || At(c.At(right)).level<=level) continue;
            for (int t=std::max(left,along-radius);t<=std::min(right,along+radius);++t)
                overHome.push_back(t);
        }
        // An unbound fall still needs both arms of its surveyed lip.
        // Interfering with either one couples the highway to a move of
        // the whole junction, even when its centre line stays dry.
        std::vector<CurveCut> drops;
        for (auto p : lips) {
            const int room=half+CliffPortApproach;
            if (std::abs(Lane(c.axis,p)-c.lane)>room) continue;
            const int along=Station(c.axis,p);
            drops.push_back({along-room,along+room});
        }
        for (int i=lo;i<=hi;++i) {
            const auto p=c.At(i);
            const auto face=At(p);
            const auto prior=i==lo ? face : At(c.At(i-1));
            const bool crossing=face!=prior;
            Support state=std::ranges::find(overHome,i)!=overHome.end() ? Occupied : Direct;
            // A dry through segment fixes every landing along its length.
            // A bridge deck, in contrast, can cross a retained water cell.
            if (!face.waterOwner && NearRetainedEndpoint(p,half)) state=Occupied;
            if (crossing && !face.waterOwner && !prior.waterOwner && face.level!=prior.level && !held.body.empty()) {
                const bool down=prior.level>face.level;
                const int forward=c.axis ? 1 : 2;
                const auto grade=ReturnGradeSpace(rules,down ? c.At(i-1) : p,
                    down ? forward : forward^2,std::min(face.level,prior.level),CliffRules::Highway());
                if (held.PlacementConflict(map,grade)) state=Occupied;
            }
            // At a cut the road needs two continuing arms. At a clipped
            // exit there is no farther station at which to change sides.
            const bool check=crossing || i==lo || i==hi;
            const int reach=half+int(check);
            for (int d=-reach;d<=reach && state!=Occupied;++d) {
                const Point offset{d*side.x,d*side.y};
                const auto q=p+offset;
                if (std::abs(d)<=half && (held.body.contains(q) || held.clearance.contains(q))) state=Occupied;
                else if (check && map.Contains(q) && At(q)!=face) state=Edit;
                else if (crossing && map.Contains(c.At(i-1)+offset) && At(c.At(i-1)+offset)!=prior) state=Edit;
            }
            // A clipped end cannot slide. A shared boundary has two
            // independently owned faces that must move together.
            if (state==Edit && (i==lo || i==hi ||
                (prior.level!=face.level && prior.waterOwner!=face.waterOwner))) state=Coupled;
            if (state<Coupled && std::ranges::any_of(drops,[&](auto cut){return cut.first<=i && i<=cut.last;}))
                state=Coupled;
            if (state!=Direct) events.stations[state].push_back(i);
        }
        return events.Query(a,b);
    }
    bool NearRetainedEndpoint(Point p,int margin) const {
        // A movable bank can yield. At a retained wet endpoint the
        // outer lane, the flat apron and the dry shore face must all
        // fit before the first cell that must remain water.
        const int setback=std::max(margin+FlatApronReach,half+FlatApronReach+1);
        for (auto it=retainedWater.lower_bound({p.x-setback,p.y-setback});
            it!=retainedWater.end() && it->x<=p.x+setback;++it)
            if (std::abs(p.y-it->y)<=setback) return true;
        return false;
    }
    bool LevelGround(Point p,int margin,bool clip=false) const {
        if (!map.Contains(p) || At(p).waterOwner || NearRetainedEndpoint(p,margin)) return false;
        const auto center=At(p);
        for (int y=-margin;y<=margin;++y) for (int x=-margin;x<=margin;++x) {
            const auto q=p+Point{x,y};
            if (!map.Contains(q)) {
                if (clip) continue;
                return false;
            }
            if (At(q)!=center) return false;
        }
        return true;
    }
    // Dry streets can move across a shelf. They cannot take the
    // approach to a surveyed link before its landing is declared.
    bool LeavesBankRoom(Point p) const {
        return std::ranges::none_of(terrain.water.approaches,[&](const BankApproach& link) {
            return link.Overlaps(p,p,half);
        });
    }
    // A raw crossing ends on the first dry row. Measure from behind
    // both bank shoulders where the road can actually leave the deck.
    // In particular, on a flared inlet the inner dry rows may force a
    // detour that disappears when the seated approach is one row back.
    BridgeSpan TravelSpan(const BridgeSpan& span) const {
        if (span.elevated || !span.Repairable() || !span.paved ||
            span.Length()+3>BridgeSpan::MaximumGroundRows) return span;
        const auto a=span.At(-1),b=span.At(span.Length()+1);
        if (!LevelGround(a,half) || !LevelGround(b,half) ||
            At(a).level!=span.level || At(b).level!=span.level ||
            !map.InsideLocalSize(span.At(-2),span.level) ||
            !map.InsideLocalSize(span.At(span.Length()+2),span.level)) return span;
        return {a,b,span.level};
    }
    int Conflict(const Corridor& c,int a,int b,std::span<const BridgeSpan> spans={}) const {
        int start=a,value=0;
        const auto side=Direction[c.axis^1];
        for (int i=a;i<=b;++i) {
            const auto p=c.At(i);
            const auto sample=At(p),current=At(c.At(start));
            if (current!=sample) {
                // An abutment with a short approach needs dry shoulders
                // behind the shore, including the returns of both wings.
                // A finger of land between two shore arms can look clear
                // down the centre while leaving no room on one side.
                if (bool(current.waterOwner)!=bool(sample.waterOwner)) {
                    const int towardLand=sample.waterOwner ? -1 : 1;
                    const int bank=sample.waterOwner ? i-1 : i;
                    for (int sign : {-1,1}) {
                        const auto margin=Point{sign*CliffPortApproach*side.x,sign*CliffPortApproach*side.y};
                        int blocked=0;
                        for (int j=1;j<=4;++j) {
                            const auto q=c.At(bank+j*towardLand)+margin;
                            if (map.Contains(q) && At(q).waterOwner) ++blocked;
                        }
                        if (blocked>=3) value+=24*blocked;
                    }
                }
                // A short interior route should not spend most of its
                // length climbing onto a plateau and descending again.
                if (local && current.level!=sample.level) value+=6;
                // A high deck can span the entire valley, including a
                // short water interval on its floor. Price travel on
                // that deck at its actual heads in the group survey.
                const auto above=[&](const BridgeSpan& span) {
                    const auto p=c.At(start),q=c.At(i-1);
                    return span.elevated && span.AlongX()==bool(c.axis) &&
                        span.first.x<=p.x && span.first.y<=p.y && span.last.x>=q.x && span.last.y>=q.y;
                };
                if (current.waterOwner && !sample.waterOwner && start>a+1 && i<b &&
                    At(c.At(start-1))==sample && current.level==sample.level && std::ranges::none_of(spans,above)) {
                    // A short known bypass already rules out a useful
                    // ground crossing. A limited query proves nothing.
                    const BridgeSpan raw{c.At(start-1),c.At(i),current.level};
                    const auto seat=start>a+2 && i+1<b ? TravelSpan(raw) : raw;
                    const int via=seat.Length()+2;
                    const auto pair=std::pair{seat.At(-1),seat.At(seat.Length()+1)};
                    auto [pos,fresh]=detours.try_emplace(pair);
                    if (fresh) {
                        const auto trip=walking.Measure(pair.first,pair.second,via+14);
                        if (trip.status==LocalWalkGraph::Status::Reached &&
                            !BridgeBenefit(trip,{LocalWalkGraph::Status::Reached,via})) pos->second=10000;
                    }
                    value+=pos->second;
                }
                if (start==a && !current.waterOwner && current.level!=sample.level &&
                    !map.InsideLocalSize(c.At(i-1),current.level)) value+=100;
                if (current.waterOwner) {
                    const int rows=i-start+2;
                    if (start>a && !sample.waterOwner) {
                        const auto bank=At(c.At(start-1));
                        // On a short asymmetric crossing the opposite
                        // abutment, grade and transition compete for
                        // the same bank. Avoid isolated wet notches.
                        if (!bank.waterOwner && bank.level!=sample.level && rows<=12) value+=240;
                        if (rows<=4) value+=160;
                    }
                    if (rows>BridgeSpan::MaximumGroundRows) value+=18;
                    else if (rows+4>BridgeSpan::MaximumGroundRows) value+=32;
                    // A glancing clip may touch the centre without
                    // crossing either outer lane. Price the complete
                    // three-lane footprint before committing the axis.
                    for (auto offset : {side,Point{}-side}) {
                        // If an outer lane runs along the shore, the
                        // real bridge ends can be far beyond the chord.
                        int lip=0;
                        for (int end : {-1,1}) {
                            for (int j=end<0 ? start-1 : i;j>=a && j<=b;j+=end) {
                                const auto q=c.At(j)+offset;
                                if (!map.Contains(q) || At(q).waterOwner!=current.waterOwner) break;
                                ++lip;
                            }
                        }
                        if (rows<=12 && lip>=std::max(6,i-start)) value+=240;
                        int coverage=0;
                        for (int j=start;j<i;++j) {
                            const auto q=c.At(j)+offset;
                            if (map.Contains(q) && At(q).waterOwner==current.waterOwner) ++coverage;
                        }
                        if (!coverage) value+=120;
                        else if (coverage*2<i-start) value+=36;
                    }
                }
                const int need=current.waterOwner ? 3 : 10;
                value+=std::max(0,need-i+start)*5;
                if (current.waterOwner && sample.waterOwner && current.level!=sample.level) value+=240;
                start=i;
            }
            // Tangencies need lateral edits. Prefer a transverse contact
            // with room across the complete road section.
            for (int d : {-half-1,half+1}) {
                const auto q=p+Point{d*side.x,d*side.y};
                if (map.Contains(q) && At(q)!=sample) ++value;
            }
        }
        const auto last=At(c.At(start));
        if (start!=a && !last.waterOwner && !map.InsideLocalSize(c.At(start),last.level)) value+=100;
        return value+std::max(0,8-b+start)*5;
    }
};

// A central route can stand on its own, or share its turns with adjacent
// routes if their vertical profiles reach different parts of the terrain.
struct FoldedHighway {
    Corridor first,last;
    int turn;
    struct Contact {
        Point before,after;
        int station,from,to;
        std::size_t rim;
        int edge;
    };
    std::vector<Contact> cuts;
    std::set<Point> decks;
    // Additional turns of a continuous free route. The two ends may
    // leave the map on different native axes.
    std::vector<Point> controls;
    std::optional<std::size_t> partner;
    bool reversed=true;
    // A shared reach is between controls [leg,leg+1]. Either approach
    // may turn before reaching its tee.
    struct SharedLeg { std::size_t route,leg; };
    std::optional<SharedLeg> shared;
    std::vector<Point> Points() const {
        if (!controls.empty()) return controls;
        std::vector<Point> points{first.At(first.begin)};
        if (turn>=0) {
            points.push_back(first.At(turn));
            points.push_back(last.At(turn));
        }
        points.push_back(last.At(last.end));
        return points;
    }
};
using RoadCourse=std::vector<FoldedHighway>;

// Resolve a pair of destinations on the original water faces. Prefer
// long dry approaches, then proximity to the requested crossing. The
// ordinary interval and bank planners decide the physical bridge.
RoadCourse SurveyBankRoads(const Survey& survey,std::span<const Point> targets)
{
    const auto& map=survey.map;
    const auto& action=map.symmetry;
    if (targets.size()!=2 || action.transform!=MapSymmetry::Transform::Center) return {};
    const auto first=survey.At(targets[0]),last=survey.At(targets[1]);
    if (!first.waterOwner || !last.waterOwner || first.level!=last.level) return {};
    const int clearance=survey.half+1;
    const auto candidate=[&](int axis,int lane,BoundarySurfaceCell water)->std::optional<Corridor> {
        const auto [lo,hi]=map.AxisRange(lane);
        Corridor c{axis,lane,lo,hi};
        int a=lo,b=hi;
        while (a<=hi && survey.At(c.At(a))!=water) ++a;
        if (a>hi) return {};
        while (b>a && survey.At(c.At(b))!=water) --b;
        if (b-a+3>BridgeSpan::MaximumGroundRows || b-a+1<BankApproach::Apron) return {};
        for (int i=a;i<=b;++i) if (survey.At(c.At(i))!=water) return {};
        const auto dry=[&](int s) {
            const auto p=c.At(s);
            return map.InsideLocalSize(p,water.level) && survey.At(p)==BoundarySurfaceCell{water.level,0};
        };
        int l=a,r=b;
        while (l>lo && dry(l-1)) --l;
        while (r<hi && dry(r+1)) ++r;
        while (l<a && !survey.LevelGround(c.At(l),clearance)) ++l;
        while (r>b && !survey.LevelGround(c.At(r),clearance)) --r;
        if (std::min(a-l,r-b)<BankApproach::Apron+clearance ||
            survey.Strip(c,l,r)>=Survey::Coupled) return {};
        c.begin=l;
        c.end=r;
        c.interior=true;
        return c;
    };
    RoadCourse best;
    int score=INT_MAX;
    const auto trunk=targets[1]-targets[0];
    for (int axis : {0,1}) {
        // A longitudinal deck turns the road away from both banks.
        // Charge the extra projected distance compared with a crossing
        // transverse to the line between the two river stations.
        const int turn=std::abs(axis ? trunk.x : trunk.y);
        const auto lane=[axis](Point p){return axis ? p.y : p.x;};
        for (int t=1;t<map.Extent()-1;++t) {
            const int peer=action.sum-t;
            if (std::abs(t-peer)<2*BankApproach::Apron || peer<1 || peer>=map.Extent()-1) continue;
            auto a=candidate(axis,t,first);
            if (!a) continue;
            auto b=candidate(axis,peer,last);
            if (!b) continue;
            const int cost=turn+std::abs(t-lane(targets[0]))+std::abs(peer-lane(targets[1]))+
                survey.Strip(*a,a->begin,a->end)+survey.Strip(*b,b->begin,b->end)+
                survey.Conflict(*a,a->begin,a->end)+survey.Conflict(*b,b->begin,b->end);
            if (cost>=score) continue;
            score=cost;
            best={{*a,*a,-1,{},{}},{*b,*b,-1,{},{}}};
        }
    }
    return best;
}

RoadCourse SurveyThroughRoads(const Survey& survey,int capacity,std::uint32_t seed,std::span<const Point> upperRoute)
{
    const auto& map=survey.map;
    const auto& action=map.symmetry;
    const auto& terrain=survey.terrain;
    // A half turn reverses station order, including on an unpaired line.
    if (!capacity || action.transform!=MapSymmetry::Transform::Center ||
        terrain.relief.empty() || terrain.water.independentCoasts || !terrain.water.primary.empty() ||
        !Connectivity::Main(terrain.water.settlement.connectivity)) return {};
    const auto& highway=CliffRules::Highway();
    // A named series of landings can be connected without giving up
    // height. The same guide survey is used for free and named visits.
    const bool raised=!upperRoute.empty();
    std::vector<int> stops;
    for (auto at : upperRoute) {
        const auto& faces=action.fronts;
        const auto pos=std::ranges::find(faces,at,&MapSymmetry::Front::inside);
        if (pos==faces.end()) return {};
        stops.push_back(int(pos-faces.begin()));
    }
    const int grade=survey.rules.PathRamp(highway.family,0).LandingDistance();
    const int pitch=ParallelClearance+highway.lanes+1;
    const int approach=grade+CliffPortApproach;
    const int interval=approach+CliffPortApproach;
    const auto peers=action.RimPeers(terrain.relief);
    const auto fronts=action.Fronts(terrain.relief);
    using Wall=std::pair<std::size_t,int>;
    std::map<std::pair<Point,Point>,Wall> edges;
    for (std::size_t j=0;j<terrain.relief.size();++j) {
        int index=0;
        for (const auto& e : terrain.relief[j].Edges()) {
            edges.emplace(std::minmax(e.high,e.Low()),Wall{j,index++});
        }
    }
    // Segment length, turn clearance and the ordered word of crossed
    // faces all follow from the actual guides. Nothing is paved here.
    const auto trace=[&](FoldedHighway& road) {
        const auto& a=road.first;
        const auto& b=road.last;
        const int u=road.turn;
        if (u-a.begin<interval || b.end-u<interval ||
            !survey.LevelGround(a.At(u),CliffPortApproach) ||
            !survey.LevelGround(b.At(u),CliffPortApproach)) return false;
        Point p=a.At(a.begin);
        const auto initial=survey.At(p);
        if (initial.waterOwner) return false;
        int z=initial.level;
        int station=0;
        for (auto dest : {a.At(u),b.At(u),b.At(b.end)}) {
            const int start=station;
            const Point step{(dest.x>p.x)-(dest.x<p.x),(dest.y>p.y)-(dest.y<p.y)};
            for (;p!=dest;++station) {
                const auto q=p+step;
                const auto next=survey.At(q);
                if (next.waterOwner && (!raised || next.level>=initial.level)) return false;
                if (next.level!=z) {
                    if (std::abs(z-next.level)!=4 ||
                        station-start<approach || (!road.cuts.empty() &&
                        station-road.cuts.back().station+1<BridgeSpan::MinimumHighLength) ||
                        survey.NearHome(p) || survey.NearHome(q)) return false;
                    const auto it=edges.find(std::minmax(p,q));
                    if (it==edges.end() || action.AccessOrder(fronts[it->second.first])!=2) return false;
                    road.cuts.push_back({p,q,station,z,next.level,it->second.first,it->second.second});
                    z=next.level;
                }
                p=q;
            }
            if (!road.cuts.empty() && station-road.cuts.back().station<=approach) return false;
        }
        return road.cuts.size()>=2;
    };
    struct SpanPair {
        // Each station is the entrance to one of the two spans.
        std::size_t first,last,a,b;
        bool required;
    };
    // Score the driving surfaces. A high deck erases BOTH vertical
    // transitions at its banks. Two roads with the same grade sequence
    // and no different stops on the way only count as one itinerary.
    using Rank=std::tuple<int,int,int,int,int,int,int,int,std::uint32_t>;
    std::optional<Rank> best;
    RoadCourse found;
    const auto consider=[&](RoadCourse& roads,int worst,int drift,std::uint32_t draw) {
        std::set<std::vector<int>> profiles;
        std::set<std::size_t> visits,served;
        int quiet=0,spans=0,climbs=0,least=std::numeric_limits<int>::max();
        for (const auto& r : roads) {
            const auto& contacts=r.cuts;
            const int total=r.turn-r.first.begin+std::abs(r.last.lane-r.first.lane)+r.last.end-r.turn;
            std::vector<int> levels{contacts.front().from};
            int start=0;
            for (std::size_t i=0;i<contacts.size();++i) {
                const auto& a=contacts[i];
                visits.insert(a.rim);
                if (r.decks.contains(a.before)) {
                    ++spans;
                    visits.insert(contacts[++i].rim);
                    continue;
                }
                served.insert(a.rim);
                levels.push_back(a.to);
                ++climbs;
                quiet=std::max(quiet,a.station-start);
                start=a.station;
            }
            quiet=std::max(quiet,total-start);
            least=std::min(least,int(levels.size())-1);
            profiles.insert(std::move(levels));
        }
        if (visits.size()<2 || profiles.size()!=roads.size()) return;
        if (raised) {
            // One descent and one ascent bracket every intervening bottom.
            // Skip both when scoring the actual level of the roadway.
            const auto& cuts=roads.front().cuts;
            if (climbs || cuts.size()!=2*(stops.size()-1)) return;
            for (std::size_t i=0;i<cuts.size();++i)
                if (fronts[cuts[i].rim]!=stops[(i+1)/2]) return;
        } else if (least<2) return;
        const Rank score{-int(served.size()),-int(profiles.size()),-int(visits.size()),-int(spans>0),
            -least,quiet,-climbs,worst+drift,draw};
        if (!best || score<*best) {
            best=score;
            found=roads;
        }
    };
    const auto gap=[&](Point p,Point q) {
        const auto d=action.Map(p)-q;
        return std::max(std::abs(d.x),std::abs(d.y));
    };
    const auto over=[&](const auto& a,const auto& b) {
        if (a.from<=a.to || b.to!=a.from) return false;
        const int length=b.station-a.station+1;
        const auto step=a.after-a.before;
        if (length<BridgeSpan::MinimumHighLength || length>BridgeSpan::MaximumHighLength ||
            b.after-a.before!=Point{step.x*length,step.y*length}) return false;
        for (auto p=a.after;p!=b.after;p=p+step) if (survey.NearHome(p)) return false;
        return true;
    };
    const auto compare=[&](RoadCourse& roads,std::uint32_t draw) {
        // Read both itineraries from opposite ends. The corresponding
        // contacts must also have the same cyclic order on every rim.
        std::vector<PassagePort> ports;
        std::vector<SpanPair> options;
        int worst=0,drift=0;
        for (std::size_t i=0;i<roads.size();++i) {
            const auto j=roads.size()-1-i;
            auto& here=roads[i];
            auto& there=roads[j];
            const auto m=here.cuts.size();
            if (there.cuts.size()!=m) return;
            for (std::size_t t=0;t<m;++t) {
                const auto k=m-1-t;
                const auto& a=here.cuts[t];
                const auto& b=there.cuts[k];
                if (a.from!=b.to || a.to!=b.from || peers[a.rim]!=b.rim ||
                    a.after-a.before!=b.after-b.before) return;
                // Transform whole visits, not isolated entrance points.
                // A short leg may be nested within a broad one. If the
                // two station intervals do not overlap they belong to
                // different stretches of the road.
                if (k) {
                    const auto length=there.last.end-there.first.begin+
                        std::abs(there.first.lane-there.last.lane);
                    const int begin=std::max(a.station+1,length-b.station);
                    const int end=std::min(here.cuts[t+1].station,length-there.cuts[k-1].station-1);
                    if (begin>end) return;
                }
                if (i>j || (i==j && t>k)) continue;
                const int err=std::max(gap(a.before,b.after),gap(a.after,b.before));
                worst=std::max(worst,err);
                drift+=err;
                const auto at=ports.size();
                ports.push_back({a.rim,a.edge,at+1});
                ports.push_back({b.rim,b.edge,at});
                if (!k) continue;
                const auto& next=here.cuts[t+1];
                const auto& past=there.cuts[k-1];
                const bool shortGap=std::min(next.station-a.station,b.station-past.station)<approach;
                if (over(a,next) && over(past,b)) options.push_back({i,j,t,k-1,raised || shortGap});
                else if (shortGap) return;
            }
        }
        if (!PassageOrder::Contacts(action,terrain.relief,ports)) return;
        const auto deck=[&](SpanPair p,bool use) {
            for (const auto& [i,t] : {std::pair{p.first,p.a},std::pair{p.last,p.b}}) {
                auto& r=roads[i];
                if (use) r.decks.insert(r.cuts[t].before);
                else r.decks.erase(r.cuts[t].before);
            }
        };
        // A short gap forces both related bridges. Compare the resulting
        // profile and each distinct optional crossing. Giving a valley an
        // upper route must leave the other descents available.
        for (auto p : options) if (p.required) deck(p,true);
        consider(roads,worst,drift,draw);
        for (auto p : options) if (!p.required) {
            deck(p,true);
            consider(roads,worst,drift,draw);
            deck(p,false);
        }
    };
    const int mid=action.sum/2;
    if (raised) {
        // Endpoints can slide inside the first and last faces. Only
        // the incidence sequence and the driving level are fixed.
        for (int axis : {0,1}) {
            const auto station=[&](Point p){return axis ? p.x : p.y;};
            const auto transverse=[&](Point p){return axis ? p.y : p.x;};
            const int start=station(upperRoute.front()),end=station(upperRoute.back());
            if (start>=mid || end<=mid || end-start<2*interval) continue;
            const int centre=transverse(upperRoute.front());
            for (int lane=centre-interval;lane<=centre+interval;++lane) {
                const int other=action.sum-lane;
                if (std::abs(lane-other)<2*interval) continue;
                Corridor a{axis,lane,start,mid,0,false,true},b{axis,other,mid,end,0,false,true};
                if (!survey.LevelGround(a.At(start),CliffPortApproach) ||
                    !survey.LevelGround(b.At(end),CliffPortApproach)) continue;
                RoadCourse roads{{a,b,mid,{},{}}};
                if (trace(roads.front())) compare(roads,CoordinateHash(axis,lane,seed));
            }
        }
        return found;
    }
    // Each extra road uses one side of the central route. For two
    // roads the centre is between their axes, never on one of them.
    for (int axis : {0,1}) for (int count=1;count<=std::min(3,capacity);++count)
        for (int stride=pitch;stride<=pitch+(count==1 ? 0 : grade);++stride) {
        const int width=(count-1)*stride;
        if (width%2) continue;
        for (int lane=1+width/2;lane<action.sum-1-width/2;++lane) {
            if (std::abs(mid-lane)>std::min(map.Width(),map.Height())/2) continue;
            const int other=action.sum-lane;
            if (std::abs(lane-other)<width+2*highway.cellsPerBend) continue;
            RoadCourse roads;
            const int sign=lane<other ? 1 : -1;
            for (int offset=-width/2;offset<=width/2;offset+=stride) {
                const int a=lane+offset,b=other+offset;
                const auto [left,right]=map.AxisRange(a);
                const auto [begin,end]=map.AxisRange(b);
                FoldedHighway pair{{axis,a,left,right},{axis,b,begin,end},mid-sign*offset,{},{}};
                if (!trace(pair)) break;
                roads.push_back(std::move(pair));
            }
            if (int(roads.size())!=count) continue;

            compare(roads,CoordinateHash(axis ? lane : stride,axis ? stride : lane,seed));
        }
    }
    return found;
}

// When the action preserves the native axes, the whole chord can move to
// its next image. Only the contacts have to correspond. A different bank
// profile can move a bridge or a grade along one of the active chords.
RoadCourse SurveyAxisGroup(const Survey& survey,int capacity,std::uint32_t seed,
    std::span<const std::pair<Point,Point>> chords)
{
    const auto& terrain=survey.terrain;
    const auto& map=survey.map;
    const auto& action=map.symmetry;
    if (!capacity || terrain.water.independentCoasts || !terrain.water.primary.empty())
        return {};
    const auto rims=terrain.Boundaries();
    if (rims.empty() && chords.size()<6) return {};
    const bool axes=action.Exact() && Connectivity::Main(terrain.water.settlement.connectivity);
    const auto banks=std::ranges::count_if(rims,[](const auto& r){return r.waterRegion && !r.closed;});
    const int order=action.riverOrder ? action.riverOrder :
        (banks==2 && action.order%2==0 ? 2 : action.order);
    const int bankStep=action.order/order;
    const bool independent=!action.Enabled();
    const bool rivers=independent ? !terrain.water.regions.empty() : banks && (order==2 || order==4);
    if (!axes && !rivers) return {};
    const auto peers=independent ? std::vector<std::size_t>{} : action.RimPeers(rims);
    const auto fronts=independent ? std::vector<int>{} : action.Fronts(rims);
    const auto usable=[&](std::size_t rim) {
        return independent || (peers[rim]<rims.size() &&
            (fronts[rim]<0 || action.fronts[fronts[rim]].terminalOf<0));
    };
    const auto& profile=CliffRules::Highway();
    const int margin=survey.rules.PathRamp(profile.family,0).LandingDistance()+CliffPortApproach;
    const auto& held=map.fixtures.Established();
    using Wall=std::pair<std::size_t,int>;
    std::map<std::pair<Point,Point>,Wall> walls;
    for (std::size_t i=0;i<rims.size();++i) {
        int edge=0;
        for (const auto& e : rims[i].Edges()) walls.emplace(std::minmax(e.high,e.Low()),Wall{i,edge++});
    }
    const auto traceLeg=[&](FoldedHighway& road,const Corridor& c,int offset,std::vector<BridgeSpan>& spans,std::vector<RampPlacement>& ramps,
        bool commonAxis,int& shortest,bool river) {
        if (survey.Strip(c,c.begin,c.end)>=Survey::Coupled) return false;
        if (survey.At(c.At(c.begin)).waterOwner || survey.At(c.At(c.end)).waterOwner) return false;
        int last=c.begin;
        for (int s=c.begin+1;s<=c.end;++s) {
            const auto a=c.At(s-1),b=c.At(s);
            const auto prev=survey.At(a),next=survey.At(b);
            if (prev==next) continue;
            if (!prev.waterOwner && s-last<margin) return false;
            const auto wall=walls.find(std::minmax(a,b));
            if (wall==walls.end() || survey.NearHome(a) || survey.NearHome(b)) return false;
            const auto [rim,edge]=wall->second;
            if (!usable(rim)) return false;
            // Read the complete lower interval before assigning a grade
            // to the first cliff. A river with dry shoulders has four
            // surface changes but only two contacts with the upper road.
            if (!prev.waterOwner && prev.level==next.level+4) {
                int far=s;
                bool water=false;
                while (far<=c.end && far-s+1<=BridgeSpan::MaximumHighLength &&
                    survey.At(c.At(far)).level==next.level) {
                    water|=survey.At(c.At(far)).waterOwner!=0;
                    ++far;
                }
                // A planned crossing can also use two dry +4 banks,
                // including an independent shelf on the valley floor.
                // The usual head, clearance and detour checks still apply.
                if (far<=c.end && survey.At(c.At(far))==prev &&
                    (water || commonAxis || survey.ShortGap(c,s-1,far))) {
                    const auto toe=c.At(far-1),land=c.At(far);
                    const auto opposite=walls.find(std::minmax(toe,land));
                    if (opposite==walls.end() || survey.NearHome(toe) || survey.NearHome(land)) return false;
                    const auto [second,endEdge]=opposite->second;
                    if (!usable(second)) return false;
                    BridgeSpan span{a,land,prev.level,true,true};
                    span.SetHead(0,next.waterOwner!=0);
                    span.SetHead(span.Length(),survey.At(toe).waterOwner!=0);
                    if (!span.ValidExtent() || !terrain.water.AllowsLink(map,a,land)) return false;
                    for (int t=s;t<far;++t) if (survey.NearHome(c.At(t))) return false;
                    const auto space=span.Space(survey.rules,map,[&](Point p){return survey.At(p);});
                    if (held.PlacementConflict(map,space) || !survey.KeepsBankSupport(space)) return false;
                    road.cuts.push_back({a,b,offset+s-1-c.begin,prev.level,next.level,rim,edge});
                    road.cuts.push_back({toe,land,offset+far-1-c.begin,next.level,prev.level,second,endEdge});
                    road.decks.insert(a);
                    if (!water) shortest=std::min(shortest,span.Length());
                    spans.push_back(span);
                    last=s=far;
                    continue;
                }
            }
            if (!prev.waterOwner && !next.waterOwner) {
                if (std::abs(next.level-prev.level)!=4 || rims[rim].waterRegion) return false;
                const auto& shape=survey.rules.PathRamp(profile.family,rims[rim].Edges()[edge].outward);
                const auto grade=ProjectCrossing(rims[rim],rim,edge,shape);
                if (!RampWalkInsideLocalSize(map,grade) || held.PlacementConflict(map,grade.Space())) return false;
                ramps.push_back(grade);
            } else {
                // A level shore crossing uses the regular road bridge.
                if (prev.level!=next.level || (prev.waterOwner && next.waterOwner)) return false;
                if (prev.waterOwner) {
                    BridgeSpan span{c.At(last-1),b,prev.level};
                    if (!span.ValidExtent() || !terrain.water.AllowsLink(map,span.first,span.last)) return false;
                    for (int i=0;i<=span.Length();++i) {
                        const auto expected=survey.At(span.At(i));
                        for (int d : {-survey.half,survey.half}) {
                            const auto side=survey.At(span.At(i,d));
                            if (side!=expected && (!river || side.level!=expected.level ||
                                (side.waterOwner && expected.waterOwner) ||
                                std::min(i,span.Length()-i)>CliffPortApproach)) return false;
                        }
                    }
                    if (held.PlacementConflict(map,span.Space(survey.rules,map,[&](Point p){return survey.At(p);})))
                        return false;
                    spans.push_back(span);
                }
            }
            road.cuts.push_back({a,b,offset+s-1-c.begin,prev.level,next.level,rim,edge});
            last=s;
        }
        return (commonAxis || !road.cuts.empty()) && c.end-last>=margin;
    };
    const auto extent=map.Extent();
    RoadCourse choice;
    using Rank=std::tuple<int,int,int,std::uint32_t>;
    std::optional<Rank> best;
    const auto useful=[&](const std::vector<BridgeSpan>& spans,const std::vector<RampPlacement>& ramps) {
        // Include the planned crossings in the bypass distance. One
        // short deck must not cancel the value of another on the network.
        std::optional<LocalWalkGraph> graded;
        if (!spans.empty() && !ramps.empty()) graded.emplace(map,terrain.wet,ramps);
        for (const auto& span : spans) {
            auto walking=graded ? *graded : survey.walking;
            for (const auto& other : spans) if (&span!=&other) other.Attach(walking);
            const auto [before,after]=survey.TravelSpan(span).Measure(walking);
            if (!BridgeBenefit(before,after)) return false;
        }
        return true;
    };
    struct Crossing {
        FoldedHighway road;
        std::vector<BridgeSpan> spans;
        std::vector<RampPlacement> ramps;
        int water,cost;
        std::uint32_t tie;
    };
    std::vector<Crossing> crossings;
    const auto evaluate=[&](RoadCourse roads,std::uint32_t tie,bool commonAxis=false,bool river=false) {
        bool fits=true;
        int cost=0;
        std::vector<BridgeSpan> spans;
        int shortest=BridgeSpan::MaximumHighLength/2+1;
        std::vector<RampPlacement> ramps;
        for (std::size_t i=0;i<roads.size() && fits;++i) {
            auto& road=roads[i];
            const auto a=road.first;
            if (a.interior && (!survey.LevelGround(a.At(a.begin),CliffPortApproach) ||
                !survey.LevelGround(a.At(a.end),CliffPortApproach))) return;
            for (const auto& previous : std::span(roads).first(i)) {
                const auto b=previous.first;
                if (a.axis==b.axis) {
                    if (std::abs(a.lane-b.lane)<=ParallelClearance+profile.lanes) fits=false;
                } else if (!survey.LevelGround(a.At(b.lane),margin)) fits=false;
            }
            if (!fits || !traceLeg(road,a,0,spans,ramps,commonAxis,shortest,river)) return;
            int risk=survey.Conflict(a,a.begin,a.end,spans);
            if (road.turn>=0) {
                const auto& c=road.last;
                const int offset=a.end-a.begin+std::abs(c.lane-a.lane);
                if (!traceLeg(road,c,offset,spans,ramps,commonAxis,shortest,river)) return;
                risk+=survey.Conflict(c,c.begin,c.end,spans);
            }
            if (risk>=10000) return;
            cost+=risk+int(road.cuts.size())*profile.lanes;
        }
        if (independent && river) {
            int wet=0;
            for (const auto& span:spans) for (int i=1;i<span.Length();++i) {
                if (!survey.At(span.At(i)).waterOwner) continue;
                ++wet;
                break;
            }
            if (wet) crossings.push_back({std::move(roads.front()),std::move(spans),std::move(ramps),wet,cost,tie});
            return;
        }
        if (!independent) {
            // A folded family can have a level outer pair and a graded
            // centre. Only partner routes must agree on their contacts.
            std::vector<std::size_t> base;
            std::size_t total=0;
            for (const auto& road:roads) {
                const auto& mate=roads[*road.partner];
                if (road.cuts.size()!=mate.cuts.size() || road.decks.size()!=mate.decks.size()) return;
                base.push_back(total);
                total+=road.cuts.size();
            }
            if (!total && roads.size()>1 && roads.front().turn<0) return;
            std::vector<PassagePort> ports;
            for (auto& road : roads) for (std::size_t j=0;j<road.cuts.size();++j) {
                const auto count=road.cuts.size();
                const auto k=road.reversed ? count-1-j : j;
                const auto& a=road.cuts[j];
                const auto& b=roads[*road.partner].cuts[k];
                const auto before=road.reversed ? b.after : b.before;
                const auto after=road.reversed ? b.before : b.after;
                const auto start=road.reversed && k ? k-1 : k;
                if (road.decks.contains(a.before)!=((!road.reversed || k>0) &&
                    roads[*road.partner].decks.contains(roads[*road.partner].cuts[start].before))) fits=false;
                if (peers[a.rim]!=b.rim || survey.At(before).level!=a.from || survey.At(after).level!=a.to ||
                    bool(survey.At(a.before).waterOwner)!=bool(survey.At(before).waterOwner) ||
                    bool(survey.At(a.after).waterOwner)!=bool(survey.At(after).waterOwner)) fits=false;
                ports.push_back({a.rim,a.edge,base[*road.partner]+k});
                const auto error=action.Map(a.before,river ? bankStep : 1)-before;
                cost+=std::abs(error.x)+std::abs(error.y);
            }
            if (!fits || !PassageOrder::Contacts(action,rims,ports)) return;
            for (std::size_t i=0;i<ports.size();++i) {
                if (rims[ports[i].contour].waterRegion) continue;
                int period=0;
                for (auto j=i;;) {
                    j=ports[j].next;
                    ++period;
                    if (j==i || period>action.order) break;
                }
                if (period!=action.AccessOrder(fronts[ports[i].contour])) fits=false;
            }
            if (!fits) return;
        }
        if (river) {
            if (spans.empty() || (!ramps.empty() && bankStep!=1)) return;
            for (const auto& road:roads) cost-=(road.first.end-road.first.begin)/profile.lanes;
        }
        const Rank rank{river ? -int(spans.size()) : -int(roads.size()),shortest,cost,tie};
        if (best && rank>=*best) return;
        if (!useful(spans,ramps)) return;
        best=rank;
        choice=std::move(roads);
    };
    // Start at a river interval and grow the approaches on its two
    // shelves. An unrelated obstruction further inland need not block
    // the crossing. Pair the whole street under the bank action.
    if (rivers) {
        const int run=std::max(margin*2,std::min(map.Width(),map.Height())/4);
        for (int axis : {0,1}) for (int lane=1;lane<extent-1;++lane) {
            const auto [lo,hi]=map.AxisRange(lane);
            Corridor c{axis,lane,lo,hi};
            const auto at=[&](int t){return survey.At(c.At(t));};
            if (independent && hi-lo>=run && survey.Central(lane))
                evaluate({{c,c,-1}},CoordinateHash(axis,lane,seed),false,true);
            c.interior=true;
            for (int t=lo+1;t<hi;) {
                if (!at(t).waterOwner || at(t-1).waterOwner) { ++t; continue; }
                const int first=t;
                while (t<=hi && at(t).waterOwner) ++t;
                if (t>hi || at(t)!=at(first-1)) continue;
                const auto shelf=at(t);
                const auto clear=[&](int x){
                    return at(x)==shelf && survey.LevelGround(c.At(x),survey.half);
                };
                // Only the abutments need a common shelf. Where a
                // rotated street crosses this one, derive the necessary
                // extent from the actual junctions. traceLeg can then
                // reserve grades or elevated spans between junctions.
                int left=first-margin,right=t+margin;
                if (left<=lo || right>=hi) continue;
                const auto transverse=Leg(action.Map(c.At(lo),bankStep),action.Map(c.At(hi),bankStep));
                if (transverse.axis!=axis) {
                    for (int i=1;i<order;i+=2) {
                        const int crossing=Station(axis,action.Map(c.At(lo),i*bankStep));
                        left=std::min(left,crossing-margin);
                        right=std::max(right,crossing+margin);
                    }
                    if (left<=lo || right>=hi) continue;
                } else {
                    if (!clear(left) || !clear(right)) continue;
                    while (left>lo && clear(left-1)) --left;
                    while (right<hi && clear(right+1)) ++right;
                    while (left<=first-margin && !survey.LevelGround(c.At(left),CliffPortApproach)) ++left;
                    while (right>=t+margin && !survey.LevelGround(c.At(right),CliffPortApproach)) --right;
                }
                if (left>first-margin || right<t+margin || right-left<run) continue;
                c.begin=left;
                c.end=right;
                if (independent) {
                    evaluate({{c,c,-1}},CoordinateHash(first,lane,seed),false,true);
                    continue;
                }
                RoadCourse roads;
                auto leg=c;
                for (int i=0;i<order;++i) {
                    const auto p=action.Map(leg.At(leg.begin),bankStep),q=action.Map(leg.At(leg.end),bankStep);
                    if (p.x!=q.x && p.y!=q.y) break;
                    roads.push_back({leg,leg,-1});
                    leg=Leg(p,q);
                    leg.interior=true;
                    roads.back().reversed=Station(leg.axis,q-p)<0;
                    if (leg.axis==axis && leg.lane==lane) {
                        roads.back().partner=0;
                        roads.front().first.begin=std::max(left,leg.begin);
                        roads.front().first.end=std::min(right,leg.end);
                        roads.front().last=roads.front().first;
                        break;
                    }
                    roads.back().partner=roads.size();
                }
                if (roads.empty() || roads.back().partner!=std::size_t{} ||
                    (int(roads.size())>capacity && int(roads.size())*(right-left)>capacity*(extent-2)) ||
                    roads.front().first.end-roads.front().first.begin<run) continue;
                // A parallel pair needs a common transverse street.
                // The transverse can itself carry a bridge.
                const auto a=roads.front().first;
                if (roads.size()==2 && roads.back().first.axis==axis) {
                    const auto b=roads.back().first;
                    if (capacity<3 || a.lane>=b.lane || action.sum%2) continue;
                    const int mid=action.sum/2;
                    Corridor link{1-axis,mid,a.lane-margin,b.lane+margin};
                    link.interior=true;
                    if (link.begin<1 || link.end>=extent || !map.Contains(link.At(link.begin)) ||
                        !map.Contains(link.At(link.end))) continue;
                    roads.push_back({link,link,-1});
                    roads.back().partner=2;
                    roads.back().reversed=Station(link.axis,action.Map(link.At(link.end),bankStep)-
                        action.Map(link.At(link.begin),bankStep))<0;
                }
                bool joined=true;
                for (const auto& r:roads) {
                    const auto u=r.first;
                    if (!map.Contains(u.At(u.begin)) || !map.Contains(u.At(u.end))) joined=false;
                    for (const auto& other:roads) {
                        const auto v=other.first;
                        if (u.axis!=v.axis && (v.lane<u.begin+margin || v.lane>u.end-margin)) joined=false;
                    }
                }
                if (joined) evaluate(std::move(roads),CoordinateHash(axis,lane,seed),true,true);
            }
        }
    }
    if (!crossings.empty()) {
        // A free road has no compulsory return. Buy the best continuous
        // crossing first, then attach additional crossings on dry ground.
        // Only a genuine edge-to-edge street may form its own component.
        const int arm=std::max(margin,2*(CliffPortApproach+profile.lanes));
        std::vector<BridgeSpan> bridges;
        std::vector<RampPlacement> grades;
        std::set<std::pair<int,int>> requested;
        for (const auto& [p,q]:chords) {
            const auto c=Leg(p,q);
            requested.emplace(c.axis,c.lane);
        }
        using Value=std::tuple<int,int,int,int,int,std::uint32_t>;
        struct Option { std::size_t index; Value value; };
        while (int(choice.size())<capacity) {
            std::vector<Option> options;
            for (std::size_t i=0;i<crossings.size();++i) {
                const auto& candidate=crossings[i];
                const auto a=candidate.road.first;
                const int length=a.end-a.begin;
                int joints=0;
                const bool legal=std::ranges::all_of(choice,[&](const auto& previous) {
                    const auto b=previous.first;
                    if (a.axis==b.axis) return std::abs(a.lane-b.lane)>ParallelClearance+profile.lanes ||
                        std::max(a.begin,b.begin)>std::min(a.end,b.end)+arm;
                    const int room=std::min({b.lane-a.begin,a.end-b.lane,a.lane-b.begin,b.end-a.lane});
                    if (room<=-arm) return true;
                    if (room<arm || !survey.LevelGround(a.At(b.lane),margin)) return false;
                    const auto flat=[&](const FoldedHighway& street,int t) {
                        for (std::size_t j=0;j<street.cuts.size();++j) {
                            const auto& c=street.cuts[j];
                            if (std::abs(c.station-t)<margin) return false;
                            if (street.decks.contains(c.before) && j+1<street.cuts.size() &&
                                c.station<=t && t<=street.cuts[j+1].station) return false;
                        }
                        return true;
                    };
                    if (!flat(candidate.road,b.lane-a.begin) || !flat(previous,a.lane-b.begin)) return false;
                    ++joints;
                    return true;
                });
                if (!legal || (!joints && !choice.empty() && a.interior)) continue;
                options.push_back({i,{joints,-int(a.interior),candidate.water,
                    int(requested.contains({a.axis,a.lane})),length-candidate.cost/profile.lanes,candidate.tie}});
            }
            std::ranges::sort(options,std::greater<>{},&Option::value);
            const auto add=std::ranges::find_if(options,[&](const auto& option) {
                const auto& c=crossings[option.index];
                const auto n=bridges.size(),m=grades.size();
                bridges.insert(bridges.end(),c.spans.begin(),c.spans.end());
                grades.insert(grades.end(),c.ramps.begin(),c.ramps.end());
                if (useful(bridges,grades)) return true;
                bridges.erase(bridges.begin()+n,bridges.end());
                grades.erase(grades.begin()+m,grades.end());
                return false;
            });
            if (add==options.end()) break;
            choice.push_back(std::move(crossings[add->index].road));
            crossings.erase(crossings.begin()+add->index);
        }
    }
    if (!choice.empty() || !axes) return choice;
    // Connected triples of chords describe a set of folded streets.
    // Keep the turns flat. Both outer legs may climb or cross water.
    if ((independent || action.transform==MapSymmetry::Transform::Center) && chords.size()>=6 &&
        chords.size()%3==0 && int(chords.size()/3)<=capacity) {
        RoadCourse lines;
        for (std::size_t j=0;j<chords.size();j+=3) {
            const auto [p,q]=chords[j];
            const auto [r,s]=chords[j+1];
            const auto [t,u]=chords[j+2];
            const auto a=Leg(p,q),b=Leg(r,s),c=Leg(t,u);
            const auto clear=[&](Corridor leg) {
                if (leg.end-leg.begin<2*CliffPortApproach ||
                    survey.Strip(leg,leg.begin,leg.end)!=Survey::Direct) return false;
                for (int i=leg.begin;i<=leg.end;++i)
                    if (!survey.LevelGround(leg.At(i),survey.half,true)) return false;
                return true;
            };
            if (q!=r || s!=t || a.axis==b.axis || c.axis!=a.axis ||
                p!=a.At(map.AxisRange(a.lane).first) || u!=c.At(map.AxisRange(c.lane).second) ||
                // The diamond has alternating endpoint parity. Match
                // both interior bends exactly and clip each exit on
                // its own real outer row, as for straight diameters.
                (!independent && (Lane(a.axis,action.Map(p))!=Lane(a.axis,chords[chords.size()-1-j].second) ||
                    action.Map(q)!=chords[chords.size()-1-j].first ||
                    action.Map(s)!=chords[chords.size()-2-j].first)) ||
                !survey.LevelGround(q,CliffPortApproach) || !survey.LevelGround(t,CliffPortApproach) ||
                !clear(b)) break;
            lines.push_back({a,c,b.lane});
            if (!independent) lines.back().partner=chords.size()/3-1-j/3;
        }
        if (lines.size()*3==chords.size()) {
            evaluate(std::move(lines),seed,true);
            if (best) return choice;
        }
    }
    if (independent) return choice;
    // A diameter carried onto itself is already a complete orbit.
    // Survey it once, including a level crossing on an uncut saddle.
    if (chords.size()==1) {
        const auto [a,b]=chords.front();
        const auto c=Leg(a,b);
        const auto [lo,hi]=map.AxisRange(c.lane);
        const auto p=action.Map(c.At(c.begin)),q=action.Map(c.At(c.end));
        const bool reverse=Station(c.axis,q-p)<0;
        if (c.begin==lo && c.end==hi && Lane(c.axis,p)==c.lane && Lane(c.axis,q)==c.lane) {
            FoldedHighway road{c,c,-1};
            road.partner=0;
            road.reversed=reverse;
            evaluate({road},seed,true);
            if (best) return choice;
        }
    }
    // Two parallel cross-valley streets exchange their complete
    // profiles. Require their centre lines to be actual images before
    // reserving either crossing, including over dry valley floors.
    if (chords.size()==2 && action.transform==MapSymmetry::Transform::Center && capacity>=2) {
        const auto a=Leg(chords[0].first,chords[0].second);
        const auto b=Leg(chords[1].first,chords[1].second);
        if (a.axis==b.axis && Lane(a.axis,action.Map(a.At(a.begin)))==b.lane &&
            map.AxisRange(a.lane)==std::pair{a.begin,a.end} && map.AxisRange(b.lane)==std::pair{b.begin,b.end}) {
            FoldedHighway first{a,a,-1},second{b,b,-1};
            first.partner=1;
            second.partner=0;
            evaluate({first,second},seed,true);
            if (best) return choice;
        }
    }
    // Bounded chords are one network. The physical street count can
    // exceed the number of full diameters, but not their total mileage.
    RoadCourse streets;
    int mileage=0;
    for (auto [a,b]:chords) {
        auto c=Leg(a,b);
        const auto [lo,hi]=map.AxisRange(c.lane);
        const bool through=c.begin==lo && c.end==hi && action.Reflection() && chords.size()==2
            && Leg(chords[0].first,chords[0].second).axis!=Leg(chords[1].first,chords[1].second).axis;
        if (!through && (c.begin<=lo || c.end>=hi)) continue;
        mileage+=c.end-c.begin;
        c.interior=!through;
        streets.push_back({c,c,-1});
    }
    if (!streets.empty() && streets.size()==chords.size() && streets.size()==std::size_t(action.order) &&
        mileage<=capacity*(extent-2)) {
        for (std::size_t i=0;i<streets.size();++i) {
            auto& road=streets[i];
            road.partner=(i+1)%streets.size();
            const auto c=road.first;
            road.reversed=Station(streets[*road.partner].first.axis,
                action.Map(c.At(c.end))-action.Map(c.At(c.begin)))<0;
        }
        evaluate(std::move(streets),seed);
    }
    std::set<std::pair<int,int>> surveyed;
    for (int axis : {0,1}) for (int lane=1;lane<extent-1;++lane) {
        if (!survey.Central(lane) || surveyed.contains({axis,lane})) continue;
        RoadCourse roads;
        const auto path=[&](int side,int t) {
            const auto [lo,hi]=map.AxisRange(t);
            const Corridor c{side,t,lo,hi};
            return FoldedHighway{c,c,-1};
        };
        roads.push_back(path(axis,lane));
        while (true) {
            auto& here=roads.back();
            const auto c=here.first;
            surveyed.emplace(c.axis,c.lane);
            const auto next=action.Map(c.At(c.begin));
            const auto step=action.Map(c.At(c.begin+1))-next;
            const int side=step.x!=0,t=Lane(side,next);
            if (!survey.Central(t)) break;
            here.reversed=Station(side,step)<0;
            const auto it=std::ranges::find_if(roads,[&](const auto& r){return r.first.axis==side && r.first.lane==t;});
            if (it!=roads.end()) {
                if (it==roads.begin()) here.partner=0;
                break;
            }
            if (int(roads.size())>=capacity) break;
            here.partner=roads.size();
            roads.push_back(path(side,t));
        }
        if (!roads.back().partner || action.order%roads.size()) continue;
        evaluate(std::move(roads),CoordinateHash(axis,lane,seed));
    }
    return choice;
}

bool TouchesGrade(Corridor road,const FixedSpace& space,int half)
{
    const auto near=[&](Point p) {
        const int t=road.axis ? p.x : p.y;
        return t>=road.begin-half && t<=road.end+half && std::abs((road.axis ? p.y : p.x)-road.lane)<=half;
    };
    return std::ranges::any_of(space.body,near) || std::ranges::any_of(space.apron,near);
}

// Join the two runs of usable terminal stations immediately incident
// on the two landings. Skip the grade's own non-level mouth, never a
// second cliff, shore or gap in the LocalSize projection.
std::optional<Corridor> GradeCorridor(const Survey& survey,Corridor road,std::span<const int> stops,
    const HighwayGrade& grade,int length)
{
    const auto& r=grade.ramps.front();
    const auto station=[&](Point p) { return road.axis ? p.x : p.y; };
    const auto [a,b]=std::minmax({station(r.origin+r.shape->upperLanding),station(r.origin+r.shape->lowerLanding)});
    const int clearance=CliffPortApproach+survey.half;
    const auto left=a-clearance,right=b+clearance;
    if (right-left>length) return {};
    auto first=std::ranges::lower_bound(stops,left),last=std::ranges::lower_bound(stops,right);
    if (first==stops.end() || last==stops.end() || *first!=left || *last!=right) return {};
    for (int sign : {-1,1}) {
        const int start=sign<0 ? a : b;
        const auto face=survey.At(road.At(start));
        for (int i=1;i<clearance;++i)
            if (survey.At(road.At(start+sign*i))!=face) return {};
    }
    while (first!=stops.begin() && first[-1]==*first-1) --first;
    while (last+1!=stops.end() && last[1]==*last+1) ++last;
    // The same corridor may point straight at a partner ramp. Bound
    // its two terminal runs by those physical approaches as well.
    int lo=*first,hi=*last;
    for (const auto& peer : std::span(grade.ramps).subspan(1)) {
        const auto space=peer.Space();
        for (auto p : space.apron) {
            const int lane=road.axis ? p.y : p.x;
            if (std::abs(lane-road.lane)>CliffPortApproach) continue;
            if (station(p)<a) lo=std::max(lo,station(p)+clearance);
            else hi=std::min(hi,station(p)-clearance);
        }
    }
    if (lo>left || hi<right) return {};
    const int reach=std::min(length,hi-lo);
    road.begin=std::clamp((left+right-reach)/2,lo,hi-reach);
    road.end=road.begin+reach;
    road.terminalCost=4*(survey.map.Extent()-reach);
    road.interior=true;
    road.grade=&grade;
    return road;
}

// The two native axes are sufficient to connect points in any sector.
// Sweep a monotone itinerary in both diagonal directions, retaining a
// predecessor only at each bend. A quarter turn has two distinct arms,
// and may never occur inside the approach of another intersection.
RoadCourse ComposeHighways(const Survey& survey,RoadCourse course,int capacity,
    std::span<const HighwayGrade> grades,std::span<const int> fronts,std::string_view style,std::uint32_t seed,
    std::span<const std::pair<Point,Point>> chords,int localTarget,int districtStride)
{
    if (int(course.size())>=capacity) return course;
    const auto& map=survey.map;
    const auto& profile=CliffRules::Highway();
    const int extent=map.Extent(),size=std::min(map.Width(),map.Height());
    const int arm=2*(CliffPortApproach+profile.lanes);
    // A pair of flat 3x4 elbows needs two full runs of the long
    // dimension. Grades and junctions still use their own longer arms.
    const int bendRun=2*(profile.lanes+survey.half);
    const int gap=ParallelClearance+profile.lanes;
    const DomainOutline outline(map);
    const auto area=survey.terrain.water.startArea;
    const int radius=MapGenControls::StartingPlotGrowRadius(area);
    const int core=StartPlot::DiskSquared(area);
    const auto each=[&](auto visit) {
        for (int y=1;y<extent;++y) {
            const auto [lo,hi]=map.AxisRange(y);
            for (int x=lo;x<=hi;++x) visit(Point{x,y});
        }
    };
    // These are geometric station queries on the original faces. There
    // is no surface reservation along a potential itinerary.
    struct Step {
        bool open=false,stop=false,corner=false;
        unsigned joint=0;
    };
    std::vector<std::array<Step,2>> direct(extent*extent);
    std::vector<int> mileage(direct.size());
    const auto& reserved=map.fixtures.Established();
    each([&](Point p) {
        if (!survey.LevelGround(p,survey.half,true) || !survey.LeavesBankRoom(p)) return;
        const auto index=map.Index(p);
        const auto [lo,hi]=map.AxisRange(p.y);
        const int depth=std::min(p.x-lo,hi-p.x);
        bool stop=false,corner=false;
        if (map.InsideLocalSize(p,map.Level(p))) {
            stop=survey.LevelGround(p,CliffPortApproach);
            // The turn occupies the lane square here and one extra
            // transverse row on one of its arms. Both arm rows are
            // already included in the adjacent stations. Empty outside
            // corners of a bounding box do not belong to the pavement.
            corner=depth>=2*(survey.half+1);
            const int r=survey.half;
            if (!reserved.body.empty() || !reserved.clearance.empty())
                for (int dy=-r;corner && dy<=r;++dy) for (int dx=-r;dx<=r;++dx)
                    if (reserved.Blocks(p+Point{dx,dy})) corner=false;
            // Prefer useful mileage inside the playing field. A long
            // staircase skirting the hidden outer rows gets no credit.
            mileage[index]=4+std::min(8,depth*24/size);
            // Pavement is buildable in the home disk. Outside that disk,
            // crossing a home shelf competes with the opening mineral
            // grant. Do not reward centrality on those stations.
            if (localTarget) {
                for (const auto& seat:survey.terrain.water.settlement.slots) {
                    const auto d=p-seat.target;
                    const int distance=d.x*d.x+d.y*d.y;
                    if (distance>core && distance<=radius*radius) { mileage[index]=4; break; }
                }
            }
        }
        for (int axis : {0,1}) {
            const int s=Station(axis,p);
            const Corridor c{axis,Lane(axis,p),s,s};
            if (survey.Strip(c,s,s)==Survey::Direct) direct[index][axis]={true,stop,corner};
        }
    });
    // Length-weighted centre of the actual pavement. Around a large
    // basin, two one-ended courses should serve opposite shores.
    struct Distribution {
        long long x=0,y=0;
        int length=0;
        void Add(Point a,Point b,Point centre) {
            const auto delta=a-centre+b-centre;
            const int span=std::abs(b.x-a.x)+std::abs(b.y-a.y);
            x+=1LL*span*delta.x;
            y+=1LL*span*delta.y;
            length+=span;
        }
        int Offset() const { return int((std::abs(x)+std::abs(y))/std::max(1,length)); }
    };
    struct Lead {
        int value=0,length=-1,turns=0;
        Point start{};
        unsigned joined=0;
        const HighwayGrade* grade=nullptr;
        int integral=0,track=0,parent=0;
    };
    struct Ray {
        // A route at a bend points into the already finalised ray on
        // the other axis. Straight propagation keeps that same parent.
        std::vector<Lead> labels;
        int straight=0;
    };
    const bool paired=!course.empty();
    // On a six-way map a half-turn is still exact. A 60 degree image
    // of an X road is not a playable axis, so only use the subgroup
    // that preserves both native axes for copying flat pavement.
    const auto& action=map.symmetry;
    // A shared bank can serve several player districts. Split local
    // mileage across its actual images, not across unrelated copies of
    // a dry carriageway. Keep the full native subgroup for odd fans.
    const int banks=action.order/districtStride;
    const int roadPeriod=localTarget && banks%2==0 ? banks : action.order;
    const int order=std::gcd(4,roadPeriod),stepTurn=action.order/order;
    for (int n=int(course.size());n<capacity;n=int(course.size())) {
        auto allowed=direct;
        Distribution built;
        std::vector<Corridor> prior;
        std::vector<PlannedRamp> fixed;
        const auto protect=[&](const auto& cells) {
            for (auto p : cells) for (int y=-survey.half;y<=survey.half;++y)
                for (int x=-survey.half;x<=survey.half;++x) {
                    const auto q=p+Point{x,y};
                    if (map.Contains(q)) allowed[map.Index(q)]={};
                }
        };
        for (int i=0;i<n;++i) {
            const auto& road=course[i];
            const auto points=road.Points();
            // Even without longitudinal overlap two parallel exits
            // close together read as a doubled road along the map
            // edge. Compare the actual outward arms on that edge.
            for (int side:{0,1}) {
                const auto at=side ? points.back() : points.front();
                const auto inside=points[side ? points.size()-2 : 1];
                const auto armAxis=Leg(at,inside).axis;
                const bool positive=Station(armAxis,at-inside)>0;
                const auto lane=Lane(armAxis,at);
                const auto range=map.AxisRange(lane);
                if (Station(armAxis,at)!=(positive ? range.second : range.first)) continue;
                for (int t=std::max(1,lane-gap);t<=std::min(extent-1,lane+gap);++t) {
                    const auto [lo,hi]=map.AxisRange(t);
                    const auto q=Corridor{armAxis,t}.At(positive ? hi : lo);
                    if (map.Contains(q) && std::abs(q.x-at.x)==std::abs(q.y-at.y))
                        allowed[map.Index(q)][armAxis]={};
                }
            }
            if (const auto* grade=road.first.grade) {
                fixed.insert(fixed.end(),grade->ramps.begin(),grade->ramps.end());
                protect(grade->space.body);
                protect(grade->space.apron);
            }
            for (std::size_t j=1;j<points.size();++j) {
                if (road.shared && j==road.shared->leg+1) continue;
                built.Add(points[j-1],points[j],map.symmetry.center);
                const auto leg=Leg(points[j-1],points[j]);
                prior.push_back(leg);
                // Parallel clearance applies where the actual runs
                // overlap. Other arms may cross once, on a flat apron.
                for (int t=leg.begin-arm;t<=leg.end+arm;++t)
                    for (int d=-gap;d<=gap;++d) {
                        const Point p=leg.At(t)+(leg.axis ? Point{0,d} : Point{d,0});
                        if (!map.Contains(p)) continue;
                        auto& next=allowed[map.Index(p)];
                        const int room=std::min(t-leg.begin,leg.end-t);
                        if (room>=0 || std::abs(d)<arm) next[leg.axis]={};
                        if (std::abs(d)>=arm) continue;
                        auto& across=next[leg.axis^1];
                        across.corner=across.stop=false;
                        if (room<arm) across.open=false;
                        else if (!d && across.open) {
                            // A flat valley floor below a planned deck is
                            // not an at-grade junction. Crossing there would
                            // split only one of two corresponding spans.
                            bool elevated=false;
                            for (std::size_t k=1;k<road.cuts.size();++k) {
                                const auto a=road.cuts[k-1].before,b=road.cuts[k].after;
                                if (road.decks.contains(a) && p.x>=std::min(a.x,b.x) && p.x<=std::max(a.x,b.x)
                                    && p.y>=std::min(a.y,b.y) && p.y<=std::max(a.y,b.y)) elevated=true;
                            }
                            if (elevated || !survey.LevelGround(p,5)) across.open=false;
                            else across.joint=1u<<i;
                        }
                    }
            }
        }
        // Grades join two independently measured shelves. The ordinary
        // mouths travel with the lead and retain the original rim order.
        struct Link { Point a,b; const HighwayGrade* grade; };
        std::vector<Link> links;
        if (!paired) for (const auto& group : grades) {
            const auto& ramp=group.ramps.front();
            const auto step=Direction[ramp.outward];
            const int axis=ramp.outward%2;
            const int pad=CliffPortApproach+survey.half;
            const auto upper=ramp.origin+ramp.shape->upperLanding,lower=ramp.origin+ramp.shape->lowerLanding;
            const Point a=upper-Point{step.x*pad,step.y*pad},b=lower+Point{step.x*pad,step.y*pad};
            if (!map.Contains(a) || !map.Contains(b) || !allowed[map.Index(a)][axis].stop ||
                !allowed[map.Index(b)][axis].stop) continue;
            auto c=Leg(a,b);
            if (survey.Strip(c,c.begin,c.end)!=Survey::Direct) continue;
            if (std::ranges::any_of(prior,[&](auto line){return TouchesGrade(line,group.space,survey.half);}) ||
                std::ranges::any_of(course,[&](const auto& road) {
                    return road.first.grade && road.first.grade->space.PlacementConflict(map,group.space);
                })) continue;
            bool dry=true;
            for (int j=1;j<pad;++j) {
                const Point d{step.x*j,step.y*j};
                if (survey.At(upper-d)!=survey.At(upper) || survey.At(lower+d)!=survey.At(lower)) dry=false;
            }
            if (!dry) continue;
            const auto before=fixed.size();
            fixed.insert(fixed.end(),group.ramps.begin(),group.ramps.end());
            if (PassageOrder::Ramps(map.symmetry,survey.terrain.relief,fronts,fixed))
                links.push_back({a,b,&group});
            fixed.resize(before);
        }
        const int preferred=int(CoordinateHash(0,0,seed)&1)^(style=="parallel" ? 0 : n%2);
        const bool throughNetwork=std::ranges::any_of(course,[](const FoldedHighway& road) {
            return !road.first.interior && !road.last.interior;
        });
        RoadCourse best;
        using Rank=std::tuple<int,bool,int,int,bool,int,int,std::uint32_t>;
        std::optional<Rank> quality;
        std::vector<Point> split;
        // All images read the same uncommitted clearance survey. A fixed
        // street (including one with reversed ends) is charged only once.
        // Two distinct members may meet at a real junction, never at
        // their stops, on elbows or on parallel runs facing one another.
        const auto orbit=[&](const FoldedHighway& root,RoadCourse& family,bool& connected,int slots,int& components) -> int {
            // At most four native images. Merge only surveyed junctions.
            // Two intersecting images can still leave two others isolated.
            std::array<int,4> group{0,1,2,3};
            std::array<bool,4> anchored{connected};
            if (order==1 || root.first.grade) return 0;
            const auto fixed=[&](const auto& points,int k) {
                bool same=true,reversed=true;
                for (std::size_t j=0;j<points.size();++j) {
                    const auto q=action.Map(points[j],k);
                    same&=q==points[j];
                    reversed&=q==points[points.size()-1-j];
                }
                return same || reversed;
            };
            int period=order;
            if (order==4 && slots<order && !fixed(root.controls,2*stepTurn)) period=2;
            if (root.shared) {
                if (period==4 && !fixed(course[root.shared->route].controls,stepTurn)) period=2;
                if (!fixed(course[root.shared->route].controls,action.order/period)) return 0;
                return fixed(root.controls,action.order/period) ? period : 0;
            }
            for (int i=1;i<period;++i) {
                std::vector<Point> points;
                for (auto p:root.controls) points.push_back(action.Map(p,i*action.order/period));
                if (points==root.controls || std::equal(points.begin(),points.end(),root.controls.rbegin()))
                    break;
                if (int(family.size())>=slots) return false;
                // Opposite edges of the isometric domain are staggered
                // by one cell. Clip the image to its own two exits before
                // testing it, keeping the lane and the shared bends fixed.
                for (int k:{0,1}) {
                    if ((k ? root.last : root.first).interior) continue;
                    auto& tip=k ? points.back() : points.front();
                    const auto inner=points[k ? points.size()-2 : 1];
                    const auto line=Leg(tip,inner);
                    if (line.lane<1 || line.lane>=extent) return false;
                    const auto [lo,hi]=map.AxisRange(line.lane);
                    const int cut=Station(line.axis,tip-inner)>0 ? hi : lo;
                    if (std::abs(cut-Station(line.axis,tip))>1 ||
                        std::abs(cut-Station(line.axis,inner))<bendRun) return false;
                    tip=line.At(cut);
                }
                const auto first=points.front(),last=points.back();
                auto a=Leg(first,points[1]),b=Leg(points[points.size()-2],last);
                a.begin=Station(a.axis,first);
                b.end=Station(b.axis,last);
                a.interior=root.first.interior;
                b.interior=root.last.interior;
                if (localTarget && (!map.Contains(first) || !map.Contains(last) ||
                    !allowed[map.Index(first)][a.axis].stop || !allowed[map.Index(last)][b.axis].stop)) return 0;
                if (!a.interior && !b.interior) {
                    const auto edge=[](Point p,Point q) {
                        return p+p+Point{std::clamp(p.x-q.x,-1,1),std::clamp(p.y-q.y,-1,1)};
                    };
                    split.clear();
                    split.push_back(edge(first,points[1]));
                    for (auto p:points) split.push_back(p+p);
                    split.push_back(edge(last,points[points.size()-2]));
                    const auto areas=outline.Areas(split,split.front(),split.back());
                    if (!areas || 100*std::min(areas->first,areas->second)<
                        MinimumSidePercent*(areas->first+areas->second)) return false;
                }
                for (int k:{0,1}) {
                    const auto& c=k ? b : a;
                    const auto p=k ? last : first;
                    const auto d=p-points[k ? points.size()-2 : 1];
                    if (!map.Contains(p) || (c.interior ? !allowed[map.Index(p)][c.axis].stop :
                        map.Contains(p+Point{std::clamp(d.x,-1,1),std::clamp(d.y,-1,1)}))) return false;
                }
                unsigned joints=0;
                for (std::size_t j=1;j<points.size();++j) {
                    const auto c=Leg(points[j-1],points[j]);
                    if (j>1 && (!map.Contains(points[j-1]) || !allowed[map.Index(points[j-1])][c.axis].corner ||
                        !allowed[map.Index(points[j-1])][c.axis^1].corner)) return false;
                    for (int t=c.begin;t<=c.end;++t) {
                        const auto p=c.At(t);
                        if (!map.Contains(p)) return false;
                        const auto& here=allowed[map.Index(p)][c.axis];
                        if (!here.open || (here.joint&joints)) return false;
                        joints|=here.joint;
                    }
                }
                // Only a cross street bought with a spare through
                // diameter needs two existing trunks. An interior pair
                // shares a measured length allowance on its own.
                if (!localTarget && slots>capacity-n && std::popcount(joints)<2) return false;
                for (const auto& other:family) {
                    int hits=0;
                    for (std::size_t j=1;j<points.size();++j) for (std::size_t k=1;k<other.controls.size();++k) {
                        const auto u=Leg(points[j-1],points[j]),v=Leg(other.controls[k-1],other.controls[k]);
                        if (u.axis==v.axis) {
                            if (std::abs(u.lane-v.lane)<=gap &&
                                std::max(u.begin,v.begin)<=std::min(u.end,v.end)+arm) return false;
                            continue;
                        }
                        const int room=std::min({u.end-v.lane,v.lane-u.begin,v.end-u.lane,u.lane-v.begin});
                        if (room<=-arm) continue;
                        if (room<arm || ++hits>1 || !survey.LevelGround(u.At(v.lane),CliffPortApproach+survey.half))
                            return false;
                    }
                    connected|=hits!=0;
                    if (hits) {
                        const int from=group[i],to=group[&other-family.data()];
                        std::ranges::replace(group,from,to);
                    }
                }
                anchored[i]=joints!=0;
                family.push_back({a,b,points.size()==2 ? -1 : Station(a.axis,points[1])});
                family.back().controls=std::move(points);
            }
            {
                unsigned mask=0,linked=0;
                for (std::size_t k=0;k<family.size();++k) {
                    mask|=1u<<group[k];
                    if (anchored[k]) linked|=1u<<group[k];
                }
                components=std::popcount(mask);
                // An intersection on one bank does not attach the
                // reflected arm on a different bank.
                if (!localTarget && n && (root.first.interior || root.last.interior) &&
                    (mask&~linked)) return 0;
            }
            return period;
        };
        const auto consider=[&](std::span<const Point> points,int value,bool joined,const HighwayGrade* grade,
                std::optional<FoldedHighway::SharedLeg> host={},bool crossLink=false) {
            const auto unit=[](Point d){return Point{std::clamp(d.x,-1,1),std::clamp(d.y,-1,1)};};
            const auto first=points.front(),last=points.back();
            const auto start=unit(first-points[1]),finish=unit(last-points[points.size()-2]);
            const bool entry=!map.Contains(first+start),exit=!map.Contains(last+finish);
            // Interior roads share a mileage budget, including the
            // reflected street. Neither terminal may become a map exit.
            int mileageNeeded=0;
            if (localTarget) {
                if (entry || exit) return;
                for (std::size_t i=1;i<points.size();++i) {
                    const auto d=points[i]-points[i-1];
                    mileageNeeded+=std::abs(d.x)+std::abs(d.y);
                }
                if (mileageNeeded>localTarget) return;
            }
            // Only a boundary-to-boundary route can stand alone once
            // another arterial is present. An interior end needs a real
            // junction or a shared section, not just a nearby bridge.
            const bool attached=joined || host || crossLink;
            if (!localTarget && n && !(entry && exit) && !attached) return;
            const int turns=int(points.size())-2;
            int share=0;
            if (entry && exit) {
                split.clear();
                split.push_back(first+first+start);
                for (auto q : points) split.push_back(q+q);
                split.push_back(last+last+finish);
                if (auto area=outline.Areas(split,split.front(),split.back()))
                    share=int(10000*std::min(area->first,area->second)/(area->first+area->second));
            }
            // A folded course can reach opposite edges by following
            // the outside of the diamond. Price the actual polygon,
            // including all bends, before granting it through service.
            if (entry && exit && share<100*MinimumSidePercent) return;
            if (host && share<100*CentralShare) return;
            auto a=Leg(first,points[1]),b=Leg(points[points.size()-2],last);
            value+=size*(int(entry)+int(exit))+size*share/1000;
            if (joined) value+=size*(style=="parallel" ? 1 : 3);
            if (grade) value+=size;
            if (a.axis==preferred) value+=size/3;
            if (built.length) {
                auto balance=built;
                for (std::size_t i=1;i<points.size();++i) if (!host || i!=host->leg+1)
                    balance.Add(points[i-1],points[i],map.symmetry.center);
                value-=6*balance.Offset();
            }
            // The side area is a clearance test. Once there is room on
            // both sides, compare travel and bends instead of paying for
            // every last fraction of a percent along a winding shoreline.
            const int service=entry && exit ? 1+int(share>=100*CentralShare) : 0;
            // Keep a whole reserved axis in preference to two diagonal
            // banks of the same valley. An equally central crossing can
            // still carry a bridge or a grade instead of a flat chord.
            const bool designed=!turns && std::ranges::any_of(chords,[&](const auto& ends) {
                return (first==ends.first && last==ends.second) || (last==ends.first && first==ends.second);
            });
            const auto tie=CoordinateHash(last.x,last.y,seed+n);
            const int trunk=service>0 || crossLink ? 2 : int(attached);
            const int maxValue=localTarget && value>0 ? value*order : value+(!localTarget && !n && !service ? size*10 : 0);
            if (quality && Rank{localTarget ? 1 : trunk,true,0,order,true,maxValue,-turns,tie}<=*quality) return;
            if (grade) for (const auto& peer : std::span(grade->ramps).subspan(1)) {
                const auto space=peer.Space();
                for (std::size_t j=1;j<points.size();++j)
                    if (TouchesGrade(Leg(points[j-1],points[j]),space,survey.half)) return;
            }
            a.begin=Station(a.axis,first);
            b.end=Station(b.axis,last);
            a.interior=!entry;
            b.interior=!exit;
            a.grade=grade;
            RoadCourse family{{a,b,turns ? Station(a.axis,points[1]) : -1}};
            family.front().controls.assign(points.begin(),points.end());
            family.front().shared=host;
            family.reserve(order);
            bool linked=joined;
            const int slots=localTarget ? localTarget/std::max(mileageNeeded,size/3) : crossLink ? 2 : capacity-n;
            int components=1;
            const int matched=orbit(family.front(),family,linked,slots,components);
            if (crossLink && (!matched || family.size()!=2)) return;
            // Keep the exits of a symmetric through network paired.
            // An odd spare route can still join existing trunks inside
            // the frame without forcing another isolated border elbow.
            if (throughNetwork && order>1 && entry!=exit && !matched) return;
            if (!matched) family.resize(1);
            // The spare right-of-way of a single-ended arterial should
            // lead to a useful crossing. Count straight approaches on
            // both sides, excluding the elbows of the proposed road.
            if (!localTarget && !n && !service && !matched && capacity>1) {
                int bestArm=0;
                for (std::size_t j=1;j<points.size();++j) {
                    const auto c=Leg(points[j-1],points[j]);
                    for (int t=c.begin+arm;t<=c.end-arm;t+=arm/2) {
                        const auto p=c.At(t);
                        const int axis=c.axis^1;
                        if (!allowed[map.Index(p)][axis].open) continue;
                        const Point step=axis ? Point{1,0} : Point{0,1};
                        int reach=0;
                        for (int sign:{-1,1}) {
                            int depth=0;
                            const Point d{sign*step.x,sign*step.y};
                            for (auto q=p+d;depth<size/2 && map.Contains(q) &&
                                allowed[map.Index(q)][axis].open;q=q+d) ++depth;
                            if (depth<arm) { reach=0; break; }
                            reach+=depth;
                        }
                        bestArm=std::max(bestArm,reach);
                    }
                }
                value+=bestArm*10;
            }
            const bool jointPlan=matched && (linked || (!turns && style=="parallel"));
            // A self-mapped street is billed once. Two reflected arms
            // contribute their combined length before style breaks ties.
            if (localTarget) value*=int(family.size());
            const bool servesDistrict=localTarget && mileageNeeded>=size/3;
            // The district grant buys interior streets only. Prefer a
            // symmetric network to a single off-centre road. If a full
            // orbit scatters the grant among short disconnected pieces,
            // a connected axis or a longer half-turn pair can win.
            // Through roads have real exits and retain their own ranking.
            const int fragments=localTarget ?
                (components>1 && mileageNeeded*int(family.size())<size*components ? components-1 : 0) :
                (service || attached || !matched ? 0 : components-1);
            const Rank rank{localTarget ? int(servesDistrict) : trunk,!localTarget || matched!=0,-fragments,matched,
                designed || (localTarget ? matched && linked : jointPlan),value,-turns,tie};
            if (quality && rank<=*quality) return;
            best=std::move(family);
            quality=rank;
        };
        // Survey the continuous centreline itself. A longest-mileage
        // prefix can otherwise mask the axis before it reaches the far
        // exit, even when the whole road fits on its original floor.
        const auto diameter=[&](Point a,Point b) {
            const auto line=Leg(a,b);
            if (map.AxisRange(line.lane).first!=line.begin) return;
            const int z=map.Level(a);
            int score=0;
            bool clear=true,joined=false;
            for (int s=line.begin;s<=line.end;++s) {
                const auto p=line.At(s);
                const auto index=map.Index(p);
                const auto& part=allowed[index][line.axis];
                if (!part.open || map.Level(p)!=z) { clear=false; break; }
                score+=mileage[index];
                joined|=part.joint!=0;
            }
            if (clear) consider(std::array{a,b},score,joined,nullptr);
        };
        for (auto [a,b]:chords) diameter(a,b);

        // The farthest prefix on one bank need not start at a legal
        // station on the other banks. Intersect the longitudinal domains
        // first, then spend the shared length only on complete streets.
        // Sliding both ends together also exposes intersections hidden by
        // a longer approach that exhausts the allowance on one side.
        if (localTarget && order>1 && !n) {
            const int grant=localTarget/order;
            std::vector<std::pair<int,int>> starts;
            for (int axis : {0,1}) for (int lane=1;lane<extent-1;++lane) {
                const Corridor line{axis,lane};
                const auto [lo,hi]=map.AxisRange(lane);
                if (hi-lo<size/3) continue;
                starts.clear();
                std::size_t first=0;
                int score=0;
                const auto step=line.At(1)-line.At(0);
                // A half-turn (or reflection across the normal) can
                // exchange the two ends of the same physical street.
                const auto flip=action.Map(line.At(0),action.order/2);
                const bool reversible=Lane(axis,flip)==lane &&
                    action.Map(line.At(1),action.order/2)==flip-step;
                for (int s=lo;s<=hi;++s) {
                    const auto p=line.At(s);
                    bool open=true,stop=true;
                    int value=mileage[map.Index(p)];
                    for (int k=0;k<order;++k) {
                        const auto q=action.Map(p,k*stepTurn);
                        if (!map.Contains(q)) { open=false; break; }
                        const auto v=action.Map(p+step,k*stepTurn)-q;
                        const auto& at=allowed[map.Index(q)][int(v.x!=0)];
                        if (!at.open) { open=false; break; }
                        stop&=at.stop;
                        value=std::min(value,mileage[map.Index(q)]);
                    }
                    if (!open) { starts.clear(); first=0; score=0; continue; }
                    score+=value;
                    if (!stop) continue;
                    if (reversible) {
                        const int from=Station(axis,flip)-s;
                        if (s-from>=size/3 && (s-from)*(order/2)<=localTarget) {
                            const auto it=std::ranges::lower_bound(starts,from,{},&std::pair<int,int>::first);
                            if (it!=starts.end() && it->first==from)
                                consider(std::array{line.At(from),p},score-it->second,false,nullptr);
                        }
                    }
                    while (first<starts.size() && s-starts[first].first>grant) ++first;
                    if (first<starts.size() && s-starts[first].first>=size/3)
                        consider(std::array{line.At(starts[first].first),p},score-starts[first].second,false,nullptr);
                    starts.emplace_back(s,score);
                }
            }
        }
        // Longest-path labels alone can discard a straight member in
        // favour of a staircase near a hidden map edge. Test the whole
        // family at its actual intercept before comparing folded rays.
        if (order>1) for (int lane=1;lane<extent-1;++lane) if (survey.Central(lane)) {
            const auto [lo,hi]=map.AxisRange(lane);
            for (int axis:{0,1}) {
                const Corridor line{axis,lane};
                diameter(line.At(lo),line.At(hi));
            }
        }
        // An exit can reach a trunk directly or by bending around a
        // promontory. Survey both sides of the trunk before committing
        // either junction. A merged segment earns mileage only once.
        if (!paired) for (int i=0;i<n;++i) {
            const auto& host=course[i];
            if (host.first.grade || host.controls.size()!=2 || std::ranges::any_of(course,
                [&](const auto& road){return road.shared && road.shared->route==std::size_t(i);})) continue;
            const auto trunk=Leg(host.controls.front(),host.controls.back());
            const int axis=trunk.axis^1;
            struct Arm {
                Point end,tee;
                int length,value;
                std::optional<Point> corner;
            };
            std::array<std::vector<Arm>,2> arms;
            // A backwards sweep from each edge gives every candidate
            // corner its unobstructed transverse run to an exit.
            struct Reach { int length=0,value=0; };
            std::vector<std::array<Reach,2>> outlets(direct.size());
            for (int lane=1;lane<extent;++lane) {
                const auto [lo,hi]=map.AxisRange(lane);
                const Corridor line{trunk.axis,lane};
                for (int side:{0,1}) {
                    Reach out;
                    for (int j=0;j<=hi-lo;++j) {
                        const auto q=line.At(side ? hi-j : lo+j);
                        const auto at=map.Index(q);
                        const auto& part=allowed[at][trunk.axis];
                        if (!part.open || part.joint) break;
                        outlets[at][side]=out;
                        ++out.length;
                        out.value+=mileage[at];
                    }
                }
            }
            const int minimumArm=std::max(size/4,2*arm);
            for (int t=trunk.begin+arm;t<=trunk.end-arm;++t) {
                const auto tee=trunk.At(t);
                const auto& joint=allowed[map.Index(tee)][axis];
                if (!joint.open || joint.joint!=(1u<<i)) continue;
                for (int side : {0,1}) {
                    const auto step=Direction[axis^(2*side)];
                    auto q=tee;
                    int length=0,value=0;
                    std::array<std::optional<Arm>,2> bends;
                    while (map.Contains(q+step)) {
                        const auto index=map.Index(q+step);
                        const auto& at=allowed[index][axis];
                        if (!at.open || at.joint) break;
                        value+=mileage[index];
                        ++length;
                        q=q+step;
                        if (length<arm || !at.corner || !allowed[index][trunk.axis].corner) continue;
                        for (int edge:{0,1}) {
                            const auto tail=outlets[index][edge];
                            if (tail.length<bendRun || length+tail.length<minimumArm) continue;
                            const int score=value+tail.value-4*profile.cellsPerBend;
                            const int station=Station(trunk.axis,q)+(edge ? tail.length : -tail.length);
                            if (!bends[edge] || score>bends[edge]->value)
                                bends[edge]=Arm{Corridor{trunk.axis,Lane(trunk.axis,q)}.At(station),
                                    tee,length+tail.length,score,q};
                        }
                    }
                    if (length>=minimumArm && !map.Contains(q+step))
                        arms[side].push_back({q,tee,length,value});
                    for (const auto& bent:bends) if (bent) arms[side].push_back(*bent);
                }
            }
            for (const auto& a : arms[0]) for (const auto& b : arms[1]) {
                const int along=Station(trunk.axis,b.tee-a.tee);
                const int common=std::abs(along);
                const int added=a.length+b.length;
                if (common<=gap || common>added || added<3*size/4) continue;
                // A guest must advance along the carrier. Turning back
                // alongside its own shared segment would create a hook.
                if (Station(trunk.axis,a.end-a.tee)*along>0 ||
                    Station(trunk.axis,b.end-b.tee)*along<0) continue;
                std::array<Point,6> points;
                auto end=points.begin();
                *end++=a.end;
                if (a.corner) *end++=*a.corner;
                const auto shared=std::size_t(end-points.begin());
                *end++=a.tee;
                *end++=b.tee;
                if (b.corner) *end++=*b.corner;
                *end++=b.end;
                if (added+common<(end-points.begin()-2)*profile.cellsPerBend+2*profile.lanes) continue;
                consider(std::span(points.begin(),end),a.value+b.value+size-8*profile.cellsPerBend,true,nullptr,
                    FoldedHighway::SharedLeg{std::size_t(i),shared});
            }
        }
        for (int sign : {-1,1}) {
            const std::array<Point,2> forward{Point{0,sign},Point{1,0}};
            std::vector<std::array<Ray,2>> rays(direct.size());
            std::map<std::pair<Point,int>,Link> lifts;
            for (auto link : links) {
                const int axis=link.a.y==link.b.y;
                if (Station(axis,link.b-link.a)*Station(axis,forward[axis])<0) std::swap(link.a,link.b);
                lifts.try_emplace({link.b,axis},link);
            }
            const auto ray=[&](Point p,int axis)->Ray& {return rays[map.Index(p)][axis];};
            std::vector<Point> points;
            const int turnLimit=(2*(sign>0 ? map.Height() : map.Width())-2*profile.lanes)/profile.cellsPerBend;
            const auto inspect=[&](Point p,int axis,const Lead& end,bool exit) {
                const bool seam=order>1 && !end.grade && !end.joined && !exit &&
                    action.Map(p,action.order/2)==p;
                if (!localTarget && !exit && !seam && quality && std::get<0>(*quality)>int(end.joined!=0)) return;
                // A crossing street has useful frontage on both sides
                // of its junction even if the bank is narrower than a
                // standalone arterial. Keep the full bend allowance.
                const int minimum=localTarget ? bendRun : end.joined ? 2*arm : std::max(arm,size/3);
                if (end.length<minimum || end.length<end.turns*profile.cellsPerBend+2*profile.lanes)
                    return;
                points.clear();
                points.push_back(p);
                int side=axis;
                for (const auto* leg=&end;;) {
                    points.push_back(leg->start);
                    if (!leg->turns) break;
                    side^=1;
                    leg=&ray(leg->start,side).labels[leg->parent];
                }
                std::ranges::reverse(points);
                consider(points,end.value,end.joined!=0,end.grade);
                if (!seam) return;
                // A ray arriving on the invariant line can continue into
                // its own image. Remove the split station on a straight
                // continuation. A diagonal mirror instead leaves one bend.
                const auto mate=[&](Point q){return action.Map(q,action.order/2);};
                const auto incoming=points[points.size()-2];
                if (mate(incoming)==incoming) return;
                const bool bend=mate(incoming)-p!=p-incoming;
                const auto sideOf=[&](Point q) {
                    const auto d=q-mate(q),v=incoming-mate(incoming);
                    return d.x*v.x+d.y*v.y;
                };
                if (bend && std::ranges::any_of(std::span(points).first(points.size()-1),
                    [&](Point q){return sideOf(q)<=0;})) return;
                // The longest incoming ray can exceed half a district
                // grant. Clip its first straight run at a legal stop before
                // reflecting, keeping the full clearance of every elbow.
                int lengthUsed=end.length,worth=end.value;
                if (localTarget && lengthUsed>localTarget/2) {
                    const auto run=Leg(points[0],points[1]);
                    const auto delta=points[1]-points[0];
                    const Point step{std::clamp(delta.x,-1,1),std::clamp(delta.y,-1,1)};
                    while (lengthUsed>localTarget/2 || !allowed[map.Index(points[0])][run.axis].stop) {
                        if (std::abs(Station(run.axis,points[1]-points[0]))<=bendRun) return;
                        points[0]=points[0]+step;
                        worth-=mileage[map.Index(points[0])];
                        --lengthUsed;
                    }
                }
                const auto length=points.size()-1;
                if (!bend) points.pop_back();
                if (2*lengthUsed<(2*end.turns+int(bend))*profile.cellsPerBend+2*profile.lanes) return;
                for (std::size_t j=length;j-->0;) {
                    const auto q=mate(points[j]);
                    const auto line=Leg(points.back(),q);
                    if (!map.Contains(q)) return;
                    for (int t=line.begin;t<=line.end;++t) {
                        const auto& here=allowed[map.Index(line.At(t))][line.axis];
                        if (!here.open || here.joint) return;
                    }
                    if (points.size()>1) {
                        const auto& corner=allowed[map.Index(points.back())];
                        if (!corner[0].corner || !corner[1].corner) return;
                    }
                    points.push_back(q);
                }
                const auto from=points.front(),delta=points[1]-from;
                const auto before=from-Point{std::clamp(delta.x,-1,1),std::clamp(delta.y,-1,1)};
                if (localTarget) {
                    const auto other=mate(from);
                    const auto last=Leg(points[points.size()-2],other);
                    if (!allowed[map.Index(other)][last.axis].stop) return;
                } else if (map.Contains(before) || map.Contains(mate(before))) return;
                consider(points,2*worth-size-int(bend)*profile.cellsPerBend,false,nullptr);
            };
            // Once a leg has its required run-in it can advance one
            // station at a time. A grade is a single directed link: all
            // of its intervening rows are accounted for in one step.
            for (int row=1;row<extent;++row) {
                const int y=sign>0 ? row : extent-row;
                const auto [lo,hi]=map.AxisRange(y);
                for (int x=lo;x<=hi;++x) for (int axis : {0,1}) {
                    const Point p{x,y},step=forward[axis];
                    const auto& here=allowed[map.Index(p)][axis];
                    if (!here.open) continue;
                    auto& current=ray(p,axis);
                    const auto advance=[&](Lead& offer,int length,int gain,unsigned joined) {
                        if (localTarget && (offer.track || offer.length+length>localTarget)) return false;
                        if ((joined&offer.joined) || (offer.track && offer.turns>turnLimit)) return false;
                        if (joined) gain+=size;
                        offer.joined|=joined;
                        offer.value+=gain;
                        offer.length+=length;
                        if (offer.track) {
                            // u = x + sign*y increases one per station.
                            // Integrate the transverse coordinate over
                            // this leg including both half-endpoints.
                            const int v=p.x-sign*p.y;
                            const int strip=length*(2*v+(axis ? -length : length));
                            offer.integral+=offer.track==1 ? strip : -strip;
                        }
                        return true;
                    };
                    const auto add=[&](Lead offer,int length,int gain,unsigned joined) {
                        if (!advance(offer,length,gain,joined)) return;
                        // A shorter prefix with fewer turns may be the
                        // only way of reaching the far bank within the
                        // normal mileage-per-elbow contract. Keep the
                        // Pareto frontier rather than testing just one
                        // extreme at the exit. On a given sweep all
                        // through prefixes here have the same length.
                        const auto dominates=[](const Lead& a,const Lead& b) {
                            return a.track==b.track && (!a.track || (a.turns<=b.turns &&
                                !(a.joined&~b.joined) && (!a.grade || a.grade==b.grade))) &&
                                std::tie(a.integral,a.value,a.length)>=std::tie(b.integral,b.value,b.length);
                        };
                        for (const auto& other:current.labels) if (dominates(other,offer)) return;
                        std::erase_if(current.labels,[&](const auto& other){ return dominates(offer,other); });
                        current.labels.push_back(offer);
                    };
                    current.straight=1;
                    if (map.Contains(p-step)) {
                        const auto& prev=ray(p-step,axis);
                        current.straight+=prev.straight;
                        // The new ray starts empty. Straight propagation
                        // adds identical costs per track, and the joint
                        // mask is disjoint from every surviving label.
                        // Their dominance relation and order cannot change.
                        current.labels.reserve(prev.labels.size());
                        for (auto before:prev.labels) if (advance(before,1,mileage[map.Index(p)],here.joint))
                            current.labels.push_back(before);
                    }
                    const auto reach=[&](Point from,const HighwayGrade* grade) {
                        int gain=0;
                        unsigned joined=0;
                        for (Point q=from;q!=p;) {
                            q=q+step;
                            const auto& station=allowed[map.Index(q)][axis];
                            if (station.joint&joined) return;
                            joined|=station.joint;
                            gain+=grade ? 8 : mileage[map.Index(q)];
                        }
                        const int length=std::abs(Station(axis,p-from));
                        const auto& start=allowed[map.Index(from)][axis];
                        const bool edge=!map.Contains(from-step);
                        const bool outer=edge && !map.Contains(from-forward[axis^1]);
                        const bool turn=start.corner && allowed[map.Index(from)][axis^1].corner;
                        for (int k=0;k<3;++k) if (localTarget ? !k && start.stop && !edge : k ? outer : (start.stop || edge))
                            add({edge ? size : 0,0,0,from,0,grade,0,k},length,gain,joined);
                        if (grade) for (auto before:ray(from,axis).labels) if (!before.grade) {
                            before.grade=grade;
                            add(before,length,gain,joined);
                        }
                        if (!turn) return;
                        const auto& parents=ray(from,axis^1).labels;
                        for (int i=0;i<int(parents.size());++i) {
                            auto before=parents[i];
                            if (grade && before.grade) continue;
                            if (grade) before.grade=grade;
                            ++before.turns;
                            before.start=from;
                            before.parent=i;
                            const int bend=style=="folded" ? 3 : 4;
                            add(before,length,gain-bend*profile.cellsPerBend,joined);
                        }
                    };
                    if (current.straight>bendRun) reach(p-Point{step.x*bendRun,step.y*bendRun},nullptr);
                    if (!lifts.empty()) if (auto it=lifts.find({p,axis});it!=lifts.end())
                        reach(it->second.a,it->second.grade);
                    const bool exit=!map.Contains(p+step);
                    const bool outer=exit && !map.Contains(p+forward[axis^1]);
                    for (const auto& end:current.labels)
                        if (end.track ? outer : (here.stop || exit)) inspect(p,axis,end,exit);
                }
            }
        }
        // An odd remaining diameter can fund two shorter cross streets
        // on opposite banks. Each must actually join two separate trunks
        // and the sum must fit in that single diameter. This also avoids
        // a lone, unpaired exit on just one side of a valley.
        if (order>1 && n>=2 && n+1==capacity && (!quality || !std::get<3>(*quality))) {
            const int tail=arm+2*CliffPortApproach;
            for (int axis:{0,1}) for (int lane=1;lane<extent-1;++lane) {
                const Corridor c{axis,lane};
                const auto [lo,hi]=map.AxisRange(lane);
                const auto at=[&](int t){return allowed[map.Index(c.At(t))][axis];};
                int first=-1;
                unsigned crossed=0;
                for (int t=lo;t<=hi;++t) {
                    const auto part=at(t);
                    if (!part.open) { first=-1; crossed=0; continue; }
                    if (!part.joint) continue;
                    if (first>=0 && !(crossed&part.joint)) {
                        const int a=first-tail,b=t+tail;
                        if (a>=lo && b<=hi && 2*(b-a)<=extent-2 && at(a).stop && at(b).stop) {
                            bool clear=true;
                            int value=0;
                            for (int s=a;s<=b;++s) {
                                const auto cell=at(s);
                                if (!cell.open || (cell.joint && s!=first && s!=t)) { clear=false; break; }
                                value+=mileage[map.Index(c.At(s))];
                            }
                            if (clear) consider(std::array{c.At(a),c.At(b)},value,true,nullptr,{},true);
                        }
                    }
                    first=t;
                    crossed=part.joint;
                }
            }
        }
        if (best.empty()) break;
        for (auto& route:best) course.push_back(std::move(route));
    }
    return course;
}

// Track the coasts served by each road. A flat road is buildable ground.
// Only native crossing space and the actual inter-island links constrain it.
class IslandCorridors {
    struct Line {
        struct Frontage { int first,past; unsigned island; };
        std::vector<Frontage> reaches,coasts;
        std::vector<CurveCut> tooNarrow;
    };
    std::array<std::vector<Line>,2> lanes;
    bool join=false;
    int transfer=0;
    std::span<const BankApproach> passages;
    // Predicted dry continuation of a planned bank axis. These
    // projections guide the choice of a transverse road only. The
    // physical bank and junction still need their actual clearances.
    struct Arm { Corridor reach; unsigned island; const BankApproach* crossing; };
    std::vector<Arm> arms;
    std::map<unsigned,int> shortestThrough;
    std::vector<Corridor> trunks;
    int margin=0;
public:
    IslandCorridors(const Survey& survey,bool through) {
        const auto& water=survey.terrain.water;
        if (!through) return;
        // A shore clipped by LocalSize can leave an independent bank
        // beyond the range of a wood span. Let a through highway serve
        // it on the same footing as an island before its axis is fixed.
        const bool mainland=water.primary.empty();
        BankNetwork banks;
        if (mainland) {
            banks=BankNetwork::Survey(survey.map,water,[&](Point p){return survey.At(p);},
                BankNetwork::Coast::Movable);
            banks.CombineShortCrossings(survey.map,water,survey.terrain.wet);
            if (banks.land.size()<2) return;
        }
        join=mainland || !water.independentCoasts;
        if (!mainland) passages=water.approaches;
        const int extent=survey.map.Extent();
        for (auto& list : lanes) list.resize(extent);
        const auto count=mainland ? banks.land.size() : water.primary.size();
        for (std::size_t id=0;id<count;++id) {
            std::map<int,std::vector<RegionSpan>> levels;
            const auto original=mainland ? std::move(banks.land[id]) :
                RegionInterior(water.primary[id].rims,extent);
            if (!join) for (int axis : {0,1}) for (auto r : axis ? original : TransposeSpans(original))
                lanes[axis][r.y].coasts.push_back({r.first,r.past,unsigned(water.settlement.coasts[id].link)});
            // Through islands already belong to a reserved crossing.
            // They are not additional destinations for another road.
            if (!mainland && water.primary[id].relayPeer) continue;
            for (auto row : original) for (int x=row.first;x<row.past;++x) {
                Point p{x,row.y};
                // Leave the same native shore and beach margin used at
                // flat bridge landings. Different levels never share a plot.
                if (!survey.LevelGround(p,BridgeSpan::HeadDepth)) continue;
                auto& runs=levels[survey.At(p).level];
                if (runs.empty() || runs.back().y!=p.y || runs.back().past!=x) runs.push_back({p.y,x,x+1});
                else ++runs.back().past;
            }
            std::vector<std::vector<RegionSpan>> shelves;
            for (const auto& [z,runs] : levels) for (auto& s : RegionComponents(runs))
                shelves.push_back(std::move(s));
            for (const auto& shelf : shelves) for (int axis : {0,1}) {
                for (auto run : axis ? shelf : TransposeSpans(shelf)) {
                    if (run.past-run.first<survey.half*2+1) continue;
                    lanes[axis][run.y].reaches.push_back({run.first,run.past,1u<<id});
                }
            }
        }
        if (mainland) return;
        margin=survey.half+BridgeSpan::HeadDepth+CliffPortApproach;
        constexpr int lead=BankApproach::Setback+BankApproach::ArmRows;
        std::map<Point,int> continuation;
        for (const auto& pass : passages) if (pass.highway) {
            // A proposed trunk on a shared transfer is one of the
            // original axes. An independent local chord must not turn
            // the common junction into two disconnected half-lines.
            for (int id : {pass.from,pass.to}) if (water.primary[id-1].roadHub) {
                const auto mouth=id==pass.from ? pass.a : pass.b;
                const auto hub=water.primary[id-1].center;
                transfer=id;
                const Point end=pass.a.x==pass.b.x ? Point{mouth.x,hub.y} : Point{hub.x,mouth.y};
                trunks.push_back(Leg(mouth,end));
            }
        }
        for (const auto& turn : water.bankTurns) {
            int length=0;
            turn.EachLeg([&](Point a,Point b) {
                const auto leg=Leg(a,b);
                trunks.push_back(leg);
                length+=leg.end-leg.begin;
            });
            // Compare local proposals with the whole line on the
            // opposite bank, including the second deck after a turn.
            for (const auto& other : passages) {
                if (other.a==turn.first || other.b==turn.first)
                    continuation[turn.last]=length+other.length+lead;
                if (other.a==turn.last || other.b==turn.last)
                    continuation[turn.first]=length+other.length+lead;
            }
        }
        for (const auto& pass : passages) {
            const auto deck=Leg(pass.a,pass.b);
            const auto& line=lanes[deck.axis][deck.lane];
            std::array lengths{lead,lead};
            if (auto it=continuation.find(pass.a);it!=continuation.end()) lengths[0]=it->second;
            if (auto it=continuation.find(pass.b);it!=continuation.end()) lengths[1]=it->second;
            for (const auto& r : line.reaches) {
                const int first=r.first,last=r.past-1;
                if (last-first<2*CliffPortApproach) continue;
                const int id=std::countr_zero(r.island)+1;
                if ((id==pass.from && std::abs(deck.begin-last)<=BankApproach::Apron) ||
                    (id==pass.to && std::abs(deck.end-first)<=BankApproach::Apron)) {
                    // The far side of a planned junction is not part
                    // of the approach. A frontage beyond the turn must
                    // not be credited with a connection that ends there.
                    auto arm=Corridor{deck.axis,deck.lane,first,last};
                    for (const auto& turn : water.bankTurns) {
                        if (id!=turn.island) continue;
                        const Point mouth=id==pass.from ? pass.a : pass.b;
                        if (turn.first!=mouth && turn.last!=mouth) continue;
                        const int bend=Station(deck.axis,turn.bend);
                        if (id==pass.from) arm.begin=std::max(first,bend);
                        else arm.end=std::min(last,bend);
                    }
                    if (arm.begin<=arm.end) arms.push_back({arm,r.island,&pass});
                    int& length=lengths[id==pass.to];
                    length=std::max(length,arm.end-arm.begin);
                }
            }
            if (pass.highway) for (auto id : {pass.from,pass.to}) {
                const int length=pass.length+lengths[0]+lengths[1];
                const auto [it,added]=shortestThrough.emplace(1u<<(id-1),length);
                if (!added) it->second=std::min(it->second,length);
            }
        }
        if (join) return;
        // A scenic crossing needs two actual abutments, two independent
        // highway arms and a navigable gap. Eliminate a chord that cannot
        // host them before it can pull either bank towards the road.
        for (int axis : {0,1}) for (int lane=0;lane<extent;++lane) {
            auto& profile=lanes[axis][lane];
            auto& intervals=profile.coasts;
            std::ranges::sort(intervals,{},&Line::Frontage::first);
            const Corridor c{axis,lane,0,0};
            for (std::size_t i=1;i<intervals.size();++i) {
                const auto left=intervals[i-1],right=intervals[i];
                if (left.island==right.island) continue;
                const int a=left.past,b=right.first-1;
                if (b-a>BridgeSpan::MaximumHighLength) continue; // divided by relay islands
                const auto surface=[&](Point p){return survey.At(p);};
                if (b>=a && BridgeSpan{c.At(a),c.At(b),survey.At(c.At(a)).level+4,true,true}.SeaGap(survey.map,surface))
                    continue;
                profile.tooNarrow.push_back({a-1,b+1});
            }
        }
    }
    bool Admits(Corridor c,int first,int last) const {
        if (!Active()) return true;
        // A local grade or terminal must not occupy the selected
        // bend between two bridges. Its frontage is already served.
        for (const auto& turn : trunks) {
            if (turn.axis==c.axis) {
                if (std::abs(c.lane-turn.lane)<=ParallelClearance && first<=turn.end+margin && last>=turn.begin-margin)
                    return false;
            } else if (first<=turn.lane+margin && last>=turn.lane-margin &&
                c.lane>=turn.begin-margin && c.lane<=turn.end+margin) return false;
        }
        if (std::ranges::any_of(passages,[&](const BankApproach& pass) {
                return pass.Overlaps(c.At(first),c.At(last),margin);
            })) return false;
        if (join) return true;
        return std::ranges::none_of(lanes[c.axis][c.lane].tooNarrow,[&](auto gap) {
            return first<=gap.first && gap.last<=last;
        });
    }
    bool Active() const { return !lanes.front().empty(); }
    unsigned Frontage(Corridor c) const {
        unsigned result=0;
        for (auto r : lanes[c.axis][c.lane].reaches)
            if (std::max(c.begin,r.first)<std::min(c.end+1,r.past)) result|=r.island;
        return result;
    }
    // A single transverse road can serve several straits. Two such
    // roads on different islands are connected when they serve opposite
    // ends of the same deck, even if their own axes never intersect.
    static bool Meets(Corridor c,Corridor bank) {
        const int stub=2*(CliffRules::Highway().lanes+CliffPortApproach);
        return c.axis!=bank.axis && bank.begin<=c.lane && c.lane<=bank.end &&
            std::min(bank.lane-c.begin,c.end-bank.lane)>stub;
    }
    int Contacts(Corridor c,std::span<const Corridor> chosen,bool& linked) const {
        if (!join) return 0;
        const auto reachesHub=[&](const BankApproach& p) {
            return transfer && (p.from==transfer || p.to==transfer);
        };
        int count=0;
        for (const auto& arm : arms) if (arm.crossing->highway && Meets(c,arm.reach)) {
            ++count;
            if (!linked) for (const auto& peer : arms) {
                if (!peer.crossing->highway || arm.island==peer.island) continue;
                const bool same=arm.crossing==peer.crossing;
                const bool viaHub=reachesHub(*arm.crossing) && reachesHub(*peer.crossing);
                if ((same || viaHub) && std::ranges::any_of(chosen,[&](Corridor road){
                    return Meets(road,peer.reach);
                })) linked=true;
            }
        }
        return count;
    }
    int Reach(Corridor c,unsigned served) const {
        const auto current=Frontage(c);
        int tied=0,repeated=0;
        for (const auto& [bank,island,crossing] : arms) {
            if (!(current&island)) continue;
            if (c.axis==bank.axis) {
                if (std::abs(c.lane-bank.lane)<=ParallelClearance)
                    repeated=std::max(repeated,std::min(c.end,bank.end)-std::max(c.begin,bank.begin));
            } else if (Meets(c,bank)) tied=std::max(tied,crossing->length);
        }
        // A road terminating on its own island should at least be as
        // useful as the shortest through route already reserved there.
        // Short transverse feeders count the trunk they really meet.
        // A hub already connects the banks. A parallel island street
        // cannot replace a spoke or claim the length of its crossing.
        if (transfer && !tied) return -1;
        int shortest=INT_MAX;
        if (!tied) for (const auto& [island,length] : shortestThrough)
            if (current&island) shortest=std::min(shortest,length);
        if (shortest!=INT_MAX && c.end-c.begin<shortest) return -1;
        // A tee adds the existing crossing to the connected route.
        // Discount a second independent road on the same island.
        return (c.end-c.begin-repeated+tied)/(1+int(current && !(current&~served)));
    }
    bool ServesLand(int axis,int t) const {
        if (!Active()) return false;
        unsigned mask=0;
        for (auto r : lanes[axis][t].reaches) mask|=r.island;
        return std::popcount(mask)>=2;
    }
    int Served(Corridor a,Corridor b,int turn) const {
        if (!Active()) return {};
        unsigned mask=0;
        const auto leg=[&](Corridor c,int first,int last) {
            const auto& projection=lanes[c.axis][c.lane];
            for (auto r : projection.reaches) if (std::max(first,r.first)<std::min(last+1,r.past)) mask|=r.island;
        };
        if (turn<0) leg(a,a.begin,a.end);
        else {
            leg(a,a.begin,turn);
            leg(b,turn,b.end);
            leg({a.axis^1,turn,0,0},std::min(a.lane,b.lane),std::max(a.lane,b.lane));
        }
        return join ? std::popcount(mask) : 0;
    }
};
}

void PathGraph::PlanHighways(const TerrainPlan& terrain,const CliffRules& rules,int density,
    std::uint32_t seed,const std::filesystem::path& directory,RampPlan* plan,std::span<const Point> upperRoute,
    std::span<const Point> requested,std::span<const std::pair<Point,Point>> chords,int districtStride)
{
    if (!density) return;
    const auto& map=terrain.levels;
    const auto profile=CliffRules::Highway();
    LocalWalkGraph walking(map,terrain.wet,{});
    const bool onIslands=!terrain.water.primary.empty();
    const unsigned mode=CoordinateHash(map.Width(),map.Height(),seed^0x498cc3u)%100;
    const bool coordinated=map.symmetry.Enabled();
    const auto style=FreeHighwayStyle(seed,density);
    const bool arterial=density>=50;
    if (onIslands) {
        islandRoads_.density=density;
        islandRoads_.seed=seed;
        if (arterial) islandRoads_.RequestCircuit(terrain.water);
    }
    const bool flat=terrain.relief.empty() && terrain.water.shores.empty();
    const bool hub=std::ranges::any_of(terrain.water.primary,&PrimaryIsland::roadHub);
    const bool through=arterial && (!coordinated || (!onIslands && flat)) && (!onIslands || (!hub && mode<50));
    const bool localIslands=(onIslands || coordinated) && !through;
    const Survey survey{terrain,walking,!through && !(coordinated && arterial && !onIslands),rules};
    IslandCorridors islands(survey,through || (onIslands && localIslands));
    // A highway may cross a cliff only if its ordinary counterparts also
    // fit. The group belongs to the proposal, never to a later repair.
    const int capacity=HighwayCapacity(map,density);
    RoadCourse course;
    if (!onIslands && arterial && plan && plan->ramps.empty() && sections_.empty()) {
        if (coordinated && !requested.empty()) course=SurveyBankRoads(survey,requested);
        const bool common=!chords.empty() && requested.empty() && upperRoute.empty() && (!flat || chords.size()>=6);
        if (common) course=SurveyAxisGroup(survey,capacity,seed,chords);
        if (coordinated && course.empty()) course=SurveyThroughRoads(survey,capacity,seed,upperRoute);
        if (!common && course.empty() && requested.empty() && upperRoute.empty() && !flat)
            course=SurveyAxisGroup(survey,capacity,seed,chords);
    }
    if (!course.empty() && !directory.empty()) {
        std::ofstream stations(directory/"highway-course.tsv");
        stations<<"route\tpartner\tstation\tx\ty\tfrom\tto\traw-rim\tedge\tbridge\treversed\n";
        for (std::size_t i=0;i<course.size();++i) for (const auto& c : course[i].cuts)
            stations<<i<<'\t'<<(coordinated ? int(course[i].partner.value_or(course.size()-1-i)) : -1)<<'\t'<<c.station<<'\t'<<c.before.x<<'\t'<<c.before.y
                <<'\t'<<c.from<<'\t'<<c.to<<'\t'<<c.rim<<'\t'<<c.edge<<'\t'
                <<(course[i].decks.contains(c.before) || c.from==c.to)<<'\t'<<course[i].reversed<<'\n';
    }
    // A single level diameter has no cut ports to pair. Keep it in
    // the road network, but never register an empty contact itinerary.
    const auto paired=course.size()==1 && course.front().cuts.empty() &&
        course.front().partner==std::size_t{} ? std::size_t{} : course.size();
    // Measure mileage in native stations, including both halves of
    // the central chord of the isometric map.
    const auto [chordStart,chordEnd]=map.AxisRange(map.Extent()/2);
    const int localTarget=arterial ? 0 : HighwayTarget(chordEnd-chordStart,density);
    // A paired district needs a full run on each side. Smaller grants
    // buy a single corridor in the ordinary straight survey.
    const int districtRun=std::min(map.Width(),map.Height())/3;
    const bool district=arterial || localTarget>=2*districtRun;
    const bool compose=!onIslands && district && (!through || !course.empty()) && requested.empty() &&
        upperRoute.empty() && sections_.empty() && (!plan || plan->ramps.empty());
    const auto groups=course.empty() && coordinated && plan && plan->ramps.empty() &&
        Connectivity::Main(terrain.water.settlement.connectivity)
        ? HighwayGrades(map,terrain.relief,terrain.wet,rules) : std::vector<HighwayGrade>{};
    const auto fronts=groups.empty() ? std::vector<int>{} : map.symmetry.Fronts(terrain.relief);
    if (compose) course=ComposeHighways(survey,std::move(course),capacity,groups,fronts,style,seed,chords,localTarget,districtStride);
    const int count=compose || !course.empty() ? int(course.size()) : capacity;
    std::map<std::pair<int,int>,std::vector<const HighwayGrade*>> grades;
    if (!compose) for (const auto& group : groups) {
        const auto& r=group.ramps.front();
        const auto p=r.origin+r.shape->upperLanding;
        const int axis=r.outward%2;
        grades[{axis,axis ? p.y : p.x}].push_back(&group);
    }
    const int extent=map.Extent();
    // A bank transition needs room for all three approaches.
    // Survey its original incident arms before the road seals a bank.
    std::map<Point,int> incidents;
    for (const auto& rim : terrain.Boundaries()) if (!rim.closed && !rim.Edges().empty()) {
        ++incidents[rim.Edges().front().Start()];
        ++incidents[rim.Edges().back().End()];
    }
    std::erase_if(incidents,[](const auto& e){ return e.second<3; });
    std::vector<Corridor> chosen;
    // The river network may have a single owner for a lake, an
    // estuary and several tributaries. Price only the original basins.
    std::vector<std::vector<RegionSpan>> basins;
    for (const auto& region : terrain.water.regions) {
        // A standalone lake or coast has no river network to split.
        // Its directed rim already describes the complete basin.
        const auto add=[&](const auto& rims) {
            if (!rims.empty()) for (auto& part : RegionComponents(RegionInterior(rims,extent)))
                basins.push_back(std::move(part));
        };
        if (region.kind!=WaterKind::River && region.lakeBasins.empty() && region.seaBasins.empty())
            add(region.rims);
        else {
            add(region.lakeBasins);
            add(region.seaBasins);
        }
    }
    using Reaches=std::map<std::size_t,CurveCut>;
    std::map<std::pair<int,int>,Reaches> reaches;
    const auto crossings=[&](Corridor c) -> const Reaches& {
        auto [it,fresh]=reaches.try_emplace({c.axis,c.lane});
        if (fresh && !basins.empty()) {
            const auto [lo,hi]=map.AxisRange(c.lane);
            for (int j=lo;j<=hi;++j) {
                const auto p=c.At(j);
                if (!survey.At(p).waterOwner) continue;
                for (std::size_t id=0;id<basins.size();++id) if (Covers(basins[id],p))
                    it->second.try_emplace(id,CurveCut{j,j}).first->second.last=j;
            }
        }
        return it->second;
    };
    struct ThroughRoad { Corridor lane; std::size_t route; };
    std::vector<ThroughRoad> straight;
    std::set<std::pair<int,std::size_t>> occupied;
    const auto visit=[&](Corridor c,int first,int last,const auto& use) {
        for (auto [id,cut] : crossings(c))
            if (cut.first<=last && first<=cut.last) use(std::pair{c.axis,id});
    };
    // Many candidate pairs use the same approach cells.
    std::vector<signed char> shelves(extent*extent,-1);
    const auto onShelf=[&](Point p) {
        if (!map.Contains(p)) return false;
        auto& clear=shelves[map.Index(p)];
        if (clear<0) clear=survey.LevelGround(p,4);
        return clear!=0;
    };
    const auto commonSpan=[&](Corridor guest,Corridor host) -> std::optional<std::pair<int,int>> {
        int first=extent,last=-1;
        for (auto [key,cut] : crossings(guest)) if (auto found=crossings(host).find(key);found!=crossings(host).end()) {
            first=std::min({first,cut.first,found->second.first});
            last=std::max({last,cut.last,found->second.last});
        }
        if (first>last) return {};
        const auto [low,high]=std::minmax(guest.lane,host.lane);
        if (std::ranges::any_of(chosen,[&](auto c) {
            return c.axis==host.axis && low<c.lane && c.lane<high;
        })) return {};
        const auto shelf=[&](int station,int step) -> std::optional<int> {
            const int lo=std::max(guest.begin,host.begin)+12,hi=std::min(guest.end,host.end)-12;
            for (int i=station+step*10;i>=lo && i<=hi;i+=step) {
                if (std::ranges::any_of(chosen,[&](auto c) {
                    return c.axis!=host.axis && std::abs(c.lane-i)<=ParallelClearance+profile.lanes;
                })) continue;
                const int level=map.Level(host.At(i));
                const Corridor across{host.axis^1,i,low,high};
                bool clear=true;
                for (int j=low;j<=high && clear;++j)
                    clear=map.Level(across.At(j))==level && onShelf(across.At(j));
                if (clear && survey.LevelGround(host.At(i),8) && survey.LevelGround(guest.At(i),7)) return i;
            }
            return {};
        };
        const auto left=shelf(first,-1),right=shelf(last,1);
        if (!left || !right || *right-*left<=ParallelClearance+profile.lanes) return {};
        return std::pair{*left,*right};
    };
    struct SurveyLog {
        std::size_t route;
        int index,axis,lane,turn,cost,support,served;
        std::vector<Point> controls;
    };
    std::vector<SurveyLog> surveys;
    std::ofstream log,legsLog;
    if (!directory.empty()) {
        log.open(directory/"highway-layout.tsv");
        log<<"route\taxis\tlane\tend-lane\tfirst\tlast\tturn\tconflict\tsupport\tserved-islands\n";
        legsLog.open(directory/"highway-legs.tsv");
        legsLog<<"route\tleg\taxis\tlane\tfrom-x\tfrom-y\tto-x\tto-y\tlength\tshared-with\n";
    }
    // When the lake fills the centre, a cheap first crossing can
    // leave no dry junction for a transverse road. Survey both axes
    // before choosing the first trunk, including the full joint apron.
    std::map<std::pair<int,int>,int> fullCost;
    std::array<std::vector<int>,2> viable,independent;
    if (through && count>1 && !basins.empty()) for (int axis : {0,1}) for (int t=1;t<extent-1;++t) {
        const auto [lo,hi]=map.AxisRange(t);
        if (hi-lo<16 || (!survey.Central(t) && !islands.ServesLand(axis,t))) continue;
        const int risk=survey.Conflict({axis,t,lo,hi},lo,hi);
        fullCost[{axis,t}]=risk;
        if (risk<10000) {
            viable[axis].push_back(t);
            if (survey.Strip({axis,t,lo,hi},lo,hi)<Survey::Coupled) independent[axis].push_back(t);
        }
    }
    std::map<std::pair<int,int>,bool> dry;
    const auto junction=[&](Corridor c,int station) {
        auto [it,fresh]=dry.try_emplace({c.axis ? station : c.lane,c.axis ? c.lane : station});
        if (fresh) it->second=survey.LevelGround(c.At(station),5);
        return it->second;
    };
    const bool islandAxes=onIslands && arterial && islandRoads_.order.empty();
    unsigned servedLand=0;
    for (int n=0;n<count;++n) {
        struct Option {
            Corridor a,b;
            int turn,cost;
            Survey::Support support;
            int served,reach=0,contacts=0,drift=0;
            bool trunk=false;
            auto Rank() const {
                return std::tuple{support>=Survey::Occupied,a.interior,-served,-contacts,!a.grade,support,drift,-reach,!trunk,cost,!a.shortcut};
            }
        };
        std::optional<Option> best;
        const int preferred=chosen.empty() ? CoordinateHash(0,0,seed)&1 : chosen.back().axis^1;
        if (course.empty()) for (int axis : {preferred,preferred^1}) {
            std::vector<Corridor> corridors;
            for (int t=1;t<extent-1;++t) {
                const auto [lo,hi]=map.AxisRange(t);
                if (hi-lo<16) continue;
                // An edge-to-edge trunk divides the map. A feeder ending
                // on the island only needs a usable junction with the
                // existing network. Its axis can be outside the central
                // band, just as when the plan has only local streets.
                const bool transverse=localIslands || survey.Central(t) || islands.ServesLand(axis,t);
                const bool feeder=!transverse && islandAxes && !chosen.empty();
                if (!transverse && !feeder) continue;
                if (std::ranges::any_of(chosen,[&](auto c){
                    return c.axis==axis && std::abs(c.lane-t)<=ParallelClearance+profile.lanes;
                })) continue;
                Corridor c{axis,t,lo,hi};
                if (!through || onIslands) {
                    // Clamp to the real interior of the diamond, even on a small map.
                    const int length=HighwayTarget(hi-lo,density);
                    const int slack=hi-lo-length;
                    const int pad=std::max(3,slack/4);
                    const int desired=lo+pad+int(CoordinateHash(axis,t,seed)%(slack-2*pad+1));
                    // Match dry terminal stations along the same axis. Keep
                    // the target length when possible, without requiring a
                    // terminal at a predetermined wet or sloping station.
                    std::vector<int> stops;
                    for (int i=lo+3;i<=hi-3;++i) {
                        // An interior route goal is the terminal itself. Its
                        // true projected height determines playability, even
                        // if every piece of the adjacent straight road fits.
                        if (const auto p=c.At(i); map.InsideLocalSize(p,map.Level(p)) &&
                            survey.LevelGround(p,3)) stops.push_back(i);
                    }
                    if (onIslands || coordinated) {
                        // A local leg needs two interior mouths on one
                        // shelf. Project the terminal interval onto each
                        // connected run, so the opposite island can never
                        // become an endpoint just because it is in range.
                        for (std::size_t i=0;i<stops.size();) {
                            auto j=i+1;
                            while (j<stops.size() && stops[j]==stops[j-1]+1) ++j;
                            // At the end of a shelf, collars measured only
                            // on the centre lane let a bank turn into the
                            // outer lane's approach. Keep both shoulders
                            // clear when the same shelf has room.
                            const auto side=axis ? Point{0,survey.half} : Point{survey.half,0};
                            // Use the extent of the same continuous shelf.
                            // The first centre that fits can be several
                            // rows ahead of the last exposed outer lane.
                            const auto complete=[&](int station) {
                                const auto p=c.At(station);
                                return survey.LevelGround(p-side,CliffPortApproach) &&
                                    survey.LevelGround(p+side,CliffPortApproach);
                            };
                            int low=stops[i],high=stops[j-1];
                            while (low+9<=high && !complete(low)) ++low;
                            while (low+9<=high && !complete(high)) --high;
                            if (high-low<9) {
                                low=stops[i];
                                high=stops[j-1];
                            }
                            // Leave room beyond the terminal's shoulders for a
                            // complete turning approach. Prefer this interval only
                            // on shelves with two supported ends.
                            if (onIslands) {
                                const auto clear=[&](int t) {
                                    const auto p=c.At(t);
                                    return survey.LevelGround(p-side,2*CliffPortApproach) &&
                                        survey.LevelGround(p+side,2*CliffPortApproach);
                                };
                                int a=low,b=high;
                                while (a+9<=b && !clear(a)) ++a;
                                while (a+9<=b && !clear(b)) --b;
                                if (a+9<=b) { low=a; high=b; }
                            }
                            const int reach=std::min(length,high-low);
                            if (reach>=9) {
                                auto island=c;
                                island.begin=(low+high-reach)/2;
                                island.end=island.begin+reach;
                                island.terminalCost=4*(extent-reach);
                                island.interior=true;
                                corridors.push_back(island);
                            }
                            i=j;
                        }
                        if (auto it=grades.find({axis,t});it!=grades.end())
                            for (const auto* grade : it->second)
                                if (auto road=GradeCorridor(survey,c,stops,*grade,length)) corridors.push_back(*road);
                        // Consider a useful interior highway in the same
                        // survey when a through route consumes a player's
                        // last shelf or the reserved bridge approaches.
                        if (through && transverse) corridors.push_back(c);
                        continue;
                    }
                    int penalty=INT_MAX;
                    for (auto i=stops.begin();i!=stops.end();++i) {
                        const auto end=std::upper_bound(i+1,stops.end(),*i+length);
                        if (end==i+1 || end[-1]-*i<9) continue;
                        const int score=4*(length-end[-1]+*i)+std::abs(*i-desired);
                        if (score<penalty) {
                            penalty=score;
                            c.begin=*i;
                            c.end=end[-1];
                        }
                    }
                    if (penalty==INT_MAX) continue;
                    c.terminalCost=penalty;
                    c.shortened=c.end-c.begin<length;
                }
                corridors.push_back(c);
            }
            // A continuous axis and two long legs joined on a flat shelf
            // compete in one selection. No planning or paving is replayed.
            const auto consider=[&](Corridor a,Corridor b,int turn,int risk,Survey::Support support) {
                if (turn<0) {
                    if (!islands.Admits(a,a.begin,a.end)) return;
                    // A straight through road has no bend to supply a
                    // landing. Two open deck ends alone do not form a
                    // highway. Require an actual dry shelf on its axis.
                    if (islands.Active() && !a.interior && !islands.Frontage(a)) return;
                } else if (!islands.Admits(a,a.begin,turn) || !islands.Admits(b,turn,b.end) ||
                    !islands.Admits({a.axis^1,turn,0,0},std::min(a.lane,b.lane),std::max(a.lane,b.lane))) return;
                int cost=10*risk+a.terminalCost+int(CoordinateHash(a.lane,b.lane,seed+n)%90);
                if (turn>=0) cost+=135+std::abs(a.lane-b.lane);
                if (axis!=preferred) cost+=n ? 350 : 35;
                if (!n && !a.interior && !fullCost.empty() && (!crossings(a).empty() || !crossings(b).empty())) {
                    int room=0;
                    for (int t : viable[axis^1]) {
                        if (turn>=0 && std::abs(t-turn)<=ParallelClearance+profile.lanes) continue;
                        if (junction(turn<0 || t<turn ? a : b,t) && ++room==4) break;
                    }
                    // On an expanse of open water there may be no
                    // place for an orthogonal crossing. Select a trunk
                    // with two dry shelves for the parallel road now,
                    // before either bank is occupied by an abutment.
                    if (!room && turn<0) for (int t : viable[axis]) {
                        if (std::abs(t-a.lane)<=ParallelClearance+profile.lanes) continue;
                        const auto [lo,hi]=map.AxisRange(t);
                        if (commonSpan({axis,t,lo,hi},a)) { room=1; break; }
                    }
                    cost+=480*(4-room);
                }
                bool linked=false;
                if (!groups.empty()) for (const auto& c : chosen) {
                    if (a.grade && (TouchesGrade(c,a.grade->space,survey.half) ||
                        (c.grade && c.grade->space.PlacementConflict(map,a.grade->space)))) return;
                    if (c.grade && TouchesGrade(a,c.grade->space,survey.half)) return;
                }
                if (a.grade) {
                    // The lead is still a road proposal. Its peers and
                    // those of every accepted lead must already have a
                    // common cyclic order along the original walls.
                    std::vector<PlannedRamp> ports;
                    for (const auto& c : chosen) if (c.grade)
                        ports.insert(ports.end(),c.grade->ramps.begin(),c.grade->ramps.end());
                    ports.insert(ports.end(),a.grade->ramps.begin(),a.grade->ramps.end());
                    if (!PassageOrder::Ramps(map.symmetry,terrain.relief,fronts,ports)) return;
                }
                for (auto c : chosen) if (c.axis!=axis) {
                    // A turn leaves two finite arms and a short link.
                    // Their infinite extensions do not need a junction
                    // with the next highway. Keep the actual approach
                    // width around the ends of a stop or a bend.
                    const int lane=turn<0 || c.lane<=turn ? a.lane : b.lane;
                    const int along=std::min(c.lane-a.begin,b.end-c.lane);
                    const int across=std::min(lane-c.begin,c.end-lane);
                    const int radius=survey.half+CliffPortApproach;
                    if (std::min(along,across)<-radius) continue;
                    if (a.interior || c.interior) {
                        if (std::min(along,across)<radius) return;
                        // An island feeder may lose its short tail at a
                        // tee. It must still have a useful opposite arm,
                        // and not strand a stub on a previously split host.
                        const int arm=2*(profile.lanes+CliffPortApproach);
                        if (onIslands && a.interior &&
                            (std::max(c.lane-a.begin,b.end-c.lane)<=arm ||
                             (c.interior && across<=arm && n>1))) return;
                        linked=true;
                    }
                    if (turn>=0 && std::abs(c.lane-turn)<12) return;
                    const auto at=(turn<0 || c.lane<turn ? a : b).At(c.lane);
                    if (!survey.LevelGround(at,5)) return;
                }
                // Only a real crossing can extend the inland part of an
                // island network. Independent coasts can have their own
                // streets and edge-to-edge roads need no artificial tie.
                const int contacts=islandAxes && a.interior && turn<0 ? islands.Contacts(a,chosen,linked) : 0;
                if (islandAxes && a.interior && !chosen.empty() && !linked &&
                    (!terrain.water.independentCoasts || (through && !survey.Central(a.lane) &&
                        !islands.ServesLand(axis,a.lane)))) return;
                if (a.grade && (support!=Survey::Direct || risk>=10000)) return;
                if (n && risk>=10000) return;
                for (const auto& [p,degree] : incidents) {
                    const int along=axis ? p.x : p.y;
                    const auto& leg=turn<0 || along<turn ? a : b;
                    const int gap=std::abs((axis ? p.y : p.x)-leg.lane);
                    if (along<leg.begin || along>leg.end) continue;
                    // A deck aligned with the vertex can seal off its
                    // water arm even when the centre clears the frame.
                    if (gap<=8 && survey.At(leg.At(along)).waterOwner) cost+=(9-gap)*80;
                    else if (gap<=6) cost+=(7-gap)*60;
                }
                // An orthogonal crossing never competes for this axis.
                const auto charge=[&](auto key) { if (occupied.contains(key)) cost+=1600; };
                if (n && !occupied.empty()) {
                    visit(a,a.begin,turn<0 ? a.end : turn,charge);
                    if (turn>=0) visit(b,turn,b.end,charge);
                    // Extra through roads need a shared crossing if both
                    // parallel reaches would be major lake crossings.
                    // Leave the transverse axis and minor inlets available.
                    if (turn<0) for (const auto& host : straight) {
                        if (host.lane.axis!=axis) continue;
                        const auto& prior=crossings(host.lane);
                        for (auto [basin,cut] : crossings(a)) {
                            const auto it=prior.find(basin);
                            if (it==prior.end()) continue;
                            const auto reach=it->second;
                            if (std::min(cut.last-cut.first,reach.last-reach.first)+3>BridgeSpan::MaximumGroundRows &&
                                !commonSpan(a,host.lane)) return;
                        }
                    }
                }
                // A shortened local road is not a direct embedding of
                // the requested span, even if the remainder is clear.
                if (a.shortened) support=std::max(support,Survey::Coupled);
                if (risk>=10000) support=Survey::Bypass;
                if (!coordinated && !onIslands && !terrain.relief.empty() && turn<0 && support<=Survey::Edit)
                    a.shortcut=survey.Shortcut(a);
                const int reach=islandAxes && a.interior && !a.grade && turn<0 ? islands.Reach(a,servedLand) : 0;
                if (reach<0) return;
                // Where the banks admit the same number of junctions,
                // prefer the transformed frontage of an existing road.
                int drift=0;
                if (contacts && coordinated && !chosen.empty()) {
                    drift=BankApproach::Apron;
                    for (const auto& road : chosen) for (int k=1;k<map.symmetry.order;++k) {
                        const auto p=map.symmetry.Map(road.At(road.begin),k);
                        const auto q=map.symmetry.Map(road.At(road.end),k);
                        if (Lane(axis,p)!=Lane(axis,q)) continue;
                        const auto other=Leg(p,q);
                        drift=std::min(drift,std::max({std::abs(other.lane-a.lane),
                            std::abs(other.begin-a.begin),std::abs(other.end-a.end)}));
                    }
                }
                // With multiple transverse roads, a cluster of viable
                // junctions can still be just one usable crossing. Count
                // independent lines in lane order at full road spacing.
                // The trunk keeps the choice open, without pinning a lane.
                bool trunk=false;
                if (!n && count>2 && !a.interior && support<Survey::Coupled) {
                    const int spacing=ParallelClearance+profile.lanes;
                    int previous=-spacing,room=0;
                    for (int t:independent[axis^1]) {
                        if (t-previous<=spacing || (turn>=0 && std::abs(t-turn)<=spacing)) continue;
                        if (!junction(turn<0 || t<turn ? a : b,t)) continue;
                        previous=t;
                        if (++room==count-1) { trunk=true; break; }
                    }
                }
                const Option offer{a,b,turn,cost,support,islands.Served(a,b,turn),reach,contacts,drift,trunk};
                if (!best || offer.Rank()<best->Rank()) best=offer;
            };
            for (auto c : corridors) consider(c,c,-1,fullCost.empty() || c.interior
                ? survey.Conflict(c,c.begin,c.end) : fullCost.at({axis,c.lane}),survey.Strip(c,c.begin,c.end));
            if (!through || (!chosen.empty() && n>1)) continue;
            // Sweep a handful of interior cross sections and reuse each
            // leg's contact survey for all possible matching far legs.
            for (int k : {2,3,4}) {
                const int turn=extent/2+(k-3)*std::min(map.Width(),map.Height())/4;
                struct Leg { Corridor c; int first,last; Survey::Support before,after; };
                std::vector<Leg> legs;
                for (auto c : corridors) if (!c.interior && turn-c.begin>=16 && c.end-turn>=16 && survey.LevelGround(c.At(turn),4))
                    legs.push_back({c,survey.Conflict(c,c.begin,turn),survey.Conflict(c,turn,c.end),
                        survey.Strip(c,c.begin,turn),survey.Strip(c,turn,c.end)});
                for (const auto& a : legs) for (const auto& b : legs) {
                    int delta=std::abs(a.c.lane-b.c.lane);
                    if (delta<10 || delta>extent/6 || b.c.end-a.c.begin+delta<60) continue;
                    auto support=std::max(a.before,b.after);
                    const auto dominated=[&]() {
                        return !islands.Active() && best && (n || count<=2 || best->trunk || independent[axis^1].empty()) && std::pair{support,10*(a.first+b.last)+135+delta}>=std::pair{best->support,best->cost};
                    };
                    if (dominated()) continue;
                    Corridor shelf{axis^1,turn,std::min(a.c.lane,b.c.lane),std::max(a.c.lane,b.c.lane)};
                    if (std::ranges::any_of(chosen,[&](auto c){
                        return c.axis==shelf.axis && std::abs(c.lane-turn)<=ParallelClearance+profile.lanes;
                    })) continue;
                    support=std::max(support,survey.Strip(shelf,shelf.begin,shelf.end));
                    if (!dominated()) consider(a.c,b.c,turn,a.first+b.last+survey.Conflict(shelf,shelf.begin,shelf.end),support);
                }
            }
        }
        if (!course.empty()) {
            const auto& road=course[n];
            best=Option{road.first,road.last,road.turn,0,Survey::Direct,0};
            if (std::size_t(n)<paired && !(road.cuts.empty() && (road.turn>=0 || road.partner.has_value()))) {
                highwayDecks_.emplace(sections_.size(),road.decks);
                if (coordinated) returns_.emplace(sections_.size(),
                    ReturnRoute{road.partner.value_or(paired-1-n),road.reversed});
            }
        }
        if (!best) {
            if (!n && through && terrain.water.primary.empty()) throw std::runtime_error("no central highway corridor");
            break;
        }
        const auto [a,b,turn,cost,support,served,reach,contacts,drift,trunk]=*best;
        if (islandAxes && a.interior) servedLand|=islands.Frontage(a);
        if (a.grade) {
            const auto& group=a.grade->ramps;
            const auto& lead=group.front();
            gradePeers_[{lead.origin,lead.outward}]={plan->ramps.size(),group.size()-1};
            plan->ramps.insert(plan->ramps.end(),group.begin()+1,group.end());
        }
        PathCurve line(sections_.size(),profile);
        line.shortcut_=a.shortcut;
        line.allowSupport_=true;
        const auto controls=course.empty() ? FoldedHighway{a,b,turn}.Points() : course[n].Points();
        for (int end : {0,1}) {
            const auto& leg=end ? b : a;
            const auto p=end ? controls.back() : controls.front();
            const auto d=p-controls[end ? controls.size()-2 : 1];
            const int facing=d.x ? (d.x>0 ? 1 : 3) : (d.y>0 ? 2 : 0);
            if ((through || !course.empty()) && !leg.interior) {
                line.ends_[end]={p,{p,facing,CliffPort::Center}};
                line.exits_[end].movable=true;
            }
            else {
                const auto stop=PathEnd::Stop(map,rules.PathFixtures(),profile.family,{p,facing^2,CliffPort::Center},
                    [&](Point q){return survey.At(q)==survey.At(p);});
                if (!stop) throw std::runtime_error("missing interior highway terminal");
                line.ends_[end]=*stop;
                line.clipStops_=true;
                line.reasons_[end]=coordinated && std::size_t(n)<paired ? "upland" : compose && arterial ? "district" :
                    onIslands ? "island" : "low-density";
            }
        }
        line.ReadTerminalLevels(map);
        if (controls.size()==2) line.guide_=PathCurve::OpenGuide(line.Entry(),line.Exit());
        else {
            auto from=line.Entry().cell;
            for (std::size_t i=1;i<controls.size();++i) {
                const auto to=i+1==controls.size() ? line.Exit().cell : controls[i];
                VisitGridLegs(from,to,true,[&](Point p,int){line.guide_.push_back(p);});
                from=to;
            }
            line.guide_.push_back(from);
        }
        if (line.guide_.empty()) throw std::runtime_error("empty highway corridor");
        // A circuit serves all its islands. Keep a flat local alternative
        // unbound until the physical survey decides the bridge positions.
        // A coordinated grade must still enter the early structure plan.
        if (!islandRoads_.order.empty() && !a.grade && a.interior && turn<0) {
            islandRoads_.local.push_back(std::move(line));
            chosen.push_back(a);
            continue;
        }
        if (log.is_open()) surveys.push_back({line.Id(),n,a.axis,a.lane,turn,cost,int(support),served,controls});
        DistrictLink link{n,count,int(line.guide_.size()),line.guide_[line.guide_.size()/2]};
        for (int i : {0,1}) link.ends[i]={line.ends_[i].terminal,line.ends_[i].socket.facing,CliffPort::Center};
        districts_.emplace(line.Id(),link);
        routes_.push_back({{line.Id()}});
        sections_.push_back(std::move(line));
        if (!course.empty()) continue; // the full course was already checked together
        const auto reserve=[&](auto key){ occupied.insert(key); };
        visit(a,a.begin,turn<0 ? a.end : turn,reserve);
        if (turn>=0) visit(b,turn,b.end,reserve);
        else if (through && !a.interior && !crossings(a).empty()) straight.push_back({a,sections_.back().Id()});
        chosen.push_back(a);
        if (turn>=0) {
            chosen.back().end=turn;
            chosen.push_back(b);
            chosen.back().begin=turn;
            chosen.push_back({a.axis^1,turn,std::min(a.lane,b.lane),std::max(a.lane,b.lane)});
        }
    }
    nextNode_=2*routes_.size();
    BindStreetEnds(terrain,rules.PathFixtures(),false);
    for (auto& [id,n,axis,lane,turn,cost,support,served,controls] : surveys) {
        const auto& line=sharedHighways_.contains(id) ? sharedHighways_.at(id) : Part(id);
        for (int end : {0,1}) {
            const auto& tip=line.Ends()[end];
            if (tip.fixed && !tip.IsStop())
                (end ? controls.back() : controls.front())=tip.Origin()+tip.fixed->Anchor();
        }
        int lastLane=lane;
        for (std::size_t i=1;i<controls.size();++i) {
            const auto from=controls[i-1],to=controls[i];
            const auto leg=Leg(from,to);
            if (leg.axis==axis) lastLane=leg.lane;
            legsLog<<id<<'\t'<<i-1<<'\t'<<leg.axis<<'\t'<<leg.lane<<'\t'<<from.x<<'\t'<<from.y
                <<'\t'<<to.x<<'\t'<<to.y<<'\t'<<leg.end-leg.begin<<'\t';
            if (!course.empty() && course[n].shared && i==course[n].shared->leg+1)
                legsLog<<course[n].shared->route;
            legsLog<<'\n';
        }
        log<<id<<'\t'<<axis<<'\t'<<lane<<'\t'<<lastLane<<'\t'<<Station(axis,controls.front())
            <<'\t'<<Station(axis,controls.back())<<'\t'<<turn<<'\t'<<cost<<'\t'<<support<<'\t'<<served<<'\n';
    }
    // Bind both native T mouths as one edit, before surveying decks.
    // All users then see the same transverse junction and bridge seats.
    const auto share=[&](std::size_t host,std::size_t guest,std::array<Point,2> limits) {
        const auto& carrier=Part(host);
        for (auto at : limits) grades_[{host,std::size_t(std::ranges::find(carrier.Guide(),at)-carrier.Guide().begin())}]=map.Level(at);
        auto original=carrier,logical=Part(guest);
        auto edit=ShareSection(map,carrier,Part(guest),limits,rules.PathFixtures());
        grades_.clear();
        if (!edit.applied) return false;
        changes_.push_back(std::move(edit));
        sharedHighways_.emplace(host,std::move(original));
        sharedHighways_.emplace(guest,std::move(logical));
        return true;
    };
    for (std::size_t id=0;id<course.size();++id) if (const auto host=course[id].shared) {
        const auto& turns=course[id].controls;
        if (!share(host->route,id,{turns[host->leg],turns[host->leg+1]}))
            throw std::runtime_error("highway could not bind its two trunk junctions");
    }
    for (const auto& [guest,id] : straight) for (const auto& [host,other] : straight) {
        if (other>=id || guest.axis!=host.axis || sharedHighways_.contains(id)
            || sharedHighways_.contains(other)) continue;
        const auto junctions=commonSpan(guest,host);
        if (!junctions) continue;
        const auto [left,right]=*junctions;
        const auto [low,high]=std::minmax(guest.lane,host.lane);
        const std::array limits{host.At(left),host.At(right)};
        auto incoming=Part(id);
        incoming.guide_.clear();
        auto p=incoming.Entry().cell;
        for (auto q : {guest.At(left),limits[0],limits[1],guest.At(right),incoming.Exit().cell}) {
            VisitGridLegs(p,q,true,[&](Point at,int){incoming.guide_.push_back(at);});
            p=q;
        }
        incoming.guide_.push_back(p);
        std::swap(Part(id),incoming);
        if (!share(other,id,limits)) { std::swap(Part(id),incoming); continue; }
        for (auto i : {left,right}) chosen.push_back({host.axis^1,i,low,high});
    }
}
}
