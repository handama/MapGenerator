#include "GroundBridge.h"
#include "ElevatedBridge.h"
#include "TerrainRules/BoundaryWindows.h"
#include "ContourEdit.h"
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
    Point At(int s) const { return axis ? Point{s,lane} : Point{lane,s}; }
};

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

    BoundarySurfaceCell At(Point p) const { return ReadBoundaryCell(map,terrain.wet,p); }
    // All the bend candidates reuse the same lines. Sweep each once,
    // then query just the stations between their actual endpoints.
    Support Strip(Corridor c,int a,int b) const {
        auto [found,fresh]=strips.try_emplace({c.axis,c.lane});
        auto& events=found->second;
        if (!fresh) return events.Query(a,b);
        const auto [lo,hi]=map.AxisRange(c.lane);
        const auto side=Direction[c.axis^1];
        const auto& held=map.fixtures.Established();
        for (int i=lo;i<=hi;++i) {
            const auto p=c.At(i);
            const auto face=At(p);
            const auto prior=i==lo ? face : At(c.At(i-1));
            const bool crossing=face!=prior;
            Support state=Direct;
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
            if (state!=Direct) events.stations[state].push_back(i);
        }
        return events.Query(a,b);
    }
    bool LevelGround(Point p,int margin) const {
        if (!map.Contains(p) || At(p).waterOwner) return false;
        const auto center=At(p);
        for (int y=-margin;y<=margin;++y) for (int x=-margin;x<=margin;++x) {
            const auto q=p+Point{x,y};
            if (!map.Contains(q) || At(q)!=center) return false;
        }
        return true;
    }
    int Conflict(const Corridor& c,int a,int b) const {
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
                if (current.waterOwner && !sample.waterOwner && start>a+1 && i<b &&
                    At(c.At(start-1))==sample && current.level==sample.level) {
                    // A short known bypass already rules out a useful
                    // ground crossing. A limited query proves nothing.
                    const int via=i-start+3;
                    const auto pair=std::pair{c.At(start-2),c.At(i+1)};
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
    std::span<const BankApproach> passages;
    int margin=0;
public:
    IslandCorridors(const Survey& survey,bool through) {
        const auto& water=survey.terrain.water;
        if (water.primary.empty() || !through) return;
        join=!water.independentCoasts;
        passages=water.approaches;
        const int extent=survey.map.Extent();
        for (auto& list : lanes) list.resize(extent);
        for (std::size_t id=0;id<water.primary.size();++id) {
            const auto& land=water.primary[id];
            std::map<int,std::vector<RegionSpan>> levels;
            const auto original=RegionInterior(land.rims,extent);
            if (!join) for (int axis : {0,1}) for (auto r : axis ? original : TransposeSpans(original))
                lanes[axis][r.y].coasts.push_back({r.first,r.past,unsigned(water.settlement.coasts[id].link)});
            // Through islands already belong to a reserved crossing.
            // They are not additional destinations for another road.
            if (land.relayPeer) continue;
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
        margin=survey.half+BridgeSpan::HeadDepth+CliffPortApproach;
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
        if (std::ranges::any_of(passages,[&](const BankApproach& pass) {
                return pass.Overlaps(c.At(first),c.At(last),margin);
            })) return false;
        if (join) return true;
        return std::ranges::none_of(lanes[c.axis][c.lane].tooNarrow,[&](auto gap) {
            return first<=gap.first && gap.last<=last;
        });
    }
    bool Active() const { return !lanes.front().empty(); }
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
    std::uint32_t seed,const std::filesystem::path& directory,RampPlan* plan)
{
    const auto& map=terrain.levels;
    const auto profile=CliffRules::Highway();
    LocalWalkGraph walking(map,terrain.wet,{});
    const bool onIslands=!terrain.water.primary.empty();
    const unsigned mode=CoordinateHash(map.Width(),map.Height(),seed^0x498cc3u)%100;
    const bool coordinated=map.symmetry.Enabled();
    const bool arterial=density>=50;
    if (coordinated && onIslands) {
        islandRoads_.density=density;
        islandRoads_.seed=seed;
        if (arterial) islandRoads_.RequestCircuit(terrain.water);
    }
    const bool through=!coordinated && arterial && (!onIslands || mode<50);
    const bool localIslands=(onIslands || coordinated) && !through;
    const Survey survey{terrain,walking,!through,rules};
    IslandCorridors islands(survey,through || localIslands);
    // A highway may cross a cliff only if its ordinary counterparts also
    // fit. The group belongs to the proposal, never to a later repair.
    const auto groups=coordinated && plan && plan->ramps.empty() && terrain.water.settlement.connectivity>50
        ? HighwayGrades(map,terrain.relief,terrain.wet,rules) : std::vector<HighwayGrade>{};
    std::map<std::pair<int,int>,std::vector<const HighwayGrade*>> grades;
    for (const auto& group : groups) {
        const auto& r=group.ramps.front();
        const auto p=r.origin+r.shape->upperLanding;
        const int axis=r.outward%2;
        grades[{axis,axis ? p.y : p.x}].push_back(&group);
    }
    const int extent=map.Extent();
    const int count=1+std::max(0,density-50)*std::max(2,(map.Width()+map.Height())/110)/50;
    std::vector<int> area(extent+1);
    for (int t=0;t<extent;++t) {
        const auto [a,b]=map.AxisRange(t);
        area[t+1]=area[t]+std::max(0,b-a+1);
    }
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
                    return c.axis!=host.axis && std::abs(c.lane-i)<=30+profile.lanes;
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
        if (!left || !right || *right-*left<=30+profile.lanes) return {};
        return std::pair{*left,*right};
    };
    std::ofstream log;
    if (!directory.empty()) {
        log.open(directory/"highway-layout.tsv");
        log<<"route\taxis\tlane\tend-lane\tfirst\tlast\tturn\tconflict\tsupport\tserved-islands\n";
    }
    // When the lake fills the centre, a cheap first crossing can
    // leave no dry junction for a transverse road. Survey both axes
    // before choosing the first trunk, including the full joint apron.
    std::map<std::pair<int,int>,int> fullCost;
    std::array<std::vector<int>,2> viable;
    if (through && count>1 && !basins.empty()) for (int axis : {0,1}) for (int t=1;t<extent-1;++t) {
        const auto [lo,hi]=map.AxisRange(t);
        if (hi-lo<16 || (100*std::min(area[t],area.back()-area[t+1])<31*area.back() && !islands.ServesLand(axis,t))) continue;
        const int risk=survey.Conflict({axis,t,lo,hi},lo,hi);
        fullCost[{axis,t}]=risk;
        if (risk<10000) viable[axis].push_back(t);
    }
    std::map<std::pair<int,int>,bool> dry;
    const auto junction=[&](Corridor c,int station) {
        auto [it,fresh]=dry.try_emplace({c.axis ? station : c.lane,c.axis ? c.lane : station});
        if (fresh) it->second=survey.LevelGround(c.At(station),5);
        return it->second;
    };
    for (int n=0;n<count;++n) {
        struct Option {
            Corridor a,b;
            int turn,cost;
            Survey::Support support;
            int served;
            auto Rank() const {
                return std::tuple{support>=Survey::Occupied,a.interior,-served,!a.grade,support,cost};
            }
        };
        std::optional<Option> best;
        const int preferred=chosen.empty() ? CoordinateHash(0,0,seed)&1 : chosen.back().axis^1;
        for (int axis : {preferred,preferred^1}) {
            std::vector<Corridor> corridors;
            for (int t=1;t<extent-1;++t) {
                const auto [lo,hi]=map.AxisRange(t);
                if (hi-lo<16 || (!localIslands && 100*std::min(area[t],area.back()-area[t+1])<31*area.back() &&
                    !islands.ServesLand(axis,t))) continue;
                if (std::ranges::any_of(chosen,[&](auto c){
                    return c.axis==axis && std::abs(c.lane-t)<=30+profile.lanes;
                })) continue;
                Corridor c{axis,t,lo,hi};
                if (!through || onIslands) {
                    // Clamp to the real interior of the diamond, even on a small map.
                    const int length=std::clamp((hi-lo)*(12+density*17/10)/100,9,hi-lo-7);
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
                            const int reach=std::min(length,stops[j-1]-stops[i]);
                            if (reach>=9) {
                                auto island=c;
                                island.begin=(stops[i]+stops[j-1]-reach)/2;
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
                        if (through) corridors.push_back(c);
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
                } else if (!islands.Admits(a,a.begin,turn) || !islands.Admits(b,turn,b.end) ||
                    !islands.Admits({a.axis^1,turn,0,0},std::min(a.lane,b.lane),std::max(a.lane,b.lane))) return;
                int cost=10*risk+a.terminalCost+int(CoordinateHash(a.lane,b.lane,seed+n)%90);
                if (turn>=0) cost+=135+std::abs(a.lane-b.lane);
                if (axis!=preferred) cost+=n ? 350 : 35;
                if (!n && !a.interior && !fullCost.empty() && (!crossings(a).empty() || !crossings(b).empty())) {
                    int room=0;
                    for (int t : viable[axis^1]) {
                        if (turn>=0 && std::abs(t-turn)<=30+profile.lanes) continue;
                        if (junction(turn<0 || t<turn ? a : b,t) && ++room==4) break;
                    }
                    // On an expanse of open water there may be no
                    // place for an orthogonal crossing. Select a trunk
                    // with two dry shelves for the parallel road now,
                    // before either bank is occupied by an abutment.
                    if (!room && turn<0) for (int t : viable[axis]) {
                        if (std::abs(t-a.lane)<=30+profile.lanes) continue;
                        const auto [lo,hi]=map.AxisRange(t);
                        if (commonSpan({axis,t,lo,hi},a)) { room=1; break; }
                    }
                    cost+=480*(4-room);
                }
                if (!groups.empty()) for (const auto& c : chosen) {
                    if (a.grade && (TouchesGrade(c,a.grade->space,survey.half) ||
                        (c.grade && c.grade->space.PlacementConflict(map,a.grade->space)))) return;
                    if (c.grade && TouchesGrade(a,c.grade->space,survey.half)) return;
                }
                for (auto c : chosen) if (c.axis!=axis) {
                    if (a.interior || c.interior) {
                        // A stop has a real width. A transverse road can
                        // overlap it without the centre lines meeting.
                        const int lane=turn<0 || c.lane<=turn ? a.lane : b.lane;
                        const int along=std::min(c.lane-a.begin,b.end-c.lane);
                        const int across=std::min(lane-c.begin,c.end-lane);
                        const int radius=survey.half+CliffPortApproach;
                        if (std::min(along,across)<-radius) continue;
                        if (std::min(along,across)<radius) return;
                    }
                    if (turn>=0 && std::abs(c.lane-turn)<12) return;
                    const auto at=(turn<0 || c.lane<turn ? a : b).At(c.lane);
                    if (!survey.LevelGround(at,5)) return;
                }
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
                const Option offer{a,b,turn,cost,support,islands.Served(a,b,turn)};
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
                        return !islands.Active() && best && std::pair{support,10*(a.first+b.last)+135+delta}>=std::pair{best->support,best->cost};
                    };
                    if (dominated()) continue;
                    Corridor shelf{axis^1,turn,std::min(a.c.lane,b.c.lane),std::max(a.c.lane,b.c.lane)};
                    if (std::ranges::any_of(chosen,[&](auto c){
                        return c.axis==shelf.axis && std::abs(c.lane-turn)<=30+profile.lanes;
                    })) continue;
                    support=std::max(support,survey.Strip(shelf,shelf.begin,shelf.end));
                    if (!dominated()) consider(a.c,b.c,turn,a.first+b.last+survey.Conflict(shelf,shelf.begin,shelf.end),support);
                }
            }
        }
        if (!best) {
            if (!n && through && terrain.water.primary.empty()) throw std::runtime_error("no central highway corridor");
            break;
        }
        const auto [a,b,turn,cost,support,served]=*best;
        if (a.grade) {
            const auto& group=a.grade->ramps;
            const auto& lead=group.front();
            gradePeers_[{lead.origin,lead.outward}]=plan->ramps.size();
            plan->ramps.insert(plan->ramps.end(),group.begin()+1,group.end());
        }
        PathCurve line(sections_.size(),profile);
        line.allowSupport_=true;
        for (int end : {0,1}) {
            const int facing=(a.axis ? 3 : 0)^(end*2);
            const auto p=end ? b.At(b.end) : a.At(a.begin);
            if (through && !a.interior) {
                line.ends_[end]={p,{p,facing,CliffPort::Center}};
                line.exits_[end].movable=true;
            }
            else {
                const auto stop=PathEnd::Stop(map,rules.PathFixtures(),profile.family,{p,facing^2,CliffPort::Center},
                    [&](Point q){return survey.At(q)==survey.At(p);});
                if (!stop) throw std::runtime_error("missing interior highway terminal");
                line.ends_[end]=*stop;
                line.reasons_[end]=a.interior ? "island" : "low-density";
            }
        }
        line.ReadTerminalLevels(map);
        if (turn<0) line.guide_=PathCurve::OpenGuide(line.Entry(),line.Exit());
        else {
            const auto append=[&](Point p,int){line.guide_.push_back(p);};
            VisitGridLegs(line.Entry().cell,a.At(turn),bool(a.axis),append);
            VisitGridLegs(a.At(turn),b.At(turn),!a.axis,append);
            VisitGridLegs(b.At(turn),line.Exit().cell,bool(a.axis),append);
            line.guide_.push_back(line.Exit().cell);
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
        if (log.is_open()) log<<line.Id()<<'\t'<<a.axis<<'\t'<<a.lane<<'\t'<<b.lane<<'\t'<<a.begin
            <<'\t'<<b.end<<'\t'<<turn<<'\t'<<cost<<'\t'<<support<<'\t'<<served<<'\n';
        DistrictLink link{n,count,int(line.guide_.size()),line.guide_[line.guide_.size()/2]};
        for (int i : {0,1}) link.ends[i]={line.ends_[i].terminal,line.ends_[i].socket.facing,CliffPort::Center};
        districts_.emplace(line.Id(),link);
        const auto reserve=[&](auto key){ occupied.insert(key); };
        visit(a,a.begin,turn<0 ? a.end : turn,reserve);
        if (turn>=0) visit(b,turn,b.end,reserve);
        else if (through && !a.interior && !crossings(a).empty()) straight.push_back({a,line.Id()});
        routes_.push_back({{line.Id()}});
        sections_.push_back(std::move(line));
        chosen.push_back(a);
        if (turn>=0) {
            chosen.push_back(b);
            chosen.push_back({a.axis^1,turn,std::min(a.lane,b.lane),std::max(a.lane,b.lane)});
        }
    }
    nextNode_=2*routes_.size();
    // Bind both native T mouths as one edit, before surveying decks.
    // A common deck must never create duplicate bridge reservations.
    for (const auto& [guest,id] : straight) for (const auto& [host,other] : straight) {
        if (other>=id || guest.axis!=host.axis || sharedHighways_.contains(id)
            || sharedHighways_.contains(other)) continue;
        const auto junctions=commonSpan(guest,host);
        if (!junctions) continue;
        const auto [left,right]=*junctions;
        const auto [low,high]=std::minmax(guest.lane,host.lane);
        const std::array limits{host.At(left),host.At(right)};
        const auto& carrier=Part(other);
        auto incoming=Part(id);
        incoming.guide_.clear();
        auto p=incoming.Entry().cell;
        for (auto q : {guest.At(left),limits[0],limits[1],guest.At(right),incoming.Exit().cell}) {
            VisitGridLegs(p,q,true,[&](Point at,int){incoming.guide_.push_back(at);});
            p=q;
        }
        incoming.guide_.push_back(p);
        // These levels belong only to the two verified dry contacts.
        for (auto at : limits) grades_[{other,std::size_t(std::ranges::find(carrier.Guide(),at)-carrier.Guide().begin())}]=map.Level(at);
        auto original=carrier,logical=incoming;
        std::swap(Part(id),incoming);
        auto edit=ShareSection(map,carrier,Part(id),limits,rules.PathFixtures());
        grades_.clear();
        if (!edit.applied) { std::swap(Part(id),incoming); continue; }
        changes_.push_back(std::move(edit));
        sharedHighways_.emplace(other,std::move(original));
        sharedHighways_.emplace(id,std::move(logical));
        for (auto i : {left,right}) chosen.push_back({host.axis^1,i,low,high});
    }
}
}
