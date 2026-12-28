#include "WaterPlan.h"
#include "ContourEdit.h"
#include "RegionalPlan.h"
#include "GameplaySymmetry.h"
#include "GroundBridge.h"
#include "TerrainRules/BoundaryWindows.h"
#include <fstream>
#include "RiverCourse.h"
#include "FixedSpaceProjection.h"
#include "../MapGenerator/MapGenControls.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <map>
#include <random>
#include <stdexcept>

namespace NewGenerator
{
std::string_view LayoutName(WaterLayout layout)
{
    static constexpr std::array names{"inland","broad-lake","inlet","coastal","four-corners",
        "archipelago","continent","team-continent"};
    return names.at(static_cast<std::size_t>(layout));
}

namespace
{
using Spans=std::vector<RegionSpan>;
constexpr double MinStartingShare=.10,MaxStartingShare=.40;

struct Chord {
    Point a,b;
    int length=0;
};

Chord RiverValley(const HeightField& map,const PrimaryIsland& island,std::uint32_t seed)
{
    const auto rows=RegionInterior(island.rims,map.Extent());
    Chord best;
    int bestRank=0;
    for (bool alongX : {false,true}) {
        const auto chords=alongX ? rows : TransposeSpans(rows);
        for (const auto& s : chords) {
            const int length=s.past-s.first;
            if (length<46) continue;
            // Vary the preferred axis but keep both banks well inside the
            // mainland at the source. The discharge is extended into the sea.
            const int distance=std::abs(s.y-(alongX ? island.center.y : island.center.x));
            const int rank=length*4-distance+(CoordinateHash(0,alongX,seed)%41);
            if (rank<=bestRank) continue;
            const auto xy=[&](int u) { return alongX ? Point{u,s.y} : Point{s.y,u}; };
            const bool reverse=CoordinateHash(1,alongX,seed)&1;
            const int sign=reverse ? -1 : 1;
            const auto from=xy(reverse ? s.past-1-length/3 : s.first+length/3);
            const auto to=xy((reverse ? s.first : s.past-1)+sign*4);
            if (!map.Contains(to) || Covers(rows,to)) continue;
            best={from,to,length};
            bestRank=rank;
        }
    }
    return best;
}

// A residential spring drains toward open sea. This keeps the inner
// bays available for the paired bridge approaches. On a single mainland
// use the outer half of one sector so all the sources remain distinct.
Chord OutwardValley(const HeightField& map,const PrimaryIsland& island,bool shared,std::uint32_t seed)
{
    const auto& action=map.symmetry;
    const auto at=island.center;
    auto direction=at-action.center;
    if (shared && !island.sound) {
        if (action.Reflection()) {
            const auto p=action.center+Point{10,20};
            direction=p-action.Map(p);
        } else direction=Point{int(seed%101)-50,50};
    }
    const auto length=std::hypot(direction.x,direction.y);
    if (!length) return {};
    const auto rows=RegionInterior(island.rims,map.Extent());
    const auto sample=[&](int t) {
        return at+Point{int(std::lround(t*direction.x/length)),int(std::lround(t*direction.y/length))};
    };
    int end=0;
    while (Covers(rows,sample(end))) ++end;
    const int first=shared && !island.sound ? end/2 : end/5;
    if (end-first<16 || !map.Contains(sample(end+4))) return {};
    return {sample(first),sample(end+4),2*end};
}

void DrawSpringGroup(const HeightField& map,WaterPlan& plan,WaterBody& sea,int water,
    int area,std::uint32_t seed)
{
    const auto& action=map.symmetry;
    const bool shared=plan.primary.size()==1;
    const auto stride=plan.primary.size()/action.order;
    const auto& home=plan.primary.front();
    if (home.area<std::max(1900,(home.players+2)*area*3)) return;
    const auto key=CoordinateHash(0,0,seed^0x4d41494eu);
    const auto valley=OutwardValley(map,home,shared,key);
    if (!valley.length) return;
    const int width=std::clamp(5+water/13,5,std::max(5,valley.length/8));
    auto source=PlanSpringRiver(map,width,key,valley.a,valley.b);
    if (source.rims.size()!=1 || source.course.size()<16) return;
    // Publish a complete set only. No river may split off a peninsula,
    // reach a neighbouring island or lose its outlet during union.
    std::vector<WaterBody> tributaries;
    auto joined=sea.rims;
    for (int k=0;k<action.order;++k) {
        auto river=source;
        river.system=sea.system;
        for (auto& p : river.course) p=action.Map(p,k);
        for (auto& w : river.bankWidths) w.at=action.Map(w.at,k);
        river.rims.front()=action.Image(source.rims.front(),k);
        const auto& island=plan.primary[stride*k];
        if (!Covers(island.rims,river.course.front()) || !Covers(sea.seaBasins,river.course.back()) ||
            !Covers(river.rims,river.course.front()) || river.rims.front().Edges().empty()) return;
        joined=CombineRegionRims(joined,river.rims,RimOperation::Join,false);
        if (joined.size()!=sea.rims.size()) return;
        tributaries.push_back(std::move(river));
    }
    sea.rims=std::move(joined);
    for (std::size_t k=0;k<tributaries.size();++k) {
        auto& river=tributaries[k];
        if (!k) sea.course=river.course;
        else sea.joinedRivers.push_back(river.course);
        sea.bankWidths.insert(sea.bankWidths.end(),river.bankWidths.begin(),river.bankWidths.end());
        auto& island=plan.primary[stride*k];
        if (!island.spring) {
            island.spring=std::move(river);
            island.chord=valley.length;
        }
    }
}

// Keep the pre-union reaches for terrace construction. Dividing the union
// itself would also cut the open sea and possibly another island's outlet.
void DrawRivers(const HeightField& map,WaterPlan& plan,WaterBody& sea,int water,
    int area,std::uint32_t seed)
{
    if (water<12) return;
    // Drain a belt outwards. A long chord of a concave belt can
    // otherwise send an ocean tributary across the inner lake.
    if (map.symmetry.Enabled() || (plan.primary.size()==1 && plan.primary.front().sound)) {
        DrawSpringGroup(map,plan,sea,water,area,seed);
        return;
    }
    std::vector<std::size_t> order(plan.primary.size());
    std::iota(order.begin(),order.end(),0);
    std::ranges::stable_sort(order,[&](auto a,auto b) { return plan.primary[a].area>plan.primary[b].area; });
    int remaining=water>=65 ? 2 : 1;
    for (auto i : order) {
        if (!remaining) break;
        auto& island=plan.primary[i];
        if (island.area<std::max(1900,(island.players+2)*area*3)) continue;
        const auto key=CoordinateHash(int(i),0,seed^0x4d41494eu);
        const auto valley=RiverValley(map,island,key);
        if (!valley.length) continue;
        const int width=std::clamp(5+water/13,5,std::max(5,valley.length/8));
        auto river=PlanSpringRiver(map,width,key,valley.a,valley.b);
        if (river.rims.size()!=1 || river.course.size()<16 ||
            !Covers(island.rims,river.course.front()) || !Covers(sea.seaBasins,river.course.back())) continue;
        auto united=CombineRegionRims(sea.rims,river.rims,RimOperation::Join,false);
        if (united.size()!=sea.rims.size()) continue; // the channel must end on its own coast
        river.system=sea.system;
        sea.rims=std::move(united);
        if (sea.course.empty()) sea.course=river.course;
        else sea.joinedRivers.push_back(river.course);
        sea.bankWidths.insert(sea.bankWidths.end(),river.bankWidths.begin(),river.bankWidths.end());
        island.spring=std::move(river);
        island.chord=valley.length;
        --remaining;
    }
}
}

int StartingEnvelope(int area)
{
    const int radius=MapGenControls::StartingPlotGrowRadius(area);
    return int(std::ceil(std::numbers::pi*radius*radius));
}

namespace
{
int IslandAllowance(int area);

// Locate prospective cores on dry faces before drawing the plateaus.
// Keep the selected island centres with the slots that own their clearings.
// The preliminary coast survey only reserves room for shaping.
Spans PlayerClearings(const MapDomain& map,WaterPlan& plan,std::span<const RegionGuide> terraces,
    int cliffDensity,Spans& compactStarts,bool initial=false)
{
    auto& slots=plan.settlement.slots;
    if (slots.empty()) return {};
    // The radius already includes the margin for the native shore. A
    // second erosion by that margin would leave only a small clearing
    // on a peninsula even when the full plot fits. Use the available
    // dry side of the planned shore, including inland river outlets.
    const auto wet=DescribeWaterOwners(map,plan);
    const auto origin=IslandBankValues(map,plan);
    const int area=std::min(plan.startArea,map.Extent()*map.Extent()/int(slots.size()));
    // Measure the whole growth catchment. The inner disk fits inside
    // that radius, leaving room for visible native faces, slope landings
    // and the distance between the drawn and the actual cliff edge.
    const int grow=MapGenControls::StartingPlotGrowRadius(area);
    const int radius=plan.forelandRadius ? std::min(grow,plan.forelandRadius) : grow;
    // Waterfall terraces already exist at this point. A plot may be
    // placed on either shelf, but it cannot straddle their shared rim.
    std::vector<CurveRegionSource> faces;
    for (std::size_t i=1;i<terraces.size();++i)
        faces.push_back({int(i),terraces[i].rims});
    const CurveRegionValues shelf(map.Extent(),faces);
    const PlayerOrbits formation(map,int(slots.size()));
    std::vector<Point> candidates;
    const auto open=[&](Point p) {
        if (!map.InsideLocalSize(p,0) || (!wet.empty() && wet[map.Index(p)])) return -1;
        return shelf[map.Index(p)];
    };
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x=lo;x<=hi;++x) if (open({x,y})>=0) candidates.push_back({x,y});
    }
    const auto room=StartingRoom(map,candidates,radius*radius,open);
    // An opposed partner or an existing crossing fixes a district's
    // main approaches. Allow free placement in the remaining districts
    // only if their useful interior can absorb the planned relief.
    // On a free island use the same usable-area rule as island sizing.
    // Coast setback counts only at the water and the playable boundary.
    // The actual disk above must also lie on one waterfall shelf.
    std::vector<int> interior(plan.primary.size());
    if (formation.order==1 && !interior.empty()) {
        const int setback=ShoreClearance*ShoreClearance;
        std::vector<int> coast;
        if (!faces.empty() || radius<ShoreClearance)
            coast=StartingRoom(map,candidates,setback,[&](Point p){return open(p)<0 ? -1 : 0;});
        const auto& depth=coast.empty() ? room : coast;
        for (auto p : candidates) {
            const auto i=map.Index(p);
            if (const auto id=origin[i];id && depth[i]>=setback) ++interior[id-1];
        }
        // At high density the planner keeps adding tiers until the
        // weighted coverage target is met. Budget that demand in the
        // same units as the survey, without assuming a specific ridge.
        if (ReliefCoverage::UsesWeightedTarget(cliffDensity))
            for (auto& usable : interior) usable-=ReliefCoverage{usable}.Deficit(cliffDensity);
        for (const auto& edge : plan.approaches) interior[edge.from-1]=interior[edge.to-1]=0;
    }
    const auto distance=[](Point a,Point b) {
        const auto d=a-b;
        return d.x*d.x+d.y*d.y;
    };
    using Group=std::array<Point,MapGenControls::MaximumPlayers>;
    std::vector<Point> chosen;
    Spans clearings;
    // Account for all pinned players before the first automatic choice.
    for (const auto& slot:slots) if (slot.fixed) {
        chosen.push_back(slot.target);
        for (int y=-2;y<=3;++y)
            clearings.push_back({slot.target.y+y,slot.target.x-2,slot.target.x+4});
    }
    for (int m=0;m<formation.members;++m) {
        if (slots[formation.Slot(m,0)].fixed) continue;
        Group best{};
        std::pair<int,int> rank{-1,0};
        for (auto p : candidates) {
            Group group{};
            int available=radius*radius,loss=0;
            for (int k=0;k<formation.order;++k) {
                const auto q=group[k]=map.symmetry.Plot(p,k);
                const auto& slot=slots[formation.Slot(m,k)];
                if (!map.Contains(q) || (slot.island && origin[map.Index(q)]!=slot.island)) {
                    available=-1;
                    break;
                }
                available=std::min(available,room[map.Index(q)]);
                for (int j=0;j<k;++j) available=std::min(available,distance(q,group[j])/4);
                for (auto c : chosen) available=std::min(available,distance(q,c)/4);
                if (available<rank.first) break;
                const auto goal=slot.island && plan.primary[slot.island-1].players==1 ?
                    plan.primary[slot.island-1].center : slot.target;
                loss+=distance(q,goal);
            }
            const auto& slot=slots[formation.Slot(m,0)];
            const auto island=slot.island;
            // Keep the interior free for later members on the same coast.
            if (available>0 && island && plan.primary[island-1].players>1 &&
                plan.primary[island-1].area<plan.primary[island-1].players*IslandAllowance(area)) {
                available=std::min(available,int(std::ceil(double(area)/std::numbers::pi))+
                    int(std::ceil(std::sqrt(area/std::numbers::pi)))*ShoreClearance/2);
                loss-=distance(p,plan.primary[island-1].center)*formation.order;
            }
            const auto score=std::pair{available,-loss};
            if (score>rank) { rank=score; best=group; }
        }
        const bool bind=!initial && (map.symmetry.Enabled() ? !plan.primary.empty() :
            slots[formation.Slot(m,0)].preferredLevel<0);
        if (rank.first<=0) {
            if (bind) throw std::runtime_error("no dry seat for role "+std::to_string(m+1));
            continue;
        }
        const int depth=int(std::sqrt(rank.first));
        const int r=initial ? std::max(0,std::min(depth-2,
            int(std::ceil(std::sqrt(area/(2*std::numbers::pi))))+ShoreClearance/2)) : depth;
        const auto home=slots[formation.Slot(m,0)].island;
        const bool free=home && r==radius && interior[home-1]>=plan.primary[home-1].players*IslandAllowance(area);
        for (int k=0;k<formation.order;++k) {
            const auto p=best[k];
            if (bind) {
                auto& slot=slots[formation.Slot(m,k)];
                slot.target=p;
                // A free home can already be on a waterfall terrace.
                // Keep its surveyed elevation together with its centre.
                if (plan.primary.empty()) {
                    slot.preferredLevel=0;
                    for (std::size_t id=shelf[map.Index(p)];id;id=terraces[id].parent)
                        slot.preferredLevel+=terraces[id].heightDifference;
                }
            }
            chosen.push_back(p);
            if (free && !bind) continue;
            for (int y=-r;y<=r;++y) {
                const int extent=int(std::sqrt(r*r-y*y));
                clearings.push_back({p.y+y,p.x-extent,p.x+extent+1});
                // A thin shelf has already spent its margin. Do not let
                // discretionary bends consume the remaining dry room.
                if (r<radius) compactStarts.push_back(clearings.back());
            }
        }
    }
    return UnionRegionSpans(std::move(clearings));
}

int IslandAllowance(int area)
{
    const int radius=MapGenControls::StartingPlotGrowRadius(area);
    return int(std::ceil(std::numbers::pi*radius*radius/MaxStartingShare));
}

// The angular order comes from the studio's residential strokes. On a
// belt their radial targets are the middle of the actual dry section,
// not the centre of a team disk (which may now lie in open water).
void SeatsAlongBank(const MapDomain& map,WaterPlan& plan,const FreeComposition& art)
{
    const auto& action=map.symmetry;
    auto& slots=plan.settlement.slots;
    const int members=int(slots.size())/action.order;
    const auto& first=plan.primary.front();
    const auto land=RegionInterior(first.rims,map.Extent());
    const double mid=action.sum*.5;
    const auto normal=first.center-action.Map(first.center);
    int j=0;
    for (const auto& line:art.strokes) {
        // A joining stroke has equal widths; an outward one broadens.
        if (line.owner!=0 || line.path.size()!=3 || line.path.front().r>=line.path.back().r) continue;
        const int stride=plan.primary.size()==1 ? action.order : 1;
        if (j++%stride) continue;
        const int member=(j-1)/stride;
        const auto& site=line.path.back();
        double dx=site.x-mid,dy=site.y-mid;
        if (plan.primary.size()>1 && normal.x*dx+normal.y*dy<0.) {
            const auto [x,y]=action.Project(site.x,site.y);
            dx=x-mid; dy=y-mid;
        }
        const double length=std::hypot(dx,dy);
        const auto point=[&](int t) {
            return Point{int(std::lround(mid+dx*t/length)),int(std::lround(mid+dy*t/length))};
        };
        int best=0,depth=0;
        Point goal=first.center;
        for (int t=0;t<map.Extent();++t) {
            depth=Covers(land,point(t)) ? depth+1 : 0;
            if (depth>best) {best=depth;goal=point(t-depth/2);}
        }
        for (int k=0;k<action.order;++k)
            slots.at(k*members+member).target=action.Plot(goal,k);
    }
}
}

// Even on a large island, a fragmented interior can lack a single
// visible disk. Keep a catchment per player during relief selection. It
// describes a possible plateau-free area, not a base, route or tile mask.
std::vector<RegionSpan> WaterPlan::GrowthRoom(const MapDomain& map,std::span<const RegionGuide> terraces,
    int cliffDensity,std::vector<RegionSpan>& lowApproaches)
{
    Spans clearings;
    if (!islandClearings.empty() && terraces.size()<=1 && drops.empty())
        clearings=islandClearings;
    else {
        compactStarts.clear();
        clearings=PlayerClearings(map,*this,terraces,cliffDensity,compactStarts);
    }
    const auto homeRows=clearings.size();
    // Leave room for the two axes while choosing the relief. The exact
    // intersection and the four approaches are still fitted together by
    // the road planner against the real banks.
    for (const auto& island : primary) if (island.roadHub) {
        constexpr int margin=BankApproach::HalfWidth;
        for (auto row : RegionInterior(island.rims,map.Extent())) {
            if (std::abs(row.y-island.center.y)>margin) {
                row.first=std::max(row.first,island.center.x-margin);
                row.past=std::min(row.past,island.center.x+margin+1);
            }
            if (row.first<row.past) clearings.push_back(row);
        }
    }
    // An island between two bridges is part of the trunk. A dry spot
    // at either mouth alone leaves the turn between them open to a
    // cliff. The actual road can still slide with either bridge.
    bankTurns.clear();
    for (int id=1;id<=int(primary.size());++id) {
        struct Inlet { Point at,step; };
        std::vector<Inlet> incoming;
        for (const auto& site : approaches) if (site.highway) {
            const Point u=site.a.x==site.b.x ? Point{0,1} : Point{1,0};
            if (id==site.from) incoming.push_back({site.a,Point{}-u});
            if (id==site.to) incoming.push_back({site.b,u});
        }
        if (incoming.size()!=2) continue;
        const auto [a,u]=incoming.front();
        const auto [b,v]=incoming.back();
        const auto run=GridLegLengths(a,u,b,Point{}-v);
        if (!run || std::min(run->first,run->second)<BankApproach::ArmRows+BankApproach::Setback) continue;
        const auto bend=a+Point{u.x*run->first,u.y*run->first};
        const auto land=RegionInterior(primary[id-1].rims,map.Extent());
        const auto reaches=[&](Point at,Point step) {
            for (;at!=bend;at=at+step) if (!Covers(land,at)) return false;
            return true;
        };
        if (!Covers(land,bend) || !reaches(a,u) || !reaches(b,v)) continue;
        const auto& turn=bankTurns.emplace_back(BankTurn{id,a,bend,b});
        turn.EachLeg([&](Point p,Point q) {
            const int margin=BankApproach::HalfWidth+CliffPortApproach;
            for (int y=std::min(p.y,q.y)-margin;y<=std::max(p.y,q.y)+margin;++y)
                clearings.push_back({y,std::min(p.x,q.x)-margin,std::max(p.x,q.x)+margin+1});
        });
    }
    for (const auto& site : approaches) {
        // A ray on a skew bank may have to slide to meet the opposite
        // arm. Keep the whole interval between this opening and the
        // common axis low, including the cliff shoulder at a tight lip.
        const bool vertical=site.a.x==site.b.x;
        // The deck removes transverse travel through the shore. Keep
        // turning room beside the actual setback, even for a footbridge
        // whose approach does not need to carry a highway.
        int width=BankApproach::HalfWidth;
        int lead=site.highway ? BankApproach::ArmRows+BankApproach::Setback : BankApproach::Apron;
        // A mainland or relay landing has no primary island hub.
        if (site.highway) for (const int id:{site.from,site.to}) {
            if (id<=0 || id>int(primary.size()) || !primary[id-1].roadHub) continue;
            const auto offset=site.a-primary[id-1].center;
            const auto shift=std::abs(vertical ? offset.x : offset.y);
            const auto lip=std::max(0,BankApproach::HalfWidth-site.slack);
            width+=shift+lip;
            lead+=lip;
        }
        if (!site.elevated) width=std::max(width,BankApproach::HalfWidth+CliffPortApproach);
        const int dx=vertical ? width : lead;
        const int dy=vertical ? lead : width;
        for (int y=site.a.y-dy;y<=site.b.y+dy;++y)
            clearings.push_back({y,site.a.x-dx,site.b.x+dx+1});
    }
    lowApproaches=UnionRegionSpans(Spans(clearings.begin()+homeRows,clearings.end()));
    return UnionRegionSpans(std::move(clearings));
}

WaterPlan PlanIslandSea(const HeightField& map,WaterLayout layout,int water,int players,int area,
    int connectivity,std::uint32_t seed,int cliffs,RegionalPlan& drawing,int highways,
    const WaterPlan::BankSurvey& trace)
{
    WaterPlan plan;
    plan.layout=layout;
    plan.startArea=area;
    plan.settlement=PlanSettlements(map,layout,players,area,connectivity,seed);
    // A free archipelago may have a different number of owners and
    // players. Draw one host per actual partition before fitting shores.
    const int coast=layout==WaterLayout::Continent ? 10 : layout==WaterLayout::Archipelago ? 11 : 12;
    const int hosts=map.symmetry.Enabled() || coast==10 ? players : int(plan.settlement.coasts.size());
    drawing.composition.Draw(map,seed,cliffs,water,drawing.wave,hosts,coast,false,false,1.,0.);
    const auto local=map.LocalSize();
    const int visible=(2*local.width-1)*local.height;
    const double corridor=MapGenControls::StartingPlotGrowRadius(area)+ShoreClearance/std::numbers::sqrt2;
    const int served=int(std::ceil(std::numbers::pi*corridor*corridor))*players;
    const int minLand=(35*visible+99)/100, maxLand=std::max(55*visible/100,std::min(visible,served));
    if (maxLand<minLand) throw std::runtime_error("not enough visible area to allocate islands");
    const auto draw=CoordinateHash(map.Width(),map.Height(),seed^0x49534c44u);
    // Allocate room for the whole grow radius (including the apron), not
    // just the final flat tiles. Shores, roads and level cuts take space on
    // each island independently. Keep the old global land fraction bounds.
    const int reserve=IslandAllowance(area);
    const int target=std::clamp(minLand+int(draw%(maxLand-minLand+1)),
        std::min(maxLand,players*reserve),maxLand);
    plan.primary=AllocateIslandSpace(map,plan.settlement,target,reserve,
        MapGenControls::StartingPlotGrowRadius(area),seed,water,cliffs,drawing,highways);
    auto& coasts=plan.settlement.coasts;
    auto& slots=plan.settlement.slots;
    const bool belt=!slots.empty() && plan.primary.front().sound && (layout==WaterLayout::Continent ||
        (layout==WaterLayout::TeamContinent && coasts.size()==2));
    if (belt) SeatsAlongBank(map,plan,drawing.composition);
    if (map.symmetry.Enabled()) {
        if (!belt && layout==WaterLayout::TeamContinent && !slots.empty()) {
            // Preserve the team's relative preferences when its district
            // turns toward a usable common bridge axis. Transform the
            // representative 6x6 cores directly, including half-cell ties.
            const auto members=std::size_t(coasts.front().population);
            const auto shift=plan.primary.front().center-coasts.front().site;
            for (std::size_t j=0;j<members;++j) {
                const auto preference=slots[j].target+shift;
                for (auto i=j;i<slots.size();i+=members)
                    slots[i].target=map.symmetry.Plot(preference,int(i/members));
            }
        }
        for (std::size_t i=0;i<coasts.size();++i) coasts[i].site=plan.primary[i].center;
        if (layout==WaterLayout::Archipelago && plan.primary.size()>1) {
            const auto stride=coasts.size()/map.symmetry.order;
            for (auto& slot : slots) {
                const auto id=std::size_t(slot.island-1);
                slot.target=map.symmetry.Plot(coasts[id%stride].site,int(id/stride));
            }
        }
    } else if (plan.primary.size()>coasts.size()) {
        // Keep free seats relative to their own district, including
        // when a central crossing turns the coast towards a native axis.
        for (auto& slot:slots) {
            const auto i=std::size_t(slot.island-1);
            slot.target=slot.target+(plan.primary[i].center-coasts[i].site);
        }
        for (std::size_t i=0;i<coasts.size();++i) coasts[i].site=plan.primary[i].center;
    }
    if (plan.primary.size()>coasts.size())
        coasts.push_back({plan.primary.back().center,0,0,coasts.front().link});
    WaterBody lagoon{};
    std::vector<Contour> land;
    for (const auto& island : plan.primary) for (const auto& rim : island.rims) {
        // A closed inner bank owns a separate connected water face.
        // Open sounds remain part of the same ocean as the outer coast.
        if (island.sound && TwiceDirectedArea(rim.Edges())<0) {
            lagoon.kind=WaterKind::Lake;
            lagoon.rims.push_back(rim);
        } else land.push_back(rim);
    }
    WaterBody ocean{};
    ocean.kind=WaterKind::Coast;
    ocean.rims=CombineRegionRims(MapRims(map),land,RimOperation::Subtract,false);
    ocean.seaBasins=ocean.rims;
    ocean.system=1;
    DrawRivers(map,plan,ocean,water,area,seed);
    Spans landings;
    if (players && target<players*reserve && int(plan.settlement.coasts.size())==players) {
        // A thin sector can spend its whole dry face on styling, long
        // before native shores or relief. Preserve the inner part of
        // each growth catchment in the first shoreline survey.
        auto survey=plan;
        survey.regions.push_back(ocean);
        Spans compact;
        landings=PlayerClearings(map,survey,{},0,compact,true);
    }
    if (!PlanBody(map,plan,std::move(ocean),landings))
        throw std::runtime_error("island coast leaves a disconnected sea or insufficient native shore space");
    if (!lagoon.rims.empty()) {
        lagoon.lakeBasins=lagoon.rims;
        std::string issue;
        if (!PlanBody(map,plan,std::move(lagoon),landings,&issue))
            throw std::runtime_error("inner sea lost its dry coastal belt: "+issue);
    }
    plan.target=plan.area;
    plan.CheckConnections(map,"island sea is disconnected");
    plan.SurveyApproaches(map,highways,trace);
    plan.islandClearings=PlayerClearings(map,plan,{},cliffs,plan.compactStarts);
    // Capture the actual island graph including transfer land. Island
    // coast ownership remains in WaterPlan, never a second coastline.
    for (std::size_t i=0;i<plan.primary.size();++i) {
        const auto& island=plan.primary[i];
        unsigned mask=0;
        for (std::size_t j=0;j<slots.size();++j)
            if (slots[j].island==int(i+1)) mask|=1u<<j;
        drawing.places.push_back({mask ? "island" : "relay",mask,int(i),island.center,island.center,-1,0,0});
    }
    drawing.BindSurveyedSeats(plan);
    for (const auto& edge : plan.approaches)
        drawing.trips.push_back({plan.primary[edge.from-1].center,plan.primary[edge.to-1].center});
    return plan;
}

std::pair<int,int> SizeForStarts(bool islands,int count,int area,int water,std::uint32_t seed)
{
    std::mt19937 rng(seed^0x73697a65u);
    const auto share=std::uniform_real_distribution<double>(MinStartingShare,MaxStartingShare)(rng);
    const auto aspect=std::uniform_real_distribution<double>(.85,1.25)(rng);
    const double target=double(count)*area/share;
    const double land=islands ? .45 : 1.-MapGenControls::WaterFraction(water);
    double error=std::numeric_limits<double>::infinity();
    std::pair<int,int> selected;
    for (int width=12;width<=499;++width) for (int shift : {0,-1,1}) {
        const int height=int(std::lround((width-6)/aspect))+11+shift;
        if (height<12 || width+height>=512) continue;
        // Respect the minimum space for separated 6x6 bases including
        // native shores. A small requested plot cannot shrink the core.
        if (islands && std::min(width-6,height-11)<int(std::ceil(std::sqrt(count)*15))) continue;
        const double distance=std::abs(land*(2*(width-6)-1)*(height-11)-target);
        if (distance<error) { error=distance; selected={width,height}; }
    }
    return selected;
}
}

namespace NewGenerator
{
namespace
{
using BreakRows=std::optional<std::pair<int,int>>;
}

bool WaterPlan::ChangesIsland(std::span<const Point> line,int first,int last) const
{
    if (!independentCoasts) return false;
    const auto land=[&](int i,int step) {
        for (;i>=0 && i<int(line.size());i+=step)
            for (std::size_t j=0;j<primary.size();++j)
                if (Covers(primary[j].rims,line[i])) return settlement.coasts[j].link;
        return 0;
    };
    const auto a=land(first-1,-1),b=land(last+1,1);
    return a && b && a!=b;
}

BreakRows BridgeSpan::SeaGap(const MapDomain& map,const PathSurface& surface) const
{
    const auto& span=*this;
    using namespace MapGenWoodBridges;
    if (!span.elevated || !span.paved || span.exitSide>=0) return {};
    const int beginRow=span.DeckFirst(),past=span.DeckPast(),size=past-beginRow;
    const int preferred=std::max(DecorativeGapMinimum,size/4);
    // Use prefix counts, so looking for a centred continuous channel never
    // requires placing a trial deck. A pier owns its row and the low foot.
    std::vector<int> blocked(past+1);
    for (int i=beginRow;i<past;++i) {
        bool dry=std::ranges::any_of(span.piers,[&](int p) { return p==i || p+1==i; });
        for (int k=-1;k<=1;++k) {
            const auto at=span.At(i,k);
            dry|=!map.Contains(at) || !surface(at).waterOwner || surface(at).level!=span.Floor();
        }
        blocked[i+1]=blocked[i]+int(dry);
    }
    BreakRows result;
    std::pair<int,int> rank;
    for (int i=beginRow+DecorativeStubMinimum-1;i<past;++i) {
        if (i-beginRow>=MaxOverlayCells) break;
        for (int j=i+DecorativeGapMinimum+1;j<=past-DecorativeStubMinimum && j-i<=DecorativeGapMaximum+1;++j) {
            if (past-j>MaxOverlayCells || blocked[j+1]!=blocked[i]) continue;
            const auto fit=std::pair{std::abs(j-i-1-preferred),std::abs(i+j+1-beginRow-past)};
            if (!result || fit<rank) { result=std::pair{i,j}; rank=fit; }
        }
    }
    return result;
}

// A permanent break owns a physical opening, including both damaged
// end rows. Protect the shortest interval inside its surveyed gap that
// still leaves two representable stubs. The final tear may move or grow
// when it is bound to the actual closed shore.
void PathBridges::ProtectSeaGaps(const MapDomain& map,std::vector<bool>& cells) const
{
    using namespace MapGenWoodBridges;
    for (const auto& link : spans) if (const auto& span=link.span;span.scenic) {
        auto [first,last]=*span.scenic;
        const int latest=span.DeckFirst()+MaxOverlayCells-1;
        const int earliest=span.DeckPast()-MaxOverlayCells;
        const int width=std::max(DecorativeGapMinimum+1,earliest-latest);
        const int center=(first+last-width)/2;
        const int begin=std::clamp(center,std::max(first,earliest-width),std::min(last-width,latest));
        cells.resize(std::size_t(map.Extent())*map.Extent());
        for (int row=begin;row<=begin+width;++row) for (int lane=-1;lane<=1;++lane)
            cells[map.Index(span.At(row,lane))]=true;
    }
}

// The island partition fixes *which* decks must never connect. Settle
// the two exposed ends against the actual closed shore, before gameplay.
// Moving a tear within its span changes neither the deck nor the graph.
void PathBridges::BindSeaGaps(const MapDomain& map,const PathSurface& actual,
    const std::filesystem::path& directory)
{
    std::ofstream log;
    for (auto& link : spans) if (auto& span=link.span;span.scenic) {
        const auto gap=span.SeaGap(map,actual);
        if (!gap) throw std::runtime_error("permanent deck has no open sea at ("+
            std::to_string(span.first.x)+","+std::to_string(span.first.y)+")");
        if (!directory.empty()) {
            if (!log.is_open()) {
                log.exceptions(std::ios::failbit|std::ios::badbit);
                log.open(directory/"sea-gaps.tsv");
                log<<"node\tproposed-first\tproposed-last\tfirst\tlast\n";
            }
            log<<link.node<<'\t'<<span.scenic->first<<'\t'<<span.scenic->second<<'\t'
                <<gap->first<<'\t'<<gap->second<<'\n';
        }
        span.scenic=gap;
    }
}

// Label each dry connected component by the source land it actually
// contains, before considering spans. A relay shelf has no allegiance:
// attach it first through short or unbreakable links. A gap is needed
// only when an edge would unite two independently playable islands.
void PathBridges::PlanIslandLinks(const HeightField& map,WaterPlan& water,const CurveRegionValues& wet,
    int connectivity,const std::filesystem::path& directory)
{
    if (water.primary.size()<2 || connectivity>=WaterPlan::FullConnectivity) return;
    auto dry=MapRims(map);
    for (const auto& body : water.regions)
        dry=CombineRegionRims(dry,body.rims,RimOperation::Subtract);
    auto parts=RegionComponents(RegionInterior(dry,map.Extent()));
    std::vector<std::vector<Contour>> rings;
    std::vector<CurveRegionSource> faces;
    std::vector<int> owner(1),parent(1);
    rings.reserve(parts.size());
    for (const auto& part : parts) {
        const int id=int(owner.size());
        parent.push_back(id);
        rings.push_back(OutlineRegionSpans(part,true));
        faces.push_back({id,rings.back()});
        int most=0,source=0;
        for (std::size_t i=0;i<water.primary.size();++i) {
            const auto shared=CombineRegionRims(rings.back(),water.primary[i].rims,RimOperation::Intersect);
            const int area=RegionArea(map,RegionInterior(shared,map.Extent()));
            if (area>most) { source=water.settlement.coasts[i].link; most=area; }
        }
        owner.push_back(source);
    }
    const CurveRegionValues component(map.Extent(),faces);
    const auto root=[&](int id) {
        while (parent[id]!=id) id=parent[id];
        return id;
    };
    struct Link { PathBridge* path; BreakRows gap; };
    const auto surface=[&](Point p) { return ReadBoundaryCell(map,wet,p); };
    std::vector<Link> links;
    for (auto& b : spans) if (b.span.exitSide<0)
        links.push_back({&b,b.span.SeaGap(map,surface)});
    std::ranges::stable_sort(links,{},[](const auto& link) {
        return std::pair{bool(link.gap),link.path->span.Length()};
    });
    std::ofstream log;
    if (!directory.empty()) {
        log.exceptions(std::ios::failbit|std::ios::badbit);
        log.open(directory/"island-links.tsv");
        log<<"node\tfrom\tto\tsource\treceiver\tresult\tfirst\tlast\n";
    }
    for (auto& link : links) {
        auto& span=link.path->span;
        const int a=root(component[map.Index(span.At(-1))]),b=root(component[map.Index(span.At(span.Length()+1))]);
        if (!a || !b) throw std::runtime_error("island bridge has no dry approach");
        if (log.is_open()) log<<link.path->node<<'\t'<<a<<'\t'<<b<<'\t'<<owner[a]<<'\t'<<owner[b]<<'\t';
        if (owner[a] && owner[b] && owner[a]!=owner[b]) {
            if (!link.gap) throw std::runtime_error("no open sea for separated approaches at ("+
                std::to_string(span.first.x)+","+std::to_string(span.first.y)+")");
            span.scenic=link.gap;
            if (log.is_open()) log<<"scenic\t"<<span.scenic->first<<'\t'<<span.scenic->second<<'\n';
        } else {
            parent[b]=a;
            if (!owner[a]) owner[a]=owner[b];
            if (log.is_open()) log<<"connected\t\t\n";
        }
    }
    for (auto& face : faces) {
        const auto r=root(face.value);
        face.value=owner[r] ? owner[r] : -r;
    }
    water.islandGroups=CurveRegionValues(map.Extent(),faces);
}
}
