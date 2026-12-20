#pragma once
#include "WaterPlan.h"
#include <algorithm>
#include <cstdlib>
#include <stdexcept>

namespace SymmetryStudy {
using namespace NewGenerator;

struct Action {
    // Integer cell centres. The physical diamond centre for a half-turn
    // is offset by another half step in x+y; we use the shared interior.
    int sum;
    char op;
    explicit Action(const MapDomain& map) : sum(map.Width()+map.Height()), op(' ') {
        const char* value=std::getenv("MAP_PROBE_ACTION");
        if (!value || !(value[0]=='M' || value[0]=='V' || value[0]=='R' || value[0]=='X' || value[0]=='Y'))
            throw std::runtime_error("select M, V, X, Y or R");
        op=value[0];
        if ((op=='X'||op=='Y') && map.Width()!=map.Height())
            throw std::runtime_error("a grid-axis mirror requires a square map");
    }
    Point Map(Point p) const {
        if (op=='M') return {p.y,p.x};
        if (op=='V') return {sum-p.y,sum-p.x};
        if (op=='X') return {sum-p.x,p.y};
        if (op=='Y') return {p.x,sum-p.y};
        return {sum-p.x,sum-p.y};
    }
    Point Rect(Point p,Point last) const {
        const auto a=Map(p), b=Map(p+last);
        return {std::min(a.x,b.x),std::min(a.y,b.y)};
    }
    Point Plot(Point p) const { return Rect(p-Point{2,2},{5,5})+Point{2,2}; }
    RimEdge Map(RimEdge edge) const {
        const Point high=Map(edge.high),low=Map(edge.Low());
        const auto direction=std::ranges::find(Direction,low-high);
        if (direction==Direction.end()) throw std::runtime_error("non-adjacent image");
        return {high,int(direction-Direction.begin())};
    }
    std::vector<Contour> Images(const std::vector<Contour>& rims) const {
        std::vector<Contour> result;
        for (const auto& rim : rims) {
            std::vector<RimEdge> transformed;
            for (auto edge : rim.Edges()) transformed.push_back(Map(edge));
            if (op!='R') std::ranges::reverse(transformed);
            for (std::size_t i=0;i<transformed.size();++i)
                if (transformed[i].End()!=transformed[(i+1)%transformed.size()].Start())
                    throw std::runtime_error("directed circuit did not close");
            result.emplace_back(rim.low,rim.closed,std::move(transformed),rim.waterRegion,rim.heightStep);
        }
        return result;
    }
    Point First() const {
        const int c=sum/2,r=sum/8,a=sum/32;
        if (op=='X') return {c-r-a,c+a};
        if (op=='Y') return {c+a,c-r-a};
        return op=='V' ? Point{c-r+a,c-r-a} : Point{c-r+a,c+r+a};
    }
};

inline void Sites(StartPlan& plan,const MapDomain& map) {
    const int n=int(plan.slots.size())/2;
    if (plan.coasts.size()!=2 || n<1 || n>2 || plan.coasts[0].population!=n || plan.coasts[1].population!=n)
        throw std::runtime_error("two equally populated coasts required");
    const Action action(map);
    const auto p=action.First();
    plan.coasts[0].site=p;
    plan.coasts[1].site=action.Map(p);
    const auto d=plan.slots.front().target-plan.slots[n-1].target;
    const Point offset{d.x/2,d.y/2};
    for (int k=0;k<n;++k) {
        if (plan.slots[k].island!=1 || plan.slots[n+k].island!=2)
            throw std::runtime_error("separate cohorts required");
        const auto site=k ? p-offset : p+offset;
        plan.slots[k].target=site;
        plan.slots[n+k].target=action.Map(site);
    }

}

inline void Pair(const MapDomain& map,std::vector<PrimaryIsland>& islands) {
    const Action action(map);
    const auto& a=islands[0];
    auto& b=islands[1];
    b.rims=action.Images(a.rims);
    b.center=action.Map(a.center);
    b.target=a.target;
    b.area=RegionArea(map,RegionInterior(b.rims,map.Extent()));
    if (a.area!=b.area || !CombineRegionRims(a.rims,b.rims,RimOperation::Intersect).empty())
        throw std::runtime_error("primary coasts overlap or clip");
}

// Demonstration layout. Select one region in each orbit in the shared interior.
// Sites, not cells or active road networks, are the authoring controls.
struct District {
    int span;
    Point hill,lake,base;
    District(const MapDomain& map,std::uint32_t seed) {
        const Action act(map);
        span=std::min(map.Width(),map.Height());
        Point c{act.sum/2,act.sum/2};
        if (span<140) throw std::runtime_error("survey requires space for two basins and plateaus");
        const int slide=int(seed%(span/28+1))-span/56;
        if (act.op=='M' || act.op=='V') {
            hill={-span/4+slide,span/5+slide};
            lake={-span*47/100,-span/6-slide};
            base={-span/16,span/2};
            if (act.op=='V') for (auto p : {&hill,&lake,&base}) p->y=-p->y;
        } else {
            hill={-span/3,slide};
            lake={-span/4+slide,-span*43/100};
            base={-span/4,span*43/100};
            if (act.op=='R') base={-span*53/100,span/5};
            if (act.op=='Y') for (auto p : {&hill,&lake,&base}) std::swap(p->x,p->y);
        }
        hill=c+hill;
        lake=c+lake;
        base=c+base;
    }
};
inline WaterPlan Lakes(const HeightField& map,std::uint32_t seed) {
    const District d(map,seed);
    const Action action(map);
    auto basin=PlanLakeRims(d.lake,d.span/4,d.span/4+d.span/32,seed);
    WaterPlan w;
    if (!PlanBody(map,w,{WaterKind::Lake,{},basin,{},{},{}}))
        throw std::runtime_error("no intact source basin");
    // ShapeWaterGuides may already have replaced the initial noise ring.
    auto paired=action.Images(w.regions.front().rims);
    if (!PlanBody(map,w,{WaterKind::Lake,{},std::move(paired),{},{},{}}))
        throw std::runtime_error("no intact reflected basin");
    w.target=w.area;
    for (std::size_t i=0; i<w.regions.size(); ++i) w.regions[i].system=i+1;
    return w;
}
inline void Plots(const MapDomain& map,StartPlan& plan,std::uint32_t seed) {
    if (plan.slots.size()!=2) throw std::runtime_error("select two players");
    plan.slots[0].target=District(map,seed).base;
    plan.slots[1].target=Action(map).Plot(plan.slots[0].target);
}

inline std::vector<RegionGuide> Highlands(const MapDomain& map,const WaterPlan& water,std::uint32_t seed) {
    const Action action(map);
    std::vector<RegionGuide> result{{0,0,{}}};
    if (water.primary.empty()) {
        const District d(map,seed);
        const auto hill=PlanLandformRims(d.hill,3*d.span/8,3*d.span/8+d.span/32,seed^0x68696c6cu,false);
        for (const auto& rims : {hill,action.Images(hill)}) {
            if (rims.empty() || !rims.front().closed) throw std::runtime_error("missing plateau");
            for (const auto& lake : water.regions)
                if (!CombineRegionRims(rims,lake.rims,RimOperation::Intersect).empty())
                    throw std::runtime_error("plateau spans a lake");
            result.push_back({0,4,rims});
        }
        return result;
    }
    const auto first=PlanLandformRims(action.First(),26,30,seed,false);
    for (const auto& hill : {first,action.Images(first)}) {
        if (hill.size()!=1 || !hill.front().closed) throw std::runtime_error("missing highland");
        const auto& island=water.primary.at(result.size()-1);
        if (!CombineRegionRims(hill,island.rims,RimOperation::Subtract).empty())
            throw std::runtime_error("highland crossed its island");
        result.push_back({0,4,hill});
    }
    return result;
}
} // namespace SymmetryStudy
