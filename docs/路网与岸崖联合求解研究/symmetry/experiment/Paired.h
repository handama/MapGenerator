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
        if (!value || !(value[0]=='M' || value[0]=='V' || value[0]=='R'))
            throw std::runtime_error("select M, V or R");
        op=value[0];
    }
    Point Map(Point p) const {
        if (op=='M') return {p.y,p.x};
        if (op=='V') return {sum-p.y,sum-p.x};
        return {sum-p.x,sum-p.y};
    }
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

inline std::vector<RegionGuide> Highlands(const MapDomain& map,const WaterPlan& water,std::uint32_t seed) {
    const Action action(map);
    std::vector<RegionGuide> result{{0,0,{}}};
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
