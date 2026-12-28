// Landing shoulders can close very small bays. Exercise the same
// oriented coast union and both sea boundaries used before shaping.
#include "BankLinks.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
void Inlet(int turn,int side,int depth,int width,int offset,bool detached=false)
{
    HeightField map(140,140);
    const MapSymmetry angles{MapSymmetry::Transform::Rotate,4,280,{140,140}};
    const auto point=[&](int x,int y){return angles.Map({114+x,140+side*y},turn);};
    constexpr int apron=BankApproach::Apron;
    WaterPlan plan;
    std::vector<Contour> land;
    for (int i:{0,1}) {
        std::vector<RegionSpan> rows;
        for (int y=-24;y<=24;++y) for (int j=0;j<40;++j) {
            if (!i && y>=offset && y<offset+width && j<=apron+depth) continue;
            const auto p=point(i ? 52+j : -j,y);
            rows.push_back({p.y,p.x,p.x+1});
        }
        rows=UnionRegionSpans(std::move(rows));
        const auto rims=OutlineRegionSpans(rows,true);
        const int area=RegionArea(map,rows);
        land.push_back(rims.at(0));
        plan.primary.push_back({point(i ? 75 : -24,0),1,area,area,rims});
    }
    auto& sea=plan.regions.emplace_back();
    sea.kind=WaterKind::Coast;
    sea.rims=CombineRegionRims(MapRims(map),land,RimOperation::Subtract,false);
    sea.seaBasins=sea.rims;
    auto a=point(0,0),b=point(52,0);
    if (b<a) plan.approaches.push_back({b,a,2,1,52});
    else plan.approaches.push_back({a,b,1,2,52});
    std::map<int,std::vector<RegionSpan>> caps;
    std::vector<Point> held;
    ProjectLandings(plan.approaches,false,caps,held);
    if (detached) {
        const auto p=point(25,32);
        caps[1].push_back({p.y,p.x,p.x+1});
    }
    const bool closed=offset==4;
    const bool invalid=detached || (closed && depth*width>=MinimumConnectedRegionArea);
    try {
        JoinLandings(map,plan,caps);
    } catch (const std::runtime_error& e) {
        if (invalid && std::string(e.what()).starts_with("disconnected landing")) return;
        throw;
    }
    if (invalid) throw std::runtime_error("detached land or substantial lake accepted");
    const auto& bank=plan.primary.front();
    for (int k=1;k<=depth;++k) for (int w=0;w<width;++w) {
        const auto p=point(-apron-k,offset+w);
        if (Covers(bank.rims,p)!=closed || Covers(sea.rims,p)==closed || Covers(sea.seaBasins,p)==closed)
            throw std::runtime_error("bank and basin disagree");
    }
    if (bank.rims.size()!=1 || bank.area!=RegionArea(map,RegionInterior(bank.rims,map.Extent())) ||
        map.HasFilledLevels()) throw std::runtime_error("lost bank or premature surface");
}

// Projected new land commits the entire orbit. Test intervals where
// the first pair clashes at a narrow central bank, incomplete orbits,
// and a choice with the same geometry across a forbidden team link.
void CheckProjectedOrbit(int order,int length,int station,int condition)
{
    using T=MapSymmetry::Transform;
    constexpr Point center{140,140};
    const MapSymmetry action{order==4 ? T::Rotate : T::Center,order,280,center};
    const int r=order==4 ? 13 : 5;
    std::vector<BankApproach> seats;
    const auto add=[&](int row,bool complete) {
        for (int k=0;k<order;++k) {
            if (!complete && k==order-1) continue;
            auto a=action.Map(center+Point{-length-r,row},k),b=action.Map(center+Point{-r,row},k);
            int from=k+2,to=1;
            if (b<a) {std::swap(a,b);std::swap(from,to);}
            seats.push_back({a,b,from,to,length});
        }
    };
    if (order==2) add(0,true);
    add(station,condition!=1);
    std::vector<int> teams(order+2,1);
    if (condition==2) teams.back()=2;
    const CrossingForest forest(teams,seats,{},&action);
    if (forest.sites.size()!=(condition==0 ? std::size_t(order) : 0u))
        throw std::logic_error("incomplete or conflicting projected landing orbit");
    std::set<int> joined;
    for (const auto& site:forest.sites) {
        joined.insert(site.from);joined.insert(site.to);
        for (int k=1;k<order;++k) {
            auto a=action.Map(site.a,k),b=action.Map(site.b,k);
            if (b<a) std::swap(a,b);
            if (std::ranges::none_of(forest.sites,[&](const auto& s){return s.a==a && s.b==b;}))
                throw std::logic_error("missing symmetric landing");
        }
    }
    if (condition==0 && int(joined.size())!=order+1)
        throw std::logic_error("wrong banks in landing orbit");
}
}
int main()
{
    int orbits=0;
    for (int n:{2,4}) for (int span:{23,26,32}) for (int station:{-7,-6,6,7})
        for (int condition:{0,1,2}) {
            CheckProjectedOrbit(n,span,station,condition);
            ++orbits;
        }
    std::cout<<"projected landing orbits "<<orbits<<" passed\n";
    int passed=0,failed=0;
    for (int k=0;k<4;++k) for (int side:{-1,1}) for (int depth:{1,3,9,24,25,26})
        for (int width:{1,2,3}) for (int offset:{4,11}) {
            try {Inlet(k,side,depth,width,offset); ++passed;}
            catch (const std::exception& e) {
                if (++failed<=4) std::cout<<"depth "<<depth<<" width "<<width<<" offset "<<offset<<" "<<e.what()<<'\n';
            }
        }
    for (int k=0;k<4;++k) for (int side:{-1,1}) {
        Inlet(k,side,3,1,11,true);
        ++passed;
    }
    std::cout<<"landing inlets "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
