// Use a three-sided pocket against each physical map edge. Neither
// the surrounding unpaved face nor a neighbouring component is the
// embedded frame's surface. Vary which signals are actually present.
#include "TerrainRules/BoundaryWindows.cpp"
#include <iostream>
using namespace NewGenerator;
namespace {
void Pocket(const MapDomain& map,Point p,int a,int b,int side,int material,int mode)
{
    const auto first=p+Direction[a],last=p+Direction[b];
    const std::set<Point> room{first,last,first+Direction[b]};
    NativeRegionBoundary enclosed{0,side,{},{room.begin(),room.end()}};
    std::vector<RimEdge> edges;
    for (auto q:room) for (int d=0;d<4;++d) {
        const auto near=q+Direction[d];
        if (!room.contains(near))
            edges.push_back(side ? RimEdge{q,d} : RimEdge{near,d^2});
    }
    enclosed.rims=OrderRegionRims(std::move(edges));
    if (enclosed.rims.size()!=1 || !enclosed.rims[0].closed)
        throw std::logic_error("invalid pocket");
    if (mode!=0) enclosed.frameSides.emplace_back(p,material);
    const std::array fills{
        BoundaryFill{BoundaryFillCell{4,17,5},BoundaryFillCell{8,0,8}},
        BoundaryFill{BoundaryFillCell{12,23,44},BoundaryFillCell{16,0,9}}};
    std::vector<Contour> rims{{4,false,{}},{12,false,{}}};
    if (mode==2) rims[1]=Contour(12,false,{{first,a^2}});
    for (auto key:{&BoundaryFillCell::level,&BoundaryFillCell::waterOwner,&BoundaryFillCell::tile}) {
        const auto values=FillBoundaryValues(map,rims,fills,std::span(&enclosed,1),key,2);
        const auto expected=mode==2 ? fills[1][0].*key : mode==1 ? fills[0][material].*key : 2;
        if (values[map.Index(p)]!=expected) throw std::runtime_error("lost frame side or overrode a labelled side");
        for (auto q:room)
            if (values[map.Index(q)]!=fills[0][side].*key) throw std::runtime_error("changed enclosed floor");
        if (values[map.Index({40,40})]!=2) throw std::runtime_error("spread to an open floor");
    }
}
}

int main()
{
    MapDomain map(40,40);
    int passed=0;
    std::map<std::pair<int,int>,int> counts;
    for (int y=1;y<map.Extent();++y) for (int x=1;x<map.Extent();++x) {
        const Point p{x,y};
        if (!map.Contains(p) || std::max(std::abs(x-40),std::abs(y-40))>33) continue;
        std::vector<int> open;
        for (int d=0;d<4;++d) if (map.Contains(p+Direction[d])) open.push_back(d);
        if (open.size()!=2 || ++counts[{open[0],open[1]}]>6) continue;
        for (int side:{0,1}) for (int frame:{0,1}) for (int mode:{0,1,2}) {
            Pocket(map,p,open[0],open[1],side,frame,mode);
            ++passed;
        }
    }
    std::cout<<"enclosed frames "<<passed<<" passed on "<<counts.size()<<" sides\n";
    return passed!=288 || counts.size()!=4;
}
