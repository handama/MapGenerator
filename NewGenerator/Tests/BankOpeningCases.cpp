// A wide bay may curl around a frame corner in only one of its images.
#include "BankLinks.h"
#include <iostream>
using namespace NewGenerator;
namespace {
void Turn(int axis,int width,int lip,int hand,bool match,bool connect)
{
    HeightField map(width,width);
    map.symmetry={MapSymmetry::Transform::Center,2,width*2,{width,width}};
    const auto a=Direction[axis],b=Direction[(axis+1)%4];
    const auto st=[&](Point p,int sign) {
        const auto d=p-map.symmetry.center;
        return Point{sign*(d.x*(a.x+b.x)+d.y*(a.y+b.y)),
            hand*sign*(d.x*(a.x-b.x)+d.y*(a.y-b.y))};
    };
    std::vector<ContactPlanner::Face> faces;
    for (int sign:{1,-1}) {
        std::vector<RegionSpan> rows;
        for (int y=1;y<map.Extent();++y) {
            const auto [first,last]=map.AxisRange(y);
            for (int x=first;x<=last;++x) {
                const auto [s,t]=st({x,y},sign);
                const bool spur=(match || sign==1) && s>=width-lip;
                if (s>=width-44 && t>=-24 && (t<=width-28 || spur))
                    rows.push_back({y,x,x+1});
            }
        }
        faces.push_back({OutlineRegionSpans(UnionRegionSpans(std::move(rows)),false),int(faces.empty())});
    }
    std::vector<RegionSpan> held;
    PlanMainlandLandings(map,faces,held,{},connect);
    for (int j=0;j<2;++j) {
        bool primary=false,corner=false;
        for (auto& rim:faces[j].rims) for (auto e:rim.Edges()) if (!e.InMap(map)) {
            const auto [s,t]=st(e.Low(),1-2*j);
            primary|=s>=width-1 && t<width-28;
            corner|=t>=width-1;
        }
        if (!primary || corner!=match) throw std::runtime_error("changed edge incidence");
    }
}
}
int main()
{
    int passed=0,failed=0;
    for (int width:{92,144,200}) for (int axis=0;axis<4;++axis) for (int lip:{3,6,9,11})
        for (int hand:{-1,1}) for (bool match:{false,true}) for (bool connect:{false,true}) {
            try { Turn(axis,width,lip,hand,match,connect); ++passed; }
            catch (const std::exception& e) {
                if (++failed<=3) std::cout<<"FAIL "<<width<<" "<<axis<<" "<<lip<<" "<<hand<<" "<<match<<" "<<connect<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"bank turns "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
