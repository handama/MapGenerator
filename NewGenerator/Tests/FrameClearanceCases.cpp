// A one-cell corner can splice an interior face to the physical frame
// even when every cell of the moving ledge is still on the map.
#include "ContourEdit.h"
#include <iostream>
using namespace NewGenerator;

namespace {
void Push(int width,int side,int depth,int shift,bool shore,bool reachesFrame)
{
    HeightField map(width,width);
    const auto a=Direction[side],b=Direction[(side+1)%4],n=a+b;
    const auto dot=[](Point p,Point d){return p.x*d.x+p.y*d.y;};
    Point tip{width,width};
    while (map.Contains(tip+n)) tip=tip+n;
    if (map.Contains(tip+a)) tip=tip+a;
    tip=tip-a;
    if (!reachesFrame) tip=tip-n;
    for (int j=0;j<std::abs(shift);++j) tip=tip+(shift>0 ? a-b : b-a);

    std::vector<Point> ledge,claim;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x=lo;x<=hi;++x) {
            const Point p{x,y};
            const auto d=tip-p;
            if (dot(d,n)>=depth && dot(d,n)<depth+16 && std::abs(dot(d,a-b))<=14)
                ledge.push_back(p);
            if (dot(d,a)>=0 && dot(d,b)>=0 && dot(d,n)<depth) claim.push_back(p);
        }
    }
    const auto rims=OutlineCellRegion(ledge,true);
    Contour line(0,true,rims.front().Edges(),int(shore));
    if (!shore) DescribeRegionLevels({{},RegionGuide{0,4,rims}},map);
    const std::array<CurveRegionSource,1> land{{{0,rims}}};
    CurveRegionValues wet(map.Extent(),land,int(shore));
    const auto touches=[&] {
        for (auto edge:line.Edges()) for (auto q:{Point{},Point{-1,0},Point{0,-1},Point{-1,-1}})
            if (!map.Contains(edge.Start()+q)) return true;
        return false;
    };
    if (!map.Contains(tip) || touches() || map.Contains(tip+n)==reachesFrame)
        throw std::logic_error("invalid frame distance");
    const std::vector<bool> locked;
    ContourEditor edit(map,line,locked,&wet);
    const bool changed=edit.MakeRoom({claim,BoundaryProfile::RightLayer},depth+1);
    if (touches()) throw std::runtime_error("new joint on the containing face");
    if (changed==reachesFrame) throw std::runtime_error("clearance did not preserve available room");
    if (!changed && line.Edges()!=rims.front().Edges()) throw std::runtime_error("rejected edit changed guide");
    for (auto p:claim) if ((shore ? !wet[map.Index(p)] : map.Level(p)==4)!=changed)
        throw std::runtime_error("face queries disagree with guide");
}
}
int main()
{
    int passed=0,failed=0;
    for (int width:{48,69}) for (int side=0;side<4;++side) for (int depth:{1,2,3,5})
        for (int shift:{-7,0,8}) for (bool shore:{false,true}) for (bool frame:{false,true}) {
            try { Push(width,side,depth,shift,shore,frame); ++passed; }
            catch (const std::exception& e) {
                if (++failed<=5) std::cout<<"FAIL "<<width<<" "<<side<<" "<<depth<<" "<<shift<<" "
                    <<shore<<" "<<frame<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"frame clearance "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
