// One area sector touches the near side of the diamond at exactly one
// station. Its opposite is one row short. A real open frontage is a control.
#include "FrameContacts.h"
#include "ContourEdit.h"
#include <iostream>
#include <stdexcept>

using namespace NewGenerator;

namespace {
void Frame(int width,int height,int offset,int angle,int reach)
{
    HeightField map(width,height);
    const int sum=width+height;
    const auto a=Direction[angle],b=Direction[(angle+1)%4],side=a-b;
    const auto local=[&](int i,int j){return Point{a.x*i+b.x*j,a.y*i+b.y*j};};
    auto at=Point{sum/2,sum/2}+local(offset,-offset);
    while (map.Contains(at-a-b)) at=at-a-b;
    if (map.Contains(at-a)) at=at-a;
    if (map.Contains(at-b)) at=at-b;
    if (!map.Contains(at) || map.Contains(at-a) || map.Contains(at-b)) throw std::logic_error("bad corner");
    std::set<Point> top;
    for (int i=-reach;i<=14;++i) for (int j=-reach;j<=14;++j) {
        auto p=at+local(i,j);
        if (map.Contains(p)) top.insert(p);
    }
    const auto initial=top.size();
    for (auto p:TangentFrameTips(map,[&](Point q){return top.contains(q);})) top.erase(p);
    std::vector<RegionSpan> spans;
    for (auto p:top) spans.push_back({p.y,p.x,p.x+1});
    const auto rings=OutlineRegionSpans(UnionRegionSpans(std::move(spans)),true);
    if (rings.size()!=1) throw std::runtime_error("split shelf");
    const auto arcs=ClipContourToMap(map,rings.front());
    CurveFootprints seams;
    ExposeBoundaryContacts(map,arcs,{}, {},seams);
    if (!reach && !seams.empty()) throw std::runtime_error("clearance reopens the tip");
    if (arcs.size()!=1 || arcs.front().closed!=(reach==0) || top.size()+(reach ? 0 : 3)!=initial ||
        (reach && !top.contains(at+side))) throw std::runtime_error("unpaired frame contact");
}
}

int main()
{
    int passed=0,missed=0;
    for (int width:{96,121}) for (int height:{92,111}) for (int offset:{-12,0,13})
        for (int angle=0;angle<4;++angle) for (int reach:{0,3,8}) {
            try {Frame(width,height,offset,angle,reach);++passed;}
            catch (const std::exception& e) {
                ++missed;
                std::cout<<"FAIL frame "<<width<<"x"<<height<<" offset "<<offset<<" turn "<<angle
                    <<" reach "<<reach<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"frame variants "<<passed<<" passed, "<<missed<<" failed\n";
    return missed!=0;
}
