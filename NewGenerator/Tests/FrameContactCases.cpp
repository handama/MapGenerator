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

// The hidden skirt of a shelf can connect two lobes for the outline
// while leaving a gap exactly at the edge of the playable diamond.
void Skirt(int turn,int offset,int length,int condition,bool paired)
{
    HeightField map(120,104);
    if (paired) {
        map.symmetry.transform=MapSymmetry::Transform::Center;
        map.symmetry.order=2;
    }
    const auto a=Direction[turn],b=Direction[(turn+1)%4],t=a-b;
    auto center=map.symmetry.center+Point{t.x*offset,t.y*offset};
    const auto live=[&](Point p) {return map.InsideLocalSize(p,4);};
    while (live(center-a-b)) center=center-a-b;
    if (live(center-a)) center=center-a;
    if (!live(center) || live(center-a) || live(center-b)) throw std::logic_error("skirt frame");
    std::set<Point> high,blocked,required;
    const auto image=[&](std::set<Point>& cells,Point p) {
        cells.insert(p);
        if (paired) cells.insert(map.symmetry.Map(p));
    };
    for (int j=-length-9;j<=length+9;++j) {
        const auto q=center+Point{t.x*j,t.y*j};
        const bool mouth=std::abs(j)<=length;
        if (condition!=1 || !mouth) {
            image(high,q-a-b);
            image(high,q-b);
        }
        for (int k=0;k<MinimumPlateauSection+2;++k) {
            const auto p=q+Point{(a.x+b.x)*(k/2),(a.y+b.y)*(k/2)}+(k%2 ? a : Point{});
            if (!mouth || (condition==2 && k<2)) image(high,p);
            if (mouth && k<MinimumPlateauSection) image(required,p);
        }
    }
    if (condition==3) blocked.insert(paired ? map.symmetry.Map(center+a) : center+a);
    const auto added=PlayableFrameSkirts(map,[&](Point p){return high.contains(p);},
        [&](Point p){return map.Contains(p) && !blocked.contains(p);});
    const std::set<Point> actual(added.begin(),added.end());
    if (condition ? !actual.empty() : actual!=required)
        throw std::runtime_error("skirt gap, forbidden growth or unmatched image");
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
    int skirts=0,wrong=0;
    for (int angle=0;angle<4;++angle) for (int offset:{-11,0,13}) for (int width:{1,4,9})
        for (int condition=0;condition<4;++condition) for (bool paired:{false,true}) {
            try {Skirt(angle,offset,width,condition,paired);++skirts;}
            catch (const std::exception& e) {
                if (++wrong<=4) std::cout<<"FAIL skirt "<<angle<<" "<<offset<<" "<<width
                    <<" "<<condition<<" "<<paired<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"skirt variants "<<skirts<<" passed, "<<wrong<<" failed\n";
    return missed!=0 || wrong!=0;
}
