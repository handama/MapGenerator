// Interleave open walls, paired cuts and shared closed valleys.
#include "HeightField.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
void MixedWalls(int n,int side,int gap,bool separate,int insert,bool high)
{
    HeightField map(90,90);
    map.symmetry={n==2 ? MapSymmetry::Transform::Center : MapSymmetry::Transform::Rotate,n,180,{90,90}};
    auto& action=map.symmetry;
    const auto box=[&](Point p,int radius) {
        std::vector<RegionSpan> spans;
        for (int y=p.y-radius;y<=p.y+radius;++y) spans.push_back({y,p.x-radius,p.x+radius+1});
        return OutlineRegionSpans(spans,!high).at(0);
    };
    const auto a=Direction[side],b=Direction[(side+1)%4];
    auto polar=[&](int r,int u){return action.center+Point{a.x*r+b.x*u,a.y*r+b.y*u};};
    action.fronts.push_back({{90,90},{90,90},0,4,0,true});
    const int count=separate ? n : 1;
    std::vector<Contour> walls;
    for (int i=0;i<count;++i) walls.push_back(box(action.Map(polar(separate ? 28 : 0,0),i),gap));
    for (int i=0;i<n;++i) {
        const int at=(insert+i)%(int(walls.size())+1);
        walls.insert(walls.begin()+at,box(action.Map(polar(49,40),i),gap));
    }
    // Enclosed summits can be left by a single connected river floor.
    RegisterValleyFronts(map,walls,separate && !high);
    if (int(action.fronts.size())!=count+1) throw std::runtime_error("wall consumed a face slot");
    for (int i=1;i<=count;++i) {
        const auto& f=action.fronts[i];
        if (f.next<1 || f.next>count || f.next!=1+i%count)
            throw std::runtime_error("wrong closed peer");
        if (f.hill!=high) throw std::runtime_error("inverted enclosed face");
        if (f.entrances!=(separate ? 1 : n)) throw std::runtime_error("wrong entrance count");
    }
}
}
int main()
{
    int ok=0,fail=0;
    for (int n:{2,4}) for (int k=0;k<4;++k) for (int gap:{5,8})
        for (bool separate:{false,true}) for (bool high:{false,true}) for (int i=0;i<=4;++i) {
            try {MixedWalls(n,k,gap,separate,i,high); ++ok;}
            catch (const std::exception& e) {
                if (++fail<=3) std::cout<<"FAIL "<<n<<" "<<k<<" "<<separate<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"closed valley peers "<<ok<<" passed, "<<fail<<" failed\n";
    return fail!=0;
}
