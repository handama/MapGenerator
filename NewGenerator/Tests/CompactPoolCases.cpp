// Real water contour survey with minimum-area obligations on each image.
#include "HeightField.cpp"
#include <iostream>

using namespace NewGenerator;

namespace {
void Pools(int n,int share,int side,int offset,int room)
{
    HeightField map(94,94);
    using T=MapSymmetry::Transform;
    const MapSymmetry action{n==2 ? T::Center : T::Rotate,n,188,{94,94}};
    map.symmetry=action;
    const auto a=Direction[side],b=Direction[(side+1)%4];
    const auto focus=action.center+Point{39*a.x+offset*b.x,39*a.y+offset*b.y};
    const auto distance=[&](Point p) {
        int best=map.Extent();
        for (int k=0;k<n;++k) {
            auto d=p-action.Map(focus,k);
            best=std::min(best,std::max(std::abs(d.x),std::abs(d.y)));
        }
        return best;
    };
    const auto allowed=[&](Point p){return distance(p)<=room;};
    FreeComposition::BandSurvey stats{true,0,share*n};
    const auto bands=NoiseRegion({0,0,188,188}).Bands(map,1729,stats,allowed,
        [&](Point p){return 10.-distance(p);},nullptr);
    if (room<=2) {
        if (!bands.empty()) throw std::runtime_error("cut reserved ground");
        return;
    }
    if (int(bands.size())!=n) throw std::runtime_error("lost pool group");
    int total=0;
    std::set<int> seen;
    for (int i=0;i<n;++i) {
        const auto& pool=bands[i];
        if (!seen.insert(pool.next).second) throw std::runtime_error("nonbijective pools");
        auto spans=MapInterior(map,pool.rims);
        if (RegionArea(map,spans)<MinimumConnectedRegionArea) throw std::runtime_error("below minimum");
        for (auto row:spans) for (int x=row.first;x<row.past;++x) {
            if (!allowed({x,row.y})) throw std::runtime_error("outside water domain");
            ++total;
        }
    }
    if (total>n*(share+MinimumPlateauSection*2)) throw std::runtime_error("excess basin area");
    if (map.HasFilledLevels()) throw std::runtime_error("premature fill");
}
}

int main()
{
    int passed=0,failed=0;
    for (int n:{2,4,8}) for (int share:{50,51,56,60,64,72,80,104})
        for (int side=0;side<4;++side) for (int offset:{-6,0,9}) for (int room:{2,11}) {
            try { Pools(n,share,side,offset,room); ++passed; }
            catch (const std::exception& e) {
                if (++failed<=6) std::cout<<"FAIL "<<n<<" "<<share<<" "<<side<<" "<<offset<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"compact pools "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
