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

// A per-sector allocation below one face may only be carried by a
// common fixed point. Also give each image an isolated legal support
// patch: their separate maxima must not receive the whole grant.
void SharedPool(int n,int quota,int offset,bool reserved)
{
    constexpr int w=106;
    HeightField map(w,w);
    const auto& a=map.symmetry={MapSymmetry::Transform::Rotate,n,2*w,{w,w}};
    const auto allowed=[&](Point p) {
        const auto d=p-a.center;
        return !reserved || std::max(std::abs(d.x),std::abs(d.y))>20;
    };
    const auto peaks=[&](Point p) {
        int d=w*w;
        for (int k=0;k<n;++k) {
            const auto q=p-a.Map({w+48,w+offset},k);
            d=std::min(d,q.x*q.x+q.y*q.y);
        }
        return -double(d);
    };
    FreeComposition::BandSurvey stats{true,0,quota};
    const auto bands=NoiseRegion({0,0,2*w,2*w}).Bands(map,11,stats,allowed,peaks,nullptr);
    if (reserved) {
        if (!bands.empty()) throw std::logic_error("occupied reserved centre");
        return;
    }
    if (bands.size()!=1 || bands[0].next || !Covers(bands[0].rims,a.center))
        throw std::logic_error("lost shared centre");
    const int area=RegionArea(map,MapInterior(map,bands[0].rims));
    if (area<MinimumConnectedRegionArea || area>quota+2*MinimumPlateauSection)
        throw std::logic_error("invalid size at the shared centre");
    if (map.HasFilledLevels()) throw std::logic_error("premature wet surface");
}

// Each narrow ridge has enough area but no square of native width,
// even above the compact-water threshold. Test both mirror axes
// and a half turn, with spare space or with a protected shoulder.
void ThinRidges(int side,int offset,int share,bool locked,bool mirror)
{
    constexpr int w=164;
    HeightField map(w,w);
    using T=MapSymmetry::Transform;
    const auto& a=map.symmetry={mirror ? (side%2 ? T::MirrorX : T::MirrorY) : T::Center,2,2*w,{w,w}};
    const auto u=Direction[side],v=Direction[(side+1)%4];
    const auto first=a.center+Point{44*u.x+offset*v.x,44*u.y+offset*v.y};
    const auto local=[&](Point p) {
        const auto d=p-(p.x*u.x+p.y*u.y>w*(u.x+u.y) ? first : a.Map(first,1));
        return Point{std::abs(d.x*u.x+d.y*u.y),std::abs(d.x*v.x+d.y*v.y)};
    };
    const auto room=[&](Point p) {
        const auto [s,t]=local(p);
        return s<=(locked ? 2 : 23) && t<=85;
    };
    const auto ridge=[&](Point p) {
        const auto [s,t]=local(p);
        return -double(s*100+t);
    };
    FreeComposition::BandSurvey stats{true,0,2*share};
    const auto bands=NoiseRegion({0,0,2*w,2*w}).Bands(map,117,stats,room,ridge,nullptr);
    if (locked) {
        if (!bands.empty()) throw std::logic_error("entered fixed shoulders");
        return;
    }
    if (bands.size()!=2 || bands[0].next!=1 || bands[1].next!=0)
        throw std::logic_error("lost matched stretches");
    for (const auto& band:bands) {
        auto spans=MapInterior(map,band.rims);
        const auto area=RegionArea(map,spans);
        if (area<share*9/10 || area>share+2*MinimumPlateauSection) throw std::logic_error("lost water area");
        for (auto row:spans) for (int x=row.first;x<row.past;++x)
            if (!room({x,row.y})) throw std::logic_error("left support");
    }
    if (map.HasFilledLevels()) throw std::logic_error("premature wet surface");
}
}

int main()
{
    int passed=0,failed=0;
    int shared=0,ridges=0;
    for (int n:{2,4,6,8}) for (int quota:{60,45*n,50*n-1})
        for (int offset:{-12,0,14}) for (bool held:{false,true}) {
            try { SharedPool(n,quota,offset,held); ++shared; }
            catch (const std::exception& e) {
                if (++failed<=6) std::cout<<"FAIL shared "<<n<<" "<<quota<<" "<<offset<<" "<<held<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"shared pools "<<shared<<" passed\n";
    for (int side=0;side<4;++side) for (int offset:{-8,0,10}) for (int share:{450,540,640})
        for (bool held:{false,true}) for (bool mirror:{true,false}) {
            try { ThinRidges(side,offset,share,held,mirror); ++ridges; }
            catch (const std::exception& e) {
                if (++failed<=6) std::cout<<"FAIL ridges "<<side<<" "<<offset<<" "<<share<<" "<<held<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"thin peaks "<<ridges<<" passed\n";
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
