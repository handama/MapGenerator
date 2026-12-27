// An open shelf can be large on the physical frame and still have
// no usable top in one rotation. Exercise the real band selector.
#include "HeightField.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
void Lip(int order,int side,int length,int offset,int depth,int limit,bool upper=false)
{
    HeightField map(92,92);
    using T=MapSymmetry::Transform;
    const MapSymmetry action{order==2 ? T::Center : T::Rotate,order,184,{92,92}};
    map.symmetry=action;
    const auto a=Direction[side],b=Direction[(side+1)%4];
    const auto inside=[&](Point p,int thickness,int half) {
        for (int k=0;k<order;++k) {
            const auto d=action.Map(p,k)-action.center;
            const int s=d.x*(a.x+b.x)+d.y*(a.y+b.y);
            const int t=d.x*(a.x-b.x)+d.y*(a.y-b.y);
            if (s>=92-thickness && std::abs(t-offset)<=half) return true;
        }
        return false;
    };
    const auto support=[&](Point p){return inside(p,limit,length+3);};
    const auto desired=[&](Point p){return inside(p,depth,length) ? 8. : -8.;};
    // Keep noise erosion out of the fixture: the positive strip alone
    // determines the requested contour, support determines movement.
    FreeComposition::BandSurvey stats{false,0,184*184};
    const auto bands=NoiseRegion({0,0,184,184}).Bands(map,938,stats,support,desired,nullptr,true,
        MinimumConnectedRegionArea,0.,upper);
    if (limit>=30 && bands.size()!=std::size_t(order)) throw std::runtime_error("lost exterior shelf");
    for (const auto& band:bands) {
        std::vector<RegionSpan> landing;
        const auto footprint=RegionInterior(band.rims,map.Extent());
        for (auto row:MapInterior(map,band.rims)) for (int x=row.first;x<row.past;++x) {
            const Point p{x,row.y};
            if (!support(p)) throw std::runtime_error("outside authorised shape");
            if (!upper && depth>=30 && !inside(p,depth,length+3)) throw std::runtime_error("moved a complete shelf");
            if (upper) {
                if (!map.InsideLocalSize(p,4) || !map.InsideLocalSize(p,8)) continue;
                bool supported=true;
                for (int j=-MinimumPlateauSection;j<=MinimumPlateauSection && supported;++j)
                    for (int i=-MinimumPlateauSection;i<=MinimumPlateauSection;++i)
                        if (!Covers(footprint,p+Point{i,j})) {supported=false;break;}
                if (supported) landing.push_back({p.y,x,x+1});
            } else if (map.InsideLocalSize(p,4) && map.InsideLocalSize(p,0)) landing.push_back({p.y,x,x+1});
        }
        if (limit>=30 && !RoomCentre(UnionRegionSpans(std::move(landing)),action.center,MinimumPlateauSection))
            throw std::runtime_error("no playable landing section");
    }
    if (map.HasFilledLevels()) throw std::runtime_error("premature surface");
}
}
int main()
{
    int ok=0,fail=0;
    for (int n:{2,4}) for (int side=0;side<4;++side) for (int length:{16,24})
        for (int offset:{-16,0,14}) for (int depth:{12,15,30}) for (bool locked:{false,true}) {
            try { Lip(n,side,length,offset,depth,locked ? depth : 36); ++ok; }
            catch (const std::exception& e) {
                if (++fail<=6) std::cout<<"FAIL shelf "<<n<<" "<<side<<" "<<depth<<" "<<locked<<" "<<e.what()<<'\n';
            }
        }
    int nested=0;
    for (int n:{2,4}) for (int side=0;side<4;++side) for (int length:{31,36})
        for (int offset:{-6,0,6}) for (int depth:{29,32,36}) {
            try { Lip(n,side,length,offset,depth,54,true); ++nested; }
            catch (const std::exception& e) {
                if (++fail<=6) std::cout<<"FAIL nested "<<n<<" "<<side<<" "<<length<<" "<<offset<<" "<<depth<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"nested frame landings "<<nested<<" passed\n";
    std::cout<<"playable frame landings "<<ok<<" passed, "<<fail<<" failed\n";
    return fail!=0;
}
