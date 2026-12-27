// An open shelf can be large on the physical frame and still have
// no usable top in one rotation. Exercise the real band selector.
#include "HeightField.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
void Lip(int order,int side,int length,int offset,int depth,int limit,bool upper=false,int sectors=0)
{
    HeightField map(92,92);
    using T=MapSymmetry::Transform;
    const MapSymmetry action{order==2 ? T::Center : T::Rotate,order,184,{92,92}};
    map.symmetry=action;
    std::vector<Contour> parent;
    if (sectors) {
        // The upper perimeter follows the true frame subgroup. The
        // lower plateau still has a different interior player action.
        map.symmetry={T::Rotate,sectors,184,{92,92}};
        map.symmetry.frameOrder=order;
        std::vector<RegionSpan> rows;
        for (int y=0;y<184;++y) rows.push_back({y,0,184});
        parent=OutlineRegionSpans(rows,true);
    }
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
    FreeComposition::BandSurvey stats{false,int(bool(sectors)),184*184};
    const auto bands=NoiseRegion({0,0,184,184}).Bands(map,938,stats,support,desired,sectors ? &parent : nullptr,true,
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
            } else if (map.InsideLocalSize(p,4) && map.InsideLocalSize(p,sectors ? 8 : 0))
                landing.push_back({p.y,x,x+1});
        }
        if (limit>=30 && !RoomCentre(UnionRegionSpans(std::move(landing)),action.center,MinimumPlateauSection))
            throw std::runtime_error("no playable landing section");
    }
    if (map.HasFilledLevels()) throw std::runtime_error("premature surface");
}

// Cut a recess from the low side of a broad shoulder. The identical
// physical mouth loses different numbers of rows on the four turns.
// A real valley or a clearing inside it must survive intact.
void Recess(int width,int offset,int half,int depth,bool held)
{
    HeightField map(width,width);
    const auto& a=map.symmetry={MapSymmetry::Transform::Rotate,4,2*width,{width,width}};
    const auto local=[&](Point p,int k) {
        const auto q=a.Map(p,k);
        return Point{width-q.x+q.y,q.x+q.y-2*width-offset};
    };
    const auto support=[&](Point p) {
        for (int k=0;k<4;++k) {
            const auto [s,t]=local(p,k);
            if (s<=43 && std::abs(t)<=41) return !(held && s==6 && t==0);
        }
        return false;
    };
    const auto field=[&](Point p) {
        for (int k=0;k<4;++k) {
            const auto [s,t]=local(p,k);
            if (s<=depth && std::abs(t)<=half) return -8.;
        }
        return 8.;
    };
    FreeComposition::BandSurvey stats{false,0,4*width*width};
    const auto bands=NoiseRegion({0,0,2*width,2*width}).Bands(map,938,stats,support,field,
        nullptr,true,258,0.);
    if (bands.size()!=4) throw std::runtime_error("lost a frame shoulder");
    for (int k=0;k<4;++k) {
        const Point witness=a.Map(Point{(3*width+offset-6)/2,(width+offset+6)/2},k);
        const bool covered=std::ranges::any_of(bands,[&](const auto& band){return Covers(band.rims,witness);});
        if (covered!=(depth<20 && !held)) throw std::runtime_error(covered ?
            "closed an established room" : "uneven projection of a free notch");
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
    int pockets=0;
    for (int width:{108,128,160}) for (int offset:{-12,0,16}) for (int half:{10,12,14})
        for (int depth:{12,28}) for (bool held:{false,true}) {
            try { Recess(width,offset,half,depth,held); ++pockets; }
            catch (const std::exception& e) {
                if (++fail<=6) std::cout<<"FAIL pocket "<<width<<" "<<offset<<" "<<half<<" "<<depth<<" "<<held<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"frame recesses "<<pockets<<" passed\n";
    int reduced=0;
    for (int sectors:{6,8}) for (int side=0;side<4;++side) for (int length:{21,27})
        for (int offset:{-11,0,10}) for (int depth:{12,15,18}) {
            try { Lip(sectors==6 ? 2 : 4,side,length,offset,depth,39,false,sectors); ++reduced; }
            catch (const std::exception& e) {
                if (++fail<=6) std::cout<<"FAIL subgroup "<<sectors<<" "<<side<<" "<<depth<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"reduced perimeter landings "<<reduced<<" passed\n";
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
