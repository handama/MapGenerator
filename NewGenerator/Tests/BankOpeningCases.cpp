// A wide bay may curl around a frame corner in only one of its images.
#include "BankLinks.h"
#include <iostream>
using namespace NewGenerator;
namespace {
// The same outside reach must protect a walk regardless of the number
// and enumeration order of islands well inside it. A real outlet stays
// open. A near island forbids removing its own water clearance.
void Islands(int axis,int width,int gap,int holes,bool reverse,bool connect,bool near)
{
    HeightField map(width,width);
    const auto a=Direction[axis],b=Direction[(axis+1)%4];
    const auto coords=[&](Point p) {
        const auto d=p-map.symmetry.center;
        return Point{d.x*(a.x+b.x)+d.y*(a.y+b.y),d.x*(a.x-b.x)+d.y*(a.y-b.y)};
    };
    std::vector<RegionSpan> rows;
    for (int y=1;y<map.Extent();++y) {
        const auto [first,last]=map.AxisRange(y);
        for (int x=first;x<=last;++x) {
            const auto [s,t]=coords({x,y});
            if (s< -20 || s>width-gap || std::abs(t)>32) continue;
            const bool dry=std::abs(s-(near ? width-gap-8 : 20))<=4 &&
                (holes==1 ? std::abs(t)<=4 : std::abs(std::abs(t)-14)<=4);
            if (!dry) rows.push_back({y,x,x+1});
        }
    }
    auto rims=OutlineRegionSpans(UnionRegionSpans(std::move(rows)),false);
    if (int(rims.size())!=holes+1) throw std::runtime_error("invalid island fixture");
    if (reverse) std::ranges::reverse(rims);
    std::vector<ContactPlanner::Face> faces{{rims,0}};
    std::vector<RegionSpan> held;
    PlanMainlandLandings(map,faces,held,{},connect);
    const auto& actual=faces.front().rims;
    if (actual.size()!=rims.size()) throw std::runtime_error("lost an island");
    bool moved=false;
    for (std::size_t i=0;i<rims.size();++i) {
        if (TwiceDirectedArea(rims[i].Edges())>0) {
            if (rims[i].Edges()!=actual[i].Edges()) throw std::runtime_error("moved an island");
            continue;
        }
        moved=rims[i].Edges()!=actual[i].Edges();
        if (connect && gap && !near) for (auto e:actual[i].Edges())
            if (!map.FitsInteriorShelf(e.Low(),0,0,ShoreClearance))
                throw std::runtime_error("closed a mainland walk");
    }
    if (moved!=(connect && gap && !near) || !Covers(actual,map.symmetry.center))
        throw std::runtime_error("changed the wrong bank");
}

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
    if (failed) return 1;
    passed=0;
    for (int axis=0;axis<4;++axis) for (int width:{100,152,200})
        for (int gap:{0,4,7}) for (int holes:{1,2}) for (bool reverse:{false,true})
        for (bool connect:{false,true}) for (bool near:{false,true}) {
            try { Islands(axis,width,gap,holes,reverse,connect,near);++passed; }
            catch (const std::exception& e) {
                if (++failed<=6) std::cerr<<axis<<" "<<width<<" "<<gap<<" "<<holes<<" "<<reverse<<" "
                    <<connect<<" "<<near<<" "<<e.what()<<"\n";
            }
        }
    std::cout<<"island banks "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
