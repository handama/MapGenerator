// Every proposed ramp may be usable separately while its family
// cannot be assigned together. Compare a single stepped rim, a stack,
// a shared terrace, and distinct ridges competing for the same width.
#include "RampPlan.h"
#include "ContourEdit.h"
#include "PassageOrder.h"
#include "TerrainRules/WalkConnectivity.h"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
enum class Form { Single, Nested, Terrace, Separate, Fork, Twins, TwinStacks, SharedRidge, Satellite, Collar, OffsetShelf, Staggered };
struct Model {const char* name; Form form; bool challenge=false;};
const Model models[]={
    {"single",Form::Single},{"nested",Form::Nested},{"separate",Form::Separate},
    {"terrace",Form::Terrace,true},{"fork",Form::Fork,true},{"twins",Form::Twins,true},
    {"twin-stacks",Form::TwinStacks,true},{"shared-ridge",Form::SharedRidge,true},
    {"satellite",Form::Satellite,true},
    {"collar",Form::Collar,true},{"offset-shelf",Form::OffsetShelf,true},
    {"staggered",Form::Staggered,true}
};

// A stepped shoulder taken from a four-lobed access survey.
// Change the depth of all four lips, preserving their ordered wings.
Contour Shoulder(Point center,int extension) {
    const Point first=center+Point{-2,-18-extension};
    auto p=first;
    std::vector<RimEdge> edges;
    for (int k=0;k<4;++k) {
        const auto line=[&](int d,int steps) {
            auto v=Direction[(k+d+1)%4];
            const Point next{p.x+v.x*steps,p.y+v.y*steps};
            const auto leg=ProjectGuideEnds({},p,next);
            edges.insert(edges.end(),leg.begin(),leg.end());
            p=next;
        };
        line(0,6);line(1,3+extension);line(0,1);line(1,2);
        line(0,2);line(1,1);line(0,1);line(3,1);
        line(0,6);line(1,6);line(2,1);line(1,1);
        line(0,1);line(1,2);line(0,2);line(1,1);
        line(0,1);line(1,1);line(0,2+extension);
    }
    if (p!=first) throw std::logic_error("open shoulder");
    return {0,true,edges};
}
Contour Plateau(Point p,int r) {
    std::vector<RegionSpan> rows;
    for (int dy=-r;dy<=r;++dy) {
        const int w=std::min(r,r+r/2-std::abs(dy));
        rows.push_back({p.y+dy,p.x-w,p.x+w+1});
    }
    return OutlineRegionSpans(rows,true).at(0);
}

void Check(const CliffRules& rules,Form form,int extension,int rate,bool trail)
{
    constexpr Point center{172,172};
    HeightField map(172,172);
    using T=MapSymmetry::Transform;
    const bool shared=form==Form::Terrace;
    const bool separate=form==Form::Separate || form==Form::Fork || form==Form::Collar || form==Form::OffsetShelf;
    const bool twins=form==Form::Twins || form==Form::TwinStacks || form==Form::SharedRidge || form==Form::Satellite;
    const int count=twins ? 2 : 4;
    const MapSymmetry sectors{twins ? T::Center : T::Rotate,count,344,center};
    if (!separate) map.symmetry=sectors;
    if (form==Form::Nested) map.symmetry.order=8;
    std::vector<RegionGuide> levels{{0,0,{}}};
    const auto add=[&](Point p,Contour rim,std::size_t parent,int period,int peer) {
        const auto id=levels.size();
        levels.push_back({parent,4,{std::move(rim)}});
        if (!separate) {
            int low=0;
            for (auto n=parent;n;n=levels[n].parent) low+=4;
            auto& f=map.symmetry.fronts.emplace_back(MapSymmetry::Front{p,p,peer,low,0,true});
            f.accessOrder=period;
            if (parent) f.enclosing=int(parent-1);
        }
        return id;
    };
    if (form==Form::Collar || form==Form::OffsetShelf) {
        // A narrow annulus competes for both the exit and the summit.
        // An off-centre summit leaves a single broad shoulder instead.
        const bool shifted=form==Form::OffsetShelf;
        auto shelf=add(center,Plateau(center,shifted?32:25),0,1,0);
        const auto p=center+Point{shifted?10:0,0};
        add(p,Plateau(p,16+extension),shelf,1,0);
    } else if (form==Form::Staggered) {
        // Opposite summits share one floor, but their actual contacts
        // drift tangentially on alternating arms of the four-way orbit.
        auto base=add(center,Plateau(center,79),0,4,0);
        for (int k=0;k<4;++k) {
            auto p=sectors.Map(center+Point{k%2?14:-14,-49},k);
            add(p,Shoulder(p,extension),base,4,1+(k+1)%4);
        }
    } else if (form==Form::Single) add(center,Shoulder(center,extension),0,4,0);
    else if (form==Form::TwinStacks) {
        // Independent lower approaches. Each must also serve its own summit.
        for (int k=0;k<2;++k) {
            const auto p=sectors.Map(center+Point{0,-56},k);
            auto base=add(p,Plateau(p,36),0,2,2*(1-k));
            add(p,Shoulder(p,extension),base,2,2*(1-k)+1);
        }
    } else if (form==Form::SharedRidge || form==Form::Satellite) {
        // Paired branches on one shelf. An optional third, self-mapped
        // summit competes for the same low approach between them.
        auto base=add(center,Plateau(center,76),0,2,0);
        for (int k=0;k<2;++k) {
            auto p=sectors.Map(center+Point{0,-45},k);
            add(p,Shoulder(p,extension),base,2,2-k);
        }
        if (form==Form::Satellite) add(center,Plateau(center,12),base,2,3);
    } else if (form==Form::Nested) {
        auto ledge=add(center,Plateau(center,45),0,4,0);
        auto middle=add(center,Shoulder(center,extension),ledge,4,1);
        add(center,Plateau(center,6),middle,1,2);
    } else {
        const std::size_t common=shared ? add(center,Plateau(center,76),0,4,0) : 0;
        for (int k=0;k<count;++k) {
            auto p=sectors.Map(center+Point{0,-54},k);
            if (separate) p.x+=k*3;
            const auto parent=form==Form::Fork && k<2 ?
                add(p,Plateau(p,32),0,1,0) : common;
            add(p,Shoulder(p,extension),parent,count,int(common)+(k+1)%count);
        }
    }

    auto rims=DescribeRegionLevels(levels,map);
    const CurveRegionValues wet;
    const auto plan=PlanRamps(map,rims,rules,rate,74,6829,{},wet,{},trail);
    if (plan.accessTargets.size()!=levels.size()-1) throw std::logic_error("lost a required floor");
    const std::vector<RampPlacement> active(plan.ramps.begin(),plan.ramps.end());
    LocalWalkGraph graph(map,wet,active);
    for (const auto& link:plan.accessTargets) {
        if (graph.Distance(std::array{link.upper},std::array{link.lower})<0)
            throw std::logic_error("unserved transition "+std::to_string(link.contour));
    }
    int connectors=0,broad=0;
    for (auto& r:plan.ramps) {
        connectors+=r.shape->lanes>10;
        broad+=RampWidth(r)>VeryWideRampWidth;
    }
    if (connectors>1 || broad>MaximumVeryWideRamps) throw std::logic_error("exceeded global width");
    if (!separate && !PassageOrder::Ramps(map.symmetry,rims,map.symmetry.Fronts(rims),plan.ramps))
        throw std::logic_error("incomplete orbit");
    if (map.HasFilledLevels()) throw std::logic_error("unexpected fill");
}
}
int wmain(int argc,wchar_t** argv)
{
    if (argc<3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    const std::wstring_view mode=argc>3 ? argv[3] : L"all";
    int failed=0;
    for (const auto& m:models) {
        if (mode!=L"all" && (mode==L"challenge")!=m.challenge) continue;
        int passed=0,total=0;
        for (int extension:{-1,0,2}) for (int rate:{61,91}) for (bool trail:{false,true}) {
            ++total;
            try { Check(rules,m.form,extension,rate,trail); ++passed; }
            catch(const std::exception& e) {
                std::cerr<<m.name<<" "<<extension<<" "<<rate<<" "<<trail<<" "<<e.what()<<std::endl;
                ++failed;
            }
        }
        std::cout<<m.name<<" "<<passed<<" / "<<total<<std::endl;
    }
    return failed ? 1 : 0;
}
