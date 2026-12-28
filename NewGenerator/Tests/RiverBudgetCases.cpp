// Exercise the continuous allocation, then test actual discrete unions.
// Lengths and width classes interact. A uniform reach alone cannot
// distinguish a common scale from an underfunded narrow section.
#include "RiverCourse.cpp"
#include <iostream>
#include <string>
using namespace NewGenerator;

namespace {
void Check(bool value,const char* why)
{
    if (!value) throw std::logic_error(why);
}
struct Record {
    int hits=0,total=0;
    void Add(bool ok) {++total;hits+=ok;}
    void Report(const char* name) const {
        std::cout<<name<<" "<<hits<<"/"<<total<<'\n';
    }
};

void Measure(Record& same,Record& narrow,Record& clipped)
{
    // Inputs range from a single floor width to alternating arms
    // and successive tiers of saturation. Compute target integrals
    // independently from the length of every physical segment.
    const std::vector<std::vector<int>> profiles{
        {7,7,7,7,7}, {4,4,4,10,10}, {12,6,4,6,12},
        {4,13,4,13,4,13,4}, {15,10,8,7,6,5,4},
        {9,4,4,4,9,12,11,16,11}, {6,4,5,7,4,12,4,6}
    };
    for (const auto& widths:profiles) for (int spacing:{0,1,2,3}) {
        std::vector<GuidePosition> walk{{0,0},{1,0}};
        std::vector<GuideSection> bars{{{},{},31}};
        const auto add=[&](int w) {bars.push_back({{},{},w});};
        add(widths.front());
        double length=0,measured=0;
        for (std::size_t i=1;i<widths.size();++i) {
            const double dx=spacing==1 ? double(i) : spacing==2 ? double(widths.size()-i) : 1.;
            const double dy=spacing==3 ? double((i%2) ? 3 : -2) : 0.;
            walk.push_back(walk.back()+GuidePosition{dx,dy});
            add(widths[i]);
            length+=std::hypot(dx,dy);
            measured+=std::hypot(dx,dy)*(widths[i-1]+widths[i])/2;
        }
        walk.push_back(walk.back()+GuidePosition{3.,0.});
        add(37);
        for (const int area:{int(3*length),int(std::ceil(4*length)),int(4.5*length),int(5.5*length),
                int(6.5*length),int(8*length),int(13*length)}) {
            const double ratio=ReachScale(bars,walk,area,true);
            Check(std::abs(ReachScale(bars,walk,area,false)-area/measured)<1.e-8,"density target rescaled");
            const auto breadth=[&](int i){return std::max(4.,widths[i]*ratio);};
            double result=0;
            for (int i=1;i<int(widths.size());++i) {
                const auto diff=walk[i+1]-walk[i];
                result+=(breadth(i-1)+breadth(i))*std::hypot(diff.x,diff.y)/2.;
            }
            auto& score=area<4*length ? clipped :
                area*(*std::ranges::min_element(widths))<4*measured ? narrow : same;
            score.Add(std::isfinite(ratio) && ratio>=0 && std::abs(result-std::max(double(area),4*length))<1.e-6);
        }
    }
}

// A pair of perimeter inlets, one common station and a downstream
// bend. The control points and the allocation precede bank shaping.
void Forks(Record& fit,Record& refused)
{
    HeightField map(200,200);
    map.symmetry={MapSymmetry::Transform::Center,2,400,{200,200}};
    struct Drawing {
        Point junction,lower,upper;
        ValleyProfile main=ValleyProfile::Outlet,arm=ValleyProfile::Headwater;
    };
    const Drawing examples[]={
        {{198,180},{204,243},{146,141}},
        {{183,198},{223,285},{151,131}},
        {{215,184},{231,277},{148,174}},
        {{209,220},{186,269},{160,126}},
        {{174,173},{181,291},{139,152}},
        {{196,224},{243,284},{150,202}},
        {{183,163},{163,288},{144,120},ValleyProfile::Estuary,ValleyProfile::Headwater},
        {{199,210},{193,269},{126,193},ValleyProfile::CentralPool,ValleyProfile::UpperPool},
        {{179,216},{247,251},{147,161},ValleyProfile::Outlet,ValleyProfile::Headwater},
        {{212,183},{190,249},{132,149},ValleyProfile::Estuary,ValleyProfile::Headwater},
        {{215,233},{218,285},{123,160},ValleyProfile::CentralPool,ValleyProfile::UpperPool},
        {{196,155},{243,304},{101,149},ValleyProfile::Outlet,ValleyProfile::Headwater},
        {{180,182},{218,234},{136,181},ValleyProfile::Reversible,ValleyProfile::Headwater},
        {{202,192},{156,284},{151,123},ValleyProfile::Reversible,ValleyProfile::Headwater}
    };
    int index=0;
    for (const auto& x:examples) {
        RiverMargins margins;
        const std::array trunkVia{x.junction,x.lower};
        const std::array armVia{x.upper};
        const auto main=PlanRiverReach(map,6,823266314,{291,92},{215,385},trunkVia,
            2164,x.main,RiverDestination::ThroughJunction,&margins.trunk);
        const auto arm=PlanRiverReach(map,6,739005966,{93,108},x.junction,armVia,
            829,x.arm,RiverDestination::Basin,&margins.arm);
        Check(!main.course.empty() && !arm.course.empty(),"missing reach");
        std::string issue;
        auto joined=JoinTributary(map,main,arm,6,3413,TributarySource::MapEdge,&issue,&margins);
        const int area=joined ? RegionArea(map,MapInterior(map,joined->rims)) : 0;
        std::cout<<"fork "<<index++<<" area "<<area<<" "<<issue<<'\n';
        if (!joined) {fit.Add(false);continue;}
        const auto rows=MapInterior(map,joined->rims);
        // Compare with the input ribbons. Protect every non-optional
        // row, every station and the entire clipped perimeter.
        const auto core=[&](const WaterBody& body,const auto& variation) {
            int preserved=0;
            for (auto row:MapInterior(map,body.rims)) for (int col=row.first;col<row.past;++col) {
                const Point p{col,row.y};
                if (Covers(variation,p) && map.InsideLocalSize(p,0)) continue;
                Check(Covers(rows,p),"surveyed river footprint was narrowed");
                ++preserved;
            }
            return preserved;
        };
        const int permanent=core(main,margins.trunk);
        core(arm,margins.arm);
        Check(std::ranges::all_of(main.course,[&](Point p){return Covers(rows,p);}),"lost trunk station");
        Check(!JoinTributary(map,main,arm,6,permanent-1,TributarySource::MapEdge,&issue,&margins) &&
            issue.starts_with("area "),"spent the mandatory section");
        const auto covered=[&](Point p){return Covers(rows,p);};
        fit.Add(area<=3413 && area>2600 && joined->openMouths.size()==3 &&
            joined->course==main.course && joined->tributaries.size()==1 && joined->tributaries.front()==arm.course &&
            std::ranges::all_of(arm.course,covered) && RegionComponents(rows).size()==1);
        // With no permission to adjust either bank, even one cell counts.
        refused.Add(!JoinTributary(map,main,arm,6,area-1,TributarySource::MapEdge,&issue) &&
            issue.starts_with("area "));
    }
}
}

int main()
{
    Record same,narrow,clipped,fit,refused;
    Measure(same,narrow,clipped);
    Forks(fit,refused);
    same.Report("unclamped");
    narrow.Report("mixed");
    clipped.Report("below minimum");
    fit.Report("joined");
    refused.Report("overruns");
    for (auto r:{same,narrow,clipped,fit,refused}) if (!r.total || r.hits!=r.total) return 1;
    return 0;
}
