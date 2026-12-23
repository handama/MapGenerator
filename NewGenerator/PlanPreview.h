#pragma once

#include "MapCurves.h"
#include "RegionalPlan.h"
#include <fstream>
#include <sstream>

namespace NewGenerator
{
// Read-only view of the same confirmed curves and fixtures that will
// be handed to the solver. No native frame selection or map writes.
inline void SavePlanPreview(const std::filesystem::path& file,const MapCurves& curves,
    const RegionalPlan& drawing,const RampPlan& ramps,const PathBridges& spans,
    std::span<const WaterBridgePlacement> shallow,std::uint32_t seed,bool guidesOnly=false)
{
    const auto& domain=curves.terrain;
    const auto& map=domain.levels;
    const int w=map.Width(),h=map.Height();
    const double scale=1000./(2*w);
    const int height=int(2*h*scale);
    if (!file.parent_path().empty()) std::filesystem::create_directories(file.parent_path());
    std::ofstream out(file);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 1040 "<<height+124
        <<"' font-family='Microsoft YaHei, sans-serif' fill='#f5f9fd'>"
        <<"<rect width='100%' height='100%' fill='#142739'/>"
        <<"<text x='20' y='40' font-size='21'>"<<(map.symmetry.Enabled()?"自由构图":"区域规划")<<" · "<<drawing.composition.lands[drawing.composition.land]
        <<" / "<<drawing.composition.growths[drawing.composition.growth]<<" / "<<drawing.arrangement
        <<" / "<<drawing.composition.operations[drawing.composition.hydro]<<"</text>"
        <<"<text x='1020' y='40' text-anchor='end' font-size='18'>"<<map.symmetry.Name()<<" · "
        <<w<<" × "<<h<<" · "<<seed<<"</text><g transform='translate(20 64) scale("<<scale
        <<") translate("<<w<<' '<<-w<<") matrix(1 1 -1 1 0 0)'>";
    constexpr std::array colors{"#236a95","#abcfa0","#dfd7af","#dcb482","#c28566","#95583c"};
    std::array<std::ostringstream,colors.size()> bands;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        int begin=lo,prior=-1;
        for (int x=lo;x<=hi+1;++x) {
            const Point p{x,y};
            const int id=x>hi ? -1 : !domain.wet.empty() && domain.wet[map.Index(p)] ? 0 : std::clamp(1+map.Level(p)/4,1,5);
            if (prior==id) continue;
            if (prior>=0) bands[prior]<<"M"<<begin<<' '<<y<<"H"<<x<<"v1H"<<begin<<"Z";
            prior=id;
            begin=x;
        }
    }
    for (int i=0;i<int(colors.size());++i)
        out<<"<path fill='"<<colors[i]<<"' stroke='"<<colors[i]<<"' stroke-width='.28' d='"<<bands[i].str()<<"'/>";
    const auto line=[&](Point a,Point b,const char* color,double width) {
        out<<"<path stroke='"<<color<<"' stroke-width='"<<width<<"' d='M"<<a.x<<' '<<a.y<<"L"<<b.x<<' '<<b.y<<"'/>";
    };
    out<<"<path stroke='#684a40' stroke-width='1.25' d='";
    for (const auto& c : domain.relief) for (const auto& e : c.Edges()) {
        const auto a=e.Start(),b=e.End();
        out<<"M"<<a.x<<' '<<a.y<<"L"<<b.x<<' '<<b.y;
    }
    out<<"'/><g transform='translate(.5 .5)'>";
    for (const auto& r : ramps.ramps)
        line(r.origin+r.shape->upperLanding,r.origin+r.shape->lowerLanding,"#fff8e2",r.shape->lanes+1);
    for (const auto& j : domain.water.junctions)
        for (const auto& [edge,a,b,left,right] : j.seams)
            if (left && right && a!=b) line(edge.Start(),edge.End(),"#73ffff",3.);
    if (curves.paths) for (const auto& road : curves.paths->Sections()) {
        if (road.Profile().family!=CliffRules::Highway().family || road.Guide().empty()) continue;
        out<<"<polyline fill='none' stroke='#34495d' stroke-width='3' points='";
        for (auto p : road.Guide()) out<<p.x<<','<<p.y<<' ';
        out<<"'/>";
    }
    for (const auto& b : spans.spans)
        line(b.span.first,b.span.last,b.span.paved ? "#ff632c" : "#8b492c",3.5);
    for (const auto& b : shallow)
        line(b.banks[0].ports[0].cell,b.banks[1].ports[0].cell,"#ffe476",4.);
    out<<"</g></g>";
    int number=0;
    for (const auto& seat : drawing.seats) {
        const auto p=seat.slot.target;
        out<<"<g transform='translate("<<20+(p.x-p.y+w)*scale<<' '<<64+(p.x+p.y+1-w)*scale
            <<")'><circle r='16' fill='#142739' stroke='white' stroke-width='2'/>"
            <<"<text text-anchor='middle' y='6' font-size='18'>"<<++number<<"</text></g>";
    }
    out<<"<text x='20' y='"<<height+101<<"' font-size='17'>"
        <<(guidesOnly?"原始引导线　 编号为规划席位　 青色为瀑布　 尚未规划道路、坡口和桥梁":
            "编号为规划席位　 米白为坡口　 青色为瀑布　 橙色为公路桥　 棕色为木桥　 黄色为浅水桥")
        <<"</text></svg>";
    out.close();
}
}
