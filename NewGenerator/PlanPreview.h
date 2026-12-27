#pragma once

#include "MapCurves.h"
#include "MapObjects.h"
#include "RegionalPlan.h"
#include "TerrainSvg.h"
#include <fstream>
#include <sstream>

namespace NewGenerator
{
// Read-only view of the same confirmed curves and fixtures that will
// be handed to the solver. No native frame selection or map writes.
inline auto MakePlanPreview(const std::filesystem::path& file,const MapCurves& curves,
    const RegionalPlan& drawing,const RampPlan& ramps,const PathBridges& spans,
    std::span<const WaterBridgePlacement> shallow,std::uint32_t seed,bool guidesOnly=false,const GameplayLayout* layout=nullptr)
{
    const auto& domain=curves.terrain;
    const auto& map=domain.levels;
    const int w=map.Width(),h=map.Height();
    const double scale=1000./(2*w);
    const int height=int(2*h*scale);
    if (!file.parent_path().empty()) std::filesystem::create_directories(file.parent_path());
    std::ostringstream out;
    out<<"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 1040 "<<height+124
        <<"' font-family='Microsoft YaHei, sans-serif' fill='#f5f9fd'>"
        <<"<rect width='100%' height='100%' fill='#142739'/>"
        <<"<text x='20' y='40' font-size='21'>"<<(map.symmetry.Enabled()?"自由构图":"区域规划")<<" · "<<drawing.composition.lands[drawing.composition.land]
        <<" / "<<drawing.composition.growths[drawing.composition.growth]
        <<(drawing.arrangement.empty() ? "" : " / ")<<drawing.arrangement
        <<" / "<<drawing.composition.operations[drawing.composition.hydro]<<"</text>"
        <<"<text x='1020' y='40' text-anchor='end' font-size='18'>"<<map.symmetry.Name()<<" · "
        <<w<<" × "<<h<<" · "<<seed<<"</text><g transform='translate(20 64) scale("<<scale
        <<") translate("<<w<<' '<<-w<<") matrix(1 1 -1 1 0 0)'>";
    constexpr auto& colors=TerrainPreviewPalette;
    std::array<std::ostringstream,colors.size()> bands;
    std::vector<bool> sampled(domain.water.regions.size()+1);
    std::ostringstream waterLevels;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        int begin=lo,prior=-1;
        for (int x=lo;x<=hi+1;++x) {
            const Point p{x,y};
            const int owner=x>hi || domain.wet.empty() ? 0 : domain.wet[map.Index(p)];
            const int id=x>hi ? -1 : owner ? 0 : std::clamp(1+map.Level(p)/4,1,5);
            // The six legacy bands do not distinguish a perched lake
            // from sea level. A single witness per raised body fixes the
            // absolute datum without duplicating a shoreline or a grid.
            if (owner && !sampled.at(owner)) {
                sampled[owner]=true;
                const int z=domain.water.regions[owner-1].level;
                if (z) waterLevels<<x<<' '<<y<<' '<<z/4<<' ';
            }
            if (prior==id) continue;
            if (prior>=0) bands[prior]<<"M"<<begin<<' '<<y<<"H"<<x<<"v1H"<<begin<<"Z";
            prior=id;
            begin=x;
        }
    }
    for (int i=0;i<int(colors.size());++i)
        out<<"<path fill='"<<colors[i]<<"' stroke='"<<colors[i]<<"' stroke-width='.28' d='"<<bands[i].str()<<"'/>";
    if (!waterLevels.view().empty())
        out<<"<metadata data-water-levels='"<<waterLevels.str()<<"'/>";
    const auto line=[&](Point a,Point b,const char* color,double width) {
        out<<"<path stroke='"<<color<<"' stroke-width='"<<width<<"' d='M"<<a.x<<' '<<a.y<<"L"<<b.x<<' '<<b.y<<"'/>";
    };
    out<<"<path stroke='#684a40' stroke-width='1.25' d='";
    for (const auto& c : domain.relief) for (const auto& e : c.Edges()) {
        const auto a=e.Start(),b=e.End();
        out<<"M"<<a.x<<' '<<a.y<<"L"<<b.x<<' '<<b.y;
    }
    out<<"'/><g transform='translate(.5 .5)'>";
    static constexpr const char *ramp="#fff8e2", *falls=TerrainDropColor, *highway="#ff632c",
        *wood="#8b492c", *shallowBridge="#ffe476";
    for (const auto& r : ramps.ramps) {
        if (r.shape->course==RampShape::Course::Standard) {
            line(r.origin+r.shape->upperLanding,r.origin+r.shape->lowerLanding,ramp,r.shape->lanes+1);
            continue;
        }
        // A winding grade is a band of actual treads, not a large
        // stroke through the two landing points.
        out<<"<path data-ramp='course' fill='"<<ramp<<"' transform='translate(-.5 -.5)' d='";
        for (const auto& f:r.shape->frames) {
            const auto p=r.origin+f.offset;
            out<<"M"<<p.x<<' '<<p.y<<"h1v1h-1Z";
        }
        out<<"'/>";
    }
    // The guides preview may still have unbound drops. Both stages
    // must expose the same directed water-to-water edges on reimport.
    for (const auto& [edge,a,b,left,right] : domain.water.BoundarySeams())
        if (left && right && a!=b) line(edge.Start(),edge.End(),falls,3.);
    // A guide ends outside the fixed footprint. Continue through each
    // actual mouth to the common node, including the short arm of a
    // trail/highway junction. Never infer links from nearby endpoints.
    if (curves.paths) for (bool major : {false,true}) for (const auto& road : curves.paths->Sections()) {
        const auto& profile=road.Profile();
        if ((profile.family==CliffRules::Highway().family)!=major) continue;
        std::vector<Point> linePoints;
        const auto append=[&](Point p) {
            if (linePoints.empty() || linePoints.back()!=p) linePoints.push_back(p);
        };
        const auto arm=[&](const PathEnd& end,bool entering) {
            const auto* node=end.fixed;
            if (!node) return;
            // Spans have their own visible deck, drawn over the approach.
            const auto center=end.Origin()+node->Anchor();
            if (entering && !node->IsSpan()) append(center);
            append(end.terminal);
            if (!entering && !node->IsSpan()) append(center);
        };
        arm(road.Ends()[0],true);
        for (auto p : road.Guide()) append(p);
        arm(road.Ends()[1],false);
        if (road.Closed() && !linePoints.empty()) append(linePoints.front());
        if (linePoints.size()<2) continue;
        out<<"<polyline data-section='"<<road.Id()<<"' data-road='"<<profile.name
           <<"' fill='none' stroke='"<<(major ? "#34495d" : "#936039")
           <<"' stroke-width='"<<(major ? "3" : "1.15")<<"' stroke-linejoin='round' stroke-linecap='round' points='";
        for (auto p : linePoints) out<<p.x<<','<<p.y<<' ';
        out<<"'/>";
    }
    for (const auto& b : spans.spans)
        line(b.span.first,b.span.last,b.span.paved ? highway : wood,3.5);
    for (const auto& b : shallow)
        line(b.banks[0].ports[0].cell,b.banks[1].ports[0].cell,shallowBridge,4.);
    out<<"</g></g>";
    if (layout) {
        out<<"<g transform='translate(20 64) scale("<<scale<<")' stroke-width='.7'>";
        for (const auto* group:{&layout->ore,&layout->tech}) for (const auto& item:*group) {
            const auto color=!item.building.empty() ? "#fa8765" : item.gems ? "#cb78ef" : "#f3ca38";
            out<<"<g fill='"<<color<<"' stroke='#203445'><title>"<<item.id<<"</title>";
            if (item.exact) {
                const auto [x,y]=item.sites.front();
                out<<"<circle cx='"<<x-y+w<<"' cy='"<<x+y-w-.5<<"' r='3'/>";
            } else out<<"<path d='"<<item.path<<"' fill-rule='evenodd' fill-opacity='.65'/>";
            out<<"</g>";
        }
        out<<"</g>";
    }
    out<<"<g transform='translate(20 "<<height+94<<")' font-size='18'>";
    const auto key=[&](int x,const char* color,const char* label) {
        out<<"<rect x='"<<x<<"' y='-9' width='24' height='18' rx='3' fill='"<<color
            <<"' stroke='white' stroke-opacity='.35'/><text x='"<<x+34<<"' y='7'>"<<label<<"</text>";
    };
    if (guidesOnly) {
        key(215,falls,"瀑布");
        out<<"<text x='360' y='7'>原始引导线　尚未规划道路、坡口和桥梁</text>";
    } else {
        key(215,ramp,"坡口");
        key(355,falls,"瀑布");
        key(495,highway,"公路桥");
        key(655,wood,"木桥");
        key(795,shallowBridge,"浅水桥");
    }
    out<<"</g>";
    auto save=[file,w,scale,height,background=std::move(out).str()](std::span<const Point> points,bool actual) {
        std::ofstream svg(file);
        svg.exceptions(std::ios::failbit|std::ios::badbit);
        svg<<background;
        int number=0;
        for (const auto p : points) {
            svg<<"<g transform='translate("<<20+(p.x-p.y+w)*scale<<' '<<64+(p.x+p.y+1-w)*scale
                <<")'><circle r='16' fill='#142739' stroke='white' stroke-width='2'/>"
                <<"<text text-anchor='middle' y='6' font-size='18'>"<<++number<<"</text></g>";
        }
        svg<<"<text x='20' y='"<<height+101<<"' font-size='18'>"
            <<(actual?"编号为实际出生点":"编号为规划席位")<<"</text></svg>";
        svg.close();
    };
    std::vector<Point> planned;
    for (const auto& seat : drawing.seats) planned.push_back(seat.slot.target);
    save(planned,false);
    return [save=std::move(save)](const MapObjects& scenario) {
        std::vector<Point> actual;
        for (const auto& start : scenario.starts) actual.push_back(start.at);
        save(actual,true);
    };
}
}
