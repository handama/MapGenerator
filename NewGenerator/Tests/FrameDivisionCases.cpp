// Directed corners on the physical frame. Compare open, partial
// slides against the order of an independent pair of rim stations.
// Check the role of two closed tangencies in the full arrangement.
#include "CurveArrangement.h"
#include "ContourEdit.h"
#include "TerrainRules/BoundaryWindows.h"

#include <algorithm>
#include <iostream>
#include <stdexcept>

namespace NewGenerator {
namespace {
struct Corner {
    Point base;
    int sx,sy;
    Point At(int u,int v) const { return base+Point{u*sx,v*sy}; }
    Point Cell(int u,int v) const { return At(u,v)+Point{sx<0 ? -1 : 0,sy<0 ? -1 : 0}; }
};

void Slides(const HeightField& map,const Corner& corner,int width,bool reverse)
{
    const auto tip=[&](int step){return corner.At(step,width-step);};
    const auto joint=corner.At(-3,-4);
    const auto arc=[&](Point p,Point q) {
        return reverse ? ProjectGuideEnds({},q,p) : ProjectGuideEnds({},p,q);
    };
    const auto old=arc(tip(0),joint);
    RetainedArc kept;
    kept.edges=arc(joint,tip(width));
    for (int shift=-3;shift<=width+3;++shift) if (shift!=width) {
        const auto next=arc(tip(shift),joint);
        const auto occupied=[&](Point p){return kept.Touches(p);};
        if (bool(SweptArcSides(map,old,next,occupied))!=(shift<width))
            throw std::logic_error("partial slide lost the opposite station");
        // Both ends may move past either old position together.
        auto together=arc(tip(shift),tip(width+shift));
        if (!SweptArcSides(map,arc(tip(0),tip(width)),together))
            throw std::logic_error("blocked a joint translation "+std::to_string(width)+" shift "+std::to_string(shift)+
                    " at "+std::to_string(tip(0).x)+","+std::to_string(tip(0).y));
    }
}

bool Division(const HeightField& map,const Corner& corner,int w,bool shore,int fill,int retreat)
{
    std::vector<Contour> guides;
    const auto add=[&](int u,int v,int width,int height,bool notch) {
        std::vector<RegionSpan> spans;
        for (int y=v;y<v+height;++y) {
            int end=notch ? (y<0 ? w-retreat : 0) : u+width;
            const auto a=corner.Cell(u,y),b=corner.Cell(end-1,y);
            spans.push_back({a.y,std::min(a.x,b.x),std::max(a.x,b.x)+1});
        }
        std::ranges::sort(spans,{},&RegionSpan::y);
        const auto rims=OutlineRegionSpans(spans,!shore);
        if (rims.size()!=1) throw std::logic_error("wrong rim count");
        guides.emplace_back(0,true,rims.front().Edges(),shore ? 1 : 0);
    };
    add(-18,-18,w+18,w+18,true);
    if (fill&1) add(3,3,6,6,false);
    if (fill&2) add(-18,w+2,5,5,false);
    const CurveArrangement graph(map,guides);
    if (auto err=graph.CheckSides()) throw std::logic_error(err.Describe());
    const std::set<Point> corners{corner.At(w,0),corner.At(0,w)};
    const auto required=graph.FrameDivisions();
    const bool separates=fill==3 && !retreat;
    if (separates ? required!=corners : !required.empty())
        throw std::logic_error("wrong division for fill "+std::to_string(fill)+" inset "+std::to_string(retreat));
    if (separates) {
        auto adjusted=guides;
        guides.clear();
        retreat=1;
        add(-18,-18,w+18,w+18,true);
        adjusted.front()=guides.front();
        if (!CurveArrangement(map,adjusted).CheckEnclosures(graph,{}))
            throw std::logic_error("separation without a changed enclosing face");
    }
    return separates;
}
}
}

int main() try
{
    using namespace NewGenerator;
    const HeightField map(96,96);
    int held=0,loose=0,steps=0;
    for (int w:{21,25,29,33}) for (auto s:{Point{1,1},Point{1,-1},Point{-1,1},Point{-1,-1}}) {
        const Point mid=s.x==s.y ? (s.x>0 ? Point{145,144} : Point{49,49}) :
            (s.x>0 ? Point{143,48} : Point{48,143});
        const Corner corner{mid-Point{s.x*w,0},s.x,s.y};
        for (bool reverse:{false,true}) {
            Slides(map,corner,w,reverse);
            steps+=w+6;
            for (int mask=0;mask<4;++mask) for (int inset:{0,1,3})
                if (Division(map,corner,w,reverse,mask,inset)) ++held; else ++loose;
        }
    }
    std::cout<<"PASS partial and joint slides "<<steps<<" each, separated "<<held<<" controls "<<loose<<'\n';
}
catch (const std::exception& error) {
    std::cerr<<error.what()<<'\n';
    return 1;
}
