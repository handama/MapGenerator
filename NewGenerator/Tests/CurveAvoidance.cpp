#include "ContourEdit.h"
#include "MapFile.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <set>
#include <stdexcept>

using namespace NewGenerator;

namespace {
using Cells=std::vector<Point>;

void Check(bool ok,const char* issue)
{
    if (!ok) throw std::runtime_error(issue);
}

std::vector<Contour> Rectangle(int inset,bool right=true)
{
    std::vector<RegionSpan> spans;
    for (int y=58+inset; y<103-inset; ++y) spans.push_back({y,76+inset,108-inset});
    return OutlineRegionSpans(spans,right);
}

Cells Box(int left,int top,int right,int bottom)
{
    Cells points;
    for (int y=top; y<=bottom; ++y) for (int x=left; x<=right; ++x) points.push_back({x,y});
    return points;
}

struct Scene {
    HeightField field{84,84};
    CurveRegionValues water;
    std::vector<Contour> rims;
    std::vector<bool> locks=std::vector<bool>(field.Extent()*field.Extent());

    Scene(int count,int spacing=2,bool island=false)
    {
        std::vector<RegionGuide> regions(1);
        for (int k=0; k<count; ++k)
            regions.push_back({std::size_t(k),4,Rectangle((k+island)*spacing)});
        rims=DescribeRegionLevels(regions,field);
        if (island || !count) {
            auto shores=Rectangle(island ? -9 : 0,false);
            if (island) shores.push_back(Rectangle(0).front());
            water=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,shores}});
            rims.emplace_back(0,true,shores.back().Edges(),1,0);
        }
    }

    int Owner(Point p) const { return water.empty() ? 0 : water[field.Index(p)]; }

    void Section(int y,int wall,int tiers) const
    {
        for (int x=72; x<=90; ++x) {
            const Point p{x,y};
            Check(field.Level(p)==4*std::clamp((x-wall+2)/2,0,tiers),"incorrect terrace section");
        }
    }

    FootprintAvoidance Run(std::string name,Cells cells)
    {
        SaveContours(name+"-before.txt",rims);
        const auto result=AvoidCurveFootprint(field,rims,cells,locks,&water);
        SaveContours(name+"-after.txt",rims);
        std::ofstream log(name+"-cells.tsv");
        log<<"x\ty\tstatus\tdepth\tcontour\n";
        for (auto p : cells) log<<p.x<<'\t'<<p.y<<"\tobject\t0\t-\n";
        for (auto [id,p,depth] : result.moved) log<<p.x<<'\t'<<p.y<<"\tmoved\t"<<depth<<'\t'<<id<<'\n';
        for (auto p : result.blocked) {
            const auto lock=result.lockedDepth.find(p);
            log<<p.x<<'\t'<<p.y<<"\tblocked\t"<<(lock==result.lockedDepth.end() ? -1 : lock->second)<<"\t-\n";
        }
        log.close();
        std::cout<<name<<" moved="<<result.moved.size()<<" blocked="<<result.blocked.size()<<std::endl;
        Check(!field.HasFilledLevels(),"ordinary ground filled by clearance");
        for (const auto& rim : rims) {
            Check(rim.closed && !rim.Edges().empty(),"lost ring");
            auto end=rim.Edges().back().End();
            for (auto edge : rim.Edges()) {
                Check(edge.Start()==end,"broken arc");
                end=edge.End();
                Check(field.Level(edge.high)==rim.low+rim.heightStep && field.Level(edge.Low())==rim.low,
                    "wrong elevation at rim");
                Check(Owner(edge.high)==0 && Owner(edge.Low())==int(rim.waterRegion),"wrong water region");
            }
        }
        const std::set<Point> occupied(cells.begin(),cells.end());
        if (result.blocked.empty()) for (auto p : occupied) for (auto dir : Direction)
            if (occupied.contains(p+dir))
                Check(field.Level(p)==field.Level(p+dir) && Owner(p)==Owner(p+dir),"object divided");
        auto repeated=*this;
        std::ranges::reverse(cells);
        cells.push_back(cells.back());
        std::ranges::reverse(repeated.rims);
        const auto again=AvoidCurveFootprint(repeated.field,repeated.rims,cells,locks,&repeated.water);
        Check(again.moved.empty() && again.blocked==result.blocked,"unstable repeated request");
        return result;
    }
};

void Tiers()
{
    const auto object=Box(70,73,76,83);
    std::map<int,std::vector<RimEdge>> reference;
    for (const std::string name : {"single","stack","reverse","inside","spaced","shore","island","summit","fixed"}) {
        const bool island=name=="island" || name=="summit";
        const int count=name=="single" ? 1 : name=="shore" ? 0 : name=="island" ? 2 : 3;
        Scene scene(count,name=="spaced" ? 6 : 2,island);
        auto cells=name=="inside" ? Box(79,73,85,83) : object;
        if (name=="reverse") {
            std::ranges::reverse(cells);
            std::ranges::reverse(scene.rims);
            cells.push_back(cells.front());
        }
        if (name=="fixed") for (auto p : Box(75,57,76,103)) scene.locks[scene.field.Index(p)]=true;
        const auto original=scene.rims;
        auto result=scene.Run(name,cells);
        if (name=="fixed") {
            Check(result.moved.empty() && result.blocked.size()==22,"locked cut was not refused");
            for (std::size_t i=0; i<original.size(); ++i)
                Check(scene.rims[i].Edges()==original[i].Edges(),"locked cut moved");
            continue;
        }
        Check(result.blocked.empty(),"unexpected blockage");
        for (auto p : cells) Check(scene.field.Level(p)==(name=="inside" ? 12 : 0)
            && scene.Owner(p)==int(island),"wrong side for object");
        for (std::size_t i=0; i<scene.rims.size(); ++i) {
            const auto& rim=scene.rims[i];
            if (name=="stack") reference.emplace(rim.low,rim.Edges());
            if (name=="reverse") Check(reference.at(rim.low)==rim.Edges(),"order changed result");
            if (name=="spaced" && i) {
                Check(original[i].Edges()==rim.Edges(),"unnecessary movement");
                continue;
            }
            const int depth=name=="inside" ? 2-rim.low/4 : rim.low/4+int(island && !rim.waterRegion);
            Check(std::ranges::count_if(result.moved,[&](auto d){return d.contour==i && d.depth==depth;})==39,
                "incorrect propagated footprint");
            const int wall=name=="inside" ? 77-2*depth : 79+2*depth;
            // A lake has water inside its ring, an island has water outside.
            const Point low{count ? wall-1 : wall,78},high{count ? wall : wall-1,78};
            Check(scene.field.Level(low)==rim.low && scene.field.Level(high)==rim.low+rim.heightStep
                && scene.Owner(low)==int(rim.waterRegion) && !scene.Owner(high),"wrong wall position");
        }
    }
}

void Multiple()
{
    Scene valley(3);
    auto cuts=Box(72,88,76,91);
    for (int y=68; y<=72; ++y) for (int x=68; x<=80-std::abs(y-70); ++x) cuts.push_back({x,y});
    Check(valley.field.Level({80,70})==12,"missing top tier");
    Check(valley.Run("valley",cuts).blocked.empty(),"disjoint incisions");
    valley.Section(70,83,3);
    valley.Section(80,76,3);
    valley.Section(89,79,3);
    for (bool conflict : {false,true}) {
        Scene scene(3);
        auto cells=Box(70,68,76,72);
        for (auto p : Box(79,87,85,91)) cells.push_back(p);
        if (conflict) for (int x : {75,76}) scene.locks[scene.field.Index({x,70})]=true;
        auto result=scene.Run(conflict ? "partial" : "bidirectional",cells);
        Check(result.blocked.size()==(conflict ? 2u : 0u),"unrelated conflict");
        scene.Section(70,conflict ? 76 : 79,3);
        scene.Section(89,73,3);
    }
    for (int shift : {0,1}) {
        Scene scene(1);
        Cells strips;
        for (int x : {74,77}) for (int y=73; y<=83; ++y) strips.push_back({x+shift,y});
        auto result=scene.Run(shift ? "offset" : "opposite",strips);
        Check(result.blocked.empty() && result.moved.empty()==!shift,"wrong shared clearance");
        for (int y=73; y<=83; ++y) scene.Section(y,76+shift,1);
    }
}

void SecondaryLock()
{
    Scene scene(3);
    const Point pin{80,78};
    scene.locks[scene.field.Index(pin)]=true;
    auto original=scene.rims;
    const auto result=scene.Run("secondary-lock",Box(70,73,76,83));
    Check(std::ranges::find(result.blocked,pin)!=result.blocked.end(),"missing secondary lock");
    Check(result.lockedDepth.at(pin)==2,"incorrect propagation depth at pin");
    Check(result.moved.empty(),"partial edit left by locked tier");
    for (std::size_t i=0; i<original.size(); ++i)
        Check(scene.rims[i].Edges()==original[i].Edges(),"failed request changed a rim");
    for (int y=70; y<=86; ++y) scene.Section(y,76,3);
}
}

int main()
{
    try {
        Tiers();
        Multiple();
        SecondaryLock();
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
