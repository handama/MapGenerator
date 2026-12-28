// Exercise the real enclosure, including the noise, the enclosing
// contour and its clearance, not just the proposed shoulder widths.
#include "JunctionPlan.cpp"
#include "MapObjects.h"
#include <iostream>

using namespace NewGenerator;
namespace {
struct Reach {
    std::set<Point> cells;
    WaterBody upper{};
    void Row(int y,int first,int past) {
        for (int x=first;x<past;++x) cells.insert({x,y});
    }
    explicit Reach(int family) {
        upper.kind=WaterKind::River;
        upper.system=1;
        for (int v=0;v<=108;++v) {
            const int y=239-v;
            const int bulge=std::max(0,22-std::abs(v-61));
            const int turn=std::clamp(v-42,0,27);
            const int arm=std::clamp(v-36,0,32);
            int x=200;
            if (family==1) x+=turn;
            if (family==2) x+=arm;
            if (family==3) x-=bulge;
            if (family==4) x+=std::clamp(v-20,0,24)-std::clamp(v-65,0,26);
            if (family==5) x+=std::max(0,27-std::abs(v-52));
            if (family==6) x+=v<50 ? 0 : std::min((v-49)/4,12);
            if (family==7) x+=std::max(0,16-std::abs(v-84));
            if (family==8) x-=std::max(0,23-std::abs(58-v));
            if (family==9) x+=std::clamp(v-12,0,28)-std::clamp(v-54,0,42);
            if (family==10 && v>=30) {
                const int u=std::min(41,v-30);
                Row(y,x-4-u,x+4-u);
                Row(y,x-4+u,x+4+u);
            }
            if (family==11 && v>=34 && v<=66) Row(y,159,201);
            if (family==11 && v>=81) Row(y,193,229);
            if (family==12 && v>=22 && v<=60) Row(y,166,176);
            if (family==12 && v>=55 && v<=62) Row(y,172,200);
            if (family==13) {
                int k=std::max(0,17-std::min(std::abs(v-30),std::abs(v-78)));
                Row(y,196-k,204+k);
            }
            if (family==14 && v>27) {
                int t=std::min(31,(v-27)*2);
                Row(y,196-t,204-t);
            }
            if (family==15) {
                if(v>=18 && v<=30)Row(y,180,207);
                if(v>=51 && v<=62)Row(y,194,228);
                if(v>=88 && v<=95)Row(y,168,207);
            }
            Row(y,x-4,x+4);
            if (family==2) Row(y,196-arm,204-arm);       // fork
            if (family==3) Row(y,x-4,204+bulge);         // broad pool
            if (family==5 && v>=45 && v<=59) Row(y,191,x+4);
            if (family==6 && v>=48 && v<=56) Row(y,194,241); // side arm
            if (family==7 && v>=32 && v<=37) Row(y,196,231);
            upper.course.push_back({x,y});
        }
        std::vector<RegionSpan> rows;
        for (auto p:cells) rows.push_back({p.y,p.x,p.x+1});
        upper.rims=OutlineRegionSpans(UnionRegionSpans(std::move(rows)),false);
    }
    // Place a plot by distance to the actual wet cells. A fork and
    // a single arm therefore produce different neighbouring disks.
    Point Beside(int side,int y,int depth,int area) const {
        const int across=23+int(std::sqrt(StartPlot::DiskSquared(area)))-depth;
        int x=side>0 ? 0 : 400;
        for (auto p:cells) if (std::abs(p.y-y)<=across) {
            const int v=p.y-y;
            const int dx=int(std::sqrt(across*across-v*v));
            x=side>0 ? std::max(x,p.x+dx) : std::min(x,p.x-dx);
        }
        return {x,y};
    }
};

bool Check(const HeightField& map,const Reach& source,std::span<const Point> homes,
    int area,int seed,bool describe)
{
    WaterPlan plan;
    plan.startArea=area;
    plan.regions.push_back(source.upper);
    for (auto p:homes) plan.settlement.slots.emplace_back().target=p;
    const Mouth mouth{{196,240},2,8};
    const auto ledge=EncloseReach(map,mouth,plan.regions.front(),23,seed,{},plan,1,true,WaterfallClearings(plan));
    if (ledge.size()!=1 || !ledge.front().closed) throw std::runtime_error("lost the upper platform");
    const auto shape=RegionInterior(ledge,map.Extent());
    for (auto p:source.cells) {
        if (!Covers(shape,p)) throw std::runtime_error("lost wet core");
        if (p.y<240-ShoreClearance)
            for (auto dir:Direction) if (!Covers(shape,{p.x+dir.x*ShoreClearance,p.y+dir.y*ShoreClearance}))
                throw std::runtime_error("narrowed supporting bank");
    }
    // Independent integer-lattice oracle for the plot and its approach.
    int taken=0;
    for (auto at:homes) for (int y=-20;y<=20;++y) for (int x=-20;x<=20;++x)
        if (x*x+y*y<=StartPlot::DiskSquared(area))
            for (int u=-CliffPortApproach;u<=CliffPortApproach;++u)
                for (int v=-CliffPortApproach;v<=CliffPortApproach;++v)
                    taken+=Covers(shape,{at.x+x+u,at.y+y+v});
    if (describe) {
        std::cout<<" PLOTS "<<area;
        for (auto p:homes) std::cout<<" "<<p.x<<","<<p.y;
        std::cout<<"\n";
        for (auto row:shape) std::cout<<"AREA "<<row.y<<" "<<row.first<<" "<<row.past<<"\n";
        for (auto p:source.cells) std::cout<<"WET "<<p.x<<" "<<p.y<<"\n";
    }
    return !taken;
}
}

int main(int argc,char**)
{
    const HeightField map(200,200);
    int missed=0;
    for (int family=0;family<16;++family) {
        const bool extra=family>=8;
        const Reach source(family);
        int count=0,passed=0,controls=0;
        const auto areas=extra ? std::array{590,940} : std::array{480,800};
        const auto depths=extra ? std::array{2,6,-10} : std::array{1,5,-9};
        for (int area:areas) for (int pattern=0;pattern<4;++pattern) for (int depth:depths) {
            std::vector<Point> homes;
            const int center=family==6 ? 187 : family==7 ? 198 : 177;
            for (auto [side,y]:std::vector<std::pair<int,int>>{{1,center},{-1,center+8},{1,center-(extra?33:37)},{-1,center-25}}) {
                homes.push_back(source.Beside(side,y,depth,area));
                if (int(homes.size())>pattern) break;
            }
            const bool describe=argc>1;
            if (describe) std::cout<<"MODEL "<<family<<" "<<pattern<<" "<<depth;
            const int seed=extra ? 10537+23*family+3*pattern : 317+13*family+pattern;
            const bool ok=Check(map,source,homes,area,seed,describe);
            if (!ok) std::cout<<"HIT "<<family<<" "<<pattern<<" "<<area<<" "<<depth<<"\n";
            if (depth<0) controls+=ok;
            else { ++count;passed+=ok; }
            missed+=!ok;
        }
        std::cout<<"reach "<<family<<" clear "<<passed<<"/"<<count<<" controls "<<controls<<"/8\n";
    }
    return missed!=0;
}
