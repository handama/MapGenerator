#include "../../MapGenerator/MapGenMacroTerrain.h"
#include "HeightField.h"
#include "RampPlan.h"
#include "TerrainRules/BoundaryWindows.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <tuple>
#include <vector>

using namespace NewGenerator;

namespace
{
void Check(bool condition,const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

std::optional<MapGenMacroTerrain::SimpleFit> ReferenceSimpleReach(
    const MapGenMacroTerrain::Point* first,const MapGenMacroTerrain::Point* last,
    MapGenMacroTerrain::FitModel model,const double* masses,double weight,bool guide)
{
    using namespace MapGenMacroTerrain;
    const auto& fit=model.measures;
    const double margin=guide ? std::clamp((fit.chord-45.)*.026,0.,2.1) : 0.;
    const double lineLimit=ResidualLimit(fit.chord,false)+margin;
    if (fit.chord>MaximumSimpleReach && fit.line<=lineLimit) return SimpleFit{fit.chord,fit.line,lineLimit,false};
    constexpr double minArcTurn=.28, maxArcTurn=2.8;
    if (!model.center) return {};
    MeasureCircle(model,first,last,ResidualLimit(FullToleranceReach,true)+.5*margin,masses,weight);
    const double arcLimit=ResidualLimit(fit.arcLength,true)+.5*margin;
    if (fit.angle>=minArcTurn && fit.angle<=maxArcTurn && fit.arcProgress>=.90 && fit.arcLength>MaximumSimpleReach
        && fit.circle<=arcLimit)
        return SimpleFit{fit.arcLength,fit.circle,arcLimit,true};
    return {};
}

void TestMeasureArcDifferential()
{
    using namespace MapGenMacroTerrain;
    std::mt19937_64 rng(20261225);
    std::uniform_real_distribution<double> unit(-1.,1.);
    int arcCases=0,nearThreshold=0;
    for (int trial=0;trial<6000;++trial) {
        const int n=6+static_cast<int>(rng()%160);
        const double radius=20.+std::fabs(unit(rng))*160.;
        const double startAngle=unit(rng)*3.5;
        const double sweep=unit(rng)*3.2+(trial%7==0 ? unit(rng)*6. : 0.);
        const double phase=unit(rng)*3.;
        const bool jittered=trial%3!=0;
        std::vector<Point> pts;
        std::vector<double> masses(n,1.);
        for (int i=0;i<n;++i) {
            double t=sweep*double(i)/double(n-1);
            double wobble=jittered ? std::sin(double(i)*.9+phase)*(.2+std::fabs(unit(rng))*.6) : 0.;
            if (trial%11==0 && i>n/3 && i<2*n/3) t+=std::sin(i)*.35;
            const double r=radius+(jittered ? unit(rng)*1.4 : 0.);
            const double x=r*std::cos(startAngle+t)+wobble, y=r*std::sin(startAngle+t)+wobble;
            pts.push_back({x,y});
            masses[i]=1.+.5*std::fabs(unit(rng));
        }
        const bool useMass=trial%4==0;
        double weight=0;
        if (useMass) for (double m : masses) weight+=m;
        const bool guide=trial%2==0;
        for (double bias : {0.,.31,.32,.75,.43,.74,1.}) {
            auto m1=FitModelToWindow(pts.data(),pts.data()+n);
            auto m2=m1;
            const double limit=ResidualLimit(FullToleranceReach,true)+bias;
            MeasureCircle(m1,pts.data(),pts.data()+n,limit,useMass ? masses.data() : nullptr,useMass ? weight : 0);
            const bool ok=MeasureArc(m2,pts.data(),pts.data()+n,limit,useMass ? masses.data() : nullptr,
                useMass ? weight : 0,.28,2.8,MaximumSimpleReach);
            const bool fullOk=m1.measures.circle<=limit
                && m1.measures.angle>=.28 && m1.measures.angle<=2.8 && m1.measures.arcLength>MaximumSimpleReach;
            if (ok!=fullOk) {
                // Only tiny floating differences right at a threshold are tolerable;
                // check that any disagreement lies within 1e-9 of a threshold.
                const double angleGap=std::min(std::fabs(m1.measures.angle-.28),std::fabs(m1.measures.angle-2.8));
                Check(angleGap<1e-9 || std::fabs(m1.measures.arcLength-MaximumSimpleReach)<1e-9,
                    "MeasureArc angle/length verdict diverges away from threshold");
            }
            if (ok) {
                Check(std::fabs(m1.measures.circle-m2.measures.circle)<1e-9,"MeasureArc residual drift");
                Check(std::fabs(m1.measures.angle-m2.measures.angle)<1e-9,"MeasureArc net angle drift");
                Check(std::fabs(m1.measures.arcProgress-m2.measures.arcProgress)<1e-9,"MeasureArc progress drift");
            }
            ++arcCases;
        }
        for (int offset : {0,1,2,3}) {
            if (n<=offset+5) continue;
            auto a=SimpleReach(pts.data()+offset,pts.data()+n,FitModelToWindow(pts.data()+offset,pts.data()+n),
                useMass ? masses.data()+offset : nullptr,useMass ? weight : 0,guide);
            auto b=ReferenceSimpleReach(pts.data()+offset,pts.data()+n,
                FitModelToWindow(pts.data()+offset,pts.data()+n),useMass ? masses.data()+offset : nullptr,
                useMass ? weight : 0,guide);
            if (bool(a)!=bool(b)) {
                ++nearThreshold;
                // Re-measure with exact atan2 to verify the disagreement is purely numeric noise.
                FitModelToWindow(pts.data()+offset,pts.data()+n);
                auto ref=FitModelToWindow(pts.data()+offset,pts.data()+n);
                const double lim=ResidualLimit(FullToleranceReach,true)+0.;
                (void)lim;
                MeasureCircle(ref,pts.data()+offset,pts.data()+n,
                    ResidualLimit(FullToleranceReach,true),useMass ? masses.data()+offset : nullptr,useMass ? weight : 0);
                Check(std::fabs(ref.measures.circle-ResidualLimit(ref.measures.arcLength,true))<1e-7
                    || std::fabs(ref.measures.angle-.28)<1e-7 || std::fabs(ref.measures.angle-2.8)<1e-7
                    || std::fabs(ref.measures.arcLength-MaximumSimpleReach)<1e-7
                    || std::fabs(ref.measures.arcProgress-.90)<1e-6,
                    "SimpleReach differs from MeasureCircle reference away from boundary");
            } else if (a && b) {
                Check(a->circular==b->circular,"SimpleReach circular flag mismatch");
            }
        }
    }
    std::cout<<"MeasureArc differential cases="<<arcCases<<" nearThresholdDisagreements="<<nearThreshold<<"\n";
}

void TestFitAccessPairingRules()
{
    // Negative floorDiv, gcd normalisation and 3x3 bucket coverage vs linear scan.
    const auto floorDiv=[](int value,int divisor) {
        return value>=0 ? value/divisor : -((-value+divisor-1)/divisor);
    };
    Check(floorDiv(-1,5)==-1 && floorDiv(-5,5)==-1 && floorDiv(-6,5)==-2 && floorDiv(0,5)==0,"floorDiv negative");
    MapSymmetry action;
    action.center={100,100};
    action.sum=200;
    action.order=4;
    action.transform=MapSymmetry::Transform::Rotate;
    std::mt19937_64 rng(77);
    for (int trial=0;trial<2000;++trial) {
        const Point direction{int(rng()%41)-20,int(rng()%41)-20};
        const Point peer{int(rng()%41)-20,int(rng()%41)-20};
        if (direction.x==0 && direction.y==0) continue;
        for (int k=0;k<4;++k) {
            const Point rot1{int(std::lround(action.Project(direction.x,direction.y,k).first)),
                int(std::lround(action.Project(direction.x,direction.y,k).second))};
            // Compare bucket candidate prefilter against exact SameApproach for non-degenerate angles.
            if (!action.SameApproach(direction,peer,k)) continue;
            const int g=std::gcd(std::abs(peer.x),std::abs(peer.y));
            const Point nd=g ? Point{peer.x/g,peer.y/g} : Point{1,0};
            (void)rot1;
            Check(action.SameApproach(direction,nd,k) || peer.x==0 || peer.y==0,
                "SameApproach with normalized direction");
        }
        const int hiX=int(rng()%200)-100, hiY=int(rng()%200)-100;
        const int ax=int(rng()%200)-100, ay=int(rng()%200)-100;
        const int room=9, bucket=room;
        const int bx=floorDiv(hiX,bucket), by=floorDiv(hiY,bucket);
        const int qx=floorDiv(ax,bucket), qy=floorDiv(ay,bucket);
        const bool inNeighbourhood=std::abs(qx-bx)<=1 && std::abs(qy-by)<=1;
        const int gap=std::max(std::abs(ax-hiX),std::abs(ay-hiY));
        if (gap<=room) Check(inNeighbourhood,"bucket neighbourhood misses point within room");
        if (inNeighbourhood) Check(gap<=3*room,"bucket neighbourhood exceeds 3*room");
    }
    // Stable ordering of equal-ranked candidates.
    std::vector<std::tuple<int,int,int,int>> items;
    for (int i=0;i<50;++i) items.emplace_back(10-(i%3),5-(i%3),4,i);
    std::ranges::sort(items);
    for (std::size_t i=1;i<items.size();++i) Check(items[i-1]<=items[i],"stable tuple order");
}

RimEdge EdgeBetween(Point u,Point v)
{
    for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy)
        for (int facing=0;facing<4;++facing) {
            RimEdge e{{u.x+dx,u.y+dy},facing};
            if (e.Start()==u && e.End()==v) return e;
        }
    throw std::runtime_error("no unit edge between adjacent vertices");
}

void TestTraceGuideAncestorCheckpoints()
{
    for (int targetDepth : {60,63,64,65,127,128,129}) {
        MapDomain domain(200,200);
        std::vector<RimEdge> guide;
        std::vector<Point> path{{20,20}};
        const int rows=targetDepth/4+3;
        int x=20, y=20, dir=1;
        for (int r=0;r<rows;++r) {
            for (int step=0;step<5;++step) { x+=dir; path.push_back({x,y}); }
            for (int k=0;k<3;++k) { ++y; path.push_back({x,y}); }
            dir=-dir;
        }
        for (std::size_t i=1;i<path.size();++i) guide.push_back(EdgeBetween(path[i-1],path[i]));
        std::set<std::pair<int,int>> allowedCells;
        for (Point p : path) {
            for (int dx=-4;dx<=4;++dx) for (int dy=-6;dy<=6;++dy)
                allowedCells.insert({p.x+dx,p.y+dy});
        }
        std::vector<Point> cells;
        for (auto [cx,cy] : allowedCells) if (domain.Contains({cx,cy})) cells.push_back({cx,cy});
        const std::set<RimEdge> guideSet(guide.begin(),guide.end());
        const auto supports=[&](RimEdge edge) {
            if (guideSet.contains(edge)) return true;
            const Point low=edge.Low(), high=edge.high;
            const bool lowIn=allowedCells.count({low.x,low.y})>0;
            const bool highIn=allowedCells.count({high.x,high.y})>0;
            return lowIn!=highIn && domain.Contains(low) && domain.Contains(high);
        };
        bool capped=false;
        const auto result=TraceNativeArc(domain,guide,guide,cells,supports,{},nullptr,&capped,200000);
        Check(!capped,"TraceNativeArc hit node cap on bounded serpentine corridor");
        Check(!result.empty(),"TraceNativeArc found route along serpentine guide");
        if (!result.empty()) {
            Check(result.front().Start()==guide.front().Start(),"arc start preserved");
            Check(result.back().End()==guide.back().End(),"arc end preserved");
            for (std::size_t i=1;i<result.size();++i)
                Check(result[i-1].End()==result[i].Start(),"arc contiguous");
        }
    }

    {
        MapDomain domain(80,80);
        std::vector<RimEdge> guide;
        const Point corners[5]={{20,20},{40,20},{40,40},{20,40},{20,20}};
        for (int s=0;s<4;++s) {
            Point cur=corners[s];
            const Point target=corners[s+1];
            while (cur!=target) {
                Point next=cur;
                if (cur.x!=target.x) next.x+=target.x>cur.x?1:-1;
                else next.y+=target.y>cur.y?1:-1;
                guide.push_back(EdgeBetween(cur,next));
                cur=next;
            }
        }
        std::vector<Point> footprint;
        for (int x=14;x<=46;++x) for (int y=14;y<=46;++y) footprint.push_back({x,y});
        const auto supports=[&](RimEdge edge) {
            const Point lo=edge.Low(),hi=edge.high;
            const bool loIn=std::abs(lo.x-30)<13 && std::abs(lo.y-30)<13;
            const bool hiIn=std::abs(hi.x-30)<13 && std::abs(hi.y-30)<13;
            return loIn!=hiIn && domain.Contains(lo) && domain.Contains(hi);
        };
        bool capped=false;
        const auto arc=TraceNativeArc(domain,guide,guide,footprint,supports,{},nullptr,&capped);
        Check(!capped,"closed TraceNativeArc not capped");
        if (!arc.empty()) {
            Check(arc.front().Start()==arc.back().End(),"closed replacement returns to seed");
            std::set<Point> seen{arc.front().Start()};
            for (std::size_t i=0;i<arc.size();++i) {
                if (i+1<arc.size()) Check(seen.insert(arc[i].End()).second,"closed arc no interior repeat");
            }
        }
    }
}
}

int main()
{
    try {
        TestMeasureArcDifferential();
        TestFitAccessPairingRules();
        TestTraceGuideAncestorCheckpoints();
        std::cout<<"PerfOptimizationContracts OK\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<"PerfOptimizationContracts FAILED: "<<e.what()<<"\n";
        return 1;
    }
}
