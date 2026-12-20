#include "WaterPlan.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
// Squared distance in this projection is twice terrain distance squared.
// It is an allocation space only. No tile receives a surface or a level.
struct UV {
    double x,y;
    UV operator+(UV q) const { return {x+q.x,y+q.y}; }
    UV operator-(UV q) const { return {x-q.x,y-q.y}; }
    UV operator*(double scale) const { return {x*scale,y*scale}; }
    double Dot(UV q) const { return x*q.x+y*q.y; }
    double Cross(UV q) const { return x*q.y-y*q.x; }
    double Norm() const { return std::hypot(x,y); }
};
UV Project(const MapDomain& domain,Point p)
{
    const auto local=domain.LocalSize();
    return {double(p.x-p.y+domain.Width()-1-2*local.left),double(p.x+p.y-domain.Width()-1-2*local.top)};
}

struct Side {
    UV normal;
    double limit;
    int neighbor=-1;
    double Gap(UV p) const { return limit-normal.Dot(p); }
};

struct District {
    std::vector<Side> sides;
    std::vector<UV> polygon;
    double area=0;
    UV centroid{};
    void Clip(Side wall) {
        if (polygon.empty()) return;
        std::vector<UV> next;
        UV p=polygon.back();
        for (auto q : polygon) {
            const auto a=wall.Gap(p),b=wall.Gap(q);
            if ((a>0 && b<0) || (a<0 && b>0)) next.push_back(p+(q-p)*(a/(a-b)));
            if (b>=0) next.push_back(q);
            p=q;
        }
        polygon=std::move(next);
    }
    void Measure() {
        if (polygon.empty()) return;
        UV p=polygon.back();
        for (auto q : polygon) {
            const auto weight=p.Cross(q);
            centroid=centroid+(p+q)*weight;
            area+=weight/2;
            p=q;
        }
        if (area>0) centroid=centroid*(1/(6*area));
    }
    double Contact(const Side& side) const {
        // Match only nonzero polygon edges supported by this bisector.
        if (polygon.empty()) return 0;
        const auto on=[&](UV p) { return std::abs(side.Gap(p))<1.e-8; };
        double length=0;
        UV p=polygon.back();
        for (auto q : polygon) {
            if (on(p) && on(q)) length+=(q-p).Norm();
            p=q;
        }
        return length;
    }
};

// The Jacobian of each area with respect to the power weights is
// a graph Laplacian with conductance (shared length)/(2*site distance).
// Fix the last weight to choose a unique solution. At most eight sites.
using Matrix=std::vector<std::vector<double>>;
std::vector<double> Solve(Matrix a,std::vector<double> rhs)
{
    const int n=int(rhs.size())-1;
    rhs.back()=0;
    for (int i=0;i<n;++i) {
        if (a[i][i]<=std::numeric_limits<double>::epsilon())
            throw std::runtime_error("primary coasts lost their common allocation boundary");
        for (int j=i+1;j<n;++j) {
            const double scale=a[j][i]/a[i][i];
            for (int k=i;k<n;++k) a[j][k]-=scale*a[i][k];
            rhs[j]-=scale*rhs[i];
        }
    }
    for (int i=n-1;i>=0;--i) {
        for (int j=i+1;j<n;++j) rhs[i]-=a[i][j]*rhs[j];
        rhs[i]/=a[i][i];
    }
    return rhs;
}

struct Diagram {
    double width,height;
    std::vector<UV> sites;
    std::vector<double> target;

    std::vector<District> Partition(std::span<const double> weights) const {
        std::vector<District> regions(sites.size());
        for (int i=0;i<int(sites.size());++i) {
            const auto p=sites[i];
            auto& d=regions[i];
            d.polygon={{0,0},{width,0},{width,height},{0,height}};
            d.sides={{{-1,0},0},{{0,-1},0},{{1,0},width},{{0,1},height}};
            for (int j=0;j<int(sites.size());++j) if (i!=j) {
                const auto q=sites[j];
                const double length=(q-p).Norm();
                if (length==0) throw std::runtime_error("coincident primary island locations");
                const Side side{(q-p)*(1/length),(q.Dot(q)-p.Dot(p)+weights[i]-weights[j])/(2*length),j};
                d.sides.push_back(side);
                d.Clip(side);
            }
            d.Measure();
        }
        return regions;
    }

    std::vector<District> Balance() const {
        const int count=int(sites.size());
        std::vector<double> w(count);
        auto regions=Partition(w);
        const auto error=[&](const auto& plan) {
            double worst=0;
            for (int i=0;i<count;++i) {
                if (plan[i].area<=0) return std::numeric_limits<double>::infinity();
                worst=std::max(worst,std::abs(plan[i].area-target[i]));
            }
            return worst;
        };
        // Stop below half a terrain cell. Damping is a line search on
        // the continuous area residual, before any coast is constructed.
        while (error(regions)>1) {
            Matrix jacobian(count,std::vector<double>(count));
            std::vector<double> residual(count);
            for (int i=0;i<count;++i) {
                const auto& d=regions[i];
                residual[i]=target[i]-d.area;
                for (const auto& side : d.sides) if (const int j=side.neighbor; j>=0) {
                    const auto slope=d.Contact(side)/(2*(sites[i]-sites[j]).Norm());
                    jacobian[i][i]+=slope;
                    jacobian[i][j]-=slope;
                }
            }
            const auto direction=Solve(std::move(jacobian),std::move(residual));
            const double current=error(regions);
            for (double t=1;;t/=2) {
                if (t<std::numeric_limits<double>::epsilon())
                    throw std::runtime_error("primary island area solver stalled");
                auto step=w;
                for (int i=0;i<count;++i) step[i]+=t*direction[i];
                auto shifted=Partition(step);
                if (error(shifted)>current*(1-t/2)) continue;
                regions=std::move(shifted);
                w=std::move(step);
                break;
            }
        }
        return regions;
    }
};

constexpr double CoastInset=6;  // Half the sea lane, in projection units.

PrimaryIsland Mass(const HeightField& map,District district,UV aim,int quota,int players,std::uint32_t seed)
{
    // Inset both sides of an allocation edge, then use the convex region's
    // centroid as a guaranteed interior origin. The site's influence fades
    // only where following it would consume the starting core.
    District land;
    land.polygon=district.polygon;
    for (auto side : district.sides) {
        side.limit-=CoastInset;
        land.sides.push_back(side);
        land.Clip(side);
    }
    land.Measure();
    if (land.area<=0) throw std::runtime_error("no room for the primary island's native shore");
    const auto center=land.centroid;
    const auto motion=aim-center;
    double blend=1;
    const double clearance=std::sqrt(2.*quota/std::numbers::pi);
    for (const auto& side : land.sides) if (const auto speed=side.normal.Dot(motion); speed>0)
        blend=std::min(blend,std::max(0.,side.Gap(center)-clearance)/speed);
    const auto origin=center+motion*blend;
    std::vector<Side> faces;
    for (auto wall : land.sides) if (land.Contact(wall)>0) faces.push_back(wall);
    const auto contains=[&](Point p) {
        const auto q=Project(map,p);
        return std::ranges::all_of(faces,[&](const auto& side){return side.Gap(q)>=0;});
    };
    const auto phase=[&](int i) {
        return 2*std::numbers::pi*(CoordinateHash(i,0,seed)%65536)/65536.;
    };
    const auto a=phase(0),b=phase(1),c=phase(2),d=phase(3);
    struct Sample { double radius; Point p; };
    std::vector<Sample> sites;
    for (int y=1;y<map.Extent();++y) {
        const auto [first,last]=map.AxisRange(y);
        for (int x=first;x<=last;++x) {
            const auto q=Project(map,{x,y})-origin;
            double budget=0;
            for (const auto& wall : faces) {
                const auto r=wall.normal.Dot(q)/wall.Gap(origin);
                if (r>1) { budget=-1; break; }
                if (r>0) budget+=r*r*std::sqrt(r);
            }
            if (budget<0) continue;
            const double theta=std::atan2(q.y/(map.LocalSize().height-CoastInset),q.x/(map.LocalSize().width-CoastInset));
            const double scale=1+.09*std::cos(3*theta+a)+.065*std::cos(5*theta+b)
                +.04*std::sin(7*theta+c)+.027*std::cos(11*theta+d);
            sites.push_back({std::pow(budget,.4)/scale,{x,y}});
        }
    }
    const int area=std::min(quota,int(sites.size()));
    if (area<std::max(1,players)*MapGenControls::MinimumStartingArea)
        throw std::runtime_error("primary island cannot hold its required starting cores");
    const auto rank=[](const Sample& s) { return std::pair{s.radius,s.p}; };
    const auto at=std::ranges::min_element(sites,{},rank)->p;
    std::ranges::nth_element(sites,sites.begin()+area-1,{},rank);
    std::vector<RegionSpan> spans;
    for (int i=0;i<area;++i) {
        const auto p=sites[i].p;
        spans.push_back({p.y,p.x,p.x+1});
    }
    spans=UnionRegionSpans(std::move(spans));
    VaryDiagonalRuns(spans,seed,contains);
    auto rims=OutlineRegionSpans(spans,true);
    std::erase_if(rims,[&](const Contour& r) {return !Covers(std::span(&r,1),at);});
    if (rims.size()!=1 || !rims.front().closed) throw std::runtime_error("primary island lost its enclosing coast");
    return {at,players,quota,RegionArea(map,RegionInterior(rims,map.Extent())),std::move(rims)};
}
}

std::vector<PrimaryIsland> AllocateIslandSpace(const HeightField& map,const StartPlan& schedule,
    int target,int allowance,std::uint32_t seed)
{
    const auto& coasts=schedule.coasts;
    const auto local=map.LocalSize();
    Diagram diagram{2.*local.width,2.*local.height,{},{}};
    // A personal allowance is spent before distributing surplus land.
    // In the old archipelago each island's share varied by +/-10 percent.
    const int n=int(coasts.size());
    std::vector<int> quotas(n);
    std::vector<double> share(n);
    for (int i=0;i<n;++i) {
        const auto& land=coasts[i];
        diagram.sites.push_back(n==1 ? UV{diagram.width/2,diagram.height/2} : Project(map,land.site));
        quotas[i]=land.population*allowance;
        share[i]=schedule.byIsland ? 1. : .90+.20*(CoordinateHash(i,n,seed)/4294967296.);
    }
    const int reserved=std::accumulate(quotas.begin(),quotas.end(),0);
    // When the requested envelopes saturate the entire map, preserve a
    // common minimum for every coast, including empty demonstration maps.
    if (reserved>=target) {
        for (int i=0;i<n;++i) share[i]=std::max(1,coasts[i].population);
        std::ranges::fill(quotas,0);
    }
    const double total=std::accumulate(share.begin(),share.end(),0.);
    const int surplus=target-std::accumulate(quotas.begin(),quotas.end(),0);
    double cumulative=0;
    int assigned=0;
    for (int i=0;i<n;++i) {
        cumulative+=share[i];
        const int past=int(std::lround(cumulative*surplus/total));
        quotas[i]+=past-assigned;
        assigned=past;
        diagram.target.push_back(quotas[i]*diagram.width*diagram.height/target);
    }
    auto parcels=diagram.Balance();
    std::vector<PrimaryIsland> result;
    for (int i=0;i<n;++i) {
        result.push_back(Mass(map,std::move(parcels[i]),diagram.sites[i],quotas[i],coasts[i].population,
            CoordinateHash(i,0,seed)));
    }
    return result;
}
}
