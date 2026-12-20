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
UV SharedCenter(const MapDomain& map)
{
    const auto c=map.symmetry.center;
    return Project(map,c)+UV{double(c.y-c.x),double(map.symmetry.sum-c.x-c.y)};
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

PrimaryIsland Mass(const HeightField& map,District district,UV aim,int quota,int players,std::uint32_t seed,
    bool shared=false)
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
    // A shared mainland or transfer island owns just one directed ring.
    // Its angular noise is periodic in the group angle, or even about the
    // reflection axis. The shoreline detail remains free after planning.
    const auto& action=map.symmetry;
    double mirror=0;
    if (shared && action.Reflection()) {
        const auto p=action.center+Point{1,2};
        const auto tangent=Project(map,p)+Project(map,action.Map(p))-SharedCenter(map)*2;
        mirror=std::atan2(tangent.y,tangent.x);
    }
    const auto shape=[&](UV q) {
        if (!shared) {
            const double theta=std::atan2(q.y/(map.LocalSize().height-CoastInset),q.x/(map.LocalSize().width-CoastInset));
            return 1+.09*std::cos(3*theta+a)+.065*std::cos(5*theta+b)
                +.04*std::sin(7*theta+c)+.027*std::cos(11*theta+d);
        }
        const auto theta=std::atan2(q.y,q.x)-mirror;
        if (action.Reflection()) return 1+.10*std::cos(3*theta)*std::cos(a)+.08*std::cos(5*theta)*std::sin(b)
            +.055*std::cos(7*theta)*std::cos(c)+.04*std::cos(11*theta)*std::sin(d);
        const auto angle=theta*action.order;
        return 1+.07*std::cos(angle+a)+.05*std::sin(2*angle+b)+.025*std::cos(3*angle+c);
    };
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
            sites.push_back({std::pow(budget,.4)/shape(q),{x,y}});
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
    if (shared && action.Exact()) {
        const auto original=rims.front();
        for (int k=1;k<action.order;++k) {
            const auto peer=action.Image(original,k);
            rims=CombineRegionRims(rims,std::span(&peer,1),RimOperation::Join);
        }
    }
    return {at,players,quota,RegionArea(map,RegionInterior(rims,map.Extent())),std::move(rims)};
}

// Intersect LocalSize with its images before allocating coast parcels. In
// particular, a rectangular map cannot use its long ends in a full rotation.
// Work in the same projection and use the same sea inset as ordinary Mass.
District CommonInterior(const MapDomain& map)
{
    const auto& action=map.symmetry;
    const auto local=map.LocalSize();
    const auto origin=SharedCenter(map);
    const auto x=action.sum*.5,y=x;
    const auto turn=[&](double u,double v,int k) {
        const auto [a,b]=action.Project(x+(u+v)/2,y+(v-u)/2,k);
        return UV{(a-x)-(b-y),(a-x)+(b-y)};
    };
    District result;
    const auto right=2.*local.width,bottom=2.*local.height;
    result.polygon={{0,0},{right,0},{right,bottom},{0,bottom}};
    for (int k=0;k<action.order;++k) {
        const auto a=turn(1,0,k),b=turn(0,1,k);
        for (const auto wall : {Side{a,right-origin.x},Side{a*(-1),origin.x},
            Side{b,bottom-origin.y},Side{b*(-1),origin.y}}) {
            const auto limit=wall.limit+wall.normal.Dot(origin);
            const auto duplicate=std::ranges::find_if(result.sides,[&](const Side& s) {
                return (wall.normal-s.normal).Norm()<1.e-8;
            });
            if (duplicate==result.sides.end()) result.sides.push_back({wall.normal,limit});
            else duplicate->limit=std::min(duplicate->limit,limit);
        }
    }
    for (auto wall : result.sides) result.Clip(wall);
    return result;
}

// Members of one team occupy neighbouring angular districts. Every other
// team uses the same member indices. A rotation maps a whole district,
// including its two channels, independently from the representative.
std::vector<PrimaryIsland> CorrespondingIslands(const HeightField& map,const StartPlan& schedule,
    int target,std::uint32_t seed)
{
    const auto& action=map.symmetry;
    const auto& coasts=schedule.coasts;
    const int count=int(coasts.size()),order=action.order;
    const auto center=action.center;
    const auto origin=SharedCenter(map);
    const auto frame=CommonInterior(map);
    if (count==1) return {Mass(map,frame,origin,target,coasts[0].population,seed,true)};
    if (!count || count%order) throw std::logic_error("unequal island cohorts in a symmetric water plan");
    const int members=count/order;
    const auto minSide=std::min(map.LocalSize().width,map.LocalSize().height);
    // A half turn or grid-axis mirror can exchange both ends of one
    // orthogonal deck. A diagonal mirror exchanges the deck axes instead.
    const bool exchange=action.Reflection() && Direction[action.Facing(1)].y!=0;
    constexpr auto pi=std::numbers::pi;
    const double step=2*pi/count;
    const auto salt=CoordinateHash(count,order,seed);
    // Put an opposed residential sector over a grid axis, so a half-turn
    // has a real landing at either end of a through-centre crossing.
    double first=pi/2*(salt%4)+((salt>>8)%1001/1000.-.5)*std::min(.32,step*.32);
    if (order==8) first+=step/2;
    if (action.Reflection()) {
        const auto site=coasts.front().site;
        auto n=site-action.Map(site);
        if (n==Point{}) n=center+Point{1,2}-action.Map(center+Point{1,2});
        first=std::atan2(n.y,n.x)-step*(members-1)/2;
    }
    std::vector<UV> rays;
    for (int k=0;k<order;++k) for (int m=0;m<members;++m) {
        const auto theta=first+step*m;
        const auto [x,y]=action.Project(action.sum*.5+std::cos(theta),action.sum*.5+std::sin(theta),k);
        const auto v=UV{x-y,x+y-action.sum};
        rays.push_back(v*(1/v.Norm()));
    }
    // A spoke reaches the shared land along a grid axis. Intersect the
    // inner radial cut (including a dry apron) with the nearer inset side
    // of each sector. Their transverse offset must fit inside the common
    // radius with a shoulder at both shores. Otherwise keep the centre
    // open and give every sector a crossing to its angular neighbour.
    const int radius=std::clamp(minSide/8,std::max(8,order*2),25);
    const auto spokesFit=[&] {
        const double inset=CoastInset/std::numbers::sqrt2;
        const double reach=radius+2*inset+BankApproach::Apron;
        const double half=step/2;
        for (int m=0;m<members;++m) {
            int k=0;
            for (;k<order;++k) {
                const auto ray=rays[k*members+m];
                const auto x=std::abs(ray.x+ray.y),y=std::abs(ray.y-ray.x);
                const double tilt=std::atan2(std::min(x,y),std::max(x,y));
                if (tilt<=half) continue;
                const double offset=(reach*std::sin(tilt-half)+inset*std::cos(tilt))/std::cos(half);
                if (offset+2*BankApproach::HalfWidth>radius) break;
            }
            if (k==order) return true;
        }
        return false;
    };
    std::optional<PrimaryIsland> transfer;
    if (schedule.connectivity>=WaterPlan::FullConnectivity && (exchange || (order>2 && spokesFit()))) {
        transfer=Mass(map,frame,origin,int(std::lround(pi*radius*radius)),0,seed^0x43e51a62u,true);
        target-=transfer->area;
    }
    const int quota=target/count;
    std::vector<PrimaryIsland> result;
    result.reserve(count+int(transfer.has_value()));
    for (int m=0;m<members;++m) {
        auto district=frame;
        const auto ray=rays[m];
        const auto cut=[&](UV normal,double distance) {
            const Side side{normal,normal.Dot(origin)+distance};
            district.Clip(side);
            district.sides.push_back(side);
        };
        for (int j=0;j<count;++j) if (j!=m) {
            const auto d=rays[j]-ray;
            cut(d*(1/d.Norm()),0);
        }
        if (transfer) {
            double stop=0;
            for (const auto& rim : transfer->rims) for (auto edge : rim.Edges())
                stop=std::max(stop,(Project(map,edge.high)-origin).Dot(ray));
            cut(ray*(-1),-stop-CoastInset);
        }
        // A shore can use the border outside LocalSize. When the parcel
        // cannot hold its quota, share that margin across the orbit. Keep
        // a rounding unit and one water cell inside the physical diamond.
        // The inter-island gap must still fit a native channel after both
        // banks round. Projection magnifies distances by sqrt(2).
        district.Measure();
        if (district.area<2.*quota) {
            const auto local=map.LocalSize();
            const int x=2*local.left,y=2*local.top;
            const int right=2*(map.Width()-1)-x,bottom=2*map.Height()-1-y;
            const int margin=std::min({x,y,right-2*local.width,bottom-2*local.height});
            const int apron=std::max(0,margin-2);
            for (std::size_t j=0;j<frame.sides.size();++j)
                district.sides[j].limit+=CoastInset-1.+apron;
            constexpr double halfChannel=(ShoreClearance*std::numbers::sqrt2+2)/2;
            for (auto& wall : std::span(district.sides).subspan(frame.sides.size(),count-1))
                wall.limit+=CoastInset-halfChannel;
            // Mass clips the original half-planes with the final inset.
            // Start that clip at the physical rim, not the old parcel.
            district.polygon={{double(-x),double(-y)},{double(right),double(-y)},
                {double(right),double(bottom)},{double(-x),double(bottom)}};
        }
        result.push_back(Mass(map,std::move(district),origin+ray*(minSide*.60),quota,
            coasts[m].population,CoordinateHash(m,0,seed)));
    }
    for (int k=1;k<order;++k) for (int m=0;m<members;++m) {
        const auto& original=result[m];
        auto& peer=result.emplace_back(PrimaryIsland{action.Map(original.center,k),coasts[k*members+m].population,quota,0,{}});
        for (const auto& rim : original.rims) peer.rims.push_back(action.Image(rim,k));
        peer.area=RegionArea(map,RegionInterior(peer.rims,map.Extent()));
        if (action.Exact() && peer.area!=original.area)
            throw std::runtime_error("corresponding island clipped by the edge of the map");
    }
    if (transfer) result.push_back(std::move(*transfer));
    return result;
}
}

std::vector<PrimaryIsland> AllocateIslandSpace(const HeightField& map,const StartPlan& schedule,
    int target,int allowance,std::uint32_t seed)
{
    if (map.symmetry.Enabled()) return CorrespondingIslands(map,schedule,target,seed);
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
