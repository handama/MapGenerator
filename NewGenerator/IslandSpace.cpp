#include "WaterPlan.h"
#include "RegionalPlan.h"
#include "FreeHighways.h"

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

UV Turn(UV v,double angle)
{
    const auto c=std::cos(angle),s=std::sin(angle);
    return {v.x*c-v.y*s,v.x*s+v.y*c};
}

// One continuous envelope per owner. Each stroke station is a disk
// joined to the common core by its two outside tangents. Intersecting
// that hull with a ray gives a side, a rounded end or the core itself.
// Uniting those profiles before quantisation leaves no internal shores.
struct CoastSketch {
    struct Lobe {
        UV axis;
        double distance,radius,along,across;
        double Reach(UV ray,double core) const {
            const auto u=ray.Dot(axis),v=std::abs(ray.Cross(axis));
            if (u<=along) return core;
            if (v*(distance+radius*along)>=u*radius*across)
                return core/(along*u+across*v);
            return distance*u+std::sqrt(std::max(0.,radius*radius-distance*distance*v*v));
        }
    };
    double core;
    std::vector<Lobe> lobes;
    std::optional<UV> facingBank{};
    double shoulder=0; // radius of the inner coast and its continuous dry apron, in UV
    void Add(const MapSymmetry& action,UV p,double radius,bool shared) {
        const auto distance=p.Norm();
        if (distance+radius<=core) return;
        const auto along=(core-radius)/distance;
        const auto across=std::sqrt(std::max(0.,1-along*along));
        const auto mid=action.sum*.5;
        for (int k=0;k<(shared ? action.order : 1);++k) {
            const auto [x,y]=action.Project(mid+(p.x+p.y)*.5,mid+(p.y-p.x)*.5,k);
            lobes.push_back({UV{x-y,x+y-action.sum}*(1/distance),distance,radius,along,across});
        }
    }
    double Reach(UV q) const {
        const auto length=q.Norm();
        if (length==0) return core;
        const auto ray=q*(1/length);
        double reach=core;
        for (const auto& lobe : lobes) reach=std::max(reach,lobe.Reach(ray,core));
        return reach;
    }
};

struct Archipelago {
    static constexpr int Mainland=-1,Transfer=-2;
    double water,cliffs;
    std::uint32_t seed;
    double Unit(int stroke,int detail) const {
        return CoordinateHash(stroke,detail,seed^0x63757065u)/4294967296.;
    }
    const FreeComposition& art;
    CoastSketch Draw(const HeightField& map,UV outward,int owner) const {
        const bool shared=owner<0;
        const int id=owner==Mainland ? 0 : owner;
        const auto& action=map.symmetry;
        const double size=std::min(map.Width(),map.Height());
        const auto project=[&](FreeComposition::Knot p) {
            return UV{p.x-p.y,p.x+p.y-action.sum}*(1/size);
        };
        // Keep each host's bends, tips and joining lobes in the same
        // frame. Fit the whole host, not its individual strokes, to the
        // district available between the two navigable channels.
        UV centre{};
        double weight=0;
        for (const auto& line:art.strokes) if (line.owner==id)
            for (auto p:line.path) {centre=centre+project(p)*p.r;weight+=p.r;}
        if (!shared && !weight) throw std::runtime_error("island has no composition strokes");
        if (shared) centre={};
        else centre=centre*(1/weight);
        const double turn=shared ? 0 : std::atan2(outward.y,outward.x)-std::atan2(centre.y,centre.x);
        const double factor=shared ? 1. : 1.45+.3*water;
        CoastSketch sketch{owner==Transfer ? .28 : owner==Mainland ? .54-.12*water : .46+.06*cliffs,{}};
        for (const auto& line:art.strokes) if (line.owner==id) for (auto p:line.path) {
            const auto q=Turn(project(p)-centre,turn)*factor;
            const double radius=p.r/art.scale*factor;
            if (q.Norm()+sketch.core<=radius) sketch.core=radius;
            else sketch.Add(action,q,radius,owner==Mainland && art.coastMode==12);
        }
        return sketch;
    }
};

PrimaryIsland Mass(const HeightField& map,District district,UV aim,int quota,int players,std::uint32_t seed,
    int growthRadius,const CoastSketch& sketch={},bool shared=false)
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
    // A sector centroid is pulled toward a narrow tongue. For a single
    // household prefer the centre of its largest inscribed circle if the
    // existing centre loses growth room. An optimum of (x,y,r) meets
    // three supporting planes. All normals have unit length in UV.
    UV center=land.centroid;
    const auto room=[&](UV p) {
        double r=std::numeric_limits<double>::infinity();
        for (const auto& wall : land.sides) r=std::min(r,wall.Gap(p));
        return r;
    };
    const double grow=growthRadius*std::numbers::sqrt2;
    if (players==1 && !shared && room(center)<grow) {
        double best=room(center);
        const auto& sides=land.sides;
        for (std::size_t i=0;i<sides.size();++i) for (std::size_t j=0;j<i;++j)
            for (std::size_t k=0;k<j;++k) {
                const auto a=sides[i].normal-sides[k].normal,b=sides[j].normal-sides[k].normal;
                const auto d=a.Cross(b);
                if (std::abs(d)<1.e-8) continue;
                const double u=sides[i].limit-sides[k].limit,v=sides[j].limit-sides[k].limit;
                const UV p{(u*b.y-v*a.y)/d,(a.x*v-b.x*u)/d};
                const double r=room(p);
                if (r>best) { best=r; center=p; }
            }
    }
    const auto motion=aim-center;
    double blend=1;
    const double clearance=std::sqrt(2.*quota/std::numbers::pi);
    for (const auto& side : land.sides) if (const auto speed=side.normal.Dot(motion); speed>0)
        blend=std::min(blend,std::max(0.,side.Gap(center)-clearance)/speed);
    const auto origin=center+motion*blend;
    const auto bank=sketch.facingBank.value_or(origin)-origin;
    const double bankLength2=bank.Dot(bank);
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
            const double tide=.09*std::cos(3*theta+a)+.065*std::cos(5*theta+b)
                +.04*std::sin(7*theta+c)+.027*std::cos(11*theta+d);
            return sketch.lobes.empty() ? 1+tide : sketch.Reach(q)*(1+.65*tide);
        }
        const auto theta=std::atan2(q.y,q.x)-mirror;
        const auto angle=theta*action.order;
        const auto tide=action.Reflection() ? .10*std::cos(3*theta)*std::cos(a)+.08*std::cos(5*theta)*std::sin(b)
            +.055*std::cos(7*theta)*std::cos(c)+.04*std::cos(11*theta)*std::sin(d)
            : .07*std::cos(angle+a)+.05*std::sin(2*angle+b)+.025*std::cos(3*angle+c);
        return sketch.Reach(q)*(1+.65*tide);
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
            double rank=std::pow(budget,.4)/shape(q);
            // At an inner sea, allocate the dry band before competing
            // for the remaining land with outward headlands. Distances
            // inside the shoulder still increase outwards from the core.
            if (sketch.shoulder>0.) rank=q.Norm()<=sketch.shoulder
                ? q.Norm()/sketch.shoulder-1. : rank*(1.-sketch.shoulder/q.Norm());
            if (players==1 && !shared) {
                // Allocate a round interior before spending land on arms.
                // Beyond that catchment keep the original radial noise.
                const auto weight=q.Norm()/grow;
                if (weight<=1.) rank=std::min(rank,weight*std::min(1.,grow/clearance));
            }
            sites.push_back({rank,{x,y}});
        }
    }
    const int area=std::min(quota,int(sites.size()));
    if (area<std::max(1,players)*MapGenControls::MinimumStartingArea)
        throw std::runtime_error("primary island cannot hold its required starting cores");
    const auto rank=[](const Sample& s) { return std::pair{s.radius,s.p}; };
    const auto at=std::ranges::min_element(sites,{},rank)->p;
    // A headland shares the quota, never the role of settlement centre.
    // Keep the original centre even when the tip falls on an exact cell
    // and the geometric centre falls between cells.
    // Do not reshape a bank that already contains the projected
    // landing. Compare the rank of its shoulders with the land quota.
    const auto needsBank=[&] {
        if (bankLength2==0) return false;
        constexpr double shoulder=BankApproach::HalfWidth*std::numbers::sqrt2;
        double required=0;
        for (const auto& site : sites)
            if ((Project(map,site.p)-*sketch.facingBank).Norm()<=shoulder)
                required=std::max(required,site.radius);
        return std::ranges::count_if(sites,[&](const auto& s){return s.radius<=required;})>area;
    };
    if (needsBank()) {
        const double width=(BankApproach::Apron+BankApproach::HalfWidth)*std::numbers::sqrt2;
        for (auto& site : sites) {
            const auto q=Project(map,site.p)-origin;
            const auto along=std::clamp(q.Dot(bank)/bankLength2,0.,1.);
            const double weight=(q-bank*along).Norm()/width;
            if (weight<=1.) site.radius=std::min(site.radius,weight*std::min(1.,width/clearance));
        }
    }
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
District CommonInterior(const MapDomain& map,bool useApron=false)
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
    // Intersect every image of the physical apron as well. A single
    // minimum inset needlessly cuts off the short sides of LocalSize.
    const auto left=useApron ? 2.-2*local.left : 0.;
    const auto top=useApron ? 2.-2*local.top : 0.;
    const auto right=useApron ? 2.*(map.Width()-1-local.left)-2 : 2.*local.width;
    const auto bottom=useApron ? 2.*(map.Height()-local.top)-3 : 2.*local.height;
    result.polygon={{left,top},{right,top},{right,bottom},{left,bottom}};
    for (int k=0;k<action.order;++k) {
        const auto a=turn(1,0,k),b=turn(0,1,k);
        for (const auto wall : {Side{a,right-origin.x},Side{a*(-1),origin.x-left},
            Side{b,bottom-origin.y},Side{b*(-1),origin.y-top}}) {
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

// A continuous coast can enclose an inland sea. Where two teams own
// opposite banks the same dry band opens at both ends of the mirror
// axis. A shared landfall occupies part of one end, never the middle of
// the sea. The crossing survey still decides on the actual bridge sites.
std::vector<PrimaryIsland> CoastalBelt(const HeightField& map,const StartPlan& schedule,
    const Archipelago& sea,const District& frame,int target,int growthRadius,int highways,
    double radius,bool transfer)
{
    const auto& action=map.symmetry;
    const auto origin=SharedCenter(map);
    const auto mid=action.sum*.5;
    const auto extent=map.Extent();
    const bool divided=schedule.coasts.size()==2;
    const int players=int(schedule.slots.size());
    const double limit=radius*1.15;
    auto basin=PlanCentralRims(map,int(std::numbers::pi*radius*radius),ShoreClearance,
        sea.seed^0x62616e6bu,true,{},[&](Point p) {return limit-std::hypot(p.x-mid,p.y-mid);});
    // Allocate the enclosing bank only. Interior noise pockets are not
    // surveyed islands and must not be copied into every sector.
    std::erase_if(basin,[&](const Contour& rim) {
        return TwiceDirectedArea(rim.Edges())>=0 || !Covers(std::span(&rim,1),action.center);
    });
    if (basin.size()!=1) throw std::runtime_error("inner sea lost its central basin");
    auto inlet=basin;
    for (int k=1;k<action.order;++k)
        inlet=CombineRegionRims(inlet,action.Images(basin,k),RimOperation::Join,false);
    // Overlapping images can trap tiny dry holes between lobes. Keep the
    // single outer bank, just as interior noise pockets were excluded above.
    std::erase_if(inlet,[&](const Contour& rim) { return TwiceDirectedArea(rim.Edges())>=0; });
    if (inlet.size()!=1 || !Covers(inlet,action.center))
        throw std::runtime_error("inner sea has disconnected banks");

    // Return the basin and the two channel allowances to the envelope
    // budget. They will be subtracted from the same outer shoreline.
    const int pool=RegionArea(map,RegionInterior(inlet,extent));
    const int width=std::max(2*ShoreClearance,growthRadius)+ShoreClearance;
    const int mouths=divided ? (transfer ? 3 : 2) : 0;
    const int sailing=mouths*2*ShoreClearance*int(std::sqrt((target+pool)/std::numbers::pi)-radius);
    auto sketch=sea.Draw(map,{},Archipelago::Mainland);
    sketch.shoulder=(limit+width)*std::numbers::sqrt2;
    auto outer=Mass(map,frame,origin,target+pool+sailing,players,sea.seed,growthRadius,sketch,true);
    auto belt=CombineRegionRims(outer.rims,inlet,RimOperation::Subtract);
    if (belt.size()!=2) throw std::runtime_error("inner sea crosses the residential shore");
    const auto island=[&](std::vector<Contour> rims,int population,int quota) {
        const auto spans=RegionInterior(rims,extent);
        const auto focus=RoomCentre(spans,action.center,2*BankApproach::Apron);
        if (!focus) throw std::runtime_error("coastal belt has no dry interior");
        PrimaryIsland land{*focus,population,quota,RegionArea(map,spans),std::move(rims)};
        land.sound=true;
        return land;
    };
    if (!divided) return {island(std::move(belt),players,target)};

    const auto base=action.center+Point{1,2};
    auto direction=base-action.Map(base);
    const auto goal=schedule.coasts.front().site;
    if (goal!=action.Map(goal)) direction=goal-action.Map(goal);
    const auto normal=UV{double(direction.x),double(direction.y)}*(1./std::hypot(direction.x,direction.y));
    const double sign=sea.Unit(0,17)<.5 ? 1. : -1.;
    const double landing=std::max(double(BankApproach::DryDepth(highways)+BankApproach::HalfWidth),
        radius*(.23+.12*sea.Unit(1,17)));
    const double phase=sea.Unit(2,17)*2*std::numbers::pi;
    // Intersect the original row intervals with the two sides of the
    // sound. Its two tips can turn independently. Opposite residential
    // banks are images, including their narrowed approach to the water.
    std::vector<RegionSpan> home,shared;
    for (auto row:RegionInterior(belt,extent)) for (int x=row.first;x<row.past;++x) {
        const UV offset{x-mid,row.y-mid};
        const double across=normal.Dot(offset),along=sign*normal.Cross(offset);
        const double bend=std::sin(phase+along/(2*ShoreClearance));
        const double span=ShoreClearance+2.*bend+(along>0 ? 0. : 2.);
        const bool common=transfer && along<0;
        const double edge=landing+1.5*bend;
        if (across>=(common ? edge+2*span : span)) home.push_back({row.y,x,x+1});
        if (common && std::abs(across)<=edge) shared.push_back({row.y,x,x+1});
    }
    const auto outline=[](std::vector<RegionSpan> spans) {
        const auto parts=RegionComponents(UnionRegionSpans(std::move(spans)));
        if (parts.empty()) throw std::runtime_error("empty coastal belt after opening the straits");
        const auto main=std::ranges::max_element(parts,{},[](const auto& part) {
            return std::accumulate(part.begin(),part.end(),0,[](int n,RegionSpan r){return n+r.past-r.first;});
        });
        auto rims=OutlineRegionSpans(*main,true);
        if (rims.size()!=1) throw std::runtime_error("coastal belt lost its continuous shore");
        return rims;
    };
    std::optional<PrimaryIsland> relay;
    if (transfer) {
        relay=island(outline(std::move(shared)),0,0);
        relay->target=relay->area;
        target-=relay->area;
    }
    auto first=island(outline(std::move(home)),players/2,target/2);
    auto second=first;
    second.center=action.Map(first.center);
    second.rims=action.Images(first.rims);
    std::vector<PrimaryIsland> result;
    result.push_back(std::move(first));
    result.push_back(std::move(second));
    if (relay) result.push_back(std::move(*relay));
    return result;
}

// Members of one team occupy neighbouring angular districts. Every other
// team uses the same member indices. A rotation maps a whole district,
// including its two channels, independently from the representative.
// One native four-way junction can serve four inhabited banks. The
// outer islands may have completely independent outlines. Exact layouts
// additionally need an entire four-arm orbit in their physical frame.
bool RoadHub(const MapDomain& map,const StartPlan& schedule,std::uint32_t seed,int highways)
{
    const auto& action=map.symmetry;
    const auto& coasts=schedule.coasts;
    const bool free=!action.Enabled();
    if (schedule.connectivity<WaterPlan::FullConnectivity || action.Reflection() ||
        (free ? coasts.size()!=Direction.size() : action.order!=int(Direction.size()))) return false;
    if (free && !std::ranges::all_of(coasts,[&](const auto& c) {
        return c.population==coasts.front().population && c.link==coasts.front().link;
    })) return false;
    // When several homes share each of four shores, a high traffic
    // budget can buy a common interchange even for a bent road style.
    return FreeHighwayStyle(seed,highways)=="cross" || (coasts.size()==Direction.size() &&
        schedule.slots.size()>coasts.size() && HighwayCapacity(map,highways)>=3);
}

std::vector<PrimaryIsland> RadialIslands(const HeightField& map,const StartPlan& schedule,
    int target,int growthRadius,std::uint32_t seed,int water,int cliffs,RegionalPlan& drawing,int highways)
{
    const auto& action=map.symmetry;
    const auto& coasts=schedule.coasts;
    const int count=int(coasts.size()),order=action.order;
    const auto center=action.center;
    const auto origin=SharedCenter(map);
    const auto frame=CommonInterior(map);
    const Archipelago sea{water/100.,cliffs/100.,seed,drawing.composition};
    const auto minSide=std::min(map.LocalSize().width,map.LocalSize().height);
    const double tide=.45*sea.water+.40*(sea.art.inlet-.061)/.031+.15*(1-sea.cliffs);
    const bool connected=schedule.connectivity>=WaterPlan::FullConnectivity;
    const bool exchange=action.Reflection() && Direction[action.Facing(1)].y!=0;
    // A half-turn cannot exchange the landings of a single off-centre
    // deck. The mirrored banks can meet directly or via a common cape.
    const bool paired=count==2 && schedule.byIsland && action.Reflection();
    const bool crater=count==1 && sea.art.land==8 && water>0;
    if ((count==1 || paired) && int(schedule.slots.size())>=order &&
        (crater || (water>=40 && tide>=.60))) {
        const double apron=2*(growthRadius+ShoreClearance);
        const double room=(minSide-CoastInset)/std::numbers::sqrt2-apron;
        const double wanted=minSide*(.14+.22*(crater ? sea.water : tide));
        const double radius=std::min(wanted,room/1.15);
        const bool transfer=paired && connected && (exchange || sea.Unit(0,18)<tide);
        const double required=std::numbers::pi*growthRadius*growthRadius*schedule.slots.size();
        if (radius>=std::max(3.*ShoreClearance,apron*.65) && target>=required) {
            drawing.selection.requested=drawing.arrangement=paired ? "divided-belt" : "inland-sea";
            return CoastalBelt(map,schedule,sea,frame,target,growthRadius,highways,radius,transfer);
        }
    }
    if (count==1) {
        const auto sketch=sea.Draw(map,{},Archipelago::Mainland);
        drawing.selection.requested=drawing.arrangement="joined-headlands";
        return {Mass(map,frame,origin,target,coasts[0].population,seed,growthRadius,sketch,true)};
    }
    if (!count || count%order) throw std::logic_error("unequal island cohorts in a symmetric water plan");
    const int members=count/order;
    // A half turn or grid-axis mirror can exchange both ends of one
    // orthogonal deck. A diagonal mirror exchanges the deck axes instead.
    constexpr auto pi=std::numbers::pi;
    const double step=2*pi/count;
    const auto salt=CoordinateHash(count,order,seed);
    // One orbit of banks feeds the junction. The other members of
    // each team can live on additional islands beyond that bank.
    const bool junction=RoadHub(map,schedule,seed,highways);
    // A crowded frame has little freedom to spread the seats. Allow
    // larger angular offsets where the outer banks have room to turn.
    const double room=std::clamp(1.-2.*target/(pi*minSide*minSide),0.,1.);
    const double spread=1+room*(.22*sea.Unit(members,12)-.12-.13*tide);
    // Put an opposed residential sector over a grid axis, so a half-turn
    // has a real landing at either end of a through-centre crossing.
    const auto drift=connected ? std::min(.32,step*.32) : step*(.48+.38*tide);
    double first=pi/2*(salt%4)+((salt>>8)%1001/1000.-.5)*drift;
    // A shared road axis has to fall inside the facing bank, not in
    // the channel between two members. Keep the angular jitter inside
    // the sector and let the other members spread around that bank.
    if (junction) first+=step*(spread-1)*(members-1)*.5;
    else if (count==8) first+=step/2;
    if (action.Reflection()) {
        const auto site=coasts.front().site;
        auto n=site-action.Map(site);
        if (n==Point{}) n=center+Point{1,2}-action.Map(center+Point{1,2});
        first=std::atan2(n.y,n.x)-step*(members-1)/2;
    }
    std::vector<UV> rays;
    for (int k=0;k<order;++k) for (int m=0;m<members;++m) {
        const auto theta=first+step*(m+(spread-1)*(m-(members-1)*.5));
        const auto [x,y]=action.Project(action.sum*.5+std::cos(theta),action.sum*.5+std::sin(theta),k);
        const auto v=UV{x-y,x+y-action.sum};
        rays.push_back(v*(1/v.Norm()));
    }
    // A spoke reaches the shared land along a grid axis. Intersect the
    // inner radial cut (including a dry apron) with the nearer inset side
    // of each sector. Their transverse offset must fit inside the common
    // radius with a shoulder at both shores. Otherwise keep the centre
    // open and give every sector a crossing to its angular neighbour.
    const int radius=std::clamp(int(std::lround(minSide*(.105+.05*(1-tide)))),std::max(8,order*2),25);
    const auto spokesFit=[&] {
        const double inset=CoastInset/std::numbers::sqrt2;
        // A tangent to the centre island has zero dry run. Even in a
        // circular envelope a landing needs a chord long enough for the
        // full approach. Measure both shores at the requested road depth.
        const double depth=BankApproach::DryDepth(highways);
        const double reach=radius+2*inset+depth;
        const double usable=std::sqrt(std::max(0.,radius*radius-depth*depth/4));
        const double half=step*.5*std::min(spread,1-(members-1)*(spread-1));
        for (int m=0;m<members;++m) {
            int k=0;
            for (;k<order;++k) {
                const auto ray=rays[k*members+m];
                const auto x=std::abs(ray.x+ray.y),y=std::abs(ray.y-ray.x);
                const double tilt=std::atan2(std::min(x,y),std::max(x,y));
                if (tilt<=half) continue;
                const double offset=(reach*std::sin(tilt-half)+inset*std::cos(tilt))/std::cos(half);
                if (offset+2*BankApproach::HalfWidth>usable) break;
            }
            if (k==order) return true;
        }
        return false;
    };
    // A reflection that exchanges the two deck axes needs the shared
    // transfer site for full connectivity. Keep that topology intact.
    std::vector<PrimaryIsland> result;
    std::optional<PrimaryIsland> transfer;
    if (connected && (exchange || ((junction || (order>2 && sea.art.hub)) && spokesFit()))) {
        transfer=Mass(map,frame,origin,int(std::lround(pi*radius*radius)),0,seed^0x43e51a62u,growthRadius,
            sea.Draw(map,{},Archipelago::Transfer),true);
        transfer->roadHub=junction;
        target-=transfer->area;
    }
    const int quota=target/count;
    // The same opening can narrow into a channel or widen into a
    // navigable inner sea. Reserve the growth diameter first. A pair of
    // opposed coasts must still admit a crossing on the common axis.
    const auto diameter=2*(growthRadius+ShoreClearance)*std::numbers::sqrt2;
    const double depth=std::max(0.,minSide-2*CoastInset-diameter);
    const double opening=transfer || (count==2 && connected) ? 0.
        : std::min(depth,minSide*room*std::max(0.,tide-.24));
    const bool sound=opening>=2*CoastInset && count>2;
    drawing.selection.requested=drawing.arrangement=transfer ? "island-hub" : sound ? "inner-sea"
        : schedule.byIsland ? "team-capes" : members>1 ? "island-chains" : "facing-capes";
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
        } else if (opening>0) cut(ray*(-1),-opening);
        // A shore can use the border outside LocalSize. When the parcel
        // cannot hold its quota, share that margin across the orbit. Keep
        // a rounding unit and one water cell inside the physical diamond.
        // The inter-island gap must still fit a native channel after both
        // banks round. Projection magnifies distances by sqrt(2).
        district.Measure();
        const double withShore=std::sqrt(2.*quota/std::numbers::pi)+CoastInset;
        District inset;
        inset.polygon=district.polygon;
        for (auto wall : district.sides) {
            wall.limit-=CoastInset;
            inset.Clip(wall);
        }
        inset.Measure();
        if (inset.area<2.*quota || district.area<std::numbers::pi*withShore*withShore) {
            const auto local=map.LocalSize();
            const int x=2*local.left,y=2*local.top;
            const int right=2*(map.Width()-1)-x,bottom=2*map.Height()-1-y;
            const auto full=CommonInterior(map,true);
            for (std::size_t j=0;j<frame.sides.size();++j)
                district.sides[j].limit=full.sides[j].limit+CoastInset;
            constexpr double halfChannel=(ShoreClearance*std::numbers::sqrt2+2)/2;
            for (auto& wall : std::span(district.sides).subspan(frame.sides.size(),count-1))
                wall.limit+=CoastInset-halfChannel;
            // Mass clips the original half-planes with the final inset.
            // Start that clip at the physical rim, not the old parcel.
            district.polygon={{double(-x),double(-y)},{double(right),double(-y)},
                {double(right),double(bottom)},{double(-x),double(bottom)}};
        }
        const double reach=minSide*(.47+.16*tide+.13*sea.Unit(m,13))+.25*opening;
        const auto aim=origin+Turn(ray,step*.24*room*(sea.Unit(m,14)-.5))*reach;
        auto sketch=sea.Draw(map,ray,m);
        // Give the facing banks breadth before the actual deck survey.
        // No bridge centreline or foundation is chosen by this drawing.
        if (transfer) sketch.Add(action,ray*(-.58),.33,false);
        if (transfer && transfer->roadHub && (m==0 || !action.Enabled())) {
            // Aim the serving coast at the actual face of the transfer
            // island. Leave two shore clearances in the sea, then one
            // dry approach before the centre of the terminal lobe.
            const auto hub=transfer->center;
            const auto u=*std::ranges::max_element(Direction,{},[&](Point v){
                return ray.Dot(Project(map,hub+v)-origin);
            });
            int shore=0;
            for (const auto& rim : transfer->rims) for (auto edge : rim.Edges()) {
                const auto v=edge.high-hub;
                if (std::abs(v.x*u.y-v.y*u.x)<=BankApproach::HalfWidth)
                    shore=std::max(shore,v.x*u.x+v.y*u.y);
            }
            const int end=shore+2*ShoreClearance+BankApproach::DryDepth(highways);
            sketch.facingBank=Project(map,hub+Point{u.x*end,u.y*end});
        }
        for (int j=0;j<count;++j) {
            if (j==m || coasts[j].link!=coasts[m].link || (transfer && j>=members)) continue;
            if (ray.Dot(rays[j])<std::cos(std::min(pi,step*1.25))) continue;
            const auto d=rays[j]-ray;
            sketch.Add(action,d*(.56/d.Norm()),.32,false);
        }
        result.push_back(Mass(map,std::move(district),aim,quota,coasts[m].population,
            CoordinateHash(m,0,seed),growthRadius,sketch));
        result.back().sound=sound;
    }
    for (int k=1;k<order;++k) for (int m=0;m<members;++m) {
        const auto& original=result[m];
        auto& peer=result.emplace_back(PrimaryIsland{action.Map(original.center,k),coasts[k*members+m].population,quota,0,{}});
        peer.sound=original.sound;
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
    int target,int allowance,int growthRadius,std::uint32_t seed,int water,int cliffs,RegionalPlan& drawing,int highways)
{
    // A single continent has a single outer shore in either frame.
    // A basin in its interior does not require a paired coastline.
    if (map.symmetry.Enabled() || schedule.coasts.size()==1 || RoadHub(map,schedule,seed,highways))
        return RadialIslands(map,schedule,target,growthRadius,seed,water,cliffs,drawing,highways);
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
    const Archipelago sea{water/100.,cliffs/100.,seed,drawing.composition};
    const auto origin=SharedCenter(map);
    std::vector<PrimaryIsland> result;
    for (int i=0;i<n;++i) {
        const auto sketch=sea.Draw(map,diagram.sites[i]-origin,i);
        result.push_back(Mass(map,std::move(parcels[i]),diagram.sites[i],quotas[i],coasts[i].population,
            CoordinateHash(i,0,seed),growthRadius,sketch));
    }
    return result;
}
}
