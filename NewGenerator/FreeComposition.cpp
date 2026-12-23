#include "FreeComposition.h"
#include "FreeHighways.h"
#include "FixedSpaceProjection.h"
#include "GroundBridge.h"
#include "MapObjects.h"
#include "TerrainRules/CliffRules.h"
#include "StudioRandom.h"
#include "WaterPlan.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>
#include <stdexcept>

namespace NewGenerator
{
namespace {
constexpr double pi=std::numbers::pi;
struct V {
    double x,y;
    V operator+(V b) const {return {x+b.x,y+b.y};}
    V operator-(V b) const {return {x-b.x,y-b.y};}
    V operator*(double t) const {return {x*t,y*t};}
    V side() const {return {-y,x};}
};
V polar(double a) {return {std::cos(a),std::sin(a)};}
V mix(V a,V b,double t) {return a*(1-t)+b*t;}
struct Random : StudioRandom {
    using StudioRandom::StudioRandom;
    int pick(std::initializer_list<double> weights) {
        double total=0;
        for (auto w:weights) total+=w;
        double draw=total*(*this)();
        int i=0;
        for (auto w:weights) {
            if (draw<w) return i;
            draw-=w;
            ++i;
        }
        throw std::logic_error("empty composition domain");
    }
};
}
void FreeComposition::Draw(const HeightField& map,std::uint32_t seed,int cliffs,int water,int wave,
    int players,int connectivity,int islands,bool inward,bool forceInward,double dirX,double dirY,bool catchment,double homeRadius)
{
    const auto& group=map.symmetry;
    dimensions={map.Width(),map.Height()};
    const int n=group.order;
    const double mid=group.sum*.5;
    scale=std::min(map.Width(),map.Height())/std::numbers::sqrt2;
    grain=.55+.009*wave;
    const auto image=[&](V a,int k) {
        const auto [x,y]=group.Project(mid+a.x*scale,mid+a.y*scale,k);
        return V{(x-mid)/scale,(y-mid)/scale};
    };
    Random top(seed,"top-level");
    top.kind();
    const double arbitrary=pi*top();
    const double orientations[]={0.,pi/4,pi/2,-pi/4,pi/4,arbitrary};
    double axis=orientations[int(top()*6)]-pi/4;
    using T=MapSymmetry::Transform;
    if (group.Reflection()) axis=group.transform==T::MirrorXY ? -pi/4 :
        group.transform==T::MirrorSum ? -3*pi/4 : group.transform==T::MirrorY ? -pi/2 : -pi;
    const auto unit=polar(axis);
    const auto p=[&](double u,double v){return unit*u+unit.side()*v;};
    const double c=cliffs*.01,w=water*.01;
    // A separated shore, alternating reaches and a cliff-lined coast
    // are three relations on the same river, lake or island footprint.
    if (water && cliffs) {
        const double draw=Random(seed,"shore-contact")();
        shoreContact=draw<c/3 ? 1. : draw<(1.+c)/3 ? .5 : 0.;
    }
    Random shape(seed,"relief-strokes"),branch(seed,"branches"),flow(seed,"hydro-strokes"),relation(seed,"water-relations");
    // Each stream owns one decision. Increasing ore or highways cannot
    // accidentally roll another mountain range.
    if (cliffs) {
        // Higher relief makes a shared upland competitive with separate
        // peaks. It still has to fit the plot and shoreline survey.
        land=Random(seed,"relief-mode")()<.125*(1.+c*c) ? 8 :
            Random(seed,"mountains").choose({7,1,1,2,2,3,3,4,4,5,5,6,6,7});
        growth=Random(seed,"branching").choose({0,0,1,2,3,4,4});
        tiers=1+int(c>.25)+int(c>.65);
    }
    const double span=std::max(std::abs(dirX+dirY)/map.Width(),std::abs(dirX-dirY)/map.Height());
    const int width=int(std::lround(map.Height()*(2*map.Width()-1)*(w<=.6?w/4:.15+.875*(w-.6))*span*.5));
    const bool channel=n==2 && players>=2 && width>=4 && width<=18 && Connectivity::Main(connectivity);
    coastMode=islands;
    if (islands) wet=Islands;
    else if (forceInward) { wet=Inflow; pool={}; }
    else if (water) {
        // All water forms bid once. The narrow domains (two matching
        // inlets, opposed drops, complete catchments) have fewer eligible
        // symmetries and water budgets. Give them a corresponding share
        // when they do fit. An unavailable form consumes no probability.
        const double area=map.Height()*(2*map.Width()-1)*(w<=.6?w/4:.15+.875*(w-.6));
        const double bandRoom=area/(scale*MinimumPlateauSection);
        const bool mirror=n==2 && group.Reflection() && players>=2 && Connectivity::Main(connectivity);
        const double load=area/std::max(1.,scale*scale);
        // Two headwaters have to pay for their own width up to the
        // junction. A wide downstream fan can spend the remaining water.
        // The lower basin can spend the excess past a crossable river.
        // Keep two dry banks with a plot and approach for each member.
        const bool broad=area+players*std::pow(2.*(homeRadius+ShoreClearance),2)<map.Height()*(2*map.Width()-1)
            && scale>=45.;
        const bool fork=mirror && area>=3.*scale*(MinimumPlateauSection-1) && width>=7 && (width<=scale/3 || broad) && scale>=45.;
        const bool mouth=mirror && width>=12 && (width<=scale/3 || broad);
        const bool ring=pool.innerArea>0;
        const bool hollow=pool.limit>0 && land==8 && cliffs>25;
        const bool scattered=area>=n*MinimumMainPlateauArea;
        const double onboard=std::clamp((players/double(n)-1.)/3.,0.,1.);
        const double channelWeight=channel ? 2.+c : mouth ? 2.*w : 0.;
        const double forkWeight=fork ? 5.+2.*onboard : 0.;
        const double falls=inward ? 6.+2.*c : 0.;
        const double fan=catchment ? 3.+c : 0.;
        const double systems=channelWeight+forkWeight+falls+fan;
        const double bays=.5+w, chains=scattered ? 1.-.5*w : 0.;
        const double ponds=scattered ? 1.5-w : 0., sea=2.*w*w;
        const double loop=ring ? 2. : bandRoom>=pi ? 1. : 0.;
        const double split=bandRoom>=2 ? 1. : 0.;
        const double arcs=scattered ? 1. : 0.;
        // A single lake can spend a small quota shared by all sectors.
        const bool basin=hollow || (!scattered && pool.limit);
        const double shores=bays+chains+ponds+sea+loop+split+arcs;
        if (Random(seed,"drainage")() < systems/(systems+shores)) {
            constexpr Water types[]={Through,Fork,Inflow,Watershed};
            wet=types[Random(seed,"river-family").pick({channelWeight,forkWeight,falls,fan})];
            estuary=mouth && (wet==Through || wet==Fork) &&
                (!channel || Random(seed,"outlet-shape")()<std::min(1.,load));
            pool={};
        } else {
            constexpr Water types[]={Bay,Reaches,Lakes,Sea,Loop,Split,Arcs};
            wet=types[Random(seed,"water").pick({bays,chains,ponds,sea,loop,split,arcs})];
            if (wet!=Loop || !ring) {
                if (basin) {
                    pool.innerArea=0;
                    wet=Lakes;
                    // Let a small lake occupy the bottom of a large cut,
                    // leaving a real walkable annulus between successive rims.
                    if (tiers>1 && pool.limit-std::sqrt(area/pi)>=2*MinimumPlateauSection &&
                        Random(seed,"raised-country")()<c) land=8;
                }
                else pool={};
            }
        }
        if (wet!=Inflow && wet!=Through && wet!=Fork && wet!=Watershed) {
            hydro=Random(seed,"tributaries").choose({0,0,0,1,1,2,2,3,3,4});
            if (!land && (hydro==1 || hydro==4)) hydro=0;
        }
    }
    using Path=std::vector<V>;
    std::vector<Path> ridges;
    const auto stroke=[&](Layer layer,auto point,auto radius) {
        Path path;
        constexpr int pieces=38;
        for (int j=0;j<=pieces;++j) path.push_back(point(double(j)/pieces));
        if (layer==Ridge) ridges.push_back(path);
        const bool pointOnly=path[0].x==path[1].x && path[0].y==path[1].y;
        for (int k=0;k<(pointOnly && layer==Valley?1:n);++k) {
            auto& s=strokes.emplace_back(Stroke{layer,{}});
            for (int j=0;j<=(pointOnly?0:pieces);++j) {
                const auto a=image(path[j],k);
                s.path.push_back({mid+scale*a.x,mid+scale*a.y,scale*radius(double(j)/pieces)});
            }
        }
    };
#include "StudioRidges.inl"
#include "StudioWater.inl"
#include "StudioIslands.inl"
    // A winding axis can carry a whole drainage basin, broad relief,
    // or both. Their radii are influences for the normal area survey.
    // Complementary ridges sit between streams, not on top of them.
    Random spiral(seed,"arm-orbit");
    if (!group.Reflection() && n>=2 && !islands && !pool.limit &&
        (wet==Dry || wet==Reaches || wet==Lakes || wet==Arcs || wet==Bay || wet==Sea) &&
        (water || cliffs) && spiral()<1./3) {
        armPitch=(spiral()<.5 ? -1. : 1.)*(1.2+.65*spiral());
        const double start=2*pi*spiral(), eye=.10+.08*spiral();
        // A finite central turn opens gradually into the logarithmic
        // arms. Spend a small water quota on length only while a full
        // bank section still fits. The ridges continue past the mouths.
        const double waterArea=map.Height()*(2*map.Width()-1)*(w<=.6?w/4:.15+.875*(w-.6));
        const double bend=.18;
        // Two opposing banks share the gap between consecutive arms.
        // A tight central coil would be closed into a ring by that gap.
        const double throat=(ShoreClearance+MinimumPlateauSection*.5)/
            (scale*std::sin(pi/n));
        const double core=std::max(eye,std::min(.38,throat*
            std::hypot(1.,armPitch*throat/(throat+bend))));
        const auto arm=[&](Layer layer,double offset,double breadth) {
            const double extent=.88+.19*spiral(),swell=2*pi*spiral();
            const double end=layer==Stream ? std::clamp(core+waterArea/
                (n*scale*(MinimumPlateauSection+1)*std::hypot(1.,armPitch*.7)),.42,extent) : extent;
            stroke(layer,[&](double t) {
                const double r=core+t*(end-core);
                return polar(start+offset+armPitch*std::log((r+bend)/(core+bend)))*r;
            },[&](double t) {
                // Keep the centreline competitive along its full length
                // when the common area threshold narrows all sections.
                return breadth*(1.+.08*std::sin(2*pi*t+swell));
            });
        };
        strokes.clear();
        hydro=0;
        if (water) {
            wet=Reaches;
            arm(Stream,0.,(.08+.2*w)/std::sqrt(n));
        }
        if (cliffs) {
            land=2;
            growth=0;
            arm(Ridge,water ? pi/n : 0.,(.15+.25*c)/std::sqrt(n));
        }
    }
    if (hydro) {
        const double u=relation()*.9,v=relation()*1.8-.9;
        const auto aim=p(u,v);
        struct Site { V a; double river,h,loss; };
        std::vector<Site> sites;
        if (hydro!=4) for (int y=-86;y<=86;++y) for (int x=-86;x<=86;++x) {
            // The studio diamond contains only even-parity samples.
            if ((x+y)%2) continue;
            const auto a=V{(x+y)*.01/std::numbers::sqrt2,(y-x)*.01/std::numbers::sqrt2};
            const auto f=Envelope(mid+a.x*scale,mid+a.y*scale,true,true);
            sites.push_back({a,float(f[Stream]),float(std::min(std::max(f[Ridge],f[Peak]),-f[Valley])),
                .17*std::hypot(a.x-aim.x,a.y-aim.y)});
        }
        const auto locate=[&](auto score) {
            return *std::ranges::min_element(sites,{},[&](const Site& s){return score(s)+s.loss;});
        };
        if (hydro==1) {
            const auto a=locate([](Site s){return 2*std::max(-.24,s.river)-std::clamp(s.h,-.3,.31);}).a;
            const auto dir=polar(pi*relation()-pi/4);
            const double len=.065+.1*relation();
            stroke(Stream,[&](double t){return a+dir*(len*(2*t-1))+dir.side()*(.064*sin(t*5));},
                [](double t){return .072+.029*sin(pi*t);});
        } else if (hydro==2) {
            const auto a=locate([](Site s){return std::abs(s.river+.38)+std::max(0.,s.h);}).a;
            const auto b=locate([&](Site s){return std::abs(s.river-.04)*3+std::hypot(s.a.x-a.x,s.a.y-a.y);}).a;
            const auto normal=polar(std::atan2(a.y-b.y,a.x-b.x)+pi/2)*((relation()-.5)*.37);
            stroke(Stream,[&](double t){return mix(a,b,t)+normal*sin(pi*t);},[](double t){return .04+.046*t;});
        } else if (hydro==3) {
            const auto at=locate([](Site s){return -3*std::min(.235,s.river);});
            stroke(Bar,[&](double){return at.a;},[&](double){return std::clamp(.59*at.river,.045,.125);});
        } else setback=.06+.12*relation();
    }
    // Stretch the finished orbit only when the symmetry commutes with
    // the screen axes. Preserve circular angles for higher-order turns.
    if (n==2 && map.Width()!=map.Height()) {
        const double shortSide=std::min(map.Width(),map.Height());
        for (auto& line:strokes) for (auto& knot:line.path) {
            const double u=(knot.x-knot.y)*map.Width()/shortSide;
            const double v=(knot.x+knot.y-2*mid)*map.Height()/shortSide;
            knot.x=mid+.5*(u+v);
            knot.y=mid+.5*(v-u);
        }
    }
}

std::array<double,FreeComposition::Count> FreeComposition::Envelope(double px,double py,bool water,bool relief) const
{
    std::array<double,Count> f;
    f.fill(-4*scale);
    for (const auto& stroke:strokes) {
        const auto layer=stroke.layer;
        if (layer==Island) continue;
        if ((layer==Bar || layer==Stream) ? !water : !relief) continue;
        double& best=f[layer];
        if (stroke.path.size()==1) {
            const auto& a=stroke.path.front();
            best=std::max(best,a.r-std::hypot(px-a.x,py-a.y));
        }
        for (std::size_t i=1;i<stroke.path.size();++i) {
            const auto& a=stroke.path[i-1];
            const auto& b=stroke.path[i];
            const double x=px-a.x,y=py-a.y,dx=b.x-a.x,dy=b.y-a.y;
            const double t=std::clamp((x*dx+y*dy)/std::max(1.e-12,dx*dx+dy*dy),0.,1.);
            const double r=a.r+t*(b.r-a.r),u=x-t*dx,v=y-t*dy;
            if (r>best && u*u+v*v<(r-best)*(r-best)) best=r-std::sqrt(u*u+v*v);
        }
    }
    for (auto& d:f) d/=scale;
    return f;
}

void FreeComposition::PlanPassages(const HeightField& map,const StartPlan& settlement,
    int highways,int waterArea)
{
    // A closed receiving basin has two real shorelines to cross.
    // Cutting diameters out of the water here destroys its topology.
    if (pool.limit) return;
    const auto& group=map.symmetry;
    const double mid=group.sum*.5;
    const auto add=[&](V at,V dir,double width,bool arterial) {
        for (int k=0;k<group.order;++k) {
            const auto [x,y]=group.Project(at.x,at.y,k);
            const auto [a,b]=group.Project(at.x+dir.x,at.y+dir.y,k);
            const V d{a-x,b-y};
            // A diameter and its reverse are one incision. A symmetric
            // pass may be diagonal even if a highway may not follow it.
            if (std::ranges::none_of(passages,[&](const Passage& s) {
                return std::abs(d.x*s.dy-d.y*s.dx)<1.e-8 &&
                    std::abs((s.x-x)*d.y-(s.y-y)*d.x)<1.e-8;
            })) passages.push_back({x,y,d.x,d.y,width,arterial});
        }
    };
    const bool course=wet==Through || wet==Fork || wet==Inflow || wet==Watershed;
    // On a rectangle a quarter turn is exact on the lattice but not
    // on the playable frame. The extended ends cannot host the other
    // two copies of a shore. Measure turns in their common footprint.
    const bool sharedFrame=group.Exact() && (group.order!=4 || map.Width()==map.Height());
    const bool axial=(sharedFrame || (group.Exact() && !waterArea)) && highways>=50 && !course;
    if (!sharedFrame && highways>=50 && !course && waterArea>0) {
        // A through road cannot be copied to oblique native axes. A large
        // central basin can instead share its approaches with a perimeter
        // road. Use the apothem of the polygon fitting the requested water,
        // leaving room for the turn where two playable axes intersect.
        const int sides=group.order%2 ? 2*group.order : group.order;
        const double radius=std::sqrt(waterArea/(sides*std::tan(pi/sides)));
        const double corner=(std::min(map.Width(),map.Height())-MinimumPlateauSection)*.5;
        // A perimeter road only makes sense if it actually contains
        // the water being drawn. Clipping all outer arms to the polygon
        // turned bays, disconnected arcs and lakes into the same pond.
        // Compare the part of each cross section inside the proposed
        // ring with the part on the playable land outside it.
        double interior=0.,exterior=0.;
        bool enters=false;
        for (const auto& line:strokes) if (line.layer==Stream) for (auto s:line.path) {
            const double d=std::hypot(s.x-mid,s.y-mid);
            enters|=d<radius;
            const double visible=std::clamp(scale+s.r-d,0.,2*s.r);
            const double within=std::clamp(radius+s.r-d,0.,visible);
            interior+=within;
            exterior+=visible-within;
        }
        // Several through roads need a common shore to go around. If
        // the arms actually run into the basin, consolidate their mouths
        // there. A wholly outlying water system keeps its own bearings.
        const bool collect=enters && HighwayCapacity(map,highways)>1;
        if (corner>2*ShoreClearance && radius>corner/2 && (collect || interior>=exterior)) {
            // The inside shoulder is already included in the dry band.
            // Keep one lane radius for the bank's projection, not another
            // full shore setback: a divided road still needs two usable sides.
            const int shoulder=CliffRules::Highway().lanes/2;
            const int band=CliffPortApproach+shoulder;
            perimeter=std::min(corner,radius+band+shoulder);
            add({mid+perimeter,mid},{0,1},band,true);
            if (group.order%2) add({mid-perimeter,mid},{0,-1},band,true);
            // With no perpendicular tangent a pair of native axes cannot
            // turn around this basin on the ring alone. Continue one end
            // of every tangent outwards. Pick the circulation that crosses
            // less of the original ridges, using the same sense on all arms.
            if (std::ranges::none_of(passages,[](const Passage& s){return std::abs(s.dy)<1.e-8;})) {
                const auto cuts=[&](int sign) {
                    double cost=0.;
                    for (const auto& line:passages)
                        for (double t=perimeter*std::tan(pi/sides);;t+=MinimumPlateauSection) {
                            const Point p{int(std::lround(line.x+sign*t*line.dx)),
                                int(std::lround(line.y+sign*t*line.dy))};
                            if (!map.Contains(p)) break;
                            cost+=std::max(0.,Score(p,false));
                        }
                    return cost;
                };
                tangentExit=cuts(1)<=cuts(-1) ? 1 : -1;
            }
        }
    }
    if (axial) {
        // Price both native directions by the length cut out of the actual
        // strokes. Prefer to join valleys over severing their main spine.
        const auto cost=[&](V d) {
            double total=0.;
            for (int t=-int(scale);t<=int(scale);t+=MinimumPlateauSection) {
                const Point p{int(std::lround(mid+d.x*t)),int(std::lround(mid+d.y*t))};
                total+=std::max(0.,Score(p,false))+std::max(0.,Score(p,true));
            }
            return total;
        };
        V dir=cost({1,0})<cost({0,1}) ? V{1,0} : V{0,1};
        const auto style=roads;
        const bool pair=group.order==2 && HighwayCapacity(map,highways)>1 && style=="parallel";
        const double offset=pair ? scale/4 : 0.;
        const double width=ShoreClearance+CliffPortApproach;
        for (int side : {-1,1}) {
            add(V{mid,mid}+dir.side()*(side*offset),dir,width,true);
            if (!pair) break;
        }
        if (style=="cross" || style=="linked") add({mid,mid},dir.side(),width,true);
    }
    if (course || !waterArea || !Connectivity::Main(settlement.connectivity) ||
        !passages.empty() || settlement.slots.empty()) return;

    // A ring can enclose a second mainland. Detect it on the continuous
    // strokes, before deriving any bank. The relevant size is that of the
    // dry centre, not the number of disconnected water strokes.
    const auto local=map.LocalSize();
    const int major=map.MainlandArea();
    const double radius=std::sqrt(major/pi);
    const auto start=settlement.slots.front().target;
    const V origin{mid,mid};
    const auto heading=std::atan2(start.y-mid,start.x-mid);
    // At high coverage a central lake can cut the outer land into
    // separate banks even when its centre is completely flooded.
    // Compare its equivalent radius with the common playable frame.
    const double outer=std::min(local.width,local.height)/std::numbers::sqrt2;
    if (std::sqrt(waterArea/pi)+radius+ShoreClearance>=outer) {
        add(origin,polar(heading),ShoreClearance+1,false);
        return;
    }
    // Survey the actual inter-arm gap. A straight ray intersects every
    // turn even when a continuous dry spiral runs between them.
    if (armPitch && !narrowDivide && map.Width()==map.Height()) {
        const auto half=polar(pi/group.order);
        const auto& path=strokes.front().path;
        const auto clear=[&](Knot s) {
            const V d{s.x-mid,s.y-mid};
            const V q=origin+d*half.x+d.side()*half.y;
            return Envelope(q.x,q.y,true,false)[Stream]*scale<-ShoreClearance;
        };
        // A tight eye need not turn every arm into two separate lakes.
        // Start the water after the last crowded station if there is
        // enough length to carry the quota without sealing that gap.
        auto begin=path.size();
        while (begin && clear(path[begin-1])) --begin;
        if (begin<path.size()) {
            double length=0.;
            for (auto i=begin+1;i<path.size();++i)
                length+=std::hypot(path[i].x-path[i-1].x,path[i].y-path[i-1].y);
            const double width=waterArea/(group.order*std::max(1.,length));
            if (length>=width+2*ShoreClearance) {
                // Position all strokes together. Each home votes for
                // the angular bisector of the gap at its own radius.
                V vote{};
                for (const auto& slot:settlement.slots) {
                    const V home{slot.target.x-mid,slot.target.y-mid};
                    const double r=std::hypot(home.x,home.y);
                    const auto first=path.begin()+begin;
                    if (r<std::hypot(first->x-mid,first->y-mid) ||
                        r>std::hypot(path.back().x-mid,path.back().y-mid)) continue;
                    const auto nearest=std::min_element(first,path.end(),[&](Knot a,Knot b) {
                        return std::abs(std::hypot(a.x-mid,a.y-mid)-r)<std::abs(std::hypot(b.x-mid,b.y-mid)-r);
                    });
                    vote=vote+polar(group.order*(std::atan2(home.y,home.x)-
                        std::atan2(nearest->y-mid,nearest->x-mid))-pi);
                }
                const auto phase=polar(std::hypot(vote.x,vote.y)>1.e-8 ?
                    std::atan2(vote.y,vote.x)/group.order : 0.);
                for (auto& stroke:strokes) {
                    if (stroke.layer==Stream) stroke.path.erase(stroke.path.begin(),stroke.path.begin()+begin);
                    for (auto& s:stroke.path) {
                        const V d{s.x-mid,s.y-mid};
                        const auto q=origin+d*phase.x+d.side()*phase.y;
                        s.x=q.x;
                        s.y=q.y;
                    }
                }
                return;
            }
        }
        if (!begin) return;
    }
    const auto sample=[&](V pos) {
        return Score({int(std::lround(pos.x)),int(std::lround(pos.y))},true);
    };
    double high=-4.;
    for (int i=0;i<group.order;++i) {
        const auto ray=polar(heading+2*pi*i/group.order);
        for (double t=radius;t<scale;t+=MinimumPlateauSection)
            high=std::max(high,sample(origin+ray*t));
    }
    // The lower envelope of water and dry strokes can have a flat
    // centre. Measure the rise outside the two shore aprons, which
    // already separate the wet crest from the dry interior.
    // The dividing walls already reserve their own shoulders.
    // Do not deduct the same allowance again for their intervening bays.
    const double rise=narrowDivide ? radius : std::max(double(ShoreClearance),radius-2*ShoreClearance);
    if (high<=sample(origin)+rise/scale || waterArea<2*pi*radius*ShoreClearance) return;
    // Only a surrounding barrier warrants cutting through each sector.
    // A ray out through a natural dry gap keeps both sides of that gap
    // available for the original outer strokes, even at high connectivity.
    double saddle=high;
    for (int i=0;i<group.order*MinimumPlateauSection;++i) {
        const auto ray=polar(heading+2*pi*i/(group.order*MinimumPlateauSection));
        double peak=-4.;
        for (double t=radius;t<scale;t+=MinimumPlateauSection)
            peak=std::max(peak,sample(origin+ray*t));
        saddle=std::min(saddle,peak);
    }
    if (saddle<-ShoreClearance/scale && high-saddle>radius/scale) return;
    add(origin,polar(heading),ShoreClearance+CliffPortApproach,false);
}

// Once the lips have been surveyed, the lower reaches are finite.
// Intersect their usable sections in a common coordinate system before
// appointing either street. Keep the dry approach outside every wet bank.
static void SurveyLowerCrossings(FreeComposition& art,const HeightField& map,const WaterPlan& water)
{
    const auto& group=map.symmetry;
    if (group.transform!=MapSymmetry::Transform::Center || art.passages.empty() ||
        art.valley.cuts.size()!=2 || water.drops.size()!=2) return;
    const auto street=art.passages.front();
    const bool alongX=std::abs(street.dx)>.5;
    const int origin=alongX ? group.center.y : group.center.x;
    const int apron=int(street.width);
    const int half=(BridgeSpan::MaximumHighLength-2)/2;
    const auto sections=[&](const std::vector<Contour>& rims) {
        auto rows=MapInterior(map,rims);
        return alongX ? rows : TransposeSpans(rows);
    };
    auto floor=sections(art.valley.cuts);
    struct Band {int lo,hi;};
    std::vector<Band> banks(map.Extent(),{map.Extent(),0});
    for (auto [upper,lower]:water.drops) for (auto row:sections(water.regions[lower].rims)) {
        auto& b=banks[row.y];
        b.lo=std::min(b.lo,row.first);
        b.hi=std::max(b.hi,row.past);
    }
    // Measure the widest paired window. The low channel need not be
    // centred on the valley and each bridge may slide along its road.
    struct Seat { int lane=0,first=0,past=0; };
    std::array<Seat,2> seats{};
    int best=-1;
    for (int t=apron+1;t+apron<std::min(origin,map.Extent()-origin);++t) {
        std::array<Seat,2> proposed{};
        int spare=half;
        for (int k=0;k<2;++k) {
            const int lane=origin+(k ? t : -t);
            int lo=map.Extent(),hi=0;
            for (int i=lane-apron;i<=lane+apron;++i) {
                const auto b=banks[i];
                if (b.hi<=b.lo) { spare=-1; break; }
                lo=std::min(lo,b.lo);
                hi=std::max(hi,b.hi);
            }
            if (spare<0) break;
            const int center=(lo+hi)/2;
            const int left=center-half,right=center+half;
            spare=std::min({spare,lo-left-ShoreClearance,right-hi-ShoreClearance});
            for (int i=lane-apron;i<=lane+apron && spare>=0;++i) {
                const auto r=std::ranges::lower_bound(floor,i,{},&RegionSpan::y);
                if (r==floor.end() || r->y!=i || r->first>lo || r->past<hi) spare=-1;
            }
            proposed[k]={lane,left,right};
        }
        if (spare>best) { best=spare; seats=proposed; }
    }
    if (best<0) return;
    for (auto& row:floor) for (auto s:seats) {
        const int slope=std::max(0,std::abs(row.y-s.lane)-apron);
        const auto b=banks[row.y];
        if (!b.hi) continue;
        row.first=std::max(row.first,std::min(s.first-slope,b.lo-ShoreClearance));
        row.past=std::min(row.past,std::max(s.past+slope,b.hi+ShoreClearance));
    }
    auto rims=OutlineRegionSpans(alongX ? floor : TransposeSpans(floor),true);
    if (rims.size()!=2) return;
    art.valley.cuts=std::move(rims);
    art.passages.assign(2,street);
    for (int k=0;k<2;++k) {
        auto& p=art.passages[k];
        (alongX ? p.y : p.x)=seats[k].lane;
    }
}

// A quarter turn exchanges the two native axes. Survey a closed family of
// transverse streets before drawing the surrounding hills. Each street must
// cross one real arm and reach BOTH neighbouring junctions. A slight shift
// along an arm is permitted only to seat all lanes on the same bank.
void FreeComposition::PlanRiverCrossings(const HeightField& map,const WaterPlan& water,int highways)
{
    const auto& action=map.symmetry;
    if (valley.divided && HighwayCapacity(map,highways)>=2)
        SurveyLowerCrossings(*this,map,water);
    if (!valley.cuts.empty() || !passages.empty() || !water.primary.empty() || pool.limit ||
        !Connectivity::Main(water.settlement.connectivity)) return;
    // A valley owns its banks even with no traffic. The crossing
    // survey may later put a street across them at the upper level.
    if (action.order==2 && (wet==Through || wet==Fork) && (tiers>=3 || (tiers>=2 && land==8)) &&
        water.drops.empty() && water.regions.size()==1) {
        const auto& body=water.regions.front();
        const std::size_t side=wet==Fork ? 1 : 0;
        upperBanks=body.kind==WaterKind::River && body.openMouths.size()==2+side &&
            body.tributaries.size()==side && body.joinedRivers.empty();
        if (upperBanks) return;
    }
    if (highways<50) return;
    const int lanes=CliffRules::Highway().lanes,half=lanes/2;
    const int arm=2*(CliffPortApproach+lanes),clear=CliffPortApproach+half;
    // When reflection exchanges X and Y, the two through streets
    // have exactly one common junction. Survey both river arms before
    // allocating the dry shoulders to cliffs. The intersection must be
    // on the same bank for both streets, clear of both bridgeheads.
    using Transform=MapSymmetry::Transform;
    if ((action.transform==Transform::MirrorXY || action.transform==Transform::MirrorSum) &&
        HighwayCapacity(map,highways)>=2 && water.drops.empty() && water.regions.size()==1) {
        const auto& body=water.regions.front();
        const auto wetRows=MapInterior(map,body.rims);
        const auto cell=[](int axis,int lane,int t){return axis ? Point{t,lane} : Point{lane,t};};
        struct Section { int lane,length; BridgeSpan span; };
        std::array<std::vector<Section>,2> cuts;
        for (int axis:{0,1}) for (int lane=1;lane<map.Extent()-1;++lane) {
            const auto [lo,hi]=map.AxisRange(lane);
            if (hi-lo<2*arm) continue;
            int a=hi,b=lo,count=0;
            for (int t=lo;t<=hi;++t) if (Covers(wetRows,cell(axis,lane,t))) {
                a=std::min(a,t); b=t; ++count;
            }
            if (!count || b-a+1!=count || a-lo<arm || hi-b<arm) continue;
            const BridgeSpan span{cell(axis,lane,a-1),cell(axis,lane,b+1),body.level};
            if (!span.ValidExtent() || !water.AllowsLink(map,span.first,span.last)) continue;
            bool fits=true;
            for (int t=a-1;t<=b+1 && fits;++t) {
                const auto p=cell(axis,lane,t);
                if (!map.InsideLocalSize(p,body.level)) fits=false;
                for (int d:{-half,half})
                    if (Covers(wetRows,cell(axis,lane+d,t))!=(a<=t && t<=b)) fits=false;
                for (const auto& slot:water.settlement.slots) {
                    const auto v=slot.target-p;
                    const int x=std::max(0,std::abs(v.x)-CliffPortApproach);
                    const int y=std::max(0,std::abs(v.y)-CliffPortApproach);
                    if (x*x+y*y<=StartPlot::DiskSquared(water.startArea)) fits=false;
                }
            }
            if (fits) cuts[axis].push_back({lane,hi-lo,span});
        }
        std::optional<std::tuple<int,int,int,int>> best;
        Point joint{};
        for (const auto& a:cuts[0]) for (const auto& b:cuts[1]) {
            const Point p{a.lane,b.lane};
            const auto image=action.Map(p);
            const int shift=std::abs(image.x-p.x);
            if (shift>clear || !map.InsideLocalSize(p,body.level) || Covers(wetRows,p)) continue;
            const int u=p.y<a.span.first.y ? a.span.first.y-p.y : a.span.last.y-p.y;
            const int v=p.x<b.span.first.x ? b.span.first.x-p.x : b.span.last.x-p.x;
            if (std::min(std::abs(u),std::abs(v))<arm ||
                (u*v>0)!=(action.transform==Transform::MirrorXY)) continue;
            const auto rank=std::tuple{-std::min(a.length,b.length),shift,
                std::abs(std::abs(u)-std::abs(v)),a.span.Length()+b.span.Length()};
            if (!best || rank<*best) { best=rank; joint=p; }
        }
        if (best) for (int axis:{0,1})
            passages.push_back({double(joint.x),double(joint.y),double(axis),double(1-axis),
                double(clear+CliffPortApproach),true});
        return;
    }
    if (action.order!=4 || HighwayCapacity(map,highways)<2) return;
    const auto basin=std::ranges::find_if(water.regions,[&](const auto& body){
        return body.containsLake && 1+body.joinedRivers.size()==std::size_t(action.order);
    });
    if (basin==water.regions.end() || basin->course.empty()) return;
    const Point mid=action.center;
    const auto cell=[&](int side,int r,int t){return action.Map(mid+Point{t,-r},side);};
    const int limit=(std::min(map.Width(),map.Height())-arm-clear)/2;
    const auto inBasin=[&](Point p){return Covers(basin->rims,p);};
    // For a deeply incised open valley the intended supports stand on
    // the shoulders of the valley, not on the two edges of the water.
    const bool raised=tiers>=3 && basin->openMouths.size()==std::size_t(action.order);
    const auto bottom=raised ? water.SurveyExtent(map) : std::vector<RegionSpan>{};
    const auto low=[&](Point p){return raised ? Covers(bottom,p) : inBasin(p);};
    struct Crossing { int r,lo,hi; };
    std::array<std::vector<Crossing>,4> options;
    for (int i=0;i<4;++i) {
        const auto& river=i ? basin->joinedRivers[i-1] : basin->course;
        if (river.empty()) return;
        const auto ray=river.front()-mid;
        const int side=std::abs(ray.x)>std::abs(ray.y) ? (ray.x>0 ? 1 : 3) : (ray.y>0 ? 2 : 0);
        auto& candidates=options[side];
        if (!candidates.empty()) return;
        const int lip=std::max(std::abs(ray.x),std::abs(ray.y));
        const auto mouth=river.back()-mid;
        const int first=std::max(arm,std::max(std::abs(mouth.x),std::abs(mouth.y))+clear);
        for (int r=first;r<=std::min(lip-clear,limit);++r) {
            int lo=r,hi=-r,count=0;
            bool riverUnder=false;
            for (int t=-r;t<=r;++t) if (low(cell(side,r,t))) {
                lo=std::min(lo,t); hi=t; ++count;
                riverUnder|=inBasin(cell(side,r,t));
            }
            if (!riverUnder || hi-lo+1!=count || std::max(-lo,hi)+arm>r) continue;
            auto a=cell(side,r,lo-1),b=cell(side,r,hi+1);
            if (b<a) std::swap(a,b);
            const BridgeSpan span{a,b,basin->level+4*raised,true,raised};
            if (!span.ValidExtent() || !water.AllowsLink(map,a,b)) continue;
            bool supported=true;
            const int reach=r+arm+clear;
            for (int t=-reach;t<=reach && supported;++t) {
                const int width=std::abs(t)+clear>=reach ? clear : half;
                for (int d=-width;d<=width;++d) {
                    const auto q=cell(side,r+d,t);
                    const bool toe=raised && (std::abs(t-lo)<=half || std::abs(t-hi)<=half);
                    if (!map.InsideLocalSize(q,span.level) || (!toe && low(q)!=(lo<=t && t<=hi))) {
                        supported=false; break;
                    }
                }
            }
            if (supported) candidates.push_back({r,lo,hi});
        }
        if (candidates.empty()) return;
    }
    // Sweep common radii, minimising departure from the symmetry orbit
    // before comparing total bridge length. Do not choose four independent
    // local optima: a corner belongs to both of its incident streets.
    std::optional<std::tuple<int,int,int>> best;
    std::array<int,4> selected{};
    for (int r=arm;r<=limit;++r) {
        std::array<int,4> radius{};
        int error=0,cost=0;
        for (int i=0;i<4;++i) {
            const auto c=std::ranges::min_element(options[i],{},[&](auto x){return std::abs(x.r-r);});
            radius[i]=c->r;
            error+=std::abs(c->r-r);
            cost+=c->hi-c->lo+1;
        }
        const auto [lo,hi]=std::ranges::minmax(radius);
        if (hi-r>clear || r-lo>clear) continue;
        const auto rank=std::tuple{error,cost,-r};
        if (!best || rank<*best) { best=rank; selected=radius; }
    }
    if (!best) return;
    upperBanks=raised;
    for (int i=0;i<4;++i) {
        const auto at=cell(i,selected[i],0),dir=cell(i,selected[i],1)-at;
        const int reach=std::max(selected[(i+1)%4],selected[(i+3)%4])+arm+clear;
        passages.push_back({double(at.x),double(at.y),double(dir.x),double(dir.y),
            double(clear+CliffPortApproach),true,double(reach)});
    }
}

std::vector<RegionSpan> FreeComposition::ValleyFloor(const HeightField& map,const WaterPlan& water) const
{
    auto rounded=water.SurveyExtent(map,WaterPlan::Apron::Valley);
    const auto& action=map.symmetry;
    // A central deck exchanges its ends. Give each dry approach the
    // clearance of BOTH banks, even when the channel bends off axis.
    // Only the reach of a single span can use this common shelf.
    if (passages.empty() && upperBanks && wet==Through && shoreContact==1. &&
        action.transform==MapSymmetry::Transform::Center && Connectivity::Main(water.settlement.connectivity) &&
        water.regions.size()==1 && Covers(water.regions.front().rims,action.center)) {
        constexpr int radius=BridgeSpan::MaximumWoodRows/2+BankApproach::Apron;
        const auto image=action.Images(OutlineRegionSpans(rounded,true));
        for (auto row:MapInterior(map,image)) {
            const int dy=row.y-action.center.y;
            if (std::abs(dy)>radius) continue;
            const int w=int(std::sqrt(radius*radius-dy*dy));
            row.first=std::max(row.first,action.center.x-w);
            row.past=std::min(row.past,action.center.x+w+1);
            if (row.first<row.past) rounded.push_back(row);
        }
        return UnionRegionSpans(std::move(rounded));
    }
    if (passages.empty()) return rounded;
    // Keep the measured straight section through each abutment. Only
    // extend the bank along bends outside the crossing approaches.
    auto floor=water.SurveyExtent(map);
    for (auto row:rounded) {
        int first=row.first;
        for (int x=row.first;x<row.past;++x) if (PassageDistance({x,row.y},false)<=0.) {
            if (first<x) floor.push_back({row.y,first,x});
            first=x+1;
        }
        if (first<row.past) floor.push_back({row.y,first,row.past});
    }
    return UnionRegionSpans(std::move(floor));
}

std::vector<std::pair<Point,Point>> FreeComposition::HighwayChords(const MapDomain& map) const
{
    std::vector<std::pair<Point,Point>> chords;
    if (perimeter>0.) return chords; // a tangent is only one part of a tour
    for (const auto& p:passages) {
        if (!p.arterial || std::min(std::abs(p.dx),std::abs(p.dy))>1.e-8) continue;
        const bool alongX=std::abs(p.dx)>std::abs(p.dy);
        const int lane=int(std::lround(alongX ? p.y : p.x));
        if (lane<1 || lane>=map.Extent()) continue;
        const auto [first,last]=map.AxisRange(lane);
        const auto at=[&](int station){return alongX ? Point{station,lane} : Point{lane,station};};
        const auto mid=alongX ? p.x : p.y;
        if (p.reach) chords.emplace_back(at(int(mid-p.reach)),at(int(mid+p.reach)));
        else chords.emplace_back(at(first),at(last));
    }
    return chords;
}

double FreeComposition::PassageDistance(Point p,bool water) const
{
    if (perimeter>0.) {
        // Intersect half-planes for the basin. Only the selected outward
        // half-rays may interrupt a ridge beyond the polygon's vertices.
        double exit=std::numeric_limits<double>::infinity(),side=-exit;
        for (const auto& s:passages) {
            const double x=p.x-s.x,y=p.y-s.y,normal=x*s.dy-y*s.dx;
            side=std::max(side,normal);
            if (tangentExit*(x*s.dx+y*s.dy)>0.) exit=std::min(exit,std::abs(normal));
        }
        return (water ? -side : std::min(exit,side-CliffPortApproach))-passages.front().width;
    }
    double clearance=std::numeric_limits<double>::infinity();
    for (const auto& s:passages) {
        // A natural neck can descend a terrace; only a long road requests
        // flat terrain along the same general direction.
        if (!water && !s.arterial) continue;
        double d=std::abs((p.x-s.x)*s.dy-(p.y-s.y)*s.dx);
        if (s.reach) d=std::max(d,std::abs((p.x-s.x)*s.dx+(p.y-s.y)*s.dy)-s.reach);
        clearance=std::min(clearance,d-s.width);
    }
    return clearance;
}

double FreeComposition::Score(Point p,bool water,int) const
{
    const auto f=Envelope(p.x,p.y,water || hydro==4,!water);
    const double uplift=land==1 ? std::max(0.,f[Peak]) : 0.;
    const double s=water?std::min(f[Stream],-f[Bar]):
        std::min(std::max(f[Ridge],1.32*f[Peak])+uplift,-std::max(f[Valley],f[Stream]+setback));
    return armPitch && !narrowDivide ? s*std::max(1.,std::hypot(1.,armPitch)) : s;
}

void FreeComposition::SaveSurveys(const std::filesystem::path& dir) const
{
    std::ofstream file(dir/"composition-bands.tsv");
    file<<"kind\ttier\ttarget\tavailable\tselected\tspaced\tgrouped\n";
    for (const auto& row:surveys) file<<(row.water ? "water" : "cliff")<<'\t'<<row.tier<<'\t'<<row.target
        <<'\t'<<row.room<<'\t'<<row.selected<<'\t'<<row.spaced<<'\t'<<row.grouped<<'\n';
    std::ofstream faces(dir/"composition-faces.tsv");
    faces<<"kind\ttier\tface\tx\ty\tarea\tvisible\toverlap\tnext\toutput\n";
    for (const auto& row:surveys) {
        int id=0;
        for (auto f:row.faces) faces<<(row.water ? "water" : "cliff")<<'\t'<<row.tier<<'\t'<<id++
            <<'\t'<<f.first.x<<'\t'<<f.first.y<<'\t'<<f.area<<'\t'<<f.visible<<'\t'<<f.overlap
            <<'\t'<<f.next<<'\t'<<f.output<<'\n';
    }
}

void FreeComposition::Save(const std::filesystem::path& dir) const
{
    if (!valley.cuts.empty()) {
        std::ofstream floor(dir/"valley.tsv");
        floor<<"cuts\tdivide\tremnant\n"<<valley.cuts.size()<<'\t'<<valley.divided<<'\t'<<valley.remnant.size()<<'\n';
    }
    std::ofstream travel(dir/"composition-passages.tsv");
    travel<<"x\ty\tdx\tdy\twidth\trole\treach\n";
    for (auto p:passages) travel<<p.x<<'\t'<<p.y<<'\t'<<p.dx<<'\t'<<p.dy<<'\t'
        <<p.width<<'\t'<<(p.arterial ? "highway" : "bank")<<'\t'<<p.reach<<'\n';
    std::ofstream log(dir/"composition.tsv");
    log.precision(16);
    log<<"land\tgrowth\twater\thydro\ttiers\thighways\tresources\tscale\twidth\theight\tcoast\tinner-area\tsides\tpool-limit\tupper-banks\tshore-contact\testuary\tarm-pitch\tnarrow-divide\tstream-stride\tframe-order\n"
        <<lands[land]<<'\t'<<growths[growth]<<'\t'<<waters[wet]<<'\t'<<operations[hydro]<<'\t'
        <<tiers<<'\t'<<roads<<'\t'<<resources<<'\t'<<scale<<'\t'<<dimensions.x<<'\t'<<dimensions.y<<'\t'<<coastMode
        <<'\t'<<pool.innerArea<<'\t'<<pool.sides<<'\t'<<pool.limit<<'\t'<<upperBanks<<'\t'<<shoreContact<<'\t'<<estuary<<'\t'<<armPitch<<'\t'<<narrowDivide<<'\t'<<streamStride<<'\t'<<frameOrder<<'\n';
    std::ofstream rows(dir/"composition-strokes.tsv");
    rows.precision(16);
    rows<<"stroke\tlayer\tx\ty\tradius\towner\n";
    constexpr std::string_view layers[]={"ridge","peak","valley","stream","bar","isles"};
    for (std::size_t i=0;i<strokes.size();++i)
        for (auto a:strokes[i].path)
            rows<<i<<'\t'<<layers[strokes[i].layer]<<'\t'<<a.x<<'\t'<<a.y<<'\t'<<a.r<<'\t'<<strokes[i].owner<<'\n';
}
}
