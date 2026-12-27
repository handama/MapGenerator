#include "StartPlan.h"
#include "MapObjects.h"
#include "StudioRandom.h"
#include "WaterPlan.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <tuple>

namespace NewGenerator
{
using Distribution=MapGenControls::StartDistribution;

// Seats are sector-major, while Orbit visits all images of each role first.
// With six seats a 2x3 frame can cut across three pairs (and vice versa).
// Keep whole role orbits together when a sector cannot hold whole teams.
static int SeatTeam(int sector,int role,int order,int members,int size)
{
    if (!size) return 0;
    const int index=members%size && size%members ? role*order+sector : sector*members+role;
    return index/size+1;
}

std::vector<int> StartingRoom(const MapDomain& map,std::span<const Point> candidates,
    int limit,const std::function<int(Point)>& shelf)
{
    // Left and right runs give the exact horizontal distance to the
    // nearest obstruction. Minimise dx^2+dy^2 over intersecting rows.
    std::vector<int> gaps(map.Extent()*map.Extent()),room(gaps.size(),-1);
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int step : {1,-1}) {
            int span=0,prior=-1;
            for (int x=step==1 ? lo : hi;x>=lo && x<=hi;x+=step) {
                const auto i=map.Index({x,y});
                const int id=shelf({x,y});
                span=id<0 ? 0 : id==prior ? span+1 : 1;
                gaps[i]=step==1 ? span : std::min(span,gaps[i]);
                prior=id;
            }
        }
    }
    const int radius=int(std::sqrt(limit));
    for (auto p : candidates) {
        const auto id=shelf(p);
        int nearest=limit+1;
        for (int y=0;y*y<nearest && y<=radius;++y) {
            for (int side : {-1,1}) {
                if (!y && side>0) continue;
                const auto q=p+Point{0,side*y};
                const int gap=map.Contains(q) && shelf(q)==id ? gaps[map.Index(q)] : 0;
                nearest=std::min(nearest,y*y+gap*gap);
            }
        }
        room[map.Index(p)]=nearest-1;
    }
    return room;
}

std::string_view StartPlan::Name() const
{
    if (byIsland) return "team-islands";
    switch (mode) {
    case Distribution::Spread: return "spread";
    case Distribution::Teams: return "teams";
    case Distribution::Pairs: return "pairs";
    default: return "random";
    }
}

std::string_view StartPlan::FormationName() const
{
    constexpr std::string_view names[]={"free","axes-corners","file","ranks","stagger","bow","ends","paired","opposed"};
    return names[int(formation)];
}

bool StartPlan::JoinsIslands() const
{
    std::set<int> groups;
    for (const auto& mass : coasts)
        if (!groups.insert(mass.link).second) return true;
    return false;
}

int StartPlan::RequiredGroup(std::size_t player) const
{
    const auto& place=slots.at(player);
    if (coasts.size()<=1 && Connectivity::Main(connectivity)) return 1;
    if (place.island && (byIsland || connectivity>=WaterPlan::FullConnectivity))
        return coasts.at(place.island-1).link;
    return Connectivity::Teams(connectivity) ? place.team : 0;
}

namespace
{
double Distance(Point a,Point b) { return std::hypot(a.x-b.x,a.y-b.y); }

// Stratify reference sites in screen space. A site is a preference,
// not a foundation. Actual 6x6 cores require the committed walk graph.
struct Survey {
    MapGenConnections::LocalSizeRect bounds;
    int width;
    double diagonal,footprint,coreDiameter;
    std::uint32_t salt;
    std::vector<Point> sites;

    double Unit(int i,int j) const { return CoordinateHash(i,j,salt)/4294967296.; }
    Point Terrain(double u,double v) const {
        const auto a=u+bounds.left,b=v+bounds.top;
        return {int(std::lround(a+b+1)),int(std::lround(b-a+width))};
    }

    Survey(const MapDomain& domain,int area,std::uint32_t key)
        : bounds(domain.LocalSize()),width(domain.Width()),
          diagonal(std::numbers::sqrt2*std::hypot(bounds.width,bounds.height)),
          footprint(std::ceil(std::sqrt(area/(2*std::numbers::pi)))+3),
          coreDiameter(2*std::sqrt(StartPlot::DiskSquared(area))),salt(key)
    {
        constexpr int divisions=MapGenControls::MaximumPlayers+1;
        const auto axis=[&](int extent,int i,double jitter) {
            const double inset=std::min(footprint,extent/3.);
            return inset+(extent-2*inset)*(i+jitter)/divisions;
        };
        for (int v=0;v<divisions;++v) for (int u=0;u<divisions;++u) {
            const auto p=Terrain(axis(bounds.width,u,Unit(u,v)),axis(bounds.height,v,Unit(u,v+divisions)));
            if (std::ranges::find(sites,p)==sites.end()) sites.push_back(p);
        }
    }

    // Once the required separation is met all such sites are equivalent.
    // A seeded tie-break keeps spread layouts from always using the corners.
    std::vector<Point> Scatter(int count,double gap) const {
        std::vector<Point> centers;
        if (count>int(sites.size())) throw std::runtime_error("insufficient room for distinct starting sites");
        if (count==2 && gap>=diagonal*.5) {
            // Prefer opposite sides, with continuously varying direction.
            const double angle=2*std::numbers::pi*Unit(count,-1);
            const auto p=Terrain(bounds.width*(.5+.5*std::cos(angle)),bounds.height*(.5+.5*std::sin(angle)));
            centers.push_back(*std::ranges::min_element(sites,{},[&](Point q){return Distance(p,q);}));
        }
        while (int(centers.size())<count) {
            const auto rank=[&](Point p) {
                double loss=0,worst=0;
                bool overlap=false;
                for (Point q : centers) {
                    if (p==q) return std::tuple{true,std::numeric_limits<double>::max(),0u};
                    const auto d=Distance(p,q);
                    overlap|=d<=coreDiameter;
                    const auto deficit=std::max(0.,gap-d);
                    loss+=deficit*deficit;
                    worst=std::max(worst,deficit*deficit);
                }
                return std::tuple{overlap,loss+worst,CoordinateHash(p.x,p.y,salt)};
            };
            centers.push_back(*std::ranges::min_element(sites,{},rank));
        }
        return centers;
    }

    // Select one preference per member and evaluate its entire orbit against
    // the same LocalSize. Rectangular maps cannot use their long dimension
    // freely when a turn would put a teammate off the short side.
    std::vector<Point> Orbit(const MapDomain& map,int members,double spacing,double separation,bool radial,
        int teamSize) const {
        const auto& symmetry=map.symmetry;
        std::vector<Point> result;
        const auto n=symmetry.order;
        const auto deficit=[](double gap) { return gap>0 ? gap*gap : 0.; };
        // Measure roles in the rotating team frame. The first row must
        // leave room for the outer member while its inner peer still
        // clears the neighbouring team. Scatter across the whole band.
        const double pitch=std::max(spacing,2*std::numbers::sqrt2*footprint);
        const double outer=std::min(bounds.width,bounds.height)-2*footprint;
        const double chord=2*std::sin(std::numbers::pi/n);
        const double inner=std::max(spacing/chord,(separation-(members-1)*pitch)/chord);
        const double slack=outer-inner-(members-1)*pitch;
        radial=radial && slack>=0.;
        const double start=inner+Unit(members,n)*slack;
        if (radial) separation=std::min(separation,start*chord);
        for (int m=0;m<members;++m) {
            const auto rank=[&](Point p) {
                double border=0,loss=0,home=0;
                bool overlap=false;
                for (int i=0;i<n;++i) {
                    const auto at=symmetry.Plot(p,i);
                    const auto u=(at.x-at.y+width-1)*.5-bounds.left;
                    const auto v=(at.x+at.y-width)*.5-bounds.top;
                    const auto margin=std::min({u,v,bounds.width-u,bounds.height-v});
                    border+=deficit(footprint-margin);
                    if (radial) {
                        const double r=Distance(at,symmetry.center);
                        const double error=r-(start+m*pitch);
                        home+=error*error;
                        if (m) {
                            const auto current=at-symmetry.center,first=result[i]-symmetry.center;
                            const double lateral=(current.x*first.y-current.y*first.x)/std::max(1.,Distance(result[i],symmetry.center));
                            home+=lateral*lateral;
                        }
                    }
                    const auto compare=[&](Point peer,int sector,int role) {
                        const double d=Distance(at,peer);
                        overlap|=d<=coreDiameter;
                        const bool ally=teamSize && SeatTeam(i,m,n,members,teamSize)==
                            SeatTeam(sector,role,n,members,teamSize);
                        loss+=deficit((ally ? spacing : separation)-d);
                        if (ally && !radial) home+=d*d;
                    };
                    for (int j=0;j<i;++j) compare(symmetry.Plot(p,j),j,m);
                    for (int j=0;j<int(result.size());++j) compare(result[j],j%n,j/n);
                }
                return std::tuple{overlap,border,loss+home/(n*members),CoordinateHash(p.x,p.y,salt)};
            };
            const auto p=*std::ranges::min_element(sites,{},rank);
            for (int k=0;k<n;++k) result.push_back(symmetry.Plot(p,k));
        }
        return result;
    }

    Point Member(Point home,std::span<const Point> centers,std::span<const StartPlan::Slot> assigned,double spacing) {
        const auto score=[&](Point p) {
            const double r=Distance(p,home);
            double nearest=r;
            for (auto c : centers) nearest=std::min(nearest,Distance(p,c));
            // As in an orbit, separate the full starting disks before
            // optimizing a teammate's distance to its preferred centre.
            double deficits=0;
            bool overlap=false;
            for (const auto& peer : assigned) {
                const auto d=Distance(p,peer.target);
                overlap|=d<=coreDiameter;
                const auto gap=std::max(0.,spacing-d);
                deficits+=gap*gap;
            }
            // Keep the legacy pair layout's preference for the own half
            // while accounting for both complete starting footprints.
            return std::tuple{overlap,centers.size()==2 && nearest<r,r*r+4*(r*r-nearest*nearest)+12*deficits,
                CoordinateHash(p.x,p.y,salt)};
        };
        const auto best=std::ranges::min_element(sites,{},score);
        if (best==sites.end()) throw std::runtime_error("map too small for distinct starting preferences");
        const auto at=*best;
        sites.erase(best);
        return at;
    }
};

std::vector<int> IslandTeams(int players,std::uint32_t seed)
{
    if (CoordinateHash(players,0,seed^0x7ea15a1u)&1u) {
        if (players==3) return {1,1,1};
        if (players>=5) {
            std::vector<int> groups(players/2,2);
            if (players%2) groups.push_back(1);
            return groups;
        }
    }
    return {(players+1)/2,players/2};
}
}

static bool Elongated(const MapDomain& map)
{
    return 4*std::max(map.Width(),map.Height())>5*std::min(map.Width(),map.Height());
}

static bool SingleFile(const MapDomain& map,int area)
{
    const auto box=map.LocalSize();
    return std::min(box.width,box.height)<4*std::sqrt(area/std::numbers::pi/2)+6;
}

MapSymmetry SelectSymmetry(const MapDomain& map,WaterLayout layout,int players,std::uint32_t seed,int area)
{
    // Team continents normally also allow an unpaired last member. With
    // symmetry that would leave a smaller faction. Odd populations therefore
    // use one equal sector per player (as in a free-for-all).
    int n=std::max(2,players);
    const bool islands=layout==WaterLayout::TeamContinent;
    if (islands && players>=2) n=players%2 ? players : int(IslandTeams(players,seed).size());
    using T=MapSymmetry::Transform;
    T transform=T::Rotate;
    if (n==2 || (!islands && players%2==0)) {
        // Three tickets shared by every legal mirror axis, two for each
        // rotation. Team continents have already fixed the number of islands.
        const int rotations=islands || n==2 || Elongated(map) ? 1 : n==4 ? 2 : 3;
        const int ticket=int(StudioRandom(seed,"terrain-symmetry")()*(3+2*rotations));
        const auto axis=CoordinateHash(players,2,seed^0x73796d6du);
        constexpr std::array mirrors{T::MirrorXY,T::MirrorSum,T::MirrorX,T::MirrorY};
        if (players==1 || ticket<3) transform=mirrors[(axis>>1)%(map.Width()==map.Height() ? 4u : 2u)];
        else if (ticket<5) transform=T::Center;
        if (ticket<3 && layout==WaterLayout::Inland && Elongated(map) && SingleFile(map,area))
            transform=map.Width()>map.Height() ? T::MirrorXY : T::MirrorSum;
        if (transform!=T::Rotate) n=2;
        else if (rotations==3 && ticket<7) n=players/2;
    }
    const int sum=map.Width()+map.Height();
    return {transform,n,sum,{sum/2,sum/2}};
}

// Screen offsets from the common plot centre. Construct just the representatives
// and let Plot do the exact 6x6 transforms, including the half-cell offset.
static std::vector<Point> FormationSites(const MapDomain& map,int members,int area,
    std::uint32_t seed,StartPlan& plan)
{
    using F=StartPlan::Formation;
    using T=MapSymmetry::Transform;
    const auto& op=map.symmetry;
    const auto box=map.LocalSize();
    const bool wide=map.Width()>map.Height();
    const double margin=std::sqrt(area/(2*std::numbers::pi))+2.;
    const double along=.5*std::max(box.width,box.height)-margin;
    const double side=.5*std::min(box.width,box.height)-margin;
    const double mid=(map.Width()+map.Height()-1)*.5;
    const double choice=StudioRandom(seed,"home-formation")();
    std::vector<Point> sites;
    auto add=[&](double s,double t) {
        const double u=wide?s:t,v=wide?t:s;
        const Point p{int(std::lround(mid+u+v)),int(std::lround(mid-u+v))};
        for (int k=0;k<op.order;++k) sites.push_back(op.Plot(p,k));
    };
    F form=F::Free;
    bool banks=false;
    StudioRandom spacing(seed,"home-radii");
    if (op.order==4 && members==2 && choice<.55 && side>2*margin) {
        form=F::AxesCorners;
        const double corner=side*(.82+.1*spacing());
        add(-side*(.72+.12*spacing()),0);
        add(-corner,corner);
    } else if (op.transform==T::Center && members>=3 && !Elongated(map) && choice<.26) {
        form=F::Opposed;
        const double step=std::numbers::pi/members,phase=(spacing()-.5)*step;
        for (int j=0;j<members;++j) {
            const double a=phase+step*j;
            const double r=side*(.66+.31*spacing())/std::max(std::abs(std::cos(a)),std::abs(std::sin(a)));
            add(r*std::cos(a),r*std::sin(a));
        }
    } else if (op.order==2 && (Elongated(map) || (members>=3 && choice<.45)) &&
        op.transform!=T::MirrorX && op.transform!=T::MirrorY && along>0) {
        const bool ends=op.transform==(wide?T::MirrorXY:T::MirrorSum);
        if (SingleFile(map,area)) {
            if (op.Reflection() && !ends) return {};
            form=F::File;
            for (int j=0;j<members;++j) add(-along*(1.-2.*j/(2*members-1)),0);
        } else if (ends || (!op.Reflection() && choice<.2 && members%2==0)) {
            form=F::Ends;
            const int pairs=members/2;
            for (int j=0;j<members;++j) {
                const double s=along*(1.-(j/2)/double(pairs+members%2+.15));
                add(-s,j==2*pairs ? 0 : (j%2?1:-1)*side*.78);
            }
        } else {
            banks=true;
            const double draw=StudioRandom(seed,"bank-rhythm")();
            form=members==4 && draw<.25 ? F::Paired : draw<.5 ? F::Bow :
                !op.Reflection() && draw<.85 ? F::Stagger : F::Ranks;
            for (int j=0;j<members;++j) {
                double u=members==1 ? 0 : 2.*j/(members-1)-1;
                if (form==F::Stagger) u=(2*j+0.5-members)/(members-.5);
                if (form==F::Paired && (j==1 || j==2)) u*=1.32;
                const double bend=form==F::Bow ? (op.Reflection()?u:u*u)*.22 : 0.;
                // Leave a full channel between staggered banks. For two
                // linked pairs only the outer four share both reflections.
                const double depth=form==F::Stagger ? .9 :
                    form==F::Paired && j==1 ? .56 : .75+bend;
                add(along*u,-side*depth);
            }
        }
    }
    if (sites.empty()) return {};
    for (auto i=sites.begin();i!=sites.end();++i) {
        if (!map.InsideLocalSize(*i,0)) return {};
        for (auto j=sites.begin();j!=i;++j)
            if (Distance(*i,*j)<2*std::sqrt(area/std::numbers::pi)) return {};
    }
    plan.formation=form;
    plan.longitudinal=banks;
    return sites;
}

StartPlan PlanSettlements(const MapDomain& map,WaterLayout layout,int players,int area,
    int connectivity,std::uint32_t seed)
{
    StartPlan plan;
    plan.connectivity=connectivity;
    if (layout==WaterLayout::Inland) plan.drainage=WaterTicket(seed);
    const bool arch=layout==WaterLayout::Archipelago;
    const bool mainland=layout==WaterLayout::Continent;
    plan.byIsland=layout==WaterLayout::TeamContinent;
    if (!players && !arch && !mainland && !plan.byIsland) return plan;
    const auto salt=CoordinateHash(players,0,seed^0x5ea171u);
    if (!plan.byIsland && players>=2) {
        plan.roll=int(salt%100);
        plan.mode=MapGenControls::StartingDistribution(players,plan.roll);
    }
    Survey survey(map,area,salt);
    const auto local=map.LocalSize();
    const double allowance=std::sqrt(2.*local.width*local.height/std::max(1,players));
    const double personal=std::sqrt(area)*1.12;
    const auto coast=[&](Point at,int n,int affiliation) {
        const int island=int(plan.coasts.size())+1;
        const int link=connectivity>=WaterPlan::FullConnectivity ? 1
            : Connectivity::Teams(connectivity) && affiliation ? affiliation : island;
        plan.coasts.push_back({at,n,affiliation,link,affiliation});
        return island;
    };
    if (mainland) coast(survey.Terrain(local.width*.5,local.height*.5),players,0);
    const int teams=MapGenControls::StartingTeamCount(plan.mode,players);
    if (map.symmetry.Enabled()) {
        const int n=map.symmetry.order;
        const int members=players ? std::max(1,players/n) : arch ? 2 : 1;
        const int teamSize=plan.byIsland ? members : teams ? players/teams : 0;
        const double gap=arch ? std::max(personal,allowance*std::sqrt(.55)) : personal;
        const auto spread=survey.diagonal*MapGenControls::SpreadDistance(n);
        std::vector<Point> targets;
        if (layout==WaterLayout::Inland && players>=2)
            targets=FormationSites(map,members,area,seed,plan);
        if (targets.empty()) targets=survey.Orbit(map,members,gap,teamSize || plan.mode==Distribution::Spread
            ? std::max(gap,spread) : gap,
            teamSize==members && members>1 && layout==WaterLayout::Inland && survey.Unit(n,members)<.5,
            teamSize);
        for (int i=0;i<n;++i) {
            Point center{};
            for (int j=0;j<members;++j) center=center+targets[i+j*n];
            center={center.x/members,center.y/members};
            const int population=players<=1 ? int(i<players) : members;
            const int home=plan.byIsland ? coast(center,population,i+1) : int(mainland);
            for (int j=0;j<members;++j) {
                const int team=SeatTeam(i,j,n,members,teamSize);
                const auto at=targets[i+j*n];
                const int island=arch ? coast(at,population ? 1 : 0,team) : home;
                if (population) plan.slots.push_back({at,team,island});
            }
        }
        return plan;
    }
    if (plan.byIsland || teams) {
        const auto sizes=plan.byIsland ? IslandTeams(players,seed) : std::vector<int>(teams,players/teams);
        const auto centers=survey.Scatter(int(sizes.size()),survey.diagonal*(sizes.size()==2 ? .59 : .40));
        for (int i=0;i<int(sizes.size());++i) {
            const int team=i+1;
            const int home=plan.byIsland ? coast(centers[i],sizes[i],team) : int(mainland);
            for (int k=0;k<sizes[i];++k) {
                const double gap=arch ? std::max(personal,allowance*std::sqrt(.55)) : personal;
                const auto target=survey.Member(centers[i],centers,plan.slots,gap);
                plan.slots.push_back({target,team,arch ? coast(target,1,team) : home});
            }
        }
    } else {
        const int n=arch && !players ? 3+int(CoordinateHash(1,0,seed)%3) : players;
        const double preferred=plan.mode==Distribution::Spread ? survey.diagonal*MapGenControls::SpreadDistance(n)
            : arch ? std::sqrt(2.*local.width*local.height/n*.35) : personal;
        for (auto p : survey.Scatter(n,preferred)) {
            const int island=arch ? coast(p,players ? 1 : 0,0) : int(mainland);
            if (players) plan.slots.push_back({p,0,island});
        }
    }
    return plan;
}
}
