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
    std::vector<Point> Orbit(const MapDomain& map,int members,double spacing,double separation,bool radial) const {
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
                    for (int j=0;j<i;++j) {
                        const double d=Distance(at,symmetry.Plot(p,j));
                        overlap|=d<=coreDiameter;
                        loss+=deficit(separation-d);
                    }
                    for (int j=0;j<int(result.size());++j) {
                        const double d=Distance(at,result[j]);
                        overlap|=d<=coreDiameter;
                        const bool ally=j%n==i;
                        loss+=deficit((ally ? spacing : separation)-d);
                        if (ally && !radial) home+=d*d;
                    }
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

MapSymmetry SelectSymmetry(const MapDomain& map,WaterLayout layout,int players,std::uint32_t seed)
{
    const auto mode=MapGenControls::StartingDistribution(players,CoordinateHash(players,0,seed^0x5ea171u)%100);
    // Team continents normally also allow an unpaired last member. With
    // symmetry that would leave a smaller faction. Odd populations therefore
    // use one equal sector per player (as in a free-for-all).
    const int teams=layout==WaterLayout::TeamContinent && players>=2
        ? (players%2 ? players : int(IslandTeams(players,seed).size()))
        : MapGenControls::StartingTeamCount(mode,players);
    const int n=std::max(2,teams ? teams : players);
    using T=MapSymmetry::Transform;
    T transform=T::Rotate;
    if (n==2) {
        const auto draw=CoordinateHash(players,n,seed^0x73796d6du);
        constexpr std::array mirrors{T::MirrorXY,T::MirrorSum,T::MirrorX,T::MirrorY};
        transform=players!=1 && (draw&1) ? T::Center
            : mirrors[(draw>>1)%(map.Width()==map.Height() ? 4u : 2u)];
        if (layout==WaterLayout::Inland && players>=2) {
            const int kind=StudioRandom(seed,"top-level").kind();
            if (kind==2) transform=T::Center;
            constexpr std::array axes{T::MirrorXY,T::MirrorSum,T::MirrorY,T::MirrorX};
            if (kind<=0 && (kind>=-1 || map.Width()==map.Height())) transform=axes[-kind];
        }
    }
    const int sum=map.Width()+map.Height();
    return {transform,n,sum,{sum/2,sum/2}};
}

StartPlan PlanSettlements(const MapDomain& map,WaterLayout layout,int players,int area,
    int connectivity,std::uint32_t seed)
{
    StartPlan plan;
    plan.connectivity=connectivity;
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
        const bool grouped=plan.byIsland || teams;
        const double gap=arch ? std::max(personal,allowance*std::sqrt(.55)) : personal;
        const auto spread=survey.diagonal*MapGenControls::SpreadDistance(n);
        const auto targets=survey.Orbit(map,members,gap,grouped || plan.mode==Distribution::Spread
            ? std::max(gap,spread) : gap,
            grouped && members>1 && layout==WaterLayout::Inland && survey.Unit(n,members)<.5);
        for (int i=0;i<n;++i) {
            const int team=grouped ? i+1 : 0;
            Point center{};
            for (int j=0;j<members;++j) center=center+targets[i+j*n];
            center={center.x/members,center.y/members};
            const int population=players<=1 ? int(i<players) : members;
            const int home=plan.byIsland ? coast(center,population,team) : int(mainland);
            for (int j=0;j<members;++j) {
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
