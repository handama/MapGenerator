#include "StartPlan.h"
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

int StartPlan::RequiredGroup(std::size_t player,bool wet) const
{
    const auto& place=slots.at(player);
    if (coasts.empty() && wet && connectivity>50) return 1;
    if (place.island && (byIsland || connectivity>=WaterPlan::FullConnectivity))
        return coasts.at(place.island-1).link;
    return connectivity>50 ? place.team : 0;
}

namespace
{
double Distance(Point a,Point b) { return std::hypot(a.x-b.x,a.y-b.y); }

// Stratify reference sites in screen space. A site is a preference,
// not a foundation. Actual 6x6 cores require the committed walk graph.
struct Survey {
    MapGenConnections::LocalSizeRect bounds;
    int width;
    double diagonal,footprint;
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
          footprint(std::ceil(std::sqrt(area/(2*std::numbers::pi)))+3),salt(key)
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
                for (Point q : centers) {
                    if (p==q) return std::pair{std::numeric_limits<double>::max(),0u};
                    const auto deficit=std::max(0.,gap-Distance(p,q));
                    loss+=deficit*deficit;
                    worst=std::max(worst,deficit*deficit);
                }
                return std::pair{loss+worst,CoordinateHash(p.x,p.y,salt)};
            };
            centers.push_back(*std::ranges::min_element(sites,{},rank));
        }
        return centers;
    }

    Point Member(Point home,std::span<const Point> centers,std::span<const StartPlan::Slot> assigned,double spacing) {
        const auto score=[&](Point p) {
            const double r=Distance(p,home);
            double nearest=r;
            for (auto c : centers) nearest=std::min(nearest,Distance(p,c));
            double deficits=0;
            for (const auto& peer : assigned) {
                const auto gap=std::max(0.,spacing-Distance(p,peer.target));
                deficits+=gap*gap;
            }
            // Keep the legacy pair layout's preference for the own half
            // while accounting for both complete starting footprints.
            return std::tuple{centers.size()==2 && nearest<r,r*r+4*(r*r-nearest*nearest)+12*deficits,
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
            : connectivity>50 && affiliation ? affiliation : island;
        plan.coasts.push_back({at,n,affiliation,link,affiliation});
        return island;
    };
    if (mainland) coast(survey.Terrain(local.width*.5,local.height*.5),players,0);
    const int teams=MapGenControls::StartingTeamCount(plan.mode,players);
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
