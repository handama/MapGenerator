// The terrain planning input in these tests is the directed geometry
// captured before the native bank and cliff solver. No published cells,
// placements, walking masks or expected outcomes are fed to the CLI.
#include "JunctionPlan.h"
#include <fstream>
#include <string>

namespace NewGenerator
{
namespace
{
std::vector<RegionGuide> relief;
std::vector<RimEdge> shared;
struct Joint {
    std::size_t type;
    Point origin;
    int datum;
    std::vector<FixedSeam> seams;
};
std::vector<Joint> contacts;
}

WaterPlan FrozenWater(const HeightField& map,int,int,std::uint32_t seed,StartPlan&,int,RegionalPlan&,int)
{
    std::ifstream in("source.curves");
    in.exceptions(std::ios::failbit|std::ios::badbit);
    std::string version,revision;
    std::uint32_t sourceSeed;
    int width,height;
    in>>version>>revision>>sourceSeed>>width>>height;
    const bool knownSurvey=(revision=="9966070" && (version=="GUIDES-1" || version=="GUIDES-2"))
        || (revision=="2fa6716" && version=="FINAL-RIMS-1");
    if (!knownSurvey || sourceSeed!=seed ||
        width!=map.Width() || height!=map.Height()) throw std::runtime_error("mismatched frozen survey");
    const auto number=[&]() {
        int n;
        in>>n;
        if (n<0) throw std::runtime_error("negative count in frozen survey");
        return n;
    };
    const auto path=[&](std::vector<Point>& points) {
        points.resize(number());
        for (auto& p : points) in>>p.x>>p.y;
    };
    const auto ring=[&]() {
        int low,closed,owner,step;
        Point at;
        std::string directions;
        in>>low>>closed>>owner>>step>>at.x>>at.y>>directions;
        std::vector<RimEdge> edges;
        for (auto ch : directions) {
            const int side=ch-'0';
            if (side<0 || side>=4) throw std::runtime_error("bad fixture direction");
            edges.push_back({at-RimEdge{{},side}.Start(),side});
            at=edges.back().End();
        }
        if (closed && at!=edges.front().Start()) throw std::runtime_error("open frozen rim");
        return Contour(low,closed!=0,std::move(edges),owner,step);
    };
    WaterPlan water;
    if (version!="GUIDES-1") {
        // The coastline generator's local choices are provenance. Its actual
        // output (the directed rims below) is the input to the current solver.
        int layout,coastSide,coastLobes;
        in>>layout>>water.area>>coastSide>>coastLobes;
        if (layout<0 || layout>int(WaterLayout::TeamContinent) || water.area<0)
            throw std::runtime_error("bad frozen water plan");
        water.layout=WaterLayout(layout);
    }
    in>>water.target;
    for (int i=number();i>0;--i) {
        WaterBody b{};
        b.kind=WaterKind(number());
        in>>b.level>>b.system>>b.containsLake;
        path(b.course); path(b.lakeMouths);
        for (auto* paths : {&b.tributaries,&b.joinedRivers}) {
            paths->resize(number());
            for (auto& p : *paths) path(p);
        }
        b.bankWidths.resize(number());
        for (auto& k : b.bankWidths) in>>k.at.x>>k.at.y>>k.width;
        std::vector<RegionSpan> basins(number());
        for (auto& r : basins) in>>r.y>>r.first>>r.past;
        if (!basins.empty()) b.lakeBasins=OutlineRegionSpans(basins,false);
        for (int k=number();k>0;--k) b.rims.push_back(ring());
        water.regions.push_back(std::move(b));
    }
    relief.resize(number());
    for (auto& r : relief) {
        in>>r.parent>>r.heightDifference>>r.sourceCount>>r.source;
        for (int i=number();i>0;--i) r.rims.push_back(ring());
    }
    shared.resize(number());
    for (auto& e : shared) in>>e.high.x>>e.high.y>>e.outward;
    RebuildWaterGuides(map,water);
    for (int i=number();i>0;--i) {
        std::size_t host,id,bank;
        int z,area,raised;
        in>>host>>id>>bank>>z>>area>>raised;
        water.islands.push_back({host,id,bank,0,0,z,area,raised,ring()});
    }
    contacts.resize(number());
    for (auto& link : contacts) {
        in>>link.type>>link.origin.x>>link.origin.y>>link.datum;
        link.seams.resize(number());
        for (auto& [e,a,b,c,d] : link.seams) in>>e.high.x>>e.high.y>>e.outward>>a>>b>>c>>d;
    }
    if (!(in>>std::ws).eof()) throw std::runtime_error("unread frozen geometry");
    return water;
}

std::vector<RegionGuide> FrozenFalls(const HeightField&,WaterPlan&,const CliffRules&,int,std::uint32_t,
    const WallSpace&,const BasinSection*,std::vector<Contour>*)
{
    return {};
}
std::vector<RegionGuide> FrozenRelief(HeightField&,int,std::uint32_t,int,
    std::vector<RegionGuide>,const ContactPlanner&)
{
    return std::move(relief);
}
void FrozenLakes(const HeightField& map,WaterPlan& water,const CliffRules& rules,std::vector<RegionGuide>&,
    std::vector<Contour>&,int,std::uint32_t)
{
    for (const auto& contact : contacts) {
        BoundaryJunction link{};
        link.shape=&rules.Transitions().at(contact.type);
        link.origin=contact.origin;
        link.datum=contact.datum;
        link.seams=contact.seams;
        water.junctions.push_back(std::move(link));
    }
    water.openContacts=false;
    water.sharedEdges.insert(shared.begin(),shared.end());
    RebuildWaterGuides(map,water);
}
}
