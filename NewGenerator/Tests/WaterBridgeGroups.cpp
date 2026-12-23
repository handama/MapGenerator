// Directed channel fixtures linked to the same Release objects as the CLI.
#include "GroundBridge.h"

#include <iostream>
#include <set>
#include <stdexcept>

using namespace NewGenerator;

namespace
{
void Require(bool ok,const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

// One continuous reach per sector. Both axes occur on the quarter turn.
// Replacing one throat with a pool leaves all other sectors unchanged.
WaterPlan Channels(const HeightField& map,bool shared=false,bool missing=false)
{
    const auto& action=map.symmetry;
    WaterPlan plan;
    const int station=shared ? 120 : 80;
    for (int k=0;k<(shared ? 1 : action.order);++k) {
        std::vector<RegionSpan> rows;
        for (int y=station-25;y<=station+25;++y) {
            const bool narrow=std::abs(y-station)<=8 && !(missing && k==1);
            // In trial77/river100 the two wet rows end immediately
            // before the map centre. The far bank covers the centre.
            const int x=shared ? 118 : 119;
            rows.push_back(narrow ? RegionSpan{y,x,x+2} : RegionSpan{y,116,125});
        }
        WaterBody body{};
        body.kind=WaterKind::River;
        body.rims=action.Images(OutlineRegionSpans(rows,false),k);
        for (int y : {station-25,station+25}) body.course.push_back(action.Map({120,y},k));
        plan.regions.push_back(std::move(body));
    }
    RebuildWaterGuides(map,plan);
    return plan;
}

void Check(const CliffRules& rules,int order)
{
    HeightField map(120,120,0);
    using Transform=MapSymmetry::Transform;
    map.symmetry={order==2 ? Transform::Center : Transform::Rotate,order,240,{120,120}};
    const auto survey=[&](WaterPlan plan,int connectivity=100,const PathBridges* prior=nullptr) {
        auto ground=map;
        auto wet=DescribeWaterOwners(ground,plan);
        const auto before=plan.shores;
        const auto bridges=PlanWaterBridges(ground,plan,wet,rules,{},{},connectivity,19,nullptr,prior);
        Require(!ground.HasFilledLevels(),"bridge planning filled the terrain");
        Require(ground.fixtures.Items().size()==bridges.size(),"partial water bridge declaration");
        if (bridges.empty()) {
            Require(plan.shores.size()==before.size(),"rejected group changed the shore count");
            for (std::size_t i=0;i<before.size();++i)
                Require(plan.shores[i].Edges()==before[i].Edges(),"rejected group edited a bank");
        }
        LocalWalkGraph walk(ground,wet,{});
        for (const auto& bridge : bridges) walk.Attach(bridge);
        for (const auto& bridge : bridges) {
            Require(WaterBridgeRoute(ground,bridge).Issue(walk).empty(),"invalid grouped crossing");
            for (const auto& bank : bridge.banks)
                ConfirmCurveConnection(ground,plan.shores.at(bank.contour),bank);
        }
        return bridges;
    };
    auto plan=Channels(map);
    // The reaches lie inside a shared primary island. The enclosing
    // sea must not disqualify legal river cuts on the island.
    std::vector<RegionSpan> land;
    for (int y=44;y<=196;++y) {
        const int half=88-std::abs(y-120);
        land.push_back({y,120-half,121+half});
    }
    const int area=RegionArea(map,land);
    plan.primary.push_back({{120,120},order,area,area,OutlineRegionSpans(land,true)});
    const auto bridges=survey(plan);
    Require(int(bridges.size())==order,"missing corresponding water bridge");
    std::set<Point> centres;
    for (const auto& b : bridges) centres.insert(b.origin+b.origin+b.shape->Offset(1,3));
    for (auto p : centres) {
        const auto [x,y]=map.symmetry.Project(p.x*.5,p.y*.5);
        Require(centres.contains({int(2*x),int(2*y)}),"paired bridge centres do not rotate");
    }
    Require(survey(Channels(map,false,true)).empty(),"single unpaired crossing on a widened reach");
    Require(survey(plan,0).empty(),"crossing despite zero connectivity");
    if (order!=2) return;
    auto middle=Channels(map,true);
    const auto shared=survey(middle);
    Require(shared.size()==1,"the shared middle reach needs one crossing");
    const auto& b=shared.front();
    const auto center=b.origin+b.origin+b.shape->Offset(1,3);
    Require(center.x==237 && std::abs(center.y-240)==1,"shared crossing is off centre");
    // A nearby three-lane road shortens the original walk below 21.
    PathBridges roads;
    roads.spans.push_back({BridgeSpan{{117,124},{122,124},0}});
    Require(survey(middle,100,&roads).empty(),"ignored the existing highway bypass");
    std::vector<RegionSpan> west;
    for (int y=70;y<170;++y) west.push_back({y,90,119});
    const auto rim=OutlineRegionSpans(west,true);
    const std::array label{CurveRegionSource{1,rim}};
    middle.islandGroups=CurveRegionValues(map.Extent(),label,2);
    Require(survey(middle,75).empty(),"crossing linked prohibited access groups");
    for (auto& body : plan.regions) body.seaBasins=body.rims;
    Require(survey(plan).empty(),"treated the sea as a narrow river");
}
}

int wmain(int argc,wchar_t** argv)
try {
    Require(argc==3,"expected theater and tiles");
    const auto rules=CliffRules::Load(argv[1],argv[2],false,true);
    for (int order : {2,4}) Check(rules,order);
    std::cout<<"PASS shared, paired and four-way water bridges, missing reach, sea, access and highway bypass\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
