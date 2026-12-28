#define wmain AllJunctionContracts
#include "Tests/JunctionContracts.cpp"
#undef wmain

// Distinguish movement through a tributary, past a central island,
// and around the closed end of a hooked channel. Retain the original
// endpoint and permanent dry land under both free and blocked edits.
static void CheckBranches(int model,bool reflect,int gap)
{
    HeightField field(96,96);
    auto at=[&](int x,int y){return Point{96+(reflect?-x:x),96+y};};
    Spans rows;
    for (int y=-22;y<=22;++y) for (int x=-16;x<=30;++x) {
        bool wet=x>=0 && x<14;
        if (model==0 && y>=8 && y<=16) wet|=x>=14;
        if (model==1 && x>=6 && x<=9 && std::abs(y)<=4) wet=false;
        if (model==2) wet|=(x>=14 && y>=13) || (x>=22 && y>=-12);
        if (wet) {
            auto p=at(x,y);
            rows.push_back({p.y,p.x,p.x+1});
        }
    }
    auto water=Body(field,rows,WaterKind::River);
    auto& body=water.regions.front();
    const auto pin=at(gap,0);
    body.course={pin,at(4,12)};
    if (!model) body.tributaries={{at(24,12),at(4,12)}};
    if (model==2) body.course.push_back(at(26,-8));
    auto wet=DescribeWaterOwners(field,water);
    std::vector<bool> locks(field.Extent()*field.Extent());
    ProtectWaterEndpoints(field,water,locks);
    auto banks=water.shores;
    CurveFootprints cells{{{at(0,0)},BankSide(banks,1,BoundaryProfile::RightLayer)}};
    const auto edit=AvoidObstacles(field,banks,cells,locks,&wet);
    Require((gap<2)==!edit.blocked.empty(),"incorrect blocked face");
    if (gap>=2) {
        Require(!edit.moved.empty(),"missing clearance edit");
        RejoinBankEdits(field,water,banks);
    }
    const auto after=DescribeWaterOwners(field,water);
    if (!WaterBodyConnected(field,water.regions.front()) || !after[field.Index(pin)])
        throw std::logic_error("lost endpoint "+std::to_string(model)+" "+std::to_string(reflect)+" "+std::to_string(gap));
    if (model==1) Require(!after[field.Index(at(7,1))],"island flooded");
    if (model==2) Require(!after[field.Index(at(18,0))],"hook closed");
}

// The same contact projection has to clear a split apron, an
// offset return and a comb with two intervening low bays.
static void CheckCrowdedBank(const CliffRules& rules,int model,bool flip,int gap)
{
    HeightField map(200,200);
    const auto at=[&](int x,int y){return flip ? Point{y,x} : Point{x,y};};
    Spans basin,high;
    for (int y=153;y<256;++y) for (int x=148;x<265;++x) {
        const auto p=at(x,y);
        const int bank=model==1 && x>=208 ? 207 : 200;
        if (y>=bank) basin.push_back({p.y,p.x,p.x+1});
        if (x<184 || x>=247) continue;
        bool raised=y<185 || (x<200 && y<218) || (x>=200+gap && y<222);
        if (model==2 && x>=225 && x<235 && y>=191) raised=false;
        if (raised) high.push_back({p.y,p.x,p.x+1});
    }
    auto water=Body(map,UnionRegionSpans(std::move(basin)),WaterKind::Lake);
    water.enforceDesignTargets=false;
    water.target=water.area;
    const auto banks=water.shores;
    PlanContacts(map,water,rules);
    std::string reason;
    auto parts=IntersectPlateau(map,water,rules,UnionRegionSpans(std::move(high)),{},0,{},&reason);
    Require(!parts.empty(),"missing bank contacts");
    std::vector<RegionGuide> regions{{0,0,{}}};
    regions.insert(regions.end(),parts.begin(),parts.end());
    BindRegionGuides(map,water,DescribeRegionLevels(regions,map),banks);
    FixedSpace fixed;
    for (int x=199;x<202;++x) for (int y=197;y<=203;++y) fixed.Occupy(at(x,y));
    for (int x=199+gap;x<202+gap;++x) for (int y=202;y<=209;++y) fixed.Occupy(at(x,y));
    Require(TransitionConflict(water,fixed).has_value(),"no initial pressure");
    const auto arcs=ProjectBankContacts(map,water,regions,rules,fixed,{},banks);
    Require(!arcs.empty() && !TransitionConflict(water,fixed),"missed reserved apron");
    Require(WaterBodyConnected(map,water.regions.front()) && !map.HasFilledLevels(),"split water");
    CheckBindings(map,water,regions);
}

int wmain(int argc,wchar_t** argv)
try {
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    for (int m=0;m<3;++m) for (bool flip:{false,true}) for (int gap:{0,1,2,4})
        CheckBranches(m,flip,gap);
    for (bool turn:{false,true}) {
        for (int gap:{1,2}) CheckBoundaryMouth(turn,gap);
        CheckContactRings(rules,turn,false);
        for (bool locked:{false,true}) CheckContactRings(rules,turn,true,locked);
    }
    for (int side=0;side<4;++side) CheckOpeningFaces(side);
    for (int m=0;m<3;++m) for (bool flip:{false,true}) for (int gap:{10,14}) {
        std::cerr<<"bank "<<m<<" "<<flip<<" "<<gap<<std::endl;
        CheckCrowdedBank(rules,m,flip,gap);
    }
    std::cout<<"PASS 24 channel edits, 8 frame mouths, 6 contact rings and 12 crowded banks\n";
    return 0;
} catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
