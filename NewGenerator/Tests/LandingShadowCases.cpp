// A reserved flat landing can still be ordinary ground. Check that
// material selection waits for a physical shadow, and that an aborted
// proposal cannot block an unrelated window on a different contour.
#include "ContourSolver.h"
#include <algorithm>
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
void Check(bool ok,const char* what)
{
    if (!ok) throw std::logic_error(what);
}

void Test(const CliffRules& rules,Point offset,int height,int kind,bool second)
{
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    const Point p{44,50},goal{55,50},far{59,65},sample=p+offset;
    const auto size=map.Extent()*map.Extent();
    const auto i=map.Index(p);
    TerrainDraft fixed;
    fixed.cells.resize(size);
    fixed.keyFrames.resize(size);
    fixed.clearLandings.resize(size);
    fixed.overhead.resize(size);
    fixed.walkLandings.push_back({p,0,goal});
    fixed.clearLandings[i]=kind!=0;
    fixed.keyFrames[i]=kind==2;
    fixed.overhead[i]=kind==3 ? 4 : 0;
    const CurveRegionValues wet;
    WalkConnectivity walk(map,wet,fixed,{}, {},&rules);
    const auto intact=[&] {
        const auto rows=walk.Inspect();
        return rows.size()==1 && rows.front().reachable && rows.front().first==p;
    };
    using Contact=WalkConnectivity::Contact;
    using Changes=WalkConnectivity::Changes;
    Changes shadow{{sample,Contact{MapDomain::Outside,6,height}}},before;
    if (second) shadow.emplace(p+(offset==Point{2,2} ? Point{-1,0} : Point{2,2}),Contact{4});
    const bool hit=height>=4 || second;
    const bool editable=kind<2;
    Check(intact(),"absent initial landing");
    const auto reject=walk.Accept(shadow,before);
    Check(bool(reject)==(hit && !editable),"wrong landing material or shadow");
    if (!reject) {
        Changes restore;
        Check(bool(walk.Accept({{p,MapDomain::Outside}},restore)) && restore.empty(),"lost dry landing requirement");
        walk.Undo(before);
    }
    Check(intact(),"undo left a projected shadow");
    Changes previous;
    Check(!walk.Accept({{far,4}},previous),"remote proposal inherited shadow");
    walk.Undo(previous);
    Check(walk.SelectBackAccess().empty(),"resurfaced a rolled back landing");
    before.clear();
    if (walk.Accept(shadow,before)) return;
    const auto selected=walk.SelectBackAccess();
    Check((std::ranges::find(selected,p)!=selected.end())==hit && intact(),"shadow ignored after rollback");
    for (const auto& [at,cell]:shadow) fixed.cells[map.Index(at)].elevation=std::uint8_t(cell.height);
    PlaceBackAccess(map,rules,fixed.cells,selected,{});
    Check(fixed.cells[i].tile==(hit ? rules.Style(Cover::Gravel).plain : 0) && !CoveredClear(map,rules,fixed.cells,p),
        "unexpected final material");
}
}

int wmain(int argc,wchar_t** argv)
try
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,false,{false,true});
    int cases=0;
    for (auto offset:BackProbes) for (int height:{3,4,5})
        for (int kind=0;kind<4;++kind) for (bool second:{false,true}) {
            Test(rules,offset,height,kind,second);
            ++cases;
        }
    std::cout<<"PASS "<<cases<<" landing shadows, rollback and final material\n";
}
catch (const std::exception& e)
{
    std::cerr<<e.what()<<'\n';
    return 1;
}
