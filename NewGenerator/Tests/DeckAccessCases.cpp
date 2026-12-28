// Survey of the lower floor under real elevated abutments. A narrow
// transverse route is not open merely because the deck is an overlay.
#include "TrailLayout.cpp"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
constexpr std::array<Point,6> offsets{{{0,-1},{-1,0},{2,2},{1,1},{-1,1},{1,-1}}};

bool Underpass(const HeightField& map,const CliffRules& rules,int base,int length,bool alongX,bool paved)
{
    const Point origin{75,85};
    const BridgeSpan span{origin,origin+(alongX ? Point{length,0} : Point{0,length}),base+4,paved,true};
    if (!span.ValidExtent()) throw std::runtime_error("bad span");
    const auto space=span.Declaration(rules,map,[&](Point){return BoundarySurfaceCell{base,0};});
    std::vector<int> flat(map.Extent()*map.Extent(),MapDomain::Outside);
    for (int i=span.DeckFirst();i<span.DeckPast();++i)
        for (int lane=-4;lane<=4;++lane) flat[map.Index(span.At(i,lane))]=base;
    LocalWalkGraph walk(map,flat,{});
    const auto crosses=[&] {
        const auto comps=walk.Components();
        const auto low=comps.label[walk.Index(span.At(span.DeckFirst(),-4))];
        return low && low==comps.label[walk.Index(span.At(span.DeckFirst(),4))];
    };
    if (!crosses()) throw std::runtime_error("missing control crossing");
    std::set<Point> expected;
    for (auto p:space.body) if (!space.overlays.contains(p)) expected.insert(p);
    for (auto [p,z]:space.overhead.Cells()) if (flat[map.Index(p)]==base && z>base)
        for (auto d:offsets) if (space.tops.Plane(p+d).value_or(-100)>=base+4) expected.insert(p);
    std::vector<Point> cells;
    BridgeObstructions(map,rules,space,walk,cells);
    if (std::set<Point>(cells.begin(),cells.end())!=expected) throw std::runtime_error("wrong lower footprint");
    walk.ExcludeFoundations(cells);
    const bool open=crosses();
    if ((length==5 && open) || (length>=9 && !open)) throw std::runtime_error("lost or invented underpass");
    return open;
}

void Occlusion(const HeightField& map,const LocalWalkGraph& walk,const CliffRules& rules,int base,Point d,int rise)
{
    const Point p{88,88};
    FixedSpace space;
    space.overhead.Add(base+4,{p});
    if (rise) space.tops.Add(base+rise,{p+d});
    std::vector<Point> cells;
    BridgeObstructions(map,rules,space,walk,cells);
    if ((std::ranges::find(cells,p)!=cells.end())!=(rise>=4 && std::ranges::find(offsets,d)!=offsets.end()))
        throw std::runtime_error("wrong floor threshold");
}
}
int wmain(int argc,wchar_t** argv)
try
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int open=0,total=0,checks=0;
    for (int base:{0,4}) {
        HeightField map(96,96,base);
        DescribeRegionLevels({},map);
        const CurveRegionValues wet;
        LocalWalkGraph walk(map,wet,{});
        for (int x=-2;x<=2;++x) for (int y=-2;y<=2;++y) for (int rise:{0,3,4,8}) {
            Occlusion(map,walk,rules,base,{x,y},rise);
            ++checks;
        }
        for (int length:{5,6,7,9,15,22,27}) for (bool alongX:{false,true}) for (bool paved:{false,true}) {
            open+=Underpass(map,rules,base,length,alongX,paved);
            ++total;
        }
    }
    std::cout<<"deck access "<<total<<" spans, "<<open<<" open, "<<checks<<" height probes passed\n";
}
catch (const std::exception& e) {std::cout<<"FAIL "<<e.what()<<"\n";return 1;}
