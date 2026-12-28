// A straight road fixes dry cells even far away from a bend.
// A deck at the same station can leave its retained wet face below.
#include "RoadLayout.cpp"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
// Independently price both ways around the flared end of a straight
// inlet. Pulling an arm back by one row must not give credit for
// circling the corner of the lip from inside the approach.
bool Inlet(const CliffRules& rules,int axis,int side,int depth,int width,int lip,int level)
{
    TerrainPlan terrain{HeightField(64,64,level)};
    auto& map=terrain.levels;
    DescribeRegionLevels({},map);
    const Corridor lane{axis,64,42,86};
    const int left=64-width/2,right=left+width-1;
    std::map<int,std::pair<int,int>> rows;
    for (int t=-16;t<=depth;++t) {
        const int extra=t==depth ? lip : 0;
        const Corridor cross{axis,64+side*t};
        for (int x=left-extra;x<=right+extra;++x) {
            const auto p=cross.At(x);
            auto [it,fresh]=rows.try_emplace(p.y,p.x,p.x+1);
            it->second.first=std::min(it->second.first,p.x);
            it->second.second=std::max(it->second.second,p.x+1);
        }
    }
    std::vector<RegionSpan> runs;
    for (auto [y,xx]:rows) runs.push_back({y,xx.first,xx.second});
    const auto bank=OutlineRegionSpans(runs,false);
    terrain.wet=CurveRegionValues(map.Extent(),std::array{CurveRegionSource{1,bank}});
    LocalWalkGraph walking(map,terrain.wet,{});
    const Survey survey{terrain,walking,false,rules};
    const BridgeSpan raw{lane.At(left-1),lane.At(right+1),level};
    const auto seat=survey.TravelSpan(raw);
    const int detour=2*(depth+1)+4*std::max(0,lip-2);
    const auto before=walking.Measure(raw.At(-1),raw.At(raw.Length()+1));
    const bool shorter=before.length-raw.Length()-2>=15 && detour<15;
    // A valley bridge uses the heads above the inlet. Neither the low
    // bypass nor a parallel deck can determine the high bridge benefit.
    const BridgeSpan high{lane.At(54),lane.At(77),level+4,true,true};
    const Corridor other{axis,60,42,86};
    const BridgeSpan parallel{other.At(54),other.At(77),level+4,true,true};
    const int cost=survey.Conflict(lane,42,86);
    if ((cost>=10000)!=(detour<15) || survey.Conflict(lane,42,86,std::array{parallel})!=cost ||
        survey.Conflict(lane,42,86,std::array{high})>=10000)
        throw std::logic_error("priced an inlet under an independent high deck");
    const auto [around,via]=seat.Measure(walking);
    if (via.length!=width+5 || around.length-via.length!=detour ||
        BridgeBenefit(around,via)!=(detour>=15))
        throw std::logic_error("bank journey disagrees with the two routes around an inlet");
    return shorter;
}

// Use an independent enumeration of actual rows covered by the
// approach and by a three-lane road. Include exact boundary contacts.
int Landings(const CliffRules& rules)
{
    TerrainPlan terrain{HeightField(64,64,0)};
    auto& map=terrain.levels;
    DescribeRegionLevels({},map);
    LocalWalkGraph walking(map,terrain.wet,{});
    int checked=0;
    for (int axis:{0,1}) for (int length:{6,15,22}) {
        const Corridor c{axis,64,52,52+length};
        terrain.water.approaches={{c.At(52),c.At(52+length),1,2,length}};
        const Survey survey{terrain,walking,false,rules};
        std::set<Point> occupied;
        for (int row=52-BankApproach::Apron;row<=52+length+BankApproach::Apron;++row)
            for (int lane=-BankApproach::HalfWidth;lane<=BankApproach::HalfWidth;++lane)
                occupied.insert(Corridor{axis,64+lane}.At(row));
        for (int t=40;t<=88;++t) for (int lane=56;lane<=72;++lane) {
            const auto p=Corridor{axis,lane}.At(t);
            bool contact=false;
            for (int y=-survey.half;y<=survey.half;++y) for (int x=-survey.half;x<=survey.half;++x)
                contact|=occupied.contains(p+Point{x,y});
            if (survey.LeavesBankRoom(p)==contact) throw std::logic_error("district took a reserved mouth");
            ++checked;
        }
    }
    return checked;
}

void Through(const CliffRules& rules,int axis,int side,int gap,int delta,int level,bool wet,bool first)
{
    TerrainPlan terrain{HeightField(90,90,level)};
    auto& map=terrain.levels;
    DescribeRegionLevels({},map);
    if (wet) {
        std::vector<RegionSpan> rows;
        for (int y=54;y<=126;++y) rows.push_back({y,54,126});
        const auto bank=OutlineRegionSpans(rows,false);
        terrain.wet=CurveRegionValues(map.Extent(),std::array{CurveRegionSource{1,bank}});
    }
    const auto center=ReadBoundaryCell(map,terrain.wet,{90,90});
    if (center.level!=level || center.waterOwner!=int(wet)) throw std::logic_error("invalid survey");
    LocalWalkGraph walking(map,terrain.wet,{});
    const auto half=CliffRules::Highway().lanes/2;
    const Corridor c{axis,90,58,122};
    const auto step=Direction[axis^1];
    const auto tip=c.At(90+delta)+Point{side*gap*step.x,side*gap*step.y};
    const Survey survey{terrain,walking,false,rules,map,half,{tip}};
    const int border=half+FlatApronReach+1;
    const auto before=90+delta-border;
    const auto test=[&](int a,int b,bool affected) {
        const bool blocked=survey.Strip(c,a,b)==Survey::Occupied;
        if (blocked!=(!wet && affected && gap<=border)) throw std::logic_error("wrong interval");
    };
    if (first) test(c.begin,before-1,false);
    test(c.begin,c.end,true);
    test(before,before,true);
    test(before+2*border+1,c.end,false);
    if (!first) test(c.begin,before-1,false);
}

// A clipped shore fixes a wet terminal independently of any river
// station. A split in the interior needs no extra road exclusion.
void Outlet(const CliffRules& rules,int angle,int side,int offset,int inset,int margin)
{
    TerrainPlan terrain{HeightField(90,90)};
    auto& map=terrain.levels;
    DescribeRegionLevels({},map);
    const auto a=Direction[angle],b=Direction[(angle+1)%4];
    auto p=map.symmetry.center+Point{offset*(a.x-b.x),offset*(a.y-b.y)};
    while (map.Contains(p-a-b)) p=p-a-b;
    if (map.Contains(p-a)) p=p-a;
    if (map.Contains(p-b)) p=p-b;
    for (int i=0;i<inset;++i) p=p+a+b;
    const RimEdge edge{p,(angle+side)%4};
    terrain.water.shores.emplace_back(0,false,std::vector{edge},1);
    LocalWalkGraph walking(map,terrain.wet,{});
    const Survey survey{terrain,walking,false,rules};
    const auto setback=std::max(margin,survey.half+1)+FlatApronReach;
    for (int dx=-setback-1;dx<=setback+1;++dx) for (int dy=-setback-1;dy<=setback+1;++dy) {
        const bool expected=!inset && std::max(std::abs(dx),std::abs(dy))<=setback;
        if (survey.NearRetainedEndpoint(edge.Low()+Point{dx,dy},margin)!=expected)
            throw std::logic_error("wrong wet outlet clearance");
    }
}

void Spacing(int sign,int scale,int hole,int shift,int gap)
{
    std::vector<int> axes;
    for (int k=0;k<=scale;++k) {
        const int p=k*sign+shift;
        if (std::abs(k-scale/2)>hole) axes.push_back(p);
    }
    BankApproach::Frontage side;
    for (int x:axes) side.Include(x);
    const auto free=[&](int a,int b) {
        return BankApproach::Separation({a,11},{a,24},{b,13},{b,22})>BankApproach::SameReachSpacing;
    };
    bool pair=false,kept=false;
    const int chosen=shift+sign*gap;
    for (int a:axes) {
        for (int b:axes) pair|=free(a,b);
        kept|=free(a,chosen);
    }
    if (side.Divides(chosen)!=(pair && !kept)) throw std::logic_error("lost bridge alternative");
}
}
int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int bays=0,overpriced=0;
    for (int axis:{0,1}) for (int side:{-1,1}) for (int depth:{4,5,6,7,8}) for (int width:{2,3,5})
        for (int lip:{0,1,2,3}) for (int z:{0,4}) {
            overpriced+=Inlet(rules,axis,side,depth,width,lip,z);
            ++bays;
        }
    if (!overpriced) throw std::logic_error("missing shallow bypass controls");
    std::cout<<"inlets "<<bays<<", overvalued raw chords "<<overpriced<<", landing clearances "<<Landings(rules)<<"\n";
    int strips=0,spans=0,outlets=0;
    for (int angle=0;angle<4;++angle) for (int side:{0,1}) for (int offset:{-17,1,22})
        for (int inset:{0,2,9}) for (int margin:{1,3,6}) {
            Outlet(rules,angle,side,offset,inset,margin);++outlets;
        }
    std::cout<<"wet outlets "<<outlets<<" passed\n";
    for (int axis:{0,1}) for (int side:{-1,1}) for (int gap=0;gap<=5;++gap)
        for (int station:{-16,0,13}) for (int z:{0,4}) for (bool water:{false,true}) for (bool cache:{false,true}) {
            Through(rules,axis,side,gap,station,z,water,cache);++strips;
        }
    for (int side:{-1,1}) for (int span:{19,30,31,36,45,53,62}) for (int gap:{-1,0,2,9})
        for (int offset:{-105,14,103}) for (int lane=-2;lane<=span+2;++lane) {
            Spacing(side,span,gap,offset,lane);++spans;
        }
    std::cout<<"corridor intervals "<<strips<<", independent bridge axes "<<spans<<" passed\n";
}
