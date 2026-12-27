// Exercise the actual station assignment with an adjacent low island.
// The independent witness enumerates ordered spans of the same count.
#include "PathStations.cpp"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
void Check(bool ok,const char* text)
{
    if (!ok) throw std::runtime_error(text);
}

bool Crossing(const CliffRules& rules,int facing,int length,int along,int distance,int half)
{
    TerrainPlan land{HeightField(160,160)};
    auto& map=land.levels;
    const Point center{160,160};
    DistrictLink road{facing%2,2,0,center};
    road.straight=true;
    auto highway=CliffRules::Highway();
    highway.fit=GuideFit::Follow;
    for (int end : {0,1}) {
        const int face=(facing+2*end)%4;
        const auto tip=PathEnd::ToBoundary(map,center,face,highway.lanes);
        road.ends[end]={tip.terminal,face,CliffPort::Center};
    }
    const std::vector<PathDemand> paths{{road,highway}};
    auto network=PathGraph::Plan(map,paths,rules.PathFixtures());
    const auto& path=network.Sections().front();
    const auto line=path.Guide();
    const int offset=(int(line.size())-length)/2;
    const auto pos=[&](int i,int j) {
        const auto delta=line[offset+1]-line[offset];
        return line[offset]+Point{i*delta.x-j*delta.y,i*delta.y+j*delta.x};
    };
    std::vector<RegionSpan> low;
    for (int i=along-half;i<=along+half;++i) for (int j=0;j<11;++j) {
        const auto p=pos(i,distance+(distance<0 ? -j : j));
        low.push_back({p.y,p.x,p.x+1});
    }
    const auto island=UnionRegionSpans(std::move(low));
    auto& body=land.water.regions.emplace_back();
    body.kind=WaterKind::Lake;
    body.rims=CombineRegionRims(MapRims(map),OutlineRegionSpans(island,true),RimOperation::Subtract,false);
    land.wet=DescribeWaterOwners(map,land.water);
    const PathSurface surface=[&](Point p){ return ReadBoundaryCell(map,land.wet,p); };
    PathIntervals plan(int(line.size()),{PathRun::HighBridge,4});
    FixedSpace occupied;
    Check(DivideHighReach(path,rules,{offset,offset+length},plan,land,surface,occupied,false,false),
          "no station plan");
    std::vector<std::pair<int,int>> platforms;
    for (auto [s,run]:plan.Starts()) if (run.form==PathRun::Land) {
        auto cut=plan.Range(s);
        platforms.emplace_back(cut.first-1-offset,cut.last+1-offset);
    }
    constexpr int maximum=BridgeSpan::MaximumHighLength,minimum=BridgeSpan::MinimumHighLength;
    constexpr int width=2*(BridgeSpan::HeadDepth+3);
    Check(int(platforms.size())==(length+width-1)/(maximum+width),"changed relay count");
    const auto clear=[&](int a,int b) {
        for (int t=a-1;t<=b+1;++t) for (int lane=-6;lane<=6;++lane)
            if (Covers(island,pos(t,lane))) return false;
        return true;
    };
    const auto possible=[&](auto&& self,std::size_t i,int start)->bool {
        if (i==platforms.size()) return length-start>=minimum && length-start<=maximum;
        for (int at=start+minimum;at<=start+maximum && at+width+minimum<=length;++at)
            if (clear(at,at+width) && self(self,i+1,at+width)) return true;
        return false;
    };
    const bool canAvoid=possible(possible,0,0);
    int start=0;
    for (auto [a,b]:platforms) {
        Check(b-a==width && a-start>=minimum && a-start<=maximum,"invalid support limits");
        Check(!canAvoid || clear(a,b),"reachable clearance left unused");
        start=b;
    }
    Check(length-start>=minimum && length-start<=maximum,"invalid final span");
    return canAvoid;
}
}

int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int ok=0,bad=0,possible=0;
    for (int face=0;face<4;++face) for (int span:{54,68,75,82,97})
        for (int side:{-5,3,6,9}) for (int width:{3,6})
            for (int site:{span/3,span/2,2*span/3}) try {
                possible+=Crossing(rules,face,span,site,side,width);
                ++ok;
            } catch (const std::exception& e) {
                std::cout<<"FAIL face "<<face<<" span "<<span<<" site "<<site<<" distance "<<side
                    <<" half "<<width<<" "<<e.what()<<"\n";
                ++bad;
            }
    std::cout<<"relay stations "<<ok<<" passed, "<<bad<<" failed, "<<possible<<" with clearance witness\n";
    return bad!=0;
}
