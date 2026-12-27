// Open returns, multiple neighbours, lobes sharing a bridge-free
// contact and a split contact on one shelf. Exercise the real junction
// planner through declaration and check every surviving socket.
#include "JunctionPlan.h"
#include "CurveArrangement.h"
#include "CurveConnections.h"
#include "ContourEdit.h"
#include <iostream>

using namespace NewGenerator;
namespace {
struct Model {
    int family,rotation,obstacle;
    Point At(int x,int y) const {
        for (int i=0;i<rotation;++i) { const int u=x; x=-y; y=u; }
        return {130+x,130+y};
    }
    std::vector<Contour> Rect(int x,int y,int w,int h,bool high,bool notch=false) const {
        std::vector<RegionSpan> rows;
        for (int i=0;i<w;++i) for (int j=0;j<h;++j) {
            if (notch && i>=w-10 && j>=16 && j<h-16) continue;
            auto p=At(x+i,y+j);
            rows.push_back({p.y,p.x,p.x+1});
        }
        return OutlineRegionSpans(UnionRegionSpans(std::move(rows)),high);
    }
    // Group by unordered endpoints directly from the original edges.
    // A retained station on one of the two paths destroys that return.
    int CheckPairs(const HeightField& map,std::span<const Contour> arms) const {
        CurveArrangement faces(map,arms);
        FixtureLayout layout;
        FixtureLayout::Curves records;
        std::map<std::pair<Point,Point>,std::vector<std::size_t>> pairs;
        for (std::size_t i=0;i<arms.size();++i) {
            const auto& arm=arms[i];
            const auto& edges=arm.Edges();
            records.emplace(CurveId{CurveId::Boundary,i},CurveRecord{int(edges.size()),arm.closed});
            if (arm.closed) continue;
            auto a=edges.front().Start(),b=edges.back().End();
            if (b<a) std::swap(a,b);
            pairs[{a,b}].push_back(i);
        }
        layout.Connect(std::move(records));
        int count=0;
        for (const auto& [ends,ids]:pairs) if (ids.size()>1) {
            auto [p,q]=ends;
            if (faces.UnboundReturn(p,layout,{})!=q || faces.UnboundReturn(q,layout,{})!=p)
                throw std::runtime_error("missing return");
            std::set<RimEdge> fixed;
            for (std::size_t j=1;j<ids.size();++j) {
                const auto& path=arms[ids[j]].Edges();
                fixed.insert(path[path.size()/2]);
                if (bool(faces.UnboundReturn(q,layout,fixed))!=(j+1<ids.size()))
                    throw std::runtime_error("pinned arm counted as a free continuation");
            }
            ++count;
        }
        for (const auto& [ends,ids]:pairs) if (ids.size()==1 &&
                faces.UnboundReturn(ends.first,layout,{})==ends.second)
            throw std::runtime_error("unrelated arms were paired");
        return count;
    }
    int Run(const CliffRules& rules) const {
        HeightField map(130,130);
        WaterPlan water;
        auto& body=water.regions.emplace_back();
        body.kind=WaterKind::Lake;
        body.system=1;
        body.rims=Rect(0,-52,38,104,false);
        RebuildWaterGuides(map,water);
        const auto original=water.shores;
        std::vector<RegionGuide> regions{{0,0,{}}};
        const bool split=family==4;
        const auto add=[&](int x,int y,int w,int h,bool cut=false) {
            regions.push_back({0,4,Rect(x,y,w,h,true,cut)});
        };
        if (split) add(-31,-32,31,64,true);
        else add(-41,-31,41,17);
        if (family==1 || family==3) add(38,-21,24,32);
        if (family==2 || family==3) add(-21,0,21,26);
        const auto relief=DescribeRegionLevels(regions,map);
        std::set<RimEdge> dry;
        for (const auto& arc:relief) dry.insert(arc.Edges().begin(),arc.Edges().end());
        for (const auto& arc:original) for (auto e:arc.Edges()) if (dry.contains(e)) water.sharedEdges.insert(e);
        water.openContacts=true;
        RebuildWaterGuides(map,water);
        auto arcs=BindRegionGuides(map,water,relief,{});
        arcs.insert(arcs.end(),water.shores.begin(),water.shores.end());
        const int returns=CheckPairs(map,arcs);
        if (!returns) throw std::runtime_error("model lost its coupled ends");
        FixedSpace held;
        if (obstacle) {
            const int y=split ? -32 : -31;
            for (int x=-1;x<=1;++x) for (int j=y-1;j<y+obstacle;++j) held.Occupy(At(x,j));
        }
        const auto guides=BindBankContacts(map,water,regions,rules,held,{},original);
        const int joints=2*(int(regions.size())-1+int(split));
        if (int(water.junctions.size())!=joints || water.openContacts || map.HasFilledLevels() ||
            !WaterBodyConnected(map,water.regions.front())) throw std::runtime_error("lost contact or filled terrain");
        auto bound=ReliefArcs(DescribeRegionLevels(regions,map),water);
        BindJunctions(map,water.junctions,bound,water.shores);
        for (const auto& joint:water.junctions)
            if (joint.bindings.size()!=joint.shape->sockets.size() || !held.Fits(joint.Space()))
                throw std::runtime_error("unbound socket or occupied footprint");
        return returns;
    }
};
}
int main(int argc,char** argv)
{
    if (argc<3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int bad=0;
    for (int family=0;family<5;++family) {
        int passed=0,pairs=0;
        for (int r=0;r<4;++r) for (int obstacle:{0,1,4}) {
            try { pairs+=Model{family,r,obstacle}.Run(rules); ++passed; }
            catch (const std::exception& ex) {
                if (++bad<10) std::cout<<"FAIL "<<family<<" "<<r<<" "<<obstacle<<" "<<ex.what()<<"\n";
            }
        }
        std::cout<<"return model "<<family<<" passed "<<passed<<"/12 pairs "<<pairs<<"\n";
    }
    return bad!=0;
}
