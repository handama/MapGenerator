// Exercise spring-network correspondence before channel/pond union.
#include "RegionalPlan.cpp"
#include <iostream>
using namespace NewGenerator;
namespace {
std::vector<Contour> Box(int x,int y,int w,int h) {
    std::vector<RegionSpan> rows;
    for (int j=y;j<y+h;++j) rows.push_back({j,x,x+w});
    return OutlineRegionSpans(rows,false);
}
void Check(int count,int model,int block) {
    HeightField map(144,144);
    const Point centre{144,144};
    map.symmetry={MapSymmetry::Transform::Rotate,count,288,centre};
    StartPlan slots;
    slots.slots.resize(count);
    Drawing drawing(map,slots,800,100,12000,42);
    auto pool=Box(130,130,29,29);
    std::vector<WaterBody> arms;
    for (int k=0;k<count;++k) {
        auto& a=arms.emplace_back();
        a.kind=WaterKind::River;
        const auto at=[&](Point p){return map.symmetry.Map(p,k);};
        auto rings=Box(134,70,21,64);
        if (k==count-1) {
            // One loop, tandem loops, fork with loops on parallel arms,
            // and a concave bar carried around the turn as one region.
            auto holes=Box(137,84,6,10);
            if (model) holes=CombineRegionRims(holes,
                model==1 ? Box(137,105,6,9) : model==2 ? Box(146,84,6,10) : Box(137,91,13,6),
                RimOperation::Join,false);
            rings=CombineRegionRims(rings,holes,RimOperation::Subtract,false);
        }
        a.rims=map.symmetry.Images(rings,k);
        for (int y=70;y<=132;++y) a.course.push_back(at({153,y}));
        a.tributaries.push_back({at({135,72}),at({135,120}),at({153,120})});
        a.bankWidths.push_back({at({134,72}),6});
        if (block==2 && !k) a.openMouths[at({153,70})]={at({153,70})};
    }
    drawing.CompleteSpringFamily(arms,pool,[&](Point p){return block!=1 || p!=Point{135,72};});
    for (int k=0;k<count;++k) {
        const auto& a=arms[k];
        const auto at=[&](Point p){return map.symmetry.Map(p,k);};
        const bool expected=!block || k==count-1;
        if (a.rims.size()!=1+(expected ? 1+(model==1 || model==2) : 0) ||
            Covers(a.rims,at({138,86}))==expected || !Covers(pool,a.course.back()) ||
            a.bankWidths.front().at!=at({134,72}) || a.tributaries.front().front()!=at({135,72}))
            throw std::logic_error("lost or misplaced fork");
        for (auto p:a.course) if (!Covers(a.rims,p)) throw std::logic_error("exposed course");
        if (!block) for (auto r:MapInterior(map,a.rims)) for (int x=r.first;x<r.past;++x)
            if (!Covers(arms[(k+1)%count].rims,map.symmetry.Map({x,r.y}))) throw std::logic_error("partial image");
    }
}
}
int main() {
    for (int order:{2,4}) for (int model=0;model<4;++model)
        for (int block:{0,1,2}) Check(order,model,block);
    std::cout<<"8 spring networks and 16 protected controls passed\n";
}
