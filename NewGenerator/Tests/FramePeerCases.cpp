// Open rim incidence under unequal lips. Keep production rim matching
// separate from the oracle, which knows the parent arc of every copy.
#include "ContourEdit.h"
#include <iostream>
using namespace NewGenerator;
namespace {
Contour Lip(int a,int b,int tier,int extent) {
    Point p{a,129-a};
    std::vector<RimEdge> edges;
    for (auto q:{Point{a+extent,p.y+extent},Point{b+extent,129-b+extent},Point{b,129-b}}) {
        while (p!=q) {
            const auto next=p+Point{std::clamp(q.x-p.x,-1,1),std::clamp(q.y-p.y,-1,1)};
            auto part=ProjectGuideEnds({},p,next);
            edges.insert(edges.end(),part.begin(),part.end());
            p=next;
        }
    }
    return {tier,false,edges};
}
void Compare(int model,MapSymmetry::Transform kind,int order,bool missing) {
    MapSymmetry action{kind,order,256,{128,128}};
    std::vector<Contour> all;
    std::vector<std::pair<int,int>> source;
    // Separate siblings, a nested tier, interleaved chains with a
    // returning outer arm, and two independent stacks.
    for (int k=0;k<order;++k) {
        const int skew=k%2;
        auto add=[&](int i,int a,int b,int z,int d) {
            if (missing && !i && k+1==order) return;
            all.push_back(action.Image(Lip(a+skew,b-skew,z,d),k));
            source.emplace_back(i,k);
        };
        if (!model) { add(0,30,42,0,10);add(1,54,79,0,17); }
        if (model==1) { add(0,30,86,0,26);add(1,46,69,4,11); }
        if (model==2) { add(0,31,96,0,24);add(1,37,50,4,10);add(2,67,87,4,14); }
        if (model==3) { add(0,28,55,0,23);add(1,32,46,4,12);add(2,69,100,0,25);add(3,81,94,4,11); }
    }
    // Deliberately break the input order.
    std::ranges::reverse(all);
    std::ranges::reverse(source);
    auto peers=action.RimPeers(all);
    for (std::size_t i=0;i<all.size();++i) {
        auto [group,k]=source[i];
        if (missing && group==0) {
            if (peers[i]!=all.size()) throw std::logic_error("accepted an incomplete family");
        } else if (peers[i]>=all.size() || source[peers[i]]!=std::pair{group,(k+1)%order})
            throw std::logic_error("wrong enclosing rim");
    }
}
}
int main() {
    int passed=0,failed=0;
    using T=MapSymmetry::Transform;
    for (int m=0;m<4;++m) for(auto t:{T::Center,T::MirrorX,T::Rotate}) for(bool missing:{false,true}) {
        try { Compare(m,t,t==T::Rotate?4:2,missing); ++passed; }
        catch(const std::exception& e) { std::cerr<<m<<" "<<int(t)<<" "<<missing<<" "<<e.what()<<std::endl;++failed; }
    }
    std::cout<<passed<<" / "<<passed+failed<<std::endl;
    return failed!=0;
}
