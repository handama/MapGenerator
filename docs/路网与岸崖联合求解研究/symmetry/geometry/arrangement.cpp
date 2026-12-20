#include "CurveArrangement.h"
#include "ContourEdit.h"
#include <iostream>
#include <stdexcept>
#include <cmath>
#include <vector>
#include <algorithm>
#include <set>
#include <map>
#include <numeric>
using namespace NewGenerator;
using G=CurveArrangement;
using V=std::vector<Point>;
using C=std::vector<Contour>;
void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
V box(Point o,int r,bool bump=false) {
    auto [x,y]=o;
    V v{{x-r,y-r}};
    if(bump)v.insert(v.end(),{{x-2,y-r},{x-2,y-r-1},{x+2,y-r-1},{x+2,y-r}});
    v.insert(v.end(),{{x+r,y-r},{x+r,y+r},{x-r,y+r}});return v;
}
std::vector<RimEdge> steps(const V& v) {
    constexpr Point corner[]{{0,0},{1,0},{1,1},{0,1}};
    std::vector<RimEdge> result;
    for(size_t i=0;i<v.size();++i){
        auto a=v[i],b=v[(i+1)%v.size()];
        check((a.x==b.x)!=(a.y==b.y),"not orthogonal");
        int move=(a.x==b.x)?(b.y>a.y?2:0):(b.x>a.x?1:3);
        int outward=(move+3)%4;
        for(;a!=b;a=a+Direction[move])result.push_back({a-corner[outward],outward});
    }
    check(ContinuousGuide(result,true),"open ring");
    return result;
}
struct Action {
    int S; char type;
    Point vertex(Point a)const{
        if(type=='M')return {a.y,a.x};
        if(type=='V')return {S+1-a.y,S+1-a.x};
        return {S+1-a.x,S+1-a.y};
    }
    V ring(V a)const{for(auto& p:a)p=vertex(p);if(type!='R')std::ranges::reverse(a);return a;}
    Point cell(Point a)const{
        if(type=='M')return {a.y,a.x};
        if(type=='V')return {S-a.y,S-a.x};
        return {S-a.x,S-a.y};
    }
};
std::pair<int,int> paired(const G& graph,const C& curves,bool exact,Action op) {
    std::map<G::Id,G::Id> faces;
    std::set<G::Id> supports;
    constexpr int ids[]={3,4,5,0,1,2,6};
    for(size_t i=0;i<curves.size();++i){
        const auto& p=graph.Path(i);const auto& q=graph.Path(ids[i]);
        for(auto h:p){
            check(supports.insert(h/2).second,"duplicate support");
            auto e=graph.Edge(h);check(graph.Edge(G::Twin(h)).high==e.Low(),"bad twin");
            if(exact){
                auto found=std::ranges::find_if(q,[&](auto k){auto t=graph.Edge(k);return op.cell(e.high)==t.high&&op.cell(e.Low())==t.Low();});
                check(found!=q.end(),"wrong transformed high/dry side");
            }
            for(bool rev:{false,true}){
                auto l=graph.Half(rev?G::Twin(h):h).face;
                auto r=graph.Half(rev?G::Twin(q[0]):q[0]).face;
                check(faces.emplace(l,r).first->second==r,"inconsistent directed face map");
                const auto& a=graph.Region(l);const auto& b=graph.Region(r);
                check(a.surface&&b.surface&&a.surface->level==b.surface->level,"bad levels");
                int water=a.surface->waterOwner;
                check((water?3-water:0)==b.surface->waterOwner,"mismatched lake owner");
                check(a.cycles.size()==b.cycles.size(),"hole count");
            }
        }
    }
    for(auto [a,b]:faces)check(faces.at(b)==a,"non-involutive mapping");
    check(faces.size()==8,"missing faces");
    return {int(faces.size()),int(supports.size())};
}
void testcase(int W,int H,char type) {
    const int S=W+H;Action op{S,type};MapDomain map(W,H);
    Point a=type=='V'?Point{(S+1)/2-60,(S+1)/2+20}:Point{(S+1)/2-24,(S+1)/2+22};
    auto layout=[&](bool detail){
        C result;
        for(bool pair:{false,true})for(int j=0;j<3;++j){
            auto points=box(a,j==0?12:j==1?7:3,pair&&j==0&&detail);
            if(j==1)std::ranges::reverse(points);
            if(pair)points=op.ring(points);
            auto e=steps(points);
            check(std::ranges::all_of(e,[&](auto edge){return edge.InMap(map);}),"outside map");
            result.emplace_back(j?4:0,true,std::move(e),j?1+int(pair):0);
        }
        int l=(S+1)/2-6,r=S+1-l;
        V shared{{l,l},{r,l},{r,r},{l,r}};
        result.emplace_back(0,true,steps(shared));
        return result;
    };
    const C original=layout(false),detail=layout(true);
    const G before(map,original),after(map,detail);
    check(!before.CheckSides(),"bad initial sides");
    check(!after.CheckPaving(before),"changed topology");
    auto [faces,bare]=paired(before,original,true,op);
    auto [same,decorated]=paired(after,detail,false,op);
    check(bare+2==decorated&&faces==same,"detail did not change");
    bool duplicate=false;
    try{auto bad=original;bad.push_back(bad[6]);G g(map,bad);}
    catch(const std::logic_error& e){duplicate=std::string(e.what()).find("duplicate directed guide")!=std::string::npos;}
    check(duplicate,"duplicate went unnoticed");
    auto bad=original;
    std::swap(bad[2],bad[5]);bad[2].waterRegion=2;bad[5].waterRegion=1;
    G wrong(map,bad);
    check(!wrong.CheckSides(),"bad parent setup");
    check(bool(wrong.CheckEnclosures(before,{})),"wrong parent went unnoticed");
    auto flipped=original;auto pts=op.ring(box(a,7));
    flipped[4]=Contour(4,true,steps(pts),2);
    check(bool(G(map,flipped).CheckSides()),"wrong shore orientation went unnoticed");
    std::cout<<type<<'\t'<<W<<'\t'<<H<<'\t'<<original.size()<<'\t'<<faces<<'\t'<<bare<<'\t'<<decorated<<"\tOK\tOK\tOK\n";
}
int main(){
    try {
        std::cout<<"operation\twidth\theight\trings\tfaces\toriginal-edges\tedited-edges\tduplicate-rejected\twrong-parent-rejected\twrong-side-rejected\n";
        for(auto [w,h]:{Point{112,112},Point{113,112},Point{164,150},Point{200,200}})
            for(char op:{'M','V','R'})testcase(w,h,op);
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
