#include "TerrainRules/WalkConnectivity.h"
#include "TerrainRules/RampGeometry.h"
#include <iostream>
#include <stdexcept>
#include <cmath>
#include <vector>
#include <algorithm>
#include <set>
#include <map>
#include <numeric>
using namespace NewGenerator;
using G=LocalWalkGraph;
void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
struct Action {
    int S; char type;
    Point cell(Point a)const{
        if(type=='M')return {a.y,a.x};
        if(type=='V')return {S-a.y,S-a.x};
        return {S-a.x,S-a.y};
    }
    int slope(int s)const{
        auto q=TreadCorners(0,s);
        if(type=='M')std::swap(q[1],q[3]);
        else if(type=='V')q={q[2],q[1],q[0],q[3]};
        else std::rotate(q.begin(),q.begin()+2,q.end());
        return TreadPattern(q,0);
    }
};
void test(char type,int example) {
    MapDomain map(164,150);
    Action op{map.Width()+map.Height(),type};
    std::vector<G::Contact> cells(map.Extent()*map.Extent());
    auto at=[&](int x,int y,int side){Point p{118+x,178+y};return side?op.cell(p):p;};
    for(int s=0;s<2;++s){
        auto put=[&](int x,int y,int z=0,int slope=0,bool oneWay=false){
            auto p=at(x,y,s);check(map.InsideLocalSize(p,z,slope),"test point clipped");
            cells[map.Index(p)]={z,s?op.slope(slope):slope,oneWay};
        };
        for(int x=0;x<=20;++x){
            if(!(s&&x==10&&example==1))put(x,0,0,0,s&&x==20&&example==3);
            if(!(s&&x==10&&example==2))put(x,4);
        }
        for(int y=1;y<=3;++y){put(0,y);put(20,y);}
        if(s&&example==1)for(int x=9;x<=11;++x)put(x,-1);
        put(0,9); for(int x=1;x<=4;++x)put(x,9,x-1,1); put(5,9,4);
    }
    G graph(map,cells);
    for(int s=0;s<2;++s) {
        auto a=at(0,0,s),b=at(20,0,s);
        auto shortest=graph.Measure(a,b).length;
        auto back=graph.Measure(b,a).length;
        auto cantUse=graph.Index(at(9,0,s));
        auto alternate=graph.Distance(std::array{a},std::array{b},-1,std::array{cantUse});
        auto rise=graph.Measure(at(0,9,s),at(5,9,s)).length;
        if(rise!=5)throw std::runtime_error(std::string("wrong slope corners ")+type+" slope="+std::to_string(op.slope(1))+" rise="+std::to_string(rise));
        check(shortest==(!s?20:example==1?22:example==3?-1:20),"unexpected forward cost");
        check(back==(s&&example==1?22:20),"unexpected reverse cost");
        check(alternate==(s&&(example==2||example==3)?-1:28),"unexpected bypass");
        std::cout<<type<<'\t'<<example<<'\t'<<s<<'\t'<<shortest<<'\t'<<back<<'\t'<<alternate<<'\t'<<rise<<'\n';
    }
}
int main(){
  try{
    std::cout<<"action\tcase\tside\tforward\tback\twithout-upper-gate\tfour-step-rise\n";
    for(char op:{'M','V','R'})for(int i=0;i<4;++i)test(op,i);
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
