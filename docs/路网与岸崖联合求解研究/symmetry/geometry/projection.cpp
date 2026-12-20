#include "HeightField.h"
#include "TerrainRules/RampGeometry.h"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;
int main(){
  std::cout<<"W\tH\tlevel\tslope\tphysical\tphysical-R-out\tlocal\tlocal-M-out\tlocal-V-out\tlocal-R-out\n";
  for(auto [w,h]:{Point{112,112},Point{113,112},Point{164,150},Point{200,200}}){
    MapDomain map(w,h);int s=w+h;
    for(int z:{0,4,8,12})for(int slope:{0,1}){
      int count=0,phys=0,m=0,v=0,r=0,p=0;
      for(int y=1;y<s;++y){
        auto [a,b]=map.AxisRange(y);
        for(int x=a;x<=b;++x){
          Point q{x,y},M{y,x},V{s-y,s-x},R{s-x,s-y};
          if(!map.Contains(q)||!map.Contains(M))throw std::runtime_error("physical");
          ++phys;
          p+=!map.Contains(R);
          if(!map.InsideLocalSize(q,z,slope))continue;
          ++count;
          m+=!map.InsideLocalSize(M,z,slope==1?2:0);
          auto corners=TreadCorners(0,slope);
          corners={corners[2],corners[1],corners[0],corners[3]};
          v+=!map.InsideLocalSize(V,z,TreadPattern(corners,0));
          r+=!map.InsideLocalSize(R,z,slope==1?3:0);
        }
      }
      if(m||!v||!p||!r||phys!=(2*w-1)*h)throw std::runtime_error("bad counts");
      std::cout<<w<<'\t'<<h<<'\t'<<z<<'\t'<<slope<<'\t'<<phys<<'\t'<<p<<'\t'<<count<<'\t'<<m<<'\t'<<v<<'\t'<<r<<'\n';
    }
  }
}
