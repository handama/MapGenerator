#include "TerrainRules/CliffRules.h"
#include "TerrainRules/RampGeometry.h"
#include <iostream>
#include <stdexcept>
#include <string>
using namespace NewGenerator;
namespace {
const char* family[]={"Cliff","Shore","WaterCliff","Highway","Trail"};
void start(std::string name,int id,int n=1) { std::cout<<"S "<<name<<" "<<id<<" "<<n<<"\n"; }
void point(const char* group,Point p) { std::cout<<group<<" "<<p.x<<" "<<p.y<<"\n"; }
void port(CliffPort p,BoundaryFamily f,int level=0) {
    auto d=GridStep(p.facing);
    auto side=p.side ? Direction[CliffOutward(p)] : Point{};
    std::cout<<"P "<<p.cell.x<<" "<<p.cell.y<<" "<<d.x<<" "<<d.y<<" "<<side.x<<" "<<side.y<<" "<<int(f)<<" "<<level<<"\n";
}
void frames(const auto& set) { for (auto& f:set) {
    std::cout<<"F "<<f.offset.x<<" "<<f.offset.y<<" "<<int(f.elevation)<<" "<<int(f.slope)<<" "<<int(f.terrain)<<" "<<int(f.subTile)<<"\n";
}}
void ramp(const RampShape& r,int i,std::string name) {
    start(name,i);
    for(auto p:r.ports)port(p,BoundaryFamily::Cliff);
    point("U",r.upperLanding);point("L",r.lowerLanding);
    if(r.passage)for(auto m:r.passage->ports)port(m.seam,m.family,m.elevation);
    frames(r.frames);
}
}
int wmain(int argc,wchar_t** argv) {
    if(argc!=3)return 1;
    const auto catalog=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    for(int i=0;i<=18;++i) {
        auto c=TreadCorners(0,i);
        std::cout<<"V "<<i;for(int z:c)std::cout<<" "<<z;
        std::cout<<"\n";
    }
    for(int i=0;;++i) {
        const CliffShape* found=nullptr;
        try { found=&catalog.Shape(i); } catch(const std::out_of_range&) {break;}
        const auto& s=*found;
        start(s.anchorPreference?"LargeShore":family[int(s.family)],s.tileVariants.front(),int(s.tileVariants.size()));
        for(auto p:s.ports)port(p,s.family);
        for(auto p:s.boundaryTrace)point("T",p);
        frames(s.frames);
    }
    for(const auto& s:catalog.PathFixtures()){
        int t=0,h=0;for(auto p:s.ports)(p.family==BoundaryFamily::Trail?t:h)++;
        start(t&&h?"MixedJunction":t?(t==1?"TrailStop":"TrailJunction"):(h==1?"HighwayStop":"HighwayJunction"),s.tile);
        for(auto p:s.ports)port(p.seam,p.family,p.elevation);
        frames(s.frames);
    }
    for(const auto& s:catalog.BridgeHeads()) {
        auto head=s.native;
        start(s.paved?"PavedHead":"WoodHead",head.slot);
        const auto a=Point{head.entryX,head.entryY},b=a+Point{head.dx,head.dy};point("A",a);point("B",b);frames(s.frames);
    }
    for(auto& s:catalog.WaterBridges()){
        start("Ford",s.tile);
        for(auto pair:s.ports)for(auto p:pair)port(p,BoundaryFamily::Shore);frames(s.frames);
    }
    for(int d=0;d<4;++d) {
        for(const auto& r:catalog.Ramps(d))ramp(r,d*100+r.lanes,"Ramp");
        for(auto f:{BoundaryFamily::Highway,BoundaryFamily::Trail})ramp(catalog.PathRamp(f,d),d,f==BoundaryFamily::Highway?"HighwayRamp":"TrailRamp");
    }
    for(bool j:{false,true}) {
        int i=0;
        for(auto& s:(j?catalog.Waterfalls():catalog.Transitions())){
            start(j?"Fall":"Transition",i++);
            for(auto m:s.sockets)port(m.port,m.family,m.level);
            frames(s.frames);
        }
    }
}
