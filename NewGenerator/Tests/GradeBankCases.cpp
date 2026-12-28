// Optional grading must not turn a flat mouth into a sealed pocket.
// Enumerate physical gaps and floor breaks separately, including exits
// on the far side of a bend and contact through a single corner.
#include "TerrainRules/RampGeometry.cpp"
#include <iostream>
#include <stdexcept>

int main()
{
    using namespace NewGenerator;
    int held=0,open=0;
    for (int dir=0;dir<4;++dir) for (int width=1;width<=6;++width)
        for (int depth:{1,2,4,7}) for (int mode=0;mode<4;++mode)
            for (int bits=0;bits<(1<<width);++bits) {
        const auto a=Direction[dir],b=Direction[(dir+1)%4];
        const auto at=[&](int u,int v){return Point{a.x*u+b.x*v,a.y*u+b.y*v};};
        std::set<Point> reserve,off;
        Frames body;
        bool exit=false;
        for (int u=-1;u<=width;++u) for (int v=-1;v<=depth+1;++v) {
            const auto p=at(u,v);
            reserve.insert(p);
            const bool wall=u<0 || u>=width || v<0;
            if (wall) {
                if (mode!=3 || v!=depth) body.emplace(p,RampFrame{});
            } else if (v==depth) {
                if (!(bits & (1<<u))) body.emplace(p,RampFrame{});
                else if (mode==1 || (mode==2 && !(u%2))) off.insert(p);
                else exit=true;
            }
        }
        const bool reaches=ReachesBank(at(0,0),body,reserve,[&](Point p){return !off.contains(p);});
        if (reaches!=exit) throw std::logic_error("wrong grade mouth");
        reaches ? ++open : ++held;
    }
    std::cout<<"grade banks "<<held<<" closed, "<<open<<" open\n";
}
