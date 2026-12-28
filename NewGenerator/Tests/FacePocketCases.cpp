// Two arms of a real directed rim. The closed opposite face crosses
// the neck between the arms. Vary every subset of cells in the lid.
#include "TerrainRules/BoundaryWindows.cpp"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

int main()
{
    int kept=0,blocked=0;
    for (int d=0;d<4;++d) for (int side:{0,1}) for (int depth:{1,2,4,7})
        for (int width=1;width<=6;++width) for (int mask=0;mask<(1<<width);++mask)
            for (int mode=0;mode<4;++mode) {
        const auto u=Direction[(d+1)%4],v=Direction[(d+2)%4];
        const auto at=[&](int x,int y){return Point{48+x*u.x+y*v.x,48+x*u.y+y*v.y};};
        std::vector<RimEdge> rim;
        const auto edge=[&](Point p,int normal){
            RimEdge e{p,normal};
            rim.push_back(side ? RimEdge{e.Low(),normal^2} : e);
        };
        // Mode 1 leaves a lateral exit. Mode 2 has no contacts on
        // the other side. Mode 3 ends the local view at the neck.
        const int start=mode==2 ? 1 : -3;
        for (int i=start;i<=depth;++i) if (mode!=1 || i!=1) edge(at(0,i),(d+1)%4);
        for (int j=1;j<=width;++j) edge(at(j,depth+1),d);
        for (int i=depth;i>=start;--i) edge(at(width+1,i),(d+3)%4);
        std::set<Point> pockets;
        for (int j=1;j<=width;++j) if (mask&(1<<(j-1))) pockets.insert(at(j,0));
        const auto inside=[&](Point p) {
            const auto a=p-Point{48,48};
            const int x=a.x*u.x+a.y*u.y,y=a.x*v.x+a.y*v.y;
            return x>=-1 && x<=width+2 && y>=-3 && y<=(mode==3 ? 0 : depth+2);
        };
        const bool cut=PocketCutsFace(rim,side,pockets,inside);
        const bool expected=mode==0 && mask==(1<<width)-1;
        if (cut!=expected) throw std::runtime_error("wrong face connectivity at a bounded pocket");
        cut ? ++blocked : ++kept;
    }
    std::cout<<"pocket cuts "<<blocked<<" retained "<<kept<<'\n';
}
