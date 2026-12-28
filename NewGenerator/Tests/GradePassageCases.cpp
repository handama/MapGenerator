// A neighbouring ramp owns an exposed two-sided seam across a neck.
// Vary the free width, bypass, incline and orientation independently.
// The optional grade may still expand beside either single face alone.
#include "RampPlan.cpp"
#include <iostream>
#include <stdexcept>

using namespace NewGenerator;

int main()
{
    int blocked=0,kept=0;
    for (int z:{0,4}) for (int d=0;d<4;++d) for (bool reverse:{false,true})
        for (int width:{3,4,5,6}) for (int room=0;room<=width-2;++room)
            for (int mode=0;mode<4;++mode) {
        const HeightField map(48,48,z);
        const auto normal=Direction[d],along=Direction[(d+1)%4];
        const Point centre{48,48};
        const auto at=[&](int x,int y){return centre+Offset(normal,y)+Offset(along,x);};
        const auto opening=RimEdge{at(0,reverse ? 1 : 0),reverse ? (d+2)%4 : d};
        std::vector<bool> occupied(map.Extent()*map.Extent(),true);
        // Mode 1 has an external detour. Mode 2 has a small recess
        // instead of a second full floor. Mode 3 has no nearby port.
        for (int x=-11;x<=11;++x) for (int y=-7;y<=9;++y) {
            if (x<=-3 || (x>=3 && (mode!=2 || (x<=5 && y>=0 && y<width))) ||
                (std::abs(x)<3 && ((y>=0 && y<width) || (mode==1 && y==-5))))
                occupied[map.Index(at(x,y))]=false;
        }
        RampShape small{},wide{};
        small.frames.push_back({at(0,width)-centre});
        wide=small;
        for (int y=room+2;y<width;++y) wide.frames.push_back({at(0,y)-centre});
        const RampPlacement current{&small,centre,z,d},fitted{&wide,centre,z,d};
        const std::array sockets{RimEdge{at(-9,-4),d},mode==3 ? RimEdge{at(9,-4),d} : opening};
        const bool keep=KeepsGradePassages(map,{},occupied,sockets,current,fitted);
        if (keep!=(mode!=0 || room>0))
            throw std::runtime_error("incorrect clearance for optional grade");
        keep ? ++kept : ++blocked;
        if (!KeepsGradePassages(map,{},occupied,{},current,fitted) ||
            !KeepsGradePassages(map,{},occupied,sockets,fitted,current))
            throw std::runtime_error("rejected unrelated grade or smaller footprint");
    }
    std::cout<<"optional grades: closed necks "<<blocked<<", retained "<<kept
        <<", neutral controls "<<(kept+blocked)*2<<'\n';
}
