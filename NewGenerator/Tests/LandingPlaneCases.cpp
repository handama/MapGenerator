// A road can attach to just one lane. A boundary frame competing for
// either free lane still sees the whole fixture's landing instruction.
#include "ContourSolver.cpp"
#include "GroundBridge.h"
#include <iostream>
using namespace NewGenerator;

namespace {
void Landing(const CliffRules& rules,int direction,int level,int lane,bool elevated,bool paved,bool walk)
{
    HeightField map(90,90);
    const Point start{78,80};
    const auto d=Direction[direction];
    const Point last=start+Point{d.x*17,d.y*17};
    const bool reverse=direction==0 || direction==3;
    BridgeSpan span{reverse ? last : start,reverse ? start : last,level,paved,elevated};
    const auto row=reverse ? span.Length() : 0;
    const auto landing=span.Landing(row);
    std::vector<Point> cells;
    for (int i=-1;i<=1;++i) {
        const auto [x,y]=landing.ApronCell(i);
        cells.push_back({x,y});
    }
    FixedSpace seat;
    seat.landings.Add(level,cells);
    map.fixtures.Set({FixtureId::Bridge,0},std::move(seat));
    TerrainDraft floor;
    if (walk) floor.walkLandings.push_back({cells.at(lane+1),level,{}});
    std::vector<std::size_t> owners(map.Extent()*map.Extent(),NoBoundaryPiece);
    std::vector<BoundaryPlacement> placed;
    std::vector<std::pair<std::size_t,Point>> joined,projected,merged;
    CurvePavingWork work{map,rules,floor,owners,placed,joined,projected,merged};
    if (work.landingRequirements.size()!=std::size_t(walk))
        throw std::runtime_error("road lost its own landing");
    work.RequireLandingPlanes();
    work.SetApproaches({});
    if (work.landingRequirements.size()!=cells.size()) throw std::runtime_error("partial landing");
    for (auto p:cells) {
        const auto id=map.Index(p);
        if (!work.declaredContacts.at(id) || work.landingRequirements.at(id)!=level)
            throw std::runtime_error("unprotected lane");
        for (int z:{level-4,level,level+4}) for (int terrain:{9,14,15}) for (int slope:{0,1}) {
            const CliffFrame f{{},0,0,static_cast<std::uint8_t>(slope),static_cast<std::uint8_t>(terrain)};
            if ((LocalWalkGraph::FrameLevel(f,z)==work.landingRequirements.at(id)) !=
                (z==level && terrain==14 && !slope)) throw std::runtime_error("wrong contact");
        }
    }
    if (map.HasFilledLevels()) throw std::runtime_error("premature surface");
}
}
int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    int passed=0,failed=0;
    for (int direction=0;direction<4;++direction) for (int z:{4,8,12}) for (int lane:{-1,0,1})
        for (bool elevated:{false,true}) for (bool paved:{false,true}) for (bool walk:{false,true}) {
            try { Landing(rules,direction,z,lane,elevated,paved,walk); ++passed; }
            catch (const std::exception& e) {
                if (++failed<=4) std::cout<<"FAIL "<<direction<<" "<<z<<" "<<lane<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"landing planes "<<passed<<" passed, "<<failed<<" failed\n";
    return failed!=0;
}
