// A flexible shoulder may move behind the road. The original road
// landing is not an obstacle, but an actual opposing frame is.
#include "TerrainRules/ShoreBeach.h"
#include "TerrainRules/BoundaryRules.h"
#include "CurveConnections.h"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
using Margin=TerrainDraft::ApronConflict;
void Check(const MapDomain& map,const CliffRules& rules,TerrainDraft& draft,const CliffShape& shape,
    Point away,int level,int wall,Margin margin)
{
    const Point origin{80,80};
    const auto extreme=std::ranges::max_element(shape.frames,{},[&](const CliffFrame& f) {
        return f.offset.x*away.x+f.offset.y*away.y;
    });
    const auto station=origin+extreme->offset+away;
    const auto opposite=station+away;
    const auto edge=map.Index(station),back=map.Index(opposite);
    draft.excludesApron[edge]=margin;
    draft.clearLandings[back]=wall==1;
    draft.keyFrames[back]=wall==2;
    const CliffFrame levelFrame{};
    const auto contact=AttachNativeFrame(map,rules,draft,ProfileFor(shape.family),shape,origin,level,
        [&](Point p) {
            return wall==3 && p==opposite ? BoundaryFrameClaim{&levelFrame} : BoundaryFrameClaim{};
        });
    draft.excludesApron[edge]=Margin::None;
    draft.clearLandings[back]=draft.keyFrames[back]=false;
    const bool blocked=margin==Margin::FaceOrCorner && wall>=2;
    if (bool(contact.conflict)!=blocked || (blocked && contact.conflict!=station))
        throw std::runtime_error("wrong shoulder occupancy");
    if (!blocked && contact.competes!=(margin!=Margin::None))
        throw std::runtime_error("lost flexible shoulder");
}
}
int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    HeightField map(80,80);
    TerrainDraft floor;
    const auto area=map.Extent()*map.Extent();
    floor.cells.resize(area);
    floor.keyFrames.resize(area);
    floor.clearLandings.resize(area);
    floor.walkableFrames.resize(area);
    floor.supportsShoreApron.resize(area);
    floor.boundaryFrames.resize(area);
    floor.excludesApron.resize(area);
    int passed=0,failed=0;
    for (std::size_t i=0;i<rules.ShapeCount();++i) {
        const auto& shape=rules.Shape(i);
        if (shape.family!=BoundaryFamily::Shore || shape.frames.empty()) continue;
        for (int d=0;d<4;++d) for (auto delta:{Direction[d],Direction[d]+Direction[(d+1)%4]})
            for (int z:{0,4}) for (int wall=0;wall<4;++wall)
                for (auto margin:{Margin::None,Margin::Flexible,Margin::FaceOrCorner}) {
                    try {Check(map,rules,floor,shape,delta,z,wall,margin);++passed;}
                    catch (const std::exception& e) {
                        if (++failed<=4) std::cout<<"FAIL "<<i<<" "<<d<<" "<<wall<<" "<<int(margin)<<" "<<e.what()<<'\n';
                    }
                }
    }
    std::cout<<"shore setbacks "<<passed<<" passed, "<<failed<<" failed\n";
    return failed || !passed;
}
