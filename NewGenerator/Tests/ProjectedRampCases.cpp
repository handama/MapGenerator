// Move a cut across the top/bottom of LocalSize. Its new landing
// heights can differ from the old levels at the same coordinates.
#include "RampPlan.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
// Two independent cuts on one reflected arc. The third seat is
// individually valid but overlaps the second cut. A fixture on the
// far side leaves seats on the near side and destroys every pair.
int ReflectedOpenings(const CliffRules& rules)
{
    using T=MapSymmetry::Transform;
    int passed=0,blocked=0;
    MapDomain ground(96,96);
    for (int d=0;d<4;++d) {
        const auto normal=Direction[d],along=Direction[(d+1)%4];
        const MapSymmetry mirror{along.x ? T::MirrorX : T::MirrorY,2,192,{96,96}};
        const auto at=[&](int k,int offset) {
            return Point{96,96}+Point{along.x*k+normal.x*offset,along.y*k+normal.y*offset};
        };
        std::vector<RimEdge> edges;
        for (int k=-18;k<18;++k) edges.push_back({at(k,0),d});
        const Contour rim{0,false,edges,1};
        std::map<int,const RampShape*> shapes;
        for (const auto& r:rules.Ramps(d)) if (!r.turn && r.lowerLanding-r.upperLanding==
            Point{normal.x*r.LandingDistance(),normal.y*r.LandingDistance()}) shapes.try_emplace(r.lanes,&r);
        if (shapes.empty()) throw std::runtime_error("missing straight approach");
        for (const auto& [lanes,shape]:shapes) for (int station:{9,11,13}) for (int shift:{-2,0,2})
            for (int depth:{0,1,3}) {
                auto seat=[&](Point p,int first){return RampPlacement{shape,p-shape->upperLanding,0,d,0,first,first+7};};
                auto a=seat(at(-station,0),3),b=seat(at(station+shift,depth),24);
                auto overlap=seat(at(-station+1,0),17);
                std::array seats{a,overlap,b};
                const auto openings=GradeOpenings(mirror,rim,seats,true);
                // Native wide mouths can share the tangent when
                // level and collide if either one steps back one row.
                if (a.Space().PlacementConflict(ground,b.Space())) {
                    if (openings.size()!=seats.size() || std::ranges::any_of(openings,[](const auto& s){return bool(s.peer);}))
                        throw std::runtime_error("paired conflicting cuts");
                    ++blocked;
                    continue;
                }
                if (openings.size()!=1 || !openings.front().peer || openings.front().lead.origin!=a.origin ||
                    openings.front().peer->origin!=b.origin)
                    throw std::runtime_error("lost reflected cut ordering d="+std::to_string(d)+" width="+std::to_string(lanes)+
                        " s="+std::to_string(station)+" shift="+std::to_string(shift)+" depth="+std::to_string(depth)+
                        " count="+std::to_string(openings.size()));
                const auto& pair=openings.front();
                const auto singles=GradeOpenings(mirror,rim,seats,false);
                if (singles.size()!=3 || singles.front().peer) throw std::runtime_error("forced unrelated seats together");
                for (const auto& r:{a,b}) {
                    FixedSpace stop;
                    const auto body=r.Space();
                    stop.Occupy(*body.body.begin());
                    if (pair.Allows(stop) ||
                        std::ranges::none_of(singles,[&](const auto& s){return s.Allows(stop);}))
                        throw std::runtime_error("allowed unilateral contact");
                }
                const auto alone=GradeOpenings(mirror,rim,std::span(seats).first(1),true);
                if (alone.size()!=1 || alone.front().peer) throw std::runtime_error("lost unpaired lead");
                ++passed;
            }
    }
    if (!passed || !blocked) throw std::runtime_error("missing compatible or interfering mirror control");
    std::cout<<"interfering mirrored mouths "<<blocked<<" rejected\n";
    return passed;
}

int Survey(const CliffRules& rules,int offset,int depth,int width,bool bottom)
{
    HeightField map(96,96);
    std::vector<RegionSpan> rows;
    const int left=38+offset,top=96+depth-left;
    for (int y=top;y<top+width;++y) rows.push_back({y,left,left+width});
    auto ring=OutlineRegionSpans(rows,true);
    if (bottom) {
        const MapSymmetry turn{MapSymmetry::Transform::Center,2,192,{96,96}};
        ring=turn.Images(ring);
    }
    std::vector<RegionGuide> regions{{0,0,{}},{0,4,std::move(ring)}};
    const auto rims=DescribeRegionLevels(regions,map);
    const auto land=PlayableLand(map,{});
    const auto required=MainCliffPairs(map,land,rims);
    if (required.size()!=1) throw std::runtime_error("missing visible shelf");
    const auto [pair,id]=*required.begin();
    int playable=0,clear=0;
    RampClaims claims(land.labels.size(),rims.size());
    const auto options=SurveyAccessCuts(map,rims,rules,land,{},{},pair,id,{},claims,{},nullptr,0,
        map.symmetry.Fronts(rims),playable,clear,false,0,false);
    if (options.empty()) throw std::runtime_error("no playable entrance");
    int shifted=0;
    for (const auto& cut:options) {
        const auto& ramp=cut.ramp;
        const auto hi=ramp.origin+ramp.shape->upperLanding,lo=ramp.origin+ramp.shape->lowerLanding;
        if (!map.InsideLocalSize(hi,4) || !map.InsideLocalSize(lo,0))
            throw std::runtime_error("landing projected at old elevation");
        shifted+=map.Level(hi)!=4 || map.Level(lo)!=0;
    }
    if (map.HasFilledLevels()) throw std::runtime_error("premature fill");
    return shifted;
}
}
int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    try {
        const int pairs=ReflectedOpenings(rules);
        std::cout<<"reflected grade openings "<<pairs<<" passed\n";
    } catch (const std::exception& e) {
        std::cout<<"FAIL openings "<<e.what()<<std::endl;
        return 1;
    }
    int passed=0,failed=0,shifted=0;
    for (int offset:{-10,0,16}) for (int depth:{4,8,10,12,14,16}) for (int width:{12,18})
        for (bool bottom:{false,true}) {
            try { shifted+=Survey(rules,offset,depth,width,bottom); ++passed; }
            catch (const std::exception& e) {
                if (++failed<=4) std::cout<<"FAIL "<<offset<<" "<<depth<<" "<<width<<" "<<bottom<<" "<<e.what()<<'\n';
            }
        }
    std::cout<<"projected ramps "<<passed<<" passed, "<<failed<<" failed, "<<shifted<<" shifted cuts\n";
    return failed || !shifted;
}
