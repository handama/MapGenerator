// A moving contact crosses the opening of a deep return. A shorter
// projection on the opposite arm must not redefine the inside.
#include "CurveConnections.cpp"
#include <iostream>
using namespace NewGenerator;

namespace {
using Edges=std::vector<RimEdge>;
Edges Route(std::initializer_list<Point> corners,bool reverse)
{
    Edges path;
    auto last=*corners.begin();
    for (auto p:corners) {
        const auto leg=ProjectGuideEnds({},last,p);
        path.insert(path.end(),leg.begin(),leg.end());
        last=p;
    }
    if (reverse) {
        std::ranges::reverse(path);
        for (auto& edge:path) edge={edge.Low(),edge.outward^2};
    }
    return path;
}

int Returns()
{
    const MapDomain map(96,96);
    const std::set<Point> moving;
    const BorderSlides slides;
    int cases=0,lost=0;
    for (int turn=0;turn<4;++turn) for (bool reverse:{false,true})
        for (int width:{6,8,11}) for (int depth:{5,9,15,23})
        for (int dx:{0,1,2}) for (int offset:{1,3}) {
            const auto u=Direction[turn],v=Direction[(turn+1)%4];
            const auto at=[&](int s,int t) {return Point{94+s*u.x+t*v.x,94+s*u.y+t*v.y};};
            const auto cell=[&](int s,int t) {
                return at(s,t)+Point{std::min(0,u.x+v.x),std::min(0,u.y+v.y)};
            };
            const auto from=at(width-dx,0),to=at(width+9,0);
            const auto original=Route({at(0,0),at(0,depth),at(width,depth),at(width,0),to},reverse);
            // A legal completion can move both shoulders and pass around
            // the same station. Also allow the much shorter wrong chord.
            const auto around=Route({from,at(1,0),at(1,depth+1),at(width+1,depth+1),at(width+1,0),to},reverse);
            const auto chord=Route({from,to},reverse);
            const auto a=around.front().Start(),b=around.back().End();
            const auto mark=cell(width/2,depth-offset);
            const GuideIncidence incidence{moving,slides,{mark}};
            const auto& marks=incidence.witnesses;
            if (!PreservesFacePoints(original,around,a,b,marks) || PreservesFacePoints(original,chord,a,b,marks))
                throw std::runtime_error("inconsistent control");
            if (!PreservesFacePoints(original,ProjectGuideEnds(original,a,b),a,b,marks)) ++lost;
            const auto guide=ProjectArm(original,original,a,b,marks);
            const auto wrong=[&](RimEdge e){return std::ranges::find(chord,e)!=chord.end();};
            const auto allowed=[&](RimEdge e){return wrong(e) || std::ranges::find(around,e)!=around.end();};
            if (!PreservesFacePoints(original,guide,a,b,marks) ||
                TraceNativeArc(map,original,guide,{},allowed,{},&incidence)!=around ||
                !TraceNativeArc(map,original,guide,{},wrong,{},&incidence).empty())
                throw std::runtime_error("lost named return or accepted the sealed outlet");
            if (ProjectArm(original,original,a,b,{})!=ProjectGuideEnds(original,a,b))
                throw std::runtime_error("retained unmarked detour");
            ++cases;
        }
    std::cout<<"shifted returns "<<cases<<", previous projection lost "<<lost<<", sealed controls rejected "<<cases<<"\n";
    return lost ? 0 : 1;
}
}
int main()
{
    try { return Returns(); }
    catch (const std::exception& e) {std::cerr<<e.what()<<"\n";return 1;}
}
