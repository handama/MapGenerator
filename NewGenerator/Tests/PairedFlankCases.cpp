// A narrow paired face can follow one bank but must return before
// meeting the unpaired arm or the far side of a re-entrant corner.
#include "RegionalPlan.cpp"
#include <iostream>

using namespace NewGenerator;

int main(int argc,char** argv) try
{
    HeightField map(120,120,0);
    std::ofstream log;
    if (argc==2) {
        log.open(argv[1]);
        log<<"turn\tend\trise\tstep\texisting\ts\tt\tinner\tselected\n";
    }
    int cases=0,unsafe=0,tight=0;
    for (int turn=0;turn<4;++turn) for (int end:{17,23,29})
        for (int rise:{0,3,6}) for (int shift:{-3,0,3}) for (bool existing:{false,true}) {
        const Point mid{120,120};
        const auto u=Direction[turn],v=Direction[(turn+1)%4];
        const auto at=[&](int s,int t) {return mid+Point{s*u.x+t*v.x,s*u.y+t*v.y};};
        const auto along=[&](Point p) {return (p.x-mid.x)*u.x+(p.y-mid.y)*u.y;};
        const auto across=[&](Point p) {return (p.x-mid.x)*v.x+(p.y-mid.y)*v.y;};
        std::vector<Point> points;
        for (int s=-32;s<=32;++s) {
            const int first=s<=end ? 0 : std::min(rise,s-end);
            for (int t=first;t<=27;++t) points.push_back(at(s,t));
        }
        const auto support=OutlineCellRegion(points,true);
        const auto facing=[&](RimEdge e) {
            return across(e.Low())==-1 && along(e.high)>=-25+shift && along(e.high)<=end;
        };
        std::vector<RegionalPlan::SectionStation> path;
        for (int s=-22+shift;s<=end-3;s+=4) path.push_back({at(s,9),s<0 ? 4.0 : 4.5});
        const auto wall=PairedFlank(map,support,path,existing,facing);
        if (wall.size()!=1 || !Covers(wall,at(0,9))) throw std::logic_error("lost the paired face");
        const auto raised=MapInterior(map,wall);
        for (auto a:path) if (!Covers(raised,a.p)) throw std::logic_error("lost a station");
        int gap=INT_MAX,other=INT_MAX;
        for (Point p:points) {
            const bool inner=Covers(raised,p);
            if (log.is_open() && !turn && !shift && !existing)
                log<<turn<<'\t'<<end<<'\t'<<rise<<'\t'<<shift<<'\t'<<existing<<'\t'<<along(p)<<'\t'
                    <<across(p)<<'\t'<<inner<<'\t'<<(across(p)==0 && along(p)>=-25+shift && along(p)<=end)<<'\n';
            if (!inner) continue;
            for (const auto& rim:support) for (auto e:rim.Edges()) {
                const auto delta=p-e.Low();
                auto& nearest=facing(e) ? gap : other;
                nearest=std::min(nearest,delta.x*delta.x+delta.y*delta.y);
            }
        }
        ++cases;
        if (gap<=4 || other<=(2+CliffPortApproach)*(2+CliffPortApproach)) ++unsafe;
        if (gap==9) ++tight;
    }
    std::cout<<"flank returns "<<cases<<", insufficient room "<<unsafe<<", narrow pairs kept "<<tight<<"\n";
    return unsafe || tight!=cases;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<"\n";
    return 1;
}
