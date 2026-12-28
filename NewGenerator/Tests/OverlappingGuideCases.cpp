// Exercise open guides with movable intervals on one or both sides
// of protected edges. A single long fit can hide overlapping failures.
#include "ContourEdit.h"
#include <iostream>
#include <set>
#include <stdexcept>
#include <cmath>
using namespace NewGenerator;

namespace {
// Unit outward directions. These four ledges are the input guide
// and intermediate geometry from three measured river reaches.
const std::string banks[]={
    "300030030303030330333000300303003033300030003030333000300330303030300333003030003000303033"
    "300030030303033330003003030303030333300030030303330030303333003003003033033330030303333300"
    "303033330030300330333333003030333330030300330333300303033333003030333300030303033300300300"
    "303033033330003033030030333003003303330003030003003003003030003003003030330333300030003030"
    "33300030003030033033300030003003033033",
    "030303300303033330030030303333000303030333003003030303333003003030333300030030030330303330"
    "030303030333003030333300300330333000300303030333000300303030303330003000303300303330003003"
    "003033300300303030030003003003330003003003000300300333000300300303030333000300030030303300"
    "300300303303333000300303033300303030333300030030300303030333300303303333333033003003030333"
    "30030300330333300303033330030300330333",
    "030030030333000300303003033300030030303330003000303030333000300303030333300030030303030333"
    "000300303033300030030033300030330300303033300300333003330030303333003003030330333300300303"
    "030330333330030303033330030303333300303003303333003030303333330330303003030333300033003030"
    "333330303003003003030330333300030003003030303330003003030030333000300030300033300300300030"
    "03030300330330030030003003030303030333",
    "030030030333000300303003033300030030303330303033303000101033300030030303033330003003033033"
    "233230003032300003003030010030030033300030330300303033300300333003330030303333003003030330"
    "333300300303030330333330030303032323233030330303030030003003303333003030303333330330303003"
    "030333300033003030333330303003003003030330333300030003003030303330003003303330303301030301"
    "01003030003330030030003003030300330330030030003003030303030333"
};

template<typename F> std::string Stair(int count,F offset)
{
    std::string result;
    int east=0;
    for (int i=1;i<=count;++i) {
        const bool next=east<std::nearbyint((i+offset(i)-offset(0))*.5);
        result+=next ? '0' : '3';
        east+=next;
    }
    return result;
}

std::vector<std::string> Development()
{
    std::vector<std::string> cases(std::begin(banks),std::end(banks));
    const auto add=[&](auto fn){cases.push_back(Stair(396,fn));};
    add([](double x){return 3.8*std::sin(x/34)+1.8*std::sin(x/8);});
    add([](double x){return 4.8*std::cos(x/23)-5*std::cos(x/38)+.7*std::sin(x/8);});
    add([](double x){return 4*std::tanh((x-77)/7)-6*std::tanh((x-290)/9)+1.5*std::sin(x/7);});
    add([](double x){return 3.5*std::sin(x/30)+1.8*std::sin(x/6)+4*std::exp(-std::pow((x-240)/14,2));});
    add([](double x){return .0002*(x-200)*(x-200)-7+.9*std::cos(x/9)+2*std::sin(x/46);});
    add([](double x){return 1.6*std::sin(x/9)+(x<200 ? .028*std::abs(x-200) : .0003*(x-200)*(x-200));});
    add([](double){return 0.;});
    return cases;
}

std::vector<std::string> Holdout()
{
    return {
        Stair(368,[](double x){return std::min(6.,std::abs(x-235)*.10)+3*std::sin(x/16)-2*std::sin(x/8);}),
        Stair(368,[](double x){return 6.5*std::cos(x/38)+3*std::sin(x/19)+1.5*std::cos(x/6);}),
        Stair(368,[](double x){return .12*std::abs(x-151)-.17*std::abs(x-256)+3.8*std::tanh((x-220)/6);}),
        Stair(368,[](double x){return 8/(1+std::pow((x-120)/13,2))+6/(1+std::pow((x-280)/11,2))+1.3*std::sin(x/11);}),
        Stair(368,[](double x){return 6*std::sin(x/55)+3*std::cos(x/9)+6*std::sin(x/96);}),
        Stair(368,[](double x){return 3*std::tanh((x-126)/8)+2.8*std::tanh((x-300)/6);})
    };
}

// A fixed middle section cannot be helped by remote edits when
// every simple three-edge continuation on BOTH sides contains a
// failing window. Use internal unit samples only. Neither smoothing
// nor mass depends on the unseen neighbours of these samples.
// All spans up to 48 are checked at unit stride by the real audit.
bool Blocked(const std::string& word)
{
    using namespace MapGenMacroTerrain;
    const auto steps=[](int bits) {
        std::string result;
        for (int i=0;i<3;++i,bits/=4) result+=char('0'+bits%4);
        return result;
    };
    for (int a=0;a<64;++a) for (int b=0;b<64;++b) {
        std::set<NewGenerator::Point> seen;
        std::vector<MapGenMacroTerrain::Point> path,smooth;
        NewGenerator::Point p{};
        const auto chain=steps(a)+word+steps(b);
        for (char d:chain) {
            if (!seen.insert(p).second) break;
            path.emplace_back(p.x,p.y);
            p=p+Direction[(d-'0'+1)%4];
        }
        if (path.size()!=chain.size() || seen.contains(p)) continue;
        path.emplace_back(p.x,p.y);
        for (int j=1;j+1<int(path.size());++j) {
            const auto x=(path[j-1].first+path[j+1].first+2*path[j].first)/4;
            const auto y=(path[j-1].second+path[j+1].second+2*path[j].second)/4;
            smooth.emplace_back(x,y);
        }
        std::vector<double> masses(smooth.size(),1.);
        bool rejected=false;
        for (int j=0;!rejected && j+30<int(smooth.size());++j)
            for (int i=j+30;i<=j+48 && i<int(smooth.size());++i) {
                if (Distance(smooth[j],smooth[i])<20) continue;
                const auto* first=smooth.data()+j;
                const auto* last=smooth.data()+i+1;
                if (SimpleReach(first,last,FitModelToWindow(first,last),masses.data()+j,i-j+1)) {
                    rejected=true;
                    break;
                }
            }
        if (!rejected) return false;
    }
    return true;
}

using Intervals=std::vector<std::pair<int,int>>;

void Check(const std::string& word,int kind,const Intervals& intervals,unsigned seed,bool blocked,int side=0)
{
    HeightField domain(252,252);
    std::vector<RimEdge> arc;
    Point p{152,352};
    const auto append=[&](int d) {
        arc.push_back({p-RimEdge{{},d}.Start(),d});
        p=arc.back().End();
    };
    for (char ch:word) append(ch-'0');
    Contour guide(0,false,arc,kind ? 1 : 0,kind==1 ? 0 : 4);
    const auto start=arc.front().Start();
    while (p.x<start.x+225) append(0);
    while (p.y<start.y+25) append(1);
    while (p.x>start.x) append(2);
    while (p.y>start.y) append(3);
    if (p!=start) throw std::logic_error("open ring");
    const std::vector<Contour> ring{Contour(0,true,std::move(arc))};
    DescribeRegionLevels({{},RegionGuide{0,guide.heightStep,ring}},domain);
    const std::array<CurveRegionSource,1> dry{{{0,ring}}};
    CurveRegionValues wet(domain.Extent(),dry,int(guide.waterRegion));
    std::vector<bool> locked(domain.Extent()*domain.Extent());
    const auto protect=[&](const RimEdge& e) {
        locked[domain.Index(e.high)]=locked[domain.Index(e.Low())]=true;
    };
    if (!intervals.empty()) {
        protect(guide.Edges().front());
        protect(guide.Edges().back());
    }
    for (auto [a,b]:intervals)
        for (int i=a;i<=b;++i) {
            const auto& e=guide.Edges().at(i);
            if (!side) protect(e);
            else {
                const bool high=side==1 || (side==3 && a==intervals.front().first) ||
                    (side==4 && (i/18)%2==0);
                locked[domain.Index(high ? e.high : e.Low())]=true;
            }
        }
    const auto before=guide;
    if (MeasureMacroReaches(guide).empty()) throw std::logic_error("unchallenged guide");
    ContourEditor(domain,guide,locked,&wet).ShapeMacroGuide(seed);
    const auto left=MeasureMacroReaches(guide,false,MapGenMacroTerrain::ReachStarts::All);
    if ((!left.empty())!=blocked) throw std::logic_error("wrong retained reach");
    if (guide.Edges().front()!=before.Edges().front() || guide.Edges().back()!=before.Edges().back())
        throw std::logic_error("moved endpoint");
    std::set<Point> vertices;
    auto corner=guide.Edges().front().Start();
    for (const auto& e:guide.Edges()) {
        if (e.Start()!=corner || !vertices.insert(corner).second) throw std::logic_error("crossing");
        corner=e.End();
    }
    if (!vertices.insert(corner).second) throw std::logic_error("repeated end");
    std::set<RimEdge> finalEdges(guide.Edges().begin(),guide.Edges().end());
    for (auto e:before.Edges()) if (locked[domain.Index(e.high)] && locked[domain.Index(e.Low())] &&
        !finalEdges.contains(e)) throw std::logic_error("lost protected edge");
    for (auto e:before.Edges()) {
        const auto high=domain.Index(e.high),low=domain.Index(e.Low());
        if (locked[high] && (domain.Level(e.high)!=guide.heightStep || wet[high]!=0))
            throw std::logic_error("moved high face");
        if (locked[low] && (domain.Level(e.Low())!=0 || wet[low]!=guide.waterRegion))
            throw std::logic_error("moved low face");
    }
    if (domain.HasFilledLevels()) throw std::logic_error("unexpected fill");
}
}

int main()
{
    int positive=0,negative=0,holdout=0;
    const Intervals single[]={{},{{86,126}},{{176,221}}};
    for (const auto& word:Development()) for (const auto& fixed:single) {
        const bool blocked=!fixed.empty() &&
            Blocked(word.substr(fixed.front().first,fixed.front().second-fixed.front().first+1));
        for (int kind:{0,1}) {
            Check(word,kind,fixed,61820,blocked);
            ++(blocked ? negative : positive);
        }
    }
    const Intervals multiple[]={{{52,80},{278,308}},{{132,157},{176,206}},
        {{94,121},{183,210},{283,310}},{{5,31},{310,338}}};
    for (const auto& word:Holdout()) for (const auto& fixed:multiple) for (int kind:{0,1,2}) {
        Check(word,kind,fixed,9231,false);
        ++holdout;
    }
    int contacts=0;
    for (const auto& word:Development()) for (int kind:{0,1})
        for (int side:{1,2,3,4}) {
            Check(word,kind,{{64,122},{204,287}},137022,false,side);
            ++contacts;
        }
    std::cout<<"one-sided or alternating contacts "<<contacts<<"\n";
    std::cout<<"overlapping reaches "<<positive<<" solved, "<<negative
             <<" impossible, "<<holdout<<" held out\n";
    return positive!=60 || negative!=6 || holdout!=72 || contacts!=88;
}