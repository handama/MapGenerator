// A square lobe touches the physical frame, comes up one row short,
// or has a genuine opening. A second arm may or may not reach the sea.
#include "WaterPlan.cpp"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
bool Mouth(int turn,int offset,int inset,int hold,bool arm,int z)
{
    HeightField map(104,104);
    const auto a=Direction[turn],b=Direction[(turn+1)%4];
    auto r=map.symmetry.center+Point{offset*(a.x-b.x),offset*(a.y-b.y)};
    while (map.Contains(r-a-b)) r=r-a-b;
    if (map.Contains(r-a)) r=r-a;
    if (map.Contains(r-b)) r=r-b;
    const Point tip=r+Point{inset*a.x,inset*a.y};
    std::vector<RegionSpan> cells;
    for (int i=0;i<=map.Extent();++i) for (int j=0;j<=23;++j) {
        if (i>=23 && (!arm || j<6 || j>=15)) continue;
        const Point p=tip+Point{a.x*i+b.x*j,a.y*i+b.y*j};
        if (map.Contains(p)) cells.push_back({p.y,p.x,p.x+1});
    }
    const auto original=UnionRegionSpans(std::move(cells));
    WaterBody body{WaterKind::Coast,{},OutlineRegionSpans(original,false),{},{},{}};
    body.level=z;
    if (hold==1) body.course={tip,tip+a};
    if (hold==2) body.openMouths.emplace(tip+a,WaterBody::Outlet{tip});
    if (hold==3) body.tributaries={{tip+b,tip}};
    const auto before=ClipBanks(map,body,1);
    const bool changed=TrimIncidentalContacts(map,body,before,original);
    const bool visible=map.InsideLocalSize(tip,z) ||
        (!inset && (map.InsideLocalSize(tip+a,z) || map.InsideLocalSize(tip+b,z)));
    const bool wanted=arm && !hold && !visible && (inset==0 || inset==1);
    if (changed!=wanted) throw std::logic_error("wrong tangent decision");
    const auto after=ClipBanks(map,body,1);
    if (before.size()!=after.size()+(wanted && !inset)) throw std::logic_error("lost actual frontage");
    const auto inside=RegionInterior(body.rims,map.Extent());
    const int loss=RegionArea(map,original)-RegionArea(map,inside);
    if (loss!=(wanted ? (inset ? 1 : 3) : 0)) throw std::logic_error("wrong tip extent");
    return changed;
}

// Two distinct channels approach on either a cardinal or diagonal
// axis. The two surveys have different clearance shapes. Exercise the
// actual Minkowski sum by testing both orientations against every pair
// of dry edge cells. A protected tributary must veto a clipping edit.
void Channels(int turn,int gap,bool diagonal,bool exchange,bool hold)
{
    HeightField map(100,100);
    const Point tangent=Direction[turn],normal=Direction[(turn+1)%4];
    const auto at=[&](int a,int b) {
        const int v=diagonal ? a+b : b;
        return map.symmetry.center+Point{tangent.x*a+normal.x*v,tangent.y*a+normal.y*v};
    };
    std::vector<WaterBody> rivers;
    for (int k=0;k<2;++k) {
        const int sign=(bool(k)!=exchange) ? 1 : -1;
        const int front=sign<0 ? -1 : gap;
        std::vector<RegionSpan> rows;
        std::vector<Point> course;
        for (int i=-25;i<=25;++i) {
            for (int j=0;j<=26;++j) {
                const auto p=at(i,front+sign*j);
                rows.push_back({p.y,p.x,p.x+1});
            }
            if (i%5==0) course.push_back(at(i,front+sign*13));
        }
        auto& r=rivers.emplace_back(WaterBody{WaterKind::River,course,
            OutlineRegionSpans(UnionRegionSpans(std::move(rows)),false),{},{},{}});
        if (hold && sign==1) r.tributaries={{at(0,gap),course[course.size()/2]}};
        if (exchange) std::ranges::reverse(r.course);
    }
    auto old=rivers;
    ShareRiverShoulders(map,rivers);
    const bool near=gap<=(diagonal ? 3 : 2)*ShoreClearance+1;
    const auto check=[&](bool ok,const char* what){if (!ok) throw std::logic_error(what);};
    for (int k=0;k<2;++k) {
        const auto& r=rivers[k];
        const auto inside=MapInterior(map,r.rims);
        const auto before=MapInterior(map,old[k].rims);
        check(RegionComponents(inside).size()==1,"disconnected channel");
        check((RegionArea(map,inside)<RegionArea(map,before))==(near && !hold),"unexpected clipping");
        check(r.course.size()==old[k].course.size() && r.course.front()==old[k].course.front()
            && r.course.back()==old[k].course.back() && r.tributaries==old[k].tributaries,"lost station");
        for (auto p:r.course) check(Covers(inside,p),"exposed station");
        for (auto p:old[k].course) check(Covers(inside,p),"lost original station");
    }
    if (!hold) for (const auto& a:rivers[0].rims) for (const auto& b:rivers[1].rims)
        for (auto u:a.Edges()) for (auto v:b.Edges()) {
            const auto d=u.high-v.high;
            check(std::max(std::abs(d.x),std::abs(d.y))>2*ShoreClearance ||
                std::abs(d.x)+std::abs(d.y)>3*ShoreClearance,"insufficient clearance");
        }
}
}
int main()
{
    int pairs=0;
    for (int turn=0;turn<4;++turn) for (bool diagonal:{false,true})
        for (bool exchange:{false,true}) for (int gap:{4,8,12,13,14,19,20,25}) for (bool hold:{false,true}) {
            try { Channels(turn,gap,diagonal,exchange,hold); ++pairs; }
            catch (const std::exception& e) {
                std::cout<<"FAIL channels "<<turn<<" "<<gap<<" "<<diagonal<<" "<<exchange<<" "<<hold<<" "<<e.what()<<"\n";
                return 1;
            }
        }
    std::cout<<"separate channels "<<pairs<<" passed\n";
    int clipped=0,total=0;
    for (int turn=0;turn<4;++turn) for (int offset:{-15,0,21})
        for (int inset:{-3,-1,0,1,2,5}) for (int hold=0;hold<4;++hold)
            for (bool arm:{false,true}) for (int z:{0,4,8}) {
                try {clipped+=Mouth(turn,offset,inset,hold,arm,z);++total;}
                catch (const std::exception& e) {
                    std::cout<<"FAIL "<<turn<<" "<<offset<<" "<<inset<<" "<<hold<<" "<<arm<<" "<<z<<" "<<e.what()<<"\n";
                    return 1;
                }
            }
    std::cout<<"shore frame "<<total<<" tested, "<<clipped<<" trimmed\n";
    return !clipped;
}
