// Exercise physical coast slots and the permission to cross them independently.
// The reference tree in each sector uses one corridor for each adjacent pair.
#include "BankLinks.h"
#include "GroundBridge.h"
#include <iostream>
#include <numeric>
#include <numbers>
#include "PassageOrder.h"
#include <random>
#include <stdexcept>

using namespace NewGenerator;

namespace {
void Check(bool ok,const char* what)
{
    if (!ok) throw std::runtime_error(what);
}

void CheckForest(const WaterPlan& plan,std::span<const BankApproach> links)
{
    const auto& coasts=plan.settlement.coasts;
    std::vector<int> component(coasts.size()+1);
    std::iota(component.begin(),component.end(),0);
    for (auto& site:links) {
        const auto u=component.at(site.from),v=component.at(site.to);
        Check(u!=v,"unnecessary cycle through teammates");
        Check(coasts.at(site.from-1).link==coasts.at(site.to-1).link,"link crossed team boundary");
        std::ranges::replace(component,u,v);
    }
    for (int i=1;i<int(component.size());++i)
        for (int j=1;j<i;++j)
            Check((component[i]==component[j])==(coasts[i-1].link==coasts[j-1].link),"incomplete walk group");
}

// Large regions at the playable frame, including diagonally opposed
// banks with no common row or column. Keep a real water gap between
// every dry component. A witness is one short span, or two via a relay.
void Mainland(int shape,int distance,int turn,int skew)
{
    HeightField map(200,200);
    using T=MapSymmetry::Transform;
    const MapSymmetry angles{T::Rotate,4,400,{200,200}};
    const auto image=[&](Point p){return angles.Map(p,turn);};
    const auto centre=image({200+skew,200-skew});
    if (shape==1) map.symmetry={turn%2 ? T::MirrorXY : T::MirrorSum,2,400,{200,200}};
    std::vector<RegionSpan> dry;
    std::vector<Point> homes;
    const auto block=[&](int x,int y,int size){
        const auto p=image({x,y});
        homes.push_back(p);
        for (int j=-size;j<=size;++j) dry.push_back({p.y+j,p.x-size,p.x+size+1});
    };
    if (shape>=6) {
        // No bank faces its peer along either axis. A half-turn needs
        // two off-centre elbows; four arms need a full rotating ring.
        map.symmetry={shape==6 ? T::Center : T::Rotate,shape==6 ? 2 : 4,400,{200,200}};
        const int radius=17+skew;
        const int pitch=2*radius+distance;
        for (int k=0;k<map.symmetry.order;++k) {
            const auto p=map.symmetry.Map(shape==6 ? Point{200-pitch/2,200-pitch/2} :
                Point{200,200-pitch},k);
            block(p.x,p.y,radius);
        }
    } else if (shape>=3) {
        // Three or four diagonal neighbours have no direct common
        // frontage. In the five-bank case they also share one dry hub.
        const int radius=shape==5 ? 14 : 20;
        const int pitch=2*radius+distance;
        if (shape==5) {
            block(200+skew,200-skew,radius);
            for (int x:{-pitch,pitch}) for (int y:{-pitch,pitch}) block(200+skew+x,200-skew+y,radius);
        } else {
            for (int k=0;k<shape;++k)
                block(200+skew+pitch*Direction[k].x,200-skew+pitch*Direction[k].y,radius);
        }
    } else if (shape==1) {
        block(200+skew,200-skew-distance-31,31);
        block(200+skew+distance+31,200-skew,31);
    } else {
        const int half=shape==2 ? 21 : 32;
        block(200+skew-33-distance/2,200-skew,33);
        block(200+skew+half+distance/2,200-skew,half);
    }
    const auto floor=OutlineRegionSpans(UnionRegionSpans(std::move(dry)),true);
    std::vector<ContactPlanner::Face> faces{{CombineRegionRims(MapRims(map),floor,RimOperation::Subtract,false),0}};
    std::vector<RegionSpan> fixed;
    WaterPlan plan;
    plan.settlement.connectivity=80;
    for (auto p:homes) plan.settlement.slots.push_back({p,0,0,0});
    plan.approaches=PlanMainlandLandings(map,faces,fixed,homes);
    auto& sea=plan.regions.emplace_back();
    sea.kind=WaterKind::Coast;
    sea.rims=faces.front().rims;
    const auto wet=DescribeWaterOwners(map,plan);
    const auto at=[&](Point p){return BoundarySurfaceCell{0,wet[map.Index(p)]};};
    auto banks=BankNetwork::Survey(map,plan,at);
    Check(banks.land.size()>=2,"missing inhabited shore");
    for (auto p:homes) Check(!at(p).waterOwner,"landing flooded a home");
    if (shape==1) Check(!at(centre).waterOwner || banks.land.size()>2,"no turning island");
    if (shape>=6) {
        // With a diagonal gap of 48 and a 56-row reach, both mouths
        // must be within 8 of the corner. Their two aprons overlap even
        // at maximum reach, so the whole orbit must remain unclaimed.
        if (shape==6 && distance==48) {
            Check(plan.approaches.empty() && banks.land.size()==homes.size(),"overlapping relay arms accepted");
            return;
        }
        Check(banks.land.size()==2*homes.size(),"missing rotating relay");
        Check(plan.approaches.size()==2*homes.size(),"partial rotating forest");
        for (const auto& site:plan.approaches) {
            auto a=map.symmetry.Map(site.a),b=map.symmetry.Map(site.b);
            if (b<a) std::swap(a,b);
            Check(std::ranges::any_of(plan.approaches,[&](const auto& peer){return peer.a==a && peer.b==b;}),
                "rotated landing has no peer");
            Check(site.length+1+2*BankApproach::Setback<=BridgeSpan::MaximumWoodRows,"oversized turn approach");
        }
    } else if (shape>=3) {
        Check(banks.land.size()==2*homes.size()-1,"missing distinct intermediate banks");
        Check(plan.approaches.size()==2*(homes.size()-1),"unnecessary approach or disconnected tree");
        for (const auto& site:plan.approaches)
            Check(site.length+1+2*BankApproach::Setback<=BridgeSpan::MaximumWoodRows,"oversized turn approach");
    }
    banks.CombineShortCrossings(map,plan,wet);
    Check(banks.land.size()==1,"no disjoint three-lane crossing forest");
    if (shape==2) {
        plan.settlement.slots.clear();
        plan.approaches.clear();
        Check(BankNetwork::Survey(map,plan,at).land.size()==1,"unoccupied small island became mandatory");
    }
}

// A basin can cross the playable edge without ever reaching the
// physical frame. Actual inlets stay open; a surviving dry lip must
// accommodate the shore even after its native boundary moves.
void FrameLake(int side,int gap,int width,int skew,bool paired)
{
    HeightField map(110,110);
    using T=MapSymmetry::Transform;
    if (paired) map.symmetry={T::Center,2,220,{110,110}};
    const auto a=Direction[side],b=Direction[(side+1)%4];
    std::vector<RegionSpan> rows;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        for (int x=lo;x<=hi;++x) {
            const auto d=Point{x,y}-map.symmetry.center;
            const int s=d.x*(a.x+b.x)+d.y*(a.y+b.y);
            const int t=d.x*(a.x-b.x)+d.y*(a.y-b.y);
            if (std::abs(t-(s<0 ? -skew : skew))<=width && s<=(gap ? 110-gap : 110) &&
                s>=(paired ? gap-110 : -36)) rows.push_back({y,x,x+1});
        }
    }
    const auto rims=OutlineRegionSpans(UnionRegionSpans(std::move(rows)),false);
    std::vector<ContactPlanner::Face> lakes{{rims,0}};
    std::vector<RegionSpan> held;
    PlanMainlandLandings(map,lakes,held,{});
    if (!gap) {
        Check(std::ranges::any_of(lakes.front().rims.front().Edges(),[&](auto e){return !e.InMap(map);}),
            "physical mouth closed");
        return;
    }
    Check(lakes.front().rims.size()==1,"closed basin fragmented");
    for (auto e:lakes.front().rims.front().Edges())
        Check(map.FitsInteriorShelf(e.Low(),0,0,ShoreClearance),"dry shoulder lost at playable border");
    Check(Covers(lakes.front().rims,map.symmetry.center),"water body removed");
    Check(!map.HasFilledLevels(),"early surface commit");
}

void CheckMainland(int& passed,int& missed)
{
    for (int turn=0;turn<4;++turn) for (int offset:{-8,0,8}) for (int shape:{0,1,2}) {
        const std::array<int,4> gaps=shape==1 ? std::array{32,38,44,48} : std::array{16,24,32,40};
        for (int gap:gaps) try {
            Mainland(shape,gap,turn,offset);
            ++passed;
        } catch (const std::exception& e) {
            ++missed;
            std::cout<<"FAIL mainland "<<shape<<" gap "<<gap<<" turn "<<turn<<" offset "<<offset<<" "<<e.what()<<"\n";
        }
    }
}

// Every side of the Y has an ordered open bank. An axial reflection
// exchanges the side banks, reverses the central one and fixes the outlet.
void Mouths(int order,double angle,double spread,int drift)
{
    using T=MapSymmetry::Transform;
    MapSymmetry group{order==2 ? T::Center : T::Rotate,order,400,{200,200}};
    group.riverOrder=2;
    const auto at=[](double a,int distance,int offset=0) {
        return Point{200+int(std::lround(distance*std::cos(a)-offset*std::sin(a))),
                     200+int(std::lround(distance*std::sin(a)+offset*std::cos(a)))};
    };
    group.riverAxis=at(angle,100)-group.center;
    const double pi=std::numbers::pi;
    const double arms[]{angle,angle+pi-spread,angle+pi+spread};
    std::vector<Contour> rims;
    for (int i=0;i<3;++i) {
        const auto a=arms[i],b=arms[(i+1)%3];
        std::vector<RimEdge> edges;
        auto p=at(a,100+i*drift,5);
        const auto line=[&](Point end) {
            while (p!=end) {
                const auto d=end-p;
                const int f=std::abs(d.x)>std::abs(d.y) ? (d.x>0 ? 0 : 2) : (d.y>0 ? 1 : 3);
                auto& e=edges.emplace_back(RimEdge{p-RimEdge{{0,0},f}.Start(),f});
                p=e.End();
            }
        };
        line(at(a,12,5));
        line(at(b,12,-5));
        line(at(b,100+((i+1)%3)*drift,-5));
        rims.emplace_back(0,false,std::move(edges),1);
    }
    PassageOrder ports(group,rims,{});
    Check(ports.Peers()==std::vector<std::size_t>{2,1,0},"lost the two facing banks");
    using Deck=PassageOrder::Deck;
    const auto pair=[](int a,int b) {
        return std::array<Deck,2>{{Deck{{{0,a,0},{1,20,0}}},Deck{{{2,b,0},{1,140,0}}}}};
    };
    Check(ports.Insert(pair(120,40)),"lost reflected crossing");
    Check(ports.Matches({0,100,0},{2,60,0},1),"opposite intervals failed to match");
    Check(!ports.Matches({0,100,0},{2,35,0},1),"accepted crossed landings");
    const std::array<Deck,1> stem{Deck{{{0,30,0},{2,145,0}}}};
    Check(ports.Insert(stem),"lost shared outlet crossing");
}

void CheckMouths(int& passed,int& missed)
{
    for (int q:{2,4,6,8}) for (int i=0;i<16;++i) for (int d:{-4,0,4}) for (double a:{.52,.78,1.05}) {
        try {
            Mouths(q,i*std::numbers::pi/8,a,d);
            ++passed;
        } catch (const std::exception& e) {
            ++missed;
            std::cout<<"FAIL mouths "<<q<<" sector "<<i<<" drift "<<d<<" spread "<<a<<" "<<e.what()<<"\n";
        }
    }
}

// Move the dry seats through every sector while the river has fewer
// mouths. A deck must turn onto the next channel, not the next seat.
void Channels(int players,int arms,double angle,int width,int bend)
{
    HeightField map(200,200);
    map.symmetry={MapSymmetry::Transform::Rotate,players,400,{200,200}};
    map.symmetry.riverOrder=arms;
    WaterPlan water;
    const auto at=[&](int i,int r,int s) {
        const auto a=angle+i*2*std::numbers::pi/arms;
        return Point{200+int(std::lround(r*std::cos(a)-s*std::sin(a))),
                     200+int(std::lround(r*std::sin(a)+s*std::cos(a)))};
    };
    std::vector<Contour> rims;
    for (int i=0;i<arms;++i) {
        std::vector<RimEdge> edges;
        auto p=at(i,92,width);
        const auto walk=[&](Point q) {
            while (p!=q) {
                const auto d=q-p;
                const int f=std::abs(d.x)>std::abs(d.y) ? (d.x>0 ? 0 : 2) : (d.y>0 ? 1 : 3);
                const RimEdge e{p-RimEdge{{},f}.Start(),f};
                edges.push_back(e);
                p=e.End();
            }
        };
        walk(at(i,58,width+bend));
        walk(at(i,20,width));
        walk(at(i+1,20,-width));
        walk(at(i+1,58,-width+bend));
        walk(at(i+1,92,-width));
        rims.emplace_back(0,false,std::move(edges),1);
    }
    PassageOrder ports(map.symmetry,rims,{});
    std::vector<PassageOrder::Deck> group;
    for (int i=0;i<arms;++i) {
        const auto k=std::size_t(i),next=(k+1)%arms;
        Check(ports.Peers().at(k)==next,"a water arm followed the player rotation");
        group.push_back({{{k,int(rims[k].Edges().size())-20,0},{next,20,0}}});
    }
    Check(ports.Insert(group),"incomplete deck orbit");
    const int step=players/water.BankOrder(map);
    for (int i=0;i<players;++i) for (int j=0;j<i;++j) {
        const auto bank=[&](int slot){return (slot%players)*arms/players;};
        Check((bank(i)==bank(j))==(bank(i+step)==bank(j+step)),"player rotation split a bank");
    }
    Check(step==players/arms,"did not preserve the full water rotation");
}

void TeamBanks(int teams,int members,int order,int gap,int rotation,int permutation)
{
    HeightField map(200,200);
    using T=MapSymmetry::Transform;
    map.symmetry={T::Rotate,order,400,{200,200}};
    MapSymmetry turns{T::Rotate,4,400,{200,200}};
    WaterPlan plan;
    plan.layout=WaterLayout::Archipelago;
    plan.settlement.connectivity=65;
    constexpr int half=12;
    const int pitch=2*half+gap;
    std::vector<Contour> land;
    std::vector<BankApproach> options,witness;
    for (int team=0;team<teams;++team) {
        const auto image=[&](Point p){return turns.Map(p,(rotation+team*4/teams)%4);};
        Point prior{};
        for (int j=0;j<members;++j) {
            const Point raw{200+(2*j-members+1)*pitch/2,teams==2 ? 143 : 119};
            auto center=image(raw);
            std::vector<RegionSpan> rows;
            for (int dy=-half;dy<=half;++dy)
                rows.push_back({center.y+dy,center.x-half,center.x+half+1});
            auto rims=OutlineRegionSpans(rows,true);
            const int area=RegionArea(map,rows);
            Check(area==(2*half+1)*(2*half+1),"model clipped by boundary");
            land.push_back(rims.front());
            plan.primary.push_back({center,1,area,area,std::move(rims)});
            const int id=int(plan.primary.size());
            plan.settlement.coasts.push_back({center,1,team+1,team+1});
            plan.settlement.slots.push_back({center,team+1,id});
            if (j) for (int lane : {0,3,-3}) {
                auto a=image({prior.x+half,raw.y+lane}),b=image({raw.x-half,raw.y+lane});
                int from=id-1,to=id;
                if (b<a) {std::swap(a,b);std::swap(from,to);}
                options.push_back({a,b,from,to,gap});
                if (!lane) witness.push_back(options.back());
            }
            prior=raw;
        }
    }
    CheckForest(plan,witness);
    for (const auto& a:witness) for (const auto& b:witness)
        if (&a!=&b) Check(!a.Overlaps(b.a,b.b,0),"reference landings overlap");
    Check(plan.BankOrder(map)==teams,"wrong legal turn for adjacent teammates");
    // A foreign candidate must never connect two partitions.
    // Derive it from real opposing sides of the innermost coasts.
    if (teams==2) {
        auto a=plan.primary.front().center,b=plan.primary.back().center;
        auto toward=[](int d){return (d>0)-(d<0);};
        const Point inset{half*toward(b.x-a.x),half*toward(b.y-a.y)};
        a=a+inset; b=b-inset;
        int u=1,v=teams*members;
        if (b<a) {std::swap(a,b);std::swap(u,v);}
        options.push_back({a,b,u,v,b.x-a.x+b.y-a.y});
    }
    std::mt19937 shuffle(371+permutation);
    std::shuffle(options.begin(),options.end(),shuffle);
    auto cut=options;
    std::erase_if(cut,[](const BankApproach& a){return a.from==2 || a.to==2;});
    bool refused=false;
    try { (void)SelectIslandCrossings(map,plan,cut); }
    catch (const std::runtime_error& e) {refused=std::string_view(e.what()).starts_with("no complete group");}
    Check(refused,"accepted an isolated teammate");
    std::vector<BankApproach> selected;
    for (const auto& group:SelectIslandCrossings(map,plan,options))
        for (auto i:group) selected.push_back(options.at(i));
    CheckForest(plan,selected);
    if (permutation==0) {
        WaterBody sea{};
        sea.kind=WaterKind::Coast;
        sea.rims=CombineRegionRims(MapRims(map),land,RimOperation::Subtract,false);
        sea.seaBasins=sea.rims;
        sea.system=1;
        Check(PlanBody(map,plan,std::move(sea))>0,"invalid physical archipelago");
        plan.SurveyApproaches(map);
        CheckForest(plan,plan.approaches);
        for (const auto& s:plan.approaches)
            Check(s.length+1+2*BankApproach::Setback<=BridgeSpan::MaximumWoodRows,"relay left an excessive span");
    }
}
}

int main()
{
    int passed=0,missed=0;
    for (int teams : {2,4}) for (int members : {2,4}) if (teams*members<=8)
        for (int order=teams;order<=teams*members;order*=2)
            for (int gap : {14,22,30}) for (int angle=0;angle<4;++angle)
                for (int perm=0;perm<3;++perm) {
                    try {
                        TeamBanks(teams,members,order,gap,angle,perm);
                        ++passed;
                    } catch (const std::exception& e) {
                        ++missed;
                        std::cout<<"FAIL "<<teams<<"x"<<members<<" order "<<order<<" gap "<<gap
                            <<" turn "<<angle<<" shuffle "<<perm<<" "<<e.what()<<"\n";
                    }
                }
    std::cout<<"team-bank variants "<<passed<<" passed, "<<missed<<" failed\n";
    const bool failed=missed!=0;
    passed=missed=0;
    CheckMainland(passed,missed);
    std::cout<<"mainland variants "<<passed<<" passed, "<<missed<<" failed\n";
    bool mainland=missed!=0;
    passed=missed=0;
    for (int turn=0;turn<4;++turn) for (int offset:{-4,0,4}) for (int shape:{3,4,5})
        for (int gap:{30,36,42,48}) try {
            Mainland(shape,gap,turn,offset);
            ++passed;
        } catch (const std::exception& e) {
            if (++missed<6) std::cout<<"FAIL relay forest "<<shape<<" gap "<<gap<<" "<<e.what()<<"\n";
        }
    std::cout<<"relay forest variants "<<passed<<" passed, "<<missed<<" failed\n";
    mainland|=missed!=0;
    passed=missed=0;
    for (int turn=0;turn<4;++turn) for (int offset:{-4,0,4}) for (int shape:{6,7})
        for (int gap:{30,36,42,46,48}) try {
            Mainland(shape,gap,turn,offset);
            ++passed;
        } catch (const std::exception& e) {
            if (++missed<6) std::cout<<"FAIL rotating relays "<<shape<<" gap "<<gap<<" "<<e.what()<<"\n";
        }
    std::cout<<"rotating relay variants "<<passed<<" passed, "<<missed<<" failed\n";
    mainland|=missed!=0;
    passed=missed=0;
    for (int side=0;side<4;++side) for (int gap:{0,3,7,11,14,24}) for (int width:{16,25})
        for (int skew:{0,6}) for (bool paired:{false,true}) try {
            FrameLake(side,gap,width,skew,paired);
            ++passed;
        } catch (const std::exception& e) {
            if (++missed<5) std::cout<<"FAIL frame lake "<<side<<" "<<gap<<" "<<e.what()<<"\n";
        }
    std::cout<<"frame lake variants "<<passed<<" passed, "<<missed<<" failed\n";
    mainland|=missed!=0;
    passed=missed=0;
    CheckMouths(passed,missed);
    std::cout<<"mouth variants "<<passed<<" passed, "<<missed<<" failed\n";
    const bool mouths=missed!=0;
    passed=missed=0;
    for (const int players:{2,4,6,8}) for (const int arms:{2,4}) if (players%arms==0)
        for (int angle=0;angle<8;++angle) for (int width:{4,7}) for (int bend:{-5,0,5})
            try {
                Channels(players,arms,angle*std::numbers::pi/8,width,bend);
                ++passed;
            } catch (const std::exception& e) {
                if (++missed<5) std::cout<<"FAIL fan "<<players<<"/"<<arms<<" "<<e.what()<<"\n";
            }
    std::cout<<"channel variants "<<passed<<" passed, "<<missed<<" failed\n";
    return failed || mainland || mouths || missed!=0;
}
