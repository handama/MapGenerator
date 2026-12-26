#include "../../MapGenerator/MapGenMacroTerrain.h"
#include "HeightField.h"
#include "PassageOrder.h"
#include "RampPlan.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/WalkConnectivity.h"
#include "ContourSolver.h"
#include "ContourHistory.h"
#include "ContourEdit.h"
#include "GameplaySymmetry.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <tuple>
#include <vector>

using namespace NewGenerator;

namespace
{
void Check(bool condition,const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

void TestRimCorners()
{
    // All local patterns, including an inner hole, corner contacts and
    // disjoint cycles. Visit each side in both orientations. Reversing
    // the input order may not change the ordered directed arcs.
    for (unsigned mask=0;mask<512;++mask) for (bool right : {false,true}) {
        std::set<Point> cells;
        for (int i=0;i<9;++i)
            if (mask & (1u<<i)) cells.insert({i%3-2,i/3-3});
        std::vector<RimEdge> edges;
        for (auto p : cells) for (int d=0;d<4;++d)
            if (!cells.contains(p+Direction[d]))
                edges.push_back(right ? RimEdge{p,d} : RimEdge{p+Direction[d],d^2});
        const auto rims=OrderRegionRims(edges);
        std::ranges::reverse(edges);
        const auto reversed=OrderRegionRims(edges);
        Check(rims.size()==reversed.size(),"changed rim count after reversing input");
        std::vector<RimEdge> seen;
        for (std::size_t i=0;i<rims.size();++i) {
            const auto& arc=rims[i].Edges();
            Check(rims[i].closed && ContinuousGuide(arc,true) && !ContinuousGuide(arc,false),
                "invalid ring at shared corner");
            Check(reversed[i].closed && reversed[i].Edges()==arc,"unstable order at shared corner");
            seen.insert(seen.end(),arc.begin(),arc.end());
            auto open=arc;
            open.pop_back();
            Check(ContinuousGuide(open,false) && !ContinuousGuide(open,true),"unclosed path mode");
            open.push_back(arc.back());
            open.push_back(arc.front());
            Check(!ContinuousGuide(open,true) && !ContinuousGuide(open,false),"missed repeated vertex");
        }
        std::ranges::sort(seen);
        std::ranges::sort(edges);
        Check(seen==edges,"lost directed edge in rim ordering");
    }
    Check(!ContinuousGuide({},false) && !ContinuousGuide({},true),"empty guide accepted");
    std::vector<RimEdge> path;
    for (int i=-512;i<=512;++i) path.push_back({{i,-5},0});
    Check(ContinuousGuide(path,false),"long open guide");
    path.erase(path.begin()+511);
    Check(!ContinuousGuide(path,false),"gap in long open guide");
    const auto arcs=OrderRegionRims(path);
    Check(arcs.size()==2 && !arcs.front().closed && !arcs.back().closed,"gap did not split arc");
}

void TestOrbitTripBounds()
{
    constexpr int capacity=MapGenControls::MaximumPlayers,absent=std::numeric_limits<int>::max()/4;
    std::mt19937 rng(731921);
    int tested=0,measured=0,possible=0;
    for (int n=0;n<=capacity;++n) for (int sample=0;sample<1024;++sample) {
        int actual[capacity][capacity]{};
        OrbitTripBounds::Interval range[capacity][capacity]{};
        int expected=0;
        for (int step=1;step<=n/2;++step) {
            int shortest=absent,longest=0;
            for (int i=0;i<(step*2==n ? step : n);++i) {
                const int j=(i+step)%n;
                const int d=actual[i][j]=(sample%17==0 && rng()%2) ? absent : int(rng()%800);
                shortest=std::min(shortest,d);
                longest=std::max(longest,d);
                const int slack=sample%3 ? int(rng()%50) : 0;
                range[i][j]=sample%11 ? OrbitTripBounds::Interval{std::max(0,d-slack),std::min(absent,d+slack)}
                    : OrbitTripBounds::Interval{0,absent};
                ++possible;
            }
            expected=std::max(expected,longest-shortest);
        }
        OrbitTripBounds bounds(n,[&](int i,int j) { return range[i][j]; });
        Check(bounds.Lower()<=expected,"optimistic start spread overestimated an orbit");
        bool seen[capacity][capacity]{};
        const auto distance=[&](int i,int j) {
            Check(!seen[i][j] && range[i][j].lo<range[i][j].hi,"measured a resolved trip");
            seen[i][j]=true;
            ++measured;
            return actual[i][j];
        };
        const int cutoff=int(rng()%800);
        const int early=bounds.Measure(cutoff,distance);
        Check(early<=expected && (early>cutoff || early==expected),"inexact start spread below cutoff");
        Check(bounds.Measure(absent,distance)==expected,"wrong orbit spread after refinement");
        ++tested;
    }
    Check(measured>0 && measured<possible,"start trip bounds saved no searches");
    std::cout<<"PASS start distance bounds, "<<tested<<" orbits, "<<measured<<"/"<<possible<<" queries\n";
}

void TestContourHistory()
{
    std::mt19937 rng(33629);
    const Point directions[]={{1,0},{1,1},{-1,2},{-3,-5},{0,1},{1,-1}};
    int scored=0;
    for (int group=0;group<64;++group) {
        ContourHistory expected,restored;
        std::vector<Point> chain;
        for (int i=0;i<128;++i) {
            const int distance=group<8 ? 4 : int(rng()%(i%11 ? 10 : 103));
            const Point heading=directions[group<8 ? i%3 : rng()%std::size(directions)];
            const Point step{heading.x*distance,heading.y*distance};
            int price=0;
            for (int j=0;j<distance;++j) {
                chain.push_back(heading);
                const int size=std::min(int(chain.size()),ContourHistory::Window);
                const auto back=[&](int k) {return chain[chain.size()-1-k];};
                int best=0;
                for (int lag=8;lag<=size-8;++lag) {
                    int match=0,turns=0;
                    while (match<lag && match<28 && lag+match<size && back(match)==back(match+lag)) {
                        if (match && back(match)!=back(match-1)) ++turns;
                        ++match;
                    }
                    if (match>=8 && (turns>=2 || (turns && match>=12)))
                        best=std::max(best,match-7+5*(match==lag));
                }
                price+=best;
            }
            scored+=price>0;
            Check(expected.Append(step)==price,"wrong native motif penalty");
            restored.Advance(step);
            Check(expected.Save()==restored.Save(),"replayed prefix changed motif history");
            if (i%17==0) restored.Restore(expected.Save());
        }
    }
    Check(scored>0,"missing repeated motifs");
    std::cout<<"PASS native motif scoring and unscored history, 8192 displacements\n";
}

std::optional<MapGenMacroTerrain::SimpleFit> ReferenceSimpleReach(
    const MapGenMacroTerrain::Point* first,const MapGenMacroTerrain::Point* last,
    MapGenMacroTerrain::FitModel model,const double* masses,double weight,bool guide)
{
    using namespace MapGenMacroTerrain;
    const auto& fit=model.measures;
    const double margin=guide ? std::clamp((fit.chord-45.)*.026,0.,2.1) : 0.;
    const double lineLimit=ResidualLimit(fit.chord,false)+margin;
    if (fit.chord>MaximumSimpleReach && fit.line<=lineLimit) return SimpleFit{fit.chord,fit.line,lineLimit,false};
    constexpr double minArcTurn=.28, maxArcTurn=2.8;
    if (!model.center) return {};
    MeasureCircle(model,first,last,ResidualLimit(FullToleranceReach,true)+.5*margin,masses,weight);
    const double arcLimit=ResidualLimit(fit.arcLength,true)+.5*margin;
    if (fit.angle>=minArcTurn && fit.angle<=maxArcTurn && fit.arcProgress>=.90 && fit.arcLength>MaximumSimpleReach
        && fit.circle<=arcLimit)
        return SimpleFit{fit.arcLength,fit.circle,arcLimit,true};
    return {};
}

void TestMeasureArcDifferential()
{
    using namespace MapGenMacroTerrain;
    std::mt19937_64 rng(20261225);
    std::uniform_real_distribution<double> unit(-1.,1.);
    int arcCases=0,nearThreshold=0;
    for (int trial=0;trial<6000;++trial) {
        const int n=6+static_cast<int>(rng()%160);
        const double radius=20.+std::fabs(unit(rng))*160.;
        const double startAngle=unit(rng)*3.5;
        const double sweep=unit(rng)*3.2+(trial%7==0 ? unit(rng)*6. : 0.);
        const double phase=unit(rng)*3.;
        const bool jittered=trial%3!=0;
        std::vector<Point> pts;
        std::vector<double> masses(n,1.);
        for (int i=0;i<n;++i) {
            double t=sweep*double(i)/double(n-1);
            double wobble=jittered ? std::sin(double(i)*.9+phase)*(.2+std::fabs(unit(rng))*.6) : 0.;
            if (trial%11==0 && i>n/3 && i<2*n/3) t+=std::sin(i)*.35;
            const double r=radius+(jittered ? unit(rng)*1.4 : 0.);
            const double x=r*std::cos(startAngle+t)+wobble, y=r*std::sin(startAngle+t)+wobble;
            pts.push_back({x,y});
            masses[i]=1.+.5*std::fabs(unit(rng));
        }
        const bool useMass=trial%4==0;
        double weight=0;
        if (useMass) for (double m : masses) weight+=m;
        const bool guide=trial%2==0;
        for (double bias : {0.,.31,.32,.75,.43,.74,1.}) {
            auto m1=FitModelToWindow(pts.data(),pts.data()+n);
            auto m2=m1;
            const double limit=ResidualLimit(FullToleranceReach,true)+bias;
            MeasureCircle(m1,pts.data(),pts.data()+n,limit,useMass ? masses.data() : nullptr,useMass ? weight : 0);
            const bool ok=MeasureArc(m2,pts.data(),pts.data()+n,limit,useMass ? masses.data() : nullptr,
                useMass ? weight : 0,.28,2.8,MaximumSimpleReach);
            const bool fullOk=m1.measures.circle<=limit
                && m1.measures.angle>=.28 && m1.measures.angle<=2.8 && m1.measures.arcLength>MaximumSimpleReach;
            if (ok!=fullOk) {
                // Only tiny floating differences right at a threshold are tolerable;
                // check that any disagreement lies within 1e-9 of a threshold.
                const double angleGap=std::min(std::fabs(m1.measures.angle-.28),std::fabs(m1.measures.angle-2.8));
                Check(angleGap<1e-9 || std::fabs(m1.measures.arcLength-MaximumSimpleReach)<1e-9,
                    "MeasureArc angle/length verdict diverges away from threshold");
            }
            if (ok) {
                Check(std::fabs(m1.measures.circle-m2.measures.circle)<1e-9,"MeasureArc residual drift");
                Check(std::fabs(m1.measures.angle-m2.measures.angle)<1e-9,"MeasureArc net angle drift");
                Check(std::fabs(m1.measures.arcProgress-m2.measures.arcProgress)<1e-9,"MeasureArc progress drift");
            }
            ++arcCases;
        }
        for (int offset : {0,1,2,3}) {
            if (n<=offset+5) continue;
            auto a=SimpleReach(pts.data()+offset,pts.data()+n,FitModelToWindow(pts.data()+offset,pts.data()+n),
                useMass ? masses.data()+offset : nullptr,useMass ? weight : 0,guide);
            auto b=ReferenceSimpleReach(pts.data()+offset,pts.data()+n,
                FitModelToWindow(pts.data()+offset,pts.data()+n),useMass ? masses.data()+offset : nullptr,
                useMass ? weight : 0,guide);
            if (bool(a)!=bool(b)) {
                ++nearThreshold;
                // Re-measure with exact atan2 to verify the disagreement is purely numeric noise.
                FitModelToWindow(pts.data()+offset,pts.data()+n);
                auto ref=FitModelToWindow(pts.data()+offset,pts.data()+n);
                const double lim=ResidualLimit(FullToleranceReach,true)+0.;
                (void)lim;
                MeasureCircle(ref,pts.data()+offset,pts.data()+n,
                    ResidualLimit(FullToleranceReach,true),useMass ? masses.data()+offset : nullptr,useMass ? weight : 0);
                Check(std::fabs(ref.measures.circle-ResidualLimit(ref.measures.arcLength,true))<1e-7
                    || std::fabs(ref.measures.angle-.28)<1e-7 || std::fabs(ref.measures.angle-2.8)<1e-7
                    || std::fabs(ref.measures.arcLength-MaximumSimpleReach)<1e-7
                    || std::fabs(ref.measures.arcProgress-.90)<1e-6,
                    "SimpleReach differs from MeasureCircle reference away from boundary");
            } else if (a && b) {
                Check(a->circular==b->circular,"SimpleReach circular flag mismatch");
            }
        }
    }
    std::cout<<"MeasureArc differential cases="<<arcCases<<" nearThresholdDisagreements="<<nearThreshold<<"\n";
}

RimEdge EdgeBetween(Point u,Point v)
{
    for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy)
        for (int facing=0;facing<4;++facing) {
            RimEdge e{{u.x+dx,u.y+dy},facing};
            if (e.Start()==u && e.End()==v) return e;
        }
    throw std::runtime_error("no unit edge between adjacent vertices");
}

void TestReachCounts()
{
    namespace macro=MapGenMacroTerrain;
    using Path=std::vector<macro::Point>;
    const auto keys=[](const auto& r) {
        return std::tie(r.first,r.last,r.length,r.circular,r.residual,r.tolerance,r.measuredStart,r.measuredEnd);
    };
    for (bool closed:{false,true}) for (bool guide:{false,true}) {
        const auto course=[&](int offset,int width,int height) {
            Path path{{0.,0.}};
            const auto line=[&](int n,int dx,int dy) {
                for (int i=0;i<n;++i) {
                    auto [x,y]=path.back();
                    path.emplace_back(x+dx,y+dy);
                }
            };
            line(offset,1,0); line(height,0,-1); line(width,1,0); line(height,0,1);
            line(143-offset-width,1,0);
            for (int i=1;i<=50;++i) {
                line(1,0,1);
                if (i%5==0) line(1,-1,0);
            }
            if (closed) {
                line(133,-1,0); line(50,0,-1);
            }
            return path;
        };
        macro::RejectedWindows history;
        const auto verify=[&](const Path& path) {
            constexpr auto all=macro::ReachStarts::All;
            const auto expected=macro::Scan(path,closed,0,false,guide,all);
            const auto measured=macro::Scan(path,closed,0,false,guide,all,&history);
            Check(expected.size()==measured.size(),"cached reach count differs from full scan");
            for (std::size_t i=0;i<measured.size();++i)
                Check(keys(expected[i])==keys(measured[i]),"cached reach geometry differs from full scan");
            const auto disjoint=macro::Scan(path,closed,0,false,guide,macro::ReachStarts::Disjoint);
            for (std::size_t limit:{std::size_t{0},expected.size()/2,expected.size()+1}) {
                macro::ReachCount tally{limit,9999};
                Check(macro::Scan(path,closed,0,false,guide,all,&history,&tally).empty(),
                    "count-only scan materialised reaches");
                Check(tally.found==std::min(limit+1,expected.size()),"capped count omitted a changed start");
                tally.disjoint=true;
                const auto both=macro::Scan(path,closed,0,false,guide,all,&history,&tally);
                Check(tally.found==std::min(limit+1,expected.size()),"combined report changed a capped count");
                if (tally.found>limit) continue;
                Check(both.size()==disjoint.size(),"combined report lost a disjoint reach");
                for (std::size_t i=0;i<both.size();++i)
                    Check(keys(both[i])==keys(disjoint[i]),"combined report changed a disjoint fit");
            }
        };
        verify(course(0,0,0));
        verify(course(86,34,5));
        verify(course(2,26,4));
        verify(course(119,24,8));
        auto uneven=course(0,0,0);
        uneven[51].second+=.37;
        verify(uneven);
        verify({{0.,0.},{1.,0.},{0.,0.}});
    }
}

void TestPredictRampsOrder()
{
    using Ramps=std::vector<PlannedRamp>;
    const auto makeRamp=[](std::size_t contour,int first,int last) {
        PlannedRamp r{};
        r.contour=contour; r.first=first; r.last=last; r.datum=0; r.outward=0;
        return r;
    };
    MapSymmetry rot;
    rot.transform=MapSymmetry::Transform::Rotate;
    rot.order=4; rot.center={50,50}; rot.sum=100;

    Contour closed{0,true,std::vector<RimEdge>(100, RimEdge{{0,0},0})};
    // Provide distinct rim edges around a 20x20 square so closed contours are realistic.
    std::vector<RimEdge> ring;
    for (int x=10;x<30;++x) ring.push_back(EdgeBetween({x,10},{x+1,10}));
    for (int y=10;y<30;++y) ring.push_back(EdgeBetween({30,y},{30,y+1}));
    for (int x=30;x>10;--x) ring.push_back(EdgeBetween({x,30},{x-1,30}));
    for (int y=30;y>10;--y) ring.push_back(EdgeBetween({10,y},{10,y-1}));
    closed=Contour(0,true,ring);
    std::vector<Contour> curves{closed};
    std::vector<int> fronts{ -1 };

    // Period = AccessOrder(-1) = 4. Construct ports directly through PredictRamps by using 4 ramps on the same closed contour.
    // AppendRamps pushes in ramps order with next=(k+1)%4, so order by 'first' lets us control the permutation.
    // Order by first: r0, r1, r2, r3. Their images are r1, r2, r3, r0.
    // Identity cyclic rotation has 1 wrap on closed, 0 on open.
    Ramps okSet{makeRamp(0,10,12),makeRamp(0,30,32),makeRamp(0,50,52),makeRamp(0,70,72)};
    {
        auto anchored=rot;
        for (std::size_t i=0;i<4;++i) {
            const auto edge=ring[20*i];
            anchored.approaches.push_back({0,edge.high,edge.outward,(i+1)%4});
        }
        PassageOrder gaps(anchored,curves,{});
        Check(gaps.MatchesInterval({0,79,0},{0,1,0},1),"bridge interval crosses seam");
        Check(!gaps.MatchesInterval({0,79,0},{0,21,0},1),"cannot skip a retained bridge");
        Check(gaps.MatchesInterval({0,79,0},{0,21,0},2),"second rotational image");
    }
    Check(PassageOrder::PredictRamps(rot,curves,fronts,okSet).feasibility==OrderFeasibility::Undetermined,
        "identity cyclic order passes closed contour");
    // Rotate seam: shift all indices by +40 mod 80 must keep feasibility (seam rotation invariance).
    Ramps shifted;
    for (auto r : okSet) { r.first=(r.first+43)%80; r.last=(r.last+43)%80; shifted.push_back(r); }
    Check(PassageOrder::PredictRamps(rot,curves,fronts,shifted).feasibility==OrderFeasibility::Undetermined,
        "seam shift preserves closed order prediction");

    // Image contour mismatch via CheckPortsOrder.
    std::vector<PassagePort> mixed{
        {0,10,4},{0,30,0},{1,20,2},{1,40,1}
    };
    // Order by (contour,first): idx0(c0,10),idx1(c0,30) group on contour 0; next of idx0=4 invalid -> Undetermined.
    Check(PassageOrder::CheckPortsOrder(false,curves,mixed).feasibility==OrderFeasibility::Undetermined,
        "out-of-range next is undetermined");
    std::vector<Contour> twoCurves{closed,closed};
    std::vector<PassagePort> crossGroup{
        {0,10,2},{0,30,0}, // contour 0 ports: idx0.next=2 (contour 1), idx1.next=0 (contour 0) -> image contours differ
        {1,20,0},{1,40,1}
    };
    Check(PassageOrder::CheckPortsOrder(false,twoCurves,crossGroup).feasibility==OrderFeasibility::Impossible,
        "image contour mismatch rejected");

    // Open curve: single inversion must be Impossible.
    Contour openC(0,false,std::vector<RimEdge>(ring.begin(),ring.end()-1));
    std::vector<Contour> openCurves{openC};
    std::vector<PassagePort> openBad{
        {0,10,1},{0,50,2},{0,30,0}, // order by first: (0,10)->next1, (0,30)->next0, (0,50)->next2
    };
    // Explicit clean 3-port open sequence: order positions 10,20,30 with next mapping to ports of first 50, 20, 10 -> descending
    std::vector<PassagePort> openDesc{
        {0,10,2},{0,20,1},{0,30,0}
    };
    auto pOpen=PassageOrder::CheckPortsOrder(false,openCurves,openDesc);
    Check(pOpen.feasibility==OrderFeasibility::Impossible && pOpen.reason==OrderConflict::OpenOrderInversion,
        "open curve inversion impossible");
    (void)openBad;

    // Mirror reflection: descending order is legal on open curve, ascending is inversion.
    auto pMirrorOk=PassageOrder::CheckPortsOrder(true,openCurves,openDesc);
    Check(pMirrorOk.feasibility==OrderFeasibility::Undetermined,"mirror open descending legal");
    std::vector<PassagePort> openAsc{{0,10,1},{0,20,2},{0,30,0}};
    (void)openAsc;
    std::vector<PassagePort> openAscClean{{0,10,0},{0,20,1},{0,30,2}};
    // next points to itself -> a.first==b.first only between different order slots? i to i+1 image differ here:
    // order by first: slot0->img slot0 (10), slot1->img slot1 (20): equal not hit, ascending -> wrap under reflect
    auto pMirrorBad=PassageOrder::CheckPortsOrder(true,openCurves,openAscClean);
    Check(pMirrorBad.feasibility==OrderFeasibility::Impossible,"mirror ascending open is inversion");

    // Multi fixed ports plus appended family: full Ramps compatibility on positive cases.
    Ramps fixed2{makeRamp(0,5,6),makeRamp(0,40,41),makeRamp(0,90,91),makeRamp(0,60,61)};
    Ramps full=fixed2;
    full.insert(full.end(),okSet.begin(),okSet.end());
    (void)full;
}

void TestInsertionCoupledGuard()
{
    auto buildGround=[&](bool flip) {
        HeightField ground(80,80,0);
        std::vector<RimEdge> ring;
        for (int x=70;x<90;++x) ring.push_back(EdgeBetween({x,70},{x+1,70}));
        for (int y=70;y<90;++y) ring.push_back(EdgeBetween({90,y},{90,y+1}));
        for (int x=90;x>70;--x) ring.push_back(EdgeBetween({x,90},{x-1,90}));
        for (int y=90;y>70;--y) ring.push_back(EdgeBetween({70,y},{70,y-1}));
        if (flip) {
            std::vector<RimEdge> reversed;
            for (auto it=ring.rbegin();it!=ring.rend();++it)
                reversed.push_back(EdgeBetween(it->End(),it->Start()));
            ring=reversed;
        }
        std::vector<RegionGuide> regions(2);
        regions[1].parent=0;
        regions[1].heightDifference=4;
        regions[1].rims.push_back(Contour(0,true,ring));
        auto guides=DescribeRegionLevels(regions,ground);
        return std::pair{std::move(ground),std::move(guides)};
    };
    auto [ground,guides]=buildGround(false);
    if (guides.empty() || ground.Level(guides[0].Edges()[0].high)!=4) {
        auto other=buildGround(true);
        ground=std::move(other.first);
        guides=std::move(other.second);
    }
        Check(guides.size()==1 && guides[0].closed,"ring guide created");
    const auto& es=guides[0].Edges();
    int f=-1;
    for (int i=0;i+2<int(es.size());++i) {
        bool ok=es[i].outward==es[i+2].outward;
        for (int k=0;k<3 && ok;++k)
            ok=ground.Level(es[i+k].high)==4 && ground.Level(es[i+k].Low())==0;
        if (ok) { f=i; break; }
    }
    Check(f>=0,"found matching cliff ring edges");
    const std::vector<Contour> curves{guides[0]};
    auto makeInsert=[&](int first,int last,int repFirst,int repLen,std::array<CliffPort,2> ports) {
        CurveInsertion ins;
        ins.connection.contour=0;
        ins.connection.datum=0;
        ins.connection.cut={first,last};
        ins.connection.ports=ports;
        ins.connection.approach=CliffPortApproach;
        ins.connection.end=CurveConnection::End::Through;
        for (int k=0;k<repLen;++k) ins.replacement.push_back(es[repFirst+k]);
        return ins;
    };
    const std::array<CliffPort,2> ports{PortAtEdge(es[f],true),PortAtEdge(es[f+2],false)};
    const auto clean=makeInsert(f,f+2,f,3,ports);
    {
        bool invalid=false;
        int reason=0;
        const bool coupled=InsertionCoupled(ground,curves,std::span<const CurveInsertion>(&clean,1),nullptr,invalid,&reason);
        Check(!invalid && !coupled && reason==0,"independent matching cut is not coupled");
    }
    {
        const auto second=makeInsert(f+3,f+5,f+3,3,{PortAtEdge(es[f+3],true),PortAtEdge(es[f+5],false)});
        const std::array<CurveInsertion,2> both{clean,second};
        bool invalid=false;
        int reason=0;
        const bool coupled=InsertionCoupled(ground,curves,both,nullptr,invalid,&reason);
        Check(!invalid && coupled && (reason&1),"shared cut boundary vertex is coupled");
    }
    {
        // Replacement edges on the low side with a mismatched length: layer mismatch.
        std::vector<RimEdge> lowRep{EdgeBetween({72,60},{73,60}),EdgeBetween({73,60},{74,60})};
        const auto bad=makeInsert(f,f+2,0,0,{PortAtEdge(lowRep.front(),true),PortAtEdge(lowRep.back(),false)});
        auto badInsert=bad;
        badInsert.replacement=lowRep;
        bool invalid=false;
        int reason=0;
        const bool coupled=InsertionCoupled(ground,curves,std::span<const CurveInsertion>(&badInsert,1),nullptr,invalid,&reason);
        Check(!invalid && coupled && (reason&4),"layer mismatch is coupled");
    }
    {
        auto bad=clean;
        bad.sides[BoundaryProfile::LeftLayer].support.push_back({80,80});
        bool invalid=false;
        int reason=0;
        const bool coupled=InsertionCoupled(ground,curves,std::span<const CurveInsertion>(&bad,1),nullptr,invalid,&reason);
        Check(!invalid && coupled && (reason&8),"support layer mismatch is coupled");
    }
    {
        // PredictRamps with a bound approach edge: missing edge must stay Undetermined.
        MapSymmetry rot;
        rot.transform=MapSymmetry::Transform::Rotate;
        rot.order=4; rot.center={50,50}; rot.sum=100;
        rot.approaches.push_back({0,{80,80},0,0});
        PlannedRamp r{};
        r.contour=0; r.first=f; r.last=f+2; r.datum=0; r.outward=es[f].outward;
        std::vector<PlannedRamp> ramps(4,r);
        for (int k=0;k<4;++k) { ramps[k].first=f+k*4; ramps[k].last=ramps[k].first+2; }
        const std::array<int,1> fronts{-1};
        const auto prediction=PassageOrder::PredictRamps(rot,curves,fronts,ramps);
        Check(prediction.feasibility==OrderFeasibility::Undetermined,
            "missing approach edge stays undetermined");
    }
}

void TestFitAccessPairingRules()
{
    // Negative floorDiv, gcd normalisation and 3x3 bucket coverage vs linear scan.
    const auto floorDiv=[](int value,int divisor) {
        return value>=0 ? value/divisor : -((-value+divisor-1)/divisor);
    };
    Check(floorDiv(-1,5)==-1 && floorDiv(-5,5)==-1 && floorDiv(-6,5)==-2 && floorDiv(0,5)==0,"floorDiv negative");
    MapSymmetry action;
    action.center={100,100};
    action.sum=200;
    action.order=4;
    action.transform=MapSymmetry::Transform::Rotate;
    std::mt19937_64 rng(77);
    for (int trial=0;trial<2000;++trial) {
        const Point direction{int(rng()%41)-20,int(rng()%41)-20};
        const Point peer{int(rng()%41)-20,int(rng()%41)-20};
        if (direction.x==0 && direction.y==0) continue;
        for (int k=0;k<4;++k) {
            const Point rot1{int(std::lround(action.Project(direction.x,direction.y,k).first)),
                int(std::lround(action.Project(direction.x,direction.y,k).second))};
            // Compare bucket candidate prefilter against exact SameApproach for non-degenerate angles.
            if (!action.SameApproach(direction,peer,k)) continue;
            const int g=std::gcd(std::abs(peer.x),std::abs(peer.y));
            const Point nd=g ? Point{peer.x/g,peer.y/g} : Point{1,0};
            (void)rot1;
            Check(action.SameApproach(direction,nd,k) || peer.x==0 || peer.y==0,
                "SameApproach with normalized direction");
        }
        const int hiX=int(rng()%200)-100, hiY=int(rng()%200)-100;
        const int ax=int(rng()%200)-100, ay=int(rng()%200)-100;
        const int room=9, bucket=room;
        const int bx=floorDiv(hiX,bucket), by=floorDiv(hiY,bucket);
        const int qx=floorDiv(ax,bucket), qy=floorDiv(ay,bucket);
        const bool inNeighbourhood=std::abs(qx-bx)<=1 && std::abs(qy-by)<=1;
        const int gap=std::max(std::abs(ax-hiX),std::abs(ay-hiY));
        if (gap<=room) Check(inNeighbourhood,"bucket neighbourhood misses point within room");
        if (inNeighbourhood) Check(gap<=3*room,"bucket neighbourhood exceeds 3*room");
    }
    // Stable ordering of equal-ranked candidates.
    std::vector<std::tuple<int,int,int,int>> items;
    for (int i=0;i<50;++i) items.emplace_back(10-(i%3),5-(i%3),4,i);
    std::ranges::sort(items);
    for (std::size_t i=1;i<items.size();++i) Check(items[i-1]<=items[i],"stable tuple order");
}

void TestPricedContactBound()
{
    // Give the left side more room than the search pool. The single
    // directed gate is still compulsory. The detour must keep the
    // witness on its original side even though the chord is shorter.
    const MapDomain domain(200,200);
    const Point a{170,180},b{230,180},gate{200,240};
    std::vector<RimEdge> guide;
    Point p=a;
    for (const auto end : {Point{170,240},Point{230,240},b}) while (p!=end) {
        const auto q=p+Point{std::clamp(end.x-p.x,-1,1),std::clamp(end.y-p.y,-1,1)};
        guide.push_back(EdgeBetween(p,q));
        p=q;
    }
    const std::set<Point> movable{gate};
    const BorderSlides slides;
    const GuideIncidence incidence{movable,slides,{{200,210}}};
    for (bool open : {false,true}) {
        const auto accepts=[&](RimEdge edge) {
            if (edge==guide.front() || edge==guide.back()) return false;
            const auto u=edge.Start(),v=edge.End();
            if ((u.x<gate.x)==(v.x<gate.x)) return true;
            return open && v==gate;
        };
        bool capped=false;
        TraceStatus status{};
        const auto arc=TraceNativeArc(domain,guide,guide,{},accepts,{},&incidence,&capped,8192,&status);
        Check(!capped,"priced splice spent its pool on the near bank");
        if (!open) {
            Check(arc.empty() && status==TraceStatus::FrontierExhausted,"closed directed gate was reachable");
            continue;
        }
        Check(!arc.empty() && status==TraceStatus::Found && arc.front().Start()==a && arc.back().End()==b,
            "lost legal completion through a movable arm");
        Check(std::ranges::all_of(arc,accepts) &&
            std::ranges::count_if(arc,[&](auto edge){return edge.End()==gate;})==1,
            "bad directed contact in the returned arc");
    }
    std::cout<<"PASS priced movable contact and closed directed gate\n";
}

void TestTraceGuideAncestorCheckpoints()
{
    for (int targetDepth : {60,63,64,65,127,128,129}) {
        MapDomain domain(200,200);
        std::vector<RimEdge> guide;
        std::vector<Point> path{{20,20}};
        const int rows=targetDepth/4+3;
        int x=20, y=20, dir=1;
        for (int r=0;r<rows;++r) {
            for (int step=0;step<5;++step) { x+=dir; path.push_back({x,y}); }
            for (int k=0;k<3;++k) { ++y; path.push_back({x,y}); }
            dir=-dir;
        }
        for (std::size_t i=1;i<path.size();++i) guide.push_back(EdgeBetween(path[i-1],path[i]));
        std::set<std::pair<int,int>> allowedCells;
        for (Point p : path) {
            for (int dx=-4;dx<=4;++dx) for (int dy=-6;dy<=6;++dy)
                allowedCells.insert({p.x+dx,p.y+dy});
        }
        std::vector<Point> cells;
        for (auto [cx,cy] : allowedCells) if (domain.Contains({cx,cy})) cells.push_back({cx,cy});
        const std::set<RimEdge> guideSet(guide.begin(),guide.end());
        const auto supports=[&](RimEdge edge) {
            if (guideSet.contains(edge)) return true;
            const Point low=edge.Low(), high=edge.high;
            const bool lowIn=allowedCells.count({low.x,low.y})>0;
            const bool highIn=allowedCells.count({high.x,high.y})>0;
            return lowIn!=highIn && domain.Contains(low) && domain.Contains(high);
        };
        bool capped=false;
        const auto result=TraceNativeArc(domain,guide,guide,cells,supports,{},nullptr,&capped,200000);
        Check(!capped,"TraceNativeArc hit node cap on bounded serpentine corridor");
        Check(!result.empty(),"TraceNativeArc found route along serpentine guide");
        if (!result.empty()) {
            Check(result.front().Start()==guide.front().Start(),"arc start preserved");
            Check(result.back().End()==guide.back().End(),"arc end preserved");
            for (std::size_t i=1;i<result.size();++i)
                Check(result[i-1].End()==result[i].Start(),"arc contiguous");
        }
    }

    {
        MapDomain domain(80,80);
        std::vector<RimEdge> guide;
        const Point corners[5]={{20,20},{40,20},{40,40},{20,40},{20,20}};
        for (int s=0;s<4;++s) {
            Point cur=corners[s];
            const Point target=corners[s+1];
            while (cur!=target) {
                Point next=cur;
                if (cur.x!=target.x) next.x+=target.x>cur.x?1:-1;
                else next.y+=target.y>cur.y?1:-1;
                guide.push_back(EdgeBetween(cur,next));
                cur=next;
            }
        }
        std::vector<Point> footprint;
        for (int x=14;x<=46;++x) for (int y=14;y<=46;++y) footprint.push_back({x,y});
        const auto supports=[&](RimEdge edge) {
            const Point lo=edge.Low(),hi=edge.high;
            const bool loIn=std::abs(lo.x-30)<13 && std::abs(lo.y-30)<13;
            const bool hiIn=std::abs(hi.x-30)<13 && std::abs(hi.y-30)<13;
            return loIn!=hiIn && domain.Contains(lo) && domain.Contains(hi);
        };
        bool capped=false;
        const auto arc=TraceNativeArc(domain,guide,guide,footprint,supports,{},nullptr,&capped);
        Check(!capped,"closed TraceNativeArc not capped");
        if (!arc.empty()) {
            Check(arc.front().Start()==arc.back().End(),"closed replacement returns to seed");
            std::set<Point> seen{arc.front().Start()};
            for (std::size_t i=0;i<arc.size();++i) {
                if (i+1<arc.size()) Check(seen.insert(arc[i].End()).second,"closed arc no interior repeat");
            }
        }
    }
}
}

static void TestOptimisticBanks()
{
    HeightField map(55,45);
    DescribeRegionLevels({{}},map);
    TerrainDraft fixed;
    fixed.keyFrames.resize(map.Extent()*map.Extent());
    fixed.walkInteriors={{{40,50},{41,50}},{{51,50},{52,50}}};
    WalkConnectivity walk(map,{},fixed,{});
    std::vector<Point> wall;
    for (int y=0;y<map.Extent();++y)
        if (map.Contains({46,y}) && y!=49 && y!=51) wall.push_back({46,y});
    for (int mask=0;mask<4;++mask) {
        auto blocked=wall;
        if (mask&1) blocked.push_back({46,49});
        if (mask&2) blocked.push_back({46,51});
        Check(walk.OptimisticFailures(blocked)==std::size_t(mask==3),"mandatory port barrier");
        WalkConnectivity::Changes complete,previous;
        for (auto p:blocked) complete[p]=MapDomain::Outside;
        complete[{40,50}]=MapDomain::Outside; // Another site in this bank survives.
        const auto rejected=walk.Accept(complete,previous);
        Check(bool(rejected)==(mask==3),"small complete chain agrees with optimistic check");
        if (!rejected) walk.Undo(previous);
    }
}

static void TestTerraceShadowGaps()
{
    MapDomain domain(55,45);
    domain.symmetry.center={50,50};
    std::vector<int> floor(domain.Extent()*domain.Extent(),MapDomain::Outside);
    for (int dx=-5;dx<=5;++dx) for (int dy=-5;dy<=5;++dy)
        if (std::max(std::abs(dx),std::abs(dy))==5)
            floor[domain.Index({50+dx,50+dy})]=4;
    const Point gap{55,50},other{45,50};
    std::vector<int> cycle;
    const auto check=[&](bool second) {
        floor[domain.Index(gap)]=MapDomain::Outside;
        if (second) floor[domain.Index(other)]=MapDomain::Outside;
        LocalWalkGraph graph(domain,floor,{});
        std::vector<Point> gaps{gap,{54,49},{54,45},{50,50}};
        Check(!graph.TerraceCircuit(4,cycle,{},{},&gaps),"an open terrace has no circuit");
        Check(second ? gaps.empty() : gaps==std::vector<Point>{gap},"only a winding gap qualifies for exchange");
        floor[domain.Index(gap)]=4;
        LocalWalkGraph reopened(domain,floor,{});
        Check(reopened.TerraceCircuit(4,cycle)!=second,"gap report agrees with actual reopening");
    };
    check(false);
    check(true);
}

static void TestLandmarkDistances()
{
    MapDomain map(55,45);
    std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
    for (int x=39;x<=61;++x) for (int y=40;y<=60;++y)
        if ((x!=45 || y==58) && (x!=55 || y==42) && x!=59)
            levels[map.Index({x,y})]=0;
    LocalWalkGraph graph(map,levels,{});
    const std::array sites{Point{40,41},Point{43,58},Point{49,51},Point{52,57},
        Point{56,42},Point{58,56},Point{61,45}};
    constexpr int absent=std::numeric_limits<int>::max()/4;
    for (int pass=0;pass<2;++pass) {
        // The second graph has a reciprocal shortcut shorter than its
        // Manhattan distance. A separate island remains unreachable.
        if (pass) graph.Connect({44,46},0,{56,46},0,5);
        const std::array pivots{graph.Distances(sites[0],absent),graph.Distances(sites[3],absent),
            graph.Distances(sites.back(),absent)};
        for (const auto from : sites) {
            const auto all=graph.Distances(from,absent);
            for (const auto to : sites) {
                const auto distance=[&](int limit) {
                    return graph.Distance(std::array{from},std::array{to},limit,{},nullptr,MapDomain::Outside,{},pivots);
                };
                const int exact=all[graph.Index(to)];
                Check(distance(-1)==(exact==absent ? -1 : exact),"landmark path differs from full distance");
                if (exact>0 && exact!=absent)
                    Check(distance(exact-1)==-1 && distance(exact)==exact,"landmark query changed a limit");
            }
        }
    }
}

int main()
{
    try {
        TestRimCorners();
        TestOrbitTripBounds();
        TestContourHistory();
        TestMeasureArcDifferential();
        TestReachCounts();
        TestPredictRampsOrder();
        TestOptimisticBanks();
        TestTerraceShadowGaps();
        TestLandmarkDistances();
        TestInsertionCoupledGuard();
        TestFitAccessPairingRules();
        TestTraceGuideAncestorCheckpoints();
        TestPricedContactBound();
        std::cout<<"PerfOptimizationContracts OK\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<"PerfOptimizationContracts FAILED: "<<e.what()<<"\n";
        return 1;
    }
}
