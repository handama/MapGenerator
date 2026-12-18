#include "GroundBridge.h"

#include <stdexcept>
#include <iostream>
#include <sstream>

using namespace NewGenerator;

int main()
{
    using Status=LocalWalkGraph::Status;
    using Trip=LocalWalkGraph::Trip;
    constexpr Trip crossing{Status::Reached,13};
    static_assert(!BridgeBenefit({Status::Reached,27},crossing));
    static_assert( BridgeBenefit({Status::Reached,28},crossing));
    static_assert( BridgeBenefit({Status::Reached,29},crossing));
    static_assert(!BridgeBenefit({Status::Blocked,-1},crossing));
    static_assert(!BridgeBenefit({Status::Limited,-1},crossing));
    static_assert(!BridgeBenefit({Status::Disconnected,-1},{Status::Blocked,-1}));

    static_assert(!BridgeBenefit({Status::Reached,32},crossing,false));
    static_assert( BridgeBenefit({Status::Reached,33},crossing,false));
    static_assert( BridgeBenefit({Status::Reached,34},crossing,false));
    static_assert(!BridgeBenefit({Status::Limited,-1},crossing,false));
    static_assert(!BridgeBenefit({Status::Blocked,-1},crossing,false));
    static_assert(!BridgeBenefit({Status::Reached,42},crossing,false,true));
    static_assert( BridgeBenefit({Status::Reached,43},crossing,false,true));
    static_assert( BridgeBenefit({Status::Reached,44},crossing,false,true));
    static_assert(!BridgeBenefit({Status::Blocked,-1},crossing,false,true));
    static_assert(!BridgeBenefit({Status::Limited,-1},crossing,false,true));
    static_assert( BridgeBenefit({Status::Disconnected,-1},crossing,false,true));
    const MapDomain map(84,84);
    const BridgeSpan deck{{77,78},{88,78},0};
    const auto first=deck.At(-1),last=deck.At(deck.Length()+1);
    const auto require=[](bool ok) { if (!ok) throw std::runtime_error("travel classification"); };
    for (const int away : {7,8,9,10,11,14,15,16,0}) {
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int row=0; row<=away; ++row)
            for (const auto at : {first,last}) levels[map.Index(at+Point{0,row})]=0;
        if (away) for (int i=0; i<=deck.Length(); ++i) levels[map.Index(deck.At(i,away))]=0;
        LocalWalkGraph graph(map,levels,{});
        const auto before=graph.Measure(first,last);
        if (away) {
            require(before.length==13+2*away);
            const auto limited=graph.Measure(first,last,before.length-1);
            require(limited.status==Status::Limited && !BridgeBenefit(limited,crossing));
        } else require(before.status==Status::Disconnected);
        deck.Attach(graph);
        const auto after=graph.Measure(first,last);
        require(after.length==13 && BridgeBenefit(before,after)==(away!=7));
        require(BridgeBenefit(before,after,false)==(away==0 || away>=10));
        graph.SetLevel(first,MapDomain::Outside);
        const auto blocked=graph.Measure(first,last);
        require(blocked.status==Status::Blocked && !BridgeBenefit(blocked,after));
        for (const auto neighbor : {deck.At(3,-2),deck.At(4,2)}) {
            graph.SetLevel(neighbor,0);
            require(graph.Measure(neighbor,deck.At(4)).status==Status::Disconnected);
        }
    }
    // A single change to the far bank shortens the detour by two steps.
    // Both diagrams use the exact same crossing and physical terminals.
    for (const bool paved : {true,false}) {
        auto span=deck;
        span.paved=paved;
        PathBridges plan;
        plan.spans.push_back({span,{}, {},0,!paved});
        const PathGraph paths;
        const int away=paved ? 8 : 10;
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int row=0; row<=away; ++row)
            for (const auto at : {first,last}) levels[map.Index(at+Point{0,row})]=0;
        const auto open=[&](int row) {
            for (int i=0; i<=deck.Length(); ++i) levels[map.Index(deck.At(i,row))]=0;
            return LocalWalkGraph(map,levels,{});
        };
        auto original=open(away);
        plan.CheckTravel(paths,original,TravelStage::Planning,{});
        auto shifted=open(away-1);
        require(shifted.Measure(first,last).length==original.Measure(first,last).length-2);
        const auto rejected=[&](TravelStage stage,std::string_view reason) {
            try { plan.CheckTravel(paths,shifted,stage,{}); }
            catch (const std::runtime_error& e) { return std::string_view(e.what()).starts_with(reason); }
            return false;
        };
        require(rejected(TravelStage::Planning,"insufficient bridge saving"));
        plan.CheckTravel(paths,shifted,TravelStage::PlanningAdvisory,{});
        plan.CheckTravel(paths,shifted,TravelStage::AsBuilt,{});
        shifted.SetLevel(last,MapDomain::Outside);
        require(rejected(TravelStage::AsBuilt,"bridge transit failed"));
        require(rejected(TravelStage::PlanningAdvisory,"bridge transit failed"));
    }
    std::cout<<"PASS planned savings 16/20, observed 14/18, missing landing rejected\n";
    {
        // Two separate bypasses each cost twelve extra steps. Removing
        // only one span would measure 52, not the true baseline of 64.
        PathBridge a{{{67,78},{77,78},4,true,true},{},{},5};
        PathBridge b{{{89,78},{99,78},4,true,true},{},{},6};
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int x=64; x<=104; ++x)
            if (x<=66 || (x>=78 && x<=88) || x>=100) levels[map.Index({x,78})]=4;
        for (const auto& span : {a.span,b.span}) {
            for (int x=-1; x<=span.Length()+1; ++x) levels[map.Index(span.At(x,-6))]=4;
            for (int y=-6; y<=0; ++y) for (int x : {-1,span.Length()+1}) levels[map.Index(span.At(x,y))]=4;
        }
        const LocalWalkGraph graph(map,levels,{});
        const RouteTrip both{0,{Point{64,78},Point{104,78}},1,false},one{1,{Point{83,78},Point{64,78}},1,true};
        const std::array network={BridgeTravel{&a,{both,one}},BridgeTravel{&b,{{0,both.goals,2,false}}}};
        std::ostringstream log,gates;
        for (const auto& link : network) require(link.Check(graph,network,TravelStage::Planning,&log,{},&gates).empty());
        require(log.str()=="5,6\t64\t78\t104\t78\t64\t40\tshortened\n5\t83\t78\t64\t78\t31\t19\tshortened\n");
        require(gates.str()=="0\t5,6\t66\t78\t100\t78\t58\t34\t0\tshortened\n"
                             "1\t5\t78\t78\t66\t78\t24\t12\t0\tshortened\n");
        auto far=graph;
        far.SetLevel(both.goals.front(),MapDomain::Outside);
        for (const auto strict : {TravelStage::Planning,TravelStage::AsBuilt})
            require(network[0].Check(far,network,strict,nullptr,{}).starts_with("unreachable bridge route"));
        for (const auto advisory : {TravelStage::PlanningAdvisory,TravelStage::AsBuiltAdvisory}) {
            std::ostringstream evidence;
            require(network[0].Check(far,network,advisory,&evidence,{}).empty());
            require(evidence.str().find("unreachable")!=std::string::npos);
        }
        auto damaged=graph;
        damaged.SetLevel(b.span.At(-1),MapDomain::Outside);
        require(network[1].Check(damaged,network,TravelStage::Planning,nullptr,{}).starts_with("bridge transit failed"));
        require(network[1].Check(damaged,network,TravelStage::AsBuiltAdvisory,nullptr,{}).starts_with("bridge transit failed"));
        std::cout<<"PASS original routes: two spans 64/40, shared one 31/19, second landing blocked\n";
    }
    // The two mainland gates always have a shortest path round the other
    // corner. Only the optional vertical link changes island connectivity.
    // A 36 by 48 offset is exactly 60 despite the 84-step road.
    for (const bool island : {true,false}) for (const int dy : {47,48,49}) {
        const Point start{60,60},end{96,60+dy};
        PathBridge a{{{61,60},{71,60},4,true,true},{},{},5};
        PathBridge b{{{96,end.y-11},{96,end.y-1},4,true,true},{},{},6};
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int y=start.y; y<=end.y; ++y) {
            levels[map.Index({start.x,y})]=4;
            if (y<=end.y-12) levels[map.Index({end.x,y})]=4;
            if (!island) levels[map.Index({80,y})]=4;
        }
        for (int x=start.x; x<=end.x; ++x) {
            levels[map.Index({x,end.y})]=4;
            if (x>=72) levels[map.Index({x,start.y})]=4;
        }
        LocalWalkGraph graph(map,levels,{});
        const std::array<Point,2> goals{start,end};
        const std::array network={BridgeTravel{&b,{{0,goals,2,false}}},BridgeTravel{&a,{{0,goals,1,false}}}};
        std::ostringstream gates,remote,neighbors,advisory;
        for (const auto& link : network) {
            const auto issue=link.Check(graph,network,TravelStage::Planning,&remote,{},&gates);
            const auto neighbor=link.Check(graph,network,TravelStage::Planning,&neighbors,"4\t9\t");
            require(neighbor==issue);
            require(link.Check(graph,network,TravelStage::PlanningAdvisory,nullptr,{},&advisory).empty());
            if (link.crossing==&a && !island && dy<=48) require(issue.starts_with("insufficient bridge saving"));
            else require(issue.empty());
        }
        require(advisory.str()==gates.str());
        const auto length=std::to_string(dy+36);
        const auto lost=dy>48 ? "\t\t\tlong-relay" : length+"\t"+length+(island ? "\t1\tconnected" : "\t0\tinsufficient");
        require(gates.str()=="0\t5,6\t60\t60\t96\t"+std::to_string(end.y)+"\t"+lost+"\n");
        require(neighbors.str().starts_with("4\t9\t1,0\t60\t60\t96\t"));
        if (dy>48) require(remote.str().ends_with("\t\t"+length+"\treachable\n"));
        graph.SetLevel(b.span.At(-1),MapDomain::Outside);
        require(network[0].Check(graph,network,TravelStage::Planning,nullptr,{}).starts_with("bridge transit failed"));
        require(network[0].Check(graph,network,TravelStage::PlanningAdvisory,nullptr,{}).starts_with("bridge transit failed"));
    }
    std::cout<<"PASS equal-distance groups: island counted once, mainland tie rejected, strict 60, damaged long relay rejected\n";
    for (const bool alongX : {false,true}) {
        const BridgeSpan high{{77,78},alongX ? Point{88,78} : Point{77,89},4,true,true};
        const auto start=high.At(5,-7),end=high.At(5,7);
        std::vector<int> levels(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int lane=-7; lane<=7; ++lane) levels[map.Index(high.At(5,lane))]=0;
        for (int lane=-1; lane<=1; ++lane) for (int i : {-1,high.Length()+1})
            levels[map.Index(high.At(i,lane))]=high.level;
        LocalWalkGraph graph(map,levels,{});
        require(graph.Measure(start,end).length==14);
        const auto [without,with]=high.Measure(graph);
        require(without.status==Status::Disconnected && with.length==high.Length()+2);
        require(graph.Measure(start,end).length==14);
        for (int lane=-1; lane<=1; ++lane) {
            const auto a=high.At(-1,lane),b=high.At(high.Length()+1,lane);
            require(graph.Measure(a,b).length==high.Length()+2);
            require(graph.Measure(a,start).status==Status::Disconnected);
            require(graph.Measure(b,end).status==Status::Disconnected);
            require(graph.Measure(b,high.At(5,lane)).status==Status::Disconnected);
            require(graph.Measure(a,b,high.Length()+1).status==Status::Limited);
        }
        graph.SetLevel(high.At(-1),MapDomain::Outside);
        require(graph.Measure(high.At(-1),high.At(high.Length()+1)).status==Status::Blocked);
    }
    std::cout<<"PASS two axes, all three lanes, independent surface below the deck\n";
    std::cout<<"PASS savings 14/15/16 and optional 19/20/21, blocked, limited, disconnected, axis-only\n";
}
