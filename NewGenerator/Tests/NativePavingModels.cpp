// The production paving entry has internal linkage. Keep the test in a
// separate executable, without a second native search or a public bypass.
#include "../ContourSolver.cpp"
#include <iostream>
#include <sstream>

namespace NewGenerator::Models
{
struct Instance {
    HeightField domain{36,36};
    TerrainDraft fixed;
    std::vector<Contour> curves,reference;
    std::vector<CurveConnection> sockets;
    std::vector<BoundaryPlacement> witness;
    bool sealed=false;
    unsigned seed=0;

    void Lock(Point p,bool socket=false) {
        if (!domain.Contains(p)) throw std::runtime_error("lock outside map");
        const auto i=domain.Index(p);
        if (socket && fixed.keyFrames[i]) throw std::runtime_error("overlapping sockets");
        fixed.keyFrames[i]=true;
        fixed.boundaryFrames[i]=socket;
    }

    std::vector<Point> barriers;
    void Passage(Point center,int side,int width,int clearance,bool high) {
        const auto normal=Direction[side],along=Direction[(side+1)%4];
        const auto pos=[&](int x,int y) {
            return center+Point{x*along.x-y*normal.x,x*along.y-y*normal.y};
        };
        // One ordinary, directed plateau border continues to both sides
        // of the local exercise. The input carries no walk route.
        const int reach=34;
        std::vector<RimEdge> rim;
        Point v=RimEdge{pos(-reach,0),side}.Start();
        for (int k=0;k<4;++k) {
            const int d=(side+k)%4;
            for (int j=0;j<(k%2 ? reach : 2*reach);++j) {
                rim.push_back({v-RimEdge{{},d}.Start(),d});
                v=rim.back().End();
            }
        }
        if (v!=rim.front().Start()) throw std::logic_error("broken plateau");
        DescribeRegionLevels({{},RegionGuide{0,4,{Contour(0,true,rim)}}},domain);
        if (domain.Level(pos(0,-1))!=0 || domain.Level(center)!=4) throw std::logic_error("reversed shelf");
        for (int x=-width/2;x<=width/2;++x) {
            for (int y=clearance;;++y) {
                const auto p=pos(x,high ? y : -1-y);
                if (!domain.Contains(p)) break;
                Lock(p);
                barriers.push_back(p);
            }
        }
        for (int x:{-5,5}) fixed.walkInteriors.push_back({pos(x,high ? 3 : -4),pos(x,high ? 2 : -3)});
    }

    void InitializeWalk(WalkConnectivity& check) const {
        if (barriers.empty()) return;
        if (!check.Active()) throw std::logic_error("missing passage");
        WalkConnectivity::Changes before,wall;
        for (auto p:barriers) wall.emplace(p,MapDomain::Outside);
        if (check.Accept(wall,before)) throw std::logic_error("unreachable before paving");
        const auto checks=check.Inspect();
        if (checks.empty() || !std::ranges::all_of(checks,&WalkConnectivity::StateRow::reachable))
            throw std::logic_error("missing initial connection");
    }

    std::string VerifyWalk(const CliffRules& rules,std::span<const Contour> actual,
        std::span<const BoundaryPlacement> pieces) const {
        if (barriers.empty()) return {};
        const CurveRegionValues wet;
        WalkConnectivity check(domain,wet,fixed,{},{},&rules);
        InitializeWalk(check);
        WalkConnectivity::Changes changes,before;
        for (std::size_t i=0;i<actual.size();++i) {
            for (const auto& [p,side]:SweptArcSides(curves[i].Edges(),actual[i].Edges()))
                check.AddArcChange(changes,p,ProfileFor(curves[i]).SurfaceForSide(curves[i],side),i,side);
        }
        for (const auto& piece:pieces) for (const auto& frame:rules.Shape(piece.shape).frames)
            changes[piece.origin+frame.offset]=WalkConnectivity::FrameContact(frame,piece.datum);
        if (check.Accept(changes,before) || !std::ranges::all_of(check.Inspect(),&WalkConnectivity::StateRow::reachable))
            return "closed passage";
        return {};
    }

    void Read(std::istream& in,const CliffRules& rules) {
        DescribeRegionLevels({{}},domain);
        const auto n=domain.Extent()*domain.Extent();
        fixed.cells.resize(n);
        fixed.clearLandings.resize(n);
        fixed.keyFrames.resize(n);
        fixed.walkableFrames.resize(n);
        fixed.supportsShoreApron.resize(n);
        fixed.boundaryFrames.resize(n);
        std::size_t count,blocks;
        if (!(in>>seed>>sealed>>count>>blocks) || !count || count>9 || blocks>n)
            throw std::runtime_error("invalid model header");
        for (std::size_t i=0; i<count; ++i) {
            int family,datum,water;
            Point v;
            std::string path;
            std::size_t pieces;
            if (!(in>>family>>datum>>water>>v.x>>v.y>>path>>pieces)
                || family<0 || family>2 || datum<0 || water<0 || (family==0)!=(water==0))
                throw std::runtime_error("invalid family or sockets");
            const auto split=path.find('/');
            const auto aim=split==std::string::npos ? std::string{} : path.substr(split+1);
            if (split!=std::string::npos) path.resize(split);
            if (path.empty() || path.size()>100 || aim.size()>100 || pieces>100 || !pieces) throw std::runtime_error("invalid arm");
            const bool ring=path.starts_with('*');
            if (ring) path.erase(path.begin());
            std::vector<RimEdge> edges;
            std::set<Point> vertices;
            for (char c : path) {
                const int d=c-'0';
                if (d<0 || d>3) throw std::runtime_error("direction");
                auto e=RimEdge{v-RimEdge{{},d}.Start(),d};
                if (!e.InMap(domain) || !vertices.insert(e.Start()).second) throw std::runtime_error("invalid guide");
                edges.push_back(e);
                v=e.End();
            }
            if (edges.empty() || (v==edges.front().Start())!=ring || (!ring && vertices.contains(v)))
                throw std::runtime_error("wrong closure");
            curves.emplace_back(datum,ring,edges,water,family==1 ? 0 : 4);
            auto trace=edges;
            if (!aim.empty()) {
                Point a=edges.front().Start();
                trace.clear();
                for (char c : aim) {
                    const int d=c-'0';
                    if (d<0 || d>3) throw std::runtime_error("bad certificate");
                    trace.push_back({a-RimEdge{{},d}.Start(),d});
                    a=trace.back().End();
                }
                if (a!=v) throw std::runtime_error("wrong target in certificate");
            }
            reference.emplace_back(datum,ring,trace,water,family==1 ? 0 : 4);
            if (!ring) for (bool start : {true,false}) {
                const auto mate=Across(PortAtEdge(start ? edges.front() : edges.back(),start));
                Lock(mate.cell,true);
                const int at=start ? 0 : static_cast<int>(edges.size())-1;
                CurveConnection joint{i,datum,{at,at},{mate,mate}};
                joint.end=start ? CurveConnection::End::Start : CurveConnection::End::Finish;
                sockets.push_back(joint);
            }
            for (std::size_t j=0;j<pieces;++j) {
                Point p;
                int entry;
                std::size_t shape;
                if (!(in>>shape>>entry>>p.x>>p.y) || shape>=rules.ShapeCount() || entry<0 || entry>1)
                    throw std::runtime_error("invalid piece");
                witness.push_back({p,shape,i,datum,rules.Shape(shape).tileVariants.at(0),entry});
            }
        }
        for (std::size_t j=0;j<blocks;++j) {
            Point p;
            if (!(in>>p.x>>p.y)) throw std::runtime_error("invalid barrier");
            Lock(p);
        }
        std::size_t marks=0;
        if (!(in>>marks) || marks>n) throw std::runtime_error("invalid landmarks");
        for (std::size_t j=0;j<marks;++j) {
            Point p;
            if (!(in>>p.x>>p.y) || !domain.Contains(p)) throw std::runtime_error("invalid landmark");
            fixed.faceWitnesses.push_back(p);
        }
        std::string mode;
        if (in>>mode) {
            Point center;
            int normal,width,clearance,high;
            if (mode!="passage" || !(in>>center.x>>center.y>>normal>>width>>clearance>>high)
                || normal<0 || normal>3 || !domain.Contains(center) || width<1 || width>9 || width%2==0
                || clearance<1 || clearance>10 || (high!=0 && high!=1) || in>>mode)
                throw std::runtime_error("invalid passage");
            Passage(center,normal,width,clearance,high!=0);
        }
    }
};

// Reconstruct contacts from the physical subcells. The certificate is
// checked without running selection, looking at costs or using its queue.
std::string Verify(const Instance& test,const CliffRules& rules,std::span<const BoundaryPlacement> pieces,
    const std::vector<Contour>* returned=nullptr)
{
    const auto& map=test.domain;
    auto actual=returned ? *returned : test.curves;
    std::vector<std::vector<BoundaryPlacement>> groups(actual.size());
    std::map<Point,BoundaryFrameClaim> visible;
    for (const auto& p:pieces) {
        const auto& profile=ProfileFor(actual.at(p.contour));
        const auto& shape=rules.Shape(p.shape);
        if (p.datum!=actual[p.contour].low || shape.family!=profile.family || shape.anchorPreference)
            return "material";
        groups[p.contour].push_back(p);
        for (const auto& f:shape.frames) {
            const auto pt=p.origin+f.offset;
            if (!map.Contains(pt)) return "outside";
            if (test.fixed.keyFrames[map.Index(pt)]) return "lock";
            if (!visible.emplace(pt,BoundaryFrameClaim{&f,p.contour,profile.FrameSide(f),&shape,&actual[p.contour]}).second)
                return "overlap";
        }
    }
    std::vector<BoundaryFrames> views(groups.size());
    for (std::size_t i=0;i<groups.size();++i) {
        const auto& run=groups[i];
        if (run.empty()) return "missing";
        if (!NativeBoundaryRunFits(rules,actual[i],run)) return "run";
        if (!NativeBoundaryMacroFits(rules,run)) return "macro";
        const auto& arc=test.curves[i].Edges();
        const auto& opening=run.front();
        auto next=actual[i].closed ? At(rules.Shape(opening.shape).ports[opening.entry],opening.origin)
            : PortAtEdge(arc.front(),true);
        auto& frames=views[i];
        frames.terminals={next,actual[i].closed ? Across(next) : PortAtEdge(arc.back(),false)};
        for (const auto& p:run) {
            const auto& shape=rules.Shape(p.shape);
            if (At(shape.ports[p.entry],p.origin)!=next) return "unjoined";
            next=Across(At(shape.ports[1-p.entry],p.origin));
            for (const auto& f:shape.frames) {
                const auto pt=p.origin+f.offset;
                frames.cells.emplace(pt,visible.at(pt));
                frames.pathOrder.push_back(pt);
            }
        }
        if (Across(next)!=frames.terminals[1]) return "wrong end";
    }
    for (std::size_t i=0;i<groups.size();++i) {
        const auto& arc=test.curves[i].Edges();
        const auto remaining=[&](Point p) {
            const auto at=visible.find(p);
            return at!=visible.end() && at->second.contour!=i ? at->second : BoundaryFrameClaim{};
        };
        for (const auto& p:groups[i]) {
            const auto contact=AttachNativeFrame(map,rules,test.fixed,ProfileFor(actual[i]),
                rules.Shape(p.shape),p.origin,p.datum,remaining);
            if (contact.conflict) return contact.dryContacts.empty() ? "unusable apron" : "missing dry setback";
        }
        std::string why;
        const auto& fitted=actual[i].Edges();
        RetainedArc retained;
        if (actual[i].closed) retained.closingArea=TwiceDirectedArea(arc);
        const auto& goal=returned ? fitted : test.reference[i].Edges();
        auto projected=ProjectNativeArc(map,test.fixed,actual,i,fitted,goal,views[i],remaining,retained,&why);
        if (!projected) return why;
        const auto& edges=returned ? returned->at(i).Edges() : projected->edges;
        if (edges.empty()) return "empty result";
        if (returned && edges!=projected->edges) {
            if (!actual[i].closed || edges.size()!=projected->edges.size()) return "different trace";
            const auto start=std::ranges::find(projected->edges,edges.front());
            if (start==projected->edges.end()) return "different seam";
            std::rotate(projected->edges.begin(),start,projected->edges.end());
            if (edges!=projected->edges) return "different ring";
        }
        if (actual[i].closed) {
            if (edges.front().Start()!=edges.back().End() ||
                TwiceDirectedArea(arc)*TwiceDirectedArea(edges)<=0) return "changed closure";
        } else if (edges.front()!=arc.front() || edges.back()!=arc.back()) return "changed terminal";
        if (!actual[i].closed && !PreservesFacePoints(arc,edges,edges.front().Start(),edges.back().End(),test.fixed.faceWitnesses))
            return "changed face";
        for (auto p:test.fixed.faceWitnesses)
            if (ArcWinding(arc,p)!=ArcWinding(edges,p)) return "changed winding";
        const auto sweep=SweptArcSides(map,arc,edges,{});
        if (!sweep) return "invalid sweep";
        for (const auto& [cell,side]:*sweep) if (test.fixed.keyFrames[map.Index(cell)]) return "swept lock";
        actual[i]=Contour(actual[i].low,actual[i].closed,edges,actual[i].waterRegion,actual[i].heightStep);
    }
    std::set<Point> seen;
    for (const auto& line:actual) {
        auto v=line.Edges().front().Start();
        for (auto e:line.Edges()) {
            if (e.Start()!=v || !seen.insert(v).second) return "crossing";
            v=e.End();
        }
        if (!line.closed && !seen.insert(v).second) return "crossing";
    }
    return test.VerifyWalk(rules,actual,pieces);
}

int ShapeGuides(Instance& model,std::vector<Contour>& contours,std::vector<CurveConnection>& keys)
{
    // A raw guide with a long straight is not yet a paving input.
    // Run the normal guide stage before the single placement call.
    // Keep the original endpoint cells and the unedited input for
    // the independent sweep check.
    int shaped=0;
    for (std::size_t i=0;i<contours.size();++i) {
        auto& line=contours[i];
        if (MeasureMacroReaches(line).empty()) continue;
        auto locks=model.fixed.keyFrames;
        const auto a=line.Edges().front(),b=line.Edges().back();
        for (auto p:{a.high,a.Low(),b.high,b.Low()})
            locks[model.domain.Index(p)]=true;
        if (line.closed || contours.size()!=1 || line.low!=0)
            throw std::logic_error("long guide needs a region envelope");
        // The open vector fixtures go around a right angle. Complete
        // the remote two sides to give the normal guide editor real
        // region queries, independent of the placements in the proof.
        auto rim=line.Edges();
        auto v=b.End();
        const auto toStart=a.Start()-v;
        for (const int d : {a.outward^2,b.outward^2}) {
            const auto t=Direction[(d+1)%4];
            for (int k=toStart.x*t.x+toStart.y*t.y;k>0;--k) {
                rim.push_back({v-RimEdge{{},d}.Start(),d});
                v=rim.back().End();
            }
        }
        if (v!=a.Start()) throw std::logic_error("incomplete envelope");
        std::vector<Contour> ring{Contour(0,true,std::move(rim))};
        DescribeRegionLevels({{},RegionGuide{0,line.heightStep,ring}},model.domain);
        const std::array<CurveRegionSource,1> land{{{0,ring}}};
        CurveRegionValues water(model.domain.Extent(),land,static_cast<int>(line.waterRegion));
        ContourEditor(model.domain,line,locks,&water).ShapeMacroGuide(model.seed);
        if (line.Edges().front()!=a || line.Edges().back()!=b)
            throw std::logic_error("guide changed terminal");
        if (line.Edges()==model.curves[i].Edges()) continue;
        ++shaped;
        const int end=static_cast<int>(line.Edges().size())-1;
        for (auto& key:keys) if (key.contour==i && key.end==CurveConnection::End::Finish)
            key.cut={end,end};
    }
    return shaped;
}

void Run(Instance& model,const CliffRules& rules,const std::filesystem::path& logs)
{
    const auto proof=Verify(model,rules,model.witness);
    if (!proof.empty()) { std::cout<<"invalid\t0\t0\t0\t0\t0\t-\t"<<proof<<"\t"; return; }
    auto keys=model.sockets;
    auto contours=model.curves;
    auto fixed=model.fixed;
    const int shaped=ShapeGuides(model,contours,keys);
    if (model.sealed) {
        // Both cells incident on the required first seam are occupied.
        // No material can cover that edge. The rest of the same positive
        // exercise stays free, including the other endpoint.
        const auto e=contours.front().Edges().front();
        for (auto p:{e.high,e.Low()}) fixed.keyFrames[model.domain.Index(p)]=true;
    }
    const CurveRegionValues wet;
    WalkConnectivity walk(model.domain,wet,fixed,{},{},&rules);
    model.InitializeWalk(walk);
    std::vector<CurveWave> waves(contours.size(),CurveWave{0});
    std::vector<BoundaryFill> fills(contours.size());
    std::vector<std::pair<std::size_t,Point>> joins,arcs,corners;
    std::vector<LocalWindowExchange> edits;
    std::vector<BoundaryPlacement> solution;
    std::ostringstream times;
    const auto start=std::chrono::steady_clock::now();
    std::string status,why;
    try {
        solution=SolveNativeBoundaries(model.domain,contours,rules,keys,fixed,waves,fills,model.seed,
            fixed.keyFrames,joins,arcs,corners,walk,edits,&times,nullptr,0,nullptr,nullptr,nullptr,logs);
        status=model.sealed ? "false_open" : "solved";
    } catch (const ContourSolveFailure& failure) {
        status=model.sealed ? "blocked" : "miss";
        why=failure.what();
        solution=failure.settled;
    }
    const auto us=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-start);
    if (status=="solved") {
        why=Verify(model,rules,solution,&contours);
        if (!model.barriers.empty() && !std::ranges::all_of(walk.Inspect(),&WalkConnectivity::StateRow::reachable))
            why="lost final passage";
        if (!why.empty()) status="bad_output";
    }
    std::string order;
    std::istringstream timings(times.str());
    int a,b;
    std::string stage;
    double ms;
    while (timings>>a>>b>>stage>>ms) order+=std::to_string(b);
    std::cout<<status<<'\t'<<us.count()<<'\t'<<shaped<<'\t'<<solution.size()<<'\t'<<edits.size()<<'\t'
        <<std::ranges::count(edits,true,&LocalWindowExchange::committed)<<'\t'<<order<<'\t'<<why<<'\t';
    for (const auto& p:solution) std::cout<<p.contour<<','<<p.shape<<','<<p.entry<<','<<p.origin.x<<','<<p.origin.y<<' ';
}
}

int wmain(int argc,wchar_t** argv)
try {
    using namespace NewGenerator;
    if (argc<4 || argc>5) throw std::runtime_error("usage: models ini tiles data [diagnostics]");
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    if (std::wstring_view(argv[3])==L"--catalog") {
        for (std::size_t i=0;i<rules.ShapeCount();++i) {
            const auto& shape=rules.Shape(i);
            if (CliffRules::Material(shape.family) || shape.anchorPreference) continue;
            std::cout<<int(shape.family)<<" "<<i;
            for (auto p:shape.ports)
                std::cout<<" "<<p.cell.x<<","<<p.cell.y<<","<<p.facing<<","<<CliffOutward(p);
            std::cout<<" f";
            for (const auto& f:shape.frames) std::cout<<" "<<f.offset.x<<","<<f.offset.y;
            std::cout<<"\n";
        }
        return 0;
    }
    const auto dir=argc>4 ? std::filesystem::path(argv[4]) : std::filesystem::path{};
    const auto file=dir/"native-selection-diagnostics.tsv";
    std::ifstream in(argv[3]);
    if (!in) throw std::runtime_error("missing corpus");
    std::cout<<"case\tstatus\tus\tshaped\tpieces\tedits\tcommitted\torder\treason\tsolution\tlog_end\n";
    std::string line;
    while (std::getline(in,line)) {
        if (line.empty()) continue;
        std::istringstream row(line);
        std::string key;
        row>>key;
        Models::Instance model;
        model.Read(row,rules);
        std::cout<<key<<'\t';
        Models::Run(model,rules,dir);
        std::cout<<'\t'<<(dir.empty() || !std::filesystem::exists(file) ? 0 : std::filesystem::file_size(file))<<std::endl;
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<std::endl;
    return 1;
}
