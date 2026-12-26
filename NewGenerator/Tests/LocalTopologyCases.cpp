// Synthetic local inputs to the public production geometry and
// connectivity routines. No tile selection or whole-map retries.
#include "ApproachSupports.h"
#include "ContourSolver.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/WalkConnectivity.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using namespace NewGenerator;

namespace
{
struct Results {
    int open=0,blocked=0,falseOpen=0,falseBlock=0,invalid=0,looser=0;
    std::chrono::steady_clock::time_point start=std::chrono::steady_clock::now();
    void Compare(bool expected,bool actual,bool valid=true) {
        ++(expected ? open : blocked);
        falseOpen+=actual && !expected;
        falseBlock+=!actual && expected;
        invalid+=!valid;
    }
    bool Report(const char* name) const {
        const auto elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start);
        std::cout<<name<<'\t'<<open+blocked<<'\t'<<open<<'\t'<<blocked<<'\t'
            <<falseOpen<<'\t'<<falseBlock<<'\t'<<invalid<<'\t'<<looser<<'\t'<<elapsed.count()<<std::endl;
        return !falseOpen && !falseBlock && !invalid;
    }
};

// Compare retained-vertex separation with connected components on a
// padded square. The free border represents the unbounded exterior.
bool RetainedJoints()
{
    Results results;
    const MapDomain map(16,16);
    const Point center{16,16};
    const auto course=[](Point a,Point b) {
        std::vector<RimEdge> line;
        while (a!=b) {
            const int out=a.x<b.x ? 0 : a.x>b.x ? 2 : a.y<b.y ? 1 : 3;
            RimEdge edge{{},out};
            edge.high=a-edge.Start();
            line.push_back(edge);
            a=edge.End();
        }
        return line;
    };
    const auto site=[&](int i) {return center+Point{i%3-1,i/3-1};};
    for (int mask=0;mask<512;++mask) {
        RetainedArc fixed;
        for (int i=0;i<9;++i) if (mask&(1<<i)) fixed.vertices.insert(site(i));
        for (int a=0;a<9;++a) for (int b=0;b<9;++b) {
            std::array<int,25> component;
            const auto index=[](int i) {return 6+i%3+5*(i/3);};
            for (int i=0;i<25;++i) component[i]=i;
            for (int i=0;i<9;++i) if (i!=a && i!=b && (mask&(1<<i))) component[index(i)]=-1;
            const auto join=[&](int l,int r) {
                const auto from=component[l],to=component[r];
                if (from>=0 && to>=0) std::ranges::replace(component,from,to);
            };
            for (int i=0;i<25;++i) {
                if (i%5) join(i,i-1);
                if (i>=5) join(i,i-5);
            }
            results.Compare(component[index(a)]==component[index(b)],
                !fixed.Separates(map,course(site(a),site(b))));
        }
    }
    // A diamond of any radius is a separator exactly when every
    // vertex in this distance layer is held. A single gap suffices.
    const auto far=center+Point{6,0};
    for (int radius=1;radius<=3;++radius) {
        std::vector<Point> layer;
        for (int x=-radius;x<=radius;++x) {
            const int y=radius-std::abs(x);
            layer.push_back(center+Point{x,y});
            if (y) layer.push_back(center+Point{x,-y});
        }
        const auto all=(1u<<layer.size())-1;
        for (unsigned mask=0;mask<=all;++mask) {
            RetainedArc fixed;
            fixed.vertices={center,far};
            for (std::size_t i=0;i<layer.size();++i)
                if (mask&(1u<<i)) fixed.vertices.insert(layer[i]);
            results.Compare(mask!=all,!fixed.Separates(map,course(center,far)));
            results.Compare(mask!=all,!fixed.Separates(map,course(far,center)));
        }
    }
    // Neither a sliding perimeter socket nor a loop has two fixed
    // interior terminals, even when the drawn opening is surrounded.
    RetainedArc fixed;
    for (auto d : Direction) fixed.vertices.insert(center+d);
    const Point rim{map.AxisRange(center.y).first,center.y};
    results.Compare(true,!fixed.Separates(map,course(rim,center)));
    results.Compare(true,!fixed.Separates(map,course(center,rim)));
    const std::array<RimEdge,4> loop{{{center,0},{center,1},{center,2},{center,3}}};
    results.Compare(true,!fixed.Separates(map,loop));
    return results.Report("retained");
}

// All directed support patterns on a four-cell ring. Enumerate the
// clockwise sealed walks from every named cell, up to and including
// a full circuit. The opposite walks have the same sums with opposite
// sign. A fifth, isolated mark exercises disjoint components.
bool SealedFaces()
{
    Results results;
    const MapDomain map(16,16);
    const std::array<RimEdge,4> ring{{{{16,16},1},{{17,16},2},{{17,17},3},{{16,17},0}}};
    const auto opposite=[](RimEdge e) { return RimEdge{e.Low(),e.outward^2}; };
    for (int open=0; open<256; ++open) {
        const auto supports=[&](RimEdge e) {
            for (int i=0; i<4; ++i) {
                if (e==ring[i]) return bool(open&(1<<(2*i)));
                if (e==opposite(ring[i])) return bool(open&(2<<(2*i)));
            }
            return true;
        };
        for (auto weights : {std::array{1,0,0,0},std::array{1,0,-1,0},
            std::array{1,-1,1,-1},std::array{2,-1,0,1},std::array{0,0,0,0}}) {
            std::vector<RimEdge> guide{ring[1],opposite(ring[1])};
            for (int i=0; i<4; ++i) for (int j=0;j<std::abs(weights[i]);++j)
                guide.push_back(weights[i]<0 ? opposite(ring[i]) : ring[i]);
            for (int mask=0; mask<32; ++mask) {
                std::vector<Point> marks;
                for (int i=0; i<4; ++i) if ((mask>>i)&1) marks.push_back(ring[i].high);
                if (mask&16) marks.push_back({19,16});
                bool valid=true;
                if (marks.size()>1) for (int i=0; i<4; ++i) if ((mask>>i)&1) {
                    int sum=0;
                    for (int k=i; k<i+4; ++k) {
                        if (open&(3<<(2*(k%4)))) break;
                        sum+=weights[k%4];
                        if (sum && ((mask>>((k+1)%4))&1)) valid=false;
                    }
                }
                if (!marks.empty()) marks.push_back(marks.front());
                results.Compare(valid,!SealedFaceSeparation(map,guide,marks,supports));
            }
        }
    }
    return results.Report("sealed");
}

// Five arms can form a chain, a fork or a loop. A sixth arm has
// no common footprint and must never jump in front of this component.
// Check every assignment of one to three distinct remaining options.
bool Order()
{
    Results results;
    using List=std::vector<std::size_t>;
    for (int shape=0;shape<3;++shape) for (int rotate=0;rotate<5;++rotate)
        for (bool wall : {false,true}) for (bool reverse : {false,true}) {
            ApproachOrder priority(6);
            const auto link=[&](int a,int b) {
                if (reverse) priority.Compete(b,a);
                else priority.Compete(a,b);
            };
            if (shape==1) for (int i=1;i<5;++i) link(0,i);
            else {
                for (int i=1;i<5;++i) link(i-1,i);
                if (shape==2) link(4,0);
            }
            // Arm 2 lies between two walls. Neither wall may precede it.
            if (wall) priority.Between(2,1,3);
            List initial{0,1,2,3,4};
            if (reverse) std::ranges::reverse(initial);
            std::rotate(initial.begin(),initial.begin()+rotate,initial.end());
            initial.push_back(5);
            priority.Apply(initial);
            for (int code=0;code<243;++code) {
                int v=code;
                std::array<int,6> choices{};
                for (int i=0;i<5;++i) {
                    choices[i]=1+v%3;
                    v/=3;
                }
                const auto count=[&](std::size_t id){return choices[id];};
                List actual=initial;
                priority.Advance(actual,count);
                // All first five arms interact transitively in each
                // graph. Enumerate every ready vertex in stable order.
                List expected=initial;
                auto best=expected.begin();
                for (auto it=expected.begin();it!=expected.end();++it) {
                    if (*it==5 || (wall && (*it==1 || *it==3))) continue;
                    if (count(*it)<count(*best)) best=it;
                }
                std::rotate(expected.begin(),best,best+1);
                // Positive means that a move is required, negative that
                // the first arm should keep its turn. Also check ties.
                results.Compare(expected!=initial,actual!=initial,actual==expected);
                results.looser+=count(actual.front())>count(expected.front());
            }
        }
    return results.Report("order");
}

struct Chart {
    int turn;
    Point origin{64,64};
    Point At(int x,int y) const {
        const auto u=Direction[(turn+1)%4],v=Direction[(turn+2)%4];
        return {origin.x+x*u.x+y*v.x,origin.y+x*u.y+y*v.y};
    }
    Point Cell(int x,int y) const {
        const auto a=At(x,y),b=At(x+1,y+1);
        return {std::min(a.x,b.x),std::min(a.y,b.y)};
    }
};

// A lane between two fixed tips. Changing side crosses the face
// witness. Reversing the directed trace swaps the high and low sides.
std::vector<RimEdge> Lane(Chart chart,int span,int inset,int height,bool reverse)
{
    Point at=chart.At(0,0);
    std::vector<RimEdge> result;
    const auto leg=[&](Point goal) {
        while (at!=goal) {
            int k=0;
            for (;k<4;++k) {
                const auto d=Direction[k];
                if (d.x*(goal.x-at.x)+d.y*(goal.y-at.y)>0) break;
            }
            if (k==4) throw std::logic_error("invalid fixture leg");
            const int out=(k+3)%4;
            result.push_back({at-RimEdge{{},out}.Start(),out});
            at=result.back().End();
        }
    };
    leg(chart.At(inset,0));
    leg(chart.At(inset,height));
    leg(chart.At(span-inset,height));
    leg(chart.At(span-inset,0));
    leg(chart.At(span,0));
    if (reverse) {
        std::ranges::reverse(result);
        for (auto& e : result) e={e.Low(),e.outward^2};
    }
    return result;
}

bool Returns()
{
    Results results;
    const MapDomain map(64,64);
    // The frozen window spans range from 4 to 30. Include a shorter
    // throat and vary the two bends independently of the outer lead.
    for (int span : {2,4,5,6,8,9,10,12,15,23,30})
        for (int inset : {0,1,2}) if (span-2*inset>=2)
        for (int turn=0;turn<4;++turn) for (bool reverse : {false,true})
        for (int depth : {1,2,4,7}) {
            const Chart chart{turn};
            const auto guide=Lane(chart,span,inset,-1,reverse);
            const auto legal=Lane(chart,span,inset,-depth,reverse);
            const auto shortcut=Lane(chart,span,inset,0,reverse);
            const Point mark=chart.Cell(span/2,-1);
            const std::set<Point> moving{legal[legal.size()/2].Start()};
            const BorderSlides slides;
            const GuideIncidence incident{moving,slides,{mark}};
            for (int mode=0;mode<4;++mode) {
                // Only source-to-sink paths are the entire upper and
                // lower lanes. A missing middle edge severs that lane.
                std::set<RimEdge> edges(legal.begin(),legal.end());
                edges.insert(shortcut.begin(),shortcut.end());
                if (!(mode&1)) edges.erase(legal[legal.size()/2]);
                if (!(mode&2)) edges.erase(shortcut[shortcut.size()/2]);
                const auto available=[&](RimEdge e){return edges.contains(e);};
                bool capped=false;
                const auto actual=TraceNativeArc(map,guide,guide,{},available,{},&incident,&capped);
                results.Compare(mode&1,!actual.empty(),!capped && (actual.empty() || actual==legal));
            }
        }
    return results.Report("returns");
}

Contour Bank(Point p,int radius,bool shore)
{
    std::vector<RegionSpan> rows;
    for (int y=p.y-radius;y<=p.y+radius;++y) rows.push_back({y,p.x-radius,p.x+radius+1});
    auto rims=OutlineRegionSpans(rows,false);
    if (rims.size()!=1) throw std::logic_error("invalid inner bank");
    return Contour(0,true,rims.front().Edges(),shore ? 1 : 0);
}

bool Banks()
{
    Results results;
    using T=MapSymmetry::Transform;
    for (auto transform : {T::MirrorXY,T::MirrorSum,T::MirrorX,T::MirrorY,T::Center,T::Rotate})
        for (int radius : {1,2,4}) for (int offset : {0,1})
        for (bool shore : {false,true}) for (bool shared : {false,true})
        for (int mode=0;mode<5;++mode) {
            MapSymmetry action;
            action.transform=transform;
            const int n=action.order=transform==T::Rotate ? 4 : 2;
            action.center={64,64};
            action.sum=128;
            const int first=shared ? 1 : n;
            const auto parent=[&](int i){return shared ? 0 : i;};
            const Point origin{41,55};
            for (int i=0;i<first;++i) {
                const auto p=action.Map(origin,i);
                action.fronts.push_back({p,p,parent((i+1)%n),4,1,true});
            }
            std::map<int,Contour> rims;
            const auto add=[&](Point p,int tier,int outer) {
                const int id=int(action.fronts.size());
                action.fronts.push_back({p,p,id,tier,n,false,0,n,-1,outer});
                rims.emplace(id,Bank(p,radius,shore));
            };
            // Missing, extra-tier, ambiguous and differently parented
            // peers exercise the fallback independently of the shape.
            for (int i=0;i<n;++i) if (mode!=1 || i+1!=n)
                add(action.Map(origin,i)+Point{offset*(i%2),0},4,parent(i));
            const auto target=action.Map(origin,1);
            if (mode==2) add(target,8,parent(1));
            if (mode==3) add(target,4,parent(1));
            if (mode==4) {
                const int decoy=int(action.fronts.size());
                action.fronts.push_back({target,target,decoy,4,1,true});
                add(target,4,decoy);
            }
            const int terminal=int(action.fronts.size());
            action.fronts.push_back({target,target,terminal,4,1,false,0,1,parent(1)});
            std::map<int,const Contour*> banks;
            for (const auto& [id,rim] : rims) banks.emplace(id,&rim);
            action.LinkThroughBanks(banks);
            const bool complete=mode!=1 && mode!=3;
            bool valid=action.fronts[terminal].next==terminal && action.AccessOrder(terminal)==1;
            for (const auto& [id,rim] : banks) {
                const auto& face=action.fronts[id];
                const bool main=id<first+n;
                const int expected=complete && main ? first+(id-first+1)%n : id;
                valid&=face.next==expected && action.AccessOrder(id)==(expected==id ? 1 : n);
            }
            results.Compare(complete,action.fronts[first].next!=first,valid);
        }
    return results.Report("nested");
}

// Two observed banks on either side of a fixed strip. The only
// openings are the enumerated lanes. Test all overlaps of the inlet
// and outlet footprints, then apply each proposal to the live graph.
// O0, O1, O2 and O3 must agree with the actual flat walk in this
// fixture. In general only the disconnected implication is exact.
bool Barriers()
{
    Results results;
    for (int turn=0;turn<4;++turn) for (int lanes=1;lanes<=4;++lanes) {
        HeightField map(55,45);
        DescribeRegionLevels({{}},map);
        const Chart chart{turn,{50,50}};
        TerrainDraft fixed;
        fixed.keyFrames.resize(map.Extent()*map.Extent());
        fixed.walkInteriors={{chart.At(-6,0),chart.At(-5,0)},{chart.At(5,0),chart.At(6,0)}};
        const CurveRegionValues wet;
        WalkConnectivity walk(map,wet,fixed,{});
        std::vector<Point> retained;
        WalkConnectivity::Changes wall,restore;
        for (int y=-map.Extent();y<=map.Extent();++y) {
            const auto p=chart.At(0,y);
            if (!map.Contains(p) || (0<=y && y<lanes)) continue;
            retained.push_back(p);
            wall[p]=MapDomain::Outside;
        }
        if (walk.Accept(wall,restore)) throw std::logic_error("initial strip has no open lane");
        // A withdrawn frame still listed as retained would seal lane
        // zero. Its current walk contact must take precedence.
        retained.push_back(chart.At(0,0));
        const int count=1<<lanes;
        for (int entry=0;entry<count;++entry) for (int exit=0;exit<count;++exit) {
            for (int mode=0;mode<4;++mode) {
                const int covered=((mode&1) ? entry : 0) | ((mode&2) ? exit : 0);
                WalkConnectivity::Changes change,prior;
                std::vector<Point> blocked;
                for (int j=0;j<lanes;++j) if (covered&(1<<j)) {
                    const auto at=chart.At(0,j);
                    blocked.push_back(at);
                    change[at]=MapDomain::Outside;
                }
                const auto separated=walk.OptimisticFailures(blocked,retained);
                const auto rejection=walk.Accept(change,prior);
                results.Compare(covered!=count-1,!separated,
                    separated==std::size_t(bool(rejection)) && (!rejection || rejection->reason=="separated playable banks"));
                if (!rejection) walk.Undo(prior);
            }
        }
        walk.Undo(restore);
        if (walk.OptimisticFailures({},retained))
            throw std::logic_error("withdrawn strip survived undo");
    }
    return results.Report("barriers");
}

// Compare transactional updates with a fresh walk over the full
// domain. A broken ring with an off-centre island is still broken.
// Undo must also recover a previous success after any nested proposal.
bool Circuits()
{
    Results results;
    constexpr int radius=9;
    for (int width : {1,2,3,4}) {
        HeightField map(55,45);
        const Point center{50,50};
        map.symmetry.center=center;
        map.symmetry.descentLevels=2;
        std::vector<RegionSpan> strips;
        std::vector<int> floor(map.Extent()*map.Extent(),MapDomain::Outside);
        for (int dy=-radius;dy<=radius;++dy) {
            const int y=center.y+dy;
            const auto span=[&](int lo,int hi) {
                strips.push_back({y,center.x+lo,center.x+hi+1});
                for (int dx=lo;dx<=hi;++dx) floor[map.Index({center.x+dx,y})]=4;
            };
            if (std::abs(dy)>radius-width) span(-radius,radius);
            else {
                span(-radius,-radius+width-1);
                span(radius-width+1,radius);
            }
        }
        const auto rings=OutlineRegionSpans(strips,true);
        DescribeRegionLevels({{},RegionGuide{0,4,rings}},map);
        TerrainDraft fixed;
        fixed.keyFrames.resize(floor.size());
        const CurveRegionValues wet;
        WalkConnectivity walk(map,wet,fixed,{});
        if (!walk.Active()) throw std::logic_error("no protected terrace circuit");
        const auto cold=[&](const auto& changes) {
            auto current=floor;
            for (const auto& [at,cell] : changes) current[map.Index(at)]=cell.walk;
            LocalWalkGraph direct(map,current,{});
            std::vector<int> found;
            return direct.TerraceCircuit(4,found);
        };
        using Changes=WalkConnectivity::Changes;
        for (int turn=0;turn<4;++turn) for (int shift=-3;shift<=3;++shift)
            for (int length : {1,2,3}) for (int mode=0;mode<8;++mode) {
                const Chart chart{turn,center};
                Changes edit,undo;
                const auto block=[&](int x,int y) { edit[chart.At(x,y)]=MapDomain::Outside; };
                for (int x=radius-width+1;x<=radius;++x)
                    for (int j=0;j<length;++j) block(x,shift+j);
                if (mode==1) {
                    for (int j=0;j<length;++j) edit.erase(chart.At(radius,shift+j));
                } else if (mode>=2 && mode<=5) {
                    const int side=mode==2 ? radius-width : radius+1;
                    for (int j=-1;j<=length;++j) edit[chart.At(side,shift+j)]=4;
                    if (mode==4) block(side,shift);
                    if (mode==5) for (int x=radius-width+1;x<=radius;++x) block(-x,shift);
                } else if (mode==6) {
                    for (int j=-3;j<=3;++j) edit[chart.At(j,0)]=4;
                } else if (mode==7) {
                    for (int j=0;j<length;++j) edit[chart.At(radius,shift+j)]=0;
                }
                const bool expected=cold(edit);
                const auto issue=walk.Accept(edit,undo);
                results.Compare(expected,!issue,!issue || issue->reason=="lost terrace circuit");
                if (issue) continue;
                Changes next,restored,combined=edit;
                for (int x=radius-width+1;x<=radius;++x) {
                    const auto p=chart.At(-x,-shift);
                    next[p]=combined[p]=MapDomain::Outside;
                }
                const auto nested=walk.Accept(next,restored);
                results.Compare(cold(combined),!nested,!nested || nested->reason=="lost terrace circuit");
                if (!nested) walk.Undo(restored);
                walk.Undo(undo);
            }
    }
    return results.Report("circuits");
}
}

int main()
{
    std::cout<<"family\tcases\topen\tblocked\tfalse_open\tfalse_block\tinvalid\tlooser\tseconds"<<std::endl;
    bool ok=Order();
    ok&=Returns();
    ok&=Banks();
    ok&=Circuits();
    ok&=Barriers();
    ok&=SealedFaces();
    ok&=RetainedJoints();
    return ok ? 0 : 1;
}
