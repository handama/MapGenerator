#include "ContourEdit.h"
#include "CurveConnections.h"
#include "TerrainRules/BoundaryWindows.h"
#include "TerrainRules/InteriorConnectivity.h"
#include "MapFile.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string_view>

using namespace NewGenerator;

namespace {
using Cells=std::vector<Point>;

void Check(bool ok,const char* issue)
{
    if (!ok) throw std::runtime_error(issue);
}

// A measured 16-edge return and its former 44-edge detour. Both ends
// match exactly but the detour went round the opening of the same ring.
// Vary the orientation and the handedness, not the native tile IDs.
void CheckJointRotation()
{
    for (int rotation=0; rotation<4; ++rotation) for (bool reversed : {false,true}) {
        const auto arc=[&](std::string_view normals,Point start=Point{90,90}) {
            std::vector<RimEdge> edges;
            for (auto c : normals) {
                const int direction=(c-'0'+rotation)%4;
                const RimEdge edge{start-RimEdge{{},direction}.Start(),direction};
                edges.push_back(edge);
                start=edge.End();
            }
            if (reversed) {
                std::ranges::reverse(edges);
                for (auto& edge : edges) edge={edge.Low(),edge.outward^2};
            }
            return edges;
        };
        const auto source=arc("3333030303030333");
        const auto ordinary=arc("3333300000333333");
        const auto detour=arc("21100000330030003333000330333333222212211223");
        const auto port=[](Point at,int normal,bool first) {
            const RimEdge unit{{},normal};
            return PortAtEdge({at-(first ? unit.Start() : unit.End()),normal},first);
        };
        const std::array ends{port(source.front().Start(),(rotation+(reversed ? 1 : 2))%4,true),
            port(source.back().End(),(rotation+(reversed ? 0 : 3))%4,false)};
        const ProjectedArc turn{detour,SweptArcSides(source,detour)};
        const ProjectedArc back{source,SweptArcSides(detour,source)};
        const ProjectedArc simple{ordinary,SweptArcSides(source,ordinary)};
        RetainedArc fixed;
        fixed.vertices.insert(source.front().Start());
        fixed.vertices.insert(source.back().End());
        Check(turn.PreservesRetainedTurns(source,ends,fixed),"pinned a provisional turn before the next arc");
        Point opening{11,-10};
        for (int i=0; i<rotation; ++i) opening={-opening.y,opening.x};
        fixed.vertices.insert(Point{90,90}+opening);
        Check(simple.PreservesRetainedTurns(source,ends,fixed),"lost the movable interior of a directed arc");
        Check(!turn.PreservesRetainedTurns(source,ends,fixed) && !back.PreservesRetainedTurns(detour,ends,fixed),
            "a full additional turn consumed the opening of a ring");
        auto slide=ends;
        slide.front().cell=slide.front().cell+Direction[0];
        Check(turn.PreservesRetainedTurns(source,slide,fixed),"rotation imposed on a sliding end");

        // A previous interval changed its turn by a full revolution.
        // The complementary turn closes without touching it. The local
        // comparison alone rejects every valid completion in this case.
        const auto draft=arc("1111223321212111");
        const auto joined=arc("11101112112112222223333001");
        const auto from=reversed ? draft.front().Start() : draft.back().End();
        const auto rest=arc("1003303333333223330033033303300001000030003000011001000000"
            "11111112211211221122332222233222223322221221",from);
        const std::array closing{port(draft.front().Start(),draft.front().outward,true),
            port(draft.back().End(),draft.back().outward,false)};
        const ProjectedArc chosen{joined,SweptArcSides(draft,joined)};
        RetainedArc complement;
        complement.edges=rest;
        for (auto e : rest) complement.Hold(e);
        Check(!chosen.PreservesRetainedTurns(draft,closing,complement),"wrapped an unresolved joint");
        complement.closingArea=reversed ? -648 : 648;
        Check(chosen.PreservesRetainedTurns(draft,closing,complement),"rejected the complementary closing turn");
        const ProjectedArc crossing{draft,{}};
        Check(!crossing.PreservesRetainedTurns(draft,closing,complement),"a repeated vertex closed a ring");
        complement.closingArea=-*complement.closingArea;
        Check(!chosen.PreservesRetainedTurns(draft,closing,complement),"inverted the closing ring");
        complement.closingArea=-*complement.closingArea;
        complement.edges.pop_back();
        Check(!chosen.PreservesRetainedTurns(draft,closing,complement),"an open gap closed a ring");
    }
    std::cout<<"8 directed return rotations, opposite turns, complete rings and sliding ends passed"<<std::endl;
}

// The uncached scan must accept exactly the same reaches, in the same
// order, even when the end of a circular extension moved across a splice.
void CheckGuideWindows()
{
    namespace Macro=MapGenMacroTerrain;
    using Samples=std::vector<Macro::Point>;
    int checked=0;
    const auto compare=[&](const Samples& proposal,bool closed,bool guide,Macro::ReachStarts starts,
        Macro::RejectedWindows& history) {
        const auto direct=Macro::Scan(proposal,closed,0,false,guide,starts);
        const auto reused=Macro::Scan(proposal,closed,0,false,guide,starts,&history);
        if (direct.size()!=reused.size()) throw std::runtime_error("wrong count of failing guide windows");
        for (std::size_t i=0;i<direct.size();++i) {
            const auto& a=direct[i];
            const auto& b=reused[i];
            if (a.first!=b.first || a.last!=b.last || a.length!=b.length || a.circular!=b.circular ||
                a.measuredStart!=b.measuredStart || a.measuredEnd!=b.measuredEnd ||
                a.residual!=b.residual || a.tolerance!=b.tolerance)
                throw std::runtime_error("changed guide fit after local edit");
        }
        ++checked;
    };
    for (bool closed : {false,true}) for (bool guide : {false,true}) {
        for (auto starts : {Macro::ReachStarts::Disjoint,Macro::ReachStarts::All}) {
            for (int width : {31,47,48,49,53,54,55,97,198,199,200,201,244}) {
                Samples path{{0.,0.}};
                for (int i=1;i<=width;++i) {
                    const double y=(i%59>=31 && i<width) ? 6. : 0.;
                    while (path.back().second!=y)
                        path.emplace_back(i-1,path.back().second+(path.back().second<y ? 1 : -1));
                    path.emplace_back(i,y);
                }
                if (closed) {
                    for (int i=1;i<=10;++i) path.emplace_back(width,i);
                    for (int i=width-1;i>=0;--i) path.emplace_back(i,10.);
                    for (int i=9;i>=0;--i) path.emplace_back(0.,i);
                }
                Macro::RejectedWindows history;
                compare(path,closed,guide,starts,history);
                compare(path,closed,guide,starts,history);
                for (int at : {0,1,17,width/2,width-1,static_cast<int>(path.size())-2}) {
                    const auto [x,y]=path[at];
                    const auto [p,q]=path[at+1];
                    const auto u=q-y,v=x-p;
                    auto edit=path;
                    edit.insert(edit.begin()+at+1,{{x+u,y+v},{p+u,q+v}});
                    compare(edit,closed,guide,starts,history);
                    Macro::RejectedWindows reverse;
                    compare(edit,closed,guide,starts,reverse);
                    compare(path,closed,guide,starts,reverse);
                }
                // With width 244 the station at a previous edit rounds
                // to 208.01556443707463. Its next 48-unit search used to
                // select the same failed end (258) forever.
                auto fractional=path;
                fractional[width/2].second+=.125;
                compare(fractional,closed,guide,starts,history);
                compare(path,closed,!guide,starts,history);
                // Same origin and length, simultaneous changes at both
                // ends. Only exact unchanged windows can survive.
                auto both=path;
                both.insert(both.begin()+2,{{1.,-1.},{2.,-1.}});
                const auto [ax,ay]=both[both.size()-3];
                const auto [bx,by]=both[both.size()-2];
                both.insert(both.end()-2,{{ax+by-ay,ay+ax-bx},{bx+by-ay,by+ax-bx}});
                compare(both,closed,guide,starts,history);
                if (closed) {
                    auto rotated=path;
                    std::rotate(rotated.begin(),rotated.begin()+1,rotated.end()-1);
                    rotated.back()=rotated.front();
                    compare(rotated,true,guide,starts,history);
                }
            }
        }
    }
    std::cout<<"PASS "<<checked<<" local guide scans against fresh fits\n";
}

// A dry floor joins two rooms at a narrow neck. The existing frames
// can already divide it, or two new wings can close complementary gaps.
// Test the union against a full, independent flood of both layouts.
void FloorLinks()
{
    HeightField map(68,68);
    const auto size=std::size_t(map.Extent())*map.Extent();
    int rejected=0,kept=0;
    for (int facing=0;facing<4;++facing) for (int width=1;width<=6;++width)
        for (int reach:{2,4,9}) for (int style=0;style<5;++style)
        for (int first=0;first<=width;++first) for (int last=0;last<=width;++last) {
            std::vector<int> labels(size,-1);
            std::vector<bool> prior(size);
            std::set<Point> floor,frames;
            const auto at=[&](int x,int y) {
                const auto a=Direction[facing],b=Direction[(facing+1)%4];
                return Point{68+x*a.x+y*b.x,68+x*a.y+y*b.y};
            };
            for (int x=-14;x<=reach+3;++x) for (int y=-4;y<=8;++y) {
                if (std::abs(x)<=3 && (y<0 || y>=width) &&
                    !(style==1 && y==-3) && !(style==2 && y==width)) continue;
                const auto p=at(x,y);
                floor.insert(p);
                labels[map.Index(p)]=y==width && style==2 && std::abs(x)<=3 ? 2 : 1;
                if (style==3 && x==-2) prior[map.Index(p)]=true;
                if (style==4 && x==0 && y==0) prior[map.Index(p)]=true;
                if (x==0 && (y<first || y>=width-last) && y>=0 && y<width) frames.insert(p);
            }
            auto flood=[&](bool after) {
                std::map<Point,int> group;
                int next=0;
                const auto free=[&](Point p) {
                    return floor.contains(p) && !prior[map.Index(p)] && !(after && frames.contains(p));
                };
                for (auto start:floor) if (free(start) && !group.contains(start)) {
                    Cells queue{start};
                    group[start]=++next;
                    for (std::size_t i=0;i<queue.size();++i) for (auto d:Direction) {
                        const auto p=queue[i]+d;
                        if (free(p) && labels[map.Index(p)]==labels[map.Index(start)] &&
                            group.emplace(p,next).second) queue.push_back(p);
                    }
                    if (after && queue.size()<MinimumConnectedRegionArea) for (auto p:queue) group[p]=0;
                }
                return group;
            };
            const auto before=flood(false),after=flood(true);
            std::map<int,int> peers;
            bool expected=true;
            for (auto [p,id]:after) if (id) {
                const auto [it,added]=peers.emplace(before.at(p),id);
                if (!added && it->second!=id) expected=false;
            }
            const bool actual=RetainsFloorLinks(map,labels,prior,frames,MinimumConnectedRegionArea);
            Check(actual==expected,"grade footprints disagree with full floor flood");
            ++(actual ? kept : rejected);
        }
    Check(kept && rejected,"missing floor controls");
    std::cout<<"floor links "<<kept<<" retained, "<<rejected<<" cut"<<std::endl;
}

void InteriorPartitions()
{
    // Independent oracle: label the complete interior on both sides
    // before and after each edit, with no use of the changed-frontier
    // or simultaneous-flood optimizations.
    constexpr int length=9;
    using Floor=std::array<int,length*length>;
    constexpr Point origin{55,55};
    const MapDomain map(60,60);
    const auto cell=[](Point p) { return p.x+p.y*length; };
    const auto inside=[](Point p) { return p.x>=0 && p.y>=0 && p.x<length && p.y<length; };
    const auto labels=[&](const Floor& plane,int minimum,std::span<const Point> footprint,
        std::span<const Point> landings={}) {
        Floor groups{};
        const auto ok=[&](Point p) {
            if (!inside(p) || plane[cell(p)]<0) return false;
            for (auto d : footprint)
                if (!inside(p+d) || plane[cell(p+d)]!=plane[cell(p)]) return false;
            return true;
        };
        int next=0;
        for (int i=0; i<static_cast<int>(plane.size()); ++i) {
            const Point p{i%length,i/length};
            if (groups[i] || !ok(p)) continue;
            groups[i]=++next;
            Cells queue{p};
            for (std::size_t j=0; j<queue.size(); ++j) for (auto d : Direction) {
                const auto at=queue[j]+d;
                if (ok(at) && !groups[cell(at)] && plane[cell(at)]==plane[i]) {
                    groups[cell(at)]=next;
                    queue.push_back(at);
                }
            }
            std::set<Point> support(queue.begin(),queue.end());
            for (auto at : queue) for (auto d : footprint) support.insert(at+d);
            if (static_cast<int>(support.size())<minimum && std::ranges::none_of(landings,[&](Point p) {
                return support.contains(p-origin);
            })) for (auto tile : queue) groups[cell(tile)]=-1;
        }
        return groups;
    };
    int passes=0,refusals=0;
    const auto verify=[&](const Floor& a,const Floor& b,int minimum,std::span<const Point> landings={}) {
        std::set<Point> delta;
        for (int i=0; i<static_cast<int>(a.size()); ++i)
            if (a[i]!=b[i]) delta.insert(origin+Point{i%length,i/length});
        const auto retained=[&](std::span<const Point> footprint) {
            const auto before=labels(a,1,footprint),after=labels(b,minimum,footprint,landings);
            std::map<int,int> kept;
            for (int i=0; i<static_cast<int>(a.size()); ++i) {
                if (a[i]!=b[i] || before[i]<=0 || after[i]<=0) continue;
                const auto [it,inserted]=kept.emplace(before[i],after[i]);
                if (!inserted && it->second!=after[i]) return false;
            }
            return true;
        };
        // Use the opposite corner of the square from the implementation.
        const std::array corners{Point{-1,0},Point{0,-1},Point{-1,-1}};
        const bool expected=retained(Direction) && retained(corners);
        const bool actual=RetainsMainInteriors(map,delta,[&](Point p) -> InteriorSides {
            p=p-origin;
            if (!inside(p)) return {};
            return {a[cell(p)],b[cell(p)]};
        },minimum,landings);
        Check(actual==expected,"frontier search disagrees with full interior flood");
        ++(expected ? passes : refusals);
        return actual;
    };
    Floor plain{};
    auto cut=plain;
    for (int y=0; y<length; ++y) cut[cell({4,y})]=1;
    Check(!verify(plain,cut,1),"lost main floor");
    auto gate=cut;
    for (int y=0; y<3; ++y) gate[cell({4,y})]=0;
    Check(verify(cut,gate,1),"pre-existing split");
    auto detour=cut;
    for (int y=6; y<9; ++y) detour[cell({4,y})]=0;
    Check(verify(gate,detour,1),"simultaneous loss and detour");
    // A two-cell opening admits squares even if a cross cannot pass.
    // Shift it to the other end in one edit, then narrow it to one.
    auto narrow=gate,shifted=detour;
    narrow[cell({4,2})]=1;
    shifted[cell({4,6})]=1;
    auto pinched=narrow;
    pinched[cell({4,1})]=1;
    Check(verify(narrow,shifted,1) && !verify(narrow,pinched,1),"even passage lost or pinned");
    Check(!verify(gate,narrow,1),"lost the wider passage despite surviving squares");
    // The crosses on either side cover 32 cells. Square footprints
    // also reach all four corners of each 4x9 bank.
    Check(!verify(gate,cut,32) && !verify(narrow,cut,36) && verify(gate,cut,37),"inclusive floor area");
    const std::array ends{origin+Point{0,4},origin+Point{7,4}};
    Check(!verify(gate,cut,37,ends),"small platforms lost access between their landings");
    Check(verify(gate,detour,37,ends),"landings locked a specific route");
    Check(verify(cut,detour,37,ends),"previously separate landings prevented a new opening");
    Check(verify(gate,cut,37,std::span(ends).first(1)),"an unrelated small shelf became mandatory");
    auto doubleCut=plain;
    for (int y=0; y<length; ++y) {
        doubleCut[cell({3,y})]=-1;
        doubleCut[cell({5,y})]=-1;
    }
    Check(!verify(plain,doubleCut,7),"several cuts in one edit");

    // All transitions of two separated four-cell gates. Invert the
    // sides on the second pass and include a non-playable hole.
    for (int outside : {0,1}) {
        const auto variant=[&](int bits) {
            Floor plane;
            plane.fill(outside);
            if (outside) plane[cell({7,1})]=-1;
            for (int i=0; i<8; ++i)
                plane[cell({4,i+(i>=4)})]=outside^((bits>>i)&1);
            return plane;
        };
        for (int i=0; i<256; ++i) for (int j=0; j<256; ++j)
            verify(variant(i),variant(j),1+(i+j)%(length*length));
    }
    Check(passes && refusals,"missing interior controls");
    std::cout<<"PASS full interior floods "<<passes<<" preserved "<<refusals<<" split"<<std::endl;
}

std::vector<Contour> Rectangle(int inset,bool right=true,int bottom=103)
{
    std::vector<RegionSpan> spans;
    for (int y=58+inset; y<bottom-inset; ++y) spans.push_back({y,76+inset,108-inset});
    return OutlineRegionSpans(spans,right);
}

Cells Box(int left,int top,int right,int bottom)
{
    Cells points;
    for (int y=top; y<=bottom; ++y) for (int x=left; x<=right; ++x) points.push_back({x,y});
    return points;
}

void DirectedComposition()
{
    const auto area=[](const auto& rings) {
        int doubled=0;
        for (const auto& ring : rings) {
            Check(ring.closed,"composition left an open end");
            doubled+=TwiceDirectedArea(ring.Edges());
        }
        return doubled/2;
    };
    for (bool right : {true,false}) {
        const auto box=[&](int x,int y,int w,int h) {
            return OutlineCellRegion(Box(x,y,x+w-1,y+h-1),right);
        };
        const int sign=right ? 1 : -1;
        const auto shell=box(-3,-1,10,8),hole=box(0,1,4,3);
        const auto cut=OutlineCellRegion(Box(1,-2,2,7),!right);
        const auto ring=CombineRegionRims(shell,hole,RimOperation::Subtract,right);
        Check(ring.size()==2 && area(ring)==sign*68,"lost a hole");
        const auto part=CombineRegionRims(ring,cut,RimOperation::Intersect,right);
        Check(part.size()==2 && area(part)==sign*10,"missing one crossing of a ring");
        const auto split=CombineRegionRims(ring,cut,RimOperation::Subtract,right);
        Check(split.size()==2 && area(split)==sign*58,"through cut failed");
        const auto joined=CombineRegionRims(split,part,RimOperation::Join,right);
        Check(joined.size()==2 && area(joined)==area(ring),"rejoining returned pieces failed");
        const auto edges=[](const auto& loops) {
            std::set<RimEdge> out;
            for (auto& r : loops) out.insert(r.Edges().begin(),r.Edges().end());
            return out;
        };
        Check(edges(joined)==edges(ring),"original boundary changed on restoration");
        auto blockers=box(7,-1,2,8);
        const auto extra=box(7,3,2,6);
        blockers.insert(blockers.end(),extra.begin(),extra.end());
        const auto united=CombineRegionRims(shell,blockers,RimOperation::Join,right);
        Check(united.size()==1 && area(united)==sign*100,"lost a duplicate or adjacent footprint");
        Check(CombineRegionRims(shell,shell,RimOperation::Subtract,right).empty(),"coincident cuts survived");
        const std::array open{Contour{0,false,{shell[0].Edges().front()}}};
        bool rejected=false;
        try { CombineRegionRims(shell,open,RimOperation::Join,right); }
        catch (const std::invalid_argument&) { rejected=true; }
        Check(rejected,"an open arc must be explicitly closed before composition");
    }
    const MapDomain domain(84,84);
    const auto bounds=MapRims(domain);
    Check(area(bounds)==84*167 && RegionArea(domain,MapInterior(domain,bounds))==84*167,
        "map rim and clipped area disagree");
    const auto diagonal=OutlineCellRegion(Cells{{81,71},{82,72}},true);
    Check(RegionComponents(MapInterior(domain,diagonal)).size()==2,"diagonal contact joined separate regions");
    auto hole=CombineRegionRims(Rectangle(0),Rectangle(4),RimOperation::Subtract);
    auto components=RegionComponents(MapInterior(domain,hole));
    Check(components.size()==1 && RegionArea(domain,components.front())==area(hole),
        "connected arms were split or a hole disappeared");
    const auto corner=OutlineCellRegion(Cells{{84,1}},true);
    Check(area(ExpandRegionRims(domain,corner,1))==4 && area(ExpandRegionRims(domain,corner,1,false))==2,
        "outline expansion escaped the map");
    for (int side=0; side<4; ++side) {
        const RimEdge seam{{78,73},side};
        const auto sides=SplitEnvelope(domain,hole,seam);
        const auto a=MapInterior(domain,sides.right),b=MapInterior(domain,sides.left);
        Check(Covers(a,seam.high) && Covers(b,seam.Low()),"direction of a split envelope changed");
        Check(CombineRegionRims(sides.right,sides.left,RimOperation::Intersect).empty(),
            "incident envelopes overlapped");
        const auto restored=CombineRegionRims(sides.left,sides.right,RimOperation::Join);
        Check(area(restored)==area(hole) && restored.size()==hole.size(),"splitting changed the occupied outline");
    }
    for (bool mirror : {false,true}) {
        const auto at=[&](int x,int y){return mirror ? Point{y,x} : Point{x,y};};
        const std::set<Point> a{at(76,72),at(76,74)},b{at(84,72),at(84,74)};
        const auto connect=[&](bool closed) {
            const auto clear=[&](Point p){
                if (mirror) std::swap(p.x,p.y);
                return p.x>=74 && p.x<=86 && p.y>=70 && p.y<=81 &&
                    (p.x!=80 || (!closed && p.y>=77));
            };
            return JoinGuideEnds(a,b,[&](RimEdge e){return clear(e.Start()) && clear(e.End());});
        };
        const auto course=connect(false);
        Check(course.size()==14 && course.front().Start()==at(76,74) && course.back().End()==at(84,74),
            "wrong interval chosen to pass the obstacle");
        Check(connect(true).empty(),"a guide crossed a closed barrier");
    }
    for (bool right : {true,false}) {
        const auto barrier=OutlineCellRegion(Box(82,65,85,88),true);
        const auto opening=CombineRegionRims(bounds,barrier,RimOperation::Subtract);
        const auto source=OutlineCellRegion(Box(76,71,96,74),right);
        auto pieces=CombineRegionRims(source,barrier,RimOperation::Subtract,right);
        const auto separate=pieces;
        Check(pieces.size()==2 && ReconnectRims(domain,pieces,opening,right),
            "cut could not connect through open sides");
        Check(RegionComponents(MapInterior(domain,pieces)).size()==1 &&
            CombineRegionRims(pieces,barrier,RimOperation::Intersect).empty() &&
            CombineRegionRims(separate,pieces,RimOperation::Subtract).empty(),
            "detour crossed its blocker or lost one side");
        pieces=separate;
        Check(!ReconnectRims(domain,pieces,separate,right) && pieces.size()==2 &&
            pieces.front().Edges()==separate.front().Edges() && pieces.back().Edges()==separate.back().Edges(),
            "closed opening changed its original arcs");
    }
    std::cout<<"PASS directed outline composition and restoration\n";
}

struct Scene {
    HeightField field{84,84};
    CurveRegionValues water;
    std::vector<Contour> rims;
    std::vector<bool> locks=std::vector<bool>(field.Extent()*field.Extent());

    Scene(int count,int spacing=2,bool island=false,int upperBottom=103)
    {
        std::vector<RegionGuide> regions(1);
        for (int k=0; k<count; ++k)
            regions.push_back({std::size_t(k),4,Rectangle((k+island)*spacing,true,k ? upperBottom : 103)});
        rims=DescribeRegionLevels(regions,field);
        if (island || !count) {
            auto shores=Rectangle(island ? -9 : 0,false);
            if (island) shores.push_back(Rectangle(0).front());
            water=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,shores}});
            rims.emplace_back(0,true,shores.back().Edges(),1,0);
        }
    }

    int Owner(Point p) const { return water.empty() ? 0 : water[field.Index(p)]; }

    void Section(int y,int wall,int tiers) const
    {
        for (int x=72; x<=90; ++x) {
            const Point p{x,y};
            Check(field.Level(p)==4*std::clamp((x-wall+2)/2,0,tiers),"incorrect terrace section");
        }
    }

    FootprintAvoidance Run(std::string name,Cells cells)
    {
        SaveContours(name+"-before.txt",rims);
        const auto result=AvoidCurveFootprint(field,rims,cells,locks,&water);
        SaveContours(name+"-after.txt",rims);
        std::ofstream log(name+"-cells.tsv");
        log<<"x\ty\tstatus\tdepth\tcontour\n";
        for (auto p : cells) log<<p.x<<'\t'<<p.y<<"\tobject\t0\t-\n";
        for (auto [id,p,depth] : result.moved) log<<p.x<<'\t'<<p.y<<"\tmoved\t"<<depth<<'\t'<<id<<'\n';
        for (auto p : result.blocked) {
            const auto lock=result.lockedDepth.find(p);
            log<<p.x<<'\t'<<p.y<<"\tblocked\t"<<(lock==result.lockedDepth.end() ? -1 : lock->second)<<"\t-\n";
        }
        log.close();
        std::cout<<name<<" moved="<<result.moved.size()<<" blocked="<<result.blocked.size()<<std::endl;
        Check(!field.HasFilledLevels(),"ordinary ground filled by clearance");
        for (const auto& rim : rims) {
            Check(rim.closed && !rim.Edges().empty(),"lost ring");
            auto end=rim.Edges().back().End();
            for (auto edge : rim.Edges()) {
                Check(edge.Start()==end,"broken arc");
                end=edge.End();
                Check(field.Level(edge.high)==rim.low+rim.heightStep && field.Level(edge.Low())==rim.low,
                    "wrong elevation at rim");
                Check(Owner(edge.high)==0 && Owner(edge.Low())==int(rim.waterRegion),"wrong water region");
            }
        }
        const std::set<Point> occupied(cells.begin(),cells.end());
        if (result.blocked.empty()) for (auto p : occupied) for (auto dir : Direction)
            if (occupied.contains(p+dir))
                Check(field.Level(p)==field.Level(p+dir) && Owner(p)==Owner(p+dir),"object divided");
        auto repeated=*this;
        std::ranges::reverse(cells);
        cells.push_back(cells.back());
        std::ranges::reverse(repeated.rims);
        const auto again=AvoidCurveFootprint(repeated.field,repeated.rims,cells,locks,&repeated.water);
        Check(again.moved.empty() && again.blocked==result.blocked,"unstable repeated request");
        return result;
    }
};

// Both edits act on the same crossing. Its location may change,
// but the final surviving contact cannot be swept away.
void MovingCrossings()
{
    for (bool water : {false,true}) {
        Scene scene(water ? 0 : 1);
        auto& rim=scene.rims.front();
        const std::array lines{CurveCrossing{rim.waterRegion,
            water ? BoundaryProfile::LeftLayer : BoundaryProfile::RightLayer,water ? Point{73,80} : Point{79,80},water ? Point{79,80} : Point{73,80}}};
        ContourEditor edit(scene.field,rim,scene.locks,&scene.water,nullptr,{lines,scene.rims});
        const auto retreat=[&](int first,int y) {
            const auto strip=Box(first,y-1,first+1,y+1);
            ContourSweep exact;
            return edit.MakeRoom({strip,water ? BoundaryProfile::RightLayer : BoundaryProfile::LeftLayer},
                CliffPortApproach,&exact);
        };
        const auto inside=[&](int x) {
            return water ? scene.Owner({x,80})==1 : scene.field.Level({x,80})==4;
        };
        Check(inside(76) && retreat(76,80) && !inside(76) && inside(78),"crossing pinned to old position");
        const auto moved=rim.Edges();
        Check(!retreat(78,80) && moved==rim.Edges() && inside(78),"removed last contact or kept stale contact");
        Check(retreat(76,90) && !scene.field.HasFilledLevels(),"crossing locked an unrelated interval");
    }
    std::cout<<"PASS movable and retained contacts on both directed sides"<<std::endl;
}

// Both orientations share one domain. A connected pocket beyond the
// local strip is usable, a retained ring around the goal is not.
void ProjectedRings()
{
    const MapDomain domain(84,84);
    for (bool right : {false,true}) {
        const auto outline=[&](int left,int past,bool high) {
            std::vector<RegionSpan> rows;
            for (int y=70; y<79; ++y) rows.push_back({y,left,past});
            auto edges=OutlineRegionSpans(rows,high).at(0).Edges();
            const auto join=std::ranges::find_if(edges,[](auto e){return e.Start()==Point{86,70};});
            Check(join!=edges.end(),"missing common terminal");
            std::rotate(edges.begin(),join,edges.end());
            return edges;
        };
        const auto old=outline(80,91,right);
        const auto trace=[&](bool orientation,bool obstruct) {
            const auto moved=outline(84,94,orientation);
            std::set<Point> retained;
            if (obstruct) retained.insert(moved[moved.size()/2].Start());
            Cells cells;
            for (auto e : moved) cells.push_back(e.high);
            const auto supports=[&](RimEdge e){return std::ranges::find(moved,e)!=moved.end();};
            return TraceNativeArc(domain,old,old,cells,supports,retained);
        };
        Check(trace(right,false)==outline(84,94,right),"first old interior cell froze the closed outline");
        Check(trace(!right,false).empty(),"closed outline reversed");
        Check(trace(right,true).empty(),"closed outline crossed a retained vertex");
    }
    std::cout<<"PASS projected closure on both sides, reverse and obstruction rejected"<<std::endl;
}


void KeepFreeBend()
{
    const MapDomain map(96,96);
    for (int turn=0; turn<4; ++turn) {
        std::vector<RimEdge> arc;
        Point p{93,90};
        const auto leg=[&](int d,int length) {
            d=(d+turn)%4;
            for (int i=0; i<length; ++i) {
                arc.push_back({p-RimEdge{{},d}.Start(),d});
                p=arc.back().End();
            }
        };
        leg(0,12); leg(1,24); leg(2,12);
        leg(3,18);
        const std::set<Point> held{arc[3].Start(),arc[arc.size()-3].Start()};
        const auto clear=[&](RimEdge edge){return edge.InMap(map);};
        const auto connected=TraceNativeArc(map,arc,arc,{},clear,held);
        const auto shared=std::ranges::count_if(connected,[&](auto e){return std::ranges::find(arc,e)!=arc.end();});
        Check(!connected.empty() && connected.front().Start()==arc.front().Start() && connected.back().End()==arc.back().End() &&
            ContinuousGuide(connected,false) && std::ranges::none_of(connected,[&](auto e){return held.contains(e.End());}),"missed a port or retained contact");
        Check(shared>int(arc.size())/2,"shortcut erased an unobstructed return");
    }
    std::cout<<"PASS free return in four orientations with two blocked corners"<<std::endl;
}

void FreeDetours()
{
    const MapDomain domain(84,84);
    for (int normal=0; normal<4; ++normal) {
        const auto along=Direction[(normal+1)%4],out=Direction[normal];
        std::vector<RimEdge> guide;
        const Point origin{86,83};
        for (int j=-12; j<=12; ++j)
            guide.push_back({origin+Point{j*along.x,j*along.y},normal});
        const auto clear=[&](Point at) {
            const auto delta=at-origin;
            return domain.Contains(at) && (std::abs(delta.x*along.x+delta.y*along.y)>2
                || std::abs(delta.x*out.x+delta.y*out.y)>6);
        };
        const auto available=[&](RimEdge e) { return clear(e.high) && clear(e.Low()); };
        const auto route=TraceNativeArc(domain,guide,guide,{},available,{});
        auto cursor=guide.front().Start();
        for (auto e : route) {
            Check(e.Start()==cursor && available(e),"disconnected arc or blocked face used");
            cursor=e.End();
        }
        Check(cursor==guide.back().End() && route.size()>guide.size(),"no detour through distant free faces");
        std::set<Point> retained;
        for (auto d : Direction) retained.insert(guide.back().End()+d);
        Check(TraceNativeArc(domain,guide,guide,{},available,retained).empty(),"crossed a retained rim");
        const auto isolated=std::array{guide.front().high,guide.back().high};
        Check(TraceNativeArc(domain,guide,guide,isolated,available,{}).empty(),"escaped actual frame support");
    }
    std::cout<<"PASS free detours and retained barriers in four directions"<<std::endl;
}

void SharedRows()
{
    for (int tiers : {1,2}) for (bool reversed : {false,true}) for (bool conflict : {false,true}) {
        Scene scene(tiers);
        const int x=76+2*(tiers-1),z=4*tiers;
        const auto original=scene.rims;
        CurveFootprints requests{{Box(69,79,x,81)},
            {Box(x,79,x,81),ArcAnchor{std::size_t(tiers-1),1,ArcAnchor::Region}}};
        if (conflict) requests.push_back({{{69,80}},ArcAnchor{0,0,ArcAnchor::Region}});
        if (reversed) std::ranges::reverse(requests);
        const auto edit=AvoidObstacles(scene.field,scene.rims,requests,scene.locks,&scene.water);
        if (conflict) {
            Check(!edit.blocked.empty() && edit.moved.empty(),"incompatible planes on a shared row");
            for (std::size_t i=0; i<original.size(); ++i)
                Check(original[i].Edges()==scene.rims[i].Edges(),"conflict changed a retained rim");
        } else {
            Check(edit.blocked.empty() && !edit.moved.empty(),"unresolved shared anchor");
            for (const auto& area : requests) for (auto p : area.body)
                Check(scene.field.Level(p)==z,"flexible footprint lost its fixed row");
        }
        Check(!scene.field.HasFilledLevels(),"shared contact used a filled surface");
    }
    std::cout<<"PASS exact rows on connected flexible footprints, conflict and reverse order"<<std::endl;
}

void Tiers()
{
    const auto object=Box(70,73,76,83);
    std::map<int,std::vector<RimEdge>> reference;
    for (const std::string name : {"single","stack","reverse","inside","spaced","shore","island","summit","fixed"}) {
        const bool island=name=="island" || name=="summit";
        const int count=name=="single" ? 1 : name=="shore" ? 0 : name=="island" ? 2 : 3;
        Scene scene(count,name=="spaced" ? 6 : 2,island);
        auto cells=name=="inside" ? Box(79,73,85,83) : object;
        if (name=="reverse") {
            std::ranges::reverse(cells);
            std::ranges::reverse(scene.rims);
            cells.push_back(cells.front());
        }
        if (name=="fixed") for (auto p : Box(75,57,76,103)) scene.locks[scene.field.Index(p)]=true;
        const auto original=scene.rims;
        // Remove the four columns already wholly on the intended side.
        // This leaves the same contact using only a three-cell footprint.
        auto strip=scene;
        const auto narrow=strip.Run("strip-"+name,name=="inside" ? Box(79,73,81,83) : Box(74,73,76,83));
        auto result=scene.Run(name,cells);
        Check(narrow.blocked==result.blocked && narrow.moved.size()==result.moved.size(),"strip changed displacement");
        for (std::size_t i=0; i<strip.rims.size(); ++i)
            Check(strip.rims[i].Edges()==scene.rims[i].Edges(),"strip changed original rim");
        if (name=="fixed") {
            Check(result.moved.empty() && result.blocked.size()==22,"locked cut was not refused");
            for (std::size_t i=0; i<original.size(); ++i)
                Check(scene.rims[i].Edges()==original[i].Edges(),"locked cut moved");
            continue;
        }
        Check(result.blocked.empty(),"unexpected blockage");
        for (auto p : cells) Check(scene.field.Level(p)==(name=="inside" ? 12 : 0)
            && scene.Owner(p)==int(island),"wrong side for object");
        for (std::size_t i=0; i<scene.rims.size(); ++i) {
            const auto& rim=scene.rims[i];
            if (name=="stack") reference.emplace(rim.low,rim.Edges());
            if (name=="reverse") Check(reference.at(rim.low)==rim.Edges(),"order changed result");
            if (name=="spaced" && i) {
                Check(original[i].Edges()==rim.Edges(),"unnecessary movement");
                continue;
            }
            const int depth=name=="inside" ? 2-rim.low/4 : rim.low/4+int(island && !rim.waterRegion);
            Check(std::ranges::count_if(result.moved,[&](auto d){return d.contour==i && d.depth==depth;})==39,
                "incorrect propagated footprint");
            const int wall=name=="inside" ? 77-2*depth : 79+2*depth;
            // A lake has water inside its ring, an island has water outside.
            const Point low{count ? wall-1 : wall,78},high{count ? wall : wall-1,78};
            Check(scene.field.Level(low)==rim.low && scene.field.Level(high)==rim.low+rim.heightStep
                && scene.Owner(low)==int(rim.waterRegion) && !scene.Owner(high),"wrong wall position");
        }
    }
}

void BoundTier()
{
    for (bool rising : {false,true}) for (bool locked : {false,true}) {
        Scene scene(2,4);
        const auto bound=rising ? 1u : 0u;
        const auto original=scene.rims[bound].Edges();
        CurveFootprints pad{{Box(rising ? 76 : 79,73,rising ? 76 : 79,83),
            ArcAnchor{bound,rising ? BoundaryProfile::RightLayer : BoundaryProfile::LeftLayer}}};
        const Point neighbor{rising ? 75 : 80,78};
        const int before=scene.field.Level(neighbor);
        if (locked) scene.locks[scene.field.Index(neighbor)]=true;
        MakeContourRoom(scene.field,scene.rims,pad,scene.locks,4,bound);
        Check(scene.rims[bound].Edges()==original,"replaced the owned rim during clearance");
        Check(scene.field.Level(neighbor)==(locked ? before : 4),"missing intermediate shelf or shifted a lock");
        Check(!scene.field.HasFilledLevels(),"pre-filled bound tier");
        for (auto edge : scene.rims[1-bound].Edges())
            Check(scene.field.Level(edge.high)==scene.rims[1-bound].low+4 &&
                scene.field.Level(edge.Low())==scene.rims[1-bound].low,"unsupported edge beside fixed tier");
    }
    std::cout<<"PASS bound tier, rising, falling and fixed faces\n";
}

// One or more independent objects cross the whole region. Only the
// requested cells and the surface to retain are supplied to the edit.
void ThroughCuts()
{
    for (bool island : {false,true}) for (bool vertical : {false,true})
        for (int cuts : {1,2}) for (bool pin : {false,true}) {
            HeightField field(84,84);
            CurveRegionValues wet;
            auto rims=Rectangle(0);
            if (island) {
                rims.front().waterRegion=1;
                rims.front().heightStep=0;
                auto basin=Rectangle(-9,false);
                basin.push_back(rims.front());
                wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,basin}});
            } else rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},field);
            CurveFootprints requests;
            for (int k=0; k<cuts; ++k) {
                auto patch=vertical ? Box(84+14*k,55,86+14*k,106) : Box(73,70+17*k,110,72+17*k);
                requests.push_back({std::move(patch),ArcAnchor{0,0,ArcAnchor::Region}});
            }
            const auto original=rims.front().Edges();
            std::vector<bool> locks(field.Extent()*field.Extent());
            const Point anchor{85,71};
            if (pin) locks[field.Index(anchor)]=true;
            const auto label=std::string(island ? "island" : "ridge")+(vertical ? "-v" : "-h")+std::to_string(cuts);
            if (!pin) SaveContours(label+"-before.txt",rims);
            const auto edit=AvoidObstacles(field,rims,requests,locks,&wet);
            Check(!field.HasFilledLevels(),"through cut filled ordinary cells");
            if (pin) {
                Check(edit.lockedDepth.contains(anchor) && edit.splitFrom.empty() && edit.moved.empty()
                    && rims.size()==1 && rims.front().Edges()==original,"non-atomic cut at a protected cell");
                continue;
            }
            Check(edit.blocked.empty() && rims.size()==cuts+1 && edit.splitFrom==std::vector<std::size_t>(cuts,0),
                "lost components of a through cut");
            SaveContours(label+"-after.txt",rims);
            const auto inside=[&](Point p){return island ? !wet[field.Index(p)] : field.Level(p)==4;};
            for (const auto& area : requests) for (auto p : area.body) Check(!inside(p),"cut corridor not clear");
            for (const auto& rim : rims) {
                Check(rim.closed && !rim.Edges().empty() && rim.waterRegion==int(island)
                    && rim.heightStep==(island ? 0 : 4),"lost boundary metadata");
                auto vertex=rim.Edges().back().End();
                for (const auto& e : rim.Edges()) {
                    Check(e.Start()==vertex && inside(e.high) && !inside(e.Low()),"invalid retained arc");
                    vertex=e.End();
                }
            }
            std::ranges::reverse(requests);
            const auto repeat=AvoidObstacles(field,rims,requests,locks,&wet);
            Check(repeat.moved.empty() && repeat.blocked.empty() && rims.size()==cuts+1,"unstable through cut");
            std::cout<<label<<" rings="<<rims.size()<<std::endl;
        }
}

// Cover a whole unbound loop, then repeat with a bound index, a lock
// and an outline beyond the common discardable area.
void CutReturns()
{
    for (bool water : {false,true}) for (bool far : {false,true})
        for (int width : {1,4,5}) for (bool pin : {false,true}) {
            HeightField field(84,84);
            auto rims=OutlineCellRegion(Box(74,76,99,79),!water);
            CurveRegionValues wet;
            if (water) {
                rims.front().waterRegion=1;
                rims.front().heightStep=0;
                wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,rims}});
            } else rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},field);
            const auto original=rims.front().Edges();
            const Point tip{far ? 99 : 74,77},other{far ? 74 : 99,77};
            const int x=tip.x+(far ? -width : width);
            const CurveFootprints cut{{Box(x,76,x,79),ArcAnchor{0,int(water),ArcAnchor::Region}}};
            std::vector<bool> locked(field.Extent()*field.Extent());
            if (pin) locked[field.Index(tip)]=true;
            const auto edit=AvoidObstacles(field,rims,{},locked,&wet,cut);
            const auto inside=[&](Point p){return water ? wet[field.Index(p)]!=0 : field.Level(p)==4;};
            const bool retract=!pin && 4*width<=MaximumDiscardedLoopArea;
            Check(inside(other) && inside(tip)!=retract,"lost main region or wrong tip");
            if (water && !retract) {
                Check(!edit.blocked.empty() && edit.moved.empty() && rims.front().Edges()==original,
                    "disconnected water or partial cut");
            } else {
                Check(edit.blocked.empty() && !inside({x,77}) && rims.size()==(retract ? 1u : 2u),
                    "unresolved cut or unexpected component count");
                Check(std::ssize(edit.moved)==4+(retract ? width*4 : 0),"lost swept tip history");
            }
            Check(!field.HasFilledLevels(),"cut return filled terrain");
        }
    std::cout<<"small cut returns on both sides, elevated and wet, protected and oversized passed\n";
}

// A single sweep from the original boundary surrounds a pocket. None
// of its edges belongs to an earlier ring. Bound views may not absorb it.
// No external lock is needed for a declared face already on
// the correct side. It remains part of this edit's contract.
void OccupiedReturn()
{
    for (bool water : {false,true}) for (bool far : {false,true}) {
        HeightField field(84,84);
        auto rims=OutlineCellRegion(Box(74,76,99,79),!water);
        CurveRegionValues wet;
        if (water) {
            rims.front().waterRegion=1;
            rims.front().heightStep=0;
            wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,rims}});
        } else rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},field);
        const Point seat{far ? 99 : 74,77};
        const auto x=seat.x+(far ? -2 : 2);
        const auto before=rims.front().Edges();
        const CurveFootprints faces{{{seat},ArcAnchor{0,int(!water),ArcAnchor::Region}},
            {Box(x,76,x,79),ArcAnchor{0,int(water),ArcAnchor::Region}}};
        const auto edit=AvoidObstacles(field,rims,{}, {},&wet,faces);
        if (water) {
            Check(!edit.blocked.empty() && edit.moved.empty() && rims.front().Edges()==before &&
                wet[field.Index(seat)]==1,"lost occupied water face or accepted a disconnected reach");
        } else {
            Check(edit.blocked.empty() && rims.size()==2 && field.Level(seat)==4 &&
                field.Level({x,77})==0,"retired a required terrain face with a small return");
        }
        Check(!field.HasFilledLevels(),"fixed face edit filled terrain");
    }
    std::cout<<"PASS occupied returns on both sides, water and elevated profiles\n";
}

void EnclosedReturns()
{
    for (bool water : {false,true}) for (bool bound : {false,true})
        for (bool pin : {false,true}) for (int size : {1,2,4,5}) {
            HeightField field(84,84);
            auto rims=Rectangle(0,!water);
            CurveRegionValues wet;
            if (water) {
                rims.front().waterRegion=1;
                rims.front().heightStep=0;
                wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,rims}});
            } else rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},field);
            const auto before=rims.front().Edges();
            CurveFootprints faces{{{},ArcAnchor{0,int(water),ArcAnchor::Region}}};
            for (auto p : Box(76,78,79+size,79+size)) {
                if (p.x>=79 && p.x<79+size && p.y>78 && p.y<=78+size) continue;
                faces.front().body.push_back(p);
            }
            std::vector<bool> locks(field.Extent()*field.Extent());
            locks[field.Index({79,79})]=pin;
            const auto edit=bound ? AvoidObstacles(field,std::span(rims),{},locks,&wet,faces)
                                  : AvoidObstacles(field,rims,{},locks,&wet,faces);
            const bool accept=!bound && !pin && size*size<=MaximumDiscardedLoopArea;
            const auto inside=[&](Point p){return water ? wet[field.Index(p)]!=0 : field.Level(p)==4;};
            Check(edit.blocked.empty()==accept && !field.HasFilledLevels(),"wrong enclosed return");
            Check(rims.size()==1 && rims.front().closed && inside({93,80}),"lost main region");
            if (accept) Check(edit.moved.size()==faces.front().body.size()+size*size && edit.splitFrom.empty(),
                "lost induced change or retained a new rim");
            else Check(edit.moved.empty() && rims.front().Edges()==before,"partial pocket edit");
            for (auto p : Box(76,78,79+size,79+size)) Check(inside(p)!=accept,"unaccounted pocket cell");
        }
    std::cout<<"PASS enclosed returns, both profiles, original loop, locks, area, bound view\n";
}

void CoveredLoops()
{
    // The same enclosure test applies to either orientation and owner.
    // A deck can pass over the entire face. A physical stamp cannot take
    // the last interior cell, and a partial overlap can still move.
    for (bool right : {false,true}) for (int water : {0,1}) {
        const std::array rows{RegionSpan{77,80,82},RegionSpan{78,80,81}};
        auto rings=OutlineRegionSpans(rows,right);
        rings.front().waterRegion=water;
        FixedSpace body,deck;
        std::map<Point,int> sweep;
        for (auto p : {Point{80,77},Point{81,77},Point{80,78}}) {
            Check(PreservesEnclosedFaces(rings,1,body) && PreservesEnclosedFaces(rings,1,sweep),
                "partial enclosure lost its free cells");
            sweep.emplace(p,right ? 1 : -1);
            body.Occupy(p);
            deck.OccupyOverlay(p);
        }
        Check(!PreservesEnclosedFaces(rings,1,body) && PreservesEnclosedFaces(rings,0,body)
            && PreservesEnclosedFaces(rings,1,deck),"unrelated seat consumed a whole incident face");
        Check(!PreservesEnclosedFaces(rings,1,sweep) && PreservesEnclosedFaces(rings,0,sweep),
            "a local return swept over a separate enclosed face");
        const auto& rim=rings.front();
        const auto edge=rim.Edges().front();
        const int last=static_cast<int>(rim.Edges().size())-1;
        FixedSpace wall;
        wall.Occupy(edge.high);
        wall.OccupyOverlay(edge.Low());
        Check(LeavesOrdinaryArcs(rim,{1,last},wall),"deck blocked an exposed face");
        wall.overlays.clear();
        Check(!LeavesOrdinaryArcs(rim,{1,last},wall) && LeavesOrdinaryArcs(rim,{last,last+1},wall)
            && LeavesOrdinaryArcs(rim,{0,1},wall),"ordinary return trapped between two frames or cut order changed");
    }
    for (bool island : {false,true}) for (bool bound : {false,true})
        for (bool pin : {false,true}) for (int width : {2,5}) {
            HeightField field(84,84);
            std::vector<RegionSpan> shape;
            for (int y=76; y<80; ++y) shape.push_back({y,80,80+width});
            auto rims=OutlineRegionSpans(shape,true);
            CurveRegionValues wet;
            if (island) {
                rims.front().heightStep=0;
                rims.front().waterRegion=1;
                auto basin=Rectangle(-9,false);
                basin.push_back(rims.front());
                wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,basin}});
            } else rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},field);
            const auto original=rims.front().Edges();
            std::vector<bool> locks(field.Extent()*field.Extent());
            locks[field.Index({81,78})]=pin;
            const CurveFootprints cells{{Box(80,76,79+width,79),ArcAnchor{0,0,ArcAnchor::Region}}};
            const auto edit=bound ? AvoidObstacles(field,std::span(rims),cells,locks,&wet)
                                  : AvoidObstacles(field,rims,cells,locks,&wet);
            const bool allowed=!pin && !bound && width==2;
            Check(!field.HasFilledLevels() && edit.blocked.empty()==allowed,"incorrect full-loop exchange");
            if (allowed) Check(rims.empty() && edit.retired==std::vector<std::size_t>{0}
                && edit.moved.size()==cells.front().body.size(),"fully covered loop retained");
            else Check(rims.size()==1 && rims.front().Edges()==original && edit.retired.empty()
                && edit.moved.empty(),"lost protected or bound loop");
            for (auto cell : cells.front().body)
                Check((island ? wet[field.Index(cell)]!=0 : field.Level(cell)==0)==allowed,"partial exchange");
        }
    std::cout<<"fully covered loops, dry/island, signed ownership, locks and size passed\n";
}

// Removing one exposed station can detach an unchanged arm along a
// stepped map edge. None of its surviving edges belongs to the cut.
void DetachedTips()
{
    int kept=0,receded=0,blocked=0;
    for (int sx:{-1,1}) for (int sy:{-1,1}) for (bool shore:{false,true})
        for (int sign:{-1,1}) for (int length:{1,2,4,6}) for (bool pin:{false,true}) {
            constexpr int n=92;
            HeightField map(n,n);
            const int limit=sx!=sy ? n-1 : sx>0 ? 3*n : -n-1;
            const int x=n+sx*(n/2);
            const Point anchor{x,sy*(limit-sx*x)};
            const auto at=[&](int t,int j) {
                return anchor+Point{sign*sy*t-sx*j,-sign*sx*t};
            };
            Check(map.Contains(anchor) && !map.Contains(at(0,-1)),"test missed outer row");
            Cells body;
            for (int t=0;t<=length+16;++t)
                for (int j=-8;j<=(t<=length ? 0 : 10);++j) body.push_back(at(t,j));
            const auto ring=OutlineCellRegion(body,true);
            CurveRegionValues wet;
            auto rims=ClipContourToMap(map,ring.front(),shore ? 1 : 0);
            if (shore) {
                std::vector<RegionSpan> lake;
                for (int y=1;y<2*n;++y) lake.push_back({y,1,2*n});
                auto water=OutlineRegionSpans(lake,false);
                water.push_back(ring.front());
                wet=CurveRegionValues(map.Extent(),std::array{CurveRegionSource{1,water}});
            } else rims=DescribeRegionLevels({{},RegionGuide{0,4,ring}},map);
            Check(rims.size()==1 && !rims.front().closed,"invalid clipped strip");
            std::vector<bool> locks(std::size_t(map.Extent())*map.Extent());
            locks[map.Index(anchor)]=pin;
            const CurveFootprints cut{{{at(length,0)},ArcAnchor{0,0,ArcAnchor::Region}}};
            const auto edit=AvoidObstacles(map,rims,cut,locks,&wet,{},MapEnds(rims));
            const auto inside=[&](Point p){return shore ? !wet[map.Index(p)] : map.Level(p)==4;};
            // A body also claims its adjacent clearance. The closest
            // locked point is inside that claim, so no cut may publish.
            if (pin && length==1) {
                Check(!edit.blocked.empty() && edit.moved.empty() && rims.size()==1 &&
                    inside(anchor) && inside(at(length,0)),"consumed a pinned end");
                ++blocked;
                continue;
            }
            Check(edit.blocked.empty() && inside(at(length+8,4)) && !inside(at(length,0)),
                "failed to cut exterior arm");
            Check(inside(anchor)==pin && rims.size()==(pin ? 2u : 1u),"wrong detached tip");
            Check(!map.HasFilledLevels() && !edit.perimeter.empty(),"missing perimeter transaction");
            std::set<Point> lost;
            for (auto p:body) if (map.Contains(p) && !inside(p)) lost.insert(p);
            for (const auto& move:edit.moved)
                Check(lost.erase(move.at)==1,"unrelated or duplicate sweep at frame");
            Check(lost.empty(),"lost a swept point at frame");
            ++(pin ? kept : receded);
        }
    std::cout<<"detached tips "<<receded<<" receded, "<<kept<<" protected, "
        <<blocked<<" blocked"<<std::endl;
}

// A corner of a larger ring can be the only part inside the diamond.
// The perimeter closes the swallowed tip, never a native edge.
void CoveredTips()
{
    for (bool island : {false,true}) for (bool bound : {false,true}) for (bool pin : {false,true})
        for (int size : {1,3,6}) {
            HeightField field(84,84);
            const Point corner{35+size,49};
            const auto points=Box(28,40,corner.x,corner.y);
            const auto ring=OutlineCellRegion(points,true);
            CurveRegionValues wet;
            auto rims=ClipContourToMap(field,ring.front(),island ? 1 : 0);
            if (island) {
                std::vector<RegionSpan> rows;
                for (int y=35; y<=60; ++y) rows.push_back({y,20,56});
                auto lake=OutlineRegionSpans(rows,false);
                lake.push_back(ring.front());
                wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,lake}});
            } else rims=DescribeRegionLevels({{},RegionGuide{0,4,ring}},field);
            Check(rims.size()==1 && !rims.front().closed,"invalid starting corner");
            const auto original=rims.front().Edges();
            std::vector<bool> locks(field.Extent()*field.Extent());
            locks[field.Index(corner)]=pin;
            CurveFootprints cells{{{},ArcAnchor{0,0,ArcAnchor::Region}}};
            for (auto p : points) if (field.Contains(p)) cells.front().body.push_back(p);
            const auto free=MapEnds(rims);
            const auto edit=bound ? AvoidObstacles(field,std::span(rims),cells,locks,&wet,{},free)
                                  : AvoidObstacles(field,rims,cells,locks,&wet,{},free);
            const bool allowed=!bound && !pin && size!=6;
            Check(!field.HasFilledLevels() && edit.blocked.empty()==allowed,"incorrect tip exchange");
            if (allowed) Check(rims.empty() && edit.retired==std::vector<std::size_t>{0}
                && edit.moved.size()==cells.front().body.size() && !edit.perimeter.at(0).empty(),"missing covered tip");
            else Check(rims.size()==1 && rims.front().Edges()==original && edit.retired.empty()
                && edit.moved.empty(),"lost protected tip");
            for (auto c : cells.front().body)
                Check((island ? wet[field.Index(c)]!=0 : field.Level(c)==0)==allowed,"partial tip");
        }
    std::cout<<"PASS 24 clipped tips, dry/island, small/oversized, locks and binding"<<std::endl;
}

void Multiple()
{
    Scene valley(3);
    auto cuts=Box(72,88,76,91);
    for (int y=68; y<=72; ++y) for (int x=68; x<=80-std::abs(y-70); ++x) cuts.push_back({x,y});
    Check(valley.field.Level({80,70})==12,"missing top tier");
    Check(valley.Run("valley",cuts).blocked.empty(),"disjoint incisions");
    valley.Section(70,83,3);
    valley.Section(80,76,3);
    valley.Section(89,79,3);
    for (bool conflict : {false,true}) {
        Scene scene(3);
        auto cells=Box(70,68,76,72);
        for (auto p : Box(79,87,85,91)) cells.push_back(p);
        if (conflict) for (int x : {75,76}) scene.locks[scene.field.Index({x,70})]=true;
        auto result=scene.Run(conflict ? "partial" : "bidirectional",cells);
        Check(result.blocked.size()==(conflict ? 2u : 0u),"unrelated conflict");
        scene.Section(70,conflict ? 76 : 79,3);
        scene.Section(89,73,3);
    }
    for (int shift : {0,1}) {
        Scene scene(1);
        Cells strips;
        for (int x : {74,77}) for (int y=73; y<=83; ++y) strips.push_back({x+shift,y});
        auto wide=scene;
        auto pair=Box(72+shift,73,74+shift,83);
        for (auto p : Box(77+shift,73,79+shift,83)) pair.push_back(p);
        const auto both=wide.Run(shift ? "strip-offset" : "strip-opposite",pair);
        auto result=scene.Run(shift ? "offset" : "opposite",strips);
        Check(result.blocked.empty() && result.moved.empty()==!shift,"wrong shared clearance");
        Check(both.blocked.empty() && wide.rims.front().Edges()==scene.rims.front().Edges(),
            "width changed the needed clearance");
        for (int y=73; y<=83; ++y) scene.Section(y,76+shift,1);
    }
    Scene shelves(3,2,false,83);
    auto objects=Box(74,68,76,72);
    for (auto p : Box(74,88,76,92)) objects.push_back(p);
    const auto both=shelves.Run("strip-two-cuts",objects);
    Check(both.blocked.empty(),"multiple incisions blocked");
    shelves.Section(70,79,3);
    shelves.Section(77,76,3);
    shelves.Section(90,79,1);
    for (const auto& move : both.moved)
        Check(move.at.y<83 || (!move.depth && !move.contour),"unnecessary motion of a remote shelf");
}

// A high island, a narrow intervening water band and the outer bank.
// The other plateau supplies a real but unrelated 4 -> 0 adjacency.
struct NarrowBasin {
    HeightField field{84,84};
    CurveRegionValues water;
    std::vector<Contour> rims;

    explicit NarrowBasin(bool reverse) {
        auto inner=Rectangle(0),outer=Rectangle(-3,false);
        auto remote=OutlineCellRegion(Box(117,78,122,86),true);
        rims=DescribeRegionLevels({{0,0,{}},{0,4,inner},{0,4,remote}},field);
        auto basin=outer;
        basin.push_back(inner.front());
        water=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,basin}});
        for (auto& rim : rims) if (rim.Edges().size()==inner.front().Edges().size()) rim.waterRegion=1;
        rims.emplace_back(0,true,outer.front().Edges(),1,0);
        if (reverse) std::ranges::reverse(rims);
    }
};

ArcAnchor BasinArm(std::span<const Contour> rims,bool inward,bool through)
{
    const auto rim=std::ranges::find_if(rims,[&](const auto& r) {
        return r.waterRegion && (r.heightStep==0)==inward;
    });
    Check(rim!=rims.end(),"missing interface at basin");
    return {std::size_t(rim-rims.begin()),1,through ? ArcAnchor::Through : ArcAnchor::Region};
}

void DirectedSweep()
{
    for (bool inward : {false,true}) for (bool reverse : {false,true}) for (bool locked : {false,true}) {
        auto [field,water,rims]=NarrowBasin(reverse);
        const CurveFootprints faces{{Box(inward ? 73 : 70,76,inward ? 78 : 75,83),
            BasinArm(rims,inward,true)}};
        std::vector<bool> locks(field.Extent()*field.Extent());
        if (locked) locks[field.Index({inward ? 77 : 71,80})]=true;
        const auto original=rims;
        const auto result=AvoidObstacles(field,rims,{},locks,&water,faces);
        if (locked) {
            Check(!result.blocked.empty() && result.moved.empty(),"overrode locked intermediate side");
            for (std::size_t i=0; i<rims.size(); ++i)
                Check(rims[i].Edges()==original[i].Edges(),"partial move at locked intermediate side");
        } else {
            Check(result.blocked.empty() && !result.moved.empty(),"remote adjacency displaced local side");
            for (auto p : faces.front().body) Check(field.Level(p)==(inward ? 0 : 4) && !water[field.Index(p)],"missing directed surface");
            for (int x : {inward ? 79 : 69,inward ? 80 : 68})
                Check(water[field.Index({x,80})]==1,"lost intervening water");
        }
        Check(!field.HasFilledLevels(),"directed displacement filled terrain");
    }
    std::cout<<"PASS ordered sides in both directions with a remote shortcut and locked bank"<<std::endl;
}

// A flat request has no explicit opposite face. The interface it
// actually reaches has priority over a shorter route elsewhere.
void AdjacentSweep()
{
    for (bool inward : {false,true}) for (bool reverse : {false,true}) for (bool locked : {false,true})
        for (int depth : {0,1,2}) for (bool directed : {false,true}) {
        auto [field,water,rims]=NarrowBasin(reverse);
        const int shift=inward ? depth : -depth;
        const int station=(inward ? 73 : 75)+shift;
        const CurveFootprints cells{{Box(station,77,station,83),BasinArm(rims,inward,directed)}};
        std::vector<bool> locks(field.Extent()*field.Extent());
        if (locked) locks[field.Index({inward ? 76 : 72,80})]=true;
        const auto before=rims;
        const auto result=AvoidObstacles(field,rims,cells,locks,&water);
        if (locked) {
            Check(!result.blocked.empty() && result.moved.empty(),"lost lock on local opposing rim");
            for (std::size_t i=0; i<rims.size(); ++i)
                Check(rims[i].Edges()==before[i].Edges(),"partial edit on local opposing rim");
        } else {
            Check(result.blocked.empty() && !result.moved.empty(),"local opposing rim ignored");
            for (const auto& rim : rims) for (auto e : rim.Edges()) {
                Check(field.Level(e.high)==rim.low+rim.heightStep && field.Level(e.Low())==rim.low,
                    "invalid chain of moving faces");
                Check(!water[field.Index(e.high)] && water[field.Index(e.Low())]==int(rim.waterRegion),
                    "invalid chain of moving banks");
            }
            for (int x : {inward ? 76 : 72,inward ? 77 : 71})
                Check(water[field.Index({x+shift,80})]==1,"lost actual intervening surface");
            for (int x=73+std::min(0,shift); x<=75+std::max(0,shift); ++x)
                Check(field.Level({x,80})==(inward ? 0 : 4) && !water[field.Index({x,80})],
                    "incomplete flat occupancy");
        }
        Check(!field.HasFilledLevels(),"flat propagation filled terrain");
    }
    std::cout<<"PASS 48 flat and directed sweeps, depths 0/1/2, despite a remote adjacency"<<std::endl;
}

// A flat object can extend past both sides of a narrow strip. Every
// direct layer in the displaced band must yield, even if there is a
// shortcut to the same height in another part of the map.
void DeepSweep()
{
    for (bool inward : {false,true}) for (bool reverse : {false,true}) for (bool locked : {false,true}) {
        auto [field,water,rims]=NarrowBasin(reverse);
        const int end=inward ? 80 : 68,delta=inward ? 1 : -1;
        const CurveFootprints cells{{Box(inward ? 73 : end,77,inward ? end : 75,83),
            BasinArm(rims,inward,false)}};
        std::vector<bool> locks(field.Extent()*field.Extent());
        if (locked) locks[field.Index({end+delta,80})]=true;
        const auto before=rims;
        const auto result=AvoidObstacles(field,rims,cells,locks,&water);
        if (locked) {
            Check(!result.blocked.empty() && result.moved.empty(),"moved locked far bank");
            Check(rims.size()==before.size(),"partial edit changed ring count");
            for (std::size_t i=0; i<rims.size(); ++i)
                Check(rims[i].Edges()==before[i].Edges(),"partial edit crossed locked far bank");
        } else {
            Check(result.blocked.empty() && !result.moved.empty(),"lost deep propagation");
            for (auto p : cells.front().body)
                Check(field.Level(p)==(inward ? 0 : 4) && !water[field.Index(p)],"incomplete deep occupancy");
            for (int dx : {3,4}) Check(water[field.Index({end+dx*delta,80})]==1,"lost far intervening surface");
        }
        Check(!field.HasFilledLevels(),"deep propagation filled terrain");
    }
    std::cout<<"PASS deep opposing sweeps and locked far banks in both orders"<<std::endl;
}

// A second high bank exists on the same water owner but the high
// ground by this footprint is inland. One dry row separates the two
// actual surfaces. The distant water cliff is not an intervening rim.
void SeparatedFaces()
{
    for (int side=0; side<4; ++side) for (bool locked : {false,true}) {
        HeightField field(84,84);
        const auto d=Direction[side];
        const auto at=[&](int x,int y) {return Point{84+x*d.y+y*d.x,84-x*d.x+y*d.y};};
        const auto ring=[&](int left,int top,int right,int bottom,bool high) {
            auto cells=Box(left,top,right,bottom);
            for (auto& p : cells) p=at(p.x,p.y);
            return OutlineCellRegion(cells,high).front();
        };
        auto inland=ring(-8,-12,8,-2,true);
        auto remote=ring(-5,12,5,19,true);
        auto outer=ring(-25,0,25,25,false);
        DescribeRegionLevels({{},{0,4,{inland}},{0,4,{remote}}},field);
        remote.waterRegion=outer.waterRegion=1;
        outer.heightStep=0;
        std::vector<Contour> banks{outer,remote};
        CurveRegionValues water(field.Extent(),std::array{CurveRegionSource{1,banks}});
        const auto original=banks;
        std::vector<bool> locks(field.Extent()*field.Extent());
        const Point p=at(0,0);
        if (locked) locks[field.Index(p)]=true;
        const CurveFootprints cells{{{p},ArcAnchor{0,1,ArcAnchor::Region}}};
        const auto edit=AvoidObstacles(field,banks,cells,locks,&water);
        if (locked) {
            Check(!edit.blocked.empty() && edit.moved.empty() && banks.front().Edges()==original.front().Edges(),
                "moved locked bank at dry gap");
        } else {
            Check(edit.blocked.empty() && !edit.moved.empty() && !water[field.Index(p)],"remote bank spanned dry gap");
            Check(!water[field.Index(at(0,-1))] && !field.Level(at(0,-1)) && field.Level(at(0,-2))==4
                && banks.back().Edges()==original.back().Edges(),"displaced separated surfaces");
        }
        Check(!field.HasFilledLevels(),"filled ground at dry gap");
    }
    std::cout<<"PASS actual separation despite a remote bank, four orientations, open and locked"<<std::endl;
}

// Two independent rims have identical values on both sides. Request
// only the advancing face. The opposite side is free to move or locked.
void FacingRims()
{
    const auto ring=[](int first,int past) {
        std::vector<RegionSpan> rows;
        for (int y=68; y<96; ++y) rows.push_back({y,first,past});
        return OutlineRegionSpans(rows,true).front();
    };
    for (bool shore : {false,true}) for (bool reverse : {false,true})
        for (bool flat : {false,true}) for (bool locked : {false,true}) for (int gap : {-3,-1,0,1,2}) {
            HeightField field(84,84);
            CurveRegionValues water;
            std::vector<Contour> rims{ring(68,82),ring(86,100)};
            if (shore) {
                auto basin=Rectangle(-11,false);
                for (auto& rim : rims) {
                    rim.waterRegion=1;
                    rim.heightStep=0;
                    basin.push_back(rim);
                }
                water=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,basin}});
            } else rims=DescribeRegionLevels({{0,0,{}},{0,4,rims}},field);
            if (reverse) std::ranges::reverse(rims);
            const auto initial=rims;
            const Point pin{86,80};
            std::vector<bool> locks(field.Extent()*field.Extent());
            if (locked) locks[field.Index(pin)]=true;
            const CurveFootprints faces{{Box(flat ? 80 : 82,76,85-gap-(flat ? 2 : 0),84),
            ArcAnchor{std::size_t(reverse),1}}};
            const auto result=flat ? AvoidObstacles(field,rims,faces,locks,&water)
                : AvoidObstacles(field,rims,std::span<const CurveFootprint>{},locks,&water,faces);
            Check(!field.HasFilledLevels(),"sweep filled ordinary ground");
            if (locked && gap<2) {
                Check(result.moved.empty() && result.lockedDepth.at(pin)==1,"lost lock on opposite rim");
                for (int i=0; i<2; ++i) Check(rims[i].Edges()==initial[i].Edges(),"partial sweep at lock");
            } else {
                Check(result.blocked.empty() && !result.moved.empty(),"independent faces merged");
                Check((initial[!reverse].Edges()==rims[!reverse].Edges())==(gap==2),"wrong peer affected");
                for (int x=80; x<=89; ++x) {
                    const Point p{x,80};
                    const bool inside=shore ? !water[field.Index(p)] : field.Level(p)==4;
                    Check(inside==(x<=85-gap || x>=88-gap),"lost one of the two native faces");
                }
            }
        }
    std::cout<<"facing rims flat/seam, dry/shore, reversed, -3..2 free rows, locked/unlocked passed\n";
}

// In one corridor two raised islands must separate, in a second
// corridor two depressions must separate. The moves on the common
// pair of surfaces have opposite dependencies.
void OppositeCorridors()
{
    const auto box=[](int x,int y,int w,int h,bool right) {
        std::vector<RegionSpan> rows;
        for (int row=y; row<y+h; ++row) rows.push_back({row,x,x+w});
        return OutlineRegionSpans(rows,right).front();
    };
    for (bool shore : {false,true}) for (bool reverse : {false,true}) {
        HeightField ground(84,84);
        CurveRegionValues wet;
        std::vector<Contour> rims{box(62,55,17,20,!shore),box(83,55,17,20,!shore),box(56,85,54,31,!shore),
            box(62,91,17,18,shore),box(83,91,17,18,shore)};
        if (shore) {
            wet=CurveRegionValues(ground.Extent(),std::array{CurveRegionSource{1,rims}});
            for (auto& rim : rims) { rim.waterRegion=1; rim.heightStep=0; }
        } else rims=DescribeRegionLevels({{0,0,{}},{0,4,rims}},ground);
        if (reverse) std::ranges::reverse(rims);
        CurveFootprints faces;
        for (int i : {0,1}) {
            const std::size_t source=i ? 3 : 0;
            faces.push_back({Box(79,62+35*i,82,68+35*i),
                ArcAnchor{reverse ? rims.size()-1-source : source,int(bool(i)==shore)}});
        }
        const auto result=AvoidObstacles(ground,rims,{}, {},&wet,faces);
        Check(result.blocked.empty() && !result.moved.empty(),"remote movements form an artificial cycle");
        for (int y : {65,100}) for (int x=78; x<=86; ++x) {
            const Point p{x,y};
            const bool filled=shore ? wet[ground.Index(p)]!=0 : ground.Level(p)==4;
            Check(filled==((y==65)==(x<=82 || x>=85)),"remote exchange lost a facing side");
        }
        Check(!ground.HasFilledLevels(),"corridor edit filled levels");
    }
}

// The incoming arm and the tip beside it face the same direction.
// A transverse sweep would close the mouth of the bay. An unrelated
// request on the same ring must remain an independent local edit.
void ReturningCorners()
{
    for (bool shore : {false,true}) for (bool reverse : {false,true}) for (bool lock : {false,true}) {
        HeightField ground(84,84);
        CurveRegionValues wet;
        std::vector<RegionSpan> rows;
        for (int y=70; y<80; ++y) rows.push_back({y,78,93});
        for (int y=80; y<96; ++y) rows.push_back({y,70,101});
        auto rims=OutlineRegionSpans(rows,false);
        if (shore) {
            rims.front().waterRegion=1;
            rims.front().heightStep=0;
            wet=CurveRegionValues(ground.Extent(),std::array{CurveRegionSource{1,rims}});
        } else {
            rims.push_back(Rectangle(-10).front());
            rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},ground);
        }
        const auto at=[&](int x,int y){return Point{reverse ? 170-x : x,y};};
        const RimEdge root{at(95,79),2};
        const auto it=std::ranges::find_if(rims,[&](const Contour& r){return std::ranges::find(r.Edges(),root)!=r.Edges().end();});
        Check(it!=rims.end(),"missing root of returning corner");
        const auto id=std::size_t(it-rims.begin());
        const auto before=it->Edges();
        std::vector<bool> locks(ground.Extent()*ground.Extent());
        locks[ground.Index(at(77,79))]=lock;
        CurveFootprints faces{{{},ArcAnchor{id,1,ArcAnchor::Arm,root}}};
        for (int x=77; x<=95; ++x) for (int y=80; y<=83; ++y)
            faces.front().body.push_back(at(x,y));
        faces.front().body.push_back(at(70,92));
        const auto projected=DisplacedArcs(ground,rims,{},&wet,faces);
        const auto covers=[&](Point p) -> std::optional<BoundarySurfaceCell> {
            for (const auto& area : projected) if (std::ranges::find(area.body,p)!=area.body.end()) {
                const auto& rim=rims[area.anchor->curve];
                return ProfileFor(rim).SurfaceForSide(rim,area.anchor->side);
            }
            return {};
        };
        Check(covers(at(77,79))==BoundarySurfaceCell{0,int(shore)} && !covers(at(69,92)),
            "wrong propagated corner or independent pocket");
        Check(rims[id].Edges()==before && !ground.HasFilledLevels()
            && (shore ? !wet[ground.Index(at(77,79))] : ground.Level(at(77,79))==4),
            "survey changed an owner or attachment");
        const auto edit=AvoidObstacles(ground,rims,{},locks,&wet,faces);
        Check(!ground.HasFilledLevels(),"painted returning corner");
        if (lock) {
            Check(!edit.blocked.empty() && edit.moved.empty() && rims[id].Edges()==before,"lost locked return");
            continue;
        }
        const auto low=[&](Point p){return shore ? wet[ground.Index(p)]!=0 : !ground.Level(p);};
        Check(edit.blocked.empty() && rims[id].closed && low(at(77,79)) && low(at(85,74)) && low(at(85,89))
            && !low(at(69,92)) && std::ranges::none_of(faces.front().body,low),
            "missed returning corner or moved independent contact");
    }
    std::cout<<"PASS parallel contact normals, independent pocket and locked corner on wet and dry rings\n";
}

std::vector<Contour> PassageRims(HeightField& ground,CurveRegionValues& wet,bool shore,const std::vector<RegionSpan>& rows)
{
    auto rims=OutlineRegionSpans(rows,false);
    if (shore) {
        rims.front().waterRegion=1;
        rims.front().heightStep=0;
        wet=CurveRegionValues(ground.Extent(),std::array{CurveRegionSource{1,rims}});
    } else {
        rims.push_back(Rectangle(-10).front());
        rims=DescribeRegionLevels({{},RegionGuide{0,4,rims}},ground);
    }
    return rims;
}

void OppositeArms()
{
    for (bool shore : {false,true}) for (bool reverse : {false,true}) for (bool lock : {false,true}) {
        HeightField ground(84,84);
        CurveRegionValues wet;
        std::vector<RegionSpan> rows;
        for (int y=70; y<96; ++y) rows.push_back({y,75,86});
        auto rims=PassageRims(ground,wet,shore,rows);
        const RimEdge source{{reverse ? 86 : 74,84},reverse ? 3 : 1};
        const auto found=std::ranges::find_if(rims,[&](const auto& r) {
            return std::ranges::find(r.Edges(),source)!=r.Edges().end();
        });
        Check(found!=rims.end(),"missing original bank");
        const auto id=std::size_t(found-rims.begin());
        const auto old=found->Edges();
        const auto pos=[&](int i){return Point{source.high.x+(reverse ? -i : i),84};};
        std::vector<bool> locks(ground.Extent()*ground.Extent());
        locks[ground.Index(pos(12))]=lock;
        CurveFootprints row{{{},ArcAnchor{id,1,ArcAnchor::Arm,source}}};
        for (int i=0; i<10; ++i)
            for (int y=-1; y<=1; ++y) row.front().body.push_back(pos(i)+Point{0,y});
        const auto edit=AvoidObstacles(ground,rims,row,locks,&wet);
        Check(!ground.HasFilledLevels(),"painted a returning arm");
        if (lock) {
            Check(edit.moved.empty() && !edit.blocked.empty() && rims[id].Edges()==old,"pushed locked arm");
            continue;
        }
        Check(edit.blocked.empty() && !edit.moved.empty() && rims[id].closed,"returning arm could not yield");
        for (int i=0; i<=15; ++i) {
            const bool low=shore ? wet[ground.Index(pos(i))]!=0 : !ground.Level(pos(i));
            Check(low==(i==12 || i==13),"lost channel between opposite arms");
        }
    }
    std::cout<<"PASS returning dry and wet arms, both directions with and without a lock\n";
}

// A fixed body crosses the full width of a cut. The opposite arm
// yields into free ground. A pinned cell beyond the native faces
// limits the recovered width without invalidating the fixed body.
// Two seats facing across a channel. The first one is identified
// by its actual source, or by its attachment to an unbound bank.
// The second one must not travel with the first when that bank yields.
void IndependentSeats()
{
    int passed=0;
    for (bool shore : {false,true}) for (bool named : {false,true})
    for (bool turn : {false,true}) for (bool reverse : {false,true})
    for (bool order : {false,true}) for (bool pin : {false,true}) {
        if (!shore && !named) continue; // an ordinary dry cut may split
        HeightField ground(84,84);
        const auto at=[&](int x,int y) {
            const int a=84+(reverse ? -x : x),b=84+y;
            return turn ? Point{b,a} : Point{a,b};
        };
        std::vector<RegionSpan> rows;
        const auto a=at(0,-16),b=at(3,16);
        for (int y=std::min(a.y,b.y); y<=std::max(a.y,b.y); ++y)
            rows.push_back({y,std::min(a.x,b.x),std::max(a.x,b.x)+1});
        CurveRegionValues wet;
        auto rims=PassageRims(ground,wet,shore,rows);
        if (order) std::ranges::reverse(rims);
        const RimEdge origin{at(-1,0),turn ? (reverse ? 0 : 2) : (reverse ? 3 : 1)};
        const auto bank=std::ranges::find_if(rims,[&](const auto& c) {
            return std::ranges::find(c.Edges(),origin)!=c.Edges().end();
        });
        Check(bank!=rims.end(),"missing original attachment");
        const int level=shore ? 0 : 4;
        const ArcAnchor local{std::size_t(bank-rims.begin()),1,ArcAnchor::Region};
        CurveFootprints seats{{{},named ? ArcAnchor{local.curve,1,ArcAnchor::Arm,origin} : local},{{},local}};
        for (int y=-1; y<=1; ++y) {
            for (int x=-2; x<=2; ++x) seats[0].body.push_back(at(x,y));
            for (int x=9; x<=10; ++x) seats[1].body.push_back(at(x,y));
        }
        if (order) std::ranges::reverse(seats);
        const auto before=rims;
        std::vector<bool> locks(ground.Extent()*ground.Extent());
        locks[ground.Index(at(4,0))]=pin;
        const auto result=AvoidObstacles(ground,rims,seats,locks,&wet);
        Check(!ground.HasFilledLevels(),"painted a seat while moving the opposite arm");
        if (pin) {
            Check(!result.blocked.empty() && result.moved.empty() && before.size()==rims.size(),
                "crossed a locked approach");
            for (std::size_t i=0; i<before.size(); ++i)
                Check(before[i].Edges()==rims[i].Edges(),"rejected edit leaked part of a curve");
        } else {
            Check(result.blocked.empty() && !result.moved.empty(),"could not carry an independent seat");
            for (const auto& area : seats) for (auto p : area.body)
                Check(ground.Level(p)==level && (!shore || !wet[ground.Index(p)]),
                    "a facing bank displaced another seat");
            for (int y=-1; y<=1; ++y) {
                int gap=0;
                for (int x=3; x<9; ++x)
                    gap+=shore ? wet[ground.Index(at(x,y))]!=0 : ground.Level(at(x,y))==0;
                Check(gap>=2,"lost the two opposed native faces");
            }
        }
        ++passed;
    }
    std::cout<<"PASS "<<passed<<" independent seats, directions, order and pinning\n";
}

void SweptPassages()
{
    for (bool shore : {false,true}) for (bool reverse : {false,true})
        for (int width : {3,5,7}) for (bool limited : {false,true}) {
            HeightField ground(84,84);
            CurveRegionValues wet;
            std::vector<RegionSpan> strip;
            for (int y=68; y<98; ++y) strip.push_back({y,78,78+width});
            auto rims=PassageRims(ground,wet,shore,strip);
            const RimEdge edge{{reverse ? 78+width : 77,84},reverse ? 3 : 1};
            const auto it=std::ranges::find_if(rims,[&](const auto& rim){
                return std::ranges::find(rim.Edges(),edge)!=rim.Edges().end();
            });
            Check(it!=rims.end(),"missing approach to test passage");
            const auto at=[&](int i) { return Point{edge.high.x+(reverse ? -i : i),84}; };
            CurveFootprints seats{{{},ArcAnchor{std::size_t(it-rims.begin()),1,ArcAnchor::Arm,edge}}};
            for (int i=0; i<=width+1; ++i) for (int j=-2; j<=2; ++j)
                seats.front().body.push_back(at(i)+Point{0,j});
            std::vector<bool> locks(ground.Extent()*ground.Extent());
            const int first=width+4;
            if (limited) for (int j=-8; j<=8; ++j) locks[ground.Index(at(first+2)+Point{0,j})]=true;
            const auto required=DisplacedArcs(ground,rims,seats,&wet,{});
            const auto atRisk=[&](Point p) {
                return std::ranges::any_of(required,[&](const auto& area) {
                return std::ranges::find(area.body,p)!=area.body.end();
            });
            };
            Check(atRisk(at(first)) && atRisk(at(first+1)) && !atRisk(at(first+2)),
                "optional width displaced an independent fixed structure");
            const auto edit=AvoidObstacles(ground,rims,seats,locks,&wet);
            Check(edit.blocked.empty() && !ground.HasFilledLevels(),"passage displacement rejected");
            for (int i=0; i<=first+width; ++i) {
                const auto q=at(i);
                const bool low=shore ? wet[ground.Index(q)]!=0 : ground.Level(q)==0;
                Check(low==(i>=first && i<first+(limited ? 2 : width)),"wrong section after a through sweep");
            }
        }
    std::cout<<"PASS swept dry and wet passages, variable widths, free and constrained"<<std::endl;
}

// Either landing alone leaves a route around the island. Together they
// must make room on the facing rim before the two passages can close.
void JoinedClearance()
{
    for (bool turn : {false,true}) for (bool reverse : {false,true}) for (bool pair : {false,true}) {
        HeightField field(84,84);
        const auto at=[&](int x,int y) { return turn ? Point{84+y,84+x} : Point{84+x,84+y}; };
        std::vector<Contour> rims;
        for (int span : {16,12}) {
            std::vector<RegionSpan> strip;
            for (int y=-span; y<=span; ++y) strip.push_back({84+y,84-span,85+span});
            auto& arc=rims.emplace_back(OutlineRegionSpans(strip,span==12).front());
            arc.waterRegion=1;
            arc.heightStep=0;
        }
        if (reverse) std::ranges::reverse(rims);
        CurveRegionValues wet(field.Extent(),std::array{CurveRegionSource{1,rims}});
        const ArcAnchor landing{0,1,ArcAnchor::Region};
        CurveFootprints seats{{{at(14,0)},landing}};
        if (pair) seats.push_back({{at(-14,0)},landing});
        if (reverse) std::ranges::reverse(seats);
        const auto result=AvoidObstacles(field,rims,seats,{},&wet);
        Check(!field.HasFilledLevels() && result.blocked.empty() && !result.moved.empty(),"coupled passage rejected");
        for (const auto& area : seats) for (auto p : area.body) Check(!wet[field.Index(p)],"landing flooded");
        const auto source=at(0,-14),far=at(0,14);
        Check(wet[field.Index(source)] && wet[field.Index(far)],"lost opposite pools");
        Cells queue{source};
        std::set<Point> reached{source};
        for (std::size_t i=0; i<queue.size(); ++i) for (auto step : Direction) {
            const auto q=queue[i]+step;
            if (field.Contains(q) && wet[field.Index(q)] && reached.insert(q).second) queue.push_back(q);
        }
        Check(reached.contains(far),"landing cuts jointly severed a passage");
    }
    std::cout<<"PASS single and paired landings in both axes and orders"<<std::endl;
}

void PocketAtLanding()
{
    for (bool reverse : {false,true}) for (int x : {77,79}) {
        HeightField field(84,84);
        auto rings=Rectangle(0);
        const std::array<RegionSpan,1> hole{{{84,x,x+1}}};
        rings.push_back(OutlineRegionSpans(hole,false).front());
        auto rims=DescribeRegionLevels({{0,0,{}},{0,4,rings}},field);
        if (reverse) std::ranges::reverse(rims);
        const Point flat{x,83};
        std::vector<bool> locks(field.Extent()*field.Extent());
        locks[field.Index(flat)]=true;
        const CurveFootprints request{{{flat},ArcAnchor{std::size_t(reverse),1}}};
        const auto result=AvoidObstacles(field,rims,request,locks);
        Check(result.blocked.empty() && rims.size()==1 && field.Level({x,84})==4 &&
            field.Level(flat)==4 && rims.front().closed && (x==79 ? rims.front().Edges()==rings.front().Edges() : field.Level({75,83})==4),"pocket displaced its own bank");
    }
}

// A sweep towards a diagonal edge can strand the last water cell
// without moving it. It still needs a shared edge with its own body.
void ExposedConnectivity()
{
    for (bool turn : {false,true}) for (bool reverse : {false,true}) for (bool pin : {false,true}) {
        HeightField field(84,84);
        const auto at=[&](int x,int y) {
            const Point p{31+x,reverse ? 114-y : 54+y};
            return turn ? Point{p.y,p.x} : p;
        };
        std::vector<RegionSpan> rows;
        for (int y=-12; y<=3; ++y) for (int x=-10; x<=20; ++x) {
            const auto p=at(x,y);
            rows.push_back({p.y,p.x,p.x+1});
        }
        auto ring=OutlineRegionSpans(UnionRegionSpans(std::move(rows)),false);
        auto rims=ClipContourToMap(field,ring.front(),1);
        CurveRegionValues wet(field.Extent(),std::array{CurveRegionSource{1,ring}});
        const auto before=rims.front().Edges();
        const auto tip=at(0,0),flat=at(1,2);
        std::vector<bool> locks(field.Extent()*field.Extent());
        locks[field.Index(flat)]=pin;
        const CurveFootprints cells{{{flat,at(1,3),at(1,4)},ArcAnchor{0,1,ArcAnchor::Region}}};
        const auto edit=AvoidObstacles(field,rims,cells,locks,&wet,{},MapEnds(rims));
        Check(!field.HasFilledLevels(),"painted diagonal return");
        if (pin) {
            Check(edit.moved.empty() && !edit.blocked.empty() && before==rims.front().Edges()
                && wet[field.Index(flat)]==1,"moved pinned return");
            continue;
        }
        Check(edit.blocked.empty() && !edit.moved.empty() && !wet[field.Index(flat)]
            && wet[field.Index(tip)]==1,"disconnected outer face");
        std::set<Point> reached{tip};
        Cells queue{tip};
        for (std::size_t i=0; i<queue.size(); ++i) for (auto step : Direction) {
            const auto q=queue[i]+step;
            if (field.Contains(q) && wet[field.Index(q)] && reached.insert(q).second) queue.push_back(q);
        }
        Check(reached.contains(at(15,0)),"outer face severed from original region");
        for (const auto& rim : rims) for (auto e : rim.Edges())
            Check(!wet[field.Index(e.high)] && reached.contains(e.Low()),"lost exposed bank contact");
    }
    std::cout<<"PASS exposed connected faces on both axes, both senses and pinned\n";
}

void PerimeterOrder()
{
    HeightField map(200,200);
    for (const Point at : {Point{100,299},Point{299,100},Point{100,101},Point{300,300}}) {
        const auto step=at.x+at.y==201 || at.x+at.y==600 ? Point{1,-1} : Point{1,1};
        const auto tip=[&](Point p,bool right) {
            const std::array<RegionSpan,1> cell{{{p.y,p.x,p.x+1}}};
            auto rim=OutlineRegionSpans(cell,right);
            const auto arcs=ClipContourToMap(map,rim.front(),right ? 0 : 1);
            Check(arcs.size()==1 && !arcs.front().closed,"exposed cell must produce one open tip");
            return arcs.front();
        };
        for (bool right : {false,true}) {
            auto old=tip(at,right);
            const auto shifted=tip(at+step+step,right);
            const auto inverted=tip(at+step+step,!right);
            Check(SweptArcSides(map,old.Edges(),shifted.Edges()).has_value(),"parallel endpoint slide was blocked");
            Check(!SweptArcSides(map,old.Edges(),inverted.Edges()),"map endpoints traded places");
            Check(!SweptArcSides(map,inverted.Edges(),old.Edges()),"reverse slide inverted exposure");
            std::vector<bool> held(map.Extent()*map.Extent());
            held[map.Index(at)]=true;
            Check(!DiscardSmallLoop(map,old,held,nullptr),"released a pinned perimeter face");
        }
    }
    const std::array<RegionSpan,1> water{{{200,200,201}}};
    auto lake=OutlineRegionSpans(water,false).front();
    lake.waterRegion=1;
    Check(!DiscardSmallLoop(map,lake,{},nullptr),"discarded a closed wet basin");
    std::cout<<"PASS exposed arcs retain endpoint order, declared locks and enclosed basins"<<std::endl;
}

void FreeEnds()
{
    for (bool shore : {false,true}) for (bool lock : {false,true}) {
        HeightField field(84,84);
        std::vector<RegionSpan> rows;
        for (int y=49; y<=90; ++y) rows.push_back({y,20,75});
        const auto ring=OutlineRegionSpans(rows,!shore);
        CurveRegionValues wet;
        auto rims=shore ? ClipContourToMap(field,ring.front(),1)
            : DescribeRegionLevels({{},RegionGuide{0,4,ring}},field);
        if (shore) wet=CurveRegionValues(field.Extent(),std::array{CurveRegionSource{1,ring}});
        Check(rims.size()==1 && !rims.front().closed,"expected clipped region");
        const auto before=rims.front().Edges();
        const Point end{36,49};
        std::vector<bool> locks(field.Extent()*field.Extent());
        locks[field.Index(end)]=lock;
        const CurveFootprints request{{Box(36,49,42,49),ArcAnchor{0,int(shore),ArcAnchor::Region}}};
        const auto bound=AvoidObstacles(field,std::span(rims),request,locks,&wet);
        Check(!bound.blocked.empty() && before==rims.front().Edges(),"broke off-map closure");
        const auto result=AvoidObstacles(field,std::span(rims),request,locks,&wet,{},{0});
        const auto& after=rims.front().Edges();
        Check(!field.HasFilledLevels(),"filled terrain during end edit");
        if (lock) {
            Check(result.lockedDepth.contains(end) && result.moved.empty() && before==after,"moved fixed end");
            continue;
        }
        Check(result.blocked.empty() && !result.moved.empty(),"free end blocked at perimeter");
        Check((before.front().Start()==after.front().Start())!=(before.back().End()==after.back().End()),"wrong end moved");
        auto cursor=after.front().Start();
        for (const auto& edge : after) {
            Check(cursor==edge.Start() && field.Contains(edge.high) && field.Contains(edge.Low()),"broken visible arc");
            Check(shore ? !wet[field.Index(edge.high)] && wet[field.Index(edge.Low())]==1
                : field.Level(edge.high)==4 && field.Level(edge.Low())==0,"wrong end faces");
            cursor=edge.End();
        }
        for (auto cell : request.front().body) Check(field.Level(cell)==0 && (!shore || !wet[field.Index(cell)]),"lost exit");
    }
    std::cout<<"free and pinned map ends, dry and shore passed\n";
}

// Advance one existing rim by a single face. The opposing apron has
// to clear the projected foot only on the exposed side of the wall.
void ExposedFaces()
{
    for (bool axis : {false,true}) for (bool front : {false,true})
        for (bool reverse : {false,true}) for (bool pin : {false,true}) {
            Scene scene(1,2,true);
            const int edge=axis ? (front ? 101 : 59) : (front ? 106 : 77);
            const auto at=[&](int n,int t=0) {
                const int p=edge+(front ? n : -n);
                return axis ? Point{90+t,p} : Point{p,80+t};
            };
            if (reverse) std::ranges::reverse(scene.rims);
            const auto old=scene.rims;
            Check(!scene.field.Level(at(0)) && scene.Owner(at(2)),"missing intervening dry face");
            CurveFootprints seams{{{},ArcAnchor{std::size_t(reverse),1,ArcAnchor::Region}}};
            for (int t=-3; t<=3; ++t) seams.front().body.push_back(at(0,t));
            if (pin) scene.locks[scene.field.Index(at(3))]=true;
            auto result=AvoidObstacles(scene.field,scene.rims,{},scene.locks,&scene.water,seams);
            if (pin && front) {
                Check(!result.blocked.empty() && result.moved.empty() && scene.Owner(at(3)),"lost protected apron");
                for (std::size_t i=0; i<old.size(); ++i)
                    Check(scene.rims[i].Edges()==old[i].Edges(),"partial movement at a protected apron");
            } else {
                Check(result.blocked.empty() && scene.field.Level(at(0))==4,"missing requested high face");
                Check(!scene.Owner(at(2)) && scene.Owner(at(3))==int(!front) && scene.Owner(at(4)),
                    "exposed foot or flat apron moved to the wrong side");
            }
            Check(!scene.field.HasFilledLevels(),"projection filled a surface");
        }
    std::cout<<"PASS exposed foot, flat apron, both axes and orientations, free and locked"<<std::endl;
}

void TwoWayPorts()
{
    const FixtureId grade{FixtureId::Ramp,7},head{FixtureId::Bridge,0},stop{FixtureId::PathNode,2};
    const CurveId rim{CurveId::Boundary,2},trail{CurveId::Path,2},bank{CurveId::Boundary,1};
    const auto start=CurveConnection::End::Start,finish=CurveConnection::End::Finish;
    HeightField map(100,100);
    for (const auto id : {grade,head,stop}) map.fixtures.Set(id,{});
    FixtureLayout::Curves lines;
    lines[rim]={30,true,{{grade,0,{2,0,{27,31},{}}},{head,0,{2,0,{8,12},{}}}}};
    lines[trail]={14,false,{{grade,0,{2,0,{0,0},{},0,0,start}},{stop,0,{2,0,{14,14},{},0,0,finish},true}}};
    lines[bank]={8,false,{{head,2,{1,0,{-1,-1},{},0,0,start}}}};
    lines[{CurveId::Boundary,0}]={19,true};
    map.fixtures.Connect(lines);
    const FixtureSocket into{CurveId::Boundary,0},away{CurveId::Boundary,1},road{CurveId::Path,0};
    const auto& owner=map.fixtures.Items().at(grade);
    Check(owner.ports.size()==3 && owner.ports.at(into)==CurveTip{rim,0,0} &&
        owner.ports.at(away)==CurveTip{rim,0,1} && owner.ports.at(road)==CurveTip{trail,0,1},
        "lost one of the boundary or path ports");
    const auto gaps=map.Curves().at(rim).Stretches();
    Check(gaps.size()==2 && gaps[0].first==2 && gaps[0].past==8 && gaps[1].first==13 && gaps[1].past==27,
        "wrapping cut and ordinary arcs");
    Check(map.Curves().at({CurveId::Boundary,0}).Stretches().empty() &&
        map.Curves().at(bank).Stretches().front().ends[1].kind==CurveEnd::Edge &&
        map.Curves().at(trail).Stretches().front().ends[1].kind==CurveEnd::Stop,
        "a closed rim, a map end and a path stop must remain distinct");
    auto draft=map;
    draft.fixtures.Erase(grade);
    Check(!draft.fixtures.Items().contains(grade) && draft.fixtures.Items().at(head).ports.at(into).binding==0 &&
        draft.Curves().at(rim).Stretches().size()==1 &&
        draft.Curves().at(trail).Stretches().front().ends[0].kind==CurveEnd::Pending &&
        map.Curves().at(rim).Stretches().size()==2 && owner.ports.size()==3,"draft disconnected the wrong map");
    for (int error=0; error<4; ++error) {
        auto bad=lines;
        if (!error) bad[bank].links.front().port=1;
        if (error==1) bad[rim].links.front().arc.cut={11,13};
        if (error==2) bad[trail].links.front().owner={FixtureId::Ramp,6};
        if (error==3) bad[bank].closed=true;
        bool failed=false;
        try { map.fixtures.Connect(std::move(bad)); }
        catch (const std::logic_error&) { failed=true; }
        Check(failed && map.fixtures.Items().at(grade).ports.size()==3 &&
            map.Curves().at(rim).Stretches().size()==2,"invalid reattachment changed the accepted topology");
    }
    map.fixtures.Set(grade,{});
    Check(map.fixtures.Items().at(grade).ports.empty() && map.Curves().at(trail).links.size()==1,
        "a new placement inherited the revoked sockets");
    map.fixtures.Connect(std::move(lines));
    Check(map.fixtures.Items().at(grade).ports.size()==3,"reconnection lost a face");
    std::cout<<"PASS paired curve ends and fixture sockets, cuts, reattachment and draft rollback"<<std::endl;
}

void PortReservations()
{
    const FixtureId grade{FixtureId::Ramp,7},head{FixtureId::Bridge,0},other{FixtureId::Junction,1};
    const CurveId rim{CurveId::Boundary,2},road{CurveId::Path,2};
    for (int side=0; side<4; ++side) for (bool reverse : {false,true}) {
        const auto step=Direction[(side+1)%4];
        const auto at=[&](int n){return Point{90,90}+Point{n*step.x,n*step.y};};
        const auto pair=[&](int n) {
            return std::array{PortAtEdge({at(n),side},true),PortAtEdge({at(n+3),side},false)};
        };
        const auto g=pair(0),h=pair(20);
        const auto a=Across(h[0]),b=Across(h[1]),out=Across(g[1]);
        const auto shared=ApproachEdge(h[0],2).high;
        const auto physical=at(1),unrelated=at(40);
        FixedSpace ramp,bridge,peer;
        for (auto p : g) ramp.ReservePort(p,4,0);
        for (auto p : h) bridge.ReservePort(p,4,0);
        ramp.Occupy(physical);
        bridge.portSpace[h[1]].insert(shared);
        peer.ReservePort(PortAtEdge({at(39),side},false),0,0);
        peer.portSpace.begin()->second.insert(ApproachEdge(g[1],2).high);
        FixtureLayout layout;
        layout.Set(grade,ramp);
        layout.Set(head,bridge);
        layout.Set(other,peer);
        FixtureLayout::Curves lines;
        lines[rim]={48,true,{{grade,0,{2,0,{0,3},g}},{head,0,{2,0,{20,23},h}}}};
        if (reverse) std::ranges::reverse(lines.at(rim).links);
        layout.Connect(lines);
        const auto& plan=layout.Obstacles();
        const auto active=plan.Between(rim,out,a);
        const auto back=plan.Between(rim,b,Across(g[0]));
        Check(plan.Blocks(a.cell) && !plan.Blocks(a.cell,active) && !plan.Blocks(out.cell,active),
            "entry or exit blocked by own port");
        Check(plan.Blocks(b.cell,active) && !plan.Blocks(b.cell,back) && plan.Blocks(a.cell,back),
            "access leaked across a cut on the same curve");
        Check(plan.Blocks(shared,active) && plan.Blocks(shared,back),
            "a shared reservation lost one of its two owners");
        Check(plan.Blocks(physical,active) && plan.Blocks(unrelated,active)
            && plan.Blocks(ApproachEdge(g[1],2).high,active),"ignored an unconnected fixture or a solid frame");
        Check(plan.Blocks(out.cell,plan.Between(road,out,a)),
            "a different family sharing a number gained port access");
        std::set<std::pair<CurveId,CliffPort>> actual;
        const auto busy=[&](Point p) {
            return plan.Blocks(p,{},[&](CurveId k,CliffPort m){return actual.contains({k,m});});
        };
        const auto room=ApproachEdge(h[0],3).high;
        actual.emplace(road,a);
        actual.emplace(rim,Across(a));
        Check(busy(room),"wrong family or facing discharged a port");
        actual.emplace(rim,a);
        actual.emplace(rim,out);
        const auto middle=Across(PortAtEdge({at(11),side},true));
        actual.emplace(rim,middle);
        Check(!busy(room) && !busy(out.cell) && busy(b.cell) && busy(shared) && busy(physical),
            "first native piece did not release its own reservation only");
        actual.erase({rim,middle});
        Check(!busy(room) && busy(shared),"middle withdrawal changed a seated port");
        actual.erase({rim,a});
        Check(busy(room) && !busy(out.cell),"withdrawing first piece did not reinstate exactly one reservation");
        actual.emplace(rim,a);
        actual.emplace(rim,b);
        Check(!busy(shared) && busy(physical),"shared room not released or lost a fixed body");
        auto draft=layout;
        draft.Erase(other);
        Check(!draft.Obstacles().Blocks(unrelated,active)
            && !draft.Obstacles().Blocks(ApproachEdge(g[1],2).high,active)
            && layout.Obstacles().Blocks(unrelated,active),"stale or leaked fixture reservation");
        draft.Set(head,peer);
        Check(!draft.Obstacles().Between(rim,out,a).ends[1] && layout.Obstacles().Between(rim,out,a).ends[1],
            "moved head retained its old permission");
        const auto near=pair(4);
        FixedSpace nearHead;
        nearHead.ReservePort(near[0],4,0);
        nearHead.ReservePort(near[1],4,0);
        ramp.Occupy(g[1].cell);
        nearHead.Occupy(near[0].cell);
        FixtureLayout adjacent;
        adjacent.Set(grade,ramp);
        adjacent.Set(head,nearHead);
        lines.at(rim).links={{grade,0,{2,0,{0,3},g}},{head,0,{2,0,{4,7},near}}};
        adjacent.Connect(lines);
        const auto bay=ApproachEdge(g[1],1).Low();
        Check(!adjacent.Obstacles().Blocks(bay) && adjacent.Obstacles().Blocks(g[1].cell)
            && adjacent.Obstacles().Blocks(near[0].cell),"abutting fixed mates retained a first-piece reservation");
        adjacent.Erase(head);
        Check(adjacent.Obstacles().Blocks(bay),"detached fixed mate did not restore the open socket");
    }
    std::cout<<"PASS all fixture reservations with exact terminal exceptions, both orders and four directions"<<std::endl;
}

void SharedFixtureLayout()
{
    for (auto d : Direction) {
        HeightField map(200,200);
        const Point p{200,200};
        const auto face=p+d, behind=face+d;
        FixedSpace barrier;
        barrier.Occupy(face);
        const std::array native{RampFrame{{0,0},0,0,0,0}};
        barrier.mounted.push_back({face,native,0,true});
        const FixtureId head{FixtureId::Bridge,0}, rival{FixtureId::Ramp,1};
        map.fixtures.Set(head,barrier);
        const auto dry=ExposedClearance(map,std::array{p},2,0);
        const auto wet=ExposedClearance(map,std::array{p},2,1);
        Check(!dry.contains(face) && !dry.contains(behind) && dry.contains(p-d-d) &&
            !wet.contains(face) && wet.contains(behind),"clearance crossed an opposite face or took a peer seat");
        Check(ExposedClearance(map,std::array{p},4,0).contains(behind),"lost a legal way around a peer");
        bool rejected=false;
        try { map.fixtures.Set(rival,barrier); }
        catch (const std::runtime_error& e) { rejected=std::string(e.what()).find("duplicate fixed body")!=std::string::npos; }
        Check(rejected && !map.fixtures.Items().contains(rival) && map.fixtures.Items().contains(head),
            "two owners of the same native cell");
        const auto port=PortAtEdge({p,int(std::ranges::find(Direction,d)-Direction.begin())},true);
        FixedSpace arm;
        arm.ReservePort(port,4,0);
        FixedSpace cover;
        cover.Occupy(Across(port).cell);
        for (bool invert : {false,true}) {
            FixtureLayout trial;
            const auto& a=invert ? arm : cover;
            const auto& b=invert ? cover : arm;
            trial.Set(head,a);
            Check(bool(trial.All().PlacementConflict(map,b)),"candidate hides a declared socket");
            bool blocked=false;
            try { trial.Set(rival,b); }
            catch (const std::runtime_error&) { blocked=true; }
            Check(blocked && trial.Items().size()==1 && !trial.Items().contains(rival),
                "covered socket committed or leaked on rejection");
        }
        barrier.mounted.clear();
        map.fixtures.Set(head,barrier);
        Check(ExposedClearance(map,std::array{p},2,0).contains(behind),"replaced seat retained its former claim");
    }
    for (int tiers : {0,1}) {
        Scene scene(tiers);
        const auto at=Point{76,78}, moved=Point{88,78}, shared=Point{94,78};
        const FixtureId first{FixtureId::Crossing,1,2}, second{FixtureId::Ramp,3};
        const auto declare=[&](Point p) {
            FixedSpace space;
            space.Occupy(p);
            space.clearance.emplace(p+Direction[0]);
            space.tops.Add(scene.field.Level(p),{p});
            space.landings.Add(4,{shared});
            return space;
        };
        scene.field.fixtures.Set(first,declare(at));
        scene.field.fixtures.Set(second,declare({99,78}));
        Check(!scene.field.fixtures.Established().Blocks(at) && scene.field.fixtures.Established().Blocks({99,78}),
            "cut graph counted its own tentative site");
        auto invalid=declare(at);
        invalid.tops.Add(invalid.Top(at)+4,{at});
        bool rejected=false;
        try { scene.field.fixtures.Set(second,std::move(invalid)); }
        catch (const std::runtime_error&) { rejected=true; }
        Check(rejected && scene.field.fixtures.All().Blocks({99,78}) &&
            scene.field.fixtures.Items().at(second).body.contains({99,78}),"rejected edit replaced the accepted body");
        const auto edit=[&](Scene& target) {
            const CurveFootprints request{{{at},ArcAnchor{0,int(!tiers),ArcAnchor::Region}}};
            return AvoidObstacles(target.field,target.rims,request,{},&target.water);
        };
        const auto before=scene.rims.front().Edges();
        const auto conflict=edit(scene);
        Check(conflict.blocked==Cells{at} && before==scene.rims.front().Edges(),"lost a previously seated fixture");
        auto draft=scene;
        draft.field.fixtures.Set(first,declare(moved));
        const auto& changed=draft.field.fixtures.All();
        Check(!changed.Blocks(at) && !changed.Blocks(at+Direction[0]) && changed.Blocks(moved)
            && changed.Blocks(moved+Direction[0]),"moving a fixture left stale space");
        const auto accepted=edit(draft);
        Check(accepted.blocked.empty() && !accepted.moved.empty() && !draft.Owner(at)
            && !draft.field.Level(at),"released site did not become editable");
        draft.field.fixtures.Erase(first);
        const auto& remaining=draft.field.fixtures.All();
        Check(!remaining.Blocks(moved) && remaining.landings.contains(shared),"shared landing released with first owner");
        Check(scene.field.fixtures.All().Blocks(at) && !scene.field.fixtures.All().Blocks(moved)
            && before==scene.rims.front().Edges(),"unaccepted edit leaked into another plan");
    }
    std::cout<<"PASS map-wide fixture move, joint release and draft isolation on shore and cliff"<<std::endl;
}

void SecondaryLock()
{
    Scene scene(3);
    const Point pin{80,78};
    scene.locks[scene.field.Index(pin)]=true;
    auto original=scene.rims;
    const auto result=scene.Run("secondary-lock",Box(70,73,76,83));
    Check(std::ranges::find(result.blocked,pin)!=result.blocked.end(),"missing secondary lock");
    Check(result.lockedDepth.at(pin)==2,"incorrect propagation depth at pin");
    Check(result.moved.empty(),"partial edit left by locked tier");
    for (std::size_t i=0; i<original.size(); ++i)
        Check(scene.rims[i].Edges()==original[i].Edges(),"failed request changed a rim");
    for (int y=70; y<=86; ++y) scene.Section(y,76,3);
}
}

int main()
{
    try {
        CheckJointRotation();
        CheckGuideWindows();
        InteriorPartitions();
        FloorLinks();
        DirectedComposition();
        TwoWayPorts();
        PortReservations();
    SharedFixtureLayout();
        MovingCrossings();
        KeepFreeBend();
        FreeDetours();
        ProjectedRings();
        SharedRows();
        Tiers();
        BoundTier();
        ThroughCuts();
        CutReturns();
        CoveredLoops();
        OccupiedReturn();
        EnclosedReturns();
        CoveredTips();
        DetachedTips();
        Multiple();
        SecondaryLock();
        DirectedSweep();
        AdjacentSweep();
        DeepSweep();
        SeparatedFaces();
        FacingRims();
        SweptPassages();
        IndependentSeats();
        JoinedClearance();
        PocketAtLanding();
        OppositeCorridors();
        OppositeArms();
        ReturningCorners();
        ExposedConnectivity();
        PerimeterOrder();
        FreeEnds();
        ExposedFaces();
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
