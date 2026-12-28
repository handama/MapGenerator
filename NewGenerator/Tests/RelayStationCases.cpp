// Exercise the actual station assignment with an adjacent low island.
// The independent witness enumerates ordered spans of the same count.
#include "PathStations.cpp"
#include <iostream>
#include <stdexcept>
using namespace NewGenerator;

namespace {
void Check(bool ok,const char* text)
{
    if (!ok) throw std::runtime_error(text);
}

// Place a second terrace beside either real wing. When it is just
// beyond one or two dry cells, the grade should yield one station.
// Empty water, a continuous high shelf and a full-width gap are controls.
void OppositeShelf(const CliffRules& rules)
{
    int tight=0,open=0;
    const MapDomain map(96,96);
    for (const auto profile:{CliffRules::Highway(),CliffRules::Trail()})
        for (int z:{0,4}) for (int dir=0;dir<4;++dir) {
            const RimEdge landing{{96,96},dir};
            const auto seat=ReturnGradeSpace(rules,landing.high,dir,z,profile);
            int wings=0;
            for (const auto& [port,space]:seat.portSpace) {
                if (port.facing%2==dir%2) continue;
                ++wings;
                const auto side=Direction[port.facing];
                for (int gap=0;gap<=6;++gap) for (int depth:{1,3,5}) for (bool wet:{false,true}) {
                    const auto surface=[&](Point p) {
                        const auto d=p-port.cell;
                        const int s=d.x*side.x+d.y*side.y;
                        const bool raised=s>gap && s<=gap+depth;
                        return BoundarySurfaceCell{z+(raised ? 4 : 0),int(!raised && wet)};
                    };
                    const bool blocked=SpansLowReturn(seat,landing,z,map,surface);
                    const bool narrow=!wet && gap>=1 && gap<CliffPortApproach;
                    Check(blocked==narrow,"incorrect low return at a grade");
                    if (blocked) ++tight; else ++open;
                }
            }
            Check(wings==2,"missing grade wing");
        }
    std::cout<<"grade returns "<<tight<<" narrow "<<open<<" controls\n";
}

// A path crosses the same tier as a neighbouring fixed wall. Both
// sides may be free of the frame while only one keeps the low return.
// Build both directed owners and run the actual interval assignment.
void BesideSeam(const CliffRules& rules)
{
    int assigned=0,checks=0;
    for (int facing=0;facing<4;++facing) for (int hand:{-1,1}) for (bool down:{false,true}) {
        TerrainPlan terrain{HeightField(90,90)};
        auto& map=terrain.levels;
        DescribeRegionLevels({},map);
        const Point center{90,90};
        DistrictLink road{facing%2,2,0,center};
        road.straight=true;
        auto profile=CliffRules::Highway();
        profile.fit=GuideFit::Follow;
        for (int end:{0,1}) {
            const int f=(facing+end*2)%4;
            const auto tip=PathEnd::ToBoundary(map,center,f,profile.lanes);
            road.ends[end]={tip.terminal,f,CliffPort::Center};
        }
        const auto graph=PathGraph::Plan(map,std::array{PathDemand{road,profile}},rules.PathFixtures());
        const auto& path=graph.Sections().front();
        const auto line=path.Guide();
        const int mid=int(line.size())/2;
        const auto u=line[mid+(down ? 1 : -1)]-line[mid];
        const Point side{hand*u.y,-hand*u.x};
        const int dir=int(std::ranges::find(Direction,u)-Direction.begin());
        const auto at=[&](int x,int y){return line[mid]+Point{x*u.x+y*side.x,x*u.y+y*side.y};};
        for (int gap:{4,5,6}) for (int width:{3,5,7}) {
            terrain.water.regions.clear();
            for (bool low:{false,true}) {
                auto& body=terrain.water.regions.emplace_back();
                body.level=low ? 0 : 4;
                std::vector<RegionSpan> area;
                for (int y=gap;y<gap+width;++y) for (int d=0;d<14;++d) {
                    const auto p=at(low ? d+1 : -d,y);
                    area.push_back({p.y,p.x,p.x+1});
                }
                body.rims=OutlineRegionSpans(UnionRegionSpans(std::move(area)),false);
                body.course={at(low ? 1 : 0,gap+width/2),at(low ? 12 : -11,gap+width/2)};
            }
            terrain.water.drops={{0,1}};
            const auto seams=terrain.water.BoundarySeams();
            Check(int(seams.size())==width,"unexpected source seam width");
            for (int offset:{-6,-2,0,1,4,6,8}) {
                const RimEdge mouth{at(offset,0),dir};
                Check(OverrunsReturn(seams,mouth,0)==(offset>0 && offset<=2*CliffPortApproach),
                    "misidentified side of return");
                Check(!OverrunsReturn(seams,mouth,4) && !OverrunsReturn(seams,{mouth.high,dir^2},0),
                    "foreign seam charged");
                checks+=3;
            }
            terrain.wet=DescribeWaterOwners(map,terrain.water);
            PathIntervals source(int(line.size()),{PathRun::Land,down ? 4 : 0});
            const int station=mid+int(down);
            source.Set({station,source.Size()-1},{PathRun::Land,down ? 0 : 4});
            FixedSpace claimed;
            ProjectPathStations(path,source,terrain,rules,claimed,17);
            Check(source.Range(0).last>=0 && source.Range(0).last+1<int(line.size()),"lost a grade");
            const int split=source.Range(0).last+1;
            const auto upper=line[split-(rules.PathRamp(profile.family,dir).LandingDistance()+1)/2+
                (down ? 0 : rules.PathRamp(profile.family,dir).LandingDistance())];
            Check(!OverrunsReturn(seams,{upper,dir},0),"grade overran a free return");
            ++assigned;
        }
    }
    std::cout<<"seam sides "<<checks<<" passed, ordered grades "<<assigned<<" passed\n";
}

// A preferred shoulder may move an ordinary grade. It must not move
// the lead of a block whose other slopes have already been chosen.
void CoupledGrades(const CliffRules& rules)
{
    int tested=0,drifted=0,missed=0;
    for (int facing=0;facing<4;++facing) for (int offset:{-31,-12,16,34}) {
        TerrainPlan terrain{HeightField(90,90)};
        auto& map=terrain.levels;
        const auto side=Direction[(facing+1)%4];
        const Point mid{90+offset*side.x,90+offset*side.y};
        DistrictLink road{facing%2,2,0,mid};
        road.straight=true;
        auto profile=CliffRules::Highway();
        profile.fit=GuideFit::Follow;
        for (int end:{0,1}) {
            int f=(facing+2*end)%4;
            auto tip=PathEnd::ToBoundary(map,mid,f,profile.lanes);
            road.ends[end]={tip.terminal,f,CliffPort::Center};
        }
        auto graph=PathGraph::Plan(map,std::array{PathDemand{road,profile}},rules.PathFixtures());
        const auto& path=graph.Sections().front();
        const auto line=path.Guide();
        for (int sign:{-1,1}) for (int inset=6;inset<=17;++inset) {
            const bool down=sign>0;
            const int first=inset;
            const auto unit=down ? line[first+1]-line[first] : line[first]-line[first+1];
            const auto dir=int(std::ranges::find(Direction,unit)-Direction.begin());
            const int distance=rules.PathRamp(profile.family,dir).LandingDistance();
            const int last=first+distance;
            const auto upper=line[down ? first : last],lower=line[down ? last : first];
            const auto space=ReturnGradeSpace(rules,upper,dir,0,profile);
            if (!ClipsShoulder(space,map) || FixedSpace{}.PlacementConflict(map,space)) continue;
            PathIntervals source(int(line.size()),{PathRun::Land,down ? 4 : 0});
            const int station=first+(distance+1)/2;
            source.Set({station,source.Size()-1},{PathRun::Land,down ? 0 : 4});
            // The unbound control can move to a quieter shoulder.
            FixedSpace free;
            auto control=source;
            ProjectPathStations(path,control,terrain,rules,free,0);
            drifted+=control.Range(0).last+1!=station;
            auto plan=source;
            Check(!plan.AnchorGrade(line,upper+side,lower+side),"matched another approach");
            Check(plan.AnchorGrade(line,upper,lower),"lost selected crossing");
            FixedSpace holds;
            ProjectPathStations(path,plan,terrain,rules,holds,0);
            ++tested;
            if (plan.Range(0).last+1!=station) ++missed;
        }
    }
    std::cout<<"coupled grades "<<tested<<" controls moved "<<drifted<<" selected moved "<<missed<<std::endl;
    Check(tested>=16 && drifted>=8 && !missed,"grade moved after selecting its partners");
}


// A flat road may cross a start disk. Neither cliff socket of a grade
// can be paved in that disk. Use both sides and both level directions,
// with controls whose landing and port already clear the plot.
bool PlotGrades(const CliffRules& rules)
{
    int cases=0,conflicts=0,unneeded=0,escaped=0,missing=0;
    for (int facing=0;facing<4;++facing) {
        TerrainPlan terrain{HeightField(90,90)};
        auto& map=terrain.levels;
        const auto center=map.symmetry.center;
        DistrictLink road{facing%2,2,0,center};
        road.straight=true;
        auto profile=CliffRules::Highway();
        profile.fit=GuideFit::Follow;
        for (int end:{0,1}) {
            const int f=(facing+2*end)%4;
            const auto tip=PathEnd::ToBoundary(map,center,f,profile.lanes);
            road.ends[end]={tip.terminal,f,CliffPort::Center};
        }
        auto graph=PathGraph::Plan(map,std::array{PathDemand{road,profile}},rules.PathFixtures());
        const auto& path=graph.Sections().front();
        const auto line=path.Guide();
        const int middle=int(line.size()/2);
        const auto unit=line[middle+1]-line[middle],side=Point{unit.y,-unit.x};
        for (bool down:{false,true}) for (int sign:{-1,1}) for (int reach:{10,12,14,16,20})
            for (int offset:{-8,-3,3,8}) {
                terrain.water.startArea=800;
                const auto home=line[middle+offset]+Point{side.x*reach*sign,side.y*reach*sign};
                terrain.water.settlement.slots={{home,1,0,0}};
                const auto inside=[&](Point p) {const auto d=p-home;return d.x*d.x+d.y*d.y<=127;};
                const auto occupied=[&](const FixedSpace& area) {
                    return std::ranges::any_of(area.sockets,inside) || std::ranges::any_of(area.uneven,inside);
                };
                PathIntervals plan(int(line.size()),{PathRun::Land,down ? 4 : 0});
                plan.Set({middle,plan.Size()-1},{PathRun::Land,down ? 0 : 4});
                const auto step=Changes(path,plan,{0,plan.Size()-1},rules).at(0);
                const auto original=Declaration(path,step,step.seat,rules,false);
                FixedSpace fixed;
                ProjectPathStations(path,plan,terrain,rules,fixed,0);
                ++cases;
                if (fixed.sockets.empty() || plan.At(0)==plan.At(plan.Size()-1)) ++missing;
                if (occupied(fixed)) ++conflicts;
                if (occupied(original) && !occupied(fixed)) ++escaped;
                if (reach==20 && original.sockets!=fixed.sockets) ++unneeded;
            }
    }
    std::cout<<"plot grades "<<cases<<" conflicts "<<conflicts<<" shifted "<<escaped
        <<" moved clear "<<unneeded<<" lost "<<missing<<std::endl;
    return !missing && !conflicts && !unneeded && escaped;
}


// A deck running into a corner must descend before it when carrying
// the upper shelf round the bend would trap the next grade at a home.
// Both bridge heads are real. A low bank connecting them may have
// enough length for two grades but no dry shoulders for their wings.
void BridgeBends(const CliffRules& rules)
{
    int joined=0,graded=0;
    for (int from=0;from<4;++from) for (int hand:{1,3}) {
        TerrainPlan terrain{HeightField(90,90)};
        auto& map=terrain.levels;
        DescribeRegionLevels({},map);
        const auto center=map.symmetry.center;
        const int to=(from+hand)%4;
        auto profile=CliffRules::Highway();
        profile.fit=GuideFit::Follow;
        DistrictLink road{from%2,2,0,center};
        for (int end:{0,1}) {
            const int f=end ? to : from;
            const auto tip=PathEnd::ToBoundary(map,center,f,profile.lanes);
            road.ends[end]={tip.terminal,f,CliffPort::Center};
        }
        auto graph=PathGraph::Plan(map,std::array{PathDemand{road,profile}},rules.PathFixtures());
        const auto& path=graph.Sections().front();
        const auto line=path.Guide();
        const int bend=int(std::ranges::find(line,center)-line.begin());
        for (int half:{2,3,8,12}) {
            std::vector<RegionSpan> water;
            for (int y=-31;y<=31;++y) for (int x=-31;x<=31;++x) {
                const auto u=Direction[from],v=Direction[to];
                const int a=x*u.x+y*u.y,b=x*v.x+y*v.y;
                if ((a>=0 && std::abs(b)<=half) || (b>=0 && std::abs(a)<=half)) continue;
                water.push_back({center.y+y,center.x+x,center.x+x+1});
            }
            const auto bank=OutlineRegionSpans(UnionRegionSpans(std::move(water)),false);
            terrain.wet=CurveRegionValues(map.Extent(),std::array{CurveRegionSource{1,bank}});
            for (int left:{8,12,16}) for (int right:{14,17,21}) {
                PathIntervals plan(int(line.size()),{PathRun::Land,4});
                const int p=bend-left,q=bend+right;
                plan.Set({p-15,p},{PathRun::HighBridge,4});
                plan.Set({p+1,q-1},{PathRun::Land,0});
                plan.Set({q,q+15},{PathRun::HighBridge,4});
                FixedSpace fixed;
                ProjectPathStations(path,plan,terrain,rules,fixed,0);
                Check(plan.At(p-8).form==PathRun::HighBridge && plan.At(q+8).form==PathRun::HighBridge,
                    "lost a bridge at the bend");
                const bool low=std::ranges::any_of(plan.Starts(),[](const auto& step) {
                    return step.second==PathRun{PathRun::Land,0};
                });
                if (low!=(half>=8)) {
                    std::cout<<"bend "<<from<<" "<<hand<<" "<<half<<" "<<left<<" "<<right<<" "<<low<<std::endl;
                    throw std::logic_error("incorrect grade pair");
                }
                if (low) ++graded;
                else ++joined;
            }
        }
    }
    std::cout<<"bridge bends "<<joined<<" connected, "<<graded<<" with two grades\n";
}

// A raised junction can propose a short dry span before its return
// to the lower road. Both the head and the descent may clear a home
// individually while the strip *between* them cuts through the plot.
// Compare the assigned road surface against the whole buildable disk.
bool SharedFrontage(const CliffRules& rules)
{
    int cases=0,bad=0,direct=0,retained=0,controls=0;
    for (int facing=0;facing<4;++facing) {
        TerrainPlan terrain{HeightField(104,104)};
        auto& map=terrain.levels;
        DescribeRegionLevels({{}},map);
        const auto centre=map.symmetry.center;
        DistrictLink road{facing%2,2,0,centre};
        road.straight=true;
        auto profile=CliffRules::Highway();
        profile.fit=GuideFit::Follow;
        for (int end:{0,1}) {
            const int f=(facing+2*end)%4;
            const auto tip=PathEnd::ToBoundary(map,centre,f,profile.lanes);
            road.ends[end]={tip.terminal,f,CliffPort::Center};
        }
        auto graph=PathGraph::Plan(map,std::array{PathDemand{road,profile}},rules.PathFixtures());
        const auto& path=graph.Sections().front();
        const auto line=path.Guide();
        const int mid=int(line.size()/2);
        for (int sign:{-1,1}) for (int hand:{-1,1}) for (int area:{450,800}) {
            const auto at=[&](int d){ return mid+sign*d; };
            const auto cut=[&](int a,int b){return CurveCut{std::min(at(a),at(b)),std::max(at(a),at(b))};};
            const auto step=line[at(1)]-line[mid];
            const Point side{hand*step.y,-hand*step.x};
            terrain.water.startArea=area;
            const int limit=StartPlot::DiskSquared(area),r=int(std::sqrt(limit));
            for (int across:{0,r-2,r,r+1,r+12}) for (int along:{r+8,r+10,r+14,r+30}) {
                const auto home=line[at(along)]+Point{side.x*across,side.y*across};
                const bool far=across>r+1 || along>=r+30;
                terrain.water.settlement.slots={{home,1,0,0}};
                const auto inside=[&](Point p) {
                    const auto d=p-home;
                    return d.x*d.x+d.y*d.y<=limit;
                };
                PathIntervals plan(int(line.size()),{PathRun::Land,4});
                plan.Anchor({mid,mid},{PathRun::Land,4});
                plan.Set(cut(1,1),{PathRun::HighBridge,4});
                plan.Set(cut(2,61),{PathRun::Land,0});
                plan.Set(cut(62,79),{PathRun::HighBridge,4});
                const auto shared=[&](int i) {
                    for (int lane=-profile.lanes/2;lane<=profile.lanes/2;++lane)
                        if (inside(line[at(i)]+Point{lane*side.x,lane*side.y})) return true;
                    return false;
                };
                ++cases;
                try {
                    FixedSpace held;
                    ProjectPathStations(path,plan,terrain,rules,held,17);
                    Check(plan.At(mid)==PathRun{PathRun::Land,4},"lost upper contact");
                    Check(plan.At(at(70)).form==PathRun::HighBridge,"lost far span");
                    Check(!std::ranges::any_of(held.uneven,inside) &&
                        !std::ranges::any_of(held.sockets,inside),"plot crosses a wing");
                    for (int i=2;i<=60;++i) if (shared(i))
                        Check(plan.At(at(i))==PathRun{PathRun::Land,0},"approach crosses plot");
                    const auto spans=std::ranges::count_if(plan.Starts(),[](const auto& run) {
                        return run.second.form==PathRun::HighBridge;
                    });
                    if (far) {
                        Check(spans==2,"dropped a clear span");
                        ++controls;
                    } else if (spans==1) ++direct;
                    else ++retained;
                } catch (const std::exception& e) {
                    if (++bad<=4) std::cout<<"FAIL frontage "<<facing<<" "<<sign<<" "<<hand<<" "
                        <<area<<" "<<across<<" "<<along<<" "<<e.what()<<std::endl;
                }
            }
        }
    }
    std::cout<<"shared frontage "<<cases<<" tested, "<<bad<<" failed, "<<direct<<" direct, "
        <<retained<<" bridged, "<<controls<<" clear controls"<<std::endl;
    return !bad && direct && retained && controls;
}

bool PlotBends(const CliffRules& rules)
{
    int passed=0,bad=0;
    for (int from=0;from<4;++from) for (int hand:{1,3}) {
        TerrainPlan terrain{HeightField(90,90)};
        auto& map=terrain.levels;
        DescribeRegionLevels({{}},map);
        const auto center=map.symmetry.center;
        const int to=(from+hand)%4;
        auto profile=CliffRules::Highway();
        profile.fit=GuideFit::Follow;
        DistrictLink road{from%2,2,0,center};
        for (int end:{0,1}) {
            const int f=end ? to : from;
            const auto tip=PathEnd::ToBoundary(map,center,f,profile.lanes);
            road.ends[end]={tip.terminal,f,CliffPort::Center};
        }
        auto graph=PathGraph::Plan(map,std::array{PathDemand{road,profile}},rules.PathFixtures());
        const auto& path=graph.Sections().front();
        const auto line=path.Guide();
        const int bend=int(std::ranges::find(line,center)-line.begin());
        Check(bend>=40 && bend+40<int(line.size()),"missing corner");
        for (int gap:{6,7,8,10,14}) for (int along:{8,12,16}) for (int across:{12,14}) {
            const auto u=Direction[from],v=Direction[to];
            const Point home=center+Point{along*v.x-across*u.x,along*v.y-across*u.y};
            terrain.water.startArea=800;
            terrain.water.settlement.slots={{home,1,0,0}};
            PathIntervals plan(int(line.size()),{PathRun::Land,4});
            plan.Set({bend-gap-18,bend-gap},{PathRun::HighBridge,4});
            plan.Set({bend-gap+1,plan.Size()-1},{PathRun::Land,0});
            FixedSpace fixed;
            try {
                ProjectPathStations(path,plan,terrain,rules,fixed,0);
                const auto inside=[&](Point p){const auto d=p-home;return d.x*d.x+d.y*d.y<=127;};
                Check(plan.At(bend)==PathRun{PathRun::Land,0},"upper shelf carried through home arm");
                Check(plan.At(0).level==4 && plan.At(plan.Size()-1).level==0,"lost grade");
                const auto bridges=std::ranges::count_if(plan.Starts(),[](const auto& item) {
                    return item.second.form==PathRun::HighBridge;
                });
                Check(bridges==1,"lost bridge");
                Check(!std::ranges::any_of(fixed.sockets,inside) &&
                    !std::ranges::any_of(fixed.uneven,inside),"blocked plot");
                ++passed;
            } catch (const std::exception& e) {
                if (++bad<=4) std::cout<<"FAIL elbow "<<from<<" "<<to<<" gap "<<gap
                    <<" offset "<<across<<","<<along<<" "<<e.what()<<std::endl;
            }
        }
    }
    std::cout<<"plot bends "<<passed<<" passed, "<<bad<<" failed"<<std::endl;
    return !bad;
}


// A short bank raises the crossing only when all outgoing arms can
// descend. Retain the high bridge when the low meeting takes priority.
bool PlotJunctions(const CliffRules& rules)
{
    int checked=0,bad=0,high=0;
    for (int facing=0;facing<4;++facing) for (int gap:{6,7,8}) for (int reach:{28,34})
        for (int sign:{-1,1}) for (int along:{12,16,18,28}) {
            const Point center{90,90};
            const auto bank=Direction[facing],side=Direction[(facing+1)%4];
            TerrainPlan land{HeightField(90,90)};
            auto& map=land.levels;
            land.regions={{0,0,{}}};
            DescribeRegionLevels(land.regions,map);
            std::vector<RegionSpan> basin;
            for (int i=gap;i<gap+reach;++i) for (int j=-14;j<=14;++j) {
                const auto p=center+Point{i*bank.x+j*side.x,i*bank.y+j*side.y};
                basin.push_back({p.y,p.x,p.x+1});
            }
            WaterBody lake{};
            lake.kind=WaterKind::Lake;
            lake.system=1;
            lake.rims=OutlineRegionSpans(UnionRegionSpans(std::move(basin)),false);
            land.water.regions.push_back(std::move(lake));
            RebuildWaterGuides(map,land.water);
            land.wet=DescribeWaterOwners(map,land.water);
            land.sourceBanks=land.water.shores;
            land.water.startArea=800;
            const auto home=center+Point{sign*along*side.x-12*bank.x,sign*along*side.y-12*bank.y};
            land.water.settlement.slots={{home,1,0,0}};
            auto road=CliffRules::Highway();
            road.fit=GuideFit::Follow;
            std::vector<PathDemand> links;
            for (int axis:{0,1}) {
                DistrictLink link{axis,2,0,center};
                link.straight=true;
                for (int end:{0,1}) {
                    const int f=axis+2*end;
                    const auto tip=PathEnd::ToBoundary(map,center,f,road.lanes);
                    link.ends[end]={tip.terminal,f,CliffPort::Center};
                }
                links.push_back({link,road});
            }
            ++checked;
            try {
                auto graph=PathGraph::Plan(map,links,rules.PathFixtures());
                graph.PlanJunctionSites(map,rules.PathFixtures(),{});
                graph.PlanIntervals(land,rules,{},42);
                const auto level=[&](const auto& path) {
                    const auto line=path.Guide();
                    const auto station=int(std::ranges::find(line,center)-line.begin());
                    return path.Intervals().At(station).level;
                };
                const auto& paths=graph.Sections();
                Check(paths.size()==2 && level(paths[0])==level(paths[1]),"split the crossing");
                const auto z=level(paths[0]);
                if (along<28) Check(!z,"raised junction before a constrained descent");
                else high+=z>0;
                const auto& plan=paths[facing%2].Intervals();
                // Both dry landing rows count toward the ground span.
                const auto expected=reach+2>BridgeSpan::GroundRows(true) ? PathRun::HighBridge : PathRun::LowBridge;
                Check(std::ranges::any_of(plan.Starts(),[&](const auto& item){
                    return item.second.form==expected;
                }),"lost or changed bridge");
            } catch (const std::exception& e) {
                if (++bad<=4) std::cout<<"FAIL plot junction "<<facing<<" gap "<<gap<<" reach "<<reach
                    <<" arm "<<sign*along<<" "<<e.what()<<std::endl;
            }
        }
    std::cout<<"plot meetings "<<checked<<" failed "<<bad<<" raised controls "<<high<<std::endl;
    return !bad && high;
}

bool Crossing(const CliffRules& rules,int facing,int length,int along,int distance,int half,int homeArea=0)
{
    TerrainPlan land{HeightField(160,160)};
    auto& map=land.levels;
    const Point center{160,160};
    DistrictLink road{facing%2,2,0,center};
    road.straight=true;
    auto highway=CliffRules::Highway();
    highway.fit=GuideFit::Follow;
    for (int end : {0,1}) {
        const int face=(facing+2*end)%4;
        const auto tip=PathEnd::ToBoundary(map,center,face,highway.lanes);
        road.ends[end]={tip.terminal,face,CliffPort::Center};
    }
    const std::vector<PathDemand> paths{{road,highway}};
    auto network=PathGraph::Plan(map,paths,rules.PathFixtures());
    const auto& path=network.Sections().front();
    const auto line=path.Guide();
    const int offset=(int(line.size())-length)/2;
    const auto pos=[&](int i,int j) {
        const auto delta=line[offset+1]-line[offset];
        return line[offset]+Point{i*delta.x-j*delta.y,i*delta.y+j*delta.x};
    };
    std::vector<RegionSpan> low;
    for (int i=along-half;i<=along+half;++i) for (int j=0;j<11;++j) {
        const auto p=pos(i,distance+(distance<0 ? -j : j));
        low.push_back({p.y,p.x,p.x+1});
    }
    const auto island=UnionRegionSpans(std::move(low));
    auto& body=land.water.regions.emplace_back();
    body.kind=WaterKind::Lake;
    body.rims=CombineRegionRims(MapRims(map),OutlineRegionSpans(island,true),RimOperation::Subtract,false);
    land.wet=DescribeWaterOwners(map,land.water);
    const PathSurface surface=[&](Point p){ return ReadBoundaryCell(map,land.wet,p); };
    PathIntervals plan(int(line.size()),{PathRun::HighBridge,4});
    FixedSpace occupied;
    if (homeArea) {
        // An isolated bridge pair has a small exact domain. Measure
        // every legal split against the actual, independently declared
        // heads, including the two unbuilt approaches.
        const auto home=pos(along,distance);
        land.water.startArea=homeArea;
        land.water.settlement.slots={{home,1,0,0}};
        const auto inside=[&](Point p){
            const auto d=p-home;
            return d.x*d.x+d.y*d.y<=StartPlot::DiskSquared(homeArea);
        };
        const auto free=[&](int a,int b) {
            for (int i:{a,b}) {
                const auto dir=pos(i+(i==a?-1:1),0)-pos(i,0);
                const auto side=int(std::ranges::find(Direction,dir)-Direction.begin());
                const auto head=BridgeSpan::HeadSpace(rules,{pos(i,0),side},0,true,surface);
                if (std::ranges::any_of(head.sockets,inside) || std::ranges::any_of(head.uneven,inside)) return false;
                for (const auto& part:head.approaches.Parts())
                    if (std::ranges::any_of(part.footprint,inside)) return false;
            }
            return true;
        };
        constexpr int width=2*(BridgeSpan::HeadDepth+3),span=BridgeSpan::MaximumHighLength;
        const int nominal=(length-width)/2;
        const bool clear=free(nominal,nominal+width);
        bool possible=false;
        for (int start=BridgeSpan::MinimumHighLength;start<=span;++start)
            if (length-start-width<=span && length-start-width>=BridgeSpan::MinimumHighLength)
                possible|=free(start,start+width);
        const bool seated=DivideHighReach(path,rules,{offset,offset+length},plan,land,surface,occupied,false,false);
        Check(!possible || seated,"missed a free relay");
        if (!seated) return false;
        int platforms=0;
        for (auto [i,run]:plan.Starts()) if (run.form==PathRun::Land) {
            const auto cut=plan.Range(i);
            const auto a=cut.first-1-offset,b=cut.last+1-offset;
            Check(free(a,b),"relay return into home disk");
            if (possible) Check(b-a==width,"changed supported relay width");
            if (clear) Check(a==nominal,"changed a free landing");
            ++platforms;
        }
        Check(platforms>0 && (!possible || platforms==1),"lost relay");
        return !clear;
    }
    Check(DivideHighReach(path,rules,{offset,offset+length},plan,land,surface,occupied,false,false),
          "no station plan");
    std::vector<std::pair<int,int>> platforms;
    for (auto [s,run]:plan.Starts()) if (run.form==PathRun::Land) {
        auto cut=plan.Range(s);
        platforms.emplace_back(cut.first-1-offset,cut.last+1-offset);
    }
    constexpr int maximum=BridgeSpan::MaximumHighLength,minimum=BridgeSpan::MinimumHighLength;
    constexpr int width=2*(BridgeSpan::HeadDepth+3);
    Check(int(platforms.size())==(length+width-1)/(maximum+width),"changed relay count");
    const auto clear=[&](int a,int b) {
        for (int t=a-1;t<=b+1;++t) for (int lane=-6;lane<=6;++lane)
            if (Covers(island,pos(t,lane))) return false;
        return true;
    };
    const auto possible=[&](auto&& self,std::size_t i,int start)->bool {
        if (i==platforms.size()) return length-start>=minimum && length-start<=maximum;
        for (int at=start+minimum;at<=start+maximum && at+width+minimum<=length;++at)
            if (clear(at,at+width) && self(self,i+1,at+width)) return true;
        return false;
    };
    const bool canAvoid=possible(possible,0,0);
    int start=0;
    for (auto [a,b]:platforms) {
        Check(b-a==width && a-start>=minimum && a-start<=maximum,"invalid support limits");
        Check(!canAvoid || clear(a,b),"reachable clearance left unused");
        start=b;
    }
    Check(length-start>=minimum && length-start<=maximum,"invalid final span");
    return canAvoid;
}
}

int wmain(int argc,wchar_t** argv)
{
    if (argc!=3) return 2;
    const auto rules=CliffRules::Load(argv[1],argv[2],true,true,true,{true,true});
    OppositeShelf(rules);
    BridgeBends(rules);
    BesideSeam(rules);
    CoupledGrades(rules);
    const bool frontage=SharedFrontage(rules);
    const bool plots=PlotGrades(rules);
    const bool bends=PlotBends(rules);
    const bool meetings=PlotJunctions(rules);
    int homes=0,shifted=0;
    for (int face=0;face<4;++face) for (int span:{42,50,56,62}) for (int home:{450,800})
        for (int x:{-5,0,5}) for (int side:{-15,-13,-11,11,13,15}) {
            try {
                shifted+=Crossing(rules,face,span,span/2+x,side,-1,home);
                ++homes;
            } catch (const std::exception& e) {
                std::cout<<"FAIL relay "<<face<<" "<<span<<" "<<home<<" "<<x<<" "<<side<<" "<<e.what()<<"\n";
                return 1;
            }
        }
    std::cout<<"relay homes "<<homes<<" tested, "<<shifted<<" moved\n";
    Check(shifted,"no constrained relay");
    int ok=0,bad=0,possible=0;
    for (int face=0;face<4;++face) for (int span:{54,68,75,82,97})
        for (int side:{-5,3,6,9}) for (int width:{3,6})
            for (int site:{span/3,span/2,2*span/3}) try {
                possible+=Crossing(rules,face,span,site,side,width);
                ++ok;
            } catch (const std::exception& e) {
                std::cout<<"FAIL face "<<face<<" span "<<span<<" site "<<site<<" distance "<<side
                    <<" half "<<width<<" "<<e.what()<<"\n";
                ++bad;
            }
    std::cout<<"relay stations "<<ok<<" passed, "<<bad<<" failed, "<<possible<<" with clearance witness\n";
    return bad!=0 || !plots || !bends || !meetings || !frontage;
}
