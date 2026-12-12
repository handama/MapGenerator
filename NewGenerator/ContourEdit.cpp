#include "ContourEdit.h"
#include "ContourHistory.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/WalkConnectivity.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <ranges>
#include <set>
#include <stdexcept>
#include <unordered_map>

namespace NewGenerator
{
namespace
{
RimEdge FromCorner(Point corner,int direction)
{
    constexpr std::array<Point,4> corners{{{0,0},{1,0},{1,1},{0,1}}};
    const int outward=(direction+3)%4;
    return {corner-corners[outward],outward};
}

void JoinCorners(std::vector<RimEdge>& edges,Point from,Point to,bool horizontalFirst)
{
    const auto leg = [&](int direction,int count) {
        for (int i=0; i<count; ++i) {
            edges.push_back(FromCorner(from,direction));
            from=from+Direction[direction];
        }
    };
    const auto horizontal=[&] { leg(to.x>=from.x ? 1 : 3,std::abs(to.x-from.x)); };
    const auto vertical=[&] { leg(to.y>=from.y ? 2 : 0,std::abs(to.y-from.y)); };
    if (horizontalFirst) { horizontal(); vertical(); }
    else { vertical(); horizontal(); }
}

int Station(int i,int count) { return (i%count+count)%count; }

int TwiceDirectedArea(std::span<const RimEdge> edges)
{
    int area=0;
    for (const auto& edge : edges) {
        const auto a=edge.Start(),b=edge.End();
        area+=a.x*b.y-a.y*b.x;
    }
    return area;
}

double AreaChangeCost(int current,int added,double weight)
{
    return .5*weight*(std::abs(current+added)-std::abs(current));
}

bool Continuous(const std::vector<RimEdge>& edges,bool closed)
{
    std::set<Point> vertices;
    for (std::size_t i=0; i<edges.size(); ++i) {
        if (!vertices.insert(edges[i].Start()).second) return false;
        if (i>0 && edges[i-1].End()!=edges[i].Start()) return false;
    }
    return closed ? edges.back().End()==edges.front().Start() : !vertices.contains(edges.back().End());
}

template<typename Vertex>
int ApproachAnchor(Point port,int cut,int limit,int direction,const Vertex& vertex)
{
    const auto distanceSquared=[&](int station) {
        const auto delta=vertex(station)-port;
        return delta.x*delta.x+delta.y*delta.y;
    };
    int nearest=cut, distance=distanceSquared(cut);
    for (int i=cut; i!=limit; ) {
        i+=direction;
        const int candidate=distanceSquared(i);
        if (candidate<distance) {
            nearest=i;
            distance=candidate;
        }
    }
    const int reach=static_cast<int>(std::ceil(std::sqrt(distance)));
    return std::clamp(nearest+direction*reach,std::min(cut,limit),std::max(cut,limit));
}

void JoinApproach(std::vector<RimEdge>& path,std::span<const RimEdge> approach,Point offset,
    bool toPort,bool horizontalFirst,int stepLength)
{
    if (approach.empty()) return;
    const int length=static_cast<int>(approach.size());
    const int steps=std::max(1,length/stepLength);
    Point cursor=approach.front().Start()+(toPort ? Point{} : offset);
    for (int step=0; step<steps; ++step) {
        const int shift=toPort ? step+1 : steps-step;
        const Point moved{offset.x*shift/steps,offset.y*shift/steps};
        const int first=step*length/steps, end=(step+1)*length/steps;
        JoinCorners(path,cursor,approach[first].Start()+moved,horizontalFirst);
        for (int i=first; i<end; ++i) path.push_back({approach[i].high+moved,approach[i].outward});
        cursor=path.back().End();
    }
    if (!toPort) JoinCorners(path,cursor,approach.back().End(),horizontalFirst);
}

bool JoinDirectApproach(std::vector<RimEdge>& path,Point from,Point to,int outward,int stepLength)
{
    const auto tangent=Direction[(outward+1)%4], normal=Direction[outward];
    const auto delta=to-from;
    const int along=delta.x*tangent.x+delta.y*tangent.y;
    const int across=delta.x*normal.x+delta.y*normal.y;
    if (along<2) return false;
    const int turns=std::clamp(along/stepLength,1,along-1);
    Point cursor=from;
    // Space the lateral steps on the chord and leave a straight seat at
    // both ends. This also bypasses tiny steps already inside the window.
    for (int i=1; i<=turns; ++i) {
        const int station=i*along/(turns+1);
        const Point ahead=from+Point{tangent.x*station,tangent.y*station};
        const int before=across*(i-1)/turns, after=across*i/turns;
        const Point elbow=ahead+Point{normal.x*before,normal.y*before};
        JoinCorners(path,cursor,elbow,true);
        cursor=ahead+Point{normal.x*after,normal.y*after};
        JoinCorners(path,elbow,cursor,true);
    }
    JoinCorners(path,cursor,to,true);
    return true;
}

bool JoinReturningApproach(std::vector<RimEdge>& path,std::span<const RimEdge> approach,Point offset,
    int outward,bool toPort,int stepLength)
{
    if (approach.empty()) return false;
    const Point port=(toPort ? approach.back().End() : approach.front().Start())+offset;
    const Point anchor=toPort ? approach.front().Start() : approach.back().End();
    const Point tangent=Direction[(outward+(toPort ? 3 : 1))%4], normal=Direction[outward];
    const auto scale=[](Point direction,int count) { return Point{direction.x*count,direction.y*count}; };
    const auto along=[&](Point at) {
        const auto delta=at-port;
        return delta.x*tangent.x+delta.y*tangent.y;
    };
    const auto delta=anchor-port;
    const int across=delta.x*normal.x+delta.y*normal.y;
    if (std::abs(across)<2) return false;

    // The anchor can be level with or behind a forward-facing port. Use
    // the existing span's swept room for a short departure before turning
    // across and returning to the anchor.
    int room=std::max({along(anchor),along(anchor+offset),along(port-offset)});
    for (const auto& edge : approach)
        room=std::max({room,along(edge.Start()),along(edge.Start()+offset)});
    const int seat=std::min(room,stepLength);
    if (seat<=std::max(0,along(anchor))) return false;
    const Point departure=port+scale(tangent,seat);
    const Point side=scale(normal,across/2);
    std::array<Point,5> corners{port,departure,departure+side,anchor-scale(normal,across-across/2),anchor};
    if (toPort) std::ranges::reverse(corners);
    for (std::size_t i=1; i<corners.size(); ++i) JoinCorners(path,corners[i-1],corners[i],true);
    return true;
}

std::vector<RimEdge> WaveSection(std::span<const RimEdge> source,int offset,std::uint32_t variation)
{
    const auto start=source.front().Start(), end=source.back().End();
    const auto normal=Direction[source.front().outward];
    const auto shifted=[&](Point at,int depth) { return at+Point{normal.x*depth,normal.y*depth}; };
    std::vector<RimEdge> result;
    Point from=start;
    const auto extend=[&](Point to) {
        JoinCorners(result,from,to,true);
        from=to;
    };
    const int width=static_cast<int>(source.size());
    const int sections=width<=MaximumBoundaryDirectionLength ? 1 : (width+4)/5;
    const int reach=std::abs(offset), side=offset>0 ? 1 : -1;
    const int peak=(sections-1+static_cast<int>(variation&1u))/2;
    int previous=0;
    for (int section=0; section<sections; ++section) {
        const int station=section*width/sections;
        const auto anchor=source[station].Start();
        int depth=std::max(1,reach-std::abs(section-peak));
        if (depth==previous) depth+=depth==reach ? -1 : 1;
        extend(shifted(anchor,side*depth));
        const int next=(section+1)*width/sections;
        extend(shifted(next==width ? end : source[next].Start(),side*depth));
        previous=depth;
    }
    extend(end);
    return result;
}

std::vector<RimEdge> ShiftSection(std::span<const RimEdge> source,Point offset,bool horizontalFirst)
{
    const auto start=source.front().Start(), end=source.back().End();
    std::vector<RimEdge> result;
    JoinCorners(result,start,start+offset,horizontalFirst);
    for (const auto& edge : source) result.push_back({edge.high+offset,edge.outward});
    JoinCorners(result,end+offset,end,!horizontalFirst);
    return result;
}

std::vector<RimEdge> ShapeSection(std::span<const RimEdge> source,Point normal,int depth,bool earlyPeak)
{
    // Three translated parts can change curvature in the middle of a
    // window. Keep the entry and exit steps short enough for native corners.
    const int length=static_cast<int>(source.size());
    const int first=length/3, second=length*2/3;
    const int shallow=std::max(1,depth/4);
    const int shoulder=std::min(5,std::max(2,depth/2));
    const std::array offsets=earlyPeak ? std::array{shoulder,depth,shallow}
        : std::array{shallow,depth,shoulder};
    const std::array breaks{0,first,second,length};
    auto cursor=source.front().Start();
    std::vector<RimEdge> result;
    for (int part=0; part<3; ++part) {
        const Point shift{normal.x*offsets[part],normal.y*offsets[part]};
        JoinCorners(result,cursor,source[breaks[part]].Start()+shift,true);
        for (int i=breaks[part]; i<breaks[part+1]; ++i)
            result.push_back({source[i].high+shift,source[i].outward});
        cursor=result.back().End();
    }
    JoinCorners(result,cursor,source.back().End(),true);
    return result;
}

using SamplePoint=MapGenMacroTerrain::Point;

struct CurveFitError { double line, circle; };

constexpr std::array<int,3> MediumWindows{10,15,20};
constexpr double SimpleCurveResidual=.65;
constexpr int MinimumRefinementDepth=2;

CurveFitError FitSimpleCurve(std::span<const SamplePoint> positions)
{
    const auto fit=MapGenMacroTerrain::FitLineAndCircle(positions.data(),positions.data()+positions.size(),SimpleCurveResidual);
    return {fit.line,fit.arcProgress>=.85 ? fit.circle : std::numeric_limits<double>::infinity()};
}

std::vector<SamplePoint> SmoothCourse(std::span<const RimEdge> edges,bool closed)
{
    if (edges.empty()) return {};
    std::vector<SamplePoint> samples;
    samples.reserve(edges.size()+1);
    for (std::size_t i=0; i<=edges.size(); ++i) {
        const auto current=i==edges.size() ? edges.back().End() : edges[i].Start();
        const auto before=i ? edges[i-1].Start() : closed ? edges.back().Start() : current;
        const auto next=i<edges.size() ? edges[i].End() : closed ? edges.front().End() : current;
        // Filter the one-cell staircase before fitting the medium course.
        samples.push_back({(before.x+2.0*current.x+next.x)/4,(before.y+2.0*current.y+next.y)/4});
    }
    return samples;
}

double SimplicityPenalty(std::span<const RimEdge> edges)
{
    const auto samples=SmoothCourse(edges,false);
    double penalty=0;
    std::size_t windows=0;
    for (const auto width : MediumWindows) for (std::size_t i=0; i+width<samples.size(); i+=3) {
        const auto [line,circle]=FitSimpleCurve(std::span(samples).subspan(i,width+1));
        const auto residual=std::min(line,circle);
        if (residual<=SimpleCurveResidual)
            penalty+=1.0+(SimpleCurveResidual-residual)/SimpleCurveResidual;
        ++windows;
    }
    return windows ? penalty/static_cast<double>(windows) : 0.0;
}

}

std::map<Point,int> SweptArcSides(std::span<const RimEdge> before,std::span<const RimEdge> after)
{
    std::map<int,std::map<int,int>> crossings;
    const auto add=[&](std::span<const RimEdge> arc,int sign) {
        for (const auto& edge : arc) {
            const auto a=edge.Start(),b=edge.End();
            if (a.x==b.x) crossings[std::min(a.y,b.y)][a.x]+=sign*(a.y-b.y);
        }
    };
    add(before,-1);
    add(after,1);
    std::map<Point,int> sweep;
    for (const auto& [y,row] : crossings) {
        int winding=0;
        int from=row.begin()->first;
        for (const auto [x,step] : row) {
            if (winding) for (int u=from; u<x; ++u)
                sweep.emplace(Point{u,y},winding>0 ? BoundaryProfile::RightLayer : BoundaryProfile::LeftLayer);
            winding+=step;
            from=x;
        }
    }
    return sweep;
}

bool RetainsConnectedLayer(const MapDomain& ground,int side,const BoundaryLayerAt& before,
    const std::map<Point,int>& replacement)
{
    if (side<0) return true;
    const auto after=[&](Point at) {
        const auto change=replacement.find(at);
        return change==replacement.end() ? before(at) : change->second;
    };
    std::set<Point> anchors;
    bool changed=false;
    for (const auto& [at,layer] : replacement) {
        const int prior=before(at);
        if (prior==layer || (prior!=side && layer!=side)) continue;
        changed=true;
        if (layer==side) anchors.insert(at);
        for (const auto direction : Direction) {
            const auto near=at+direction;
            if (ground.Contains(near) && after(near)==side) anchors.insert(near);
        }
    }
    if (!changed) return true;
    if (anchors.empty()) return false;
    if (std::ranges::any_of(anchors,[&](Point at) {
        return std::ranges::none_of(Direction,[&](Point direction) {
            const auto near=at+direction;
            return ground.Contains(near) && after(near)==side;
        });
    })) return false;
    std::vector<Point> queue(anchors.begin(),anchors.end());
    std::vector<std::size_t> parent(queue.size()),pending(queue.size(),1);
    std::iota(parent.begin(),parent.end(),0);
    std::unordered_map<std::size_t,std::size_t> owner;
    for (std::size_t i=0; i<queue.size(); ++i) owner.emplace(ground.Index(queue[i]),i);
    const auto root=[&](std::size_t id) {
        while (parent[id]!=id) {
            parent[id]=parent[parent[id]];
            id=parent[id];
        }
        return id;
    };
    std::size_t components=queue.size();
    bool retained=std::ranges::any_of(queue,[&](Point at) { return before(at)==side; });
    for (std::size_t i=0; i<queue.size(); ++i) {
        const auto at=queue[i];
        auto from=root(owner.at(ground.Index(at)));
        for (const auto direction : Direction) {
            const auto near=at+direction;
            if (!ground.Contains(near) || after(near)!=side) continue;
            const auto [known,added]=owner.try_emplace(ground.Index(near),from);
            if (added) {
                ++pending[from];
                retained|=before(near)==side;
                queue.push_back(near);
            } else if (const auto other=root(known->second); from!=other) {
                parent[other]=from;
                pending[from]+=pending[other];
                --components;
            }
        }
        if (retained && components==1) return true;
        // If the smaller side of a cut is fully visited, no other probe
        // can reach it. Avoid flooding the main lake to prove the same cut.
        if (--pending[from]==0) return false;
    }
    return false;
}

std::vector<RimEdge> RimBetweenPorts(RimEdge entry,RimEdge exit,std::span<const Point> vertices)
{
    std::vector<RimEdge> rim{entry};
    auto cursor=entry.End();
    for (const auto vertex : vertices) {
        JoinCorners(rim,cursor,vertex,entry.outward%2!=0);
        cursor=vertex;
    }
    JoinCorners(rim,cursor,exit.Start(),exit.outward%2==0);
    rim.push_back(exit);
    return rim;
}

std::vector<RimEdge> BalanceNativeGuide(std::span<const RimEdge> guide,bool horizontalFirst)
{
    if (guide.size()<4) return {};
    const auto inlet=guide.front().End(),outlet=guide.back().Start();
    const auto chord=outlet-inlet;
    const auto distance=static_cast<std::size_t>(std::abs(chord.x)+std::abs(chord.y));
    if (2*(distance+2)<=guide.size()) {
        std::vector<RimEdge> direct{guide.front()};
        JoinCorners(direct,inlet,outlet,horizontalFirst);
        direct.push_back(guide.back());
        if (Continuous(direct,guide.front().Start()==guide.back().End())) return direct;
    }
    // Shorten a narrow return without moving either end of the window.
    // Both branches otherwise compete for the same native corner seats.
    std::size_t cutFirst=0,cutPast=0,saved=0;
    for (std::size_t first=1; first+6<guide.size(); ++first) {
        const auto& entry=guide[first];
        const auto normal=Direction[entry.outward];
        for (std::size_t past=first+6; past<std::min(guide.size()-1,first+19); ++past) {
            const auto& exit=guide[past-1];
            if (exit.outward!=(entry.outward^2)) continue;
            const auto delta=exit.high-entry.high;
            const int width=delta.x*normal.x+delta.y*normal.y;
            if (delta!=Point{normal.x*width,normal.y*width} || width<0 || width>5) continue;
            const auto length=exit.End()-entry.Start();
            const auto span=static_cast<std::size_t>(std::abs(length.x)+std::abs(length.y));
            if (!span || past-first<span+6 || past-first-span<=saved) continue;
            cutFirst=first;
            cutPast=past;
            saved=past-first-span;
        }
    }
    if (saved) {
        std::vector<RimEdge> shortened(guide.begin(),guide.begin()+cutFirst);
        JoinCorners(shortened,guide[cutFirst].Start(),guide[cutPast-1].End(),horizontalFirst);
        shortened.insert(shortened.end(),guide.begin()+cutPast,guide.end());
        if (Continuous(shortened,guide.front().Start()==guide.back().End())) return shortened;
    }
    constexpr std::size_t window=8;
    std::vector<RimEdge> balanced{guide.front()};
    for (std::size_t first=1; first+1<guide.size();) {
        const int outward=guide[first].outward;
        int across=-1;
        std::size_t end=first+1;
        for (; end+1<guide.size() && end-first<window; ++end) {
            const int heading=guide[end].outward;
            if (heading==outward) continue;
            if (heading==(outward^2) || (across>=0 && across!=heading)) break;
            across=heading;
        }
        if (across>=0) JoinCorners(balanced,guide[first].Start(),guide[end-1].End(),horizontalFirst);
        else balanced.insert(balanced.end(),guide.begin()+first,guide.begin()+end);
        first=end;
    }
    balanced.push_back(guide.back());
    if (std::ranges::equal(guide,balanced) || !Continuous(balanced,guide.front().Start()==guide.back().End())) return {};
    return balanced;
}

std::vector<RimEdge> OffsetNativeGuide(std::span<const RimEdge> guide,Point offset)
{
    constexpr std::size_t endpointRoom=2;
    if (guide.size()<=2*endpointRoom+1) return {};
    auto shifted=ShiftSection(guide.subspan(endpointRoom,guide.size()-2*endpointRoom),offset,true);
    std::vector<RimEdge> route(guide.begin(),guide.begin()+endpointRoom);
    route.insert(route.end(),shifted.begin(),shifted.end());
    route.insert(route.end(),guide.end()-endpointRoom,guide.end());
    if (!Continuous(route,guide.front().Start()==guide.back().End())) return {};
    return route;
}

std::vector<RimEdge> RejoinNativeGuide(std::span<const RimEdge> guide,const Contour& reference)
{
    const auto& old=reference.Edges();
    if (guide.size()<4 || old.size()<4 || guide.front().Start()==guide.back().End()) return {};
    const auto begin=guide.front().End(), end=guide.back().Start();
    const auto distance=[](Point a,Point b) { return std::abs(a.x-b.x)+std::abs(a.y-b.y); };
    std::size_t first=0, past=0;
    int best=9;
    for (std::size_t i=0; i<old.size(); ++i) {
        const int entryDistance=distance(old[i].Start(),begin);
        if (entryDistance>=best) continue;
        const std::size_t endLimit=std::min(i+guide.size()+8,reference.closed ? i+old.size()-1 : old.size());
        for (std::size_t j=i+1; j<=endLimit; ++j) {
            const int rank=entryDistance+distance(old[(j-1)%old.size()].End(),end);
            if (rank<best) { first=i; past=j; best=rank; }
        }
    }
    if (first==past) return {};
    std::vector<RimEdge> route{guide.front()};
    JoinCorners(route,begin,old[first].Start(),guide.front().outward%2==0);
    for (auto i=first; i<past; ++i) route.push_back(old[i%old.size()]);
    JoinCorners(route,route.back().End(),end,guide.back().outward%2!=0);
    route.push_back(guide.back());
    if (std::ranges::equal(route,guide) || !Continuous(route,false)) return {};
    return route;
}

CurveSimplicity MeasureCurveSimplicity(const Contour& contour)
{
    CurveSimplicity result;
    auto samples=SmoothCourse(contour.Edges(),contour.closed);
    if (samples.empty()) return result;
    const auto length=contour.Edges().size();
    if (contour.closed) {
        const auto wrap=std::min<std::size_t>(length-1,MediumWindows.back());
        const std::vector tail(samples.begin()+1,samples.begin()+1+wrap);
        samples.insert(samples.end(),tail.begin(),tail.end());
    }
    for (const auto width : MediumWindows) {
        if (length<static_cast<std::size_t>(width)) continue;
        for (std::size_t i=0; i<length && i+width<samples.size(); i+=3) {
            const auto [line,circle]=FitSimpleCurve(std::span(samples).subspan(i,width+1));
            ++result.windows;
            if (line<=SimpleCurveResidual) ++result.nearLine;
            else if (circle<=SimpleCurveResidual) ++result.nearCircle;
        }
    }
    return result;
}

std::vector<MapGenMacroTerrain::Reach> MeasureMacroReaches(const Contour& contour)
{
    std::vector<MapGenMacroTerrain::Point> path;
    path.reserve(contour.Edges().size()+1);
    for (const auto& edge : contour.Edges()) {
        const auto at=edge.Start();
        path.emplace_back(at.x,at.y);
    }
    if (!path.empty()) {
        const auto at=contour.Edges().back().End();
        path.emplace_back(at.x,at.y);
    }
    return MapGenMacroTerrain::Scan(path,contour.closed);
}

ContourEditor::ContourEditor(HeightField& ground,Contour& contour,const std::vector<bool>& protectedCells,
    CurveRegionValues* wet,WalkConnectivity* walking)
    : ground_(ground),contour_(contour),protectedCells_(protectedCells),wet_(wet),rules_(ProfileFor(contour)),walking_(walking)
{
    if (contour.waterRegion && (!wet || wet->empty())) throw std::invalid_argument("shore contour edit requires water region owners");
}

int ContourEditor::LayerAt(Point at) const
{
    const int level=ground_.Level(at);
    if (level==HeightField::Outside) return BoundaryProfile::LeftLayer-1;
    return rules_.EditLayer(contour_,level,wet_ ? (*wet_)[ground_.Index(at)] : 0);
}

bool ContourEditor::CanChange(Point at,int layer) const
{
    return (layer==BoundaryProfile::LeftLayer || layer==BoundaryProfile::RightLayer)
        && (protectedCells_.empty() || !protectedCells_[ground_.Index(at)]);
}

bool ContourEditor::Apply(std::span<const RimEdge> oldEdges,std::span<const RimEdge> newEdges,const std::map<Point,int>& clearance,
    bool keepsNativeRoom)
{
    constexpr int left=BoundaryProfile::LeftLayer, right=BoundaryProfile::RightLayer;
    std::map<int,std::vector<int>> crossings;
    const auto collect = [&](std::span<const RimEdge> edges) {
        for (const auto& edge : edges) {
            const auto from=edge.Start(), to=edge.End();
            if (from.x==to.x) crossings[std::min(from.y,to.y)].push_back(from.x);
        }
    };
    collect(oldEdges);
    collect(newEdges);

    // XOR of the old and new boundary fills gives precisely the cells that
    // change sides. The surface and its directed edges are validated together.
    std::map<Point,int> changes;
    for (auto& [y,row] : crossings) {
        std::ranges::sort(row);
        if (row.size()%2) return false;
        for (std::size_t i=0; i<row.size(); i+=2) for (int x=row[i]; x<row[i+1]; ++x) {
            const Point at{x,y};
            const int original=LayerAt(at);
            if (!CanChange(at,original)) return false;
            changes.emplace(at,original==left ? right : left);
        }
    }
    const auto layer = [&](Point at) {
        const auto changed=changes.find(at);
        return changed==changes.end() ? LayerAt(at) : changed->second;
    };
    if (keepsNativeRoom) {
        const auto pinched=[&](Point at,Point axis,auto&& sideAt) {
            const int side=sideAt(at);
            return (side==left || side==right) && sideAt(at-axis)==(side^1) && sideAt(at+axis)==(side^1);
        };
        const auto newPinch=[&](Point at) {
            const auto original=[&](Point p) { return LayerAt(p); };
            for (int i=0; i<2; ++i) {
                const auto axis=Direction[i],along=Direction[i^1];
                if (!pinched(at,axis,layer) || pinched(at,axis,original)) continue;
                int length=1;
                for (const auto step : {along,Direction[(i^1)^2]}) {
                    auto next=at+step;
                    for (int n=0; n<2 && layer(next)==layer(at) && pinched(next,axis,layer); ++n,next=next+step)
                        ++length;
                }
                if (length>=3) return true;
            }
            return false;
        };
        for (const auto& [at,side] : changes) {
            if (newPinch(at) || std::ranges::any_of(Direction,[&](Point step) { return newPinch(at+step); })) return false;
        }
    }
    if (std::ranges::any_of(newEdges,[&](const RimEdge& edge) {
        return layer(edge.high)!=right || layer(edge.Low())!=left;
    })) return false;
    if (!clearance.empty()) {
        bool improves=false;
        for (const auto& [at,target] : clearance) {
            const bool served=LayerAt(at)==target, willServe=layer(at)==target;
            if (served && !willServe) return false;
            improves|=!served && willServe;
        }
        if (!improves) return false;
    }

    if (!RetainsConnectedLayer(ground_,rules_.connectedLayer,[&](Point at) { return LayerAt(at); },changes)) return false;

    const std::set<RimEdge> oldRim(oldEdges.begin(),oldEdges.end()), newRim(newEdges.begin(),newEdges.end());
    for (const auto& [at,after] : changes) for (int dir=0; dir<4; ++dir) {
        const auto next=at+Direction[dir];
        if (!ground_.Contains(next)) continue;
        const int beforeDifference=LayerAt(at)-LayerAt(next), afterDifference=after-layer(next);
        if (std::abs(afterDifference)>1) return false;
        if (beforeDifference==afterDifference) continue;
        if (beforeDifference && !oldRim.contains(beforeDifference>0 ? RimEdge{at,dir} : RimEdge{next,dir^2}))
            return false;
        if (afterDifference && !newRim.contains(afterDifference>0 ? RimEdge{at,dir} : RimEdge{next,dir^2}))
            return false;
    }
    if (walking_ && !changes.empty()) {
        WalkConnectivity::Changes proposed,previous;
        for (const auto& [at,side] : changes) {
            auto cell=rules_.SurfaceForSide(contour_,side);
            if (!contour_.waterRegion && wet_ && !wet_->empty()) cell.waterOwner=(*wet_)[ground_.Index(at)];
            walking_->AddGroundChange(proposed,at,cell);
        }
        if (walking_->Accept(proposed,previous)) return false;
    }
    for (const auto& [at,side] : changes) {
        if (rules_.heightStep) ground_.EditRegionLevel(at,contour_.low+rules_.heightStep*side);
        if (contour_.waterRegion) wet_->Set(ground_.Index(at),rules_.SurfaceForSide(contour_,side).waterOwner);
    }
    return true;
}

static bool HasDiscardableArea(const Contour& contour,std::span<const RimEdge> ring)
{
    const auto area=TwiceDirectedArea(ring);
    return area && std::abs(area)<=2*MaximumDiscardedLoopArea && (!contour.waterRegion || area>0);
}

bool IsDiscardableClosedLoop(const Contour& contour)
{
    return contour.closed && HasDiscardableArea(contour,contour.Edges());
}

bool DiscardSmallLoop(const MapDomain& domain,Contour& contour,const std::vector<bool>& protectedCells,
    WalkConnectivity* walking)
{
    if (contour.Edges().empty()) return false;
    auto ring=contour.Edges();
    if (!contour.closed) {
        // An open tip can enclose a small pocket with the map perimeter.
        // The perimeter completes its geometry without owning any tiles.
        if (ring.size()>2*MaximumDiscardedLoopArea) return false;
        const auto start=ring.front().Start(), finish=ring.back().End();
        const auto base=ring.size();
        const auto close=[&](bool clockwise) {
            auto cursor=finish;
            while (cursor!=start && ring.size()-base<4*MaximumDiscardedLoopArea) {
                std::optional<RimEdge> next;
                for (int d=0; d<4; ++d) {
                    const auto edge=FromCorner(cursor,d);
                    const bool inside=domain.Contains(edge.high), outside=domain.Contains(edge.Low());
                    if ((clockwise && inside && !outside) || (!clockwise && !inside && outside)) {
                        next=edge;
                        break;
                    }
                }
                if (!next) break;
                ring.push_back(*next);
                cursor=next->End();
            }
            return cursor==start && HasDiscardableArea(contour,ring);
        };
        if (!close(true)) {
            ring.resize(base);
            if (!close(false)) return false;
        }
    }
    if (!HasDiscardableArea(contour,ring)) return false;
    const auto sweep=SweptArcSides(ring,{});
    if (sweep.empty() || std::ranges::any_of(sweep,[&](const auto& change) {
        const auto at=change.first;
        return !domain.Contains(at) || (!protectedCells.empty() && protectedCells[domain.Index(at)]);
    })) return false;
    if (walking) {
        const auto& profile=ProfileFor(contour);
        WalkConnectivity::Changes proposed,previous;
        for (const auto& [at,side] : sweep) walking->AddGroundChange(proposed,at,profile.SurfaceForSide(contour,side));
        if (walking->Accept(proposed,previous)) return false;
    }
    contour={contour.low,contour.closed,{},contour.waterRegion,contour.heightStep};
    return true;
}

bool ContourEditor::ShapeParallelLedge(std::uint32_t seed)
{
    // The lower crest and the upper toe can occupy adjacent cells.
    // The map chooses a tendency, then each reach chooses its own extent.
    // Both mostly open and mostly touching terraces are possible.
    constexpr int shelf=2, shoulder=2, minimumWidth=6;
    auto& edges=contour_.edges_;
    if (!contour_.closed || contour_.low<4 || edges.empty()) return false;
    const auto closeness=CoordinateHash(ground_.Width(),ground_.Height(),seed^0x74696572u)%101;
    const auto gapAt=[&](const RimEdge& edge) {
        const auto normal=Direction[edge.outward];
        auto probe=edge.high;
        for (int gap=0; gap<=6; ++gap) {
            probe=probe+normal;
            const int level=ground_.Level(probe);
            if (level==contour_.low-4) return gap;
            if (level!=contour_.low) break;
        }
        return 0;
    };
    bool changed=false;
    // Process from the end. Each accepted edit leaves earlier indices intact.
    for (int end=static_cast<int>(edges.size()); end>0;) {
        const auto edge=edges[end-1];
        const int gap=gapAt(edge);
        int first=end-1;
        while (first && edges[first-1].outward==edge.outward && gapAt(edges[first-1])==gap) --first;
        const int length=end-first;
        end=first;
        if (gap<=shelf || length<minimumWidth) continue;
        const auto normal=Direction[edge.outward];
        const auto at=edges[first+length/2].high;
        const auto rank=CoordinateHash(at.x,at.y,seed);
        // A lower tier already brought close can carry the same accent
        // up through a third tier, with independent room for both returns.
        const auto beyond=at+Point{normal.x*(gap+shelf+1),normal.y*(gap+shelf+1)};
        const bool stacked=contour_.low>=8 && ground_.Level(beyond)==contour_.low-8;
        if (!stacked && rank%100>=closeness) continue;
        // At an outward turn the return continues the adjacent edge. Keep
        // shoulder room where extending it would retrace a concave corner.
        const auto before=edges[(first+edges.size()-1)%edges.size()].outward;
        const auto after=edges[(first+length)%edges.size()].outward;
        const int left=stacked || before==(edge.outward+3)%4 ? 0 : shoulder;
        const int right=stacked || after==(edge.outward+1)%4 ? 0 : shoulder;
        const int available=length-left-right;
        if (available<minimumWidth) continue;
        const bool full=stacked || (rank/100)%100<closeness;
        const int width=full ? available : minimumWidth+static_cast<int>((rank/10000)%(available-minimumWidth+1));
        const int start=first+left+static_cast<int>(CoordinateHash(at.y,at.x,rank)%(available-width+1));
        const int move=gap-shelf;
        const auto source=std::span(edges).subspan(start,width);
        auto replacement=ShiftSection(source,{normal.x*move,normal.y*move},true);
        std::vector<RimEdge> actual(edges.begin(),edges.begin()+start);
        actual.insert(actual.end(),replacement.begin(),replacement.end());
        actual.insert(actual.end(),edges.begin()+start+width,edges.end());
        if (!Continuous(actual,true) || !Apply(source,replacement,{},true)) continue;
        edges=std::move(actual);
        changed=true;
    }
    return changed;
}

void ContourEditor::VaryRepeatedBends(const CurveWave& wave,std::uint32_t seed)
{
    const auto guide=std::span<const RimEdge>(contour_.edges_);
    const int count=static_cast<int>(guide.size());
    ContourHistory history;
    std::vector<RimEdge> actual;
    if (contour_.closed)
        for (const auto& edge : guide.last(std::min<std::size_t>(guide.size(),ContourHistory::Window/2))) history.Append(edge);
    const auto afterRun=[&](int first) {
        int next=first+1;
        while (next<count && guide[first].outward==guide[next].outward) ++next;
        return next;
    };
    const auto score=[&](std::span<const RimEdge> edges) {
        auto prospective=history;
        int result=0;
        for (const auto& edge : edges) result+=prospective.Append(edge);
        return result;
    };
    const auto keep=[&](std::span<const RimEdge> edges) {
        actual.insert(actual.end(),edges.begin(),edges.end());
        for (const auto& edge : edges) history.Append(edge);
    };
    for (int first=0; first<count;) {
        const int corner=afterRun(first);
        if (corner<count) {
            const int returnAt=afterRun(corner);
            if (returnAt<count && guide[returnAt].outward==guide[first].outward && returnAt-corner<=4) {
                const int end=afterRun(returnAt);
                const auto source=guide.subspan(first,end-first);
                const int before=corner-first, after=end-returnAt;
                const auto cornerAt=guide[corner].Start();
                const auto rank=CoordinateHash(cornerAt.x,cornerAt.y,seed);
                const double strength=wave.At(guide[corner].high);
                if (before>=2 && after>=2 && before+after<=16 && rank%100<strength && strength<50.) {
                    const int repeat=score(source);
                    const auto tangent=guide[first].End()-guide[first].Start();
                    const auto back=guide[returnAt].Start();
                    const int sign=(rank&1u) ? 1 : -1;
                    for (const int shift : {sign,-sign}) {
                        if (before+shift<2 || after-shift<2) continue;
                        if (std::max(before+shift,after-shift)>std::max({before,after,7})) continue;
                        if (!repeat) break;
                        const Point offset{tangent.x*shift,tangent.y*shift};
                        std::vector<RimEdge> candidate;
                        JoinCorners(candidate,source.front().Start(),cornerAt+offset,true);
                        JoinCorners(candidate,cornerAt+offset,back+offset,true);
                        JoinCorners(candidate,back+offset,source.back().End(),true);
                        if (score(candidate)>=repeat) continue;
                        auto combined=actual;
                        combined.insert(combined.end(),candidate.begin(),candidate.end());
                        combined.insert(combined.end(),guide.begin()+end,guide.end());
                        if (!Continuous(combined,contour_.closed) || !Apply(source,candidate,{},true)) continue;
                        keep(candidate);
                        first=end;
                        break;
                    }
                    if (first==end) continue;
                }
            }
        }
        keep(guide.subspan(first,corner-first));
        first=corner;
    }
    contour_.edges_=std::move(actual);
}

int ContourEditor::RefineSimpleRuns(std::span<const RimEdge> guide,const CurveWave& wave,double areaBalance,int targetArea)
{
    auto& actual=contour_.edges_;
    int areaChange=areaBalance ? TwiceDirectedArea(actual)-targetArea : 0;
    constexpr int window=15, context=12;
    int changed=0;
    for (int at=0; at+window<static_cast<int>(actual.size());) {
        const auto current=std::span<const RimEdge>(actual);
        const int reach=rules_.curve.StyleOffset(wave.At(actual[at+window/2].high));
        // Leave room for native tile approaches within the local style budget.
        const int maximumDepth=std::min(4,reach-CliffPortApproach);
        if (maximumDepth<MinimumRefinementDepth) { at+=5; continue; }
        // Use the same scales as the paved-course audit. A short straight
        // can disappear in the 15-cell fit if the last few cells already
        // turn. Keep one choice set for the entire neighborhood.
        const int span=std::min(MediumWindows.back(),static_cast<int>(actual.size())-at);
        const auto samples=SmoothCourse(current.subspan(at,span),false);
        if (std::ranges::none_of(MediumWindows,[&](int width) {
            if (width>span) return false;
            const auto [line,circle]=FitSimpleCurve(std::span(samples).first(width+1));
            return std::min(line,circle)<=SimpleCurveResidual;
        })) {
            at+=5;
            continue;
        }
        const int left=std::max(0,at-context), right=std::min(static_cast<int>(actual.size()),at+window+context);
        const double before=SimplicityPenalty(current.subspan(left,right-left));
        struct Choice {
            int first, last, depth;
            std::vector<RimEdge> edges;
            double score;
            int areaChange;
        };
        std::vector<Choice> choices;
        // On a short open arc both fixed approaches consume part of the
        // window. Scale the same proposals to the available middle.
        const bool shortArc=!contour_.closed && actual.size()<=static_cast<std::size_t>(MediumWindows.back());
        const auto widths=shortArc ? std::array{4,6} : std::array{6,9};
        int middle=at+window/2;
        if (shortArc) {
            const auto movable=[&](const RimEdge& edge) {
                return CanChange(edge.high,LayerAt(edge.high)) && CanChange(edge.Low(),LayerAt(edge.Low()));
            };
            const auto first=std::ranges::find_if(current,movable);
            const auto past=std::ranges::find_if(current | std::views::reverse,movable).base();
            if (first>=past) break;
            middle=static_cast<int>(((first-current.begin())+(past-current.begin()))/2);
        }
        for (const int width : widths) for (const int shift : {-1,0,1}) {
            const int start=shortArc ? middle-width/2+shift : at+5+3*shift;
            if (start<left) continue;
            const int end=start+width;
            if (end>=right) continue;
            const auto source=current.subspan(start,width);
            const auto delta=source.back().End()-source.front().Start();
            const bool alongX=std::abs(delta.x)>=std::abs(delta.y);
            if (std::max(std::abs(delta.x),std::abs(delta.y))<4) continue;
            const auto normal=Direction[alongX ? 2 : 1];
            for (int depth=maximumDepth; depth>=MinimumRefinementDepth; --depth) for (const int side : {1,-1}) {
                const int offset=side*depth;
                auto replacement=ShiftSection(source,{normal.x*offset,normal.y*offset},true);
                const bool room=std::ranges::all_of(replacement,[&](const RimEdge& edge) {
                    const auto facing=Direction[edge.outward];
                    return CanChange(edge.high-facing,LayerAt(edge.high-facing))
                        && CanChange(edge.Low()+facing,LayerAt(edge.Low()+facing));
                });
                if (!room) continue;
                std::vector<RimEdge> neighborhood(current.begin()+left,current.begin()+start);
                neighborhood.insert(neighborhood.end(),replacement.begin(),replacement.end());
                neighborhood.insert(neighborhood.end(),current.begin()+end,current.begin()+right);
                const double after=SimplicityPenalty(neighborhood);
                const int change=areaBalance ? TwiceDirectedArea(replacement)-TwiceDirectedArea(source) : 0;
                if (after+.12<before) choices.push_back({start,end,depth,std::move(replacement),
                    after+.012*depth+AreaChangeCost(areaChange,change,areaBalance),change});
            }
        }
        std::ranges::stable_sort(choices,{},&Choice::score);
        bool edited=false;
        for (const auto& choice : choices) {
            const auto source=current.subspan(choice.first,choice.last-choice.first);
            const auto insideBudget=[&](Point at,const RimEdge* original) {
                const auto previous=original ? original->Start() : at;
                bool inside=false, interior=false, canMoveInward=!original;
                for (const auto& edge : guide) {
                    const auto anchor=edge.Start();
                    const auto next=anchor-at, prior=anchor-previous;
                    const int distance=std::abs(next.x)+std::abs(next.y);
                    inside|=distance<=reach;
                    interior|=distance<reach;
                    canMoveInward|=std::abs(prior.x)+std::abs(prior.y)<reach;
                    if (inside && canMoveInward) return true;
                }
                return inside && !interior;
            };
            const auto steps=std::views::iota(0,static_cast<int>(choice.edges.size()));
            if (!std::ranges::all_of(steps,[&](int step) {
                // A cardinal shift adds depth edges at each shoulder. Every
                // body edge retains its station and must keep full reach if already there.
                const int index=step-choice.depth;
                const auto* original=index>=0 && index<static_cast<int>(source.size()) ? &source[index] : nullptr;
                return insideBudget(choice.edges[step].Start(),original);
            })) continue;
            std::vector<RimEdge> next(actual.begin(),actual.begin()+choice.first);
            next.insert(next.end(),choice.edges.begin(),choice.edges.end());
            next.insert(next.end(),actual.begin()+choice.last,actual.end());
            if (!Continuous(next,contour_.closed) || !Apply(source,choice.edges,{},true)) continue;
            actual=std::move(next);
            areaChange+=choice.areaChange;
            at=choice.first+static_cast<int>(choice.edges.size());
            ++changed;
            edited=true;
            break;
        }
        if (!edited) at+=5;
    }
    return changed;
}

void ContourEditor::SmoothNarrowReturns()
{
    auto& edges=contour_.edges_;
    for (int first=0; first<static_cast<int>(edges.size());) {
        const int count=static_cast<int>(edges.size());
        const auto entry=edges[first];
        const auto normal=Direction[entry.outward];
        const auto edge=[&](int station) { return edges[station%count]; };
        int last=first+5;
        const int limit=std::min(first+18,contour_.closed ? first+count-3 : count-2);
        for (; last<=limit; ++last) {
            const auto exit=edge(last);
            if (exit.outward!=(entry.outward^2)) continue;
            if (exit.high==entry.high || exit.high==entry.high+normal+normal) break;
        }
        if (last>limit || (!contour_.closed && first==0)) { ++first; continue; }

        std::vector<RimEdge> source,replacement;
        for (int i=first; i<=last; ++i) source.push_back(edge(i));
        JoinCorners(replacement,source.front().Start(),source.back().End(),true);
        if (replacement.empty() || replacement.size()>=source.size()) { ++first; continue; }
        std::vector<RimEdge> next;
        if (!contour_.closed) next.insert(next.end(),edges.begin(),edges.begin()+first);
        next.insert(next.end(),replacement.begin(),replacement.end());
        for (int i=last+1; i<(contour_.closed ? first+count : count); ++i) next.push_back(edge(i));
        if (!Continuous(next,contour_.closed) || !Apply(source,replacement)) { ++first; continue; }
        edges=std::move(next);
        if (contour_.closed) first=0;
    }
}

CurveWaveSections ContourEditor::ShapeRuns(const CurveWave& wave,std::uint32_t seed)
{
    constexpr int broadSpan=12;
    const auto& shaping=rules_.curve;
    const int cornerRoom=shaping.cornerRoom, minimumWidth=shaping.minimumShoulder;
    const bool fitShortRuns=shaping.fitShortRuns;
    double areaBalance=wave.strength ? wave.areaBalance : 0.;
    const int initialArea=areaBalance || (contour_.closed && wave.strength) ? TwiceDirectedArea(contour_.edges_) : 0;
    if (contour_.closed && initialArea) {
        // One normal wave can displace a large fraction of a short loop.
        // Prefer bends that balance one another without limiting amplitude.
        constexpr double windowArea=MediumWindows.back()*MediumWindows.back();
        const double relative=2.*windowArea/std::abs(initialArea);
        areaBalance=std::max(areaBalance,std::min(.5,.12*(relative-1.)));
    }
    const int targetArea=initialArea+2*wave.targetAreaDelta;
    if (wave.strength) VaryRepeatedBends(wave,seed);

    auto guide=contour_.edges_;
    if (contour_.closed) {
        const auto seam=std::ranges::find_if(guide,[&](const RimEdge& edge) {
            return edge.outward!=guide.back().outward;
        });
        std::rotate(guide.begin(),seam,guide.end());
    }
    std::mt19937 random(seed);
    std::vector<RimEdge> actual;
    const auto room=[&](Point at) { return CanChange(at,LayerAt(at)); };
    const auto keep=[&](int first,int last) { actual.insert(actual.end(),guide.begin()+first,guide.begin()+last); };
    const auto hasNativeClearance=[&](std::span<const RimEdge> path) {
        return std::ranges::all_of(path,[&](const RimEdge& edge) {
            const auto normal=Direction[edge.outward];
            return room(edge.high-normal) && room(edge.high) && room(edge.Low()) && room(edge.Low()+normal);
        });
    };
    const auto fitsCourse=[&](int keptFrom,int first,int past,std::span<const RimEdge> replacement) {
        auto combined=actual;
        combined.insert(combined.end(),guide.begin()+keptFrom,guide.begin()+first);
        combined.insert(combined.end(),replacement.begin(),replacement.end());
        combined.insert(combined.end(),guide.begin()+past,guide.end());
        return Continuous(combined,contour_.closed);
    };
    const int count=static_cast<int>(guide.size());
    std::vector<double> strengths;
    strengths.reserve(guide.size());
    for (const auto& edge : guide) strengths.push_back(wave.At(edge.high));
    struct SectionChoice {
        int past, depth;
        std::vector<RimEdge> edges;
        double cost=0;
        int areaChange=0;
    };
    int areaChange=areaBalance ? TwiceDirectedArea(guide)-targetArea : 0;
    const auto chooseSection=[&](int keptFrom,int first,std::vector<SectionChoice> choices) {
        std::erase_if(choices,[&](const SectionChoice& choice) { return !hasNativeClearance(choice.edges); });
        const double strength=strengths[first]/100.;
        const bool rankStyle=strength>0. && choices.size()>1 && choices.front().past-first>MaximumBoundaryDirectionLength;
        if (rankStyle) {
            const int longest=std::ranges::max_element(choices,{},&SectionChoice::past)->past;
            for (std::size_t i=0; i<choices.size(); ++i) {
                auto& choice=choices[i];
                constexpr int context=11;
                const auto left=actual.size()>context ? actual.end()-context : actual.begin();
                std::vector<RimEdge> reach(left,actual.end());
                reach.insert(reach.end(),guide.begin()+keptFrom,guide.begin()+first);
                reach.insert(reach.end(),choice.edges.begin(),choice.edges.end());
                reach.insert(reach.end(),guide.begin()+choice.past,guide.begin()+std::min(count,choice.past+context));
                // At high wave a simpler course should cost several cells
                // of amplitude, so a translated straight run cannot win on
                // depth alone.
                choice.cost=-.8*choice.depth+strength*(10.0*SimplicityPenalty(reach)+.045*(longest-choice.past))
                    +(1.0-strength)*.25*i/std::max<std::size_t>(1,choices.size()-1);
            }
        }
        if (areaBalance) for (auto& choice : choices) {
            const auto source=std::span<const RimEdge>(guide).subspan(first,choice.past-first);
            choice.areaChange=TwiceDirectedArea(choice.edges)-TwiceDirectedArea(source);
            choice.cost+=AreaChangeCost(areaChange,choice.areaChange,areaBalance);
        }
        if (rankStyle || areaBalance) std::ranges::stable_sort(choices,{},&SectionChoice::cost);
        for (const auto& choice : choices) {
            const auto source=std::span<const RimEdge>(guide).subspan(first,choice.past-first);
            if (!fitsCourse(keptFrom,first,choice.past,choice.edges)) continue;
            if (!Apply(source,choice.edges,{},true)) continue;
            areaChange+=choice.areaChange;
            keep(keptFrom,first);
            actual.insert(actual.end(),choice.edges.begin(),choice.edges.end());
            return choice.past;
        }
        return first;
    };
    const auto placeShoulder=[&](int start,std::span<const int> widths,int depth,int preferredSide,std::uint32_t variation) {
        std::vector<SectionChoice> choices;
        for (const auto width : widths) {
            const auto source=std::span<const RimEdge>(guide).subspan(start,width);
            const int localReach=shaping.StyleOffset(std::ranges::min(std::span(strengths).subspan(start,width)));
            for (int level=std::min({depth,localReach,std::max(1,(width-2)/2)}); level>0; --level) for (const int side : {preferredSide,-preferredSide}) {
                choices.push_back({start+width,level,WaveSection(source,side*level,variation)});
                if (localReach>=7 && width>=12 && level>=3) {
                    const auto normal=Direction[source.front().outward];
                    choices.push_back({start+width,level,ShapeSection(source,{normal.x*side,normal.y*side},level,variation&1u)});
                }
            }
        }
        return chooseSection(start,start,std::move(choices));
    };
    CurveWaveSections sections;
    const auto placeCurvedWave=[&](int start,int straightEnd) {
        const int first=straightEnd-start>1 ? start+1 : start;
        const int reach=shaping.StyleOffset(strengths[first]);
        if (reach<3) return start;
        const int heading=guide[first].outward;
        int steps=0, crossSteps=0, crossHeading=-1;
        const auto variation=CoordinateHash(guide[first].high.x,guide[first].high.y,seed);
        // On a small ring a long translation can move two opposite faces
        // together without changing the signed area. Keep the bend local to
        // one side of the loop and retain its full lateral wave allowance.
        const int window=18+static_cast<int>(variation%7);
        const int span=contour_.closed ? std::min(window,count/4) : window;
        const int sign=CoordinateHash(guide[first].high.x,guide[first].high.y,seed^0x8b4513u)&1u ? 1 : -1;
        const auto fitArc=[&](int finish,Point direction,int amplitude) {
            const auto section=std::span<const RimEdge>(guide).subspan(first,finish-first);
            const auto minimum=std::ranges::min(std::span(strengths).subspan(first,finish-first));
            amplitude=std::min(amplitude,shaping.StyleOffset(minimum));
            std::vector<SectionChoice> choices;
            for (int depth=amplitude; depth>=2; --depth) for (const int side : {sign,-sign}) {
                auto moved=ShiftSection(section,{direction.x*depth*side,direction.y*depth*side},true);
                choices.push_back({finish,depth,std::move(moved)});
                if (reach>=7 && section.size()>=12 && depth>=3)
                    choices.push_back({finish,depth,ShapeSection(section,{direction.x*side,direction.y*side},depth,variation&1u)});
            }
            return chooseSection(start,first,std::move(choices))!=first;
        };
        if (first>start) {
            int steppedEnd=first;
            for (int i=first; i<std::min(count-1,first+span); ++i) {
                const int direction=guide[i].outward;
                if (direction==heading) {
                    if (++steps>=8 && crossSteps>=2) steppedEnd=i+1;
                } else {
                    if (direction==(heading^2) || (crossHeading>=0 && crossHeading!=direction)) break;
                    crossHeading=direction;
                    ++crossSteps;
                }
            }
            if (steppedEnd>first && fitArc(steppedEnd,Direction[heading],reach)) return steppedEnd;
        }
        const int windowsPerSection=static_cast<int>(std::lround(std::lerp(146.,46.,strengths[first]/100.)));
        if (straightEnd-start>=broadSpan+4 || sections.complex>=std::max(1,count/windowsPerSection)) return start;
        // Use arc length for more complex bends and hairpins. The chord
        // only ranks the lateral directions. Shorter windows can turn where
        // a longer proposal crosses a neighboring curve or a fixed part.
        const int available=std::min(span,count-1-first);
        for (const int length : {available,available-6,available-12,8}) {
            if (length<8 || length>available || length<=straightEnd-first) continue;
            const int finish=first+length;
            const auto chord=guide[finish-1].End()-guide[first].Start();
            const int acrossX=std::abs(chord.y), acrossY=std::abs(chord.x);
            const int width=std::max(acrossX,acrossY);
            if (width<3) continue;
            const int amplitude=std::min(reach,std::max(2,width/2));
            const Point normal=acrossX>acrossY ? Direction[1] : Direction[2];
            if (fitArc(finish,normal,amplitude) || (std::min(acrossX,acrossY)>0 && fitArc(finish,{normal.y,normal.x},amplitude))) {
                ++sections.complex;
                return finish;
            }
        }
        return start;
    };
    for (int start=0; start<count;) {
        int end=start+1;
        while (end<count && guide[end].outward==guide[start].outward) ++end;
        const int afterWave=placeCurvedWave(start,end);
        if (afterWave>start) { ++sections.bent; start=afterWave; continue; }
        int roomBefore=cornerRoom+static_cast<int>(random()%2);
        if (fitShortRuns && end-start>MaximumBoundaryDirectionLength)
            roomBefore=std::min(roomBefore,end-start-cornerRoom-minimumWidth);
        int at=std::min(end,start+roomBefore);
        keep(start,at);
        while (end-start>MaximumBoundaryDirectionLength && end-cornerRoom-at>=minimumWidth) {
            const int available=end-cornerRoom-at;
            const double strength=strengths[at]/100.;
            const int reach=shaping.StyleOffset(strengths[at]);
            const bool broad=reach>=3 && available>=broadSpan;
            const auto variation=random();
            const int fineWidth=static_cast<int>(std::lround(std::lerp(6.,3.+variation%3,strength)));
            const int preferredWidth=std::min(available,broad ? 16+static_cast<int>(variation%7) : fineWidth);
            std::vector<int> widths{preferredWidth};
            if (broad) for (const int width : {15,10,8}) if (width<preferredWidth) widths.push_back(width);
            const int depth=broad ? reach : reach>=7 ? 2 : 1;
            const bool inward=((variation>>8)%100)>=50.*strength;
            const int preferredSide=inward ? 1 : -1;
            const int width=placeShoulder(at,widths,depth,preferredSide,variation)-at;
            const bool accepted=width>0;
            const auto jitter=static_cast<int>((variation>>16)%3);
            const int shallowGap=available>=24 ? 4+jitter : 6;
            const int gap=static_cast<int>(std::lround(std::lerp(static_cast<double>(shallowGap),2.+jitter,strength)));
            const int next=accepted ? std::min(end,at+width+gap) : at+1;
            keep(at+(accepted ? width : 0),next);
            at=next;
        }
        keep(at,end);
        start=end;
    }
    if (!Continuous(actual,contour_.closed)) throw std::runtime_error("contour wave crossed its guide");
    contour_.edges_=std::move(actual);
    if (!strengths.empty() && shaping.StyleOffset(std::ranges::max(strengths))>=CliffPortApproach+MinimumRefinementDepth)
        sections.bent+=RefineSimpleRuns(guide,wave,areaBalance,targetArea);
    SmoothNarrowReturns();
    return sections;
}

int ContourEditor::ShapeMacroGuide(std::uint32_t seed,const std::function<bool(const RimEdge&)>& styleWindow)
{
    auto& edges=contour_.edges_;
    if (edges.size()<19) return 0;
    int edited=0;
    const auto excess=[](std::span<const MapGenMacroTerrain::Reach> reaches) {
        double total=0;
        for (const auto& reach : reaches)
            total+=1+reach.length-MapGenMacroTerrain::MaximumSimpleReach;
        return total;
    };
    for (;;) {
        const auto reaches=MeasureMacroReaches(contour_);
        const double before=excess(reaches);
        bool changed=false;
        for (const auto& reach : reaches) {
            const int count=static_cast<int>(edges.size());
            int first=static_cast<int>(reach.first), last=static_cast<int>(reach.last);
            const int seam=last>count ? first : 0;
            if (seam) {
                // Work on contiguous stations while keeping both ends of the edit fixed.
                std::rotate(edges.begin(),edges.begin()+first,edges.end());
                last-=first;
                first=0;
            }
            // Split a long silhouette near its middle so a bend at one end
            // does not leave most of the original alignment intact.
            constexpr double broadEditReach=2*MapGenMacroTerrain::MaximumSimpleReach;
            const bool broad=reach.length>=broadEditReach;
            const int center=first+(last-first)/2;
            const auto anchor=edges[center].high;
            const int preferred=CoordinateHash(anchor.x,anchor.y,seed)&1u ? 1 : -1;
            const auto room=[&](Point at) { return CanChange(at,LayerAt(at)); };
            const auto tryEdit=[&](int begin,int finish,int side,int offset) {
                const auto source=std::span<const RimEdge>(edges).subspan(begin,finish-begin);
                const auto chord=source.back().End()-source.front().Start();
                const auto delta=std::abs(chord.x)>=std::abs(chord.y) ? Point{0,side*offset} : Point{side*offset,0};
                const bool straight=std::ranges::all_of(source,[&](const RimEdge& edge) {
                    return edge.outward==source.front().outward;
                });
                const auto replacement=straight && offset>=2
                    ? WaveSection(source,side*offset,CoordinateHash(anchor.x,anchor.y,seed))
                    : ShiftSection(source,delta,true);
                if (!std::ranges::all_of(replacement,[&](const RimEdge& edge) {
                    const auto normal=Direction[edge.outward];
                    return (!styleWindow || styleWindow(edge)) && room(edge.high) && room(edge.Low())
                        && (room(edge.high-normal) || room(edge.Low()+normal));
                })) return false;
                auto next=edges;
                next.erase(next.begin()+begin,next.begin()+finish);
                next.insert(next.begin()+begin,replacement.begin(),replacement.end());
                if (!Continuous(next,contour_.closed)) return false;
                Contour local=contour_;
                local.edges_=next;
                const auto after=excess(MeasureMacroReaches(local));
                if (after>=before-.05) return false;
                if (!Apply(source,replacement,{},true)) return false;
                edges=std::move(next);
                return true;
            };
            constexpr std::array broadWidths{18,14,22,10}, broadDepths{5,6,4,3};
            constexpr std::array shortWidths{10,8,12};
            constexpr std::array shortDepths{3,4,2,1};
            const auto widths=broad ? std::span<const int>(broadWidths) : std::span<const int>(shortWidths);
            const auto depths=broad ? std::span<const int>(broadDepths) : std::span<const int>(shortDepths);
            // A long ledge can be pinched between two other levels at the
            // midpoint. Keep the same five stations but spread the outer
            // pair over the reach when the middle lacks lateral room.
            const auto span=edges[last-1].End()-edges[first].Start();
            const auto n=std::abs(span.x)>std::abs(span.y) ? Point{0,1} : Point{1,0};
            const bool pinched=!room(anchor+Point{4*n.x,4*n.y}) && !room(anchor-Point{3*n.x,3*n.y});
            const int spread=pinched ? std::max(8,(last-first)/4) : 8;
            for (const int station : {center,center-4,center+4,center-spread,center+spread}) {
                if (changed) break;
                for (const int width : widths) {
                    const int begin=station-width/2, finish=begin+width;
                    if (begin<first+3 || finish>last-3) continue;
                    for (const int side : {preferred,-preferred}) {
                        if (!std::ranges::any_of(depths,[&](int depth) { return tryEdit(begin,finish,side,depth); })) continue;
                        changed=true;
                        break;
                    }
                    if (changed) break;
                }
            }
            if (changed) break;
            if (seam) std::rotate(edges.begin(),edges.end()-seam,edges.end());
        }
        if (changed) ++edited;
        else return edited;
    }
}

std::optional<GuideMacroFault> FinalizeReliefGuide(HeightField& ground,Contour& contour,
    const std::vector<bool>& protectedCells,std::span<const CurveCut> fixedCuts,std::uint32_t seed)
{
    const auto shape=[&](Contour& arc) -> std::optional<GuideMacroFault> {
        ContourEditor(ground,arc,protectedCells).ShapeMacroGuide(seed);
        const auto reaches=MeasureMacroReaches(arc);
        if (reaches.empty()) return {};
        const auto& reach=reaches.front();
        return GuideMacroFault{arc.Edges()[reach.first].Start(),reach.length,reach.circular};
    };
    if (fixedCuts.empty()) return shape(contour);

    // Explicit ramps already designate which original intervals they replace.
    // Keep those anchors for rebinding and shape the actual cliff arcs between them.
    const int count=static_cast<int>(contour.Edges().size());
    std::vector<bool> replaced(count);
    for (const auto cut : fixedCuts) for (int i=cut.first; i<=cut.last; ++i) replaced[i%count]=true;
    const int start=contour.closed ? static_cast<int>(std::ranges::find(replaced,true)-replaced.begin()) : 0;
    const auto& edges=contour.Edges();
    std::vector<RimEdge> joined;
    std::optional<GuideMacroFault> firstFault;
    for (int i=start; i<start+count;) {
        if (replaced[i%count]) {
            joined.push_back(edges[i%count]);
            ++i;
            continue;
        }
        std::vector<RimEdge> run;
        do {
            run.push_back(edges[i%count]);
            ++i;
        } while (i<start+count && !replaced[i%count]);
        Contour arc{contour.low,false,std::move(run),contour.waterRegion,contour.heightStep};
        const auto fault=shape(arc);
        if (!firstFault) firstFault=fault;
        joined.insert(joined.end(),arc.Edges().begin(),arc.Edges().end());
    }
    contour={contour.low,contour.closed,std::move(joined),contour.waterRegion,contour.heightStep};
    return firstFault;
}

bool ContourEditor::ConnectCut(std::span<CurveCut> cuts,std::size_t selected,std::span<const RimEdge> fixedArc,int stepLength)
{
    if (fixedArc.empty()) return false;
    auto& contour=contour_;
    const int count=static_cast<int>(contour.Edges().size());
    const auto cut=cuts[selected];
    const auto edge=[&](int i) { return contour.Edges()[Station(i,count)]; };
    const auto vertex=[&](int i) { return edge(i).Start(); };
    const int outlet=cut.last+1;
    int before=contour.closed ? outlet-count : 1;
    int after=contour.closed ? cut.first+count : count-1;
    for (std::size_t i=0; i<cuts.size(); ++i) if (i!=selected) {
        const auto& other=cuts[i];
        if (contour.closed || other.last<cut.first)
            before=std::max(before,cut.first-Station(cut.first-1-other.last,count));
        if (contour.closed || other.first>=outlet)
            after=std::min(after,outlet+Station(other.first-outlet,count));
    }
    const auto inletPort=fixedArc.front().Start(), outletPort=fixedArc.back().End();
    const auto inletOffset=inletPort-vertex(cut.first), outletOffset=outletPort-vertex(outlet);
    // Project each port onto its own retained side. Leave the other cuts and
    // open map margins in place when the distance window reaches them.
    const int first=ApproachAnchor(inletPort,cut.first,before,-1,vertex);
    const int finish=ApproachAnchor(outletPort,outlet,after,1,vertex);
    const int span=finish-first;
    if (span>=count || (first==cut.first && inletOffset!=Point{}) || (finish==outlet && outletOffset!=Point{}))
        return false;

    std::vector<RimEdge> oldEdges;
    for (int i=first; i<finish; ++i) oldEdges.push_back(edge(i));
    const auto inlet=std::span<const RimEdge>(oldEdges).first(cut.first-first);
    const auto exit=std::span<const RimEdge>(oldEdges).subspan(outlet-first);
    for (int route=0; route<3; ++route) {
        std::vector<RimEdge> replacement;
        if (route==2) {
            const int outward=fixedArc.front().outward;
            if (!JoinDirectApproach(replacement,vertex(first),inletPort,outward,stepLength)
                && !JoinReturningApproach(replacement,inlet,inletOffset,outward,true,stepLength)) continue;
        } else JoinApproach(replacement,inlet,inletOffset,true,route==0,stepLength);
        const int insertedFirst=static_cast<int>(replacement.size());
        replacement.insert(replacement.end(),fixedArc.begin(),fixedArc.end());
        if (route==2) {
            const int outward=fixedArc.back().outward;
            if (!JoinDirectApproach(replacement,outletPort,vertex(finish),outward,stepLength)
                && !JoinReturningApproach(replacement,exit,outletOffset,outward,false,stepLength)) continue;
        } else JoinApproach(replacement,exit,outletOffset,false,route!=0,stepLength);

        std::vector<RimEdge> complete;
        if (!contour.closed) for (int i=0; i<first; ++i) complete.push_back(edge(i));
        const int start=static_cast<int>(complete.size());
        complete.insert(complete.end(),replacement.begin(),replacement.end());
        for (int i=finish; i<(contour.closed ? first+count : count); ++i) complete.push_back(edge(i));
        if (!Continuous(complete,contour.closed) || !Apply(oldEdges,replacement)) continue;

        const int delta=static_cast<int>(replacement.size())-span;
        int rotation=0;
        if (contour.closed) {
            // Preserve the source seam when it survives the edit. Otherwise
            // resume at the first retained edge following the replaced arc.
            const int originalSeam=Station(-finish,count);
            const int retained=count-span;
            rotation=static_cast<int>(replacement.size())+(originalSeam<retained ? originalSeam : 0);
            std::rotate(complete.begin(),complete.begin()+rotation,complete.end());
        }
        for (std::size_t i=0; i<cuts.size(); ++i) {
            auto& other=cuts[i];
            const int length=i==selected ? static_cast<int>(fixedArc.size())-1 : other.last-other.first;
            if (i==selected) other.first=start+insertedFirst;
            else if (contour.closed) other.first=Station(other.first-first,count)+delta;
            else if (other.first>=finish) other.first+=delta;
            if (contour.closed) other.first=Station(other.first-rotation,static_cast<int>(complete.size()));
            other.last=other.first+length;
        }
        contour.edges_=std::move(complete);
        return true;
    }
    return false;
}

bool ContourEditor::MakeRoom(std::span<const ClearanceCell> footprint,int reach,bool exact)
{
    if (footprint.empty() || reach<=0) return false;
    std::map<Point,int> desired;
    std::set<Point> conflicts;
    Point low=footprint.front().at, high=low;
    for (const auto& cell : footprint) {
        low={std::min(low.x,cell.at.x),std::min(low.y,cell.at.y)};
        high={std::max(high.x,cell.at.x),std::max(high.y,cell.at.y)};
        int target=rules_.EditLayer(contour_,cell.level,cell.waterOwner);
        if (rules_.heightStep && cell.level>=0)
            target=std::clamp(target,BoundaryProfile::LeftLayer,BoundaryProfile::RightLayer);
        if (target!=BoundaryProfile::LeftLayer && target!=BoundaryProfile::RightLayer) continue;
        desired.emplace(cell.at,target);
        const int current=LayerAt(cell.at);
        if (current!=target && CanChange(cell.at,current)) conflicts.insert(cell.at);
    }
    if (conflicts.empty()) return false;
    const auto& source=contour_.edges_;
    // Fit the boundary of the requested footprint directly. The proposed
    // edge exchange preserves all outside arcs and the same side identities.
    std::map<Point,int> edits;
    for (const auto at : conflicts) {
        const auto closeEnough=[&](Point edge) {
            const auto delta=at-edge;
            return std::abs(delta.x)+std::abs(delta.y)<=reach;
        };
        if (exact || std::ranges::any_of(source,[&](const RimEdge& edge) { return closeEnough(edge.high) || closeEnough(edge.Low()); }))
            edits.emplace(at,desired.at(at));
    }
    if (!edits.empty()) {
        const auto withClearance=[&](Point at) {
            const auto change=edits.find(at);
            return change==edits.end() ? LayerAt(at) : change->second;
        };
        const auto between=[](Point at,int direction,int here,int there) -> std::optional<RimEdge> {
            constexpr int left=BoundaryProfile::LeftLayer,right=BoundaryProfile::RightLayer;
            if (here==right && there==left) return RimEdge{at,direction};
            if (here==left && there==right) return RimEdge{at+Direction[direction],direction^2};
            return {};
        };
        std::set<RimEdge> erased,added,proposed(source.begin(),source.end());
        for (const auto& [at,side] : edits) for (int direction=0; direction<4; ++direction) {
            const auto near=at+Direction[direction];
            const auto before=between(at,direction,LayerAt(at),LayerAt(near));
            const auto after=between(at,direction,side,withClearance(near));
            if (before==after) continue;
            if (before) erased.insert(*before);
            if (after) added.insert(*after);
        }
        if (std::ranges::all_of(erased,[&](const RimEdge& edge) { return proposed.contains(edge); })) {
            for (const auto& edge : erased) proposed.erase(edge);
            proposed.insert(added.begin(),added.end());
            auto rims=TryOrderRegionRims({proposed.begin(),proposed.end()});
            if (rims && rims->size()==1 && rims->front().closed==contour_.closed) {
                auto& adjusted=rims->front().edges_;
                const bool sameEnds=contour_.closed
                    || (adjusted.front().Start()==source.front().Start() && adjusted.back().End()==source.back().End());
                if (sameEnds && Apply(source,adjusted,desired)) {
                    contour_.edges_=std::move(adjusted);
                    return true;
                }
            }
        }
    }
    if (exact) return false;
    const int count=static_cast<int>(source.size());
    const auto edge=[&](int i) -> const RimEdge& { return source[Station(i,count)]; };
    const auto near=[&](int i) {
        const auto at=edge(i).high;
        return at.x>=low.x-2 && at.x<=high.x+2 && at.y>=low.y-2 && at.y<=high.y+2;
    };
    for (int start=0; start<count;) {
        const auto& candidate=edge(start);
        if (!conflicts.contains(candidate.high) && !conflicts.contains(candidate.Low())) { ++start; continue; }
        int first=start, past=start+1;
        while (past-first<count-1 && (contour_.closed || first>1) && near(first-1)) --first;
        while (past-first<count-1 && (contour_.closed || past<count-1) && near(past)) ++past;
        start=past;
        if ((!contour_.closed && (first==0 || past==count)) || past-first+2>=count) continue;
        std::vector<RimEdge> section;
        for (int i=first; i<past; ++i) section.push_back(edge(i));
        for (int distance=1; distance<=reach; ++distance) for (const auto normal : Direction) {
            const Point offset{normal.x*distance,normal.y*distance};
            auto moved=ShiftSection(section,offset,true);
            std::vector<RimEdge> complete;
            if (!contour_.closed) complete.insert(complete.end(),source.begin(),source.begin()+first);
            complete.insert(complete.end(),moved.begin(),moved.end());
            for (int i=past; i<(contour_.closed ? first+count : count); ++i) complete.push_back(edge(i));
            if (!Continuous(complete,contour_.closed) || !Apply(section,moved,desired)) continue;
            contour_.edges_=std::move(complete);
            return true;
        }
    }
    return false;
}

FootprintAvoidance AvoidCurveFootprint(HeightField& source,std::span<Contour> original,
    std::span<const Point> cells,const std::vector<bool>& protectedCells,CurveRegionValues* water)
{
    FootprintAvoidance result;
    if (cells.empty() || original.empty()) return result;
    auto ground=source;
    std::vector<Contour> contours(original.begin(),original.end());
    auto owners=water ? *water : CurveRegionValues{};
    auto* wet=water ? &owners : nullptr;
    using Surface=std::pair<int,int>; // elevation, region owner
    using Exchange=std::pair<Surface,Surface>; // retained and displaced sides
    const auto surface=[&](Point p) -> Surface {
        return {ground.Level(p),wet && !wet->empty() ? (*wet)[ground.Index(p)] : 0};
    };
    const auto fixed=[&](Point p) {
        return !protectedCells.empty() && protectedCells.at(ground.Index(p));
    };
    std::map<Exchange,std::vector<std::pair<std::size_t,int>>> rims;
    for (std::size_t id=0; id<contours.size(); ++id) {
        const auto& contour=contours[id];
        const auto side=[&](int layer) -> Surface {
            const auto value=ProfileFor(contour).SurfaceForSide(contour,layer);
            return {value.level,value.waterOwner};
        };
        for (int layer : {BoundaryProfile::LeftLayer,BoundaryProfile::RightLayer})
            rims[{side(layer),side(layer^1)}].emplace_back(id,layer);
    }

    // Label an object once on the original geometry. Exact reservations
    // take precedence. Distinct anchor planes cannot be merged.
    std::set<Point> remaining;
    std::set<Point> blocked;
    for (auto p : cells) if (ground.Contains(p)) remaining.insert(p);
    std::map<Point,Surface> objects;
    while (!remaining.empty()) {
        std::vector<Point> group{*remaining.begin()};
        remaining.erase(remaining.begin());
        std::map<Surface,int> support;
        std::set<Surface> anchors;
        for (std::size_t i=0; i<group.size(); ++i) {
            const auto p=group[i];
            ++support[surface(p)];
            if (fixed(p)) anchors.insert(surface(p));
            for (auto offset : Direction) if (remaining.erase(p+offset)) group.push_back(p+offset);
        }
        if (anchors.size()>1) {
            // An immovable cut runs through this object. Reject this
            // component before it can ask a neighbouring tier to move.
            for (auto p : group) if (fixed(p)) {
                blocked.insert(p);
                result.lockedDepth.emplace(p,0);
            }
            continue;
        }
        const auto side=anchors.empty() ?
            std::ranges::max_element(support,{},[](const auto& s){return s.second;})->first : *anchors.begin();
        for (auto p : group) objects.emplace(p,side);
    }

    // A swept cell needs two distinct native faces on the next terrace.
    // Propagate that requirement before moving its parent. Each directed
    // side/cell enters the work list only once, irrespective of rim order.
    const auto vicinity=[&](Point p,auto visit) {
        constexpr int faces=2;
        for (int y=-faces; y<=faces; ++y) for (int x=-faces; x<=faces; ++x) {
            const auto q=p+Point{x,y};
            if (std::abs(x)+std::abs(y)<=faces && ground.Contains(q)) visit(q);
        }
    };
    // Crossings are between surfaces, not heights. Entering an island
    // changes owner first, even when both banks have the same elevation.
    std::map<Surface,std::map<Surface,Surface>> towards;
    const auto nextSide=[&](Surface from,Surface target) -> std::optional<Surface> {
        if (from==target) return {};
        auto [field,fresh]=towards.try_emplace(target);
        auto& next=field->second;
        if (fresh) {
            std::vector<Surface> wave{target};
            next.emplace(target,target);
            for (std::size_t i=0; i<wave.size(); ++i) {
                const auto at=wave[i];
                for (const auto& [faces,owners] : rims)
                    if (faces.second==at && next.emplace(faces.first,at).second) wave.push_back(faces.first);
            }
        }
        const auto step=next.find(from);
        if (step==next.end()) return {};
        return step->second;
    };
    std::map<Exchange,std::map<Point,int>> claims;
    std::map<Exchange,std::set<Exchange>> depends;
    std::set<Exchange> pending;
    const auto claim=[&](Point p,Surface want,int depth,const Exchange* parent) {
        const auto old=surface(p);
        if (old==want) return;
        if (parent && nextSide(parent->first,old)!=want) return;
        const auto next=nextSide(want,old);
        if (!next) return;
        const Exchange change{want,*next};
        if (parent) depends[*parent].insert(change);
        if (claims[change].emplace(p,depth).second) pending.insert(change);
    };
    // Resolve overlapping clearance requests on the original geometry,
    // including requests already satisfied. Each side keeps its nearest
    // row. On a bisector leave the existing surface in place.
    struct Nearest { int distance; Surface side; };
    std::map<Point,Nearest> nearest;
    for (const auto& [p,z] : objects) vicinity(p,[&](Point q) {
        const auto delta=p-q;
        const int distance=std::abs(delta.x)+std::abs(delta.y);
        auto [it,fresh]=nearest.try_emplace(q,Nearest{distance,z});
        auto& best=it->second;
        if (distance<best.distance) best={distance,z};
        else if (!fresh && distance==best.distance && z!=best.side) best.side=surface(q);
    });
    for (const auto& [p,request] : nearest) claim(p,request.side,0,nullptr);
    std::map<Exchange,std::set<Point>> attached;
    while (!pending.empty()) {
        std::set<Exchange> wave;
        wave.swap(pending);
        for (const auto& sides : wave) {
            const auto& requests=claims.at(sides);
            auto& reached=attached[sides];
            std::vector<Point> front;
            const auto attach=[&](Point p) {
                const auto request=requests.find(p);
                if (request==requests.end()) return;
                // A cell can be swept by several tiers. The lock belongs
                // to the boundary touching its original surface.
                if (fixed(p) && surface(p)==sides.second) {
                    result.lockedDepth.emplace(p,request->second);
                    return;
                }
                if (reached.insert(p).second) front.push_back(p);
            };
            for (auto [id,side] : rims.at(sides)) for (const auto& edge : contours[id].Edges())
                attach(side==BoundaryProfile::LeftLayer ? edge.high : edge.Low());
            for (auto p : reached) for (auto d : Direction) attach(p+d);
            for (std::size_t i=0; i<front.size(); ++i) {
                const auto p=front[i];
                for (auto d : Direction) attach(p+d);
                vicinity(p,[&](Point q) { claim(q,sides.second,requests.at(p)+1,&sides); });
            }
        }
    }

    // Conflicting anchor groups were excluded before propagation. A lock
    // reached through a neighbouring rim vetoes the joint edit before it starts.
    if (result.lockedDepth.size()>blocked.size()) {
        for (const auto& entry : result.lockedDepth) result.blocked.push_back(entry.first);
        return result;
    }

    // Exchange only contiguous patches actually attached to this rim.
    // A different island on the same datum cannot consume the request.
    std::vector<Exchange> order;
    std::set<Exchange> visited;
    const auto schedule=[&](const auto& self,Exchange sides) -> void {
        if (!visited.insert(sides).second) return;
        for (const auto& child : depends[sides]) self(self,child);
        order.push_back(sides);
    };
    for (const auto& [sides,points] : claims) schedule(schedule,sides);
    for (const auto& sides : order) {
        const auto [want,other]=sides;
        const auto& points=claims.at(sides);
        std::set<Point> available;
        for (auto p : attached[sides]) if (surface(p)==other) {
            bool clear=true;
            vicinity(p,[&](Point q) {
                const auto near=surface(q);
                if (near!=other && nextSide(want,near)==other) clear=false;
            });
            if (clear) available.insert(p);
        }
        if (available.empty()) continue;
        for (auto [id,side] : rims.at(sides)) {
            auto& contour=contours[id];
            std::vector<Point> seeds;
            for (const auto& edge : contour.Edges()) {
                const auto p=side==BoundaryProfile::LeftLayer ? edge.high : edge.Low();
                if (available.contains(p)) seeds.push_back(p);
            }
            for (const auto seed : seeds) {
                if (!available.erase(seed)) continue;
                std::vector<ClearanceCell> patch{{seed,want.first,want.second}};
                for (std::size_t i=0; i<patch.size(); ++i) for (auto offset : Direction) {
                    const auto p=patch[i].at+offset;
                    if (available.erase(p)) patch.push_back({p,want.first,want.second});
                }
                if (!ContourEditor(ground,contour,protectedCells,wet).MakeRoom(patch,CliffPortApproach,true)) continue;
                for (const auto& cell : patch) result.moved.push_back({id,cell.at,points.at(cell.at)});
            }
        }
    }
    const auto excluded=blocked.size();
    for (const auto& [p,want] : objects) if (surface(p)!=want) blocked.insert(p);
    for (const auto& contour : contours) for (const auto& edge : contour.Edges())
        for (auto p : {edge.high,edge.Low()}) if (objects.contains(p)) blocked.insert(p);
    result.blocked.assign(blocked.begin(),blocked.end());
    if (blocked.size()!=excluded) result.moved.clear();
    else if (!result.moved.empty()) {
        source=std::move(ground);
        if (water) *water=std::move(owners);
        for (std::size_t i=0; i<original.size(); ++i) original[i]=std::move(contours[i]);
    }
    return result;
}

void MakeContourRoom(HeightField& ground,std::span<Contour> contours,std::span<const ClearanceCell> footprint,
    const std::vector<bool>& protectedCells,int reach,std::optional<std::size_t> boundContour,CurveRegionValues* wet,
    WalkConnectivity* walking)
{
    std::vector<ClearanceCell> rising,falling;
    for (const auto& cell : footprint) {
        if (cell.level<0 || !ground.Contains(cell.at)) continue;
        const int current=ground.Level(cell.at);
        if (current<cell.level) rising.push_back(cell);
        if (current>cell.level) falling.push_back(cell);
    }
    std::vector<std::size_t> layers;
    for (std::size_t id=0; id<contours.size(); ++id) if (id!=boundContour) {
        if (ProfileFor(contours[id]).heightStep) {
            if (!rising.empty() || !falling.empty()) layers.push_back(id);
        } else ContourEditor(ground,contours[id],protectedCells,wet,walking).MakeRoom(footprint,reach);
    }
    std::stable_sort(layers.begin(),layers.end(),[&](auto a,auto b) { return contours[a].low<contours[b].low; });
    // Each layer serves the portion of a clearance request within its two
    // planes. Raising starts at the floor; lowering starts at the summit.
    const auto move=[&](std::span<const ClearanceCell> request,auto&& order) {
        if (request.empty()) return;
        auto locked=protectedCells;
        locked.resize(static_cast<std::size_t>(ground.Extent())*ground.Extent());
        for (const auto& cell : footprint)
            if (ground.Contains(cell.at) && ground.Level(cell.at)==cell.level) locked[ground.Index(cell.at)]=true;
        for (const auto id : order)
            ContourEditor(ground,contours[id],locked,wet,walking).MakeRoom(request,reach);
    };
    move(rising,layers);
    move(falling,layers | std::views::reverse);
}

void SpaceFacingCurves(HeightField& ground,std::span<Contour> contours,const std::vector<bool>& protectedCells,
    CurveRegionValues& wet,WalkConnectivity* walking)
{
    constexpr int left=BoundaryProfile::LeftLayer, right=BoundaryProfile::RightLayer;
    struct Contact { RimEdge before,after; };
    using Corridor=std::tuple<std::size_t,std::size_t,int,int,int,int>;
    std::map<RimEdge,std::size_t> faces;
    std::map<Corridor,std::vector<Contact>> corridors;
    for (std::size_t id=0; id<contours.size(); ++id) {
        for (const auto& edge : contours[id].Edges()) faces.emplace(edge,id);
    }
    for (const auto& [edge,owner] : faces) {
        const auto normal=Direction[edge.outward];
        const auto& first=contours[owner];
        const auto& firstProfile=ProfileFor(first);
        const int line=edge.high.x*normal.x+edge.high.y*normal.y;
        const auto shared=firstProfile.SurfaceForSide(first,left);
        const auto addContact=[&](RimEdge peer,int otherSide,int extraRoom) {
            const auto target=faces.find(peer);
            if (target==faces.end() || target->second==owner || (otherSide==left && target->second<owner)) return;
            const auto& second=contours[target->second];
            const auto& secondProfile=ProfileFor(second);
            if (firstProfile.family!=secondProfile.family || shared!=secondProfile.SurfaceForSide(second,otherSide)) return;
            corridors[{owner,target->second,edge.outward,line,otherSide,extraRoom}].push_back({edge,peer});
        };
        addContact({edge.high+normal+normal,edge.outward^2},left,1);
        // One cell cannot hold both native sides. Two cells can,
        // with no intervening flat required on the shared terrace.
        addContact({edge.high+normal,edge.outward},right,1);
    }
    for (auto& [key,contacts] : corridors) {
        const auto [firstOwner,secondOwner,outward,line,secondSide,extraRoom]=key;
        constexpr std::size_t minimumLength=2;
        if (contacts.size()<minimumLength) continue;
        const auto station=[](const Contact& contact) { return contact.before.high; };
        std::ranges::sort(contacts,{},station);
        for (std::size_t first=0,past=0; first<contacts.size(); first=past) {
            past=first+1;
            while (past<contacts.size()) {
                const auto delta=station(contacts[past])-station(contacts[past-1]);
                if (std::abs(delta.x)+std::abs(delta.y)>1) break;
                ++past;
            }
            if (past-first<minimumLength) continue;
            const auto section=std::span(contacts).subspan(first,past-first);
            for (bool moveLater : {true,false}) {
                auto& contour=contours[moveLater ? secondOwner : firstOwner];
                const int side=moveLater ? secondSide : left;
                const auto shared=ProfileFor(contour).SurfaceForSide(contour,side);
                std::vector<ClearanceCell> requested;
                for (const auto& contact : section) {
                    const auto [before,after]=contact;
                    if (std::ranges::find(contours[firstOwner].Edges(),before)==contours[firstOwner].Edges().end()
                        || std::ranges::find(contours[secondOwner].Edges(),after)==contours[secondOwner].Edges().end()) break;
                    const auto edge=moveLater ? after : before;
                    const auto step=Direction[edge.outward^(side==left ? 2 : 0)];
                    Point moved=side==left ? edge.high : edge.Low();
                    for (int offset=0; offset<extraRoom; ++offset,moved=moved+step) {
                        if (!ground.Contains(moved) || protectedCells[ground.Index(moved)]) break;
                        requested.push_back({moved,shared.level,shared.waterOwner});
                    }
                }
                if (requested.size()!=section.size()*extraRoom) continue;
                if (ContourEditor(ground,contour,protectedCells,&wet,walking).MakeRoom(requested,CliffPortApproach)) break;
            }
        }
    }
}


}
