#include "CurveArrangement.h"
#include "FixedSpaceProjection.h"
#include "ContourEdit.h"
#include "TerrainRules/BoundaryWindows.h"
#include "CurveConnections.h"
#include "ContourHistory.h"
#include "TerrainRules/BoundaryRules.h"
#include "TerrainRules/WalkConnectivity.h"
#include "TerrainRules/InteriorConnectivity.h"

#include <algorithm>
#include <tuple>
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
    VisitGridLegs(from,to,horizontalFirst,[&](Point at,int direction) {
        edges.push_back(FromCorner(at,direction));
    });
}

int Station(int i,int count) { return (i%count+count)%count; }

double AreaChangeCost(int current,int added,double weight)
{
    return .5*weight*(std::abs(current+added)-std::abs(current));
}

template<typename Vertex>
std::pair<int,int> NearestAnchor(Point port,int cut,int limit,int direction,const Vertex& vertex,Point tangent={})
{
    // At equal distance retain the arm that does not fold back through
    // the new seam. The directed tangent is local to this end of the cut.
    const auto inward=[&](int station) {
        const auto delta=vertex(station)-port;
        return direction*(delta.x*tangent.x+delta.y*tangent.y)<0;
    };
    const auto distanceSquared=[&](int station) {
        const auto delta=vertex(station)-port;
        return delta.x*delta.x+delta.y*delta.y;
    };
    int nearest=cut, distance=distanceSquared(cut);
    bool returning=false;
    for (int i=cut; i!=limit; ) {
        // A port already incident on the source has an exact anchor.
        // For displaced ports, project on the outgoing arm only. A
        // nearby return can otherwise swallow the entire intervening lobe.
        const auto step=vertex(i+direction)-vertex(i);
        returning|=direction*(step.x*tangent.x+step.y*tangent.y)<0;
        i+=direction;
        const int candidate=distanceSquared(i);
        if (returning && candidate) continue;
        if (candidate<distance || (candidate==distance && inward(nearest) && !inward(i))) {
            nearest=i;
            distance=candidate;
        }
    }
    return {nearest,distance};
}

template<typename Vertex>
int ApproachAnchor(Point port,int cut,int limit,int direction,const Vertex& vertex)
{
    const auto [nearest,distance]=NearestAnchor(port,cut,limit,direction,vertex);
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

// Reversing a pair of perpendicular steps sweeps exactly the cell
// shared by its two original faces. Opposite halves bend in opposite
// directions without translating a complete strip of either terrace.
static std::vector<RimEdge> StaggerElbows(std::span<const RimEdge> source,int side,const auto& movable)
{
    std::vector<RimEdge> bend(source.begin(),source.end());
    for (std::size_t i=0;i+1<source.size();++i) {
        const auto a=source[i],b=source[i+1];
        if (a.outward%2==b.outward%2) continue;
        const int turn=a.high==b.high ? 1 : -1;
        if (turn!=(2*i<source.size() ? side : -side)) continue;
        if (!movable(a.high) || !movable(a.Low()) || !movable(b.high) || !movable(b.Low())) continue;
        bend[i]=FromCorner(a.Start(),(b.outward+1)%4);
        bend[i+1]=FromCorner(bend[i].End(),(a.outward+1)%4);
        ++i;
    }
    return bend;
}

std::vector<RimEdge> TaperSection(std::span<const RimEdge> source,Point normal,int offset,int peakPercent)
{
    // A uniform translation of a window leaves a straight chord collinear
    // with the retained arms on both sides. Tapering the offset from zero
    // at the joins to `offset` at one interior crest bends the chord at
    // the crest while keeping both endpoints fixed.
    const int width=static_cast<int>(source.size());
    const int crest=std::clamp(width*peakPercent/100,1,width-1);
    std::vector<RimEdge> result;
    Point cursor=source.front().Start();
    for (int i=0; i<width; ++i) {
        const int ratio=i<=crest ? i*offset/crest : (width-i)*offset/(width-crest);
        const Point target=source[i].Start()+Point{normal.x*ratio,normal.y*ratio};
        JoinCorners(result,cursor,target,true);
        result.push_back({source[i].high+Point{normal.x*ratio,normal.y*ratio},source[i].outward});
        cursor=result.back().End();
    }
    JoinCorners(result,cursor,source.back().End(),true);
    return result;
}

// One pair of perpendicular steps advances the same longitudinal
// station on every parallel stair. Move both ends of a step pair in
// this shared frame. A change of one unit normal to the stair leaves
// two forward steps on one axis, so the joins cannot double back.
static std::vector<RimEdge> ParallelCrests(std::span<const RimEdge> source,
    const MapDomain& map,std::uint32_t seed)
{
    const auto start=source.front().Start();
    const auto tangent=source[1].End()-start;
    Point normal{-tangent.y,tangent.x};
    const int middle=map.Width()+map.Height();
    if ((middle-2*start.x)*normal.x+(middle-2*start.y)*normal.y<0) normal=Point{}-normal;
    // The phase is a position in the drawing, independent of the tier
    // and the index of the first visible edge. Leave both joins fixed.
    constexpr int period=2*MapGenMacroTerrain::MaximumSimpleReach/3;
    constexpr int rise=CliffPortApproach+1;
    const int length=int(source.size())/2;
    Point cursor=start;
    std::vector<RimEdge> result;
    result.reserve(source.size());
    for (int i=1;i<=length;++i) {
        const auto p=source[2*i-1].End();
        const int u=p.x*tangent.x+p.y*tangent.y;
        const int station=Station((u+2*map.Extent())/2+int(seed%period),period);
        const int distance=std::abs(station-period/2);
        const int height=std::clamp(period/2-distance-(period/2-rise)/2,0,std::min({rise,i,length-i}));
        const Point q{p.x+normal.x*height,p.y+normal.y*height};
        JoinCorners(result,cursor,q,source[2*i-2].outward%2==0);
        cursor=q;
    }
    return result;
}

std::vector<RimEdge> TrimOverlappingJoins(std::span<const RimEdge> route)
{
    // An inward projection may lie on the source itself. Trim only the
    // overlap at the two joins, without moving any interior source edge.
    std::vector<RimEdge> joined;
    for (const auto edge : route) {
        const auto contact=std::ranges::find(joined,edge.End(),&RimEdge::Start);
        if (contact==joined.end()) joined.push_back(edge);
        else joined.erase(contact,joined.end());
    }
    return joined;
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

DomainOutline::DomainOutline(const MapDomain& domain)
{
    std::vector<RegionSpan> rows;
    for (int y=0; y<domain.Extent(); ++y) {
        int first=0,past=domain.Extent();
        while (first<past && !domain.Contains({first,y})) ++first;
        while (past>first && !domain.Contains({past-1,y})) --past;
        if (first<past) rows.push_back({y,first,past});
    }
    const auto rims=OutlineRegionSpans(rows,true);
    if (rims.size()!=1 || !rims.front().closed) throw std::logic_error("invalid domain outline");
    for (const auto& edge : rims.front().Edges()) {
        const auto a=edge.Start()+edge.Start()-Point{1,1};
        const auto b=edge.End()+edge.End()-Point{1,1};
        const auto mid=edge.high+edge.Low();
        prefix_[a]=area8_;
        area8_+=DirectedAreaTerm(a,mid);
        prefix_[mid]=area8_;
        area8_+=DirectedAreaTerm(mid,b);
    }
}

std::optional<std::pair<double,double>> DomainOutline::Areas(std::span<const Point> line,Point enter,Point leave) const
{
    if (enter==leave || !prefix_.contains(enter) || !prefix_.contains(leave)) return {};
    const auto contains=[](Point a,Point b,Point p) {
        const auto u=a-p,v=b-p;
        return !DirectedAreaTerm(u,v) && u.x*v.x+u.y*v.y<=0;
    };
    while (line.size()>1 && !contains(line[0],line[1],enter)) line=line.subspan(1);
    while (line.size()>1 && !contains(line[line.size()-2],line.back(),leave)) line=line.first(line.size()-1);
    if (line.size()<2) return {};
    long long area=prefix_.at(enter)-prefix_.at(leave);
    auto last=enter;
    for (std::size_t i=1; i<line.size(); ++i) {
        const auto next=i+1==line.size() ? leave : line[i];
        area+=DirectedAreaTerm(last,next);
        last=next;
    }
    if (area<0) area+=area8_;
    return std::pair{area/8.,(area8_-area)/8.};
}

FaceCuts::FaceCuts(std::span<const Point> points) : points_(points.begin(),points.end())
{
    std::ranges::sort(points_,{},[](Point p){return std::pair{p.y,p.x};});
    points_.erase(std::unique(points_.begin(),points_.end()),points_.end());
}

void FaceCuts::Append(Word& word,Point a,Point b) const
{
    Cross(a,b,[&](int code) {
        if (!word.empty() && word.back()==-code) word.pop_back();
        else word.push_back(code);
    });
}

void FaceCuts::Append(Word& word,std::span<const RimEdge> arc) const
{
    for (auto e : arc) Append(word,e.Start(),e.End());
}

std::vector<Point> ChangedFacePoints(std::span<const RimEdge> source,std::span<const RimEdge> route,
    std::span<const Point> marks)
{
    if (marks.empty()) return {};
    if (marks.size()==1) {
        const auto p=marks.front();
        if (ArcWinding(source,p)==ArcWinding(route,p)) return {};
        return {p};
    }
    const FaceCuts cuts(marks);
    FaceCuts::Word difference;
    cuts.Append(difference,source);
    for (auto e : route | std::views::reverse) cuts.Append(difference,e.End(),e.Start());
    // Also cancel the common approach at the base of the closed
    // difference. The surviving symbols still witness inequality.
    auto loop=std::span(difference);
    while (loop.size()>1 && loop.front()==-loop.back()) loop=loop.subspan(1,loop.size()-2);
    std::set<Point> affected;
    for (auto code : loop) affected.insert(cuts.Mark(code));
    return {affected.begin(),affected.end()};
}

// Compare an open arc at two revisions. If a moving tip's
// horizontal-first and vertical-first transfers disagree, that point
// is in the socket sweep. Only the assembled joint can orient it.
bool PreservesFacePoints(std::span<const RimEdge> source,std::span<const RimEdge> route,
    Point a,Point b,std::span<const Point> marks)
{
    if (source.empty() || marks.empty()) return true;
    const auto from=source.front().Start(),to=source.back().End();
    const auto ambiguous=[&](Point p) {
        const auto inside=[&](Point u,Point v) {
            return (u.x<=p.x)!=(v.x<=p.x) && (u.y<=p.y)!=(v.y<=p.y);
        };
        return inside(a,from) || inside(to,b);
    };
    std::vector<Point> fixed;
    if (a!=from || b!=to) {
        for (auto p : marks) if (!ambiguous(p)) fixed.push_back(p);
        marks=fixed;
    }
    if (marks.empty()) return true;
    const FaceCuts cuts(marks);
    FaceCuts::Word reference,actual;
    cuts.Append(reference,a,from);
    cuts.Append(reference,source);
    cuts.Append(reference,to,b);
    cuts.Append(actual,route);
    return reference==actual;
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

// Connect pieces of an interrupted outline through the available
// geometric opening. Interior labels, tiles and ground levels are
// deliberately absent. Grow only the arc actually needed to join them.
bool ReconnectRims(const MapDomain& map,RimSet& rims,const RimSet& opening,bool insideOnRight)
{
    auto groups=RegionComponents(MapInterior(map,rims));
    if (groups.size()<2) return !groups.empty();
    const auto free=MapInterior(map,opening);
    auto result=rims;
    while (groups.size()>1) {
        std::set<Point> starts,ends;
        for (std::size_t i=0; i<groups.size(); ++i) {
            auto& tips=i ? ends : starts;
            for (const auto& ring : OutlineRegionSpans(groups[i],true)) for (auto edge : ring.Edges())
                if (Covers(free,edge.Low())) tips.insert(edge.high);
        }
        if (starts.empty() || ends.empty()) return false;
        const auto guide=JoinGuideEnds(starts,ends,[&](RimEdge e) {
            return Covers(free,e.End()) && !Covers(groups.front(),e.End());
        });
        if (guide.empty()) return false;
        std::vector<Point> axis{guide.front().Start()};
        for (auto e : guide) axis.push_back(e.End());
        auto strip=OutlineCellRegion(axis,true);
        result=CombineRegionRims(result,strip,RimOperation::Join,insideOnRight);
        auto joined=RegionComponents(MapInterior(map,result));
        if (joined.size()>=groups.size()) throw std::logic_error("guide did not join separate rings");
        groups=std::move(joined);
    }
    rims=std::move(result);
    return true;
}

void AppendRims(RimSet& into,RimSet rims)
{
    into.insert(into.end(),std::make_move_iterator(rims.begin()),std::make_move_iterator(rims.end()));
}

RimSides SplitEnvelope(const MapDomain& map,const RimSet& envelope,RimEdge wall)
{
    const auto v=wall.Start();
    std::vector<RegionSpan> before,after;
    for (auto r : MapInterior(map,envelope)) {
        if (wall.outward%2==0) (r.y<v.y ? before : after).push_back(r);
        else {
            if (r.first<v.x) before.push_back({r.y,r.first,std::min(r.past,v.x)});
            if (r.past>v.x) after.push_back({r.y,std::max(r.first,v.x),r.past});
        }
    }
    if (wall.outward==1 || wall.outward==2) before.swap(after);
    return {OutlineRegionSpans(before,true),OutlineRegionSpans(after,true)};
}

std::vector<Point> TakeFootprintComponent(std::set<Point>& remaining)
{
    if (remaining.empty()) return {};
    std::vector<Point> group{*remaining.begin()};
    remaining.erase(remaining.begin());
    for (std::size_t i=0; i<group.size(); ++i) for (auto d : Direction) {
        const auto p=group[i]+d;
        if (remaining.erase(p)) group.push_back(p);
    }
    return group;
}

std::set<Point> ExposedClearance(const MapDomain& map,std::span<const Point> footprint,int reach,int owner)
{
    const auto& held=map.fixtures.All();
    std::set<Point> seen;
    std::vector<Point> front;
    for (auto p : footprint) if (map.Contains(p) && seen.insert(p).second) front.push_back(p);
    for (int n=0; n<reach && !front.empty(); ++n) {
        std::vector<Point> next;
        for (auto p : front) for (auto step : Direction) {
            const auto q=p+step;
            if (!map.Contains(q) || !seen.insert(q).second) continue;
            const auto* mount=held.MountAt(q);
            if (!held.InUse(q) || bool(mount && mount->onWater)==bool(owner)) next.push_back(q);
        }
        front.swap(next);
    }
    // Matching seats can carry the same clearance, but the edit
    // does not own another fixture's supporting face.
    std::erase_if(seen,[&](Point p) {
        return held.InUse(p) && std::ranges::find(footprint,p)==footprint.end();
    });
    return seen;
}

bool RetainsConnection(const MapDomain& ground,const RegionContains& inside,
    const std::set<Point>& sweep,int level)
{
    if (sweep.empty()) return true;
    const auto after=[&](Point p) { return inside(p)!=sweep.contains(p); };
    std::set<Point> anchors;
    bool localChange=false;
    for (auto at : sweep) {
        localChange|=ground.InsideLocalSize(at,level);
        if (after(at)) anchors.insert(at);
        for (auto d : Direction)
            if (ground.Contains(at+d) && after(at+d)) anchors.insert(at+d);
    }
    if (anchors.empty()) return !localChange;
    if (std::ranges::any_of(anchors,[&](Point at) {
        return ground.InsideLocalSize(at,level) && std::ranges::none_of(Direction,[&](Point d) {
            return ground.Contains(at+d) && after(at+d);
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
    // Keep the components reaching playable ground together. An
    // exterior anchor can still lead back in, so flood it until it
    // either reaches the playable area or is completely exhausted.
    std::size_t components=queue.size();
    std::vector<bool> local(components);
    bool complete=false;
    bool retained=std::ranges::any_of(queue,[&](Point at) { return inside(at); });
    for (std::size_t i=0; i<queue.size(); ++i) {
        const auto at=queue[i];
        auto from=root(owner.at(ground.Index(at)));
        if (ground.InsideLocalSize(at,level)) {
            if (complete) return false;
            local[from]=true;
        }
        for (const auto direction : Direction) {
            const auto near=at+direction;
            if (!ground.Contains(near) || !after(near)) continue;
            const auto [known,added]=owner.try_emplace(ground.Index(near),from);
            if (added) {
                ++pending[from];
                retained|=inside(near);
                queue.push_back(near);
            } else if (const auto other=root(known->second); from!=other) {
                parent[other]=from;
                pending[from]+=pending[other];
                local[from]=local[from] || local[other];
                --components;
            }
        }
        if (retained && components==1 && !complete) return true;
        if (--pending[from]==0) {
            if (complete && local[from]) return false;
            complete|=local[from];
            --components;
        }
    }
    return retained || !localChange;
}

std::pair<RimEdge,RimEdge> ProjectInsertionEnds(const Contour& curve,int station,std::span<const RimEdge> replacement,
    std::optional<CurveCut> window)
{
    const auto& edges=curve.Edges();
    const int count=static_cast<int>(edges.size());
    const auto vertex=[&](int i) { return i==count ? edges.back().End() : edges[Station(i,count)].Start(); };
    // The crossing must remain inside the interval. Moving around a corner
    // consumes arc length without necessarily advancing along the new chord.
    auto bounds=window.value_or(curve.closed ? CurveCut{station+1-count,station+count} : CurveCut{0,count});
    const auto missingArm=[&]() {
        const auto p=edges[station].high;
        return std::runtime_error("fixed insertion has no retained arms at ("+std::to_string(p.x)+","
            +std::to_string(p.y)+") edge "+std::to_string(station)+" of "+std::to_string(count)
            +(curve.closed ? " closed" : " open"));
    };
    // Open terminals must survive a through insertion. Project onto
    // admissible vertices rather than discarding a valid shorter arm.
    if (!curve.closed) {
        if (!HasThroughArms(curve,station)) throw missingArm();
        bounds.first=std::max(1,bounds.first);
        bounds.last=std::min(count-1,bounds.last);
    }
    if (bounds.first>station || bounds.last<=station) {
        const auto p=edges[station].high;
        throw std::runtime_error("two fixed insertions claim the same original contact at ("+
            std::to_string(p.x)+","+std::to_string(p.y)+") edge "+std::to_string(station));
    }
    const auto& inlet=replacement.front();
    const auto& outlet=replacement.back();
    const auto first=NearestAnchor(inlet.Start(),station,bounds.first,-1,vertex,inlet.End()-inlet.Start()).first;
    const auto past=NearestAnchor(outlet.End(),station+1,bounds.last,1,vertex,outlet.End()-outlet.Start()).first;
    if (past-first>=count || (!curve.closed && (!first || past==count)))
        throw missingArm();
    return {edges[Station(first,count)],edges[Station(past-1,count)]};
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
        if (ContinuousGuide(direct,guide.front().Start()==guide.back().End())) return direct;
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
        if (ContinuousGuide(shortened,guide.front().Start()==guide.back().End())) return shortened;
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
    if (std::ranges::equal(guide,balanced) || !ContinuousGuide(balanced,guide.front().Start()==guide.back().End())) return {};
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
    if (!ContinuousGuide(route,guide.front().Start()==guide.back().End())) return {};
    return route;
}

std::size_t ProjectGuideVertex(std::span<const RimEdge> rim,Point p,std::size_t first,std::size_t last)
{
    if (first==last) return first;
    const auto vertex=[&](std::size_t i) { return i ? rim[i-1].End() : rim.front().Start(); };
    return NearestAnchor(p,static_cast<int>(first),static_cast<int>(last),1,vertex).first;
}

// A guide under repeated projection has already materialized the same
// ordered vertex sequence. Keep the same first-station tie break.
std::size_t ProjectGuideVertex(std::span<const Point> vertices,Point p)
{
    if (vertices.empty()) return 0;
    return NearestAnchor(p,0,static_cast<int>(vertices.size()-1),1,
        [&](int i){return vertices[i];}).first;
}

std::vector<RimEdge> AttachNativeGuide(std::span<const RimEdge> source,Point first,Point last)
{
    if (first==last) return {};
    std::vector<RimEdge> route;
    if (source.empty()) {
        JoinCorners(route,first,last,true);
        return route;
    }
    JoinCorners(route,first,source.front().Start(),source.front().outward%2!=0);
    route.insert(route.end(),source.begin(),source.end());
    JoinCorners(route,source.back().End(),last,source.back().outward%2==0);
    return TrimOverlappingJoins(route);
}

// Retain the run between the two projected terminals. A displaced
// seam can overtake a bend. Other real contacts already split the
// curve and cannot fall inside a trimmed end.
std::vector<RimEdge> ProjectGuideEnds(std::span<const RimEdge> source,Point first,Point last)
{
    if (!source.empty()) {
        const auto count=int(source.size());
        const auto at=[&](int n) { return n ? source[n-1].End() : source.front().Start(); };
        const auto begin=NearestAnchor(first,0,count,1,at).first;
        const auto past=NearestAnchor(last,count,0,-1,at).first;
        source=source.subspan(begin,std::max(0,past-begin));
    }
    return AttachNativeGuide(source,first,last);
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
    if (std::ranges::equal(route,guide) || !ContinuousGuide(route,false)) return {};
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

static std::vector<MapGenMacroTerrain::Reach> ScanGuide(const Contour& contour,bool wholeGuide,
    MapGenMacroTerrain::ReachStarts starts,MapGenMacroTerrain::RejectedWindows* history,
    MapGenMacroTerrain::ReachCount* tally=nullptr)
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
    return MapGenMacroTerrain::Scan(path,contour.closed,0,false,wholeGuide,starts,history,tally);
}

std::vector<MapGenMacroTerrain::Reach> MeasureMacroReaches(const Contour& contour,bool wholeGuide,
    MapGenMacroTerrain::ReachStarts starts)
{
    return ScanGuide(contour,wholeGuide,starts,nullptr);
}

ContourEditor::ContourEditor(HeightField& ground,Contour& contour,const std::vector<bool>& protectedCells,
    CurveRegionValues* wet,WalkConnectivity* walking,CurveCrossings crossings)
    : ground_(ground),contour_(contour),protectedCells_(protectedCells),wet_(wet),rules_(ProfileFor(contour)),walking_(walking),
      crossings_(crossings)
{
    if (contour.waterRegion && (!wet || wet->empty())) throw std::invalid_argument("shore contour edit requires water region owners");
    if (std::ranges::none_of(crossings_.lines,[&](const CurveCrossing& line) {
        return line.owner==contour_.waterRegion;
    })) crossings_={};
    TrackContacts(contour.Edges());
}

// A run can accept several replacements before publishing the whole
// curve. Only its current contacts can supply a later replacement.
void ContourEditor::TrackContacts(std::span<const RimEdge> edges)
{
    if (crossings_.lines.empty()) return;
    for (auto edge : edges) if (std::ranges::any_of(crossings_.lines,[&](const CurveCrossing& line) {
        return line.owner==contour_.waterRegion && line.Touches(edge);
    })) contacts_.push_back(edge);
}

int ContourEditor::LayerAt(Point at) const
{
    const int level=ground_.Level(at);
    if (level==HeightField::Outside) return BoundaryProfile::LeftLayer-1;
    return rules_.EditLayer(contour_,level,wet_ ? (*wet_)[ground_.Index(at)] : 0);
}

bool ContourEditor::CanChange(Point at,int layer,const std::vector<bool>* locks) const
{
    const auto& keep=locks ? *locks : protectedCells_;
    const auto& fixed=ground_.fixtures.All();
    return (layer==BoundaryProfile::LeftLayer || layer==BoundaryProfile::RightLayer)
        && (!rules_.heightStep || !fixed.HoldsTier(at))
        && (keep.empty() || !keep[ground_.Index(at)]);
}

static bool CreatesNarrowRun(Point cell,const auto& original,const auto& layer)
{
    constexpr int left=BoundaryProfile::LeftLayer, right=BoundaryProfile::RightLayer;
    const auto pinched=[&](Point at,Point axis,auto&& sideAt) {
        const int side=sideAt(at);
        return (side==left || side==right) && sideAt(at-axis)==(side^1) && sideAt(at+axis)==(side^1);
    };
    const auto newPinch=[&](Point at) {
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
    return newPinch(cell) || std::ranges::any_of(Direction,[&](Point step) {return newPinch(cell+step);});
}

bool ContourEditor::Apply(std::span<const RimEdge> oldEdges,std::span<const RimEdge> newEdges,RimObstacle clearance,
    bool keepsNativeRoom,std::span<const RimEdge> perimeter)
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
    collect(perimeter);

    // Symmetric difference of the two outlines. Membership in the
    // sweep changes incidence exactly once. There is no target surface.
    std::set<Point> sweep;
    for (auto& [y,row] : crossings) {
        std::ranges::sort(row);
        if (row.size()%2) return false;
        for (std::size_t i=0; i<row.size(); i+=2) for (int x=row[i]; x<row[i+1]; ++x) {
            const Point at{x,y};
            if (!CanChange(at,LayerAt(at))) return false;
            sweep.insert(at);
        }
    }
    const auto layer=[&](Point at) { return LayerAt(at)^int(sweep.contains(at)); };
    if (keepsNativeRoom) for (auto at:sweep)
        if (CreatesNarrowRun(at,[&](Point p){return LayerAt(p);},layer)) return false;
    if (std::ranges::any_of(newEdges,[&](const RimEdge& edge) {
        return layer(edge.high)!=right || layer(edge.Low())!=left;
    })) return false;
    if (!clearance.footprint.empty()) {
        bool improves=false;
        const int target=clearance.side;
        for (auto at : clearance.footprint) {
            const bool served=LayerAt(at)==target, willServe=layer(at)==target;
            if (served && !willServe) return false;
            improves|=!served && willServe;
        }
        if (!improves) return false;
    }

    if (rules_.connectedLayer>=0 && !RetainsConnection(ground_,[&](Point p) {
        return LayerAt(p)==rules_.connectedLayer;
    },sweep,contour_.low)) return false;

    const std::set<RimEdge> oldRim(oldEdges.begin(),oldEdges.end()), newRim(newEdges.begin(),newEdges.end());
    for (auto at : sweep) for (int dir=0; dir<4; ++dir) {
        const auto next=at+Direction[dir];
        if (!ground_.Contains(next)) continue;
        const int beforeDifference=LayerAt(at)-LayerAt(next), afterDifference=layer(at)-layer(next);
        if (std::abs(afterDifference)>1) return false;
        if (beforeDifference==afterDifference) continue;
        if (beforeDifference && !oldRim.contains(beforeDifference>0 ? RimEdge{at,dir} : RimEdge{next,dir^2}))
            return false;
        if (afterDifference) {
            const auto edge=afterDifference>0 ? RimEdge{at,dir} : RimEdge{next,dir^2};
            if (!newRim.contains(edge)) return false;
            // An interior clearance or wave cannot introduce a new
            // joint with the physical frame. This would split the
            // containing face before native tracing sees its guide.
            // Actual end slides include their own perimeter exchange.
            if (perimeter.empty()) for (auto v:{edge.Start(),edge.End()})
                if (OnMapPerimeter(ground_,v) && std::ranges::none_of(oldEdges,
                    [&](auto e){return e.Start()==v || e.End()==v;})) return false;
        }
    }
    auto retained=contacts_;
    if (!crossings_.lines.empty()) {
        std::erase_if(retained,[&](const RimEdge& e){return oldRim.contains(e);});
        if (!crossings_.KeepsCrossings(contour_,sweep,[&](const auto& line,Point at) {
            return LayerAt(at)==line.side && line.Includes(at);
        },newEdges,retained)) return false;
    }
    // The same neck can be lost at macro shaping or at local variation.
    // Preserve the two playable interiors during both operations.
    if (keepsNativeRoom && !sweep.empty()) {
        // A closed course away from the physical perimeter cannot
        // acquire a new pair of map terminals during a style edit.
        // Existing map contacts keep their own attachment rules.
        if (contour_.closed) {
            const auto inset=[&](const RimEdge& e) {
                for (auto p : {e.high,e.Low()}) for (auto d : Direction) {
                    const int r=rules_.ContactWidth();
                    if (!ground_.Contains(p+Point{d.x*r,d.y*r})) return false;
                }
                return true;
            };
            if (!std::ranges::all_of(newEdges,inset) && std::ranges::all_of(oldEdges,inset)) return false;
        }
        // When an inset stretch faces the playable edge, an outward
        // wave must leave space for its exposed bank. On an uphill
        // transition the back of a rock reaches beyond the frame.
        // Existing exits are exempt. No particular walk is reserved.
        for (const int side : {left,right}) {
            if (rules_.fillWater[side]) continue;
            const int level=rules_.SurfaceForSide(contour_,side).level;
            const int across=rules_.SurfaceForSide(contour_,side^1).level;
            const auto fits=[&](const RimEdge& edge) {
                const auto p=side==right ? edge.high : edge.Low();
                const auto q=across-level>=CliffOcclusionRise ? p-BackProbe : p;
                const int apron=rules_.ContactWidth()+FlatApronReach;
                for (auto d : Direction) {
                    const Point offset{apron*d.x,apron*d.y};
                    if (!ground_.InsideLocalSize(p+offset,level) ||
                        (p!=q && !ground_.InsideLocalSize(q+offset,level))) return false;
                }
                return true;
            };
            if (!std::ranges::all_of(newEdges,fits) && std::ranges::all_of(oldEdges,fits)) return false;
        }
        // A level-preserving neck can still disappear under the two
        // touching rows of native frames. Compare guide interiors here,
        // before selection. Actual walkability is checked separately.
        const auto drySides=[&](Point p) -> InteriorSides {
            const int old=LayerAt(p);
            if (old!=left && old!=right) return {};
            if (!contour_.waterRegion && wet_ && !wet_->empty() && (*wet_)[ground_.Index(p)]) return {};
            const auto playable=[&](int side) {
                return !rules_.fillWater[side] && ground_.InsideLocalSize(p,rules_.SurfaceForSide(contour_,side).level)
                    ? side : -1;
            };
            return {playable(old),playable(old^int(sweep.contains(p)))};
        };
        const auto landings=walking_ ? walking_->Entrances() : std::span<const Point>{};
        if (!RetainsMainInteriors(ground_,sweep,drySides,MinimumConnectedRegionArea,landings)) return false;

        // A shoulder may survive the cardinal width test but be hidden
        // behind the higher rim. Compare the exposed interiors before
        // and after the same guide edit. A moved high cell also affects
        // its rear diagonal, even when that cell's own side did not move.
        // No path is pinned. Actual occlusion uses native materials later.
        // A closed rim already identifies both interiors before
        // landings exist. Open contacts need the joined walk graph.
        if (rules_.heightStep && (contour_.closed || !landings.empty())) {
            auto affected=sweep;
            for (auto p : sweep) if (ground_.Contains(p-BackProbe)) affected.insert(p-BackProbe);
            const auto exposed=[&](Point p) {
                const auto sides=drySides(p);
                const auto q=p+BackProbe;
                if (!ground_.Contains(q)) return sides;
                const int old=ground_.Level(q);
                const int next=sweep.contains(q) ? rules_.SurfaceForSide(contour_,layer(q)).level : old;
                const auto visible=[&](int side,int higher) {
                    return side>=0 && rules_.SurfaceForSide(contour_,side).level+CliffOcclusionRise>higher ? side : -1;
                };
                return InteriorSides{visible(sides.before,old),visible(sides.after,next)};
            };
            if (!RetainsMainInteriors(ground_,affected,exposed,MinimumConnectedRegionArea,landings)) return false;
        }
    }
    if (walking_ && !sweep.empty()) {
        WalkConnectivity::Changes proposed,previous;
        for (auto at : sweep) {
            const auto side=rules_.SurfaceForSide(contour_,layer(at));
            const auto owner=!contour_.waterRegion && wet_ && !wet_->empty() ?
                (*wet_)[ground_.Index(at)] : side.waterOwner;
            walking_->AddGroundChange(proposed,at,{side.level,owner});
        }
        if (walking_->Accept(proposed,previous)) return false;
    }
    contacts_=std::move(retained);
    TrackContacts(newEdges);
    if (rules_.heightStep) ground_.regionLevels_.Exchange(contour_,false,crossings);
    if (contour_.waterRegion) wet_->Exchange(contour_,true,crossings);
    return true;
}

static bool HasDiscardableArea(const Contour& contour,std::span<const RimEdge> ring)
{
    const auto area=TwiceDirectedArea(ring);
    return area && std::abs(area)<=2*MaximumDiscardedLoopArea && (!contour.waterRegion || area>0);
}

// Clip a return to the chord along the outside edge of the intersecting
// cells. Count those cells on either cut, irrespective of travel direction.
std::vector<Point> SmallCurveReturn(const Contour& curve,std::size_t first,std::size_t last)
{
    const auto& edges=curve.Edges();
    const auto& a=edges.at(first);
    const auto& b=edges.at(last);
    if (a.outward!=(b.outward^2)) return {};
    const auto delta=b.End()-a.Start();
    if (delta.x && delta.y) return {};
    std::vector<Point> result;
    for (int side=0; side<2; ++side,std::swap(first,last)) {
        if (!curve.closed && first>last) continue;
        const auto length=(last+edges.size()-first)%edges.size()+1;
        // A connected patch of n grid cells has at most 2n+2 outside edges.
        if (length>2*MaximumDiscardedLoopArea+2) continue;
        std::vector<RimEdge> ring;
        for (std::size_t k=0; k<length; ++k) ring.push_back(edges[(first+k)%edges.size()]);
        JoinCorners(ring,ring.back().End(),ring.front().Start(),false);
        // This is a partial return, not a whole loop to be retired.
        // Measure either orientation, including the tip of a wet bay.
        const auto area=TwiceDirectedArea(ring);
        if (!area || std::abs(area)>2*MaximumDiscardedLoopArea || !ContinuousGuide(ring,true)) continue;
        if (curve.closed && std::abs(TwiceDirectedArea(edges)-area)<=std::abs(area)) continue;
        const auto swept=SweptArcSides(ring,{});
        if (!result.empty() && result.size()<=swept.size()) continue;
        result.clear();
        for (const auto& [p,layer] : swept) result.push_back(p);
    }
    return result;
}

static bool KeepsInterior(std::span<const Contour> curves,std::size_t source,std::size_t capacity,const auto& covers)
{
    if (!capacity) return true;
    for (std::size_t i=0;i<curves.size();++i) {
        const auto& edges=curves[i].Edges();
        // A connected area of n unit cells has at most 2n+2 boundary
        // edges. A full cover must also meet at least one side of the
        // first edge. Neither bound depends on a tile or a map scale.
        if (i==source || !curves[i].closed || edges.empty() || edges.size()>2*capacity+2) continue;
        const auto& first=edges.front();
        if (!covers(first.high) && !covers(first.Low())) continue;
        const auto area=TwiceDirectedArea(edges);
        if (!area || std::size_t(std::abs(area))>2*capacity) continue;
        const auto interior=SweptArcSides(edges,{});
        if (!interior.empty() && std::ranges::all_of(interior,[&](const auto& cell) {
            return covers(cell.first);
        })) return false;
    }
    return true;
}

bool PreservesEnclosedFaces(std::span<const Contour> curves,std::size_t source,const FixedSpace& seat)
{
    return KeepsInterior(curves,source,seat.body.size(),[&](Point p){return seat.SurfaceBody(p);});
}

bool PreservesEnclosedFaces(std::span<const Contour> curves,std::size_t source,const std::map<Point,int>& sweep)
{
    return KeepsInterior(curves,source,sweep.size(),[&](Point p){return sweep.contains(p);});
}

bool LeavesOrdinaryArcs(const Contour& curve,CurveCut cut,const FixedSpace& seat)
{
    const auto& edges=curve.Edges();
    const auto count=static_cast<int>(edges.size());
    for (int i=cut.last+1;i<cut.first+count;++i) {
        const auto& e=edges[i%count];
        if (seat.SurfaceBody(e.high) && seat.SurfaceBody(e.Low())) return false;
    }
    return true;
}

bool IsDiscardableClosedLoop(const Contour& contour)
{
    return contour.closed && HasDiscardableArea(contour,contour.Edges());
}

static bool AppendMapPerimeter(const MapDomain& domain,std::vector<RimEdge>& ring,Point from,Point to,
    bool clockwise,std::size_t limit)
{
    const auto base=ring.size();
    auto cursor=from;
    while (cursor!=to && ring.size()-base<limit) {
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
    return cursor==to;
}

std::optional<std::map<Point,int>> SweptArcSides(const MapDomain& domain,
    std::span<const RimEdge> before,std::span<const RimEdge> after,
    const std::function<bool(Point)>& occupiedEnd)
{
    if (before.empty() || after.empty()) return {};
    const Point a=before.front().Start(),b=after.front().Start();
    const Point c=after.back().End(),d=before.back().End();
    if ((a==b && c==d) || (a==d && b==c)) return SweptArcSides(before,after);
    std::vector<RimEdge> closed(after.begin(),after.end());
    // The two perimeter closures run in opposite endpoint coordinates.
    // Their signed sum is how far the entry gains on the exit. Both ends
    // may slide together, but exchanging them inverts the two regions.
    int gain=0;
    const auto close=[&](Point from,Point to) {
        if (from==to) return true;
        const auto base=closed.size();
        const auto length=std::abs(to.x-from.x)+std::abs(to.y-from.y);
        if (AppendMapPerimeter(domain,closed,from,to,true,length)) gain+=length;
        else {
            closed.resize(base);
            if (!AppendMapPerimeter(domain,closed,from,to,false,length)) return false;
            gain-=length;
        }
        // A shared hidden closure must retain the order of the
        // incident arcs. Never slide past a surviving real end.
        if (occupiedEnd) for (auto i=base; i+1<closed.size(); ++i)
            if (occupiedEnd(closed[i].End())) return false;
        return true;
    };
    if (!close(a,b) || !close(c,d)) return {};
    if (gain && a!=d) {
        std::vector<RimEdge> span;
        if (AppendMapPerimeter(domain,span,a,d,gain>0,std::abs(gain))) return {};
    }
    return SweptArcSides(before,closed);
}

static bool CloseSmallTip(const MapDomain& domain,std::vector<RimEdge>& ring)
{
    // An open tip can enclose a small pocket with the map perimeter.
    // The perimeter completes its geometry without owning any tiles.
    if (ring.size()>2*MaximumDiscardedLoopArea) return false;
    const auto start=ring.front().Start(), finish=ring.back().End();
    const auto base=ring.size();
    const auto close=[&](bool clockwise) {
        return AppendMapPerimeter(domain,ring,finish,start,clockwise,4*MaximumDiscardedLoopArea)
            && std::abs(TwiceDirectedArea(ring))<=2*MaximumDiscardedLoopArea;
    };
    if (!close(true)) {
        ring.resize(base);
        if (!close(false)) return false;
    }
    return true;
}

std::optional<Contour> SmallLoopRim(const MapDomain& domain,const Contour& contour)
{
    if (contour.Edges().empty()) return {};
    auto ring=contour.Edges();
    if (!contour.closed && !CloseSmallTip(domain,ring)) return {};
    if (!HasDiscardableArea(contour,ring)) return {};
    return Contour{contour.low,true,std::move(ring),contour.waterRegion,contour.heightStep};
}

bool DiscardSmallLoop(const MapDomain& domain,Contour& contour,const std::vector<bool>& protectedCells,
    WalkConnectivity* walking,CurveCrossings crossings)
{
    const auto ring=SmallLoopRim(domain,contour);
    if (!ring) return false;
    const auto sweep=SweptArcSides(ring->Edges(),{});
    if (!crossings.Retained(contour,sweep,{})) return false;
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

void ShapeParallelLedges(HeightField& ground,std::span<Contour> contours,
    const std::vector<bool>& protectedCells,std::uint32_t seed)
{
    // A lower tier with an unresolved long reach needs room for its
    // turn before the next tier can voluntarily narrow that same shelf.
    // Protect only its inward approach, only for the optional accent.
    const auto highest=std::ranges::max_element(contours,{},&Contour::low);
    if (highest==contours.end()) return;
    const auto top=highest->low;
    for (int low=4;low<=top;low+=4) {
        auto keep=protectedCells;
        keep.resize(std::size_t(ground.Extent())*ground.Extent());
        for (const auto& lower : contours) if (lower.low+4==low) {
            const auto& rim=lower.Edges();
            for (const auto& reach : MeasureMacroReaches(lower))
                for (auto i=reach.first;i<reach.last;++i) {
                    const auto e=rim[i%rim.size()];
                    auto p=e.high;
                    for (int j=0;j<CliffPortApproach;++j,p=p-Direction[e.outward]) {
                        if (!ground.Contains(p) || ground.Level(p)!=low) break;
                        keep[ground.Index(p)]=true;
                    }
                }
        }
        for (auto& contour : contours) if (contour.low==low)
            ContourEditor(ground,contour,keep).ShapeParallelLedge(seed);
    }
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
        if (!ContinuousGuide(actual,true) || !Apply(source,replacement,{},true)) continue;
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
                        if (!ContinuousGuide(combined,contour_.closed) || !Apply(source,candidate,{},true)) continue;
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
    int areaChange=areaBalance || wave.areaAllowance ? TwiceDirectedArea(actual)-targetArea : 0;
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
            int first, last, depth, split;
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
            // Fit a change of side only between two usable shoulders.
            // A crease needs two transverse joins on the existing tangent;
            // putting it at a corner can make the translated edge turn back.
            int split=width;
            for (int i=CliffPortApproach; i+CliffPortApproach<=width; ++i) {
                const auto face=source[i].outward;
                if (face!=source[i-1].outward || (face%2==0)!=alongX) continue;
                if (std::abs(2*i-width)<std::abs(2*split-width)) split=i;
            }
            for (int depth=maximumDepth; depth>=MinimumRefinementDepth; --depth) for (const int side : {1,-1}) {
                const int offset=side*depth;
                // A long source can carry two opposing bends instead of
                // translating the whole shelf. Both lobes keep their own
                // stations; the connector between them has no source edge.
                const Point displacement{normal.x*offset,normal.y*offset};
                auto replacement=ShiftSection(source.first(split),displacement,true);
                if (split<width) {
                    // Leave different amplitudes on the two shoulders when
                    // their shared cross-run would otherwise be too long.
                    const int farDepth=std::min(depth,MaximumBoundaryDirectionLength-depth);
                    const auto tail=ShiftSection(source.subspan(split),
                        {-side*normal.x*farDepth,-side*normal.y*farDepth},true);
                    replacement.insert(replacement.end(),tail.begin(),tail.end());
                }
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
                const int change=areaBalance || wave.areaAllowance ? TwiceDirectedArea(replacement)-TwiceDirectedArea(source) : 0;
                if (after+.12<before && wave.AllowsArea(areaChange,change))
                    choices.push_back({start,end,depth,split,std::move(replacement),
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
                const int station=step-choice.depth;
                const int cross=std::min(2*choice.depth,MaximumBoundaryDirectionLength);
                const int index=station<choice.split ? station :
                    station<choice.split+cross ? -1 : station-cross;
                const auto* original=index>=0 && index<static_cast<int>(source.size()) ? &source[index] : nullptr;
                return insideBudget(choice.edges[step].Start(),original);
            })) continue;
            std::vector<RimEdge> next(actual.begin(),actual.begin()+choice.first);
            next.insert(next.end(),choice.edges.begin(),choice.edges.end());
            next.insert(next.end(),actual.begin()+choice.last,actual.end());
            if (!ContinuousGuide(next,contour_.closed) || !Apply(source,choice.edges,{},true)) continue;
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
        if (!ContinuousGuide(next,contour_.closed) || !Apply(source,replacement)) { ++first; continue; }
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
    const int initialArea=areaBalance || wave.areaAllowance || (contour_.closed && wave.strength) ? TwiceDirectedArea(contour_.edges_) : 0;
    if (contour_.closed && wave.strength && initialArea) {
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
        // A corner and its return both need native shoulder room. Do
        // not introduce a deep bend whose sides are closer than that
        // room. Test just the replacement and its two joins.
        const int start=int(actual.size())+first-keptFrom;
        const int finish=start+int(replacement.size());
        for (int i=start;i<finish;++i) {
            const auto edge=combined[i];
            const auto normal=Direction[edge.outward];
            for (int j=std::max(0,i-int(replacement.size()));j<std::min(int(combined.size()),i+int(replacement.size()));++j) {
                if (combined[j].outward!=(edge.outward^2)) continue;
                const auto d=combined[j].high-edge.high;
                const int across=d.x*normal.x+d.y*normal.y;
                const int width=std::abs(across-1);
                if (width>=minimumWidth || std::abs(j-i)<=2*width) continue;
                if (d==Point{across*normal.x,across*normal.y}) return false;
            }
        }
        return ContinuousGuide(combined,contour_.closed);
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
    int areaChange=areaBalance || wave.areaAllowance ? TwiceDirectedArea(guide)-targetArea : 0;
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
        if (areaBalance || wave.areaAllowance) for (auto& choice : choices) {
            const auto source=std::span<const RimEdge>(guide).subspan(first,choice.past-first);
            choice.areaChange=TwiceDirectedArea(choice.edges)-TwiceDirectedArea(source);
            choice.cost+=AreaChangeCost(areaChange,choice.areaChange,areaBalance);
        }
        if (rankStyle || areaBalance) std::ranges::stable_sort(choices,{},&SectionChoice::cost);
        for (const auto& choice : choices) {
            if (!wave.AllowsArea(areaChange,choice.areaChange)) continue;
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
            const int fineWidth=wave.RunWidth(guide[at].high,variation);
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
    if (!ContinuousGuide(actual,contour_.closed)) throw std::runtime_error("contour wave crossed its guide");
    contour_.edges_=std::move(actual);
    if (!strengths.empty() && shaping.StyleOffset(std::ranges::max(strengths))>=CliffPortApproach+MinimumRefinementDepth)
        sections.bent+=RefineSimpleRuns(guide,wave,areaBalance,targetArea);
    SmoothNarrowReturns();
    return sections;
}

int ContourEditor::ShapeMacroGuide(std::uint32_t seed,const std::function<bool(const RimEdge&)>& styleWindow,
    bool wholeGuide,const std::vector<bool>* faceLocks)
{
    auto& edges=contour_.edges_;
    if (edges.size()<19) return 0;
    // A local style window owns neither join. A planning survey can
    // realign both and must track every true reach sharing the edit.
    const bool adaptable=wholeGuide || !styleWindow;
    int edited=0;
    // A local splice leaves most disjoint fits untouched. Compare the
    // actual directed edges, since a changed join can shift both indices
    // and the smoothing window. Only the reference fits are retained.
    std::map<RimEdge,std::pair<std::vector<RimEdge>,double>> reference;
    const auto excess=[&](const Contour& curve,std::span<const MapGenMacroTerrain::Reach> reaches,
        std::optional<double> cutoff={}) {
        double total=0;
        const auto& course=curve.Edges();
        std::vector<RimEdge> wrapped;
        for (const auto& reach : reaches) {
            const double extra=reach.length-MapGenMacroTerrain::MaximumSimpleReach;
            // Each reported fit is longer than the threshold. An exact
            // lower bound suffices when this proposal cannot improve it.
            if (cutoff && total+(1+extra)>=*cutoff) return *cutoff;
            // The measured endpoints can shift into adjoining turns.
            // Use the existing window measure on the offending arc so a
            // partial edit can improve it before the entire reach breaks.
            const auto n=reach.last-reach.first;
            std::span<const RimEdge> arc;
            if (reach.last<=course.size()) arc=std::span(course).subspan(reach.first,n);
            else {
                wrapped.clear();
                wrapped.reserve(n);
                for (auto i=reach.first;i<reach.last;++i) wrapped.push_back(course[i%course.size()]);
                arc=wrapped;
            }
            const auto found=reference.find(arc.front());
            const double penalty=found!=reference.end() && std::ranges::equal(arc,found->second.first)
                ? found->second.second : SimplicityPenalty(arc);
            if (!cutoff) reference.emplace(arc.front(),std::pair{std::vector<RimEdge>(arc.begin(),arc.end()),penalty});
            total+=1+extra*(1+penalty);
        }
        return total;
    };
    for (;;) {
        // A successful splice starts a new comparison. Keep planning
        // margins and unpadded measurements in separate histories.
        MapGenMacroTerrain::RejectedWindows padded,actual;
        const auto guideFits=[&](const Contour& c) {
            return ScanGuide(c,wholeGuide,MapGenMacroTerrain::ReachStarts::Disjoint,&padded);
        };
        const auto measured=guideFits(contour_);
        if (measured.empty()) return edited;
        // A padded planning fit may conceal several intersecting violations.
        // Count the actual failing stations first. The broad silhouette is
        // a secondary objective, with the original fit and margin unchanged.
        const auto violations=[&](const Contour& c) {
            return adaptable ? ScanGuide(c,false,MapGenMacroTerrain::ReachStarts::All,&actual)
                : std::vector<MapGenMacroTerrain::Reach>{};
        };
        const auto witnesses=violations(contour_);
        const auto outstanding=witnesses.size();
        // Shape the measured offending part of an arc before adjusting
        // its wider margin. A padded fit may span several real bends.
        std::vector<MapGenMacroTerrain::Reach> focused;
        if (wholeGuide) for (const auto& w : witnesses) {
            if (!focused.empty() && w.first<focused.back().last) continue;
            focused.push_back(w);
        }
        const auto& reaches=focused.empty() ? measured : focused;
        reference.clear();
        const double before=excess(contour_,measured);
        bool changed=false;
        for (const auto& reach : reaches) {
            const int count=static_cast<int>(edges.size());
            int first=static_cast<int>(reach.first), last=static_cast<int>(reach.last);
            // A padded reach can be independent of every actual failure.
            // Include intervals crossing the indexing seam in either list.
            const bool active=std::ranges::any_of(witnesses,[&](const auto& other) {
                return (other.first<reach.last && reach.first<other.last)
                    || (contour_.closed && (other.first+count<reach.last || reach.first+count<other.last));
            });
            const int seam=last>count ? first : 0;
            if (seam) {
                // Work on contiguous stations while keeping both ends of the edit fixed.
                std::rotate(edges.begin(),edges.begin()+first,edges.end());
                // Prefix windows have a different origin after rotation.
                // Seed both caches in this frame before testing splices.
                padded={}; actual={};
                guideFits(contour_);
                violations(contour_);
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
            // For an active reach, a padded improvement alone can block
            // the only splice that reduces actual failures. Keep it behind
            // all feasible progress, preferring the original joins within
            // that group. No proposal is applied more than once.
            // Without a planning margin the all-starts measurement can
            // also supply the disjoint report for this exact splice.
            const bool sharedFit=adaptable && !wholeGuide;
            struct Splice {
                int begin,finish;
                std::vector<RimEdge> replacement;
                std::vector<MapGenMacroTerrain::Reach> fits{};
            };
            std::vector<Splice> repairs,settling;
            std::set<std::tuple<int,int,bool,std::vector<RimEdge>>> examined;
            const auto project=[&](const Splice& edit) {
                Contour local=contour_;
                auto& next=local.edges_;
                next.erase(next.begin()+edit.begin,next.begin()+edit.finish);
                next.insert(next.begin()+edit.begin,edit.replacement.begin(),edit.replacement.end());
                return local;
            };
            const auto improvesFit=[&](const Contour& c,const Splice& edit) {
                const auto limit=before-.05;
                if (sharedFit) return excess(c,edit.fits,limit)<limit;
                return excess(c,guideFits(c),limit)<limit;
            };
            const auto commit=[&](const Splice& edit) {
                const auto old=std::span<const RimEdge>(edges).subspan(edit.begin,edit.finish-edit.begin);
                if (!Apply(old,edit.replacement,{},true)) return false;
                edges.erase(edges.begin()+edit.begin,edges.begin()+edit.finish);
                edges.insert(edges.begin()+edit.begin,edit.replacement.begin(),edit.replacement.end());
                return true;
            };
            // Fit the crest to the actual clearance along a stair. The
            // centre alone may be clear while one shoulder is pinched.
            // The two passes give the greatest offset profile bounded by
            // that clearance and a change of at most one cell per step.
            const auto displaced=[&](std::span<const RimEdge> source,Point delta) {
                const int depth=std::abs(delta.x)+std::abs(delta.y);
                if (!adaptable || !depth) return ShiftSection(source,delta,true);
                const auto move=[&](int k) { return Point{delta.x*k/depth,delta.y*k/depth}; };
                std::vector<int> roomAt;
                bool clipped=false;
                for (const auto& edge : source) {
                    int d=0;
                    while (d<depth && room(edge.high+move(d+1)) && room(edge.Low()+move(d+1))) ++d;
                    clipped|=d<depth;
                    roomAt.push_back(d);
                }
                if (!clipped) return ShiftSection(source,delta,true);
                int previous=0;
                for (int& d : roomAt) previous=d=std::min(d,previous+1);
                previous=0;
                for (auto it=roomAt.rbegin();it!=roomAt.rend();++it) previous=*it=std::min(*it,previous+1);
                std::vector<RimEdge> path;
                Point cursor=source.front().Start();
                for (std::size_t i=0;i<source.size();++i) {
                    const auto offset=move(roomAt[i]);
                    JoinCorners(path,cursor,source[i].Start()+offset,true);
                    path.push_back({source[i].high+offset,source[i].outward});
                    cursor=path.back().End();
                }
                JoinCorners(path,cursor,source.back().End(),true);
                return path;
            };
            const auto tryEdit=[&](int begin,int finish,Point delta,int wave,Point taperNormal={},int taperOffset=0,int taperPercent=0,std::vector<RimEdge> crest={},bool cornersOnly=false) {
                const int originalBegin=begin,originalFinish=finish;
                if (adaptable && !wave && !taperPercent && crest.empty()) {
                    // Repair the joins during full-guide acceptance. The
                    // earlier local style pass cannot move either seam.
                    // A normal displacement of a stair step can retrace
                    // the retained incoming or outgoing leg. Pull both
                    // seams inside this window until the join turns or
                    // continues. The endpoints outside it never move.
                    const auto along=[&](int i) {
                        const auto leg=edges[i].End()-edges[i].Start();
                        return leg.x*delta.x+leg.y*delta.y;
                    };
                    while (begin<finish && along(begin-1)<0) ++begin;
                    while (finish>begin && along(finish)>0) --finish;
                    if (begin==finish) return false;
                }
                const auto source=std::span<const RimEdge>(edges).subspan(begin,finish-begin);
                auto replacement=!crest.empty() ? std::move(crest) : wave
                    ? WaveSection(source,wave,CoordinateHash(anchor.x,anchor.y,seed))
                    : taperPercent ? TrimOverlappingJoins(TaperSection(source,taperNormal,taperOffset,taperPercent))
                        : TrimOverlappingJoins(displaced(source,delta));
                if (!std::ranges::all_of(replacement,[&](const RimEdge& edge) {
                    // A pair reversal changes only its pivot cell. Adjacent
                    // unchanged faces can be locked, just as on the original
                    // edge. Apply checks every cell in the exact sweep.
                    if (cornersOnly && !faceLocks && !styleWindow) return edge.InMap(ground_);
                    const auto normal=Direction[edge.outward];
                    // The sweep is always checked against the full
                    // clearance in Apply. A one-cell elbow may look into
                    // its neighbour's halo without moving that neighbour.
                    const auto open=[&](Point p) {
                        return CanChange(p,LayerAt(p),cornersOnly ? faceLocks : nullptr);
                    };
                    // A bend at a fixed join can touch a cell already
                    // on the same side of the retained edge. Apply checks
                    // the entire sweep, including both joins.
                    const auto contact=[&](Point cell,bool high) {
                        if (open(cell)) return true;
                        if (!adaptable) return false;
                        const auto touches=[&](RimEdge e) { return (high ? e.high : e.Low())==cell; };
                        if (touches(edges[begin-1]) || touches(edges[finish])) return true;
                        // A one-sided lock may remain on its own face.
                        // Only reuse an existing contact of the edited arc.
                        return std::ranges::any_of(source,[&](RimEdge e) {
                            return touches(e) && room(high ? e.Low() : e.high);
                        });
                    };
                    return (!styleWindow || styleWindow(edge)) &&
                        contact(edge.high,true) && contact(edge.Low(),false)
                        && (open(edge.high-normal) || open(edge.Low()+normal));
                })) return false;
                // Different requested depths often clip to the same
                // section. Retain the first priority for identical joins.
                if (std::ranges::equal(source,replacement) ||
                    !examined.emplace(begin,finish,begin==originalBegin && finish==originalFinish,replacement).second) return false;
                Splice edit{begin,finish,std::move(replacement)};
                const auto local=project(edit);
                if (!ContinuousGuide(local.Edges(),contour_.closed)) return false;
                // With no actual violations, neither an original join nor
                // a repaired one can advance without a better padded fit.
                // Test that first, before counting every unpadded start.
                const bool planningOnly=wholeGuide && outstanding==0;
                if (planningOnly && !improvesFit(local,edit)) return false;
                MapGenMacroTerrain::ReachCount tally{outstanding,0,sharedFit};
                if (adaptable) edit.fits=ScanGuide(local,false,MapGenMacroTerrain::ReachStarts::All,&actual,&tally);
                const auto remaining=tally.found;
                if (remaining>outstanding) return false;
                if (active && remaining==outstanding) {
                    // No need to measure the padded fit unless this
                    // alternative is actually reached.
                    settling.push_back(std::move(edit));
                    return false;
                }
                const bool direct=begin==originalBegin && finish==originalFinish;
                if (direct) {
                    if (planningOnly || improvesFit(local,edit)) return commit(edit);
                    if (remaining==outstanding) return false;
                } else if (remaining==outstanding && !planningOnly && !improvesFit(local,edit)) return false;
                repairs.push_back(std::move(edit));
                return false;
            };
            constexpr std::array broadWidths{18,14,22,10}, broadDepths{5,6,4,3};
            constexpr std::array shortWidths{10,8,12,16,20};
            constexpr std::array shortDepths{3,4,2,5,1,6};
            const auto widths=broad ? std::span<const int>(broadWidths) : std::span<const int>(shortWidths);
            const auto depths=broad ? std::span<const int>(broadDepths) : std::span<const int>(shortDepths);
            // A constrained reach may already bend at its midpoint.
            // Spend the same station slots on its remaining straight runs.
            const auto span=edges[last-1].End()-edges[first].Start();
            const auto n=std::abs(span.x)>std::abs(span.y) ? Point{0,1} : Point{1,0};
            const auto depthLimit=[&](int station,Point step) {
                const auto& edge=edges[station];
                int depth=0;
                while (depth<std::ranges::max(depths)) {
                    const Point move{step.x*(depth+1),step.y*(depth+1)};
                    if (!room(edge.high+move) || !room(edge.Low()+move)) break;
                    ++depth;
                }
                return depth;
            };
            const bool pinched=depthLimit(center,n)+depthLimit(center,Point{}-n)<2*depths.front();
            const int spread=std::max(8,(last-first)/4);
            std::array stations{center,center-4,center+4,center-spread,center+spread};
            if (pinched && broad) {
                // Prefer spans with room for the nominal offset. A single
                // straight run can have free ends and a constrained middle.
                const auto open=[&](int i) {
                    return depthLimit(i,n)>=depths.front() || depthLimit(i,Point{}-n)>=depths.front();
                };
                std::vector<std::pair<int,int>> runs;
                for (int i=first; i<last;) {
                    int begin=i++;
                    const bool wide=open(begin);
                    while (i<last && edges[i].outward==edges[begin].outward && open(i)==wide) ++i;
                    if (wide && i-begin>=std::ranges::min(widths)) runs.emplace_back(i-begin,(begin+i)/2);
                }
                std::ranges::stable_sort(runs,std::greater{},[](const auto& run){return run.first;});
                for (std::size_t i=0; i<std::min(stations.size(),runs.size()); ++i) stations[i]=runs[i].second;
            }
            // An immovable run may fill most of the reported fit.
            // Its adjacent bends can start beyond the measured ends.
            int heldBegin=-1,heldEnd=-1;
            if (adaptable && active) {
                // Either face can supply a bend. Only a protected cell on
                // both sides makes the edge itself immovable.
                const auto open=[&](int i) {return room(edges[i].high) || room(edges[i].Low());};
                for (int i=first; i<last;) {
                    if (open(i)) { ++i; continue; }
                    const int start=i++;
                    while (i<last && !open(i)) ++i;
                    if (i-start>heldEnd-heldBegin) { heldBegin=start; heldEnd=i; }
                }
            }
            constexpr int joinRoom=3;
            const bool pinned=heldEnd-heldBegin>=joinRoom;
            // An alternating staircase may have a wide movable part
            // without a single long straight. Keep two stations on
            // open spans when the middle is against a protected face.
            if (adaptable && active && !pinned && broad) {
                const auto free=[&](int i) {return room(edges[i].high) && room(edges[i].Low());};
                for (int d : {-1,1}) {
                    auto& station=stations[d<0?1:2];
                    if (free(station)) continue;
                    const int width=std::ranges::max(widths);
                    int run=0;
                    for (int i=station; i>=first+joinRoom && i<last-joinRoom; i+=d) {
                        run=free(i) ? run+1 : 0;
                        if (run==width) {
                            station=d>0 ? i+1-width/2 : i+width/2;
                            break;
                        }
                    }
                }
            }
            // A long oblique ledge needs coordinated turns on adjacent
            // tiers. Use the first broad displacement for its longest
            // uninterrupted stair rather than spending it on the centre.
            int stair=0,pairs=0;
            if (active && adaptable && broad) for (int i=first+3;i+1<last-3;) {
                const auto start=i++;
                if (edges[start].outward%2==edges[i].outward%2) continue;
                ++i;
                while (i<last-3 && edges[i].outward==edges[i-2].outward) ++i;
                if ((i-start)/2>pairs) { stair=start; pairs=(i-start)/2; }
            }
            bool coordinate=pairs>=MapGenMacroTerrain::MaximumSimpleReach;
            for (std::size_t slot=0;slot<stations.size() && !changed;++slot) {
                int station=stations[slot];
                int windowFirst=first,windowLast=last;
                // Disjoint fits can hide a second reach sharing just a
                // corner. Use the last slot for an uncovered actual failure.
                // The witnesses were measured before rotating this window.
                if (adaptable && slot+1==stations.size() && !pinned) {
                    for (const auto& inner : witnesses) {
                        const int lo=Station(int(inner.first)-seam,count),hi=lo+int(inner.last-inner.first);
                        if (lo>=last || hi<=first || hi>count) continue;
                        if (std::any_of(stations.begin(),stations.begin()+slot,
                            [&](int at){return at>=lo && at<hi;})) continue;
                        // One bend can break both fits when their
                        // intersection has room for the full splice.
                        const int a=std::max(first,lo),b=std::min(last,hi);
                        station=b-a>=std::ranges::max(widths)+2*joinRoom ? a+(b-a)/2 : lo+(hi-lo)/2;
                        windowFirst=lo;
                        windowLast=hi;
                        break;
                    }
                }
                for (const int width : widths) {
                    int begin=station-width/2;
                    // Keep the midpoint. Move its neighbours to the two
                    // ends of the pinned run. A farther station landing
                    // inside the lock uses the fixed tangent at that end.
                    const bool turnAtJoin=pinned && slot>=3 && begin<heldEnd && begin+width>heldBegin;
                    const bool atLock=pinned && (slot==1 || slot==2 || turnAtJoin);
                    if (atLock) {
                        begin=slot%2 ? heldBegin-width : heldEnd;
                        if (begin<joinRoom || begin+width>count-joinRoom) continue;
                    } else if (begin<windowFirst+joinRoom || begin+width>windowLast-joinRoom) continue;
                    // A measured reach is not a fixed arc. When only
                    // one side has room in the middle, use the two
                    // nearby slots on its shoulders. Keep real joins
                    // outside the edit; the full curve is remeasured.
                    const bool shoulder=faceLocks && active && !broad && (slot==1 || slot==2) &&
                        std::min(depthLimit(center,n),depthLimit(center,Point{}-n))<depths.front();
                    if (shoulder && !atLock) begin=std::clamp((slot==1 ? first : last)-width/2,3,count-3-width);
                    const int finish=begin+width;
                    const auto source=std::span<const RimEdge>(edges).subspan(begin,width);
                    const auto chord=source.back().End()-source.front().Start();
                    const bool straight=std::ranges::all_of(source,[&](const RimEdge& edge) {
                        return edge.outward==source.front().outward;
                    });
                    const auto normal=turnAtJoin ? Direction[edges[slot%2 ? heldBegin : heldEnd-1].outward]
                        : straight ? Direction[source.front().outward]
                        : std::abs(chord.x)>=std::abs(chord.y) ? Point{0,1} : Point{1,0};
                    for (const int side : {preferred,-preferred}) {
                        // Fit the existing offsets to the available faces. A clipped
                        // crest uses its full width instead of losing its shoulders.
                        const auto shift=[&](int k) { return Point{normal.x*side*k,normal.y*side*k}; };
                        const int limit=straight ? depthLimit(begin+width/2,shift(1)) : std::ranges::max(depths);
                        if (!limit) continue;
                        bool capped=false;
                        if (!std::ranges::any_of(depths,[&](int depth) {
                            if (coordinate) {
                                coordinate=false;
                                auto section=std::span<const RimEdge>(edges).subspan(stair,2*pairs);
                                return tryEdit(stair,stair+2*pairs,{},0,{},0,0,ParallelCrests(section,ground_,seed));
                            }
                            if (depth>=limit && capped) return false;
                            if (depth>=limit) capped=true;
                            return tryEdit(begin,finish,shift(std::min(depth,limit)),
                                straight && depth>=2 && depth<=limit ? side*depth : 0);
                        })) continue;
                        changed=true;
                        break;
                    }
                    if (changed) break;
                }
            }
            if (!changed) changed=std::ranges::any_of(repairs,commit);
            if (!changed) changed=std::ranges::any_of(settling,[&](const Splice& edit) {
                return improvesFit(project(edit),edit) && commit(edit);
            });
            if (changed) break;
            repairs.clear();
            settling.clear();
            // Fallback only when the original displacement/wave candidates
            // could not advance this reach. A narrow translation inside a
            // long reach leaves Scan fitting across it, so apply tapered
            // crests over windows scaled to the actual failing reach.
            if (!changed && adaptable) {
                // `first` and `last` are in the current (already de-seamed) frame.
                const int rf=first;
                const int rl=last;
                const int reachLength=rl-rf;
                if (reachLength>=16) {
                    std::set<std::pair<int,int>> windows;
                    for (int w : {int(reachLength*45/100),int(reachLength*70/100)}) {
                        if (w<10 || w+6>reachLength) continue;
                        for (int at : {rf+reachLength/2, rf+reachLength/3}) {
                            const int b=std::max(rf+3,std::min(at-w/2,rl-3-w));
                            windows.emplace(b,w);
                        }
                    }
                    for (auto [begin,width] : windows) {
                        const auto source=std::span<const RimEdge>(edges).subspan(begin,width);
                        const auto chord=source.back().End()-source.front().Start();
                        const Point normal=std::abs(chord.x)>=std::abs(chord.y) ? Point{0,1} : Point{1,0};
                        for (int side : {preferred,-preferred}) {
                            for (int depth : {4,7,10}) {
                                // Spend the first tapered proposal on the
                                // measured one-cell turns of a tight stair.
                                // A uniform shift cannot pass staggered locks on
                                // opposite banks. Accentuate the existing bends
                                // by swapping only movable perpendicular pairs
                                // on the outer side of their fitted chord.
                                if (active && broad && depth==4 && chord.x && chord.y) {
                                    auto path=std::vector<RimEdge>(source.begin(),source.end());
                                    const auto from=edges[rf].Start(),baseline=edges[rl-1].End()-from;
                                    const auto error=[&](Point p){return baseline.x*(p.y-from.y)-baseline.y*(p.x-from.x);};
                                    std::set<Point> taken,flipped;
                                    for (auto e:edges) taken.insert(e.Start());
                                    taken.insert(edges.back().End());
                                    int lo=width,hi=0;
                                    for(int k=0;k+1<width;++k) {
                                        const auto a=source[k],b=source[k+1];
                                        if (a.outward%2==b.outward%2) continue;
                                        const auto tip=a.Start()+(b.End()-b.Start());
                                        if (side*error(tip)<=0 || std::abs(error(tip))<=std::abs(error(a.End()))) continue;
                                        const Point pivot=a.high==b.high ? a.high : a.Low();
                                        if (!room(pivot) || taken.contains(tip) || !flipped.insert(pivot).second) continue;
                                        const auto old=[&](Point p){return LayerAt(p);};
                                        const auto next=[&](Point p){return old(p)^int(flipped.contains(p));};
                                        if (CreatesNarrowRun(pivot,old,next)) { flipped.erase(pivot); continue; }
                                        taken.insert(tip);
                                        path[k]=FromCorner(a.Start(),(b.outward+1)%4);
                                        path[k+1]=FromCorner(tip,(a.outward+1)%4);
                                        lo=std::min(lo,k);
                                        hi=k+2;
                                        ++k;
                                    }
                                    if (hi>lo) {
                                        std::vector<RimEdge> bend(path.begin()+lo,path.begin()+hi);
                                        if (tryEdit(begin+lo,begin+hi,{},0,{},0,0,std::move(bend),true)) { changed=true; break; }
                                        continue;
                                    }
                                }
                                const bool elbows=faceLocks && active && pinched && depth==4 && chord.x && chord.y;
                                if (elbows ? tryEdit(begin,begin+width,{},0,{},0,0,StaggerElbows(source,side,room),true)
                                           : tryEdit(begin,begin+width,{},0,normal,side*depth,50)) {
                                    changed=true;
                                    break;
                                }
                            }
                            if (changed) break;
                        }
                        if (changed) break;
                    }
                }
            }
            if (!changed) changed=std::ranges::any_of(repairs,commit);
            if (!changed) changed=std::ranges::any_of(settling,[&](const Splice& edit) {
                return improvesFit(project(edit),edit) && commit(edit);
            });
            if (changed) break;
            if (seam) {
                std::rotate(edges.begin(),edges.end()-seam,edges.end());
                padded={}; actual={};
                guideFits(contour_);
                violations(contour_);
            }
        }
        if (changed) ++edited;
        else return edited;
    }
}

std::optional<GuideMacroFault> FinalizeReliefGuide(HeightField& ground,Contour& contour,
    const std::vector<bool>& protectedCells,std::span<const CurveCut> fixedCuts,std::uint32_t seed,
    std::span<const Contour> relief,std::span<const Contour> banks)
{
    // Judge the silhouette across the original cuts before measuring
    // separate exposed runs. Keep every fixed edge and its two faces.
    std::set<RimEdge> fixed;
    auto locked=protectedCells;
    locked.resize(std::size_t(ground.Extent())*ground.Extent());
    // A style edit may spend surplus width, but must leave approach
    // room on the other side for the next contour. Measure from both
    // sides of the *current* edges. Existing close joins remain editable
    // towards free space. No particular walking route is reserved.
    if (!MeasureMacroReaches(contour).empty()) {
        // Clearance belongs to the incident face. A square halo
        // projected straight through a second rim also blocks a legal
        // retreat on the far side of that rim.
        const auto protect=[&](const Contour& other) {
            if (&other==&contour) return;
            const int reach=CliffPortApproach-1;
            for (const auto e : other.Edges()) for (auto p : {e.high,e.Low()}) {
                const auto z=ground.Level(p);
                for (int dy=-reach;dy<=reach;++dy) for (int dx=-reach;dx<=reach;++dx) {
                    const auto at=p+Point{dx,dy};
                    if (ground.Contains(at) && ground.Level(at)==z) locked[ground.Index(at)]=true;
                }
            }
        };
        for (const auto& c : relief) protect(c);
        for (const auto& c : banks) protect(c);
        for (const auto e : contour.Edges()) for (auto p : {e.high,e.Low()}) if (ground.Contains(p)) {
            const auto index=ground.Index(p);
            locked[index]=!protectedCells.empty() && protectedCells[index];
        }
    }
    auto faces=protectedCells;
    if (!fixedCuts.empty()) faces.resize(locked.size());
    for (const auto cut : fixedCuts) for (int i=cut.first;i<=cut.last;++i) {
        const auto edge=contour.Edges()[i%contour.Edges().size()];
        fixed.insert(edge);
        for (auto p : {edge.high,edge.Low()}) if (ground.Contains(p)) faces[ground.Index(p)]=locked[ground.Index(p)]=true;
    }
    ContourEditor(ground,contour,locked).ShapeMacroGuide(seed,{},false,&faces);
    const auto shape=[&](Contour& arc) -> std::optional<GuideMacroFault> {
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
    for (int i=0;i<count;++i) replaced[i]=fixed.contains(contour.Edges()[i]);
    if (std::size_t(std::ranges::count(replaced,true))!=fixed.size()) throw std::logic_error("moved a fixed macro cut");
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
    // The last vertex of an open curve is not the first vertex.
    // A terminal cut has no ordinary arm beyond its outermost port.
    const auto vertex=[&](int i) {
        return !contour.closed && i==count ? contour.Edges().back().End() : edge(i).Start();
    };
    const int outlet=cut.last+1;
    int before=contour.closed ? outlet-count : std::min(1,cut.first);
    int after=contour.closed ? cut.first+count : std::max(count-1,outlet);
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
        if (!ContinuousGuide(complete,contour.closed) || !Apply(oldEdges,replacement)) continue;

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

// If the clearance of a neighbour consumes a complete free loop,
// project its entire outline out of that clearance in one movement.
// A rigid request inside the loop still uses the normal cut contract.
bool ContourEditor::ShiftLoop(RimObstacle obstacle,std::span<const Contour> neighbours)
{
    const auto& source=contour_.edges_;
    const auto interior=SweptArcSides({},source);
    FixedSpace shape;
    for (auto p : obstacle.footprint) shape.clearance.insert(p);
    if (interior.size()!=shape.clearance.size() || interior.empty()) return false;
    for (auto [p,side] : interior)
        if (!shape.clearance.contains(p) || !CanChange(p,LayerAt(p))) return false;
    std::vector<RegionSpan> rows;
    FixedSpaceProjection::Exclude(rows,shape.clearance,FixedSpaceProjection::Rows(shape.clearance));
    rows=UnionRegionSpans(std::move(rows));
    FixedOffsets offsets{rows,shape};
    std::set<Point> held;
    for (const auto& curve : neighbours) if (&curve!=&contour_) for (auto e : curve.Edges()) {
        held.insert(e.Start());
        held.insert(e.End());
    }
    if (std::ranges::any_of(source,[&](auto e) {return held.contains(e.Start());})) return false;
    // Never jump to another enclosure, even when it has the same
    // surface as the surrounding face.
    const auto outside=CurveArrangement(ground_,neighbours).Outside(std::array{source.front().Start()});
    const auto clear=[&](Point d) {
        for (auto [p,side] : interior)
            if (!ground_.Contains(p+d) || Covers(outside,p+d) || LayerAt(p+d)!=obstacle.side) return false;
        for (auto e : source) {
            e.high=e.high+d;
            if (!e.InMap(ground_) || held.contains(e.Start()) || !CanChange(e.high,LayerAt(e.high)) ||
                !CanChange(e.Low(),LayerAt(e.Low()))) return false;
        }
        return true;
    };
    const auto shift=offsets.Nearest(clear);
    if (!shift) return false;
    auto next=source;
    for (auto& e : next) e.high=e.high+*shift;
    if (!Apply(source,next,obstacle,false)) return false;
    contour_.edges_=std::move(next);
    return true;
}

bool ContourEditor::MakeRoom(RimObstacle obstacle,int reach,ContourSweep* sweep)
{
    const auto [footprint,side]=obstacle;
    if (side!=BoundaryProfile::LeftLayer && side!=BoundaryProfile::RightLayer)
        throw std::invalid_argument("missing directed obstacle side");
    if (footprint.empty() || reach<=0) return false;
    const bool exact=sweep!=nullptr;
    auto* fragments=exact && !sweep->owners.empty() ? &sweep->fragments : nullptr;
    auto* returns=exact ? &sweep->returns : nullptr;
    auto* exposed=exact ? sweep->exposed : nullptr;
    std::set<Point> conflicts;
    Point low=footprint.front(), high=low;
    for (auto p : footprint) {
        low={std::min(low.x,p.x),std::min(low.y,p.y)};
        high={std::max(high.x,p.x),std::max(high.y,p.y)};
        if (LayerAt(p)==(side^1) && CanChange(p,side^1)) conflicts.insert(p);
    }
    if (conflicts.empty()) return false;
    const auto& source=contour_.edges_;
    // Fit the boundary of the requested footprint directly. The proposed
    // edge exchange preserves all outside arcs and the same side identities.
    std::set<Point> edits;
    for (const auto at : conflicts) {
        const auto closeEnough=[&](Point edge) {
            const auto delta=at-edge;
            return std::abs(delta.x)+std::abs(delta.y)<=reach;
        };
        if (exact || std::ranges::any_of(source,[&](const RimEdge& edge) { return closeEnough(edge.high) || closeEnough(edge.Low()); }))
            edits.insert(at);
    }
    if (!edits.empty()) {
        // Follow the obstacle perimeter. Cancel the opposite-facing
        // part of the original arc, retaining every non-contact edge.
        const std::vector<Point> touched(edits.begin(),edits.end());
        const bool right=side==BoundaryProfile::RightLayer;
        std::set<RimEdge> erased,added,proposed(source.begin(),source.end());
        for (const auto& rim : OutlineCellRegion(touched,right)) for (auto edge : rim.Edges()) {
            const auto outside=right ? edge.Low() : edge.high;
            const int peer=LayerAt(outside);
            if (peer==side) erased.insert({edge.Low(),edge.outward^2});
            if (peer==(side^1)) added.insert(edge);
        }
        // A common footprint may extend two rims until they touch.
        // Include the peers that own an actual erased edge. Two open
        // arcs can exchange tails while keeping all original terminals.
        // The swept-area check uses all old edges in one transaction.
        std::vector<RimEdge> combined;
        if (fragments) for (auto edge : erased) if (!proposed.contains(edge)) {
            const auto peer=std::ranges::find_if(sweep->owners,[&](const Contour& rim) {
                return (rim.closed || exposed) && rim.low==contour_.low && rim.heightStep==contour_.heightStep
                    && rim.waterRegion==contour_.waterRegion && std::ranges::find(rim.Edges(),edge)!=rim.Edges().end();
            });
            if (peer==sweep->owners.end()) return false;
            if (combined.empty()) combined=source;
            combined.insert(combined.end(),peer->Edges().begin(),peer->Edges().end());
            proposed.insert(peer->Edges().begin(),peer->Edges().end());
            sweep->joined.push_back(peer-sweep->owners.begin());
        }
        if (std::ranges::all_of(erased,[&](const RimEdge& edge) { return proposed.contains(edge); })) {
            for (const auto& edge : erased) proposed.erase(edge);
            proposed.insert(added.begin(),added.end());
            // Zero surviving edges is the limiting case of a through
            // cut. Only an unbound owner may retire an eligible small
            // loop, and only when the exchange covers it completely.
            if (proposed.empty() && fragments && combined.empty()) {
                auto ring=source;
                if (!contour_.closed && (!exposed || !CloseSmallTip(ground_,ring))) return false;
                // A complete, unbound tip beyond LocalSize may recede
                // past the perimeter on either side of an open curve.
                const bool exterior=!contour_.closed && std::ranges::none_of(edits,[&](Point p) {
                    return ground_.InsideLocalSize(p,ground_.Level(p));
                });
                if (!exterior && !HasDiscardableArea(contour_,ring))
                    return contour_.closed && sweep->clearanceOnly && ShiftLoop(obstacle,sweep->owners);
                for (const auto& [p,sweptSide] : SweptArcSides(ring,{}))
                    if (!edits.contains(p) || sweptSide!=side) return false;
                const auto hidden=std::span(ring).subspan(source.size());
                if (!Apply(source,{},obstacle,false,hidden)) return false;
                for (auto edge : hidden) exposed->push_back({edge.Low(),edge.outward^2});
                contour_.edges_.clear();
                return true;
            }
            auto rims=TryOrderRegionRims({proposed.begin(),proposed.end()});
            // A through cut can leave a small return on either side of
            // the curve. Include that tip in the same swept area, before
            // checking connectivity. Keep the main arc, fixed cells and
            // every untouched component. An unbound owner can also
            // absorb a small pocket enclosed entirely by the new sweep.
            // Such a loop has no original arc to publish as a fragment.
            if (returns && rims && rims->size()>1) {
                const auto rank=[](const Contour& c) {
                    return c.closed ? std::abs(TwiceDirectedArea(c.Edges())) : std::numeric_limits<int>::max();
                };
                const auto largest=rank(*std::ranges::max_element(*rims,{},rank));
                std::erase_if(*rims,[&](const Contour& part) {
                    const auto& edges=part.Edges();
                    if (part.closed && (rank(part)>=largest || rank(part)>2*MaximumDiscardedLoopArea)) return false;
                    const auto fresh=std::ranges::count_if(edges,[&](RimEdge e){return added.contains(e);});
                    // At a stepped map edge the sweep may cut an arm at
                    // a single vertex. Its detached tip then consists
                    // entirely of original edges. Only a free exterior
                    // tip of this same owner may join the swept area.
                    if (!fresh && (part.closed || !fragments || !combined.empty() || std::ranges::any_of(edges,[&](RimEdge e) {
                        return ground_.InsideLocalSize(e.high,contour_.low+contour_.heightStep) ||
                            ground_.InsideLocalSize(e.Low(),contour_.low);
                    }))) return false;
                    if (!fragments && part.closed && fresh==std::ssize(edges)) return false;
                    auto ring=edges;
                    if (!part.closed && (!exposed || !CloseSmallTip(ground_,ring))) return false;
                    const auto tip=SweptArcSides(ring,{});
                    if (!fresh && std::ranges::any_of(tip,[&](const auto& cell) {
                        return ground_.InsideLocalSize(cell.first,ground_.Level(cell.first));
                    })) return false;
                    for (const auto& [p,sweptSide] : tip) {
                        if (!ground_.Contains(p) || side!=sweptSide || edits.contains(p)
                            || LayerAt(p)!=(side^1) || !CanChange(p,side^1)) return false;
                    }
                    for (auto e : edges) proposed.erase(e);
                    for (const auto& [p,sweptSide] : tip) {
                        returns->push_back(p);
                        edits.insert(p);
                    }
                    return true;
                });
            }
            // A through cut leaves several chains of the same directed
            // boundary. Retain the open arm (if any) at its original index.
            // A new loop must contain an old arc, not just the object rim.
            if (rims && !rims->empty() && (rims->size()==1 || fragments)) {
                const auto open=std::ranges::count(*rims,false,&Contour::closed);
                if (open!=int(!contour_.closed) && (!fragments || !exposed)) return false;
                if (open) std::ranges::iter_swap(rims->begin(),std::ranges::find(*rims,false,&Contour::closed));
                auto& adjusted=rims->front().edges_;
                // A free end can slide along the map boundary. Close the
                // swept area with just the exposed sides of this edit.
                // These sides never become cliff/shore edges or ports.
                std::vector<RimEdge> perimeter;
                if (open!=int(!contour_.closed) || (open && (!combined.empty()
                    || adjusted.front().Start()!=source.front().Start() || adjusted.back().End()!=source.back().End()))) {
                    if (!exposed) return false;
                    std::set<Point> ends;
                    const auto toggle=[&](Point p) { if (!ends.erase(p)) ends.insert(p); };
                    const auto endsOf=[&](const Contour& arc) {
                        if (arc.closed) return;
                        toggle(arc.Edges().front().Start());
                        toggle(arc.Edges().back().End());
                    };
                    endsOf(contour_);
                    for (auto peer : sweep->joined) endsOf(sweep->owners[peer]);
                    for (const auto& part : *rims) endsOf(part);
                    for (auto p : edits) for (int d=0; d<4; ++d) {
                        if (ground_.Contains(p+Direction[d])) continue;
                        const RimEdge edge{p,d};
                        toggle(edge.Start());
                        toggle(edge.End());
                        perimeter.push_back(side==BoundaryProfile::RightLayer ? edge : RimEdge{edge.Low(),d^2});
                    }
                    if (!ends.empty()) return false;
                }
                const bool retained=rims->size()==1 || std::ranges::all_of(*rims,[&](const Contour& rim) {
                    return std::ranges::any_of(rim.Edges(),[&](const RimEdge& e){ return !added.contains(e); });
                });
                const std::vector<RimEdge> complete(proposed.begin(),proposed.end());
                if (retained && Apply(combined.empty() ? source : combined,complete,obstacle,false,perimeter)) {
                    if (fragments) for (auto peer : sweep->joined) sweep->owners[peer].edges_.clear();
                    if (exposed) exposed->insert(exposed->end(),perimeter.begin(),perimeter.end());
                    contour_.closed=rims->front().closed;
                    contour_.edges_=std::move(adjusted);
                    for (std::size_t i=1; i<rims->size(); ++i)
                        fragments->emplace_back(contour_.low,(*rims)[i].closed,std::move((*rims)[i].edges_),
                            contour_.waterRegion,contour_.heightStep);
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
            if (!ContinuousGuide(complete,contour_.closed) || !Apply(section,moved,obstacle)) continue;
            contour_.edges_=std::move(complete);
            return true;
        }
    }
    return false;
}

// Expose a strip running along the map perimeter. The two ends
// become independent open sockets. A single point of contact is
// already an ordinary exit and leaves the curve unchanged.
void ExposeBoundaryContacts(const MapDomain& map,std::span<const Contour> rims,
    const std::vector<bool>& locked,std::span<const CurveFootprint> cells,CurveFootprints& seams)
{
    std::set<Point> retained;
    for (const auto& group : {cells,std::span<const CurveFootprint>(seams)})
        for (const auto& area : group) retained.insert(area.body.begin(),area.body.end());
    // Moving an exterior tip to the opposite side also creates a
    // boundary along its neighbours. Leave tips beside an occupied
    // footprint to the footprint edit, which moves the rim away.
    std::set<Point> beside;
    for (const auto& area:cells) for (auto p:area.body)
        for (auto d:Direction) beside.insert(p+d);
    const auto onFrame=[&](Point v) {
        for (const auto d : {Point{},Point{-1,0},Point{0,-1},Point{-1,-1}})
            if (!map.Contains(v+d)) return true;
        return false;
    };
    const auto claimed=[&](Point p) {
        return map.Contains(p) && ((!locked.empty() && locked[map.Index(p)]) || retained.contains(p));
    };
    for (std::size_t id=0; id<rims.size(); ++id) {
        const auto& rim=rims[id];
        const auto& profile=ProfileFor(rim);
        const auto& edges=rim.Edges();
        // A free arc clipped at both ends with neither face in play is
        // already an exterior cap. Splitting its short contact runs can
        // erase the entire cap, depending on which end is visited first.
        const int high=profile.SurfaceForSide(rim,BoundaryProfile::RightLayer).level;
        const int low=profile.SurfaceForSide(rim,BoundaryProfile::LeftLayer).level;
        if (!rim.closed && !edges.empty() && onFrame(edges.front().Start()) && onFrame(edges.back().End())
            && std::ranges::none_of(edges,[&](RimEdge e) {
                return map.InsideLocalSize(e.high,high) || map.InsideLocalSize(e.Low(),low)
                    || claimed(e.high) || claimed(e.Low());
            })) continue;
        for (int side : {BoundaryProfile::RightLayer,BoundaryProfile::LeftLayer}) {
            const auto current=profile.SurfaceForSide(rim,side);
            std::map<Point,RimEdge> interval;
            std::set<Point> contacts;
            const auto flush=[&] {
                // Do not ask a clipped end to retract its entire outline
                // merely because it starts and finishes on the perimeter.
                // Actual occupants and retained faces are already recorded.
                if (contacts.size()>1 && std::ranges::any_of(rim.Edges(),[&](RimEdge e) {
                    return !interval.contains(side ? e.high : e.Low());
                })) for (const auto& [p,edge] : interval) {
                        ContactArea(seams,{id,side^1,ArcAnchor::Through,edge}).push_back(p);
                        retained.insert(p);
                    }
                interval.clear();
                contacts.clear();
            };
            for (auto edge : rim.Edges()) {
                const auto at=side ? edge.high : edge.Low();
                if (!map.Contains(at) || map.InsideLocalSize(at,current.level)
                    || claimed(at) || beside.contains(at)
                    || std::ranges::all_of(Direction,[&](Point d) { return map.Contains(at+d); })) {
                    flush();continue;
                }
                interval.try_emplace(at,edge);
                for (const auto v : {edge.Start(),edge.End()})
                    if (onFrame(v)) contacts.insert(v);
            }
            flush();
        }
    }
}

std::set<std::size_t> MapEnds(std::span<const Contour> rims)
{
    std::set<std::size_t> ends;
    for (std::size_t i=0; i<rims.size(); ++i) ends.insert(i);
    return ends;
}

FootprintAvoidance AvoidCurveFootprint(HeightField& source,std::vector<Contour>& original,
    std::span<const Point> cells,const std::vector<bool>& protectedCells,CurveRegionValues* water)
{
    const CurveFootprint object{{cells.begin(),cells.end()}};
    return AvoidObstacles(source,original,std::span(&object,1),protectedCells,water);
}

// The two arms of a bend can belong to the same ring. Only a
// continuous run of original faces adjacent to the sweep and rooted
// at a supplied edge travels with it. Another run is a facing arm,
// even if the two local normals meet at a corner.
using ContactFace=std::pair<Point,Point>;
static std::set<ContactFace> RootedFaces(const MapDomain& domain,const Contour& rim,bool right,
    const std::set<RimEdge>& roots,const std::set<Point>& strip)
{
    std::set<Point> near;
    for (auto p : strip) VisitClearanceVicinity(domain,p,[&](Point q){ near.insert(q); },1);
    const auto& edges=rim.Edges();
    const auto count=std::ssize(edges);
    std::set<ContactFace> rooted;
    const auto include=[&](RimEdge e) {
        const auto outer=right ? e.Low() : e.high;
        return near.contains(outer) && rooted.emplace(outer,right ? e.high : e.Low()).second;
    };
    for (std::ptrdiff_t i=0; i<count; ++i) if (roots.contains(edges[i]) && include(edges[i])) {
        for (int step : {-1,1}) {
            auto j=i;
            for (;;) {
                j+=step;
                if (rim.closed) j=(j+count)%count;
                else if (j<0 || j>=count) break;
                if (!include(edges[j])) break;
            }
        }
    }
    return rooted;
}

namespace
{
using RimCell=std::pair<std::size_t,Point>;

// Only a cut through a connected passage carries its original section.
// Each crossing carries its local width with the part of the footprint
// beyond the other rim. A narrow neck must not shrink a wider reach.
// Additional width stops at independent seats, other layers and locks.
template<class Across,class Free,class Move>
void CarrySweptSection(const MapDomain& ground,std::map<RimCell,int>& depths,
    const std::map<RimCell,int>& contact,std::span<const RimCell> transferred,int level,Across across,Free isFree,Move move)
{
    if (contact.empty() || transferred.empty()) return;
    std::set<RimCell> moved(transferred.begin(),transferred.end());
    for (const auto& [seed,widthAtStart] : contact) {
        const auto [id,start]=seed;
        if (!depths.erase(seed)) continue;
        std::set<Point> cut;
        std::vector<Point> cells{start};
        std::vector<std::pair<Point,int>> front{{start,widthAtStart}};
        for (std::size_t i=0; i<cells.size(); ++i) {
            const auto p=cells[i];
            cut.insert(p);
            if (auto edge=contact.find({id,p}); p!=start && edge!=contact.end())
                front.emplace_back(p,edge->second);
            for (auto d : Direction) if (depths.erase({id,p+d})) cells.push_back(p+d);
        }
        if (RetainsConnection(ground,across,cut,level)) continue;
        const auto original=front.size();
        for (std::size_t i=0; i<front.size(); ++i) for (auto d : Direction) {
            const auto [p,width]=front[i];
            const auto q=p+d;
            if (moved.erase({id,q})) front.emplace_back(q,width);
        }
        if (front.size()==original) continue;
        std::map<Point,int> reached;
        for (const auto& [p,width] : front) reached.emplace(p,width);
        for (std::size_t i=0; i<front.size(); ++i) {
            const auto [p,width]=front[i];
            for (auto d : Direction) {
                const auto q=p+d;
                if (!ground.Contains(q) || !isFree(q)) continue;
                auto [it,fresh]=reached.emplace(q,width-1);
                if (!fresh && it->second>=width-1) continue;
                it->second=width-1;
                if (fresh) move(start,q);
                if (width>1) front.emplace_back(q,width-1);
            }
        }
    }
}

// Within the two native faces, both arms of a turn (or the
// intermediate cell on a straight run) must be tested locally.
// A remote adjacency of the same two surfaces cannot bridge a gap.
template<class Pass>
static bool AdjacentFaces(const MapDomain& ground,Point p,Point q,Pass pass)
{
    const auto d=q-p;
    return std::abs(d.x)+std::abs(d.y)<=1 || std::ranges::any_of(Direction,[&](Point step) {
        const auto mid=p+step,delta=mid-q;
        return std::abs(delta.x)+std::abs(delta.y)==1 && ground.Contains(mid) && pass(mid);
    });
}

// Adjacencies are arcs in the incident-region graph. Coordinates are
// used only in the spatial index of bodies and in each arc's swept area.
struct Incident {
    std::size_t curve;
    int side;
    auto operator<=>(const Incident&) const = default;
};

struct ArcDependencies {
    using Exchange=std::pair<Incident,Incident>;
    using Claim=std::pair<Exchange,Point>;
    std::map<Exchange,std::vector<std::pair<std::size_t,int>>> rims;
    std::set<Point> blocked;
    std::vector<Incident> anchors;
    std::map<Point,std::size_t> objects;
    std::set<Point> onSeam;
    std::map<Incident,std::map<Incident,Incident>> towards;
    std::map<Exchange,std::map<Point,int>> claims;
    std::map<Claim,std::set<Claim>> depends;
    std::map<Exchange,std::set<Point>> attached;

    // Collapse coincident incidents for traversal. The concrete curve
    // and its root edge are kept separately for each attached interval.
    std::map<std::pair<int,int>,Incident> incidents;

    Incident Region(BoundarySurfaceCell value) const {
        const auto it=incidents.find({value.level,value.waterOwner});
        return it==incidents.end() ? Incident{std::size_t(-1),-1} : it->second;
    }
    Incident AnchorAt(Point p) const { return anchors[objects.at(p)]; }

    void Collect(const HeightField& ground,std::span<const Contour> contours,std::span<const CurveFootprint> cells,
        const std::vector<bool>& protectedCells,const CurveRegionValues* wet,std::span<const CurveFootprint> faces,
        FootprintAvoidance& result,bool restoreWidth,const std::set<std::size_t>& freeMapEnds={});
    FootprintAvoidance Apply(HeightField& source,std::span<Contour> original,
        std::span<const CurveFootprint> cells,const std::vector<bool>& protectedCells,CurveRegionValues* water,
        std::span<const CurveFootprint> faces,std::vector<Contour>* owner,const std::set<std::size_t>& freeMapEnds);
    std::optional<Incident> NextSide(Incident from,Incident target) {
        if (from==target) return {};
        auto [field,fresh]=towards.try_emplace(target);
        auto& next=field->second;
        if (fresh) {
            std::vector<Incident> wave{target};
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
    }
};

void ArcDependencies::Collect(const HeightField& ground,std::span<const Contour> contours,
    std::span<const CurveFootprint> cells,const std::vector<bool>& protectedCells,const CurveRegionValues* wet,
    std::span<const CurveFootprint> faces,FootprintAvoidance& result,bool restoreWidth,
    const std::set<std::size_t>& freeMapEnds)
{
    const auto incidentAt=[&](Point p) {
        return Region({ground.Level(p),wet && !wet->empty() ? (*wet)[ground.Index(p)] : 0});
    };
    const auto fixed=[&](Point p) {
        return !protectedCells.empty() && protectedCells.at(ground.Index(p));
    };
    std::set<Incident> connected;
    std::set<Exchange> exposed,aprons;
    for (std::size_t id=0; id<contours.size(); ++id) {
        const auto& contour=contours[id];
        const auto side=[&](int layer) -> Incident {
            const auto value=ProfileFor(contour).SurfaceForSide(contour,layer);
            return incidents.try_emplace({value.level,value.waterOwner},Incident{id,layer}).first->second;
        };
        const auto& profile=ProfileFor(contour);
        const Exchange outward{side(BoundaryProfile::RightLayer),side(BoundaryProfile::LeftLayer)};
        if (profile.keepsExposedFootClear) exposed.insert(outward);
        if (profile.needsFlatApron) aprons.insert(outward);
        const int retained=profile.connectedLayer;
        if (retained>=0) connected.insert(side(retained));
        for (int layer : {BoundaryProfile::LeftLayer,BoundaryProfile::RightLayer})
            rims[{side(layer),side(layer^1)}].emplace_back(id,layer);
    }

    const auto& physical=ground.fixtures.All();
    const auto resolve=[&](std::size_t id,int side) {
        if (id>=contours.size() || (side!=BoundaryProfile::LeftLayer && side!=BoundaryProfile::RightLayer))
            throw std::logic_error("invalid curve contact");
        return Region(ProfileFor(contours[id]).SurfaceForSide(contours[id],side));
    };
    std::set<Point> loose;
    const auto index=[&](std::span<const Point> body,Incident anchor,const ArcAnchor* contact=nullptr) {
        const auto object=anchors.size();
        anchors.push_back(anchor);
        for (auto p : body) if (ground.Contains(p)) {
            const auto [it,fresh]=objects.emplace(p,object);
            if (!fresh && anchors[it->second]!=anchor) blocked.insert(p);
            const bool frame=physical.SurfaceBody(p) && !(contact && contact->sockets
                && ground.fixtures.Obstacles().OwnsFrame(p,*contact->sockets));
            if ((fixed(p) || frame) && incidentAt(p)!=anchor) {
                blocked.insert(p);
                result.lockedDepth.emplace(p,0);
            }
        }
    };
    const auto add=[&](std::span<const CurveFootprint> group,bool seam) {
        for (const auto& object : group) {
            for (auto p : object.body) if (ground.Contains(p)) {
                if (seam) onSeam.insert(p);
                else onSeam.erase(p);
                if (!object.anchor) loose.insert(p);
            }
            if (object.anchor) index(object.body,resolve(object.anchor->curve,object.anchor->side),seam ? &*object.anchor : nullptr);
        }
    };
    add(faces,true);
    add(cells,false);
    if (!blocked.empty()) {
        result.blocked.assign(blocked.begin(),blocked.end());
        return;
    }

    // A free object can move to either side. It has one incident
    // region even if its original outline crosses several guides.
    while (!loose.empty()) {
        const auto group=TakeFootprintComponent(loose);
        std::map<Incident,int> support;
        std::set<Incident> pinned;
        for (auto p : group) {
            ++support[incidentAt(p)];
            if (objects.contains(p)) pinned.insert(AnchorAt(p));
            else if (fixed(p) || physical.SurfaceBody(p)) pinned.insert(incidentAt(p));
        }
        if (pinned.size()>1) {
            bool exact=false;
            for (auto p : group) if (fixed(p) || physical.SurfaceBody(p) || objects.contains(p)) {
                blocked.insert(p);
                result.lockedDepth.emplace(p,0);
                exact|=objects.contains(p);
            }
            if (exact) {
                result.blocked.assign(blocked.begin(),blocked.end());
                return;
            }
            continue;
        }
        const auto rank=[&](const auto& item) {
            const auto ref=item.first;
            if (ref.curve>=contours.size()) return std::tuple{item.second,0,0};
            const auto& rim=contours[ref.curve];
            const auto region=ProfileFor(rim).SurfaceForSide(rim,ref.side);
            return std::tuple{item.second,-region.level,-region.waterOwner};
        };
        index(group,pinned.empty() ? std::ranges::max_element(support,{},rank)->first : *pinned.begin());
    }
    // A swept cell needs two distinct native faces on the next terrace.
    // Propagate that requirement before moving its parent. Each directed
    // side/cell enters the work list only once, irrespective of rim order.
    // Crossings are between surfaces, not heights. Entering an island
    // changes owner first, even when both banks have the same elevation.
    std::map<Point,Exchange> directed;
    const auto orientation=[&](const ArcAnchor& arc) -> Exchange {
        return {resolve(arc.curve,arc.side),resolve(arc.curve,arc.side^1)};
    };
    for (const auto& face : faces) if (face.anchor && face.anchor->kind==ArcAnchor::Through) {
        const auto arc=orientation(*face.anchor);
        for (auto p : face.body) if (onSeam.contains(p)) directed.emplace(p,arc);
    }
    std::set<Exchange> pending;
    const auto claim=[&](Point p,Incident want,int depth,const Claim* parent,bool ordered=false) {
        const auto old=incidentAt(p);
        if (old==want || (parent && old==parent->first.first)) return;
        // A neighbouring sweep has no authority to extend its
        // return over an already seated face on another interface.
        if (parent && (physical.InUse(p) || (onSeam.contains(p) && AnchorAt(p)==old))) return;
        // An induced sweep cannot put its returning edge through a
        // stationary footprint. The primary request keeps both sides.
        if (depth && !objects.contains(p)) for (auto d : Direction) {
            const auto q=p+d;
            if (objects.contains(q) && !onSeam.contains(q) && AnchorAt(q)==old) return;
        }
        if (parent && !ordered && NextSide(parent->first.first,old)!=want) {
            // A graph of surface values loses location. When this
            // sweep actually reaches the next rim, its two faces take
            // precedence over any shortcut on a distant part of the map.
            const auto from=parent->second;
            if (incidentAt(from)!=want || !rims.contains({want,old})) return;
            if (!AdjacentFaces(ground,from,p,[&](Point q){return incidentAt(q)==want || incidentAt(q)==old;})) return;
        }
        const auto arc=directed.find(p);
        const auto next=arc!=directed.end() && arc->second.first==want ?
            std::optional(arc->second.second) : NextSide(want,old);
        if (!next) return;
        const Exchange change{want,*next};
        if (parent) depends[*parent].emplace(change,p);
        if (claims[change].emplace(p,depth).second) pending.insert(change);
    };
    // Distance to rigid bodies. A bisector shared by independent
    // incidents is outside both footprints and keeps its original arc.
    struct Nearest { int distance; std::optional<std::size_t> object; };
    std::map<Point,Nearest> nearest;
    const auto incidentOf=[&](Point p) {
        const auto& entry=nearest.at(p);
        return entry.object ? anchors[*entry.object] : incidentAt(p);
    };
    for (const auto& [p,object] : objects) VisitClearanceVicinity(ground,p,[&](Point q) {
        if (onSeam.contains(p) && p!=q) return;
        const auto delta=p-q;
        const int distance=std::abs(delta.x)+std::abs(delta.y);
        auto [it,fresh]=nearest.try_emplace(q,Nearest{distance,object});
        auto& best=it->second;
        if (distance<best.distance) best={distance,object};
        else if (!fresh && distance==best.distance && anchors[object]!=incidentOf(q)) best.object.reset();
    });
    // A fixed contact already owns its incident arm. This also covers
    // a named endpoint in the reach of a different object's clearance.
    // Do not require clients to duplicate it as a second seam request.
    for (auto& [p,entry] : nearest)
        if (entry.distance && fixed(p) && connected.contains(incidentAt(p))) entry.object.reset();
    const auto stays=[&](Point q,Incident side) {
        const auto it=nearest.find(q);
        return ground.Contains(q) && incidentAt(q)==side && (it==nearest.end() || incidentOf(q)==side);
    };
    // A flexible crossing can lose any contact except the last one.
    // Only the outer clearance can yield, never an actual footprint or
    // the face immediately adjoining it. Compare current incidences,
    // without fixing a station on either source curve.
    for (const auto& line : physical.crossings) {
        Nearest* outer=nullptr;
        bool kept=false;
        for (const auto& arc : contours) {
            if (arc.waterRegion!=line.owner) continue;
            const auto anchor=Region(ProfileFor(arc).SurfaceForSide(arc,line.side));
            for (auto edge : arc.Edges()) if (line.Touches(edge)) {
                const auto p=line.side==BoundaryProfile::LeftLayer ? edge.Low() : edge.high;
                const auto at=nearest.find(p);
                if (at==nearest.end() || incidentOf(p)==anchor) { kept=true; break; }
                if (!outer || at->second.distance>outer->distance) outer=&at->second;
            }
            if (kept) break;
        }
        if (!kept && outer && outer->distance>1) outer->object.reset();
    }
    // On a diagonal boundary adjacent remaining faces share only one
    // in-map neighbour. Keep that face in the outside row of the sweep.
    for (auto& [p,request] : nearest) {
        if (request.distance<2) continue;
        const auto side=incidentAt(p);
        if (side==incidentOf(p) || !connected.contains(side)) continue;
        for (int i=0; i<4; ++i) {
            const auto a=Direction[i],b=Direction[(i+1)%4];
            if (!ground.Contains(p+a+b) && stays(p+a,side) && stays(p+b,side)) request.object.reset();
        }
    }
    std::set<std::pair<Point,Incident>> retainedFaces;
    // A fixed face of a connected layer must retain a neighbour.
    // An outer clearance cell may supply that connection only if it
    // already joins the untouched side and leaves the other native
    // face between it and the occupied cells.
    for (const auto& [p,entry] : nearest) {
        if (!fixed(p)) continue;
        const auto side=incidentAt(p);
        if (!connected.contains(side)) continue;
        if (std::ranges::any_of(Direction,[&](Point d) {return stays(p+d,side);})) continue;
        for (auto d : Direction) {
            const auto q=p+d;
            auto it=nearest.find(q);
            if (it==nearest.end() || it->second.distance<2) continue;
            if (incidentAt(q)!=side) {
                // A peer may supply this face in an earlier wave.
                // Do not transfer it back to the incoming rim.
                retainedFaces.emplace(q,side);
                continue;
            }
            if (std::ranges::none_of(Direction,[&](Point v) {return q+v!=p && stays(q+v,side);})) continue;
            it->second.object.reset();
            break;
        }
    }
    // A flat approach, like a seam, may extend beyond a narrow
    // intermediate layer. Keep the supplied opposite face throughout
    // the part of its clearance owned by this approach.
    for (const auto& c : cells) if (c.anchor && c.anchor->kind==ArcAnchor::Through) {
        const auto arc=orientation(*c.anchor);
        for (auto p : c.body) if (objects.contains(p)) VisitClearanceVicinity(ground,p,[&](Point q) {
            if (incidentOf(q)==arc.first) directed.emplace(q,arc);
        });
    }
    for (const auto& [p,request] : nearest) if (request.object) claim(p,anchors[*request.object],0,nullptr);
    std::map<Point,std::set<Claim>> intermediate;
    const auto propagate=[&]() {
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
                    if (fixed(p) && incidentAt(p)==sides.second) {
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
                    const auto arc=directed.find(p);
                    const bool ordered=arc!=directed.end() && arc->second==sides;
                    const Claim current{sides,p};
                    VisitClearanceVicinity(ground,p,[&](Point q) {
                        if (incidentAt(q)==sides.second) intermediate[q].insert(current);
                        else claim(q,sides.second,requests.at(p)+1,&current,ordered);
                    });
                    // A front wall has an exposed frame on the displaced
                    // side of the rim. An apron cannot touch that frame.
                    // Project the same two faces from the frame itself.
                    if (!aprons.empty() && exposed.contains(sides))
                        for (int dir=0; dir<4; ++dir) if (CliffSide(dir)==1)
                            VisitClearanceVicinity(ground,p+Direction[dir],[&](Point q) {
                                const auto delta=q-p;
                                if (std::abs(delta.x)+std::abs(delta.y)>2 && aprons.contains({sides.second,incidentAt(q)}))
                                    claim(q,sides.second,requests.at(p)+1,&current,ordered);
                            });
                }
            }
        }
    };
    // Each displaced rim can expose another row of the same local
    // interface. Complete those directed contacts before the opposite
    // sweeps. A shorter adjacency on a remote rim cannot move them.
    while (!pending.empty()) {
        propagate();
        for (const auto& [parent,children] : depends) for (const auto& child : children) {
            const auto& sides=parent.first;
            const auto& [outer,q]=child;
            const auto want=nearest.find(q);
            if (outer.first!=sides.second || want==nearest.end() || incidentOf(q)!=sides.first
                || directed.contains(q) || !attached.contains(outer) || !attached.at(outer).contains(q)) continue;
            const Exchange direct{sides.first,incidentAt(q)};
            if (attached.contains(direct) && attached.at(direct).contains(q)) continue;
            directed.emplace(q,sides);
            if (claims[sides].emplace(q,0).second) pending.insert(sides);
        }
    }
    // Distinct rims can face each other across the same surface. A
    // sweep towards the opposite rim must keep both native faces in
    // the corridor. Its dependent exchange runs in reverse, so it
    // cannot be inferred from a shortest path between surface values.
    std::map<Exchange,std::set<RimCell>> sweeps;
    std::set<RimCell> coincident;
    std::map<RimCell,RimEdge> directedOrigin;
    const auto datum=[&](Incident incident) {
        const auto& rim=contours[incident.curve];
        return ProfileFor(rim).SurfaceForSide(rim,incident.side).level;
    };
    const auto assign=[&](std::size_t source,Point p,Incident side) {
        const Exchange sides{side,incidentAt(p)};
        if (side==sides.second) coincident.emplace(source,p);
        const auto layer=rims.find(sides);
        if (layer!=rims.end() && std::ranges::any_of(layer->second,[&](auto v) { return v.first==source; }))
            sweeps[sides].emplace(source,p);
    };
    std::set<Point> unbound;
    const auto trace=[&](const CurveFootprint& object,bool seam) {
        if (!object.anchor || object.anchor->kind==ArcAnchor::Region) {
            if (!seam) unbound.insert(object.body.begin(),object.body.end());
            return;
        }
        const auto& arc=*object.anchor;
        const auto side=resolve(arc.curve,arc.side);
        const auto carry=[&](Point p) {
            if (!seam && incidentOf(p)!=side) return;
            assign(arc.curve,p,side);
            if (arc.root) directedOrigin.emplace(RimCell{arc.curve,p},*arc.root);
        };
        for (auto p : object.body) if (ground.Contains(p)) {
            if (seam) carry(p);
            else VisitClearanceVicinity(ground,p,carry);
        }
    };
    for (const auto& f : faces) trace(f,true);
    for (const auto& c : cells) trace(c,false);
    // A footprint can reach both banks of a connected passage.
    // Trace each contiguous cut independently. A distant bend or an
    // outlet of the same owner cannot provide its incoming face.
    for (const auto& [sides,points] : attached) {
        const auto [want,other]=sides;
        if (!connected.contains(other)) continue;
        auto unreached=points;
        while (!unreached.empty()) {
            const auto group=TakeFootprintComponent(unreached);
            std::set<Point> cut;
            for (auto p : group) if (incidentAt(p)==other) cut.insert(p);
            // Disjoint sides of the same footprint can close both
            // exits of a passage. Neither may rely on the water or land
            // that the other is about to displace.
            const auto staysConnected=[&](Point q) {
                return int(incidentAt(q)==other && (!points.contains(q) || cut.contains(q)));
            };
            if (cut.empty() || RetainsConnection(ground,staysConnected,cut,datum(other))) continue;
            // An exposed tip carries its own arc. Leave the other
            // end free to slide along the same map opening.
            bool exposedEnd=false;
            for (auto [id,side] : rims.at(sides)) {
                const auto& rim=contours[id];
                if (!freeMapEnds.contains(id) || rim.closed || rim.Edges().empty()) continue;
                for (auto edge : {rim.Edges().front(),rim.Edges().back()}) {
                    const auto at=side ? edge.Low() : edge.high;
                    if (fixed(at) || (nearest.contains(at) && incidentOf(at)!=want)) continue;
                    if (!cut.contains(at) && std::ranges::none_of(Direction,[&](Point d) {
                        const auto p=at+d;
                        return cut.contains(p) && std::ranges::any_of(Direction,[&](Point v){return !ground.Contains(p+v);});
                    })) continue;
                    exposedEnd=true;
                    directedOrigin.emplace(RimCell{id,at},edge);
                    claim(at,want,0,nullptr);
                    auto& strip=sweeps[sides];
                    strip.emplace(id,at);
                    for (auto p : group) strip.emplace(id,p);
                    for (const auto& [p,request] : nearest) if (incidentOf(p)==want && incidentAt(p)==want)
                        coincident.emplace(id,p);
                }
            }
            if (exposedEnd) continue;
            // For an ordinary seat the incident edge with the nearest
            // supporting face supplies its root. Keep named roots first.
            std::optional<std::tuple<bool,int,RimEdge,std::size_t>> anchor;
            for (auto [id,side] : rims.at(sides)) for (auto edge : contours[id].Edges()) {
                const auto out=side ? edge.Low() : edge.high;
                if (!cut.contains(out)) continue;
                const auto near=nearest.find(side ? edge.high : edge.Low());
                if (near==nearest.end() || incidentOf(side ? edge.high : edge.Low())!=want) continue;
                bool touches=false;
                VisitClearanceVicinity(ground,out,[&](Point q) {touches|=unbound.contains(q);});
                if (!touches) continue;
                const auto key=std::tuple{!sweeps[sides].contains({id,out}),near->second.distance,edge,id};
                if (!anchor || key<*anchor) anchor=key;
            }
            if (!anchor) continue;
            const auto [fresh,distance,root,id]=*anchor;
            for (auto p : cut) {
                sweeps[sides].emplace(id,p);
                directedOrigin.emplace(RimCell{id,p},root);
                VisitClearanceVicinity(ground,p,[&](Point q) {
                    if (stays(q,want) && nearest.contains(q)) coincident.emplace(id,q);
                });
            }
        }
    }
    // At a displaced intermediate layer the source is the rim
    // touching that layer on the inside of the moving patch.
    for (const auto& [sides,points] : attached) {
        const auto [inside,outside]=sides;
        for (auto [id,side] : rims.at(sides)) for (auto edge : contours[id].Edges()) {
            const bool right=side==BoundaryProfile::RightLayer;
            const auto p=right ? edge.Low() : edge.high;
            if (!points.contains(p) || !claims.at(sides).at(p)) continue;
            const auto q=right ? edge.high : edge.Low();
            for (const auto& [parent,front] : attached)
                if (parent.second==inside && parent.first!=outside && front.contains(q)) {
                    sweeps[sides].emplace(id,p);
                    break;
                }
        }
    }
    for (const auto& [sides,strip] : sweeps) {
        const auto [want,other]=sides;
        std::vector<RimCell> transferred;
        std::map<RimCell,int> depth,span;
        const auto displace=[&](std::size_t source,Point from,Point p) {
            // Like every other induced move, a far arm stops at
            // existing structure. A missing contact remains an error.
            if (physical.InUse(p)) return;
            if (auto it=nearest.find(p); it!=nearest.end() && incidentOf(p)!=other
                && !coincident.contains({source,p}) && !intermediate.contains(p)) return;
            depends[{sides,from}].emplace(Exchange{other,want},p);
            claim(p,other,1,nullptr);
            // The other rim can already have the requested surface.
            // Once it recedes the incoming rim must actually reach p.
            bool follows=coincident.erase({source,p})!=0;
            if (auto layer=intermediate.find(p); layer!=intermediate.end())
                for (const auto& parent : layer->second) if (parent.first.first!=other) {
                    depends[parent].emplace(sides,p);
                    follows=true;
                }
            if (follows && !retainedFaces.contains({p,other}) && !claims[sides].contains(p)) {
                transferred.emplace_back(source,p);
                claims[sides].emplace(p,0);
                pending.insert(sides);
            }
        };
        // Only a sweep attached to the incoming edge can push a peer.
        // A pocket on the far side of the object has its own rim and
        // may disappear, even when the two surfaces have equal values.
        std::vector<RimCell> incoming;
        auto detached=strip;
        auto secondary=attached[sides];
        const auto join=[&](std::size_t id,Point p,int distance=1) {
            if (detached.erase({id,p})) {
                secondary.erase(p);
                incoming.emplace_back(id,p);
                depth.emplace(RimCell{id,p},distance);
            }
        };
        std::map<std::size_t,std::set<RimEdge>> roots;
        for (auto cell : strip) if (auto it=directedOrigin.find(cell); it!=directedOrigin.end())
            roots[cell.first].insert(it->second);
        std::map<std::size_t,std::set<ContactFace>> rooted;
        for (auto [id,side] : rims.at(sides)) if (roots.contains(id)) {
            std::set<Point> points;
            for (auto [ownerId,p] : strip) if (ownerId==id) points.insert(p);
            rooted[id]=RootedFaces(ground,contours[id],side==BoundaryProfile::RightLayer,roots.at(id),points);
        }
        std::multimap<Point,RimCell> facing;
        for (auto [id,side] : rims.at(sides)) for (auto edge : contours[id].Edges()) {
            const bool right=side==BoundaryProfile::RightLayer;
            const auto outside=right ? edge.Low() : edge.high;
            const auto inside=right ? edge.high : edge.Low();
            const auto arm=rooted.find(id);
            // A separate pocket on the same datum is not swept from
            // this attachment. Only the continuous incoming part can
            // ask the opposite arm to move.
            if (arm==rooted.end() || arm->second.empty() || arm->second.contains({outside,inside}))
                join(id,outside);
            facing.emplace(outside,RimCell{id,inside});
        }
        for (std::size_t i=0; i<incoming.size(); ++i) {
            const auto [id,p]=incoming[i];
            const int width=depth.at(incoming[i]);
            for (auto d : Direction) {
                const auto q=p+d;
                if (secondary.contains(q) && claims.at(sides).at(q)) detached.emplace(id,q);
                join(id,q,width+1);
            }
            // Approach a peer through the common outside. A cell at a
            // narrow neck may also be a face of a hole on the other side.
            VisitClearanceVicinity(ground,p,[&](Point q) {
                const auto [first,past]=facing.equal_range(q);
                for (auto it=first; it!=past; ++it) {
                    const auto [peer,inside]=it->second;
                    if (peer==id) {
                        const auto arm=rooted.find(id);
                        if (arm==rooted.end() || arm->second.empty() || arm->second.contains({q,inside})) continue;
                    }
                    if (q==p) span.emplace(RimCell{id,p},width);
                    displace(id,p,inside);
                    if (q==p) for (auto step : Direction) {
                        const auto next=inside+step;
                        if (ground.Contains(next) && incidentAt(next)==want) displace(id,p,next);
                    }
                }
            },1);
        }
        // Keep both native faces at a third surface. Restoring optional
        // width must never move that surface. A required transfer can
        // only move its unbound part.
        const auto allowsTransfer=[&](Point p,bool required) {
            bool clear=true;
            VisitClearanceVicinity(ground,p,[&](Point q) {
                if (incidentAt(q)!=want && incidentAt(q)!=other && (!required || fixed(q))) clear=false;
            });
            return clear;
        };
        // Follow only the contiguous part of the displaced side. The
        // requested sockets can extend past the old edge of that rim.
        for (std::size_t i=0; i<transferred.size(); ++i) {
            const auto [id,p]=transferred[i];
            VisitClearanceVicinity(ground,p,[&](Point q) {
                if (incidentAt(q)!=want || (!nearest.contains(q) && !allowsTransfer(q,true))) return;
                if (!AdjacentFaces(ground,p,q,[&](Point mid){return incidentAt(mid)==want;})) return;
                displace(id,p,q);
            });
        }
        if (restoreWidth) CarrySweptSection(ground,depth,span,transferred,datum(other),
            [&](Point p) { return int(incidentAt(p)==other); },
            [&](Point p) {
                if (incidentAt(p)!=want || fixed(p) || nearest.contains(p)) return false;
                return allowsTransfer(p,false);
            },
            [&](Point from,Point p) {
                depends[{sides,from}].emplace(Exchange{other,want},p);
                claim(p,other,1,nullptr);
            });
        // At the outside of a turn the projected arm may meet a
        // third layer. Keep the common neighbour of its two faces
        // with the arm when the inside corner belongs to the sweep.
        const Exchange reverse{other,want};
        if (connected.contains(other) && claims.contains(reverse)) {
            const auto staysOutside=[&](Point q) {
                return ground.Contains(q) && !claims[sides].contains(q)
                    && (incidentAt(q)==other || claims.at(reverse).contains(q));
            };
            for (const auto& [id,p] : transferred) for (int k=0; k<4; ++k) {
                const auto a=Direction[k],b=Direction[(k+1)%4],q=p+a+b;
                if (!ground.Contains(q) || incidentAt(q)==other || incidentAt(q)==want
                    || nearest.contains(q) || fixed(q) || !rims.contains({want,incidentAt(q)})
                    || !staysOutside(p+a) || !staysOutside(p+b)) continue;
                const auto [it,inserted]=directed.emplace(q,reverse);
                if (!inserted && it->second!=reverse) continue;
                depends[{sides,p}].emplace(reverse,q);
                claim(q,other,1,nullptr);
            }
        }
    }
    propagate();
}

FootprintAvoidance ArcDependencies::Apply(HeightField& source,std::span<Contour> original,
    std::span<const CurveFootprint> cells,const std::vector<bool>& protectedCells,CurveRegionValues* water,
    std::span<const CurveFootprint> faces,std::vector<Contour>* owner,const std::set<std::size_t>& freeMapEnds)
{
    FootprintAvoidance result;
    if ((cells.empty() && faces.empty()) || original.empty()) return result;
    Collect(source,original,cells,protectedCells,water,faces,result,/*restoreWidth=*/true,freeMapEnds);
    if (!result.blocked.empty()) return result;
    auto ground=source;
    std::vector<Contour> contours(original.begin(),original.end());
    auto owners=water ? *water : CurveRegionValues{};
    auto* wet=water ? &owners : nullptr;
    const auto incidentAt=[&](Point p) {
        return Region({ground.Level(p),wet && !wet->empty() ? (*wet)[ground.Index(p)] : 0});
    };
    // Conflicting anchor groups were excluded before propagation. A lock
    // reached through a neighbouring rim vetoes the joint edit before it starts.
    if (result.lockedDepth.size()>blocked.size()) {
        for (const auto& entry : result.lockedDepth) result.blocked.push_back(entry.first);
        return result;
    }

    // Already satisfied faces take no part in the exchange.
    // Keep them visible to the editor as well. A return enclosed
    // by a neighbouring cut may contain a required low or high row.
    auto retained=protectedCells;
    retained.resize(std::size_t(ground.Extent())*ground.Extent());
    for (const auto& [p,object] : objects)
        if (incidentAt(p)==anchors[object]) retained[ground.Index(p)]=true;

    // Exchange only contiguous patches actually attached to this rim.
    // A different island on the same datum cannot consume the request.
    // Two distant corridors can require opposite movements on the
    // same pair of surfaces. Dependencies belong to connected patches,
    // not to a map-wide pair of elevations.
    std::map<Claim,std::size_t> component;
    std::vector<std::vector<Claim>> patches;
    for (const auto& [sides,points] : attached) for (auto p : points) {
        const auto id=patches.size();
        if (!component.emplace(Claim{sides,p},id).second) continue;
        auto& patch=patches.emplace_back();
        patch.emplace_back(sides,p);
        for (std::size_t i=0; i<patch.size(); ++i) for (auto d : Direction) {
            const auto q=patch[i].second+d;
            if (points.contains(q) && component.emplace(Claim{sides,q},id).second) patch.emplace_back(sides,q);
        }
    }
    std::vector<int> depth(patches.size(),-1);
    const auto schedule=[&](const auto& self,std::size_t id) -> int {
        if (depth[id]>=0) return depth[id];
        depth[id]=0;
        for (const auto& at : patches[id]) if (auto it=depends.find(at); it!=depends.end())
            for (const auto& child : it->second) if (auto next=component.find(child); next!=component.end())
                depth[id]=std::max(depth[id],1+self(self,next->second));
        return depth[id];
    };
    std::map<int,std::map<Exchange,std::vector<Point>>> waves;
    for (std::size_t id=0; id<patches.size(); ++id)
        for (const auto& [sides,p] : patches[id]) waves[schedule(schedule,id)][sides].push_back(p);
    for (const auto& [rank,wave] : waves) for (const auto& [sides,patchCells] : wave) {
        const auto [want,other]=sides;
        const auto& points=claims.at(sides);
        std::set<Point> available;
        for (auto p : patchCells) if (incidentAt(p)==other) {
            bool clear=true;
            VisitClearanceVicinity(ground,p,[&](Point q) {
                const auto near=incidentAt(q);
                if (near!=other && NextSide(want,near)==other &&
                    AdjacentFaces(ground,p,q,[&](Point mid){return incidentAt(mid)==other || incidentAt(mid)==near;}))
                    clear=false;
            });
            if (clear) available.insert(p);
        }
        if (available.empty()) continue;
        auto& group=rims.at(sides);
        // An exposed arm keeps both of its ends when a closed peer joins.
        if (owner) std::ranges::stable_partition(group,[&](auto entry){return !contours[entry.first].closed;});
        for (std::size_t k=0; k<group.size(); ++k) {
            const auto [id,side]=group[k];
            std::vector<Point> seeds;
            for (const auto& edge : contours[id].Edges()) {
                const auto p=side==BoundaryProfile::LeftLayer ? edge.high : edge.Low();
                if (available.contains(p)) seeds.push_back(p);
            }
            for (const auto seed : seeds) {
                if (!available.erase(seed)) continue;
                std::vector<Point> patch{seed};
                for (std::size_t i=0; i<patch.size(); ++i) for (auto offset : Direction) {
                    const auto p=patch[i]+offset;
                    if (available.erase(p)) patch.push_back(p);
                }
                ContourSweep sweep;
                const auto root=[&](std::size_t i) { return i<original.size() ? i : result.splitFrom[i-original.size()]; };
                const auto parent=root(id);
                if (owner) {
                    sweep.owners=contours;
                    sweep.clearanceOnly=std::ranges::none_of(patch,[&](auto p) {
                        return objects.contains(p) || points.at(p);
                    });
                }
                if (freeMapEnds.contains(parent) && (owner || !contours[id].closed))
                    sweep.exposed=&result.perimeter[id];
                const CurveCrossings live{ground.fixtures.All().crossings,contours};
                if (!ContourEditor(ground,contours[id],retained,wet,nullptr,live).MakeRoom({patch,side},CliffPortApproach,&sweep)) continue;
                for (auto p : sweep.returns) result.moved.push_back({id,p,points.at(seed)});
                for (auto p : patch) result.moved.push_back({id,p,points.at(p)});
                for (auto peer : sweep.joined) if (root(peer)!=parent) result.joined.emplace_back(parent,root(peer));
                if (sweep.fragments.empty() && sweep.joined.empty()) continue;
                for (auto& rim : sweep.fragments) {
                    group.emplace_back(contours.size(),side);
                    rims.at({other,want}).emplace_back(contours.size(),side^1);
                    result.splitFrom.push_back(parent);
                    contours.push_back(std::move(rim));
                }
                // The remaining seeds now belong to different chains.
                // Rebuild their membership from the surviving edges.
                group.emplace_back(id,side);
                break;
            }
        }
    }
    const auto excluded=blocked.size();
    for (const auto& [p,object] : objects) if (incidentAt(p)!=anchors[object]) blocked.insert(p);
    for (const auto& contour : contours) for (const auto& edge : contour.Edges())
        for (auto p : {edge.high,edge.Low()}) if (objects.contains(p) && !onSeam.contains(p)) blocked.insert(p);
    result.blocked.assign(blocked.begin(),blocked.end());
    if (blocked.size()!=excluded) {
        result.moved.clear();
        result.splitFrom.clear();
        result.joined.clear();
        result.perimeter.clear();
    }
    else if (!result.moved.empty()) {
        source=std::move(ground);
        if (water) *water=std::move(owners);
        if (owner) {
            // Keep input IDs stable during propagation and in the audit.
            // Compact only at the unbound transaction boundary.
            for (std::size_t i=0; i<contours.size(); ++i)
                if (contours[i].Edges().empty() && (i>=original.size() || !original[i].Edges().empty()))
                    result.retired.push_back(i);
            for (auto i=result.retired.rbegin(); i!=result.retired.rend(); ++i)
                contours.erase(contours.begin()+*i);
            *owner=std::move(contours);
        }
        else std::move(contours.begin(),contours.end(),original.begin());
    }
    return result;
}
}

CurveFootprints DisplacedArcs(const HeightField& ground,std::span<const Contour> contours,
    std::span<const CurveFootprint> cells,const CurveRegionValues* wet,std::span<const CurveFootprint> faces)
{
    ArcDependencies plan;
    FootprintAvoidance conflicts;
    plan.Collect(ground,contours,cells,{},wet,faces,conflicts,/*restoreWidth=*/false);
    CurveFootprints shifted;
    for (const auto& [sides,points] : plan.attached) {
        if (points.empty()) continue;
        const auto& depth=plan.claims.at(sides);
        std::vector<Point> body;
        for (auto p : points) if (depth.at(p)>0) body.push_back(p);
        if (body.empty()) continue;
        const auto [curve,side]=plan.rims.at(sides).front();
        shifted.push_back({std::move(body),ArcAnchor{curve,side,ArcAnchor::Region}});
    }
    return shifted;
}

FootprintAvoidance AvoidObstacles(HeightField& ground,std::vector<Contour>& contours,
    std::span<const CurveFootprint> cells,const std::vector<bool>& locked,CurveRegionValues* wet,
    std::span<const CurveFootprint> faces,const std::set<std::size_t>& freeMapEnds)
{
    return ArcDependencies{}.Apply(ground,contours,cells,locked,wet,faces,&contours,freeMapEnds);
}

FootprintAvoidance AvoidObstacles(HeightField& ground,std::span<Contour> contours,
    std::span<const CurveFootprint> cells,const std::vector<bool>& locked,CurveRegionValues* wet,
    std::span<const CurveFootprint> faces,const std::set<std::size_t>& freeMapEnds)
{
    return ArcDependencies{}.Apply(ground,contours,cells,locked,wet,faces,nullptr,freeMapEnds);
}

ArcAnchor CrossingArm(std::span<const Contour> rims,std::size_t index,std::size_t edge,Point contact,ArcAnchor::Kind kind)
{
    const auto root=rims[index].Edges().at(edge);
    if (root.high!=contact && root.Low()!=contact) throw std::logic_error("contact is not incident to its crossing");
    return {index,root.high==contact ? BoundaryProfile::RightLayer : BoundaryProfile::LeftLayer,kind,root};
}

std::optional<ArcAnchor> FindArm(std::span<const Contour> rims,RimEdge edge,int side)
{
    // Coincident directed edges form a stack of region transitions.
    // A face supplied by another transition on the very same edge is
    // internal, even if its contour happens to come first in the array.
    std::vector<std::size_t> incident;
    for (std::size_t i=0; i<rims.size(); ++i) {
        const auto& edges=rims[i].Edges();
        if (std::ranges::find(edges,edge)!=edges.end()) incident.push_back(i);
    }
    for (auto i : incident) {
        const auto face=ProfileFor(rims[i]).SurfaceForSide(rims[i],side);
        if (std::ranges::none_of(incident,[&](auto j) {
            return i!=j && face==ProfileFor(rims[j]).SurfaceForSide(rims[j],side^1);
        })) return ArcAnchor{i,side,ArcAnchor::Arm,edge};
    }
    return {};
}

CurveFootprints ReachCrossing(std::span<const Contour> rims,ArcAnchor source,
    std::span<const std::vector<Point>> lines,const RegionContains& inside,const RegionContains& free)
{
    if (std::ranges::all_of(lines,[&](const auto& line){return std::ranges::any_of(line,inside);})) return {};
    std::set<Point> available,starts;
    for (const auto& line : lines) for (auto p : line)
        if (!inside(p) && free(p)) available.insert(p);
    // A region can have several arms. Bind a displacement to the actual
    // edge entering this footprint, even across a cut in the original rim.
    const auto& rim=rims[source.curve];
    const auto region=ProfileFor(rim).SurfaceForSide(rim,source.side);
    std::map<std::pair<Point,Point>,ArcAnchor> entrances;
    for (std::size_t i=0; i<rims.size(); ++i) for (int side : {0,1}) {
        const auto& arc=rims[i];
        if (ProfileFor(arc).SurfaceForSide(arc,side)!=region) continue;
        for (auto e : arc.Edges()) {
            const auto from=side ? e.high : e.Low(), to=side ? e.Low() : e.high;
            if (!available.contains(to) || !inside(from)) continue;
            starts.insert(from);
            entrances.emplace(std::pair{from,to},ArcAnchor{i,side,ArcAnchor::Arm,e});
        }
    }
    CurveFootprints result;
    std::set<Point> joined;
    for (const auto& line : lines) {
        std::set<Point> ends;
        if (std::ranges::any_of(line,[&](Point p){return inside(p) || joined.contains(p);})) continue;
        for (auto p : line) if (available.contains(p)) ends.insert(p);
        if (ends.empty()) continue;
        const auto guide=JoinGuideEnds(starts,ends,[&](RimEdge e) {
            return available.contains(e.End()) &&
                (!starts.contains(e.Start()) || entrances.contains({e.Start(),e.End()}));
        });
        if (guide.empty()) continue;
        const auto& first=guide.front();
        auto& body=ContactArea(result,entrances.at({first.Start(),first.End()}));
        // The contact includes the incident face at its start. Otherwise
        // a simultaneous retreat can erase the root of the new arm.
        if (joined.insert(first.Start()).second) body.push_back(first.Start());
        for (auto e : guide) if (joined.insert(e.End()).second) body.push_back(e.End());
    }
    return result;
}

std::vector<Point>& ContactArea(CurveFootprints& areas,ArcAnchor contact)
{
    const auto it=std::ranges::find(areas,contact,&CurveFootprint::anchor);
    if (it!=areas.end()) return it->body;
    return areas.emplace_back(CurveFootprint{{},contact}).body;
}

void MakeContourRoom(HeightField& ground,std::span<Contour> contours,std::span<const CurveFootprint> footprint,
    const std::vector<bool>& protectedCells,int reach,std::optional<std::size_t> boundContour,CurveRegionValues* wet,
    WalkConnectivity* walking)
{
    // The complete landing belongs to one real incident arm. Each
    // intervening contour bends around that same outline on its own tier.
    std::vector<std::size_t> layers;
    for (std::size_t i=0; i<contours.size(); ++i) if (i!=boundContour) layers.push_back(i);
    std::ranges::stable_sort(layers,{},[&](auto i){return contours[i].low;});
    const auto follow=[&](auto&& order,int side) {
        for (auto id : order) {
            const auto& rim=contours[id];
            const auto& profile=ProfileFor(rim);
            std::vector<Point> obstacles;
            for (const auto& area : footprint) {
                if (!area.anchor || area.anchor->curve>=contours.size())
                    throw std::logic_error("landing without a directed incident");
                const auto& support=contours[area.anchor->curve];
                const auto face=ProfileFor(support).SurfaceForSide(support,area.anchor->side);
                const int relative=profile.heightStep ? int(face.level>rim.low) :
                    profile.SurfaceLayer(rim,face);
                if (relative!=side) continue;
                obstacles.insert(obstacles.end(),area.body.begin(),area.body.end());
                // In a stack, the next boundary supports the whole
                // contact, including the exposed side of its perimeter.
                if (!boundContour || !profile.heightStep) continue;
                const int step=ProfileFor(contours[*boundContour]).heightStep;
                if (!step || (side ? face.level-step<=rim.low : face.level+step>rim.low)) continue;
                for (auto p : area.body) for (auto d : Direction)
                    if (ground.Contains(p+d)) obstacles.push_back(p+d);
            }
            if (!obstacles.empty())
                ContourEditor(ground,contours[id],protectedCells,wet,walking).MakeRoom({obstacles,side},reach);
        }
    };
    follow(layers,BoundaryProfile::RightLayer);
    follow(layers | std::views::reverse,BoundaryProfile::LeftLayer);
}

static bool NearOpenMouth(const Contour& line,Point at,int apron=0)
{
    if (line.closed) return false;
    const auto near=[&](Point origin,Point next) {
        const auto d=at-origin,along=next-origin;
        // The outer row supports the forward approach. Extending that
        // clearance behind a socket can obstruct the neighbouring arm.
        const int extra=d.x*along.x+d.y*along.y>0 ? apron : 0;
        return std::max(std::abs(d.x),std::abs(d.y))<=CliffPortApproach+extra;
    };
    const auto& edges=line.Edges();
    return near(edges.front().Start(),edges.front().End()) || near(edges.back().End(),edges.back().Start());
}

// A returning arm can approach a different station diagonally. Estimate
// its available apron from the two directed faces and the rear projection
// of a rise. Only ordinary local arcs may move. The actual walk graph and
// fixed sockets still arbitrate each proposed exchange.
static void SpaceExposedTurns(HeightField& ground,std::span<Contour> contours,
    const std::vector<bool>& protectedCells,const std::vector<bool>& fixedCells,CurveRegionValues& wet,
    WalkConnectivity& walking,CurveCrossings crossings)
{
    constexpr int left=BoundaryProfile::LeftLayer,right=BoundaryProfile::RightLayer;
    struct Station { std::size_t id,edge; int side; };
    std::map<Point,std::vector<Station>> banks;
    for (std::size_t id=0;id<contours.size();++id) {
        const auto& edges=contours[id].Edges();
        for (std::size_t k=0;k<edges.size();++k) {
            banks[edges[k].high].push_back({id,k,right});
            banks[edges[k].Low()].push_back({id,k,left});
        }
    }
    std::map<std::tuple<std::size_t,int,int>,std::set<Point>> requests;
    std::set<std::pair<std::size_t,Point>> supported;
    for (std::size_t id=0;id<contours.size();++id) {
        const auto& source=contours[id];
        const auto& profile=ProfileFor(source);
        const auto floor=profile.SurfaceForSide(source,left);
        const auto top=profile.SurfaceForSide(source,right);
        const auto& edges=source.Edges();
        for (std::size_t k=0;k<edges.size();++k) {
            const auto e=edges[k];
            const auto out=Direction[e.outward];
            const auto nearby=[&](const Station& t) {
                if (t.id!=id) return false;
                auto gap=std::max(k,t.edge)-std::min(k,t.edge);
                if (source.closed) gap=std::min(gap,edges.size()-gap);
                return gap<=4*CliffPortApproach;
            };
            if (!floor.waterOwner && top.level-floor.level>=CliffOcclusionRise &&
                out.x*BackProbe.x+out.y*BackProbe.y<0) {
                const auto back=e.Low()-BackProbe;
                VisitClearanceVicinity(ground,back,[&](Point p) {
                    const auto it=banks.find(p);
                    if (it==banks.end()) return;
                    const bool close=std::abs(p.x-back.x)+std::abs(p.y-back.y)<=2*FlatApronReach;
                    for (const auto& t:it->second) {
                        if (nearby(t)) continue;
                        const auto& peer=contours[t.id];
                        if (ProfileFor(peer).SurfaceForSide(peer,t.side)!=floor) continue;
                        const auto target=peer.Edges()[t.edge];
                        const auto d=Direction[target.outward];
                        if (t.side==right) {
                            if (!close) continue;
                            requests[{t.id,right,CliffPortApproach}].insert(back);
                        } else if (d.x*out.x+d.y*out.y<=0 &&
                            d.x*(e.high.x-p.x)+d.y*(e.high.y-p.y)>0) {
                            requests[{t.id,left,FlatApronReach}].insert(target.high);
                            // An oblique return can request clearance on
                            // the other side of a narrow crest. Check the
                            // opposite, high-side face before recessing it.
                            const auto& touching=banks.at(target.high);
                            const bool corner=std::ranges::any_of(touching,[&](const Station& s){
                                return s.id==t.id && s.side==right && s.edge!=t.edge;
                            });
                            const bool oblique=back.x!=p.x && back.y!=p.y;
                            bool pinches=false;
                            auto behind=target.high;
                            if (corner && oblique && !close) for (int step=1;step<=FlatApronReach+CliffPortApproach;++step) {
                                behind=behind-d;
                                const auto across=banks.find(behind);
                                if (across==banks.end()) continue;
                                pinches=std::ranges::any_of(across->second,[&](const Station& s){
                                    return s.id==t.id && s.side==right &&
                                        peer.Edges()[s.edge].outward==(target.outward^2);
                                });
                                if (pinches) break;
                            }
                            if (!pinches) supported.emplace(t.id,target.high);
                        }
                    }
                },CliffPortApproach);
            }
            if (top.waterOwner) continue;
            // A returning upper shelf can narrow to a single cell at
            // a diagonal step. Check the whole inner half of the unit
            // diamond, including coincident and staggered stations.
            const Point tangent{-out.y,out.x};
            for (auto p : {e.high-out,e.high,e.high+tangent,e.high-tangent}) {
                const auto it=banks.find(p);
                if (it==banks.end()) continue;
                for (const auto& t:it->second) {
                    if (t.side!=right || nearby(t)) continue;
                    const auto& peer=contours[t.id];
                    if (peer.Edges()[t.edge].outward!=(e.outward^2) ||
                        ProfileFor(peer).SurfaceForSide(peer,right)!=top) continue;
                    requests[{id,right,FlatApronReach}].insert(e.Low());
                }
            }
        }
    }
    // A ramp's approach keeps other arcs out. On its own returning
    // arm the upper socket room can accept more of the shelf. Never
    // release an actual frame, landing, seam or shared reservation.
    std::map<Point,std::size_t> lips;
    for (const auto& [key,space] : ground.fixtures.Items()) if (key.kind==FixtureId::Ramp) {
        const auto port=space.ports.find({CurveId::Boundary,0});
        if (port==space.ports.end()) continue;
        for (auto p : space.apron) {
            if (!ground.Contains(p) || fixedCells[ground.Index(p)]) continue;
            auto [it,fresh]=lips.emplace(p,port->second.curve.index);
            if (!fresh || space.body.contains(p) || space.faces.contains(p) || space.landings.contains(p) ||
                !space.room.upper.contains(p)) it->second=contours.size();
        }
    }
    for (const auto& [key,contacts]:requests) {
        const auto [id,side,reach]=key;
        auto& mover=contours[id];
        const auto displaced=ProfileFor(mover).SurfaceForSide(mover,side^1);
        std::set<Point> requested;
        for (const auto at:contacts) {
            // Carry the full approach around a continuous facing bank.
            // An isolated diagonal at the outer edge of that approach
            // has no overlapping apron. Recessing that tip can pinch
            // the playable shelf on its other side.
            if (side==left && !supported.contains({id,at}) &&
                std::ranges::none_of(Direction,[&](Point d){return contacts.contains(at+d);})) continue;
            VisitClearanceVicinity(ground,at,[&](Point p) {
                // Keep the outer apron too. A displaced return can otherwise
                // take the last row of the fan from the opposite direction.
                if (!NearOpenMouth(mover,p,FlatApronReach) &&
                    displaced==BoundarySurfaceCell{ground.Level(p),wet.empty() ? 0 : wet[ground.Index(p)]})
                    requested.insert(p);
            },reach);
        }
        std::vector<bool> local;
        if (side==right && !requested.empty()) for (auto p : requested) {
            if (const auto it=lips.find(p); it!=lips.end() && it->second==id) {
                if (local.empty()) local=protectedCells;
                local[ground.Index(p)]=false;
            }
        }
        while (!requested.empty()) {
            const auto patch=TakeFootprintComponent(requested);
            ContourSweep exact;
            ContourEditor(ground,mover,local.empty() ? protectedCells : local,&wet,&walking,crossings)
                .MakeRoom({patch,side},CliffPortApproach,&exact);
        }
    }
}

void SpaceFacingCurves(HeightField& ground,std::span<Contour> contours,const std::vector<bool>& fixedCells,
    CurveRegionValues& wet,std::span<const CurveWave> styles,WalkConnectivity* walking,CurveCrossings crossings)
{
    constexpr int left=BoundaryProfile::LeftLayer, right=BoundaryProfile::RightLayer;
    auto protectedCells=fixedCells;
    ground.ProtectFootprints(FixtureId::Ramp,protectedCells);
    struct Contact { RimEdge before,after; };
    using Corridor=std::tuple<std::size_t,std::size_t,int,int,int,int,int,int>;
    struct Face { std::size_t owner; int station; };
    std::map<RimEdge,Face> faces;
    std::map<Corridor,std::vector<Contact>> corridors;
    for (std::size_t id=0; id<contours.size(); ++id) {
        const auto& edges=contours[id].Edges();
        for (int k=0;k<int(edges.size());++k) faces.emplace(edges[k],Face{id,k});
    }
    // A widening on one side of a folded rim can spend the same room
    // as a widening on the other side. Keep a central row and its two
    // native aprons on long returns. Short elbows still move as a unit.
    // Only these optional shape exchanges use the reservation.
    constexpr int core=2*FlatApronReach+1;
    for (const auto& [edge,face] : faces) for (bool upper : {false,true}) {
        const auto step=Direction[upper ? edge.outward^2 : edge.outward];
        if (step.x<0 || step.y<0) continue;
        const auto first=upper ? edge.high : edge.Low();
        auto at=first;
        for (int width=1;width<=core+2*CliffPortApproach;++width,at=at+step) {
            const auto peer=faces.find({upper ? at : at+step,edge.outward^2});
            if (peer==faces.end()) continue;
            if (peer->second.owner!=face.owner) break;
            const auto& rim=contours[face.owner];
            int gap=std::abs(face.station-peer->second.station);
            if (rim.closed) gap=std::min(gap,int(rim.Edges().size())-gap);
            if (gap>2*(width+CliffPortApproach)) {
                const int spare=std::max(0,(width-core)/2);
                auto p=first+Point{step.x*spare,step.y*spare};
                for (int i=spare;i<width-spare;++i,p=p+step)
                    if (ground.Contains(p)) protectedCells[ground.Index(p)]=true;
            }
            break;
        }
    }
    // A free strip must not be widened through the approach of
    // another arm. Keep the socket fan of a nearby open end intact.
    const auto nearMouth=[](const Contour& line,Point p){return NearOpenMouth(line,p);};
    for (const auto& [edge,face] : faces) {
        const auto owner=face.owner;
        const auto normal=Direction[edge.outward];
        const auto& first=contours[owner];
        const auto& firstProfile=ProfileFor(first);
        const int line=edge.high.x*normal.x+edge.high.y*normal.y;
        const auto addContact=[&](RimEdge peer,int side,int otherSide,int kind=0,int probe=0) {
            const auto target=faces.find(peer);
            if (target==faces.end()) return;
            const auto [other,station]=target->second;
            if (other==owner && side!=right && kind!=2) return;
            if (side==otherSide && std::pair{other,peer}<std::pair{owner,edge}) return;
            if (other==owner && kind==2) {
                // Both faces of a local bend can fit in a single wave
                // together with its native approach. Widening it as an
                // independent channel would erase the bend. Distant
                // return arms still need room for both banks.
                int apart=std::abs(face.station-station);
                if (first.closed) apart=std::min(apart,int(first.Edges().size())-apart);
                const int reach=probe-1+CliffPortApproach;
                const auto& style=styles[owner];
                const int allowance=firstProfile.curve.StyleOffset(std::min(style.At(edge.high),style.At(peer.high)));
                if (apart<=2*reach && allowance>=std::max(reach,2*CliffPortApproach)) return;
            }
            const auto& second=contours[other];
            const auto& secondProfile=ProfileFor(second);
            // The shared strip belongs to the same surface even
            // when the two boundaries describe different transitions.
            if (firstProfile.SurfaceForSide(first,side)!=secondProfile.SurfaceForSide(second,otherSide)) return;
            corridors[{owner,other,edge.outward,line,side,otherSide,kind,probe}].push_back({edge,peer});
        };
        // Two opposite sockets sharing their own station cannot both
        // be occupied, even on the returning arm of a single curve.
        addContact({edge.high,edge.outward^2},right,right);
        addContact({edge.high+normal+normal,edge.outward^2},left,left);
        addContact({edge.high+normal,edge.outward},left,right);
        // Two parallel faces on the same level strip two cells apart
        // still leave too little room for both native frames. Probe the
        // far face of that strip and widen it to full approach clearance.
        addContact({edge.high+normal+normal,edge.outward},left,right,1);
        // Facing low-side strips of two to five rows (lattice separation
        // two to five, so peer.high is three to six normal steps from
        // edge.high) still overlap both banks' native shore bands. Unlike
        // single-cell shared strips, both facing banks may belong to the
        // same returning hairpin of one curve.
        for (int probe=3; probe<=6; ++probe) {
            auto targetHigh=edge.high;
            for (int step=0; step<probe; ++step) targetHigh=targetHigh+normal;
            addContact({targetHigh,edge.outward^2},left,left,2,probe);
        }
    }
    for (auto& [key,contacts] : corridors) {
        const auto [firstOwner,secondOwner,outward,line,firstSide,secondSide,kind,probe]=key;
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
            if (kind!=1 && std::ranges::any_of(section,[&](const Contact& contact) {
                return nearMouth(contours[firstOwner],contact.before.high)
                    || nearMouth(contours[secondOwner],contact.after.high);
            })) continue;
            if (kind==2) {
                // Widen the low-side channel from either bank until the two
                // native frame bands have room, or neither bank can move.
                const auto normal=Direction[outward];
                const auto project=[&](const RimEdge& e) { return e.Start().x*normal.x+e.Start().y*normal.y; };
                const auto findEdge=[](const Contour& rim,Point near,int expectedOutward) -> const RimEdge* {
                    const RimEdge* best=nullptr;
                    int bestD=std::numeric_limits<int>::max();
                    for (const auto& e : rim.Edges()) {
                        if (e.outward!=expectedOutward) continue;
                        const int d=std::abs(e.high.x-near.x)+std::abs(e.high.y-near.y);
                        if (d<bestD) { bestD=d; best=&e; }
                    }
                    return bestD<=CliffPortApproach ? best : nullptr;
                };
                auto measureWidth=[&]() {
                    int minimum=std::numeric_limits<int>::max();
                    for (const auto& contact : section) {
                        const auto* fe=findEdge(contours[firstOwner],contact.before.high,outward);
                        const auto* se=findEdge(contours[secondOwner],contact.after.high,outward^2);
                        if (!fe || !se) return 0;
                        minimum=std::min(minimum,project(*se)-project(*fe));
                    }
                    return minimum;
                };
                for (int round=0; round<2*CliffPortApproach; ++round) {
                    const int before=measureWidth();
                    if (before>=2*CliffPortApproach) break;
                    bool moved=false;
                    for (bool moveLater : {true,false}) {
                        auto& contour=contours[moveLater ? secondOwner : firstOwner];
                        const int expectedOutward=moveLater ? outward^2 : outward;
                        const auto& anchorRim=contours[moveLater ? firstOwner : secondOwner];
                        const int anchorOutward=moveLater ? outward : outward^2;
                        std::vector<Point> requested;
                        bool ready=true;
                        for (const auto& contact : section) {
                            const auto* me=findEdge(contour,moveLater ? contact.after.high : contact.before.high,expectedOutward);
                            const auto* fe=findEdge(anchorRim,moveLater ? contact.before.high : contact.after.high,anchorOutward);
                            if (!me || !fe || nearMouth(contour,me->high)) { ready=false; break; }
                            const auto at=me->high;
                            if (!ground.Contains(at) || protectedCells[ground.Index(at)]) { ready=false; break; }
                            requested.push_back(at);
                        }
                        if (!ready) continue;
                        if (ContourEditor(ground,contour,protectedCells,&wet,walking,crossings).MakeRoom({requested,left},CliffPortApproach))
                            moved=true;
                    }
                    if (!moved) break;
                    const int after=measureWidth();
                    if (after>=2*CliffPortApproach || after<=before) break;
                }
                continue;
            }
            for (bool moveLater : {true,false}) {
                if (kind==1) {
                    // Only the curve that moves must keep its own socket fan clear.
                    const auto& mover=contours[moveLater ? secondOwner : firstOwner];
                    if (std::ranges::any_of(section,[&](const Contact& contact) {
                            return nearMouth(mover,moveLater ? contact.after.high : contact.before.high);
                        })) continue;
                }
                auto& contour=contours[moveLater ? secondOwner : firstOwner];
                const int side=moveLater ? secondSide : firstSide;
                if (kind==1) {
                    // One MakeRoom exchange only claims the adjoining rank of the
                    // facing floor. Repeat on the moved positions until the shared
                    // strip holds full approach clearance or cannot move further.
                    const auto& fixedRim=contours[moveLater ? firstOwner : secondOwner];
                    const auto normal=Direction[outward];
                    bool movedAny=false;
                    for (int iter=0; iter<4; ++iter) {
                        std::vector<Point> requested,highs,fixedHighs;
                        bool ready=true;
                        const auto nearest=[](const std::vector<RimEdge>& edges,Point p) {
                            const RimEdge* best=nullptr;
                            int bestD=std::numeric_limits<int>::max();
                            for (const auto& e : edges) {
                                const int d=std::abs(e.high.x-p.x)+std::abs(e.high.y-p.y);
                                if (d<bestD) { bestD=d; best=&e; }
                            }
                            return best;
                        };
                        for (const auto& contact : section) {
                            const auto* me=nearest(contour.Edges(),moveLater ? contact.after.high : contact.before.high);
                            const auto* fe=nearest(fixedRim.Edges(),moveLater ? contact.before.high : contact.after.high);
                            if (!me || !fe) { ready=false; break; }
                            const auto moved=side==left ? me->high : me->Low();
                            if (!ground.Contains(moved) || protectedCells[ground.Index(moved)]) { ready=false; break; }
                            requested.push_back(moved);
                            highs.push_back(me->high);
                            fixedHighs.push_back(fe->high);
                        }
                        if (!ready || requested.size()!=section.size()) break;
                        bool wide=true;
                        for (std::size_t k=0;k<highs.size();++k) {
                            const int gap=std::abs((fixedHighs[k].x-highs[k].x)*normal.x+(fixedHighs[k].y-highs[k].y)*normal.y);
                            if (gap<CliffPortApproach+1) { wide=false; break; }
                        }
                        if (wide) break;
                        if (!ContourEditor(ground,contour,protectedCells,&wet,walking,crossings).MakeRoom({requested,side},CliffPortApproach)) break;
                        movedAny=true;
                    }
                    if (movedAny) break;
                    continue;
                }
                std::vector<Point> requested;
                for (const auto& contact : section) {
                    const auto [before,after]=contact;
                    if (std::ranges::find(contours[firstOwner].Edges(),before)==contours[firstOwner].Edges().end()
                        || std::ranges::find(contours[secondOwner].Edges(),after)==contours[secondOwner].Edges().end()) break;
                    const auto edge=moveLater ? after : before;
                    const auto moved=side==left ? edge.high : edge.Low();
                    if (!ground.Contains(moved) || protectedCells[ground.Index(moved)]) break;
                    requested.push_back(moved);
                }
                if (requested.size()!=section.size()) continue;
                if (ContourEditor(ground,contour,protectedCells,&wet,walking,crossings).MakeRoom({requested,side},CliffPortApproach)) break;
            }
        }
    }
    if (walking) SpaceExposedTurns(ground,contours,protectedCells,fixedCells,wet,*walking,crossings);
}


}
