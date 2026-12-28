#include "RampGeometry.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <numbers>
#include <ranges>
#include <set>

namespace NewGenerator
{
namespace
{
constexpr int Corners[][4]{
    {0,0,0,0},{0,1,1,0},{0,0,1,1},{1,0,0,1},{1,1,0,0},
    {0,0,1,0},{0,0,0,1},{1,0,0,0},{0,1,0,0},{0,1,1,1},
    {1,0,1,1},{1,1,0,1},{1,1,1,0},{0,1,2,1},{1,0,1,2},
    {2,1,0,1},{1,2,1,0},{0,1,0,1},{1,0,1,0}
};
constexpr Point Vertex[]{{0,0},{1,0},{1,1},{0,1}};
constexpr int EdgeVertices[][2]{{0,1},{1,2},{3,2},{0,3}};

int Dot(Point a,Point b) { return a.x*b.x+a.y*b.y; }

int Pattern(const std::array<int,4>& heights,int minimum)
{
    for (int slope=0; slope<static_cast<int>(std::size(Corners)); ++slope) {
        bool same=true;
        for (int k=0; k<4; ++k) same=same && heights[k]-minimum==Corners[slope][k];
        if (same) return slope;
    }
    return -1;
}

using Frames=std::map<Point,RampFrame>;

struct Segment { double x,y,dx,dy,length,station; };

std::vector<Segment> Course(const std::vector<Point>& guide)
{
    using Position=std::pair<double,double>;
    std::vector<Position> path{{guide.front().x,guide.front().y}};
    for (std::size_t i=1; i+1<guide.size(); ++i) {
        const auto at=guide[i];
        for (const auto peer : {guide[i-1],guide[i+1]}) {
            const auto delta=peer-at;
            const double length=std::hypot(delta.x,delta.y);
            if (length==0) return {};
            const double fraction=std::min(.36,1.35/length);
            path.emplace_back(at.x+delta.x*fraction,at.y+delta.y*fraction);
        }
    }
    path.emplace_back(guide.back().x,guide.back().y);
    std::vector<Segment> segments;
    double station=0.;
    for (std::size_t i=1; i<path.size(); ++i) {
        const auto [x,y]=path[i-1];
        const auto [endX,endY]=path[i];
        const double dx=endX-x,dy=endY-y;
        const double length=dx*dx+dy*dy;
        if (length<=.0001) continue;
        segments.push_back({x,y,dx,dy,length,station});
        station+=std::sqrt(length);
    }
    return segments;
}

struct Sample { double distance,parameter; std::size_t segment; bool high; };

Sample Nearest(const std::vector<Segment>& segments,double x,double y)
{
    Sample best{std::numeric_limits<double>::max(),0,0,false};
    for (std::size_t i=0; i<segments.size(); ++i) {
        const auto& part=segments[i];
        const double dx=x-part.x,dy=y-part.y;
        const double parameter=(dx*part.dx+dy*part.dy)/part.length;
        const double t=std::clamp(parameter,0.,1.);
        const double a=dx-t*part.dx,b=dy-t*part.dy;
        if (a*a+b*b<best.distance) best={a*a+b*b,parameter,i,part.dx*dy-part.dy*dx>=0};
    }
    return best;
}

double AlongCourse(const std::vector<Segment>& course,const Sample& sample)
{
    const auto& part=course[sample.segment];
    return part.station+std::clamp(sample.parameter,0.,1.)*std::sqrt(part.length);
}

std::array<int,4> GradeThresholds(RampGrade grade,double station,double weight)
{
    // Sample each level independently, then interpolate along the ramp width.
    constexpr double spacing=3.;
    const double position=station/spacing;
    const int knot=static_cast<int>(position);
    const auto gap=[&](int level) {
        const auto first=CoordinateHash(knot,level,grade.seed)&3u;
        const auto next=CoordinateHash(knot+1,level,grade.seed)&3u;
        return static_cast<int>(std::lround(std::lerp(first,next,position-knot)*grade.strength*weight));
    };
    const int middle=gap(2);
    return {-2-gap(1)-middle,-1-middle,0,1+gap(3)};
}

int GradeLevel(const std::array<int,4>& thresholds,double signedDistance)
{
    return static_cast<int>(std::ranges::count_if(thresholds,[&](int level) { return signedDistance+1e-8>=level; }));
}

void ConstrainGrade(int width,int height,std::vector<int>& levels,std::vector<int>& floors)
{
    // Preserve the fixed vertex profiles and keep neighboring vertices within one height level.
    const auto relax=[&](std::vector<int>& field,bool extendFloors) {
        const auto update=[&](std::size_t at,std::size_t other) {
            if (extendFloors) field[at]=std::max(field[at],field[other]-1);
            else field[at]=std::min(field[at],field[other]+1);
        };
        for (int y=0; y<height; ++y) for (int x=0; x<width; ++x) {
            const auto at=static_cast<std::size_t>(y)*width+x;
            if (x>0) update(at,at-1);
            if (y>0) update(at,at-width);
        }
        for (int y=height-1; y>=0; --y) for (int x=width-1; x>=0; --x) {
            const auto at=static_cast<std::size_t>(y)*width+x;
            if (x<width-1) update(at,at+1);
            if (y<height-1) update(at,at+width);
        }
    };
    relax(floors,true);
    for (std::size_t i=0; i<levels.size(); ++i) levels[i]=std::max(levels[i],floors[i]);
    relax(levels,false);
}

bool InsertWing(const RampWing& wing,CliffPort port,Frames& frames,std::map<Point,int>& fixed)
{
    const auto inward=Direction[port.facing^2];
    for (auto frame : wing.frames) {
        frame.offset=frame.offset+port.cell;
        if (!frames.emplace(frame.offset,frame).second) return false;
        if (frame.terrain==15 || frame.slope==0 || frame.slope>=std::size(Corners)
            || Dot(frame.offset-port.cell-wing.center,inward)!=0) continue;
        for (const auto k : EdgeVertices[port.facing^2]) {
            const auto corner=frame.offset+Vertex[k];
            const int level=frame.elevation+Corners[frame.slope][k];
            const auto [it,inserted]=fixed.emplace(corner,level);
            if (!inserted && it->second!=level) return false;
        }
    }
    return true;
}

bool AddCourse(const CliffRules& rules,const std::vector<Segment>& course,const std::vector<Point>& guide,
    const std::map<Point,int>& fixed,Frames& frames,std::span<const Point> landings,RampGrade grade)
{
    int left=guide.front().x,top=guide.front().y;
    int right=left,bottom=top;
    const auto extend=[&](Point cell) {
        left=std::min(left,cell.x); right=std::max(right,cell.x);
        top=std::min(top,cell.y); bottom=std::max(bottom,cell.y);
    };
    for (const auto cell : guide) extend(cell);
    for (const auto& [cell,height] : fixed) extend(cell);
    const int gap=grade.MaximumGap();
    const int margin=4+2*gap;
    left-=margin; top-=margin; right+=margin+1; bottom+=margin+1;
    const int width=right-left+1,height=bottom-top+1;
    const auto index=[&](Point cell) { return static_cast<std::size_t>(cell.x-left)+(cell.y-top)*width; };
    std::vector<int> levels(static_cast<std::size_t>(width)*height), floors(levels.size());
    std::vector<double> anchors{0.,course.back().station+std::sqrt(course.back().length)};
    if (gap) for (const auto at : landings) anchors.push_back(AlongCourse(course,Nearest(course,at.x,at.y)));
    for (int y=top; y<=bottom; ++y) for (int x=left; x<=right; ++x) {
        const Point cell{x,y};
        const auto locked=fixed.find(cell);
        if (locked!=fixed.end()) {
            levels[index(cell)]=floors[index(cell)]=locked->second;
        } else {
            const auto sample=Nearest(course,x-.5,y-.5);
            const double distance=std::sqrt(sample.distance);
            const double signedDistance=sample.high ? distance : -distance;
            if (!gap) {
                levels[index(cell)]=std::clamp(static_cast<int>(std::floor(3.+signedDistance+1e-8)),0,4);
                continue;
            }
            const double station=AlongCourse(course,sample);
            double weight=1.;
            for (const double anchor : anchors) weight=std::min(weight,std::max(0.,std::abs(station-anchor)-1.)/2.);
            levels[index(cell)]=GradeLevel(GradeThresholds(grade,station,weight),signedDistance);
        }
    }
    ConstrainGrade(width,height,levels,floors);
    for (const auto& [cell,z] : fixed) if (levels[index(cell)]!=z) return false;
    for (int y=top; y<bottom; ++y) for (int x=left; x<right; ++x) {
        const Point cell{x,y};
        if (frames.contains(cell)) continue;
        const auto sample=Nearest(course,x,y);
        if (sample.distance>margin*margin || (!sample.segment && sample.parameter<=0)
            || (sample.segment+1==course.size() && sample.parameter>=1)) continue;
        std::array<int,4> heights;
        for (int k=0; k<4; ++k) heights[k]=levels[index(cell+Vertex[k])];
        const int base=*std::ranges::min_element(heights);
        const int slope=Pattern(heights,base);
        if (slope<0) return false;
        if (slope || (base>0 && base<4)) frames.emplace(cell,RampFrame{cell,rules.TreadTile(slope),0,
            static_cast<std::uint8_t>(base),static_cast<std::uint8_t>(slope)});
    }
    return true;
}

bool CrossesMiddle(std::pair<int,int> edge)
{
    return (edge.first<=2)!=(edge.second<=2);
}

std::optional<int> MeasuredTurn(const Frames& frames,Point first,Point last,CliffPort inlet,CliffPort outlet,
    std::vector<Point>* treadLine)
{
    std::set<Point> visited{first};
    if (treadLine) treadLine->push_back(first);
    int direction=inlet.facing^2, turn=0;
    for (auto at=first; at!=last;) {
        const auto& current=frames.at(at);
        const auto edge=RampEdge(current.elevation,current.slope,direction);
        at=at+Direction[direction];
        if (!CrossesMiddle(edge) || !visited.insert(at).second) return {};
        const auto other=frames.find(at);
        if (other==frames.end() || RampEdge(other->second.elevation,other->second.slope,direction^2)!=edge) return {};
        if (treadLine) treadLine->push_back(at);
        if (at==last) return direction==outlet.facing ? std::optional{turn} : std::nullopt;
        if (other->second.wing) return {};
        int exit=-1;
        for (int side=0; side<4; ++side) {
            if (side==(direction^2) || !CrossesMiddle(RampEdge(other->second.elevation,other->second.slope,side))) continue;
            if (exit>=0) return {};
            exit=side;
        }
        if (exit<0) return {};
        const int change=(exit-direction+4)%4;
        turn+=change==3 ? -1 : change;
        direction=exit;
    }
    return {};
}
}

std::pair<int,int> RampEdge(int level,int slope,int direction)
{
    const auto& k=EdgeVertices[direction];
    return {level+Corners[slope][k[0]],level+Corners[slope][k[1]]};
}

std::array<int,4> TreadCorners(int level,int slope)
{
    const auto& c=Corners[slope];
    return {level+c[0],level+c[1],level+c[2],level+c[3]};
}

int TreadPattern(const std::array<int,4>& heights,int base)
{
    return Pattern(heights,base);
}

// Only retained neighbors can fix a single lost ordinary tread.
// All four corners must be determined, and shared corners must agree.
std::optional<RampFrame> MissingTread(const CliffRules& rules,Point p,
    const std::function<std::optional<std::pair<int,int>>(Point)>& neighbor)
{
    std::array<int,4> corners{-1,-1,-1,-1};
    int sloping=0;
    for (int d=0;d<4;++d) {
        const auto part=neighbor(p+Direction[d]);
        if (!part) continue;
        const auto [z,slope]=*part;
        if (slope<0 || slope>=std::size(Corners)) return {};
        sloping+=slope!=0;
        const auto [a,b]=RampEdge(z,slope,d^2);
        for (int k : {0,1}) {
            auto& height=corners[EdgeVertices[d][k]];
            if (height>=0 && height!=(k ? b : a)) return {};
            height=k ? b : a;
        }
    }
    const auto base=std::ranges::min(corners);
    if (sloping<2 || base<0 || std::ranges::max(corners)>14) return {};
    const auto slope=Pattern(corners,base);
    if (slope<=0) return {};
    return RampFrame{p,rules.TreadTile(slope),0,static_cast<std::uint8_t>(base),
        static_cast<std::uint8_t>(slope)};
}

bool TraceRampTread(const CliffRules& rules,RampShape& shape)
{
    Frames frames;
    for (const auto& frame : shape.frames) frames.emplace(frame.offset,frame);
    const auto& [inlet,outlet]=shape.ports;
    const auto first=inlet.cell+rules.Wing(inlet).center;
    const auto last=outlet.cell+rules.Wing(outlet).center;
    if (!frames.contains(first) || !frames.contains(last)) return false;
    shape.treadLine.clear();
    const auto turn=MeasuredTurn(frames,first,last,inlet,outlet,&shape.treadLine);
    return turn && *turn*90==shape.turn;
}

std::optional<RampShape> RimRamp(const CliffRules& rules,std::span<const RimEdge> rim,
    std::array<CliffPort,2> ports,bool circuit,std::vector<int>& stations)
{
    // Assign each shared corner once. Along a stair-stepped diagonal,
    // an exposed high corner sits one rise below an inside corner. This
    // gives a planar diagonal (two rises across opposite corners) rather
    // than a strip of alternating single-corner bumps. Only the native
    // footprint is sampled, never the map surface.
    constexpr int wing=3;
    const int size=int(rim.size());
    if (size<2*wing+1 || (circuit && Across(ports[1])!=ports[0])) return {};
    Frames frames;
    std::map<Point,int> fixed;
    if (!circuit) for (const auto& port:ports)
        if (!InsertWing(rules.Wing(port),port,frames,fixed)) return {};
    struct Corner {
        int squared=INT_MAX,normal=0,low=0,high=4;
    };
    std::map<Point,Corner> vertices;
    const auto level=[&](int i) {
        if (!circuit && (i==0 || i==size)) return 2;
        return (rim[(i+size-1)%size].outward+1)%4==rim[i%size].outward ? 1 : 2;
    };
    std::map<Point,std::pair<int,int>> cells;
    for (int i=0;i<size;++i) {
        const auto& e=rim[i];
        const auto outward=Direction[e.outward];
        for (int side=0;side<2;++side) {
            const auto p=side ? e.End() : e.Start();
            const int z=level(i+side);
            for (int x=-RimTreadDepth;x<=RimTreadDepth;++x) for (int y=-RimTreadDepth;y<=RimTreadDepth;++y) {
                const Point v{x,y};
                const int d=x*x+y*y,normal=Dot(v,outward);
                auto& sample=vertices[p+v];
                if (d<sample.squared || (d==sample.squared && std::abs(normal)>std::abs(sample.normal))) {
                    sample.squared=d;
                    sample.normal=normal;
                }
                // Adjacent native vertices can differ by at most one.
                const int steps=std::abs(x)+std::abs(y);
                sample.low=std::max(sample.low,z-steps);
                sample.high=std::min(sample.high,z+steps);
                if (x==RimTreadDepth || y==RimTreadDepth) continue;
                // The nearest station separates the free tread from the
                // two fixed end pieces, including on a winding course.
                const auto delta=p+v-e.high;
                const auto twice=delta+delta-outward;
                const int distance=Dot(twice,twice);
                auto [at,fresh]=cells.try_emplace(p+v,distance,i);
                if (!fresh && at->second.first>distance) at->second={distance,i};
            }
        }
    }
    const auto height=[&](Point vertex) {
        if (auto it=fixed.find(vertex);it!=fixed.end()) return it->second;
        const auto& corner=vertices.at(vertex);
        return corner.normal>0 ? corner.low : corner.high;
    };
    for (const auto& [at,seat]:cells) {
        if (!circuit && (seat.second<wing || seat.second>=size-wing)) continue;
        std::array<int,4> heights;
        for (int k=0;k<4;++k) heights[k]=height(at+Vertex[k]);
        const int z=*std::ranges::min_element(heights);
        const int slope=Pattern(heights,z);
        if (slope<0) return {};
        if (!slope && (z==0 || z==4)) continue;
        if (!frames.emplace(at,RampFrame{at,rules.TreadTile(slope),0,
            static_cast<std::uint8_t>(z),static_cast<std::uint8_t>(slope)}).second) return {};
    }
    RampShape shape;
    shape.ports=ports;
    shape.course=circuit ? RampShape::Course::Circuit : RampShape::Course::Arc;
    shape.lanes=circuit ? size : size-2*wing;
    if (!circuit) {
        const auto [a,b]=ports;
        const auto turn=MeasuredTurn(frames,a.cell+rules.Wing(a).center,b.cell+rules.Wing(b).center,
            a,b,&shape.treadLine);
        if (!turn) return {};
        shape.turn=90 * *turn;
    }
    for (const auto& [at,frame]:frames) {
        shape.frames.push_back(frame);
        if (frame.wing) {
            const auto d=at-ports.front().cell,e=at-ports.back().cell;
            stations.push_back(Dot(d,d)<=Dot(e,e) ? 0 : size-1);
        } else stations.push_back(cells.at(at).second);
    }
    return shape;
}

int RampGrade::MaximumGap() const { return static_cast<int>(std::lround(3.*strength)); }

std::optional<RampShape> GuidedRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    const std::vector<Point>& guide,int quarters,double variation,std::span<const Point> fixedLandings,RampGrade grade)
{
    if (guide.size()<2) return {};
    std::vector<Point> path{guide.front()};
    int wave=0;
    for (std::size_t i=1; i<guide.size(); ++i) {
        const auto from=guide[i-1], to=guide[i];
        const auto delta=to-from;
        const int length=std::max(std::abs(delta.x),std::abs(delta.y));
        if (variation && length>=9 && (!delta.x || !delta.y)) {
            const Point normal{-delta.y/length,delta.x/length};
            for (const int station : {1,2,3}) {
                const int shift=static_cast<int>(std::lround(variation*(station==2 ? 1. : .65)));
                wave=std::max(wave,std::abs(shift));
                if (shift) path.push_back(from+Point{delta.x*station/4+normal.x*shift,
                    delta.y*station/4+normal.y*shift});
            }
        }
        path.push_back(to);
    }
    const auto course=Course(path);
    if (course.empty()) return {};
    Frames frames;
    std::map<Point,int> fixed;
    const auto& start=rules.Wing(inlet);
    const auto& finish=rules.Wing(outlet);
    if (!InsertWing(start,inlet,frames,fixed) || !InsertWing(finish,outlet,frames,fixed)
        || !AddCourse(rules,course,path,fixed,frames,fixedLandings,grade)) return {};
    RampShape shape;
    const auto turn=MeasuredTurn(frames,inlet.cell+start.center,outlet.cell+finish.center,inlet,outlet,
        variation || grade.MaximumGap() ? &shape.treadLine : nullptr);
    if (!turn || *turn!=quarters) return {};
    shape.ports={inlet,outlet};
    shape.turn=90 * *turn;
    shape.wave=wave;
    for (const auto& [at,frame] : frames) shape.frames.push_back(frame);
    return shape;
}

std::optional<RampShape> ParallelRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    double variation,std::span<const Point> fixedLandings,RampGrade grade,std::span<const int> stations)
{
    if (outlet.facing!=(inlet.facing^2) || outlet.side!=inlet.side) return {};
    const auto tangent=Direction[outlet.facing], outward=Direction[CliffOutward(inlet)];
    const auto span=outlet.cell-inlet.cell;
    const int lanes=Dot(span,tangent)-5, shift=Dot(span,outward);
    if (lanes<1 || std::abs(shift)>lanes) return {};
    const auto local=[&](int along,int down) {
        return inlet.cell+Point{along*tangent.x+down*outward.x,along*tangent.y+down*outward.y};
    };
    const auto& start=rules.Wing(inlet);
    const auto& finish=rules.Wing(outlet);
    Frames frames;
    std::map<Point,int> fixed;
    if (!InsertWing(start,inlet,frames,fixed) || !InsertWing(finish,outlet,frames,fixed)) return {};

    std::vector<int> offsets(static_cast<std::size_t>(lanes)+1);
    std::set<int> fixedStations{0,lanes};
    for (const auto landing : fixedLandings) {
        const int lane=Dot(landing-inlet.cell,tangent)-3;
        if (lane>=0 && lane<lanes) {
            fixedStations.insert(lane);
            fixedStations.insert(lane+1);
        }
    }
    // A stagger of s consumes |s| lateral changes, leaving lanes-|s|
    // level intervals. Spread those changes around one crossing section
    // before choosing landings. Spreading them over the whole tread can
    // split every usable pair even though both wings have enough room.
    const int spanWidth=grade.crossingWidth;
    const int free=lanes-spanWidth;
    const bool gather=spanWidth>1 && free>=std::abs(shift) && lanes<=spanWidth*std::abs(shift);
    const auto stationAt=[&](int lane) {
        if (!gather) return shift*lane/lanes;
        const int progress=lane-std::clamp(lane-free/2,0,spanWidth);
        return int(std::lround(double(shift)*progress/free));
    };
    int first=0;
    for (const auto last : fixedStations | std::views::drop(1)) {
        const int end=stationAt(last);
        for (int lane=first+1; lane<=last; ++lane) {
            const double fraction=static_cast<double>(lane-first)/(last-first);
            const int station=stationAt(lane)+static_cast<int>(std::lround(variation*std::sin(std::numbers::pi*fraction)));
            const int remaining=last-lane, before=offsets[lane-1];
            offsets[lane]=std::clamp(station,std::max(before-1,end-remaining),std::min(before+1,end+remaining));
        }
        first=last;
    }
    if (!stations.empty()) {
        if (stations.size()!=offsets.size() || stations.front()!=0 || stations.back()!=shift) return {};
        for (int i=1;i<=lanes;++i) if (std::abs(stations[i]-stations[i-1])>1) return {};
        std::ranges::copy(stations,offsets.begin());
    }
    const auto [startOffset,endOffset]=std::ranges::minmax(offsets);
    const int uMin=std::min(0,tangent.x)+std::min(0,tangent.y);
    const int vMin=std::min(0,outward.x)+std::min(0,outward.y);
    const int gap=grade.MaximumGap();
    const int highEdge=startOffset-2-gap, lowEdge=endOffset+3+2*gap;
    const int width=lanes+1, depth=lowEdge-highEdge+2;
    const auto index=[&](int lane,int down) { return static_cast<std::size_t>(down-highEdge)*width+lane; };
    std::vector<int> levels(static_cast<std::size_t>(width)*depth), floors(levels.size());
    for (int lane=0; lane<=lanes; ++lane) {
        const auto after=fixedStations.lower_bound(lane);
        const int room=after==fixedStations.begin() ? 0 : std::min(*after-lane,lane-*std::prev(after));
        // For aligned wings ConstrainGrade already tapers the sampled
        // rise to one step per edge at fixed columns, including a wave.
        // For staggered wings leave room for the required net shift.
        const double taper=shift ? std::min(1.,room/2.) : double(room!=0);
        const auto thresholds=gap ? GradeThresholds(grade,lane,taper) : std::array<int,4>{};
        for (int down=highEdge; down<=lowEdge+1; ++down) {
            const auto at=index(lane,down);
            levels[at]=gap ? GradeLevel(thresholds,offsets[lane]-down)
                : std::clamp(3-down+offsets[lane],0,4);
            if (!room) floors[at]=levels[at];
        }
    }
    if (gap) {
        ConstrainGrade(width,depth,levels,floors);
        for (const int lane : fixedStations) for (int down=highEdge; down<=lowEdge+1; ++down)
            if (levels[index(lane,down)]!=floors[index(lane,down)]) return {};
    }
    for (int lane=0; lane<lanes; ++lane) for (int down=highEdge; down<=lowEdge; ++down) {
        const auto at=local(lane+3,down);
        std::array<int,4> heights;
        for (int k=0; k<4; ++k) {
            const int u=lane+Dot(Vertex[k],tangent)-uMin;
            const int v=down+Dot(Vertex[k],outward)-vMin;
            heights[k]=levels[index(u,v)];
        }
        const int base=*std::ranges::min_element(heights);
        const int slope=Pattern(heights,base);
        if (slope<0) return {};
        if ((slope || (base>0 && base<4)) &&
            !frames.emplace(at,RampFrame{at,rules.TreadTile(slope),0,static_cast<std::uint8_t>(base),
                static_cast<std::uint8_t>(slope)}).second) return {};
    }
    RampShape shape;
    const auto angle=MeasuredTurn(frames,inlet.cell+start.center,outlet.cell+finish.center,inlet,outlet,
        variation || gap ? &shape.treadLine : nullptr);
    if (!angle || *angle!=0) return {};
    shape.ports={inlet,outlet};
    shape.lanes=lanes;
    shape.stagger=shift;
    for (int i=1; i<lanes; ++i) shape.wave=std::max(shape.wave,std::abs(offsets[i]-stationAt(i)));
    for (const auto& [at,frame] : frames) shape.frames.push_back(frame);
    return shape;
}

// Follow the actual intermediate levels between wing faces. Expanding
// the editor selection over the banks must not extend the ramp to the
// edge of the mask. A flat shelf can still carry a trail bend.
ClearedRamp LocateClearedRamp(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    const std::function<int(Point)>& value,std::span<const JunctionSocket> approaches)
{
    const auto begin=inlet.cell+rules.Wing(inlet).center;
    const auto end=outlet.cell+rules.Wing(outlet).center;
    const auto forward=Direction[inlet.facing^2],back=Direction[outlet.facing^2];
    const auto between=[&](Point p) { return Dot(p-begin,forward)>0 && Dot(p-end,back)>0; };
    const int gap=RampGrade{0,1.}.MaximumGap();
    const auto span=[](Point d){return std::max(std::abs(d.x),std::abs(d.y));};
    // The longest native run has four rises and three terrace gaps.
    // An open intermediate plateau is not part of this assembly.
    const int extent=MaximumRampRun+4+3*gap;
    std::set<Point> core;
    std::vector<Point> pending{begin+forward};
    for (std::size_t i=0;i<pending.size();++i) {
        const auto p=pending[i];
        if (!between(p) || core.contains(p)) continue;
        const auto level=value(p);
        if (level<=0 || level>=4) continue;
        if (span(p-begin)>extent || span(p-end)>extent) return {};
        core.insert(p);
        for (int d=0;d<8;++d) pending.push_back(p+GridStep(d));
    }
    if (!core.contains(end+back)) return {};

    // One connected clearing may contain many grades at the same
    // elevation. Only consider the mouths on this tread's two lips.
    // A flat landing can extend past the last rise by two terrace
    // gaps and a turn spanning the two native trail lanes.
    std::array<std::set<CliffPort>,2> ends;
    for (const auto& m : approaches) {
        // A mouth records the joining edge, while an isometric cell
        // stores its lowest corner. A rising last row is one level lower.
        const int z=value(m.port.cell);
        if (!between(m.port.cell) || z<0 || z>m.level || z+1<m.level) continue;
        if (std::ranges::any_of(core,[&](Point p){return span(p-m.port.cell)<=2*gap+2;}))
            ends[m.level!=0].insert(m.port);
    }
    ClearedRamp result;
    if (ends[0].size()==1 && ends[1].size()==1)
        result.trail=std::array{*ends[0].begin(),*ends[1].begin()};

    // A single four-step strip in every lane retains the station
    // profile of a parallel ramp. Use its exact crest reconstruction.
    if (!result.trail && inlet.facing==(outlet.facing^2)) {
        const int lanes=Dot(end-begin,forward)-1;
        if (lanes>0 && core.size()==std::size_t(3*lanes)) {
            std::set<std::pair<int,int>> levels;
            for (const auto p : core) levels.emplace(Dot(p-begin,forward),value(p));
            if (levels.size()==core.size()) return {};
        }
    }
    std::set<Point> body=core;
    for (const auto p : core) for (int d=0;d<8;++d) {
        const auto q=p+GridStep(d);
        if (between(q) && value(q)==0) body.insert(q);
    }
    if (result.trail) {
        const auto& road=*result.trail;
        Point first=road.front().cell,last=first;
        for (const auto p : road) {
            first={std::min(first.x,p.cell.x),std::min(first.y,p.cell.y)};
            last={std::max(last.x,p.cell.x),std::max(last.y,p.cell.y)};
        }
        // A trail uses two native lanes. Include the two rows on
        // either side of the mouths for a turn on a level terrace.
        for (int y=first.y-2;y<=last.y+2;++y) for (int x=first.x-2;x<=last.x+2;++x) {
            const Point p{x,y};
            // Public mouths face the retained path. Never extend the
            // grade around a mouth onto a parallel patch beyond it.
            if (!between(p) || std::ranges::any_of(road,[&](CliffPort end) {
                return Dot(p-end.cell,GridStep(end.facing))>0;
            })) continue;
            const int z=value(p);
            if (z==0 || z==4) body.insert(p);
        }
    }
    for (const auto port : {inlet,outlet})
        for (const auto& f : rules.Wing(port).frames) body.insert(port.cell+f.offset);
    result.footprint.assign(body.begin(),body.end());
    return result;
}

// Recover a cleared fixed footprint. A cell's surviving base height is
// the minimum of its four corners. Adjacent cells share vertices, and a
// native tread can rise at most one step along a grid edge. The wings
// and exposed landing edges are exact pins, including across terraces.
std::optional<RampShape> RestoreRampTread(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    std::span<const Point> footprint,const std::function<int(Point)>& floor)
{
    Frames frames;
    std::map<Point,int> pins;
    if (!InsertWing(rules.Wing(inlet),inlet,frames,pins) ||
        !InsertWing(rules.Wing(outlet),outlet,frames,pins)) return {};
    const std::set<Point> selected(footprint.begin(),footprint.end());
    for (const auto& [p,f] : frames)
        if (!selected.contains(p) || floor(p)!=f.elevation) return {};

    std::map<Point,int> heights;
    std::map<Point,std::set<Point>> neighbors;
    for (auto p : footprint) {
        if (frames.contains(p)) continue;
        const int z=floor(p);
        if (z<0 || z>4) return {};
        for (int side=0;side<4;++side) {
            const auto a=p+Vertex[EdgeVertices[side][0]],b=p+Vertex[EdgeVertices[side][1]];
            neighbors[a].insert(b);
            neighbors[b].insert(a);
            heights[a]=std::max(heights[a],z);
            heights[b]=std::max(heights[b],z);
            const auto q=p+Direction[side];
            std::pair<int,int> edge;
            if (const auto it=frames.find(q);it!=frames.end()) {
                if (it->second.terrain==15) continue;
                edge=RampEdge(it->second.elevation,it->second.slope,side^2);
            } else {
                if (selected.contains(q)) continue;
                const int lip=floor(q);
                if (lip!=0 && lip!=4) return {};
                edge={lip,lip};
            }
            for (const auto [v,h] : {std::pair{a,edge.first},std::pair{b,edge.second}}) {
                const auto [it,added]=pins.emplace(v,h);
                if (!added && it->second!=h) return {};
            }
        }
    }
    std::vector<Point> pending;
    for (auto& [p,z] : heights) {
        if (const auto it=pins.find(p);it!=pins.end()) z=std::max(z,it->second);
        if (z>1) pending.push_back(p);
    }
    for (std::size_t i=0;i<pending.size();++i) {
        const auto p=pending[i];
        for (auto q : neighbors.at(p)) if (heights.at(q)<heights.at(p)-1) {
            heights.at(q)=heights.at(p)-1;
            pending.push_back(q);
        }
    }
    for (const auto& [p,z] : pins) if (heights.contains(p) && heights.at(p)!=z) return {};
    RampShape result;
    result.ports={inlet,outlet};
    const int turn=(CliffOutward(outlet)-CliffOutward(inlet)+4)%4;
    result.turn=(turn==3 ? -1 : turn)*90;
    for (const auto& [p,frame] : frames) result.frames.push_back(frame);
    for (auto p : footprint) {
        if (frames.contains(p)) continue;
        std::array<int,4> z;
        for (int k=0;k<4;++k) z[k]=heights.at(p+Vertex[k]);
        const int base=std::ranges::min(z),slope=Pattern(z,base);
        if (base!=floor(p) || slope<0) return {};
        result.frames.push_back({p,rules.TreadTile(slope),0,
            static_cast<std::uint8_t>(base),static_cast<std::uint8_t>(slope)});
    }
    if (!TraceRampTread(rules,result)) return {};
    return result;
}

std::optional<RampShape> ConnectRampWings(const CliffRules& rules,CliffPort inlet,CliffPort outlet,
    const std::function<int(Point)>& treadLevel)
{
    const auto u=Direction[inlet.facing^2],v=Direction[outlet.facing];
    const auto shift=outlet.cell-inlet.cell;
    const int angle=(CliffOutward(outlet)-CliffOutward(inlet)+4)%4;
    if (angle==1 || angle==3) {
        const auto from=inlet.cell+rules.Wing(inlet).center,to=outlet.cell+rules.Wing(outlet).center;
        const auto legs=GridLegLengths(from,u,to,v);
        if (!legs || legs->first<3 || legs->second<3) return {};
        const auto corner=from+Point{u.x*legs->first,u.y*legs->first};
        return GuidedRamp(rules,inlet,outlet,{from,corner,to},angle==1 ? 1 : -1);
    }
    if (angle || u!=v) return {};
    const auto down=Direction[CliffOutward(inlet)];
    const int lanes=Dot(shift,u)-5,stagger=Dot(shift,down);
    if (lanes<1 || std::abs(stagger)>lanes) return {};
    // Each native tread rises four levels. Adjacent stations differ
    // by at most one. The surviving base heights identify their minimum.
    std::vector<int> minima;
    int previous=0;
    for (int i=0;i<lanes;++i) {
        const auto at=[&](int d) {
            return treadLevel(inlet.cell+Point{(3+i)*u.x+d*down.x,(3+i)*u.y+d*down.y});
        };
        const int low=previous+std::clamp(at(previous)-2,-1,1);
        if (at(low-1)!=3 || at(low)!=2 || at(low+1)!=1 || at(low+2)!=0) break;
        minima.push_back(low);
        previous=low;
    }
    std::vector<int> stations;
    if (minima.size()==std::size_t(lanes)) {
        // Recover the shared vertices, not four independent strips.
        // A flat run has a unique flat solution. On a rising wave the
        // middle vertex may project one step beyond both sampled toes.
        stations.resize(lanes+1);
        stations.back()=stagger;
        for (int k=1;k<lanes;++k) stations[k]=std::max(minima[k-1],minima[k]);
        const int crest=lanes/2;
        if (crest && minima[crest-1]==minima[crest] &&
            minima[crest]>stagger*crest/lanes && stations[crest-1]==stations[crest] &&
            stations[crest+1]==stations[crest]) ++stations[crest];
        for (int k=0;k<lanes;++k) {
            if (std::abs(stations[k]-stations[k+1])>1 || std::min(stations[k],stations[k+1])!=minima[k]) {
                stations.clear();
                break;
            }
        }
    }
    return ParallelRamp(rules,inlet,outlet,0.,{},{},stations);
}

std::optional<RampShape> TerraceRamp(const CliffRules& rules,const RampShape& original,
    std::span<const Point> anchors,RampGrade grade,const std::function<bool(Point,int)>& freeTread)
{
    if (!grade.MaximumGap() || original.passage) return {};
    Frames frames;
    std::map<Point,int> levels;
    for (const auto& f : original.frames) {
        frames.emplace(f.offset,f);
        if (f.wing) continue;
        const auto z=TreadCorners(f.elevation,f.slope);
        for (int k=0;k<4;++k) levels.emplace(f.offset+Vertex[k],z[k]);
    }
    // At a bend the outer bank has more space than the inner bank. Sample
    // from the actual exposed edges, including one-cell steps in the lip.
    // Equal samples at a shared vertex give both incident cells one height.
    struct Lip { Point at,step; int bank,depth,middle; };
    std::vector<Lip> lips;
    for (const auto& f : original.frames) if (!f.wing) for (int side=0;side<4;++side) {
        const auto step=Direction[side];
        if (frames.contains(f.offset+step)) continue;
        const auto [z,end]=RampEdge(f.elevation,f.slope,side);
        if (z!=end || (z!=0 && z!=4)) return {};
        for (const int corner : EdgeVertices[side]) {
            const auto at=f.offset+Vertex[corner];
            const auto delta=at-original.ports.front().cell;
            const auto sample=GradeThresholds(grade,std::abs(delta.x)+std::abs(delta.y),1.);
            int depth=z ? sample[3]-1 : -2-sample[0];
            if (!depth && grade.strength>=.5) depth=1;
            if (depth) lips.push_back({at,step,z,depth,z ? 0 : -1-sample[1]});
        }
    }

    const auto fixed=[&](Point p) {
        const auto it=frames.find(p);
        return (it!=frames.end() && it->second.wing) || std::ranges::find(anchors,p)!=anchors.end();
    };
    // A vertex belongs to four cells. Extend only across available bank
    // cells with the same original edge profile. A blocked vertex trims
    // its own shelf, leaving the other bank and the rest of this one free.
    const auto extend=[&](Point at,int z) {
        for (const auto d : Vertex) {
            const auto p=at-d;
            if (fixed(p)) return false;
            if (frames.contains(p)) continue;
            if (!freeTread(p,z)) return false;
            for (const auto v : Vertex) {
                const auto it=levels.find(p+v);
                if (it!=levels.end() && it->second!=z) return false;
            }
        }
        for (const auto d : Vertex) {
            const auto p=at-d;
            if (frames.emplace(p,RampFrame{p,0,0,static_cast<std::uint8_t>(z),0}).second)
                for (const auto v : Vertex) levels.emplace(p+v,z);
        }
        return true;
    };
    std::set<Point> shifted;
    std::vector<Point> middle;
    for (int row=0;!lips.empty();++row) {
        std::vector<Lip> next;
        for (auto lip : lips) {
            const auto at=lip.at;
            const auto it=levels.find(at);
            if (it==levels.end() || it->second!=lip.bank || !extend(at,lip.bank)) continue;
            shifted.insert(at);
            if (row<lip.middle) middle.push_back(at-lip.step);
            lip.at=at+lip.step;
            if (row+1<lip.depth) next.push_back(lip);
        }
        // Isolated columns can round a corner but cannot grow long spurs.
        std::erase_if(next,[&](const Lip& lip) {
            const auto prior=lip.at-lip.step;
            const Point tangent{lip.step.y,-lip.step.x};
            return !shifted.contains(prior+tangent) && !shifted.contains(prior-tangent);
        });
        lips=std::move(next);
    }
    if (shifted.empty()) return {};
    for (const auto at : shifted) levels[at]=levels[at] ? 3 : 1;
    // The second low shelf advances behind the first, never across a
    // zero neighbor. No vertex crosses the 2/3 division traced by the rim.
    for (const auto at : middle) {
        if (levels.at(at)!=1 || std::ranges::any_of(Vertex,[&](Point d) {
            return fixed(at-d) || !frames.contains(at-d);
        })) continue;
        if (std::ranges::all_of(Direction,[&](Point d) { return levels.at(at+d)>0; }))
            levels[at]=2;
    }
    RampShape result;
    result.ports=original.ports;
    result.turn=original.turn;
    result.lanes=original.lanes;
    result.stagger=original.stagger;
    for (auto& [at,f] : frames) {
        if (!f.wing) {
            std::array<int,4> z;
            for (int k=0;k<4;++k) z[k]=levels.at(at+Vertex[k]);
            const int base=std::ranges::min(z),slope=Pattern(z,base);
            if (slope<0) return {};
            f={at,rules.TreadTile(slope),0,static_cast<std::uint8_t>(base),static_cast<std::uint8_t>(slope)};
        }
        result.frames.push_back(f);
    }
    if (!TraceRampTread(rules,result)) return {};
    return result;
}

// A bend can wrap both wings around a flat cell. Matching the
// neighboring slopes proves the tread reaches that cell, but the
// landing also needs a way out onto its own floor. Only search the
// ramp's local reserve. No direction or escape path is prescribed.
static bool ReachesBank(Point landing,const Frames& frames,const std::set<Point>& reserve,const auto& open)
{
    std::vector<Point> queue{landing};
    std::set<Point> seen{landing};
    for (std::size_t i=0;i<queue.size();++i) for (auto d:Direction) {
        const auto q=queue[i]+d;
        if (frames.contains(q) || !seen.insert(q).second || !open(q)) continue;
        if (!reserve.contains(q)) return true;
        queue.push_back(q);
    }
    return false;
}

bool FitRampSurface(const HeightField& ground,const CliffBackRules& backs,int datum,RampShape& shape,Point origin,
    std::optional<std::array<Point,2>> landings,std::optional<Point> reference,std::optional<Point>* conflict)
{
    const auto reject=[&](Point at) {
        if (conflict) *conflict=at+origin;
        return false;
    };
    Frames frames;
    std::set<Point> reserve;
    std::map<Point,int> treadClearance;
    const auto levelAt=[&](Point at) { return ground.Level(at+origin); };
    for (const auto& frame : shape.frames) {
        const int level=levelAt(frame.offset);
        if (level!=datum && level!=datum+4) return reject(frame.offset);
        for (const auto step : Direction) {
            const auto near=frame.offset+step, far=frame.offset+Point{step.x*RampTierClearance,step.y*RampTierClearance};
            const int next=levelAt(near);
            if (next!=datum && next!=datum+4) return reject(near);
            // A neighboring tier still needs a full cell for its native
            // crest or toe even when the slope fits on the shared shelf.
            const int beyond=levelAt(far);
            if (beyond!=HeightField::Outside && beyond!=datum && beyond!=datum+4) return reject(far);
            reserve.insert(near);
            if (beyond!=HeightField::Outside) reserve.insert(far);
        }
        frames.emplace(frame.offset,frame);
    }
    for (const auto& [at,frame] : frames) {
        reserve.insert(at);
        if (frame.wing) continue;
        for (int side=0; side<4; ++side) {
            const auto next=at+Direction[side];
            const auto match=frames.find(next);
            const auto profile=RampEdge(frame.elevation,frame.slope,side);
            if (match==frames.end()) {
                const int level=levelAt(next)-datum;
                if (profile!=std::pair{level,level}) return reject(next);
                treadClearance.emplace(next,profile.first);
                reserve.insert(next);
            } else if (match->second.terrain!=15 && profile!=RampEdge(match->second.elevation,match->second.slope,side^2))
                return reject(next);
        }
    }
    if (!shape.Circuit()) for (const auto port : shape.ports)
        if (!VisitRampExit(port,[&](Point at) {
            const int level=levelAt(at);
            if ((level!=datum && level!=datum+4) || frames.contains(at)) return reject(at);
            reserve.insert(at);
            return true;
        })) return false;

    // Verify a traversable grade from low ground through compatible native
    // vertices to the same highland. The wall solver keeps both landings free.
    constexpr int rock=15;
    // A turn can put the opposite wing over one of this ramp's own
    // treads. Remove that tread before reaching either landing. The
    // later ceiling only constrains pieces outside this same fixture.
    const auto covered=[&](Point at,int terrain,int z) {
        return CliffShadow(at,z,backs.Converts(terrain),[&](Point p) {
            const auto f=frames.find(p);
            if (f!=frames.end()) return int(f->second.elevation);
            // A flat landing is already part of the fixed grade even
            // when it has no TMP. Its Height can cover the lower tread.
            if (const auto flat=treadClearance.find(p);flat!=treadClearance.end()) return flat->second;
            // A diagonal probe can reach the upper bank past the
            // last actual tread. Its height also covers a clear step,
            // even when no native subcell is required at the bank.
            const int level=levelAt(p);
            return level==MapDomain::Outside ? level : level-datum;
        }).has_value();
    };
    const auto usable=[&](const RampFrame& cell) {
        return !cell.wing && cell.elevation==2 && cell.slope &&
            !covered(cell.offset,cell.terrain,cell.elevation);
    };
    auto root=std::ranges::find_if(shape.frames,usable);
    if (root==shape.frames.end()) return false;
    if (reference && (shape.turn || landings)) {
        // Lexicographic order can put the two searches on opposite arms
        // of corresponding bends. Pick the same radial side of each rim.
        // For a fixed crossing start near its actual walking axis so a
        // remote tread cannot add spurious steps to the paired journey.
        const auto distance=[&](Point p) {
            const auto delta=landings ? p+p-(*landings)[0]-(*landings)[1]
                : p+origin-*reference;
            return delta.x*delta.x+delta.y*delta.y;
        };
        for (auto it=std::next(root);it!=shape.frames.end();++it)
            if (distance(it->offset)<distance(root->offset) && usable(*it)) root=it;
    }
    std::array<std::optional<Point>,2> banks;
    std::map<Point,Point> from{{root->offset,root->offset}};
    std::vector<Point> open{root->offset};
    for (std::size_t index=0; index<open.size() && (!banks[0] || !banks[1]); ++index) {
        const auto at=open[index];
        const auto& cell=frames.at(at);
        for (int side=0; side<4; ++side) {
            const auto next=at+Direction[side];
            if (from.contains(next)) continue;
            const auto profile=RampEdge(cell.elevation,cell.slope,side);
            const auto neighbor=frames.find(next);
            if (neighbor!=frames.end()) {
                const auto& frame=neighbor->second;
                if (frame.terrain==rock || covered(next,frame.terrain,frame.elevation) ||
                    profile!=RampEdge(frame.elevation,frame.slope,side^2)) continue;
                from.emplace(next,at);
                open.push_back(next);
            } else {
                const int level=levelAt(next)-datum;
                if ((level!=0 && level!=4) || profile!=std::pair{level,level} || banks[level/4]) continue;
                if (covered(next,0,level) || (landings && next!=(*landings)[level/4])) continue;
                if (std::ranges::any_of(Direction,[&](Point step) {
                    const auto peer=next+step;
                    return !frames.contains(peer) && levelAt(peer)!=datum+level;
                })) continue;
                if (!ReachesBank(next,frames,reserve,[&](Point p) {
                    return levelAt(p)==datum+level;
                })) continue;
                from.emplace(next,at);
                banks[level/4]=next;
            }
        }
    }
    if (!banks[0] || !banks[1]) return false;
    shape.lowerLanding=*banks[0];
    shape.upperLanding=*banks[1];
    // Trace only the path between the two banks. Both searches can
    // reach the same branch before the seed tread. Following that
    // branch to the seed and back would inflate every travel cost.
    const auto branch=[&](Point at) {
        std::vector<Point> path{at};
        while (path.back()!=root->offset) path.push_back(from.at(path.back()));
        return path;
    };
    shape.walk=branch(*banks[1]);
    auto low=branch(*banks[0]);
    while (shape.walk.size()>1 && low.size()>1 &&
        shape.walk[shape.walk.size()-2]==low[low.size()-2]) {
        shape.walk.pop_back();
        low.pop_back();
    }
    low.pop_back(); // the common vertex belongs to the upper branch
    shape.walk.insert(shape.walk.end(),low.rbegin(),low.rend());
    shape.reserve.assign(reserve.begin(),reserve.end());
    shape.treadClearance.assign(treadClearance.begin(),treadClearance.end());
    return true;
}

}
