#include "RampGeometry.h"

#include <algorithm>
#include <cmath>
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
    double variation,std::span<const Point> fixedLandings,RampGrade grade)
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
    int first=0;
    for (const auto last : fixedStations | std::views::drop(1)) {
        const int end=shift*last/lanes;
        for (int lane=first+1; lane<=last; ++lane) {
            const double fraction=static_cast<double>(lane-first)/(last-first);
            const int station=shift*lane/lanes+static_cast<int>(std::lround(variation*std::sin(std::numbers::pi*fraction)));
            const int remaining=last-lane, before=offsets[lane-1];
            offsets[lane]=std::clamp(station,std::max(before-1,end-remaining),std::min(before+1,end+remaining));
        }
        first=last;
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
        const auto thresholds=gap ? GradeThresholds(grade,lane,std::min(1.,room/2.)) : std::array<int,4>{};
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
    for (int i=1; i<lanes; ++i) shape.wave=std::max(shape.wave,std::abs(offsets[i]-shift*i/lanes));
    for (const auto& [at,frame] : frames) shape.frames.push_back(frame);
    return shape;
}

bool FitRampSurface(const HeightField& ground,int datum,RampShape& shape,Point origin,
    std::optional<std::array<Point,2>> landings)
{
    Frames frames;
    std::set<Point> reserve;
    std::map<Point,int> treadClearance;
    const auto levelAt=[&](Point at) { return ground.Level(at+origin); };
    for (const auto& frame : shape.frames) {
        const int level=levelAt(frame.offset);
        if (level!=datum && level!=datum+4) return false;
        for (const auto step : Direction) {
            const auto near=frame.offset+step, far=near+step;
            const int next=levelAt(near);
            if (next!=datum && next!=datum+4) return false;
            // A neighboring tier still needs a full cell for its native
            // crest or toe even when the slope fits on the shared shelf.
            const int beyond=levelAt(far);
            if (beyond!=HeightField::Outside && beyond!=datum && beyond!=datum+4) return false;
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
                if (profile!=std::pair{level,level}) return false;
                treadClearance.emplace(next,profile.first);
                reserve.insert(next);
            } else if (match->second.terrain!=15 && profile!=RampEdge(match->second.elevation,match->second.slope,side^2))
                return false;
        }
    }
    for (const auto port : shape.ports) {
        const auto along=Direction[port.facing], across=Direction[CliffOutward(port)];
        for (int row=1; row<=3; ++row) for (int column=-1; column<=1; ++column) {
            const auto at=port.cell+Point{row*along.x+column*across.x,row*along.y+column*across.y};
            const int level=levelAt(at);
            if ((level!=datum && level!=datum+4) || frames.contains(at)) return false;
            reserve.insert(at);
        }
    }

    // Verify a traversable grade from low ground through compatible native
    // vertices to the same highland. The wall solver keeps both landings free.
    constexpr int rock=15;
    const auto root=std::ranges::find_if(shape.frames,[](const RampFrame& cell) {
        return !cell.wing && cell.elevation==2 && cell.slope;
    });
    if (root==shape.frames.end()) return false;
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
                if (frame.terrain==rock || profile!=RampEdge(frame.elevation,frame.slope,side^2)) continue;
                from.emplace(next,at);
                open.push_back(next);
            } else {
                const int level=levelAt(next)-datum;
                if ((level!=0 && level!=4) || profile!=std::pair{level,level} || banks[level/4]) continue;
                if (landings && next!=(*landings)[level/4]) continue;
                if (std::ranges::any_of(Direction,[&](Point step) {
                    const auto peer=next+step;
                    return !frames.contains(peer) && levelAt(peer)!=datum+level;
                })) continue;
                from.emplace(next,at);
                banks[level/4]=next;
            }
        }
    }
    if (!banks[0] || !banks[1]) return false;
    shape.lowerLanding=*banks[0];
    shape.upperLanding=*banks[1];
    for (auto at=*banks[1]; at!=root->offset; at=from.at(at)) shape.walk.push_back(at);
    std::vector<Point> low;
    for (auto at=*banks[0]; at!=root->offset; at=from.at(at)) low.push_back(at);
    shape.walk.push_back(root->offset);
    shape.walk.insert(shape.walk.end(),low.rbegin(),low.rend());
    shape.reserve.assign(reserve.begin(),reserve.end());
    shape.treadClearance.assign(treadClearance.begin(),treadClearance.end());
    return true;
}

std::optional<RampShape> FitTrailGrade(const CliffRules& rules,const RampShape& slope,
    const std::function<bool(CliffPort)>& approach)
{
    if (slope.passage) return {};
    std::map<Point,const RampFrame*> surface;
    for (const auto& f : slope.frames) surface.emplace(f.offset,&f);
    const RampShape* best=nullptr;
    Point shift{};
    int cost=std::numeric_limits<int>::max();
    for (int d=0;d<4;++d) {
        const auto& grade=rules.PathRamp(BoundaryFamily::Trail,d);
        const auto& strip=*grade.passage;
        const auto& root=strip.frames.front();
        for (const auto& f : slope.frames) {
            if (f.wing || f.elevation!=root.elevation || f.slope!=root.slope) continue;
            const auto delta=f.offset-root.offset;
            const auto a=grade.lowerLanding+delta-slope.lowerLanding;
            const auto b=grade.upperLanding+delta-slope.upperLanding;
            const int distance=std::abs(a.x)+std::abs(a.y)+std::abs(b.x)+std::abs(b.y);
            if (distance>=cost) continue;
            if (!std::ranges::all_of(strip.frames,[&](const CliffFrame& part) {
                const auto it=surface.find(part.offset+delta);
                return it!=surface.end() && !it->second->wing && it->second->slope==part.slope &&
                    it->second->elevation==part.elevation;
            })) continue;
            if (std::ranges::any_of(grade.treadClearance,[&](const auto& edge) {
                return surface.contains(edge.first+delta);
            })) continue;
            if (!approach(At(strip.ports.front().seam,delta)) || !approach(At(strip.ports.back().seam,delta))) continue;
            best=&grade;
            shift=delta;
            cost=distance;
        }
    }
    if (!best) return {};
    auto result=slope;
    auto& strip=result.passage.emplace(*best->passage);
    for (auto& port : strip.ports) port.seam=At(port.seam,shift);
    if (strip.center) strip.center=*strip.center+shift;
    for (auto& part : strip.frames) {
        part.offset=part.offset+shift;
        auto& frame=*std::ranges::find(result.frames,part.offset,&RampFrame::offset);
        frame.tile=strip.tile;
        frame.subTile=part.subTile;
        frame.terrain=part.terrain;
    }
    result.lowerLanding=best->lowerLanding+shift;
    result.upperLanding=best->upperLanding+shift;
    // Keep the full apron in reserve. Only the strip's two ends need
    // flat, road-compatible landings, independent of the rim direction.
    result.treadClearance=best->treadClearance;
    for (auto& [cell,z] : result.treadClearance) cell=cell+shift;
    result.walk.clear();
    const auto step=Direction[strip.ports.front().seam.facing];
    auto cell=result.upperLanding;
    for (int i=0;i<=best->LandingDistance();++i,cell=cell+step) result.walk.push_back(cell);
    return result;
}
}
