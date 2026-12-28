#include "RiverCourse.h"
#include "ContourEdit.h"
#include "../MapGenerator/MapGenLandformOutline.h"

#include <map>
#include <numbers>
#include <optional>
#include <random>
#include <set>

namespace NewGenerator
{
Point GuidePosition::Cell() const { return {static_cast<int>(std::floor(x)),static_cast<int>(std::floor(y))}; }
namespace
{
constexpr double QuarterTurn=std::numbers::pi/2;
constexpr int ReachStart=11, ReachEnd=73;

using Position=GuidePosition;

Position DirectionAt(double heading) { return {std::cos(heading),-std::sin(heading)}; }
Position AcrossAt(double heading) { return {std::sin(heading),std::cos(heading)}; }
Position Center(Point at) { return {at.x+.5,at.y+.5}; }
double Distance(Position a,Position b) { return std::hypot(a.x-b.x,a.y-b.y); }

Point RiverInlet(const HeightField& map,int edge,std::mt19937& random)
{
    const int w=map.Width(), h=map.Height();
    const int u=std::uniform_int_distribution<int>(0,w-1)(random);
    const int v=std::uniform_int_distribution<int>(0,h-1)(random);
    const std::array<Point,4> inlets{{{u+1,w-u},{w+h-1-v,h-v},{w+h-1-u,h+u},{v+1,w+v}}};
    return inlets[edge];
}

double SampleHeading(std::mt19937& random,double heading,double deviation,double low,double high)
{
    std::normal_distribution<double> change(heading,deviation);
    double angle;
    do { angle=change(random); } while (angle<low || angle>high);
    return angle;
}

struct LongReach {
    double heading,turn;
    int bendStart,bendLength;

    double AngleAt(int step) const
    {
        const double progress=std::clamp(static_cast<double>(step-bendStart)/bendLength,0.,1.);
        return heading+turn*progress*(.35+.65*progress*progress*(3.-2.*progress));
    }
};

std::optional<LongReach> SurveyLongReach(const HeightField& map,Position at,double heading,
    double low,double high,int width,int water,std::uint32_t seed)
{
    // The legacy generator surveys a cardinal approach followed by a quarter turn.
    const double cardinal=std::round(heading/QuarterTurn)*QuarterTurn;
    const auto cell=at.Cell();
    const auto rank=CoordinateHash(cell.x,cell.y,seed);
    const int bendStart=27-static_cast<int>((rank>>7)%6);
    const int bendLength=20+static_cast<int>((rank>>16)%8);
    const int bankMargin=width/2+12;
    const auto fits=[&](double turn) {
        const LongReach reach{cardinal,turn,bendStart,bendLength};
        if (cardinal<low || cardinal>high || cardinal+turn<low || cardinal+turn>high) return false;
        auto trial=at;
        for (int step=ReachStart; step<ReachEnd; ++step) {
            const double angle=reach.AngleAt(step);
            const auto margin=AcrossAt(angle)*bankMargin;
            if (step>=bendStart-8 && (!map.Contains((trial-margin).Cell()) || !map.Contains((trial+margin).Cell())))
                return false;
            trial=trial+DirectionAt(angle);
        }
        return true;
    };
    const double preferred=(rank&1u) ? QuarterTurn : -QuarterTurn;
    if (width<=14 && (water<50 || (rank>>1)%3==0)) {
        if (fits(preferred)) return LongReach{cardinal,preferred,bendStart,bendLength};
        if (fits(-preferred)) return LongReach{cardinal,-preferred,bendStart,bendLength};
    }
    return {};
}

std::vector<Position> WalkRiver(const HeightField& map,Point inlet,double heading,int width,
    int water,bool surveyLongBend,std::uint32_t seed,std::mt19937& random,int terminalLength)
{
    const double low=heading-QuarterTurn, high=heading+QuarterTurn;
    auto at=Center(inlet);
    const auto inletDirection=DirectionAt(heading);
    const int mouth=width/2+8;
    std::vector<Position> course{at-inletDirection*mouth};
    std::optional<LongReach> reach;
    for (int step=0; step<3*map.Extent(); ++step) {
        if (!map.Contains(at.Cell())) {
            if (step<40 || terminalLength) return {};
            course.push_back(at+DirectionAt(heading)*mouth);
            return course;
        }
        course.push_back(at);
        if (step==terminalLength && terminalLength) return course;
        at=at+DirectionAt(heading);
        if (step>5) heading=SampleHeading(random,heading,QuarterTurn/5,low,high);
        if (step==ReachStart && surveyLongBend && water>=40)
            reach=SurveyLongReach(map,at,heading,low,high,width,water,seed);
        if (reach && step<ReachEnd)
            heading=std::lerp(heading,reach->AngleAt(step),step<16 ? .65 : .99);
    }
    return {};
}

// The broad course is a sequence of optional stations between an
// inlet and a receiving reach. Work in chord coordinates so the
// ordinary angular walk keeps its local bends and its two free banks.
// The stations constrain the aim, not the cells of a fixed centreline.
struct BendProfile {
    struct Knot { double s,y,slope=0; };
    std::vector<Knot> knots;
    BendProfile(Position source,Position axis,Position normal,double length,std::span<const Point> via) {
        if (via.empty()) return;
        knots.push_back({0.,0.});
        for (auto p : via) {
            const auto d=Center(p)-source;
            const double u=d.x*axis.x+d.y*axis.y;
            if (u>knots.back().s && u<length)
                knots.push_back({u,d.x*normal.x+d.y*normal.y});
        }
        knots.push_back({length,0.});
        for (std::size_t i=1;i+1<knots.size();++i) {
            const auto a=knots[i-1],b=knots[i],c=knots[i+1];
            const double left=(b.y-a.y)/(b.s-a.s),right=(c.y-b.y)/(c.s-b.s);
            // Keep the two extrema at the surveyed stations. A
            // passage through the middle may have a nonzero tangent.
            if (left*right>0.) knots[i].slope=2*left*right/(left+right);
        }
    }
    double At(double along) const {
        if (knots.empty() || along<=0. || along>=knots.back().s) return 0.;
        const auto it=std::ranges::upper_bound(knots,along,{},&Knot::s);
        const auto a=*(it-1),b=*it;
        const double h=b.s-a.s,t=(along-a.s)/h;
        return std::lerp(a.y,b.y,t*t*(3.-2.*t))+h*t*(1.-t)*((1.-t)*a.slope-t*b.slope);
    }
};

std::vector<Position> WalkToJunction(const HeightField& map,Point inlet,Point target,
    int width,std::uint32_t seed,std::span<const Point> trunk,std::span<const Point> via,
    RiverDestination end=RiverDestination::Boundary)
{
    std::mt19937 random(seed);
    auto at=Center(inlet);
    const auto destination=Center(target);
    const auto approach=destination-at;
    const double initial=std::atan2(-approach.y,approach.x);
    const double low=initial-QuarterTurn, high=initial+QuarterTurn;
    const int chord=std::max(45,std::min(map.Width(),map.Height())/3);
    const int maximum=static_cast<int>(std::ceil(Distance(at,destination)*2.25));
    const int window=std::max(15,width*2);
    // A primary course has no trunk segment. Its downstream end can
    // be either the opposite edge or a surveyed point in a basin.
    const bool through=trunk.empty();
    // Heading is measured over four stations either side. Let both
    // banks clear the inlet before starting the first random turn.
    constexpr int halfTangent=4;
    const int lip=through ? std::max(5,width/2+ShoreClearance+halfTangent) : 5;
    const auto along=DirectionAt(initial);
    const auto across=AcrossAt(initial);
    const double length=Distance(at,destination);
    // Use the same low-frequency bends as a free promontory. They
    // displace the next aim only, never the two boundary terminals.
    std::optional<MapGenLandformOutline::LandformWarp> valley;
    const BendProfile guide(at,along,across,length,via);
    if (through || !via.empty()) valley.emplace(2*window,length,seed);
    double heading=initial;
    std::vector<Position> walk{at-DirectionAt(initial)*(width/2+8)};
    for (int step=0; step<maximum && map.Contains(at.Cell()); ++step) {
        walk.push_back(at);
        if (end==RiverDestination::Basin && Distance(at,destination)<=window) {
            // Ease into the submerged end along its last chord. Keep a
            // section past the mouth for the bank tangent and end cap.
            const int steps=std::max(1,int(std::ceil(Distance(at,destination))));
            const auto advance=(destination-at)*(1./steps);
            for (int i=1;i<steps;++i) walk.push_back(at+advance*i);
            walk.push_back(destination);
            walk.push_back(destination+advance);
            return walk;
        }
        if (Distance(at,destination)<window+3) {
            for (const auto station : trunk) {
                const auto join=Center(station);
                if (Distance(at,join)>3.5 || Distance(join,destination)>window || Distance(join,Center(inlet))<chord)
                    continue;
                walk.push_back(join);
                return walk;
            }
        }
        at=at+DirectionAt(heading);
        if (step>lip) {
            heading=SampleHeading(random,heading,QuarterTurn/5,low,high);
            auto delta=destination-at;
            if (valley) {
                const double ahead=delta.x*along.x+delta.y*along.y;
                const double remaining=std::max(0.,ahead-window);
                const double room=std::clamp(std::min(remaining,length-remaining)/window,0.,1.);
                const auto shift=valley->At(0.,length*.5-remaining).first;
                delta=delta-along*remaining+across*(guide.At(length-remaining)+shift*room);
            }
            const double aimed=initial+std::remainder(std::atan2(-delta.y,delta.x)-initial,4*QuarterTurn);
            const double weight=valley || Distance(at,destination)<2*window ? .32 : .10;
            heading=std::lerp(heading,std::clamp(aimed,low,high),weight);
            if (through) heading=std::lerp(initial,heading,std::min(1.,Distance(at,destination)/lip));
        }
    }
    // A downstream section shares its inlet with a previous section.
    // The minimum map-spanning chord applies to the combined course.
    if (through && end!=RiverDestination::Basin && !map.Contains(at.Cell()) &&
        int(walk.size())>=(end==RiverDestination::ThroughJunction ? lip : chord)) {
        walk.push_back(at+along*(width/2+8));
        return walk;
    }
    return {};
}

bool BendLongReaches(const HeightField& map,std::vector<Position>& course,int width,std::uint32_t seed)
{
    constexpr int inlandReach=54, edgeReach=34;
    constexpr double tolerance=2.5;
    const auto edgeDistances=[&](Position at) {
        const double across=at.x-at.y, diagonal=at.x+at.y;
        return std::array{map.Width()+across,map.Width()-across,diagonal-map.Width(),
            map.Width()+2*map.Height()-diagonal};
    };
    const int last=static_cast<int>(course.size())-2;
    // The opening and closing points beyond the map describe the lips of the river.
    for (int first=1; first+edgeReach<=last; ++first) {
        const auto startMargins=edgeDistances(course[first]);
        const int edge=static_cast<int>(std::ranges::min_element(startMargins)-startMargins.begin());
        const double nearMargin=edgeDistances(course[first+edgeReach])[edge];
        // A river parallel to a map edge reads as a straight stripe much
        // sooner in the finished isometric view. Bend that reach inland.
        const bool followsEdge=std::max(startMargins[edge],nearMargin)<=22
            && std::abs(nearMargin-startMargins[edge])<=7;
        const int reach=followsEdge ? edgeReach : inlandReach;
        if (first+reach>last) continue;
        auto window=std::span(course).subspan(first,reach+1);
        const auto chord=window.back()-window.front();
        const double length=std::hypot(chord.x,chord.y);
        if (length<reach-5) continue;
        const auto normal=Position{-chord.y,chord.x}*(1./length);
        const auto offset=[&](Position at) { const auto d=at-window.front(); return d.x*normal.x+d.y*normal.y; };
        if (!std::ranges::all_of(window,[&](Position at) { return std::abs(offset(at))<=tolerance; })) continue;

        const auto anchor=window.front().Cell();
        const auto rank=CoordinateHash(anchor.x,anchor.y,seed);
        const auto midpoint=window[reach/2];
        const int inland=edgeDistances(midpoint+normal)[edge]>edgeDistances(midpoint)[edge] ? 1 : -1;
        const int prefer=followsEdge ? inland : (rank&1u) ? 1 : -1;
        const double amplitude=5.+static_cast<int>((rank>>1)%4);
        const auto bank=normal*(width*.5+3);
        const auto displace=[&](int i,int side) {
            const double t=std::sin(std::numbers::pi*i/reach);
            // At an oblique inlet the centre is already on the board
            // while one or both banks still lie outside. Taper the bend
            // to those actual bank margins instead of moving a lip.
            double spare=amplitude*t*t;
            for (int face : {-1,1}) {
                const auto margins=edgeDistances(window[i]+bank*face);
                const auto clearance=*std::ranges::min_element(margins);
                spare=std::min(spare,std::max(0.,(clearance-2)/std::numbers::sqrt2));
            }
            return window[i]+normal*(side*spare);
        };
        const auto fits=[&](int side) {
            for (int i=1; i<reach; ++i) {
                const auto before=window[i], after=displace(i,side);
                if (!map.Contains(after.Cell())) return false;
                for (const int face : {-1,1}) {
                    const auto margin=bank*face;
                    if (map.Contains((before+margin).Cell()) && !map.Contains((after+margin).Cell())) return false;
                }
            }
            return true;
        };
        const int side=fits(prefer) ? prefer : fits(-prefer) ? -prefer : 0;
        if (!side) return false;
        for (int i=1; i<reach; ++i) window[i]=displace(i,side);
    }
    return true;
}

double WidthWave(double station,int period,std::uint32_t seed)
{
    const int index=static_cast<int>(station/period);
    const auto knot=[&](int i) { return static_cast<int>(CoordinateHash(i,0,seed)%5)-2; };
    const double t=(station-index*period)/period;
    return std::lerp(static_cast<double>(knot(index)),static_cast<double>(knot(index+1)),t*t*(3-2*t));
}

double SectionWidth(int station,int width,std::uint32_t seed)
{
    if (width<=7) return std::max(4.,width+WidthWave(station,11,seed)*std::min(.75,width*.15));
    const int period=17+seed%9;
    const double pool=WidthWave(station+(seed>>12)%period,period,seed);
    return std::max(5.,width+pool*std::min(2.35,width*.21)+.25*WidthWave(station,7,seed^0x61d7u));
}

// A through river shares one longitudinal envelope across both banks.
// Reverse the order of the same sequence on a half turn. A tributary
// only receives the upstream portion of the outlet's profile.
double ReachWidth(ValleyProfile profile,double t,int width)
{
    if (profile==ValleyProfile::Local) return width;
    // Leave the exterior sections narrow where several home sectors
    // flank the same course. GuideFromWalk preserves total water area.
    if (profile==ValleyProfile::UpperPool) t*=.5;
    if (profile==ValleyProfile::CentralPool || profile==ValleyProfile::UpperPool)
        return 5.+(width-5)*std::pow(std::sin(std::numbers::pi*t),4)*8./3.;
    if (profile==ValleyProfile::Headwater) t*=.5;
    if (profile==ValleyProfile::Estuary) {
        // Spend most of the width in the last reach. GuideFromWalk
        // normalises the integral against the requested water area.
        const double mouth=std::clamp(3*t-2,0.,1.);
        return 4.+(width-4)*(.45+.35*t+3.*mouth*mouth*(3.-2.*mouth));
    }
    const double phase=profile==ValleyProfile::Reversible ? std::cos(2*std::numbers::pi*t)
        : -std::cos(std::numbers::pi*t);
    return width+(width-4)*phase*.65;
}

std::vector<GuideSection> SurveyBanks(const HeightField& map,const std::vector<Position>& course,int width,
    std::uint32_t seed,ValleyProfile profile)
{
    const MapGenLandformOutline::RiverBanks banks(seed);
    const int last=static_cast<int>(course.size())-1;
    std::vector<GuideSection> sections;
    std::vector<double> distance(last+1);
    for (int i=2;i<last;++i) distance[i]=distance[i-1]+Distance(course[i],course[i-1]);
    for (int i=0; i<=last; ++i) {
        const auto heading=course[std::min(last,i+4)]-course[std::max(0,i-4)];
        const double length=std::hypot(heading.x,heading.y);
        const auto across=Position{-heading.y,heading.x}*(1./length);
        const int along=std::clamp(i-1,0,last-2);
        const double t=distance[along+1]/std::max(1.,distance[last-1]);
        const double nominal=ReachWidth(profile,t,width);
        const auto section=banks.At(static_cast<int>(std::lround(SectionWidth(along,int(std::lround(nominal)),seed))),along);
        // A single mouth can meet two sides of the diamond. Independent
        // bank ripples can otherwise exit, re-enter for a few edges and
        // exit again. Fade their displacement in the depth occupied by
        // the nominal cross-section, maintaining its full opening.
        const auto at=course[i];
        const double margin=std::min(map.Width()-std::abs(at.x-at.y),
            map.Height()-std::abs(at.x+at.y-map.Width()-map.Height()));
        const double half=nominal*.5;
        const double breadth=half*(std::abs(across.x)+std::abs(across.y));
        const auto amount=std::clamp((margin-breadth)/ShoreClearance,0.,1.);
        const double left=std::lerp(half,section.left+.5,amount);
        const double right=std::lerp(half,section.cells-section.left-.5,amount);
        sections.push_back({at-across*left,at+across*right,int(std::lround(left+right))});
    }
    return sections;
}

}
std::vector<Contour> SectionRims(const HeightField& map,std::span<const GuideSection> sections,
    std::uint32_t seed,bool insideOnRight,std::vector<RegionSpan>* margins)
{
    // Intersect the continuous banks with grid-spaced scanlines and keep
    // only the directed perimeter. These spans carry no cells or material.
    const int count=map.Extent();
    std::vector<RegionSpan> cuts;
    const auto rowAt=[](double at) { return static_cast<int>(std::ceil(at-.5)); };
    const auto cutTriangle=[&](std::array<Position,3> triangle) {
        const auto [a,b,c]=triangle;
        const int first=std::max(0,rowAt(std::min({a.y,b.y,c.y})));
        const int past=std::min(count,rowAt(std::max({a.y,b.y,c.y})));
        for (int row=first; row<past; ++row) {
            const double at=row+.5;
            std::array<double,2> intersections{};
            int hits=0;
            for (int edge=0; edge<3; ++edge) {
                const auto from=triangle[edge], to=triangle[(edge+1)%3];
                if ((from.y<=at)==(to.y<=at)) continue;
                intersections[hits++]=std::lerp(from.x,to.x,(at-from.y)/(to.y-from.y));
            }
            if (hits!=2) continue;
            const auto [left,right]=std::minmax(intersections[0],intersections[1]);
            const int start=std::max(0,rowAt(left)), end=std::min(count,rowAt(right));
            if (start<end) cuts.push_back({row,start,end});
        }
    };
    for (std::size_t i=1; i<sections.size(); ++i) {
        const auto& before=sections[i-1];
        const auto& after=sections[i];
        const auto a=before.left,b=before.right,c=after.left,d=after.right;
        cutTriangle({a,b,d});
        cutTriangle({a,d,c});
    }
    auto rows=UnionRegionSpans(std::move(cuts));
    // A variation may widen an existing mouth, but it must not create
    // a second contact with the diagonal perimeter across a dry gap.
    // An exterior shoulder is just as sensitive as the interior bank.
    const auto before=rows;
    VaryDiagonalRuns(rows,seed);
    for (std::size_t i=0;i<rows.size();++i) {
        auto& row=rows[i];
        const auto [first,last]=map.AxisRange(row.y);
        if (first>last) continue;
        for (int x:{first,last}) {
            if (x<row.first || x>=row.past || (before[i].first<=x && x<before[i].past)) continue;
            const auto touches=[&](int y) {
                const auto [lo,hi]=map.AxisRange(y);
                const int u=x==first ? lo : hi;
                return lo<=hi && Covers(before,{u,y});
            };
            if (touches(row.y-1) || touches(row.y+1)) continue;
            if (x<before[i].first) row.first=before[i].first;
            else row.past=before[i].past;
        }
    }
    if (margins) {
        margins->clear();
        for (std::size_t i=0;i<rows.size();++i) {
            const auto& a=before[i];
            const auto& b=rows[i];
            if (b.first<a.first) margins->push_back({a.y,b.first,a.first});
            if (b.past>a.past) margins->push_back({a.y,a.past,b.past});
        }
    }
    return OutlineRegionSpans(rows,insideOnRight);
}
namespace
{
std::vector<Contour> QuantizeBanks(const HeightField& map,std::span<const GuideSection> sections,std::span<const Position> walk,
    std::uint32_t seed,std::vector<RegionSpan>* margins)
{
    auto rims=SectionRims(map,sections,seed,false,margins);
    // Intersecting bank sections can surround a sub-tile gap. A river
    // survey owns no islands yet, so omit tiny inner loops at the source.
    // Quantising a folded bank can also leave a detached speck
    // outside the reach. Keep every component carrying a station and
    // keep substantial disconnected pieces visible to the validator.
    std::erase_if(rims,[&](const Contour& rim) {
        if (!IsDiscardableClosedLoop(rim)) return false;
        if (TwiceDirectedArea(rim.Edges())>0) return true;
        return std::ranges::none_of(walk,[&](Position p) {
            return Covers(std::span(&rim,1),p.Cell());
        });
    });
    return rims;
}
// A clamped channel still spends its full minimum width. Remove that
// fixed part of the integral before sharing the rest across wider
// sections. The end tangents outside the surveyed reach carry no area.
double ReachScale(std::span<const GuideSection> sections,std::span<const Position> walk,int area,bool capped)
{
    std::map<int,double> lengths;
    double measured=0.;
    for (std::size_t i=2;i+1<walk.size();++i) {
        const double half=Distance(walk[i],walk[i-1])*.5;
        measured+=half*(sections[i-1].width+sections[i].width);
        if (capped) {
            lengths[sections[i-1].width]+=half;
            lengths[sections[i].width]+=half;
        }
    }
    if (measured<=0.) return 1.;
    if (!capped) return area/measured;
    double remaining=area;
    for (auto [width,length]:lengths) {
        if (remaining*width>=4.*measured) return remaining/measured;
        remaining-=4.*length;
        measured-=width*length;
        if (remaining<=0.) return 0.;
    }
    return 0.;
}

WaterBody GuideFromWalk(const HeightField& map,std::vector<Position>& walk,int width,std::uint32_t seed,
    int area=0,ValleyProfile profile=ValleyProfile::Local,std::size_t junction=0,bool toBasin=false,
    std::vector<RegionSpan>* margins=nullptr)
{
    WaterBody river{WaterKind::River,{},{},{},{},{}};
    if (walk.empty()) return river;
    // A through mouth on the reflection axis straddles the physical
    // corner. Keep the approach on that axis until the channel clears
    // the corner, then taper the lateral correction to zero.
    const auto& action=map.symmetry;
    if (action.Reflection() && !toBasin && walk.size()>2) for (bool reverse:{false,true}) {
        const auto end=reverse ? walk.back() : walk.front();
        if (map.Contains(end.Cell())) continue;
        const auto point=reverse ? walk[walk.size()-2] : walk[1];
        const auto reflected=action.Map(point.Cell());
        if (std::abs(reflected.x-point.Cell().x)+std::abs(reflected.y-point.Cell().y)>2*(width+ShoreClearance)) continue;
        const double run=std::max(width,2*CliffPortApproach)+ShoreClearance;
        for (std::size_t i=0;i<walk.size()/2;++i) {
            auto& p=walk[reverse ? walk.size()-1-i : i];
            const auto dist=Distance(point,p);
            if (i>1 && dist>=2*run) break;
            const auto [x,y]=action.Project(p.x-.5,p.y-.5,1);
            const auto weight=i==0 ? .5 : .5*std::clamp(2.-dist/run,0.,1.);
            p=p+(Position{x+.5,y+.5}-p)*weight;
        }
    }
    auto sections=SurveyBanks(map,walk,width,seed,profile);
    if (area && walk.size()>3) {
        // The widths belong to one water budget. An S bend or a
        // tributary has more stations than its chord. Account for
        // their realised lengths before discretising either bank.
        // A reach in a shared, capped survey must fund its minimum
        // width from the allocation. A density target alone lets a
        // narrow passage widen without displacing other bank sections.
        const double ratio=ReachScale(sections,walk,area,margins!=nullptr);
        for (std::size_t i=0;i<walk.size();++i) {
            auto& section=sections[i];
            const double scale=std::max(4./section.width,ratio);
            section.left=walk[i]+(section.left-walk[i])*scale;
            section.right=walk[i]+(section.right-walk[i])*scale;
            section.width=int(std::lround(section.width*scale));
        }
    }
    // At a corner the two sides of the channel meet different
    // perimeter edges. A sudden widening just inside the inlet can
    // intersect the same edge a second time. Keep the surveyed mouth
    // section until each bank has a whole approach on dry ground.
    if (toBasin && !map.Contains(walk.front().Cell()) && sections.size()>2) {
        const auto depth=[&](Position p) {
            return std::min(map.Width()-std::abs(p.x-p.y),
                map.Height()-std::abs(p.x+p.y-map.Width()-map.Height()));
        };
        for (auto side:{&GuideSection::left,&GuideSection::right}) {
            const auto delta=sections[1].*side-walk[1];
            for (std::size_t i=2;i+1<walk.size();++i) {
                const auto reference=walk[i]+delta;
                auto& edge=sections[i].*side;
                const auto offset=edge-reference;
                const double shift=std::abs(offset.x)+std::abs(offset.y);
                const double room=depth(reference)-ShoreClearance;
                if (room>2*shift && depth(edge)>ShoreClearance) break;
                // Limit lateral growth to half the inward advance, so
                // clipping cannot leave an isolated strip at the lip.
                edge=reference+offset*std::clamp(room/std::max(1.,2*shift),0.,1.);
                sections[i].width=int(std::lround(Distance(sections[i].left,sections[i].right)));
            }
        }
    }
    river.rims=QuantizeBanks(map,sections,walk,seed,margins);
    for (const auto& section : sections) {
        river.bankWidths.push_back({section.left.Cell(),section.width});
        river.bankWidths.push_back({section.right.Cell(),section.width});
    }
    for (std::size_t i=1; i+1<walk.size(); ++i) {
        if ((i-1)%5 && i!=junction) continue;
        const auto at=walk[i].Cell();
        if (map.Contains(at)) river.course.push_back(at);
    }
    if (!river.course.empty()) {
        if (!map.Contains(walk.front().Cell()))
            river.openMouths.emplace(river.course.front(),walk[1].Cell());
        if (!map.Contains(walk.back().Cell()))
            river.openMouths.emplace(river.course.back(),walk[walk.size()-2].Cell());
    }
    return river;
}
}

WaterBody SurveyRiverPath(const HeightField& map,std::span<const GuidePosition> path,
    int area,std::uint32_t seed)
{
    if (path.size()<4) return {};
    std::vector<Position> walk{path.front(),path[1]};
    double length=0.,station=1.;
    for (std::size_t i=2;i+1<path.size();++i) {
        const double step=Distance(path[i-1],path[i]);
        while (station<length+step) {
            walk.push_back(path[i-1]+(path[i]-path[i-1])*((station-length)/step));
            ++station;
        }
        length+=step;
    }
    if (length<8.) return {};
    if (Distance(walk.back(),path[path.size()-2])<.5) walk.pop_back();
    walk.push_back(path[path.size()-2]);
    walk.push_back(path.back());
    const int width=std::max(4,int(std::round(area/length)));
    if (!map.symmetry.Enabled()) {
        // A free mouth has no prescribed image. Leave room for both
        // lips on the side it actually reaches. Translate the lip along
        // that side and taper the displacement into the original bend.
        // This prevents the outer bank clipping a one-cell corner.
        const double run=std::min(length*.45,3.*width+2.*ShoreClearance);
        for (bool back:{false,true}) {
            const auto point=[&](std::size_t i)->Position& {return walk[back ? walk.size()-1-i : i];};
            const auto tip=point(0).Cell();
            const double u=tip.x-tip.y,v=tip.x+tip.y-map.Extent();
            const bool lateral=map.Width()-std::abs(u)<map.Height()-std::abs(v);
            const double side=lateral ? map.Height() : map.Width();
            const double limit=side-std::min(.32*side,width+2.*ShoreClearance);
            const double along=lateral ? v : u;
            // An integral displacement preserves the parity of the two
            // samples straddling the diagonal clip, including half ties.
            const double shift=std::round(.5*(std::clamp(along,-limit,limit)-along));
            const Position change{shift,lateral ? shift : -shift};
            for (std::size_t i=0;shift && i<walk.size() && i<run;++i) {
                const double t=i>1 ? (i-1)/run : 0.;
                point(i)=point(i)+change*(1.-t*t*(3.-2.*t));
            }
        }
    }
    auto body=GuideFromWalk(map,walk,width,seed,area,ValleyProfile::Local);
    body.reversible=map.symmetry.Enabled();
    return body;
}

double SpringBend(double length,int width)
{
    return std::min(length*.06,width*.6);
}

WaterBody PlanSpringRiver(const HeightField& map,int width,std::uint32_t seed,Point source,Point mouth)
{
    const auto start=Center(source);
    const auto delta=Center(mouth)-start;
    const int length=int(std::lround(Distance(start,Center(mouth))));
    if (length<2) return {};
    const auto normal=Position{-delta.y,delta.x}*(1./length);
    const auto phase=std::numbers::pi*(seed%512)/256.;
    std::vector<Position> walk;
    for (int i=-1; i<=length+1; ++i) {
        const double t=double(i)/length;
        const double meander=std::sin(t*std::numbers::pi)*std::sin(3*std::numbers::pi*t+phase);
        walk.push_back(start+delta*t+normal*(meander*SpringBend(length,width)));
    }
    auto river=GuideFromWalk(map,walk,width,seed);
    river.course.clear();
    river.openMouths.clear();
    for (int i=1;i<=length+1;++i) river.course.push_back(walk[i].Cell());
    return river;
}

WaterBody PlanRiverReach(const HeightField& map,int width,std::uint32_t seed,Point source,Point mouth,
    std::span<const Point> via,int area,ValleyProfile profile,RiverDestination destination,
    std::vector<RegionSpan>* margins)
{
    const bool split=destination==RiverDestination::ThroughJunction;
    if (split && via.empty()) throw std::logic_error("missing surveyed river junction");
    // Limit lateral drift where neighbouring courses or complete home
    // orbits share the banks. Keep the longitudinal noise and let the
    // normal bend and width surveys work on the constrained centreline.
    const auto confine=[&](auto& points,Point start,Point finish) {
        if (profile!=ValleyProfile::CentralPool && profile!=ValleyProfile::UpperPool) return;
        const auto a=Center(start),b=Center(finish);
        const auto side=Position{a.y-b.y,b.x-a.x}*(1./std::max(1.,Distance(a,b)));
        constexpr double room=3.;
        for (auto& p:points) {
            const auto d=p-a;
            const auto lateral=d.x*side.x+d.y*side.y;
            p=p+side*(room*std::tanh(lateral/room)-lateral);
        }
    };
    auto walk=WalkToJunction(map,source,split ? via.front() : mouth,width,seed,{},
        split ? via.first(0) : via,split ? RiverDestination::Basin : destination);
    if (walk.empty() || !BendLongReaches(map,walk,width,seed)) return {};
    confine(walk,source,split ? via.front() : mouth);
    std::size_t junction=0;
    if (split) {
        // Keep the actual junction on the symmetry axis. Only the ends
        // are fixed. Both reaches meander independently, then undergo
        // one bank survey and one width normalisation across the joint.
        auto lower=WalkToJunction(map,via.front(),mouth,width,seed,{},via.subspan(1),destination);
        if (lower.empty() || !BendLongReaches(map,lower,width,seed)) return {};
        confine(lower,via.front(),mouth);
        walk.pop_back();
        junction=walk.size()-1;
        walk.insert(walk.end(),lower.begin()+2,lower.end());
    }
    auto river=GuideFromWalk(map,walk,width,seed,area,profile,junction,destination==RiverDestination::Basin,margins);
    if (destination==RiverDestination::Basin && !river.course.empty() && river.course.back()!=mouth)
        river.course.push_back(mouth);
    return river;
}

WaterBody PlanWindingRiver(const HeightField& map,int width,int water,bool surveyLongBend,
    std::uint32_t seed,int edge,int terminalLength)
{
    std::mt19937 random(seed);
    const Point inlet=RiverInlet(map,edge,random);
    const double inward=7*std::numbers::pi/4-edge*QuarterTurn;
    const double heading=SampleHeading(random,inward,std::numbers::pi/6,inward-QuarterTurn/2,inward+QuarterTurn/2);
    auto walk=WalkRiver(map,inlet,heading,width,water,surveyLongBend,seed,random,terminalLength);
    if (!BendLongReaches(map,walk,width,seed)) return {};
    auto river=GuideFromWalk(map,walk,width,seed);
    if (terminalLength && !river.course.empty() && river.course.back()!=walk.back().Cell())
        river.course.push_back(walk.back().Cell());
    return river;
}

WaterBody PlanWindingTributary(const HeightField& map,int width,std::uint32_t seed,
    Point inlet,Point target,std::span<const Point> trunk,std::span<const Point> via,int area,ValleyProfile profile)
{
    auto walk=WalkToJunction(map,inlet,target,width,seed,trunk,via);
    if (!BendLongReaches(map,walk,width,seed)) return {};
    auto branch=GuideFromWalk(map,walk,width,seed,area,profile);
    if (!branch.course.empty() && branch.course.back()!=walk.back().Cell()) branch.course.push_back(walk.back().Cell());
    return branch;
}
}
