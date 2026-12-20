#include "RiverCourse.h"
#include "ContourEdit.h"
#include "../MapGenerator/MapGenLandformOutline.h"

#include <numbers>
#include <optional>
#include <random>
#include <set>

namespace NewGenerator
{
namespace
{
constexpr double QuarterTurn=std::numbers::pi/2;
constexpr int ReachStart=11, ReachEnd=73;

struct Position {
    double x,y;
    Position operator+(Position other) const { return {x+other.x,y+other.y}; }
    Position operator-(Position other) const { return {x-other.x,y-other.y}; }
    Position operator*(double amount) const { return {x*amount,y*amount}; }
    Point Cell() const { return {static_cast<int>(std::floor(x)),static_cast<int>(std::floor(y))}; }
};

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

std::vector<Position> WalkToJunction(const HeightField& map,Point inlet,Point target,
    int width,std::uint32_t seed,std::span<const Point> trunk)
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
    double heading=initial;
    std::vector<Position> walk{at-DirectionAt(initial)*(width/2+8)};
    for (int step=0; step<maximum && map.Contains(at.Cell()); ++step) {
        walk.push_back(at);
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
        if (step>5) {
            heading=SampleHeading(random,heading,QuarterTurn/5,low,high);
            const auto delta=destination-at;
            const double aimed=initial+std::remainder(std::atan2(-delta.y,delta.x)-initial,4*QuarterTurn);
            const double weight=Distance(at,destination)<2*window ? .32 : .10;
            heading=std::lerp(heading,std::clamp(aimed,low,high),weight);
        }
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
        const auto displace=[&](int i,int side) {
            const double t=std::sin(std::numbers::pi*i/reach);
            return window[i]+normal*(side*amplitude*t*t);
        };
        const auto bank=normal*(width*.5+3);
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

struct RiverSection { Position left,right; int width; };

std::vector<RiverSection> SurveyBanks(const std::vector<Position>& course,int width,std::uint32_t seed)
{
    const MapGenLandformOutline::RiverBanks banks(seed);
    const int last=static_cast<int>(course.size())-1;
    std::vector<RiverSection> sections;
    for (int i=0; i<=last; ++i) {
        const auto heading=course[std::min(last,i+4)]-course[std::max(0,i-4)];
        const double length=std::hypot(heading.x,heading.y);
        const auto across=Position{-heading.y,heading.x}*(1./length);
        const int along=std::clamp(i-1,0,last-2);
        const auto section=banks.At(static_cast<int>(std::lround(SectionWidth(along,width,seed))),along);
        sections.push_back({course[i]-across*(section.left+.5),course[i]+across*(section.cells-section.left-.5),section.cells});
    }
    return sections;
}

std::vector<Contour> QuantizeBanks(const HeightField& map,const std::vector<RiverSection>& sections,std::uint32_t seed)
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
    VaryDiagonalRuns(rows,seed);
    auto rims=OutlineRegionSpans(rows,false);
    // Intersecting bank sections can surround a sub-tile gap. A river
    // survey owns no islands yet, so omit tiny inner loops at the source.
    std::erase_if(rims,[](const Contour& rim) {
        return TwiceDirectedArea(rim.Edges())>0 && IsDiscardableClosedLoop(rim);
    });
    return rims;
}
WaterBody GuideFromWalk(const HeightField& map,const std::vector<Position>& walk,int width,std::uint32_t seed)
{
    WaterBody river{WaterKind::River,{},{},{},{},{}};
    if (walk.empty()) return river;
    const auto sections=SurveyBanks(walk,width,seed);
    river.rims=QuantizeBanks(map,sections,seed);
    for (const auto& section : sections) {
        river.bankWidths.push_back({section.left.Cell(),section.width});
        river.bankWidths.push_back({section.right.Cell(),section.width});
    }
    for (std::size_t i=1; i+1<walk.size(); i+=5) {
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
        walk.push_back(start+delta*t+normal*(meander*std::min(length*.06,width*.6)));
    }
    auto river=GuideFromWalk(map,walk,width,seed);
    river.course.clear();
    river.openMouths.clear();
    for (int i=1;i<=length+1;++i) river.course.push_back(walk[i].Cell());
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
    Point inlet,Point target,std::span<const Point> trunk)
{
    auto walk=WalkToJunction(map,inlet,target,width,seed,trunk);
    if (!BendLongReaches(map,walk,width,seed)) return {};
    auto branch=GuideFromWalk(map,walk,width,seed);
    if (!branch.course.empty() && branch.course.back()!=walk.back().Cell()) branch.course.push_back(walk.back().Cell());
    return branch;
}
}
