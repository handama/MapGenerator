#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

namespace MapGenMacroTerrain
{
using Point = std::pair<double,double>;

inline constexpr int MaximumSimpleReach=30;
inline constexpr int FullToleranceReach=125;

struct Reach {
    std::size_t first, last;
    double length;
    bool circular;
    Point measuredStart{}, measuredEnd{};
    double residual=0, tolerance=0;
};

inline double Distance(Point a,Point b)
{
    const double x=b.first-a.first,y=b.second-a.second;
    return std::sqrt(x*x+y*y);
}

// Different readers can enter a ring at different pieces or walk it in the
// opposite direction. Start native measurements at the same map position.
inline void OrderNativePath(std::vector<Point>& path,bool closed)
{
    if (path.size()<2) return;
    if (!closed) {
        if (path.back()<path.front()) std::reverse(path.begin(),path.end());
        return;
    }
    path.pop_back();
    std::rotate(path.begin(),std::min_element(path.begin(),path.end()),path.end());
    if (path.size()>2 && path.back()<path[1]) std::reverse(path.begin()+1,path.end());
    path.push_back(path.front());
}

struct Fit {
    double line, circle, chord, arcLength=0, angle=0, arcProgress=0;
};

struct FitModel {
    Fit measures;
    std::optional<Point> center;
};

inline FitModel FitWindow(double count,Point mean,double xx,double xy,double yy,double xr,double yr,double chord)
{
    const double difference=xx-yy;
    const double lineVariance=(std::max)(0.,(xx+yy-std::sqrt(difference*difference+4*xy*xy))/(2*count));
    Fit result{std::sqrt(lineVariance),std::numeric_limits<double>::infinity(),chord};
    const double determinant=xx*yy-xy*xy;
    if (determinant<=1e-7*(xx+yy)*(xx+yy)) return {result,{}};
    const double cx=mean.first+(yy*xr-xy*yr)/(2*determinant);
    const double cy=mean.second+(xx*yr-xy*xr)/(2*determinant);
    return {result,Point{cx,cy}};
}

inline FitModel FitModelToWindow(const Point* first,const Point* last)
{
    Point mean{};
    for (auto p=first; p!=last; ++p) { mean.first+=p->first; mean.second+=p->second; }
    const double count=static_cast<double>(last-first);
    mean.first/=count;
    mean.second/=count;
    double xx=0, xy=0, yy=0, xr=0, yr=0;
    for (auto p=first; p!=last; ++p) {
        const double x=p->first-mean.first, y=p->second-mean.second, squared=x*x+y*y;
        xx+=x*x; xy+=x*y; yy+=y*y; xr+=x*squared; yr+=y*squared;
    }
    return FitWindow(count,mean,xx,xy,yy,xr,yr,Distance(*first,last[-1]));
}

// Scan tests many overlapping windows of the same sampled course.
// Translate once and accumulate its moments so each fit reuses that work.
struct CourseMoments {
    double x=0,y=0,xx=0,xy=0,yy=0,xr=0,yr=0;
    double weight=0, fourth=0;

    void Append(Point at,Point origin,double mass)
    {
        const double u=at.first-origin.first,v=at.second-origin.second,rr=u*u+v*v;
        x+=mass*u; y+=mass*v; xx+=mass*u*u; xy+=mass*u*v; yy+=mass*v*v; xr+=mass*u*rr; yr+=mass*v*rr;
        weight+=mass;
        fourth+=mass*rr*rr;
    }

    FitModel FitSince(const CourseMoments& first,Point origin,double chord) const
    {
        const double count=weight-first.weight;
        const double sx=x-first.x,sy=y-first.y;
        const double mx=sx/count,my=sy/count;
        const double axx=xx-first.xx,ayy=yy-first.yy,axy=xy-first.xy;
        const double cxx=axx-sx*mx,cyy=ayy-sy*my,cxy=axy-sx*my;
        const double cxr=xr-first.xr-mx*(axx+ayy)-2*(mx*cxx+my*cxy);
        const double cyr=yr-first.yr-my*(axx+ayy)-2*(mx*cxy+my*cyy);
        return FitWindow(count,{origin.first+mx,origin.second+my},cxx,cxy,cyy,cxr,cyr,chord);
    }

    // A residual test for unit grid paths. Let r be the distance to
    // the fitted centre. Var(r^2) is available from the fourth moment.
    // If the radial RMS error is at most L, every sample is within
    // sqrt(2w)*L of the mean (each has mass >= 1/2). Using mean(r)^2
    // instead of mean(r^2) can only increase the squared error.
    bool ExceedsCircleLimit(const CourseMoments& base,Point origin,Point center,double limit) const
    {
        const double w=weight-base.weight;
        const double u=center.first-origin.first,v=center.second-origin.second;
        // Quarter-cell samples give fourth moments in units of 1/512.
        // Within this bound the prefix and its subtraction are exact.
        if (fourth>=0x1p43 || w>201 || std::abs(u)>1024 || std::abs(v)>1024) return false;
        const double a=xx-base.xx,b=xy-base.xy,c=yy-base.yy;
        const double sum=a+c-2*(u*(x-base.x)+v*(y-base.y));
        const double variance=fourth-base.fourth-4*(u*(xr-base.xr)+v*(yr-base.yr))
            +4*(u*u*a+2*u*v*b+v*v*c)-sum*sum/w;
        const double rms=std::sqrt((std::max)(0.,sum/w+u*u+v*v));
        const double scale=2*rms+std::sqrt(2*w)*limit;
        // Retain a margin for rounding when large translated terms
        // cancel. All borderline fits still use the measured radii.
        return variance>w*limit*limit*scale*scale+256;
    }
};

inline double TurnAt(Point from,Point to,Point center)
{
    const double u=from.first-center.first, v=from.second-center.second;
    const double x=to.first-center.first, y=to.second-center.second;
    return std::atan2(u*y-v*x,u*x+v*y);
}

inline void MeasureCircle(FitModel& model,const Point* first,const Point* last,double residualLimit,
    const double* masses=nullptr,double weight=0)
{
    if (!model.center) return;
    const auto center=*model.center;
    auto& result=model.measures;
    const auto size=last-first;
    const double count=masses ? weight : static_cast<double>(size);
    if (std::isfinite(residualLimit) && size>=20) {
        double mean=0,variance=0;
        double seen=0;
        for (std::ptrdiff_t i=0; i<size; i+=size/8) {
            const double radius=Distance(first[i],center);
            const double error=radius-mean;
            const double mass=masses ? masses[i] : 1.;
            seen+=mass;
            mean+=error*mass/seen;
            variance+=mass*error*(radius-mean);
            if (variance>count*residualLimit*residualLimit) return;
        }
    }
    double radius=0, squaredRadii=0;
    for (auto p=first; p!=last; ++p) {
        const double x=p->first-center.first, y=p->second-center.second;
        const double squared=x*x+y*y;
        const double mass=masses ? masses[p-first] : 1.;
        radius+=mass*std::sqrt(squared);
        squaredRadii+=mass*squared;
    }
    radius/=count;
    result.circle=std::sqrt((std::max)(0.,squaredRadii/count-radius*radius));
    if (result.circle>residualLimit) return;
    double turn=0, totalTurn=0;
    for (auto p=first+1; p!=last; ++p) {
        const double step=TurnAt(p[-1],*p,center);
        turn+=step;
        totalTurn+=std::abs(step);
    }
    result.angle=std::abs(turn);
    result.arcLength=radius*result.angle;
    result.arcProgress=totalTurn>0 ? result.angle/totalTurn : 0.;
}

inline Fit FitLineAndCircle(const Point* first,const Point* last,
    double circleLimit=std::numeric_limits<double>::infinity())
{
    auto model=FitModelToWindow(first,last);
    MeasureCircle(model,first,last,circleLimit);
    return model.measures;
}

// Radial fit for a plausible arc. The net turn accumulates as a normalised
// complex product of consecutive radius vectors, so no per-step atan2 is
// needed; total turning is measured only when the arc can still qualify.
inline bool MeasureArc(FitModel& model,const Point* first,const Point* last,double residualLimit,
    const double* masses,double weight,double minTurn,double maxTurn,double minLength)
{
    if (!model.center) return false;
    const auto center=*model.center;
    auto& result=model.measures;
    const auto size=last-first;
    const double count=masses ? weight : static_cast<double>(size);
    if (std::isfinite(residualLimit) && size>=20) {
        double mean=0,variance=0,seen=0;
        for (std::ptrdiff_t i=0; i<size; i+=size/8) {
            const double radius=Distance(first[i],center);
            const double error=radius-mean;
            const double mass=masses ? masses[i] : 1.;
            seen+=mass;
            mean+=error*mass/seen;
            variance+=mass*error*(radius-mean);
            if (variance>count*residualLimit*residualLimit) return false;
        }
    }
    double radius=0, squaredRadii=0;
    for (auto p=first; p!=last; ++p) {
        const double x=p->first-center.first, y=p->second-center.second;
        const double squared=x*x+y*y;
        const double mass=masses ? masses[p-first] : 1.;
        radius+=mass*std::sqrt(squared);
        squaredRadii+=mass*squared;
    }
    radius/=count;
    result.circle=std::sqrt((std::max)(0.,squaredRadii/count-radius*radius));
    if (result.circle>residualLimit) return false;
    double px=first->first-center.first, py=first->second-center.second;
    double qx=1, qy=0;
    int wraps=0;
    bool shortSteps=true;
    for (auto p=first+1; p!=last; ++p) {
        const double x=p->first-center.first, y=p->second-center.second;
        const double dot=px*x+py*y, cross=px*y-py*x;
        shortSteps&=dot>0;
        const double length=std::sqrt(dot*dot+cross*cross);
        if (length>0) {
            const double nx=(qx*dot-qy*cross)/length, ny=(qx*cross+qy*dot)/length;
            if (qy>=0 && ny<0 && nx<0) ++wraps;
            else if (qy<0 && ny>=0 && nx<0) --wraps;
            qx=nx; qy=ny;
        }
        px=x; py=y;
    }
    const double sweep=std::atan2(qy,qx)+wraps*2*std::numbers::pi;
    result.angle=std::abs(sweep);
    result.arcLength=radius*result.angle;
    if (!(result.angle>=minTurn && result.angle<=maxTurn && result.arcLength>minLength)) return false;
    // Total turn equals the absolute net sweep plus twice the turn
    // against it. A monotone arc therefore needs no per-step atan2.
    double reverse=0;
    if (shortSteps) for (auto p=first+1; p!=last; ++p) {
        const double u=p[-1].first-center.first,v=p[-1].second-center.second;
        const double x=p->first-center.first,y=p->second-center.second;
        const double cross=u*y-v*x;
        if (sweep>0 ? cross<0 : cross>0) reverse+=std::abs(std::atan2(cross,u*x+v*y));
    }
    double totalTurn=result.angle+2*reverse;
    // Use the direct sum on degenerate steps and near the acceptance
    // threshold, where the order of floating-point addition can matter.
    if (!shortSteps || std::abs(result.angle-.90*totalTurn)<1e-8) {
        totalTurn=0;
        for (auto p=first+1; p!=last; ++p) totalTurn+=std::abs(TurnAt(p[-1],*p,center));
    }
    result.arcProgress=totalTurn>0 ? result.angle/totalTurn : 0.;
    return true;
}

struct SimpleFit {
    double length, residual, tolerance;
    bool circular;
};

inline double ResidualLimit(double length,bool circular)
{
    const double share=std::clamp((length-MaximumSimpleReach)/(FullToleranceReach-MaximumSimpleReach),0.,1.);
    return circular ? .32+.43*share : .40+1.40*share;
}

// Fitted length excludes little zigzags. A longer reach can visually remain
// monotonous with greater lateral departures than a shorter one.
inline std::optional<SimpleFit> SimpleReach(const Point* first,const Point* last,FitModel model,
    const double* masses,double weight,bool guide=false,const CourseMoments* sums=nullptr,Point origin={})
{
    const auto& fit=model.measures;
    // A small local zigzag should not mask a long, nearly uniform
    // alignment. Leave extra room for the guide to change direction
    // before fitting individual native pieces to it.
    const double margin=guide ? std::clamp((fit.chord-45.)*.026,0.,2.1) : 0.;
    const double lineLimit=ResidualLimit(fit.chord,false)+margin;
    if (fit.chord>MaximumSimpleReach && fit.line<=lineLimit) return SimpleFit{fit.chord,fit.line,lineLimit,false};
    constexpr double minArcTurn=.28, maxArcTurn=2.8;
    if (!model.center) return {};
    // An admissible arc turns less than pi, so its endpoints already bound
    // the net turn. Only plausible circles need an ordered radial scan.
    const auto [cx,cy]=*model.center;
    const double a=first->first-cx,b=first->second-cy,x=last[-1].first-cx,y=last[-1].second-cy;
    const double radii=std::sqrt((a*a+b*b)*(x*x+y*y));
    const double dot=a*x+b*y;
    static const double closest=std::cos(minArcTurn-1e-8), widest=std::cos(maxArcTurn+1e-8);
    if (dot>radii*closest || dot<radii*widest) return {};
    const auto limit=ResidualLimit(FullToleranceReach,true)+.5*margin;
    if (sums && sums[last-first].ExceedsCircleLimit(*sums,origin,*model.center,limit)) return {};
    if (!MeasureArc(model,first,last,limit,masses,weight,
        minArcTurn,maxArcTurn,MaximumSimpleReach)) return {};
    const double arcLimit=ResidualLimit(fit.arcLength,true)+.5*margin;
    if (fit.arcProgress>=.90 && fit.circle<=arcLimit)
        return SimpleFit{fit.arcLength,fit.circle,arcLimit,true};
    return {};
}

enum class ReachStarts { Disjoint, All };

// Local edits need the number of violating starts, up to through + 1.
// Count one witness per start. When the same edit also needs the
// disjoint report, extend only the visible fits while counting all
// intersecting starts. A capped-out report is incomplete.
struct ReachCount {
    std::size_t through,found=0;
    bool disjoint=false;
};

// The descending scan probes every standard span between two failures.
// Compare each splice with the original guide. Reuse a successful fit
// only if the entire descending search and the accepted extension are
// unchanged. Its next endpoint must still be tested in the new guide.
struct RejectedWindows {
    struct Row {
        std::size_t shortest=0,longest=0,probe=0,accepted=0,witness=0;
        SimpleFit fit{};
    };
    std::vector<Point> points;
    std::vector<Row> rows;
    bool closed=false,guide=false;

    // Prefix subtraction must give the same moments even if a splice
    // shifted this window in the suffix. In quarter-cell coordinates and
    // half-unit masses, every term is dyadic. 4*n*d^3 bounds even the
    // absolute sum of the two cubic terms in scaled integer units.
    static bool Exact(const std::vector<Point>& smooth)
    {
        double d=1;
        for (auto [x,y] : smooth) {
            const auto u=4*(x-smooth[0].first),v=4*(y-smooth[0].second);
            if (std::trunc(u)!=u || std::trunc(v)!=v) return false;
            d=(std::max)({d,std::abs(u),std::abs(v)});
        }
        return 4.*smooth.size()*d*d*d < std::ldexp(1.,std::numeric_limits<double>::digits-1);
    }
};

// Closed chains repeat their first point at the end. Returned indices are
// in input order and may cross that seam.
inline std::vector<Reach> Scan(const std::vector<Point>& path,bool closed,std::size_t verifiedThrough=0,
    bool stopAtFirst=false,bool guide=false,ReachStarts starts=ReachStarts::Disjoint,
    RejectedWindows* history=nullptr,ReachCount* tally=nullptr)
{
    constexpr std::size_t detailedWindow=48, longWindow=200, longStride=6;
    if (tally) tally->found=0;
    std::vector<Reach> reaches;
    if (path.size()<2) return reaches;
    std::vector<double> vertices(path.size());
    for (std::size_t i=1; i<path.size(); ++i) vertices[i]=vertices[i-1]+Distance(path[i-1],path[i]);
    const double fullLength=vertices.back();
    if (fullLength<=MaximumSimpleReach) return reaches;

    std::vector<Point> samples;
    std::vector<double> stations;
    std::vector<std::size_t> source;
    const auto capacity=(path.size()-1)*(closed ? 2 : 1)+1;
    samples.reserve(capacity);
    stations.reserve(capacity);
    source.reserve(capacity);
    // Subdivide each geometric segment in place. Reversing or extending
    // the chain preserves the samples on already paved segments.
    for (std::size_t edge=0; edge+1<path.size(); ++edge) {
        const double length=vertices[edge+1]-vertices[edge];
        const int divisions=static_cast<int>(std::ceil(length-1e-8));
        for (int division=0; division<divisions; ++division) {
            const double fraction=static_cast<double>(division)/divisions;
            const auto [x,y]=path[edge];
            const auto [nextX,nextY]=path[edge+1];
            samples.emplace_back(x+(nextX-x)*fraction,y+(nextY-y)*fraction);
            stations.push_back(vertices[edge]+length*fraction);
            source.push_back(edge);
        }
    }
    const auto sampleCount=samples.size();
    samples.push_back(path.back());
    stations.push_back(fullLength);
    source.push_back(path.size()-1);
    if (closed) {
        // Keep a full turn available, including extensions of seam windows.
        for (std::size_t i=1; i<=sampleCount; ++i) {
            const auto point=samples[i];
            const auto index=source[i]+path.size()-1;
            samples.push_back(point);
            stations.push_back(fullLength+stations[i]);
            source.push_back(index);
        }
    }
    // Suppress the fine grid staircase. Sustained bends still contribute
    // their full lateral departure after this three-sample filter.
    std::vector<Point> smooth;
    smooth.reserve(samples.size());
    for (std::size_t i=0; i<samples.size(); ++i) {
        const auto [x,y]=samples[i];
        const auto [px,py]=samples[i ? i-1 : closed ? sampleCount-1 : 0];
        const auto [nx,ny]=samples[i+1<samples.size() ? i+1 : i];
        smooth.emplace_back((px+2*x+nx)/4,(py+2*y+ny)/4);
    }
    const auto course=smooth.data();
    std::vector<CourseMoments> moments;
    std::vector<double> masses;
    moments.reserve(smooth.size()+1);
    masses.reserve(smooth.size());
    CourseMoments sum;
    moments.push_back(sum);
    for (std::size_t i=0; i<smooth.size(); ++i) {
        const auto prev=i ? stations[i-1] : closed ? stations[sampleCount-1]-fullLength : 0.;
        const auto next=i+1<stations.size() ? stations[i+1] : stations[i];
        const double mass=.5*(next-prev);
        masses.push_back(mass);
        sum.Append(smooth[i],smooth.front(),mass);
        moments.push_back(sum);
    }
    bool unit=history && !verifiedThrough && !stopAtFirst;
    if (unit) for (std::size_t i=0; i<=sampleCount; ++i) {
        if (stations[i]!=static_cast<double>(i)) { unit=false; break; }
    }
    const bool exact=unit && (!closed || path.front()==path.back()) && RejectedWindows::Exact(smooth);
    bool record=false;
    std::size_t prefix=0,suffix=0;
    if (exact) {
        const auto n=sampleCount+(closed ? 0 : 1);
        if (history->rows.empty()) {
            if (!tally) {
                record=true;
                history->closed=closed;
                history->guide=guide;
                history->points.assign(smooth.begin(),smooth.begin()+n);
                history->rows.resize(sampleCount);
            }
        } else if (closed==history->closed && guide==history->guide && smooth.front()==history->points.front()) {
            const auto& old=history->points;
            const auto common=(std::min)(n,old.size());
            // For open guides the first and last samples carry half
            // mass. Match them only to the corresponding endpoint.
            const auto limit=common-(closed ? 0 : 1);
            while (prefix<limit && smooth[prefix]==old[prefix]) ++prefix;
            while (suffix<limit && smooth[n-1-suffix]==old[old.size()-1-suffix]) ++suffix;
        }
    }
    const auto simple=[&](std::size_t first,std::size_t end) -> std::optional<SimpleFit> {
        const double chord=Distance(smooth[first],smooth[end]);
        if (chord<20) return {};
        return SimpleReach(course+first,course+end+1,
            moments[end+1].FitSince(moments[first],smooth.front(),chord),
            masses.data()+first,moments[end+1].weight-moments[first].weight,guide,
            exact ? &moments[first] : nullptr,smooth.front());
    };
    const auto verifiedStation=vertices[verifiedThrough];
    const auto firstWindow=!closed && verifiedStation>longWindow+3
        ? static_cast<std::size_t>(std::lower_bound(stations.begin(),stations.end(),verifiedStation-longWindow-3)-stations.begin()) : 0;
    // A previous solve already checked windows ending before this point.
    // Keep the two samples near the join, where smoothing can still change.
    const double changedSince=!closed && verifiedThrough ? verifiedStation-2. : 0.;
    std::size_t reportFrom=firstWindow;
    for (std::size_t i=firstWindow; i<sampleCount;) {
        const bool report=!tally || (tally->disjoint && i>=reportFrom);
        const std::size_t endLimit=closed ? i+sampleCount : sampleCount;
        const auto station=stations[i];
        if (stations[endLimit]-station<MaximumSimpleReach) break;
        std::optional<SimpleFit> fit;
        const auto endAt=[&](double length,std::size_t through) {
            return static_cast<std::size_t>(std::upper_bound(stations.begin()+i,stations.begin()+through+1,
                station+length)-stations.begin()-1);
        };
        RejectedWindows::Row prior;
        const auto probe=(std::min)(longWindow,endLimit-i);
        const auto reuse=[&](const RejectedWindows::Row& row,std::size_t through) {
            // The first accepted probe suffices even if the splice has
            // changed the part of the arc beyond that witness.
            if (!report && row.witness && row.witness<=through && row.probe==probe) {
                fit=row.fit;
                prior.accepted=row.witness;
                return;
            }
            if (row.accepted && row.probe==probe && (std::max)(probe,row.accepted)<=through) {
                fit=row.fit;
                prior.accepted=row.accepted;
            }
        };
        if (i<prefix) {
            prior=history->rows[i];
            reuse(prior,prefix-1-i);
            prior.longest=(std::min)(prior.longest,prefix-1-i);
        }
        if (suffix && i+suffix>=sampleCount+(closed ? 0 : 1)) {
            const auto row=history->rows[history->rows.size()-(sampleCount-i)];
            // Closed windows may continue through the matching prefix.
            const auto through=sampleCount-i+(closed ? prefix : 1)-1;
            reuse(row,through);
            if (!fit && (std::min)(row.longest,through)>prior.longest) {
                prior=row;
                prior.longest=(std::min)(prior.longest,through);
            }
        }
        std::size_t end=unit ? (std::min)(i+longWindow,endLimit) : endAt(longWindow,endLimit);
        // Start at long spans. A 100-cell bank can pass the longer limit
        // even when every shorter window through its bends fails the fit.
        if (fit) end=i+prior.accepted;
        while (!fit) {
            if (stations[end]<changedSince) break;
            auto span=end-i;
            // The first window on a short tail can have an arbitrary
            // length. Reuse the descending run only at a standard span.
            if (span>=prior.shortest && span<=prior.longest &&
                (span<=detailedWindow || span==longWindow || (span-detailedWindow)%longStride==0)) {
                end=i+prior.shortest;
            } else {
                fit=simple(i,end);
                if (fit) break;
                if (record) {
                    auto& row=history->rows[i];
                    row.shortest=span;
                    if (!row.longest) row.longest=span;
                }
            }
            if (stations[end-1]-station<MaximumSimpleReach) break;
            if (unit) {
                span=end-i;
                end=span>detailedWindow ? i+detailedWindow+(span-detailedWindow-1)/longStride*longStride : end-1;
                continue;
            }
            const double length=stations[end]-station;
            const auto stride=(std::max)(0.,std::floor((length-detailedWindow-1e-8)/longStride));
            // At a stride boundary, subtraction may round above the
            // threshold while addition rounds back to this same station.
            // The current endpoint has already failed. Exclude it.
            end=length>detailedWindow ? endAt(detailedWindow+stride*longStride,end-1) : end-1;
        }
        if (!fit) { ++i; continue; }
        if (tally) {
            if (++tally->found>tally->through) break;
            if (!report) { ++i; continue; }
        }
        if (record) history->rows[i].witness=end-i;
        if (stopAtFirst) {
            reaches.push_back({source[i],source[end],fit->length,fit->circular,smooth[i],smooth[end],fit->residual,fit->tolerance});
            break;
        }
        while (end<endLimit) {
            const auto extended=simple(i,end+1);
            if (!extended) break;
            fit=extended;
            ++end;
        }
        if (record) {
            auto& row=history->rows[i];
            row.probe=probe;
            row.accepted=end-i;
            row.fit=*fit;
        }
        reaches.push_back({source[i],(std::min)(source[end]+1,path.size()-1+(closed ? path.size()-1 : 0)),
            fit->length,fit->circular,smooth[i],smooth[end],fit->residual,fit->tolerance});
        // A report needs distinct examples. A local edit needs every
        // violating start, including ones hidden behind an earlier fit.
        reportFrom=end;
        i=starts==ReachStarts::All || tally ? i+1 : end;
    }
    return reaches;
}
}
