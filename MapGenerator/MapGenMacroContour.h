#pragma once
#include "MapGenControls.h"
#include "MapGenPathStyle.h"
#include <complex>
#include <memory>
#include <type_traits>

// Production screening for the existing shape fitter. A window is sampled in
// map cells, so subdividing an image or crossing a wide ramp does not give it
// extra votes. The exhaustive Python report remains the review measurement.
namespace MapGenMacroContour {
    using Point = std::pair<double,double>;
    using Vector = std::complex<double>;
    struct FitLimits {
        int sustainedLength = 40;
        double resumedArm = 14.;

        constexpr FitLimits() = default;
        explicit constexpr FitLimits(double detail)
            // A full high-wave contour starts screening at 12 cells.
            // Use the positive slider range so this endpoint is independent
            // of the amount by which it boosts the other style controls.
            : sustainedLength(static_cast<int>(40.5 -
                  (detail>0. ? 28.*detail/MapGenControls::WaveRange::MaxDetail : 14.*detail))),
              resumedArm(14.-2.*detail) {}
    };
    using PieceKey=std::array<int,4>; // Origin X/Y, native tile and bottom datum.
    struct NativeChain {
        std::vector<Point> points; // Closed chains store the first vertex only once.
        bool closed=false;
        std::vector<PieceKey> nativePieces;
    };
    struct NativeSite {
        std::pair<int,int> center;
        double severity=0;
        std::vector<PieceKey> pieces;
        std::shared_ptr<NativeChain> chain;
    };

    // An editable dry or wet strip ends at an obstacle such as a ramp.
    // The measured chain continues across its actual middle tread. Find
    // the old port sequence exactly, in either direction and across the
    // closed seam. A nearby parallel bank cannot supply this context.
    struct NativeInterval {
        int first=-1,edges=0;
        bool reversed=false;
    };
    inline NativeInterval Locate(const NativeChain& chain,const std::vector<Point>& strip)
    {
        const int size=static_cast<int>(chain.points.size()), count=static_cast<int>(strip.size());
        if(count<2 || count>size+(chain.closed?1:0)) return {};
        for(int i=0;i<size;++i) for(bool reversed:{false,true}) {
            if(!chain.closed && i+count>size) continue;
            if(chain.points[i]!=(reversed?strip.back():strip.front())) continue;
            int k=1;
            while(k<count && chain.points[(i+k)%size]==strip[reversed?count-1-k:k]) ++k;
            if(k==count) return {i,count-1,reversed};
        }
        return {};
    }
    inline void Replace(NativeChain& chain,NativeInterval interval,std::vector<Point> replacement)
    {
        if(interval.reversed) std::reverse(replacement.begin(),replacement.end());
        auto& points=chain.points;
        if(chain.closed) {
            std::rotate(points.begin(),points.begin()+interval.first,points.end());
            interval.first=0;
            if(interval.edges==static_cast<int>(points.size())) {
                replacement.pop_back();
                points.swap(replacement);
                return;
            }
        }
        const auto begin=points.begin()+interval.first;
        const auto pos=points.erase(begin,begin+interval.edges);
        points.insert(pos,replacement.begin(),replacement.end()-1);
    }
    struct Shoulders {
        std::vector<Point> prefix,suffix;
        bool closed=false;
        std::vector<Point> With(const std::vector<Point>& strip) const {
            auto result=prefix;
            result.insert(result.end(),strip.begin(),strip.end());
            result.insert(result.end(),suffix.begin(),suffix.end());
            return result;
        }
    };
    inline Shoulders Context(const NativeChain& chain,NativeInterval arc,double reach=40.)
    {
        Shoulders result;
        const int n=static_cast<int>(chain.points.size());
        int before=arc.first,after=(arc.first+arc.edges)%n;
        int available=chain.closed ? n-arc.edges : n-1-arc.edges;
        double left=0,right=0;
        // Alternate shoulders so a short loop is surveyed exactly once.
        // Long reaches receive a full 30-cell arm at each outer port.
        while(available>0) {
            const bool takeLeft=left<reach && (chain.closed || before>0);
            const bool takeRight=right<reach && (chain.closed || after+1<n);
            if(!takeLeft && !takeRight) break;
            if(takeLeft && (!takeRight || left<=right)) {
                const int peer=(before+n-1)%n;
                left+=std::hypot(chain.points[before].first-chain.points[peer].first,
                                 chain.points[before].second-chain.points[peer].second);
                result.prefix.push_back(chain.points[peer]);before=peer;
            } else {
                const int peer=(after+1)%n;
                right+=std::hypot(chain.points[after].first-chain.points[peer].first,
                                  chain.points[after].second-chain.points[peer].second);
                result.suffix.push_back(chain.points[peer]);after=peer;
            }
            --available;
        }
        std::reverse(result.prefix.begin(),result.prefix.end());
        if(arc.reversed) {
            result.prefix.swap(result.suffix);
            std::reverse(result.prefix.begin(),result.prefix.end());
            std::reverse(result.suffix.begin(),result.suffix.end());
        }
        result.closed=chain.closed && !available;
        return result;
    }

    // Decide whether a model resembles the path *before* length gives it
    // priority. A weak 50-cell elbow otherwise outranks a near-perfect
    // 20-cell bank. The native screen uses nine samples, so leave headroom
    // below the independent full-resolution review threshold of 80%.
    inline bool PlausibleFit(double severity,int span)
    {
        return severity>=.72*(span*span/900.);
    }

    // Screen a uniform nine-station model at tile resolution. Both the line
    // and circular sweep are free to translate, rotate and scale. Pinning
    // the model to the two end samples exaggerates ordinary native tile teeth.
    // Four-cell secants distinguish a genuinely changing bearing from jitter.
    inline double FitError(const std::array<Vector,9>& points, const std::array<Vector,9>& model, int lag)
    {
        double sum=0,peak=0,angleSum=0,anglePeak=0;
        for(size_t i=0;i<points.size();++i) {
            const double e=std::norm(points[i]-model[i]);
            sum+=e; peak=(std::max)(e,peak);
        }
        const double positional=sum/(9.*1.35*1.35)+peak/(2.6*2.6);
        if(positional>1.0) return positional; // Below all planning thresholds even with perfect bearings.
        for(int i=lag;i<9;++i) {
            const auto a=points[i]-points[i-lag], b=model[i]-model[i-lag];
            const double product=std::sqrt(std::norm(a)*std::norm(b));
            if(product<1e-8) return 10;
            // The squared chord of unit bearings approximates squared radians
            // around the acceptance boundary and avoids an acos for every leg.
            const double e=(std::max)(0.,2.-2.*std::real(a*std::conj(b))/product);
            angleSum+=e; anglePeak=(std::max)(anglePeak,e);
        }
        constexpr double degreesSquared=3282.806350011744;
        return positional+degreesSquared*(angleSum/((9-lag)*25.*25.)+anglePeak/(42.*42.));
    }

    inline double SimpleRisk(const std::array<Vector,9>& p, int span,
                             std::array<Vector,9>* fitted=nullptr,Vector* arcStep=nullptr)
    {
        const int lag=std::clamp(static_cast<int>(std::lround(32./span)),1,4);
        Vector mean{},speed{};
        for(int i=0;i<9;++i) {mean+=p[i];speed+=double(i-4)*p[i];}
        mean/=9.; speed/=60.; // sum of squared station offsets from -4 to +4
        std::array<Vector,9> model{};
        for(int i=0;i<9;++i) model[i]=mean+double(i-4)*speed;
        double error=FitError(p,model,lag);
        if(fitted) *fitted=model;
        if(arcStep) *arcStep={1.,0.};
        if(error<.003) return std::exp(-.5*error);
        Vector rotation{};
        for(int i=0;i<6;++i) rotation+=(p[i+3]-p[i+1])*std::conj(p[i+2]-p[i]);
        const double magnitude=std::abs(rotation);
        if(magnitude>1e-8) {
            rotation/=magnitude;
            // A shallow sweep whose sagitta is less than a native cell is
            // already represented by its straight fit. Exclude multiple laps.
            if(rotation.real()>.70 && std::abs(rotation.imag())*span>=.75) {
                Vector step{1,0},average{},numerator{};
                model[0]={};
                for(int i=1;i<9;++i) {model[i]=model[i-1]+step;step*=rotation;average+=model[i];}
                average/=9.;
                double denominator=0;
                for(int i=0;i<9;++i) {
                    model[i]-=average;
                    numerator+=(p[i]-mean)*std::conj(model[i]);
                    denominator+=std::norm(model[i]);
                }
                const auto scale=numerator/denominator;
                for(auto& v:model) v=mean+scale*v;
                const double arcError=FitError(p,model,lag);
                if(arcError<error) {
                    // The three turns between quarter-length secants of a
                    // circle are equal. Penalize a concentrated native elbow.
                    double uneven=0;
                    const auto expected=rotation*rotation;
                    for(int i=2;i<=6;i+=2) {
                        const auto turn=(p[i+2]-p[i])*std::conj(p[i]-p[i-2]);
                        const double norm=std::abs(turn);
                        if(norm<1e-8) {uneven=4.;break;}
                        uneven=(std::max)(uneven,2.-2.*std::real(turn*std::conj(expected))/norm);
                    }
                    const double adjusted=arcError+uneven*(3282.806350011744/(24.*24.));
                    if(adjusted<error) {
                        error=adjusted;
                        if(fitted) *fitted=model;
                        if(arcStep) *arcStep=rotation;
                    }
                }
            }
        }
        return std::exp(-.5*error);
    }

    // Nine points propose a line or circle. Before accepting a long model,
    // compare it at every cell: evenly spaced bends must not disappear
    // between the nine probes. The angle term compares four-cell secants,
    // using the same map-cell length at every scale.
    template<class Sample>
    double SustainedFit(Sample at,double start,int span) {
        std::array<Vector,9> p,model;
        Vector rotation;
        for(int i=0;i<=8;++i) p[i]=at(start+i*span/8.);
        if(SimpleRisk(p,span,&model,&rotation)<.72) return 0.;
        const double step=std::arg(rotation)*8./span;
        const auto turn=std::polar(1.,step);
        auto delta=(model[1]-model[0])*(8./span);
        if(std::abs(step)>1e-7) delta=(model[1]-model[0])*(turn-1.)/(rotation-1.);
        auto ideal=model[0];
        std::array<Vector,4> sampled{},fitted{};
        double sum=0,peak=0,angleSum=0,anglePeak=0;
        for(int i=0;i<=span;++i) {
            const auto point=at(start+i);
            const double e=std::norm(point-ideal);
            sum+=e;peak=(std::max)(peak,e);
            if(i>=4) {
                const auto a=point-sampled[i%4],b=ideal-fitted[i%4];
                const double norm=std::abs(a)*std::abs(b);
                if(norm<1e-8) return 0.;
                const double err=(std::max)(0.,2.-2.*std::real(a*std::conj(b))/norm);
                angleSum+=err;anglePeak=(std::max)(anglePeak,err);
            }
            sampled[i%4]=point;fitted[i%4]=ideal;
            ideal+=delta;delta*=turn;
        }
        return std::exp(-.5*(sum/((span+1)*1.35*1.35)+peak/(2.6*2.6)
            +3282.806350011744*(angleSum/((span-3)*25.*25.)+anglePeak/(42.*42.))));
    }

    // A temporary bank protrusion adds travel distance. Compare the two
    // shoulders to one geometric line/circle; parameterising a fit by the
    // distance travelled through the bump would shift the second shoulder.
    // The endpoints constrain the common chord. The four interior shoulder
    // observations determine the centre on its perpendicular bisector.
    template<class Sample>
    double ResumedFit(Sample at,double mid,double left,double right,double gap,bool circular) {
        const auto a=at(mid-gap-left),b=at(mid+gap+right);
        const auto chord=b-a;const double width=std::abs(chord);
        if(width<.64*(left+right+2*gap)) return 0.;
        auto axis=chord/width,origin=.5*(a+b);
        double h=0,radius=0;
        Vector center{};
        if(circular) {
            const Vector normal{-axis.imag(),axis.real()};
            double numerator=0,denominator=0;
            for(double s:{mid-gap-left*.5,mid-gap,mid+gap,mid+gap+right*.5}) {
                const auto p=at(s)-origin;
                const double y=std::real(p*std::conj(normal));
                numerator+=y*(std::norm(p)-.25*width*width);denominator+=2*y*y;
            }
            if(denominator<1.) return 0.;
            h=numerator/denominator;radius=std::hypot(.5*width,h);center=origin+h*normal;
            if(radius-std::abs(h)<.8) return 0.;
        } else {
            // A half-cell tile tooth at either endpoint must not rotate the
            // support line. The two equally weighted shoulder centroids
            // establish it independently of every sample in the gap.
            Vector leftSum{},rightSum{};
            for(int i=0;i<=4;++i) {
                leftSum+=at(mid-gap-left*i/4.);rightSum+=at(mid+gap+right*i/4.);
            }
            const auto direction=rightSum-leftSum;const double norm=std::abs(direction);
            if(norm<1.) return 0.;
            axis=direction/norm;origin=.1*(leftSum+rightSum);
        }
        const auto error=[&](Vector p) {
            return circular ? std::abs(std::abs(p-center)-radius) : std::abs(std::imag((p-origin)*std::conj(axis)));
        };
        double sum=0,peak=0,angular=0,angleSum=0;int samples=0,angleSamples=0;
        for(int side=0;side<2;++side) {
            const double span=side?right:left,start=side?mid+gap:mid-gap-left;
            const int n=static_cast<int>(std::ceil(span/2.));
            Vector last[2]{};
            for(int i=0;i<=n;++i) {
                const auto p=at(start+span*i/n);const double e=error(p);
                if(e>.65) return 0.;
                sum+=e*e;peak=(std::max)(peak,e);++samples;
                if(i>=2) {
                    const auto sec=p-last[i%2];
                    auto tangent=axis;
                    if(circular) {
                        const auto radial=.5*(p+last[i%2])-center;
                        tangent=(h>=0.?1.:-1.)*Vector{-radial.imag(),radial.real()};
                    }
                    const double norm=std::abs(sec)*std::abs(tangent);
                    if(norm<1e-8) return 0.;
                    const double cosine=std::real(sec*std::conj(tangent))/norm;
                    if(cosine<.9510565163) return 0.; // Individual four-cell secants may turn up to 18 degrees.
                    const double turn=(std::max)(0.,2.-2.*cosine);
                    angular=(std::max)(angular,turn);angleSum+=turn;++angleSamples;
                }
                last[i%2]=p;
            }
        }
        const double rms2=sum/samples;
        if(rms2>.35*.35) return 0.;
        // Preserve the model's change in bearing across the gap. Two nearly
        // tangent shoulders may still leave it in different directions.
        const auto outerL=at(mid-gap-6),innerL=at(mid-gap),innerR=at(mid+gap),outerR=at(mid+gap+6);
        const auto inTangent=circular ? Vector{0,1}*(.5*(outerL+innerL)-center) : axis;
        const auto outTangent=circular ? Vector{0,1}*(.5*(outerR+innerR)-center) : axis;
        const auto bearing=(outerR-innerR)*std::conj(outTangent)*std::conj((innerL-outerL)*std::conj(inTangent));
        if(bearing.real()<.9902680687*std::abs(bearing)) return 0.; // Eight degrees of residual turn.
        double excursion=0;
        for(int i=1;i<10;++i) excursion=(std::max)(excursion,error(at(mid-gap+2*gap*i/10.)));
        if(excursion<.9 || excursion>3.25) return 0.;
        return std::exp(-.5*(rms2/(1.1*1.1)+peak*peak/(1.6*1.6)
            +3282.806350011744*(.5*angular+.5*angleSum/angleSamples)/(28.*28.)));
    }

    template<class Sample,class Visit>
    void SurveyResumed(Sample at,double length,bool closed,double shoulder,Visit visit) {
        if(length<2*shoulder+6.) return;
        const double gap=(std::min)(5.,.5*length-shoulder),minimum=shoulder+gap;
        const double lo=closed?0.:minimum,hi=closed?length:length-minimum;
        for(double mid=lo;;) {
            const auto l=at(mid-gap),r=at(mid+gap),delta=r-l;
            // Cheap distance to the inner chord avoids circle fitting on
            // every cell of a quiet bank. A circle's ordinary sagitta alone
            // never qualifies; the gap must depart from the shared model.
            if(std::abs(std::imag((at(mid)-l)*std::conj(delta)))>.65*std::abs(delta)) {
                for(bool arc:{false,true}) {
                    // The circle has an additional free parameter; require
                    // closer agreement before treating a change of heading as a return.
                    const double threshold=arc?.92:.90;
                    double left=shoulder,right=shoulder,score=ResumedFit(at,mid,left,right,gap,arc);
                    if(score<threshold) continue;
                    for(int side=0;side<2;++side) {
                        const double available=closed?length-2*gap-(side?left:right):(side?length-mid-gap:mid-gap);
                        double& arm=side?right:left;
                        while(arm<(std::min)(30.,available)-1e-6) {
                            const double next=(std::min)({arm+4.,30.,available});
                            const double test=ResumedFit(at,mid,side?left:next,side?next:right,gap,arc);
                            if(test<threshold) break;
                            arm=next;score=test;
                        }
                    }
                    visit(mid,left,right,gap,score,arc);
                }
            }
            if(mid>=hi-1e-8) break;
            mid=(std::min)(mid+2.,hi);
            if(closed && mid>=hi-1e-8) break;
        }
    }

    struct FittedArm {
        Vector direction; // From the pivot towards this arm's far end.
        double length,score,gap;
    };

    // Evaluate both arms at the pivot that actually turns. A 13+15 corner
    // need not occupy a particular fraction of a 20-, 24- or 30-cell window.
    // Fit each arm once; pairing it with another length needs only scalars.
    template<class Sample>
    FittedArm FitArm(Sample pointAt,double pivot,int sign,double length) {
        std::array<Vector,9> points{},model{};
        Vector mean{},speed{};
        for(int i=0;i<=8;++i) {
            points[i]=pointAt(pivot+sign*i*length/8.);
            mean+=points[i];speed+=double(i-4)*points[i];
        }
        mean/=9.;speed/=60.;
        const double norm=std::abs(speed);
        if(norm<.07*length) return {{},length,0.,0.};
        for(int i=0;i<=8;++i) model[i]=mean+double(i-4)*speed;
        const int lag=std::clamp(static_cast<int>(std::lround(32./length)),1,4);
        return {speed/norm,length,std::exp(-.5*FitError(points,model,lag)),std::abs(points[0]-model[0])};
    }

    // For a borderline nine-point fit, repeat the corpus review's line fit
    // at each cell. Its four-cell secants and exact angular errors distinguish
    // an almost straight native arm from an abrupt kink between samples.
    template<class Sample>
    FittedArm ReviewArm(Sample at,double pivot,int sign,double length) {
        const int n=std::clamp(static_cast<int>(std::lround(length)),10,30);
        std::array<Vector,31> points;
        Vector mean{},speed{};
        for(int i=0;i<=n;++i) {
            points[i]=at(pivot+sign*i*length/n);
            mean+=points[i];speed+=(i-.5*n)*points[i];
        }
        mean/=n+1.;
        speed*=12./(n*(n+1.)*(n+2.));
        const double norm=std::abs(speed);
        if(norm<1e-7) return {{},length,0.,0.};
        double sum=0,peak=0,angles=0,worst=0;
        for(int i=0;i<=n;++i) {
            const double err=std::norm(points[i]-mean-(i-.5*n)*speed);
            sum+=err;peak=(std::max)(peak,err);
            if(i<4) continue;
            const auto secant=(points[i]-points[i-4])*std::conj(speed);
            const double angle=std::norm(secant)>1e-14 ? std::arg(secant) : 3.141592653589793;
            angles+=angle*angle;worst=(std::max)(worst,angle*angle);
        }
        const double error=sum/((n+1.)*1.35*1.35)+peak/(2.6*2.6)
            +3282.806350011744*(angles/((n-3.)*25.*25.)+worst/(42.*42.));
        return {speed/norm,length,std::exp(-.5*error),std::abs(points[0]-mean+.5*n*speed)};
    }

    inline double CornerConfidence(const FittedArm& a,const FittedArm& b,Vector localTurn) {
        const auto fitted=-b.direction*std::conj(a.direction);
        if(fitted.imag()*localTurn.imag()<=0. || fitted.real()>.866026 || fitted.real()<-.906308) return 0.;
        const double delta=std::arg(fitted*std::conj(localTurn));
        const double gap=(std::max)(a.gap,b.gap);
        const double shallow=1.-.12*std::clamp((fitted.real()-.5)/.3660254,0.,1.);
        return shallow*(std::min)(a.score,b.score)*std::exp(-.5*(gap*gap/(1.65*1.65)
            +delta*delta*(3282.806350011744/(22.*22.))));
    }

    template<class Visit,class InReach>
    void SurveyStations(const std::vector<Point>& input, bool closed, Visit visit,InReach inReach, FitLimits limits = {})
    {
        using namespace MapGenPathStyle::Detail;
        auto line=Points(input);
        if (line.size()<2) return;
        if (closed && line.front()!=line.back()) line.push_back(line.front());
        const auto distance=Distances(line);
        const double nativeLength=distance.back();
        if (nativeLength<10) return;
        const int originalCount=static_cast<int>(std::ceil(nativeLength));
        const double nativeStride=nativeLength/originalCount;
        std::vector<Vector> raw(originalCount+1);
        size_t segment=0;
        for (int i=0;i<=originalCount;++i) {
            const auto p=At(line,distance,i*nativeStride,segment);
            raw[i]={p.first,p.second};
        }
        const auto sample=[&](int i)->Vector {
            if(closed) return raw[(i+originalCount)%originalCount];
            if(i<0) return 2.*raw.front()-raw[-i];
            if(i>originalCount) return 2.*raw.back()-raw[2*originalCount-i];
            return raw[i];
        };
        // Remove approximately one cell of TMP stair noise. Measure the fit's
        // length on that smoothed spine, but return the corresponding station
        // on the native chain for ownership, including through a ramp tread.
        std::vector<Vector> spine(raw.size());
        std::vector<double> cumulative(raw.size());
        for(int i=0;i<=originalCount;++i) {
            spine[i]=(sample(i-2)+4.*sample(i-1)+6.*sample(i)+4.*sample(i+1)+sample(i+2))/16.;
            if(i) cumulative[i]=cumulative[i-1]+std::abs(spine[i]-spine[i-1]);
        }
        const double length=cumulative.back();
        if(length<10.-1e-8) return;
        const int count=static_cast<int>(std::ceil(length));
        const double stride=length/count;
        std::vector<Vector> smooth(count+1);
        std::vector<double> station(count+1);
        size_t j=0;
        for(int i=0;i<=count;++i) {
            const double s=i*stride;
            while(j+2<cumulative.size() && cumulative[j+1]<s) ++j;
            const double ds=cumulative[j+1]-cumulative[j];
            const double t=ds>1e-8 ? std::clamp((s-cumulative[j])/ds,0.,1.) : 0.;
            smooth[i]=spine[j]+t*(spine[j+1]-spine[j]);station[i]=(j+t)*nativeStride;
        }
        const auto index=[&](int i) { return closed ? (i+count)%count : std::clamp(i,0,count); };
        // The periodic coordinate is in smoothed arc length. Turning points
        // and window ends use this same mapping even at the seam of an island.
        const auto atStation=[&](double position) {
            const double t=position/stride;
            const int base=static_cast<int>(std::floor(t));
            const int first=index(base),next=index(base+1);
            return smooth[first]+(t-base)*(smooth[next]-smooth[first]);
        };
        const auto nativeStation=[&](double position) {
            if(closed && position>=length) position-=length;
            const double t=position/stride;
            const int base=static_cast<int>(t),first=index(base),next=index(base+1);
            const double end=closed && !next ? nativeLength : station[next];
            return station[first]+(t-base)*(end-station[first]);
        };
        const auto wanted=[&](Vector point,double position,int span) {
            if constexpr(std::is_invocable_v<InReach,double,double,double,int>)
                return inReach(point.real(),point.imag(),nativeStation(position),span);
            else return inReach(point.real(),point.imag());
        };
        const auto visitStation=[&](double position,int span,double risk) {
            const auto point=atStation(position);
            visit(point.real(),point.imag(),span,risk,nativeStation(position));
        };
        // Consecutive long, parallel arms separated by a short offset share
        // one severity. Use raw ports so smoothing does not turn a one-cell
        // sidestep into a sequence of different headings. Closed chains
        // merge their seam before evaluating pairs or repeated sequences.
        struct Arm { double begin,end; Vector dir; };
        std::vector<Arm> arms;
        for(size_t i=1;i<line.size();++i) {
            const Vector d{line[i].first-line[i-1].first,line[i].second-line[i-1].second};
            const double step=std::abs(d);
            if(step<1e-8) continue;
            const auto dir=d/step;
            if(!arms.empty() && std::abs(dir-arms.back().dir)<1e-7) arms.back().end=distance[i];
            else arms.push_back({distance[i-1],distance[i],dir});
        }
        if(closed && arms.size()>1 && std::abs(arms.front().dir-arms.back().dir)<1e-7) {
            arms.front().begin=arms.back().begin-nativeLength;
            arms.pop_back();
        }
        const auto rawAt=[&](double s) {
            if(closed){s=std::fmod(s,nativeLength);if(s<0)s+=nativeLength;}
            auto k=static_cast<size_t>(std::upper_bound(distance.begin(),distance.end(),s)-distance.begin());
            k=(std::min)(k>0?k-1:0,line.size()-2);
            const auto p=At(line,distance,s,k);
            return Vector{p.first,p.second};
        };
        const auto reportNative=[&](double first,double last,double similarity) {
            const double span=last-first,mid=.5*(last+first);
            const auto point=rawAt(mid);
            const double station=closed ? std::fmod(mid+nativeLength,nativeLength) : mid;
            const int rounded=static_cast<int>(std::lround(span));
            if constexpr(std::is_invocable_v<InReach,double,double,double,int>) {
                if(!inReach(point.real(),point.imag(),station,rounded)) return;
            } else if(!inReach(point.real(),point.imag())) return;
            visit(point.real(),point.imag(),rounded,similarity*span*span/900.,station);
        };
        // A cadence can be rigid without any ten-cell arm. Match consecutive
        // directions and lengths in the native geometry, so a change of art
        // or tile subdivision cannot invent another repetition. Three whole
        // translated motifs must fit on the observed path, including its seam.
        const auto armAt=[&](size_t k) {
            auto a=arms[k%arms.size()];
            if(k>=arms.size()) {a.begin+=nativeLength;a.end+=nativeLength;}
            return a;
        };
        for(size_t i=0;i<arms.size();++i) {
            const size_t room=closed ? arms.size() : arms.size()-i;
            double best=0,bestEnd=0,bestSimilarity=0;
            for(size_t period=2;period<=6 && period*3<=room;++period) {
                const double start=arms[i].begin, stop=armAt(i+period-1).end;
                if(stop-start<6 || std::abs(rawAt(stop)-rawAt(start))<.3*(stop-start)) continue;
                double error=0;
                for(size_t k=period;k<room;++k) {
                    const auto a=armAt(i+k%period),b=armAt(i+k);
                    const double size=a.end-a.begin, diff=std::abs(size-(b.end-b.begin));
                    const double heading=std::norm(a.dir-b.dir);
                    if(heading>.01947 || diff>(std::max)(.75,.18*size)) break;
                    error+=heading+diff/(std::max)(1.,size);
                    if(k+1<period*3 || (k+1)%period || b.end-start<24) continue;
                    const double similarity=1.-error/(k+1-period);
                    const double severity=similarity*(b.end-start)*(b.end-start);
                    if(similarity>=.8 && severity>best) {best=severity;bestEnd=b.end;bestSimilarity=similarity;}
                }
            }
            if(best>0) {
                reportNative(arms[i].begin,bestEnd,bestSimilarity);
                while(i+1<arms.size() && arms[i+1].begin<bestEnd-1e-8) ++i;
            }
        }
        arms.erase(std::remove_if(arms.begin(),arms.end(),[](const Arm& a){return a.end-a.begin<9.5;}),arms.end());
        for(size_t i=0;i<arms.size();++i) {
            const auto& first=arms[i];
            double end=first.end;
            size_t n=1;
            while(n<arms.size() && (closed || i+n<arms.size())) {
                auto next=arms[(i+n)%arms.size()];
                if(i+n>=arms.size()){next.begin+=nativeLength;next.end+=nativeLength;}
                if(next.begin-end>4.+1e-8 || std::abs(next.dir-first.dir)>1e-7) break;
                const auto connector=(rawAt(next.begin)-rawAt(end))*std::conj(first.dir);
                if(connector.real()<-.01 || std::abs(connector.imag())>2.+1e-8) break;
                end=next.end;++n;
            }
            if(n<2) continue;
            reportNative(first.begin,end,1.);
            i+=n-1;
        }
        // A single short straight or gentle arc is ordinary terrain. Probe
        // longer reaches, extend a convincing model and report its actual
        // support once. Even a closed island can contribute at most one lap.
        const int minimum=limits.sustainedLength;
        if(length+1e-8>=minimum) {
            const double last=closed ? length : (std::max)(0.,length-minimum);
            for(double start=0;;) {
                const int room=static_cast<int>(std::floor((closed ? length : length-start)+1e-8));
                int span=minimum;
                double score=SustainedFit(atStation,start,span);
                if(score>=.8) {
                    // Exponential extension followed by bisection avoids a
                    // fit at every possible length of a very long straight.
                    int step=4;
                    while(span<room) {
                        const int attempt=(std::min)(room,span+step);
                        const double trial=SustainedFit(atStation,start,attempt);
                        if(trial>=.8) {span=attempt;score=trial;step*=2;}
                        else if(step>1) step/=2;
                        else break;
                    }
                    const double mid=start+.5*span;
                    if(wanted(atStation(mid),mid,span)) visitStation(mid,span,score*span*span/900.);
                }
                if(start>=last-1e-8) break;
                const double advance=score>=.8 ? (std::max)(2.,span-minimum+2.) : 2.;
                start=(std::min)(last,start+advance);
                if(closed && start>=last-1e-8) break;
            }
        }
        SurveyResumed(atStation,length,closed,limits.resumedArm,[&](double mid,double left,double right,double gap,double score,bool) {
            const double span=left+right+2*gap;
            const int rounded=static_cast<int>(std::lround(span));
            if(wanted(atStation(mid),mid,rounded)) visitStation(mid,rounded,score*span*span/900.);
        });
        if(length<19.) return;
        // First screen one short arm on each side at whole-cell spacing. A
        // half-cell pivot may use either neighboring gate, so a native turn
        // between two sampling stations survives. The gate only saves work.
        std::vector<unsigned char> cornerGate(count+1);
        for(int i=0;i<(closed?count:count+1);++i) {
            const double pos=i*stride;
            if(!closed && (pos<9. || length-pos<9.)) continue;
            const auto incoming=atStation(pos-1)-atStation(pos-4),outgoing=atStation(pos+4)-atStation(pos+1);
            if(std::real(outgoing*std::conj(incoming))>.98*std::abs(incoming)*std::abs(outgoing)) continue;
            const double left=closed?10.:(std::min)(pos,10.),right=closed?10.:(std::min)(length-pos,10.);
            cornerGate[i]=FitArm(atStation,pos,-1,left).score>=.80 && FitArm(atStation,pos,1,right).score>=.80;
        }
        if(closed) cornerGate[count]=cornerGate[0];
        constexpr std::array<int,11> armLengths{10,11,12,13,14,16,18,20,22,26,30};
        // Inspect the two exact open limits as well. Their 9.5-cell arms
        // round to ten but can fall just outside the regular pivot lattice.
        for(int pivot=0;pivot<(closed?2*count:2*count+3);++pivot) {
            const bool boundary=pivot>2*count;
            if(!boundary && !cornerGate[pivot/2] && !(pivot%2 && cornerGate[pivot/2+1])) continue;
            const double pos=boundary ? (pivot==2*count+1 ? 9.5 : length-9.5) : .5*pivot*stride;
            const auto center=atStation(pos);
            if(!wanted(center,pos,0)) continue;
            const double leftRoom=closed ? length-9.5 : pos;
            const double rightRoom=closed ? length-9.5 : length-pos;
            if((std::min)(leftRoom,rightRoom)<9.5) continue;
            auto turn=(atStation(pos+4)-atStation(pos+1))*std::conj(atStation(pos-1)-atStation(pos-4));
            const double size=std::abs(turn);
            if(size<1e-6 || turn.real()>.95106*size) continue;
            turn/=size;
            std::array<std::array<FittedArm,armLengths.size()>,2> cornerArms{},reviewed{};
            std::array<int,2> n{};
            for(int side=0;side<2;++side) {
                const double room=side ? rightRoom : leftRoom;
                for(int requested:armLengths) {
                    const double span=(std::min)(double(requested),room);
                    const auto arm=FitArm(atStation,pos,side?1:-1,span);
                    if(arm.score>=.88) cornerArms[side][n[side]++]=arm;
                    if(requested>=room) break;
                }
                if(!n[side]) break;
            }
            double best=0,left=0,right=0;
            for(int i=0;i<n[0];++i) for(int peer=0;peer<n[1];++peer) {
                const auto& a=cornerArms[0][i];const auto& b=cornerArms[1][peer];
                const double span=a.length+b.length;
                if(span>length+1e-8) continue;
                double score=CornerConfidence(a,b,turn);
                if(score<.88 || span*span<=best) continue;
                if(score<.90) {
                    auto& preciseLeft=reviewed[0][i];auto& preciseRight=reviewed[1][peer];
                    if(!preciseLeft.length) preciseLeft=ReviewArm(atStation,pos,-1,a.length);
                    if(!preciseRight.length) preciseRight=ReviewArm(atStation,pos,1,b.length);
                    score=CornerConfidence(preciseLeft,preciseRight,turn);
                }
                if(score>=.90 && score*span*span>best) {best=score*span*span;left=a.length;right=b.length;}
            }
            if(best==0) continue;
            const double span=left+right;
            std::array<Vector,9> shared;
            for(int i=0;i<=8;++i) shared[i]=atStation(pos-left+i*(span/8.));
            // Smooth arcs can have a sharp native joint at their middle.
            // Compare the single curve on the two candidate arms together.
            const int rounded=static_cast<int>(std::lround(span));
            const double distinguish=std::clamp((1.-SimpleRisk(shared,rounded))/.25,0.,1.);
            if(best*distinguish>=.90*span*span) visitStation(pos,rounded,best*distinguish/900.);
        }
    }

    template<class Visit>
    void SurveyStations(const std::vector<Point>& input, bool closed, Visit visit, FitLimits limits = {})
    {
        SurveyStations(input,closed,visit,[](double,double) {return true;},limits);
    }

    template<class Visit>
    void SurveyWindows(const std::vector<Point>& input,bool closed,Visit visit, FitLimits limits = {})
    {
        SurveyStations(input,closed,[&](double x,double y,int span,double risk,double) { visit(x,y,span,risk); },limits);
    }

    template<class Visit>
    void Survey(const std::vector<Point>& input,bool closed,Visit visit)
    {
        SurveyWindows(input,closed,[&](double x,double y,int,double risk) { visit(x,y,risk); });
    }

    struct LocalFit {
        double peak=0, centralPeak=0;
        bool Improves(const LocalFit& previous) const
        {
            return peak<=previous.peak+.005 && centralPeak<=previous.centralPeak+.005
                && (peak<previous.peak-(std::min)(.04,previous.peak*.20)
                    || centralPeak<previous.centralPeak-(std::min)(.04,previous.centralPeak*.20));
        }
    };

    template<class Accept>
    LocalFit Measure(const std::vector<Point>& line,Accept inReach,bool closed=false, FitLimits limits = {})
    {
        LocalFit fit;
        SurveyStations(line,closed,[&](double,double,int span,double risk,double) {
            if(PlausibleFit(risk,span)) fit.peak=(std::max)(fit.peak,risk);
        },inReach,limits);
        return fit;
    }

    // A replacement changes all its native stations, not just the point
    // where the original risk peaked. Include a short window centred up
    // to half its length beyond either join. Use chain distance to avoid
    // counting the opposite side of a tight bay on the same closed loop.
    inline LocalFit MeasureEdit(const Shoulders& shoulders,const std::vector<Point>& strip,Point center, FitLimits limits = {})
    {
        if(strip.size()<2) return {};
        const auto line=shoulders.With(strip);
        const auto length=[&](size_t first,size_t last) {
            double total=0;
            for(size_t i=first;i<last;++i)
                total+=std::hypot(line[i+1].first-line[i].first,line[i+1].second-line[i].second);
            return total;
        };
        const size_t first=shoulders.prefix.size(),last=first+strip.size()-1;
        const double begin=length(0,first),end=begin+length(first,last);
        const double perimeter=shoulders.closed ? end+length(last,line.size()-1)
            +std::hypot(line.back().first-line.front().first,line.back().second-line.front().second) : 0.;
        const auto primary=[&](double x,double y) {
            const double dx=x-center.first,dy=y-center.second;
            return dx*dx+dy*dy<=81;
        };
        LocalFit fit;
        SurveyStations(line,shoulders.closed,[&](double x,double y,int span,double risk,double) {
            if(PlausibleFit(risk,span)) fit.peak=(std::max)(fit.peak,risk);
            // Track both the target and a pattern moved across the edit boundary.
            const double dx=x-center.first,dy=y-center.second;
            if(dx*dx+dy*dy<=25 && risk>=.80*(span*span/900.))
                fit.centralPeak=(std::max)(fit.centralPeak,risk);
        },[&](double x,double y,double at,int span) {
            if(primary(x,y)) return true;
            double gap=(std::max)({0.,begin-at,at-end});
            if(shoulders.closed) gap=(std::min)({gap,at+perimeter-end,begin+perimeter-at});
            // The pivot probe uses zero before its two arms are known.
            return gap<=(span ? span : 60)*.5;
        },limits);
        return fit;
    }
}
