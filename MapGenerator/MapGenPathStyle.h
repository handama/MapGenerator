#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

// Geometry only: tile families, path subdivision and map orientation do not
// participate in this measure. All lengths use map-cell coordinates.
namespace MapGenPathStyle
{
    constexpr double NativeCliffDirectionLimit = 6.0;
    constexpr int NativeCliffGeometryLimit = 2;

    template<class Ports, class Frames>
    std::vector<int> NativeGeometry(const Ports& ports, const Frames& frames)
    {
        std::vector<int> signature;
        for (const auto& port : ports)
            signature.insert(signature.end(), {port.x, port.y, port.dir, port.side});
        for (const auto& frame : frames)
            signature.insert(signature.end(), {frame.x, frame.y, frame.z});
        return signature;
    }

    template<class Visit>
    void ForEachGeometryRun(const std::vector<int>& types, bool closed, Visit visit)
    {
        if (types.empty()) return;
        size_t start = 0;
        if (closed)
            while (start < types.size() && types[start] == types.back()) ++start;
        if (start == types.size()) start = 0;
        for (size_t offset = 0; offset < types.size();) {
            const size_t first = (start + offset) % types.size();
            size_t count = 1;
            while (offset + count < types.size() && types[(first + count) % types.size()] == types[first])
                ++count;
            visit(first, count);
            offset += count;
        }
    }

    template<typename Visit>
    inline void ForEachDirectionRun(const std::vector<std::pair<double,double>>& line, Visit visit)
    {
        double length = 0, vx = 0, vy = 0;
        size_t start = 0;
        for (size_t i = 1; i < line.size(); ++i) {
            const double x = line[i].first - line[i-1].first, y = line[i].second - line[i-1].second;
            const double span = std::hypot(x, y);
            if (span < 1e-9) continue;
            if (length && (std::abs(vx*y-vy*x) > 1e-7 * span || vx*x+vy*y <= 0)) {
                visit(start, i-1, length);
                length = 0;
            }
            if (!length) start = i-1;
            length += span;
            vx = x/span;
            vy = y/span;
        }
        if (length) visit(start, line.size()-1, length);
    }

    // Measure complete native runs, including the context on either side of
    // an edited arc. A ten-cell style window can hide a longer straight.
    inline double DirectionRunExcess(const std::vector<std::pair<double,double>>& line,
                                    double limit, size_t first = 0, size_t last = size_t(-1))
    {
        if (first >= last) return 0;
        double excess = 0;
        ForEachDirectionRun(line, [&](size_t start, size_t end, double length) {
            if (start < last && end > first) excess += (std::max)(0., length - limit);
        });
        return excess;
    }

    inline double RunExcess(const std::vector<std::pair<double, double>>& line,
        const std::vector<int>& types, double directionLimit, int geometryLimit,
        size_t first = 0, size_t last = size_t(-1))
    {
        double excess = directionLimit ? DirectionRunExcess(line, directionLimit, first, last) : 0;
        if (geometryLimit)
            ForEachGeometryRun(types, false, [&](size_t start, size_t count) {
                if (start < last && start + count > first && count > static_cast<size_t>(geometryLimit))
                    excess += count - geometryLimit;
            });
        return excess;
    }

    struct Stats
    {
        int windows=0,monotonous=0;
        double penalty=0,worst=0;
        // Mean geometric diagnostics over the complete windows.
        double detour=0,smoothedDetour=0,angleShare=0,lateral=0;
        double turnDegrees=0,angleCoverage=0,angleTypes=0;
        double longestDirectionRun=0,longestGeometryRun=0,longestPattern=0,longestGeometryCount=0;
    };
    struct Window {
        double length=0,chord=0,detour=0,smoothedDetour=0,angleShare=0,lateral=0,headingPenalty=0,penalty=0;
        double turnDegrees=0,angleCoverage=0,angleTypes=0;
        double longestDirectionRun=0,longestGeometryRun=0,longestPattern=0,longestGeometryCount=0;
    };

    // Native interface headings, including both traversal directions. Texture
    // variants share the same heading. Pairwise turns are computed once per
    // catalogue rather than calling inverse trigonometry during path search.
    struct DirectionCatalogue
    {
        using Point=std::pair<double,double>;
        std::vector<Point> headings;
        std::vector<double> turns;
        int Find(Point v) const {
            const double span=std::hypot(v.first,v.second);if(span<1e-9)return -1;
            v.first/=span;v.second/=span;
            for(size_t i=0;i<headings.size();++i)if(std::abs(v.first-headings[i].first)<1e-7
                && std::abs(v.second-headings[i].second)<1e-7)return static_cast<int>(i);
            return -1;
        }
        void Add(Point v) {
            const double span=std::hypot(v.first,v.second);
            if(span>1e-9 && Find(v)<0)headings.emplace_back(v.first/span,v.second/span);
        }
        void Prepare() {
            turns.resize(headings.size()*headings.size());
            for(size_t a=0;a<headings.size();++a)for(size_t b=0;b<headings.size();++b) {
                const auto u=headings[a],v=headings[b];
                turns[a*headings.size()+b]=std::atan2(std::abs(u.first*v.second-u.second*v.first),u.first*v.first+u.second*v.second)*57.29577951308232;
            }
        }
    };

    namespace Detail
    {
        using Point=std::pair<double,double>;
        inline Point Minus(Point a,Point b){return {a.first-b.first,a.second-b.second};}
        inline double Length(Point p){return std::sqrt(p.first*p.first+p.second*p.second);}
        inline double Clamp(double x){return (std::max)(0.0,(std::min)(1.0,x));}

        // Four headings spanning 2.5 cells suppress digital-diagonal steps
        // and the familiar one-cell dogleg. Lateral range then distinguishes
        // a broad arc or real elbow from a nearly straight drifting line.
        inline Window Measure(const Point* points,double window)
        {
            Window result;result.length=window;
            const auto chord=Minus(points[20],points[0]);
            const double chordLength=Length(chord);result.chord=chordLength;
            result.detour=chordLength>1e-9?window/chordLength:window/1e-9;
            Point heading{};double smoothLength=0,angledLength=0;bool degenerate=false;
            for(int quarter=0;quarter<4;++quarter) {
                const auto v=Minus(points[(quarter+1)*5],points[quarter*5]);
                const double length=Length(v);
                if(length<window*0.025){degenerate=true;continue;}
                heading.first+=v.first/length;heading.second+=v.second/length;
                smoothLength+=length;
                // cos(25 degrees): compare weighted directions without acos.
                if(v.first*chord.first+v.second*chord.second<0.90630778703665*length*chordLength)angledLength+=length;
            }
            result.smoothedDetour=smoothLength/(std::max)(1e-9,chordLength);
            result.angleShare=chordLength<1e-9?1.0:angledLength/(std::max)(1e-9,smoothLength);
            const double concentration=Length(heading)*0.25;
            double low=0,high=0;
            for(int i=1;i<20;++i) {
                const auto v=Minus(points[i],points[0]);
                const double side=chordLength>1e-9?(chord.first*v.second-chord.second*v.first)/chordLength:Length(v);
                low=(std::min)(low,side);high=(std::max)(high,side);
            }
            result.lateral=high-low;
            if(chordLength<window*0.35 || degenerate)return result;
            const double normalizedLateral=result.lateral*10.0/window;
            const double detourMonotony=1.0-Clamp((result.smoothedDetour-1.035)/0.16);
            const double angleMonotony=1.0-Clamp((result.angleShare-0.10)/0.60);
            result.headingPenalty=Clamp((concentration-0.82)/0.14)*Clamp((1.90-normalizedLateral)/1.05);
            result.penalty=result.headingPenalty*(0.40+0.60*detourMonotony)*(0.60+0.40*angleMonotony);
            return result;
        }
        inline double Score(const Point* points,double window){return Measure(points,window).penalty;}

        template<class X,class Y>
        inline std::vector<Point> Points(const std::vector<std::pair<X,Y>>& path)
        {
            std::vector<Point> result;result.reserve(path.size());
            for(const auto& p:path) {
                const Point next{static_cast<double>(p.first),static_cast<double>(p.second)};
                if(result.empty() || next!=result.back())result.push_back(next);
            }
            return result;
        }

        inline std::vector<double> Distances(const std::vector<Point>& path)
        {
            std::vector<double> result(path.size(),0);
            for(size_t i=1;i<path.size();++i)result[i]=result[i-1]+Length(Minus(path[i],path[i-1]));
            return result;
        }

        inline Point At(const std::vector<Point>& path,const std::vector<double>& distance,double at,size_t& segment)
        {
            while(segment+1<path.size() && distance[segment+1]<at)++segment;
            if(segment+1>=path.size())return path.back();
            const auto a=path[segment],v=Minus(path[segment+1],a);
            const double fraction=Clamp((at-distance[segment])/(distance[segment+1]-distance[segment]));
            return {a.first+v.first*fraction,a.second+v.second*fraction};
        }

        inline Window LastMeasure(const std::vector<Point>& path,const std::vector<double>& distance,double window)
        {
            Point points[21];size_t segment=0;
            const double begin=(std::max)(0.0,distance.back()-window);
            for(int i=0;i<=20;++i)points[i]=At(path,distance,begin+window*i/20.0,segment);
            return Measure(points,window);
        }
        inline double LastScore(const std::vector<Point>& path,const std::vector<double>& distance,double window)
        {return LastMeasure(path,distance,window).penalty;}
    }

    // Full ten-cell windows begin one cell apart by default; an exact final
    // window covers the tail as well. Penalty is the sum of window scores,
    // worst is the largest score, and scores >= 0.40 count as monotonous.
    template<class X,class Y>
    inline Stats Analyze(const std::vector<std::pair<X,Y>>& path,double window=10.0)
    {
        Stats result;
        if(!(window>0) || !std::isfinite(window))return result;
        const auto points=Detail::Points(path);
        if(points.size()<2)return result;
        const auto distance=Detail::Distances(points);
        const double total=distance.back(),step=window/20.0,epsilon=window*1e-9;
        if(total+epsilon<window)return result;
        const int count=static_cast<int>(std::floor(total/step+1e-8));
        std::vector<Detail::Point> samples;samples.reserve(static_cast<size_t>(count)+1);
        size_t segment=0;
        for(int i=0;i<=count;++i)samples.push_back(Detail::At(points,distance,i*step,segment));
        const auto add=[&](const Window& measured) {
            const double score=measured.penalty;
            ++result.windows;result.monotonous+=score>=0.40;
            result.penalty+=score;result.worst=(std::max)(result.worst,score);
            result.detour+=measured.detour;result.smoothedDetour+=measured.smoothedDetour;
            result.angleShare+=measured.angleShare;result.lateral+=measured.lateral;
        };
        int last=-1;
        for(int i=0;i+20<=count && i*step+window<=total+epsilon;i+=2) {
            add(Detail::Measure(samples.data()+i,window));last=i;
        }
        if(last<0 || total-window-last*step>epsilon)add(Detail::LastMeasure(points,distance,window));
        if(result.windows){result.detour/=result.windows;result.smoothedDetour/=result.windows;result.angleShare/=result.windows;result.lateral/=result.windows;}
        return result;
    }

    // Nonnegative [0,1] score for just the last complete window. Short paths
    // have no ten-cell repetition yet. Reverse collection keeps road growth
    // cost proportional to the tail rather than the complete road history.
    template<class X,class Y>
    inline Window TailMeasure(const std::vector<std::pair<X,Y>>& path,double window=10.0)
    {
        if(path.size()<2 || !(window>0) || !std::isfinite(window))return Window{};
        Detail::Point samples[21];
        size_t segment=path.size()-1;
        Detail::Point from{static_cast<double>(path[segment].first),static_cast<double>(path[segment].second)};
        double traveled=0;
        for(int i=0;i<=20;++i) {
            const double at=window*i/20.0;
            while(segment>0) {
                const Detail::Point to{static_cast<double>(path[segment-1].first),static_cast<double>(path[segment-1].second)};
                const auto v=Detail::Minus(to,from);const double span=Detail::Length(v);
                if(span>0 && traveled+span+window*1e-9>=at) {
                    const double fraction=Detail::Clamp((at-traveled)/span);
                    samples[i]={from.first+v.first*fraction,from.second+v.second*fraction};break;
                }
                traveled+=span;from=to;--segment;
            }
            if(!segment) {
                if(traveled+window*1e-9<at)return Window{};
                samples[i]=from;
            }
        }
        // Reversing a complete window preserves concentration and range.
        return Detail::Measure(samples,window);
    }
    template<class X,class Y>
    inline double TailPenalty(const std::vector<std::pair<X,Y>>& path,double window=10.0)
    {return TailMeasure(path,window).penalty;}

    namespace Detail
    {
        inline Window NativeMeasure(const std::vector<Point>& points,const std::vector<double>& distance,
            double begin,double window,const DirectionCatalogue& catalogue,const std::vector<int>& geometry)
        {
            Point samples[21];size_t segment=0;
            for(int i=0;i<=20;++i)samples[i]=At(points,distance,begin+window*i/20.0,segment);
            auto result=Measure(samples,window);
            struct Token {int heading,geometry;double length;};
            // A native ten-cell window contains fewer than 32 interfaces.
            // Collinear subdivisions are coalesced before consuming a token.
            Token tokens[64];int count=0,used=0,previousHeading=-1,previousGeometry=-1;
            double directionRun=0,geometryRun=0,geometryCount=0;uint64_t seen=0;
            Point previousVector{};bool previous=false;
            for(size_t i=1;i<points.size() && distance[i-1]<begin+window-1e-9;++i) {
                const double span=(std::min)(distance[i],begin+window)-(std::max)(distance[i-1],begin);
                if(span<1e-9)continue;
                const auto v=Minus(points[i],points[i-1]);const int heading=catalogue.Find(v);
                const int type=geometry.size()+1==points.size()?geometry[i-1]:heading;
                if(heading>=0 && heading<64 && !(seen&(uint64_t(1)<<heading))) {seen|=uint64_t(1)<<heading;++used;}
                if(previous) {
                    if(previousHeading>=0 && heading>=0 && !catalogue.turns.empty())
                        result.turnDegrees+=catalogue.turns[previousHeading*catalogue.headings.size()+heading];
                    else result.turnDegrees+=std::atan2(std::abs(previousVector.first*v.second-previousVector.second*v.first),
                        previousVector.first*v.first+previousVector.second*v.second)*57.29577951308232;
                }
                directionRun=previous && heading==previousHeading?directionRun+span:span;
                geometryRun=previous && type==previousGeometry?geometryRun+span:span;
                geometryCount=previous && type==previousGeometry?geometryCount+1:1;
                result.longestDirectionRun=(std::max)(result.longestDirectionRun,directionRun);
                result.longestGeometryRun=(std::max)(result.longestGeometryRun,geometryRun);
                if(geometry.size()+1==points.size())result.longestGeometryCount=(std::max)(result.longestGeometryCount,geometryCount);
                if(count && tokens[count-1].heading==heading && tokens[count-1].geometry==type)tokens[count-1].length+=span;
                else if(count<64)tokens[count++]={heading,type,span};
                previous=true;previousHeading=heading;previousGeometry=type;previousVector=v;
            }
            // Detect repeated native words (ABAB, ABCABC, ...), as well as
            // runs. A high turn sum from two alternating headings is not
            // evidence that the native angle repertoire has been used.
            for(int period=2;period<=4;++period)for(int start=0;start+2*period<=count;++start) {
                int end=start+period;
                while(end<count && tokens[end].heading==tokens[start+(end-start)%period].heading
                    && tokens[end].geometry==tokens[start+(end-start)%period].geometry)++end;
                if(end-start<2*period)continue;
                double length=0;for(int k=start;k<end;++k)length+=tokens[k].length;
                result.longestPattern=(std::max)(result.longestPattern,length);
            }
            result.angleTypes=used;
            result.angleCoverage=catalogue.headings.empty()?0:double(used)/catalogue.headings.size();
            const double target=double((std::min)(4,static_cast<int>(catalogue.headings.size())));
            const double coveragePenalty=target>1?Clamp((target-used)/(target-1)):0;
            // The hand-made reference has about 120--135 degrees at its
            // lower decile and four to five headings in a typical window.
            // Extra turns cannot compensate for reusing only two headings.
            const double diversityPenalty=(std::max)(coveragePenalty*.65,Clamp((135-result.turnDegrees)/135)*.5);
            const double runPenalty=(std::max)(Clamp((result.longestDirectionRun-4)/5),Clamp((result.longestGeometryRun-3)/4));
            result.penalty=(std::max)({result.penalty,diversityPenalty,runPenalty,
                Clamp((result.longestGeometryCount-2)/2),Clamp((result.longestPattern-4)/5)});
            return result;
        }
    }

    // Native angles and repetitions are measured on the original interfaces,
    // not on uniformly resampled or smoothed headings. Geometry IDs coalesce
    // equivalent art so swapping textures cannot evade repetition detection.
    inline Stats AnalyzeNative(const std::vector<Detail::Point>& path,const DirectionCatalogue& catalogue,
        const std::vector<int>& geometry={},double window=10.0)
    {
        Stats result;
        if(path.size()<2 || !(window>0) || !std::isfinite(window))return result;
        const auto distance=Detail::Distances(path);const double total=distance.back(),epsilon=window*1e-9;
        if(total+epsilon<window)return result;
        const auto add=[&](double begin) {
            const auto measured=Detail::NativeMeasure(path,distance,begin,window,catalogue,geometry);
            ++result.windows;result.monotonous+=measured.penalty>=.40;
            result.penalty+=measured.penalty;result.worst=(std::max)(result.worst,measured.penalty);
            result.detour+=measured.detour;result.smoothedDetour+=measured.smoothedDetour;
            result.angleShare+=measured.angleShare;result.lateral+=measured.lateral;
            result.turnDegrees+=measured.turnDegrees;result.angleCoverage+=measured.angleCoverage;result.angleTypes+=measured.angleTypes;
            result.longestDirectionRun=(std::max)(result.longestDirectionRun,measured.longestDirectionRun);
            result.longestGeometryRun=(std::max)(result.longestGeometryRun,measured.longestGeometryRun);
            result.longestPattern=(std::max)(result.longestPattern,measured.longestPattern);
            result.longestGeometryCount=(std::max)(result.longestGeometryCount,measured.longestGeometryCount);
        };
        double last=-1;
        for(int i=0;i*window/10.0+window<=total+epsilon;++i){last=i*window/10.0;add(last);}
        if(last<0 || total-window-last>epsilon)add(total-window);
        if(result.windows) {
            result.detour/=result.windows;result.smoothedDetour/=result.windows;result.angleShare/=result.windows;result.lateral/=result.windows;
            result.turnDegrees/=result.windows;result.angleCoverage/=result.windows;result.angleTypes/=result.windows;
        }
        return result;
    }
    inline Window TailNativeMeasure(const std::vector<Detail::Point>& path,const DirectionCatalogue& catalogue,
        const std::vector<int>& geometry={},double window=10.0)
    {
        if(path.size()<2 || !(window>0) || !std::isfinite(window))return {};
        const auto distance=Detail::Distances(path);
        if(distance.back()+window*1e-9<window)return {};
        return Detail::NativeMeasure(path,distance,distance.back()-window,window,catalogue,geometry);
    }
}
