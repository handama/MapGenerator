#pragma once
#include "MapGenHillSurface.h"
#include "MapGenConnectionAudit.h"
#include "MapGenLandformOutline.h"
#include "MapGenPathStyle.h"
#include "MapGenMacroContour.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <map>
#include <optional>
#include <queue>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace MapGenShorePath {
using XY=std::pair<int,int>;
using Point=std::pair<double,double>;
static constexpr int DX[4]={0,1,0,-1},DY[4]={-1,0,1,0};
struct Stats {int arcs=0,goals=0,offsets=0,corners=0,runs=0,commits=0,accepted=0,returns=0,lateral=0,shortened=0;
    int catalogueWindows=0,catalogueChoices=0,catalogueAccepted=0;
    int surveyedSites=0,editableWindows=0,clippedWindows=0;
    int legacyOffered=0,legacyAccepted=0;};
struct Controls {
    bool cliffs=false;
    bool smoothShoreBends=true;
    bool repairStyleRuns=false;
    bool prioritizeRepeatedGeometry=false;
    bool preserveBendWidth=false;
    bool examplesOnly=false;
    bool reviewDirection=false;
    bool includeAlternateShoulders=false;
    bool includeRiverBankExamples=false;
    bool balanceCliffSites=false;
    bool offerLegacyWave=false;
    int maximumSlot=40,maxChanges=10,totalBudget=14000,arcBudget=800,returnChance=20;
    double maxDeviation=4.5;
    MapGenControls::WaveRange terrainWave=1.;
    double maxDirectionRun=0;
    double maxPatternRun=0;
    int maxGeometryRun=0;
    std::vector<int> slots;
    std::vector<XY> styleAnchors;
    std::vector<XY> narrowReturnAnchors;
    std::vector<XY> pathSearchAnchors;
    std::vector<MapGenMacroContour::NativeSite> macroSites;
    std::map<XY,double> rampSpanningRuns;
    // Complete pieces that anchor the contour can count towards a run
    // even if this edit cannot replace them.
    std::function<bool(int)> contextPiece;
    std::function<bool(int,int)> meetsRamp;
    std::function<double(const std::set<XY>&)> deviationLimit;
    std::function<bool(int,int,int,const std::set<XY>&)> placementFits;
};
inline double SquaredDistanceToLine(Point at,const std::vector<Point>& line) {
    double best=1e40;
    for(size_t i=1;i<line.size();++i) {
        const double x=line[i].first-line[i-1].first,y=line[i].second-line[i-1].second;
        const double length=x*x+y*y;
        const double t=length?(std::max)(0.0,(std::min)(1.0,((at.first-line[i-1].first)*x+(at.second-line[i-1].second)*y)/length)):0;
        const double dx=at.first-line[i-1].first-t*x,dy=at.second-line[i-1].second-t*y;
        best=(std::min)(best,dx*dx+dy*dy);
    }
    return best;
}
inline double DistanceToLine(Point at,const std::vector<Point>& line) {
    return std::sqrt(SquaredDistanceToLine(at,line));
}
inline bool WithinDeviation(const std::vector<Point>& reference,const std::vector<Point>& line,double limit) {
    return std::none_of(line.begin(),line.end(),[&](Point at) { return DistanceToLine(at,reference)>limit; });
}
inline double NativeTurnShare(const std::vector<Point>& line) {
    int runs = 0;
    double span = 0.;
    MapGenPathStyle::ForEachDirectionRun(line,[&](size_t,size_t,double length) {
        ++runs;
        span += length;
    });
    return std::clamp(4.*(runs-1)/(std::max)(1.,span),0.,1.);
}
inline bool Inside(const std::vector<Point>& p,double x,double y) {
    bool yes=false;
    for(size_t i=0,j=p.size()-1;i<p.size();j=i++)if((p[i].second>y)!=(p[j].second>y)
        && x<(p[j].first-p[i].first)*(y-p[i].second)/(p[j].second-p[i].second)+p[i].first)yes=!yes;
    return yes;
}
using MotifKey = std::tuple<int,int,int,int,int,int,bool>;
struct MotifStep { int x, y, slot, in; };
using Motifs = std::map<MotifKey,std::vector<std::vector<MotifStep>>>;

struct Arc {
    std::vector<int> ids, in;
    uint32_t rank;
    bool strip = false;
    double penalty = 0;
    int monotonous = 0;
    double excess = 0, returnDepth = 0, rampExcess = 0;
    int shoreRepeat = 0;
    size_t alternativesAtSite = 0;
    bool offsetPair = false;
    size_t macroOrder = (std::numeric_limits<size_t>::max)();
    bool catalogueOnly=false;
    bool legacyWave=false;
};

// Keep the original IDs valid for the queued sites. Only the ports of the
// removed images leave the live index; every new image gets a fresh ID.
// The caller publishes here only after its native and terrain proofs succeed.
template<class Piece,class Shapes,class Ports>
void PublishSplice(std::vector<Piece>& pieces,const Shapes& shapes,Ports& ports,
                   const std::vector<int>& removed,const std::vector<Piece>& placed)
{
    const auto key=[&](const Piece& piece,int end) {
        const auto& p=shapes[piece.slot].link.ends[end];
        return std::make_tuple(piece.x+p.x,piece.y+p.y,p.dir,p.side,piece.base);
    };
    for(int id:removed) for(int end=0;end<2;++end) {
        auto it=ports.find(key(pieces[id],end));
        if(it!=ports.end() && it->second.first==id) ports.erase(it);
    }
    for(const auto& piece:placed) {
        const int id=static_cast<int>(pieces.size());
        pieces.push_back(piece);
        for(int end=0;end<2;++end) ports[key(piece,end)]={id,end};
    }
}

// Transfer queued stations through an accepted reroute on the same chain.
// Using relative arc length also works when the two solutions differ in
// image count. A later site must still follow actual ports between its ends.
inline std::vector<double> ContourStations(const std::vector<Point>& line)
{
    std::vector<double> stations(line.size());
    for (size_t i = 1; i < line.size(); ++i)
        stations[i] = stations[i-1] + std::hypot(line[i].first-line[i-1].first,line[i].second-line[i-1].second);
    return stations;
}

// Give the native path search a tangent on either side of a measured
// corner. The two fixed ports stay put. Averaging the original arms at
// equal physical distances progressively rounds their junction, regardless
// of how many TMP pieces each arm uses. This is a ranking guide only.
inline std::vector<Point> RoundedCornerGuide(const std::vector<Point>& points,XY pivot,double maxDeviation)
{
    using MapGenPathStyle::Detail::At;
    if(points.size()<3 || maxDeviation<=0.) return {};
    const auto station=ContourStations(points);
    const double total=station.back();
    size_t middle=0;
    double nearest=std::numeric_limits<double>::infinity();
    for(size_t i=1;i+1<points.size();++i) {
        const double gap=std::hypot(points[i].first-pivot.first,points[i].second-pivot.second);
        if(gap<nearest) {nearest=gap;middle=i;}
    }
    if(nearest>4. || !middle) return {};
    const double radius=(std::min)({7.,station[middle],total-station[middle]});
    if(radius<2.) return {};
    const auto sample=[&](double at) {size_t segment=0;return At(points,station,at,segment);};
    const auto a=sample(station[middle]-radius),b=sample(station[middle]+radius),c=points[middle];
    const double ax=c.first-a.first,ay=c.second-a.second,bx=b.first-c.first,by=b.second-c.second;
    if(ax*bx+ay*by>.8660254*std::hypot(ax,ay)*std::hypot(bx,by)) return {};
    std::vector<Point> result{points.front()};
    for(int i=1;i<8;++i) {
        const double pos=total*i/8.;
        auto original=sample(pos);
        if(std::abs(pos-station[middle])<radius) {
            const double t=(pos-station[middle]+radius)/(2.*radius),u=1.-t;
            const double dx=u*u*a.first+2*u*t*c.first+t*t*b.first-original.first;
            const double dy=u*u*a.second+2*u*t*c.second+t*t*b.second-original.second;
            const double weight=(std::min)(1.,maxDeviation/(std::max)(1e-8,std::hypot(dx,dy)));
            original.first+=weight*dx;original.second+=weight*dy;
        }
        result.push_back(original);
    }
    result.push_back(points.back());
    return result;
}

struct SpliceHistory {
    std::vector<std::pair<int,int>> replaced;
    std::pair<int,int> Current(int id,int entry) const {
        while(id>=0 && static_cast<size_t>(id)<replaced.size() && replaced[id].first>=0) {
            const auto [next,flip]=replaced[id];
            id=next; entry^=flip;
        }
        return {id,entry};
    }
    std::vector<double> Record(const Arc& arc,const std::vector<Point>& old,const std::vector<Point>& path,
                const std::vector<int>& entry,int first)
    {
        const auto from=ContourStations(old);
        auto to=ContourStations(path);
        if(from.size()!=arc.ids.size()+1 || to.size()!=entry.size()+1 || entry.empty() || from.back()<=0) return {};
        replaced.resize(first+entry.size(),{-1,0});
        size_t j=0;
        for(size_t i=0;i<arc.ids.size();++i) {
            const double at=(from[i]+from[i+1])*.5*to.back()/from.back();
            while(j+1<entry.size() && to[j+1]<at) ++j;
            replaced[arc.ids[i]]={first+static_cast<int>(j),arc.in[i]^entry[j]};
        }
        return to;
    }
};

// Once the initial fits are in place, their new shoulders can have simple
// geometry at positions which were not present in the first survey. Keep
// track of the edited native edges so the second survey only proposes work
// on those reaches. The existing motif catalogue and live port graph remain
// valid, including fixed ramp middles in the measured path.
using ChangedNativeEdges=std::map<MapGenMacroContour::NativeChain*,std::map<std::pair<Point,Point>,int>>;
inline auto EdgeKey(Point a,Point b) {return a<b ? std::make_pair(a,b) : std::make_pair(b,a);}

template<class Pieces,class Shapes,class Next>
std::vector<Arc> ChangedWindows(std::vector<MapGenMacroContour::NativeSite>& sites,ChangedNativeEdges& changed,
    const Pieces& pieces,const Shapes& shapes,const Next& next,const SpliceHistory& history,uint32_t seed,
    size_t remaining=(std::numeric_limits<size_t>::max)(), MapGenMacroContour::FitLimits limits = {})
{
    struct Target { MapGenMacroContour::NativeSite site; int id; };
    std::vector<Target> targets;
    for(const auto& original:sites) {
        const auto found=changed.find(original.chain.get());
        if(found==changed.end()) continue;
        const auto& chain=*original.chain;
        const size_t count=chain.points.size()-(chain.closed ? 0 : 1);
        std::vector<double> ends(count);
        std::vector<int> owners(count,-1);
        for(size_t i=0;i<count;++i) {
            const auto a=chain.points[i],b=chain.points[(i+1)%chain.points.size()];
            ends[i]=(i ? ends[i-1] : 0.)+std::hypot(b.first-a.first,b.second-a.second);
            const auto piece=found->second.find(EdgeKey(a,b));
            if(piece!=found->second.end() && history.Current(piece->second,0).first==piece->second)
                owners[i]=piece->second;
        }
        if(ends.empty() || ends.back()<10) {changed.erase(found);continue;}
        const auto owner=[&](double station) {
            const auto it=std::lower_bound(ends.begin(),ends.end(),station);
            return owners[(std::min)(size_t(it-ends.begin()),count-1)];
        };
        struct Peak { double risk=0; XY center{}; int owner=-1,span=0; };
        const int bins=static_cast<int>(std::ceil(ends.back()));
        std::vector<Peak> peaks(bins);
        MapGenMacroContour::SurveyStations(chain.points,chain.closed,
            [&](double x,double y,int span,double risk,double station) {
                if(risk<.80*span*span/900.) return;
                const int bin=std::clamp(static_cast<int>(station),0,bins-1);
                if(risk>peaks[bin].risk)
                    peaks[bin]={risk,{static_cast<int>(std::lround(x)),static_cast<int>(std::lround(y))},owner(station),span};
            },[&](double,double,double station,int){return owner(station)>=0;},limits);
        std::vector<int> order;
        for(int i=0;i<bins;++i) if(peaks[i].owner>=0) order.push_back(i);
        std::stable_sort(order.begin(),order.end(),[&](int a,int b){return peaks[a].risk>peaks[b].risk;});
        std::vector<bool> claimed(bins);
        for(int bin:order) {
            if(claimed[bin]) continue;
            const auto& peak=peaks[bin];
            const auto& p=pieces[peak.owner];
            targets.push_back({{peak.center,peak.risk,{{p.x,p.y,shapes[p.slot].tile,p.base}},original.chain},peak.owner});
            const int radius=(std::min)(8,static_cast<int>(peak.span*.45));
            for(int k=-radius;k<=radius;++k) {
                const int pos=bin+k;
                if(chain.closed) claimed[(pos+bins)%bins]=true;
                else if(pos>=0 && pos<bins) claimed[pos]=true;
            }
        }
        changed.erase(found);
    }
    std::stable_sort(targets.begin(),targets.end(),[](const Target& a,const Target& b) {
        return a.site.severity!=b.site.severity ? a.site.severity>b.site.severity : a.site.center<b.site.center;
    });
    std::vector<Arc> offers;
    for(auto& target:targets) {
        if(!remaining) break;
        Arc arc{{target.id},{0},0};
        arc.catalogueOnly=true;
        arc.macroOrder=sites.size();
        arc.rank=MapGenHills::Hash(target.site.center.first,target.site.center.second,seed);
        bool before=true,after=true;
        while((before || after) && arc.ids.size()<10) {
            const bool left=before && (!after || arc.ids.size()%2==1);
            auto peer=left ? next(arc.ids.front(),arc.in.front()) : next(arc.ids.back(),arc.in.back()^1);
            if(peer.first<0 || std::find(arc.ids.begin(),arc.ids.end(),peer.first)!=arc.ids.end()) {
                (left ? before : after)=false;
                continue;
            }
            if(left) {arc.ids.insert(arc.ids.begin(),peer.first);arc.in.insert(arc.in.begin(),peer.second^1);}
            else {arc.ids.push_back(peer.first);arc.in.push_back(peer.second);}
            if(arc.ids.size()==4 || arc.ids.size()==7 || arc.ids.size()==10) offers.push_back(arc);
        }
        if(!offers.empty() && offers.back().macroOrder==sites.size()) {
            sites.push_back(std::move(target.site));
            --remaining;
        }
    }
    return offers;
}

template<class Port>
inline MotifKey MotifBetween(const Port& start,const Port& goal,bool shorten)
{
    return {goal.x-start.x,goal.y-start.y,start.dir,start.side,goal.dir,goal.side,shorten};
}

struct ObservedNativePaths {
    Motifs examples;
    std::map<MapGenMacroContour::PieceKey,std::vector<size_t>> sites;
    // Five centred spans and four short spans starting at the pivot, one
    // in each traversal direction at two lengths.
    std::vector<std::array<std::optional<Arc>,9>> windows;
    std::vector<std::vector<Arc>> rampWings;
};

// Geometry-only catalogue. No terrain is mutated during this survey. The
// caller owns collision, wet/dry support, traversal and final native proofs.
template<class Pieces,class Shapes,class Next,class PortPoint,class EndPorts>
inline ObservedNativePaths ObserveNativePaths(const Pieces& pieces,const Shapes& shapes,const Next& next,
    const PortPoint& portPoint,const EndPorts& endPorts,const std::vector<int>& geometry,const Controls& control,uint32_t seed)
{
    // Record actual connected stretches on this water body or cliff plane.
    // Two paths can share their full native endpoint state while taking
    // different courses between the ports. Relative origins allow a proven
    // geometry to be tried elsewhere without copying any map coordinates.
    Motifs localExamples, singleShoulders;
    std::map<MapGenMacroContour::PieceKey,std::vector<size_t>> macroOrderAt;
    std::vector<std::array<std::optional<Arc>,9>> localOffers(control.macroSites.size());
    std::vector<std::vector<Arc>> rampWings(control.macroSites.size());
    for(size_t n=0;n<control.macroSites.size();++n) {
        for(const auto& key:control.macroSites[n].pieces) macroOrderAt[key].push_back(n);
    }
    if (!control.macroSites.empty()) {
        for(size_t i=0;i<pieces.size();++i) for(int entry=0;entry<2;++entry) {
            Arc source{{},{},0};
            int id=static_cast<int>(i), in=entry;
            const auto& head=pieces[i];
            if(head.slot<=0 || head.slot>control.maximumSlot) continue;
            const auto headSite=macroOrderAt.find({head.x,head.y,shapes[head.slot].tile,head.base});
            auto wing=macroOrderAt.end();
            if(control.meetsRamp && control.meetsRamp(id,in))
                wing=macroOrderAt.find({head.x,head.y,shapes[head.slot].tile,head.base});
            double turnLeft=0, turnRight=0;
            Point previous{};
            for(int n=0;n<14 && id>=0;++n) {
                const auto& piece=pieces[id];
                if(piece.slot<=0 || piece.slot>control.maximumSlot || shapes[piece.slot].frames.empty()
                    || std::find(source.ids.begin(),source.ids.end(),id)!=source.ids.end()) break;
                source.ids.push_back(id);
                source.in.push_back(in);
                const auto a=portPoint(piece,in), b=portPoint(piece,in^1);
                const Point direction{b.first-a.first,b.second-a.second};
                const double cross=previous.first*direction.second-previous.second*direction.first;
                turnLeft=(std::max)(turnLeft,cross);
                turnRight=(std::max)(turnRight,-cross);
                previous=direction;
                // A ramp centre can be several fixed cells from either dry
                // cliff. A window centred on it never reaches an editable
                // midpoint. Start at each real outer port and walk *away*
                // from it; the geometry proof still crosses both flanks and
                // the +2 tread. The two wings may change independently.
                if(wing!=macroOrderAt.end() && (n==2 || n==5 || n==8)) {
                    for(size_t owner:wing->second) {
                        auto offer=source;
                        offer.rank=MapGenHills::Hash(head.x,head.y,seed);
                        offer.macroOrder=owner;
                        offer.catalogueOnly=true;
                        rampWings[owner].push_back(std::move(offer));
                    }
                }
                if(n==3 || n==5 || n==7 || n==10 || n==13) {
                    // If the corner itself meets a ramp, beach collar or road,
                    // either arm can start turning earlier while its opposite
                    // arm stays fixed. Retain both traversals from the same
                    // nearest owner; the full two-arm proof still decides.
                    if(headSite!=macroOrderAt.end() && (n==3 || n==5)) for(size_t owner:headSite->second) {
                        const auto anchor=control.macroSites[owner].center;
                        const auto priority=[&](const auto& p) {
                            return std::make_tuple(std::abs(p.x-anchor.first)+std::abs(p.y-anchor.second),p.x,p.y);
                        };
                        auto& offer=localOffers[owner][5+entry+(n==5?2:0)];
                        if(!offer || priority(head)<priority(pieces[offer->ids.front()])) {
                            offer=source;
                            offer->rank=MapGenHills::Hash(head.x,head.y,seed);
                            offer->macroOrder=owner;
                            offer->catalogueOnly=true;
                        }
                    }
                    const auto& middle=pieces[source.ids[n/2]];
                    const auto site=macroOrderAt.find({middle.x,middle.y,shapes[middle.slot].tile,middle.base});
                    if(site!=macroOrderAt.end()) for(size_t owner:site->second) {
                        const auto anchor=control.macroSites[owner].center;
                        // Offer several distinct pairs of ends at each site.
                        // Center them on the risk peak before looking at the
                        // expensive frame, corridor and surface predicates.
                        const int d=std::abs(anchor.first-middle.x)+std::abs(anchor.second-middle.y);
                        const size_t lengthClass=n==13 ? 0 : n==10 ? 1 : n==7 ? 2 : n==5 ? 3 : 4;
                        auto& offer=localOffers[owner][lengthClass];
                        // Compare distances directly. Encoding them in the four
                        // high bits turned a 16-cell distance back into zero.
                        const uint32_t rank=MapGenHills::Hash(piece.x,piece.y,seed);
                        const auto previousDistance=[&]() {
                            const auto& p=pieces[offer->ids[n/2]];
                            return std::abs(anchor.first-p.x)+std::abs(anchor.second-p.y);
                        };
                        if(!offer || std::make_pair(d,rank)<std::make_pair(previousDistance(),offer->rank)) {
                            offer=source;
                            offer->rank=rank;
                            offer->macroOrder=owner;
                            offer->catalogueOnly=true;
                        }
                    }
                }
                // Two short single bends can enclose an inflection across
                // their joint. Keep these separately during collection so a
                // common shoulder cannot crowd compound paths out of a port.
                const bool compound=n>=3 && n<9 && turnLeft>=.75 && turnRight>=.75;
                const bool shoulder=n>=1 && n<=4 && ((turnLeft>=.75)!=(turnRight>=.75));
                if(compound || shoulder) {
                    const auto [from,to]=endPorts(source);
                    auto& choices=(compound ? localExamples : singleShoulders)[MotifBetween(from,to,false)];
                    const auto sameGeometry=[&](const auto& old) {
                        if(old.size()!=source.ids.size()) return false;
                        for(size_t k=0;k<old.size();++k) {
                            const auto& p=pieces[source.ids[k]];
                            if(old[k].x!=p.x-from.x || old[k].y!=p.y-from.y || old[k].in!=source.in[k]
                                || geometry[old[k].slot]!=geometry[p.slot]) return false;
                        }
                        return true;
                    };
                    if(choices.size()<(compound ? 6u : 2u) && std::none_of(choices.begin(),choices.end(),sameGeometry)) {
                        auto& steps=choices.emplace_back();
                        for(size_t k=0;k<source.ids.size();++k) {
                            const auto& p=pieces[source.ids[k]];
                            steps.push_back({p.x-from.x,p.y-from.y,p.slot,source.in[k]});
                        }
                    }
                }
                const auto following=next(id,in^1);
                id=following.first;
                in=following.second;
            }
        }
    }
    for(auto& entry:singleShoulders) {
        auto& into=localExamples[entry.first];
        into.insert(into.end(),std::make_move_iterator(entry.second.begin()),std::make_move_iterator(entry.second.end()));
    }
    return {std::move(localExamples),std::move(macroOrderAt),std::move(localOffers),std::move(rampWings)};
}

// Index real strips by their incoming native port. Their exit positions
// enumerate buildable interior joints, including joints that move both
// along the bank and across it. Build this index once per terrain survey.
struct ObservedJoints {
    explicit ObservedJoints(const Motifs& paths) : paths(paths) {
        for (const auto& entry : paths) {
            const auto& [x,y,inDir,inSide,outDir,outSide,shortened] = entry.first;
            if (!shortened && !entry.second.empty())
                from[inDir*2+inSide-1].push_back(&entry);
        }
    }
    const Motifs& paths;
    std::array<std::vector<const Motifs::value_type*>,8> from;
};

// Hold the outer joins. Find a compatible second half for each reachable
// first half, with the outgoing and incoming ports facing one another on
// the same edge and agreeing on the side. Alternate options from the two
// sides so a blocked inside shoulder leaves room for an outside bend.
template<class Port>
inline Motifs JoinObservedPaths(const ObservedJoints& joints,const Port& start,const Port& middle,
                                const Port& goal,uint32_t seed,double room=4.,
                                const std::function<double(const std::vector<MotifStep>&,int,int)>& preview={})
{
    Motifs result;
    const int dx=goal.x-start.x,dy=goal.y-start.y;
    const double length=std::hypot(dx,dy);
    if(length<1) return result;
    using Variants=Motifs::mapped_type;
    struct Joint { const Variants *left,*right; int x,y; double cost; uint32_t rank; };
    std::array<std::vector<Joint>,2> sides;
    for(const auto* sample:joints.from[start.dir*2+start.side-1]) {
        const auto& [x,y,inDir,inSide,outDir,outSide,shortened]=sample->first;
        const int entryX=x+DX[outDir], entryY=y+DY[outDir];
        const int moveX=start.x+entryX-middle.x, moveY=start.y+entryY-middle.y;
        const double along=(moveX*dx+moveY*dy)/length, across=(moveY*dx-moveX*dy)/length;
        if(std::abs(along)>length*.20 || std::abs(across)<.75 || std::abs(across)>room+.5) continue;
        auto entry=middle;
        entry.x=start.x+entryX; entry.y=start.y+entryY; entry.dir=outDir^2; entry.side=outSide;
        const auto other=joints.paths.find(MotifBetween(entry,goal,false));
        if(other==joints.paths.end() || other->second.empty()) continue;
        const auto rank=MapGenHills::Hash(entryX,entryY,seed ^ unsigned(outDir*2+outSide));
        const double desired=room*(.56+(seed%29)*.01);
        const double cost=std::abs(std::abs(across)-desired)+.28*std::abs(along);
        sides[across>0].push_back({&sample->second,&other->second,entryX,entryY,cost,rank});
    }
    constexpr size_t perSide=8;
    using Path=std::vector<MotifStep>;
    const auto bestHalf=[&](const Variants& choices,int x,int y,unsigned rank)->const Path* {
        const Path* best=nullptr;
        double cost=std::numeric_limits<double>::infinity();
        const size_t first=rank%choices.size();
        for(size_t j=0;j<choices.size();++j) {
            const auto& path=choices[(first+j)%choices.size()];
            if(!preview) return &path;
            const double candidate=preview(path,x,y);
            if(candidate<cost) {cost=candidate;best=&path;}
        }
        return best;
    };
    std::array<std::vector<Path>,2> fitted;
    // Rank the available geometry, not the first eight joints on an
    // empty plane. An occupied riverbank can block every native half at
    // the ideal displacement but still admit a nearby shoulder.
    for(size_t sign=0;sign<sides.size();++sign) {
        auto& side=sides[sign];
        std::sort(side.begin(),side.end(),
            [](const Joint& a,const Joint& b){return std::tie(a.cost,a.rank)<std::tie(b.cost,b.rank);});
        auto& accepted=fitted[sign];
        for(const auto& joint:side) {
            const auto* left=bestHalf(*joint.left,0,0,joint.rank);
            if(!left) continue;
            const auto* right=bestHalf(*joint.right,joint.x,joint.y,joint.rank>>16);
            if(!right) continue;
            auto& path=accepted.emplace_back(*left);
            for(auto step:*right) {step.x+=joint.x;step.y+=joint.y;path.push_back(step);}
            if(accepted.size()==perSide) break;
        }
    }
    auto& paths=result[MotifBetween(start,goal,false)];
    for(size_t i=0;i<perSide;++i) for(auto& side:fitted) if(i<side.size()) paths.push_back(std::move(side[i]));
    return result;
}

// Fit a short native shoreline between two fixed ports. Unlike the scenic
// reroutes, this enforces the six-cell limit even on a quiet section of coast.
// Half-cell coordinates keep collinearity exact across wide and diagonal TMPs.
template<class Piece,class Shapes,class Fits,class Commit>
bool BendStraightShore(const std::vector<Piece>& pieces, const Shapes& shapes,
    const std::vector<std::pair<int,int>>& chain, int begin, int count, int limit,
    unsigned seed, std::optional<XY> previousEnd, std::optional<XY> followingEnd, Fits fits, Commit commit,
    const std::vector<int>& palette = {}, const std::function<bool(int,int,int)>& materialFits = {},
    const std::function<void(const std::vector<int>&,const std::vector<Piece>&,double)>& partialFit = {},
    bool allowReturnAtRamp = false, bool measureCliffCells = false)
{
    const auto port = [&](const Piece& p,int end) {
        auto e = shapes[p.slot].link.ends[end];
        e.x += p.x; e.y += p.y;
        return e;
    };
    const auto point = [](const auto& e) { return XY{2*e.x+DX[e.dir],2*e.y+DY[e.dir]}; };
    const auto oldPort = [&](int i, bool exit) {
        const auto [id,entry]=chain[i];
        return port(pieces[id],entry ^ static_cast<int>(exit));
    };
    const auto start=oldPort(begin,false), goal=oldPort(begin+count-1,true);
    const auto a=point(start), b=point(goal);
    const int vx=b.first-a.first, vy=b.second-a.second;
    const int chord=vx*vx+vy*vy;
    if (!chord) return false;
    // An end tucked into a ramp has a fixed bearing. A legal corner can
    // have to step back one cell to clear the flank before it turns into
    // the neighbouring wall. Ordinary shore bends keep their monotone fit.
    const int endRoom = allowReturnAtRamp ? static_cast<int>(2*std::sqrt(chord)) : 0;
    const int sideRoom = allowReturnAtRamp ? 36 : 20;

    std::vector<int> removed;
    std::set<XY> old;
    for (int i=begin;i<begin+count;++i) {
        const int id=chain[i].first;
        removed.push_back(id);
        const auto& p=pieces[id];
        for (const auto& f:shapes[p.slot].frames) old.emplace(p.x+f.x,p.y+f.y);
    }
    const int level=pieces[removed.front()].base;
    std::vector<Piece> path;
    std::vector<XY> points{a};
    const auto excess = [&](const std::vector<XY>& middle) {
        std::vector<XY> line;
        if (previousEnd) line.push_back(*previousEnd);
        line.push_back(point(oldPort(0,false)));
        for (int i=0;i<begin;++i) line.push_back(point(oldPort(i,true)));
        line.insert(line.end(),middle.begin()+1,middle.end());
        for (size_t i=begin+count;i<chain.size();++i) line.push_back(point(oldPort(static_cast<int>(i),true)));
        if (followingEnd) line.push_back(*followingEnd);
        if (measureCliffCells) {
            std::vector<Point> native;
            native.reserve(line.size());
            for (const auto [x,y] : line) native.emplace_back(x*.5,y*.5);
            return static_cast<double>(MapGenPathStyle::CliffDirectionCellExcess(native,limit));
        }
        double sum=0.;
        XY last{}, first=line.front();
        for(size_t i=1;i<line.size();++i) {
            const XY d{line[i].first-line[i-1].first,line[i].second-line[i-1].second};
            if (d==XY{}) continue;
            if (last.first*d.second != last.second*d.first || last.first*d.first+last.second*d.second <= 0) {
                sum += (std::max)(0.,.5*std::hypot(line[i-1].first-first.first,line[i-1].second-first.second)-limit);
                first=line[i-1];
            }
            last=d;
        }
        return sum+(std::max)(0.,.5*std::hypot(line.back().first-first.first,line.back().second-first.second)-limit);
    };
    std::vector<XY> before{a};
    for(int i=begin;i<begin+count;++i) before.push_back(point(oldPort(i,true)));
    const double baseline=excess(before);
    if (baseline<1e-6) return false;
    int budget=1400, proposals=0;
    const int slotCount=palette.empty() ? 40 : static_cast<int>(palette.size());
    const int firstSlot=seed%slotCount;
    const auto indexOf = [](const auto& port) {
        return port.dir>=0 && port.dir<4 && port.side>=1 && port.side<=2 ? port.dir*2+port.side-1 : -1;
    };
    std::array<std::vector<std::pair<int,int>>,8> byEntrance;
    for (int n=0; n<slotCount; ++n) {
        const int index=(firstSlot+n)%slotCount;
        const int slot=palette.empty() ? index+1 : palette[index];
        const auto& shape=shapes[slot];
        if (shape.frames.empty()) continue;
        for (int from=0; from<2; ++from) {
            const int entry = indexOf(shape.link.ends[from]);
            if (entry >= 0) byEntrance[entry].emplace_back(slot,from);
        }
    }
    using Port = decltype(port(pieces.front(), 0));
    using Geometry = std::array<int,9>;
    struct Offer {
        Piece piece;
        Port following;
        XY end;
        Geometry geometry;
        size_t firstFrame, afterFrame;
        bool reachesGoal;
    };
    std::map<std::tuple<int,int,int,int>,std::vector<Offer>> offersByPort;
    std::map<XY,size_t> frameIds;
    std::vector<size_t> offerFrames;
    std::vector<uint8_t> occupied;
    constexpr size_t BlockedFrame = static_cast<size_t>(-1);
    // Each arrival at the same world port has the same material and frames
    // available in this splice. Only the path's temporary occupancy changes.
    // Keep one list per port, in seeded order, for as long as no edit lands.
    const auto offersAt = [&](const Port& incoming) -> const std::vector<Offer>& {
        auto [entry, fresh] = offersByPort.try_emplace({incoming.x,incoming.y,incoming.dir,incoming.side});
        auto& offers = entry->second;
        const int entrance = indexOf(incoming);
        if (!fresh || entrance < 0) return offers;
        const auto previous = point(incoming);
        for (const auto& [slot,from] : byEntrance[entrance]) {
            const auto& shape=shapes[slot];
            const auto& e=shape.link.ends[from];
            const Piece p{incoming.x-e.x,incoming.y-e.y,slot,level};
            const auto out=port(p,from^1);
            const auto end=point(out);
            const int along=(end.first-a.first)*vx+(end.second-a.second)*vy;
            const int advance=(end.first-previous.first)*vx+(end.second-previous.second)*vy;
            const int across=(end.second-a.second)*vx-(end.first-a.first)*vy;
            if (advance < -endRoom || (allowReturnAtRamp && along < -endRoom)
                || along > chord+endRoom || across*across > sideRoom*chord) continue;
            const size_t firstFrame = offerFrames.size();
            for (const auto& f : shape.frames) {
                const XY at{p.x+f.x,p.y+f.y};
                const auto [frame, inserted] = frameIds.try_emplace(at,BlockedFrame);
                if (inserted && fits(at,old)) {
                    frame->second = occupied.size();
                    occupied.push_back(0);
                }
                if (frame->second == BlockedFrame) break;
                offerFrames.push_back(frame->second);
            }
            // A dry face and its wet counterpart can have identical
            // ports, bounds and anchor. A wet foot cannot stand on dry
            // ground. The supplied catalogue already canonicalizes the
            // full native footprint and material, so keep each such slot.
            if (offerFrames.size()-firstFrame != shape.frames.size() || (materialFits && !materialFits(slot,p.x,p.y))) {
                offerFrames.resize(firstFrame);
                continue;
            }
            auto following=out;
            following.x+=DX[out.dir]; following.y+=DY[out.dir]; following.dir^=2;
            const bool reachesGoal = out.x==goal.x && out.y==goal.y && out.dir==goal.dir && out.side==goal.side;
            offers.push_back({p,following,end,
                {out.x,out.y,out.dir,out.side,p.x,p.y,shape.w,shape.h,palette.empty() ? 0 : slot},
                firstFrame,offerFrames.size(),reachesGoal});
        }
        return offers;
    };
    std::vector<std::vector<Geometry>> triedAtDepth(static_cast<size_t>(count)+3);
    const auto search = [&](auto&& self,const Port& incoming)->bool {
        if (--budget<0 || proposals>=20 || path.size()>=triedAtDepth.size()) return false;
        auto& seen = triedAtDepth[path.size()];
        seen.clear();
        for (const auto& offer : offersAt(incoming)) {
            if (std::find(points.begin(),points.end(),offer.end)!=points.end()
                || std::any_of(offerFrames.begin()+offer.firstFrame,offerFrames.begin()+offer.afterFrame,
                    [&](size_t at) { return occupied[at]; })
                || std::find(seen.begin(),seen.end(),offer.geometry)!=seen.end()) continue;
            seen.push_back(offer.geometry);
            path.push_back(offer.piece); points.push_back(offer.end);
            for (size_t i = offer.firstFrame; i < offer.afterFrame; ++i) occupied[offerFrames[i]] = 1;
            if (offer.reachesGoal) {
                const double debt=excess(points);
                if (debt+1e-6<baseline) {
                    if(partialFit && debt>1e-7) partialFit(removed,path,debt);
                    else {
                        ++proposals;
                        if (commit(removed,path)) return true;
                    }
                }
            } else if (self(self,offer.following)) return true;
            for (size_t i = offer.firstFrame; i < offer.afterFrame; ++i) occupied[offerFrames[i]] = 0;
            path.pop_back(); points.pop_back();
            if (budget<0 || proposals>=20) return false;
        }
        return false;
    };
    return search(search,start);
}

template<class Piece,class Shapes,class Next,class Holds,class Eligible,class Commit>
int Refine(const std::vector<Piece>& pieces,const Shapes& shapes,Next next,Holds holds,Eligible eligible,Commit commit,uint32_t seed,Stats* stats=nullptr,const Controls& control={})
{
    const auto wave=control.terrainWave;
    if (wave.base==0.) return 0;
    const MapGenMacroContour::FitLimits fitLimits(wave.detail);
    const auto offset=[&](int slot){return !control.cliffs && MapGenPathStyle::IsShoreOffset(slot);};
    const bool smoothBends = !control.cliffs && control.smoothShoreBends;
    // Let the early example pass shorten a measured pocket without also
    // turning on the general shoreline curve search.
    const bool shortenReturns = smoothBends || (!control.cliffs && control.examplesOnly
        && !control.narrowReturnAnchors.empty());
    std::vector<int> geometry(shapes.size());
    std::vector<uint8_t> corners, offsets;
    std::map<std::vector<int>,int> families;
    for(int slot=1;slot<=control.maximumSlot && slot<static_cast<int>(shapes.size());++slot) {
        auto signature = MapGenPathStyle::NativeGeometry(shapes[slot].link.ends, shapes[slot].frames);
        const auto entry = families.emplace(std::move(signature),static_cast<int>(families.size()));
        geometry[slot] = entry.first->second;
        if (entry.second) {
            const auto& ends = shapes[slot].link.ends;
            corners.push_back(control.cliffs ? MapGenPathStyle::CliffCorner(ends[0],ends[1])
                : MapGenPathStyle::ChangesCourse(ends[0],ends[1]));
            offsets.push_back(offset(slot));
        }
    }
    MapGenPathStyle::DirectionCatalogue angles;
    for(size_t slot=1;slot<shapes.size();++slot)if(!shapes[slot].frames.empty()) {
        const auto& a=shapes[slot].link.ends[0];const auto& b=shapes[slot].link.ends[1];
        const Point v{b.x+.5*DX[b.dir]-a.x-.5*DX[a.dir],b.y+.5*DY[b.dir]-a.y-.5*DY[a.dir]};
        angles.Add(v);angles.Add({-v.first,-v.second});
    }
    angles.Prepare();
    const auto portPoint = [&](const Piece& piece, int end) -> Point {
        const auto& port = shapes[piece.slot].link.ends[end];
        return {piece.x + port.x + .5 * DX[port.dir], piece.y + port.y + .5 * DY[port.dir]};
    };
    const auto polygonOf=[&](const std::vector<Piece>& p,const std::vector<int>& inputs) {
            std::vector<Point> points;
            if(p.empty())return points;
            points.push_back(portPoint(p.front(), inputs.front()));
            for(size_t k=0;k<p.size();++k) points.push_back(portPoint(p[k], inputs[k]^1));
            return points;
        };
    const auto typesOf=[&](const std::vector<Piece>& p) {
        std::vector<int> result;result.reserve(p.size());for(const auto& piece:p)result.push_back(geometry[piece.slot]);return result;
    };
    const auto measure=[&](const std::vector<Piece>& p,const std::vector<int>& inputs) {
        return MapGenPathStyle::AnalyzeNative(polygonOf(p,inputs),angles,typesOf(p));
    };
    const auto& directionLimits = control.reviewDirection ? MapGenPathStyle::ShoreReview : MapGenPathStyle::ShoreFit;
    const auto excess = [&](const auto& path, const auto& inputs, size_t first = 0, size_t last = size_t(-1),
                            bool includeDirection=true) {
        const auto line = polygonOf(path,inputs);
        return MapGenPathStyle::RunExcess(line,typesOf(path),includeDirection ? control.maxDirectionRun : 0,control.maxGeometryRun,
            first,last,control.maxPatternRun,control.cliffs,&corners,&offsets)
            + (includeDirection && control.repairStyleRuns ? MapGenPathStyle::SustainedDirectionExcess(line,first,last,directionLimits) : 0);
    };
    // Both native catalogues use four directions and two sides. Keep the
    // catalogue order within each bucket so equal-cost offers stay stable.
    struct OrientedSlot { int slot, in; };
    std::array<std::vector<OrientedSlot>, 8> byInput, byOutput;
    const auto portIndex = [](int direction, int side) { return direction * 2 + side - 1; };
    static const std::vector<int> shoreSlots{5,6,13,14,21,22,29,30,1,4,7,9,12,15,17,20,23,25,28,31,33,35,37,39};
    const auto& slots = control.slots.empty() ? shoreSlots : control.slots;
    for (int slot : slots) {
        if (shapes[slot].frames.empty()) continue;
        for (int in = 0; in < 2; ++in) {
            const auto& a = shapes[slot].link.ends[in];
            const auto& b = shapes[slot].link.ends[in ^ 1];
            byInput[portIndex(a.dir, a.side)].push_back({slot, in});
            byOutput[portIndex(b.dir, b.side)].push_back({slot, in});
        }
    }
    const bool balanceShoreSites = !control.cliffs && control.repairStyleRuns;
    // Reuse successful native routes at another shoreline window with the
    // same end ports. Only store relative tile origins. The new window
    // still checks each frame, its bank and the actual style improvement.
    Motifs motifs, riverExamples, bankShoulders;
    if (balanceShoreSites) {
        const auto registerMotif = [&](std::initializer_list<std::pair<int,int>> entries, Motifs* examples = nullptr) {
            if (std::any_of(entries.begin(),entries.end(),[&](const auto& item) {
                return item.first >= static_cast<int>(shapes.size()) || shapes[item.first].frames.empty();
            })) return;
            const auto [slot,entry] = *entries.begin();
            const auto from = shapes[slot].link.ends[entry];
            auto expectedPort = from, to = from;
            std::vector<MotifStep> steps;
            for (const auto [part,in] : entries) {
                const auto& ports = shapes[part].link.ends;
                if (ports[in].dir != expectedPort.dir || ports[in].side != expectedPort.side) return;
                const int x = expectedPort.x-ports[in].x, y = expectedPort.y-ports[in].y;
                steps.push_back({x-from.x,y-from.y,part,in});
                to = ports[in^1];
                to.x += x;
                to.y += y;
                expectedPort = to;
                expectedPort.x += DX[to.dir];
                expectedPort.y += DY[to.dir];
                expectedPort.dir ^= 2;
            }
            const int dx = to.x-from.x, dy = to.y-from.y;
            auto& catalogue = examples ? *examples : motifs;
            catalogue[{dx,dy,from.dir,from.side,to.dir,to.side,false}].push_back(steps);
            std::reverse(steps.begin(),steps.end());
            for (auto& step : steps) {
                step.x -= dx;
                step.y -= dy;
                step.in ^= 1;
            }
            catalogue[{-dx,-dy,to.dir,to.side,from.dir,from.side,false}].push_back(std::move(steps));
        };
        // These short native chains from the river-valley and shore
        // diversity examples have the same end ports as two equal offset
        // pieces. The vertical SH14 substitute uses the catalogue's
        // matching north/south art. A live edit still proves every frame.
        registerMotif({{2,0},{39,0},{31,0}});
        registerMotif({{7,0},{33,0},{1,0}});
        registerMotif({{1,0},{7,0},{34,0}});
        registerMotif({{8,1},{33,1},{9,0}});
        registerMotif({{10,0},{35,0},{15,1}});
        registerMotif({{18,0},{37,0},{24,1}});
        registerMotif({{37,0},{24,1},{18,0}});
        registerMotif({{15,1},{36,0},{19,0}});
        registerMotif({{26,0},{31,0},{40,0}});
        registerMotif({{37,1},{23,0},{25,0}});
        // These asymmetric returns from the shore examples fit the same
        // ends when repeated offsets would otherwise flatten the bank.
        registerMotif({{29,0},{30,0},{37,1},{19,1}});
        registerMotif({{5,0},{40,0},{32,0},{6,0},{40,0}});
        registerMotif({{24,1},{21,0},{37,0},{40,1},{31,1}});
        registerMotif({{26,1},{30,1},{26,1},{29,1},{25,1}});
        if (control.includeAlternateShoulders) {
            // The same end ports admit the elbow at either end of the
            // straight strip. The dry collar can obstruct one shoulder.
            registerMotif({{39,0},{31,0},{1,0}});
            registerMotif({{1,0},{7,0},{33,0}});
            registerMotif({{35,0},{15,1},{9,0}});
            registerMotif({{17,0},{15,1},{35,0}});
            registerMotif({{31,0},{39,0},{25,0}});
            // Include the neighbouring straight and use one-cell frames
            // where the short bend would leave three equal wide pieces.
            registerMotif({{12,0},{10,0},{12,0},{10,0},{35,0},{15,1}});
            registerMotif({{10,0},{12,0},{10,0},{12,0},{35,0},{15,1}});
            // The valley references put paired offsets at different ends
            // of a horizontal strip so its middle can stay on dry ground.
            registerMotif({{21,0},{22,0},{17,0}});
            registerMotif({{22,0},{17,0},{21,0}});
            registerMotif({{22,0},{18,0},{21,0}});
        }
        // The longer example stretches use a lateral return between the
        // same straight ports. Offer the complete bend at its natural size.
        registerMotif({{39,0},{31,0},{6,0},{6,0}});
        registerMotif({{6,0},{2,0},{39,0},{31,0},{6,0}});
        registerMotif({{2,0},{39,0},{31,0},{6,0},{6,0},{3,0}});
        registerMotif({{14,0},{14,0},{7,1},{34,1}});
        registerMotif({{9,0},{14,0},{14,0},{7,1},{34,1}});
        registerMotif({{14,0},{8,1},{33,1},{9,0},{13,0},{14,0},{14,0}});
        registerMotif({{35,0},{22,0},{15,1},{14,0},{8,1},{6,1},{1,1},{33,1},{11,0},{14,0}});
        registerMotif({{9,0},{8,1},{4,1},{33,1},{10,0}});
        registerMotif({{13,0},{9,0},{8,1},{4,1},{33,1},{10,0}});
        registerMotif({{32,0},{40,0},{37,1},{20,1},{23,0},{26,0},{29,0}});
        // Alternating corner runs can look straight across many tiles.
        // These chains span the same ports but turn at unequal intervals.
        registerMotif({{34,0},{6,0},{8,0},{12,1}});
        registerMotif({{33,1},{12,0},{8,1},{6,1}});
        registerMotif({{33,1},{12,0},{8,1},{6,1},{34,1},{7,1}});
        registerMotif({{3,1},{34,1},{13,0},{9,0},{8,1},{4,1}});
        registerMotif({{10,0},{35,0},{17,0},{22,0},{16,1},{12,0}});
        registerMotif({{14,0},{10,0},{35,0},{22,0},{19,0},{21,0},{16,1},{14,0},{10,0}});
        registerMotif({{19,0},{37,0},{30,1},{29,1},{24,1},{19,0}});
        registerMotif({{21,0},{38,0},{24,1},{37,0},{28,1},{24,1}});
        registerMotif({{21,0},{21,0},{19,0},{37,0},{30,1},{29,1},{24,1}});
        registerMotif({{27,0},{37,1},{20,1},{21,1},{20,1},{23,0},{28,0}});
        registerMotif({{2,0},{4,0},{39,0},{26,0},{29,0},{32,0}});
        registerMotif({{5,0},{40,0},{30,0},{30,0},{31,0},{2,0},{6,0}});
        registerMotif({{40,0},{30,0},{30,0},{31,0},{2,0},{6,0},{5,0}});
        registerMotif({{30,1},{39,1},{5,1},{6,1},{2,1},{31,1},{30,1}});
        registerMotif({{39,1},{5,1},{6,1},{2,1},{31,1},{30,1},{30,1}});
        registerMotif({{29,1},{39,1},{1,1},{31,1},{29,1}});
        registerMotif({{25,1},{30,1},{39,1},{5,1},{33,1},{8,1},{6,1},{32,1},{29,1},{26,1}});
        // The reference banks also break up identical offsets beside a
        // straight strip or a fixed corner. These alternatives keep the
        // surrounding ports and place the turn on a different shoulder.
        registerMotif({{14,1},{13,1},{9,1}});
        registerMotif({{6,0},{8,0},{33,0},{5,0}});
        registerMotif({{5,0},{7,0},{12,1},{34,0},{1,0}});
        registerMotif({{2,0},{6,0},{5,0}});
        registerMotif({{5,0},{3,0},{6,0}});
        registerMotif({{6,0},{1,0},{5,0}});
        registerMotif({{10,0},{35,0},{17,0}});
        registerMotif({{29,0},{26,0},{30,0}});
        registerMotif({{30,0},{25,0},{29,0}});
        registerMotif({{30,0},{31,0},{2,0}});
        registerMotif({{15,0},{22,1},{35,1},{34,0},{7,0}});
        registerMotif({{29,1},{26,1},{39,1},{4,1}});
        registerMotif({{26,1},{30,1},{39,1},{5,1},{31,1}});
        registerMotif({{4,0},{8,0},{9,1},{13,1}});
        // Low offsets from the valley examples leave a small shoulder
        // where a full inlet would intrude on the dry bank.
        registerMotif({{18,0},{21,0},{22,0}});
        registerMotif({{22,0},{19,0},{21,0}});
        registerMotif({{1,0},{7,0},{34,0},{3,0}});
        registerMotif({{5,0},{4,0},{6,0},{4,0}});
        registerMotif({{5,0},{40,0},{32,0},{6,0}});
        registerMotif({{39,0},{29,0},{31,0},{7,0},{34,0}});
        registerMotif({{14,0},{8,1},{33,1},{9,0},{13,0},{14,0}});
        registerMotif({{13,1},{9,1},{33,0},{8,0}});
        registerMotif({{26,0},{26,0},{31,0},{40,0}});
        if (control.includeRiverBankExamples) {
            // The valley and diversity references break straight banks and
            // repeated offsets with these complete, same-port sequences.
            registerMotif({{21,0},{22,0},{20,0}},&riverExamples);
            registerMotif({{22,0},{20,0},{21,0}},&riverExamples);
            registerMotif({{15,1},{36,0},{19,0},{37,0},{28,1},{23,1},{20,0}},&riverExamples);
            registerMotif({{16,1},{12,0},{35,0},{20,0},{37,0},{24,1}},&riverExamples);
            registerMotif({{24,1},{18,0},{37,0},{23,1}},&riverExamples);
            registerMotif({{37,0},{23,1},{17,0},{20,0}},&riverExamples);
            registerMotif({{17,0},{20,0},{15,1},{36,0},{19,0}},&riverExamples);
            registerMotif({{29,1},{26,1},{23,1},{20,0},{37,0}},&riverExamples);
            registerMotif({{26,1},{23,1},{20,0},{37,0},{40,1},{32,1}},&riverExamples);
            // Transposed reference art covers the three-offset case in
            // both axes. The new footprints still need the live proof.
            registerMotif({{1,0},{39,0},{28,0},{31,0},{1,0}},&riverExamples);
            registerMotif({{9,0},{35,0},{20,0},{15,1},{9,0}},&riverExamples);
        }
        // These joins from the shoreline diversity map include the adjacent
        // shoulder around a pair of SH13 or SH29 offsets. The short fit
        // sometimes cannot move either piece alone. Keep them as fallbacks
        // so existing, unobstructed placements still take their usual art.
        registerMotif({{5,0},{8,0},{11,1},{14,1},{34,0},{7,0}},&bankShoulders);
        registerMotif({{13,1},{9,1},{33,0},{8,0},{14,1}},&bankShoulders);
        registerMotif({{14,1},{13,1},{9,1},{33,0},{8,0}},&bankShoulders);
        registerMotif({{1,1},{31,1},{29,1},{26,1},{30,1}},&bankShoulders);
        registerMotif({{2,1},{31,1},{26,1},{30,1},{29,1}},&bankShoulders);
        registerMotif({{10,0},{35,0},{22,0}},&bankShoulders);
        registerMotif({{22,0},{37,0},{26,1}},&bankShoulders);
        registerMotif({{11,1},{33,0},{1,0},{6,0}},&bankShoulders);
        registerMotif({{7,0},{12,1},{34,0},{1,0},{7,0},{34,0}},&bankShoulders);
        registerMotif({{37,1},{23,0},{25,0},{29,0},{26,0}},&bankShoulders);
        registerMotif({{2,0},{6,0},{5,0},{39,0},{30,0}},&bankShoulders);
        registerMotif({{5,0},{39,0},{30,0},{25,0},{29,0}},&bankShoulders);
        registerMotif({{1,0},{39,0},{29,0},{31,0},{7,0},{34,0}},&bankShoulders);
        registerMotif({{22,0},{38,0},{30,1},{24,1}},&bankShoulders);
        registerMotif({{26,1},{40,1},{1,1}},&bankShoulders);
        registerMotif({{30,1},{39,1},{5,1},{6,1}},&bankShoulders);
        registerMotif({{17,0},{20,0},{15,1},{36,0}},&bankShoulders);
        registerMotif({{22,0},{21,0},{22,0},{20,0}},&bankShoulders);
        if (control.includeAlternateShoulders) {
            // Narrow rivers also use the reverse-facing ends of the
            // valley and shoreline examples. These turns keep the mouth
            // positions and can use the free side of a tight bank.
            registerMotif({{26,1},{26,1},{30,1}},&bankShoulders);
            registerMotif({{29,1},{25,1},{23,1},{37,0}},&bankShoulders);
            registerMotif({{29,1},{24,1},{21,0},{37,0},{40,1},{31,1}},&bankShoulders);
            registerMotif({{24,1},{21,0},{37,0},{40,1},{31,1},{26,1}},&bankShoulders);
            registerMotif({{1,0},{5,0},{4,0},{6,0}},&bankShoulders);
            registerMotif({{6,0},{2,0},{5,0},{4,0}},&bankShoulders);
        }
    }
    const auto endPorts = [&](const Arc& arc) {
        const auto& first = pieces[arc.ids.front()];
        const auto& last = pieces[arc.ids.back()];
        auto start = shapes[first.slot].link.ends[arc.in.front()];
        auto goal = shapes[last.slot].link.ends[arc.in.back() ^ 1];
        start.x += first.x;
        start.y += first.y;
        goal.x += last.x;
        goal.y += last.y;
        return std::pair{start,goal};
    };
    auto observed=ObserveNativePaths(pieces,shapes,next,portPoint,endPorts,geometry,control,seed);
    if(stats) stats->surveyedSites+=static_cast<int>(control.macroSites.size());
    const auto& localExamples=observed.examples;
    const ObservedJoints joints(localExamples);
    std::map<MapGenMacroContour::PieceKey,MapGenMacroContour::NativeChain*> chainByPiece;
    std::set<MapGenMacroContour::NativeChain*> indexed;
    for(const auto& site:control.macroSites) if(indexed.insert(site.chain.get()).second)
        for(const auto& key:site.chain->nativePieces) chainByPiece.emplace(key,site.chain.get());
    using MapGenLandformOutline::LocalVariation;
    struct GuidePort { int curve = -1; std::array<double,2> station{}; };
    struct GuideCurve {
        LocalVariation variation;
        double loop;
        std::map<Point,double> surveyedPorts;
    };
    std::vector<GuidePort> guidePorts(pieces.size());
    std::vector<GuideCurve> guideCurves;
    std::map<const MapGenMacroContour::NativeChain*,int> surveyedCurves;
    const auto guideFor = [&](int id, int entry) {
        if (guidePorts.size()<pieces.size()) guidePorts.resize(pieces.size());
        if (guidePorts[id].curve>=0) return guidePorts[id];
        const auto& piece=pieces[id];
        const auto survey=chainByPiece.find({piece.x,piece.y,shapes[piece.slot].tile,piece.base});
        if (survey!=chainByPiece.end()) {
            // Use the already surveyed native contour, including the real
            // mid-treads across fixed ramps. Retain its reference stations
            // while later splices move, split or rotate the live outline.
            const auto* chain=survey->second;
            const auto [known, inserted]=surveyedCurves.try_emplace(chain,static_cast<int>(guideCurves.size()));
            if (inserted) {
                auto line=chain->points;
                if (chain->closed) line.push_back(line.front());
                const auto stations=ContourStations(line);
                const double loop=chain->closed ? stations.back() : 0.;
                const auto& anchor=chain->nativePieces.front();
                auto& curve=guideCurves.emplace_back(GuideCurve{LocalVariation(MapGenHills::Hash(anchor[0],anchor[1],
                    seed ^ static_cast<uint32_t>(anchor[3])),loop,wave),loop,{}});
                for (size_t i=0;i<line.size();++i) curve.surveyedPorts.emplace(line[i],stations[i]);
            }
            const auto& ports=guideCurves[known->second].surveyedPorts;
            const auto a=ports.find(portPoint(piece,0)),b=ports.find(portPoint(piece,1));
            if (a!=ports.end() && b!=ports.end()) {
                guidePorts[id]={known->second,{a->second,b->second}};
                return guidePorts[id];
            }
        }
        // Short style windows may have no macro survey. Follow their own
        // complete native chain once. Adjacent windows share that ruler.
        auto head=std::pair{id,entry};
        int first=id;
        bool closed=false;
        for (size_t i=0;i<pieces.size();++i) {
            const auto mate=next(head.first,head.second);
            if (mate.first<0 || guidePorts[mate.first].curve>=0) break;
            if (next(mate.first,mate.second)!=head) break;
            first=(std::min)(first,mate.first);
            if (mate.first==id) {head={first,0};closed=true;break;}
            head={mate.first,mate.second^1};
        }
        const int curve=static_cast<int>(guideCurves.size());
        double length=0.;
        for (auto [current,in]=head; current>=0 && guidePorts[current].curve<0;) {
            const auto a=portPoint(pieces[current],in),b=portPoint(pieces[current],in^1);
            const double end=length+std::hypot(b.first-a.first,b.second-a.second);
            auto& ports=guidePorts[current];
            ports.curve=curve;
            ports.station[in]=length;
            ports.station[in^1]=end;
            length=end;
            std::tie(current,in)=next(current,in^1);
        }
        const auto anchor=portPoint(pieces[head.first],head.second);
        const double loop=closed ? length : 0.;
        guideCurves.push_back({LocalVariation(MapGenHills::Hash(static_cast<int>(2.*anchor.first),
            static_cast<int>(2.*anchor.second),seed ^ static_cast<uint32_t>(piece.base)),loop,wave),loop,{}});
        return guidePorts[id];
    };
    std::vector<Arc> legacyOffers;
    if (control.offerLegacyWave && wave.detail>0.) {
        struct Center { int id; double fromMiddle; uint32_t rank; };
        std::map<std::pair<int,int>,Center> centers;
        for (int id=0;id<static_cast<int>(pieces.size());++id) {
            const auto& piece=pieces[id];
            if (piece.slot>control.maximumSlot || !holds(piece)) continue;
            const auto port=guideFor(id,0);
            const auto& curve=guideCurves[port.curve];
            double distance=port.station[1]-port.station[0];
            if (curve.loop>0. && std::abs(distance)>curve.loop*.5) distance-=std::copysign(curve.loop,distance);
            double center=port.station[0]+distance*.5;
            if (curve.loop>0.) center=std::fmod(center+curve.loop,curve.loop);
            if (curve.variation.At(center).legacyWave<.75) continue;
            const int interval=static_cast<int>(center/LocalVariation::Spacing);
            const double fromMiddle=std::abs(center-(interval+.5)*LocalVariation::Spacing);
            const auto rank=MapGenHills::Hash(piece.x,piece.y,seed);
            const auto [best,inserted]=centers.try_emplace({port.curve,interval},Center{id,fromMiddle,rank});
            if (!inserted && fromMiddle<best->second.fromMiddle) best->second={id,fromMiddle,rank};
        }
        std::vector<Center> offered;
        for (const auto& entry : centers) offered.push_back(entry.second);
        std::sort(offered.begin(),offered.end(),[](const Center& a,const Center& b) { return a.rank<b.rank; });
        // A few optional reaches share the existing splice budget. Spread
        // the offers across the surveyed contours before trying another.
        for (const auto& center : offered) {
            if (legacyOffers.size()>=16) break;
            using Link=std::pair<int,int>;
            std::vector<Link> left,right;
            std::set<int> used{center.id};
            const auto collect=[&](int exit,std::vector<Link>& side) {
                double length=0.;
                for (auto [id,in]=next(center.id,exit); id>=0 && length<6. && side.size()<6;
                        std::tie(id,in)=next(id,in^1)) {
                    const auto& piece=pieces[id];
                    if (piece.slot>control.maximumSlot || !holds(piece) || !used.insert(id).second) break;
                    side.emplace_back(id,in);
                    const auto a=portPoint(piece,in),b=portPoint(piece,in^1);
                    length+=std::hypot(b.first-a.first,b.second-a.second);
                }
                return length;
            };
            if (collect(0,left)<3. || collect(1,right)<3.) continue;
            Arc arc{{},{},center.rank};
            arc.legacyWave=true;
            const auto add=[&](int id,int in) { arc.ids.push_back(id); arc.in.push_back(in); };
            for (auto it=left.rbegin();it!=left.rend();++it) add(it->first,it->second^1);
            add(center.id,0);
            for (const auto [id,in] : right) add(id,in);
            legacyOffers.push_back(std::move(arc));
        }
    }
    const auto& macroOrderAt=observed.sites;
    auto& localOffers=observed.windows;
    const auto offersExample = [&](const Arc& arc) {
        const auto [from,to] = endPorts(arc);
        const auto key = MotifBetween(from,to,false);
        return motifs.count(key) != 0 || riverExamples.count(key) != 0 || bankShoulders.count(key) != 0
            || localExamples.count(key) != 0;
    };
    std::vector<Arc> arcs;
    auto anchors = control.styleAnchors;
    // Only the highest-ranked sites can enter the bounded path search.
    // Other sites receive a direct lookup with the same native end ports.
    const auto expensiveEnd=control.macroSites.begin()+(std::min)(size_t{12},control.macroSites.size());
    for(auto site=control.macroSites.begin();site!=expensiveEnd;++site) anchors.push_back(site->center);
    std::sort(anchors.begin(),anchors.end());
    auto returnAnchors = control.narrowReturnAnchors;
    std::sort(returnAnchors.begin(),returnAnchors.end());
    auto pathAnchors = control.pathSearchAnchors;
    for(auto site=control.macroSites.begin();site!=expensiveEnd;++site) pathAnchors.push_back(site->center);
    std::sort(pathAnchors.begin(),pathAnchors.end());
    const auto nearSite = [](const std::vector<XY>& sites,int x,int y,int reach) {
        auto at = std::lower_bound(sites.begin(),sites.end(),x-reach,
            [](XY anchor,int left) { return anchor.first < left; });
        for (; at != sites.end() && at->first <= x+reach; ++at)
            if (std::abs(at->first-x)+std::abs(at->second-y) <= reach) return true;
        return false;
    };
    const auto canSearch = [&](const Arc& arc) {
        if (!control.examplesOnly || arc.legacyWave) return true;
        const auto& middle = pieces[arc.ids[arc.ids.size()/2]];
        return nearSite(pathAnchors, middle.x, middle.y, 3);
    };
    for(size_t i=0;i<pieces.size();++i) {
        const auto rank=MapGenHills::Hash(pieces[i].x,pieces[i].y,seed);
        if(pieces[i].slot>control.maximumSlot || !holds(pieces[i]))continue;
        if (shortenReturns && (!balanceShoreSites || nearSite(returnAnchors,pieces[i].x,pieces[i].y,12)))
        for (int entry = 0; entry < 2; ++entry) {
            // The two unmodified neighbours provide real ports at the mouth.
            // Try all short arcs here because the chord can be much shorter
            // than either bank, and need not overlap a repetition warning.
            const int previous = next(static_cast<int>(i), entry).first;
            if (previous < 0) continue;
            Arc arc{{}, {}, rank};
            std::vector<Point> line{portPoint(pieces[i], entry)};
            int id = static_cast<int>(i), in = entry;
            while (id >= 0 && id != previous && arc.ids.size() < MapGenPathStyle::ShoreReturnMaxPieces) {
                if (pieces[id].slot > control.maximumSlot || !holds(pieces[id])) break;
                arc.ids.push_back(id);
                arc.in.push_back(in);
                line.push_back(portPoint(pieces[id], in ^ 1));
                const auto following = next(id, in ^ 1);
                id = following.first;
                in = following.second;
                if (id < 0 || id == previous) break;
                arc.returnDepth = MapGenPathStyle::ShoreReturnDepth(line, 0, arc.ids.size());
                if (arc.returnDepth <= 0) continue;
                const auto& middle = pieces[arc.ids[arc.ids.size()/2]];
                if ((!balanceShoreSites || nearSite(returnAnchors,middle.x,middle.y,3))
                    && (canSearch(arc) || offersExample(arc))) arcs.push_back(arc);
            }
        }
        if (control.repairStyleRuns) {
            const auto& start=pieces[i];
            if (!nearSite(anchors,start.x,start.y,control.cliffs ? 8 : 12)) continue;
            for (int entry=0;entry<2;++entry) {
                Arc arc{{},{},rank};
                int id=static_cast<int>(i), in=entry;
                bool meetsRun = control.cliffs;
                const int span = control.cliffs ? 7 : 12;
                for (int n=0;n<span && id>=0;++n) {
                    if (pieces[id].slot > control.maximumSlot || !holds(pieces[id])
                        || std::find(arc.ids.begin(),arc.ids.end(),id)!=arc.ids.end()) break;
                    arc.ids.push_back(id);
                    arc.in.push_back(in);
                    const auto& p = pieces[id];
                    meetsRun = meetsRun || nearSite(anchors,p.x,p.y,3);
                    // Except at selected sites, skip arcs with no example
                    // that can meet both ports before surveying their ground.
                    if (n >= 1 && meetsRun && (canSearch(arc) || offersExample(arc))) arcs.push_back(arc);
                    const auto following=next(id,in^1);
                    id=following.first;in=following.second;
                }
            }
            continue;
        }
        Arc strip{{},{},rank,true};int stripId=static_cast<int>(i),stripIn=rank&1;
        for(int k=0;k<8 && stripId>=0;++k) {
            const auto&p=pieces[stripId];if(p.slot>control.maximumSlot || !holds(p))break;
            const auto&a=shapes[p.slot].link.ends[stripIn],b=shapes[p.slot].link.ends[stripIn^1];
            if((a.dir^2)!=b.dir || a.side!=b.side || offset(p.slot))break;
            strip.ids.push_back(stripId);strip.in.push_back(stripIn);const auto n=next(stripId,stripIn^1);stripId=n.first;stripIn=n.second;
        }
        if(strip.ids.size()>=3)arcs.push_back(std::move(strip));
        if(rank%2 && !control.maxDirectionRun)continue;
        Arc a{{},{},rank};int id=static_cast<int>(i),in=rank&1;
        const int count=4+static_cast<int>((rank>>8)%5);
        for(int k=0;k<count && id>=0;++k) {
            if(pieces[id].slot>control.maximumSlot || !holds(pieces[id]) || std::find(a.ids.begin(),a.ids.end(),id)!=a.ids.end())break;
            a.ids.push_back(id);a.in.push_back(in);const auto n=next(id,in^1);id=n.first;in=n.second;
        }
        if(a.ids.size()>=3)arcs.push_back(std::move(a));
    }
    std::set<std::pair<bool, std::vector<int>>> distinct;
    arcs.erase(std::remove_if(arcs.begin(),arcs.end(),[&](const Arc& arc){
        auto ids=arc.ids;
        if (!control.repairStyleRuns || arc.returnDepth > 0) std::sort(ids.begin(),ids.end());
        return !distinct.emplace(arc.returnDepth > 0, std::move(ids)).second;
    }),arcs.end());
    for(auto& arc:arcs) {
        std::vector<Piece> old;for(int id:arc.ids)old.push_back(pieces[id]);
        const auto& middle=old[old.size()/2];
        const auto target=macroOrderAt.find({middle.x,middle.y,shapes[middle.slot].tile,middle.base});
        if(target!=macroOrderAt.end()) arc.macroOrder=target->second.front();
        if (!control.rampSpanningRuns.empty()) {
            for (const auto& piece : old) {
                const auto ramp = control.rampSpanningRuns.find({piece.x,piece.y});
                if (ramp != control.rampSpanningRuns.end())
                    arc.rampExcess = (std::max)(arc.rampExcess,ramp->second);
            }
        }
        arc.offsetPair = balanceShoreSites && !arc.returnDepth && old.size() == 2
            && offset(old.front().slot) && geometry[old.front().slot] == geometry[old.back().slot];
        const auto style=measure(old,arc.in);
        arc.penalty=style.penalty;arc.monotonous=style.monotonous;
        arc.excess = (std::max)(excess(old, arc.in),arc.rampExcess);
        if (control.prioritizeRepeatedGeometry
            && style.longestGeometryCount > MapGenPathStyle::NativeShoreGeometryLimit)
            arc.shoreRepeat = static_cast<int>(style.longestGeometryCount);
    }
    std::sort(arcs.begin(),arcs.end(),[](const Arc&a,const Arc&b){
        if(a.macroOrder!=b.macroOrder)return a.macroOrder<b.macroOrder;
        if(a.shoreRepeat!=b.shoreRepeat)return a.shoreRepeat>b.shoreRepeat;
        if(a.returnDepth!=b.returnDepth)return a.returnDepth>b.returnDepth;
        if(a.offsetPair!=b.offsetPair)return a.offsetPair>b.offsetPair;
        if(a.excess!=b.excess)return a.excess>b.excess;
        if(a.monotonous!=b.monotonous)return a.monotonous>b.monotonous;
        if(a.penalty!=b.penalty)return a.penalty>b.penalty;
        return a.strip!=b.strip?a.strip>b.strip:a.rank<b.rank;
    });
    if (balanceShoreSites || control.balanceCliffSites) {
        // Adjacent choices usually trace the same bend with shifted endpoints.
        // Give each measured site a first route before retrying that bend.
        // Preserve the existing score order between sites and within a site.
        std::map<std::pair<bool,XY>,size_t> offered;
        for (auto& arc : arcs) {
            const bool isReturn = arc.returnDepth > 0;
            const auto& sites = isReturn ? returnAnchors : anchors;
            const auto& middle = pieces[arc.ids[arc.ids.size()/2]];
            XY site{middle.x,middle.y};
            int best = 7;
            auto at = std::lower_bound(sites.begin(),sites.end(),middle.x-best,
                [](XY anchor,int left) { return anchor.first < left; });
            for (; at != sites.end() && at->first <= middle.x+best; ++at) {
                const int distance = std::abs(at->first-middle.x)+std::abs(at->second-middle.y);
                if (distance < best) {
                    best = distance;
                    site = *at;
                }
            }
            arc.alternativesAtSite = offered[{isReturn,site}]++;
        }
        std::stable_sort(arcs.begin(),arcs.end(),[](const Arc& a,const Arc& b) {
            return a.alternativesAtSite < b.alternativesAtSite;
        });
    }
    std::vector<Arc> reusable;
    for(size_t i=0;i<localOffers.size();++i) {
        for(auto& offer:localOffers[i]) if(offer) reusable.push_back(std::move(*offer));
        auto& wings=observed.rampWings[i];
        reusable.insert(reusable.end(),std::make_move_iterator(wings.begin()),std::make_move_iterator(wings.end()));
    }
    arcs.insert(arcs.begin(),std::make_move_iterator(reusable.begin()),std::make_move_iterator(reusable.end()));
    arcs.insert(arcs.begin()+reusable.size(),std::make_move_iterator(legacyOffers.begin()),std::make_move_iterator(legacyOffers.end()));
    auto sites=control.macroSites;
    ChangedNativeEdges changedEdges;
    std::vector<bool> resolvedSite(sites.size());
    std::vector<bool> searchedSite(sites.size());
    SpliceHistory history;
    std::vector<std::vector<std::array<int,3>>> triedAtSite(control.macroSites.size());
    int changed=0,lookupChanges=0,totalBudget=control.totalBudget,stripChanges=0;
    int legacyChanges=0,legacyBudget=control.totalBudget/3;
    const int legacyLimit=std::clamp(control.maxChanges/3,1,5);
    if (stats) stats->legacyOffered=static_cast<int>(legacyOffers.size());
    // On long island coasts, spend some work widening bays and leave the
    // remaining budget for the audited straight and repeated corner runs.
    const bool cappedReturns = control.preserveBendWidth && control.repairStyleRuns;
    int returnBudget = cappedReturns ? control.totalBudget / 4 : control.totalBudget;
    // Publish one frontier of native edits at a time. Only edges that
    // actually changed can schedule another site. Charge that work to
    // the original number of defects; a stubborn fixed ramp cannot keep
    // publishing new windows indefinitely. Each accepted edit still has
    // to improve its centre and preserve both adjoining shoulders.
    size_t surveyEnd=reusable.size(),remainingSites=sites.size();
    for(size_t index=0;index<=arcs.size();++index) {
        if(index==surveyEnd && remainingSites && !changedEdges.empty()) {
            const size_t before=sites.size();
            auto offers=ChangedWindows(sites,changedEdges,pieces,shapes,next,history,seed,remainingSites,fitLimits);
            surveyEnd+=offers.size();
            remainingSites-=sites.size()-before;
            arcs.insert(arcs.begin()+index,std::make_move_iterator(offers.begin()),std::make_move_iterator(offers.end()));
            triedAtSite.resize(sites.size());
            resolvedSite.resize(sites.size());
            searchedSite.resize(sites.size());
            if(stats) stats->surveyedSites+=static_cast<int>(sites.size()-before);
        }
        if(index==arcs.size()) break;
        auto& arc=arcs[index];
        if(!arc.catalogueOnly && (changed-lookupChanges>=control.maxChanges || totalBudget<=0)) break;
        if(arc.legacyWave && (legacyChanges>=legacyLimit || legacyBudget<=0)) continue;
        if(arc.catalogueOnly && resolvedSite[arc.macroOrder]) continue;
        if(arc.catalogueOnly && stats) ++stats->catalogueWindows;
        const bool shorten = arc.returnDepth > 0;
        if (shorten && returnBudget <= 0) continue;
        if(!control.cliffs && arc.strip && stripChanges>=4)continue;
        if(arc.catalogueOnly) {
            const auto& site=sites[arc.macroOrder];
            // A higher-priority neighbour may have replaced the old middle.
            // Transfer the original site and both ends to that chain, then
            // read its *present* path. If the route no longer connects, the
            // ordinary clipping below still considers its untouched flank.
            std::vector<int> focus;
            bool moved=false;
            for(size_t i=0;i<arc.ids.size();++i) {
                const int id=arc.ids[i];
                const int live=history.Current(id,arc.in[i]).first;
                moved|=id!=live;
                const auto& p=pieces[id];
                const MapGenMacroContour::PieceKey key{p.x,p.y,shapes[p.slot].tile,p.base};
                if(std::find(site.pieces.begin(),site.pieces.end(),key)!=site.pieces.end()) focus.push_back(live);
            }
            if(moved) {
                auto head=history.Current(arc.ids.front(),arc.in.front());
                const auto tail=history.Current(arc.ids.back(),arc.in.back());
                std::vector<int> ids,entry;
                while(head.first>=0 && ids.size()<2*arc.ids.size()+4
                    && std::find(ids.begin(),ids.end(),head.first)==ids.end()) {
                    ids.push_back(head.first); entry.push_back(head.second);
                    if(head==tail) {
                        arc.ids.swap(ids); arc.in.swap(entry);
                        break;
                    }
                    head=next(head.first,head.second^1);
                }
            }
            size_t run=0,first=0,last=0;
            constexpr int missing=(std::numeric_limits<int>::max)();
            int nearest=missing,best=missing;
            for(size_t i=0;i<=arc.ids.size();++i) {
                if(i<arc.ids.size() && holds(pieces[arc.ids[i]])) {
                    const auto& p=pieces[arc.ids[i]];
                    if(std::find(focus.begin(),focus.end(),arc.ids[i])!=focus.end())
                        nearest=(std::min)(nearest,std::abs(p.x-site.center.first)+std::abs(p.y-site.center.second));
                    continue;
                }
                if(i-run>=3 && nearest!=missing && (nearest<best || (nearest==best && i-run>last-first))) {
                    first=run;last=i;best=nearest;
                }
                run=i+1;nearest=missing;
            }
            if(last==first) continue;
            const bool clipped=first || last<arc.ids.size();
            if(last<arc.ids.size()) {arc.ids.resize(last);arc.in.resize(last);}
            if(first) {
                arc.ids.erase(arc.ids.begin(),arc.ids.begin()+first);
                arc.in.erase(arc.in.begin(),arc.in.begin()+first);
            }
            auto& tried=triedAtSite[arc.macroOrder];
            const std::array<int,3> ends{arc.ids.front(),arc.in.front(),arc.ids.back()};
            if(std::find(tried.begin(),tried.end(),ends)!=tried.end()) continue;
            tried.push_back(ends);
            if(stats && clipped) ++stats->clippedWindows;
        }
        std::set<XY> oldCells;int oldOffsets=0;bool current=true;
        for(int id:arc.ids) {
            const auto&p=pieces[id];if(!arc.catalogueOnly && !holds(p)){current=false;break;}oldOffsets+=offset(p.slot);
            for(const auto&f:shapes[p.slot].frames)oldCells.emplace(p.x+f.x,p.y+f.y);
        }
        if(!current || oldCells.empty())continue;
        const auto first=pieces[arc.ids.front()]; // A successful splice appends live images.
        const auto [start,goal] = endPorts(arc);
        const Point begin{start.x+.5*DX[start.dir],start.y+.5*DY[start.dir]},end{goal.x+.5*DX[goal.dir],goal.y+.5*DY[goal.dir]};
        const double vx=end.first-begin.first,vy=end.second-begin.second,length=std::sqrt(vx*vx+vy*vy);
        const bool shoreRepair = !control.cliffs && control.repairStyleRuns;
        const bool fixedRamp = arc.rampExcess > 0;
        const bool joinObserved=arc.catalogueOnly && arc.ids.size()>9;
        if (arc.legacyWave && (length<9. || length>20.)) continue;
        if(!shorten && (length<(fixedRamp||arc.catalogueOnly?3:control.repairStyleRuns?4:6) || length>(joinObserved?34:shoreRepair?24:20)))continue;
        const double tx=vx/length,ty=vy/length,nx=-ty,ny=tx,sign=(arc.rank&2)?1.0:-1.0;
        std::vector<Piece> old;
        old.reserve(arc.ids.size());
        for (int id : arc.ids) old.push_back(pieces[id]);
        const auto originalLine=polygonOf(old,arc.in);
        const auto distance=[](Point a,Point b){return std::hypot(a.first-b.first,a.second-b.second);};
        std::vector<Piece> path;
        std::vector<int> incoming;
        int budget=1800,solutions=0;bool accepted=false;
        std::vector<Piece> prefix,suffix;std::vector<int> prefixIn,suffixIn;
        std::set<int> contextUsed(arc.ids.begin(),arc.ids.end());
        const auto pieceLength=[&](const Piece& p,int in) {
            const auto& a=shapes[p.slot].link.ends[in],b=shapes[p.slot].link.ends[in^1];
            return std::hypot(b.x+.5*DX[b.dir]-a.x-.5*DX[a.dir],b.y+.5*DY[b.dir]-a.y-.5*DY[a.dir]);
        };
        auto previous=next(arc.ids.front(),arc.in.front());double prefixLength=0;
        for(int k=0;k<12 && previous.first>=0 && (control.preserveBendWidth || prefixLength<10);++k) {
            const auto& p=pieces[previous.first];
            if(p.slot>control.maximumSlot || !contextUsed.insert(previous.first).second
                || !(control.contextPiece ? control.contextPiece(previous.first) : holds(p)))break;
            const int in=previous.second^1;prefixLength+=pieceLength(p,in);
            prefix.insert(prefix.begin(),p);prefixIn.insert(prefixIn.begin(),in);
            previous=next(previous.first,previous.second^1);
        }
        auto following=next(arc.ids.back(),arc.in.back()^1);double suffixLength=0;
        for(int k=0;k<12 && following.first>=0 && (control.preserveBendWidth || suffixLength<10);++k) {
            const auto& p=pieces[following.first];
            if(p.slot>control.maximumSlot || !contextUsed.insert(following.first).second
                || !(control.contextPiece ? control.contextPiece(following.first) : holds(p)))break;
            suffixLength+=pieceLength(p,following.second);suffix.push_back(p);suffixIn.push_back(following.second);
            following=next(following.first,following.second^1);
        }
        auto oldContext=prefix;auto oldContextIn=prefixIn;
        oldContext.insert(oldContext.end(),old.begin(),old.end());oldContextIn.insert(oldContextIn.end(),arc.in.begin(),arc.in.end());
        oldContext.insert(oldContext.end(),suffix.begin(),suffix.end());oldContextIn.insert(oldContextIn.end(),suffixIn.begin(),suffixIn.end());
        // Compare the same surrounding native shoulders on both drafts. Only
        // count windows centered near the edited arc, so an untouched straight
        // on another part of the bank cannot hide a local improvement.
        using LocalFit=MapGenMacroContour::LocalFit;
        const auto* site=arc.macroOrder<sites.size() ? &sites[arc.macroOrder] : nullptr;
        const auto interval=site ? MapGenMacroContour::Locate(*site->chain,originalLine) : MapGenMacroContour::NativeInterval{};
        if(arc.catalogueOnly && interval.first<0) continue;
        const auto shoulders=interval.first>=0 ? MapGenMacroContour::Context(*site->chain,interval,
            (std::max)(40.,std::sqrt(site->severity*900./.72)))
            : MapGenMacroContour::Shoulders{};
        const auto macroRisk=[&](const std::vector<Point>& points) {
            return MapGenMacroContour::MeasureEdit(shoulders,points,site->center,fitLimits);
        };
        const auto originalFit=interval.first>=0 ? macroRisk(originalLine) : LocalFit{};
        const double beforeMacro=originalFit.peak;
        // Measure has already applied the span-specific similarity threshold.
        // A second, length-weighted floor would silently discard short banks.
        const bool macroGoal=beforeMacro>0;
        if(arc.catalogueOnly && !macroGoal) continue;
        if(arc.catalogueOnly && stats) ++stats->editableWindows;
        // The measured fit owns the direction decision for this reach.
        // Continue to enforce the distinct constraints on repeated image
        // geometry and alternating pairs, plus the real bend-width proof.
        const double beforeExcess=excess(oldContext,oldContextIn,prefix.size(),prefix.size()+old.size(),!macroGoal);
        // The editable flank can be short even when it belongs to a long
        // run across a fixed ramp. Keep its own score and let the caller
        // measure the combined wall when the replacement is staged.
        if(!shorten && !fixedRamp && !macroGoal && !arc.legacyWave && control.repairStyleRuns && beforeExcess<=1e-7)continue;

        const auto firstPort=guideFor(arc.ids.front(),arc.in.front());
        const double station=firstPort.station[arc.in.front()];
        const double loop=guideCurves[firstPort.curve].loop;
        const auto travel=[&](const GuidePort& port,int in) {
            const double delta=port.station[in^1]-port.station[in];
            return loop>0. && std::abs(delta)>loop*.5 ? delta-std::copysign(loop,delta) : delta;
        };
        double span=0.;
        for (size_t i=0;i<arc.ids.size();++i) {
            const auto port=guideFor(arc.ids[i],arc.in[i]);
            if (port.curve!=firstPort.curve) {
                span=std::copysign(ContourStations(originalLine).back(),travel(firstPort,arc.in.front()));
                break;
            }
            span+=travel(port,arc.in[i]);
        }
        const auto& variation=guideCurves[firstPort.curve].variation;
        const auto localAt=[&](double t) {return variation.At(station+span*t);};
        const auto middleSample=localAt(.5);
        const double gain = middleSample.gain;
        const bool activeReach=arc.legacyWave || (middleSample.Activity()>.68
            && (localAt(.2).Activity()>.6 || localAt(.8).Activity()>.6));
        // A lively reach can contain several different native turns in close
        // succession. A narrow one-off accent still uses the ordinary limit.
        // Repetition, physical straight runs, access and adjoining silhouettes
        // are checked independently on the actual chosen pictures.
        const int maximumCornerRun=activeReach ? 4 : 2;
        // The wave still bounds the departure of every accepted path. A
        // measured defect should get a legal placement attempt even when
        // optional decoration here would lose the frequency lottery.
        const double offerRate=(beforeExcess>1e-7 ? .28*gain+.72*middleSample.amplitude
            : gain*(.03+.97*middleSample.Activity()))*(1.+.18*wave.detail);
        if (!macroGoal && !fixedRamp && !arc.legacyWave
            && !MapGenLandformOutline::WaveSite(MapGenHills::Hash(first.x,first.y,seed),offerRate)) continue;
        const double normalDeviation = control.deviationLimit ? control.deviationLimit(oldCells) : control.maxDeviation;
        const double maxDeviation = (arc.legacyWave ? 1. : gain) * normalDeviation;
        const double freeAmplitude = smoothBends ? (std::min)(length * .22, 1.0 + ((arc.rank >> 10) % 3) * .45)
            : (control.cliffs ? 3.0 : 2.0) + ((arc.rank >> 10) % 3);
        const double repairAmplitude = shoreRepair ? (std::min)(2.8, 1.25 + length * .08) : 1.25;
        const double amplitude = (std::min)(normalDeviation, arc.excess > 0 ? repairAmplitude : freeAmplitude);
        const bool wantReturn=!smoothBends && !arc.strip && (arc.rank>>16)%100<static_cast<unsigned>(control.returnChance);
        const auto guidePoint=[&](double t,double v) {
            return Point{begin.first+length*t*tx+v*nx,begin.second+length*t*ty+v*ny};
        };
        const auto offsetPoint=[&](double t,double weight) {
            return guidePoint(t,sign*weight*amplitude*localAt(t).amplitude);
        };
        auto cornerGuide=macroGoal ? RoundedCornerGuide(originalLine,site->center,maxDeviation)
                                  : std::vector<Point>{};
        std::vector<Point> guide;
        if (shorten) {
            guide = {begin, end};
        } else if (!cornerGuide.empty()) {
            guide=std::move(cornerGuide);
        } else if (arc.legacyWave) {
            // The former 1.0 guide normalizes the two-band noise along this
            // short reach. The port tolerance remains the same as for a
            // normal full-wave fit. No new endpoint or datum is introduced.
            const double frequency=1.4+length/16.;
            const double lane=.23+((arc.rank>>14)%37)*.071;
            std::array<double,4> offsets{};
            double scale=.35;
            for (size_t i=0;i<offsets.size();++i) {
                const double t=double(i+1)/(offsets.size()+1);
                const double field=MapGenLandformOutline::BankNoise(frequency*t+lane,lane,arc.rank);
                offsets[i]=4.*t*(1.-t)*(.18*sign+field);
                scale=(std::max)(scale,std::abs(offsets[i]));
            }
            const double depth=(std::min)(normalDeviation,control.cliffs?4.25:3.75);
            guide.push_back(begin);
            for (size_t i=0;i<offsets.size();++i)
                guide.push_back(guidePoint(double(i+1)/(offsets.size()+1),depth*offsets[i]/scale));
            guide.push_back(end);
        } else if (wantReturn) {
            guide = {begin, offsetPoint(.32,.65), offsetPoint(.17,1.), offsetPoint(.72,.75), end};
        } else if (length >= 10.0 && control.repairStyleRuns) {
            // The fixed ports remain the two ends of the fitted reach.
            // Normalize the original wave before applying the local gain.
            // A quiet segment must not get its displacement back here.
            constexpr size_t samples = 4;
            const double startPhase=localAt(0.).phase;
            const double rate=(1.4+length/16.)/(std::max)(1.,std::abs(span));
            const double lane=.23+((arc.rank>>14)%37)*.071;
            std::array<double,samples> displacement{};
            double scale=.35;
            for (size_t i=0;i<samples;++i) {
                const double t=static_cast<double>(i+1)/(samples+1);
                const auto local=localAt(t);
                const double phase=std::abs(local.phase-startPhase);
                const double field = site ? MapGenLandformOutline::BankShoulder(phase+lane,arc.rank)
                    : MapGenLandformOutline::BankNoise(rate*phase+lane,lane,arc.rank);
                const double wave=4*t*(1-t)*(.18*sign+field);
                scale=(std::max)(scale,std::abs(wave));
                displacement[i]=local.amplitude*wave+.46*4.*t*(1.-t)*local.course;
            }
            guide.push_back(begin);
            for (size_t i=0;i<samples;++i)
                guide.push_back(guidePoint(static_cast<double>(i+1)/(samples+1),amplitude*displacement[i]/scale));
            guide.push_back(end);
        } else {
            const int family=(arc.rank>>19)%3;
            const double peak=.30+((arc.rank>>23)%21)/100.;
            if (family==1) guide={begin,offsetPoint(.24,1.),offsetPoint(.62,-.85),offsetPoint(.84,-.45),end};
            else if (family==2) guide={begin,offsetPoint(.18,.25),offsetPoint(.46,1.),offsetPoint(.76,.9),end};
            else guide={begin,offsetPoint(peak*.55,.65),offsetPoint(peak,1.),offsetPoint(.82,.45),end};
        }
        const auto returnDepth = [&](const std::vector<Point>& line, size_t edited) {
            double depth = 0;
            const size_t first = prefix.size(), last = first + edited;
            for (size_t begin = 0; begin < last; ++begin) {
                const size_t endLimit = (std::min)(line.size() - 1, begin + MapGenPathStyle::ShoreReturnMaxPieces);
                double deepest = 0;
                for (size_t end = (std::max)(begin + 4, first + 1); end <= endLimit; ++end)
                    deepest = (std::max)(deepest, MapGenPathStyle::ShoreReturnDepth(line, begin, end));
                depth += deepest;
            }
            return depth;
        };
        const double beforeReturns = control.preserveBendWidth ? returnDepth(polygonOf(oldContext,oldContextIn),old.size()) : 0;
        if(stats)++stats->arcs;
        const double allowedExcess = fixedRamp ? beforeExcess+arc.rampExcess : macroGoal || arc.legacyWave ? beforeExcess+1e-7
            : control.repairStyleRuns ? (std::max)(1e-7,beforeExcess-(shorten?0:1e-7)) : 1e-7;
        auto prefixLine=polygonOf(prefix,prefixIn);if(prefixLine.empty())prefixLine.push_back(begin);
        const double offsetCost = smoothBends ? -2.25 : (oldOffsets < 2 ? -.7 : -.15);
        // Vary the preference among native joins that can already satisfy
        // the measured contour. Lively sites at the high setting can prefer
        // a tighter series of turns. Calm sites retain room for longer runs.
        const double turnPreference = shorten || fixedRamp ? 0.
            : wave.detail*(wave.detail < 0. ? .25 : .35*middleSample.Activity());
        const double cornerCost = (smoothBends ? 2.1 : 1.5)-2.*turnPreference;

        const int reach = control.cliffs ? 5 : 4;
        const int cellLeft = oldCells.begin()->first - reach, cellRight = oldCells.rbegin()->first + reach;
        int cellTop = oldCells.begin()->second, cellBottom = cellTop;
        for (const auto& cell : oldCells) {
            cellTop = (std::min)(cellTop, cell.second);
            cellBottom = (std::max)(cellBottom, cell.second);
        }
        cellTop -= reach;
        cellBottom += reach;
        const int cellWidth = cellRight - cellLeft + 1;
        const auto cellIndex = [&](int x, int y) { return x - cellLeft + (y - cellTop) * cellWidth; };
        // Cache the exact Chebyshev neighborhood and test each reachable
        // frame coordinate once per draft. Accepted edits end this search.
        std::vector<uint8_t> eligibleFrames(static_cast<size_t>(cellWidth) * (cellBottom - cellTop + 1));
        for (const auto& cell : oldCells)
            for (int y = cell.second - reach; y <= cell.second + reach; ++y) {
                auto row = eligibleFrames.begin() + cellIndex(cell.first - reach, y);
                std::fill(row, row + 2 * reach + 1, 1);
            }
        const auto frameFits = [&](XY at) {
            if (at.first < cellLeft || at.first > cellRight || at.second < cellTop || at.second > cellBottom)
                return false;
            auto& result = eligibleFrames[cellIndex(at.first, at.second)];
            if (result == 1) result = eligible(at, oldCells) ? 2 : 0;
            return result == 2;
        };
        std::vector<std::vector<uint8_t>> placementCache(shapes.size());
        std::vector<uint8_t> occupied(eligibleFrames.size());
        const auto fits = [&](int slot, int x, int y) {
            const auto& frames = shapes[slot].frames;
            const int xx = x + frames.front().x, yy = y + frames.front().y;
            if (xx < cellLeft || xx > cellRight || yy < cellTop || yy > cellBottom) return false;
            auto& grid = placementCache[slot];
            if (grid.empty()) grid.resize(eligibleFrames.size());
            auto& cached = grid[cellIndex(xx, yy)];
            if (!cached) {
                const bool clear = std::all_of(frames.begin(), frames.end(), [&](const auto& frame) {
                    return frameFits({x + frame.x, y + frame.y});
                }) && (!control.placementFits || control.placementFits(slot, x, y, oldCells));
                cached = clear ? 2 : 1;
            }
            return cached == 2;
        };
        std::optional<LocalFit> cachedFit;
        std::optional<double> originalContextRisk;
        bool centralFitRemains=false;
        const auto validate=[&]() {
            if(stats)++stats->goals;
            int cornerRun=0, offsets=0, backLegs=0;
            double lateral=0, backwardDistance=0;
            bool previousBack=false;
            for(size_t k=0;k<path.size();++k) {
                const auto&p=path[k];const auto&a=shapes[p.slot].link.ends[incoming[k]],b=shapes[p.slot].link.ends[incoming[k]^1];
                offsets += offset(p.slot);
                cornerRun=(a.dir^2)==b.dir?0:cornerRun+1;
                // Distinct native corner images can make one irregular
                // shoulder. For a measured window the geometry and repeated
                // corner-pair tests below distinguish it from a repeated jog.
                if(!macroGoal && cornerRun>maximumCornerRun){if(stats)++stats->corners;return false;}
                const double x=b.x+.5*DX[b.dir]-a.x-.5*DX[a.dir],y=b.y+.5*DY[b.dir]-a.y-.5*DY[a.dir];
                const double advance = x * tx + y * ty;
                const bool back = advance < -.45;
                if (back) backwardDistance -= advance;
                backLegs += back && !previousBack;
                previousBack = back;
                const double px=p.x+b.x+.5*DX[b.dir]-begin.first,py=p.y+b.y+.5*DY[b.dir]-begin.second;
                lateral=(std::max)(lateral,std::abs(px*nx+py*ny));
            }
            if (shorten) {
                if (lateral > (std::min)(2.5, arc.returnDepth * .55)) return false;
            } else {
                // A measured reach can contain two distinct headlands.
                // Its whole-curve score and the native return-width test
                // below can judge both. The single-bend guide still needs
                // its one-return limit when it is the only shape target.
                if ((!macroGoal && backLegs > (activeReach ? 2 : 1)) || lateral < (beforeExcess > 0 || fixedRamp ? .4 : 1.0)) return false;
                if (smoothBends && ((!macroGoal && backwardDistance > 1.5)
                    || (!control.repairStyleRuns && offsets < (std::max)(1, oldOffsets)))) return false;
            }
            // The guide ranks candidates. Measure the actual native ports
            // separately so a low gain cannot select a full-depth example.
            const auto nativeLine=polygonOf(path,incoming);
            if (!WithinDeviation(originalLine,nativeLine,maxDeviation)
                || (gain < 1. && !WithinDeviation(nativeLine,originalLine,maxDeviation))) return false;
            if (arc.legacyWave) {
                const auto distance=ContourStations(nativeLine);
                const int legs=std::clamp(static_cast<int>(std::lround(distance.back()/2.7)),4,8);
                size_t segment=0;
                int bends=0,offsetsFromOriginal=0;
                Point previous=nativeLine.front(),vector{};
                // Check native points on a multi-cell scale. A different
                // sprite or a one-frame staircase does not make a burst.
                for (int i=1;i<=legs;++i) {
                    const auto point=MapGenPathStyle::Detail::At(nativeLine,distance,i*distance.back()/legs,segment);
                    const Point step{point.first-previous.first,point.second-previous.second};
                    const double edgeLength=std::hypot(step.first,step.second)*std::hypot(vector.first,vector.second);
                    if (edgeLength>1e-5 && step.first*vector.first+step.second*vector.second < .87*edgeLength) ++bends;
                    if (DistanceToLine(point,originalLine)>=1.15) ++offsetsFromOriginal;
                    previous=point;
                    vector=step;
                }
                if (bends<2 || offsetsFromOriginal<2) return false;
            }
            // Compare complete context windows across both native joins.
            // A legal native alternative may retain difficult windows; it
            // must improve their geometry rather than pass an absolute cap.
            auto context=prefix;auto contextIn=prefixIn;
            context.insert(context.end(),path.begin(),path.end());contextIn.insert(contextIn.end(),incoming.begin(),incoming.end());
            context.insert(context.end(),suffix.begin(),suffix.end());contextIn.insert(contextIn.end(),suffixIn.begin(),suffixIn.end());
            if(macroGoal) {
                const auto revised=cachedFit ? *cachedFit : macroRisk(polygonOf(path,incoming));
                if(!revised.Improves(originalFit)) return false;
                centralFitRemains=revised.centralPeak>0;
            }
            if(!control.cliffs) {
                // The joined path already contains both neighbouring banks.
                // Verify the physical six-cell rule before scenic scoring,
                // even if a longer straight would improve some other score.
                if(MapGenPathStyle::DirectionRunExcess(polygonOf(context,contextIn),
                    MapGenConnections::WaterShoreDirectionLimit,prefix.size(),prefix.size()+path.size())>1e-7)
                    return false;
                const auto types=typesOf(context);
                for(size_t k=2;k<types.size();++k)if(types[k]==types[k-1] && types[k]==types[k-2]
                    && k>=prefix.size() && k-2<prefix.size()+path.size()) {
                    if(stats)++stats->runs;return false;
                }
            }
            const double afterExcess=excess(context,contextIn,prefix.size(),prefix.size()+path.size(),!macroGoal);
            if(afterExcess>allowedExcess){if(stats)++stats->runs;return false;}
            if (control.preserveBendWidth) {
                const double afterReturns = returnDepth(polygonOf(context,contextIn),path.size());
                if (afterReturns > beforeReturns + 1e-7 || (shorten && afterReturns >= beforeReturns - 1e-7))
                    return false;
            }
            if(!macroGoal && !shorten && !fixedRamp && beforeExcess<1e-7) {
                const auto afterStyle=measure(context,contextIn), beforeStyle=measure(oldContext,oldContextIn);
                const double beforeMean=beforeStyle.penalty/(std::max)(1,beforeStyle.windows);
                const double afterMean=afterStyle.penalty/(std::max)(1,afterStyle.windows);
                const double beforeRatio=double(beforeStyle.monotonous)/(std::max)(1,beforeStyle.windows);
                const double afterRatio=double(afterStyle.monotonous)/(std::max)(1,afterStyle.windows);
                if(afterRatio>beforeRatio+.025 || (beforeStyle.monotonous>0 && afterMean>beforeMean*.85-.015)) {
                    if(stats)++stats->runs;return false;
                }
            }
            // A local art improvement can join two previously separate arms
            // into a hard corner at either end. Inspect only candidates still
            // eligible to commit. Reuse the unchanged context score on retry.
            if (!macroGoal && control.repairStyleRuns) {
                const auto survey=[&](const auto& parts,const auto& entries) {
                    const auto points=polygonOf(parts,entries);
                    return MapGenMacroContour::Measure(points,[](double,double) {return true;},
                        points.size()>2 && points.front()==points.back(),fitLimits).peak;
                };
                const double risk=survey(context,contextIn);
                if(risk>0.) {
                    if(!originalContextRisk) originalContextRisk=survey(oldContext,oldContextIn);
                    if(risk>*originalContextRisk+.005) return false;
                }
            }
            auto polygon=originalLine;const auto line=polygonOf(path,incoming);polygon.insert(polygon.end(),line.rbegin(),line.rend());
            double l=begin.first,r=l,t=begin.second,b=t;
            for(const auto&p:polygon){l=(std::min)(l,p.first);r=(std::max)(r,p.first);t=(std::min)(t,p.second);b=(std::max)(b,p.second);}
            std::set<XY> swept;
            for(int y=static_cast<int>(std::floor(t))-1;y<=static_cast<int>(std::ceil(b))+1;++y)
            for(int x=static_cast<int>(std::floor(l))-1;x<=static_cast<int>(std::ceil(r))+1;++x)
                if(Inside(polygon,x,y))swept.emplace(x,y);
            if(arc.legacyWave && swept.size()<3) return false;
            if(++solutions>10)return false;
            if(stats)++stats->commits;
            const size_t firstNew=pieces.size();
            const bool valid=commit(arc.ids,path,swept,macroGoal,arc.legacyWave);
            if(valid) {
                if(pieces.size()==firstNew+path.size()) {
                    const auto measured=history.Record(arc,originalLine,line,incoming,static_cast<int>(firstNew));
                    if (!measured.empty() && measured.back()>0.) {
                        guidePorts.resize(pieces.size());
                        for (size_t k=0;k<path.size();++k) {
                            auto& port=guidePorts[firstNew+k];
                            port.curve=firstPort.curve;
                            port.station[incoming[k]]=station+span*measured[k]/measured.back();
                            port.station[incoming[k]^1]=station+span*measured[k+1]/measured.back();
                        }
                    }
                    if(index<surveyEnd && remainingSites && interval.first>=0) {
                        auto& edges=changedEdges[site->chain.get()];
                        for(size_t k=0;k<path.size();++k)
                            edges[EdgeKey(line[k],line[k+1])]=static_cast<int>(firstNew+k);
                    }
                }
                if(interval.first>=0) MapGenMacroContour::Replace(*site->chain,interval,line);
                else if(!chainByPiece.empty()) {
                    // An ordinary style splice may sit just beyond a macro
                    // site. Subsequent proposals must see its new shoulder.
                    const auto owner=chainByPiece.find({first.x,first.y,shapes[first.slot].tile,first.base});
                    if(owner!=chainByPiece.end()) {
                        const auto changedInterval=MapGenMacroContour::Locate(*owner->second,originalLine);
                        if(changedInterval.first>=0) MapGenMacroContour::Replace(*owner->second,changedInterval,line);
                    }
                }
            }
            if(valid && stats) {
                stats->offsets += offsets - oldOffsets;
                stats->returns += backLegs > 0;
                stats->lateral += lateral >= 1.75;
                stats->shortened += shorten;
            }
            if (valid && arc.legacyWave) {
                ++legacyChanges;
                if (stats) ++stats->legacyAccepted;
            }
            return valid;
        };
        const MotifKey motifKey = MotifBetween(start,goal,shorten);
        if (balanceShoreSites || macroGoal) {
            Motifs joined;
            if(arc.catalogueOnly && macroGoal) {
                const size_t mid=old.size()/2;
                auto port=shapes[old[mid].slot].link.ends[arc.in[mid]];
                port.x+=old[mid].x; port.y+=old[mid].y;
                const auto preview=[&](const std::vector<MotifStep>& half,int dx,int dy) {
                    double sum=0,extent=0;
                    auto previous=Point{};
                    for(size_t i=0;i<half.size();++i) {
                        const auto& step=half[i];
                        const Piece p{start.x+dx+step.x,start.y+dy+step.y,step.slot,first.base};
                        if(!fits(p.slot,p.x,p.y)) return std::numeric_limits<double>::infinity();
                        if(!i) previous=portPoint(p,step.in);
                        const auto end=portPoint(p,step.in^1);
                        const double length=std::hypot(end.first-previous.first,end.second-previous.second);
                        const Point mid{(previous.first+end.first)*.5,(previous.second+end.second)*.5};
                        sum+=length*SquaredDistanceToLine(mid,guide);
                        extent+=length;previous=end;
                    }
                    return sum/(std::max)(1.,extent);
                };
                joined=JoinObservedPaths(joints,start,port,goal,arc.rank,maxDeviation,preview);
            }
            const auto tryExamples = [&](const Motifs& catalogue) {
                auto known = catalogue.find(motifKey);
                // The same native ends can enclose a shallower return.
                // The narrow-return proof still measures the whole bend.
                if (known == catalogue.end() && shorten) known = catalogue.find(MotifBetween(start,goal,false));
                if (known == catalogue.end()) return;
                const auto& alternatives = known->second;
                struct Choice { size_t index; LocalFit fit; double priority; };
                std::vector<Choice> choices;
                const bool rankGeometry=arc.catalogueOnly && (&catalogue==&localExamples || &catalogue==&joined);
                const bool rankTurns=turnPreference!=0. && alternatives.size()>1;
                // Two individually legal native strips can cover the same
                // cell at their joint. Reject that union before fitting curves.
                // A candidate number avoids clearing the grid after every try.
                std::vector<size_t> owner(rankGeometry ? eligibleFrames.size() : 0);
                if(rankGeometry || rankTurns) for(size_t i=0;i<alternatives.size();++i) {
                    const size_t index=(arc.rank+i)%alternatives.size();
                    std::vector<Point> line{begin};
                    bool clear=true;
                    for(const auto& step:alternatives[index]) {
                        const Piece p{start.x+step.x,start.y+step.y,step.slot,first.base};
                        if (rankGeometry) {
                            if(!fits(p.slot,p.x,p.y)) { clear=false; break; }
                            for(const auto& frame:shapes[p.slot].frames) {
                                auto& stamp=owner[cellIndex(p.x+frame.x,p.y+frame.y)];
                                if(stamp==i+1) {clear=false;break;}
                                stamp=i+1;
                            }
                            if(!clear) break;
                        }
                        line.push_back(portPoint(p,step.in^1));
                    }
                    if(!clear) continue;
                    double rhythmCost=turnPreference==0. ? 0. : -turnPreference*NativeTurnShare(line);
                    if (arc.legacyWave) {
                        double guideDistance=0.;
                        for (const auto point : line) guideDistance+=SquaredDistanceToLine(point,guide);
                        rhythmCost+=.24*guideDistance/line.size();
                    }
                    if(!rankGeometry) { choices.push_back({index,{},rhythmCost}); continue; }
                    const auto fit=macroRisk(line);
                    if(!fit.Improves(originalFit)) continue;
                    if(stats) ++stats->catalogueChoices;
                    const double central=originalFit.centralPeak>0 ? fit.centralPeak/originalFit.centralPeak : 0.;
                    double departure=0.,support=0.;
                    for(size_t k=1;k<line.size();++k) {
                        const auto& a=line[k-1];
                        const auto& b=line[k];
                        const double step=std::hypot(a.first-b.first,a.second-b.second);
                        departure+=step*SquaredDistanceToLine({(a.first+b.first)*.5,(a.second+b.second)*.5},guide);
                        support+=step;
                    }
                    choices.push_back({index,fit,fit.peak/beforeMacro+.5*central+rhythmCost
                        +.5*departure/((std::max)(1.,support)*(1.+amplitude*amplitude))});
                }
                if(rankGeometry || rankTurns) std::stable_sort(choices.begin(),choices.end(),
                    [](const Choice& a,const Choice& b) {return a.priority<b.priority;});
                const bool ranked=rankGeometry || rankTurns;
                const size_t count=ranked ? choices.size() : alternatives.size();
                for (size_t i=0;i<count && !accepted;++i) {
                    const auto& steps = alternatives[ranked ? choices[i].index : (arc.rank+i)%count];
                    if(rankGeometry) cachedFit=choices[i].fit;
                    bool clear = true;
                    for (const auto& step : steps) {
                        Piece p{start.x+step.x,start.y+step.y,step.slot,first.base};
                        if (!fits(p.slot,p.x,p.y)) { clear = false; break; }
                        const auto& frames = shapes[p.slot].frames;
                        if (std::any_of(frames.begin(),frames.end(),[&](const auto& f) {
                            return occupied[cellIndex(p.x+f.x,p.y+f.y)] != 0;
                        })) { clear = false; break; }
                        for (const auto& f : frames) occupied[cellIndex(p.x+f.x,p.y+f.y)] = 1;
                        path.push_back(p);
                        incoming.push_back(step.in);
                    }
                    if (clear) accepted = validate();
                    for (const auto& p : path) for (const auto& f : shapes[p.slot].frames)
                        occupied[cellIndex(p.x+f.x,p.y+f.y)] = 0;
                    path.clear();
                    incoming.clear();
                }
                cachedFit.reset();
            };
            if(arc.catalogueOnly) tryExamples(joined);
            if(!accepted && macroGoal) tryExamples(localExamples);
            if(!accepted) tryExamples(motifs);
            // Keep the established choices first. The extended river
            // catalogue can save a path search when those images collide.
            if (!accepted && !riverExamples.empty()) tryExamples(riverExamples);
            if (!accepted && !bankShoulders.empty()) tryExamples(bankShoulders);
        }
        if (accepted) {
            ++changed;
            if(arc.catalogueOnly) {
                ++lookupChanges;
                // Free the next queued size only if a high-scoring window
                // survives at the target. It reuses the current native
                // shoulder and has to improve the same whole-reach proof.
                resolvedSite[arc.macroOrder]=!centralFitRemains;
                if(stats) ++stats->catalogueAccepted;
            }
            stripChanges += arc.strip;
            if (stats) ++stats->accepted;
            continue;
        }
        if (!canSearch(arc)) continue;
        if (arc.catalogueOnly) {
            // A pair of fixed ports is not guaranteed to occur in the example
            // catalogue. Give the measured pivot one short, bounded search.
            // It shares the existing map-wide work budget with other edits.
            if (!macroGoal || arc.ids.size()<4 || arc.ids.size()>8 || searchedSite[arc.macroOrder]) continue;
            searchedSite[arc.macroOrder]=true;
        }
        // Geometry-only reverse reachability is an admissible pruning bound.
        // Collision, art and topology checks still apply to every forward step.
        using State=std::tuple<int,int,int,int>;
        const int left = (std::min)(start.x, goal.x) - 7, right = (std::max)(start.x, goal.x) + 7;
        const int top = (std::min)(start.y, goal.y) - 7, bottom = (std::max)(start.y, goal.y) + 7;
        const int width = right - left + 1;
        const auto stateIndex = [&](int x, int y, int dir, int side) {
            return (x - left + (y - top) * width) * 8 + portIndex(dir, side);
        };
        const auto inBounds = [&](int x, int y) { return x >= left && x <= right && y >= top && y <= bottom; };
        std::vector<int8_t> remaining(static_cast<size_t>(width) * (bottom - top + 1) * 8, -1);
        std::vector<uint8_t> visited(remaining.size());
        const auto remainingSteps = [&](int x, int y, int dir, int side) -> int {
            return inBounds(x, y) ? remaining[stateIndex(x, y, dir, side)] : -1;
        };
        const auto surveyReturn = [&] {
            std::vector<State> queue{{goal.x+DX[goal.dir],goal.y+DY[goal.dir],goal.dir^2,goal.side}};
            remaining[stateIndex(goal.x + DX[goal.dir], goal.y + DY[goal.dir], goal.dir ^ 2, goal.side)] = 0;
            for(size_t q=0;q<queue.size();++q) {
                const auto [x, y, dir, side] = queue[q];
                const int depth = remaining[stateIndex(x, y, dir, side)];
                if(depth>=17)continue;
                for (const auto [slot, in] : byOutput[portIndex(dir ^ 2, side)]) {
                    const auto&a=shapes[slot].link.ends[in],b=shapes[slot].link.ends[in^1];
                    const int ox=x+DX[dir]-b.x,oy=y+DY[dir]-b.y;
                    const int xx = ox + a.x, yy = oy + a.y;
                    if (!inBounds(xx, yy)) continue;
                    auto& distance = remaining[stateIndex(xx, yy, a.dir, a.side)];
                    if (distance >= 0 || !fits(slot, ox, oy)) continue;
                    distance = static_cast<int8_t>(depth + 1);
                    queue.emplace_back(xx, yy, a.dir, a.side);
                }
            }
        };
        surveyReturn();
        struct Option { Piece p; int in, phase; double rank; };
        std::array<std::vector<Option>, 19> optionsAtDepth;
        auto partial = prefixLine;
        auto partialTypes = typesOf(prefix);
        auto partialDistance = MapGenPathStyle::Detail::Distances(partial);
        const auto append = [&](Point point, int type) {
            const auto offset = MapGenPathStyle::Detail::Minus(point, partial.back());
            partialDistance.push_back(partialDistance.back() + MapGenPathStyle::Detail::Length(offset));
            partial.push_back(point);
            partialTypes.push_back(type);
        };
        const auto remove = [&] {
            partialDistance.pop_back();
            partial.pop_back();
            partialTypes.pop_back();
        };
        const auto grow=[&](auto&&self,int x,int y,int dir,int side,int phase,int cornerRun,bool stripOnly)->void {
            if(accepted || --budget<0 || --totalBudget<0 || solutions>10)return;
            if(path.size()>18)return;
            const int reachable = remainingSteps(x, y, dir, side);
            if (reachable < 0 || reachable + path.size() > 19) return;
            auto& options = optionsAtDepth[path.size()];
            options.clear();
            for (const auto [slot, in] : byInput[portIndex(dir, side)]) {
                const auto&a=shapes[slot].link.ends[in];
                // Alternating offsets can turn a coast without the square
                // jog produced by a pair of corner pieces.
                if (!path.empty() && offset(slot) && offset(path.back().slot)
                    && ((!smoothBends && !control.repairStyleRuns) || geometry[slot] == geometry[path.back().slot])) continue;
                if(!control.cliffs) {
                    int repeated=0;
                    for(auto prior=path.rbegin();prior!=path.rend() && geometry[prior->slot]==geometry[slot];++prior)++repeated;
                    if(repeated==static_cast<int>(path.size()))for(auto prior=prefix.rbegin();prior!=prefix.rend()
                        && geometry[prior->slot]==geometry[slot];++prior)++repeated;
                    if(repeated>=2)continue;
                }
                const auto& out=shapes[slot].link.ends[in^1];
                if(stripOnly && (out.dir!=goal.dir || a.side!=out.side || (a.dir^2)!=out.dir))continue;
                const int consecutiveTurns=(a.dir^2)==out.dir?0:cornerRun+1;
                if(!macroGoal && consecutiveTurns>maximumCornerRun)continue;
                Piece p{x-a.x,y-a.y,slot,first.base};bool clear=true;
                if(!fits(slot,p.x,p.y))continue;
                for(const auto&f:shapes[slot].frames) {
                    if (occupied[cellIndex(p.x + f.x, p.y + f.y)]) { clear = false; break; }
                }
                if(!clear)continue;
                const auto&e=shapes[slot].link.ends[in^1];const Point at{p.x+e.x+.5*DX[e.dir],p.y+e.y+.5*DY[e.dir]};
                const int nextReach = remainingSteps(p.x + e.x + DX[e.dir], p.y + e.y + DY[e.dir], e.dir ^ 2, e.side);
                if (nextReach < 0 || nextReach + path.size() + 1 > 19) continue;
                if(stripOnly && ((at.first-end.first)*DX[goal.dir]+(at.second-end.second)*DY[goal.dir])>0)continue;
                int nextPhase=phase;while(nextPhase+1<static_cast<int>(guide.size()) && distance(at,guide[nextPhase])<2.3)++nextPhase;
                append(at, geometry[slot]);
                const bool legal = MapGenPathStyle::RunExcess(partial, partialTypes, control.maxDirectionRun,
                    control.maxGeometryRun, prefix.size(), size_t(-1), 0, control.cliffs, &corners) <= allowedExcess;
                const auto nativeTail = legal ? MapGenPathStyle::TailNativeMeasure(partial, partialDistance, angles, partialTypes)
                                              : MapGenPathStyle::Window{};
                remove();
                if (!legal) continue;
                int types[4] = {geometry[slot]};
                int distinct = 1;
                for (size_t k = path.size() > 5 ? path.size() - 5 : 0; k < path.size() && distinct < 4; ++k) {
                    const int type = geometry[path[k].slot];
                    if (std::find(types, types + distinct, type) == types + distinct) types[distinct++] = type;
                }
                const double typePenalty = (4 - distinct) * .25;
                const double shapeCost = offset(slot) ? offsetCost : ((a.dir ^ 2) == e.dir ? .4 : cornerCost);
                const double guideCost = shorten ? DistanceToLine(at, guide) : distance(at, guide[nextPhase]);
                const double score=guideCost*3+distance(at,end)*.35+typePenalty
                    +nativeTail.penalty*(smoothBends ? 5.0 : 9.0)-nativeTail.angleCoverage*(smoothBends ? 1.0 : 2.0)
                    +shapeCost
                    +(!path.empty() && geometry[path.back().slot]==geometry[slot]?3:0)
                    +nextReach*.2
                    +(MapGenHills::Hash(p.x,p.y,arc.rank+slot)%100)*.004;
                options.push_back({p,in,nextPhase,score});
            }
            std::sort(options.begin(),options.end(),[](const Option&a,const Option&b){return a.rank<b.rank;});
            for(const auto&o:options) {
                const auto&p=o.p;const auto&e=shapes[p.slot].link.ends[o.in^1];
                const auto&input=shapes[p.slot].link.ends[o.in];
                const int state = stateIndex(p.x + e.x + DX[e.dir], p.y + e.y + DY[e.dir], e.dir ^ 2, e.side);
                if (visited[state]) continue;
                visited[state] = 1;
                for (const auto& f : shapes[p.slot].frames)
                    occupied[cellIndex(p.x + f.x, p.y + f.y)] = 1;
                path.push_back(p);incoming.push_back(o.in);
                append(portPoint(p, o.in ^ 1), geometry[p.slot]);
                if(p.x+e.x==goal.x && p.y+e.y==goal.y && e.dir==goal.dir && e.side==goal.side
                    && path.size()>=(shorten?2u:control.repairStyleRuns?3u:4u)) {
                    accepted = validate();
                    if (accepted && balanceShoreSites) {
                        auto& alternatives = motifs[motifKey];
                        if (alternatives.size() < 4) {
                            std::vector<MotifStep> steps;
                            steps.reserve(path.size());
                            for (size_t i = 0; i < path.size(); ++i)
                                steps.push_back({path[i].x-start.x,path[i].y-start.y,path[i].slot,incoming[i]});
                            alternatives.push_back(std::move(steps));
                        }
                    }
                }
                else self(self,p.x+e.x+DX[e.dir],p.y+e.y+DY[e.dir],e.dir^2,e.side,o.phase,
                          (input.dir^2)==e.dir?0:cornerRun+1,stripOnly);
                path.pop_back();incoming.pop_back();
                remove();
                for (const auto& f : shapes[p.slot].frames)
                    occupied[cellIndex(p.x + f.x, p.y + f.y)] = 0;
                visited[state] = 0;
                if(accepted || budget<=0 || totalBudget<=0)break;
            }
        };
        // Long straight coasts need the same broad bends as mixed arcs.
        // Offset-only strips cannot turn through a native corner at all.
        const int beforeBudget = totalBudget;
        if(totalBudget>control.totalBudget/4) {
            budget = arc.legacyWave ? (std::min)(control.arcBudget,legacyBudget)
                : shorten && cappedReturns ? (std::min)(control.arcBudget, returnBudget) : control.arcBudget;
            grow(grow,start.x,start.y,start.dir,start.side,1,0,false);
        }
        if (shorten && cappedReturns) returnBudget -= beforeBudget - totalBudget;
        if (arc.legacyWave) legacyBudget -= beforeBudget - totalBudget;
        if(!accepted && !arc.legacyWave && (start.dir^2)==goal.dir && start.side==goal.side && (!shorten || returnBudget > 0)) {
            budget = shorten && cappedReturns ? (std::min)(control.arcBudget/2, returnBudget) : control.arcBudget/2;
            const int beforeStrip = totalBudget;
            grow(grow,start.x,start.y,start.dir,start.side,1,0,true);
            if (shorten && cappedReturns) returnBudget -= beforeStrip - totalBudget;
        }
        changed+=accepted;
        if (accepted && arc.catalogueOnly) {
            ++lookupChanges;
            resolvedSite[arc.macroOrder]=!centralFitRemains;
            if(stats) ++stats->catalogueAccepted;
        }
        stripChanges+=accepted && arc.strip;
        if(stats)stats->accepted+=accepted;
    }
    return changed;
}
}
