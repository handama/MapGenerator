#include "GroundBridge.h"
#include "JunctionPlan.h"
#include "TerrainRules/BoundaryWindows.h"
#include "ElevatedBridge.h"

#include <algorithm>
#include <fstream>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
constexpr int MinSpan=BridgeSpan::MinimumHighLength;

// Between two straight spans the guide has to be on land, including
// the outside lanes of its bends. A long straight run inside this interval
// can itself carry a span. Split there instead of requiring one solid ridge.
void DividePlatform(std::span<const Point> line,int start,int finish,int scale,
    std::vector<std::pair<int,int>>& platforms)
{
    constexpr int margin=BridgeSpan::HeadDepth;
    int a=start,b=start;
    for (int i=start; i<finish;) {
        const auto step=line[i+1]-line[i];
        int j=i+1;
        while (j<finish && line[j+1]-line[j]==step) ++j;
        if (j-i>b-a) { a=i; b=j; }
        i=j;
    }
    if (b-a+1<=scale || b-a<2*margin+MinSpan) {
        platforms.emplace_back(start,finish);
        return;
    }
    // Divide the unserved leg among compact platforms and the spans
    // between them. The turning points themselves stay on land.
    const int capacity=BridgeSpan::MaximumHighLength+scale-1;
    const int gaps=(b-a-scale+1+capacity-1)/capacity;
    const int pitch=std::min(BridgeSpan::MaximumHighLength+2*margin,(b-a)/gaps);
    const int first=a+(b-a-gaps*pitch)/(gaps+1);
    DividePlatform(line,start,first,scale,platforms);
    DividePlatform(line,first+pitch,finish,scale,platforms);
}

// Only road stations and their crossing commitments take part
// here. The common plateau builder receives these same cuts later.
bool DivideHighReach(const PathCurve& path,const CliffRules& rules,CurveCut cut,
    PathIntervals& plan,const MapDomain& domain,const PathSurface& surface,FixedSpace& occupied,
    bool openFirst,bool openLast)
{
    const auto reach=path.Guide().subspan(cut.first,cut.last-cut.first+1);
    const auto level=plan.At(cut.first).level;
    const int last=int(reach.size())-1;
    if (last<=1) return false;
    // The open end contributes no head rows. A pier can only
    // shorten the unsupported distance where all its cells fit.
    const auto capacity=[&](int start,int finish) {
        const int open=(start==0 && openFirst)+(finish==last && openLast);
        return BridgeSpan::MaximumHighLength-open*BridgeSpan::HeadDepth;
    };
    if (openFirst || openLast) {
        if (openFirst && openLast) return false;
        const auto [lo,hi]=std::minmax(reach.front(),reach.back());
        BridgeSpan span{lo,hi,level,path.Profile().family==BoundaryFamily::Highway,true};
        span.exitSide=int((openFirst ? reach.front() : reach.back())==hi);
        if (span.PlanPiers(domain,surface,path,rules,&occupied)) {
            for (int row : span.piers) {
                plan.AddPier(cut.first+(reach.front()==lo ? row : last-row));
                const auto support=span.Pier(rules,row);
                for (const auto& f : support.frames) occupied.Occupy(support.origin+f.offset);
            }
            return true;
        }
    }
    const auto straight=[&](int from,int step) {
        const auto axis=reach[from+step]-reach[from];
        int count=1;
        while (count<std::min(last,capacity(from,from)) &&
            reach[from+(count+1)*step]-reach[from+count*step]==axis) ++count;
        return count;
    };
    const int left=straight(0,1),right=last-straight(last,-1);
    if (left==last && right==0) return true;
    const int start=std::min(left,(left+right)/2),end=std::max(right,(left+right+1)/2);
    std::vector<std::pair<int,int>> platforms;
    DividePlatform(reach,start,end,IslandSpan(SmallIslandArea),platforms);
    struct Platform { int a,b; };
    const auto describe=[&](int first,int past) {
        Point lo=reach[first],hi=lo;
        path.VisitFootprint(rules,[&](Point p) {
            lo={std::min(lo.x,p.x),std::min(lo.y,p.y)};
            hi={std::max(hi.x,p.x),std::max(hi.y,p.y)};
        },reach.subspan(first-1,past-first+3));
        const auto landing=[&](int from,int step) {
            const auto axis=reach[from+step]-reach[from];
            const auto distance=[&](Point p) {
                const auto d=p-reach[from];
                return d.x*axis.x+d.y*axis.y;
            };
            return from+(std::max(distance(lo),distance(hi))+1)*step;
        };
        return Platform{landing(first,-1),landing(past,1)};
    };
    const auto platformSpace=[&](Platform p) {
        FixedSpace result;
        for (const int i : {p.a,p.b}) {
            const auto step=reach[i+(i==p.a ? -1 : 1)]-reach[i];
            const auto side=int(std::ranges::find(Direction,step)-Direction.begin());
            const RimEdge face{reach[i],side};
            result.Add(BridgeSpan::HeadSpace(rules,face,level-4,path.Profile().family==BoundaryFamily::Highway,surface));
        }
        return result;
    };
    const auto clear=[&](Platform p) {
        const auto& pins=plan.Anchors();
        const auto next=pins.lower_bound(cut.first+p.a-BridgeSpan::HeadDepth+1);
        if (next!=pins.end() && *next<=cut.first+p.b+BridgeSpan::HeadDepth-1) return false;
        const auto space=platformSpace(p);
        return space.HasSocketRoom(domain) &&
            std::ranges::all_of(space.body,[&](Point q){return domain.Contains(q);})
            && occupied.Fits(space) && occupied.AllowsApproaches(space);
    };
    std::vector<Platform> placed;
    // Project the interval along its original straight run. The two
    // bank positions constrain the legal domain, not its midpoint.
    const auto seat=[&](int first,int past,int start,int finish) {
        auto p=describe(first,past);
        if (p.a-start>=MinSpan && finish-p.b>=MinSpan && clear(p)) {
            placed.push_back(std::move(p));
            return true;
        }
        const auto step=reach[first]-reach[first-1];
        int left=first,right=past;
        for (int i=first; i<=past; ++i) if (reach[i+1]-reach[i]!=step) return false;
        while (left>start+1 && reach[left-1]-reach[left-2]==step) --left;
        while (right<finish-1 && reach[right+2]-reach[right+1]==step) ++right;
        std::array<CurveCut,1> interval{{{first-left,past-left}}};
        std::vector<bool> available(right-left+1);
        if (!TrySeparateCurveIntervals(interval,right-left+1,[&](std::size_t,CurveCut cut) {
            const auto candidate=describe(left+cut.first,left+cut.last);
            const bool fits=candidate.a-start>=MinSpan && finish-candidate.b>=MinSpan && clear(candidate);
            available[cut.first]=fits;
            return fits;
        })) return false;
        const auto cut=interval.front();
        const int a=p.a+left+cut.first-first,b=p.b+left+cut.last-past;
        constexpr int span=BridgeSpan::MaximumHighLength;
        const auto ahead=(a-start+span-1)/span,behind=(finish-b+span-1)/span;
        int shift=0;
        if (ahead!=behind) {
            // A longer side will be divided. Share its length between
            // the actual spans without crossing an occupied station.
            const int width=b-a;
            const int aim=start+(finish-start+width)*ahead/(ahead+behind)-width;
            const int direction=aim>a ? 1 : -1;
            while (a+shift!=aim) {
                const int at=cut.first+shift+direction;
                if (at<0 || at>=int(available.size()) || !available[at]) break;
                shift+=direction;
            }
        }
        placed.push_back(describe(left+cut.first+shift,left+cut.last+shift));
        return true;
    };
    int previous=0;
    for (auto [first,past] : platforms) {
        if (!seat(first,past,previous,last)) return false;
        previous=placed.back().b;
    }
    // A displacement can make either neighbouring span too long.
    // Subdivide only that uncovered interval, retaining both anchors.
    for (std::size_t i=0; i<=placed.size();) {
        const int from=i ? placed[i-1].b : 0,to=i<placed.size() ? placed[i].a : last;
        if (to-from<=capacity(from,to)) { ++i; continue; }
        if (!seat((from+to)/2,(from+to+1)/2,from,to)) return false;
        std::rotate(placed.begin()+i,placed.end()-1,placed.end());
    }
    for (auto p : placed) {
        plan.Set({cut.first+p.a+1,cut.first+p.b-1},{PathRun::Land,level});
        occupied.Add(platformSpace(p));
    }
    return true;
}

// A bridge consumes one approach row, its bank and the first row of
// the deck. Two ends may share that deck row. Grades share only a flat
// landing. Stations always belong to the uncut directed road.
struct Change {
    PathRun before,after;
    CurveCut seat;
    int Width() const { return seat.last-seat.first; }
    int Station(CurveCut at) const {
        if (before.form==PathRun::HighBridge) return at.last;
        if (after.form==PathRun::HighBridge) return at.first+1;
        if (before.form==PathRun::LowBridge) return at.last-1;
        if (after.form==PathRun::LowBridge) return at.first+2;
        return (at.first+at.last+1)/2;
    }
};

// A declaration borrows only the footprint of a fixed interface.
FixedSpace Declaration(const PathCurve& path,const Change& change,CurveCut seat,const CliffRules& rules,
    const PathSurface& surface)
{
    const auto line=path.Guide();
    const auto [before,after,goal]=change;
    if (before.level!=after.level) {
        const bool down=before.level>after.level;
        const int i=down ? seat.first : seat.last;
        const auto step=line[i+(down ? 1 : -1)]-line[i];
        const auto side=int(std::ranges::find(Direction,step)-Direction.begin());
        return ReturnGradeSpace(rules,line[i],side,std::min(before.level,after.level),path.Profile());
    }
    FixedSpace space;
    const bool entry=before.form==PathRun::Land;
    const int sign=entry ? 1 : -1;
    const int landing=entry ? seat.first : seat.last;
    const auto bank=line[landing+sign];
    const auto step=bank-line[landing];
    if ((entry ? after : before).form==PathRun::HighBridge) {
        const auto side=int(std::ranges::find(Direction,step)-Direction.begin());
        const RimEdge face{bank,side};
        return BridgeSpan::HeadSpace(rules,face,before.level-4,path.Profile().family==BoundaryFamily::Highway,surface);
    } else {
        std::vector<Point> row;
        VisitCrossSection(line[landing],step,3,[&](Point p){row.push_back(p);});
        space.landings.Add(before.level,std::move(row));
        VisitCrossSection(bank,step,3,[&](Point p){space.Occupy(p);});
    }
    return space;
}

std::vector<Change> Changes(const PathCurve& path,CurveCut window,const CliffRules& rules)
{
    const auto& plan=path.Intervals();
    const auto line=path.Guide();
    std::vector<Change> changes;
    auto part=plan.At(window.first);
    const auto push=[&](PathRun next,int first,int last) {
        changes.push_back({part,next,{first,last}});
        part=next;
    };
    for (auto i=plan.Range(window.first).last+1; i<=window.last; i=plan.Range(i).last+1) {
        const auto next=plan.At(i);
        if (part.form==PathRun::LowBridge) push({PathRun::Land,part.level},i-1,i+1);
        if (part.form==PathRun::HighBridge) push({PathRun::Land,part.level},i-BridgeSpan::HeadDepth-1,i);
        while (part.level!=next.level) {
            const int dz=next.level>part.level ? 4 : -4;
            const auto step=dz>0 ? line[i-1]-line[i] : line[i]-line[i-1];
            const auto d=std::ranges::find(Direction,step);
            if (d==Direction.end() || std::abs(next.level-part.level)<4)
                throw std::runtime_error("unaligned road level change");
            const auto& grade=rules.PathRamp(path.Profile().family,int(d-Direction.begin()));
            const int n=grade.LandingDistance();
            push({PathRun::Land,part.level+dz},i-(n+1)/2,i+n/2);
        }
        if (next.form==PathRun::HighBridge) push(next,i-1,i+BridgeSpan::HeadDepth);
        if (next.form==PathRun::LowBridge) push(next,i-2,i);
    }
    return changes;
}

int Required(std::span<const Change> events)
{
    int used=0;
    for (const auto& item : events) used+=item.Width();
    return used;
}

// Only a complete return to the same material and height can be
// withdrawn. This requests a local union or cut of the incident
// terrain curve, never a change to a junction or a crossing.
bool FoldReturn(std::vector<Change>& changes)
{
    auto best=changes.size();
    int narrowest=0;
    for (std::size_t i=1; i<changes.size(); ++i) {
        const auto& a=changes[i-1];
        const auto& b=changes[i];
        if (a.before!=b.after) continue;
        const int free=b.seat.first-a.seat.last;
        if (best==changes.size() || free<narrowest) {best=i; narrowest=free;}
    }
    if (best==changes.size()) return false;
    changes.erase(changes.begin()+best-1,changes.begin()+best+1);
    return true;
}
}

void ProjectPathStations(const PathCurve& path,PathIntervals& plan,const MapDomain& map,const CliffRules& rules,
    const PathSurface& surface,FixedSpace& occupied)
{
    const auto line=path.Guide();
    if (path.Closed() || line.size()<2) return;
    int first=0,last=int(line.size())-1;
    while (first<last && !map.Contains(line[first])) ++first;
    while (last>first && !map.Contains(line[last])) --last;
    if (last<=first) return;
    for (int k : {0,1}) {
        const int i=k ? last : first;
        const auto run=plan.At(i);
        if (run.form==PathRun::HighBridge && path.Profile().family==BoundaryFamily::Trail)
            plan.Set({i,i},{PathRun::Land,run.level});
    }
    // A common landing may consume a complete water crossing.
    // Retain its incidence when the dry cut would separate the two
    // sides. Project the reach to an adjacent arm, not across another
    // contact. The ordinary interval fit supplies the two landings.
    std::map<int,int> moved;
    for (int i=first; i<=last;) {
        const auto side=surface(line[i]);
        if (!side.waterOwner) { ++i; continue; }
        const int begin=i;
        std::set<Point> cut;
        while (i<=last && surface(line[i])==side) cut.insert(line[i++]);
        const auto dry=plan.Range(begin);
        const auto land=plan.At(begin);
        if (land.form!=PathRun::Land || dry.last<i-1 ||
            (land.level!=side.level && land.level!=side.level+4)) continue;
        if (RetainsConnection(map,[&](Point p){return surface(p).waterOwner==side.waterOwner;},cut,side.level)) continue;
        const bool high=land.level!=side.level;
        const int extent=high ? BridgeSpan::MinimumHighLength+1 : 3;
        const int width=std::max(extent,i-begin);
        std::array choice{CurveCut{begin,begin+width-1}};
        const auto room=[&](std::size_t,CurveCut at) {
            if (at.first<=std::max(first,dry.first) || at.last>=std::min(last,dry.last)) return false;
            const auto fixed=plan.Anchors().lower_bound(at.first);
            if (fixed!=plan.Anchors().end() && *fixed<=at.last) return false;
            const int a=std::min(begin,at.first),b=std::max(i-1,at.last);
            if (line[b]-line[a]!=Point{(line[a+1].x-line[a].x)*(b-a),(line[a+1].y-line[a].y)*(b-a)}) return false;
            // A request can pass through its own mouth or approach
            // but never through an unrelated junction.
            for (int j=a; j<=b; ++j) if (!cut.contains(line[j]) && plan.Anchors().contains(j) &&
                occupied.body.contains(line[j])) return false;
            return true;
        };
        if (TrySeparateCurveIntervals(choice,int(line.size()),room)) {
            auto at=choice.front();
            if (!high) { ++at.first; --at.last; }
            plan.Set(at,{high ? PathRun::HighBridge : PathRun::LowBridge,land.level});
            moved.emplace(at.first,side.waterOwner);
        }
    }
    std::vector<int> ends{first};
    for (int i : plan.Anchors()) if (i>first && i<last) ends.push_back(i);
    ends.push_back(last);
    PathIntervals result(plan.Size());
    for (std::size_t k=1; k<ends.size(); ++k) {
        const int a=ends[k-1],b=ends[k],length=b-a;
        auto steps=Changes(path,{a,b},rules);
        auto state=plan.At(a);
        // Determine whether the ordered transitions have physical
        // support before projecting their targets. Clearances already
        // held by perpendicular roads belong to this same domain.
        const auto declare=[&](const Change& step,CurveCut cut) {
            return Declaration(path,step,{a+cut.first,a+cut.last},rules,surface);
        };
        const auto fits=[&](const Change& step,CurveCut cut) {
            const auto item=declare(step,cut);
            return std::ranges::all_of(item.body,[&](Point p){return map.Contains(p);})
                && item.HasSocketRoom(map) && occupied.Fits(item) && occupied.AllowsApproaches(item);
        };
        const auto capacity=[&]() {
            int start=0;
            for (const auto& item : steps) {
                const int width=item.Width();
                while (start+width<=length && !fits(item,{start,start+width})) ++start;
                start+=width;
                if (start>length) return false;
            }
            return true;
        };
        const auto terminal=[&](int side,PathRun run) {
            return !path.Ends()[side].fixed && !plan.Anchors().contains(side ? b : a)
                && (run.form!=PathRun::HighBridge || path.Profile().family==BoundaryFamily::Highway);
        };
        while (Required(steps)>length || !capacity()) {
            if (FoldReturn(steps)) continue;
            if (a==first && terminal(0,steps.front().after)) {
                state=steps.front().after;
                steps.erase(steps.begin());
            } else if (b==last && terminal(1,steps.back().before)) {
                steps.pop_back();
            } else {
                const auto p=line[a];
                throw std::runtime_error("incompatible network heights at ("+std::to_string(p.x)+","+
                    std::to_string(p.y)+") section "+std::to_string(path.Id())+" need="+
                    std::to_string(Required(steps))+" have="+std::to_string(length));
            }
        }
        std::vector<CurveCut> cuts;
        for (const auto& part : steps)
            cuts.push_back({part.seat.first-a,part.seat.last-a});
        std::vector<std::size_t> priority;
        for (std::size_t j=0; j<steps.size(); ++j) priority.push_back(j);
        std::ranges::stable_sort(priority,{},[&](std::size_t j){
            const auto& step=steps[j];
            return step.before.form!=PathRun::HighBridge && step.after.form!=PathRun::HighBridge;
        });
        if (!TrySeparateCurveIntervals(cuts,length+1,[&](std::size_t j,CurveCut cut){return fits(steps[j],cut);},priority))
            throw std::runtime_error("no ordered placement along road");
        for (std::size_t j=0; j<steps.size(); ++j) occupied.Add(declare(steps[j],cuts[j]));
        int begin=a;
        for (std::size_t j=0; j<cuts.size(); ++j) {
            const auto& step=steps[j];
            const int station=a+step.Station(cuts[j]);
            result.Set({begin,station-1},state);
            begin=station;
            state=step.after;
        }
        result.Set({begin,b},state);
    }
    if (first) result.Set({0,first-1},result.At(first));
    if (last+1<result.Size()) result.Set({last+1,result.Size()-1},result.At(last));
    for (int i : plan.Anchors()) {
        if (result.At(i)!=plan.At(i)) throw std::logic_error("network projection lost a fixed contact");
        result.Anchor({i,i},plan.At(i));
    }
    const auto reaches=result;
    for (auto [start,run] : reaches.Starts()) {
        if (run.form!=PathRun::HighBridge) continue;
        auto cut=reaches.Range(start);
        cut.first=std::max(cut.first,first);
        cut.last=std::min(cut.last,last);
        if (!DivideHighReach(path,rules,cut,result,map,surface,occupied,cut.first==first,cut.last==last)) {
            const auto p=line[cut.first];
            throw std::runtime_error("no road interval for relay at ("+std::to_string(p.x)+","+
                std::to_string(p.y)+") section "+std::to_string(path.Id()));
        }
    }
    for (auto [a,run] : result.Starts()) if (run.form==PathRun::LowBridge) {
        const auto range=result.Range(a);
        int owner=0,gap=int(line.size());
        for (int i=first; i<=last && gap; ++i) {
            const int d=std::max({0,range.first-i,i-range.last});
            if (d>=gap || plan.At(i)!=run) continue;
            const auto it=moved.find(plan.Range(i).first);
            if (it!=moved.end()) {
                gap=d;
                owner=it->second;
                continue;
            }
            const auto side=surface(line[i]);
            if (!side.waterOwner || side.level!=run.level) continue;
            gap=d;
            owner=side.waterOwner;
        }
        result.BindChannel(a,owner);
    }
    // The water that was crossed by a displaced interval stays
    // associated with that crossing. Attribute an entirely displaced
    // reach to the nearest exposed bank on either incident road arm.
    std::map<int,int> sides;
    for (auto [a,run] : result.Starts()) if (run.form==PathRun::HighBridge) {
        const auto range=result.Range(a);
        const int lo=std::max(first,range.first),hi=std::min(last,range.last);
        for (auto [head,step] : {std::pair{lo,1},std::pair{hi,-1}}) {
            if (head==first || head==last) continue;
            const auto side=surface(line[head+step]);
            sides.emplace(head,side.level==run.level-4 ? side.waterOwner : 0);
        }
    }
    for (int i=first; i<=last;) {
        const auto side=surface(line[i]);
        if (!side.waterOwner) { ++i; continue; }
        const int start=i;
        bool carried=false,touches=false;
        std::set<Point> crossing;
        while (i<=last && surface(line[i])==side) {
            const auto run=result.At(i);
            if (run.form==PathRun::LowBridge && result.Channel(i)==side.waterOwner) carried=true;
            if (run.form==PathRun::HighBridge && run.level==side.level+4) {
                if (sides.contains(i)) touches=true;
                else carried=true;
            }
            crossing.insert(line[i]);
            ++i;
        }
        if (carried || (touches && RetainsConnection(map,[&](Point p){return surface(p).waterOwner==side.waterOwner;},crossing,side.level))) continue;
        int nearest=-1,gap=int(line.size());
        for (int sign : {-1,1}) {
            int j=sign>0 ? i-1 : start;
            const int pivot=j;
            while (first<=j && j<=last) {
                const auto run=result.At(j);
                if (run.form!=PathRun::Land) {
                    if (sides.contains(j) && run.level==side.level+4 && std::abs(j-pivot)<gap && !sides.at(j)) {
                        gap=std::abs(j-pivot);
                        nearest=j;
                    }
                    break;
                }
                j+=sign;
                // The approach itself is the last land anchor of
                // the same bridge. A different node ends this arm.
                if (result.Anchors().contains(j) && !result.Anchors().contains(j-sign) && !sides.contains(j+sign)) break;
            }
        }
        if (nearest>=0) sides.at(nearest)=side.waterOwner;
    }
    for (const auto& [head,owner] : sides) result.BindChannel(head,owner);
    plan=std::move(result);
}
// Reconstruct complete claims from the final runs. This also includes
// the middle rows of a deck, which neither end can declare on its own.
// Nothing is seated in the map until the subsequent structure phase.
RampPlacement RoadGrade(const PathCurve& path,int station,const CliffRules& rules)
{
    const auto steps=Changes(path,{station-1,station},rules);
    if (steps.size()!=1) throw std::logic_error("road grade crosses multiple tiers");
    const auto& change=steps.front();
    const auto line=path.Guide();
    const bool down=change.before.level>change.after.level;
    const auto seat=change.seat;
    if (seat.first<0 || seat.last>=int(line.size())) throw std::logic_error("grade outside road");
    const int i=down ? seat.first : seat.last;
    const auto step=line[i+(down ? 1 : -1)]-line[i];
    const auto side=int(std::ranges::find(Direction,step)-Direction.begin());
    const auto& shape=rules.PathRamp(path.Profile().family,side);
    return {&shape,line[i]-shape.upperLanding,std::min(change.before.level,change.after.level),side};
}

void PathGraph::CheckRoadSpace(const TerrainPlan& terrain,const CliffRules& rules,
    const std::filesystem::path& directory) const
{
    const auto& domain=terrain.levels;
    const auto surface=[&](Point p){return ReadBoundaryCell(domain,terrain.wet,p);};
    std::ofstream out;
    if (!directory.empty()) {
        out.open(directory/"network-pieces.tsv");
        out<<"id\tkind\tsection\tfirst\tlast\tlevel\tend-level\tcells\tapproaches\texit\tpiers\n";
    }
    FixtureLayout snapshot,heads;
    FixedSpace required;
    std::size_t id=0;
    const auto add=[&](const char* kind,std::size_t section,int a,int b,int from,int to,
        FixedSpace piece,const BridgeSpan* bridge=nullptr) {
        auto conflict=required.Conflict(piece);
        if (!conflict) conflict=required.ApproachConflict(piece);
        if (!conflict) conflict=piece.SocketConflict(domain);
        for (Point p : piece.body) if (!domain.Contains(p)) { conflict={p,"body outside map"}; break; }
        if (conflict) throw std::runtime_error("road "+std::to_string(section)+" "+kind+" "+
            std::to_string(a)+".."+std::to_string(b)+" "+conflict.Describe());
        required.Add(piece);
        if (!out.is_open()) return;
        out<<id<<'\t'<<kind<<'\t'<<section<<'\t'<<a<<'\t'<<b<<'\t'<<from<<'\t'<<to<<'\t'
            <<piece.body.size()<<'\t'<<piece.approaches.size()<<'\t'<<(bridge ? bridge->exitSide : -1)<<'\t';
        if (bridge) for (int row : bridge->piers) out<<row<<' ';
        out<<'\n';
        const auto type=bridge ? FixtureId::Bridge : from==to ? FixtureId::Crossing : FixtureId::Ramp;
        snapshot.Set({type,section,id++},std::move(piece));
    };
    for (const auto& [pair,site] : sites_) if (!site.upper) {
        const auto line=Part(pair.first).Guide();
        const int at=int(std::ranges::find(line,site.at)-line.begin());
        add("joint",pair.first,at,at,site.level,site.level,site.Space());
    }
    for (const auto& path : sections_) {
        if (!path.AllowsSupport()) continue;
        const auto line=path.Guide();
        const auto& plan=path.Intervals();
        for (const auto& [a,run] : plan.Starts()) {
            const auto prev=a ? plan.At(a-1) : run;
            if (run.form!=PathRun::Land) {
                const auto span=BridgeSpan::FromPath(path,a,domain);
                const auto index=[&](Point p){return int(std::ranges::find(line,p)-line.begin());};
                const int i=index(span.first),j=index(span.last);
                if (span.elevated) heads.Set({FixtureId::Bridge,path.Id(),id},span.Declaration(rules,domain,surface));
                add(span.elevated ? "high" : "low",path.Id(),std::min(i,j),std::max(i,j),run.level,run.level,
                    span.Space(rules,domain,surface),&span);
            } else if (prev.form==PathRun::Land && prev.level!=run.level) {
                const auto grade=Changes(path,{a-1,a},rules);
                if (grade.size()!=1) throw std::logic_error("road grade crosses multiple tiers");
                const auto& step=grade.front();
                if (step.seat.first<0 || step.seat.last>=plan.Size()) throw std::logic_error("grade outside road");
                add("ramp",path.Id(),step.seat.first,step.seat.last,prev.level,run.level,
                    Declaration(path,step,step.seat,rules,surface));
            }
        }
    }
    if (out.is_open()) {
        snapshot.Save(directory/"network-claims.tsv");
        heads.Save(directory/"network-heads.tsv");
    }
}

}
