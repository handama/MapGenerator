#include "GroundBridge.h"
#include "MapObjects.h"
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
bool InvadesPlot(const FixedSpace& seat,const WaterPlan& water,bool includeApproaches=false);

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
    PathIntervals& plan,const TerrainPlan& terrain,const PathSurface& surface,FixedSpace& occupied,
    bool openFirst,bool openLast)
{
    const auto& domain=terrain.levels;
    const auto reach=path.Guide().subspan(cut.first,cut.last-cut.first+1);
    const auto level=plan.At(cut.first).level;
    const int last=int(reach.size())-1;
    if (last<=1) return false;
    // The open end contributes no head rows. A pier can only
    // shorten the unsupported distance where all its cells fit.
    const auto capacity=[&](int start,int finish) {
        const int open=(start==0 && openFirst)+(finish==last && openLast);
        return BridgeSpan::SingleSpan(open);
    };
    const auto delta=reach.back()-reach.front();
    const bool straightWater=path.Profile().family==BoundaryFamily::Highway
        && last>BridgeSpan::MaximumHighLength && std::max(std::abs(delta.x),std::abs(delta.y))==last
        && BridgeSpan::OverWater(terrain,path.Guide(),cut);
    if (openFirst || openLast) {
        if (openFirst && openLast) return false;
        const auto [lo,hi]=std::minmax(reach.front(),reach.back());
        BridgeSpan span{lo,hi,level,path.Profile().family==BoundaryFamily::Highway,true};
        if (openFirst || openLast) span.exitSide=int((openFirst ? reach.front() : reach.back())==hi);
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
    // A support is not a repair apron. Keep separate spans and
    // real relay land on long internal crossings. Balance the free runs
    // between the two original banks, leaving room for opposed heads.
    std::vector<std::pair<int,int>> platforms;
    if (straightWater) {
        constexpr int width=2*(BridgeSpan::HeadDepth+3);
        const int span=BridgeSpan::MaximumHighLength;
        const int count=(last+width-1)/(span+width);
        const int free=last-count*width;
        for (int i=1;i<=count;++i) {
            const int a=free*i/(count+1)+(i-1)*width;
            platforms.emplace_back(a+2,a+width-2);
        }
    } else {
        if (BridgeSpan::OverWater(terrain,path.Guide(),cut)) return false;
        const int start=std::min(left,(left+right)/2),end=std::max(right,(left+right+1)/2);
        DividePlatform(reach,start,end,IslandSpan(SmallIslandArea),platforms);
    }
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
    // Dividing a long crossing at its midpoint can leave two spans
    // which are individually too short for a permanent break. Include
    // the separation in the relay's station domain, before seating it.
    const bool splitCoasts=straightWater && !openFirst && !openLast &&
        terrain.water.ChangesIsland(path.Guide(),cut.first,cut.last);
    const auto canBreak=[&](int start,int finish) {
        if (finish-start>BridgeSpan::MaximumHighLength) return false;
        const auto [lo,hi]=std::minmax(reach[start],reach[finish]);
        return BridgeSpan{lo,hi,level,true,true}.SeaGap(domain,surface).has_value();
    };
    const auto clear=[&](Platform p) {
        const auto& pins=plan.Anchors();
        const auto next=pins.lower_bound(cut.first+p.a-BridgeSpan::HeadDepth+1);
        if (next!=pins.end() && *next<=cut.first+p.b+BridgeSpan::HeadDepth-1) return false;
        if (splitCoasts && platforms.size()==1 && !canBreak(0,p.a) && !canBreak(p.b,last)) return false;
        const auto space=platformSpace(p);
        // A relay adds two new heads after the outer stations have
        // been assigned. Their sockets need the same dry plot clearance.
        return !InvadesPlot(space,terrain.water,true) && !occupied.PlacementConflict(domain,space);
    };
    if (straightWater && !platforms.empty()) {
        // Two individually well-centred landings can leave a new cliff
        // against a low island, with no room for the required descent.
        // Account for the nine-row shoulder used by FollowPath, its two
        // optional edge rows, and the abutments at both ends. Only an
        // actual lower, dry bank competes for this clearance.
        const Point step=reach[1]-reach[0];
        std::vector<int> coast(last+2);
        for (int i=0;i<=last;++i) {
            coast[i+1]=coast[i];
            VisitCrossSection(reach[i],step,2*ShoreClearance+1,[&](Point p) {
                if (!domain.Contains(p)) return;
                const auto floor=surface(p);
                if (!floor.waterOwner && floor.level<level) ++coast[i+1];
            });
        }
        const auto pressure=[&](Platform p){return coast[p.b+2]-coast[p.a-1];};
        const auto nominal=[&](auto pair){return describe(pair.first,pair.second);};
        if (std::ranges::any_of(platforms,[&](auto pair){return pressure(nominal(pair))>0;})) {
            // Price the ordered chain once. At a fixed end station the
            // feasible suffix is independent of earlier shoulders. Keep
            // the old span count, hard anchors and native length limits.
            using Cost=std::pair<int,int>;
            struct State { Cost cost; int previous,shift; };
            std::vector<std::map<int,State>> chain(platforms.size()+1);
            chain.front().emplace(0,State{});
            for (std::size_t k=0;k<platforms.size();++k) {
                const auto ideal=nominal(platforms[k]);
                const int width=ideal.b-ideal.a;
                for (int a=MinSpan;a+width+MinSpan<=last;++a) {
                    const Platform p{a,a+width};
                    const int shift=a-ideal.a;
                    const auto& prior=chain[k];
                    auto best=prior.end();
                    for (auto it=prior.lower_bound(a-BridgeSpan::MaximumHighLength);
                        it!=prior.end() && it->first<=a-MinSpan;++it) {
                        if (a-it->first<=capacity(it->first,a) &&
                            (best==prior.end() || it->second.cost<best->second.cost)) best=it;
                    }
                    if (best==prior.end() || !clear(p)) continue;
                    const auto [overlap,loss]=best->second.cost;
                    chain[k+1].emplace(p.b,State{{overlap+pressure(p),loss+shift*shift},best->first,shift});
                }
            }
            std::optional<std::pair<Cost,int>> choice;
            for (const auto& [end,state]:chain.back()) if (last-end<=capacity(end,last)) {
                const auto option=std::pair{state.cost,end};
                if (!choice || option<*choice) choice=option;
            }
            if (choice) {
                int end=choice->second;
                for (auto k=platforms.size();k>0;--k) {
                    const auto& seat=chain[k].at(end);
                    platforms[k-1].first+=seat.shift;
                    platforms[k-1].second+=seat.shift;
                    end=seat.previous;
                }
            }
        }
    }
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
    bool Head() const { return before.form==PathRun::HighBridge || after.form==PathRun::HighBridge; }
    int Contact(CurveCut at) const { return Station(at)-int(before.form==PathRun::HighBridge); }
    int Station(CurveCut at) const {
        if (before.form==PathRun::HighBridge) return at.last;
        if (after.form==PathRun::HighBridge) return at.first+1;
        if (before.form==PathRun::LowBridge) return at.last-1;
        if (after.form==PathRun::LowBridge) return at.first+2;
        return (at.first+at.last+1)/2;
    }
};

RimEdge UpperFace(std::span<const Point> line,const Change& change,CurveCut seat)
{
    const bool down=change.before.level>change.after.level;
    const int i=down ? seat.first : seat.last;
    const auto step=line[i+(down ? 1 : -1)]-line[i];
    return {line[i],int(std::ranges::find(Direction,step)-Direction.begin())};
}

// A grade can clear every fixed cell and still extend its upper
// terrace across the low return of a parallel seam. Compare the
// actual upper landing with the seam, not the middle of the ramp.
// The two approaches may meet within one turn length of each end.
bool OverrunsReturn(std::span<const FixedSeam> seams,RimEdge landing,int datum)
{
    const auto normal=Direction[landing.outward];
    for (const auto& seam:seams) {
        if (seam.leftLevel!=datum || seam.rightLevel!=datum+4 ||
            seam.edge.outward!=landing.outward) continue;
        const auto d=landing.high-seam.edge.high;
        if (d.x*normal.x+d.y*normal.y>0 &&
            std::max(std::abs(d.x),std::abs(d.y))<=2*CliffPortApproach) return true;
    }
    return false;
}

// An exposed socket can face another high return across a low
// channel. Its approach would then consume the whole channel. Prefer
// a shifted grade with a clear turn on the low side of the socket.
bool SpansLowReturn(const FixedSpace& seat,RimEdge landing,int datum,
    const MapDomain& map,const PathSurface& surface)
{
    const auto normal=Direction[landing.outward];
    for (const auto& [port,area]:seat.portSpace) {
        const auto step=Direction[port.facing];
        if (step.x*normal.x+step.y*normal.y!=0) continue;
        Point p=port.cell;
        for (int n=1;n<=CliffPortApproach;++n) {
            p=p+step;
            if (!map.InsideLocalSize(p,datum)) break;
            const auto at=surface(p);
            if (at.waterOwner) break;
            if (at.level!=datum) {
                if (n>1 && at.level>datum) return true;
                break;
            }
        }
    }
    return false;
}

// A fixed rim socket consumes its first high cell. Rank a station
// lower when that cell would be the only local link between two
// strands of an existing shelf after accounting for the fixed body.
// This is the foreground half of the 4/8 simple-point test. It is a
// preference only: the actual curves may still provide another route.
bool PinchesShelf(const FixedSpace& seat,const MapDomain& map,const PathSurface& surface)
{
    for (auto p : seat.sockets) {
        const auto level=seat.tops.Plane(p);
        if (!level) continue;
        const auto same=[&](Point q) {
            if (!map.InsideLocalSize(q,*level) || seat.SurfaceBody(q)) return false;
            const auto cell=surface(q);
            return !cell.waterOwner && cell.level==*level;
        };
        if (!same(p)) continue;
        std::array<bool,4> arms;
        int parts=0;
        for (int i=0;i<4;++i) {
            arms[i]=same(p+Direction[i]);
            parts+=arms[i];
        }
        if (parts<=1) continue;
        // Adjacent axial neighbours join only through their common
        // diagonal. The fully occupied ring is a single component.
        for (int i=0;i<4;++i) {
            const int next=(i+1)%4;
            if (arms[i] && arms[next] && same(p+Direction[i]+Direction[next])) --parts;
        }
        if (parts>1) return true;
    }
    return false;
}

// The last projected row of a socket may still be inside LocalSize
// while its walkable shoulder is already clipped. Price the full turn
// before a grade fixes the direction. This reserves neither arm.
bool ClipsShoulder(const FixedSpace& seat,const MapDomain& map)
{
    for (const auto& [port,area] : seat.portSpace) {
        const auto socket=Across(port).cell;
        const auto level=seat.tops.Plane(socket);
        if (!level || !map.InsideLocalSize(socket,*level)) continue;
        const auto tip=ApproachEdge(port,CliffPortApproach);
        const auto shoulder=tip.high+(tip.high-tip.Low());
        if (!map.InsideLocalSize(shoulder,*level)) return true;
    }
    return false;
}

// Path pavement can cross a buildable plot. A rising wing and the
// compulsory cells of its exposed sockets cannot. Use the same surveyed
// disks as BindSurveyedSeats before handing the stations to clearance.
bool InvadesPlot(const FixedSpace& seat,const WaterPlan& water,bool includeApproaches)
{
    if (!includeApproaches && seat.sockets.empty() && seat.uneven.empty()) return false;
    const int radius=StartPlot::DiskSquared(water.startArea);
    for (const auto& home:water.settlement.slots) {
        const auto inside=[&](Point p) {
            const auto d=p-home.target;
            return d.x*d.x+d.y*d.y<=radius;
        };
        if (std::ranges::any_of(seat.sockets,inside) || std::ranges::any_of(seat.uneven,inside)) return true;
        if (includeApproaches) for (const auto& part:seat.approaches.Parts())
            if (std::ranges::any_of(part.footprint,inside)) return true;
    }
    return false;
}

// A level road may share a buildable disk. Two individually clear
// interfaces can still raise the entire intervening strip across that
// disk. Keep one station in each connected reach on the home plane.
// A station bounds this projection only, not a physical landing or
// a junction for subsequent support design.
std::set<int> SharedLand(const PathCurve& path,const PathIntervals& plan,
    const TerrainPlan& terrain,const CliffRules& rules,int first,int last)
{
    auto limits=plan.Anchors();
    const auto line=path.Guide();
    const int radius=StartPlot::DiskSquared(terrain.water.startArea);
    for (const auto& home:terrain.water.settlement.slots) {
        const auto at=home.target;
        if (!terrain.levels.Contains(at)) continue;
        const PathRun flat{PathRun::Land,terrain.levels.Level(at)};
        int closest=-1,best=0;
        for (int i=first;i<=last;++i) {
            const auto p=line[i];
            const auto d=p-at;
            const int distance=d.x*d.x+d.y*d.y;
            const auto touches=[&](Point step) {
                for (auto offset:rules.CrossSection(path.Profile().family,step)) {
                    const auto q=d+offset;
                    if (q.x*q.x+q.y*q.y<=radius) return true;
                }
                return false;
            };
            const int reach=path.Profile().lanes/2;
            const int dx=std::max(0,std::abs(d.x)-reach),dy=std::max(0,std::abs(d.y)-reach);
            if (dx*dx+dy*dy<=radius && plan.At(i)==flat && (distance<=radius ||
                (i<last && touches(line[i+1]-p)) || (i>first && touches(p-line[i-1])))) {
                if (closest<0 || distance<best) { closest=i; best=distance; }
            } else if (closest>=0) {
                limits.insert(closest);
                closest=-1;
            }
        }
        if (closest>=0) limits.insert(closest);
    }
    return limits;
}

// A declaration borrows only the footprint of a fixed interface.
FixedSpace Declaration(const PathCurve& path,const Change& change,CurveCut seat,const CliffRules& rules,bool wet)
{
    const auto line=path.Guide();
    const auto [before,after,goal]=change;
    if (before.level!=after.level) {
        const auto face=UpperFace(line,change,seat);
        return ReturnGradeSpace(rules,face.high,face.outward,std::min(before.level,after.level),path.Profile());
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
        return BridgeSpan::HeadSpace(rules,face,before.level-4,path.Profile().family==BoundaryFamily::Highway,wet);
    } else {
        std::vector<Point> row;
        VisitCrossSection(line[landing],step,3,[&](Point p){row.push_back(p);});
        space.landings.Add(before.level,std::move(row));
        VisitCrossSection(bank,step,3,[&](Point p){space.Occupy(p);});
    }
    return space;
}

std::vector<Change> Changes(const PathCurve& path,const PathIntervals& plan,CurveCut window,const CliffRules& rules)
{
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
            if (std::abs(next.level-part.level)<4)
                throw std::runtime_error("unaligned road level change");
            // A sampled crossing can lie on a diagonal. At this point we
            // need only the run, identical for all four rotations. The
            // projected seat below supplies the actual downhill direction.
            const int side=d==Direction.end() ? 0 : int(d-Direction.begin());
            const auto& grade=rules.PathRamp(path.Profile().family,side);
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

// Near an elevated reach, raising a crossing or carrying a grade
// around a bend transfers the descent to the other arms. Measure the
// first landing interval on those arms before it can be cut in two by
// a start plot. The deck and the grade on the incoming arm can still
// slide together. No route or ordinary cliff piece is reserved here.
bool PlotNeedsLevelRoad(const PathCurve& path,const PathIntervals& plan,int station,int level,
    const WaterPlan& water,const CliffRules& rules)
{
    if (water.settlement.slots.empty()) return false;
    const auto line=path.Guide();
    const auto& profile=path.Profile();
    for (int sign:{-1,1}) {
        const auto step=station+sign;
        if (step<0 || step>=plan.Size()) continue;
        const auto unit=line[step]-line[station];
        const auto side=std::ranges::find(Direction,unit);
        if (side==Direction.end()) continue;
        const int direction=int(side-Direction.begin());
        const auto& grade=rules.PathRamp(profile.family,direction);
        const int run=grade.LandingDistance()+CliffPortApproach;
        for (int d=1;d<=run;++d) {
            const int i=station+sign*d;
            if (i<0 || i>=plan.Size() || line[i]-line[i-sign]!=unit) break;
            if (plan.At(i)!=PathRun{PathRun::Land,level}) break;
            if (InvadesPlot(ReturnGradeSpace(rules,line[i],direction,level,profile),water)) return true;
        }
    }
    return false;
}

void ProjectPathStations(const PathCurve& path,PathIntervals& plan,const TerrainPlan& terrain,
    const CliffRules& rules,FixedSpace& occupied,std::uint32_t seed)
{
    const auto& map=terrain.levels;
    const auto surface=[&](Point p){return ReadBoundaryCell(map,terrain.wet,p);};
    const auto line=path.Guide();
    if (path.Closed() || line.size()<2) return;
    int first=0,last=int(line.size())-1;
    while (first<last && !map.Contains(line[first])) ++first;
    while (last>first && !map.Contains(line[last])) --last;
    if (last<=first) return;
    // A turn owns the swept strip between its two native seam rows.
    // It can coincide with a flat landing, but its inner lane may not
    // run back over a fixed frame on either incident leg. Use the same
    // cross-sections and corner sweep as final path clearance.
    std::set<Point> turns;
    for (int i=first+1;i<last;++i) {
        const auto p=line[i],u=line[i-1]-p,v=line[i+1]-p;
        if (u+v==Point{}) continue;
        const auto land=plan.At(i);
        const auto flat=plan.Range(i);
        const bool approach=(flat.first>0 && plan.At(flat.first-1).level>land.level) ||
            (flat.last+1<plan.Size() && plan.At(flat.last+1).level>land.level);
        if (approach && land.form==PathRun::Land &&
            PlotNeedsLevelRoad(path,plan,i,land.level,terrain.water,rules))
            plan.Anchor({i,i},land);
        const auto reach=[&](Point from,Point to) {
            return rules.TurnReach(path.Profile().family,from,to);
        };
        const int incoming=reach(u,v),outgoing=reach(v,u);
        const int start=std::max(first,i-incoming),finish=std::min(last,i+outgoing);
        const auto claim=[&](Point q){if (map.Contains(q)) turns.insert(q);};
        if (start<i && finish>i) {
            path.VisitFootprint(rules,claim,line.subspan(start,finish-start+1));
        } else {
            // The catalogue can allow a bend with a zero-length arm.
            // Only the transverse rows at the vertex are then compulsory.
            for (auto step : {Point{}-u,v})
                for (auto q : rules.CrossSection(path.Profile().family,step)) claim(p+q);
        }
    }
    // Project both native faces and their flat apron before choosing
    // road stations. A retained endpoint bounded by a ramp wing needs
    // room to turn as well as room for the incident edge. The envelope
    // affects only placement preference, never the actual shoreline.
    const auto endpoints=terrain.water.RetainedEndpoints(map);
    const auto seams=terrain.water.BoundarySeams();
    std::set<Point> contacts;
    const int reach=ProfileFor(BoundaryFamily::Shore).curve.cornerRoom;
    for (auto p : endpoints) for (int y=-reach;y<=reach;++y)
        for (int x=-reach;x<=reach;++x)
            if (map.Contains(p+Point{x,y})) contacts.insert(p+Point{x,y});
    const auto allowed=[&](int p,int q) {
        const auto d=line[q]-line[p];
        const int open=(p==first)+(q==last);
        if ((open==1 || q-p<=BridgeSpan::MaximumHighLength || path.Profile().family==BoundaryFamily::Highway) && std::max(std::abs(d.x),std::abs(d.y))==q-p &&
            !path.CarriesDeck(line.subspan(p,q-p+1))) return true;
        return !BridgeSpan::OverWater(terrain,line,{p,q});
    };
    for (int k : {0,1}) {
        const int i=k ? last : first;
        const auto run=plan.At(i);
        if (run.form==PathRun::HighBridge && path.Profile().family==BoundaryFamily::Trail)
            plan.Set({i,i},{PathRun::Land,run.level});
    }
    // A high crossing ending at a lower fixed landing would have
    // to descend inside the water. Keep the grade on the high bank
    // and let the ordinary bridge start at its foot.
    const auto surveyed=plan;
    for (const auto& [a,run] : surveyed.Starts()) if (run.form==PathRun::HighBridge) {
        const auto cut=surveyed.Range(a);
        if (cut.first<=first || cut.last>=last || terrain.water.ChangesIsland(line,cut.first,cut.last) ||
            path.CarriesDeck(line.subspan(a,cut.last-a+1))) continue;
        const PathRun low{PathRun::Land,run.level-4};
        for (auto [at,sign] : {std::pair{cut.first,-1},std::pair{cut.last,1}}) {
            const auto stop=surveyed.NextLand(at,sign);
            if (!stop || surveyed.At(*stop)!=low || surveyed.At(at+sign)!=low) continue;
            const auto step=line[at+sign]-line[at];
            const auto side=std::ranges::find(Direction,step);
            if (side==Direction.end() ||
                std::abs(*stop-at)>rules.PathRamp(path.Profile().family,int(side-Direction.begin())).LandingDistance()) continue;
            const auto guide=line.subspan(cut.first,cut.last-cut.first+1);
            if (std::ranges::none_of(guide,[&](Point p){return surface(p).waterOwner;})) continue;
            if (cut.last-cut.first+3>BridgeSpan::GroundRows(path.Profile().family==BoundaryFamily::Highway)) continue;
            plan.Set(cut,{PathRun::LowBridge,low.level});
            break;
        }
    }
    const auto adjacent=[&](int at,int sign,PathRun run) {
        // An open interval can have just one visible station before
        // projecting its head. Only its in-map reach has a facing side.
        const auto side=surface(line[std::clamp(at+sign,first,last)]);
        return side.level==run.level-4 ? side.waterOwner : 0;
    };
    std::map<int,int> projected;
    const auto limits=SharedLand(path,plan,terrain,rules,first,last);
    std::vector<int> ends{first};
    for (int i : limits) if (i>first && i<last) ends.push_back(i);
    ends.push_back(last);
    PathIntervals result(plan.Size());
    for (std::size_t k=1; k<ends.size(); ++k) {
        const int a=ends[k-1],b=ends[k],length=b-a;
        auto steps=Changes(path,plan,{a,b},rules);
        auto state=plan.At(a);
        // Determine whether the ordered transitions have physical
        // support before projecting their targets. Clearances already
        // held by perpendicular roads belong to this same domain.
        const auto faceOwner=[&](const Change& step,CurveCut cut) {
            const bool entry=step.after.form==PathRun::HighBridge;
            const int at=step.Contact(step.seat);
            const int sign=entry ? 1 : -1;
            const auto run=entry ? step.after : step.before;
            const int owner=adjacent(at,sign,run);
            return owner ? owner : adjacent(a+step.Contact(cut),sign,run);
        };
        const auto declare=[&](const Change& step,CurveCut cut) {
            return Declaration(path,step,{a+cut.first,a+cut.last},rules,step.Head() && faceOwner(step,cut));
        };
        // Bank declarations alone say nothing about an obstacle partway
        // across the deck. Project the whole cross section onto the same
        // station axis, including a deck open at either map boundary.
        std::vector<int> blocked;
        if (std::ranges::any_of(steps,[](const Change& c) {
            return c.before.form==PathRun::LowBridge || c.after.form==PathRun::LowBridge;
        })) {
            for (int i=a; i<=b; ++i) {
                FixedSpace row;
                const auto step=i==b ? line[i]-line[i-1] : line[i+1]-line[i];
                VisitCrossSection(line[i],step,2*MapGenWoodBridges::RoadHalfWidth+1,[&](Point p) {
                    if (map.Contains(p)) row.OccupyOverlay(p);
                });
                if (occupied.PlacementConflict(map,row)) blocked.push_back(i-a);
            }
        }
        const auto clearDeck=[&](int begin,int end) {
            const auto firstBlock=std::ranges::lower_bound(blocked,begin);
            return firstBlock==blocked.end() || *firstBlock>end;
        };
        const auto straight=[&](int i,int j) { return path.StraightAxis(a+i,a+j); };
        const auto fits=[&](const Change& step,CurveCut cut) {
            if (!straight(cut.first,cut.last)) return false;
            for (int side : {0,1}) {
                if ((side ? step.after : step.before).form!=PathRun::Land) continue;
                const int i=a+(side ? cut.last : cut.first);
                if (!path.Ends()[side].AcceptsContact(line[i],line[i]-line[i+(side ? -1 : 1)])) return false;
            }
            const auto item=declare(step,cut);
            for (auto p : item.body) if (!item.overlays.contains(p) && turns.contains(p)) return false;
            if (InvadesPlot(item,terrain.water) || occupied.PlacementConflict(map,item)) return false;
            if (step.before.form==PathRun::HighBridge && &step==&steps.front() &&
                !allowed(a,a+step.Contact(cut))) return false;
            if (step.after.form==PathRun::HighBridge && &step==&steps.back() &&
                !allowed(a+step.Contact(cut),b)) return false;
            // The landing is the last unbroken row of the road. Every
            // lane that crosses a two-sided boundary needs both incident
            // faces under the deck. At a clipped end the centre line
            // alone can overstate the space available to an outer lane.
            if (step.before.form==PathRun::LowBridge || step.after.form==PathRun::LowBridge) {
                const bool enter=step.after.form==PathRun::LowBridge;
                if (!enter && &step==&steps.front() && !clearDeck(0,cut.first)) return false;
                if (enter && &step==&steps.back() && !clearDeck(cut.last,length)) return false;
                const int landing=a+(enter ? cut.first : cut.last);
                const auto stepIn=line[landing+(enter ? 1 : -1)]-line[landing];
                if (!BridgeSpan::LowBankFits(map,line[landing],stepIn)) return false;
            }
            return true;
        };
        // Two elevated heads on a single low interval synthesize a
        // down/up pair. Keep that pair only if both grades can seat
        // their wings on dry ground in station order. Otherwise carry
        // the common landing through the turn, keeping both heads.
        // True changes on land and anchored stations are independent.
        for (std::size_t j=1;j+2<steps.size();) {
            const auto& left=steps[j-1];
            const auto& right=steps[j+2];
            const auto& down=steps[j];
            const auto& up=steps[j+1];
            if (left.before.form!=PathRun::HighBridge || right.after.form!=PathRun::HighBridge ||
                down.before!=up.after || down.before.level<=down.after.level ||
                down.after.form!=PathRun::Land || down.Station(down.seat)!=left.seat.last ||
                up.Station(up.seat)!=right.seat.first+1) {++j;continue;}
            int from=left.seat.last-a;
            const int end=right.seat.first-a;
            const auto dry=[&](const Change& change) {
                for (;from+change.Width()<=end;++from) {
                    const CurveCut cut{from,from+change.Width()};
                    if (!fits(change,cut)) continue;
                    const auto grade=declare(change,cut);
                    if (std::ranges::any_of(grade.sockets,[&](Point p) {
                        return !map.Contains(p) || surface(p).waterOwner;
                    })) continue;
                    from=cut.last;
                    return true;
                }
                return false;
            };
            if (dry(down) && dry(up)) ++j;
            else steps.erase(steps.begin()+j,steps.begin()+j+2);
        }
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
            return !path.Ends()[side].fixed && !limits.contains(side ? b : a)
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
            // A freely sliding opposite contact yields to the one
            // already next to an anchored station, in either direction.
            const auto target=step.Contact(step.seat);
            int distance=plan.Size();
            if (limits.contains(a) || (a==first && path.Ends()[0].fixed))
                distance=std::min(distance,std::max(0,target-a));
            if (limits.contains(b) || (b==last && path.Ends()[1].fixed))
                distance=std::min(distance,std::max(0,b-target));
            return std::pair{!step.Head(),distance};
        });
        // The interval between two heads must accommodate the
        // boundary implied by their two exposed sides. There is no
        // separate setback when the two sides already coincide.
        // Station order separates collinear interfaces. Across a bend
        // the two outside wings can instead touch on the inside corner.
        // Test the actual contact declarations in the same ordered
        // projection, before either side becomes an immutable placement.
        std::map<std::pair<std::size_t,int>,FixedSpace> cache;
        const auto claim=[&](std::size_t i,CurveCut cut) -> const FixedSpace& {
            auto [it,added]=cache.try_emplace({i,cut.first});
            if (added) it->second=declare(steps[i],cut);
            return it->second;
        };
        // The two ends of a separating bridge share one sea opening.
        // Measure it on the proposed stations, not only on the uncut
        // shoreline. Longer intervals acquire their gap with the relay.
        std::vector<bool> separate(steps.size());
        if (terrain.water.independentCoasts && path.Profile().family==BoundaryFamily::Highway)
            for (std::size_t i=0;i+1<steps.size();++i) if (steps[i].after.form==PathRun::HighBridge)
                separate[i]=terrain.water.ChangesIsland(line,steps[i].Contact(steps[i].seat),
                    steps[i+1].Contact(steps[i+1].seat));
        const auto compatible=[&](std::size_t i,CurveCut x,std::size_t j,CurveCut y) {
            if (j!=i+1) return true;
            if (!straight(x.first,y.last) && claim(i,x).PlacementConflict(map,claim(j,y))) return false;
            if (steps[i].after.form==PathRun::LowBridge) {
                if (y.first-x.last+3>BridgeSpan::GroundRows(path.Profile().family==BoundaryFamily::Highway)) return false;
                return clearDeck(x.last,y.first);
            }
            if (steps[i].after.form!=PathRun::HighBridge) return true;
            const int p=a+steps[i].Contact(x),q=a+steps[j].Contact(y);
            if (!allowed(p,q)) return false;
            if (path.Profile().family==BoundaryFamily::Trail && q-p+1>BridgeSpan::MaximumWoodRows) return false;
            const auto step=line[p+1]-line[p];
            if (line[q]-line[p]!=Point{step.x*(q-p),step.y*(q-p)}) return true;
            if (separate[i] && q-p<=BridgeSpan::MaximumHighLength) {
                const auto [lo,hi]=std::minmax(line[p],line[q]);
                if (!BridgeSpan{lo,hi,steps[i].after.level,true,true}.SeaGap(map,surface)) return false;
            }
            const int datum=steps[i].after.level-4;
            const auto left=faceOwner(steps[i],x),right=faceOwner(steps[j],y);
            if (left==right) return true;
            const int side=int(std::ranges::find(Direction,step)-Direction.begin());
            return q-p>=BridgeSpan::RequiredSpan(rules,{line[p],side},{line[q],side^2},datum,
                path.Profile().family==BoundaryFamily::Highway,{left,right});
        };
        // Both banks can sit under a surface deck. Request only
        // the part of their real width not already covered by the
        // two head rows and the shared station of the two changes.
        std::vector<CurveGap> gaps;
        for (std::size_t i=1; i<steps.size(); ++i) {
            auto& gap=gaps.emplace_back();
            const auto& prior=steps[i-1];
            const auto& next=steps[i];
            // When the grade and the abutment share their only flat
            // row, every hut site on it can sever the dry bank. Ask the
            // ordered projection for one more row on the upper landing.
            // It grants only space supported by a complete placement.
            if (next.before.form==PathRun::Land &&
                ((next.after.form==PathRun::HighBridge && prior.before.level<prior.after.level) ||
                 (prior.before.form==PathRun::HighBridge && next.after.level<next.before.level)))
                gap.requested=1;
            if (steps[i].before.form==PathRun::LowBridge) {
                const int width=ProfileFor(BoundaryFamily::Shore).ContactWidth();
                const int rows=steps[i-1].Width()+steps[i].Width()-1;
                gap.requested=std::max(0,2*width-rows);
            }
        }
        // Project the same socket-room preference here, before the
        // chosen stations become the immutable plan. The later binding
        // checks their positions but never reseats a planned grade.
        const auto touches=[&](std::size_t j,CurveCut cut) -> CurveSeatCost {
            // Moving a contact past the far end of its source reach
            // also disturbs the neighbouring interval. Count that
            // alongside the turn preference, never as a hard limit.
            const auto& change=steps[j];
            const bool displaced=(change.after.form!=PathRun::Land &&
                a+cut.first+1>plan.Range(change.Station(change.seat)).last)
                || (change.before.form!=PathRun::Land &&
                a+cut.last-1<plan.Range(change.Station(change.seat)-1).first);
            for (int side : {0,1}) {
                if (side ? j+1!=steps.size() || b!=last : j || a!=first) continue;
                if ((side ? steps[j].after : steps[j].before).form!=PathRun::Land) continue;
                const int i=a+(side ? cut.last : cut.first);
                if (path.Ends()[side].CrowdsTurn(line[i],line[i]-line[i+(side ? -1 : 1)],rules)) return {1,displaced};
            }
            const auto& space=claim(j,cut);
            const bool overruns=!seams.empty() && change.before.level!=change.after.level &&
                OverrunsReturn(seams,UpperFace(line.subspan(a),change,cut),std::min(change.before.level,change.after.level));
            const bool closes=change.before.level!=change.after.level && SpansLowReturn(space,
                UpperFace(line.subspan(a),change,cut),std::min(change.before.level,change.after.level),map,surface);
            return {overruns || closes || space.CrowdsContacts(contacts) || ClipsShoulder(space,map),
                displaced || occupied.MeetsOtherApproach(map,space)
                || PinchesShelf(space,map,surface)};
        };
        if (!TrySeparateCurveIntervals(cuts,length+1,[&](std::size_t j,CurveCut cut){return fits(steps[j],cut);},
            priority,gaps,compatible,touches))
            throw std::runtime_error("no ordered placement along road");
        for (std::size_t j=0; j<steps.size(); ++j) occupied.Add(declare(steps[j],cuts[j]));
        int begin=a;
        for (std::size_t j=0; j<cuts.size(); ++j) {
            const auto& step=steps[j];
            const int station=a+step.Station(cuts[j]);
            if (step.Head()) projected.emplace(a+step.Contact(cuts[j]),faceOwner(step,cuts[j]));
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
        if (!allowed(cut.first,cut.last)) throw std::logic_error("projected deck crosses a water contact");
        if (!DivideHighReach(path,rules,cut,result,terrain,surface,occupied,cut.first==first,cut.last==last)) {
            const auto p=line[cut.first];
            throw std::runtime_error("no complete elevated span at ("+std::to_string(p.x)+","+
                std::to_string(p.y)+") section "+std::to_string(path.Id()));
        }
    }
    // Assign optional piers to completed internal spans, including the
    // subspans between two new relays. Open legs already have their pitch.
    if (path.Profile().family==BoundaryFamily::Highway) for (const auto& [start,run] : result.Starts()) {
        if (run.form!=PathRun::HighBridge) continue;
        const auto [a,b]=result.Range(start);
        if (a<=first || b>=last || b-a<BridgeSpan::MinimumPierLength) continue;
        const auto [lo,hi]=std::minmax(line[a],line[b]);
        BridgeSpan span{lo,hi,run.level,true,true};
        if (span.Length()!=b-a || !span.PlanPiers(map,surface,path,rules,&occupied,seed)) continue;
        // A support is optional. It must not occupy the only interval
        // that can separate the two arms of an inter-island highway.
        if (terrain.water.independentCoasts && !span.piers.empty() && !span.SeaGap(map,surface)) continue;
        for (int row : span.piers) {
            result.AddPier(line[a]==lo ? a+row : b-row);
            const auto support=span.Pier(rules,row);
            for (const auto& frame : support.frames) occupied.Occupy(support.origin+frame.offset);
        }
    }
    for (auto [a,run] : result.Starts()) if (run.form==PathRun::LowBridge) {
        const auto range=result.Range(a);
        int owner=0,gap=int(line.size());
        for (int i=first; i<=last && gap; ++i) {
            const int d=std::max({0,range.first-i,i-range.last});
            if (d>=gap || plan.At(i)!=run) continue;
            const auto side=surface(line[i]);
            if (!side.waterOwner || side.level!=run.level) continue;
            gap=d;
            owner=side.waterOwner;
        }
        result.BindChannel(a,owner);
    }
    for (auto [a,run] : result.Starts()) if (run.form==PathRun::HighBridge) {
        const auto range=result.Range(a);
        const int lo=std::max(first,range.first),hi=std::min(last,range.last);
        for (auto [at,sign] : {std::pair{lo,1},std::pair{hi,-1}}) {
            if (at==first || at==last) continue;
            const auto source=projected.find(at);
            result.BindChannel(at,source==projected.end() ? adjacent(at,sign,run) : source->second);
        }
    }
    plan=std::move(result);
}
// Reconstruct complete claims from the final runs. This also includes
// the middle rows of a deck, which neither end can declare on its own.
// Nothing is seated in the map until the subsequent structure phase.
RampPlacement RoadGrade(const PathCurve& path,int station,const CliffRules& rules)
{
    const auto steps=Changes(path,path.Intervals(),{station-1,station},rules);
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
    FixtureLayout snapshot(domain.Bounds()),heads(domain.Bounds());
    FixedSpace required;
    for (const auto& [key,node] : domain.fixtures.Items()) if (key.kind==FixtureId::PathNode) {
        if (const auto conflict=required.PlacementConflict(domain,node))
            throw std::runtime_error("road terminal "+std::to_string(key.source)+" "+conflict.Describe());
        required.Add(node);
    }
    if (!directory.empty()) domain.fixtures.Save(directory/"network-nodes.tsv");
    std::size_t id=0;
    const auto add=[&](const char* kind,std::size_t section,int a,int b,int from,int to,
        FixedSpace piece,const BridgeSpan* bridge=nullptr) {
        const auto conflict=required.PlacementConflict(domain,piece);
        const auto type=bridge ? FixtureId::Bridge : from==to ? FixtureId::Crossing : FixtureId::Ramp;
        if (conflict) {
            if (out.is_open()) {
                snapshot.Save(directory/"network-before-conflict.tsv");
                FixtureLayout rejected(domain.Bounds());
                rejected.Set({type,section,id},std::move(piece));
                rejected.Save(directory/"network-rejected.tsv");
            }
            throw std::runtime_error("road "+std::to_string(section)+" "+kind+" "+
                std::to_string(a)+".."+std::to_string(b)+" "+conflict.Describe());
        }
        piece.Clip(domain.Bounds());
        required.Add(piece);
        if (!out.is_open()) return;
        out<<id<<'\t'<<kind<<'\t'<<section<<'\t'<<a<<'\t'<<b<<'\t'<<from<<'\t'<<to<<'\t'
            <<piece.body.size()<<'\t'<<piece.approaches.size()<<'\t'<<(bridge ? bridge->exitSide : -1)<<'\t';
        if (bridge) for (int row : bridge->piers) out<<row<<' ';
        out<<'\n';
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
                if (span.elevated && span.exitSide<0) {
                    const auto axis=span.At(1)-span.first;
                    const auto side=int(std::ranges::find(Direction,axis)-Direction.begin());
                    if (span.Length()<BridgeSpan::RequiredSpan(rules,{span.first,side},{span.last,side^2},
                        span.Floor(),span.paved,{plan.Channel(i),plan.Channel(j)}))
                        throw std::runtime_error("intervening shore cannot fit between declared heads");
                }
                if (span.elevated) heads.Set({FixtureId::Bridge,path.Id(),id},span.Declaration(rules,domain,surface));
                add(span.elevated ? "high" : "low",path.Id(),std::min(i,j),std::max(i,j),run.level,run.level,
                    span.Space(rules,domain,surface),&span);
            } else if (prev.form==PathRun::Land && prev.level!=run.level) {
                const auto grade=Changes(path,plan,{a-1,a},rules);
                if (grade.size()!=1) throw std::logic_error("road grade crosses multiple tiers");
                const auto& step=grade.front();
                if (step.seat.first<0 || step.seat.last>=plan.Size()) throw std::logic_error("grade outside road");
                add("ramp",path.Id(),step.seat.first,step.seat.last,prev.level,run.level,
                    Declaration(path,step,step.seat,rules,false));
            }
        }
    }
    // A dry relay between two spans occupies the deck plane as well.
    // It may carry a junction on land but cannot pass through another deck.
    for (const auto& path : sections_) if (path.AllowsSupport()) {
        const auto& plan=path.Intervals();
        for (const auto& [first,run] : plan.Starts()) if (first && run.form==PathRun::Land &&
            plan.At(first-1).form==PathRun::HighBridge) {
            const int last=plan.Range(first).last;
            if (last+1>=plan.Size() || plan.At(last+1).form!=PathRun::HighBridge) continue;
            for (int i=first;i<=last;++i) {
                const auto p=path.Guide()[i];
                if (required.overhead.Meets(p,run.level))
                    throw std::runtime_error("intersecting decks at relay ("+std::to_string(p.x)+","+std::to_string(p.y)+")");
            }
        }
    }
    if (out.is_open()) {
        snapshot.Save(directory/"network-claims.tsv");
        heads.Save(directory/"network-heads.tsv");
    }
}

}
