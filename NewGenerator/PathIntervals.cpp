#include "GroundBridge.h"
#include "TerrainRules/AccessGroups.h"
#include "TerrainRules/BoundaryWindows.h"

#include <algorithm>
#include <fstream>
#include <stdexcept>

namespace NewGenerator
{
PathIntervals::PathIntervals(int size,PathRun initial) : size_(size)
{
    if (size<0) throw std::invalid_argument("negative path length");
    if (size) starts_.emplace(0,initial);
}

PathRun PathIntervals::At(int station) const
{
    if (station<0 || station>=size_) throw std::out_of_range("missing path station");
    return std::prev(starts_.upper_bound(station))->second;
}

void PathIntervals::Set(CurveCut cut,PathRun run)
{
    if (cut.first<0 || cut.last<cut.first || cut.last>=size_)
        throw std::out_of_range("invalid path interval");
    for (auto it=anchors_.lower_bound(cut.first); it!=anchors_.end() && *it<=cut.last; ++it)
        if (At(*it)!=run) throw std::logic_error("path change crosses an anchored contact");
    for (auto it=piers_.lower_bound(cut.first); it!=piers_.end() && *it<=cut.last;)
        if (At(*it)!=run) it=piers_.erase(it);
        else ++it;
    // Preserve the two exterior pieces and coalesce identical neighbours.
    const int past=cut.last+1;
    const auto next=past<size_ ? At(past) : run;
    const bool start=!cut.first || At(cut.first-1)!=run;
    starts_.erase(starts_.lower_bound(cut.first),starts_.upper_bound(past));
    if (start) starts_.emplace(cut.first,run);
    if (next!=run) starts_.emplace(past,next);
}


CurveCut PathIntervals::Range(int station) const
{
    if (station<0 || station>=size_) throw std::out_of_range("missing path station");
    const auto next=starts_.upper_bound(station);
    return {std::prev(next)->first,(next==starts_.end() ? size_ : next->first)-1};
}

void PathIntervals::Anchor(CurveCut cut,PathRun run)
{
    Set(cut,run);
    for (int i=cut.first; i<=cut.last; ++i) anchors_.insert(i);
}

std::optional<int> PathIntervals::NextLand(int from,int direction) const
{
    if (direction>0) {
        for (auto it=anchors_.upper_bound(from); it!=anchors_.end(); ++it)
            if (At(*it).form==PathRun::Land) return *it;
    } else {
        auto it=anchors_.lower_bound(from);
        while (it!=anchors_.begin()) if (At(*--it).form==PathRun::Land) return *it;
    }
    return {};
}

bool PathIntervals::AllowsDeck(int first,int last) const
{
    auto stop=NextLand(first-1,1);
    return !stop || *stop>last;
}

PathIntervals PathIntervals::Slice(CurveCut cut) const
{
    if (cut.first<0 || cut.last<cut.first || cut.last>=size_)
        throw std::out_of_range("invalid path slice");
    PathIntervals result(cut.last-cut.first+1,At(cut.first));
    for (auto it=starts_.upper_bound(cut.first); it!=starts_.end() && it->first<=cut.last; ++it)
        result.starts_.emplace(it->first-cut.first,it->second);
    for (auto it=anchors_.lower_bound(cut.first); it!=anchors_.end() && *it<=cut.last; ++it)
        result.anchors_.insert(*it-cut.first);
    for (const auto& [i,owner] : channels_) if (i>=cut.first && i<=cut.last)
        result.BindChannel(i-cut.first,owner);
    if (At(cut.first).form==PathRun::LowBridge && !result.channels_.contains(0))
        if (auto it=channels_.find(Range(cut.first).first); it!=channels_.end()) result.BindChannel(0,it->second);
    for (int i : piers_) if (i>=cut.first && i<=cut.last)
        result.piers_.insert(i-cut.first);
    return result;
}

namespace
{
// An interval ends at the next material or level change on this
// guide. A change between two land levels requests a grade.
PathIntervals TraceIntervals(const PathCurve& path,std::span<const PathIntersection> hits,
    BoundarySurfaceCell start,std::uint32_t seed)
{
    const int size=int(path.Guide().size());
    const auto road=[](BoundarySurfaceCell p) -> PathRun {
        return {p.waterOwner ? PathRun::LowBridge : PathRun::Land,p.level};
    };
    PathIntervals result(size,road(start));
    for (const auto& hit : hits)
        if (hit.station<path.Guide().size())
            result.Set({int(hit.station),size-1},road({hit.toLevel,hit.toOwner}));

    // A water reach can have just one existing high bank. It is
    // still an upper crossing, with its other end free to move.
    const auto initial=result;
    for (auto [first,run] : initial.Starts()) {
        if (run.form!=PathRun::LowBridge) continue;
        const auto cut=initial.Range(first);
        const auto bank=[&](int i,int end) {
            if (i<0 || i>=size) return path.PrefersHighExit(end);
            const auto other=initial.At(i);
            return other.form==PathRun::Land && other.level==run.level+4;
        };
        if (bank(first-1,0) || bank(cut.last+1,1))
            result.Set(cut,{PathRun::HighBridge,run.level+4});
    }
    // Use the existing directed bank pairing for a continuous
    // viaduct over a valley, including its interior shore contacts.
    for (auto pending=hits; !pending.empty(); pending=pending.subspan(1)) {
        const auto interval=BankInterval(pending);
        if (interval.empty() || interval.front().fromLevel<=interval.front().toLevel) continue;
        const auto& a=interval.front();
        const auto& b=interval.back();
        if (!a.station || b.station>=path.Guide().size()) continue;
        const int length=int(b.station-a.station)+1;
        const auto shift=b.to-a.from;
        if (length<BridgeSpan::MinimumHighLength) continue;
        if (!NeedsElevatedSpan(path,interval) &&
            (length!=std::max(std::abs(shift.x),std::abs(shift.y)) || !PreferBridge(interval,seed))) continue;
        result.Set({int(a.station)-1,int(b.station)},{PathRun::HighBridge,a.fromLevel});
        pending=pending.subspan(interval.size()-1);
    }
    return result;
}
// The common land of a junction includes its sockets. A road
// underneath a deck needs only its own continuous lower passage.
struct Axis {
    PathCurve& path;
    int at;
    CurveCut mouth;
    PathRun run;
    CurveCut reach;

    int Approach() const {
        return MapGenBridgeTiles::HighApproachDepth[path.Profile().family==BoundaryFamily::Highway];
    }
    bool CanRaise(int level,const MapDomain& map) const {
        if (run.form==PathRun::Land || !path.AllowsSupport() || (path.LevelOnly() && path.Level()!=level))
            return false;
        // A short arm can end on the boundary or join a bank at
        // the selected level without a second, opposing wall.
        const int depth=Approach()+BridgeSpan::HeadDepth-1;
        const auto& plan=path.Intervals();
        const auto room=[&](int sign,int bank,int socket) {
            if ((bank-socket)*sign>=depth) return true;
            const int next=bank+sign;
            if (next>=0 && next<plan.Size()) return plan.At(next)==PathRun{PathRun::Land,level};
            const auto& tip=path.Ends()[sign>0];
            return !tip.fixed && !map.Contains(tip.terminal+GridStep(tip.socket.facing));
        };
        return room(-1,reach.first,mouth.first) && room(1,reach.last,mouth.last);
    }
    // A lifted crossing has to leave a physical seat between each
    // deck edge and the terminal. Only a paved deck can be open.
    bool Through(int half,const MapDomain& map,const CliffRules& rules,const PathSurface& surface) const {
        const auto line=path.Guide();
        const bool paved=path.Profile().family==BoundaryFamily::Highway;
        for (int sign : {-1,1}) {
            const auto& tip=path.Ends()[sign>0];
            if (paved && !tip.fixed && !map.Contains(tip.terminal+GridStep(tip.socket.facing))) continue;
            bool fits=false;
            for (int i=at+sign*(half+BridgeSpan::HeadDepth);
                 i+sign>=0 && i+sign<int(line.size()); i+=sign) {
                const auto step=line[i-sign]-line[i];
                if (line[i]-line[i+sign]!=step || !map.Contains(line[i])) break;
                const auto axis=std::ranges::find(Direction,step);
                if (axis==Direction.end()) break;
                RimEdge face{line[i],int(axis-Direction.begin())};
                const auto space=BridgeSpan::HeadSpace(rules,face,run.level-4,paved,surface);
                if (space.HasSocketRoom(map) &&
                    std::ranges::all_of(space.body,[&](Point p){return map.Contains(p);})) {
                    fits=true;
                    break;
                }
            }
            if (!fits) return false;
        }
        return true;
    }
    CurveCut Ground(int level) const {
        auto cut=mouth;
        if (run.form!=PathRun::Land && (run.form==PathRun::HighBridge ? level==run.level : level>run.level)) {
            cut.first=std::max(0,cut.first-Approach()+1);
            cut.last=std::min(int(path.Guide().size())-1,cut.last+Approach()-1);
        }
        return cut;
    }
};

// The wall is the first bridge station beyond the common landing.
// A short reach into the same terrace or an open end is continuous
// land. Neither a sampled island outline nor its final union can
// change these positions later.
void ApproachOnRoad(const Axis& axis,PathIntervals& plan,int sign,int level,const CliffRules& rules,
    const MapDomain& map,const PathSurface& surface,FixedSpace& occupied)
{
    const auto line=axis.path.Guide();
    const int start=sign<0 ? axis.mouth.first : axis.mouth.last;
    const auto step=line[start]-line[start-sign];
    const auto side=int(std::ranges::find(Direction,step)-Direction.begin());
    const auto at=[&](int distance){return start+sign*distance;};
    const auto range=[&](int distance){return CurveCut{std::min(start,at(distance)),std::max(start,at(distance))};};
    const int terminal=sign<0 ? start : int(line.size())-1-start;
    const auto& tip=axis.path.Ends()[sign>0];
    const bool edge=!tip.fixed && !map.Contains(tip.terminal+step);
    int count=0;
    while (count<terminal && line[at(count+1)]-line[at(count)]==step) ++count;
    int bank=count+1;
    for (int i=1; i<=count; ++i) {
        const auto p=line[at(i)];
        if (map.Contains(p) && surface(p)==BoundarySurfaceCell{level,0}) { bank=i; break; }
    }
    const bool paved=axis.path.Profile().family==BoundaryFamily::Highway;
    const auto declaration=[&](int i,FixedSpace& space) {
        const RimEdge face{line[at(i)],side};
        if (!map.Contains(face.Low())) return false;
        space=BridgeSpan::HeadSpace(rules,face,level-4,paved,surface);
        return occupied.Fits(space) && occupied.AllowsApproaches(space) &&
            std::ranges::all_of(space.body,[&](Point p){return map.Contains(p);});
    };
    const int approach=axis.Approach();
    const int span=BridgeSpan::MinimumHighLength;
    int end=count;
    if (const auto next=plan.NextLand(start,sign)) end=std::min(end,sign*(*next-start)-1);
    const auto join=[&](int limit) {
        plan.Set(range(limit),{PathRun::Land,level});
        plan.Anchor({at(limit),at(limit)},{PathRun::Land,level});
    };
    if (bank<=end && bank-approach<span) { join(bank); return; }
    if (edge && end==terminal && terminal-approach<(paved ? BridgeSpan::HeadDepth : span)) {
        join(terminal);
        return;
    }
    std::array seat{CurveCut{approach,approach}};
    const auto possible=[&](std::size_t,CurveCut cut) {
        if (cut.first<approach || cut.first>=bank || cut.first>=count) return false;
        FixedSpace space;
        return declaration(cut.first,space);
    };
    if (end<approach || !TrySeparateCurveIntervals(seat,end+1,possible)) {
        if (bank<=end) { join(bank); return; }
        if (edge && end==terminal) { join(terminal); return; }
        throw std::runtime_error("no room for a junction wall at ("+std::to_string(line[start].x)+","+
            std::to_string(line[start].y)+")");
    }
    const int distance=seat.front().first;
    if (bank<=end && bank-distance<span) { join(bank); return; }
    if (edge && end==terminal && terminal-distance<(paved ? BridgeSpan::HeadDepth : span)) {
        join(terminal);
        return;
    }
    FixedSpace wall;
    declaration(distance,wall);
    occupied.Add(wall);
    plan.Set(range(distance-1),{PathRun::Land,level});
    const auto landing=at(distance-1);
    plan.Anchor({landing,landing},{PathRun::Land,level});
    plan.Set({at(distance),at(distance)},{PathRun::HighBridge,level});
}

Axis AtCrossing(PathCurve& path,Point p,const std::set<Point>& footprint)
{
    const auto line=path.Guide();
    const int at=int(std::ranges::find(line,p)-line.begin());
    if (at==int(line.size())) throw std::logic_error("crossing lost its original station");
    CurveCut cut{at,at};
    while (cut.first && footprint.contains(line[cut.first-1])) --cut.first;
    while (cut.last+1<int(line.size()) && footprint.contains(line[cut.last+1])) ++cut.last;
    return {path,at,cut,path.Intervals().At(at),path.Intervals().Range(at)};
}
}

void PathGraph::PlanIntervals(const TerrainPlan& terrain,const CliffRules& rules,
    const std::filesystem::path& directory,std::uint32_t seed)
{
    const auto& domain=terrain.levels;
    const auto surface=[&](Point p){return ReadBoundaryCell(domain,terrain.wet,p);};
    const auto hits=Intersections(sections_,domain,surface,terrain.Boundaries());
    std::span<const PathIntersection> remaining=hits;
    for (auto& line : sections_) {
        const auto end=std::ranges::find_if(remaining,[&](const auto& hit){return hit.section!=line.Id();});
        const auto part=remaining.first(end-remaining.begin());
        remaining=remaining.subspan(part.size());
        const auto guide=line.Guide();
        const auto start=std::ranges::find_if(guide,[&](Point p){return domain.Contains(p);});
        if (start==guide.end()) throw std::logic_error("route misses the map");
        line.intervals_=TraceIntervals(line,part,surface(*start),seed);
    }
    if (!directory.empty()) SaveIntervals(directory/"initial-intervals.tsv");
    std::ofstream log;
    if (!directory.empty()) {
        log.open(directory/"interval-junctions.tsv");
        log<<"first\tsecond\tx\ty\tfirst-at\tsecond-at\tupper\tlevel\tfirst-level\tsecond-level\n";
    }
    // Survey every contact on the same intact input before writing cuts.
    struct Meeting { ContactSpace& site; Axis a,b; };
    std::vector<Meeting> meetings;
    for (auto& [ids,site] : sites_)
        meetings.push_back({site,AtCrossing(Part(ids.first),site.at,site.footprint),
            AtCrossing(Part(ids.second),site.at,site.footprint)});
    // A blocked open outlet can carry a highway over a dry lower
    // road. Keep the exit on the same edge and the same original axis.
    for (const auto& [site,a,b] : meetings) {
        if (!surface(site.at).waterOwner) continue;
        const auto covered=CoveredWaterOutlets(domain,terrain.water,terrain.wet,site.footprint);
        if (covered.empty()) continue;
        const auto open=[&](const Axis& upper,const Axis& lower) {
            auto& line=upper.path;
            if (!line.AllowsSupport() || line.Profile().family!=BoundaryFamily::Highway
                || !districts_.contains(line.Id())) return false;
            for (int i : {0,1}) {
                const auto& tip=line.Ends()[i];
                const auto step=GridStep(tip.socket.facing);
                if (tip.fixed || domain.Contains(tip.terminal+step) || line.ExitUnderpass(i)) continue;
                const auto delta=tip.terminal-site.at;
                if (delta.x*step.y!=delta.y*step.x || delta.x*step.x+delta.y*step.y<=0) continue;
                const auto p=line.Guide()[i ? upper.reach.last : upper.reach.first];
                if (domain.Contains(p+step) && !site.footprint.contains(p+step)) continue;
                std::set<Point> strip;
                lower.path.VisitFootprint(rules,[&](Point q){if (domain.Contains(q)) strip.insert(q);});
                const auto lost=CoveredWaterOutlets(domain,terrain.water,terrain.wet,strip);
                if (std::ranges::any_of(covered,[&](Point q){return lost.contains(q);})) return false;
                line.exits_[i].over=site.at;
                line.intervals_.Set(upper.reach,{PathRun::HighBridge,surface(site.at).level+4});
                return true;
            }
            return false;
        };
        if (!open(a,b)) open(b,a);
    }
    // All junctions read the same uncut network. A raised meeting
    // can change either arm, never a third crossing on the same reach.
    for (auto& [site,a,b] : meetings) {
        for (auto* axis : {&a,&b}) {
            const auto& runs=axis->path.Intervals();
            axis->run=runs.At(axis->at);
            axis->reach=runs.Range(axis->at);
        }
        const auto here=surface(site.at);
        const bool raised=a.run.form==PathRun::HighBridge && b.run.form==PathRun::HighBridge;
        auto& high=a.run.form==PathRun::HighBridge ? a : b;
        auto& low=&high==&a ? b : a;
        const bool outlet=high.path.ExitUnderpass(0)==site.at || high.path.ExitUnderpass(1)==site.at;
        const bool shared=here.waterOwner && !outlet && a.CanRaise(here.level+4,domain) && b.CanRaise(here.level+4,domain);
        if (raised || shared) {
            site.level=raised ? std::max(a.run.level,b.run.level) : here.level+4;
        } else if (high.run.form==PathRun::HighBridge && high.run.level>low.run.level &&
            (outlet || low.run.form==PathRun::Land || high.CanRaise(high.run.level,domain))) {
            if (high.Through(low.path.Profile().lanes/2,domain,rules,surface)) {
                site.upper=high.path.Id();
                site.level=low.run.level;
            } else site.level=high.run.level;
        } else {
            site.level=std::min(a.run.level,b.run.level);
        }
    }
    // A true grade needs both of its dry landings between the
    // mouth and the next head. When the road already reaches an
    // elevated bank, share that plane if there is no room to descend.
    for (auto& [site,a,b] : meetings) {
        if (site.upper || a.run.form!=PathRun::Land || b.run.form!=PathRun::Land) continue;
        const int level=site.level;
        for (auto* axis : {&a,&b}) for (int sign : {-1,1}) {
            auto& plan=axis->path.intervals_;
            const int start=sign<0 ? axis->mouth.first : axis->mouth.last;
            const auto line=axis->path.Guide();
            if (start-sign<0 || start-sign>=int(line.size())) continue;
            const auto step=line[start-sign]-line[start];
            const auto direction=std::ranges::find(Direction,step);
            if (direction==Direction.end()) continue;
            const int length=rules.PathRamp(axis->path.Profile().family,int(direction-Direction.begin())).LandingDistance();
            for (int k=1; k<=length; ++k) {
                const int j=start+k*sign;
                if (j<0 || j>=plan.Size() || line[j]+step!=line[j-sign]) break;
                const auto run=plan.At(j);
                if (run==PathRun{PathRun::Land,level} || run==PathRun{PathRun::Land,level+4}) continue;
                if (run==PathRun{PathRun::HighBridge,level+4}) {
                    site.level=run.level;
                    plan.Set({std::min(start,j-sign),std::max(start,j-sign)},{PathRun::Land,run.level});
                }
                break;
            }
        }
    }
    // A crossing on different levels is not a connection. Keep the
    // incident district routes in the same network as their peers.
    AccessGroups groups(sections_.empty() ? 0 : sections_.back().Id()+1);
    for (const auto& [site,a,b] : meetings)
        if (!site.upper) groups.Join(int(a.path.Id()),int(b.path.Id()));
    for (auto& [site,a,b] : meetings) if (site.upper) {
        const int i=int(a.path.Id()),j=int(b.path.Id());
        auto& upper=*site.upper==a.path.Id() ? a : b;
        if (!groups.Connected(i,j) && districts_.contains(i) && districts_.contains(j)
            && upper.path.ExitUnderpass(0)!=site.at && upper.path.ExitUnderpass(1)!=site.at) {
            groups.Join(i,j);
            site.upper.reset();
            site.level=upper.run.level;
        } else upper.path.underpasses_.insert(site.at);
    }
    for (auto& [site,a,b] : meetings) {
        auto& high=site.upper==a.path.Id() ? a : b;
        auto& low=&high==&a ? b : a;
        if (site.upper) {
            const int width=MapGenWoodBridges::RoadHalfWidth;
            low.path.intervals_.Anchor({low.at-width,low.at+width},{PathRun::Land,site.level});
            const int half=low.path.Profile().lanes/2;
            high.path.intervals_.Anchor({high.at-half,high.at+half},high.run);
        } else {
            for (auto* arm : {&a,&b}) {
                auto& line=arm->path.intervals_;
                line.Set(arm->Ground(site.level),{PathRun::Land,site.level});
                line.Anchor(arm->mouth,{PathRun::Land,site.level});
            }
        }
    }
    // Only a remaining bridge run touching this upper contact
    // belongs to it. Land at another crossing already splits the run.
    for (auto& [site,a,b] : meetings) if (!site.upper) {
        for (auto* axis : {&a,&b}) {
            auto& plan=axis->path.intervals_;
            const auto ground=plan.Range(axis->at);
            for (int i : {ground.first-1,ground.last+1}) {
                if (i<0 || i>=plan.Size() || plan.At(i)!=PathRun{PathRun::LowBridge,site.level-4}) continue;
                plan.Set(plan.Range(i),{PathRun::HighBridge,site.level});
            }
        }
    }
    for (const auto& [site,a,b] : meetings) {
        if (site.upper || site.level<=surface(site.at).level ||
            (a.run.form==PathRun::Land && b.run.form==PathRun::Land)) continue;
        auto walls=site.Space();
        for (const auto* axis : {&b,&a})
            for (int sign : {-1,1})
                ApproachOnRoad(*axis,axis->path.intervals_,sign,site.level,rules,domain,surface,walls);
    }
    if (!directory.empty()) SaveIntervals(directory/"contact-intervals.tsv");
    FixedSpace occupied;
    for (const auto& [site,a,b] : meetings) {
        if (site.upper) {
            const auto& lower=*site.upper==a.path.Id() ? b : a;
            const int width=MapGenWoodBridges::RoadHalfWidth;
            const auto part=lower.path.Guide().subspan(lower.at-width,2*width+1);
            std::vector<Point> strip;
            lower.path.VisitFootprint(rules,[&](Point p){strip.push_back(p);},part);
            occupied.landings.Add(site.level,std::move(strip));
        } else {
            occupied.Add(site.Space());
        }
    }
    // Project the most constrained approaches first. A free grade
    // on a perpendicular road can move farther than a head close
    // to a junction. Keep the original guide order for equal gaps.
    std::vector<std::pair<int,PathCurve*>> order;
    for (auto& line : sections_) if (line.AllowsSupport()) {
        const auto& plan=line.Intervals();
        int distance=std::numeric_limits<int>::max();
        for (const auto& [a,run] : plan.Starts()) if (run.form==PathRun::HighBridge) {
            const auto b=plan.Range(a).last;
            if (auto lower=plan.NextLand(a,-1)) distance=std::min(distance,a-*lower);
            if (auto upper=plan.NextLand(b,1)) distance=std::min(distance,*upper-b);
        }
        order.emplace_back(distance,&line);
    }
    std::ranges::stable_sort(order,{},[](const auto& item){return item.first;});
    for (auto [distance,line] : order)
        ProjectPathStations(*line,line->intervals_,domain,rules,surface,occupied);
    for (const auto& [site,a,b] : meetings) {
        if (log.is_open()) {
            log<<a.path.Id()<<'\t'<<b.path.Id()<<'\t'<<site.at.x<<'\t'<<site.at.y<<'\t'<<a.at<<'\t'<<b.at<<'\t';
            if (site.upper) log<<*site.upper;
            log<<'\t'<<site.level<<'\t'<<a.path.Intervals().At(a.at).level<<'\t'<<b.path.Intervals().At(b.at).level<<'\n';
        }
    }
    if (!directory.empty()) SaveIntervals(directory/"road-intervals.tsv");
}

void PathGraph::SaveIntervals(const std::filesystem::path& file) const
{
    std::ofstream out(file);
    out<<"section\tfirst\tlast\tstart-x\tstart-y\tend-x\tend-y\tform\tlevel\n";
    for (const auto& line : sections_) {
        const auto& plan=line.Intervals();
        for (const auto& [first,run] : plan.Starts()) {
            const auto last=plan.Range(first).last;
            const auto p=line.Guide()[first],q=line.Guide()[last];
            const char* kind=run.form==PathRun::Land ? "land" : run.form==PathRun::LowBridge ? "low" : "high";
            out<<line.Id()<<'\t'<<first<<'\t'<<last<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<q.x<<'\t'<<q.y
                <<'\t'<<kind<<'\t'<<run.level<<'\n';
        }
    }
}

}
