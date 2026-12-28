#include "GroundBridge.h"
#include "TerrainRules/AccessGroups.h"
#include "TerrainRules/BoundaryWindows.h"

#include <algorithm>
#include <cmath>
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

bool PathIntervals::AnchorGrade(std::span<const Point> line,Point upper,Point lower)
{
    // The selected family fixes both physical landings. Bind them
    // by position on the surviving straight reach, in either direction.
    // A crossing road or a different level must not inherit this seat.
    const auto d=lower-upper;
    const int distance=std::abs(d.x)+std::abs(d.y);
    if (!distance || (d.x && d.y)) return false;
    const auto at=std::ranges::find(line,upper);
    if (at==line.end()) return false;
    const int i=int(at-line.begin());
    const auto high=At(i);
    if (high.form!=PathRun::Land) return false;
    for (int j:{i-distance,i+distance}) {
        if (j<0 || j>=Size() || line[j]!=lower || At(j)!=PathRun{PathRun::Land,high.level-4}) continue;
        anchors_.insert(i);
        anchors_.insert(j);
        return true;
    }
    return false;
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

// Both kinds of bridge use three lanes. Survey the intact guide
// against its incident faces before the banks move to the heads.
// A diagonal trail cannot carry a native grade or deck. Even when the
// endpoints line up, opposite diagonal steps can hide a bend in between.
bool PathCurve::StraightAxis(int first,int last) const
{
    const auto line=Guide();
    if (last<=first) return false;
    const auto u=line[first+1]-line[first];
    if (u.x && u.y) return false;
    if (line[last]-line[first]!=Point{u.x*(last-first),u.y*(last-first)}) return false;
    if (Profile().directions>4)
        for (int k=first+1;k<last;++k) if (line[k+1]-line[k]!=u) return false;
    return true;
}

bool BridgeSpan::OverWater(const TerrainPlan& terrain,std::span<const Point> line,CurveCut cut)
{
    if (terrain.wet.empty() || line.size()<2) return false;
    for (int i=cut.first; i<=cut.last; ++i) {
        const auto step=i ? line[i]-line[i-1] : line[1]-line[0];
        bool water=false;
        VisitCrossSection(line[i],step,2*MapGenWoodBridges::RoadHalfWidth+1,[&](Point p) {
            if (terrain.levels.Contains(p) && terrain.wet[terrain.levels.Index(p)]) water=true;
        });
        if (water) return true;
    }
    return false;
}

namespace
{
// An interval ends at the next material or level change on this
// guide. A change between two land levels requests a grade.
PathIntervals RoadSurface(const PathCurve& path,std::span<const PathIntersection> hits,BoundarySurfaceCell start)
{
    const int size=int(path.Guide().size());
    const auto road=[](BoundarySurfaceCell p) -> PathRun {
        return {p.waterOwner ? PathRun::LowBridge : PathRun::Land,p.level};
    };
    PathIntervals result(size,road(start));
    for (const auto& hit : hits)
        if (hit.station<path.Guide().size())
            result.Set({int(hit.station),size-1},road({hit.toLevel,hit.toOwner}));

    return result;
}

PathIntervals TraceIntervals(const PathCurve& path,std::span<const PathIntersection> hits,
    PathIntervals result,const TerrainPlan& terrain,std::uint32_t seed,const auto& hasJunction,
    const std::set<Point>* scheduled,std::optional<Point> shortcut,const std::set<Point>& levelJunctions)
{
    const int size=result.Size();
    // A water reach can have just one existing high bank. It is
    // still an upper crossing, with its other end free to move.
    const auto initial=result;
    for (auto [first,run] : initial.Starts()) {
        if (run.form!=PathRun::LowBridge) continue;
        auto cut=initial.Range(first);
        const auto bank=[&](int i,int end) {
            if (i<0 || i>=size) {
                if (path.Ends()[end].fixed) return path.EndLevel(end)==run.level+4;
                return path.PrefersHighExit(end);
            }
            const auto other=initial.At(i);
            return other.form==PathRun::Land && other.level==run.level+4;
        };
        // The outlet survey includes a dry lip that cannot host the
        // opposite head and descent. Finish on that same open end.
        if (first && path.PrefersHighExit(0) && initial.Range(first-1).first==0) cut.first=0;
        if (cut.last+1<size && path.PrefersHighExit(1) && initial.Range(cut.last+1).last+1==size) cut.last=size-1;
        // Count both dry deck ends. A long paved crossing needs
        // abutments even when both approaches start at water level.
        const int rows=cut.last-cut.first+1+(cut.first>0)+(cut.last+1<size);
        const bool paved=path.Profile().family==BoundaryFamily::Highway;
        const bool separate=paved && terrain.water.ChangesIsland(path.Guide(),cut.first,cut.last);
        // A supported through road on the islands needs the same dry
        // shoulders as the width survey. A low span that would spend
        // those shoulders is an elevated demand before seating either
        // bank. Manual paths and side exits keep their explicit extent.
        const int margin=paved && path.AllowsSupport() && !terrain.water.primary.empty() &&
            cut.first>0 && cut.last+1<size ? 2*BankApproach::Setback : 0;
        if (!separate && rows+margin<=BridgeSpan::GroundRows(paved)
            && !bank(cut.first-1,0) && !bank(cut.last+1,1)) continue;
        if (!paved && cut.last-cut.first+1>BridgeSpan::MaximumWoodRows) continue;
        result.Set(cut,{PathRun::HighBridge,run.level+4});
    }
    // A valley can include dry shoulders between the water and
    // two existing cliffs. Use them only for a direct water span.
    // Never extend a pier-supported crossing over a dry shoulder:
    // the dry return and the water interval need separate supports.
    for (auto pending=hits; !pending.empty(); pending=pending.subspan(1)) {
        const auto interval=BankInterval(pending);
        if (interval.empty() || interval.front().fromLevel<=interval.front().toLevel) continue;
        const auto& a=interval.front();
        const auto& b=interval.back();
        if (!a.station || b.station>=path.Guide().size()) continue;
        const int length=int(b.station-a.station)+1;
        if (length<BridgeSpan::MinimumHighLength) continue;
        const bool straight=path.StraightAxis(int(a.station)-1,int(b.station));
        const bool single=straight && length<=BridgeSpan::MaximumHighLength &&
            (path.Profile().family==BoundaryFamily::Highway || length+1<=BridgeSpan::MaximumWoodRows);
        // Without permission to create relay land a preferred bridge has
        // only the existing banks. Leave an oversize dry valley at grade.
        const auto prefer=scheduled ? scheduled->contains(a.from) : shortcut==a.from || PreferBridge(interval,seed);
        const bool required=NeedsElevatedSpan(path,interval);
        if (!required && (!straight || (!single && !path.AllowsSupport()) || !prefer)) continue;
        const CurveCut cut{int(a.station)-1,int(b.station)};
        const bool wet=BridgeSpan::OverWater(terrain,path.Guide(),cut);
        if (wet && (!single || hasJunction(cut))) continue;
        // A preferred dry deck may raise the other road as far as its
        // next landing. Keep the original grades on both banks when a
        // crossing needs its low plane to stay clear of a home disk.
        if (!required && !wet && !levelJunctions.empty() &&
            std::ranges::any_of(path.Guide().subspan(cut.first,length+1),
                [&](Point p){return levelJunctions.contains(p);})) continue;
        result.Set(cut,{PathRun::HighBridge,a.fromLevel});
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
    FixedSpace LowerPassage(const CliffRules& rules) const {
        const int width=MapGenWoodBridges::RoadHalfWidth;
        const auto part=path.Guide().subspan(at-width,2*width+1);
        std::vector<Point> strip;
        path.VisitFootprint(rules,[&](Point p){strip.push_back(p);},part);
        FixedSpace space;
        space.landings.Add(run.level,std::move(strip));
        return space;
    }
    // A lifted crossing has to leave a physical seat between each
    // deck edge and the terminal. Only a paved deck can be open.
    bool Through(const Axis& lower,const MapDomain& map,const CliffRules& rules,const PathSurface& surface) const {
        const int width=MapGenWoodBridges::RoadHalfWidth;
        const int half=lower.path.Profile().lanes/2;
        if (lower.at<width || lower.at+width>=int(lower.path.Guide().size()) ||
            at<half || at+half>=int(path.Guide().size())) return false;
        const auto strip=lower.LowerPassage(rules);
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
                if (!strip.PlacementConflict(map,space) &&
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

// A diagonal trail can cross a cliff without a single straight reach for
// the native grade. Give the crossed face its two landings before assigning
// stations, or a distant straight can pull the whole rim across the map.
bool AlignGradeApproaches(std::vector<Point>& guide,std::span<const PathIntersection> hits,
    int distance,const MapDomain& domain,const PathSurface& surface,const std::set<Point>& reserved)
{
    const int arm=(distance+1)/2,reach=2*arm;
    // Work backwards so changes in sample count never move an unprocessed
    // station. Neighbouring windows may share a knot but never a step.
    int limit=int(guide.size())-1;
    bool changed=false;
    for (auto it=hits.rbegin();it!=hits.rend();++it) {
        const auto& h=*it;
        const int i=int(h.station);
        // Preserve both socket steps when a junction shortens the available
        // lead. Only the landing itself needs the full straight arm.
        const int begin=std::max(1,i-1-reach),end=std::min(limit-1,i+reach);
        if (i-1-begin<=arm || end-i<=arm || h.fromOwner || h.toOwner || h.fixedBank ||
            std::abs(h.fromLevel-h.toLevel)!=4) continue;
        const auto axis=h.to-h.from;
        const auto delta=guide[end]-guide[begin];
        if (axis.x*delta.x+axis.y*delta.y<2*arm+1) continue;
        const auto clear=[&](Point p,int level) {
            if (!domain.Contains(p) || reserved.contains(p)) return false;
            const auto cell=surface(p);
            return !cell.waterOwner && cell.level==level;
        };
        // Keep an existing straight and its original bends unchanged.
        bool straight=true;
        for (int j=i-arm;j<=i+arm;++j)
            if (guide[j]-guide[j-1]!=axis) straight=false;
        if (straight) continue;
        std::vector<Point> line;
        const auto join=[&](Point p,Point step,int level,int first,int last) {
            for (int j=first;j<=last;++j) if (!clear(guide[j],level)) return false;
            const auto knot=guide[first<i ? first : last];
            const auto start=line.size();
            for (int j=0;j<=arm;++j) line.push_back(p+Point{step.x*j,step.y*j});
            const auto tip=line.back(),tail=knot-tip;
            if (tail.x*step.x+tail.y*step.y<0) return false;
            const int n=std::max(std::abs(tail.x),std::abs(tail.y));
            for (int j=1;j<=n;++j)
                line.push_back(tip+Point{int(std::lround(double(tail.x)*j/n)),int(std::lround(double(tail.y)*j/n))});
            return std::ranges::all_of(std::span(line).subspan(start),[&](Point q){return clear(q,level);});
        };
        if (!join(h.from,Point{}-axis,h.fromLevel,begin,i-1)) continue;
        std::ranges::reverse(line);
        if (!join(h.to,axis,h.toLevel,i,end)) continue;
        auto pos=guide.erase(guide.begin()+begin,guide.begin()+end+1);
        guide.insert(pos,line.begin(),line.end());
        limit=begin+1;
        changed=true;
    }
    return changed;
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
    auto hits=Intersections(sections_,domain,surface,terrain.Boundaries());
    bool adjusted=false;
    for (auto& line:sections_) if (line.drawn_ && line.Profile().directions>4) {
        const auto part=std::ranges::equal_range(hits,line.Id(),{},&PathIntersection::section);
        if (part.empty()) continue;
        std::set<Point> reserved;
        for (const auto& other:sections_) if (&other!=&line)
            reserved.insert(other.Guide().begin(),other.Guide().end());
        for (const auto& [ids,site]:sites_) {
            reserved.insert(site.at);
            reserved.insert(site.footprint.begin(),site.footprint.end());
        }
        adjusted|=AlignGradeApproaches(line.guide_,part,rules.PathRamp(line.Profile().family,0).LandingDistance(),
            domain,surface,reserved);
    }
    // A tee cuts the carrier before grade approaches are fitted. The
    // physical arms may now have different sample counts. Reassemble the
    // logical drawing from those arms and the original cuts, so ReadPlanes
    // and PlanLinks use exactly the same stations in both directions.
    for (auto& [source,route]:sharedHighways_) if (route.drawn_) {
        std::vector<Point> guide;
        auto& uses=routes_.at(source);
        const PathCurve* previous=nullptr;
        for (auto& use:uses) {
            auto& section=Part(use.section);
            if (previous) {
                // Both insets include the common junction station.
                const auto left=previous->inset_[1],right=section.inset_[0];
                if (!left || !right || left+right-1>use.first || use.first>route.Guide().size())
                    throw std::logic_error("broken junction cut on drawn route "+std::to_string(source));
                const auto count=left+right-1;
                const auto cut=route.Guide().subspan(use.first-count,count);
                guide.insert(guide.end(),cut.begin(),cut.end());
            }
            section.first_=use.first=guide.size();
            guide.insert(guide.end(),section.Guide().begin(),section.Guide().end());
            previous=&section;
        }
        // The first cut can precede a second tee that binds an outer
        // stop. Record both accepted sockets before freezing the demand.
        for (int end:{0,1}) {
            const auto& segment=Part((end ? uses.back() : uses.front()).section);
            route.ends_[end]=segment.ends_[end];
            route.nodes_[end]=segment.nodes_[end];
            route.reasons_[end]=segment.reasons_[end];
        }
        route.guide_=std::move(guide);
    }
    if (adjusted) hits=Intersections(sections_,domain,surface,terrain.Boundaries());
    // Survey both arms on their unmodified planes. Optional decks on a
    // different arm must not hide the low approach from this inquiry.
    struct Approach {
        std::span<const PathIntersection> hits;
        PathIntervals surface;
    };
    std::vector<Approach> approaches;
    std::set<Point> levelJunctions;
    std::span<const PathIntersection> remaining=hits;
    for (auto& line : sections_) {
        const auto end=std::ranges::find_if(remaining,[&](const auto& hit){return hit.section!=line.Id();});
        const auto part=remaining.first(end-remaining.begin());
        remaining=remaining.subspan(part.size());
        const auto guide=line.Guide();
        const auto start=std::ranges::find_if(guide,[&](Point p){return domain.Contains(p);});
        if (start==guide.end()) throw std::logic_error("route misses the map");
        auto& road=approaches.emplace_back(part,RoadSurface(line,part,surface(*start)));
        if (!terrain.water.settlement.slots.empty()) for (const auto& [ids,site]:sites_) {
            if (ids.first!=line.source_ && ids.second!=line.source_) continue;
            const auto at=std::ranges::find(guide,site.at);
            if (at==guide.end()) continue;
            const int i=int(at-guide.begin());
            const auto run=road.surface.At(i);
            if (run.form==PathRun::Land && PlotNeedsLevelRoad(line,road.surface,i,run.level,terrain.water,rules))
                levelJunctions.insert(site.at);
        }
    }
    auto approach=approaches.begin();
    for (auto& line : sections_) {
        const auto guide=line.Guide();
        const auto hasJunction=[&](CurveCut cut) {
            const auto reach=guide.subspan(cut.first,cut.last-cut.first+1);
            return std::ranges::any_of(sites_,[&](const auto& contact) {
                const auto [i,j]=contact.first;
                return (i==line.source_ || j==line.source_) && std::ranges::find(reach,contact.second.at)!=reach.end();
            });
        };
        const auto decks=highwayDecks_.find(line.source_);
        line.intervals_=TraceIntervals(line,approach->hits,std::move(approach->surface),terrain,seed,hasJunction,
            decks==highwayDecks_.end() ? nullptr : &decks->second,line.shortcut_,levelJunctions);
        ++approach;
        if (line.AllowsSupport()) for (int side : {0,1}) if (line.Ends()[side].fixed) {
            const int station=side ? int(guide.size())-1 : 0;
            line.intervals_.Anchor({station,station},{PathRun::Land,line.EndLevel(side)});
        }
    }
    // An unconnected, adjacent fixture can still touch the same
    // land. Moving a grade across it would require an impossible rim.
    const auto stamps=FixedNodes();
    for (auto& line : sections_) if (line.AllowsSupport()) {
        FixturePlanes adjacent;
        for (const auto& s : stamps) {
            if (s.node==line.nodes_[0] || s.node==line.nodes_[1]) continue;
            adjacent.AddSections(s.origin,s.shape->frames,[&](const auto& f){return s.level+f.elevation;});
        }
        if (adjacent.empty()) continue;
        const auto guide=line.Guide();
        for (int i=1; i+1<int(guide.size()); ++i) {
            auto run=line.intervals_.At(i);
            // The head of a proposed span can slide along the guide.
            // It may not lift a dry bank shared with another fixture.
            if (run.form==PathRun::HighBridge) {
                const auto below=surface(guide[i]);
                if (below.waterOwner || below.level==run.level) continue;
                // A surface sharing an upper fixture cannot descend
                // inside the deck. Include the outer lanes even when
                // the originating path has a single ground lane.
                bool shared=false;
                VisitCrossSection(guide[i],guide[i+1]-guide[i],2*MapGenWoodBridges::RoadHalfWidth+1,[&](Point p) {
                    if (adjacent.SharesSurface(p,run.level)) shared=true;
                });
                if (shared) {
                    line.intervals_.Anchor({i,i},{PathRun::Land,run.level});
                    continue;
                }
                run={PathRun::Land,below.level};
            }
            if (run.form!=PathRun::Land) continue;
            for (auto offset : rules.CrossSection(line.Profile().family,guide[i+1]-guide[i]))
                if (adjacent.SharesSurface(guide[i]+offset,run.level)) {
                    line.intervals_.Anchor({i,i},run);
                    break;
                }
        }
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
    for (auto& [ids,site] : sites_) {
        const auto axis=[&](std::size_t route) {
            const auto* owner=Locate(route,site.at);
            if (!owner) throw std::logic_error("crossing lies outside its route");
            return AtCrossing(Part(owner->Id()),site.at,site.footprint);
        };
        meetings.push_back({site,axis(ids.first),axis(ids.second)});
    }
    // All junctions read the same uncut network. A raised meeting
    // can change either arm, never a third crossing on the same reach.
    for (auto& [site,a,b] : meetings) {
        const auto here=surface(site.at);
        const bool raised=a.run.form==PathRun::HighBridge && b.run.form==PathRun::HighBridge;
        auto& high=a.run.form==PathRun::HighBridge ? a : b;
        auto& low=&high==&a ? b : a;
        const bool shared=here.waterOwner && a.CanRaise(here.level+4,domain) && b.CanRaise(here.level+4,domain);
        if (raised || shared) {
            site.level=raised ? std::max(a.run.level,b.run.level) : here.level+4;
        } else if (high.run.form==PathRun::HighBridge && high.run.level>low.run.level &&
            low.run.form==PathRun::Land) {
            if (!BridgeSpan::OverWater(terrain,high.path.Guide(),high.reach) &&
                high.Through(low,domain,rules,surface)) {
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
        bool descend=false;
        std::vector<std::pair<PathIntervals*,CurveCut>> raised;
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
                if (run==PathRun{PathRun::LowBridge,level}) descend=true;
                if (run==PathRun{PathRun::HighBridge,level+4})
                    raised.emplace_back(&plan,CurveCut{std::min(start,j-sign),std::max(start,j-sign)});
                break;
            }
        }
        // Raising the entire junction must leave a real descent
        // on every arm before the next low crossing.
        if (descend || raised.empty()) continue;
        // A shared high junction would put a grade on every low arm.
        // Leave it level beside a buildable core and shift the approaching
        // head and its single grade together in the station projection.
        if (PlotNeedsLevelRoad(a.path,a.path.Intervals(),a.at,level,terrain.water,rules) ||
            PlotNeedsLevelRoad(b.path,b.path.Intervals(),b.at,level,terrain.water,rules)) continue;
        site.level=level+4;
        for (auto [plan,cut] : raised) plan->Set(cut,{PathRun::Land,site.level});
    }
    // A crossing on different levels is not a connection. Keep the
    // incident district routes in the same network as their peers.
    AccessGroups groups(sections_.empty() ? 0 : sections_.back().Id()+1);
    // A bound tee already connects its three real mouths. Its branches
    // are separate guide intervals by the time the deck survey starts.
    std::vector<PathSection> bound;
    for (const auto& line : sections_) if (line.HasFixtures()) bound.push_back(line.Section());
    const PathIncidence incidence(bound);
    for (const auto& part : bound) groups.Join(int(part.id),incidence.connected[part.id]);
    for (const auto& [site,a,b] : meetings)
        if (!site.upper) groups.Join(int(a.path.Id()),int(b.path.Id()));
    for (auto& [site,a,b] : meetings) if (site.upper) {
        const int i=int(a.path.Id()),j=int(b.path.Id());
        auto& upper=*site.upper==a.path.Id() ? a : b;
        if (!groups.Connected(i,j) && districts_.contains(i) && districts_.contains(j)) {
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
    // A projected station becomes a fixed passage. Reserve the same
    // existing frames and socket approaches that binding will see.
    // Crossings below are still proposals, each with its own declaration.
    auto occupied=domain.fixtures.Established();
    for (const auto& [site,a,b] : meetings) {
        if (site.upper) {
            const auto& lower=*site.upper==a.path.Id() ? b : a;
            occupied.Add(lower.LowerPassage(rules));
        } else {
            occupied.Add(site.Space());
        }
    }
    // Project the most constrained approaches first. A free grade
    // on a perpendicular road can move farther than a head close
    // to a junction. Keep the original guide order for equal gaps.
    std::vector<std::pair<int,PathCurve*>> order;
    for (auto& line : sections_) if (line.AllowsSupport()) {
        // Select the lead station before movable bridge heads compete
        // for its space. The family was chosen as one physical unit.
        bool coupled=false;
        if (line.Profile().family==BoundaryFamily::Highway) for (const auto& [key,peers]:gradePeers_) {
            const auto& [origin,side]=key;
            const auto& shape=rules.PathRamp(line.Profile().family,side);
            coupled|=line.intervals_.AnchorGrade(line.Guide(),origin+shape.upperLanding,origin+shape.lowerLanding);
        }
        const auto& plan=line.Intervals();
        int distance=coupled ? -1 : std::numeric_limits<int>::max();
        for (const auto& [a,run] : plan.Starts()) if (run.form==PathRun::HighBridge) {
            const auto b=plan.Range(a).last;
            if (auto lower=plan.NextLand(a,-1)) distance=std::min(distance,a-*lower);
            if (auto upper=plan.NextLand(b,1)) distance=std::min(distance,*upper-b);
        }
        order.emplace_back(distance,&line);
    }
    std::ranges::stable_sort(order,{},[](const auto& item){return item.first;});
    for (auto [distance,line] : order) {
        auto& plan=line->intervals_;
        ProjectPathStations(*line,plan,terrain,rules,occupied,seed);
        line->level_=plan.At(0).level;
        line->finishLevel_=plan.At(plan.Size()-1).level;
    }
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
