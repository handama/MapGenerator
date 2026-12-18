#include "ElevatedBridge.h"
#include "GroundBridge.h"
#include "JunctionPlan.h"
#include "MapFile.h"
#include "TerrainRules/BoundaryWindows.h"

#include <algorithm>
#include <limits>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>

namespace NewGenerator
{
void PathCurve::SetShoreStop(int end,const PathEnd& stop,int level)
{
    const auto socket=std::ranges::find(guide_,stop.socket.cell);
    if (socket==guide_.end()) throw std::runtime_error("shore terminal misses guide at ("+
        std::to_string(stop.socket.cell.x)+","+std::to_string(stop.socket.cell.y)+")");
    const auto i=std::size_t(socket-guide_.begin());
    KeepGuide(end ? 0 : i,end ? i+1 : guide_.size());
    ends_[end]=stop;
    reasons_[end]="shore";
    if (end) finishLevel_=level;
    else level_=level;
}

// Only automatic district goals are negotiable. Measure the consecutive
// water run from the real terminal, never the length of the entire guide.
void PathGraph::PlanWaterExits(const HeightField& ground,const CurveRegionValues& wet,const CliffRules& rules,
    const std::filesystem::path& directory)
{
    if (wet.empty()) return;
    std::ofstream log;
    for (const auto& [id,district] : districts_) for (int end : {0,1}) {
        auto& path=Part(id);
        const auto& tip=path.Ends()[end];
        if (tip.fixed) continue;
        const auto inland=GridStep(tip.socket.facing^2);
        auto bank=tip.terminal;
        // An automatic highway can leave on the deck even if a dry
        // lip reappears at the map edge. Count only the physical rows
        // of the far head and descent on this straight terminal ray.
        const auto family=path.Profile().family;
        int lip=0;
        if (family==BoundaryFamily::Highway && !tip.fixed && !ground.Contains(bank-inland)) {
            const int run=BridgeSpan::HeadDepth+rules.PathRamp(family,tip.socket.facing).LandingDistance();
            while (lip<=run && ground.Contains(bank) && !wet[ground.Index(bank)]
                && ground.Level(bank)==ground.Level(tip.terminal)) {
                ++lip;
                bank=bank+inland;
            }
            if (lip>run) continue;
        }
        int length=0;
        while (ground.Contains(bank) && wet[ground.Index(bank)]) {
            ++length;
            bank=bank+inland;
        }
        if (!length) continue;
        const bool longWater=length>MapGenBridgeTiles::LowMaximumWater;
        // A completely wet ray can acquire its first bank from a
        // junction island. Its automatic highway end can still open
        // onto the deck. A trail needs a real bank for its stop.
        const bool landed=ground.Contains(bank);
        if (!landed && (!longWater || family!=BoundaryFamily::Highway)) continue;
        const auto level=landed ? ground.Level(bank) : ground.Level(tip.terminal);
        const bool high=level>ground.Level(tip.terminal);
        if (lip && !high && !longWater) continue;
        const char* intent="ground";
        if (family==BoundaryFamily::Highway && (longWater || high)) {
            path.exits_[end].preferred=true;
            intent="prefer-elevated";
        } else if (family==BoundaryFamily::Trail && (longWater || high)) {
            const auto land=[&](Point p) { return ground.Contains(p) && !wet[ground.Index(p)] && ground.Level(p)==level; };
            auto& line=path.guide_;
            const auto shore=std::ranges::find(line,bank-inland);
            if (shore==line.end()) throw std::runtime_error("shore missed the original route");
            const int at=int(shore-line.begin());
            const auto terminal=[&](int i) {
                return PathEnd::Stop(ground,rules.PathFixtures(),family,
                    {line[i],tip.socket.facing^2,CliffPort::Center},land,0);
            };
            // Only the final arm beyond the last junction is free.
            // A submerged crossing must get its own end on the shared
            // land before the trail can stop. Do not demand a dry stop
            // on the opposite side of an intervening junction.
            int limit=end ? 0 : int(line.size())-1;
            for (const auto& [ids,crossing] : sites_) {
                if (ids.first!=path.source_ && ids.second!=path.source_) continue;
                for (auto p : crossing.footprint) {
                    const auto it=std::ranges::find(line,p);
                    if (it==line.end()) continue;
                    const int i=int(it-line.begin());
                    limit=end ? std::max(limit,i) : std::min(limit,i);
                }
            }
            if (end ? at<=limit : at>=limit) continue;
            std::array positions{CurveCut{at,at}};
            if (!TrySeparateCurveIntervals(positions,int(line.size()),[&](std::size_t,CurveCut cut) {
                if (end ? cut.first>at || cut.first<limit : cut.first<at || cut.first>limit) return false;
                const auto stop=terminal(cut.first);
                if (!stop || !land(stop->socket.cell)) return false;
                const auto socket=std::ranges::find(line,stop->socket.cell);
                return socket!=line.end() && (end ? socket-line.begin()>=limit : socket-line.begin()<=limit);
            })) continue;
            const auto stop=terminal(positions.front().first);
            path.SetShoreStop(end,*stop,level);
            intent="shore-stop";
        }
        if (!directory.empty()) {
            if (!log.is_open()) {
                log.open(directory/"water-exits.tsv");
                log<<"section\tend\tx\ty\twater\tbank-x\tbank-y\tintent\n";
            }
            const auto p=district.ends[end].cell;
            log<<id<<'\t'<<end<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<length<<'\t';
            if (landed) log<<bank.x<<'\t'<<bank.y;
            else log<<'\t';
            log<<'\t'<<intent<<'\n';
        }
    }
}

std::vector<RegionSpan> SupportSite::Select(const HeightField& map,const PathCurve& path,
    const PathSurface& surface,int level,std::uint32_t seed,int share,const IslandSpace& space,bool joinsBank,const FixedSpace& transverse) const
{
    const std::set<Point> excluded(path.Excluded().begin(),path.Excluded().end());
    const auto allowed=[&](Point p,bool merge) {
        if (!map.Contains(p) || excluded.contains(p)) return false;
        const auto z=surface(p).level;
        return z==level || (merge && z==level+4);
    };
    const auto core=RegionInterior(approachRims,map.Extent());
    const auto spanFootprint=MapInterior(map,overhang);
    for (auto row : core) for (int x=row.first; x<row.past; ++x)
        if (!allowed({x,row.y},true)) throw std::runtime_error("excluded support contact at ("
            +std::to_string(x)+","+std::to_string(row.y)+")");
    // As in PlanLakeIslands, the area share sizes the noise window.
    // It never clips an anchor, nor does a bank exclude a cell.
    auto a=low,b=high;
    const auto rank=CoordinateHash((a.x+b.x)/2,(a.y+b.y)/2,seed);
    // Only a freestanding island has an island envelope. A bank
    // contact uses the ordinary plateau window on both sides of water.
    const bool compact=host!=0;
    const int draw=compact ? CompactIslandArea(MinimumMainPlateauArea,rank) : share;
    if (draw>0) {
        const int span=std::max(12,IslandSpan(draw));
        auto lo=a,hi=b;
        for (const auto& row : core) {
            lo={std::max(lo.x,row.past-span),std::max(lo.y,row.y+1-span)};
            hi={std::min(hi.x,row.first+span),std::min(hi.y,row.y+span)};
        }
        const auto fit=[&](int& start,int& end,int left,int right) {
            if (end-start<=span) return;
            start=std::max(left,std::min((start+end-span)/2,right-span));
            end=start+span;
        };
        // A smaller sampling window must contain the complete footprint on
        // both axes. If its feasible origins do not intersect, retain the
        // plateau window instead of growing a clipped core back afterwards.
        if (lo.x+std::min(span,b.x-a.x)<=hi.x && lo.y+std::min(span,b.y-a.y)<=hi.y) {
            fit(a.x,b.x,lo.x,hi.x);
            fit(a.y,b.y,lo.y,hi.y);
        }
    }
    space.FitWindow(map,core,a,b,seed);
    // Apply the same preference as free plateaus to optional growth.
    // A required overlap is always retained in the union.
    const bool merge=PreferPlateauMerge({(a.x+b.x)/2,(a.y+b.y)/2},seed);
    const int target=compact ? CompactIslandTarget(b.x-a.x,b.y-a.y,SmallIslandArea,draw) : 0;
    return SelectAnchoredPlateau(map,core,a,b,seed,{},0,target,[&](Point p) {
        if (Covers(spanFootprint,p) || !allowed(p,merge)) return false;
        if (transverse.Blocks(p)) return false;
        // Keep the original channel and junction cells out of optional
        // island growth. A dry bank can still join the same proposal.
        return !host || (joinsBank && !surface(p).waterOwner) || space.Contains(p);
    });
}

namespace
{
void ShapeSupportIsland(const HeightField& ground,const SupportSite& site,const IslandSpace& room,
    bool joinsBank,std::vector<RegionSpan>& footprint,std::uint32_t seed)
{
    if (!site.host) return;
    const auto fixed=CombineRegionRims(site.approachRims,site.overhang,RimOperation::Join);
    std::vector<bool> locks(ground.Extent()*ground.Extent());
    for (auto r : MapInterior(ground,fixed)) for (int x=r.first; x<r.past; ++x) locks[ground.Index({x,r.y})]=true;
    ShapeIslandGuide(ground,footprint,site.low,site.high,seed,locks,
        [&](Point p){ return joinsBank || room.Contains(p); });
}

struct JunctionArms {
    SupportSite raised;
    std::vector<std::pair<const JunctionAxis*,int>> mouths;
    std::set<Point> exits;
    std::size_t through=0;
    bool joinsBank=false;
};

// Survey complete arms on the original guide. Only the actual
// abutment, landing or clipped exit contributes mandatory geometry.
JunctionArms SurveyJunctionArms(const HeightField& map,int datum,
    std::span<const JunctionAxis> axes,const CliffRules& rules)
{
    JunctionArms result;
    auto& [raised,mouths,exits,through,joinsBank]=result;
    for (const auto& axis : axes) {
        const auto& [path,first,last]=axis;
        const auto line=path.Guide();
        if (path.LevelOnly() && path.Level()!=datum+4) continue;
        for (int sign : {-1,1}) {
            int i=sign<0 ? first : last;
            const auto step=line[i]-line[i-sign];
            const auto& runs=path.Intervals();
            const auto next=runs.NextLand(i,sign);
            const auto land=runs.Range(i);
            const int finish=sign<0 ? land.first : land.last;
            const int bank=finish+sign;
            const bool hasHead=bank>=0 && bank<int(line.size()) &&
                runs.At(bank)==PathRun{PathRun::HighBridge,datum+4};
            if (next && sign*(*next-finish)<=0 && (!hasHead || *next!=finish)) {
                const auto arm=line.subspan(std::min(i,*next),std::abs(*next-i)+1);
                const bool exit=!*next || *next+1==int(line.size());
                std::vector<Point> strip;
                path.VisitFootprint(rules,[&](Point p) {
                    if (!map.Contains(p)) return;
                    if (exit) exits.insert(p);
                    else strip.push_back(p);
                },arm);
                if (!exit) raised.IncludeApproach(strip);
                joinsBank|=!exit;
                ++through;
                continue;
            }
            const int at=finish+sign;
            if (at<0 || at>=int(line.size()) || runs.At(at)!=PathRun{PathRun::HighBridge,datum+4})
                continue;
            const auto wall=line[at];
            std::vector<Point> strip;
            for (; i!=at; i+=sign)
                VisitCrossSection(line[i],step,2*MapGenWoodBridges::RoadHalfWidth+1,[&](Point p){strip.push_back(p);});
            raised.IncludeApproach(strip);
            raised.approaches.push_back({wall,step,path.Profile(),runs.Channel(at)});
            raised.FixHead(wall,step);
            mouths.emplace_back(&axis,sign);
        }
    }
    return result;
}

// An island and the opposite bank meet along directed outlines.
// A raised rim exposes the low face of the wall. A flat rim joins
// the mainland. In both cases edit the basin itself as one curve.
const char* JoinIslandRim(const HeightField& map,const CurveRegionValues& wet,WaterPlan& draft,
    const std::vector<RegionSpan>& island,std::size_t host,const FixedSpace& reserved,bool raised)
{
    auto& body=draft.regions.at(host-1);
    const auto side=raised ? BoundaryProfile::LeftLayer : BoundaryProfile::RightLayer;
    if (!BankSide(draft.shores,host,side)) return "no incident bank";
    const auto outline=OutlineRegionSpans(island,true);
    const auto reach=raised ? ExpandRegionRims(map,outline,1,false) : outline;
    const auto delta=raised ? CombineRegionRims(reach,body.rims,RimOperation::Subtract)
        : CombineRegionRims(body.rims,reach,RimOperation::Intersect);
    if (delta.empty()) return nullptr;
    auto locks=draft.FixtureLocks(map);
    ProtectWaterEndpoints(map,draft,locks);
    const auto moved=MapInterior(map,delta);
    for (auto edge : draft.sharedEdges)
        if (Covers(moved,edge.high) || Covers(moved,edge.Low())) return "blocked shore";
    for (auto row : moved) for (int x=row.first; x<row.past; ++x) {
        const Point p{x,row.y};
        if (locks[map.Index(p)]) return "blocked shore";
        if (raised && (wet[map.Index(p)] || map.Level(p)!=body.level || reserved.landings.contains(p)
            || !reserved.Free(p,body.level))) return "opposite shore";
    }
    body.rims=CombineRegionRims(body.rims,reach,raised ? RimOperation::Join : RimOperation::Subtract,false);
    if (!WaterBodyConnected(map,body)) return "water connectivity";
    RebuildWaterGuides(map,draft);
    return nullptr;
}

// Publish both owners only when the joined rim retains the old walls
// and all new mouths have the exact supporting faces requested.
JunctionSupport JoinJunctionBank(const HeightField& map,const CurveRegionValues& wet,
    WaterPlan& water,std::vector<RegionGuide>& regions,std::vector<Contour>& banks,
    const CliffRules& rules,const SupportSite& site,FixedSpace& heads,const std::set<Point>& footprint,
    std::span<const RimEdge> retained,std::vector<RegionSpan> island,int datum)
{
    auto terrain=regions;
    auto draft=water;
    auto originals=banks;
    std::vector<std::size_t> absorbed(terrain.size());
    auto placement=map;
    auto claims=heads;
    const auto core=MapInterior(map,site.approachRims);
    std::vector<Point> span;
    for (auto row : MapInterior(map,site.overhang))
        for (int x=row.first; x<row.past; ++x) span.push_back({x,row.y});
    claims.overhead.Add(datum+4,std::move(span));
    for (auto p : footprint) claims.Occupy(p);
    for (auto row : core) for (int x=row.first; x<row.past; ++x)
        claims.clearance.insert({x,row.y});
    if (TransitionConflict(draft,claims))
        ProjectBankContacts(placement,draft,terrain,rules,claims,retained,originals);
    auto result=AddPlateau(placement,draft,rules,terrain,absorbed,originals,
        std::move(island),core,datum,std::numeric_limits<int>::max(),{site.low,site.high,retained,{},&claims,true});
    if (auto* reason=std::get_if<std::string>(&result)) return *reason;
    const auto index=CompactRegions(terrain,absorbed);
    for (auto& owner : draft.islands) owner.relief=index.at(owner.relief);
    auto levels=map;
    DescribeRegionLevels(terrain,levels);
    const auto owners=DescribeWaterOwners(levels,draft);
    for (const auto& row : core) for (int x=row.first; x<row.past; ++x) {
        const Point p{x,row.y};
        if (levels.Level(p)!=datum+4 || owners[map.Index(p)]) return "incomplete contact";
    }
    // A proposed union may move a shoreline, never the planned
    // abutment. Test its entire wall against the declared owner.
    for (std::size_t i=0; i<site.heads.size(); ++i) {
        const int owner=site.approaches[i].owner.value();
        for (auto face : BridgeSpan::HeadWall(site.heads[i])) {
            if (levels.Level(face.Low())!=datum || levels.Level(face.high)!=datum+4 ||
                owners[map.Index(face.Low())]!=owner ||
                draft.sharedEdges.contains(face)!=(owner!=0)) return "displaced head";
        }
    }
    for (auto face : retained)
        if (water.sharedEdges.contains(face)!=draft.sharedEdges.contains(face)
            || ReadBoundaryCell(map,wet,face.high)!=ReadBoundaryCell(levels,owners,face.high)
            || ReadBoundaryCell(map,wet,face.Low())!=ReadBoundaryCell(levels,owners,face.Low())) return "displaced peer";
    regions=std::move(terrain);
    water=std::move(draft);
    banks=std::move(originals);
    return RegionArea(map,std::get<RaisedPlateau>(result).added);
}
}

// The same wall survey serves a crossing inside a basin and a
// required high junction between already identified banks.
JunctionSupport ProposeJunctionIsland(const HeightField& map,const CurveRegionValues& wet,
    WaterPlan& water,std::vector<RegionGuide>& regions,std::vector<Contour>& banks,
    std::span<const JunctionAxis> axes,Point center,const std::set<Point>& footprint,
    const CliffRules& rules,std::uint32_t seed,SupportSite& site,FixedSpace& heads,
    std::span<const RimEdge> retained)
{
    IslandSpace basin,room;
    if (site.host) {
        basin=IslandRoom(map,water,site.host-1,IslandRange::ConnectedWater,water.sharedEdges);
        room=basin;
        room.KeepBankFaces(map,water.regions.at(site.host-1));
    }
    const int datum=map.Level(center);
    const auto& reserved=map.fixtures.Established();
    const auto available=[&](Point p,int z) {
        if (!map.Contains(p) || !reserved.Free(p,z) || reserved.landings.contains(p)) return false;
        return std::ranges::none_of(axes,[&](const auto& a) {
            auto exclude=a.path.Excluded();
            return std::ranges::find(exclude,p)!=exclude.end();
        });
    };
    const auto& axisRoad=axes.front().path;
    const auto crossing=std::ranges::find(axisRoad.Guide(),center)-axisRoad.Guide().begin();
    const auto meeting=axisRoad.Intervals().At(int(crossing));
    if (meeting.form!=PathRun::Land) return "missing common ground";
    const bool high=meeting.level==datum+4;
    auto arms=high ? SurveyJunctionArms(map,datum,axes,rules) : JunctionArms{};
    auto& [raised,mouths,exits,through,joinsBank]=arms;
    // A free-standing island needs water around all of its walls.
    // At an open bank the same road can request a joined contour.
    // That proposal is still subject to the common water checks.
    if (site.host && high) {
        const auto bank=[&](Point p) { return map.Contains(p) && !wet[map.Index(p)]; };
        joinsBank|=!room.Contains(center) || std::ranges::any_of(exits,bank)
            || std::ranges::any_of(raised.approaches,[&](const auto& arm) {return bank(arm.road+arm.step);});
    }
    if (!high && site.host && !room.Contains(center)) return "channel";
    const auto fits=[&](Point p,bool upper) {
        if (!available(p,datum+(upper ? 4 : 0))) return false;
        if (!site.host) return upper && (map.Level(p)==datum || map.Level(p)==datum+4);
        if (room.Contains(p) || (upper && basin.Contains(p))) return true;
        if (!upper || !joinsBank) return false;
        const auto sample=ReadBoundaryCell(map,wet,p);
        return (!sample.waterOwner || sample.waterOwner==int(site.host))
            && (sample.level==datum || sample.level==datum+4);
    };
    const bool complete=(!mouths.empty() || joinsBank) && mouths.size()+through==2*axes.size()
        && std::ranges::all_of(RegionInterior(raised.approachRims,map.Extent()),[&](auto row) {
        for (int x=row.first; x<row.past; ++x)
            if (!fits({x,row.y},true)) return false;
        return true;
    });
    if (high && !complete) return "incomplete upper approach";
    if (!high && !site.host) return "missing lower water";
    if (high) {
        raised.host=site.host;
        site=std::move(raised);
    } else if (std::ranges::any_of(axes,[&](const auto& axis) {
        return axis.path.LevelOnly() && axis.path.Level()!=datum;
    })) return "fixed level";
    for (auto p : exits) if (!fits(p,high)) return "insufficient exit";
    for (auto p : footprint) if (!fits(p,high)) return "insufficient room";
    const std::vector<Point> armsFootprint(exits.begin(),exits.end());
    const std::vector<Point> junction(footprint.begin(),footprint.end());
    site.IncludeApproach(armsFootprint);
    site.IncludeApproach(junction);
    const int span=IslandSpan(SmallIslandArea);
    site.low=center-Point{span/2,span/2};
    site.high=site.low+Point{span,span};
    const auto surface=[&](Point p){ return ReadBoundaryCell(map,wet,p); };
    auto anchor=RegionInterior(site.approachRims,map.Extent());
    if (!site.LocateHeads({map,water,wet,retained},anchor,rules,datum,axes.front().path.Profile()))
        return "overlapping abutments on junction island";
    // Preserve the native wall and reject a head whose first overlay
    // cell would already be on a corner or outside its supporting reach.
    for (std::size_t i=0; i<site.heads.size(); ++i) {
        const auto& head=site.heads[i];
        const auto& [road,step,profile,owner]=site.approaches[i];
        const auto [axis,sign]=mouths[i];
        const auto line=axis->path.Guide();
        const int start=sign<0 ? axis->first : axis->last;
        const auto delta=head.high-line[start];
        const int length=delta.x*step.x+delta.y*step.y;
        for (int n=1; n<=length+BridgeSpan::HeadDepth; ++n) {
            const int station=start+sign*n;
            if (station<0 || station>=int(line.size()) || line[station]!=line[start]+Point{step.x*n,step.y*n})
                return "no span";
        }
        if (!map.Contains(head.Low()) || (site.host && !joinsBank && owner.value()!=int(site.host))) return "no water under head";
        const auto piece=BridgeSpan::HeadAt(rules,head,datum,profile.family==BoundaryFamily::Highway,owner.value()!=0);
        if (!piece) return "missing head";
        BridgeSpan::ReserveHead(heads,head,*piece);
        for (const auto& frame : piece->frames) {
            const auto cell=piece->origin+frame.offset;
            if (!available(cell,datum+4)) return "occupied head";
        }
    }
    // Clearance of the junction is already known when this new rim
    // is proposed. Respect the same two faces as ClearJunctions,
    // without moving an original island edge after its registration.
    const auto apron=ExpandRegionRims(map,OutlineCellRegion(junction,true),2,false);
    const auto exposed=CombineRegionRims(apron,site.overhang,RimOperation::Subtract);
    site.approachRims=CombineRegionRims(site.approachRims,exposed,RimOperation::Join);
    if (!CombineRegionRims(site.approachRims,site.overhang,RimOperation::Intersect).empty()) return "overlapping heads";
    auto island=site.Select(map,axes.front().path,surface,datum,seed,SmallIslandArea,room,joinsBank);
    ShapeSupportIsland(map,site,room,joinsBank,island,seed);
    if (high && (joinsBank || !site.host))
        return JoinJunctionBank(map,wet,water,regions,banks,rules,site,heads,footprint,retained,std::move(island),datum);
    constexpr int required=std::numeric_limits<int>::max();
    bool touches=false;
    for (const auto& row : island) for (int x=row.first; x<row.past; ++x) {
        const Point p{x,row.y};
        if (room.Contains(p)) continue;
        if (!basin.Contains(p)) return "outside basin";
        touches=true;
    }
    std::optional<WaterPlan> draft;
    if (touches) {
        if (const auto* fault=JoinIslandRim(map,wet,draft.emplace(water),island,site.host,reserved,high))
            return fault;
        if (!high) {
            water=std::move(*draft);
            return RegionArea(map,island);
        }
    }
    if (const auto* error=AddIsland(map,draft ? *draft : water,rules,regions,banks,site.host-1,island,
        high ? island : std::vector<RegionSpan>{},required,required)) return error;
    if (draft) water=std::move(*draft);
    return water.islands.back().area;
}

static RimSet OccupiedOutline(const MapDomain& map,const auto& points)
{
    std::vector<Point> footprint;
    for (Point p : points) if (map.Contains(p)) footprint.push_back(p);
    return OutlineCellRegion(footprint,true);
}

static void FollowPath(GuideAvoidance& edit,TerrainPlan& terrain,const PathCurve& path,const CliffRules& rules,std::uint32_t seed)
{
    const auto& domain=terrain.levels;
    const auto line=path.Guide();
    const auto& plan=path.Intervals();
    for (const auto& [a,run] : plan.Starts()) {
        const auto cut=plan.Range(a);
        if (run.form==PathRun::Land) {
            // The footprint is the full, untyped cross section of a
            // continuous interval. Its endpoints come from the profile.
            std::vector<Point> strip;
            path.VisitFootprint(rules,[&](Point p){ strip.push_back(p); },line.subspan(a,cut.last-a+1));
            // Retain full-width dry shoulders for both sets of
            // service sites on an intervening island. Grow outside
            // the approach footprint only inside its host water.
            if (a && cut.last+1<plan.Size() && plan.At(a-1).form==PathRun::HighBridge
                && plan.At(cut.last+1).form==PathRun::HighBridge && !terrain.wet.empty()) {
                const auto axis=line[a]-line[a-1];
                const auto center=line[(a+cut.last)/2];
                const int host=terrain.wet[domain.Index(center)];
                if (host && domain.Level(center)==run.level-4
                    && line[cut.last+1]-line[cut.last]==axis &&
                    std::max(std::abs(line[cut.last].x-line[a].x),std::abs(line[cut.last].y-line[a].y))==cut.last-a) {
                    for (int i=a;i<=cut.last;++i) VisitCrossSection(line[i],axis,9,[&](Point p) {
                        if (domain.Contains(p) && terrain.wet[domain.Index(p)]==host) strip.push_back(p);
                    });
                    const auto core=MapInterior(domain,OccupiedOutline(domain,strip));
                    const auto [lo,hi]=std::minmax(line[a],line[cut.last]);
                    const auto outline=SelectAnchoredPlateau(domain,core,lo-Point{5,5},hi+Point{6,6},
                        CoordinateHash(center.x,center.y,seed),{},0,SmallIslandArea,[&](Point p) {
                            const auto d=p-line[a];
                            const int along=d.x*axis.x+d.y*axis.y;
                            return along>=0 && along<=cut.last-a && terrain.wet[domain.Index(p)]==host;
                        });
                    if (!outline.empty()) edit.Passage(OutlineRegionSpans(outline,true),run.level);
                }
            }
            edit.Passage(OccupiedOutline(domain,strip),run.level);
            if (a && plan.At(a-1).form==PathRun::Land && plan.At(a-1).level!=run.level) {
                const auto grade=RoadGrade(path,a,rules);
                const auto space=grade.Space();
                const RimEdge seam{grade.origin+grade.shape->ports[0].cell,grade.outward};
                edit.Wall({seam,grade.datum,grade.datum+4,0,0},OccupiedOutline(domain,space.body));
                edit.Project(space);
            }
            continue;
        }
        const auto span=BridgeSpan::FromPath(path,a,domain);
        // A bridge approach can be wider than the adjoining path.
        // Carry the same physical landing through the region exchange.
        const auto surface=[&](Point p){ return ReadBoundaryCell(domain,terrain.wet,p); };
        const auto interfacePlan=span.Declaration(rules,domain,surface);
        edit.Project(interfacePlan);
        if (!span.elevated) {
            std::vector<Point> crossing;
            for (int i=0; i<=span.Length(); ++i) {
                std::vector<Point> row;
                for (int lane=-1; lane<=1; ++lane) row.push_back(span.At(i,lane));
                if ((!i || i==span.Length()) && !span.Open(i))
                    edit.Passage(OccupiedOutline(domain,row),span.level);
                else crossing.insert(crossing.end(),row.begin(),row.end());
            }
            edit.Passage(OccupiedOutline(domain,crossing),span.level,plan.Channel(a));
        } else {
            // A wall joined to a water face carries that face across
            // the frame. Otherwise only the seam is on the intact
            // road. Clear the exposed shoulder after binding the head.
            for (const auto& wall : interfacePlan.walls) {
                const auto at=wall.source.high==line[a] ? a : cut.last;
                const int owner=plan.Channel(at);
                auto frame=owner ? wall.outline : std::set<Point>{};
                for (auto edge : wall.through) {
                    frame.insert(edge.high);
                    frame.insert(edge.Low());
                }
                edit.Wall({wall.source,wall.datum,span.level,owner,0},OccupiedOutline(domain,frame));
                terrain.relayBanks.push_back(wall.source);
            }
        }
    }
}

std::optional<TerrainPlan> PathGraph::PlanSupports(const TerrainPlan& landscape,const CliffRules& rules,const std::filesystem::path& directory,
    PlateauLimits,int,std::uint32_t seed) const
{
    const auto& [ground,regions,relief,water,wet,relayBanks,originalBanks]=landscape;
    if (std::ranges::none_of(sections_,&PathCurve::AllowsSupport)) return {};
    auto rims=landscape.Boundaries();
    const auto surface=[&](Point p) { return ReadBoundaryCell(ground,wet,p); };
    const auto hits=Intersections(sections_,ground,surface,rims);
    if (!directory.empty()) {
        SaveLevelView(directory/"before-support.state",ground);
        SaveContours(directory/"before-support.txt",rims);
        SavePathIntersections(directory,hits,"before-support-intersections.tsv");
    }
    auto draft=landscape;
    if (!draft.water.regions.empty() && draft.water.junctions.empty()) draft.water.openContacts=true;
    GuideAvoidance edit(ground);
    for (const auto& [pair,site] : sites_) if (!site.upper)
        edit.Passage(OccupiedOutline(ground,site.footprint),site.level);
    // A bound end no longer lies on the guide. Its original vertex
    // still contributes its real body and mouths to the same edit.
    std::map<int,std::vector<Point>> frames;
    VisitNodeCells(FixedNodes(),[&](std::size_t,Point p,int z,bool) { frames[z].push_back(p); });
    for (const auto& [z,frame] : frames) edit.FlatFixture(OccupiedOutline(ground,frame),z);
    for (const auto& path : sections_) if (path.AllowsSupport())
        FollowPath(edit,draft,path,rules,seed);
    edit.Apply(draft);
    if (!directory.empty()) {
        SaveContours(directory/"terraces.txt",draft.relief);
        SaveContours(directory/"open-shores.txt",draft.water.shores);
    }
    draft.water.CheckConnections(draft.levels,"lost water connection");
    const auto raw=DescribeRegionLevels(draft.regions,draft.levels);
    draft.relief=BindRegionGuides(draft.levels,draft.water,raw,draft.sourceBanks);
    if (!directory.empty()) {
        SaveReliefPlan(directory/"supported-regions.tsv",draft.levels,draft.regions);
        const auto out=directory/"supported";
        std::filesystem::create_directories(out);
        SaveWaterPlan(out,draft.water);
        SaveContours(out/"original-relief.txt",raw);
        SaveContours(out/"original-shores.txt",draft.sourceBanks);
        SaveWaterSurface(out/"planned-water.tsv",draft.levels,draft.wet);
    }
    for (auto& body : draft.water.regions) body.BindOutlets();
    return draft;
}
}
